#include "luma/perception/sim_near_end_injector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <utility>

namespace luma::perception {

namespace {

float computeRms320(const int16_t* samples, std::size_t count) noexcept {
    if (samples == nullptr || count == 0U) {
        return 0.0f;
    }
    double sum_sq = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double v = static_cast<double>(samples[i]);
        sum_sq += v * v;
    }
    return static_cast<float>(std::sqrt(sum_sq / static_cast<double>(count)));
}

}  // namespace

SimNearEndAudioInjector::SimNearEndAudioInjector(std::size_t max_queued_frames)
    : max_queued_frames_(std::max<std::size_t>(max_queued_frames, 8U)) {}

std::size_t SimNearEndAudioInjector::enqueueFrameLocked(std::vector<int16_t> frame) {
    if (frame.size() != kAecFrameSamples20ms) {
        frame.resize(kAecFrameSamples20ms, 0);
    }
    if (queue_.size() >= max_queued_frames_) {
        queue_.pop_front();
        ++stats_.frames_dropped_overflow;
    }
    queue_.push_back(std::move(frame));
    ++stats_.frames_enqueued;
    return 1U;
}

bool SimNearEndAudioInjector::tryIngestUdpPacket(const uint8_t* packet,
                                                 std::size_t packet_len,
                                                 core::UdpAudioFrameHeader* out_hdr) {
    core::UdpAudioFrameHeader hdr{};
    if (!core::decodeUdpAudioHeader(packet, packet_len, hdr)) {
        return false;
    }
    if (out_hdr != nullptr) {
        *out_hdr = hdr;
    }
    if ((hdr.flags & core::kUdpAudioFlagSimNearEndInject) == 0U) {
        return false;
    }

    const std::size_t avail_bytes = packet_len - core::kUdpAudioHeaderBytes;
    const std::size_t copy_bytes = std::min<std::size_t>(avail_bytes, hdr.payload_bytes);
    (void)ingestPayloadBytes(packet + core::kUdpAudioHeaderBytes, copy_bytes);
    return true;
}

std::size_t SimNearEndAudioInjector::ingestPayloadBytes(const uint8_t* payload,
                                                        std::size_t payload_bytes) {
    std::lock_guard<std::mutex> lock(mu_);
    ++stats_.packets_ingested;
    if (payload == nullptr || payload_bytes < 2U) {
        return 0U;
    }

    const std::size_t total_samples = payload_bytes / 2U;
    std::size_t added = 0U;
    std::size_t offset = 0U;

    while (offset < total_samples) {
        std::vector<int16_t> frame(kAecFrameSamples20ms, 0);
        const std::size_t chunk = std::min<std::size_t>(kAecFrameSamples20ms, total_samples - offset);
        for (std::size_t i = 0; i < chunk; ++i) {
            frame[i] = static_cast<int16_t>(core::readLe16(payload + (offset + i) * 2U));
        }
        added += enqueueFrameLocked(std::move(frame));
        offset += chunk;
    }
    return added;
}

std::size_t SimNearEndAudioInjector::pushSamples(const int16_t* samples,
                                                 std::size_t sample_count) {
    if (samples == nullptr || sample_count == 0U) {
        return 0U;
    }
    std::lock_guard<std::mutex> lock(mu_);
    ++stats_.packets_ingested;
    std::size_t added = 0U;
    std::size_t offset = 0U;
    while (offset < sample_count) {
        std::vector<int16_t> frame(kAecFrameSamples20ms, 0);
        const std::size_t chunk = std::min<std::size_t>(kAecFrameSamples20ms, sample_count - offset);
        std::copy(samples + offset, samples + offset + chunk, frame.begin());
        added += enqueueFrameLocked(std::move(frame));
        offset += chunk;
    }
    return added;
}

bool SimNearEndAudioInjector::popFrame20ms(std::vector<int16_t>& out_near_320) {
    std::lock_guard<std::mutex> lock(mu_);
    if (queue_.empty()) {
        return false;
    }
    out_near_320 = std::move(queue_.front());
    queue_.pop_front();
    ++stats_.frames_popped;
    return true;
}

SimNearEndFrameResult SimNearEndAudioInjector::processFrame20ms(
    const int16_t* near_320,
    IAecEngine& aec,
    IKwsEngine* kws,
    float kws_gain,
    std::vector<int16_t>& out_clean_320) {
    SimNearEndFrameResult res{};
    if (near_320 == nullptr) {
        res.aec_status =
            core::Status::Error(core::ErrorCode::kInvalidArg, "near_320 frame pointer is null");
        return res;
    }

    out_clean_320.assign(kAecFrameSamples20ms, 0);
    res.near_rms = computeRms320(near_320, kAecFrameSamples20ms);

    if (kws != nullptr && kws->isReady()) {
        int32_t frame_peak = 0;
        for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
            const int32_t a = std::abs(static_cast<int32_t>(near_320[i]));
            if (a > frame_peak) {
                frame_peak = a;
            }
        }
        float eff_gain = std::max(0.0f, kws_gain);
        if (frame_peak > 800 && frame_peak < 9000) {
            eff_gain = std::min(2.4f, 14000.0f / static_cast<float>(frame_peak));
        } else if (frame_peak >= 14000) {
            eff_gain = std::min(eff_gain, 24000.0f / static_cast<float>(frame_peak));
        }

        float kws_float[kAecFrameSamples20ms];
        for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
            const float scaled = (static_cast<float>(near_320[i]) / 32768.0f) * eff_gain;
            kws_float[i] = std::clamp(scaled, -1.0f, 1.0f);
        }

        std::string hit_kw;
        float hit_score = 0.0f;
        if (kws->feedAudio(kws_float, kAecFrameSamples20ms, hit_kw, hit_score) && !hit_kw.empty()) {
            res.kws_triggered = true;
            res.keyword = hit_kw;
            res.kws_score = hit_score;
            res.command_kind = classifyAudioKeyword(hit_kw);
            std::lock_guard<std::mutex> lock(mu_);
            ++stats_.kws_triggers;
        }
    }

    res.aec_status = aec.process20ms(near_320, out_clean_320.data(), out_clean_320.size());
    res.clean_rms = computeRms320(out_clean_320.data(), out_clean_320.size());
    return res;
}

std::size_t SimNearEndAudioInjector::queuedFrames() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return queue_.size();
}

void SimNearEndAudioInjector::clear() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    queue_.clear();
}

SimNearEndInjectorStats SimNearEndAudioInjector::stats() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

}  // namespace luma::perception
