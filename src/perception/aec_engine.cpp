#include "luma/perception/aec_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#ifdef LUMA_HAS_SONORA_AEC3
#include <wap_audio_processing.h>
#endif

namespace luma::perception {

// ============================================================================
// FarEndReferenceRing (Lock-free SPSC)
// ============================================================================
FarEndReferenceRing::FarEndReferenceRing(std::size_t capacity_samples)
    : buf_(std::max<std::size_t>(capacity_samples, kAecFrameSamples20ms * 2U) + 1U, 0),
      capacity_(buf_.size()) {}

std::size_t FarEndReferenceRing::push(const int16_t* samples, std::size_t count) noexcept {
    if (samples == nullptr || count == 0U) {
        return 0U;
    }
    const std::size_t head = head_.load(std::memory_order_relaxed);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    const std::size_t used = (head >= tail) ? (head - tail) : (capacity_ - tail + head);
    const std::size_t free_space = (capacity_ - 1U) - used;
    const std::size_t to_write = std::min(count, free_space);

    for (std::size_t i = 0; i < to_write; ++i) {
        buf_[(head + i) % capacity_] = samples[i];
    }
    head_.store((head + to_write) % capacity_, std::memory_order_release);
    return to_write;
}

std::size_t FarEndReferenceRing::popOrZeroPad(int16_t* out, std::size_t count) noexcept {
    if (out == nullptr || count == 0U) {
        return 0U;
    }
    const std::size_t tail = tail_.load(std::memory_order_relaxed);
    const std::size_t head = head_.load(std::memory_order_acquire);
    const std::size_t avail = (head >= tail) ? (head - tail) : (capacity_ - tail + head);
    const std::size_t to_read = std::min(count, avail);

    for (std::size_t i = 0; i < to_read; ++i) {
        out[i] = buf_[(tail + i) % capacity_];
    }
    if (to_read < count) {
        std::memset(out + to_read, 0, (count - to_read) * sizeof(int16_t));
    }
    tail_.store((tail + to_read) % capacity_, std::memory_order_release);
    return to_read;
}

std::size_t FarEndReferenceRing::available() const noexcept {
    const std::size_t head = head_.load(std::memory_order_acquire);
    const std::size_t tail = tail_.load(std::memory_order_acquire);
    return (head >= tail) ? (head - tail) : (capacity_ - tail + head);
}

void FarEndReferenceRing::clear() noexcept {
    tail_.store(head_.load(std::memory_order_acquire), std::memory_order_release);
}

// ============================================================================
// PassthroughAecEngine
// ============================================================================
PassthroughAecEngine::PassthroughAecEngine(std::size_t ref_capacity_samples)
    : ref_ring_(ref_capacity_samples) {}

void PassthroughAecEngine::pushFarEndReference(const int16_t* samples,
                                               std::size_t count) noexcept {
    (void)ref_ring_.push(samples, count);
}

core::Status PassthroughAecEngine::process10ms(const int16_t* near_10ms,
                                               int16_t* out_clean_10ms,
                                               std::size_t samples) {
    if (near_10ms == nullptr || out_clean_10ms == nullptr || samples != kAecSubFrameSamples10ms) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "AEC3 10ms sub-frame requires exactly 160 samples");
    }
    if (reset_requested_.exchange(false, std::memory_order_acq_rel)) {
        while (ref_ring_.available() > 0U) {
            (void)ref_ring_.popOrZeroPad(scratch_ref_, kAecSubFrameSamples10ms);
        }
    } else {
        (void)ref_ring_.popOrZeroPad(scratch_ref_, kAecSubFrameSamples10ms);
    }
    if (out_clean_10ms != near_10ms) {
        std::memcpy(out_clean_10ms, near_10ms, samples * sizeof(int16_t));
    }
    ++subframes_processed_;
    return core::Status::Ok();
}

namespace {

float computeRmsI16(const int16_t* pcm, std::size_t count) noexcept {
    if (pcm == nullptr || count == 0U) {
        return 0.0f;
    }
    double acc = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double v = static_cast<double>(pcm[i]);
        acc += v * v;
    }
    return static_cast<float>(std::sqrt(acc / static_cast<double>(count)));
}

}  // namespace

// ============================================================================
// EchoGuardAecEngine
// ============================================================================
EchoGuardAecEngine::EchoGuardAecEngine(EchoGuardConfig cfg, std::size_t ref_capacity_samples)
    : cfg_(cfg),
      ref_ring_(ref_capacity_samples),
      far_rms_history_(std::max<std::size_t>(cfg.delay_window_subframes, 4U), 0.0f),
      estimated_coupling_(std::clamp(cfg.initial_coupling, 0.10f, 1.50f)),
      published_coupling_(estimated_coupling_) {}

void EchoGuardAecEngine::pushFarEndReference(const int16_t* samples, std::size_t count) noexcept {
    (void)ref_ring_.push(samples, count);
}

void EchoGuardAecEngine::requestReset() noexcept {
    reset_requested_.store(true, std::memory_order_release);
}

void EchoGuardAecEngine::forceDoubleTalkOpen(uint32_t subframes_10ms) noexcept {
    forced_open_request_.store(subframes_10ms, std::memory_order_release);
}

EchoGuardStats EchoGuardAecEngine::stats() const noexcept {
    EchoGuardStats s{};
    s.passthrough_subframes = passthrough_subframes_.load(std::memory_order_acquire);
    s.suppressed_subframes = suppressed_subframes_.load(std::memory_order_acquire);
    s.double_talk_subframes = double_talk_subframes_.load(std::memory_order_acquire);
    s.estimated_coupling = published_coupling_.load(std::memory_order_acquire);
    return s;
}

core::Status EchoGuardAecEngine::process10ms(const int16_t* near_10ms,
                                             int16_t* out_clean_10ms,
                                             std::size_t samples) {
    if (near_10ms == nullptr || out_clean_10ms == nullptr || samples != kAecSubFrameSamples10ms) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "EchoGuard 10ms sub-frame requires exactly 160 samples");
    }

    if (reset_requested_.exchange(false, std::memory_order_acq_rel)) {
        while (ref_ring_.available() > 0U) {
            (void)ref_ring_.popOrZeroPad(scratch_ref_, kAecSubFrameSamples10ms);
        }
        std::fill(far_rms_history_.begin(), far_rms_history_.end(), 0.0f);
        history_cursor_ = 0U;
        tail_hold_remaining_ = 0U;
        consecutive_barge_candidates_ = 0U;
    } else {
        (void)ref_ring_.popOrZeroPad(scratch_ref_, kAecSubFrameSamples10ms);
    }

    const uint32_t forced = forced_open_request_.exchange(0U, std::memory_order_acq_rel);
    if (forced > double_talk_hold_remaining_) {
        double_talk_hold_remaining_ = forced;
    }

    const float far_rms = computeRmsI16(scratch_ref_, kAecSubFrameSamples10ms);
    far_rms_history_[history_cursor_] = far_rms;
    history_cursor_ = (history_cursor_ + 1U) % far_rms_history_.size();

    if (far_rms >= cfg_.active_far_rms_threshold) {
        tail_hold_remaining_ = cfg_.tail_hold_subframes;
    } else if (tail_hold_remaining_ > 0U) {
        --tail_hold_remaining_;
    }

    float peak_recent_far_rms = 0.0f;
    for (const float h : far_rms_history_) {
        if (h > peak_recent_far_rms) {
            peak_recent_far_rms = h;
        }
    }

    const bool speaker_active =
        (peak_recent_far_rms >= cfg_.active_far_rms_threshold) || (tail_hold_remaining_ > 0U);

    // Fast path: when loudspeaker is silent, pass near-end speech bit-for-bit untouched.
    if (!speaker_active) {
        consecutive_barge_candidates_ = 0U;
        if (double_talk_hold_remaining_ > 0U) {
            --double_talk_hold_remaining_;
        }
        if (out_clean_10ms != near_10ms) {
            std::memcpy(out_clean_10ms, near_10ms, samples * sizeof(int16_t));
        }
        passthrough_subframes_.fetch_add(1U, std::memory_order_relaxed);
        return core::Status::Ok();
    }

    const float near_rms = computeRmsI16(near_10ms, samples);
    const float expected_echo =
        std::max(cfg_.min_echo_floor_rms, peak_recent_far_rms * estimated_coupling_);
    const float barge_in_threshold =
        std::max(cfg_.min_barge_in_rms, expected_echo * cfg_.barge_in_over_echo_ratio);

    if (near_rms >= barge_in_threshold) {
        ++consecutive_barge_candidates_;
        if (consecutive_barge_candidates_ >= cfg_.barge_in_confirm_subframes) {
            double_talk_hold_remaining_ =
                std::max(double_talk_hold_remaining_, cfg_.double_talk_hold_subframes);
        }
    } else {
        consecutive_barge_candidates_ = 0U;
        if (peak_recent_far_rms >= 200.0f && near_rms > 15.0f &&
            double_talk_hold_remaining_ == 0U) {
            const float obs = std::clamp(near_rms / peak_recent_far_rms, 0.12f, 1.35f);
            estimated_coupling_ = 0.96f * estimated_coupling_ + 0.04f * obs;
            published_coupling_.store(estimated_coupling_, std::memory_order_release);
        }
    }

    if (double_talk_hold_remaining_ > 0U) {
        --double_talk_hold_remaining_;
        if (out_clean_10ms != near_10ms) {
            std::memcpy(out_clean_10ms, near_10ms, samples * sizeof(int16_t));
        }
        double_talk_subframes_.fetch_add(1U, std::memory_order_relaxed);
        return core::Status::Ok();
    }

    // Suppress loudspeaker echo to zero so MOSS-Live VAD never self-interrupts.
    std::memset(out_clean_10ms, 0, samples * sizeof(int16_t));
    suppressed_subframes_.fetch_add(1U, std::memory_order_relaxed);
    return core::Status::Ok();
}

// ============================================================================
// SonoraAec3Engine (optional -DLUMA_ENABLE_AEC3=ON)
// ============================================================================
#ifdef LUMA_HAS_SONORA_AEC3
SonoraAec3Engine::SonoraAec3Engine(std::size_t ref_capacity_samples)
    : ref_ring_(ref_capacity_samples) {
    handle_ = wap_create();
}

SonoraAec3Engine::~SonoraAec3Engine() {
    if (handle_ != nullptr) {
        wap_destroy(static_cast<WapAudioProcessing*>(handle_));
        handle_ = nullptr;
    }
}

void SonoraAec3Engine::pushFarEndReference(const int16_t* samples, std::size_t count) noexcept {
    (void)ref_ring_.push(samples, count);
}

core::Status SonoraAec3Engine::process10ms(const int16_t* near_10ms,
                                           int16_t* out_clean_10ms,
                                           std::size_t samples) {
    if (handle_ == nullptr) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "sonora-ffi handle null");
    }
    if (near_10ms == nullptr || out_clean_10ms == nullptr || samples != kAecSubFrameSamples10ms) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "Sonora AEC3 requires exactly 160 samples (10ms @ 16kHz)");
    }
    (void)ref_ring_.popOrZeroPad(scratch_ref_, kAecSubFrameSamples10ms);
    auto* ap = static_cast<WapAudioProcessing*>(handle_);
    wap_process_reverse_stream_i16(ap, scratch_ref_, static_cast<int>(kAecSubFrameSamples10ms), 1);
    std::memcpy(out_clean_10ms, near_10ms, samples * sizeof(int16_t));
    const int rc = wap_process_stream_i16(ap, out_clean_10ms, static_cast<int>(samples), 1);
    if (rc != 0) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "sonora-ffi process_stream failed: " + std::to_string(rc));
    }
    return core::Status::Ok();
}
#endif

// ============================================================================
// AdaptiveJitterBuffer
// ============================================================================
AdaptiveJitterBuffer::AdaptiveJitterBuffer(std::size_t target_prefetch_frames,
                                           std::size_t max_frames)
    : target_prefetch_frames_(std::max<std::size_t>(target_prefetch_frames, 1U)),
      max_frames_(std::max<std::size_t>(max_frames, target_prefetch_frames_ + 1U)) {}

void AdaptiveJitterBuffer::push(uint32_t seq, std::vector<int16_t> pcm_frame) {
    std::lock_guard<std::mutex> lock(mu_);
    ++stats_.packets_pushed;

    if (primed_ && static_cast<int32_t>(seq - next_expected_seq_) < 0) {
        ++stats_.late_dropped;
        return;
    }

    frames_[seq] = std::move(pcm_frame);
    while (frames_.size() > max_frames_) {
        frames_.erase(frames_.begin());
    }

    if (!primed_ && frames_.size() >= target_prefetch_frames_) {
        primed_ = true;
        next_expected_seq_ = frames_.begin()->first;
    }
}

bool AdaptiveJitterBuffer::popNext(std::vector<int16_t>& out, std::size_t expected_samples) {
    std::lock_guard<std::mutex> lock(mu_);
    if (!primed_) {
        return false;
    }

    auto it = frames_.find(next_expected_seq_);
    if (it != frames_.end()) {
        out = std::move(it->second);
        frames_.erase(it);
        ++next_expected_seq_;
        ++stats_.frames_popped;
        return true;
    }

    if (frames_.empty()) {
        primed_ = false;
        return false;
    }

    // Packet loss concealment (PLC): emit zero-PCM silence frame for missing seq.
    out.assign(expected_samples, 0);
    ++next_expected_seq_;
    ++stats_.plc_concealed;
    return true;
}

std::size_t AdaptiveJitterBuffer::flush() {
    std::lock_guard<std::mutex> lock(mu_);
    const std::size_t cleared = frames_.size();
    frames_.clear();
    primed_ = false;
    ++stats_.flushes;
    return cleared;
}

std::size_t AdaptiveJitterBuffer::bufferedFrames() const {
    std::lock_guard<std::mutex> lock(mu_);
    return frames_.size();
}

JitterBufferStats AdaptiveJitterBuffer::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

}  // namespace luma::perception
