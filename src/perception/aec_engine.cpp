#include "luma/perception/aec_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>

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
// AdaptiveJitterBuffer (F22: Reorder Window + Raised-Cosine PLC + P99 Jitter Telemetry)
// ============================================================================
namespace {

constexpr double kNominalFramePeriodMs = 20.0;
constexpr std::size_t kMaxJitterWindowSamples = 256U;
constexpr std::size_t kRecoveryCrossfadeSamples = 64U;  // 4ms @ 16kHz
constexpr std::size_t kSpliceBlendSamples = 16U;        // 1ms C0 slope splice
constexpr int32_t kSilentLsbFloor = 16;                 // ~ -66 dBFS sub-audible floor
constexpr float kPiF = 3.14159265358979323846f;

int16_t clampPcm16(float val) noexcept {
    const float clamped = std::clamp(val, -32768.0f, 32767.0f);
    return static_cast<int16_t>(std::lround(clamped));
}

double computePercentileSorted(const std::vector<double>& sorted, double pct) noexcept {
    if (sorted.empty()) {
        return 0.0;
    }
    if (sorted.size() == 1U) {
        return sorted[0];
    }
    const double clamped_pct = std::clamp(pct, 0.0, 1.0);
    const double pos = clamped_pct * static_cast<double>(sorted.size() - 1U);
    const std::size_t lo = static_cast<std::size_t>(std::floor(pos));
    const std::size_t hi = std::min(sorted.size() - 1U, lo + 1U);
    const double frac = pos - static_cast<double>(lo);
    return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

}  // namespace

AdaptiveJitterBuffer::AdaptiveJitterBuffer(std::size_t target_prefetch_frames,
                                           std::size_t max_frames,
                                           std::size_t plc_fade_frames,
                                           std::size_t max_plc_burst_frames)
    : base_prefetch_frames_(std::max<std::size_t>(target_prefetch_frames, 1U)),
      effective_prefetch_frames_(base_prefetch_frames_),
      max_frames_(std::max<std::size_t>(max_frames, base_prefetch_frames_ + 2U)),
      plc_fade_frames_(std::max<std::size_t>(plc_fade_frames, 1U)),
      max_plc_burst_frames_(std::max<std::size_t>(max_plc_burst_frames, plc_fade_frames_)) {
    stats_.effective_prefetch_frames = effective_prefetch_frames_;
}

void AdaptiveJitterBuffer::push(uint32_t seq, std::vector<int16_t> pcm_frame) {
    push(seq, std::move(pcm_frame), static_cast<double>(core::steadyNowMs()));
}

void AdaptiveJitterBuffer::updateJitterMetricsLocked(uint32_t seq, double arrival_time_ms) {
    if (std::isfinite(arrival_time_ms)) {
        if (has_prev_arrival_ && seq != prev_arrival_seq_) {
            const int32_t seq_delta = static_cast<int32_t>(seq - prev_arrival_seq_);
            // Guard against large sequence resets polluting transit jitter
            if (std::abs(seq_delta) <= static_cast<int32_t>(max_frames_ * 2U)) {
                const double expected_dt_ms = static_cast<double>(seq_delta) * kNominalFramePeriodMs;
                const double actual_dt_ms = arrival_time_ms - prev_arrival_ms_;
                const double transit_jitter_ms = std::fabs(actual_dt_ms - expected_dt_ms);

                rfc3550_jitter_ms_ += (transit_jitter_ms - rfc3550_jitter_ms_) / 16.0;
                if (jitter_window_ms_.size() >= kMaxJitterWindowSamples) {
                    jitter_window_ms_.pop_front();
                }
                jitter_window_ms_.push_back(transit_jitter_ms);

                // Adapt prefetch watermark conservatively between [base_prefetch, max_frames / 2]
                if (jitter_window_ms_.size() >= 8U) {
                    std::vector<double> sorted(jitter_window_ms_.begin(), jitter_window_ms_.end());
                    std::sort(sorted.begin(), sorted.end());
                    const double p99 = computePercentileSorted(sorted, 0.99);
                    const std::size_t max_adapt =
                        std::max(base_prefetch_frames_, max_frames_ / 2U);
                    const std::size_t desired = std::clamp<std::size_t>(
                        static_cast<std::size_t>(std::ceil(p99 / kNominalFramePeriodMs)) + 1U,
                        base_prefetch_frames_, max_adapt);
                    effective_prefetch_frames_ = desired;
                    stats_.effective_prefetch_frames = effective_prefetch_frames_;
                }
            }
        }
        has_prev_arrival_ = true;
        prev_arrival_seq_ = seq;
        prev_arrival_ms_ = arrival_time_ms;
    }
}

void AdaptiveJitterBuffer::push(uint32_t seq,
                                std::vector<int16_t> pcm_frame,
                                double arrival_time_ms) {
    std::lock_guard<std::mutex> lock(mu_);
    ++stats_.packets_pushed;

    updateJitterMetricsLocked(seq, arrival_time_ms);

    if (primed_ && static_cast<int32_t>(seq - next_expected_seq_) < 0) {
        ++stats_.late_dropped;
        return;
    }

    if (frames_.find(seq) != frames_.end()) {
        ++stats_.duplicate_dropped;
        return;
    }

    if (has_highest_seq_) {
        if (static_cast<int32_t>(seq - highest_pushed_seq_) < 0) {
            ++stats_.reordered_packets;
        } else {
            highest_pushed_seq_ = seq;
        }
    } else {
        has_highest_seq_ = true;
        highest_pushed_seq_ = seq;
    }

    frames_[seq] = std::move(pcm_frame);
    while (frames_.size() > max_frames_) {
        const uint32_t evicted_seq = frames_.begin()->first;
        frames_.erase(frames_.begin());
        if (primed_ && static_cast<int32_t>(next_expected_seq_ - evicted_seq) <= 0) {
            next_expected_seq_ = frames_.empty() ? (evicted_seq + 1U) : frames_.begin()->first;
        }
    }

    if (!primed_ && frames_.size() >= effective_prefetch_frames_) {
        primed_ = true;
        next_expected_seq_ = frames_.begin()->first;
    }
}

std::size_t AdaptiveJitterBuffer::estimatePitchPeriodLocked() const noexcept {
    // Estimate fundamental pitch period in [24..160] samples (100Hz..667Hz @ 16kHz)
    // by matching the trailing 32-sample template against earlier history.
    constexpr std::size_t kTemplateLen = 32U;
    constexpr std::size_t kMinPeriod = 24U;
    constexpr std::size_t kMaxPeriod = 160U;

    const std::size_t n = history_pcm_.size();
    if (n < kTemplateLen + kMinPeriod + 4U) {
        return 64U;
    }

    const std::size_t max_p = std::min(kMaxPeriod, n - kTemplateLen);
    std::size_t best_p = 64U;
    int64_t best_sad = INT64_MAX;

    for (std::size_t p = kMinPeriod; p <= max_p; ++p) {
        int64_t sad = 0;
        const std::size_t tail_start = n - kTemplateLen;
        const std::size_t cand_start = tail_start - p;
        for (std::size_t i = 0; i < kTemplateLen; ++i) {
            sad += std::abs(static_cast<int32_t>(history_pcm_[tail_start + i]) -
                            static_cast<int32_t>(history_pcm_[cand_start + i]));
        }
        if (sad < best_sad) {
            best_sad = sad;
            best_p = p;
        }
    }
    return best_p;
}

void AdaptiveJitterBuffer::recordGoodFrameHistoryLocked(const std::vector<int16_t>& frame) {
    if (frame.empty()) {
        return;
    }
    constexpr std::size_t kMaxHistorySamples = kAecFrameSamples20ms * 2U;  // 640 samples (40ms)
    if (frame.size() >= kMaxHistorySamples) {
        history_pcm_.assign(frame.end() - static_cast<std::ptrdiff_t>(kMaxHistorySamples),
                            frame.end());
    } else {
        if (history_pcm_.size() + frame.size() > kMaxHistorySamples) {
            const std::size_t drop = (history_pcm_.size() + frame.size()) - kMaxHistorySamples;
            history_pcm_.erase(history_pcm_.begin(),
                               history_pcm_.begin() + static_cast<std::ptrdiff_t>(drop));
        }
        history_pcm_.insert(history_pcm_.end(), frame.begin(), frame.end());
    }

    last_output_sample_ = frame.back();
    if (frame.size() >= 2U) {
        const int32_t diff = static_cast<int32_t>(frame.back()) -
                             static_cast<int32_t>(frame[frame.size() - 2U]);
        last_output_slope_ = static_cast<int16_t>(std::clamp(diff, -8192, 8192));
    } else {
        last_output_slope_ = 0;
    }
}

void AdaptiveJitterBuffer::synthesizePlcFrameLocked(std::vector<int16_t>& out,
                                                    std::size_t sample_count) {
    out.assign(sample_count, 0);
    if (sample_count == 0U) {
        return;
    }

    const std::size_t plc_idx = consecutive_plc_frames_;  // 0-based lost-frame index
    ++consecutive_plc_frames_;

    // Fast silent path: if prior tail is already at sub-audible LSB floor (<= 16) or fade horizon
    // has completed, output exact digital silence.
    if (plc_idx >= plc_fade_frames_ ||
        (std::abs(static_cast<int32_t>(last_output_sample_)) <= kSilentLsbFloor &&
         std::abs(static_cast<int32_t>(last_output_slope_)) <= kSilentLsbFloor) ||
        history_pcm_.empty()) {
        last_output_sample_ = 0;
        last_output_slope_ = 0;
        return;
    }

    if (plc_idx == 0U) {
        cached_pitch_period_ = estimatePitchPeriodLocked();
        const std::size_t hist_len = history_pcm_.size();
        const std::size_t period = std::clamp<std::size_t>(cached_pitch_period_, 1U, hist_len);
        plc_loop_buf_.resize(period, 0.0f);
        for (std::size_t j = 0; j < period; ++j) {
            plc_loop_buf_[j] = static_cast<float>(history_pcm_[hist_len - period + j]);
        }
        // ITU-T G.711 Appendix I overlap-add loop closure: crossfade the trailing L samples of the
        // pitch cycle into the samples immediately preceding `hist_len - period` so every wrap
        // `plc_loop_buf_[period - 1] -> plc_loop_buf_[0]` has zero phase discontinuity.
        if (hist_len >= period * 2U && period >= 8U) {
            const std::size_t blend_l = std::min<std::size_t>(kSpliceBlendSamples, period / 2U);
            for (std::size_t k = 0; k < blend_l; ++k) {
                const float w = 0.5f * (1.0f - std::cos(kPiF * static_cast<float>(k + 1U) /
                                                        static_cast<float>(blend_l)));
                const std::size_t loop_pos = period - blend_l + k;
                const float tail_s = static_cast<float>(history_pcm_[hist_len - blend_l + k]);
                const float pre_s =
                    static_cast<float>(history_pcm_[hist_len - period - blend_l + k]);
                plc_loop_buf_[loop_pos] = (1.0f - w) * tail_s + w * pre_s;
            }
        }
    }

    if (plc_loop_buf_.empty()) {
        last_output_sample_ = 0;
        last_output_slope_ = 0;
        return;
    }

    const std::size_t total_fade_samples = plc_fade_frames_ * sample_count;
    const std::size_t global_offset = plc_idx * sample_count;
    const std::size_t period = plc_loop_buf_.size();

    // Compute 1ms C0/C1 entry splice ONLY on the first lost frame (plc_idx == 0);
    // subsequent consecutive PLC frames already continue `(global_offset + i) % period` seamlessly!
    float splice_delta = 0.0f;
    if (plc_idx == 0U) {
        const float env0 = 0.5f * (1.0f + std::cos(kPiF * 1.0f /
                                                   static_cast<float>(total_fade_samples)));
        const float desired_first = static_cast<float>(last_output_sample_) +
                                    0.65f * static_cast<float>(last_output_slope_);
        splice_delta = desired_first - (plc_loop_buf_[0] * env0);
    }

    for (std::size_t i = 0; i < sample_count; ++i) {
        const std::size_t g = global_offset + i;
        if (g >= total_fade_samples) {
            out[i] = 0;
            continue;
        }
        const float env = 0.5f * (1.0f + std::cos(kPiF * static_cast<float>(g + 1U) /
                                                  static_cast<float>(total_fade_samples)));
        float val = plc_loop_buf_[g % period] * env;

        if (plc_idx == 0U && i < kSpliceBlendSamples) {
            const float w_splice =
                0.5f * (1.0f + std::cos(kPiF * static_cast<float>(i + 1U) /
                                        static_cast<float>(kSpliceBlendSamples)));
            val += splice_delta * w_splice;
        }
        out[i] = clampPcm16(val);
    }

    last_output_sample_ = out.back();
    if (sample_count >= 2U) {
        const int32_t diff = static_cast<int32_t>(out.back()) -
                             static_cast<int32_t>(out[sample_count - 2U]);
        last_output_slope_ = static_cast<int16_t>(std::clamp(diff, -8192, 8192));
    } else {
        last_output_slope_ = 0;
    }
}

void AdaptiveJitterBuffer::applyRecoveryCrossfadeLocked(std::vector<int16_t>& frame) {
    if (consecutive_plc_frames_ == 0U || frame.empty()) {
        return;
    }
    const int32_t boundary_jump =
        std::abs(static_cast<int32_t>(frame[0]) - static_cast<int32_t>(last_output_sample_));
    if (boundary_jump <= kSilentLsbFloor) {
        consecutive_plc_frames_ = 0U;
        return;
    }

    // Raised-cosine overlap-add crossfade over the first 4ms (64 samples @ 16kHz)
    // blending a damped continuation of the PLC tail into the newly arrived valid frame.
    const std::size_t blend_n = std::min<std::size_t>(kRecoveryCrossfadeSamples, frame.size());
    float tail_val = static_cast<float>(last_output_sample_);
    float tail_slope = static_cast<float>(last_output_slope_);

    for (std::size_t i = 0; i < blend_n; ++i) {
        tail_val += tail_slope;
        tail_slope *= 0.78f;
        tail_val *= 0.94f;

        const float w_in = 0.5f * (1.0f - std::cos(kPiF * static_cast<float>(i + 1U) /
                                                   static_cast<float>(blend_n)));
        const float w_out = 1.0f - w_in;
        frame[i] = clampPcm16(w_out * tail_val + w_in * static_cast<float>(frame[i]));
    }

    consecutive_plc_frames_ = 0U;
}

bool AdaptiveJitterBuffer::popNext(std::vector<int16_t>& out, std::size_t expected_samples) {
    std::lock_guard<std::mutex> lock(mu_);
    if (!primed_) {
        return false;
    }

    // Guard against massive sequence number discontinuities (> 4 * max_frames_)
    if (!frames_.empty()) {
        const int32_t gap = static_cast<int32_t>(frames_.begin()->first - next_expected_seq_);
        if (gap > static_cast<int32_t>(max_frames_ * 4U)) {
            next_expected_seq_ = frames_.begin()->first;
        }
    }

    auto it = frames_.find(next_expected_seq_);
    if (it != frames_.end()) {
        out = std::move(it->second);
        frames_.erase(it);
        if (out.size() < expected_samples) {
            out.resize(expected_samples, 0);
        }
        applyRecoveryCrossfadeLocked(out);
        recordGoodFrameHistoryLocked(out);
        ++next_expected_seq_;
        ++stats_.frames_popped;
        return true;
    }

    if (frames_.empty() && consecutive_plc_frames_ >= max_plc_burst_frames_) {
        primed_ = false;
        consecutive_plc_frames_ = 0U;
        last_output_sample_ = 0;
        last_output_slope_ = 0;
        return false;
    }

    // Packet loss concealment (PLC): pitch-matched raised-cosine fade-out
    synthesizePlcFrameLocked(out, expected_samples);
    ++next_expected_seq_;
    ++stats_.plc_concealed;
    stats_.plc_frames = stats_.plc_concealed;
    return true;
}

std::size_t AdaptiveJitterBuffer::flush() {
    std::lock_guard<std::mutex> lock(mu_);
    const std::size_t cleared = frames_.size();
    frames_.clear();
    history_pcm_.clear();
    plc_loop_buf_.clear();
    primed_ = false;
    consecutive_plc_frames_ = 0U;
    last_output_sample_ = 0;
    last_output_slope_ = 0;
    ++stats_.flushes;
    return cleared;
}

std::size_t AdaptiveJitterBuffer::bufferedFrames() const {
    std::lock_guard<std::mutex> lock(mu_);
    return frames_.size();
}

std::size_t AdaptiveJitterBuffer::effectivePrefetchFrames() const {
    std::lock_guard<std::mutex> lock(mu_);
    return effective_prefetch_frames_;
}

JitterBufferStats AdaptiveJitterBuffer::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    JitterBufferStats copy = stats_;
    copy.plc_frames = copy.plc_concealed;
    copy.rfc3550_jitter_ms = rfc3550_jitter_ms_;
    copy.effective_prefetch_frames = effective_prefetch_frames_;

    if (!jitter_window_ms_.empty()) {
        std::vector<double> sorted(jitter_window_ms_.begin(), jitter_window_ms_.end());
        std::sort(sorted.begin(), sorted.end());
        copy.jitter_p50_ms = computePercentileSorted(sorted, 0.50);
        copy.jitter_p99_ms = computePercentileSorted(sorted, 0.99);
    }

    const uint64_t total_playout_slots = copy.frames_popped + copy.plc_concealed;
    copy.loss_rate = (total_playout_slots > 0U)
                         ? (static_cast<double>(copy.plc_concealed) /
                            static_cast<double>(total_playout_slots))
                         : 0.0;
    return copy;
}

std::string AdaptiveJitterBuffer::formatTelemetryJson(core::SteadyMs timestamp_ms) const {
    const JitterBufferStats s = stats();
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(3);
    oss << "{\"timestamp_ms\":" << timestamp_ms
        << ",\"event\":\"jitter_buffer_stats\""
        << ",\"jitter_p50_ms\":" << s.jitter_p50_ms
        << ",\"jitter_p99_ms\":" << s.jitter_p99_ms
        << ",\"rfc3550_jitter_ms\":" << s.rfc3550_jitter_ms
        << ",\"plc_frames\":" << s.plc_frames
        << ",\"loss_rate\":" << std::setprecision(4) << s.loss_rate << std::setprecision(3)
        << ",\"frames_popped\":" << s.frames_popped
        << ",\"reordered_packets\":" << s.reordered_packets
        << ",\"late_dropped\":" << s.late_dropped
        << ",\"duplicate_dropped\":" << s.duplicate_dropped
        << ",\"effective_prefetch_frames\":" << s.effective_prefetch_frames << "}";
    return oss.str();
}

}  // namespace luma::perception
