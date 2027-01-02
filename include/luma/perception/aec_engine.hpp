#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::perception {

// ============================================================================
// V4 Far-End AEC3 & 20ms UDP Downlink Adaptive Jitter Buffer (Issue #25)
//
// Design invariants:
//   - sonora-ffi (BSD-3-Clause, WebRTC AEC3) strictly accepts 10ms sub-frames
//     (160 samples @ 16kHz); passing 20ms (320 samples) fails with BadDataLength (-6).
//     Therefore every 20ms cycle is processed as 2 consecutive 10ms sub-frames.
//   - FarEndReferenceRing is a lock-free SPSC ring buffer decoupling the USB
//     speaker playback thread from the R1 6-mic capture thread.
//   - AdaptiveJitterBuffer reorders out-of-order 20ms UDP frames, applies
//     zero-PCM packet-loss concealment (PLC), and flushes in < 20ms on barge-in.
// ============================================================================
constexpr std::size_t kAecSampleRateHz = 16000U;
constexpr std::size_t kAecSubFrameSamples10ms = 160U;   // 10ms @ 16kHz
constexpr std::size_t kAecFrameSamples20ms = 320U;      // 20ms @ 16kHz

/**
 * @brief Lock-free Single-Producer Single-Consumer ring buffer for PCM16 far-end
 *        reference samples written by the speaker playback path and read by AEC3.
 */
class FarEndReferenceRing final {
public:
    explicit FarEndReferenceRing(std::size_t capacity_samples = 16000U);

    FarEndReferenceRing(const FarEndReferenceRing&) = delete;
    FarEndReferenceRing& operator=(const FarEndReferenceRing&) = delete;

    // Producer thread: writes up to `count` samples; drops oldest surplus? No, returns written count.
    std::size_t push(const int16_t* samples, std::size_t count) noexcept;

    // Consumer thread: pops up to `count` samples, zero-padding the remainder on underrun.
    std::size_t popOrZeroPad(int16_t* out, std::size_t count) noexcept;

    std::size_t available() const noexcept;
    void clear() noexcept;

private:
    std::vector<int16_t> buf_;
    std::size_t capacity_ = 0;
    std::atomic<std::size_t> head_{0};
    std::atomic<std::size_t> tail_{0};
};

/**
 * @brief Splits a 20ms (320-sample) mono PCM16 frame into two 10ms (160-sample) sub-frames
 *        and invokes `fn` sequentially (enforcing Sonora AEC3's 10ms contract).
 */
template <typename Fn>
inline core::Status process20msAsTwo10ms(const int16_t* near_20ms,
                                          std::size_t sample_count,
                                          int16_t* out_20ms,
                                          Fn&& process_10ms) {
    if (near_20ms == nullptr || out_20ms == nullptr || sample_count != kAecFrameSamples20ms) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "AEC3 20ms processing requires exactly 320 samples");
    }
    core::Status st = process_10ms(near_20ms, out_20ms, kAecSubFrameSamples10ms);
    if (!st.ok()) {
        return st;
    }
    return process_10ms(near_20ms + kAecSubFrameSamples10ms,
                        out_20ms + kAecSubFrameSamples10ms,
                        kAecSubFrameSamples10ms);
}

class IAecEngine {
public:
    virtual ~IAecEngine() = default;

    // Feeds speaker playback reference audio (may be any length; buffered in SPSC ring).
    virtual void pushFarEndReference(const int16_t* samples, std::size_t count) noexcept = 0;

    // Processes one 10ms near-end sub-frame (160 samples @ 16kHz).
    virtual core::Status process10ms(const int16_t* near_10ms,
                                     int16_t* out_clean_10ms,
                                     std::size_t samples) = 0;

    // Convenience wrapper enforcing the 2 x 10ms split contract.
    core::Status process20ms(const int16_t* near_20ms,
                             int16_t* out_clean_20ms,
                             std::size_t samples) {
        return process20msAsTwo10ms(
            near_20ms, samples, out_clean_20ms,
            [this](const int16_t* n, int16_t* o, std::size_t s) {
                return this->process10ms(n, o, s);
            });
    }

    // Requests an immediate echo-state reset on barge-in flush (thread-safe).
    virtual void requestReset() noexcept {}

    // Forces double-talk gate open for `subframes_10ms` (e.g. on hardware DOA wake-word hit).
    virtual void forceDoubleTalkOpen(uint32_t subframes_10ms) noexcept {
        (void)subframes_10ms;
    }

    virtual const char* backendName() const noexcept = 0;
};

/**
 * @brief Default zero-dependency AEC engine for CI and non-AEC3 builds.
 *        Still consumes FarEndReferenceRing and enforces 10ms sub-frame validation.
 */
class PassthroughAecEngine final : public IAecEngine {
public:
    explicit PassthroughAecEngine(std::size_t ref_capacity_samples = 16000U);

    void pushFarEndReference(const int16_t* samples, std::size_t count) noexcept override;
    core::Status process10ms(const int16_t* near_10ms,
                             int16_t* out_clean_10ms,
                             std::size_t samples) override;
    void requestReset() noexcept override { reset_requested_.store(true, std::memory_order_release); }
    const char* backendName() const noexcept override { return "passthrough"; }

    uint64_t subFramesProcessed() const noexcept { return subframes_processed_; }

private:
    FarEndReferenceRing ref_ring_;
    int16_t scratch_ref_[kAecSubFrameSamples10ms] = {};
    std::atomic<bool> reset_requested_{false};
    uint64_t subframes_processed_ = 0;
};

struct EchoGuardConfig {
    // Sliding delay window covering ALSA playback DMA + air travel + R1 UAC (32 * 10ms = 320ms).
    std::size_t delay_window_subframes = 32U;
    // Reverberation tail hold after last active far-end playback sub-frame (28 * 10ms = 280ms).
    uint32_t tail_hold_subframes = 28U;
    // Minimum RMS on far-end playback to consider speaker active.
    float active_far_rms_threshold = 45.0f;
    // Floor echo ceiling while speaker tail is active.
    float min_echo_floor_rms = 120.0f;
    // Initial speaker -> mic acoustic coupling estimate and safety margin.
    float initial_coupling = 0.55f;
    float echo_margin_ratio = 2.0f;
    // Barge-in punch-through requirements (DC / envelope fallback path).
    float min_barge_in_rms = 1600.0f;
    float barge_in_over_echo_ratio = 2.2f;
    // AC delay-aligned 2-tap projection Double-Talk Detector (DTD) & NLP parameters (F23 / #58):
    // Achieves 0 false self-triggers over multi-minute single-talk echo + < 80ms (+6dB) DTD opening.
    float single_talk_lock_coherence = 0.70f;
    float min_dtd_residual_rms = 340.0f;
    float dtd_residual_over_echo_ratio = 1.35f;
    float dtd_unexplained_ratio = 0.58f;
    uint32_t barge_in_confirm_subframes = 3U;   // 3 * 10ms = 30ms (< 80ms / <= 4 20ms frames)
    uint32_t double_talk_hold_subframes = 75U;  // 750ms hold once barge-in confirmed
};

struct EchoGuardStats {
    uint64_t passthrough_subframes = 0;
    uint64_t suppressed_subframes = 0;
    uint64_t double_talk_subframes = 0;
    float estimated_coupling = 0.0f;
    std::size_t locked_delay_samples = 0;
    float last_echo_coherence = 0.0f;
};

/**
 * @brief Zero-dependency C++17 reference-envelope echo suppressor & double-talk gate.
 *        Prevents loudspeaker self-barge-in on MOSS-Live when Sonora AEC3 binary is absent,
 *        while passing user speech 100% unmodified during silence and punching through on
 *        louder close-talk speech or R1 hardware wake-word events.
 */
class EchoGuardAecEngine final : public IAecEngine {
public:
    explicit EchoGuardAecEngine(EchoGuardConfig cfg = {},
                                std::size_t ref_capacity_samples = 16000U);

    void pushFarEndReference(const int16_t* samples, std::size_t count) noexcept override;
    core::Status process10ms(const int16_t* near_10ms,
                             int16_t* out_clean_10ms,
                             std::size_t samples) override;
    void requestReset() noexcept override;
    void forceDoubleTalkOpen(uint32_t subframes_10ms) noexcept override;
    const char* backendName() const noexcept override { return "echo-guard"; }

    EchoGuardStats stats() const noexcept;

private:
    void updateDelayAlignedFilter(float near_ac_rms);

    EchoGuardConfig cfg_;
    FarEndReferenceRing ref_ring_;
    int16_t scratch_ref_[kAecSubFrameSamples10ms] = {};
    std::vector<float> far_rms_history_;
    std::size_t history_cursor_ = 0;
    uint32_t tail_hold_remaining_ = 0;
    uint32_t consecutive_barge_candidates_ = 0;
    uint32_t double_talk_hold_remaining_ = 0;
    float estimated_coupling_ = 0.55f;

    // Sample-accurate 2-tap AC echo predictor & DTD history (40ms window across 320ms max lag)
    std::size_t max_delay_samples_ = 5120U;
    std::vector<float> ref_ac_history_;
    std::vector<float> near_ac_history_;
    bool filter_locked_ = false;
    std::size_t locked_d1_ = 0U;
    std::size_t locked_d2_ = 0U;
    float locked_g1_ = 0.0f;
    float locked_g2_ = 0.0f;
    float echo_env_rms_ = 0.0f;
    float last_coherence_ = 0.0f;

    std::atomic<bool> reset_requested_{false};
    std::atomic<uint32_t> forced_open_request_{0};

    std::atomic<uint64_t> passthrough_subframes_{0};
    std::atomic<uint64_t> suppressed_subframes_{0};
    std::atomic<uint64_t> double_talk_subframes_{0};
    std::atomic<float> published_coupling_{0.55f};
    std::atomic<std::size_t> published_delay_samples_{0};
    std::atomic<float> published_coherence_{0.0f};
};

#ifdef LUMA_HAS_SONORA_AEC3
class SonoraAec3Engine final : public IAecEngine {
public:
    explicit SonoraAec3Engine(std::size_t ref_capacity_samples = 16000U);
    ~SonoraAec3Engine() override;

    SonoraAec3Engine(const SonoraAec3Engine&) = delete;
    SonoraAec3Engine& operator=(const SonoraAec3Engine&) = delete;

    void pushFarEndReference(const int16_t* samples, std::size_t count) noexcept override;
    core::Status process10ms(const int16_t* near_10ms,
                             int16_t* out_clean_10ms,
                             std::size_t samples) override;
    const char* backendName() const noexcept override { return "sonora-aec3"; }

private:
    void* handle_ = nullptr;
    FarEndReferenceRing ref_ring_;
    int16_t scratch_ref_[kAecSubFrameSamples10ms] = {};
};
#endif

struct JitterBufferStats {
    uint64_t packets_pushed = 0;
    uint64_t frames_popped = 0;
    uint64_t late_dropped = 0;
    uint64_t duplicate_dropped = 0;
    uint64_t reordered_packets = 0;
    uint64_t plc_concealed = 0;
    uint64_t plc_frames = 0;  // Alias synced with plc_concealed for telemetry schema
    uint64_t flushes = 0;
    double jitter_p50_ms = 0.0;
    double jitter_p99_ms = 0.0;
    double rfc3550_jitter_ms = 0.0;
    double loss_rate = 0.0;
    std::size_t effective_prefetch_frames = 0;
};

/**
 * @brief Adaptive jitter buffer for 20ms UDP downlink PCM16 frames (F22 / #57).
 *        - Reorders out-of-order seq packets inside [next_expected_seq_, +max_frames_).
 *        - Pitch-matched raised-cosine fade-out PLC across single/short packet drops,
 *          decaying smoothly to zero on long burst losses + 4ms raised-cosine recovery crossfade.
 *        - Tracks sliding-window inter-arrival jitter P50/P99 & loss_rate telemetry and
 *          dynamically adapts effective prefetch depth under high tail jitter.
 *        - Clears queued audio & state in < 20ms on barge-in flush.
 */
class AdaptiveJitterBuffer final {
public:
    explicit AdaptiveJitterBuffer(std::size_t target_prefetch_frames = 2U,
                                  std::size_t max_frames = 16U,
                                  std::size_t plc_fade_frames = 3U,
                                  std::size_t max_plc_burst_frames = 16U);

    void push(uint32_t seq, std::vector<int16_t> pcm_frame);
    void push(uint32_t seq, std::vector<int16_t> pcm_frame, double arrival_time_ms);

    // Pops the next ordered frame into `out` (cosine-faded PLC frame if missing).
    // Returns false if still pre-buffering or idle after burst ceiling / flush.
    bool popNext(std::vector<int16_t>& out, std::size_t expected_samples = kAecFrameSamples20ms);

    // Immediately clears all buffered frames and PLC waveform history (barge-in / emergency stop).
    std::size_t flush();

    std::size_t bufferedFrames() const;
    std::size_t effectivePrefetchFrames() const;
    JitterBufferStats stats() const;
    std::string formatTelemetryJson(core::SteadyMs timestamp_ms) const;

private:
    void synthesizePlcFrameLocked(std::vector<int16_t>& out, std::size_t sample_count);
    void applyRecoveryCrossfadeLocked(std::vector<int16_t>& frame);
    void recordGoodFrameHistoryLocked(const std::vector<int16_t>& frame);
    std::size_t estimatePitchPeriodLocked() const noexcept;
    void updateJitterMetricsLocked(uint32_t seq, double arrival_time_ms);

    std::size_t base_prefetch_frames_;
    std::size_t effective_prefetch_frames_;
    std::size_t max_frames_;
    std::size_t plc_fade_frames_;
    std::size_t max_plc_burst_frames_;

    mutable std::mutex mu_;
    bool primed_ = false;
    bool has_highest_seq_ = false;
    uint32_t highest_pushed_seq_ = 0;
    uint32_t next_expected_seq_ = 0;
    std::map<uint32_t, std::vector<int16_t>> frames_;

    // Cosine PLC & recovery crossfade state
    std::vector<int16_t> history_pcm_;
    std::vector<float> plc_loop_buf_;
    int16_t last_output_sample_ = 0;
    int16_t last_output_slope_ = 0;
    std::size_t consecutive_plc_frames_ = 0;
    std::size_t cached_pitch_period_ = 64U;

    // Inter-arrival jitter tracking (nominal 20ms packet cadence)
    bool has_prev_arrival_ = false;
    uint32_t prev_arrival_seq_ = 0;
    double prev_arrival_ms_ = 0.0;
    double rfc3550_jitter_ms_ = 0.0;
    std::deque<double> jitter_window_ms_;

    JitterBufferStats stats_{};
};

}  // namespace luma::perception
