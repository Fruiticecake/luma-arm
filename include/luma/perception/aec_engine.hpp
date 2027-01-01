#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <mutex>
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
    const char* backendName() const noexcept override { return "passthrough"; }

    uint64_t subFramesProcessed() const noexcept { return subframes_processed_; }

private:
    FarEndReferenceRing ref_ring_;
    int16_t scratch_ref_[kAecSubFrameSamples10ms] = {};
    uint64_t subframes_processed_ = 0;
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
    uint64_t plc_concealed = 0;
    uint64_t flushes = 0;
};

/**
 * @brief Lightweight adaptive jitter buffer for 20ms UDP downlink PCM frames.
 *        Reorders out-of-order seq packets, outputs zero-PCM on packet loss,
 *        and clears queued audio instantly on barge-in flush.
 */
class AdaptiveJitterBuffer final {
public:
    explicit AdaptiveJitterBuffer(std::size_t target_prefetch_frames = 2U,
                                  std::size_t max_frames = 16U);

    void push(uint32_t seq, std::vector<int16_t> pcm_frame);

    // Pops the next ordered frame into `out` (zero-padded PLC frame if missing).
    // Returns false if still pre-buffering.
    bool popNext(std::vector<int16_t>& out, std::size_t expected_samples = kAecFrameSamples20ms);

    // Immediately clears all buffered frames (barge-in / emergency stop).
    std::size_t flush();

    std::size_t bufferedFrames() const;
    JitterBufferStats stats() const;

private:
    std::size_t target_prefetch_frames_;
    std::size_t max_frames_;
    mutable std::mutex mu_;
    bool primed_ = false;
    uint32_t next_expected_seq_ = 0;
    std::map<uint32_t, std::vector<int16_t>> frames_;
    JitterBufferStats stats_{};
};

}  // namespace luma::perception
