#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/core/udp_audio_protocol.hpp"
#include "luma/perception/aec_engine.hpp"
#include "luma/perception/kws_engine.hpp"

namespace luma::perception {

struct SimNearEndInjectorStats {
    uint64_t packets_ingested = 0;
    uint64_t frames_enqueued = 0;
    uint64_t frames_popped = 0;
    uint64_t frames_dropped_overflow = 0;
    uint64_t kws_triggers = 0;
};

struct SimNearEndFrameResult {
    core::Status aec_status = core::Status::Ok();
    float near_rms = 0.0f;
    float clean_rms = 0.0f;
    bool kws_triggered = false;
    std::string keyword;
    float kws_score = 0.0f;
    AudioCommandKind command_kind = AudioCommandKind::kUnknown;
};

/**
 * @brief Silent 0 dB memory near-end PCM16 (`16kHz`, `20ms` = `320` samples) injection buffer
 *        and processor for `:17448` (`kUdpAudioFlagSimNearEndInject`).
 *
 * Allows injecting simulated near-end microphone audio (e.g. `"停下来"`, `"你好露玛"`, or
 * double-talk speech) directly into `SherpaKwsEngine` (`IKwsEngine`) and `EchoGuardAecEngine`
 * (`IAecEngine`) without opening any physical ALSA capture or loudspeaker device.
 */
class SimNearEndAudioInjector final {
public:
    explicit SimNearEndAudioInjector(std::size_t max_queued_frames = 512U);

    SimNearEndAudioInjector(const SimNearEndAudioInjector&) = delete;
    SimNearEndAudioInjector& operator=(const SimNearEndAudioInjector&) = delete;

    /**
     * @brief Inspect a raw `:17448` LUAU UDP packet; if `kUdpAudioFlagSimNearEndInject` is set,
     *        decode its S16LE payload into 20ms (320-sample) near-end frames and enqueue them.
     * @return true if packet carried `kUdpAudioFlagSimNearEndInject` and was consumed here.
     */
    bool tryIngestUdpPacket(const uint8_t* packet,
                            std::size_t packet_len,
                            core::UdpAudioFrameHeader* out_hdr = nullptr);

    /**
     * @brief Enqueue already-decoded little-endian S16LE payload bytes from a LUAU packet.
     */
    std::size_t ingestPayloadBytes(const uint8_t* payload, std::size_t payload_bytes);

    /**
     * @brief Enqueue raw 16kHz mono PCM16 samples directly (sliced into 320-sample 20ms frames).
     */
    std::size_t pushSamples(const int16_t* samples, std::size_t sample_count);

    /**
     * @brief Pop the next 20ms (320-sample) simulated near-end frame if available.
     */
    bool popFrame20ms(std::vector<int16_t>& out_near_320);

    /**
     * @brief Run one 20ms (320-sample) near-end frame through optional `IKwsEngine` (with
     *        adaptive non-clipping float normalization) and `IAecEngine` (2 x 10ms split).
     */
    SimNearEndFrameResult processFrame20ms(const int16_t* near_320,
                                           IAecEngine& aec,
                                           IKwsEngine* kws,
                                           float kws_gain,
                                           std::vector<int16_t>& out_clean_320);

    std::size_t queuedFrames() const noexcept;
    void clear() noexcept;
    SimNearEndInjectorStats stats() const noexcept;

private:
    std::size_t enqueueFrameLocked(std::vector<int16_t> frame);

    std::size_t max_queued_frames_ = 512U;
    mutable std::mutex mu_;
    std::deque<std::vector<int16_t>> queue_;
    SimNearEndInjectorStats stats_{};
};

}  // namespace luma::perception
