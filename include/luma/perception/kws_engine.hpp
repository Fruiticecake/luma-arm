#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/hal/audio_device.hpp"

namespace luma::perception {

enum class AudioCommandKind : uint8_t {
    kUnknown = 0,
    kWake = 1,
    kStop = 2,
    kResume = 3,
    kTidyDesk = 4,
};

const char* audioCommandKindName(AudioCommandKind kind) noexcept;

/**
 * @brief Classify recognized keyword UTF-8 text into a control command.
 *        Safety-critical stop keywords take precedence over wake/resume keywords.
 */
AudioCommandKind classifyAudioKeyword(const std::string& keyword) noexcept;

struct AudioEvent {
    core::SteadyMs timestamp_ms = 0;
    bool wake_triggered = false;
    float wake_score = 0.0f;
    float doa_angle_deg = 0.0f;
    bool doa_valid = false;
    float rms_dbfs = -96.0f;
    std::string keyword;
    AudioCommandKind command_kind = AudioCommandKind::kUnknown;
};

struct PcmDownsampleState {
    float dc_prev_in = 0.0f;
    float dc_prev_out = 0.0f;
};

/**
 * @brief Extract a single channel from interleaved S16_LE PCM, apply optional DC blocker and gain,
 *        and resample to mono float [-1.0, +1.0] (using boxcar anti-alias decimation for integer ratios).
 *        Reuses out_mono's existing capacity to avoid hot-path heap allocations.
 */
void extractChannelAndResampleToMonoFloat(const int16_t* interleaved_pcm,
                                          std::size_t num_frames,
                                          uint16_t channels,
                                          uint16_t channel_index,
                                          uint32_t in_rate_hz,
                                          uint32_t out_rate_hz,
                                          float input_gain,
                                          bool enable_dc_block,
                                          PcmDownsampleState& state,
                                          std::vector<float>& out_mono,
                                          float* out_rms_dbfs = nullptr);

/**
 * @brief Hardware-agnostic streaming keyword spotting (KWS) interface.
 */
class IKwsEngine {
public:
    virtual ~IKwsEngine() = default;

    virtual bool isReady() const noexcept = 0;
    virtual uint32_t sampleRateHz() const noexcept = 0;
    virtual bool feedAudio(const float* samples,
                           std::size_t num_samples,
                           std::string& out_keyword,
                           float& out_score) = 0;
    virtual void reset() noexcept = 0;
};

struct AudioFrontEndConfig {
    hal::AudioConfig audio_cfg{};
    uint16_t capture_channel_index = 0;  // ES8388 onboard mic is wired to Left channel (0)
    uint32_t kws_sample_rate_hz = 16000;
    float input_gain = 1.0f;
    bool enable_dc_block = true;
    int64_t startup_discard_ms = 250;
    int64_t trigger_cooldown_ms = 1200;
    int64_t stop_cooldown_ms = 500;
    uint32_t read_timeout_ms = 100;
    uint32_t xrun_backoff_ms = 10;
    bool enable_half_duplex_gate = true;

    AudioFrontEndConfig() {
        audio_cfg.direction = hal::AudioDirection::kCapture;
        audio_cfg.sample_rate_hz = 48000;
        audio_cfg.channels = 2;
        audio_cfg.bits_per_sample = 16;
        audio_cfg.period_frames = 960;
        audio_cfg.buffer_frames = 3840;
        audio_cfg.enable_es8388_i2c_fix = false;
    }
};

struct AudioFrontEndStats {
    uint64_t frames_captured = 0;
    uint64_t frames_discarded_startup = 0;
    uint64_t frames_gated_half_duplex = 0;
    uint64_t gate_transitions = 0;
    uint64_t kws_chunks_fed = 0;
    uint64_t kws_triggers = 0;
    uint64_t kws_cooldown_suppressed = 0;
    uint64_t xrun_recoveries = 0;
    uint64_t hal_i2c_fix_count = 0;
    uint64_t hal_i2c_retry_count = 0;
    uint64_t hal_dead_adc_recoveries = 0;
    hal::CaptureMicSource active_mic_source = hal::CaptureMicSource::kMainMicLeft;
    float last_rms_dbfs = -96.0f;
    float peak_rms_dbfs = -96.0f;
};

/**
 * @brief Isolated capture thread reading PCM frames continuously, enforcing half-duplex
 *        anti-self-excitation gating via an injected MuteGateFn, and running streaming KWS.
 */
class AudioFrontEnd final {
public:
    using MuteGateFn = std::function<bool(core::SteadyMs)>;
    using ClockFn = std::function<core::SteadyMs()>;
    using AudioEventCallback = std::function<void(const AudioEvent&)>;

    AudioFrontEnd(std::shared_ptr<hal::IAudioDevice> audio_dev,
                  std::shared_ptr<IKwsEngine> kws_engine,
                  AudioFrontEndConfig cfg = {},
                  ClockFn clock_fn = {});
    ~AudioFrontEnd();

    AudioFrontEnd(const AudioFrontEnd&) = delete;
    AudioFrontEnd& operator=(const AudioFrontEnd&) = delete;

    // Must be called before start(); returns Error if already running.
    core::Status setMuteGate(MuteGateFn gate_fn);

    // Must be called before start(); switches ES8388 onboard (Left) vs headset (Right) capture routing.
    core::Status setCaptureMicSource(hal::CaptureMicSource source);

    core::Status start(AudioEventCallback event_cb);
    void stop() noexcept;

    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    bool isHealthy() const noexcept { return healthy_.load(std::memory_order_acquire); }
    bool isMutedByGate() const noexcept { return muted_by_gate_.load(std::memory_order_acquire); }
    hal::AudioDiagnostics deviceDiagnostics() const noexcept;
    AudioFrontEndStats stats() const;
    void resetPeakRms() noexcept;

private:
    core::SteadyMs nowMs() const;
    void captureLoop();

    std::shared_ptr<hal::IAudioDevice> audio_dev_;
    std::shared_ptr<IKwsEngine> kws_engine_;
    AudioFrontEndConfig cfg_;
    ClockFn clock_fn_;

    mutable std::mutex cb_mu_;
    MuteGateFn mute_gate_;
    AudioEventCallback event_cb_;

    std::thread capture_thread_;
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> healthy_{false};
    std::atomic<bool> muted_by_gate_{false};

    mutable std::mutex stats_mu_;
    AudioFrontEndStats stats_{};
};

}  // namespace luma::perception
