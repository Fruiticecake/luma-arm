#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::hal {

enum class AudioDirection : uint8_t {
    kCapture = 0,
    kPlayback = 1,
};

enum class CaptureMicSource : uint8_t {
    kMainMicLeft = 0,      // ES8388 onboard main mic wired to Left channel (ch 0)
    kHeadsetMicRight = 1,  // 3.5mm TRRS headset mic wired to Right channel (ch 1)
};

constexpr uint16_t captureChannelIndex(CaptureMicSource source) noexcept {
    return source == CaptureMicSource::kHeadsetMicRight ? uint16_t{1} : uint16_t{0};
}

struct AudioDiagnostics {
    uint64_t i2c_fix_count = 0;
    uint64_t i2c_retry_count = 0;
    uint64_t dead_adc_recovery_count = 0;
    CaptureMicSource active_mic_source = CaptureMicSource::kMainMicLeft;
};

struct AudioConfig {
    std::string device_name = "hw:CARD=rockchipes8388,DEV=0";
    AudioDirection direction = AudioDirection::kPlayback;
    CaptureMicSource capture_mic_source = CaptureMicSource::kMainMicLeft;
    uint32_t sample_rate_hz = 48000;
    uint16_t channels = 2;
    uint16_t bits_per_sample = 16;
    uint32_t period_frames = 960;   // 20ms @ 48kHz
    uint32_t buffer_frames = 3840;  // 80ms @ 48kHz

    // ISS-009: Linux 6.1 ES8323 驱动在 hw_params 后会将 ES8388 寄存器 0x17 误置为 0x1c,
    // 导致 16-bit I2S 倍频失真噪音; 播音 prepare 后补写 0x17=0x18 恢复标准 16-bit I2S。
    bool enable_es8388_i2c_fix = true;
    std::string es8388_i2c_dev = "/dev/i2c-7";
    uint8_t es8388_i2c_addr = 0x11;
};

/**
 * @brief Hardware-agnostic PCM audio device abstraction (shared by TTS playback and KWS capture).
 */
class IAudioDevice {
public:
    virtual ~IAudioDevice() = default;

    virtual core::Status open(const AudioConfig& cfg) = 0;
    virtual void close() noexcept = 0;
    virtual bool isOpen() const noexcept = 0;

    virtual core::Status readFrames(int16_t* pcm_out,
                                    std::size_t max_frames,
                                    uint32_t timeout_ms,
                                    std::size_t& out_frames) = 0;

    virtual core::Status writeFrames(const int16_t* pcm_in,
                                     std::size_t num_frames,
                                     uint32_t timeout_ms,
                                     std::size_t& out_frames) = 0;

    virtual core::Status drain() = 0;
    virtual core::Status drop() = 0;

    virtual core::Status queryHardwareDoa(float& out_angle_deg) {
        (void)out_angle_deg;
        return core::Status::Error(core::ErrorCode::kNotSupported, "no hardware DOA");
    }

    virtual const AudioConfig& config() const noexcept = 0;

    virtual AudioDiagnostics diagnostics() const noexcept { return AudioDiagnostics{}; }
};

/**
 * @brief Thread-safe in-memory audio device for unit tests and WSL offline simulation.
 */
class MockAudioDevice final : public IAudioDevice {
public:
    explicit MockAudioDevice(uint32_t simulated_chunk_delay_ms = 0) noexcept
        : simulated_chunk_delay_ms_(simulated_chunk_delay_ms) {}

    core::Status open(const AudioConfig& cfg) override;
    void close() noexcept override;
    bool isOpen() const noexcept override;

    core::Status readFrames(int16_t* pcm_out,
                            std::size_t max_frames,
                            uint32_t timeout_ms,
                            std::size_t& out_frames) override;

    core::Status writeFrames(const int16_t* pcm_in,
                             std::size_t num_frames,
                             uint32_t timeout_ms,
                             std::size_t& out_frames) override;

    core::Status drain() override;
    core::Status drop() override;

    const AudioConfig& config() const noexcept override { return cfg_; }
    AudioDiagnostics diagnostics() const noexcept override;

    void setSimulatedChunkDelayMs(uint32_t delay_ms) noexcept;
    void setCaptureData(std::vector<int16_t> interleaved_pcm);
    void setDiagnosticsCounters(uint64_t i2c_fix, uint64_t i2c_retry, uint64_t dead_adc) noexcept;
    std::vector<int16_t> writtenSamples() const;
    uint64_t writtenFramesTotal() const noexcept;
    uint64_t openCount() const noexcept;
    uint64_t closeCount() const noexcept;
    uint64_t drainCount() const noexcept;
    uint64_t dropCount() const noexcept;
    void clearRecordedPlayback();

private:
    AudioConfig cfg_{};
    mutable std::mutex mu_;
    std::condition_variable cv_;
    bool open_ = false;
    bool drop_epoch_active_ = false;
    uint64_t drop_epoch_ = 0;
    uint32_t simulated_chunk_delay_ms_ = 0;
    std::vector<int16_t> capture_buf_;
    std::size_t capture_offset_ = 0;
    std::vector<int16_t> playback_buf_;
    std::atomic<uint64_t> written_frames_{0};
    std::atomic<uint64_t> open_count_{0};
    std::atomic<uint64_t> close_count_{0};
    std::atomic<uint64_t> drain_count_{0};
    std::atomic<uint64_t> drop_count_{0};
    std::atomic<uint64_t> i2c_fix_count_{0};
    std::atomic<uint64_t> i2c_retry_count_{0};
    std::atomic<uint64_t> dead_adc_recovery_count_{0};
    std::atomic<uint8_t> active_mic_source_{
        static_cast<uint8_t>(CaptureMicSource::kMainMicLeft)};
};

#ifdef LUMA_HAS_ALSA
/**
 * @brief Linux ALSA PCM audio device with automatic RK3588 ES8388 0x17=0x18 I2S format calibration.
 */
class AlsaAudioDevice final : public IAudioDevice {
public:
    AlsaAudioDevice() = default;
    ~AlsaAudioDevice() override;

    AlsaAudioDevice(const AlsaAudioDevice&) = delete;
    AlsaAudioDevice& operator=(const AlsaAudioDevice&) = delete;

    core::Status open(const AudioConfig& cfg) override;
    void close() noexcept override;
    bool isOpen() const noexcept override;

    core::Status readFrames(int16_t* pcm_out,
                            std::size_t max_frames,
                            uint32_t timeout_ms,
                            std::size_t& out_frames) override;

    core::Status writeFrames(const int16_t* pcm_in,
                             std::size_t num_frames,
                             uint32_t timeout_ms,
                             std::size_t& out_frames) override;

    core::Status drain() override;
    core::Status drop() override;

    const AudioConfig& config() const noexcept override { return cfg_; }
    AudioDiagnostics diagnostics() const noexcept override;

    uint64_t i2cFixCount() const noexcept {
        return i2c_fix_count_.load(std::memory_order_acquire);
    }

private:
    core::Status applyEs8388I2cFix() noexcept;

    struct Impl;
    Impl* impl_ = nullptr;
    AudioConfig cfg_{};
    std::atomic<bool> open_{false};
    std::atomic<uint64_t> i2c_fix_count_{0};
    std::atomic<uint64_t> i2c_retry_count_{0};
    std::atomic<uint64_t> dead_adc_recovery_count_{0};
    std::atomic<uint8_t> active_mic_source_{
        static_cast<uint8_t>(CaptureMicSource::kMainMicLeft)};
};
#endif

}  // namespace luma::hal
