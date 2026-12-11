#include "luma/hal/audio_device.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <thread>

namespace luma::hal {

core::Status MockAudioDevice::open(const AudioConfig& cfg) {
    if (cfg.sample_rate_hz == 0 || cfg.channels == 0 || cfg.bits_per_sample != 16) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid MockAudioDevice config");
    }
    std::lock_guard<std::mutex> lock(mu_);
    cfg_ = cfg;
    open_ = true;
    drop_epoch_active_ = false;
    active_mic_source_.store(static_cast<uint8_t>(cfg.capture_mic_source),
                             std::memory_order_release);
    open_count_.fetch_add(1, std::memory_order_relaxed);
    return core::Status::Ok();
}

void MockAudioDevice::close() noexcept {
    {
        std::lock_guard<std::mutex> lock(mu_);
        open_ = false;
        ++drop_epoch_;
        drop_epoch_active_ = true;
        close_count_.fetch_add(1, std::memory_order_relaxed);
    }
    cv_.notify_all();
}

bool MockAudioDevice::isOpen() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return open_;
}

core::Status MockAudioDevice::readFrames(int16_t* pcm_out,
                                         std::size_t max_frames,
                                         uint32_t timeout_ms,
                                         std::size_t& out_frames) {
    out_frames = 0;
    if (pcm_out == nullptr || max_frames == 0) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid read buffer");
    }

    uint32_t delay_ms = 0;
    uint64_t my_epoch = 0;
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!open_) {
            return core::Status::Error(core::ErrorCode::kNotConnected, "audio device not open");
        }
        delay_ms = simulated_chunk_delay_ms_;
        my_epoch = drop_epoch_;
    }

    if (delay_ms > 0) {
        std::unique_lock<std::mutex> lock(mu_);
        const auto wait_ms = std::min<uint32_t>(delay_ms, timeout_ms > 0 ? timeout_ms : delay_ms);
        cv_.wait_for(lock, std::chrono::milliseconds(wait_ms), [&]() {
            return !open_ || drop_epoch_ != my_epoch;
        });
        if (!open_ || drop_epoch_ != my_epoch) {
            return core::Status::Error(core::ErrorCode::kCancelled, "audio read dropped");
        }
    }

    std::lock_guard<std::mutex> lock(mu_);
    if (!open_) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "audio device closed");
    }
    const std::size_t ch = static_cast<std::size_t>(cfg_.channels);
    const std::size_t avail_samples =
        (capture_offset_ < capture_buf_.size()) ? (capture_buf_.size() - capture_offset_) : 0;
    const std::size_t avail_frames = avail_samples / ch;
    const std::size_t frames_to_copy = std::min(max_frames, avail_frames);
    if (frames_to_copy == 0) {
        return core::Status::Error(core::ErrorCode::kTimeout, "no mock capture frames available");
    }
    std::memcpy(pcm_out, capture_buf_.data() + capture_offset_,
                frames_to_copy * ch * sizeof(int16_t));
    capture_offset_ += frames_to_copy * ch;
    out_frames = frames_to_copy;
    return core::Status::Ok();
}

core::Status MockAudioDevice::writeFrames(const int16_t* pcm_in,
                                          std::size_t num_frames,
                                          uint32_t timeout_ms,
                                          std::size_t& out_frames) {
    (void)timeout_ms;
    out_frames = 0;
    if (pcm_in == nullptr || num_frames == 0) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid write buffer");
    }

    uint32_t delay_ms = 0;
    uint64_t my_epoch = 0;
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!open_) {
            return core::Status::Error(core::ErrorCode::kNotConnected, "audio device not open");
        }
        delay_ms = simulated_chunk_delay_ms_;
        my_epoch = drop_epoch_;
    }

    if (delay_ms > 0) {
        std::unique_lock<std::mutex> lock(mu_);
        cv_.wait_for(lock, std::chrono::milliseconds(delay_ms), [&]() {
            return !open_ || drop_epoch_ != my_epoch;
        });
        if (!open_ || drop_epoch_ != my_epoch) {
            return core::Status::Error(core::ErrorCode::kCancelled, "audio write dropped");
        }
    }

    std::lock_guard<std::mutex> lock(mu_);
    if (!open_) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "audio device closed");
    }
    if (drop_epoch_ != my_epoch) {
        return core::Status::Error(core::ErrorCode::kCancelled, "audio write dropped");
    }
    const std::size_t sample_count = num_frames * static_cast<std::size_t>(cfg_.channels);
    playback_buf_.insert(playback_buf_.end(), pcm_in, pcm_in + sample_count);
    written_frames_.fetch_add(num_frames, std::memory_order_relaxed);
    out_frames = num_frames;
    return core::Status::Ok();
}

core::Status MockAudioDevice::drain() {
    std::lock_guard<std::mutex> lock(mu_);
    if (!open_) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "audio device not open");
    }
    drain_count_.fetch_add(1, std::memory_order_relaxed);
    return core::Status::Ok();
}

core::Status MockAudioDevice::drop() {
    {
        std::lock_guard<std::mutex> lock(mu_);
        ++drop_epoch_;
        drop_epoch_active_ = true;
        drop_count_.fetch_add(1, std::memory_order_relaxed);
    }
    cv_.notify_all();
    return core::Status::Ok();
}

void MockAudioDevice::setSimulatedChunkDelayMs(uint32_t delay_ms) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    simulated_chunk_delay_ms_ = delay_ms;
}

void MockAudioDevice::setCaptureData(std::vector<int16_t> interleaved_pcm) {
    std::lock_guard<std::mutex> lock(mu_);
    capture_buf_ = std::move(interleaved_pcm);
    capture_offset_ = 0;
}

std::vector<int16_t> MockAudioDevice::writtenSamples() const {
    std::lock_guard<std::mutex> lock(mu_);
    return playback_buf_;
}

uint64_t MockAudioDevice::writtenFramesTotal() const noexcept {
    return written_frames_.load(std::memory_order_relaxed);
}

uint64_t MockAudioDevice::openCount() const noexcept {
    return open_count_.load(std::memory_order_relaxed);
}

uint64_t MockAudioDevice::closeCount() const noexcept {
    return close_count_.load(std::memory_order_relaxed);
}

uint64_t MockAudioDevice::drainCount() const noexcept {
    return drain_count_.load(std::memory_order_relaxed);
}

uint64_t MockAudioDevice::dropCount() const noexcept {
    return drop_count_.load(std::memory_order_relaxed);
}

void MockAudioDevice::clearRecordedPlayback() {
    std::lock_guard<std::mutex> lock(mu_);
    playback_buf_.clear();
    written_frames_.store(0, std::memory_order_relaxed);
}

void MockAudioDevice::setDiagnosticsCounters(uint64_t i2c_fix,
                                             uint64_t i2c_retry,
                                             uint64_t dead_adc) noexcept {
    i2c_fix_count_.store(i2c_fix, std::memory_order_release);
    i2c_retry_count_.store(i2c_retry, std::memory_order_release);
    dead_adc_recovery_count_.store(dead_adc, std::memory_order_release);
}

AudioDiagnostics MockAudioDevice::diagnostics() const noexcept {
    AudioDiagnostics diag{};
    diag.i2c_fix_count = i2c_fix_count_.load(std::memory_order_acquire);
    diag.i2c_retry_count = i2c_retry_count_.load(std::memory_order_acquire);
    diag.dead_adc_recovery_count = dead_adc_recovery_count_.load(std::memory_order_acquire);
    diag.active_mic_source =
        static_cast<CaptureMicSource>(active_mic_source_.load(std::memory_order_acquire));
    return diag;
}

}  // namespace luma::hal
