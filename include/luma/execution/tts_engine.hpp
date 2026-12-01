#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/hal/audio_device.hpp"

namespace luma::execution {

struct SynthesizedAudio {
    uint32_t sample_rate_hz = 0;
    std::vector<float> mono_samples;  // Normalized [-1.0, +1.0]
};

/**
 * @brief Offline or fallback text-to-speech synthesis interface.
 */
class ITtsEngine {
public:
    virtual ~ITtsEngine() = default;

    virtual core::Status synthesize(const std::string& text, SynthesizedAudio& out_audio) = 0;
    virtual bool isReady() const noexcept = 0;
};

/**
 * @brief Normalize Chinese-English mixed TTS text (e.g., map "Luma" -> "露玛" in CJK context)
 *        to prevent VITS MeloTTS from collapsing mixed-tone clauses into silence.
 */
std::string normalizeTtsTextForZhEn(const std::string& text);

/**
 * @brief Resample mono float PCM [-1, 1] into stereo interleaved S16_LE with fade and lead-in pad.
 */
void resampleMonoFloatToStereoS16(const std::vector<float>& mono_in,
                                  uint32_t in_rate,
                                  uint32_t out_rate,
                                  float gain,
                                  uint32_t fade_ms,
                                  uint32_t lead_in_silence_ms,
                                  std::vector<int16_t>& out_interleaved);

/**
 * @brief Lightweight fallback engine producing a gentle C-major chime when no neural model is loaded.
 */
class ToneFallbackTtsEngine final : public ITtsEngine {
public:
    explicit ToneFallbackTtsEngine(uint32_t sample_rate_hz = 16000) noexcept
        : sample_rate_hz_(sample_rate_hz) {}

    core::Status synthesize(const std::string& text, SynthesizedAudio& out_audio) override;
    bool isReady() const noexcept override { return sample_rate_hz_ > 0; }

private:
    uint32_t sample_rate_hz_;
};

struct AsyncTtsConfig {
    hal::AudioConfig audio_cfg{};
    std::size_t max_queue_size = 4;
    float gain = 0.55f;
    uint32_t fade_ms = 10;
    uint32_t lead_in_silence_ms = 120;
    int64_t speaking_tail_hold_ms = 250;
    bool close_when_idle = true;
};

struct TtsStats {
    uint64_t enqueued_count = 0;
    uint64_t dropped_oldest_count = 0;
    uint64_t spoken_count = 0;
    uint64_t interrupted_count = 0;
    uint64_t synth_errors = 0;
    uint64_t audio_errors = 0;
    int64_t last_synth_ms = 0;
    int64_t last_audio_duration_ms = 0;
};

/**
 * @brief Non-blocking asynchronous TTS speaker with Drop-Oldest queue, <20ms barge-in cancel,
 *        and half-duplex speaking/cooling window state for Stage 3 KWS anti-self-excitation.
 */
class AsyncTtsSpeaker final {
public:
    AsyncTtsSpeaker(std::shared_ptr<ITtsEngine> engine,
                    std::shared_ptr<hal::IAudioDevice> audio_dev,
                    AsyncTtsConfig cfg = {});
    ~AsyncTtsSpeaker();

    AsyncTtsSpeaker(const AsyncTtsSpeaker&) = delete;
    AsyncTtsSpeaker& operator=(const AsyncTtsSpeaker&) = delete;

    core::Status start();
    void stop() noexcept;

    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

    // Non-blocking enqueue (microseconds). If interrupt_current=true, clears queued items and
    // cancels active playback before speaking the new text.
    core::Status enqueue(const std::string& text, bool interrupt_current = false);

    // Preempt current playback and clear pending queue.
    void cancelCurrent() noexcept;

    bool isSpeaking() const noexcept { return speaking_.load(std::memory_order_acquire); }
    bool isSpeakingOrCooling(core::SteadyMs now_ms = core::steadyNowMs()) const noexcept;

    std::size_t pendingQueueSize() const;
    TtsStats stats() const;

private:
    struct PendingUtterance {
        std::string text;
        uint64_t generation = 0;
    };

    void workerLoop();
    void playPcmInterruptible(const std::vector<int16_t>& stereo_pcm, uint64_t active_gen);

    std::shared_ptr<ITtsEngine> engine_;
    std::shared_ptr<hal::IAudioDevice> audio_dev_;
    AsyncTtsConfig cfg_;

    mutable std::mutex mu_;
    std::condition_variable cv_;
    std::deque<PendingUtterance> queue_;
    std::thread worker_;

    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> speaking_{false};
    std::atomic<uint64_t> generation_{1};
    std::atomic<core::SteadyMs> last_speak_end_ms_{-1};

    mutable std::mutex stats_mu_;
    TtsStats stats_{};
};

}  // namespace luma::execution
