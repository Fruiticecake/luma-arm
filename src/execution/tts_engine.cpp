#include "luma/execution/tts_engine.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <utility>

namespace luma::execution {

namespace {
constexpr double kTwoPi = 6.28318530717958647692;

bool containsCjkUtf8(const std::string& text) noexcept {
    for (unsigned char c : text) {
        if (c >= 0xE0U) {
            return true;
        }
    }
    return false;
}

bool isAsciiAlpha(char c) noexcept {
    return std::isalpha(static_cast<unsigned char>(c)) != 0;
}

bool equalsIgnoreCase4(const std::string& s, std::size_t pos, const char* target4) noexcept {
    if (pos + 4 > s.size()) {
        return false;
    }
    for (std::size_t k = 0; k < 4; ++k) {
        if (std::tolower(static_cast<unsigned char>(s[pos + k])) !=
            std::tolower(static_cast<unsigned char>(target4[k]))) {
            return false;
        }
    }
    return true;
}
}  // namespace

std::string normalizeTtsTextForZhEn(const std::string& text) {
    if (text.empty() || !containsCjkUtf8(text)) {
        return text;
    }

    std::string out;
    out.reserve(text.size() + 16U);
    for (std::size_t i = 0; i < text.size();) {
        const bool left_ok = (i == 0) || !isAsciiAlpha(text[i - 1]);
        const bool right_ok = (i + 4 >= text.size()) || !isAsciiAlpha(text[i + 4]);
        if (left_ok && right_ok && equalsIgnoreCase4(text, i, "luma")) {
            if (!out.empty() && out.back() == ' ') {
                out.pop_back();
            }
            out += "露玛";
            i += 4;
            if (i < text.size() && text[i] == ' ' && (i + 1 < text.size()) &&
                static_cast<unsigned char>(text[i + 1]) >= 0x80U) {
                ++i;
            }
            continue;
        }
        out.push_back(text[i]);
        ++i;
    }
    return out;
}

void resampleMonoFloatToStereoS16(const std::vector<float>& mono_in,
                                  uint32_t in_rate,
                                  uint32_t out_rate,
                                  float gain,
                                  uint32_t fade_ms,
                                  uint32_t lead_in_silence_ms,
                                  std::vector<int16_t>& out_interleaved) {
    out_interleaved.clear();
    if (mono_in.empty() || in_rate == 0 || out_rate == 0 || gain <= 0.0f) {
        return;
    }

    const std::size_t lead_frames = static_cast<std::size_t>(
        (static_cast<uint64_t>(out_rate) * static_cast<uint64_t>(lead_in_silence_ms)) / 1000ULL);
    const double ratio = static_cast<double>(out_rate) / static_cast<double>(in_rate);
    const std::size_t speech_frames = std::max<std::size_t>(
        1, static_cast<std::size_t>(std::llround(static_cast<double>(mono_in.size()) * ratio)));

    out_interleaved.assign((lead_frames + speech_frames) * 2U, 0);

    const std::size_t max_fade = static_cast<std::size_t>(
        (static_cast<uint64_t>(out_rate) * static_cast<uint64_t>(fade_ms)) / 1000ULL);
    const std::size_t fade_frames = std::min(speech_frames / 2U, max_fade);
    const double inv_ratio = static_cast<double>(in_rate) / static_cast<double>(out_rate);

    for (std::size_t i = 0; i < speech_frames; ++i) {
        const double src_pos = static_cast<double>(i) * inv_ratio;
        const std::size_t idx0 =
            std::min<std::size_t>(static_cast<std::size_t>(src_pos), mono_in.size() - 1);
        const std::size_t idx1 = std::min<std::size_t>(idx0 + 1, mono_in.size() - 1);
        const float frac = static_cast<float>(src_pos - static_cast<double>(idx0));
        float sample = (1.0f - frac) * mono_in[idx0] + frac * mono_in[idx1];

        if (fade_frames > 0) {
            if (i < fade_frames) {
                sample *= static_cast<float>(i) / static_cast<float>(fade_frames);
            } else if (i >= speech_frames - fade_frames) {
                const std::size_t rem = speech_frames - 1U - i;
                sample *= static_cast<float>(rem) / static_cast<float>(fade_frames);
            }
        }

        const float scaled = std::clamp(sample * gain * 32767.0f, -32767.0f, 32767.0f);
        const auto s16 = static_cast<int16_t>(std::lround(scaled));
        const std::size_t out_idx = (lead_frames + i) * 2U;
        out_interleaved[out_idx] = s16;
        out_interleaved[out_idx + 1U] = s16;
    }
}

core::Status ToneFallbackTtsEngine::synthesize(const std::string& text,
                                               SynthesizedAudio& out_audio) {
    if (text.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty tts text");
    }
    if (sample_rate_hz_ == 0) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "invalid sample rate");
    }

    constexpr double kDurSec = 0.85;
    const std::size_t n_total = static_cast<std::size_t>(
        std::llround(static_cast<double>(sample_rate_hz_) * kDurSec));
    out_audio.sample_rate_hz = sample_rate_hz_;
    out_audio.mono_samples.assign(n_total, 0.0f);

    struct Note {
        double freq;
        double start_s;
        double dur_s;
    };
    const std::array<Note, 3> notes = {{
        {523.25, 0.00, 0.45},  // C5
        {659.25, 0.16, 0.45},  // E5
        {783.99, 0.32, 0.50},  // G5
    }};

    const std::size_t attack_samples = std::max<std::size_t>(1, sample_rate_hz_ / 80U);
    for (const auto& note : notes) {
        const std::size_t i0 = static_cast<std::size_t>(note.start_s * sample_rate_hz_);
        const std::size_t n_note = static_cast<std::size_t>(note.dur_s * sample_rate_hz_);
        for (std::size_t k = 0; k < n_note && (i0 + k) < n_total; ++k) {
            const double t = static_cast<double>(k) / static_cast<double>(sample_rate_hz_);
            const double env = (k < attack_samples)
                                   ? (static_cast<double>(k) / static_cast<double>(attack_samples))
                                   : std::exp(-5.0 * (t - 0.0125));
            const double val =
                env * (std::sin(kTwoPi * note.freq * t) + 0.15 * std::sin(2.0 * kTwoPi * note.freq * t));
            out_audio.mono_samples[i0 + k] += static_cast<float>(val);
        }
    }

    float peak = 0.0f;
    for (float v : out_audio.mono_samples) {
        peak = std::max(peak, std::abs(v));
    }
    if (peak > 1e-6f) {
        const float norm = 0.35f / peak;
        for (float& v : out_audio.mono_samples) {
            v *= norm;
        }
    }
    return core::Status::Ok();
}

AsyncTtsSpeaker::AsyncTtsSpeaker(std::shared_ptr<ITtsEngine> engine,
                                 std::shared_ptr<hal::IAudioDevice> audio_dev,
                                 AsyncTtsConfig cfg)
    : engine_(std::move(engine)), audio_dev_(std::move(audio_dev)), cfg_(std::move(cfg)) {
    cfg_.audio_cfg.direction = hal::AudioDirection::kPlayback;
    if (cfg_.audio_cfg.channels == 0) {
        cfg_.audio_cfg.channels = 2;
    }
    if (cfg_.audio_cfg.sample_rate_hz == 0) {
        cfg_.audio_cfg.sample_rate_hz = 48000;
    }
    if (cfg_.audio_cfg.period_frames == 0) {
        cfg_.audio_cfg.period_frames = 960;
    }
    if (cfg_.max_queue_size == 0) {
        cfg_.max_queue_size = 1;
    }
}

AsyncTtsSpeaker::~AsyncTtsSpeaker() {
    stop();
}

core::Status AsyncTtsSpeaker::start() {
    if (engine_ == nullptr || !engine_->isReady()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "TTS engine not ready");
    }
    if (audio_dev_ == nullptr) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "audio device is null");
    }
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Ok();
    }

    stop_requested_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    worker_ = std::thread(&AsyncTtsSpeaker::workerLoop, this);
    return core::Status::Ok();
}

void AsyncTtsSpeaker::stop() noexcept {
    if (!running_.load(std::memory_order_acquire) && !worker_.joinable()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(mu_);
        stop_requested_.store(true, std::memory_order_release);
        generation_.fetch_add(1, std::memory_order_acq_rel);
        queue_.clear();
    }
    cv_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
    running_.store(false, std::memory_order_release);
    speaking_.store(false, std::memory_order_release);
}

core::Status AsyncTtsSpeaker::enqueue(const std::string& text, bool interrupt_current) {
    if (text.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty tts text");
    }
    if (!running_.load(std::memory_order_acquire)) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "AsyncTtsSpeaker not running");
    }

    uint64_t dropped = 0;
    {
        std::lock_guard<std::mutex> lock(mu_);
        uint64_t gen = generation_.load(std::memory_order_acquire);
        if (interrupt_current) {
            gen = generation_.fetch_add(1, std::memory_order_acq_rel) + 1;
            dropped += queue_.size();
            queue_.clear();
        } else if (queue_.size() >= cfg_.max_queue_size) {
            queue_.pop_front();
            ++dropped;
        }
        queue_.push_back(PendingUtterance{text, gen});
    }

    {
        std::lock_guard<std::mutex> slock(stats_mu_);
        ++stats_.enqueued_count;
        stats_.dropped_oldest_count += dropped;
    }
    cv_.notify_one();
    return core::Status::Ok();
}

void AsyncTtsSpeaker::cancelCurrent() noexcept {
    std::size_t cleared = 0;
    {
        std::lock_guard<std::mutex> lock(mu_);
        generation_.fetch_add(1, std::memory_order_acq_rel);
        cleared = queue_.size();
        queue_.clear();
    }
    if (cleared > 0) {
        std::lock_guard<std::mutex> slock(stats_mu_);
        stats_.dropped_oldest_count += cleared;
    }
    cv_.notify_all();
}

bool AsyncTtsSpeaker::isSpeakingOrCooling(core::SteadyMs now_ms) const noexcept {
    if (speaking_.load(std::memory_order_acquire)) {
        return true;
    }
    const core::SteadyMs end_ms = last_speak_end_ms_.load(std::memory_order_acquire);
    if (end_ms < 0 || cfg_.speaking_tail_hold_ms <= 0) {
        return false;
    }
    return now_ms >= end_ms && (now_ms - end_ms) < cfg_.speaking_tail_hold_ms;
}

std::size_t AsyncTtsSpeaker::pendingQueueSize() const {
    std::lock_guard<std::mutex> lock(mu_);
    return queue_.size();
}

TtsStats AsyncTtsSpeaker::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
}

void AsyncTtsSpeaker::playPcmInterruptible(const std::vector<int16_t>& stereo_pcm,
                                           uint64_t active_gen) {
    if (stereo_pcm.empty()) {
        return;
    }

    if (!audio_dev_->isOpen()) {
        core::Status open_st = core::Status::Error(core::ErrorCode::kIoError, "not opened");
        for (int attempt = 0; attempt < 3; ++attempt) {
            if (stop_requested_.load(std::memory_order_acquire) ||
                generation_.load(std::memory_order_acquire) != active_gen) {
                std::lock_guard<std::mutex> slock(stats_mu_);
                ++stats_.interrupted_count;
                return;
            }
            open_st = audio_dev_->open(cfg_.audio_cfg);
            if (open_st.ok()) {
                break;
            }
            if (attempt + 1 < 3) {
                std::this_thread::sleep_for(std::chrono::milliseconds(60));
            }
        }
        if (!open_st.ok()) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.audio_errors;
            return;
        }
    }

    speaking_.store(true, std::memory_order_release);

    const std::size_t channels = static_cast<std::size_t>(cfg_.audio_cfg.channels);
    const std::size_t total_frames = stereo_pcm.size() / channels;
    const std::size_t chunk_frames = std::max<std::size_t>(1, cfg_.audio_cfg.period_frames);

    std::size_t offset_frames = 0;
    bool interrupted = false;
    bool write_failed = false;

    while (offset_frames < total_frames) {
        if (stop_requested_.load(std::memory_order_acquire) ||
            generation_.load(std::memory_order_acquire) != active_gen) {
            interrupted = true;
            break;
        }

        const std::size_t n = std::min(chunk_frames, total_frames - offset_frames);
        std::size_t out_frames = 0;
        const auto st = audio_dev_->writeFrames(
            stereo_pcm.data() + offset_frames * channels, n, 200, out_frames);
        if (!st.ok()) {
            if (stop_requested_.load(std::memory_order_acquire) ||
                generation_.load(std::memory_order_acquire) != active_gen) {
                interrupted = true;
            } else {
                write_failed = true;
            }
            break;
        }
        offset_frames += out_frames;
    }

    if (interrupted) {
        (void)audio_dev_->drop();
    } else if (write_failed) {
        audio_dev_->close();
    } else {
        (void)audio_dev_->drain();
    }

    last_speak_end_ms_.store(core::steadyNowMs(), std::memory_order_release);
    speaking_.store(false, std::memory_order_release);

    {
        std::lock_guard<std::mutex> slock(stats_mu_);
        if (interrupted) {
            ++stats_.interrupted_count;
        } else if (write_failed) {
            ++stats_.audio_errors;
        } else {
            ++stats_.spoken_count;
        }
    }
}

void AsyncTtsSpeaker::workerLoop() {
    SynthesizedAudio synth_audio;
    std::vector<int16_t> stereo_pcm;

    while (true) {
        PendingUtterance item{};
        {
            std::unique_lock<std::mutex> lock(mu_);
            if (queue_.empty() && cfg_.close_when_idle && audio_dev_->isOpen()) {
                lock.unlock();
                audio_dev_->close();
                lock.lock();
            }
            cv_.wait(lock, [&]() {
                return stop_requested_.load(std::memory_order_acquire) || !queue_.empty();
            });
            if (stop_requested_.load(std::memory_order_acquire)) {
                break;
            }
            item = std::move(queue_.front());
            queue_.pop_front();
        }

        if (generation_.load(std::memory_order_acquire) != item.generation) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.interrupted_count;
            continue;
        }

        const auto t0 = core::steadyNowMs();
        const auto st = engine_->synthesize(item.text, synth_audio);
        const auto synth_ms = core::steadyNowMs() - t0;

        if (!st.ok() || synth_audio.mono_samples.empty() || synth_audio.sample_rate_hz == 0) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.synth_errors;
            continue;
        }

        if (stop_requested_.load(std::memory_order_acquire) ||
            generation_.load(std::memory_order_acquire) != item.generation) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.interrupted_count;
            continue;
        }

        const int64_t audio_dur_ms = static_cast<int64_t>(
            (static_cast<uint64_t>(synth_audio.mono_samples.size()) * 1000ULL) /
            static_cast<uint64_t>(synth_audio.sample_rate_hz));

        {
            std::lock_guard<std::mutex> slock(stats_mu_);
            stats_.last_synth_ms = synth_ms;
            stats_.last_audio_duration_ms = audio_dur_ms;
        }

        resampleMonoFloatToStereoS16(synth_audio.mono_samples, synth_audio.sample_rate_hz,
                                     cfg_.audio_cfg.sample_rate_hz, cfg_.gain, cfg_.fade_ms,
                                     cfg_.lead_in_silence_ms, stereo_pcm);

        playPcmInterruptible(stereo_pcm, item.generation);
    }

    if (audio_dev_->isOpen()) {
        (void)audio_dev_->drop();
        audio_dev_->close();
    }
}

}  // namespace luma::execution
