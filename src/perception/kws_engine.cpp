#include "luma/perception/kws_engine.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <cmath>
#include <utility>

namespace luma::perception {

namespace {

bool containsAsciiCaseInsensitive(const std::string& haystack, const char* needle) noexcept {
    if (needle == nullptr || *needle == '\0') {
        return false;
    }
    const auto it = std::search(
        haystack.begin(), haystack.end(), needle, needle + std::char_traits<char>::length(needle),
        [](char a, char b) {
            return std::tolower(static_cast<unsigned char>(a)) ==
                   std::tolower(static_cast<unsigned char>(b));
        });
    return it != haystack.end();
}

bool containsAnyUtf8(const std::string& text,
                     const std::initializer_list<const char*>& tokens) noexcept {
    for (const char* tok : tokens) {
        if (text.find(tok) != std::string::npos) {
            return true;
        }
    }
    return false;
}

}  // namespace

const char* audioCommandKindName(AudioCommandKind kind) noexcept {
    switch (kind) {
        case AudioCommandKind::kUnknown:
            return "kUnknown";
        case AudioCommandKind::kWake:
            return "kWake";
        case AudioCommandKind::kStop:
            return "kStop";
        case AudioCommandKind::kResume:
            return "kResume";
        case AudioCommandKind::kTidyDesk:
            return "kTidyDesk";
    }
    return "kUnknown";
}

AudioCommandKind classifyAudioKeyword(const std::string& keyword) noexcept {
    if (keyword.empty()) {
        return AudioCommandKind::kUnknown;
    }

    // Safety-first priority: stop/off phrases always override wake/tidy words even in compound utterances.
    if (containsAnyUtf8(keyword, {"停", "关灯", "关闭", "退回", "别照"}) ||
        containsAsciiCaseInsensitive(keyword, "stop")) {
        return AudioCommandKind::kStop;
    }

    if (containsAnyUtf8(keyword, {"整理", "收拾", "归位"}) ||
        containsAsciiCaseInsensitive(keyword, "tidy")) {
        return AudioCommandKind::kTidyDesk;
    }

    if (containsAnyUtf8(keyword, {"继续", "恢复"}) ||
        containsAsciiCaseInsensitive(keyword, "resume")) {
        return AudioCommandKind::kResume;
    }

    if (containsAnyUtf8(keyword, {"露玛", "你好", "开灯", "伴读"}) ||
        containsAsciiCaseInsensitive(keyword, "luma") ||
        containsAsciiCaseInsensitive(keyword, "wake")) {
        return AudioCommandKind::kWake;
    }

    return AudioCommandKind::kUnknown;
}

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
                                          float* out_rms_dbfs) {
    out_mono.clear();
    if (interleaved_pcm == nullptr || num_frames == 0 || channels == 0 || in_rate_hz == 0 ||
        out_rate_hz == 0) {
        if (out_rms_dbfs != nullptr) {
            *out_rms_dbfs = -96.0f;
        }
        return;
    }

    const std::size_t ch_count = static_cast<std::size_t>(channels);
    const std::size_t ch_idx = static_cast<std::size_t>(channel_index % channels);
    const float gain = std::max(0.0f, input_gain);

    double sum_sq = 0.0;
    auto readFrameSample = [&](std::size_t frame_idx) -> float {
        const float raw =
            static_cast<float>(interleaved_pcm[frame_idx * ch_count + ch_idx]) / 32768.0f;
        float val = raw;
        if (enable_dc_block) {
            val = raw - state.dc_prev_in + 0.995f * state.dc_prev_out;
            state.dc_prev_in = raw;
            state.dc_prev_out = val;
        }
        const float scaled = std::clamp(val * gain, -1.0f, 1.0f);
        sum_sq += static_cast<double>(scaled) * static_cast<double>(scaled);
        return scaled;
    };

    if (in_rate_hz == out_rate_hz) {
        out_mono.reserve(std::max(out_mono.capacity(), num_frames));
        for (std::size_t i = 0; i < num_frames; ++i) {
            out_mono.push_back(readFrameSample(i));
        }
    } else if (in_rate_hz > out_rate_hz && (in_rate_hz % out_rate_hz) == 0U) {
        // Exact integer decimation (e.g. 48kHz -> 16kHz, ratio=3): boxcar anti-alias average.
        const std::size_t ratio = static_cast<std::size_t>(in_rate_hz / out_rate_hz);
        const std::size_t out_frames = num_frames / ratio;
        out_mono.reserve(std::max(out_mono.capacity(), out_frames + 1));

        for (std::size_t o = 0; o < out_frames; ++o) {
            float acc = 0.0f;
            const std::size_t base = o * ratio;
            for (std::size_t k = 0; k < ratio; ++k) {
                acc += readFrameSample(base + k);
            }
            out_mono.push_back(std::clamp(acc / static_cast<float>(ratio), -1.0f, 1.0f));
        }
        const std::size_t rem_start = out_frames * ratio;
        if (rem_start < num_frames) {
            float acc = 0.0f;
            for (std::size_t i = rem_start; i < num_frames; ++i) {
                acc += readFrameSample(i);
            }
            out_mono.push_back(
                std::clamp(acc / static_cast<float>(num_frames - rem_start), -1.0f, 1.0f));
        }
    } else {
        // General ratio fallback: compute channel samples once, then linearly interpolate.
        const std::size_t out_frames = std::max<std::size_t>(
            1, static_cast<std::size_t>(std::llround(
                   static_cast<double>(num_frames) *
                   (static_cast<double>(out_rate_hz) / static_cast<double>(in_rate_hz)))));
        out_mono.reserve(std::max(out_mono.capacity(), out_frames));

        // Use a small stack/reused staging step: store raw channel in out_mono only if upsampling
        // isn't needed; for arbitrary ratio use a temporary local vector.
        std::vector<float> mono_in;
        mono_in.reserve(num_frames);
        for (std::size_t i = 0; i < num_frames; ++i) {
            mono_in.push_back(readFrameSample(i));
        }
        const double inv_ratio =
            static_cast<double>(in_rate_hz) / static_cast<double>(out_rate_hz);
        for (std::size_t i = 0; i < out_frames; ++i) {
            const double src_pos = static_cast<double>(i) * inv_ratio;
            const std::size_t idx0 =
                std::min<std::size_t>(static_cast<std::size_t>(src_pos), num_frames - 1);
            const std::size_t idx1 = std::min<std::size_t>(idx0 + 1, num_frames - 1);
            const float frac = static_cast<float>(src_pos - static_cast<double>(idx0));
            const float s = (1.0f - frac) * mono_in[idx0] + frac * mono_in[idx1];
            out_mono.push_back(std::clamp(s, -1.0f, 1.0f));
        }
    }

    if (out_rms_dbfs != nullptr) {
        const float rms = static_cast<float>(
            std::sqrt(sum_sq / static_cast<double>(std::max<std::size_t>(1, num_frames))));
        *out_rms_dbfs = 20.0f * std::log10(std::max(rms, 1.58489e-5f));
    }
}

AudioFrontEnd::AudioFrontEnd(std::shared_ptr<hal::IAudioDevice> audio_dev,
                             std::shared_ptr<IKwsEngine> kws_engine,
                             AudioFrontEndConfig cfg,
                             ClockFn clock_fn)
    : audio_dev_(std::move(audio_dev)),
      kws_engine_(std::move(kws_engine)),
      cfg_(std::move(cfg)),
      clock_fn_(std::move(clock_fn)) {
    cfg_.audio_cfg.direction = hal::AudioDirection::kCapture;
    if (cfg_.audio_cfg.channels == 0) {
        cfg_.audio_cfg.channels = 2;
    }
    if (cfg_.audio_cfg.sample_rate_hz == 0) {
        cfg_.audio_cfg.sample_rate_hz = 48000;
    }
    if (cfg_.audio_cfg.period_frames == 0) {
        cfg_.audio_cfg.period_frames = 960;
    }
    if (cfg_.kws_sample_rate_hz == 0) {
        cfg_.kws_sample_rate_hz = 16000;
    }
    if (cfg_.capture_channel_index == 0 &&
        cfg_.audio_cfg.capture_mic_source == hal::CaptureMicSource::kHeadsetMicRight) {
        cfg_.capture_channel_index = hal::captureChannelIndex(cfg_.audio_cfg.capture_mic_source);
    }
}

AudioFrontEnd::~AudioFrontEnd() {
    stop();
}

core::SteadyMs AudioFrontEnd::nowMs() const {
    return clock_fn_ ? clock_fn_() : core::steadyNowMs();
}

core::Status AudioFrontEnd::setMuteGate(MuteGateFn gate_fn) {
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Error(core::ErrorCode::kBusy,
                                   "cannot change mute gate while AudioFrontEnd is running");
    }
    std::lock_guard<std::mutex> lock(cb_mu_);
    mute_gate_ = std::move(gate_fn);
    return core::Status::Ok();
}

core::Status AudioFrontEnd::setCaptureMicSource(hal::CaptureMicSource source) {
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Error(core::ErrorCode::kBusy,
                                   "cannot change capture mic source while AudioFrontEnd is running");
    }
    std::lock_guard<std::mutex> lock(cb_mu_);
    cfg_.audio_cfg.capture_mic_source = source;
    cfg_.capture_channel_index = hal::captureChannelIndex(source);
    return core::Status::Ok();
}

core::Status AudioFrontEnd::start(AudioEventCallback event_cb) {
    if (audio_dev_ == nullptr) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "audio device is null");
    }
    if (kws_engine_ == nullptr || !kws_engine_->isReady()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "KWS engine not ready");
    }
    if (running_.load(std::memory_order_acquire)) {
        return core::Status::Ok();
    }

    const core::Status open_st = audio_dev_->open(cfg_.audio_cfg);
    if (!open_st.ok()) {
        healthy_.store(false, std::memory_order_release);
        return open_st;
    }

    {
        std::lock_guard<std::mutex> lock(cb_mu_);
        event_cb_ = std::move(event_cb);
    }
    {
        std::lock_guard<std::mutex> slock(stats_mu_);
        stats_ = AudioFrontEndStats{};
    }

    kws_engine_->reset();
    muted_by_gate_.store(false, std::memory_order_release);
    stop_requested_.store(false, std::memory_order_release);
    healthy_.store(true, std::memory_order_release);
    running_.store(true, std::memory_order_release);

    capture_thread_ = std::thread(&AudioFrontEnd::captureLoop, this);
    return core::Status::Ok();
}

void AudioFrontEnd::stop() noexcept {
    if (!running_.load(std::memory_order_acquire) && !capture_thread_.joinable()) {
        return;
    }

    stop_requested_.store(true, std::memory_order_release);
    if (audio_dev_ != nullptr) {
        (void)audio_dev_->drop();
    }
    if (capture_thread_.joinable()) {
        capture_thread_.join();
    }
    if (audio_dev_ != nullptr && audio_dev_->isOpen()) {
        audio_dev_->close();
    }
    running_.store(false, std::memory_order_release);
    healthy_.store(false, std::memory_order_release);
    muted_by_gate_.store(false, std::memory_order_release);
}

hal::AudioDiagnostics AudioFrontEnd::deviceDiagnostics() const noexcept {
    if (audio_dev_ == nullptr) {
        return hal::AudioDiagnostics{};
    }
    return audio_dev_->diagnostics();
}

AudioFrontEndStats AudioFrontEnd::stats() const {
    AudioFrontEndStats copy{};
    {
        std::lock_guard<std::mutex> lock(stats_mu_);
        copy = stats_;
    }
    if (audio_dev_ != nullptr) {
        const hal::AudioDiagnostics diag = audio_dev_->diagnostics();
        copy.hal_i2c_fix_count = diag.i2c_fix_count;
        copy.hal_i2c_retry_count = diag.i2c_retry_count;
        copy.hal_dead_adc_recoveries = diag.dead_adc_recovery_count;
        copy.active_mic_source = diag.active_mic_source;
    }
    return copy;
}

void AudioFrontEnd::resetPeakRms() noexcept {
    std::lock_guard<std::mutex> lock(stats_mu_);
    stats_.peak_rms_dbfs = -96.0f;
}

void AudioFrontEnd::captureLoop() {
    MuteGateFn gate_fn;
    AudioEventCallback event_cb;
    {
        std::lock_guard<std::mutex> lock(cb_mu_);
        gate_fn = mute_gate_;
        event_cb = event_cb_;
    }

    const hal::AudioConfig active_cfg = audio_dev_->config();
    const uint32_t in_rate = active_cfg.sample_rate_hz > 0 ? active_cfg.sample_rate_hz
                                                           : cfg_.audio_cfg.sample_rate_hz;
    const uint16_t channels = active_cfg.channels > 0 ? active_cfg.channels : cfg_.audio_cfg.channels;
    const std::size_t period_frames =
        active_cfg.period_frames > 0 ? active_cfg.period_frames : cfg_.audio_cfg.period_frames;
    const uint32_t target_rate =
        kws_engine_->sampleRateHz() > 0 ? kws_engine_->sampleRateHz() : cfg_.kws_sample_rate_hz;

    // Pre-allocate PCM and resampled buffers before entering hot loop (CS-001).
    std::vector<int16_t> pcm_buf(period_frames * static_cast<std::size_t>(channels), 0);
    std::vector<float> mono_16k;
    mono_16k.reserve((period_frames * target_rate) / std::max<uint32_t>(1, in_rate) + 16U);

    const std::size_t discard_target_frames =
        (cfg_.startup_discard_ms > 0)
            ? static_cast<std::size_t>(
                  (static_cast<uint64_t>(in_rate) * static_cast<uint64_t>(cfg_.startup_discard_ms)) /
                  1000ULL)
            : 0U;

    PcmDownsampleState dsp_state{};
    std::size_t startup_frames_seen = 0;
    bool prev_gated = false;
    uint32_t consecutive_io_errors = 0;
    core::SteadyMs last_wake_trigger_ms = -1000000;
    core::SteadyMs last_stop_trigger_ms = -1000000;
    std::string detected_keyword;
    float detected_score = 0.0f;

    while (!stop_requested_.load(std::memory_order_acquire)) {
        std::size_t got_frames = 0;
        const core::Status read_st =
            audio_dev_->readFrames(pcm_buf.data(), period_frames, cfg_.read_timeout_ms, got_frames);

        if (stop_requested_.load(std::memory_order_acquire)) {
            break;
        }

        if (!read_st.ok()) {
            if (read_st.code == core::ErrorCode::kTimeout) {
                continue;
            }
            if (read_st.code == core::ErrorCode::kCancelled) {
                break;
            }

            ++consecutive_io_errors;
            {
                std::lock_guard<std::mutex> slock(stats_mu_);
                ++stats_.xrun_recoveries;
            }
            if (cfg_.xrun_backoff_ms > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.xrun_backoff_ms));
            }
            if (consecutive_io_errors >= 10U) {
                healthy_.store(false, std::memory_order_release);
                audio_dev_->close();
                if (audio_dev_->open(cfg_.audio_cfg).ok()) {
                    consecutive_io_errors = 0;
                    startup_frames_seen = 0;
                    dsp_state = PcmDownsampleState{};
                    kws_engine_->reset();
                    healthy_.store(true, std::memory_order_release);
                } else {
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                }
            }
            continue;
        }

        consecutive_io_errors = 0;
        healthy_.store(true, std::memory_order_release);
        if (got_frames == 0) {
            continue;
        }

        const core::SteadyMs t_now = nowMs();

        // Discard ES8388 capture cold-start silence/pop window while continuously draining ALSA.
        if (startup_frames_seen < discard_target_frames) {
            startup_frames_seen += got_frames;
            std::lock_guard<std::mutex> slock(stats_mu_);
            stats_.frames_captured += got_frames;
            stats_.frames_discarded_startup += got_frames;
            continue;
        }

        // Half-duplex anti-self-excitation gate: keep reading ALSA (0 XRUN) and drop/reset KWS.
        const bool gated = cfg_.enable_half_duplex_gate && gate_fn && gate_fn(t_now);
        if (gated != prev_gated) {
            kws_engine_->reset();
            dsp_state = PcmDownsampleState{};
            muted_by_gate_.store(gated, std::memory_order_release);
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.gate_transitions;
            prev_gated = gated;
        }

        if (gated) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            stats_.frames_captured += got_frames;
            stats_.frames_gated_half_duplex += got_frames;
            continue;
        }

        float rms_dbfs = -96.0f;
        extractChannelAndResampleToMonoFloat(pcm_buf.data(), got_frames, channels,
                                             cfg_.capture_channel_index, in_rate, target_rate,
                                             cfg_.input_gain, cfg_.enable_dc_block, dsp_state,
                                             mono_16k, &rms_dbfs);

        {
            std::lock_guard<std::mutex> slock(stats_mu_);
            stats_.frames_captured += got_frames;
            stats_.last_rms_dbfs = rms_dbfs;
            stats_.peak_rms_dbfs = std::max(stats_.peak_rms_dbfs, rms_dbfs);
            if (!mono_16k.empty()) {
                ++stats_.kws_chunks_fed;
            }
        }

        if (mono_16k.empty()) {
            continue;
        }

        detected_keyword.clear();
        detected_score = 0.0f;
        const bool triggered =
            kws_engine_->feedAudio(mono_16k.data(), mono_16k.size(), detected_keyword, detected_score);
        if (!triggered || detected_keyword.empty()) {
            continue;
        }

        const AudioCommandKind cmd_kind = classifyAudioKeyword(detected_keyword);
        const bool is_stop = (cmd_kind == AudioCommandKind::kStop);
        const int64_t cooldown_ms = is_stop ? cfg_.stop_cooldown_ms : cfg_.trigger_cooldown_ms;
        const core::SteadyMs last_ts = is_stop ? last_stop_trigger_ms : last_wake_trigger_ms;
        if (cooldown_ms > 0 && (t_now - last_ts) < cooldown_ms) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.kws_cooldown_suppressed;
            continue;
        }

        if (is_stop) {
            last_stop_trigger_ms = t_now;
        } else {
            last_wake_trigger_ms = t_now;
        }

        float doa_deg = 0.0f;
        const bool doa_ok = audio_dev_->queryHardwareDoa(doa_deg).ok();

        {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.kws_triggers;
        }

        if (event_cb) {
            AudioEvent ev{};
            ev.timestamp_ms = t_now;
            ev.wake_triggered = true;
            ev.wake_score = detected_score;
            ev.doa_angle_deg = doa_ok ? doa_deg : 0.0f;
            ev.doa_valid = doa_ok;
            ev.rms_dbfs = rms_dbfs;
            ev.keyword = detected_keyword;
            ev.command_kind = cmd_kind;
            event_cb(ev);
        }
    }
}

}  // namespace luma::perception
