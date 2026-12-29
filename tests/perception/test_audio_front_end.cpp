#include "test_framework.hpp"

#include "luma/core/types.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/perception/kws_engine.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

using luma::core::ErrorCode;
using luma::core::Status;
using luma::core::SteadyMs;

class StubKwsEngine final : public luma::perception::IKwsEngine {
public:
    void setTriggerOnChunkIndex(std::size_t chunk_idx, std::string keyword, float score = 0.9f) {
        std::lock_guard<std::mutex> lock(mu_);
        trigger_chunk_ = chunk_idx;
        trigger_keyword_ = std::move(keyword);
        trigger_score_ = score;
        armed_ = true;
    }

    void triggerOnNextNonSilentChunk(std::string keyword,
                                     float rms_thresh = 0.05f,
                                     float score = 0.95f) {
        std::lock_guard<std::mutex> lock(mu_);
        trigger_on_energy_ = true;
        energy_thresh_ = rms_thresh;
        trigger_keyword_ = std::move(keyword);
        trigger_score_ = score;
    }

    void clearTrigger() {
        std::lock_guard<std::mutex> lock(mu_);
        armed_ = false;
        trigger_on_energy_ = false;
    }

    bool isReady() const noexcept override { return true; }
    uint32_t sampleRateHz() const noexcept override { return 16000; }

    bool feedAudio(const float* samples,
                   std::size_t num_samples,
                   std::string& out_keyword,
                   float& out_score) override {
        double sq = 0.0;
        for (std::size_t i = 0; i < num_samples; ++i) {
            sq += static_cast<double>(samples[i]) * static_cast<double>(samples[i]);
        }
        const float rms = static_cast<float>(
            std::sqrt(sq / static_cast<double>(std::max<std::size_t>(1, num_samples))));

        std::lock_guard<std::mutex> lock(mu_);
        ++feed_count_;
        const std::size_t idx = ++chunk_since_reset_;
        if (armed_ && idx == trigger_chunk_) {
            out_keyword = trigger_keyword_;
            out_score = trigger_score_;
            return true;
        }
        if (trigger_on_energy_ && rms >= energy_thresh_) {
            out_keyword = trigger_keyword_;
            out_score = trigger_score_;
            trigger_on_energy_ = false;
            return true;
        }
        return false;
    }

    void reset() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        ++reset_count_;
        chunk_since_reset_ = 0;
    }

    uint64_t resetCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return reset_count_;
    }

    uint64_t feedCount() const {
        std::lock_guard<std::mutex> lock(mu_);
        return feed_count_;
    }

private:
    mutable std::mutex mu_;
    bool armed_ = false;
    bool trigger_on_energy_ = false;
    float energy_thresh_ = 0.05f;
    std::size_t trigger_chunk_ = 0;
    std::size_t chunk_since_reset_ = 0;
    std::string trigger_keyword_;
    float trigger_score_ = 0.0f;
    uint64_t reset_count_ = 0;
    uint64_t feed_count_ = 0;
};

class StreamingFaultAudioDevice final : public luma::hal::IAudioDevice {
public:
    void setChunkDelayMs(uint32_t ms) { delay_ms_.store(ms, std::memory_order_release); }

    void queueCaptureChunk(std::vector<int16_t> interleaved_pcm) {
        std::lock_guard<std::mutex> lock(mu_);
        chunks_.push_back(std::move(interleaved_pcm));
    }

    void queueIoError(int count) {
        std::lock_guard<std::mutex> lock(mu_);
        pending_errors_ += count;
    }

    Status open(const luma::hal::AudioConfig& cfg) override {
        std::lock_guard<std::mutex> lock(mu_);
        cfg_ = cfg;
        open_ = true;
        active_mic_source_.store(static_cast<uint8_t>(cfg.capture_mic_source),
                                 std::memory_order_release);
        return Status::Ok();
    }

    void close() noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        open_ = false;
    }

    bool isOpen() const noexcept override {
        std::lock_guard<std::mutex> lock(mu_);
        return open_;
    }

    Status readFrames(int16_t* pcm_out,
                      std::size_t max_frames,
                      uint32_t,
                      std::size_t& out_frames) override {
        out_frames = 0;
        const uint32_t d = delay_ms_.load(std::memory_order_acquire);
        if (d > 0) {
            std::this_thread::sleep_for(std::chrono::milliseconds(d));
        }

        std::lock_guard<std::mutex> lock(mu_);
        if (!open_) {
            return Status::Error(ErrorCode::kNotConnected, "closed");
        }
        if (pending_errors_ > 0) {
            --pending_errors_;
            return Status::Error(ErrorCode::kIoError, "injected XRUN");
        }
        const std::size_t ch = static_cast<std::size_t>(cfg_.channels);
        if (!chunks_.empty()) {
            const auto& front = chunks_.front();
            const std::size_t avail_frames = front.size() / ch;
            const std::size_t n = std::min(max_frames, avail_frames);
            std::copy_n(front.data(), n * ch, pcm_out);
            chunks_.pop_front();
            out_frames = n;
            return Status::Ok();
        }
        std::fill_n(pcm_out, max_frames * ch, int16_t{0});
        out_frames = max_frames;
        return Status::Ok();
    }

    Status writeFrames(const int16_t*, std::size_t, uint32_t, std::size_t& out_frames) override {
        out_frames = 0;
        return Status::Error(ErrorCode::kNotSupported, "capture only");
    }

    Status drain() override { return Status::Ok(); }
    Status drop() override { return Status::Ok(); }
    const luma::hal::AudioConfig& config() const noexcept override { return cfg_; }

    luma::hal::AudioDiagnostics diagnostics() const noexcept override {
        luma::hal::AudioDiagnostics diag{};
        diag.i2c_fix_count = i2c_fix_count_.load(std::memory_order_acquire);
        diag.i2c_retry_count = i2c_retry_count_.load(std::memory_order_acquire);
        diag.dead_adc_recovery_count = dead_adc_recovery_count_.load(std::memory_order_acquire);
        diag.active_mic_source = static_cast<luma::hal::CaptureMicSource>(
            active_mic_source_.load(std::memory_order_acquire));
        return diag;
    }

    void setSimulatedDiagnostics(uint64_t fix_cnt, uint64_t retry_cnt, uint64_t dead_adc_cnt) {
        i2c_fix_count_.store(fix_cnt, std::memory_order_release);
        i2c_retry_count_.store(retry_cnt, std::memory_order_release);
        dead_adc_recovery_count_.store(dead_adc_cnt, std::memory_order_release);
    }

private:
    mutable std::mutex mu_;
    luma::hal::AudioConfig cfg_{};
    bool open_ = false;
    int pending_errors_ = 0;
    std::atomic<uint32_t> delay_ms_{2};
    std::atomic<uint64_t> i2c_fix_count_{0};
    std::atomic<uint64_t> i2c_retry_count_{0};
    std::atomic<uint64_t> dead_adc_recovery_count_{0};
    std::atomic<uint8_t> active_mic_source_{
        static_cast<uint8_t>(luma::hal::CaptureMicSource::kMainMicLeft)};
    std::deque<std::vector<int16_t>> chunks_;
};

std::vector<int16_t> makeStereoToneFrames(std::size_t frames,
                                          int16_t left_amp,
                                          int16_t right_amp,
                                          int16_t dc_offset = 0) {
    std::vector<int16_t> pcm(frames * 2U, 0);
    for (std::size_t i = 0; i < frames; ++i) {
        const double phase = 2.0 * 3.14159265358979323846 * 400.0 * static_cast<double>(i) / 48000.0;
        const double s = std::sin(phase);
        pcm[i * 2U] = static_cast<int16_t>(std::clamp(
            static_cast<int>(std::lround(static_cast<double>(left_amp) * s)) + dc_offset,
            -32767, 32767));
        pcm[i * 2U + 1U] = static_cast<int16_t>(std::clamp(
            static_cast<int>(std::lround(static_cast<double>(right_amp) * s)),
            -32767, 32767));
    }
    return pcm;
}

template <typename Pred>
bool waitUntil(Pred&& pred, int timeout_ms = 2500) {
    const auto t0 = luma::core::steadyNowMs();
    while (!pred()) {
        if (luma::core::steadyNowMs() - t0 > timeout_ms) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
}

}  // namespace

LUMA_TEST(K01_ExtractLeftChannelAndDownsample48kTo16k) {
    // Stereo 48kHz, 960 frames (20ms): Left has 400Hz tone + 12000 DC bias, Right has huge noise.
    std::vector<int16_t> pcm(960 * 2U, 0);
    for (std::size_t i = 0; i < 960; ++i) {
        const double s =
            std::sin(2.0 * 3.14159265358979323846 * 400.0 * static_cast<double>(i) / 48000.0);
        pcm[i * 2U] = static_cast<int16_t>(12000 + std::lround(8000.0 * s));
        pcm[i * 2U + 1U] = static_cast<int16_t>((i % 2 == 0) ? 30000 : -30000);
    }

    luma::perception::PcmDownsampleState state{};
    std::vector<float> mono;
    float rms_dbfs = -96.0f;
    // Feed multiple chunks so DC blocker settles on constant 12000 bias.
    for (int iter = 0; iter < 15; ++iter) {
        luma::perception::extractChannelAndResampleToMonoFloat(
            pcm.data(), 960, 2, 0, 48000, 16000, 1.0f, true, state, mono, &rms_dbfs);
    }

    LUMA_EXPECT_EQ(mono.size(), std::size_t{320});
    double mean = 0.0;
    float max_abs = 0.0f;
    for (float v : mono) {
        mean += v;
        max_abs = std::max(max_abs, std::abs(v));
    }
    mean /= static_cast<double>(mono.size());
    LUMA_EXPECT_TRUE(std::abs(mean) < 0.03);
    LUMA_EXPECT_TRUE(max_abs > 0.15f && max_abs <= 1.0f);
    LUMA_EXPECT_TRUE(rms_dbfs > -25.0f && rms_dbfs < -5.0f);
}

LUMA_TEST(K02_ClassifyAudioKeywordPriority) {
    using luma::perception::AudioCommandKind;
    using luma::perception::classifyAudioKeyword;

    LUMA_EXPECT_EQ(classifyAudioKeyword("你好Luma"), AudioCommandKind::kWake);
    LUMA_EXPECT_EQ(classifyAudioKeyword("你好露玛"), AudioCommandKind::kWake);
    LUMA_EXPECT_EQ(classifyAudioKeyword("Hey_Luma"), AudioCommandKind::kWake);
    LUMA_EXPECT_EQ(classifyAudioKeyword("停下来"), AudioCommandKind::kStop);
    LUMA_EXPECT_EQ(classifyAudioKeyword("关闭台灯"), AudioCommandKind::kStop);
    LUMA_EXPECT_EQ(classifyAudioKeyword("露玛停下来"), AudioCommandKind::kStop);
    LUMA_EXPECT_EQ(classifyAudioKeyword("STOP"), AudioCommandKind::kStop);
    LUMA_EXPECT_EQ(classifyAudioKeyword("继续伴读"), AudioCommandKind::kResume);
    LUMA_EXPECT_EQ(classifyAudioKeyword("整理桌面"), AudioCommandKind::kTidyDesk);
    LUMA_EXPECT_EQ(classifyAudioKeyword("露玛整理桌面"), AudioCommandKind::kTidyDesk);
    LUMA_EXPECT_EQ(classifyAudioKeyword("帮我收拾一下"), AudioCommandKind::kTidyDesk);
    LUMA_EXPECT_EQ(classifyAudioKeyword("tidy desk"), AudioCommandKind::kTidyDesk);
    LUMA_EXPECT_EQ(classifyAudioKeyword("停下来整理"), AudioCommandKind::kStop);
    LUMA_EXPECT_EQ(classifyAudioKeyword("其他无关词"), AudioCommandKind::kUnknown);
}

LUMA_TEST(K03_HalfDuplexGateSuppressesSelfExcitationAndResetsKws) {
    auto tts_engine = std::make_shared<luma::execution::ToneFallbackTtsEngine>(16000);
    auto play_dev = std::make_shared<luma::hal::MockAudioDevice>(6);
    luma::execution::AsyncTtsConfig tcfg{};
    tcfg.lead_in_silence_ms = 0;
    tcfg.speaking_tail_hold_ms = 120;
    luma::execution::AsyncTtsSpeaker speaker(tts_engine, play_dev, tcfg);
    LUMA_EXPECT_TRUE(speaker.start().ok());

    auto cap_dev = std::make_shared<StreamingFaultAudioDevice>();
    cap_dev->setChunkDelayMs(5);
    auto kws = std::make_shared<StubKwsEngine>();

    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.startup_discard_ms = 0;
    fe_cfg.trigger_cooldown_ms = 50;
    fe_cfg.enable_half_duplex_gate = true;

    luma::perception::AudioFrontEnd frontend(cap_dev, kws, fe_cfg);
    LUMA_EXPECT_TRUE(frontend.setMuteGate([&](SteadyMs now_ms) {
        return speaker.isSpeakingOrCooling(now_ms);
    }).ok());

    std::mutex ev_mu;
    std::vector<luma::perception::AudioEvent> events;
    LUMA_EXPECT_TRUE(frontend.start([&](const luma::perception::AudioEvent& ev) {
        std::lock_guard<std::mutex> lock(ev_mu);
        events.push_back(ev);
    }).ok());

    // Start TTS speaking; inject loud mic chunks that would trigger KWS if gate were OFF.
    LUMA_EXPECT_TRUE(speaker.enqueue("我已经帮你把伴读灯调亮一点", false).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return speaker.isSpeaking(); }));

    kws->triggerOnNextNonSilentChunk("你好露玛", 0.05f);
    for (int i = 0; i < 6; ++i) {
        cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 16000, 0));
    }

    // Wait until TTS finishes AND tail cooldown expires.
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        return speaker.stats().spoken_count == 1 &&
               !speaker.isSpeakingOrCooling(luma::core::steadyNowMs());
    }));
    std::this_thread::sleep_for(std::chrono::milliseconds(60));

    {
        std::lock_guard<std::mutex> lock(ev_mu);
        LUMA_EXPECT_EQ(events.size(), std::size_t{0});
    }
    const auto gated_stats = frontend.stats();
    LUMA_EXPECT_TRUE(gated_stats.frames_gated_half_duplex > uint64_t{0});
    LUMA_EXPECT_TRUE(gated_stats.gate_transitions >= uint64_t{2});
    LUMA_EXPECT_TRUE(kws->resetCount() >= uint64_t{3});  // init + enter gate + exit gate

    // Now post-cooldown external speech should trigger KWS cleanly.
    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 16000, 0));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(ev_mu);
        return events.size() == 1;
    }));
    {
        std::lock_guard<std::mutex> lock(ev_mu);
        LUMA_EXPECT_EQ(events[0].keyword, std::string("你好露玛"));
        LUMA_EXPECT_EQ(events[0].command_kind, luma::perception::AudioCommandKind::kWake);
    }

    frontend.stop();
    speaker.stop();
}

LUMA_TEST(K04_StartupDiscardAndCooldownDebounce) {
    auto cap_dev = std::make_shared<StreamingFaultAudioDevice>();
    cap_dev->setChunkDelayMs(1);
    auto kws = std::make_shared<StubKwsEngine>();

    std::atomic<SteadyMs> fake_now{1000};
    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.startup_discard_ms = 60;  // 3 chunks of 20ms (2880 frames @ 48kHz)
    fe_cfg.trigger_cooldown_ms = 1000;
    fe_cfg.stop_cooldown_ms = 300;
    fe_cfg.enable_half_duplex_gate = false;

    luma::perception::AudioFrontEnd frontend(
        cap_dev, kws, fe_cfg, [&]() { return fake_now.load(std::memory_order_acquire); });

    // Arm trigger on chunk 1 after startup discard; verify discarded frames do not fire early.
    kws->setTriggerOnChunkIndex(1, "你好露玛");

    std::mutex ev_mu;
    std::vector<luma::perception::AudioEvent> events;
    LUMA_EXPECT_TRUE(frontend.start([&](const luma::perception::AudioEvent& ev) {
        std::lock_guard<std::mutex> lock(ev_mu);
        events.push_back(ev);
    }).ok());

    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(ev_mu);
        return events.size() == 1;
    }));
    LUMA_EXPECT_EQ(frontend.stats().frames_discarded_startup, uint64_t{2880});

    // Duplicate wake within 1000ms cooldown should be suppressed.
    kws->triggerOnNextNonSilentChunk("你好露玛", 0.05f);
    fake_now.store(1500, std::memory_order_release);
    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 12000, 0));
    LUMA_EXPECT_TRUE(waitUntil([&]() { return frontend.stats().kws_cooldown_suppressed >= 1; }));

    // Stop command uses its own faster stop_cooldown_ms and triggers immediately.
    kws->triggerOnNextNonSilentChunk("停下来", 0.05f);
    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 12000, 0));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(ev_mu);
        return events.size() == 2;
    }));
    {
        std::lock_guard<std::mutex> lock(ev_mu);
        LUMA_EXPECT_EQ(events[1].command_kind, luma::perception::AudioCommandKind::kStop);
    }

    frontend.stop();
}

LUMA_TEST(K05_XrunRecoveryAndConcurrentTSanStress) {
    auto cap_dev = std::make_shared<StreamingFaultAudioDevice>();
    cap_dev->setChunkDelayMs(1);
    auto kws = std::make_shared<StubKwsEngine>();

    std::atomic<bool> gate_flag{false};
    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.startup_discard_ms = 0;
    fe_cfg.xrun_backoff_ms = 1;
    fe_cfg.enable_half_duplex_gate = true;

    luma::perception::AudioFrontEnd frontend(cap_dev, kws, fe_cfg);
    LUMA_EXPECT_TRUE(frontend.setMuteGate([&](SteadyMs) {
        return gate_flag.load(std::memory_order_acquire);
    }).ok());

    LUMA_EXPECT_TRUE(frontend.start([](const luma::perception::AudioEvent&) {}).ok());

    cap_dev->queueIoError(3);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return frontend.stats().xrun_recoveries >= 3; }));
    LUMA_EXPECT_TRUE(frontend.isHealthy());

    for (int i = 0; i < 30; ++i) {
        gate_flag.store((i % 2) == 0, std::memory_order_release);
        (void)frontend.stats();
        (void)frontend.isMutedByGate();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    frontend.stop();
    LUMA_EXPECT_FALSE(frontend.isRunning());
}

LUMA_TEST(K06_CaptureMicSourceRoutingSelectsLeftVsRightChannel) {
    auto cap_dev = std::make_shared<StreamingFaultAudioDevice>();
    cap_dev->setChunkDelayMs(2);
    auto kws = std::make_shared<StubKwsEngine>();

    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.startup_discard_ms = 0;
    fe_cfg.trigger_cooldown_ms = 50;
    fe_cfg.enable_half_duplex_gate = false;

    luma::perception::AudioFrontEnd frontend(cap_dev, kws, fe_cfg);
    LUMA_EXPECT_EQ(luma::hal::captureChannelIndex(luma::hal::CaptureMicSource::kMainMicLeft),
                   uint16_t{0});
    LUMA_EXPECT_EQ(luma::hal::captureChannelIndex(luma::hal::CaptureMicSource::kHeadsetMicRight),
                   uint16_t{1});

    // 1. Default kMainMicLeft: Right-only tone must NOT trigger; Left-only tone MUST trigger.
    std::mutex ev_mu;
    std::vector<luma::perception::AudioEvent> events;
    kws->triggerOnNextNonSilentChunk("你好露玛", 0.08f);
    LUMA_EXPECT_TRUE(frontend.start([&](const luma::perception::AudioEvent& ev) {
        std::lock_guard<std::mutex> lock(ev_mu);
        events.push_back(ev);
    }).ok());

    // Cannot switch mic routing while capture thread is running.
    LUMA_EXPECT_EQ(
        frontend.setCaptureMicSource(luma::hal::CaptureMicSource::kHeadsetMicRight).code,
        ErrorCode::kBusy);

    const uint64_t chunks_before_right = frontend.stats().kws_chunks_fed;
    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 0, 18000));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        return frontend.stats().kws_chunks_fed >= chunks_before_right + 2;
    }));
    {
        std::lock_guard<std::mutex> lock(ev_mu);
        LUMA_EXPECT_EQ(events.size(), std::size_t{0});
    }

    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 18000, 0));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(ev_mu);
        return events.size() == 1;
    }));
    LUMA_EXPECT_EQ(frontend.stats().active_mic_source,
                   luma::hal::CaptureMicSource::kMainMicLeft);
    frontend.stop();

    // 2. Switch to kHeadsetMicRight: Left-only tone must NOT trigger; Right-only tone MUST trigger.
    LUMA_EXPECT_TRUE(
        frontend.setCaptureMicSource(luma::hal::CaptureMicSource::kHeadsetMicRight).ok());
    {
        std::lock_guard<std::mutex> lock(ev_mu);
        events.clear();
    }
    kws->triggerOnNextNonSilentChunk("你好露玛", 0.08f);
    LUMA_EXPECT_TRUE(frontend.start([&](const luma::perception::AudioEvent& ev) {
        std::lock_guard<std::mutex> lock(ev_mu);
        events.push_back(ev);
    }).ok());

    const uint64_t chunks_before_left = frontend.stats().kws_chunks_fed;
    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 18000, 0));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        return frontend.stats().kws_chunks_fed >= chunks_before_left + 2;
    }));
    {
        std::lock_guard<std::mutex> lock(ev_mu);
        LUMA_EXPECT_EQ(events.size(), std::size_t{0});
    }

    cap_dev->queueCaptureChunk(makeStereoToneFrames(960, 0, 18000));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(ev_mu);
        return events.size() == 1;
    }));
    LUMA_EXPECT_EQ(frontend.stats().active_mic_source,
                   luma::hal::CaptureMicSource::kHeadsetMicRight);
    frontend.stop();
}

LUMA_TEST(K07_AudioDiagnosticsCountersPropagateFromHalToFrontEnd) {
    auto cap_dev = std::make_shared<luma::hal::MockAudioDevice>(0);
    cap_dev->setDiagnosticsCounters(4, 17, 2);

    luma::hal::AudioConfig open_cfg{};
    open_cfg.direction = luma::hal::AudioDirection::kCapture;
    open_cfg.capture_mic_source = luma::hal::CaptureMicSource::kHeadsetMicRight;
    LUMA_EXPECT_TRUE(cap_dev->open(open_cfg).ok());

    const auto hal_diag = cap_dev->diagnostics();
    LUMA_EXPECT_EQ(hal_diag.i2c_fix_count, uint64_t{4});
    LUMA_EXPECT_EQ(hal_diag.i2c_retry_count, uint64_t{17});
    LUMA_EXPECT_EQ(hal_diag.dead_adc_recovery_count, uint64_t{2});
    LUMA_EXPECT_EQ(hal_diag.active_mic_source, luma::hal::CaptureMicSource::kHeadsetMicRight);

    auto kws = std::make_shared<StubKwsEngine>();
    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.audio_cfg.capture_mic_source = luma::hal::CaptureMicSource::kHeadsetMicRight;
    luma::perception::AudioFrontEnd frontend(cap_dev, kws, fe_cfg);

    const auto fe_stats = frontend.stats();
    LUMA_EXPECT_EQ(fe_stats.hal_i2c_fix_count, uint64_t{4});
    LUMA_EXPECT_EQ(fe_stats.hal_i2c_retry_count, uint64_t{17});
    LUMA_EXPECT_EQ(fe_stats.hal_dead_adc_recoveries, uint64_t{2});
    LUMA_EXPECT_EQ(fe_stats.active_mic_source, luma::hal::CaptureMicSource::kHeadsetMicRight);
    LUMA_EXPECT_EQ(frontend.deviceDiagnostics().i2c_retry_count, uint64_t{17});
}

LUMA_TEST_MAIN()
