#include "test_framework.hpp"

#include "luma/core/types.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/audio_device.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

class StubTtsEngine final : public luma::execution::ITtsEngine {
public:
    explicit StubTtsEngine(uint32_t sample_rate_hz = 16000, double duration_sec = 0.2)
        : sample_rate_hz_(sample_rate_hz), duration_sec_(duration_sec) {}

    void setGateFirstCall(bool gate) {
        std::lock_guard<std::mutex> lock(mu_);
        gate_first_ = gate;
    }

    void releaseGate() {
        {
            std::lock_guard<std::mutex> lock(mu_);
            gate_open_ = true;
        }
        cv_.notify_all();
    }

    bool waitFirstSynthesizeEntered(int timeout_ms) {
        std::unique_lock<std::mutex> lock(mu_);
        return cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms),
                            [&]() { return !texts_.empty(); });
    }

    luma::core::Status synthesize(const std::string& text,
                                  luma::execution::SynthesizedAudio& out_audio) override {
        bool should_wait = false;
        {
            std::lock_guard<std::mutex> lock(mu_);
            texts_.push_back(text);
            should_wait = gate_first_ && (texts_.size() == 1) && !gate_open_;
        }
        cv_.notify_all();

        if (should_wait) {
            std::unique_lock<std::mutex> lock(mu_);
            cv_.wait(lock, [&]() { return gate_open_; });
        }

        const std::size_t n =
            static_cast<std::size_t>(std::llround(static_cast<double>(sample_rate_hz_) * duration_sec_));
        out_audio.sample_rate_hz = sample_rate_hz_;
        out_audio.mono_samples.assign(n, 0.4f);
        return luma::core::Status::Ok();
    }

    bool isReady() const noexcept override { return true; }

    std::vector<std::string> synthesizedTexts() const {
        std::lock_guard<std::mutex> lock(mu_);
        return texts_;
    }

private:
    uint32_t sample_rate_hz_;
    double duration_sec_;
    mutable std::mutex mu_;
    std::condition_variable cv_;
    bool gate_first_ = false;
    bool gate_open_ = false;
    std::vector<std::string> texts_;
};

template <typename Pred>
bool waitUntil(Pred&& pred, int timeout_ms = 2000) {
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

LUMA_TEST(T01_ResampleMonoFloatToStereoS16) {
    // 1. 44100 Hz -> 48000 Hz + 50ms lead-in + 10ms fade
    std::vector<float> in_44k(4410, 0.5f);  // 0.1s @ 44.1kHz
    std::vector<int16_t> out;
    luma::execution::resampleMonoFloatToStereoS16(in_44k, 44100, 48000, 1.0f, 10, 50, out);

    // 50ms lead-in = 2400 frames; 0.1s speech = 4800 frames; total = 7200 stereo frames = 14400 int16
    LUMA_EXPECT_EQ(out.size(), std::size_t{7200 * 2});
    for (std::size_t f = 0; f < 2400; ++f) {
        LUMA_EXPECT_EQ(out[f * 2], int16_t{0});
        LUMA_EXPECT_EQ(out[f * 2 + 1], int16_t{0});
    }
    // 语音首帧淡入为 0，中段接近 0.5*32767，末帧淡出为 0，且 L == R
    LUMA_EXPECT_EQ(out[2400 * 2], int16_t{0});
    LUMA_EXPECT_TRUE(out[4800 * 2] > 16000);
    LUMA_EXPECT_EQ(out[4800 * 2], out[4800 * 2 + 1]);
    LUMA_EXPECT_EQ(out[7199 * 2], int16_t{0});

    // 2. 16000 Hz -> 48000 Hz + 过载限幅保护
    std::vector<float> hot(1600, 3.0f);  // 0.1s @ 16kHz
    luma::execution::resampleMonoFloatToStereoS16(hot, 16000, 48000, 1.0f, 0, 0, out);
    LUMA_EXPECT_EQ(out.size(), std::size_t{4800 * 2});
    LUMA_EXPECT_EQ(out[2400 * 2], int16_t{32767});
    LUMA_EXPECT_EQ(out[2400 * 2 + 1], int16_t{32767});
}

LUMA_TEST(T02_AsyncEnqueueNonBlockingAndTailWindow) {
    auto engine = std::make_shared<StubTtsEngine>(16000, 0.12);
    auto audio = std::make_shared<luma::hal::MockAudioDevice>(5);

    luma::execution::AsyncTtsConfig cfg{};
    cfg.lead_in_silence_ms = 0;
    cfg.speaking_tail_hold_ms = 250;
    cfg.close_when_idle = true;

    luma::execution::AsyncTtsSpeaker speaker(engine, audio, cfg);
    LUMA_EXPECT_TRUE(speaker.start().ok());
    LUMA_EXPECT_FALSE(speaker.isSpeaking());
    LUMA_EXPECT_FALSE(speaker.isSpeakingOrCooling(luma::core::steadyNowMs()));

    const auto t0 = luma::core::steadyNowMs();
    LUMA_EXPECT_TRUE(speaker.enqueue("伴读灯已点亮", false).ok());
    const auto enq_ms = luma::core::steadyNowMs() - t0;
    LUMA_EXPECT_TRUE(enq_ms < 15);

    LUMA_EXPECT_TRUE(waitUntil([&]() { return speaker.stats().spoken_count == 1; }));
    LUMA_EXPECT_TRUE(waitUntil([&]() { return !speaker.isSpeaking() && !audio->isOpen(); }));

    const auto done_ms = luma::core::steadyNowMs();
    LUMA_EXPECT_TRUE(speaker.isSpeakingOrCooling(done_ms + 50));
    LUMA_EXPECT_FALSE(speaker.isSpeakingOrCooling(done_ms + 300));
    LUMA_EXPECT_EQ(audio->drainCount(), uint64_t{1});
    LUMA_EXPECT_TRUE(audio->closeCount() >= uint64_t{1});
    LUMA_EXPECT_TRUE(audio->writtenFramesTotal() > uint64_t{4000});

    speaker.stop();
}

LUMA_TEST(T03_BoundedQueueDropOldest) {
    auto engine = std::make_shared<StubTtsEngine>(16000, 0.05);
    engine->setGateFirstCall(true);
    auto audio = std::make_shared<luma::hal::MockAudioDevice>(0);

    luma::execution::AsyncTtsConfig cfg{};
    cfg.max_queue_size = 2;
    cfg.lead_in_silence_ms = 0;

    luma::execution::AsyncTtsSpeaker speaker(engine, audio, cfg);
    LUMA_EXPECT_TRUE(speaker.start().ok());

    LUMA_EXPECT_TRUE(speaker.enqueue("msg1", false).ok());
    LUMA_EXPECT_TRUE(engine->waitFirstSynthesizeEntered(1000));

    // 此时 msg1 正在后台合成中，队列容量为 2：入队 msg2, msg3, msg4 应丢弃最旧的 msg2
    LUMA_EXPECT_TRUE(speaker.enqueue("msg2", false).ok());
    LUMA_EXPECT_TRUE(speaker.enqueue("msg3", false).ok());
    LUMA_EXPECT_TRUE(speaker.enqueue("msg4", false).ok());
    LUMA_EXPECT_EQ(speaker.pendingQueueSize(), std::size_t{2});

    engine->releaseGate();
    LUMA_EXPECT_TRUE(waitUntil([&]() { return speaker.stats().spoken_count == 3; }));

    const auto texts = engine->synthesizedTexts();
    LUMA_EXPECT_EQ(texts.size(), std::size_t{3});
    LUMA_EXPECT_EQ(texts[0], std::string("msg1"));
    LUMA_EXPECT_EQ(texts[1], std::string("msg3"));
    LUMA_EXPECT_EQ(texts[2], std::string("msg4"));
    LUMA_EXPECT_EQ(speaker.stats().dropped_oldest_count, uint64_t{1});

    speaker.stop();
}

LUMA_TEST(T04_BargeInCancelInterruptsPlayback) {
    // 1.5s 音频 -> 48kHz 72000 帧 -> 75 块 * 12ms = 900ms（若不打断）
    auto engine = std::make_shared<StubTtsEngine>(16000, 1.5);
    auto audio = std::make_shared<luma::hal::MockAudioDevice>(12);

    luma::execution::AsyncTtsConfig cfg{};
    cfg.lead_in_silence_ms = 0;
    cfg.close_when_idle = true;

    luma::execution::AsyncTtsSpeaker speaker(engine, audio, cfg);
    LUMA_EXPECT_TRUE(speaker.start().ok());
    LUMA_EXPECT_TRUE(speaker.enqueue("一段很长的播报用来测试语音打断", false).ok());

    LUMA_EXPECT_TRUE(waitUntil([&]() {
        return speaker.isSpeaking() && audio->writtenFramesTotal() >= uint64_t{960};
    }));

    const auto cancel_t0 = luma::core::steadyNowMs();
    speaker.cancelCurrent();
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        return !speaker.isSpeaking() && speaker.stats().interrupted_count >= 1;
    }, 500));
    const auto cancel_elapsed = luma::core::steadyNowMs() - cancel_t0;
    LUMA_EXPECT_TRUE(cancel_elapsed < 200);
    LUMA_EXPECT_TRUE(audio->dropCount() >= uint64_t{1});
    LUMA_EXPECT_TRUE(audio->writtenFramesTotal() < uint64_t{30000});

    // 验证 interrupt_current=true 抢占播报
    audio->setSimulatedChunkDelayMs(2);
    LUMA_EXPECT_TRUE(speaker.enqueue("新指令优先播报", true).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return speaker.stats().spoken_count == 1; }));

    speaker.stop();
}

LUMA_TEST(T05_ConcurrentStressTSan) {
    auto engine = std::make_shared<luma::execution::ToneFallbackTtsEngine>(16000);
    auto audio = std::make_shared<luma::hal::MockAudioDevice>(1);

    luma::execution::AsyncTtsConfig cfg{};
    cfg.max_queue_size = 4;
    cfg.lead_in_silence_ms = 0;
    cfg.speaking_tail_hold_ms = 50;

    luma::execution::AsyncTtsSpeaker speaker(engine, audio, cfg);
    LUMA_EXPECT_TRUE(speaker.start().ok());

    std::atomic<bool> go{false};
    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t) {
        threads.emplace_back([&, t]() {
            while (!go.load(std::memory_order_acquire)) {
                std::this_thread::yield();
            }
            for (int i = 0; i < 20; ++i) {
                (void)speaker.enqueue("text_" + std::to_string(t) + "_" + std::to_string(i),
                                      (i % 7 == 0));
                if (i % 5 == 0) {
                    speaker.cancelCurrent();
                }
                (void)speaker.isSpeaking();
                (void)speaker.isSpeakingOrCooling(luma::core::steadyNowMs());
                (void)speaker.stats();
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
    }
    go.store(true, std::memory_order_release);
    for (auto& th : threads) {
        th.join();
    }

    speaker.stop();
    LUMA_EXPECT_FALSE(speaker.isRunning());
    LUMA_EXPECT_EQ(speaker.stats().synth_errors, uint64_t{0});
    LUMA_EXPECT_EQ(speaker.stats().audio_errors, uint64_t{0});
}

LUMA_TEST(T05_NormalizeTtsTextForZhEnMapsBrandNameInChineseContext) {
    LUMA_EXPECT_EQ(
        luma::execution::normalizeTtsTextForZhEn("你好，我是 Luma，现在喇叭和麦克风都已经修复好了。"),
        std::string("你好，我是露玛，现在喇叭和麦克风都已经修复好了。"));
    LUMA_EXPECT_EQ(luma::execution::normalizeTtsTextForZhEn("你好 luma 同学"),
                   std::string("你好露玛同学"));
    LUMA_EXPECT_EQ(luma::execution::normalizeTtsTextForZhEn("Hello, I am Luma."),
                   std::string("Hello, I am Luma."));
    LUMA_EXPECT_EQ(luma::execution::normalizeTtsTextForZhEn("这是 luminance 测试"),
                   std::string("这是 luminance 测试"));
}

LUMA_TEST(T06_TransientAudioOpenFailureRetriesAndRecovers) {
    class FlakyOpenAudioDevice final : public luma::hal::IAudioDevice {
    public:
        explicit FlakyOpenAudioDevice(int fail_times) : remaining_failures_(fail_times) {}

        luma::core::Status open(const luma::hal::AudioConfig& cfg) override {
            ++open_attempts_;
            if (remaining_failures_ > 0) {
                --remaining_failures_;
                return luma::core::Status::Error(luma::core::ErrorCode::kIoError,
                                                 "transient i2c-7 nack");
            }
            return inner_.open(cfg);
        }
        void close() noexcept override { inner_.close(); }
        bool isOpen() const noexcept override { return inner_.isOpen(); }
        luma::core::Status writeFrames(const int16_t* pcm, std::size_t frame_count,
                                       uint32_t timeout_ms,
                                       std::size_t& out_written) override {
            return inner_.writeFrames(pcm, frame_count, timeout_ms, out_written);
        }
        luma::core::Status readFrames(int16_t* pcm, std::size_t frame_count, uint32_t timeout_ms,
                                      std::size_t& out_read) override {
            return inner_.readFrames(pcm, frame_count, timeout_ms, out_read);
        }
        luma::core::Status drain() noexcept override { return inner_.drain(); }
        luma::core::Status drop() noexcept override { return inner_.drop(); }
        const luma::hal::AudioConfig& config() const noexcept override {
            return inner_.config();
        }
        int openAttempts() const noexcept { return open_attempts_.load(); }

    private:
        int remaining_failures_ = 0;
        std::atomic<int> open_attempts_{0};
        luma::hal::MockAudioDevice inner_{1};
    };

    auto engine = std::make_shared<StubTtsEngine>(16000, 0.05);
    auto audio = std::make_shared<FlakyOpenAudioDevice>(2);

    luma::execution::AsyncTtsConfig cfg{};
    cfg.lead_in_silence_ms = 0;
    cfg.close_when_idle = true;

    luma::execution::AsyncTtsSpeaker speaker(engine, audio, cfg);
    LUMA_EXPECT_TRUE(speaker.start().ok());
    LUMA_EXPECT_TRUE(speaker.enqueue("重试恢复播报", false).ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return speaker.stats().spoken_count == 1; }, 2000));

    LUMA_EXPECT_EQ(audio->openAttempts(), 3);
    LUMA_EXPECT_EQ(speaker.stats().audio_errors, uint64_t{0});
    speaker.stop();
}

LUMA_TEST_MAIN()
