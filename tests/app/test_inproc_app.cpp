#include "luma/algo/homography_mapper.hpp"
#include "luma/app/inproc_app.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/post_reading_curiosity_skill.hpp"
#include "luma/app/latest_frame_slot.hpp"
#include "luma/cognition/cloud_vlm_provider.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/perception/kws_engine.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using luma::app::InProcApp;
using luma::app::InProcAppConfig;
using luma::app::LatestFrameSlot;
using luma::app::MockArmExecutor;
using luma::cognition::CloudVlmConfig;
using luma::cognition::CloudVlmProvider;
using luma::cognition::HttpResponse;
using luma::cognition::IHttpClient;
using luma::core::BookOffsetMsg;
using luma::core::ErrorCode;
using luma::core::SafetyEventMsg;
using luma::core::SafetyLayer;
using luma::core::SafetyViolationCode;
using luma::core::SkillAction;
using luma::core::SkillCmdMsg;
using luma::core::Status;
using luma::core::SteadyMs;
using luma::core::TopicId;
using luma::perception::Detection;
using luma::safety::SafetyGuard;
using luma::safety::SafetyLimits;
using luma::skills::ReadingState;
using luma::skills::VoiceCommandEvent;
using luma::skills::VoiceCommandType;

namespace {

class MockVlmHttp final : public IHttpClient {
public:
    using Handler = std::function<Status(HttpResponse&)>;

    explicit MockVlmHttp(Handler h) : handler_(std::move(h)) {}

    Status postJson(const std::string&,
                    const std::vector<std::pair<std::string, std::string>>&,
                    const std::string&,
                    uint32_t,
                    uint32_t,
                    HttpResponse& out_resp) override {
        return handler_(out_resp);
    }

private:
    Handler handler_;
};

std::vector<Detection> makeReadingDetections() {
    return {
        {0, "person", 0.92f, 80.0f, 40.0f, 320.0f, 440.0f},
        {73, "book", 0.88f, 220.0f, 240.0f, 420.0f, 410.0f},
    };
}

template <typename Pred>
bool waitUntil(Pred&& pred, int timeout_ms = 2000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return pred();
}

}  // namespace

// ----------------------------------------------------------------------------
// A01: 无光感传感器 (lux=-1) 全链路闭环：检测 -> 3s 防抖 -> Cloud VLM -> 伴读追踪 -> 合书 5s 退场
// ----------------------------------------------------------------------------
LUMA_TEST(A01_FullStackBedsideReadingE2EWithoutLuxSensor) {
    std::atomic<SteadyMs> fake_now{1000};
    auto http = std::make_shared<MockVlmHttp>([](HttpResponse& resp) {
        resp.status_code = 200;
        resp.body =
            R"({"choices":[{"message":{"content":"{\"intent\":\"confirm_reading\",\"confidence\":0.94,\"suggest_move\":false,\"suggested_light_percent\":75,\"reply_tts\":\"已开启护眼伴读\"}"}}]})";
        return Status::Ok();
    });

    CloudVlmConfig vlm_cfg{};
    vlm_cfg.api_key_override = "mock-key";
    auto cloud = std::make_shared<CloudVlmProvider>(vlm_cfg, http);

    SafetyLimits limits{};
    auto executor = std::make_shared<MockArmExecutor>(limits);

    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;  // 未接 BH1750，按暗光允许伴读
    cfg.reading_cfg.treat_missing_lux_as_dark = true;
    cfg.reading_cfg.book_lost_confirm_ms = 5000;
    cfg.enable_auto_tick = false;  // 虚拟时钟下由 pushTick 确定性驱动

    InProcApp app(limits, executor, cloud, cfg, [&]() { return fake_now.load(); });

    std::atomic<int> bus_cmd_count{0};
    auto sub = app.bus().subscribeTyped<SkillCmdMsg>(
        TopicId::kMotionSkillCmd, [&](const SkillCmdMsg&) { bus_cmd_count.fetch_add(1); });

    LUMA_EXPECT_TRUE(app.start().ok());
    LUMA_EXPECT_EQ(app.currentState(), ReadingState::kIdle);

    // 1. 首帧出现人+书 (t=1000ms) -> kOrienting -> kLookAtYaw 完成 -> kObserving
    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));

    // 2. 持续看到人+书满 3000ms (t=4000ms) -> 防抖翻转 -> 异步 VLM -> 逼近 -> kIlluminatingTrack
    fake_now.store(4000);
    app.pushRawDetections(makeReadingDetections(), 4000, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));
    LUMA_EXPECT_TRUE(app.isTrackingActive());
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(75));
    LUMA_EXPECT_EQ(executor->lastTts(), std::string("已开启护眼伴读"));

    // 3. 快环视觉伺服：推送书本偏移，验证追踪伺服步进且位姿绝对合法
    SafetyGuard guard(limits);
    BookOffsetMsg offset{};
    offset.timestamp_ms = 4100;
    offset.dx_norm = 0.25f;
    offset.dy_norm = -0.20f;
    offset.confidence = 0.90f;
    offset.valid = 1;
    app.pushBookOffset(offset);
    LUMA_EXPECT_EQ(executor->servoSteps(), static_cast<uint64_t>(1));
    LUMA_EXPECT_TRUE(guard.validatePose(executor->currentPose(), 300).ok());

    // 4. 合书（检测不到书）持续 5000ms -> kRetreating -> kHome 完成 -> 回 kIdle
    fake_now.store(10000);
    app.pushRawDetections({{0, "person", 0.90f, 80.0f, 40.0f, 320.0f, 440.0f}}, 10000, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.stats().scenes_processed >= 3; }));
    LUMA_EXPECT_EQ(app.currentState(), ReadingState::kIlluminatingTrack);

    fake_now.store(15000);
    app.pushTick(15000);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kIdle; }));
    LUMA_EXPECT_FALSE(app.isTrackingActive());
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(0));
    LUMA_EXPECT_TRUE(bus_cmd_count.load() > 0);

    sub.reset();
    app.stop();
}

// ----------------------------------------------------------------------------
// A02: 云端 HTTP 503 断网 -> 自动降级本地 RuleFallback，伴读照样正常开灯
// ----------------------------------------------------------------------------
LUMA_TEST(A02_CloudFailureDegradesGracefullyInFullApp) {
    std::atomic<SteadyMs> fake_now{1000};
    auto http = std::make_shared<MockVlmHttp>([](HttpResponse& resp) {
        resp.status_code = 503;
        return Status::Ok();
    });

    CloudVlmConfig vlm_cfg{};
    vlm_cfg.api_key_override = "mock-key";
    auto cloud = std::make_shared<CloudVlmProvider>(vlm_cfg, http);

    SafetyLimits limits{};
    auto executor = std::make_shared<MockArmExecutor>(limits);
    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.enable_auto_tick = false;

    InProcApp app(limits, executor, cloud, cfg, [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(app.start().ok());

    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));

    fake_now.store(4000);
    app.pushRawDetections(makeReadingDetections(), 4000, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(75));

    app.stop();
}

// ----------------------------------------------------------------------------
// A03: 语音喊停在 VLM 请求途中打断 -> invalidateEpoch() 彻底拦截延迟回包
// ----------------------------------------------------------------------------
LUMA_TEST(A03_VoiceStopMidVlmDropsLateResponse) {
    std::atomic<SteadyMs> fake_now{1000};
    std::mutex gate_mu;
    std::condition_variable gate_cv;
    bool vlm_entered = false;
    bool allow_vlm_return = false;

    auto http = std::make_shared<MockVlmHttp>([&](HttpResponse& resp) {
        {
            std::unique_lock<std::mutex> lock(gate_mu);
            vlm_entered = true;
            gate_cv.notify_all();
            gate_cv.wait(lock, [&]() { return allow_vlm_return; });
        }
        resp.status_code = 200;
        resp.body =
            R"({"choices":[{"message":{"content":"{\"intent\":\"confirm_reading\",\"confidence\":0.9,\"suggest_move\":false,\"suggested_light_percent\":75,\"reply_tts\":\"迟到开灯\"}"}}]})";
        return Status::Ok();
    });

    CloudVlmConfig vlm_cfg{};
    vlm_cfg.api_key_override = "mock-key";
    auto cloud = std::make_shared<CloudVlmProvider>(vlm_cfg, http);

    SafetyLimits limits{};
    auto executor = std::make_shared<MockArmExecutor>(limits);
    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.enable_auto_tick = false;

    InProcApp app(limits, executor, cloud, cfg, [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(app.start().ok());

    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));

    fake_now.store(4000);
    app.pushRawDetections(makeReadingDetections(), 4000, 1);
    {
        std::unique_lock<std::mutex> lock(gate_mu);
        LUMA_EXPECT_TRUE(
            gate_cv.wait_for(lock, std::chrono::seconds(2), [&]() { return vlm_entered; }));
    }

    // 用户喊停 -> 状态切回 kIdle，invalidateEpoch 作废正在路上的 VLM 请求
    app.pushVoiceCommand({4200, VoiceCommandType::kStop, false, 0.0f});
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kIdle; }));

    // 放行迟到的 VLM 回包，确认机械臂绝不会二次开启伴读
    {
        std::lock_guard<std::mutex> lock(gate_mu);
        allow_vlm_return = true;
    }
    gate_cv.notify_all();
    std::this_thread::sleep_for(std::chrono::milliseconds(40));

    LUMA_EXPECT_EQ(app.currentState(), ReadingState::kIdle);
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(0));

    app.stop();
}

// ----------------------------------------------------------------------------
// A04: 严重安全事件就地熔断静止，人工恢复归位
// ----------------------------------------------------------------------------
LUMA_TEST(A04_SafetyFaultHaltsTrackingAndRecoversOnResume) {
    std::atomic<SteadyMs> fake_now{1000};
    SafetyLimits limits{};
    auto executor = std::make_shared<MockArmExecutor>(limits);
    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.enable_auto_tick = false;

    InProcApp app(limits, executor, nullptr, cfg, [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(app.start().ok());

    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));
    fake_now.store(4000);
    app.pushRawDetections(makeReadingDetections(), 4000, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));

    SafetyEventMsg crit{};
    crit.timestamp_ms = 5000;
    crit.code = SafetyViolationCode::kHeadExclusionZone;
    crit.severity = 2;
    crit.source_layer = SafetyLayer::kExecutionFinalGate;
    app.pushSafetyEvent(crit);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kSafeFault; }));
    LUMA_EXPECT_FALSE(app.isTrackingActive());

    app.pushVoiceCommand({6000, VoiceCommandType::kResume, false, 0.0f});
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kIdle; }));

    app.stop();
}

// ----------------------------------------------------------------------------
// A05: LatestFrameSlot Drop-Oldest 多线程 TSan 压力测试
// ----------------------------------------------------------------------------
LUMA_TEST(A05_LatestFrameSlotDropOldestUnderTSan) {
    LatestFrameSlot<int> slot;
    std::atomic<bool> done{false};
    std::vector<int> consumed;

    std::thread producer([&]() {
        for (int i = 1; i <= 300; ++i) {
            slot.publish(i);
            std::this_thread::sleep_for(std::chrono::microseconds(100));
        }
        done.store(true, std::memory_order_release);
        slot.close();
    });

    std::thread consumer([&]() {
        int val = 0;
        while (slot.waitTake(val, 50)) {
            if (!consumed.empty()) {
                LUMA_EXPECT_TRUE(val > consumed.back());
            }
            consumed.push_back(val);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });

    producer.join();
    consumer.join();
    LUMA_EXPECT_TRUE(done.load());
    LUMA_EXPECT_EQ(slot.publishedCount(), static_cast<uint64_t>(300));
    LUMA_EXPECT_TRUE(slot.droppedCount() > 0);
    LUMA_EXPECT_FALSE(consumed.empty());
}

// ----------------------------------------------------------------------------
// A06: AudioFrontEnd KWS 唤醒 (kIdle->kOrienting) 与伴读中语音打断 (kIlluminatingTrack->kIdle)
// ----------------------------------------------------------------------------
LUMA_TEST(A06_VoiceWakeAndStopInterruptIntegration) {
    class ScriptedKwsEngine final : public luma::perception::IKwsEngine {
    public:
        void arm(std::string kw) {
            std::lock_guard<std::mutex> lock(mu_);
            next_kw_ = std::move(kw);
        }
        bool isReady() const noexcept override { return true; }
        uint32_t sampleRateHz() const noexcept override { return 16000; }
        bool feedAudio(const float*, std::size_t, std::string& out_kw, float& out_score) override {
            std::lock_guard<std::mutex> lock(mu_);
            if (next_kw_.empty()) {
                return false;
            }
            out_kw = std::move(next_kw_);
            next_kw_.clear();
            out_score = 0.99f;
            return true;
        }
        void reset() noexcept override {}

    private:
        std::mutex mu_;
        std::string next_kw_;
    };

    std::atomic<SteadyMs> fake_now{1000};
    SafetyLimits limits{};
    auto executor = std::make_shared<MockArmExecutor>(limits);
    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.enable_auto_tick = false;

    InProcApp app(limits, executor, nullptr, cfg, [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(app.start().ok());
    LUMA_EXPECT_EQ(app.currentState(), ReadingState::kIdle);

    auto cap_dev = std::make_shared<luma::hal::MockAudioDevice>(2);
    auto kws = std::make_shared<ScriptedKwsEngine>();
    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.startup_discard_ms = 0;
    fe_cfg.trigger_cooldown_ms = 100;
    fe_cfg.stop_cooldown_ms = 50;
    fe_cfg.enable_half_duplex_gate = false;

    luma::perception::AudioFrontEnd frontend(
        cap_dev, kws, fe_cfg, [&]() { return fake_now.load(std::memory_order_acquire); });

    LUMA_EXPECT_TRUE(frontend.start([&](const luma::perception::AudioEvent& ev) {
        VoiceCommandEvent vcmd{};
        vcmd.timestamp_ms = ev.timestamp_ms;
        vcmd.has_doa = ev.doa_valid;
        vcmd.doa_angle_deg = ev.doa_angle_deg;
        if (ev.command_kind == luma::perception::AudioCommandKind::kWake) {
            vcmd.type = VoiceCommandType::kWake;
            app.pushVoiceCommand(vcmd);
        } else if (ev.command_kind == luma::perception::AudioCommandKind::kStop) {
            vcmd.type = VoiceCommandType::kStop;
            app.pushVoiceCommand(vcmd);
        }
    }).ok());

    // 1. 语音唤醒 "你好露玛" -> kIdle -> kOrienting
    kws->arm("你好露玛");
    cap_dev->setCaptureData(std::vector<int16_t>(960 * 2U, 1000));
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kOrienting; }));

    // 2. 看到人+书并经过 3s 防抖 -> 进入 kIlluminatingTrack 伴读状态
    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));
    fake_now.store(4100);
    app.pushRawDetections(makeReadingDetections(), 4100, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));
    LUMA_EXPECT_TRUE(executor->currentLightPercent() > 0);

    // 3. 语音打断 "停下来" -> 退灯归位回 kIdle
    fake_now.store(5000);
    kws->arm("停下来");
    cap_dev->setCaptureData(std::vector<int16_t>(960 * 2U, 1000));
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kIdle; }));
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(0));

    frontend.stop();
    app.stop();
}

// ----------------------------------------------------------------------------
// A07: V2 SkillRegistry 接入 InProcApp：自然合书事件交棒 + 高优伴读抢占 + 熔断压制
// ----------------------------------------------------------------------------
LUMA_TEST(A07_MultiSkillRegistryPriorityAndEventHandoffInFullApp) {
    class MockCuriositySkill final : public luma::skills::ISkill {
    public:
        std::string name() const override { return "post_reading_curiosity"; }
        int priority() const noexcept override {
            return luma::skills::kPriorityPostReadingCuriosity;
        }
        bool isActive() const noexcept override { return active_; }
        const char* stateName() const noexcept override {
            return active_ ? "kSearchingUser" : "kIdle";
        }
        bool wantsActivateOnDomainEvent(
            const luma::skills::SkillDomainEvent& ev) const noexcept override {
            return !active_ && ev.type == luma::skills::SkillDomainEventType::kReadingSessionEnded;
        }
        luma::skills::SkillStepOutput onSceneState(const luma::core::SceneStateMsg&) override {
            return {};
        }
        luma::skills::SkillStepOutput onVoiceCommand(
            const luma::skills::VoiceCommandEvent&) override {
            return {};
        }
        luma::skills::SkillStepOutput onDomainEvent(
            const luma::skills::SkillDomainEvent& ev) override {
            luma::skills::SkillStepOutput out{};
            if (ev.type == luma::skills::SkillDomainEventType::kReadingSessionEnded) {
                active_ = true;
                luma::core::SkillCmdMsg look{};
                look.cmd_seq = 1;
                look.issued_ms = ev.timestamp_ms;
                look.action = SkillAction::kLookAtYaw;
                look.target_yaw_deg = -12.0f;
                out.cmds.push_back(look);
            }
            return out;
        }
        luma::skills::SkillStepOutput onVlmResult(const luma::skills::VlmConfirmResult&,
                                                  SteadyMs) override {
            return {};
        }
        luma::skills::SkillStepOutput onCmdAck(const luma::core::SkillCmdAckMsg&) override {
            return {};
        }
        luma::skills::SkillStepOutput onTick(SteadyMs) override { return {}; }
        luma::skills::SkillStepOutput onPreempted(luma::skills::PreemptReason, SteadyMs) override {
            active_ = false;
            luma::skills::SkillStepOutput out{};
            out.epoch_invalidated = true;
            return out;
        }

    private:
        bool active_ = false;
    };

    std::atomic<SteadyMs> fake_now{1000};
    SafetyLimits limits{};
    auto executor = std::make_shared<MockArmExecutor>(limits);

    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.reading_cfg.book_lost_confirm_ms = 5000;
    cfg.enable_auto_tick = false;

    InProcApp app(limits, executor, nullptr, cfg, [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(app.registerSkill(std::make_unique<MockCuriositySkill>()).ok());
    LUMA_EXPECT_TRUE(app.start().ok());

    // 1. 伴读开启并进入 kIlluminatingTrack
    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));
    fake_now.store(4000);
    app.pushRawDetections(makeReadingDetections(), 4000, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));
    LUMA_EXPECT_EQ(app.activeSkillName(), std::string("reading_assist"));

    // 2. 合书 5s 退场 -> 自动通过 kReadingSessionEnded 激活低优好奇技能
    fake_now.store(10000);
    app.pushRawDetections({}, 10000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.stats().scenes_processed >= 3; }));
    fake_now.store(15000);
    app.pushTick(15000);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillName() == std::string("post_reading_curiosity"); }));
    LUMA_EXPECT_EQ(app.registryStats().domain_handoffs, uint64_t{1});

    // 3. 好奇探索期间用户再次语音唤醒 -> 高优伴读立刻软抢占接管
    app.pushVoiceCommand({16000, VoiceCommandType::kWake, false, 0.0f});
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillName() == std::string("reading_assist"); }));
    LUMA_EXPECT_EQ(app.registryStats().preemptions, uint64_t{1});

    app.stop();
}

// ----------------------------------------------------------------------------
// A08: 路线 B 离线完整闭环（伴读开灯 -> 合书交棒 -> 寻人 -> 60s/快档刷手机 -> 歪头凝视 -> TTS 吐槽 -> 回位）
// ----------------------------------------------------------------------------
LUMA_TEST(A08_OfflineReadingToPostReadingCuriosity4AFullChain) {
    std::atomic<SteadyMs> fake_now{1000};
    SafetyLimits limits{};
    const luma::safety::SafetyGuard guard(limits);
    auto executor = std::make_shared<MockArmExecutor>(limits);

    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.reading_debounce_cfg = {100, 100};
    cfg.reading_cfg.book_lost_confirm_ms = 300;
    cfg.enable_auto_tick = false;

    luma::skills::PostReadingCuriosityConfig curiosity_cfg{};
    curiosity_cfg.scan_dwell_ms = 200;
    curiosity_cfg.phone_confirm_ms = 500;
    curiosity_cfg.person_lost_ms = 400;
    curiosity_cfg.gaze_hold_ms = 200;
    curiosity_cfg.remind_hold_ms = 200;

    InProcApp app(limits, executor, nullptr, cfg, [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(
        app.registerSkill(
               std::make_unique<luma::skills::PostReadingCuriositySkill>(guard, curiosity_cfg))
            .ok());
    LUMA_EXPECT_TRUE(app.start().ok());

    // 1. 伴读开启并进入 kIlluminatingTrack 亮灯
    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));
    fake_now.store(1200);
    app.pushRawDetections(makeReadingDetections(), 1200, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));
    LUMA_EXPECT_TRUE(executor->currentLightPercent() > 0);

    // 2. 合书退场 -> 熄灯并触发 kReadingSessionEnded 交棒给 PostReadingCuriositySkill
    fake_now.store(2000);
    app.pushRawDetections({}, 2000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.stats().scenes_processed >= 3; }));
    fake_now.store(2400);
    app.pushTick(2400);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillName() == std::string("post_reading_curiosity"); }));
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(0));
    LUMA_EXPECT_EQ(app.activeSkillStateName(), std::string("kSearchingUser"));
    LUMA_EXPECT_EQ(app.registryStats().domain_handoffs, uint64_t{1});

    // 3. 发现人+手机 -> 观察满 phone_confirm_ms -> 离线 RuleFallbackProvider 确认刷手机 -> 4A 两段式
    std::vector<Detection> phone_dets = {
        {0, "person", 0.90f, 100.0f, 80.0f, 400.0f, 450.0f},
        {67, "cell phone", 0.88f, 220.0f, 220.0f, 300.0f, 360.0f},
    };
    fake_now.store(2600);
    app.pushRawDetections(phone_dets, 2600, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillStateName() == std::string("kObservingUser"); }));

    fake_now.store(3200);
    app.pushRawDetections(phone_dets, 3200, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillStateName() == std::string("kPlayfulGaze"); }));
    LUMA_EXPECT_TRUE(executor->currentPose().roll_deg > 10.0f);

    // 4. 凝视 gaze_hold_ms 后仍在刷手机 -> 开口提醒 -> 回位退场
    fake_now.store(3500);
    app.pushTick(3500);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillStateName() == std::string("kPlayfulRemind"); }));
    LUMA_EXPECT_FALSE(executor->lastTts().empty());

    fake_now.store(3800);
    app.pushTick(3800);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.activeSkillName().empty(); }));

    app.stop();
}

// ----------------------------------------------------------------------------
// A09: 单进程全栈桌面整理闭环（伴读开灯 -> 语音 kTidyDesk 软抢占 -> 2 物体依次整理归位 -> 回零）
// ----------------------------------------------------------------------------
LUMA_TEST(A09_VoiceTidyDeskFullLoopAndPreemption) {
    std::atomic<SteadyMs> fake_now{1000};
    SafetyLimits limits{};
    const SafetyGuard guard(limits);
    auto executor = std::make_shared<MockArmExecutor>(limits);

    luma::algo::HomographyMapper homography;
    LUMA_EXPECT_TRUE(homography.fit({
        {0.0f, 0.0f, 160.0f, -40.0f},
        {1.0f, 0.0f, 320.0f, -40.0f},
        {1.0f, 1.0f, 320.0f, 120.0f},
        {0.0f, 1.0f, 160.0f, 120.0f},
    }).ok());

    luma::skills::PickPlaceConfig pcfg{};
    pcfg.align_stable_frames = 1;
    pcfg.max_objects_per_session = 2;

    InProcAppConfig cfg{};
    cfg.lux_override = -1.0f;
    cfg.reading_debounce_cfg = {100, 100};
    cfg.enable_auto_tick = false;

    InProcApp app(limits, executor, nullptr, cfg, [&]() { return fake_now.load(); });
    auto pick = std::make_unique<luma::skills::PickPlaceSkill>(guard, homography, pcfg);
    auto* pick_ptr = pick.get();
    LUMA_EXPECT_TRUE(app.registerSkill(std::move(pick)).ok());
    LUMA_EXPECT_TRUE(app.start().ok());

    // 1. 先进入伴读亮灯状态
    app.pushRawDetections(makeReadingDetections(), 1000, 1);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.currentState() == ReadingState::kObserving; }));
    fake_now.store(1200);
    app.pushRawDetections(makeReadingDetections(), 1200, 1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.currentState() == ReadingState::kIlluminatingTrack; }));
    LUMA_EXPECT_TRUE(executor->currentLightPercent() > 0);

    // 2. 语音触发「整理桌面」-> 软交接关灯并激活 pick_place（MockArmExecutor 同步完成扫描停泊）
    fake_now.store(2000);
    app.pushVoiceCommand({2000, VoiceCommandType::kTidyDesk, false, 0.0f});
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillName() == std::string("pick_place"); }));
    LUMA_EXPECT_EQ(executor->currentLightPercent(), static_cast<uint8_t>(0));
    LUMA_EXPECT_EQ(app.activeSkillStateName(), std::string("kScanningGlobal"));

    // 3. 喂入全局双目标 -> MockArmExecutor 同步完成粗趋近进入 kAligningWrist
    luma::core::DeskObjectsMsg desk1{};
    desk1.timestamp_ms = 2200;
    desk1.seq = 1;
    desk1.count = 2;
    desk1.items[0] = {0.25f, 0.25f, 0.92f, "bottle", 0.0f};
    desk1.items[1] = {0.50f, 0.50f, 0.88f, "cup", 0.0f};
    app.pushDeskObjects(desk1);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillStateName() == std::string("kAligningWrist"); }));

    // 4. 腕眼居中命中 -> 连续自动走完抓取/搬运/放回 slot_0 并回到 kScanningGlobal
    BookOffsetMsg centered{};
    centered.timestamp_ms = 2400;
    centered.seq = 1;
    centered.valid = 1;
    centered.confidence = 0.90f;
    app.pushWristTargetOffset(centered);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillStateName() == std::string("kScanningGlobal"); }));
    LUMA_EXPECT_EQ(pick_ptr->stats().objects_tidied, uint32_t{1});

    // 5. 第二件物体（仅剩 cup）-> 抓取归位 slot_1 后达 max_objects=2 自动回零退回空闲
    luma::core::DeskObjectsMsg desk2{};
    desk2.timestamp_ms = 2800;
    desk2.seq = 2;
    desk2.count = 1;
    desk2.items[0] = {0.50f, 0.50f, 0.88f, "cup", 0.0f};
    app.pushDeskObjects(desk2);
    LUMA_EXPECT_TRUE(
        waitUntil([&]() { return app.activeSkillStateName() == std::string("kAligningWrist"); }));

    centered.timestamp_ms = 3000;
    centered.seq = 2;
    app.pushWristTargetOffset(centered);
    LUMA_EXPECT_TRUE(waitUntil([&]() { return app.activeSkillName().empty(); }));

    LUMA_EXPECT_EQ(pick_ptr->stats().objects_tidied, uint32_t{2});
    LUMA_EXPECT_EQ(app.stats().desk_objects_processed, uint64_t{2});
    LUMA_EXPECT_EQ(app.stats().wrist_targets_processed, uint64_t{2});
    app.stop();
}

LUMA_TEST_MAIN()
