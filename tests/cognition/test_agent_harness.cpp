#include "luma/cognition/agent_harness.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <future>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

using luma::cognition::AgentHarness;
using luma::cognition::CircuitState;
using luma::cognition::HarnessConfig;
using luma::cognition::HarnessResult;
using luma::cognition::IModelProvider;
using luma::cognition::ModelIntent;
using luma::cognition::ModelRequest;
using luma::cognition::ModelResponse;
using luma::cognition::ProviderTier;
using luma::cognition::RuleFallbackProvider;
using luma::cognition::StructuredDecision;
using luma::core::ErrorCode;
using luma::core::SceneStateMsg;
using luma::core::Status;
using luma::core::SteadyMs;
using luma::safety::SafetyGuard;

namespace {

SceneStateMsg makeScene(float lux, uint8_t person, uint8_t book, uint8_t phone, uint8_t debounced) {
    SceneStateMsg s{};
    s.ambient_lux = lux;
    s.has_person = person;
    s.has_book = book;
    s.has_phone = phone;
    s.reading_debounced = debounced;
    return s;
}

class MockCloudProvider final : public IModelProvider {
public:
    using Handler = std::function<Status(const ModelRequest&, ModelResponse&)>;

    explicit MockCloudProvider(Handler handler) : handler_(std::move(handler)) {}

    const char* name() const noexcept override { return "MockCloudVlm"; }
    ProviderTier tier() const noexcept override { return ProviderTier::kCloudVlm; }
    bool isAvailable() const noexcept override { return available_.load(); }

    Status infer(const ModelRequest& req, ModelResponse& out_resp) override {
        call_count_.fetch_add(1, std::memory_order_relaxed);
        {
            std::lock_guard<std::mutex> lock(mu_);
            last_prompt_ = req.physical_constraints_prompt;
        }
        return handler_(req, out_resp);
    }

    int callCount() const noexcept { return call_count_.load(std::memory_order_relaxed); }
    std::string lastPrompt() const {
        std::lock_guard<std::mutex> lock(mu_);
        return last_prompt_;
    }

    std::atomic<bool> available_{true};

private:
    Handler handler_;
    std::atomic<int> call_count_{0};
    mutable std::mutex mu_;
    std::string last_prompt_;
};

}  // namespace

// ----------------------------------------------------------------------------
// C01: RuleFallbackProvider 限定作用域兜底 + 超出范围明确报网络异常
// ----------------------------------------------------------------------------
LUMA_TEST(C01_RuleFallbackScopedAndOutOfScopeNetworkError) {
    RuleFallbackProvider fb;

    // 1. 范围内：暗光 + 防抖人书 + 无手机 -> 确认伴读
    ModelRequest req1{};
    req1.request_epoch = 1;
    req1.trigger_reason = "reading_debounced_dark";
    req1.scene_state = makeScene(18.0f, 1, 1, 0, 1);
    ModelResponse resp1{};
    LUMA_EXPECT_TRUE(fb.infer(req1, resp1).ok());
    LUMA_EXPECT_EQ(resp1.decision.intent, ModelIntent::kConfirmReading);
    LUMA_EXPECT_FALSE(resp1.out_of_fallback_scope);
    LUMA_EXPECT_TRUE(resp1.degraded_to_fallback);

    // 2. 范围内：检测到手机 -> 拒绝伴读打扰
    ModelRequest req2 = req1;
    req2.scene_state = makeScene(18.0f, 1, 1, 1, 1);
    ModelResponse resp2{};
    LUMA_EXPECT_TRUE(fb.infer(req2, resp2).ok());
    LUMA_EXPECT_EQ(resp2.decision.intent, ModelIntent::kDenyPlayingPhone);
    LUMA_EXPECT_FALSE(resp2.out_of_fallback_scope);

    // 3. 超出本地规则范围（开放式语音问答）-> 严禁盲猜，明确报网络异常
    ModelRequest req3{};
    req3.request_epoch = 2;
    req3.trigger_reason = "voice_chat";
    req3.user_utterance = "今天深圳天气怎么样";
    ModelResponse resp3{};
    const Status st3 = fb.infer(req3, resp3);
    LUMA_EXPECT_EQ(st3.code, ErrorCode::kNotSupported);
    LUMA_EXPECT_TRUE(resp3.out_of_fallback_scope);
    LUMA_EXPECT_EQ(resp3.decision.intent, ModelIntent::kNone);
    LUMA_EXPECT_FALSE(resp3.decision.suggest_move);
    LUMA_EXPECT_TRUE(resp3.decision.reply_tts.find("网络异常") != std::string::npos);
}

// ----------------------------------------------------------------------------
// C02: 动态红线 Prompt 注入 + L1 SafetyGuard Fail-Closed 拦截幻觉坐标
// ----------------------------------------------------------------------------
LUMA_TEST(C02_DynamicConstraintPromptAndL1SafetyFailClosed) {
    SafetyGuard guard;
    auto cloud = std::make_shared<MockCloudProvider>([](const ModelRequest&, ModelResponse& resp) {
        resp.decision.intent = ModelIntent::kConfirmReading;
        resp.decision.suggest_move = true;
        // 恶意/幻觉坐标：Y = -200, X = 150 -> ID1 = +53.1° > +28° 红线，且 Z = 20mm 砸桌
        resp.decision.suggested_lamp_pose = {150.0f, -200.0f, 20.0f, -60.0f, 0.0f, -30.0f};
        resp.decision.suggested_duration_ms = 1200;
        resp.decision.suggested_light_percent = 120;  // 越界亮度应被钳位到 100
        return Status::Ok();
    });

    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>());
    const std::string prompt = harness.buildPhysicalConstraintPrompt();
    LUMA_EXPECT_TRUE(prompt.find("28") != std::string::npos);
    LUMA_EXPECT_TRUE(prompt.find("60") != std::string::npos);

    LUMA_EXPECT_TRUE(harness.start().ok());

    std::promise<HarnessResult> p;
    auto fut = p.get_future();
    ModelRequest req{};
    req.request_epoch = 1;
    req.trigger_reason = "reading_debounced_dark";
    req.scene_state = makeScene(15.0f, 1, 1, 0, 1);

    LUMA_EXPECT_TRUE(harness.submitAsync(req, [&p](const HarnessResult& r) { p.set_value(r); }).ok());
    LUMA_EXPECT_TRUE(fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    const HarnessResult res = fut.get();

    LUMA_EXPECT_TRUE(res.safety_intercepted);
    LUMA_EXPECT_EQ(res.l1_safety_status.code, ErrorCode::kSafetyViolation);
    LUMA_EXPECT_FALSE(res.response.decision.suggest_move);
    LUMA_EXPECT_EQ(res.response.decision.suggested_light_percent, static_cast<uint8_t>(100));
    LUMA_EXPECT_TRUE(cloud->lastPrompt().find("28") != std::string::npos);

    harness.stop();
}

// ----------------------------------------------------------------------------
// C03: 1 槽位 B+C 混合背压：同 epoch 拒收 kBusy，新 epoch 顶掉过期旧任务
// ----------------------------------------------------------------------------
LUMA_TEST(C03_HybridQueueBackpressureBusyAndDropOldestForNewerEpoch) {
    SafetyGuard guard;
    std::mutex gate_mu;
    std::condition_variable gate_cv;
    bool first_entered = false;
    bool allow_first_finish = false;

    auto cloud = std::make_shared<MockCloudProvider>([&](const ModelRequest& req,
                                                         ModelResponse& resp) {
        if (req.request_epoch == 1) {
            std::unique_lock<std::mutex> lock(gate_mu);
            first_entered = true;
            gate_cv.notify_all();
            gate_cv.wait(lock, [&]() { return allow_first_finish; });
        }
        resp.decision.intent = ModelIntent::kConfirmReading;
        resp.decision.suggested_light_percent = static_cast<uint8_t>(50 + req.request_epoch);
        return Status::Ok();
    });

    HarnessConfig cfg{};
    cfg.max_pending_requests = 1;
    cfg.dedup_window_ms = 0;  // 关闭去重专注验证队列背压
    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>(), cfg);
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::mutex res_mu;
    std::condition_variable res_cv;
    std::vector<uint64_t> delivered_epochs;
    auto on_res = [&](const HarnessResult& r) {
        std::lock_guard<std::mutex> lock(res_mu);
        delivered_epochs.push_back(r.response.request_epoch);
        res_cv.notify_all();
    };

    ModelRequest r1{};
    r1.request_epoch = 1;
    r1.trigger_reason = "reading_debounced_dark";
    LUMA_EXPECT_TRUE(harness.submitAsync(r1, on_res).ok());

    // 等 r1 进入工作线程执行态
    {
        std::unique_lock<std::mutex> lock(gate_mu);
        LUMA_EXPECT_TRUE(gate_cv.wait_for(lock, std::chrono::seconds(2),
                                          [&]() { return first_entered; }));
    }

    // 1. 同 epoch=1 正在运行 -> B 策略返回 kBusy
    LUMA_EXPECT_EQ(harness.submitAsync(r1, on_res).code, ErrorCode::kBusy);

    // 2. epoch=2 占满 1 个等待槽
    ModelRequest r2 = r1;
    r2.request_epoch = 2;
    LUMA_EXPECT_TRUE(harness.submitAsync(r2, on_res).ok());

    // 3. 再次提交同 epoch=2 -> B 策略返回 kBusy
    LUMA_EXPECT_EQ(harness.submitAsync(r2, on_res).code, ErrorCode::kBusy);

    // 4. 提交更新 epoch=3 -> C 策略 Drop-Oldest 顶掉过期的 epoch=2
    ModelRequest r3 = r1;
    r3.request_epoch = 3;
    LUMA_EXPECT_TRUE(harness.submitAsync(r3, on_res).ok());

    // 放行 epoch=1
    {
        std::lock_guard<std::mutex> lock(gate_mu);
        allow_first_finish = true;
    }
    gate_cv.notify_all();

    {
        std::unique_lock<std::mutex> lock(res_mu);
        LUMA_EXPECT_TRUE(res_cv.wait_for(lock, std::chrono::seconds(2),
                                         [&]() { return delivered_epochs.size() == 2; }));
        LUMA_EXPECT_EQ(delivered_epochs[0], static_cast<uint64_t>(1));
        LUMA_EXPECT_EQ(delivered_epochs[1], static_cast<uint64_t>(3));
    }
    LUMA_EXPECT_EQ(cloud->callCount(), 2);  // epoch=2 已被丢弃，未白白调云端

    harness.stop();
}

// ----------------------------------------------------------------------------
// C04: invalidateEpoch() 100% 拦截在途过时回包
// ----------------------------------------------------------------------------
LUMA_TEST(C04_InvalidateEpochDropsInFlightStaleResponse) {
    SafetyGuard guard;
    std::mutex gate_mu;
    std::condition_variable gate_cv;
    bool in_flight = false;
    bool release = false;

    auto cloud = std::make_shared<MockCloudProvider>([&](const ModelRequest&, ModelResponse& resp) {
        {
            std::unique_lock<std::mutex> lock(gate_mu);
            in_flight = true;
            gate_cv.notify_all();
            gate_cv.wait(lock, [&]() { return release; });
        }
        resp.decision.intent = ModelIntent::kConfirmReading;
        return Status::Ok();
    });

    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>());
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::atomic<int> stale_cb_count{0};
    ModelRequest r1{};
    r1.request_epoch = 5;
    r1.trigger_reason = "reading_debounced_dark";
    LUMA_EXPECT_TRUE(
        harness.submitAsync(r1, [&](const HarnessResult&) { stale_cb_count.fetch_add(1); }).ok());

    {
        std::unique_lock<std::mutex> lock(gate_mu);
        LUMA_EXPECT_TRUE(gate_cv.wait_for(lock, std::chrono::seconds(2),
                                          [&]() { return in_flight; }));
    }

    // 模拟用户喊停 -> 失效旧纪元
    const uint64_t new_min = harness.invalidateEpoch();
    LUMA_EXPECT_TRUE(new_min > 5);

    // 放行旧请求
    {
        std::lock_guard<std::mutex> lock(gate_mu);
        release = true;
    }
    gate_cv.notify_all();

    // 再发一个新纪元请求作为同步栅栏，确保旧请求已处理完毕
    std::promise<uint64_t> p;
    auto fut = p.get_future();
    ModelRequest r_new{};
    r_new.request_epoch = new_min;
    r_new.trigger_reason = "reading_debounced_dark";
    LUMA_EXPECT_TRUE(harness
                         .submitAsync(r_new,
                                      [&p](const HarnessResult& r) {
                                          p.set_value(r.response.request_epoch);
                                      })
                         .ok());
    LUMA_EXPECT_TRUE(fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    LUMA_EXPECT_EQ(fut.get(), new_min);
    LUMA_EXPECT_EQ(stale_cb_count.load(), 0);  // 旧回包 100% 被丢弃

    harness.stop();
}

// ----------------------------------------------------------------------------
// C05: 熔断器全生命周期（Closed -> 3 败 Open 60s 直走规则 -> Half-Open 恢复）
// ----------------------------------------------------------------------------
LUMA_TEST(C05_CircuitBreakerOpenBypassAndHalfOpenRecovery) {
    SafetyGuard guard;
    std::atomic<SteadyMs> fake_now{1000};
    std::atomic<bool> cloud_should_fail{true};

    auto cloud = std::make_shared<MockCloudProvider>([&](const ModelRequest&, ModelResponse& resp) {
        if (cloud_should_fail.load()) {
            return Status::Error(ErrorCode::kTimeout, "simulated cloud timeout");
        }
        resp.decision.intent = ModelIntent::kConfirmReading;
        resp.decision.reply_tts = "云端确认伴读";
        return Status::Ok();
    });

    HarnessConfig cfg{};
    cfg.circuit_breaker_failures = 3;
    cfg.circuit_breaker_open_ms = 60000;
    cfg.dedup_window_ms = 0;

    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>(), cfg,
                         [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(harness.start().ok());

    auto runOne = [&](uint64_t epoch, const std::string& trigger) -> HarnessResult {
        std::promise<HarnessResult> p;
        auto fut = p.get_future();
        ModelRequest req{};
        req.request_epoch = epoch;
        req.trigger_reason = trigger;
        req.scene_state = makeScene(15.0f, 1, 1, 0, 1);
        LUMA_EXPECT_TRUE(
            harness.submitAsync(req, [&p](const HarnessResult& r) { p.set_value(r); }).ok());
        LUMA_EXPECT_TRUE(fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
        return fut.get();
    };

    // 连续失败 3 次 -> 触发降级且打开熔断器
    for (uint64_t ep = 1; ep <= 3; ++ep) {
        const auto res = runOne(ep, "reading_debounced_dark");
        LUMA_EXPECT_TRUE(res.response.degraded_to_fallback);
        LUMA_EXPECT_EQ(res.response.decision.intent, ModelIntent::kConfirmReading);
    }
    LUMA_EXPECT_EQ(cloud->callCount(), 3);
    LUMA_EXPECT_EQ(harness.circuitState(), CircuitState::kOpen);

    // 熔断窗口内（+30s）：0 次调云端，超范围请求直接报网络异常
    fake_now.store(31000);
    const auto open_chat = runOne(4, "voice_chat");
    LUMA_EXPECT_EQ(cloud->callCount(), 3);  // 严禁继续打云端
    LUMA_EXPECT_TRUE(open_chat.response.degraded_to_fallback);
    LUMA_EXPECT_TRUE(open_chat.response.out_of_fallback_scope);
    LUMA_EXPECT_TRUE(open_chat.response.decision.reply_tts.find("网络异常") != std::string::npos);

    // 满 60s（1000 + 60000 = 61000）：进入 Half-Open 放行 1 次探针；云端恢复 -> 闭合
    fake_now.store(61000);
    LUMA_EXPECT_EQ(harness.circuitState(), CircuitState::kHalfOpen);
    cloud_should_fail.store(false);
    const auto recovered = runOne(5, "reading_debounced_dark");
    LUMA_EXPECT_EQ(cloud->callCount(), 4);
    LUMA_EXPECT_FALSE(recovered.response.degraded_to_fallback);
    LUMA_EXPECT_EQ(harness.circuitState(), CircuitState::kClosed);
    LUMA_EXPECT_EQ(harness.consecutiveFailures(), static_cast<uint32_t>(0));

    harness.stop();
}

// ----------------------------------------------------------------------------
// C06: 1500ms 指纹去重窗防止同语义重复下令抽搐
// ----------------------------------------------------------------------------
LUMA_TEST(C06_DeduplicationWindowSuppressesRapidIdenticalDecisions) {
    SafetyGuard guard;
    std::atomic<SteadyMs> fake_now{1000};
    auto cloud = std::make_shared<MockCloudProvider>([](const ModelRequest&, ModelResponse& resp) {
        resp.decision.intent = ModelIntent::kConfirmReading;
        resp.decision.suggested_light_percent = 75;
        return Status::Ok();
    });

    HarnessConfig cfg{};
    cfg.dedup_window_ms = 1500;
    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>(), cfg,
                         [&]() { return fake_now.load(); });
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::atomic<int> cb_count{0};
    std::mutex mu;
    std::condition_variable cv;
    auto on_res = [&](const HarnessResult&) {
        cb_count.fetch_add(1);
        std::lock_guard<std::mutex> lock(mu);
        cv.notify_all();
    };

    // t=1000ms: 第 1 次放行
    ModelRequest r1{};
    r1.request_epoch = 1;
    r1.trigger_reason = "reading_debounced_dark";
    LUMA_EXPECT_TRUE(harness.submitAsync(r1, on_res).ok());
    {
        std::unique_lock<std::mutex> lock(mu);
        LUMA_EXPECT_TRUE(
            cv.wait_for(lock, std::chrono::seconds(2), [&]() { return cb_count.load() == 1; }));
    }

    // t=1800ms (差 800ms < 1500ms): 相同语义决策应被去重抑制
    fake_now.store(1800);
    ModelRequest r2 = r1;
    r2.request_epoch = 2;
    LUMA_EXPECT_TRUE(harness.submitAsync(r2, on_res).ok());

    // 用 processedCount 确定性等待 r2 彻底处理完毕，避免睡眠竞争
    for (int i = 0; i < 2000 && harness.processedCount() < 2; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    LUMA_EXPECT_EQ(harness.processedCount(), static_cast<uint64_t>(2));
    LUMA_EXPECT_EQ(cb_count.load(), 1);

    // t=2600ms (差 1600ms >= 1500ms): 过窗后放行
    fake_now.store(2600);
    ModelRequest r3 = r1;
    r3.request_epoch = 3;
    LUMA_EXPECT_TRUE(harness.submitAsync(r3, on_res).ok());
    {
        std::unique_lock<std::mutex> lock(mu);
        LUMA_EXPECT_TRUE(
            cv.wait_for(lock, std::chrono::seconds(2), [&]() { return cb_count.load() == 2; }));
    }
    LUMA_EXPECT_EQ(cb_count.load(), 2);

    harness.stop();
}

// ----------------------------------------------------------------------------
// C07: 多线程并发压力测试（TSan 零数据竞争、零死锁）
// ----------------------------------------------------------------------------
LUMA_TEST(C07_ConcurrentSubmitInvalidateAndCleanShutdown) {
    SafetyGuard guard;
    auto cloud = std::make_shared<MockCloudProvider>([](const ModelRequest&, ModelResponse& resp) {
        resp.decision.intent = ModelIntent::kConfirmReading;
        return Status::Ok();
    });

    HarnessConfig cfg{};
    cfg.dedup_window_ms = 0;
    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>(), cfg);
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::atomic<int> completed{0};
    std::thread producer([&]() {
        for (uint64_t ep = 1; ep <= 200; ++ep) {
            ModelRequest req{};
            req.request_epoch = ep;
            req.trigger_reason = "reading_debounced_dark";
            req.scene_state = makeScene(20.0f, 1, 1, 0, 1);
            (void)harness.submitAsync(req, [&](const HarnessResult&) { completed.fetch_add(1); });
            if (ep % 25 == 0) {
                (void)harness.invalidateEpoch();
            }
        }
    });

    producer.join();
    harness.stop();
    LUMA_EXPECT_FALSE(harness.isRunning());
}

LUMA_TEST_MAIN()
