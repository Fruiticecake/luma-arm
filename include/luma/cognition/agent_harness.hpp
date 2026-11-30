#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "luma/cognition/model_provider.hpp"
#include "luma/core/types.hpp"
#include "luma/safety/safety_guard.hpp"

namespace luma::cognition {

enum class CircuitState : uint8_t {
    kClosed = 0,    // 正常通行云端主路
    kOpen = 1,      // 已熔断，熔断窗口内 0ms 直切本地规则兜底
    kHalfOpen = 2,  // 窗口期满，放行 1 次探针试探云端是否恢复
};

struct HarnessConfig {
    uint32_t vlm_timeout_ms = 5000;            // 单次推理硬超时预算
    uint32_t circuit_breaker_failures = 3;     // 连续失败 N 次触发熔断
    int64_t circuit_breaker_open_ms = 60000;   // 熔断打开时长（默认 60s）
    int64_t dedup_window_ms = 1500;            // 同语义决策去重冷却窗
    std::size_t max_pending_requests = 1;      // 有界等待槽（默认 1 槽：B+C 混合背压）
};

struct HarnessResult {
    ModelResponse response{};
    core::Status l1_safety_status = core::Status::Ok();
    bool safety_intercepted = false;           // L1 SafetyGuard Fail-Closed 拦截标志
    bool deduplicated = false;
};

using DecisionCallback = std::function<void(const HarnessResult&)>;
using ClockFn = std::function<core::SteadyMs()>;

// ============================================================================
// AgentHarness：端云认知四级安全护栏与异步容错调度器
//
// 核心职责与机制：
//   1. 异步隔离：独立 worker_ 线程执行阻塞推理，submitAsync() 永不阻塞状态机主循环；
//   2. 1 槽位 B+C 混合背压：同 epoch 重复提交返回 kBusy 防风暴，更新 epoch 顶掉过期待发任务；
//   3. 熔断器（Closed / Open / Half-Open）：云端连败触发熔断，窗口内 0ms 切本地规则兜底；
//   4. 双端 epoch 拦截 + L1 SafetyGuard Fail-Closed 预检 + 1500ms 指纹去重；
//   5. 严守 CS-002：绝不在持锁状态下调用 IModelProvider::infer() 或外部 DecisionCallback。
// ============================================================================
class AgentHarness {
public:
    AgentHarness(const safety::SafetyGuard& safety_guard,
                 std::shared_ptr<IModelProvider> primary_provider,
                 std::shared_ptr<IModelProvider> fallback_provider,
                 HarnessConfig cfg = {},
                 ClockFn clock_fn = {});
    ~AgentHarness();

    AgentHarness(const AgentHarness&) = delete;
    AgentHarness& operator=(const AgentHarness&) = delete;

    core::Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

    // 递增并作废所有低于新纪元的在途/排队旧请求，同时复位去重缓存
    uint64_t invalidateEpoch() noexcept;
    uint64_t minValidEpoch() const noexcept {
        return min_valid_epoch_.load(std::memory_order_acquire);
    }

    // 非阻塞提交异步认知请求：
    //   - 未启动返回 kNotConnected；
    //   - request_epoch 过时返回 kCancelled；
    //   - 同 epoch 正在执行或等待中返回 kBusy（B 策略防风暴）；
    //   - 队列满且新请求 epoch 更新时，丢弃最旧过期待发任务（C 策略 Drop-Oldest）。
    core::Status submitAsync(ModelRequest req, DecisionCallback cb);

    // 动态生成物理红线 Prompt（唯一事实源直接来自 SafetyGuard::limits()）
    std::string buildPhysicalConstraintPrompt() const;

    // 同步 L1 安全预检入口（Fail-Closed：越界时强制剥离 suggest_move）
    core::Status precheckDecision(StructuredDecision& decision) const;

    // 熔断器可观测状态与已完成任务计数
    CircuitState circuitState() const;
    uint32_t consecutiveFailures() const noexcept {
        return consecutive_failures_.load(std::memory_order_acquire);
    }
    uint64_t processedCount() const noexcept {
        return processed_count_.load(std::memory_order_acquire);
    }

private:
    struct PendingJob {
        ModelRequest req;
        DecisionCallback cb;
    };

    core::SteadyMs nowMs() const;
    void workerLoop();
    bool tryBeginPrimaryAttempt(core::SteadyMs now_ms, bool& is_half_open_probe);
    void recordPrimarySuccess();
    void recordPrimaryFailure(core::SteadyMs now_ms);
    bool isDuplicateAndUpdate(const StructuredDecision& decision, core::SteadyMs now_ms);
    static uint64_t computeDecisionHash(const StructuredDecision& decision) noexcept;

    const safety::SafetyGuard& safety_guard_;
    std::shared_ptr<IModelProvider> primary_provider_;
    std::shared_ptr<IModelProvider> fallback_provider_;
    HarnessConfig cfg_;
    ClockFn clock_fn_;

    std::atomic<bool> running_{false};
    std::atomic<uint64_t> min_valid_epoch_{1};
    std::atomic<uint64_t> highest_seen_epoch_{0};
    std::atomic<uint64_t> processed_count_{0};

    mutable std::mutex queue_mu_;
    std::condition_variable queue_cv_;
    std::deque<PendingJob> pending_jobs_;
    uint64_t in_flight_epoch_ = 0;
    bool has_in_flight_ = false;
    std::thread worker_;

    mutable std::mutex circuit_mu_;
    CircuitState circuit_state_ = CircuitState::kClosed;
    std::atomic<uint32_t> consecutive_failures_{0};
    core::SteadyMs circuit_open_until_ms_ = 0;
    bool half_open_probe_in_flight_ = false;

    mutable std::mutex dedup_mu_;
    bool has_last_decision_ = false;
    uint64_t last_decision_hash_ = 0;
    core::SteadyMs last_decision_ms_ = 0;
};

}  // namespace luma::cognition
