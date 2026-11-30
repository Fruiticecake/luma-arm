#include "luma/cognition/agent_harness.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>

namespace luma::cognition {

AgentHarness::AgentHarness(const safety::SafetyGuard& safety_guard,
                           std::shared_ptr<IModelProvider> primary_provider,
                           std::shared_ptr<IModelProvider> fallback_provider,
                           HarnessConfig cfg,
                           ClockFn clock_fn)
    : safety_guard_(safety_guard),
      primary_provider_(std::move(primary_provider)),
      fallback_provider_(fallback_provider ? std::move(fallback_provider)
                                           : std::make_shared<RuleFallbackProvider>()),
      cfg_(cfg),
      clock_fn_(std::move(clock_fn)) {
    if (cfg_.max_pending_requests == 0) {
        cfg_.max_pending_requests = 1;
    }
    if (cfg_.circuit_breaker_failures == 0) {
        cfg_.circuit_breaker_failures = 1;
    }
}

AgentHarness::~AgentHarness() {
    stop();
}

core::SteadyMs AgentHarness::nowMs() const {
    return clock_fn_ ? clock_fn_() : core::steadyNowMs();
}

core::Status AgentHarness::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return core::Status::Error(core::ErrorCode::kAlreadyExists,
                                   "AgentHarness already running");
    }
    worker_ = std::thread(&AgentHarness::workerLoop, this);
    return core::Status::Ok();
}

void AgentHarness::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (!was_running && !worker_.joinable()) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(queue_mu_);
        pending_jobs_.clear();
    }
    queue_cv_.notify_all();
    if (worker_.joinable()) {
        worker_.join();
    }
}

uint64_t AgentHarness::invalidateEpoch() noexcept {
    uint64_t new_min = 0;
    {
        std::lock_guard<std::mutex> lock(queue_mu_);
        const uint64_t cur_min = min_valid_epoch_.load(std::memory_order_acquire);
        const uint64_t highest = highest_seen_epoch_.load(std::memory_order_acquire);
        new_min = std::max(cur_min, highest) + 1;
        min_valid_epoch_.store(new_min, std::memory_order_release);
        pending_jobs_.clear();
    }
    {
        std::lock_guard<std::mutex> lock(dedup_mu_);
        has_last_decision_ = false;
        last_decision_hash_ = 0;
        last_decision_ms_ = 0;
    }
    return new_min;
}

core::Status AgentHarness::submitAsync(ModelRequest req, DecisionCallback cb) {
    if (!running_.load(std::memory_order_acquire)) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "AgentHarness is not running");
    }
    if (!cb) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "DecisionCallback is empty");
    }

    {
        std::lock_guard<std::mutex> lock(queue_mu_);
        if (!running_.load(std::memory_order_acquire)) {
            return core::Status::Error(core::ErrorCode::kNotConnected,
                                       "AgentHarness is stopping");
        }

        const uint64_t min_valid = min_valid_epoch_.load(std::memory_order_acquire);
        if (req.request_epoch < min_valid) {
            return core::Status::Error(core::ErrorCode::kCancelled,
                                       "request_epoch already invalidated");
        }

        // B 策略：同 epoch 正在执行或已在等待队列，直接拒绝防重复风暴
        if (has_in_flight_ && in_flight_epoch_ == req.request_epoch) {
            return core::Status::Error(core::ErrorCode::kBusy,
                                       "same epoch request already in flight");
        }
        for (const auto& queued : pending_jobs_) {
            if (queued.req.request_epoch == req.request_epoch) {
                return core::Status::Error(core::ErrorCode::kBusy,
                                           "same epoch request already pending");
            }
        }

        // 有界槽满时的 B+C 混合背压：
        //   - 新请求 epoch <= 队尾 epoch：拒绝新请求（B 策略 kBusy）；
        //   - 新请求 epoch 更新：丢弃最旧过期待发任务（C 策略 Drop-Oldest）。
        if (pending_jobs_.size() >= cfg_.max_pending_requests) {
            if (req.request_epoch <= pending_jobs_.back().req.request_epoch) {
                return core::Status::Error(core::ErrorCode::kBusy,
                                           "harness queue full for non-newer epoch");
            }
            pending_jobs_.pop_front();
        }

        const uint64_t prev_highest = highest_seen_epoch_.load(std::memory_order_acquire);
        if (req.request_epoch > prev_highest) {
            highest_seen_epoch_.store(req.request_epoch, std::memory_order_release);
        }
        pending_jobs_.push_back(PendingJob{std::move(req), std::move(cb)});
    }

    queue_cv_.notify_one();
    return core::Status::Ok();
}

std::string AgentHarness::buildPhysicalConstraintPrompt() const {
    const auto& lim = safety_guard_.limits();
    std::ostringstream oss;
    oss << "Physical safety limits (strict Fail-Closed): "
        << "ID1 base yaw in [" << lim.id1_min_deg << ", " << lim.id1_max_deg << "] deg; "
        << "X in [" << lim.x_min_mm << ", " << lim.x_max_mm << "] mm; "
        << "Y in [" << lim.y_min_mm << ", " << lim.y_max_mm << "] mm; "
        << "Z in [" << lim.z_min_mm << ", " << lim.z_max_mm << "] mm; "
        << "duration_ms >= " << lim.min_duration_ms << " ms.";
    return oss.str();
}

core::Status AgentHarness::precheckDecision(StructuredDecision& decision) const {
    if (decision.suggested_light_percent > 100) {
        decision.suggested_light_percent = 100;
    }
    if (!decision.suggest_move) {
        return core::Status::Ok();
    }

    const core::Status st =
        safety_guard_.validatePose(decision.suggested_lamp_pose, decision.suggested_duration_ms);
    if (!st.ok()) {
        // Fail-Closed：任何越界移动建议在离开 cognition 层前彻底剥离
        decision.suggest_move = false;
        return st;
    }
    return core::Status::Ok();
}

CircuitState AgentHarness::circuitState() const {
    const core::SteadyMs now = nowMs();
    std::lock_guard<std::mutex> lock(circuit_mu_);
    if (circuit_state_ == CircuitState::kOpen && now >= circuit_open_until_ms_) {
        return CircuitState::kHalfOpen;
    }
    return circuit_state_;
}

bool AgentHarness::tryBeginPrimaryAttempt(core::SteadyMs now_ms, bool& is_half_open_probe) {
    is_half_open_probe = false;
    if (!primary_provider_ || !primary_provider_->isAvailable()) {
        return false;
    }

    std::lock_guard<std::mutex> lock(circuit_mu_);
    if (circuit_state_ == CircuitState::kClosed) {
        return true;
    }
    if (circuit_state_ == CircuitState::kOpen) {
        if (now_ms >= circuit_open_until_ms_) {
            circuit_state_ = CircuitState::kHalfOpen;
            half_open_probe_in_flight_ = true;
            is_half_open_probe = true;
            return true;
        }
        return false;
    }
    // kHalfOpen
    if (!half_open_probe_in_flight_) {
        half_open_probe_in_flight_ = true;
        is_half_open_probe = true;
        return true;
    }
    return false;
}

void AgentHarness::recordPrimarySuccess() {
    std::lock_guard<std::mutex> lock(circuit_mu_);
    consecutive_failures_.store(0, std::memory_order_release);
    circuit_state_ = CircuitState::kClosed;
    circuit_open_until_ms_ = 0;
    half_open_probe_in_flight_ = false;
}

void AgentHarness::recordPrimaryFailure(core::SteadyMs now_ms) {
    std::lock_guard<std::mutex> lock(circuit_mu_);
    const uint32_t fails = consecutive_failures_.fetch_add(1, std::memory_order_acq_rel) + 1;
    if (circuit_state_ == CircuitState::kHalfOpen || fails >= cfg_.circuit_breaker_failures) {
        circuit_state_ = CircuitState::kOpen;
        circuit_open_until_ms_ = now_ms + cfg_.circuit_breaker_open_ms;
    }
    half_open_probe_in_flight_ = false;
}

uint64_t AgentHarness::computeDecisionHash(const StructuredDecision& decision) noexcept {
    // FNV-1a 64-bit 轻量指纹：覆盖意图、是否建议移动、亮度与粗粒度坐标
    uint64_t h = 14695981039346656037ULL;
    const auto mix = [&h](uint64_t v) noexcept {
        h ^= v;
        h *= 1099511628211ULL;
    };
    mix(static_cast<uint64_t>(decision.intent));
    mix(decision.suggest_move ? 1ULL : 0ULL);
    mix(static_cast<uint64_t>(decision.suggested_light_percent));
    if (decision.suggest_move) {
        mix(static_cast<uint64_t>(static_cast<int64_t>(std::llround(decision.suggested_lamp_pose.x_mm))));
        mix(static_cast<uint64_t>(static_cast<int64_t>(std::llround(decision.suggested_lamp_pose.y_mm))));
        mix(static_cast<uint64_t>(static_cast<int64_t>(std::llround(decision.suggested_lamp_pose.z_mm))));
    }
    return h;
}

bool AgentHarness::isDuplicateAndUpdate(const StructuredDecision& decision,
                                        core::SteadyMs now_ms) {
    if (cfg_.dedup_window_ms <= 0 || decision.intent == ModelIntent::kNone) {
        return false;
    }

    const uint64_t h = computeDecisionHash(decision);
    std::lock_guard<std::mutex> lock(dedup_mu_);
    if (has_last_decision_ && h == last_decision_hash_ && now_ms >= last_decision_ms_ &&
        (now_ms - last_decision_ms_) < cfg_.dedup_window_ms) {
        return true;
    }
    has_last_decision_ = true;
    last_decision_hash_ = h;
    last_decision_ms_ = now_ms;
    return false;
}

void AgentHarness::workerLoop() {
    while (true) {
        PendingJob job{};
        {
            std::unique_lock<std::mutex> lock(queue_mu_);
            queue_cv_.wait(lock, [this]() {
                return !running_.load(std::memory_order_acquire) || !pending_jobs_.empty();
            });
            if (!running_.load(std::memory_order_acquire) && pending_jobs_.empty()) {
                break;
            }
            if (pending_jobs_.empty()) {
                continue;
            }
            job = std::move(pending_jobs_.front());
            pending_jobs_.pop_front();
            in_flight_epoch_ = job.req.request_epoch;
            has_in_flight_ = true;
        }

        auto finish_job = [this]() {
            {
                std::lock_guard<std::mutex> lock(queue_mu_);
                has_in_flight_ = false;
                in_flight_epoch_ = 0;
            }
            processed_count_.fetch_add(1, std::memory_order_release);
        };

        // 第一道纪元拦截：取任务后、发网前
        if (!running_.load(std::memory_order_acquire) ||
            job.req.request_epoch < min_valid_epoch_.load(std::memory_order_acquire)) {
            finish_job();
            continue;
        }

        if (job.req.physical_constraints_prompt.empty()) {
            job.req.physical_constraints_prompt = buildPhysicalConstraintPrompt();
        }
        if (job.req.timeout_ms == 0) {
            job.req.timeout_ms = cfg_.vlm_timeout_ms;
        }

        HarnessResult result{};
        const core::SteadyMs start_ms = nowMs();
        bool is_half_open_probe = false;
        bool used_primary_ok = false;

        if (tryBeginPrimaryAttempt(start_ms, is_half_open_probe)) {
            (void)is_half_open_probe;
            ModelResponse primary_resp{};
            const core::Status primary_st = primary_provider_->infer(job.req, primary_resp);
            const core::SteadyMs end_ms = nowMs();
            const int64_t elapsed = (end_ms >= start_ms) ? (end_ms - start_ms) : 0;

            if (primary_st.ok() && elapsed <= static_cast<int64_t>(job.req.timeout_ms)) {
                primary_resp.request_epoch = job.req.request_epoch;
                primary_resp.latency_ms = elapsed;
                primary_resp.degraded_to_fallback = false;
                if (primary_resp.provider_name.empty()) {
                    primary_resp.provider_name = primary_provider_->name();
                }
                primary_resp.provider_used = primary_provider_->tier();
                primary_resp.status = primary_st;
                result.response = std::move(primary_resp);
                recordPrimarySuccess();
                used_primary_ok = true;
            } else {
                recordPrimaryFailure(end_ms);
            }
        }

        if (!used_primary_ok) {
            ModelResponse fb_resp{};
            (void)fallback_provider_->infer(job.req, fb_resp);
            fb_resp.request_epoch = job.req.request_epoch;
            fb_resp.degraded_to_fallback = true;
            result.response = std::move(fb_resp);
        }

        // L1 SafetyGuard Fail-Closed 预检
        result.l1_safety_status = precheckDecision(result.response.decision);
        result.safety_intercepted = !result.l1_safety_status.ok();

        {
            std::lock_guard<std::mutex> lock(queue_mu_);
            has_in_flight_ = false;
            in_flight_epoch_ = 0;
        }

        // 第二道纪元拦截：模型返回后、派发回调前（绝不在持锁下调外部回调 CS-002）
        if (!running_.load(std::memory_order_acquire) ||
            job.req.request_epoch < min_valid_epoch_.load(std::memory_order_acquire)) {
            processed_count_.fetch_add(1, std::memory_order_release);
            continue;
        }

        // 指纹去重窗（超范围错误提示不去重，确保用户能感知网络异常）
        if (!result.response.out_of_fallback_scope &&
            isDuplicateAndUpdate(result.response.decision, nowMs())) {
            result.deduplicated = true;
            processed_count_.fetch_add(1, std::memory_order_release);
            continue;
        }

        job.cb(result);
        processed_count_.fetch_add(1, std::memory_order_release);
    }
}

}  // namespace luma::cognition
