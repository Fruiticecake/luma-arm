#include "luma/core/transport_bridge.hpp"

#include <algorithm>
#include <utility>

namespace luma::core {

bool matchTransportKeyExpr(const std::string& pattern, const std::string& key_expr) noexcept {
    if (pattern.empty() || key_expr.empty()) {
        return false;
    }
    if (pattern == key_expr) {
        return true;
    }
    if (pattern == "**") {
        return true;
    }
    constexpr const char kSuffix[] = "/**";
    constexpr std::size_t kSuffixLen = 3;
    if (pattern.size() > kSuffixLen &&
        pattern.compare(pattern.size() - kSuffixLen, kSuffixLen, kSuffix) == 0) {
        const std::size_t prefix_len = pattern.size() - kSuffixLen;
        if (key_expr.size() >= prefix_len &&
            key_expr.compare(0, prefix_len, pattern, 0, prefix_len) == 0) {
            return key_expr.size() == prefix_len || key_expr[prefix_len] == '/';
        }
    }
    return false;
}

// ============================================================================
// TransportSafetyGate
// ============================================================================
TransportSafetyGate::TransportSafetyGate(std::size_t max_dedup_entries) noexcept
    : max_dedup_entries_(max_dedup_entries == 0 ? 1U : max_dedup_entries) {}

void TransportSafetyGate::setActiveEpoch(uint64_t epoch) noexcept {
    active_epoch_.store(epoch, std::memory_order_release);
}

uint64_t TransportSafetyGate::activeEpoch() const noexcept {
    return active_epoch_.load(std::memory_order_acquire);
}

void TransportSafetyGate::setSafetyValidator(ITransportBridge::SafetyValidatorFn validator) {
    std::lock_guard<std::mutex> lock(mu_);
    safety_validator_ = std::move(validator);
}

ToolQueryResponse TransportSafetyGate::execute(const ToolQueryRequest& req,
                                               const ITransportBridge::QueryHandler& handler) {
    if (req.key_expr.empty()) {
        return ToolQueryResponse{ErrorCode::kInvalidArg, false, "Query key_expr must not be empty",
                                 ""};
    }

    // 1. Epoch ABA check: reject stale-epoch remote Agent commands before anything else.
    const uint64_t cur_epoch = active_epoch_.load(std::memory_order_acquire);
    if (req.epoch < cur_epoch) {
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.queries_stale_epoch_rejected;
        return ToolQueryResponse{ErrorCode::kCancelled, false, "Stale epoch rejected by ABA guard",
                                 ""};
    }

    ITransportBridge::SafetyValidatorFn validator;
    {
        std::lock_guard<std::mutex> lock(mu_);

        // 2. Bounded cmd_seq idempotency dedup (prevents duplicate physical actuation on retry).
        if (req.cmd_seq != 0) {
            const DedupKey dkey{req.epoch, req.cmd_seq};
            const auto it = dedup_map_.find(dkey);
            if (it != dedup_map_.end()) {
                ++stats_.queries_deduplicated;
                ToolQueryResponse cached = it->second;
                cached.deduplicated = true;
                return cached;
            }
        }
        validator = safety_validator_;
    }

    // 3. Mandatory safety gate before executing any remote Agent tool handler.
    if (validator) {
        const Status vst = validator(req);
        if (!vst.ok()) {
            std::lock_guard<std::mutex> lock(mu_);
            ++stats_.queries_safety_rejected;
            return ToolQueryResponse{vst.code, false, vst.message, ""};
        }
    }

    if (!handler) {
        return ToolQueryResponse{ErrorCode::kNotFound, false,
                                 "No queryable registered for key_expr: " + req.key_expr, ""};
    }

    ToolQueryResponse resp = handler(req);
    resp.deduplicated = false;

    {
        std::lock_guard<std::mutex> lock(mu_);
        ++stats_.queries_handled;
        if (req.cmd_seq != 0) {
            const DedupKey dkey{req.epoch, req.cmd_seq};
            if (dedup_map_.find(dkey) == dedup_map_.end()) {
                while (dedup_order_.size() >= max_dedup_entries_) {
                    const DedupKey oldest = dedup_order_.front();
                    dedup_order_.pop_front();
                    dedup_map_.erase(oldest);
                }
                dedup_order_.push_back(dkey);
            }
            dedup_map_[dkey] = resp;
        }
    }
    return resp;
}

void TransportSafetyGate::recordTelemetryPublished() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    ++stats_.telemetry_published;
}

void TransportSafetyGate::recordTelemetryDelivered(uint64_t count) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    stats_.telemetry_delivered += count;
}

void TransportSafetyGate::recordTelemetryDropped(uint64_t count) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    stats_.telemetry_dropped += count;
}

TransportBridgeStats TransportSafetyGate::stats() const {
    std::lock_guard<std::mutex> lock(mu_);
    return stats_;
}

// ============================================================================
// InProcTransportBridge
// ============================================================================
InProcTransportBridge::InProcTransportBridge(InProcTransportBridgeConfig cfg) noexcept
    : cfg_(cfg), gate_(cfg.max_dedup_entries) {
    if (cfg_.max_dedup_entries == 0) {
        cfg_.max_dedup_entries = 1;
    }
}

Status InProcTransportBridge::open() {
    open_.store(true, std::memory_order_release);
    return Status::Ok();
}

void InProcTransportBridge::close() noexcept {
    open_.store(false, std::memory_order_release);
}

bool InProcTransportBridge::isOpen() const noexcept {
    return open_.load(std::memory_order_acquire);
}

Status InProcTransportBridge::publishTelemetry(const TelemetryEnvelope& env) {
    if (!isOpen()) {
        return Status::Error(ErrorCode::kNotConnected, "Transport bridge is not open");
    }
    if (env.key_expr.empty()) {
        return Status::Error(ErrorCode::kInvalidArg, "Telemetry key_expr must not be empty");
    }
    if (cfg_.max_telemetry_payload_bytes > 0 &&
        env.payload.size() > cfg_.max_telemetry_payload_bytes) {
        gate_.recordTelemetryDropped();
        if (env.qos == TransportQos::kDropTelemetry) {
            return Status::Error(ErrorCode::kQueueFull,
                                 "Oversized telemetry payload dropped by QoS policy");
        }
        return Status::Error(ErrorCode::kInvalidArg, "Telemetry payload exceeds max size");
    }

    std::vector<TelemetryCallback> matched;
    {
        std::lock_guard<std::mutex> lock(mu_);
        gate_.recordTelemetryPublished();
        for (const auto& sub : subs_) {
            if (matchTransportKeyExpr(sub.pattern, env.key_expr) && sub.cb) {
                matched.push_back(sub.cb);
            }
        }
        if (matched.empty()) {
            gate_.recordTelemetryDropped();
            return Status::Ok();
        }
        gate_.recordTelemetryDelivered(matched.size());
    }

    // Invoke subscriber callbacks outside mutex to prevent lock-order inversions / re-entrancy deadlocks.
    for (const auto& cb : matched) {
        cb(env);
    }
    return Status::Ok();
}

uint64_t InProcTransportBridge::subscribeTelemetry(const std::string& key_expr,
                                                   TelemetryCallback cb) {
    if (key_expr.empty() || !cb) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(mu_);
    const uint64_t id = next_sub_id_++;
    subs_.push_back(SubscriptionEntry{id, key_expr, std::move(cb)});
    return id;
}

void InProcTransportBridge::unsubscribeTelemetry(uint64_t sub_id) {
    if (sub_id == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(mu_);
    subs_.erase(std::remove_if(subs_.begin(), subs_.end(),
                               [sub_id](const SubscriptionEntry& s) { return s.id == sub_id; }),
                subs_.end());
}

Status InProcTransportBridge::registerQueryable(const std::string& key_expr, QueryHandler handler) {
    if (key_expr.empty() || !handler) {
        return Status::Error(ErrorCode::kInvalidArg, "Invalid queryable registration");
    }
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& entry : queryables_) {
        if (entry.pattern == key_expr) {
            entry.handler = std::move(handler);
            return Status::Ok();
        }
    }
    queryables_.push_back(QueryableEntry{key_expr, std::move(handler)});
    return Status::Ok();
}

ToolQueryResponse InProcTransportBridge::queryTool(const ToolQueryRequest& req) {
    if (!isOpen()) {
        return ToolQueryResponse{ErrorCode::kNotConnected, false, "Transport bridge is not open",
                                 ""};
    }

    QueryHandler handler;
    {
        std::lock_guard<std::mutex> lock(mu_);
        for (const auto& q : queryables_) {
            if (matchTransportKeyExpr(q.pattern, req.key_expr)) {
                handler = q.handler;
                break;
            }
        }
    }
    return gate_.execute(req, handler);
}

void InProcTransportBridge::setActiveEpoch(uint64_t epoch) noexcept {
    gate_.setActiveEpoch(epoch);
}

uint64_t InProcTransportBridge::activeEpoch() const noexcept {
    return gate_.activeEpoch();
}

void InProcTransportBridge::setSafetyValidator(SafetyValidatorFn validator) {
    gate_.setSafetyValidator(std::move(validator));
}

TransportBridgeStats InProcTransportBridge::stats() const {
    return gate_.stats();
}

}  // namespace luma::core
