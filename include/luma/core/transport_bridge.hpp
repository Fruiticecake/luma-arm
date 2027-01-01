#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::core {

// ============================================================================
// V3/V4 Cross-Machine Transport Bridge Interface (Zenoh-ready, zero-dep default)
//
// Architectural invariants:
//   - Local fast-path (20Hz visual servo / SHM zero-copy frames / UDS watchdog)
//     remains strictly on UdsMessageBus + ShmFramePool.
//   - Cross-machine telemetry & remote Agent Queryable RPC go through
//     ITransportBridge so Zenoh (LUMA_ENABLE_ZENOH=ON) or in-proc loopback
//     can be swapped without coupling core/ to external transport SDKs or safety/.
//   - Shared TransportSafetyGate enforces epoch ABA verification, bounded
//     (epoch, cmd_seq) idempotency dedup, and injected SafetyValidatorFn
//     consistently across BOTH InProcTransportBridge and ZenohTransportBridge.
// ============================================================================

enum class TransportQos : uint8_t {
    kDropTelemetry = 0,  // Best-effort drop-oldest telemetry (ArmState / SceneState)
    kBlockRealtime = 1,  // Reliable / ordered control & RPC replies
};

struct TelemetryEnvelope {
    std::string key_expr;
    TransportQos qos = TransportQos::kDropTelemetry;
    SteadyMs timestamp_ms = 0;
    std::vector<uint8_t> payload;
};

struct ToolQueryRequest {
    uint64_t epoch = 0;       // Monotonic session/arbitration epoch (ABA guard)
    uint64_t cmd_seq = 0;     // Caller command sequence (idempotency key, 0 = non-dedup)
    std::string key_expr;     // e.g. "luma/v3/agent/tool/move_pose"
    std::string tool_name;
    std::string args_json;
    SteadyMs issued_ms = 0;
};

struct ToolQueryResponse {
    ErrorCode code = ErrorCode::kOk;
    bool deduplicated = false;
    std::string message;
    std::string result_json;

    bool ok() const noexcept { return code == ErrorCode::kOk; }
};

struct TransportBridgeStats {
    uint64_t telemetry_published = 0;
    uint64_t telemetry_delivered = 0;
    uint64_t telemetry_dropped = 0;
    uint64_t queries_handled = 0;
    uint64_t queries_stale_epoch_rejected = 0;
    uint64_t queries_safety_rejected = 0;
    uint64_t queries_deduplicated = 0;
};

// Matches Zenoh-style key expressions: exact match or trailing "/**" prefix wildcard.
bool matchTransportKeyExpr(const std::string& pattern, const std::string& key_expr) noexcept;

class ITransportBridge {
public:
    using TelemetryCallback = std::function<void(const TelemetryEnvelope&)>;
    using QueryHandler = std::function<ToolQueryResponse(const ToolQueryRequest&)>;
    using SafetyValidatorFn = std::function<Status(const ToolQueryRequest&)>;

    virtual ~ITransportBridge() = default;

    virtual Status open() = 0;
    virtual void close() noexcept = 0;
    virtual bool isOpen() const noexcept = 0;

    virtual Status publishTelemetry(const TelemetryEnvelope& env) = 0;
    virtual uint64_t subscribeTelemetry(const std::string& key_expr, TelemetryCallback cb) = 0;
    virtual void unsubscribeTelemetry(uint64_t sub_id) = 0;

    virtual Status registerQueryable(const std::string& key_expr, QueryHandler handler) = 0;
    virtual ToolQueryResponse queryTool(const ToolQueryRequest& req) = 0;

    virtual void setActiveEpoch(uint64_t epoch) noexcept = 0;
    virtual uint64_t activeEpoch() const noexcept = 0;
    virtual void setSafetyValidator(SafetyValidatorFn validator) = 0;

    virtual TransportBridgeStats stats() const = 0;
};

/**
 * @brief Thread-safe reusable safety gate enforcing epoch ABA protection,
 *        bounded (epoch, cmd_seq) idempotency dedup, and SafetyValidatorFn
 *        prior to invoking any Queryable tool handler.
 */
class TransportSafetyGate final {
public:
    explicit TransportSafetyGate(std::size_t max_dedup_entries = 128) noexcept;

    TransportSafetyGate(const TransportSafetyGate&) = delete;
    TransportSafetyGate& operator=(const TransportSafetyGate&) = delete;

    void setActiveEpoch(uint64_t epoch) noexcept;
    uint64_t activeEpoch() const noexcept;
    void setSafetyValidator(ITransportBridge::SafetyValidatorFn validator);

    ToolQueryResponse execute(const ToolQueryRequest& req,
                              const ITransportBridge::QueryHandler& handler);

    void recordTelemetryPublished() noexcept;
    void recordTelemetryDelivered(uint64_t count = 1) noexcept;
    void recordTelemetryDropped(uint64_t count = 1) noexcept;
    TransportBridgeStats stats() const;

private:
    struct DedupKey {
        uint64_t epoch = 0;
        uint64_t cmd_seq = 0;

        bool operator==(const DedupKey& other) const noexcept {
            return epoch == other.epoch && cmd_seq == other.cmd_seq;
        }
    };

    struct DedupKeyHash {
        std::size_t operator()(const DedupKey& k) const noexcept {
            const std::size_t h1 = std::hash<uint64_t>{}(k.epoch);
            const std::size_t h2 = std::hash<uint64_t>{}(k.cmd_seq);
            return h1 ^ (h2 + 0x9e3779b97f4a7c15ULL + (h1 << 6U) + (h1 >> 2U));
        }
    };

    std::size_t max_dedup_entries_ = 128;
    std::atomic<uint64_t> active_epoch_{0};

    mutable std::mutex mu_;
    ITransportBridge::SafetyValidatorFn safety_validator_;
    std::unordered_map<DedupKey, ToolQueryResponse, DedupKeyHash> dedup_map_;
    std::deque<DedupKey> dedup_order_;
    TransportBridgeStats stats_{};
};

struct InProcTransportBridgeConfig {
    std::size_t max_dedup_entries = 128;
    std::size_t max_telemetry_payload_bytes = 64 * 1024;
};

/**
 * @brief Thread-safe loopback ITransportBridge implementation for zero-dependency builds,
 *        unit tests, and local verification of V3/V4 telemetry/Queryable safety invariants.
 */
class InProcTransportBridge final : public ITransportBridge {
public:
    explicit InProcTransportBridge(InProcTransportBridgeConfig cfg = {}) noexcept;
    ~InProcTransportBridge() override = default;

    InProcTransportBridge(const InProcTransportBridge&) = delete;
    InProcTransportBridge& operator=(const InProcTransportBridge&) = delete;

    Status open() override;
    void close() noexcept override;
    bool isOpen() const noexcept override;

    Status publishTelemetry(const TelemetryEnvelope& env) override;
    uint64_t subscribeTelemetry(const std::string& key_expr, TelemetryCallback cb) override;
    void unsubscribeTelemetry(uint64_t sub_id) override;

    Status registerQueryable(const std::string& key_expr, QueryHandler handler) override;
    ToolQueryResponse queryTool(const ToolQueryRequest& req) override;

    void setActiveEpoch(uint64_t epoch) noexcept override;
    uint64_t activeEpoch() const noexcept override;
    void setSafetyValidator(SafetyValidatorFn validator) override;

    TransportBridgeStats stats() const override;

private:
    struct SubscriptionEntry {
        uint64_t id = 0;
        std::string pattern;
        TelemetryCallback cb;
    };

    struct QueryableEntry {
        std::string pattern;
        QueryHandler handler;
    };

    InProcTransportBridgeConfig cfg_;
    std::atomic<bool> open_{false};
    TransportSafetyGate gate_;

    mutable std::mutex mu_;
    uint64_t next_sub_id_ = 1;
    std::vector<SubscriptionEntry> subs_;
    std::vector<QueryableEntry> queryables_;
};

}  // namespace luma::core
