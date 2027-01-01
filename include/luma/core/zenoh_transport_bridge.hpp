#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_map>

#include "luma/core/transport_bridge.hpp"

namespace luma::core {

struct ZenohTransportBridgeConfig {
    std::string config_json = R"({"mode":"peer","scouting":{"multicast":{"enabled":true,"interface":"auto"}},"transport":{"shared_memory":{"enabled":false}}})";
    std::size_t max_dedup_entries = 128;
    std::size_t max_telemetry_payload_bytes = 64 * 1024;
    uint64_t query_timeout_ms = 2000;
};

/**
 * @brief Optional Zenoh-backed ITransportBridge implementation enabled with
 *        -DLUMA_ENABLE_ZENOH=ON (zenoh-c / zenoh-cpp, Apache-2.0).
 *
 * Enforces identical ABA epoch checking, bounded (epoch, cmd_seq) dedup, and
 * SafetyValidatorFn gating via TransportSafetyGate.
 */
#ifdef LUMA_HAS_ZENOH
class ZenohTransportBridge final : public ITransportBridge {
public:
    explicit ZenohTransportBridge(ZenohTransportBridgeConfig cfg = {});
    ~ZenohTransportBridge() override;

    ZenohTransportBridge(const ZenohTransportBridge&) = delete;
    ZenohTransportBridge& operator=(const ZenohTransportBridge&) = delete;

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
    struct Impl;
    ZenohTransportBridgeConfig cfg_;
    TransportSafetyGate gate_;
    std::atomic<bool> open_{false};
    std::mutex mu_;
    std::unique_ptr<Impl> impl_;
};
#endif

}  // namespace luma::core
