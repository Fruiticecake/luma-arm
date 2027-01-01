#pragma once

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "luma/core/transport_bridge.hpp"

namespace luma::core {

// ============================================================================
// Zero-External-Dependency POSIX TCP JSON-Line ITransportBridge Server
//
// Shared wire contract (UTF-8, '\n'-delimited):
//   Telemetry (Board -> Host):
//     {"type":"telemetry","key":"luma/v3/telemetry/...","ts_ms":123,"data":{...}}\n
//   RPC Query (Host -> Board):
//     {"type":"query","id":"...","epoch":1,"cmd_seq":1,"key":"luma/v3/agent/tool/...",
//      "tool":"...","args":{...},"issued_ms":123}\n
//   RPC Reply (Board -> Host):
//     {"type":"reply","id":"...","code":"ok|invalid_arg|safety_violation|busy|cancelled|
//      timeout|not_found|error","deduplicated":false,"message":"...","result":{...}}\n
//
// Every incoming query passes through TransportSafetyGate (ABA epoch check,
// bounded (epoch, cmd_seq) dedup, and injected SafetyValidatorFn) before
// invoking any registered Queryable handler.
// ============================================================================
struct TcpJsonBridgeConfig {
    std::string bind_address = "0.0.0.0";
    uint16_t port = 17447;  // 0 = OS-assigned ephemeral port (for loopback tests)
    std::size_t max_dedup_entries = 128;
    std::size_t max_telemetry_payload_bytes = 64 * 1024;
    std::size_t max_line_bytes = 256 * 1024;
    std::size_t max_clients = 16;
    std::size_t max_client_telemetry_queue = 64;
    std::size_t query_worker_threads = 2;
    int poll_interval_ms = 25;
};

class TcpJsonBridge final : public ITransportBridge {
public:
    explicit TcpJsonBridge(TcpJsonBridgeConfig cfg = {});
    ~TcpJsonBridge() override;

    TcpJsonBridge(const TcpJsonBridge&) = delete;
    TcpJsonBridge& operator=(const TcpJsonBridge&) = delete;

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

    uint16_t boundPort() const noexcept;
    std::size_t clientCount() const noexcept;

    static const char* errorCodeToWireString(ErrorCode code) noexcept;
    static std::string escapeJsonString(const std::string& raw);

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

    struct OutboundChunk {
        std::string data;
        std::size_t offset = 0;
        bool droppable = false;
    };

    struct ClientState {
        int fd = -1;
        std::string recv_buf;
        std::deque<OutboundChunk> send_queue;
        std::size_t droppable_queued = 0;
    };

    struct PendingQueryJob {
        int client_fd = -1;
        std::string request_id;
        ToolQueryRequest request;
    };

    void ioLoop();
    void workerLoop();
    void wakeIoLoop() noexcept;
    void drainWakePipe() noexcept;
    void acceptPendingClients();
    void handleClientReadable(int client_fd);
    bool handleClientWritable(int client_fd);
    void processClientLine(int client_fd, const std::string& line);
    void enqueueReply(int client_fd, const std::string& id, const ToolQueryResponse& resp);
    void enqueueRawLine(int client_fd, std::string line, bool droppable);
    void removeClientLocked(int client_fd) noexcept;
    QueryHandler findQueryable(const std::string& key_expr) const;

    TcpJsonBridgeConfig cfg_;
    TransportSafetyGate gate_;

    std::atomic<bool> open_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<std::size_t> client_count_{0};

    int listen_fd_ = -1;
    int wake_pipe_[2] = {-1, -1};

    mutable std::mutex registry_mu_;
    uint64_t next_sub_id_ = 1;
    std::vector<SubscriptionEntry> subs_;
    std::vector<QueryableEntry> queryables_;

    mutable std::mutex clients_mu_;
    std::unordered_map<int, ClientState> clients_;

    std::mutex job_mu_;
    std::condition_variable job_cv_;
    std::deque<PendingQueryJob> job_queue_;

    std::thread io_thread_;
    std::vector<std::thread> workers_;
};

}  // namespace luma::core
