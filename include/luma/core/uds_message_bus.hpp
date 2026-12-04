#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "luma/core/inproc_event_bus.hpp"
#include "luma/core/message_bus.hpp"
#include "luma/core/types.hpp"
#include "luma/core/uds_protocol.hpp"

namespace luma::core {

struct UdsPeerInfo {
    int fd = -1;
    ProcessId process_id = ProcessId::kUnknown;
    uint32_t sender_pid = 0;
    std::string disconnect_reason;
};

using PeerEventCallback = std::function<void(const UdsPeerInfo&)>;

// ============================================================================
// UdsHubConfig / UdsHubStats
// ============================================================================
struct UdsHubConfig {
    std::string socket_path = "/tmp/luma_bus.sock";
    ProcessId hub_process_id = ProcessId::kMotiond;
    int sndbuf_bytes = 16 * 1024;           // 故意压小内核发送缓冲，防 Bufferbloat
    std::size_t max_high_prio_queue = 64U;  // 单连接高优队列上限，溢出则踢断死锁慢消费者
    int listen_backlog = 16;
    int epoll_wait_ms = 50;
};

struct UdsHubStats {
    uint64_t peers_connected_total = 0;
    uint64_t peers_disconnected_total = 0;
    uint64_t slow_consumers_kicked = 0;
    uint64_t protocol_errors_kicked = 0;
    uint64_t frames_routed = 0;
    uint64_t normal_frames_overwritten = 0;
};

// ============================================================================
// UdsHub：内置于 luma-motiond 的星型 UDS Broker（同时实现 IMessageBus 供本进程零跳使用）
//
// 核心机制：
//   - AF_UNIX + SOCK_STREAM + O_NONBLOCK + Linux epoll + eventfd 零延迟唤醒；
//   - EPOLLRDHUP | EPOLLHUP 毫秒级感知客户端 SIGKILL / 崩溃并锁外回调；
//   - 小 SO_SNDBUF + 每连接三区用户态发送队列（半包防撕裂 / 高优插队 / 高频按 Topic 新顶旧）；
//   - 慢消费者高优队列溢出主动踢断，绝不拖垮 motiond 主控或其他健康进程。
// ============================================================================
class UdsHub final : public IMessageBus {
public:
    explicit UdsHub(UdsHubConfig cfg = {});
    ~UdsHub() override;

    UdsHub(const UdsHub&) = delete;
    UdsHub& operator=(const UdsHub&) = delete;

    void setOnPeerConnected(PeerEventCallback cb);
    void setOnPeerDisconnected(PeerEventCallback cb);

    Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }

    BusSubscription subscribe(TopicId topic, RawHandler handler) override;
    Status publish(TopicId topic, const uint8_t* data, std::size_t len) override;

    std::size_t connectedPeerCount() const;
    UdsHubStats stats() const;
    const std::string& socketPath() const noexcept { return cfg_.socket_path; }

private:
    struct PeerSession {
        int fd = -1;
        ProcessId process_id = ProcessId::kUnknown;
        uint32_t sender_pid = 0;
        bool epollout_armed = false;
        UdsStreamParser parser;
        UdsTxQueue tx_queue;
        std::unordered_set<uint8_t> subscriptions;

        explicit PeerSession(int peer_fd, std::size_t max_high_q)
            : fd(peer_fd), tx_queue(max_high_q) {}
    };

    struct LocalOutboundMsg {
        TopicId topic = TopicId::kSysHeartbeat;
        UdsPriority priority = UdsPriority::kNormal;
        uint32_t seq = 0;
        std::vector<uint8_t> frame_bytes;
    };

    void ioLoop();
    void acceptPendingPeers();
    void handlePeerReadable(int fd);
    void handlePeerWritable(int fd);
    void handleDecodedFrame(PeerSession& peer, const UdsDecodedFrame& frame);
    void drainLocalOutbox();
    void enqueueToPeer(PeerSession& peer,
                       UdsPriority priority,
                       TopicId topic,
                       std::vector<uint8_t> frame_bytes,
                       std::vector<int>& peers_to_kick);
    void updatePeerEpollEvents(PeerSession& peer);
    void removePeer(int fd, const char* reason, bool slow_consumer, bool proto_error);
    void wakeIoLoop() noexcept;
    void drainWakeFd() noexcept;

    UdsHubConfig cfg_;
    InProcEventBus local_bus_;

    std::atomic<bool> running_{false};
    std::atomic<uint32_t> next_seq_{1};
    std::atomic<std::size_t> peer_count_{0};

    int listen_fd_ = -1;
    int epoll_fd_ = -1;
    int wake_fd_ = -1;
    std::thread io_thread_;

    // 仅由 io_thread_ 独占访问，零锁热路径
    std::unordered_map<int, std::unique_ptr<PeerSession>> peers_;

    std::mutex outbox_mu_;
    std::deque<LocalOutboundMsg> local_outbox_;

    mutable std::mutex cb_mu_;
    PeerEventCallback on_peer_connected_;
    PeerEventCallback on_peer_disconnected_;

    mutable std::mutex stats_mu_;
    UdsHubStats stats_{};
};

// ============================================================================
// UdsClientConfig / UdsClientStats
// ============================================================================
struct UdsClientConfig {
    std::string socket_path = "/tmp/luma_bus.sock";
    ProcessId process_id = ProcessId::kUnknown;
    int sndbuf_bytes = 16 * 1024;
    std::size_t max_high_prio_queue = 64U;
    int reconnect_interval_ms = 50;
    int epoll_wait_ms = 50;
};

struct UdsClientStats {
    uint64_t connects = 0;
    uint64_t disconnects = 0;
    uint64_t frames_sent = 0;
    uint64_t frames_received = 0;
    uint64_t normal_overwritten = 0;
    uint64_t high_overflows = 0;
};

// ============================================================================
// UdsClientBus：运行于 visiond / braind / audiod 的 UDS 客户端总线（实现 IMessageBus）
//
// 核心机制：
//   - 断线自动重连 + 自动重放 kHello 与全部本地已订阅 Topic（业务层完全无感知）；
//   - Move-Only BusSubscription 内部通过 weak_ptr 判活，句柄晚于 Bus 析构也零 UAF；
//   - 同样采用非阻塞小 SO_SNDBUF + 三区用户态发送队列，永不阻塞业务调用线程。
// ============================================================================
class UdsClientBus final : public IMessageBus {
public:
    explicit UdsClientBus(UdsClientConfig cfg = {});
    ~UdsClientBus() override;

    UdsClientBus(const UdsClientBus&) = delete;
    UdsClientBus& operator=(const UdsClientBus&) = delete;

    Status start();
    void stop();
    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    bool isConnected() const noexcept { return connected_.load(std::memory_order_acquire); }

    // 便捷同步等待首次建连（常用于进程启动握手与集成测试）
    bool waitConnected(int timeout_ms) const;

    BusSubscription subscribe(TopicId topic, RawHandler handler) override;
    Status publish(TopicId topic, const uint8_t* data, std::size_t len) override;

    UdsClientStats stats() const;

private:
    struct SharedControl;

    void ioLoop();
    void tryConnect();
    void onSocketConnected();
    void handleSocketReadable();
    void handleSocketWritable();
    void closeSocket(bool count_disconnect);
    void updateSocketEpollEvents();
    void enqueueControlFrameLocked(UdsFrameType type, TopicId topic, bool to_front);
    void wakeIoLoop() noexcept;
    void drainWakeFd() noexcept;

    UdsClientConfig cfg_;
    std::shared_ptr<SharedControl> ctrl_;

    std::atomic<bool> running_{false};
    std::atomic<bool> connected_{false};
    std::atomic<uint32_t> next_seq_{1};

    int epoll_fd_ = -1;
    int wake_fd_ = -1;
    int sock_fd_ = -1;
    bool connecting_in_progress_ = false;
    bool epollout_armed_ = false;
    SteadyMs last_connect_attempt_ms_ = 0;

    UdsStreamParser parser_;
    std::thread io_thread_;

    mutable std::mutex stats_mu_;
    UdsClientStats stats_{};
};

}  // namespace luma::core
