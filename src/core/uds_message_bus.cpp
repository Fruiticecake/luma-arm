#include "luma/core/uds_message_bus.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <utility>

#include <sys/epoll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace luma::core {

namespace {

void configureSocketBuf(int fd, int sndbuf_bytes) noexcept {
    if (fd >= 0 && sndbuf_bytes > 0) {
        (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &sndbuf_bytes, sizeof(sndbuf_bytes));
    }
}

Status fillUnixAddr(const std::string& path, sockaddr_un& addr) {
    std::memset(&addr, 0, sizeof(addr));
    addr.sun_family = AF_UNIX;
    if (path.empty() || path.size() >= sizeof(addr.sun_path)) {
        return Status::Error(ErrorCode::kInvalidArg, "invalid UDS socket path length");
    }
    std::memcpy(addr.sun_path, path.c_str(), path.size() + 1);
    return Status::Ok();
}

void writeWakeFd(int fd) noexcept {
    if (fd < 0) {
        return;
    }
    const uint64_t one = 1;
    ssize_t n = 0;
    do {
        n = ::write(fd, &one, sizeof(one));
    } while (n < 0 && errno == EINTR);
}

void readWakeFd(int fd) noexcept {
    if (fd < 0) {
        return;
    }
    uint64_t val = 0;
    while (true) {
        const ssize_t n = ::read(fd, &val, sizeof(val));
        if (n > 0) {
            continue;
        }
        if (n < 0 && errno == EINTR) {
            continue;
        }
        break;
    }
}

}  // namespace

// ============================================================================
// UdsHub
// ============================================================================
UdsHub::UdsHub(UdsHubConfig cfg) : cfg_(std::move(cfg)) {}

UdsHub::~UdsHub() { stop(); }

void UdsHub::setOnPeerConnected(PeerEventCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mu_);
    on_peer_connected_ = std::move(cb);
}

void UdsHub::setOnPeerDisconnected(PeerEventCallback cb) {
    std::lock_guard<std::mutex> lock(cb_mu_);
    on_peer_disconnected_ = std::move(cb);
}

Status UdsHub::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return Status::Error(ErrorCode::kAlreadyExists, "UdsHub already running");
    }

    sockaddr_un addr{};
    const Status addr_st = fillUnixAddr(cfg_.socket_path, addr);
    if (!addr_st.ok()) {
        running_.store(false, std::memory_order_release);
        return addr_st;
    }

    listen_fd_ = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (listen_fd_ < 0) {
        running_.store(false, std::memory_order_release);
        return Status::Error(ErrorCode::kIoError, "socket(AF_UNIX) failed");
    }

    (void)::unlink(cfg_.socket_path.c_str());

    if (::bind(listen_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) < 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
        running_.store(false, std::memory_order_release);
        return Status::Error(ErrorCode::kIoError, "bind(AF_UNIX) failed");
    }

    if (::listen(listen_fd_, cfg_.listen_backlog) < 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
        (void)::unlink(cfg_.socket_path.c_str());
        running_.store(false, std::memory_order_release);
        return Status::Error(ErrorCode::kIoError, "listen(AF_UNIX) failed");
    }

    epoll_fd_ = ::epoll_create1(EPOLL_CLOEXEC);
    wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (epoll_fd_ < 0 || wake_fd_ < 0) {
        if (wake_fd_ >= 0) {
            ::close(wake_fd_);
            wake_fd_ = -1;
        }
        if (epoll_fd_ >= 0) {
            ::close(epoll_fd_);
            epoll_fd_ = -1;
        }
        ::close(listen_fd_);
        listen_fd_ = -1;
        (void)::unlink(cfg_.socket_path.c_str());
        running_.store(false, std::memory_order_release);
        return Status::Error(ErrorCode::kIoError, "epoll_create1/eventfd failed");
    }

    epoll_event ev_listen{};
    ev_listen.events = EPOLLIN;
    ev_listen.data.fd = listen_fd_;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, listen_fd_, &ev_listen) < 0) {
        stop();
        return Status::Error(ErrorCode::kIoError, "epoll_ctl add listen_fd failed");
    }

    epoll_event ev_wake{};
    ev_wake.events = EPOLLIN;
    ev_wake.data.fd = wake_fd_;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, wake_fd_, &ev_wake) < 0) {
        stop();
        return Status::Error(ErrorCode::kIoError, "epoll_ctl add wake_fd failed");
    }

    io_thread_ = std::thread(&UdsHub::ioLoop, this);
    return Status::Ok();
}

void UdsHub::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (was_running) {
        wakeIoLoop();
    }
    if (io_thread_.joinable()) {
        io_thread_.join();
    }

    for (auto& kv : peers_) {
        if (kv.second && kv.second->fd >= 0) {
            ::close(kv.second->fd);
        }
    }
    peers_.clear();
    peer_count_.store(0, std::memory_order_release);

    {
        std::lock_guard<std::mutex> lock(outbox_mu_);
        local_outbox_.clear();
    }

    if (wake_fd_ >= 0) {
        ::close(wake_fd_);
        wake_fd_ = -1;
    }
    if (epoll_fd_ >= 0) {
        ::close(epoll_fd_);
        epoll_fd_ = -1;
    }
    if (listen_fd_ >= 0) {
        ::close(listen_fd_);
        listen_fd_ = -1;
    }
    if (!cfg_.socket_path.empty()) {
        (void)::unlink(cfg_.socket_path.c_str());
    }
}

BusSubscription UdsHub::subscribe(TopicId topic, RawHandler handler) {
    auto sub = std::make_shared<Subscription>(local_bus_.subscribe(topic, std::move(handler)));
    if (!sub->valid()) {
        return {};
    }
    return BusSubscription([sub]() mutable { sub->reset(); });
}

Status UdsHub::publish(TopicId topic, const uint8_t* data, std::size_t len) {
    if (len > kUdsMaxPayloadBytes) {
        return Status::Error(ErrorCode::kInvalidArg, "payload exceeds kUdsMaxPayloadBytes");
    }
    if (len > 0 && data == nullptr) {
        return Status::Error(ErrorCode::kInvalidArg, "null payload with non-zero len");
    }

    // 1. 本进程内订阅者零跳直达
    (void)local_bus_.publish(topic, data, len);

    if (!running_.load(std::memory_order_acquire)) {
        return Status::Ok();
    }

    // 2. 查权威策略表决定优先级并打包发往所有已订阅该 Topic 的远端进程
    const UdsPriority prio = lookupTopicPolicy(topic).priority;
    const uint32_t seq = next_seq_.fetch_add(1, std::memory_order_relaxed);
    std::vector<uint8_t> encoded;
    const Status enc_st = encodeUdsFrame(UdsFrameType::kPublish, topic, prio, cfg_.hub_process_id,
                                         seq, data, len, encoded);
    if (!enc_st.ok()) {
        return enc_st;
    }

    {
        std::lock_guard<std::mutex> lock(outbox_mu_);
        local_outbox_.push_back(LocalOutboundMsg{topic, prio, seq, std::move(encoded)});
    }
    wakeIoLoop();
    return Status::Ok();
}

std::size_t UdsHub::connectedPeerCount() const {
    return peer_count_.load(std::memory_order_acquire);
}

UdsHubStats UdsHub::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
}

void UdsHub::wakeIoLoop() noexcept { writeWakeFd(wake_fd_); }
void UdsHub::drainWakeFd() noexcept { readWakeFd(wake_fd_); }

void UdsHub::ioLoop() {
    constexpr int kMaxEvents = 32;
    epoll_event events[kMaxEvents];

    while (running_.load(std::memory_order_acquire)) {
        const int n = ::epoll_wait(epoll_fd_, events, kMaxEvents, cfg_.epoll_wait_ms);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }

        for (int i = 0; i < n; ++i) {
            const int fd = events[i].data.fd;
            const uint32_t ev = events[i].events;

            if (fd == wake_fd_) {
                drainWakeFd();
                drainLocalOutbox();
                continue;
            }
            if (fd == listen_fd_) {
                acceptPendingPeers();
                continue;
            }

            if ((ev & EPOLLIN) != 0U) {
                handlePeerReadable(fd);
            }
            if (peers_.find(fd) == peers_.end()) {
                continue;
            }
            if ((ev & (EPOLLRDHUP | EPOLLHUP | EPOLLERR)) != 0U) {
                removePeer(fd, "epoll_rdhup_peer_closed", false, false);
                continue;
            }
            if ((ev & EPOLLOUT) != 0U) {
                handlePeerWritable(fd);
            }
        }
    }
}

void UdsHub::acceptPendingPeers() {
    while (true) {
        const int cfd = ::accept4(listen_fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
        if (cfd < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;  // EAGAIN / EWOULDBLOCK
        }

        configureSocketBuf(cfd, cfg_.sndbuf_bytes);

        epoll_event ev{};
        ev.events = EPOLLIN | EPOLLRDHUP;
        ev.data.fd = cfd;
        if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, cfd, &ev) < 0) {
            ::close(cfd);
            continue;
        }

        peers_.emplace(cfd, std::make_unique<PeerSession>(cfd, cfg_.max_high_prio_queue));
        peer_count_.store(peers_.size(), std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(stats_mu_);
            ++stats_.peers_connected_total;
        }
    }
}

void UdsHub::handlePeerReadable(int fd) {
    auto it = peers_.find(fd);
    if (it == peers_.end()) {
        return;
    }

    uint8_t buf[4096];
    std::vector<UdsDecodedFrame> frames;

    while (true) {
        const ssize_t n = ::recv(fd, buf, sizeof(buf), MSG_DONTWAIT);
        if (n > 0) {
            const Status st = it->second->parser.feed(buf, static_cast<std::size_t>(n), frames);
            if (!st.ok()) {
                removePeer(fd, "protocol_error", false, true);
                return;
            }
            continue;
        }
        if (n == 0) {
            // 先处理 EOF 前刚刚读到的完整帧，再关闭对端
            for (const auto& f : frames) {
                if (peers_.find(fd) == peers_.end()) {
                    return;
                }
                handleDecodedFrame(*peers_[fd], f);
            }
            removePeer(fd, "eof_peer_closed", false, false);
            return;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }
        removePeer(fd, "recv_error", false, false);
        return;
    }

    for (const auto& f : frames) {
        auto cur = peers_.find(fd);
        if (cur == peers_.end()) {
            return;
        }
        handleDecodedFrame(*cur->second, f);
    }
}

void UdsHub::handleDecodedFrame(PeerSession& peer, const UdsDecodedFrame& frame) {
    const auto ftype = static_cast<UdsFrameType>(frame.header.frame_type);

    if (ftype == UdsFrameType::kHello) {
        peer.process_id = static_cast<ProcessId>(frame.header.sender_proc);
        if (frame.payload.size() == sizeof(UdsHelloPayload)) {
            UdsHelloPayload hello{};
            std::memcpy(&hello, frame.payload.data(), sizeof(UdsHelloPayload));
            peer.sender_pid = hello.sender_pid;
        }

        PeerEventCallback cb;
        {
            std::lock_guard<std::mutex> lock(cb_mu_);
            cb = on_peer_connected_;
        }
        if (cb) {
            cb(UdsPeerInfo{peer.fd, peer.process_id, peer.sender_pid, ""});
        }
        return;
    }

    if (ftype == UdsFrameType::kSubscribe) {
        peer.subscriptions.insert(frame.header.topic_id);
        return;
    }

    if (ftype == UdsFrameType::kUnsubscribe) {
        peer.subscriptions.erase(frame.header.topic_id);
        return;
    }

    if (ftype == UdsFrameType::kPing) {
        return;
    }

    if (ftype == UdsFrameType::kPublish) {
        const auto topic = static_cast<TopicId>(frame.header.topic_id);
        // 安全铁律：Hub 强制查权威 Topic 策略表决定转发优先级，绝不盲信客户端帧头 priority 字段
        const UdsPriority prio = lookupTopicPolicy(topic).priority;
        const auto sender_proc = static_cast<ProcessId>(frame.header.sender_proc);
        const uint8_t* payload_ptr = frame.payload.empty() ? nullptr : frame.payload.data();
        const std::size_t payload_len = frame.payload.size();

        // 1. 投递给 Hub 本进程（motiond）内部订阅者
        (void)local_bus_.publish(topic, payload_ptr, payload_len);

        // 2. 路由转发给其他订阅了该 Topic 的远端客户端（防回环：不回发给发送者自己）
        std::vector<uint8_t> encoded;
        const Status enc_st = encodeUdsFrame(UdsFrameType::kPublish, topic, prio, sender_proc,
                                             frame.header.seq, payload_ptr, payload_len, encoded);
        if (!enc_st.ok()) {
            return;
        }

        const int src_fd = peer.fd;
        std::vector<int> peers_to_kick;
        for (auto& kv : peers_) {
            if (kv.first == src_fd) {
                continue;
            }
            PeerSession& dst = *kv.second;
            if (dst.subscriptions.find(frame.header.topic_id) == dst.subscriptions.end()) {
                continue;
            }
            enqueueToPeer(dst, prio, topic, encoded, peers_to_kick);
        }

        {
            std::lock_guard<std::mutex> lock(stats_mu_);
            ++stats_.frames_routed;
        }

        for (int bad_fd : peers_to_kick) {
            removePeer(bad_fd, "slow_consumer_high_queue_overflow", true, false);
        }
    }
}

void UdsHub::drainLocalOutbox() {
    std::deque<LocalOutboundMsg> batch;
    {
        std::lock_guard<std::mutex> lock(outbox_mu_);
        batch.swap(local_outbox_);
    }
    if (batch.empty()) {
        return;
    }

    std::vector<int> peers_to_kick;
    for (auto& msg : batch) {
        const auto topic_key = static_cast<uint8_t>(msg.topic);
        for (auto& kv : peers_) {
            PeerSession& dst = *kv.second;
            if (dst.subscriptions.find(topic_key) == dst.subscriptions.end()) {
                continue;
            }
            enqueueToPeer(dst, msg.priority, msg.topic, msg.frame_bytes, peers_to_kick);
        }
        {
            std::lock_guard<std::mutex> lock(stats_mu_);
            ++stats_.frames_routed;
        }
    }

    for (int bad_fd : peers_to_kick) {
        removePeer(bad_fd, "slow_consumer_high_queue_overflow", true, false);
    }
}

void UdsHub::enqueueToPeer(PeerSession& peer,
                           UdsPriority priority,
                           TopicId topic,
                           std::vector<uint8_t> frame_bytes,
                           std::vector<int>& peers_to_kick) {
    const uint64_t prev_overwritten = peer.tx_queue.stats().normal_overwritten;
    const Status enq_st = peer.tx_queue.enqueue(priority, topic, std::move(frame_bytes));
    const uint64_t now_overwritten = peer.tx_queue.stats().normal_overwritten;
    if (now_overwritten > prev_overwritten) {
        std::lock_guard<std::mutex> lock(stats_mu_);
        stats_.normal_frames_overwritten += (now_overwritten - prev_overwritten);
    }

    if (!enq_st.ok()) {
        peers_to_kick.push_back(peer.fd);
        return;
    }

    bool would_block = false;
    const Status fl_st = peer.tx_queue.flushToFd(peer.fd, would_block);
    if (!fl_st.ok()) {
        peers_to_kick.push_back(peer.fd);
        return;
    }
    updatePeerEpollEvents(peer);
}

void UdsHub::handlePeerWritable(int fd) {
    auto it = peers_.find(fd);
    if (it == peers_.end()) {
        return;
    }
    PeerSession& peer = *it->second;
    bool would_block = false;
    const Status st = peer.tx_queue.flushToFd(peer.fd, would_block);
    if (!st.ok()) {
        removePeer(fd, "send_error", false, false);
        return;
    }
    updatePeerEpollEvents(peer);
}

void UdsHub::updatePeerEpollEvents(PeerSession& peer) {
    const bool need_out = peer.tx_queue.hasPending();
    if (need_out == peer.epollout_armed) {
        return;
    }
    epoll_event ev{};
    ev.events = EPOLLIN | EPOLLRDHUP | (need_out ? EPOLLOUT : 0U);
    ev.data.fd = peer.fd;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_MOD, peer.fd, &ev) == 0) {
        peer.epollout_armed = need_out;
    }
}

void UdsHub::removePeer(int fd, const char* reason, bool slow_consumer, bool proto_error) {
    auto it = peers_.find(fd);
    if (it == peers_.end()) {
        return;
    }

    UdsPeerInfo info{};
    info.fd = fd;
    info.process_id = it->second->process_id;
    info.sender_pid = it->second->sender_pid;
    info.disconnect_reason = (reason != nullptr) ? reason : "closed";

    (void)::epoll_ctl(epoll_fd_, EPOLL_CTL_DEL, fd, nullptr);
    ::close(fd);
    peers_.erase(it);
    peer_count_.store(peers_.size(), std::memory_order_release);

    {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.peers_disconnected_total;
        if (slow_consumer) {
            ++stats_.slow_consumers_kicked;
        }
        if (proto_error) {
            ++stats_.protocol_errors_kicked;
        }
    }

    PeerEventCallback cb;
    {
        std::lock_guard<std::mutex> lock(cb_mu_);
        cb = on_peer_disconnected_;
    }
    if (cb) {
        cb(info);
    }
}

// ============================================================================
// UdsClientBus::SharedControl（供 BusSubscription 通过 weak_ptr 安全退订，零 UAF）
// ============================================================================
struct UdsClientBus::SharedControl {
    explicit SharedControl(UdsClientConfig c)
        : cfg(std::move(c)), tx_queue(cfg.max_high_prio_queue) {}

    UdsClientConfig cfg;
    InProcEventBus local_bus;

    std::mutex mu;
    int wake_fd = -1;
    std::unordered_map<uint8_t, std::size_t> topic_refcounts;
    UdsTxQueue tx_queue;
    std::atomic<bool> alive{true};
    std::atomic<uint32_t> ctrl_seq{1};

    void decrementSubscription(TopicId topic) {
        if (!alive.load(std::memory_order_acquire)) {
            return;
        }
        const auto key = static_cast<uint8_t>(topic);
        int wfd = -1;
        {
            std::lock_guard<std::mutex> lock(mu);
            auto it = topic_refcounts.find(key);
            if (it == topic_refcounts.end() || it->second == 0) {
                return;
            }
            --it->second;
            if (it->second == 0) {
                topic_refcounts.erase(it);
                std::vector<uint8_t> encoded;
                const uint32_t seq = ctrl_seq.fetch_add(1, std::memory_order_relaxed);
                if (encodeUdsFrame(UdsFrameType::kUnsubscribe, topic, UdsPriority::kHigh,
                                   cfg.process_id, seq, nullptr, 0, encoded)
                        .ok()) {
                    (void)tx_queue.enqueue(UdsPriority::kHigh, topic, std::move(encoded));
                }
                wfd = wake_fd;
            }
        }
        if (wfd >= 0) {
            writeWakeFd(wfd);
        }
    }
};

// ============================================================================
// UdsClientBus
// ============================================================================
UdsClientBus::UdsClientBus(UdsClientConfig cfg)
    : cfg_(cfg), ctrl_(std::make_shared<SharedControl>(std::move(cfg))) {}

UdsClientBus::~UdsClientBus() {
    ctrl_->alive.store(false, std::memory_order_release);
    stop();
}

Status UdsClientBus::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return Status::Error(ErrorCode::kAlreadyExists, "UdsClientBus already running");
    }

    epoll_fd_ = ::epoll_create1(EPOLL_CLOEXEC);
    wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
    if (epoll_fd_ < 0 || wake_fd_ < 0) {
        if (wake_fd_ >= 0) {
            ::close(wake_fd_);
            wake_fd_ = -1;
        }
        if (epoll_fd_ >= 0) {
            ::close(epoll_fd_);
            epoll_fd_ = -1;
        }
        running_.store(false, std::memory_order_release);
        return Status::Error(ErrorCode::kIoError, "UdsClientBus epoll/eventfd failed");
    }

    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        ctrl_->wake_fd = wake_fd_;
    }

    epoll_event ev_wake{};
    ev_wake.events = EPOLLIN;
    ev_wake.data.fd = wake_fd_;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, wake_fd_, &ev_wake) < 0) {
        stop();
        return Status::Error(ErrorCode::kIoError, "UdsClientBus epoll_ctl add wake_fd failed");
    }

    io_thread_ = std::thread(&UdsClientBus::ioLoop, this);
    return Status::Ok();
}

void UdsClientBus::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (was_running) {
        wakeIoLoop();
    }
    if (io_thread_.joinable()) {
        io_thread_.join();
    }

    closeSocket(false);

    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        ctrl_->wake_fd = -1;
        ctrl_->tx_queue.clear();
    }

    if (wake_fd_ >= 0) {
        ::close(wake_fd_);
        wake_fd_ = -1;
    }
    if (epoll_fd_ >= 0) {
        ::close(epoll_fd_);
        epoll_fd_ = -1;
    }
}

bool UdsClientBus::waitConnected(int timeout_ms) const {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (connected_.load(std::memory_order_acquire)) {
            return true;
        }
        if (!running_.load(std::memory_order_acquire)) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    return connected_.load(std::memory_order_acquire);
}

BusSubscription UdsClientBus::subscribe(TopicId topic, RawHandler handler) {
    auto local_sub =
        std::make_shared<Subscription>(ctrl_->local_bus.subscribe(topic, std::move(handler)));
    if (!local_sub->valid()) {
        return {};
    }

    const auto key = static_cast<uint8_t>(topic);
    bool need_send_sub = false;
    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        const std::size_t prev = ctrl_->topic_refcounts[key]++;
        if (prev == 0 && connected_.load(std::memory_order_acquire)) {
            enqueueControlFrameLocked(UdsFrameType::kSubscribe, topic, false);
            need_send_sub = true;
        }
    }
    if (need_send_sub) {
        wakeIoLoop();
    }

    std::weak_ptr<SharedControl> weak_ctrl = ctrl_;
    return BusSubscription([weak_ctrl = std::move(weak_ctrl), local_sub = std::move(local_sub),
                            topic]() mutable {
        local_sub->reset();
        if (auto sp = weak_ctrl.lock()) {
            sp->decrementSubscription(topic);
        }
    });
}

Status UdsClientBus::publish(TopicId topic, const uint8_t* data, std::size_t len) {
    if (len > kUdsMaxPayloadBytes) {
        return Status::Error(ErrorCode::kInvalidArg, "payload exceeds kUdsMaxPayloadBytes");
    }
    if (len > 0 && data == nullptr) {
        return Status::Error(ErrorCode::kInvalidArg, "null payload with non-zero len");
    }

    if (!connected_.load(std::memory_order_acquire)) {
        return Status::Error(ErrorCode::kNotConnected, "UdsClientBus not connected");
    }

    const UdsPriority prio = lookupTopicPolicy(topic).priority;
    const uint32_t seq = next_seq_.fetch_add(1, std::memory_order_relaxed);
    std::vector<uint8_t> encoded;
    const Status enc_st = encodeUdsFrame(UdsFrameType::kPublish, topic, prio, cfg_.process_id, seq,
                                         data, len, encoded);
    if (!enc_st.ok()) {
        return enc_st;
    }

    Status enq_st = Status::Ok();
    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        const uint64_t prev_overwritten = ctrl_->tx_queue.stats().normal_overwritten;
        enq_st = ctrl_->tx_queue.enqueue(prio, topic, std::move(encoded));
        const uint64_t now_overwritten = ctrl_->tx_queue.stats().normal_overwritten;
        if (now_overwritten > prev_overwritten) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            stats_.normal_overwritten += (now_overwritten - prev_overwritten);
        }
        if (!enq_st.ok()) {
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.high_overflows;
        }
    }

    if (enq_st.ok()) {
        wakeIoLoop();
    }
    return enq_st;
}

UdsClientStats UdsClientBus::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
}

void UdsClientBus::wakeIoLoop() noexcept { writeWakeFd(wake_fd_); }
void UdsClientBus::drainWakeFd() noexcept { readWakeFd(wake_fd_); }

void UdsClientBus::enqueueControlFrameLocked(UdsFrameType type, TopicId topic, bool to_front) {
    std::vector<uint8_t> encoded;
    const uint32_t seq = ctrl_->ctrl_seq.fetch_add(1, std::memory_order_relaxed);

    if (type == UdsFrameType::kHello) {
        UdsHelloPayload hello{};
        hello.sender_pid = static_cast<uint32_t>(::getpid());
        if (!encodeUdsFrame(type, topic, UdsPriority::kHigh, cfg_.process_id, seq,
                            reinterpret_cast<const uint8_t*>(&hello), sizeof(hello), encoded)
                 .ok()) {
            return;
        }
    } else {
        if (!encodeUdsFrame(type, topic, UdsPriority::kHigh, cfg_.process_id, seq, nullptr, 0,
                            encoded)
                 .ok()) {
            return;
        }
    }

    if (to_front) {
        ctrl_->tx_queue.prependHigh(std::move(encoded));
    } else {
        (void)ctrl_->tx_queue.enqueue(UdsPriority::kHigh, topic, std::move(encoded));
    }
}

void UdsClientBus::ioLoop() {
    constexpr int kMaxEvents = 8;
    epoll_event events[kMaxEvents];

    while (running_.load(std::memory_order_acquire)) {
        if (sock_fd_ < 0) {
            const SteadyMs now = steadyNowMs();
            if (last_connect_attempt_ms_ == 0 ||
                (now - last_connect_attempt_ms_) >= cfg_.reconnect_interval_ms) {
                last_connect_attempt_ms_ = now;
                tryConnect();
            }
        }

        const int wait_ms = (sock_fd_ < 0) ? cfg_.reconnect_interval_ms : cfg_.epoll_wait_ms;
        const int n = ::epoll_wait(epoll_fd_, events, kMaxEvents, wait_ms);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }

        for (int i = 0; i < n; ++i) {
            const int fd = events[i].data.fd;
            const uint32_t ev = events[i].events;

            if (fd == wake_fd_) {
                drainWakeFd();
                if (connected_.load(std::memory_order_acquire) && sock_fd_ >= 0) {
                    handleSocketWritable();
                }
                continue;
            }

            if (fd != sock_fd_) {
                continue;
            }

            if (connecting_in_progress_) {
                int so_err = 0;
                socklen_t err_len = sizeof(so_err);
                if (::getsockopt(sock_fd_, SOL_SOCKET, SO_ERROR, &so_err, &err_len) < 0 ||
                    so_err != 0) {
                    closeSocket(false);
                    continue;
                }
                connecting_in_progress_ = false;
                onSocketConnected();
                continue;
            }

            if ((ev & EPOLLIN) != 0U) {
                handleSocketReadable();
            }
            if (sock_fd_ < 0) {
                continue;
            }
            if ((ev & (EPOLLRDHUP | EPOLLHUP | EPOLLERR)) != 0U) {
                closeSocket(true);
                continue;
            }
            if ((ev & EPOLLOUT) != 0U) {
                handleSocketWritable();
            }
        }
    }
}

void UdsClientBus::tryConnect() {
    sockaddr_un addr{};
    if (!fillUnixAddr(cfg_.socket_path, addr).ok()) {
        return;
    }

    const int fd = ::socket(AF_UNIX, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
        return;
    }
    configureSocketBuf(fd, cfg_.sndbuf_bytes);

    const int rc = ::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr));
    if (rc == 0) {
        sock_fd_ = fd;
        connecting_in_progress_ = false;
        epoll_event ev{};
        ev.events = EPOLLIN | EPOLLRDHUP;
        ev.data.fd = sock_fd_;
        if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, sock_fd_, &ev) < 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
            return;
        }
        epollout_armed_ = false;
        onSocketConnected();
        return;
    }

    if (errno == EINPROGRESS) {
        sock_fd_ = fd;
        connecting_in_progress_ = true;
        epoll_event ev{};
        ev.events = EPOLLOUT | EPOLLERR | EPOLLHUP;
        ev.data.fd = sock_fd_;
        if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, sock_fd_, &ev) < 0) {
            ::close(sock_fd_);
            sock_fd_ = -1;
            connecting_in_progress_ = false;
        }
        epollout_armed_ = true;
        return;
    }

    ::close(fd);
}

void UdsClientBus::onSocketConnected() {
    parser_.reset();
    // 无论直连成功还是 EINPROGRESS 完成，统一将事件集归位到 EPOLLIN | EPOLLRDHUP
    epoll_event ev{};
    ev.events = EPOLLIN | EPOLLRDHUP;
    ev.data.fd = sock_fd_;
    (void)::epoll_ctl(epoll_fd_, EPOLL_CTL_MOD, sock_fd_, &ev);
    epollout_armed_ = false;

    connected_.store(true, std::memory_order_release);
    {
        std::lock_guard<std::mutex> slock(stats_mu_);
        ++stats_.connects;
    }

    // 安全铁律：重连后彻底清空断线前旧队列（杜绝陈旧控制指令发往重启后的 motiond），
    // 再按序置顶发送 Hello 与全量已订阅 Topic，业务层无需感知。
    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        ctrl_->tx_queue.clear();
        for (const auto& kv : ctrl_->topic_refcounts) {
            if (kv.second > 0) {
                enqueueControlFrameLocked(UdsFrameType::kSubscribe, static_cast<TopicId>(kv.first),
                                          true);
            }
        }
        enqueueControlFrameLocked(UdsFrameType::kHello, TopicId::kSysHeartbeat, true);
    }

    handleSocketWritable();
}

void UdsClientBus::handleSocketReadable() {
    uint8_t buf[4096];
    std::vector<UdsDecodedFrame> frames;

    while (true) {
        const ssize_t n = ::recv(sock_fd_, buf, sizeof(buf), MSG_DONTWAIT);
        if (n > 0) {
            const Status st = parser_.feed(buf, static_cast<std::size_t>(n), frames);
            if (!st.ok()) {
                closeSocket(true);
                return;
            }
            continue;
        }
        if (n == 0) {
            for (const auto& f : frames) {
                if (static_cast<UdsFrameType>(f.header.frame_type) == UdsFrameType::kPublish) {
                    const uint8_t* ptr = f.payload.empty() ? nullptr : f.payload.data();
                    (void)ctrl_->local_bus.publish(static_cast<TopicId>(f.header.topic_id), ptr,
                                                   f.payload.size());
                    std::lock_guard<std::mutex> slock(stats_mu_);
                    ++stats_.frames_received;
                }
            }
            closeSocket(true);
            return;
        }
        if (errno == EINTR) {
            continue;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            break;
        }
        closeSocket(true);
        return;
    }

    for (const auto& f : frames) {
        if (static_cast<UdsFrameType>(f.header.frame_type) == UdsFrameType::kPublish) {
            const uint8_t* ptr = f.payload.empty() ? nullptr : f.payload.data();
            (void)ctrl_->local_bus.publish(static_cast<TopicId>(f.header.topic_id), ptr,
                                           f.payload.size());
            std::lock_guard<std::mutex> slock(stats_mu_);
            ++stats_.frames_received;
        }
    }
}

void UdsClientBus::handleSocketWritable() {
    if (sock_fd_ < 0 || !connected_.load(std::memory_order_acquire)) {
        return;
    }

    bool would_block = false;
    Status st = Status::Ok();
    uint64_t sent_delta = 0;
    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        const uint64_t before = ctrl_->tx_queue.stats().frames_sent;
        st = ctrl_->tx_queue.flushToFd(sock_fd_, would_block);
        sent_delta = ctrl_->tx_queue.stats().frames_sent - before;
    }

    if (sent_delta > 0) {
        std::lock_guard<std::mutex> slock(stats_mu_);
        stats_.frames_sent += sent_delta;
    }

    if (!st.ok()) {
        closeSocket(true);
        return;
    }
    updateSocketEpollEvents();
}

void UdsClientBus::updateSocketEpollEvents() {
    if (sock_fd_ < 0 || !connected_.load(std::memory_order_acquire)) {
        return;
    }
    bool need_out = false;
    {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        need_out = ctrl_->tx_queue.hasPending();
    }
    if (need_out == epollout_armed_) {
        return;
    }
    epoll_event ev{};
    ev.events = EPOLLIN | EPOLLRDHUP | (need_out ? EPOLLOUT : 0U);
    ev.data.fd = sock_fd_;
    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_MOD, sock_fd_, &ev) == 0) {
        epollout_armed_ = need_out;
    }
}

void UdsClientBus::closeSocket(bool count_disconnect) {
    if (sock_fd_ >= 0) {
        if (epoll_fd_ >= 0) {
            (void)::epoll_ctl(epoll_fd_, EPOLL_CTL_DEL, sock_fd_, nullptr);
        }
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    connecting_in_progress_ = false;
    epollout_armed_ = false;
    parser_.reset();

    const bool was_connected = connected_.exchange(false, std::memory_order_acq_rel);
    if (was_connected) {
        std::lock_guard<std::mutex> lock(ctrl_->mu);
        // 断链即清空未发出的旧业务指令，防止重连后幽灵指令回放
        ctrl_->tx_queue.clear();
    }
    if (count_disconnect && was_connected) {
        std::lock_guard<std::mutex> slock(stats_mu_);
        ++stats_.disconnects;
    }
}

}  // namespace luma::core
