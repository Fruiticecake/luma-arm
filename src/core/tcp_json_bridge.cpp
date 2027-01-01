#include "luma/core/tcp_json_bridge.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <utility>

namespace luma::core {

namespace {

bool setNonBlocking(int fd) noexcept {
    const int flags = ::fcntl(fd, F_GETFL, 0);
    if (flags < 0) {
        return false;
    }
    return ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) == 0;
}

void setCloseOnExec(int fd) noexcept {
    const int flags = ::fcntl(fd, F_GETFD, 0);
    if (flags >= 0) {
        (void)::fcntl(fd, F_SETFD, flags | FD_CLOEXEC);
    }
}

void closeFd(int& fd) noexcept {
    if (fd >= 0) {
        ::close(fd);
        fd = -1;
    }
}

struct JsonField {
    std::string raw;
    bool is_string = false;
    std::string str_value;
};

void skipWs(const std::string& s, std::size_t& pos) noexcept {
    while (pos < s.size() && std::isspace(static_cast<unsigned char>(s[pos])) != 0) {
        ++pos;
    }
}

bool parseJsonString(const std::string& s, std::size_t& pos, std::string& out) {
    if (pos >= s.size() || s[pos] != '"') {
        return false;
    }
    ++pos;
    out.clear();
    while (pos < s.size()) {
        const char ch = s[pos++];
        if (ch == '"') {
            return true;
        }
        if (ch == '\\') {
            if (pos >= s.size()) {
                return false;
            }
            const char esc = s[pos++];
            switch (esc) {
                case '"':
                    out.push_back('"');
                    break;
                case '\\':
                    out.push_back('\\');
                    break;
                case '/':
                    out.push_back('/');
                    break;
                case 'b':
                    out.push_back('\b');
                    break;
                case 'f':
                    out.push_back('\f');
                    break;
                case 'n':
                    out.push_back('\n');
                    break;
                case 'r':
                    out.push_back('\r');
                    break;
                case 't':
                    out.push_back('\t');
                    break;
                case 'u': {
                    if (pos + 4 > s.size()) {
                        return false;
                    }
                    unsigned code = 0;
                    for (int i = 0; i < 4; ++i) {
                        const char h = s[pos++];
                        code <<= 4U;
                        if (h >= '0' && h <= '9') {
                            code |= static_cast<unsigned>(h - '0');
                        } else if (h >= 'a' && h <= 'f') {
                            code |= static_cast<unsigned>(h - 'a' + 10);
                        } else if (h >= 'A' && h <= 'F') {
                            code |= static_cast<unsigned>(h - 'A' + 10);
                        } else {
                            return false;
                        }
                    }
                    if (code < 0x80U) {
                        out.push_back(static_cast<char>(code));
                    } else if (code < 0x800U) {
                        out.push_back(static_cast<char>(0xC0U | (code >> 6U)));
                        out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
                    } else {
                        out.push_back(static_cast<char>(0xE0U | (code >> 12U)));
                        out.push_back(static_cast<char>(0x80U | ((code >> 6U) & 0x3FU)));
                        out.push_back(static_cast<char>(0x80U | (code & 0x3FU)));
                    }
                    break;
                }
                default:
                    return false;
            }
        } else {
            out.push_back(ch);
        }
    }
    return false;
}

bool skipBalancedContainer(const std::string& s, std::size_t& pos, char open_ch, char close_ch) {
    if (pos >= s.size() || s[pos] != open_ch) {
        return false;
    }
    int depth = 0;
    while (pos < s.size()) {
        const char ch = s[pos];
        if (ch == '"') {
            std::string dummy;
            if (!parseJsonString(s, pos, dummy)) {
                return false;
            }
            continue;
        }
        if (ch == open_ch) {
            ++depth;
        } else if (ch == close_ch) {
            --depth;
            ++pos;
            if (depth == 0) {
                return true;
            }
            continue;
        }
        ++pos;
    }
    return false;
}

bool parseTopLevelJsonObject(const std::string& s,
                             std::unordered_map<std::string, JsonField>& out) {
    out.clear();
    std::size_t pos = 0;
    skipWs(s, pos);
    if (pos >= s.size() || s[pos] != '{') {
        return false;
    }
    ++pos;
    skipWs(s, pos);
    if (pos < s.size() && s[pos] == '}') {
        ++pos;
        skipWs(s, pos);
        return pos == s.size();
    }

    while (pos < s.size()) {
        skipWs(s, pos);
        std::string key;
        if (!parseJsonString(s, pos, key)) {
            return false;
        }
        skipWs(s, pos);
        if (pos >= s.size() || s[pos] != ':') {
            return false;
        }
        ++pos;
        skipWs(s, pos);
        if (pos >= s.size()) {
            return false;
        }

        JsonField field{};
        const std::size_t val_start = pos;
        const char ch = s[pos];
        if (ch == '"') {
            field.is_string = true;
            if (!parseJsonString(s, pos, field.str_value)) {
                return false;
            }
            field.raw = s.substr(val_start, pos - val_start);
        } else if (ch == '{') {
            if (!skipBalancedContainer(s, pos, '{', '}')) {
                return false;
            }
            field.raw = s.substr(val_start, pos - val_start);
        } else if (ch == '[') {
            if (!skipBalancedContainer(s, pos, '[', ']')) {
                return false;
            }
            field.raw = s.substr(val_start, pos - val_start);
        } else {
            while (pos < s.size() && s[pos] != ',' && s[pos] != '}' &&
                   std::isspace(static_cast<unsigned char>(s[pos])) == 0) {
                ++pos;
            }
            if (pos == val_start) {
                return false;
            }
            field.raw = s.substr(val_start, pos - val_start);
        }

        out[std::move(key)] = std::move(field);
        skipWs(s, pos);
        if (pos >= s.size()) {
            return false;
        }
        if (s[pos] == ',') {
            ++pos;
            continue;
        }
        if (s[pos] == '}') {
            ++pos;
            skipWs(s, pos);
            return pos == s.size();
        }
        return false;
    }
    return false;
}

bool parseUint64Field(const std::unordered_map<std::string, JsonField>& fields,
                      const std::string& key,
                      uint64_t& out) {
    const auto it = fields.find(key);
    if (it == fields.end() || it->second.is_string || it->second.raw.empty() ||
        it->second.raw[0] == '-') {
        return false;
    }
    char* end_ptr = nullptr;
    errno = 0;
    const unsigned long long val = std::strtoull(it->second.raw.c_str(), &end_ptr, 10);
    if (errno != 0 || end_ptr != it->second.raw.c_str() + it->second.raw.size()) {
        return false;
    }
    out = static_cast<uint64_t>(val);
    return true;
}

bool parseInt64Field(const std::unordered_map<std::string, JsonField>& fields,
                     const std::string& key,
                     int64_t& out) {
    const auto it = fields.find(key);
    if (it == fields.end() || it->second.is_string || it->second.raw.empty()) {
        return false;
    }
    char* end_ptr = nullptr;
    errno = 0;
    const long long val = std::strtoll(it->second.raw.c_str(), &end_ptr, 10);
    if (errno != 0 || end_ptr != it->second.raw.c_str() + it->second.raw.size()) {
        return false;
    }
    out = static_cast<int64_t>(val);
    return true;
}

bool looksLikeJsonContainer(const std::string& s) noexcept {
    std::size_t start = 0;
    while (start < s.size() && std::isspace(static_cast<unsigned char>(s[start])) != 0) {
        ++start;
    }
    if (start >= s.size()) {
        return false;
    }
    std::size_t end = s.size();
    while (end > start && std::isspace(static_cast<unsigned char>(s[end - 1])) != 0) {
        --end;
    }
    if (end - start < 2U) {
        return false;
    }
    const char first = s[start];
    const char last = s[end - 1];
    return (first == '{' && last == '}') || (first == '[' && last == ']');
}

std::string stripNewlines(std::string s) {
    s.erase(std::remove_if(s.begin(), s.end(),
                           [](char c) { return c == '\r' || c == '\n'; }),
            s.end());
    return s;
}

}  // namespace

TcpJsonBridge::TcpJsonBridge(TcpJsonBridgeConfig cfg)
    : cfg_(std::move(cfg)), gate_(cfg_.max_dedup_entries) {
    if (cfg_.max_dedup_entries == 0) {
        cfg_.max_dedup_entries = 1;
    }
    if (cfg_.max_clients == 0) {
        cfg_.max_clients = 1;
    }
    if (cfg_.max_client_telemetry_queue == 0) {
        cfg_.max_client_telemetry_queue = 1;
    }
    if (cfg_.query_worker_threads == 0) {
        cfg_.query_worker_threads = 1;
    }
    if (cfg_.poll_interval_ms <= 0) {
        cfg_.poll_interval_ms = 25;
    }
}

TcpJsonBridge::~TcpJsonBridge() {
    close();
}

const char* TcpJsonBridge::errorCodeToWireString(ErrorCode code) noexcept {
    switch (code) {
        case ErrorCode::kOk:
            return "ok";
        case ErrorCode::kInvalidArg:
            return "invalid_arg";
        case ErrorCode::kSafetyViolation:
            return "safety_violation";
        case ErrorCode::kBusy:
            return "busy";
        case ErrorCode::kCancelled:
            return "cancelled";
        case ErrorCode::kTimeout:
            return "timeout";
        case ErrorCode::kNotFound:
            return "not_found";
        default:
            return "error";
    }
}

std::string TcpJsonBridge::escapeJsonString(const std::string& raw) {
    std::string out;
    out.reserve(raw.size() + 8);
    for (unsigned char c : raw) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (c < 0x20U) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

Status TcpJsonBridge::open() {
    if (open_.load(std::memory_order_acquire)) {
        return Status::Ok();
    }

    if (::pipe(wake_pipe_) != 0) {
        return Status::Error(ErrorCode::kIoError,
                             std::string("TcpJsonBridge pipe() failed: ") + std::strerror(errno));
    }
    setCloseOnExec(wake_pipe_[0]);
    setCloseOnExec(wake_pipe_[1]);
    (void)setNonBlocking(wake_pipe_[0]);
    (void)setNonBlocking(wake_pipe_[1]);

    listen_fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (listen_fd_ < 0) {
        const int err = errno;
        closeFd(wake_pipe_[0]);
        closeFd(wake_pipe_[1]);
        return Status::Error(ErrorCode::kIoError,
                             std::string("TcpJsonBridge socket() failed: ") + std::strerror(err));
    }
    setCloseOnExec(listen_fd_);

    const int reuse = 1;
    (void)::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    if (!setNonBlocking(listen_fd_)) {
        const int err = errno;
        closeFd(listen_fd_);
        closeFd(wake_pipe_[0]);
        closeFd(wake_pipe_[1]);
        return Status::Error(ErrorCode::kIoError,
                             std::string("TcpJsonBridge fcntl() failed: ") + std::strerror(err));
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(cfg_.port);
    if (cfg_.bind_address.empty() || cfg_.bind_address == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, cfg_.bind_address.c_str(), &addr.sin_addr) != 1) {
        closeFd(listen_fd_);
        closeFd(wake_pipe_[0]);
        closeFd(wake_pipe_[1]);
        return Status::Error(ErrorCode::kInvalidArg,
                             "Invalid bind_address: " + cfg_.bind_address);
    }

    if (::bind(listen_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        const int err = errno;
        closeFd(listen_fd_);
        closeFd(wake_pipe_[0]);
        closeFd(wake_pipe_[1]);
        return Status::Error(ErrorCode::kIoError,
                             std::string("TcpJsonBridge bind() failed: ") + std::strerror(err));
    }

    if (::listen(listen_fd_, 16) != 0) {
        const int err = errno;
        closeFd(listen_fd_);
        closeFd(wake_pipe_[0]);
        closeFd(wake_pipe_[1]);
        return Status::Error(ErrorCode::kIoError,
                             std::string("TcpJsonBridge listen() failed: ") + std::strerror(err));
    }

    sockaddr_in bound{};
    socklen_t bound_len = sizeof(bound);
    if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&bound), &bound_len) == 0) {
        bound_port_.store(ntohs(bound.sin_port), std::memory_order_release);
    } else {
        bound_port_.store(cfg_.port, std::memory_order_release);
    }

    stop_requested_.store(false, std::memory_order_release);
    open_.store(true, std::memory_order_release);

    workers_.reserve(cfg_.query_worker_threads);
    for (std::size_t i = 0; i < cfg_.query_worker_threads; ++i) {
        workers_.emplace_back([this]() { workerLoop(); });
    }
    io_thread_ = std::thread([this]() { ioLoop(); });
    return Status::Ok();
}

void TcpJsonBridge::close() noexcept {
    if (!open_.exchange(false, std::memory_order_acq_rel) && !io_thread_.joinable() &&
        workers_.empty()) {
        return;
    }

    stop_requested_.store(true, std::memory_order_release);
    wakeIoLoop();
    {
        std::lock_guard<std::mutex> lock(job_mu_);
        job_queue_.clear();
    }
    job_cv_.notify_all();

    if (io_thread_.joinable()) {
        io_thread_.join();
    }
    for (auto& w : workers_) {
        if (w.joinable()) {
            w.join();
        }
    }
    workers_.clear();

    {
        std::lock_guard<std::mutex> lock(clients_mu_);
        for (auto& kv : clients_) {
            if (kv.second.fd >= 0) {
                ::close(kv.second.fd);
            }
        }
        clients_.clear();
        client_count_.store(0, std::memory_order_release);
    }

    closeFd(listen_fd_);
    closeFd(wake_pipe_[0]);
    closeFd(wake_pipe_[1]);
    bound_port_.store(0, std::memory_order_release);
}

bool TcpJsonBridge::isOpen() const noexcept {
    return open_.load(std::memory_order_acquire);
}

uint16_t TcpJsonBridge::boundPort() const noexcept {
    return bound_port_.load(std::memory_order_acquire);
}

std::size_t TcpJsonBridge::clientCount() const noexcept {
    return client_count_.load(std::memory_order_acquire);
}

Status TcpJsonBridge::publishTelemetry(const TelemetryEnvelope& env) {
    if (!isOpen()) {
        return Status::Error(ErrorCode::kNotConnected, "TcpJsonBridge is not open");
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

    const SteadyMs ts_ms = (env.timestamp_ms > 0) ? env.timestamp_ms : steadyNowMs();
    std::string payload_str(env.payload.begin(), env.payload.end());
    std::string data_json;
    if (payload_str.empty()) {
        data_json = "{}";
    } else if (looksLikeJsonContainer(payload_str)) {
        data_json = stripNewlines(std::move(payload_str));
    } else {
        data_json = "\"" + escapeJsonString(payload_str) + "\"";
    }

    std::ostringstream oss;
    oss << "{\"type\":\"telemetry\",\"key\":\"" << escapeJsonString(env.key_expr)
        << "\",\"ts_ms\":" << ts_ms << ",\"data\":" << data_json << "}\n";
    const std::string wire_line = oss.str();

    std::vector<TelemetryCallback> local_subs;
    {
        std::lock_guard<std::mutex> lock(registry_mu_);
        for (const auto& sub : subs_) {
            if (matchTransportKeyExpr(sub.pattern, env.key_expr) && sub.cb) {
                local_subs.push_back(sub.cb);
            }
        }
    }

    uint64_t remote_enqueued = 0;
    uint64_t remote_dropped = 0;
    const bool droppable = (env.qos == TransportQos::kDropTelemetry);
    {
        std::lock_guard<std::mutex> lock(clients_mu_);
        for (auto& kv : clients_) {
            auto& client = kv.second;
            if (droppable && client.droppable_queued >= cfg_.max_client_telemetry_queue) {
                // Drop oldest queued telemetry chunk for slow client; never drop RPC replies.
                bool evicted = false;
                for (auto it = client.send_queue.begin(); it != client.send_queue.end(); ++it) {
                    if (it->droppable && it->offset == 0) {
                        client.send_queue.erase(it);
                        if (client.droppable_queued > 0) {
                            --client.droppable_queued;
                        }
                        evicted = true;
                        ++remote_dropped;
                        break;
                    }
                }
                if (!evicted) {
                    ++remote_dropped;
                    continue;
                }
            }
            client.send_queue.push_back(OutboundChunk{wire_line, 0, droppable});
            if (droppable) {
                ++client.droppable_queued;
            }
            ++remote_enqueued;
        }
    }

    gate_.recordTelemetryPublished();
    const uint64_t total_delivered =
        static_cast<uint64_t>(local_subs.size()) + remote_enqueued;
    if (total_delivered > 0) {
        gate_.recordTelemetryDelivered(total_delivered);
    } else {
        gate_.recordTelemetryDropped(1);
    }
    if (remote_dropped > 0) {
        gate_.recordTelemetryDropped(remote_dropped);
    }

    if (remote_enqueued > 0) {
        wakeIoLoop();
    }

    for (const auto& cb : local_subs) {
        cb(env);
    }
    return Status::Ok();
}

uint64_t TcpJsonBridge::subscribeTelemetry(const std::string& key_expr, TelemetryCallback cb) {
    if (key_expr.empty() || !cb) {
        return 0;
    }
    std::lock_guard<std::mutex> lock(registry_mu_);
    const uint64_t id = next_sub_id_++;
    subs_.push_back(SubscriptionEntry{id, key_expr, std::move(cb)});
    return id;
}

void TcpJsonBridge::unsubscribeTelemetry(uint64_t sub_id) {
    if (sub_id == 0) {
        return;
    }
    std::lock_guard<std::mutex> lock(registry_mu_);
    subs_.erase(std::remove_if(subs_.begin(), subs_.end(),
                               [sub_id](const SubscriptionEntry& s) { return s.id == sub_id; }),
                subs_.end());
}

Status TcpJsonBridge::registerQueryable(const std::string& key_expr, QueryHandler handler) {
    if (key_expr.empty() || !handler) {
        return Status::Error(ErrorCode::kInvalidArg, "Invalid queryable registration");
    }
    std::lock_guard<std::mutex> lock(registry_mu_);
    for (auto& entry : queryables_) {
        if (entry.pattern == key_expr) {
            entry.handler = std::move(handler);
            return Status::Ok();
        }
    }
    queryables_.push_back(QueryableEntry{key_expr, std::move(handler)});
    return Status::Ok();
}

ToolQueryResponse TcpJsonBridge::queryTool(const ToolQueryRequest& req) {
    if (!isOpen()) {
        return ToolQueryResponse{ErrorCode::kNotConnected, false, "TcpJsonBridge is not open", ""};
    }
    return gate_.execute(req, findQueryable(req.key_expr));
}

void TcpJsonBridge::setActiveEpoch(uint64_t epoch) noexcept {
    gate_.setActiveEpoch(epoch);
}

uint64_t TcpJsonBridge::activeEpoch() const noexcept {
    return gate_.activeEpoch();
}

void TcpJsonBridge::setSafetyValidator(SafetyValidatorFn validator) {
    gate_.setSafetyValidator(std::move(validator));
}

TransportBridgeStats TcpJsonBridge::stats() const {
    return gate_.stats();
}

ITransportBridge::QueryHandler TcpJsonBridge::findQueryable(const std::string& key_expr) const {
    std::lock_guard<std::mutex> lock(registry_mu_);
    for (const auto& q : queryables_) {
        if (matchTransportKeyExpr(q.pattern, key_expr)) {
            return q.handler;
        }
    }
    return {};
}

void TcpJsonBridge::wakeIoLoop() noexcept {
    if (wake_pipe_[1] >= 0) {
        const uint8_t b = 1;
        const ssize_t ignored = ::write(wake_pipe_[1], &b, 1);
        (void)ignored;
    }
}

void TcpJsonBridge::drainWakePipe() noexcept {
    if (wake_pipe_[0] < 0) {
        return;
    }
    uint8_t buf[64];
    while (::read(wake_pipe_[0], buf, sizeof(buf)) > 0) {
    }
}

void TcpJsonBridge::ioLoop() {
    while (!stop_requested_.load(std::memory_order_acquire)) {
        std::vector<pollfd> pfds;
        pfds.push_back(pollfd{wake_pipe_[0], POLLIN, 0});
        pfds.push_back(pollfd{listen_fd_, POLLIN, 0});

        {
            std::lock_guard<std::mutex> lock(clients_mu_);
            pfds.reserve(2 + clients_.size());
            for (const auto& kv : clients_) {
                short events = POLLIN;
                if (!kv.second.send_queue.empty()) {
                    events = static_cast<short>(events | POLLOUT);
                }
                pfds.push_back(pollfd{kv.first, events, 0});
            }
        }

        const int ready = ::poll(pfds.data(), static_cast<nfds_t>(pfds.size()), cfg_.poll_interval_ms);
        if (ready < 0) {
            if (errno == EINTR) {
                continue;
            }
            break;
        }
        if (ready == 0) {
            continue;
        }

        if ((pfds[0].revents & POLLIN) != 0) {
            drainWakePipe();
        }
        if (stop_requested_.load(std::memory_order_acquire)) {
            break;
        }
        if ((pfds[1].revents & POLLIN) != 0) {
            acceptPendingClients();
        }

        for (std::size_t i = 2; i < pfds.size(); ++i) {
            const int cfd = pfds[i].fd;
            const short rev = pfds[i].revents;
            if (rev == 0) {
                continue;
            }
            if ((rev & (POLLERR | POLLNVAL)) != 0) {
                std::lock_guard<std::mutex> lock(clients_mu_);
                removeClientLocked(cfd);
                continue;
            }
            if ((rev & POLLIN) != 0 || (rev & POLLHUP) != 0) {
                handleClientReadable(cfd);
            }
            if ((rev & POLLOUT) != 0) {
                (void)handleClientWritable(cfd);
            }
        }
    }
}

void TcpJsonBridge::acceptPendingClients() {
    while (!stop_requested_.load(std::memory_order_acquire)) {
        sockaddr_in peer{};
        socklen_t peer_len = sizeof(peer);
        const int cfd = ::accept(listen_fd_, reinterpret_cast<sockaddr*>(&peer), &peer_len);
        if (cfd < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
                break;
            }
            break;
        }
        setCloseOnExec(cfd);
        if (!setNonBlocking(cfd)) {
            ::close(cfd);
            continue;
        }
        const int nodelay = 1;
        (void)::setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        std::lock_guard<std::mutex> lock(clients_mu_);
        if (clients_.size() >= cfg_.max_clients) {
            ::close(cfd);
            continue;
        }
        ClientState state{};
        state.fd = cfd;
        clients_.emplace(cfd, std::move(state));
        client_count_.store(clients_.size(), std::memory_order_release);
    }
}

void TcpJsonBridge::handleClientReadable(int client_fd) {
    char buf[4096];
    std::vector<std::string> completed_lines;
    bool should_close = false;

    {
        std::lock_guard<std::mutex> lock(clients_mu_);
        const auto it = clients_.find(client_fd);
        if (it == clients_.end()) {
            return;
        }
        auto& client = it->second;
        while (true) {
            const ssize_t n = ::recv(client_fd, buf, sizeof(buf), 0);
            if (n > 0) {
                client.recv_buf.append(buf, static_cast<std::size_t>(n));
                if (client.recv_buf.size() > cfg_.max_line_bytes * 2U) {
                    should_close = true;
                    break;
                }
            } else if (n == 0) {
                should_close = true;
                break;
            } else {
                if (errno == EAGAIN || errno == EWOULDBLOCK) {
                    break;
                }
                if (errno == EINTR) {
                    continue;
                }
                should_close = true;
                break;
            }
        }

        std::size_t nl_pos = std::string::npos;
        while ((nl_pos = client.recv_buf.find('\n')) != std::string::npos) {
            std::string line = client.recv_buf.substr(0, nl_pos);
            client.recv_buf.erase(0, nl_pos + 1);
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            if (!line.empty()) {
                completed_lines.push_back(std::move(line));
            }
        }

        if (should_close) {
            removeClientLocked(client_fd);
        }
    }

    if (!should_close) {
        for (const auto& line : completed_lines) {
            processClientLine(client_fd, line);
        }
    }
}

bool TcpJsonBridge::handleClientWritable(int client_fd) {
    std::lock_guard<std::mutex> lock(clients_mu_);
    const auto it = clients_.find(client_fd);
    if (it == clients_.end()) {
        return false;
    }
    auto& client = it->second;
    while (!client.send_queue.empty()) {
        auto& front = client.send_queue.front();
        const std::size_t remaining = front.data.size() - front.offset;
        const ssize_t sent =
            ::send(client_fd, front.data.data() + front.offset, remaining, MSG_NOSIGNAL);
        if (sent > 0) {
            front.offset += static_cast<std::size_t>(sent);
            if (front.offset >= front.data.size()) {
                if (front.droppable && client.droppable_queued > 0) {
                    --client.droppable_queued;
                }
                client.send_queue.pop_front();
            }
        } else if (sent < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
            return true;
        } else if (sent < 0 && errno == EINTR) {
            continue;
        } else {
            removeClientLocked(client_fd);
            return false;
        }
    }
    return true;
}

void TcpJsonBridge::processClientLine(int client_fd, const std::string& line) {
    if (line.size() > cfg_.max_line_bytes) {
        enqueueReply(client_fd, "",
                     ToolQueryResponse{ErrorCode::kInvalidArg, false,
                                       "Line exceeds max_line_bytes", ""});
        return;
    }

    std::unordered_map<std::string, JsonField> fields;
    if (!parseTopLevelJsonObject(line, fields)) {
        enqueueReply(client_fd, "",
                     ToolQueryResponse{ErrorCode::kInvalidArg, false, "Malformed JSON line", ""});
        return;
    }

    std::string msg_type;
    if (const auto it = fields.find("type"); it != fields.end() && it->second.is_string) {
        msg_type = it->second.str_value;
    }

    std::string req_id;
    if (const auto it = fields.find("id"); it != fields.end()) {
        req_id = it->second.is_string ? it->second.str_value : it->second.raw;
    }

    if (msg_type == "ping") {
        std::ostringstream oss;
        oss << "{\"type\":\"pong\",\"id\":\"" << escapeJsonString(req_id)
            << "\",\"ts_ms\":" << steadyNowMs() << "}\n";
        enqueueRawLine(client_fd, oss.str(), false);
        return;
    }

    if (msg_type == "telemetry") {
        std::string key_expr;
        if (const auto it = fields.find("key"); it != fields.end() && it->second.is_string) {
            key_expr = it->second.str_value;
        }
        if (!key_expr.empty()) {
            TelemetryEnvelope env{};
            env.key_expr = key_expr;
            env.qos = TransportQos::kDropTelemetry;
            int64_t ts_val = 0;
            env.timestamp_ms = parseInt64Field(fields, "ts_ms", ts_val) ? ts_val : steadyNowMs();
            if (const auto it = fields.find("data"); it != fields.end()) {
                const std::string& raw = it->second.is_string ? it->second.str_value : it->second.raw;
                env.payload.assign(raw.begin(), raw.end());
            }
            std::vector<TelemetryCallback> local_subs;
            {
                std::lock_guard<std::mutex> lock(registry_mu_);
                for (const auto& sub : subs_) {
                    if (matchTransportKeyExpr(sub.pattern, env.key_expr) && sub.cb) {
                        local_subs.push_back(sub.cb);
                    }
                }
            }
            for (const auto& cb : local_subs) {
                cb(env);
            }
        }
        return;
    }

    if (msg_type != "query") {
        enqueueReply(client_fd, req_id,
                     ToolQueryResponse{ErrorCode::kInvalidArg, false,
                                       "Unsupported message type: " + msg_type, ""});
        return;
    }

    ToolQueryRequest req{};
    if (const auto it = fields.find("key"); it != fields.end() && it->second.is_string) {
        req.key_expr = it->second.str_value;
    }
    if (const auto it = fields.find("tool"); it != fields.end() && it->second.is_string) {
        req.tool_name = it->second.str_value;
    }
    if (const auto it = fields.find("args"); it != fields.end()) {
        req.args_json = it->second.is_string ? it->second.str_value : it->second.raw;
    } else {
        req.args_json = "{}";
    }

    uint64_t epoch_val = 0;
    if (parseUint64Field(fields, "epoch", epoch_val)) {
        req.epoch = epoch_val;
    }
    uint64_t seq_val = 0;
    if (parseUint64Field(fields, "cmd_seq", seq_val)) {
        req.cmd_seq = seq_val;
    }
    // Always stamp board-local monotonic SteadyMs on arrival: remote hosts send
    // wall-clock Unix epoch ms (Date.now()), which must never be mixed with
    // board steady_clock lease deadlines.
    req.issued_ms = steadyNowMs();

    {
        std::lock_guard<std::mutex> lock(job_mu_);
        job_queue_.push_back(PendingQueryJob{client_fd, std::move(req_id), std::move(req)});
    }
    job_cv_.notify_one();
}

void TcpJsonBridge::workerLoop() {
    while (true) {
        PendingQueryJob job{};
        {
            std::unique_lock<std::mutex> lock(job_mu_);
            job_cv_.wait(lock, [this]() {
                return stop_requested_.load(std::memory_order_acquire) || !job_queue_.empty();
            });
            if (stop_requested_.load(std::memory_order_acquire) && job_queue_.empty()) {
                return;
            }
            if (job_queue_.empty()) {
                continue;
            }
            job = std::move(job_queue_.front());
            job_queue_.pop_front();
        }

        const QueryHandler handler = findQueryable(job.request.key_expr);
        const ToolQueryResponse resp = gate_.execute(job.request, handler);
        enqueueReply(job.client_fd, job.request_id, resp);
    }
}

void TcpJsonBridge::enqueueReply(int client_fd,
                                 const std::string& id,
                                 const ToolQueryResponse& resp) {
    std::string result_json;
    if (resp.result_json.empty()) {
        result_json = "{}";
    } else if (looksLikeJsonContainer(resp.result_json)) {
        result_json = stripNewlines(resp.result_json);
    } else {
        result_json = "{\"raw\":\"" + escapeJsonString(resp.result_json) + "\"}";
    }

    std::ostringstream oss;
    oss << "{\"type\":\"reply\",\"id\":\"" << escapeJsonString(id)
        << "\",\"code\":\"" << errorCodeToWireString(resp.code)
        << "\",\"deduplicated\":" << (resp.deduplicated ? "true" : "false")
        << ",\"message\":\"" << escapeJsonString(resp.message)
        << "\",\"result\":" << result_json << "}\n";
    enqueueRawLine(client_fd, oss.str(), false);
}

void TcpJsonBridge::enqueueRawLine(int client_fd, std::string line, bool droppable) {
    bool queued = false;
    {
        std::lock_guard<std::mutex> lock(clients_mu_);
        const auto it = clients_.find(client_fd);
        if (it != clients_.end()) {
            it->second.send_queue.push_back(OutboundChunk{std::move(line), 0, droppable});
            if (droppable) {
                ++it->second.droppable_queued;
            }
            queued = true;
        }
    }
    if (queued) {
        wakeIoLoop();
    }
}

void TcpJsonBridge::removeClientLocked(int client_fd) noexcept {
    const auto it = clients_.find(client_fd);
    if (it != clients_.end()) {
        if (it->second.fd >= 0) {
            ::close(it->second.fd);
        }
        clients_.erase(it);
        client_count_.store(clients_.size(), std::memory_order_release);
    }
}

}  // namespace luma::core
