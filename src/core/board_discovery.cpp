#include "luma/core/board_discovery.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sstream>
#include <sys/socket.h>
#include <unistd.h>
#include <utility>

#include "luma/core/tcp_json_bridge.hpp"

namespace luma::core {

namespace {

constexpr std::size_t kMaxProbeBytes = 512U;
constexpr std::size_t kMaxNonceLen = 48U;

bool isSafeNonceChar(char c) noexcept {
    return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
           c == '-' || c == '_';
}

std::string sanitizeNonce(const std::string& raw) {
    std::string clean;
    clean.reserve(std::min<std::size_t>(raw.size(), kMaxNonceLen));
    for (char c : raw) {
        if (clean.size() >= kMaxNonceLen) {
            break;
        }
        if (isSafeNonceChar(c)) {
            clean.push_back(c);
        }
    }
    return clean;
}

std::string extractJsonStringField(const std::string& json, const char* key) {
    const std::string pattern = std::string("\"") + key + "\"";
    std::size_t pos = json.find(pattern);
    if (pos == std::string::npos) {
        return {};
    }
    pos = json.find(':', pos + pattern.size());
    if (pos == std::string::npos) {
        return {};
    }
    pos = json.find('"', pos + 1U);
    if (pos == std::string::npos) {
        return {};
    }
    const std::size_t end = json.find('"', pos + 1U);
    if (end == std::string::npos || end <= pos) {
        return {};
    }
    return json.substr(pos + 1U, end - (pos + 1U));
}

}  // namespace

bool parseBoardDiscoveryProbe(const uint8_t* data,
                              std::size_t len,
                              std::string& out_nonce) noexcept {
    out_nonce.clear();
    if (data == nullptr || len == 0U || len > kMaxProbeBytes) {
        return false;
    }

    try {
        std::string text(reinterpret_cast<const char*>(data), len);
        while (!text.empty() &&
               (text.back() == '\n' || text.back() == '\r' || text.back() == ' ' ||
                text.back() == '\0')) {
            text.pop_back();
        }
        const std::string magic(kBoardDiscoveryProbeMagic);
        if (text == magic) {
            return true;
        }
        const std::string pipe_prefix = magic + "|";
        if (text.rfind(pipe_prefix, 0) == 0) {
            out_nonce = sanitizeNonce(text.substr(pipe_prefix.size()));
            return true;
        }
        if (!text.empty() && text.front() == '{') {
            const std::string parsed_magic = extractJsonStringField(text, "magic");
            if (parsed_magic == magic) {
                out_nonce = sanitizeNonce(extractJsonStringField(text, "nonce"));
                return true;
            }
        }
    } catch (...) {
        return false;
    }

    return false;
}

std::string serializeBoardDiscoveryReply(const BoardDiscoveryInfo& info,
                                         const std::string& nonce) {
    const std::string clean_nonce = sanitizeNonce(nonce);
    std::ostringstream oss;
    oss << "{\"magic\":\"" << kBoardDiscoveryReplyMagic << "\""
        << ",\"nonce\":\"" << clean_nonce << "\""
        << ",\"board_id\":\"" << TcpJsonBridge::escapeJsonString(info.board_id) << "\""
        << ",\"tcp_port\":" << info.tcp_port
        << ",\"udp_audio_port\":" << info.udp_audio_port
        << ",\"discovery_port\":" << info.discovery_port
        << ",\"sim_silent\":" << (info.sim_silent ? "true" : "false")
        << ",\"dry_run\":" << (info.dry_run ? "true" : "false")
        << ",\"version\":\"" << TcpJsonBridge::escapeJsonString(info.version) << "\"}";
    return oss.str();
}

BoardDiscoveryResponder::BoardDiscoveryResponder(std::string bind_address,
                                                 uint16_t discovery_port,
                                                 BoardDiscoveryInfo info)
    : bind_address_(std::move(bind_address)),
      requested_port_(discovery_port),
      info_(std::move(info)) {}

BoardDiscoveryResponder::~BoardDiscoveryResponder() {
    stop();
}

void BoardDiscoveryResponder::updateInfo(BoardDiscoveryInfo info) {
    std::lock_guard<std::mutex> lock(info_mu_);
    info_ = std::move(info);
}

Status BoardDiscoveryResponder::start() {
    if (running_.load(std::memory_order_acquire)) {
        return Status::Ok();
    }

    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) {
        return Status::Error(ErrorCode::kIoError, "Discovery UDP socket() failed");
    }

    const int one = 1;
    (void)::setsockopt(sock_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    (void)::setsockopt(sock_fd_, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
    const int fl = ::fcntl(sock_fd_, F_GETFL, 0);
    if (fl >= 0) {
        (void)::fcntl(sock_fd_, F_SETFL, fl | O_NONBLOCK);
    }

    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(requested_port_);
    if (bind_address_.empty() || bind_address_ == "0.0.0.0") {
        addr.sin_addr.s_addr = htonl(INADDR_ANY);
    } else if (::inet_pton(AF_INET, bind_address_.c_str(), &addr.sin_addr) != 1) {
        ::close(sock_fd_);
        sock_fd_ = -1;
        return Status::Error(ErrorCode::kInvalidArg, "Invalid discovery UDP bind address");
    }

    if (::bind(sock_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        const int err = errno;
        ::close(sock_fd_);
        sock_fd_ = -1;
        const ErrorCode code = (err == EADDRINUSE) ? ErrorCode::kAlreadyExists : ErrorCode::kIoError;
        return Status::Error(code, std::string("Discovery UDP bind() failed: ") + std::strerror(err));
    }

    sockaddr_in actual{};
    socklen_t actual_len = sizeof(actual);
    uint16_t actual_port = requested_port_;
    if (::getsockname(sock_fd_, reinterpret_cast<sockaddr*>(&actual), &actual_len) == 0) {
        actual_port = ntohs(actual.sin_port);
    }
    bound_port_.store(actual_port, std::memory_order_release);
    {
        std::lock_guard<std::mutex> lock(info_mu_);
        info_.discovery_port = actual_port;
    }

    stop_flag_.store(false, std::memory_order_release);
    running_.store(true, std::memory_order_release);
    thread_ = std::thread([this]() { runLoop(); });
    return Status::Ok();
}

void BoardDiscoveryResponder::stop() noexcept {
    stop_flag_.store(true, std::memory_order_release);
    if (thread_.joinable()) {
        thread_.join();
    }
    if (sock_fd_ >= 0) {
        ::close(sock_fd_);
        sock_fd_ = -1;
    }
    running_.store(false, std::memory_order_release);
    bound_port_.store(0U, std::memory_order_release);
}

void BoardDiscoveryResponder::runLoop() {
    uint8_t rx_buf[kMaxProbeBytes + 16U];
    std::string nonce;

    while (!stop_flag_.load(std::memory_order_acquire)) {
        pollfd pfd{sock_fd_, POLLIN, 0};
        const int rc = ::poll(&pfd, 1, 15);
        if (rc <= 0 || (pfd.revents & POLLIN) == 0) {
            continue;
        }
        while (!stop_flag_.load(std::memory_order_acquire)) {
            sockaddr_in peer{};
            socklen_t peer_len = sizeof(peer);
            const ssize_t n = ::recvfrom(sock_fd_, rx_buf, kMaxProbeBytes, 0,
                                         reinterpret_cast<sockaddr*>(&peer), &peer_len);
            if (n <= 0) {
                break;
            }
            if (!parseBoardDiscoveryProbe(rx_buf, static_cast<std::size_t>(n), nonce)) {
                continue;
            }
            BoardDiscoveryInfo info_snapshot;
            {
                std::lock_guard<std::mutex> lock(info_mu_);
                info_snapshot = info_;
            }
            const std::string reply = serializeBoardDiscoveryReply(info_snapshot, nonce);
            const ssize_t sent = ::sendto(sock_fd_, reply.data(), reply.size(), MSG_NOSIGNAL,
                                          reinterpret_cast<const sockaddr*>(&peer), peer_len);
            if (sent > 0) {
                probes_handled_.fetch_add(1U, std::memory_order_relaxed);
            }
        }
    }
}

}  // namespace luma::core
