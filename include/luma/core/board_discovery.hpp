#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

#include "luma/core/types.hpp"

namespace luma::core {

constexpr uint16_t kBoardDiscoveryDefaultPort = 17449U;
constexpr const char* kBoardDiscoveryProbeMagic = "LUMA_DISCOVER_V1";
constexpr const char* kBoardDiscoveryReplyMagic = "LUMA_BOARD_V1";

struct BoardDiscoveryInfo {
    std::string board_id = "luma-rk3588";
    uint16_t tcp_port = 17447U;
    uint16_t udp_audio_port = 17448U;
    uint16_t discovery_port = kBoardDiscoveryDefaultPort;
    bool sim_silent = false;
    bool dry_run = true;
    std::string version = "v4";
};

/**
 * @brief Parse a discovery probe UDP datagram (`LUMA_DISCOVER_V1` plain string,
 *        `LUMA_DISCOVER_V1|<nonce>`, or JSON `{"magic":"LUMA_DISCOVER_V1","nonce":"..."}`).
 * @return true if valid discovery probe; `out_nonce` contains sanitized alphanumeric nonce.
 */
bool parseBoardDiscoveryProbe(const uint8_t* data,
                              std::size_t len,
                              std::string& out_nonce) noexcept;

/**
 * @brief Serialize a compact UTF-8 JSON discovery beacon reply (`LUMA_BOARD_V1`).
 */
std::string serializeBoardDiscoveryReply(const BoardDiscoveryInfo& info,
                                         const std::string& nonce);

/**
 * @brief Lightweight non-blocking UDP responder (:17449) enabling zero-config `< 500ms`
 *        `--board-ip auto` discovery across LAN and loopback without mDNS daemon overhead.
 */
class BoardDiscoveryResponder final {
public:
    BoardDiscoveryResponder(std::string bind_address,
                            uint16_t discovery_port,
                            BoardDiscoveryInfo info);
    ~BoardDiscoveryResponder();

    BoardDiscoveryResponder(const BoardDiscoveryResponder&) = delete;
    BoardDiscoveryResponder& operator=(const BoardDiscoveryResponder&) = delete;

    Status start();
    void stop() noexcept;

    bool isRunning() const noexcept { return running_.load(std::memory_order_acquire); }
    uint16_t boundPort() const noexcept { return bound_port_.load(std::memory_order_acquire); }
    uint64_t probesHandled() const noexcept {
        return probes_handled_.load(std::memory_order_acquire);
    }

    void updateInfo(BoardDiscoveryInfo info);

private:
    void runLoop();

    std::string bind_address_;
    uint16_t requested_port_ = kBoardDiscoveryDefaultPort;
    mutable std::mutex info_mu_;
    BoardDiscoveryInfo info_;

    int sock_fd_ = -1;
    std::atomic<uint16_t> bound_port_{0};
    std::atomic<bool> running_{false};
    std::atomic<bool> stop_flag_{false};
    std::atomic<uint64_t> probes_handled_{0};
    std::thread thread_;
};

}  // namespace luma::core
