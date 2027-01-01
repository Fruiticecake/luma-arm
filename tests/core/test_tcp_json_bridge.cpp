#include "luma/app/embodied_tool_router.hpp"
#include "luma/core/tcp_json_bridge.hpp"
#include "luma/safety/safety_guard.hpp"
#include "test_framework.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>

using luma::app::EmbodiedToolCallbacks;
using luma::app::EmbodiedToolKeys;
using luma::app::EmbodiedToolRouter;
using luma::core::ErrorCode;
using luma::core::Status;
using luma::core::TcpJsonBridge;
using luma::core::TcpJsonBridgeConfig;
using luma::core::TelemetryEnvelope;
using luma::core::TransportQos;
using luma::safety::SafetyGuard;

namespace {

int connectLoopback(uint16_t port) {
    const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) {
        return -1;
    }
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port);
    if (::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr) != 1) {
        ::close(fd);
        return -1;
    }
    if (::connect(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0) {
        ::close(fd);
        return -1;
    }
    return fd;
}

bool sendAllStr(int fd, const std::string& data) {
    std::size_t off = 0;
    while (off < data.size()) {
        const ssize_t n = ::send(fd, data.data() + off, data.size() - off, MSG_NOSIGNAL);
        if (n <= 0) {
            return false;
        }
        off += static_cast<std::size_t>(n);
    }
    return true;
}

bool readLineWithTimeout(int fd, std::string& leftover, std::string& out_line, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (true) {
        const std::size_t nl = leftover.find('\n');
        if (nl != std::string::npos) {
            out_line = leftover.substr(0, nl);
            leftover.erase(0, nl + 1);
            return true;
        }
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
            return false;
        }
        const int rem_ms = static_cast<int>(
            std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
        pollfd pfd{fd, POLLIN, 0};
        const int rc = ::poll(&pfd, 1, std::max(1, rem_ms));
        if (rc <= 0) {
            return false;
        }
        char buf[1024];
        const ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
        if (n <= 0) {
            return false;
        }
        leftover.append(buf, static_cast<std::size_t>(n));
    }
}

bool waitForClients(const TcpJsonBridge& bridge, std::size_t expected, int timeout_ms) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (bridge.clientCount() >= expected) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return bridge.clientCount() >= expected;
}

}  // namespace

LUMA_TEST(TCP01_TelemetryBroadcastAndWireFormat) {
    TcpJsonBridgeConfig cfg{};
    cfg.bind_address = "127.0.0.1";
    cfg.port = 0;  // Ephemeral port
    TcpJsonBridge bridge(cfg);

    LUMA_EXPECT_TRUE(bridge.open().ok());
    const uint16_t port = bridge.boundPort();
    LUMA_EXPECT_TRUE(port > 0);

    const int client_fd = connectLoopback(port);
    LUMA_EXPECT_TRUE(client_fd >= 0);
    LUMA_EXPECT_TRUE(waitForClients(bridge, 1, 1000));

    const std::string payload = R"({"supply_mv":12350,"light_percent":40})";
    TelemetryEnvelope env{};
    env.key_expr = "luma/v3/telemetry/arm_state";
    env.qos = TransportQos::kDropTelemetry;
    env.timestamp_ms = 123456;
    env.payload.assign(payload.begin(), payload.end());
    LUMA_EXPECT_TRUE(bridge.publishTelemetry(env).ok());

    std::string buf;
    std::string line;
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("type":"telemetry")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("key":"luma/v3/telemetry/arm_state")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("ts_ms":123456)") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("data":{"supply_mv":12350,"light_percent":40})") !=
                     std::string::npos);

    ::close(client_fd);
    bridge.close();
}

LUMA_TEST(TCP02_QueryableRpcAbaEpochDedupAndSafetyGuardRejection) {
    TcpJsonBridgeConfig cfg{};
    cfg.bind_address = "127.0.0.1";
    cfg.port = 0;
    TcpJsonBridge bridge(cfg);
    LUMA_EXPECT_TRUE(bridge.open().ok());
    bridge.setActiveEpoch(5);

    SafetyGuard guard;
    std::atomic<int> express_calls{0};
    std::atomic<int> spotlight_calls{0};
    std::atomic<int> release_calls{0};

    EmbodiedToolCallbacks cbs{};
    cbs.on_express_state_ex = [&](const std::string&, uint8_t, bool, float) {
        express_calls.fetch_add(1, std::memory_order_relaxed);
        return Status::Ok();
    };
    cbs.on_snap_camera = [](const std::string&) { return std::string("AQID"); };
    cbs.on_spotlight_point = [&](float, float, float, uint8_t, uint32_t) {
        spotlight_calls.fetch_add(1, std::memory_order_relaxed);
        return Status::Ok();
    };
    cbs.on_spotlight_release = [&]() { release_calls.fetch_add(1, std::memory_order_relaxed); };
    cbs.on_run_skill = [](const std::string&) { return Status::Ok(); };

    EmbodiedToolRouter router(bridge, guard, std::move(cbs));
    LUMA_EXPECT_TRUE(router.registerAll().ok());

    const int client_fd = connectLoopback(bridge.boundPort());
    LUMA_EXPECT_TRUE(client_fd >= 0);
    LUMA_EXPECT_TRUE(waitForClients(bridge, 1, 1000));

    std::string rx_buf;
    std::string line;

    // 1. Valid express_state RPC (also verifies split TCP write reassembly)
    const std::string q1 =
        R"({"type":"query","id":"req-1","epoch":5,"cmd_seq":1,"key":"luma/v3/agent/tool/express_state","tool":"express_state","args":{"gesture":"double_nod","light_pct":80},"issued_ms":1000})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q1.substr(0, 37)));
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q1.substr(37)));

    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("type":"reply")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-1")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"ok")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("deduplicated":false)") != std::string::npos);
    LUMA_EXPECT_EQ(express_calls.load(), 1);

    // 2. Duplicate (epoch=5, cmd_seq=1) must return cached deduplicated reply without re-executing
    const std::string q2 =
        R"({"type":"query","id":"req-2","epoch":5,"cmd_seq":1,"key":"luma/v3/agent/tool/express_state","tool":"express_state","args":{"gesture":"double_nod","light_pct":80},"issued_ms":1005})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q2));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-2")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"ok")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("deduplicated":true)") != std::string::npos);
    LUMA_EXPECT_EQ(express_calls.load(), 1);

    // 3. Stale epoch (4 < 5) rejected by ABA guard
    const std::string q3 =
        R"({"type":"query","id":"req-3","epoch":4,"cmd_seq":2,"key":"luma/v3/agent/tool/express_state","tool":"express_state","args":{"gesture":"double_nod"},"issued_ms":1010})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q3));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-3")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"cancelled")") != std::string::npos);
    LUMA_EXPECT_EQ(express_calls.load(), 1);

    // 4. SafetyGuard rejection: spotlight_point Z=20mm (< 60mm floor)
    const std::string q4 =
        R"({"type":"query","id":"req-4","epoch":5,"cmd_seq":3,"key":"luma/v3/agent/tool/spotlight_point","tool":"spotlight_point","args":{"x_mm":220,"y_mm":0,"z_mm":20,"light_pct":85,"ttl_ms":500},"issued_ms":1020})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q4));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-4")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"safety_violation")") != std::string::npos);
    LUMA_EXPECT_EQ(spotlight_calls.load(), 0);

    // 5. SafetyGuard rejection: express_state yaw=40 deg (> +28 deg wall fence)
    const std::string q5 =
        R"({"type":"query","id":"req-5","epoch":5,"cmd_seq":4,"key":"luma/v3/agent/tool/express_state","tool":"express_state","args":{"gesture":"look_at_speaker","yaw_deg":40},"issued_ms":1030})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q5));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-5")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"safety_violation")") != std::string::npos);
    LUMA_EXPECT_EQ(express_calls.load(), 1);

    // 6. Valid snap_camera + spotlight_point with cross-machine Unix-epoch issued_ms
    //    (verifies board stamps local monotonic SteadyMs so ttl_ms lease expires reliably!)
    const std::string q6 =
        R"({"type":"query","id":"req-6","epoch":5,"cmd_seq":5,"key":"luma/v3/agent/tool/snap_camera","tool":"snap_camera","args":{"camera":"global"},"issued_ms":1798800000000})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q6));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-6")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"ok")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("jpeg_b64":"AQID")") != std::string::npos);

    const std::string q7 =
        R"({"type":"query","id":"req-7","epoch":5,"cmd_seq":6,"key":"luma/v3/agent/tool/spotlight_point","tool":"spotlight_point","args":{"x_mm":220,"y_mm":0,"z_mm":180,"light_pct":85,"ttl_ms":500},"issued_ms":1798800000000})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q7));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("id":"req-7")") != std::string::npos);
    LUMA_EXPECT_TRUE(line.find(R"("code":"ok")") != std::string::npos);
    LUMA_EXPECT_EQ(spotlight_calls.load(), 1);
    const auto lease = router.spotlightLease();
    LUMA_EXPECT_TRUE(lease.active);
    LUMA_EXPECT_TRUE(lease.expires_at_ms < 1000000000000LL);
    LUMA_EXPECT_FALSE(router.tick(luma::core::steadyNowMs()));
    LUMA_EXPECT_TRUE(router.tick(luma::core::steadyNowMs() + 550));
    LUMA_EXPECT_EQ(release_calls.load(), 1);
    LUMA_EXPECT_FALSE(router.spotlightLease().active);

    // 7. Re-acquire spotlight lease then verify run_skill("home") cancels it cleanly
    const std::string q7b =
        R"({"type":"query","id":"req-7b","epoch":5,"cmd_seq":7,"key":"luma/v3/agent/tool/spotlight_point","tool":"spotlight_point","args":{"x_mm":220,"y_mm":0,"z_mm":180,"light_pct":85,"ttl_ms":2500},"issued_ms":1798800001000})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q7b));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("code":"ok")") != std::string::npos);
    LUMA_EXPECT_TRUE(router.spotlightLease().active);

    const std::string q7c =
        R"({"type":"query","id":"req-7c","epoch":5,"cmd_seq":8,"key":"luma/v3/agent/tool/run_skill","tool":"run_skill","args":{"skill":"home"},"issued_ms":1798800001100})"
        "\n";
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, q7c));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("code":"ok")") != std::string::npos);
    LUMA_EXPECT_FALSE(router.spotlightLease().active);

    // 8. Malformed JSON returns invalid_arg and keeps socket alive
    LUMA_EXPECT_TRUE(sendAllStr(client_fd, "{broken json\n"));
    LUMA_EXPECT_TRUE(readLineWithTimeout(client_fd, rx_buf, line, 1500));
    LUMA_EXPECT_TRUE(line.find(R"("code":"invalid_arg")") != std::string::npos);

    const auto st = bridge.stats();
    LUMA_EXPECT_EQ(st.queries_stale_epoch_rejected, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_deduplicated, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_safety_rejected, uint64_t{2});
    LUMA_EXPECT_EQ(st.queries_handled, uint64_t{5});

    ::close(client_fd);
    bridge.close();
}

LUMA_TEST_MAIN()
