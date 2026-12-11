#include "luma/core/transport_bridge.hpp"
#include "luma/safety/safety_guard.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <cstdint>
#include <string>
#include <thread>
#include <vector>

using luma::core::ArmPose;
using luma::core::ErrorCode;
using luma::core::InProcTransportBridge;
using luma::core::InProcTransportBridgeConfig;
using luma::core::Status;
using luma::core::TelemetryEnvelope;
using luma::core::ToolQueryRequest;
using luma::core::ToolQueryResponse;
using luma::core::TransportQos;
using luma::core::matchTransportKeyExpr;

LUMA_TEST(TB01_PubSubTelemetryExactAndWildcardRouting) {
    LUMA_EXPECT_TRUE(matchTransportKeyExpr("luma/v3/telemetry/**", "luma/v3/telemetry/arm_state"));
    LUMA_EXPECT_TRUE(matchTransportKeyExpr("luma/v3/telemetry/**", "luma/v3/telemetry/scene/fps"));
    LUMA_EXPECT_FALSE(matchTransportKeyExpr("luma/v3/telemetry/**", "luma/v3/telemetry_other/x"));
    LUMA_EXPECT_TRUE(matchTransportKeyExpr("luma/v3/arm", "luma/v3/arm"));
    LUMA_EXPECT_FALSE(matchTransportKeyExpr("", "luma/v3/arm"));

    InProcTransportBridgeConfig cfg{};
    cfg.max_telemetry_payload_bytes = 64;
    InProcTransportBridge bridge(cfg);

    TelemetryEnvelope env{};
    env.key_expr = "luma/v3/telemetry/arm_state";
    env.qos = TransportQos::kDropTelemetry;
    env.payload = {0x01, 0x02, 0x03};

    // Publishing before open() must fail cleanly.
    LUMA_EXPECT_EQ(bridge.publishTelemetry(env).code, ErrorCode::kNotConnected);
    LUMA_EXPECT_TRUE(bridge.open().ok());

    int wildcard_hits = 0;
    int exact_hits = 0;
    const uint64_t sub_wild = bridge.subscribeTelemetry(
        "luma/v3/telemetry/**", [&](const TelemetryEnvelope& e) {
            if (e.payload.size() == 3) {
                ++wildcard_hits;
            }
        });
    const uint64_t sub_exact = bridge.subscribeTelemetry(
        "luma/v3/telemetry/arm_state", [&](const TelemetryEnvelope&) { ++exact_hits; });

    LUMA_EXPECT_TRUE(bridge.publishTelemetry(env).ok());
    LUMA_EXPECT_EQ(wildcard_hits, 1);
    LUMA_EXPECT_EQ(exact_hits, 1);

    // Oversized DropTelemetry payload is dropped by QoS policy instead of blocking.
    TelemetryEnvelope oversized{};
    oversized.key_expr = "luma/v3/telemetry/arm_state";
    oversized.qos = TransportQos::kDropTelemetry;
    oversized.payload.assign(128, 0xAA);
    LUMA_EXPECT_EQ(bridge.publishTelemetry(oversized).code, ErrorCode::kQueueFull);

    // Unsubscribe exact and re-publish.
    bridge.unsubscribeTelemetry(sub_exact);
    LUMA_EXPECT_TRUE(bridge.publishTelemetry(env).ok());
    LUMA_EXPECT_EQ(wildcard_hits, 2);
    LUMA_EXPECT_EQ(exact_hits, 1);

    bridge.unsubscribeTelemetry(sub_wild);
    const auto st = bridge.stats();
    LUMA_EXPECT_EQ(st.telemetry_published, uint64_t{2});
    LUMA_EXPECT_EQ(st.telemetry_delivered, uint64_t{3});
    LUMA_EXPECT_EQ(st.telemetry_dropped, uint64_t{1});
}

LUMA_TEST(TB02_QueryableEpochAbaGuardAndIdempotencyDedup) {
    InProcTransportBridgeConfig cfg{};
    cfg.max_dedup_entries = 2;
    InProcTransportBridge bridge(cfg);
    LUMA_EXPECT_TRUE(bridge.open().ok());
    bridge.setActiveEpoch(5);

    int exec_count = 0;
    LUMA_EXPECT_TRUE(bridge.registerQueryable(
        "luma/v3/agent/tool/**",
        [&](const ToolQueryRequest& req) -> ToolQueryResponse {
            ++exec_count;
            return ToolQueryResponse{ErrorCode::kOk, false, "ok",
                                     "{\"tool\":\"" + req.tool_name + "\"}"};
        }).ok());

    // 1. Stale epoch (4 < 5) must be rejected without invoking handler.
    ToolQueryRequest stale{};
    stale.epoch = 4;
    stale.cmd_seq = 100;
    stale.key_expr = "luma/v3/agent/tool/set_lamp";
    stale.tool_name = "set_lamp";
    const auto r_stale = bridge.queryTool(stale);
    LUMA_EXPECT_EQ(r_stale.code, ErrorCode::kCancelled);
    LUMA_EXPECT_EQ(exec_count, 0);

    // 2. Active epoch (5) executes once; duplicate (epoch=5, cmd_seq=101) returns cached reply.
    ToolQueryRequest req{};
    req.epoch = 5;
    req.cmd_seq = 101;
    req.key_expr = "luma/v3/agent/tool/set_lamp";
    req.tool_name = "set_lamp";
    const auto r1 = bridge.queryTool(req);
    LUMA_EXPECT_TRUE(r1.ok());
    LUMA_EXPECT_FALSE(r1.deduplicated);
    LUMA_EXPECT_EQ(exec_count, 1);

    const auto r2 = bridge.queryTool(req);
    LUMA_EXPECT_TRUE(r2.ok());
    LUMA_EXPECT_TRUE(r2.deduplicated);
    LUMA_EXPECT_EQ(r2.result_json, r1.result_json);
    LUMA_EXPECT_EQ(exec_count, 1);

    // 3. Evict oldest dedup entry after max_dedup_entries=2 new unique sequences.
    req.cmd_seq = 102;
    LUMA_EXPECT_TRUE(bridge.queryTool(req).ok());
    req.cmd_seq = 103;
    LUMA_EXPECT_TRUE(bridge.queryTool(req).ok());
    LUMA_EXPECT_EQ(exec_count, 3);

    const auto st = bridge.stats();
    LUMA_EXPECT_EQ(st.queries_stale_epoch_rejected, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_deduplicated, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_handled, uint64_t{3});
}

LUMA_TEST(TB03_SafetyValidatorBlocksUnsafeToolBeforeHandlerRuns) {
    luma::safety::SafetyGuard guard;
    InProcTransportBridge bridge;
    LUMA_EXPECT_TRUE(bridge.open().ok());
    bridge.setActiveEpoch(1);

    // Bind SafetyGuard via injected validator callback (preserves core -> safety acyclic DAG).
    bridge.setSafetyValidator([&](const ToolQueryRequest& req) -> Status {
        if (req.tool_name == "move_pose_unsafe") {
            ArmPose unsafe{};
            unsafe.x_mm = 200.0f;
            unsafe.y_mm = -130.0f;  // > +28 deg wall hit
            unsafe.z_mm = 180.0f;
            return guard.validatePose(unsafe, 1000);
        }
        return Status::Ok();
    });

    int handler_runs = 0;
    LUMA_EXPECT_TRUE(bridge.registerQueryable(
        "luma/v3/agent/tool/**",
        [&](const ToolQueryRequest&) -> ToolQueryResponse {
            ++handler_runs;
            return ToolQueryResponse{ErrorCode::kOk, false, "executed", "{}"};
        }).ok());

    ToolQueryRequest bad{};
    bad.epoch = 1;
    bad.cmd_seq = 1;
    bad.key_expr = "luma/v3/agent/tool/move";
    bad.tool_name = "move_pose_unsafe";
    const auto r_bad = bridge.queryTool(bad);
    LUMA_EXPECT_EQ(r_bad.code, ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(handler_runs, 0);

    ToolQueryRequest good{};
    good.epoch = 1;
    good.cmd_seq = 2;
    good.key_expr = "luma/v3/agent/tool/move";
    good.tool_name = "move_pose_safe";
    const auto r_good = bridge.queryTool(good);
    LUMA_EXPECT_TRUE(r_good.ok());
    LUMA_EXPECT_EQ(handler_runs, 1);

    const auto st = bridge.stats();
    LUMA_EXPECT_EQ(st.queries_safety_rejected, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_handled, uint64_t{1});
}

LUMA_TEST(TB04_ConcurrentPubSubAndQueryableTSanStress) {
    InProcTransportBridge bridge;
    LUMA_EXPECT_TRUE(bridge.open().ok());
    bridge.setActiveEpoch(1);

    std::atomic<int> received{0};
    const uint64_t sub_id = bridge.subscribeTelemetry(
        "luma/v3/telemetry/**", [&](const TelemetryEnvelope&) {
            received.fetch_add(1, std::memory_order_relaxed);
        });

    std::atomic<int> handled{0};
    LUMA_EXPECT_TRUE(bridge.registerQueryable(
        "luma/v3/agent/tool/**",
        [&](const ToolQueryRequest&) -> ToolQueryResponse {
            handled.fetch_add(1, std::memory_order_relaxed);
            return ToolQueryResponse{ErrorCode::kOk, false, "ok", "{}"};
        }).ok());

    std::thread pub_thread([&]() {
        TelemetryEnvelope env{};
        env.key_expr = "luma/v3/telemetry/arm_state";
        env.payload = {1, 2, 3, 4};
        for (int i = 0; i < 100; ++i) {
            (void)bridge.publishTelemetry(env);
        }
    });

    std::thread rpc_thread([&]() {
        for (uint64_t seq = 1; seq <= 100; ++seq) {
            ToolQueryRequest req{};
            req.epoch = 1;
            req.cmd_seq = seq;
            req.key_expr = "luma/v3/agent/tool/ping";
            req.tool_name = "ping";
            const auto resp = bridge.queryTool(req);
            if (!resp.ok()) {
                std::abort();
            }
        }
    });

    pub_thread.join();
    rpc_thread.join();
    bridge.unsubscribeTelemetry(sub_id);

    LUMA_EXPECT_EQ(received.load(), 100);
    LUMA_EXPECT_EQ(handled.load(), 100);
}

LUMA_TEST_MAIN()
