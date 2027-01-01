#include <iostream>
#include <memory>
#include <string>

#include "luma/app/embodied_tool_router.hpp"
#include "luma/core/transport_bridge.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/skill_registry.hpp"
#include "test_framework.hpp"

LUMA_TEST(EmbodiedToolRouterAllLayers) {
    using namespace luma::app;
    using namespace luma::core;
    using namespace luma::safety;
    using namespace luma::skills;

    InProcTransportBridge bridge;
    LUMA_EXPECT_TRUE(bridge.open().ok());
    bridge.setActiveEpoch(10);

    SafetyGuard guard;
    SkillRegistry registry;
    auto pick = std::make_unique<PickPlaceSkill>(guard);
    auto* pick_raw = pick.get();
    LUMA_EXPECT_TRUE(registry.registerSkill(std::move(pick)).ok());
    LUMA_EXPECT_FALSE(pick_raw->isHoldingObject());
    LUMA_EXPECT_FALSE(registry.isHoldingObject());

    bool holding_override = false;
    int express_calls = 0;
    int spotlight_calls = 0;
    int release_calls = 0;
    std::string last_skill;

    EmbodiedToolCallbacks cbs;
    cbs.is_holding_object = [&]() { return holding_override || registry.isHoldingObject(); };
    cbs.on_express_state = [&](const std::string&, uint8_t) {
        ++express_calls;
        return Status::Ok();
    };
    cbs.on_snap_camera = [](const std::string&) { return std::string("AQID"); };
    cbs.on_spotlight_point = [&](float, float, float, uint8_t, uint32_t) {
        ++spotlight_calls;
        return Status::Ok();
    };
    cbs.on_spotlight_release = [&]() { ++release_calls; };
    cbs.on_run_skill = [&](const std::string& s) {
        last_skill = s;
        return Status::Ok();
    };

    EmbodiedToolRouter router(bridge, guard, std::move(cbs));
    LUMA_EXPECT_TRUE(router.registerAll().ok());

    // 1. Layer 1: express_state happy path + stale epoch ABA rejection
    auto stale = bridge.queryTool(ToolQueryRequest{9, 1, EmbodiedToolKeys::kExpressState,
                                                   "express_state",
                                                   R"({"gesture":"double_nod"})", 1000});
    LUMA_EXPECT_EQ(stale.code, ErrorCode::kCancelled);
    LUMA_EXPECT_EQ(express_calls, 0);

    auto nod = bridge.queryTool(ToolQueryRequest{10, 1, EmbodiedToolKeys::kExpressState,
                                                 "express_state",
                                                 R"({"gesture":"double_nod","light_pct":80})",
                                                 1000});
    LUMA_EXPECT_TRUE(nod.ok());
    LUMA_EXPECT_EQ(express_calls, 1);

    // Duplicate (epoch, cmd_seq) returns cached idempotent reply without double actuation
    auto nod_dup = bridge.queryTool(ToolQueryRequest{10, 1, EmbodiedToolKeys::kExpressState,
                                                     "express_state",
                                                     R"({"gesture":"double_nod","light_pct":80})",
                                                     1005});
    LUMA_EXPECT_TRUE(nod_dup.ok());
    LUMA_EXPECT_TRUE(nod_dup.deduplicated);
    LUMA_EXPECT_EQ(express_calls, 1);

    // 2. Layer 1 safety check: yaw > +28 deg rejected
    auto bad_yaw = bridge.queryTool(ToolQueryRequest{10, 2, EmbodiedToolKeys::kExpressState,
                                                     "express_state",
                                                     R"({"gesture":"look_at_speaker","yaw_deg":40})",
                                                     1010});
    LUMA_EXPECT_EQ(bad_yaw.code, ErrorCode::kSafetyViolation);

    // 3. Layer 2: snap_camera returns base64 JPEG
    auto snap = bridge.queryTool(ToolQueryRequest{10, 3, EmbodiedToolKeys::kSnapCamera,
                                                  "snap_camera", R"({"camera":"global"})", 1020});
    LUMA_EXPECT_TRUE(snap.ok());
    LUMA_EXPECT_TRUE(snap.result_json.find("AQID") != std::string::npos);

    // 4. Layer 2: spotlight_point SafetyGuard Z < 60mm rejected
    auto low_z = bridge.queryTool(
        ToolQueryRequest{10, 4, EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                         R"({"x_mm":220,"y_mm":0,"z_mm":20,"light_pct":85,"ttl_ms":500})", 1030});
    LUMA_EXPECT_EQ(low_z.code, ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(spotlight_calls, 0);

    // Valid spotlight_point acquires lease and auto-releases when ttl_ms expires
    auto spot = bridge.queryTool(
        ToolQueryRequest{10, 5, EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                         R"({"x_mm":240,"y_mm":40,"z_mm":180,"light_pct":85,"ttl_ms":500})", 2000});
    LUMA_EXPECT_TRUE(spot.ok());
    LUMA_EXPECT_EQ(spotlight_calls, 1);
    LUMA_EXPECT_TRUE(router.spotlightLease().active);
    LUMA_EXPECT_FALSE(router.tick(2499));
    LUMA_EXPECT_EQ(release_calls, 0);
    LUMA_EXPECT_TRUE(router.tick(2500));
    LUMA_EXPECT_EQ(release_calls, 1);
    LUMA_EXPECT_FALSE(router.spotlightLease().active);

    // 5. Layer 3 + Holding-Object Hard Lock: block express_state/spotlight_point, allow stop
    holding_override = true;
    auto blocked_nod = bridge.queryTool(ToolQueryRequest{10, 6, EmbodiedToolKeys::kExpressState,
                                                         "express_state",
                                                         R"({"gesture":"double_nod"})", 2600});
    LUMA_EXPECT_EQ(blocked_nod.code, ErrorCode::kBusy);
    auto blocked_spot = bridge.queryTool(
        ToolQueryRequest{10, 7, EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                         R"({"x_mm":220,"y_mm":0,"z_mm":180})", 2610});
    LUMA_EXPECT_EQ(blocked_spot.code, ErrorCode::kBusy);

    auto stop_ok = bridge.queryTool(ToolQueryRequest{10, 8, EmbodiedToolKeys::kRunSkill,
                                                     "run_skill", R"({"skill":"stop"})", 2620});
    LUMA_EXPECT_TRUE(stop_ok.ok());
    LUMA_EXPECT_EQ(last_skill, std::string("stop"));

    // Verify stats counts accurately track safety rejections, stale epoch, and dedup
    const auto st = bridge.stats();
    LUMA_EXPECT_EQ(st.queries_stale_epoch_rejected, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_deduplicated, uint64_t{1});
    LUMA_EXPECT_EQ(st.queries_safety_rejected, uint64_t{2});
}

LUMA_TEST_MAIN()
