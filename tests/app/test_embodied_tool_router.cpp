#include <cassert>
#include <iostream>
#include <memory>
#include <string>

#include "luma/app/embodied_tool_router.hpp"
#include "luma/core/transport_bridge.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/skill_registry.hpp"

int main() {
    using namespace luma::app;
    using namespace luma::core;
    using namespace luma::safety;
    using namespace luma::skills;

    InProcTransportBridge bridge;
    assert(bridge.open().ok());
    bridge.setActiveEpoch(10);

    SafetyGuard guard;
    SkillRegistry registry;
    auto pick = std::make_unique<PickPlaceSkill>(guard);
    auto* pick_raw = pick.get();
    assert(registry.registerSkill(std::move(pick)).ok());
    assert(!pick_raw->isHoldingObject());
    assert(!registry.isHoldingObject());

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
    assert(router.registerAll().ok());

    // 1. Layer 1: express_state happy path + stale epoch ABA rejection
    auto stale = bridge.queryTool(ToolQueryRequest{9, 1, EmbodiedToolKeys::kExpressState,
                                                   "express_state",
                                                   R"({"gesture":"double_nod"})", 1000});
    assert(stale.code == ErrorCode::kCancelled);
    assert(express_calls == 0);

    auto nod = bridge.queryTool(ToolQueryRequest{10, 1, EmbodiedToolKeys::kExpressState,
                                                 "express_state",
                                                 R"({"gesture":"double_nod","light_pct":80})",
                                                 1000});
    assert(nod.ok());
    assert(express_calls == 1);

    // Duplicate (epoch, cmd_seq) returns cached idempotent reply without double actuation
    auto nod_dup = bridge.queryTool(ToolQueryRequest{10, 1, EmbodiedToolKeys::kExpressState,
                                                     "express_state",
                                                     R"({"gesture":"double_nod","light_pct":80})",
                                                     1005});
    assert(nod_dup.ok());
    assert(nod_dup.deduplicated);
    assert(express_calls == 1);

    // 2. Layer 1 safety check: yaw > +28° rejected
    auto bad_yaw = bridge.queryTool(ToolQueryRequest{10, 2, EmbodiedToolKeys::kExpressState,
                                                     "express_state",
                                                     R"({"gesture":"look_at_speaker","yaw_deg":40})",
                                                     1010});
    assert(bad_yaw.code == ErrorCode::kSafetyViolation);

    // 3. Layer 2: snap_camera returns base64 JPEG
    auto snap = bridge.queryTool(ToolQueryRequest{10, 3, EmbodiedToolKeys::kSnapCamera,
                                                  "snap_camera", R"({"camera":"global"})", 1020});
    assert(snap.ok());
    assert(snap.result_json.find("AQID") != std::string::npos);

    // 4. Layer 2: spotlight_point SafetyGuard Z < 60mm rejected
    auto low_z = bridge.queryTool(
        ToolQueryRequest{10, 4, EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                         R"({"x_mm":220,"y_mm":0,"z_mm":20,"light_pct":85,"ttl_ms":500})", 1030});
    assert(low_z.code == ErrorCode::kSafetyViolation);
    assert(spotlight_calls == 0);

    // Valid spotlight_point acquires lease and auto-releases when ttl_ms expires
    auto spot = bridge.queryTool(
        ToolQueryRequest{10, 5, EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                         R"({"x_mm":240,"y_mm":40,"z_mm":180,"light_pct":85,"ttl_ms":500})", 2000});
    assert(spot.ok());
    assert(spotlight_calls == 1);
    assert(router.spotlightLease().active);
    assert(!router.tick(2499));
    assert(release_calls == 0);
    assert(router.tick(2500));
    assert(release_calls == 1);
    assert(!router.spotlightLease().active);

    // 5. Layer 3 + Holding-Object Hard Lock: block express_state/spotlight_point, allow stop
    holding_override = true;
    auto blocked_nod = bridge.queryTool(ToolQueryRequest{10, 6, EmbodiedToolKeys::kExpressState,
                                                         "express_state",
                                                         R"({"gesture":"double_nod"})", 2600});
    assert(blocked_nod.code == ErrorCode::kBusy);
    auto blocked_spot = bridge.queryTool(
        ToolQueryRequest{10, 7, EmbodiedToolKeys::kSpotlightPoint, "spotlight_point",
                         R"({"x_mm":220,"y_mm":0,"z_mm":180})", 2610});
    assert(blocked_spot.code == ErrorCode::kBusy);

    auto stop_ok = bridge.queryTool(ToolQueryRequest{10, 8, EmbodiedToolKeys::kRunSkill,
                                                     "run_skill", R"({"skill":"stop"})", 2620});
    assert(stop_ok.ok());
    assert(last_skill == "stop");

    // Verify stats counts accurately track safety rejections, stale epoch, and dedup
    const auto st = bridge.stats();
    assert(st.queries_stale_epoch_rejected == 1);
    assert(st.queries_deduplicated == 1);
    assert(st.queries_safety_rejected == 2);

    std::cout << "test_embodied_tool_router PASSED\n";
    return 0;
}
