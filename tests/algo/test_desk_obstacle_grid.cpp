#include "luma/algo/desk_obstacle_grid.hpp"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "luma/algo/homography_mapper.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "test_framework.hpp"

namespace {

using namespace luma::algo;
using namespace luma::core;
using namespace luma::safety;
using namespace luma::skills;

HomographyMapper makeLinearTestHomography() {
    HomographyMapper m;
    const auto st = m.fit({
        {0.0f, 0.0f, 150.0f, 150.0f},
        {1.0f, 0.0f, 150.0f, -100.0f},
        {1.0f, 1.0f, 350.0f, -100.0f},
        {0.0f, 1.0f, 350.0f, 150.0f},
    });
    if (!st.ok()) {
        std::abort();
    }
    return m;
}

std::pair<float, float> xyToUv(float x_mm, float y_mm) {
    return {(150.0f - y_mm) / 250.0f, (x_mm - 150.0f) / 200.0f};
}

SkillCmdAckMsg makeCompletedMoveAck(const SkillStepOutput& out, SteadyMs ts_ms) {
    SkillCmdAckMsg ack{};
    for (const auto& cmd : out.cmds) {
        if (cmd.action == SkillAction::kMovePose || cmd.action == SkillAction::kHome) {
            ack.cmd_seq = cmd.cmd_seq;
        }
    }
    ack.timestamp_ms = ts_ms;
    ack.result = ErrorCode::kOk;
    ack.state = CmdAckState::kCompleted;
    return ack;
}

}  // namespace

// 1. Intermediate tall bottle on direct pick->drop line: vertical overflight Z_clear & clearance verification
LUMA_TEST(DOG01_IntermediateBottleElevatedVerticalOverflightAndClearanceCheck) {
    DeskObstacleGridConfig cfg{};
    cfg.nominal_transit_z_mm = 240.0f;
    cfg.carried_payload_drop_mm = 95.0f;
    cfg.vertical_margin_mm = 25.0f;
    cfg.max_overflight_z_mm = 365.0f;

    DeskObstacleGrid grid(cfg);
    // Tall spray bottle (height = 180mm) standing directly on the straight line (200,-60) -> (300,+60) at (250, 0)
    grid.addObstacle(DeskObstacle25D{"mid_bottle", "bottle_tall", 250.0f, 0.0f, 30.0f, 180.0f});
    LUMA_EXPECT_TRUE(grid.obstacleHeightAt(250.0f, 0.0f) >= 180.0f);
    LUMA_EXPECT_TRUE(grid.obstacleHeightAt(150.0f, 120.0f) == 0.0f);

    // Naive straight trajectory at Z=240mm -> payload bottom at 240 - 95 = 145mm < 180mm -> COLLIDES!
    const auto naive_rep = grid.verifyTrajectoryClearance(
        CorridorWaypoint3f{200.0f, -60.0f, 240.0f},
        {CorridorWaypoint3f{300.0f, 60.0f, 240.0f}});
    LUMA_EXPECT_FALSE(naive_rep.collision_free);
    LUMA_EXPECT_TRUE(naive_rep.min_clearance_mm < 0.0f);

    // Planned corridor elevates Z_clear to 180 + 95 + 25 = 300mm <= 365mm and clears obstacle with >= 25mm margin!
    const auto plan = grid.planSafeCorridor(200.0f, -60.0f, 300.0f, 60.0f, 110.0f);
    LUMA_EXPECT_TRUE(plan.ok);
    LUMA_EXPECT_EQ(plan.strategy, CorridorStrategy::kElevatedOverflight);
    LUMA_EXPECT_TRUE(std::fabs(plan.cruise_z_mm - 300.0f) < 0.5f);
    LUMA_EXPECT_EQ(plan.waypoints.size(), std::size_t{3});

    const auto safe_rep = grid.verifyTrajectoryClearance(
        CorridorWaypoint3f{200.0f, -60.0f, 110.0f}, plan.waypoints);
    LUMA_EXPECT_TRUE(safe_rep.collision_free);
    // Over obstacle vertical clearance is 25mm; at initial lift column radial clearance is ~18.1mm >= 16mm horizontal margin
    LUMA_EXPECT_TRUE(safe_rep.min_clearance_mm >= cfg.horizontal_margin_mm);
}

// 2. Ultra-tall obstacle exceeding overflight ceiling: 2.5D A* horizontal detour corridor around obstacle
LUMA_TEST(DOG02_UltraTallObstacleLateral25DAStarDetourCorridor) {
    SafetyGuard guard;
    DeskObstacleGridConfig cfg{};
    cfg.nominal_transit_z_mm = 250.0f;
    cfg.max_overflight_z_mm = 320.0f;  // Tight Z ceiling forcing lateral bypass
    cfg.carried_payload_drop_mm = 95.0f;
    cfg.vertical_margin_mm = 25.0f;

    DeskObstacleGrid grid(cfg);
    // Tall 285mm thermos blocking straight path from (230, -75) to (230, +125) at (230, +25)
    // Required overflight Z = 285 + 95 + 25 = 405mm > 320mm -> MUST route lateral detour!
    grid.addObstacle(DeskObstacle25D{"tall_thermos", "thermos", 230.0f, 25.0f, 30.0f, 285.0f});

    const auto pose_ok = [&guard](float x, float y, float z) {
        return guard.validatePose(ArmPose{x, y, z, -45.0f, 0.0f, 5.0f}, 800U).ok();
    };

    const auto plan = grid.planSafeCorridor(230.0f, -75.0f, 230.0f, 125.0f, 110.0f, pose_ok);
    LUMA_EXPECT_TRUE(plan.ok);
    LUMA_EXPECT_EQ(plan.strategy, CorridorStrategy::kLateralDetour);
    // Must include at least 1 intermediate lateral bypass waypoint (total >= 4 waypoints)
    LUMA_EXPECT_TRUE(plan.waypoints.size() >= 4U);

    // Verify every single segment (vertical takeoff -> lateral detour -> vertical landing) is collision-free
    const auto rep = grid.verifyTrajectoryClearance(
        CorridorWaypoint3f{230.0f, -75.0f, 110.0f}, plan.waypoints);
    LUMA_EXPECT_TRUE(rep.collision_free);
    LUMA_EXPECT_TRUE(rep.min_clearance_mm >= 10.0f);

    // Every generated waypoint must also pass SafetyGuard physical fence!
    for (const auto& wp : plan.waypoints) {
        LUMA_EXPECT_TRUE(pose_ok(wp.x_mm, wp.y_mm, wp.z_mm));
    }
}

// 3. Tight twin-bottle open-claw interference precheck: lateral bias offset vs enclosed cluster safe rejection
LUMA_TEST(DOG03_OpenClawEnvelopeBiasAndTightClusterRejection) {
    DeskObstacleGridConfig cfg{};
    cfg.open_claw_outer_radius_mm = 42.0f;
    cfg.claw_safety_margin_mm = 6.0f;
    cfg.max_grasp_bias_mm = 16.0f;

    // Case A: Single neighbor at distance 66mm (< required 42 + 28 + 6 = 76mm by 10mm <= 16mm max bias!)
    // -> Planner finds a safe ~12mm lateral bias away from the neighbor!
    {
        DeskObstacleGrid grid(cfg);
        grid.addObstacle(DeskObstacle25D{"neighbor_a", "bottle", 240.0f, 66.0f, 28.0f, 135.0f});

        const auto res = grid.evaluateOpenClawGrasp(240.0f, 0.0f, 105.0f);
        LUMA_EXPECT_EQ(res.status, ClawPrecheckStatus::kBiasedClear);
        // Biased away from +Y neighbor -> shifted toward -Y!
        LUMA_EXPECT_TRUE(res.bias_y_mm < -8.0f);
        LUMA_EXPECT_TRUE(std::hypot(res.bias_x_mm, res.bias_y_mm) <= cfg.max_grasp_bias_mm + 0.1f);
        LUMA_EXPECT_TRUE(res.min_radial_margin_mm >= 0.0f);
    }

    // Case B: Sandwiched between two tightly packed bottles on both sides (+52mm and -52mm)
    // -> No offset within max_grasp_bias_mm can clear both neighbors -> safe kCollisionBlocked rejection!
    {
        DeskObstacleGrid grid(cfg);
        grid.addObstacle(DeskObstacle25D{"left_bottle", "bottle", 240.0f, 52.0f, 28.0f, 135.0f});
        grid.addObstacle(DeskObstacle25D{"right_bottle", "bottle", 240.0f, -52.0f, 28.0f, 135.0f});

        const auto res = grid.evaluateOpenClawGrasp(240.0f, 0.0f, 105.0f);
        LUMA_EXPECT_EQ(res.status, ClawPrecheckStatus::kCollisionBlocked);
        LUMA_EXPECT_TRUE(res.min_radial_margin_mm < 0.0f);
    }
}

// 4. End-to-end PickPlaceSkill integration: executes multi-waypoint lateral detour around tall blocking obstacle
LUMA_TEST(DOG04_PickPlaceSkillExecutesMultiWaypointDetourAndOpenClawBias) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.enable_obstacle_corridor = true;
    cfg.enable_open_claw_precheck = true;
    cfg.obstacle_grid_cfg.max_overflight_z_mm = 320.0f;
    cfg.obstacle_grid_cfg.open_claw_outer_radius_mm = 42.0f;
    cfg.drop_slots = {
        {"orange_home", "bottle_orange", 230.0f, 125.0f, 110.0f, 35.0f},
    };
    // Place a tall 290mm obstacle right on the transit path between (230, -65) and (230, +125) at (230, +30)
    cfg.static_obstacles.push_back(
        DeskObstacle25D{"center_thermos", "thermos", 230.0f, 30.0f, 28.0f, 290.0f});

    PickPlaceSkill skill(guard, makeLinearTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeCompletedMoveAck(out, t += 300));

    // bottle_orange at (230, -65), plus nearby bottle_blue at (296, -65) (66mm in +X -> triggers safe -X claw bias!)
    const auto [o_u, o_v] = xyToUv(230.0f, -65.0f);
    const auto [b_u, b_v] = xyToUv(296.0f, -65.0f);
    out = skill.onGlobalDetections(
        {
            {"bottle_orange", o_u, o_v, 0.93f},
            {"bottle_blue", b_u, b_v, 0.90f},
        },
        t += 100);

    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(skill.stats().claw_biases_applied, uint32_t{1});
    LUMA_EXPECT_FALSE(out.cmds.empty());

    out = skill.onCmdAck(makeCompletedMoveAck(out, t += 300));  // -> kAligningWrist
    BookOffsetMsg centered{};
    centered.timestamp_ms = (t += 100);
    centered.valid = 1;
    centered.confidence = 0.92f;
    out = skill.onWristTargetOffset(centered);                  // -> kPreGraspOffset (with -X bias!)
    LUMA_EXPECT_FALSE(out.cmds.empty());
    LUMA_EXPECT_TRUE(out.cmds[0].target_pose.x_mm < 226.0f);

    out = skill.onCmdAck(makeCompletedMoveAck(out, t += 250));  // -> kDescending
    out = skill.onCmdAck(makeCompletedMoveAck(out, t += 250));  // -> kClosingClaw
    ArmPose solid = skill.currentPose();
    solid.claw_deg = -10.0f;
    skill.syncArmPose(solid);
    out = skill.onCmdAck(makeCompletedMoveAck(out, t += 250));  // -> kLifting (plans lateral detour!)
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kLifting);
    LUMA_EXPECT_EQ(skill.stats().corridor_detours, uint32_t{1});
    LUMA_EXPECT_TRUE(skill.lastCorridorPlan().has_value());
    LUMA_EXPECT_EQ(skill.lastCorridorPlan()->strategy, CorridorStrategy::kLateralDetour);

    // Step through kLifting -> multi-waypoint kMovingToDrop (>= 2 horizontal legs!) -> kPlacing
    skill.syncArmPose(solid);
    out = skill.onCmdAck(makeCompletedMoveAck(out, t += 250));  // -> kMovingToDrop (detour leg #1)
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kMovingToDrop);

    int transit_legs = 1;
    while (skill.pickState() == PickPlaceState::kMovingToDrop) {
        out = skill.onCmdAck(makeCompletedMoveAck(out, t += 250));
        if (skill.pickState() == PickPlaceState::kMovingToDrop) {
            ++transit_legs;
        }
    }
    LUMA_EXPECT_TRUE(transit_legs >= 2);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kPlacing);
}

LUMA_TEST_MAIN()
