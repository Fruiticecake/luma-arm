#include "luma/algo/homography_mapper.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <string>
#include <vector>

namespace {

using namespace luma::algo;
using namespace luma::core;
using namespace luma::safety;
using namespace luma::skills;

HomographyMapper makeTestHomography() {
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

SkillCmdAckMsg makeMoveAck(const SkillStepOutput& out, SteadyMs t_ms) {
    SkillCmdAckMsg ack{};
    for (const auto& c : out.cmds) {
        if (c.action == SkillAction::kMovePose || c.action == SkillAction::kHome) {
            ack.cmd_seq = c.cmd_seq;
        }
    }
    ack.timestamp_ms = t_ms;
    ack.result = ErrorCode::kOk;
    ack.state = CmdAckState::kCompleted;
    return ack;
}

bool hasDomainEvent(const SkillStepOutput& out,
                    SkillDomainEventType expected_type,
                    const std::string& detail_substr = {}) {
    for (const auto& ev : out.domain_events) {
        if (ev.type == expected_type &&
            (detail_substr.empty() || ev.detail.find(detail_substr) != std::string::npos)) {
            return true;
        }
    }
    return false;
}

SkillStepOutput advanceToClosingClaw(PickPlaceSkill& skill,
                                     const GlobalTargetDet& det,
                                     SteadyMs& t_ms,
                                     bool start_from_scan,
                                     int& luma_failures) {
    SkillStepOutput step{};
    if (start_from_scan) {
        step = skill.onGlobalDetections({det}, t_ms += 100);
        LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
        step = skill.onCmdAck(makeMoveAck(step, t_ms += 300));
    }
    BookOffsetMsg centered{};
    centered.timestamp_ms = (t_ms += 100);
    centered.valid = 1;
    centered.confidence = 0.92f;
    step = skill.onWristTargetOffset(centered);          // -> kPreGraspOffset
    step = skill.onCmdAck(makeMoveAck(step, t_ms += 250));  // -> kDescending
    step = skill.onCmdAck(makeMoveAck(step, t_ms += 250));  // -> kClosingClaw
    return step;
}

}  // namespace

// Scenario 1: Real bottle grasp (~-10 deg 0x0B stall readback while commanding +12 deg close)
LUMA_TEST(CL01_SolidBottleGraspAtMinus10DegCompletesWithoutFalseRetry) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.claw_open_deg = -50.0f;
    cfg.claw_close_deg = 12.0f;
    cfg.empty_grasp_claw_min_deg = 8.5f;
    cfg.drop_slots = {{"slot_0", "bottle_orange", 190.0f, 130.0f, 110.0f, 45.0f}};

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    out = advanceToClosingClaw(skill, {"bottle_orange", 0.60f, 0.50f, 0.92f}, t, true,
                               luma_failures);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kClosingClaw);

    // 0x0B reports -10.4 deg (claw blocked against bottle body)
    ArmPose fb = skill.currentPose();
    fb.claw_deg = -10.4f;
    skill.syncArmPose(fb);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kLifting);
    LUMA_EXPECT_TRUE(skill.isHoldingObject());
    LUMA_EXPECT_TRUE(skill.lastClawReadbackDeg().has_value());
    LUMA_EXPECT_TRUE(std::fabs(*skill.lastClawReadbackDeg() - (-10.4f)) < 0.05f);

    // Remains solidly held (-9.8 deg) through kLifting -> kMovingToDrop
    fb.claw_deg = -9.8f;
    skill.syncArmPose(fb);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kMovingToDrop);
    LUMA_EXPECT_EQ(skill.stats().empty_grasps_detected, uint32_t{0});
    LUMA_EXPECT_EQ(skill.stats().grasp_slips_detected, uint32_t{0});
    LUMA_EXPECT_EQ(skill.stats().pick_retries, uint32_t{0});

    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // Placing
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // ReleasingClaw
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // Retracting
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // ReturningHome
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{1});
}

// Scenario 2: +12 deg initial empty grasp -> open-claw retreat & wrist re-align -> -10 deg re-grasp succeeds
LUMA_TEST(CL02_InitialEmptyGraspAtPlus12DegReopensRealignsAndSucceedsOnRetry) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.max_pick_retries = 2;
    cfg.claw_open_deg = -50.0f;
    cfg.claw_close_deg = 12.0f;
    cfg.empty_grasp_claw_min_deg = 8.5f;
    cfg.drop_slots = {{"slot_0", "bottle_orange", 190.0f, 130.0f, 110.0f, 45.0f}};

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    out = advanceToClosingClaw(skill, {"bottle_orange", 0.60f, 0.50f, 0.92f}, t, true,
                               luma_failures);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kClosingClaw);

    // 1st close misses bottle: 0x0B reaches +12.2 deg
    ArmPose miss_fb = skill.currentPose();
    miss_fb.claw_deg = 12.2f;
    skill.syncArmPose(miss_fb);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    // Must NOT enter kLifting or mark holding/slot_occupied; must open claw & retreat to hover
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_FALSE(skill.isHoldingObject());
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{0});
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{0});
    LUMA_EXPECT_EQ(skill.stats().empty_grasps_detected, uint32_t{1});
    LUMA_EXPECT_EQ(skill.stats().pick_retries, uint32_t{1});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlaceGraspRetry, "closing_empty"));
    LUMA_EXPECT_TRUE(!out.cmds.empty());
    if (!out.cmds.empty()) {
        LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.claw_deg - (-50.0f)) < 0.5f);
        LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.z_mm - cfg.hover_z_mm) < 0.5f);
    }

    // Complete hover retreat -> enters kAligningWrist -> 2nd grasp succeeds at -10.1 deg
    out = skill.onCmdAck(makeMoveAck(out, t += 350));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);

    out = advanceToClosingClaw(skill, {"bottle_orange", 0.60f, 0.50f, 0.92f}, t, false,
                               luma_failures);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kClosingClaw);

    ArmPose hit_fb = skill.currentPose();
    hit_fb.claw_deg = -10.1f;
    skill.syncArmPose(hit_fb);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kLifting
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kLifting);
    LUMA_EXPECT_TRUE(skill.isHoldingObject());

    skill.syncArmPose(hit_fb);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kMovingToDrop
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kPlacing
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kReleasingClaw
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kRetracting
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kReturningHome
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{1});
}

// Scenario 3: Mid-lift kLifting slip (-10 deg at close, then slips to +12.5 deg during kLifting)
LUMA_TEST(CL03_MidLiftSlipDetectedAndRecoveredWithoutPollutingDropSlot) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.max_pick_retries = 2;
    cfg.claw_open_deg = -50.0f;
    cfg.claw_close_deg = 12.0f;
    cfg.empty_grasp_claw_min_deg = 8.5f;
    cfg.drop_slots = {{"slot_0", "bottle_blue", 200.0f, 125.0f, 110.0f, 45.0f}};

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    out = advanceToClosingClaw(skill, {"bottle_blue", 0.60f, 0.55f, 0.90f}, t, true,
                               luma_failures);
    ArmPose initial_grip = skill.currentPose();
    initial_grip.claw_deg = -9.5f;
    skill.syncArmPose(initial_grip);
    const auto lift_out = skill.onCmdAck(makeMoveAck(out, t += 300));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kLifting);
    LUMA_EXPECT_TRUE(skill.isHoldingObject());

    // Mid-lift slip: bottle slips out of jaws while lifting, 0x0B claw_deg snaps to +12.5 deg!
    out = skill.onClawFeedback(12.5f, t += 120);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_FALSE(skill.isHoldingObject());
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{0});
    LUMA_EXPECT_EQ(skill.stats().grasp_slips_detected, uint32_t{1});
    LUMA_EXPECT_EQ(skill.stats().pick_retries, uint32_t{1});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlaceGraspRetry, "lifting_slip"));
    LUMA_EXPECT_TRUE(!out.cmds.empty());
    if (!out.cmds.empty()) {
        LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.claw_deg - (-50.0f)) < 0.5f);
    }

    // Late Ack from the aborted kLifting command must be safely ignored
    const auto stale_out = skill.onCmdAck(makeMoveAck(lift_out, t += 50));
    LUMA_EXPECT_TRUE(stale_out.cmds.empty());
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);

    // Retry re-aligns and succeeds
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kAligningWrist
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);
    out = advanceToClosingClaw(skill, {"bottle_blue", 0.60f, 0.55f, 0.90f}, t, false,
                               luma_failures);
    ArmPose firm_grip = skill.currentPose();
    firm_grip.claw_deg = -10.8f;
    skill.syncArmPose(firm_grip);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kLifting
    skill.syncArmPose(firm_grip);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kMovingToDrop
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kMovingToDrop);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kPlacing
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kReleasingClaw
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kRetracting
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kReturningHome
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{1});
}

// Scenario 4: Exhausting max_pick_retries safely skips target, emits kPickPlaceGraspFailed,
// leaves drop slot FREE for remaining objects, and completes session cleanly.
LUMA_TEST(CL04_ExhaustedGraspRetriesEmitsFailedEventAndLeavesDropSlotUnpolluted) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.max_pick_retries = 2;  // 1 initial + 2 retries = 3 attempts max
    cfg.claw_open_deg = -50.0f;
    cfg.claw_close_deg = 12.0f;
    cfg.empty_grasp_claw_min_deg = 8.5f;
    cfg.drop_slots = {{"slot_0", "", 190.0f, 130.0f, 110.0f, 45.0f}};
    cfg.target_labels = {"bottle_orange", "bottle_blue"};

    // Target A at (u=0.60, v=0.35 -> X=220, Y=0) repeatedly slips/misses 3 times
    const GlobalTargetDet elusive_bottle{"bottle_orange", 0.60f, 0.35f, 0.90f};
    // Target B at (u=0.60, v=0.70 -> X=290, Y=0) is grabbable and should still get slot_0!
    const GlobalTargetDet good_bottle{"bottle_blue", 0.60f, 0.70f, 0.90f};

    SteadyMs t = 1000;
    PickPlaceSkill multi_skill(guard, makeTestHomography(), cfg);
    auto out = multi_skill.startSession(t);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));

    // Attempt 1 (initial) -> +12.0 deg empty grasp -> retry 1/2
    out = advanceToClosingClaw(multi_skill, elusive_bottle, t, true, luma_failures);
    ArmPose empty_pose = multi_skill.currentPose();
    empty_pose.claw_deg = 12.0f;
    multi_skill.syncArmPose(empty_pose);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));
    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(multi_skill.stats().pick_retries, uint32_t{1});

    // Attempt 2 (retry 1) -> lift slip via syncArmPose + onCmdAck -> retry 2/2
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // AligningWrist
    out = advanceToClosingClaw(multi_skill, elusive_bottle, t, false, luma_failures);
    ArmPose brief_grip = multi_skill.currentPose();
    brief_grip.claw_deg = -8.0f;
    multi_skill.syncArmPose(brief_grip);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kLifting
    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kLifting);
    ArmPose slipped_at_top = multi_skill.currentPose();
    slipped_at_top.claw_deg = 12.8f;
    multi_skill.syncArmPose(slipped_at_top);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // slip caught on kLifting Ack!
    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(multi_skill.stats().grasp_slips_detected, uint32_t{1});
    LUMA_EXPECT_EQ(multi_skill.stats().pick_retries, uint32_t{2});

    // Attempt 3 (retry 2 — final budget) -> +12.4 deg empty grasp -> EXHAUSTED!
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // AligningWrist
    out = advanceToClosingClaw(multi_skill, elusive_bottle, t, false, luma_failures);
    empty_pose.claw_deg = 12.4f;
    multi_skill.syncArmPose(empty_pose);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));

    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_FALSE(multi_skill.isHoldingObject());
    LUMA_EXPECT_EQ(multi_skill.occupiedSlotCount(), std::size_t{0});  // slot_0 still FREE!
    LUMA_EXPECT_EQ(multi_skill.stats().objects_tidied, uint32_t{0});
    LUMA_EXPECT_EQ(multi_skill.stats().targets_skipped, uint32_t{1});
    LUMA_EXPECT_EQ(multi_skill.stats().empty_grasps_detected, uint32_t{2});
    LUMA_EXPECT_EQ(multi_skill.stats().grasp_slips_detected, uint32_t{1});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlaceGraspFailed,
                                    "retries_exhausted=2"));

    // Park at scan_pose -> present BOTH elusive_bottle and good_bottle -> skips elusive_bottle and places good_bottle into slot_0!
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 350));
    out = multi_skill.onGlobalDetections({elusive_bottle, good_bottle}, t += 100);
    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(multi_skill.activeTargetLabel(), std::string("bottle_blue"));

    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // AligningWrist
    out = advanceToClosingClaw(multi_skill, good_bottle, t, false, luma_failures);
    ArmPose good_grip = multi_skill.currentPose();
    good_grip.claw_deg = -10.5f;
    multi_skill.syncArmPose(good_grip);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // Lifting
    multi_skill.syncArmPose(good_grip);
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // MovingToDrop (slot_0 = 190, 130)
    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kMovingToDrop);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.x_mm - 190.0f) < 0.5f);

    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // Placing
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // ReleasingClaw
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // Retracting
    out = multi_skill.onCmdAck(makeMoveAck(out, t += 300));  // ReturningHome
    LUMA_EXPECT_EQ(multi_skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(multi_skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_EQ(multi_skill.occupiedSlotCount(), std::size_t{1});
}

LUMA_TEST_MAIN()
