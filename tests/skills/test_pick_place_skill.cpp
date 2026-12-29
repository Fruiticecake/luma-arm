#include "luma/algo/homography_mapper.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/reading_assist_skill.hpp"
#include "luma/skills/skill_registry.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <memory>
#include <vector>

namespace {

using namespace luma::algo;
using namespace luma::core;
using namespace luma::safety;
using namespace luma::skills;

HomographyMapper makeTestHomography() {
    // Simple clean linear-perspective desk mapping:
    // u in [0, 1] -> Y from +150 to -100
    // v in [0, 1] -> X from 150 to 350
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

SkillCmdAckMsg makeCompletedAck(const SkillStepOutput& out, SteadyMs t_ms) {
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

bool hasAction(const SkillStepOutput& out, SkillAction action) {
    for (const auto& c : out.cmds) {
        if (c.action == action) {
            return true;
        }
    }
    return false;
}

}  // namespace

LUMA_TEST(PP01_FullSingleBottleCycleHomographyAndIbvsToDropZone) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.align_stable_frames = 2;
    cfg.grasp_offset_x_mm = 10.0f;
    cfg.grasp_offset_y_mm = -5.0f;
    cfg.drop_slots = {{"slot_0", "bottle", 190.0f, 130.0f, 110.0f, 55.0f}};

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    LUMA_EXPECT_FALSE(skill.isActive());

    // 1. Start session -> moves to scan_pose
    auto out = skill.startSession(1000);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kMovePose));

    // Complete scan park
    out = skill.onCmdAck(makeCompletedAck(out, 1500));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);

    // 2. Global camera sees a bottle at (u=0.6, v=0.5) -> desk (X=250, Y=0)
    out = skill.onGlobalDetections({{"bottle", 0.6f, 0.5f, 0.85f}}, 1600);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(out.cmds.size(), std::size_t{1});
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.x_mm - 250.0f) < 0.5f);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.y_mm - 0.0f) < 0.5f);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.z_mm - cfg.hover_z_mm) < 0.5f);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.claw_deg - cfg.claw_open_deg) < 0.5f);

    // Complete coarse approach -> enters kAligningWrist
    out = skill.onCmdAck(makeCompletedAck(out, 2600));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);

    // 3. Wrist camera IBVS step (bottle slightly off-center: dx=0.20, dy=-0.20)
    BookOffsetMsg off{};
    off.timestamp_ms = 2700;
    off.valid = 1;
    off.confidence = 0.80f;
    off.dx_norm = 0.20f;
    off.dy_norm = -0.20f;
    out = skill.onWristTargetOffset(off);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);
    LUMA_EXPECT_EQ(out.cmds.size(), std::size_t{1});
    LUMA_EXPECT_EQ(skill.stats().align_steps_sent, uint32_t{1});
    out = skill.onCmdAck(makeCompletedAck(out, 3000));

    // Converged inside deadband for 2 frames -> enters kPreGraspOffset (applies +10, -5 mm offset)
    off.timestamp_ms = 3100;
    off.dx_norm = 0.02f;
    off.dy_norm = -0.01f;
    out = skill.onWristTargetOffset(off);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);
    LUMA_EXPECT_TRUE(out.cmds.empty());

    off.timestamp_ms = 3200;
    out = skill.onWristTargetOffset(off);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kPreGraspOffset);
    LUMA_EXPECT_EQ(out.cmds.size(), std::size_t{1});
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.z_mm - cfg.pre_grasp_z_mm) < 0.5f);

    // 4. Descend -> CloseClaw -> Lift -> MoveToDrop -> Place -> ReleaseClaw -> Retract -> Home
    out = skill.onCmdAck(makeCompletedAck(out, 3800));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kDescending);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.z_mm - cfg.grasp_z_mm) < 0.5f);

    out = skill.onCmdAck(makeCompletedAck(out, 4800));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kClosingClaw);
    LUMA_EXPECT_FALSE(skill.isHoldingObject());

    out = skill.onCmdAck(makeCompletedAck(out, 5400));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kLifting);
    LUMA_EXPECT_TRUE(skill.isHoldingObject());
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.z_mm - cfg.transit_z_mm) < 0.5f);

    out = skill.onCmdAck(makeCompletedAck(out, 6300));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kMovingToDrop);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.x_mm - 190.0f) < 0.5f);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.y_mm - 130.0f) < 0.5f);

    out = skill.onCmdAck(makeCompletedAck(out, 7500));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kPlacing);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.z_mm - 110.0f) < 0.5f);

    out = skill.onCmdAck(makeCompletedAck(out, 8500));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReleasingClaw);

    out = skill.onCmdAck(makeCompletedAck(out, 9100));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kRetracting);
    LUMA_EXPECT_FALSE(skill.isHoldingObject());

    // Only 1 slot configured -> retracting completes and goes straight to kReturningHome
    out = skill.onCmdAck(makeCompletedAck(out, 9900));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kHome));

    // Complete home -> back to kIdle & emits kPickPlaceSessionEnded domain event
    out = skill.onCmdAck(makeCompletedAck(out, 10800));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kIdle);
    LUMA_EXPECT_EQ(out.domain_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(out.domain_events[0].type, SkillDomainEventType::kPickPlaceSessionEnded);
}

LUMA_TEST(PP02_MultiObjectTidyingIgnoresAlreadyPlacedInDropZone) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.align_stable_frames = 1;
    cfg.drop_slots = {
        {"slot_0", "", 190.0f, 130.0f, 110.0f, 55.0f},
        {"slot_1", "", 260.0f, 130.0f, 110.0f, 55.0f},
    };

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    auto out = skill.startSession(1000);
    out = skill.onCmdAck(makeCompletedAck(out, 1500));

    // Object A is already sitting inside slot_0 (X=190, Y=130 -> u=0.08, v=0.20)
    // Object B is on the main desk (X=270, Y=0 -> u=0.60, v=0.60)
    out = skill.onGlobalDetections({
        {"bottle", 0.08f, 0.20f, 0.95f},  // inside drop zone -> MUST be ignored!
        {"cup", 0.60f, 0.60f, 0.80f},     // valid desk target
    }, 1600);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.x_mm - 270.0f) < 1.0f);
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.y_mm - 0.0f) < 1.0f);

    // Fast-forward Object B all the way through placing into slot_0
    out = skill.onCmdAck(makeCompletedAck(out, 2000));  // -> Aligning
    BookOffsetMsg centered{};
    centered.timestamp_ms = 2100;
    centered.valid = 1;
    centered.confidence = 0.90f;
    out = skill.onWristTargetOffset(centered);          // -> PreGrasp
    out = skill.onCmdAck(makeCompletedAck(out, 2500));  // -> Descend
    out = skill.onCmdAck(makeCompletedAck(out, 3000));  // -> Close
    out = skill.onCmdAck(makeCompletedAck(out, 3500));  // -> Lift
    out = skill.onCmdAck(makeCompletedAck(out, 4000));  // -> MoveToDrop (slot_0)
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.x_mm - 190.0f) < 0.5f);
    out = skill.onCmdAck(makeCompletedAck(out, 4500));  // -> Place
    out = skill.onCmdAck(makeCompletedAck(out, 5000));  // -> Release
    out = skill.onCmdAck(makeCompletedAck(out, 5500));  // -> Retract
    out = skill.onCmdAck(makeCompletedAck(out, 6000));  // -> Back to kScanningGlobal for 2nd object!
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});

    // Complete park -> now only Object A inside drop zone remains -> scan timeout -> kReturningHome!
    out = skill.onCmdAck(makeCompletedAck(out, 6500));
    out = skill.onGlobalDetections({{"bottle", 0.08f, 0.20f, 0.95f}}, 6600);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);

    out = skill.onTick(6500 + cfg.scan_timeout_ms);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kHome));
}

LUMA_TEST(PP03_LampClearanceFloorBlocksUnsafeGraspZ) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.min_lamp_safe_z_mm = 80.0f;
    cfg.grasp_z_mm = 70.0f;  // Below lamp floor (even though > SafetyLimits::z_min_mm=60)

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    auto out = skill.startSession(1000);
    out = skill.onCmdAck(makeCompletedAck(out, 1500));

    // Must reject the unsafe grasp during global precheck!
    out = skill.onGlobalDetections({{"bottle", 0.6f, 0.5f, 0.90f}}, 1600);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_TRUE(out.cmds.empty());
    LUMA_EXPECT_TRUE(skill.stats().safety_rejects >= 1);
}

LUMA_TEST(PP04_WristLostRetriesAndSkipsToPreventInfiniteLoop) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.max_pick_retries = 1;
    cfg.wrist_lost_timeout_ms = 500;

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    auto out = skill.startSession(1000);
    out = skill.onCmdAck(makeCompletedAck(out, 1500));

    out = skill.onGlobalDetections({{"bottle", 0.6f, 0.5f, 0.90f}}, 1600);
    out = skill.onCmdAck(makeCompletedAck(out, 2000));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);

    // 1st wrist timeout -> retry #1 (re-approaches coarse)
    out = skill.onTick(2600);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(skill.stats().pick_retries, uint32_t{1});

    out = skill.onCmdAck(makeCompletedAck(out, 3200));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kAligningWrist);

    // 2nd wrist timeout -> exceeds max_pick_retries -> skips target & returns to scan!
    out = skill.onTick(3800);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_EQ(skill.stats().targets_skipped, uint32_t{1});

    // Same skipped bottle must NOT be picked again
    out = skill.onCmdAck(makeCompletedAck(out, 4200));
    out = skill.onGlobalDetections({{"bottle", 0.6f, 0.5f, 0.90f}}, 4300);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_TRUE(out.cmds.empty());
}

LUMA_TEST(PP05_HoldAwarePreemptionSafetyInvariants) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.align_stable_frames = 1;

    // Case A: User stop while EMPTY -> graceful kHome
    {
        PickPlaceSkill skill(guard, makeTestHomography(), cfg);
        auto out = skill.startSession(1000);
        out = skill.onPreempted(PreemptReason::kUserStop, 1200);
        LUMA_EXPECT_FALSE(skill.isActive());
        LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kHome));
        LUMA_EXPECT_FALSE(hasAction(out, SkillAction::kStop));
    }

    // Case B: User stop while HOLDING bottle -> kStop + warning TTS, NO blind kHome!
    {
        PickPlaceSkill skill(guard, makeTestHomography(), cfg);
        auto out = skill.startSession(1000);
        out = skill.onCmdAck(makeCompletedAck(out, 1200));
        out = skill.onGlobalDetections({{"bottle", 0.6f, 0.5f, 0.90f}}, 1300);
        out = skill.onCmdAck(makeCompletedAck(out, 1500));
        BookOffsetMsg ok{};
        ok.timestamp_ms = 1600;
        ok.valid = 1;
        ok.confidence = 0.90f;
        out = skill.onWristTargetOffset(ok);                // PreGrasp
        out = skill.onCmdAck(makeCompletedAck(out, 1800));  // Descend
        out = skill.onCmdAck(makeCompletedAck(out, 2000));  // CloseClaw
        out = skill.onCmdAck(makeCompletedAck(out, 2200));  // Lift -> NOW HOLDING!
        LUMA_EXPECT_TRUE(skill.isHoldingObject());

        out = skill.onPreempted(PreemptReason::kUserStop, 2300);
        LUMA_EXPECT_FALSE(skill.isActive());
        LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kStop));
        LUMA_EXPECT_FALSE(hasAction(out, SkillAction::kHome));
        LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kSpeakText));
    }

    // Case C: SafetyFault while HOLDING -> kStop only, NEVER kHome or release claw!
    {
        PickPlaceSkill skill(guard, makeTestHomography(), cfg);
        auto out = skill.startSession(1000);
        out = skill.onCmdAck(makeCompletedAck(out, 1200));
        out = skill.onGlobalDetections({{"bottle", 0.6f, 0.5f, 0.90f}}, 1300);
        out = skill.onCmdAck(makeCompletedAck(out, 1500));
        BookOffsetMsg ok{};
        ok.timestamp_ms = 1600;
        ok.valid = 1;
        ok.confidence = 0.90f;
        out = skill.onWristTargetOffset(ok);
        out = skill.onCmdAck(makeCompletedAck(out, 1800));
        out = skill.onCmdAck(makeCompletedAck(out, 2000));
        out = skill.onCmdAck(makeCompletedAck(out, 2200));
        LUMA_EXPECT_TRUE(skill.isHoldingObject());

        out = skill.onPreempted(PreemptReason::kSafetyFault, 2300);
        LUMA_EXPECT_FALSE(skill.isActive());
        LUMA_EXPECT_TRUE(hasAction(out, SkillAction::kStop));
        LUMA_EXPECT_FALSE(hasAction(out, SkillAction::kHome));
        LUMA_EXPECT_FALSE(hasAction(out, SkillAction::kMovePose));
    }
}

LUMA_TEST(PP06_MountsCleanlyInSkillRegistryWithPriorityArbitration) {
    SafetyGuard guard;
    SkillRegistry registry;

    auto pick_ptr = std::make_unique<PickPlaceSkill>(guard, makeTestHomography());
    auto* pick_raw = pick_ptr.get();
    LUMA_EXPECT_TRUE(registry.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());
    LUMA_EXPECT_TRUE(registry.registerSkill(std::move(pick_ptr)).ok());
    LUMA_EXPECT_EQ(registry.skillCount(), std::size_t{2});
    LUMA_EXPECT_EQ(pick_raw->priority(), kPriorityPickPlace);
    LUMA_EXPECT_TRUE(pick_raw->priority() < kPriorityReadingAssist);
    LUMA_EXPECT_TRUE(pick_raw->priority() > kPriorityPostReadingCuriosity);
}

LUMA_TEST(PP07_SequentialThreeObjectTidyDistinctSlotsAndExclusion) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.align_stable_frames = 1;
    cfg.max_objects_per_session = 3;
    cfg.detect_preoccupied_drop_slots = true;
    cfg.drop_slots = {
        {"slot_0", "bottle", 190.0f, 130.0f, 110.0f, 55.0f},
        {"slot_1", "", 255.0f, 130.0f, 110.0f, 55.0f},
        {"slot_2", "", 320.0f, 130.0f, 110.0f, 55.0f},
    };

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    auto out = skill.startSession(1000);
    out = skill.onCmdAck(makeCompletedAck(out, 1500));

    // Three desk objects at increasing distance from base origin:
    // - cup    at (u=0.60, v=0.35) -> X=220, Y=0   (closest -> picked 1st -> slot_1 wildcard)
    // - bottle at (u=0.60, v=0.55) -> X=260, Y=0   (picked 2nd -> slot_0 preferred_label="bottle")
    // - mouse  at (u=0.60, v=0.75) -> X=300, Y=0   (picked 3rd -> slot_2 wildcard)
    std::vector<GlobalTargetDet> desk_objects = {
        {"cup", 0.60f, 0.35f, 0.88f},
        {"bottle", 0.60f, 0.55f, 0.91f},
        {"mouse", 0.60f, 0.75f, 0.84f},
    };
    // Placed objects remain visible inside their drop zones on subsequent overhead scans.
    std::vector<GlobalTargetDet> placed_in_slots;

    auto runOnePickAndPlace = [&](SteadyMs& t_ms, float& out_drop_x) {
        std::vector<GlobalTargetDet> visible = desk_objects;
        visible.insert(visible.end(), placed_in_slots.begin(), placed_in_slots.end());

        auto step = skill.onGlobalDetections(visible, t_ms);
        LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
        const float picked_x = step.cmds[0].target_pose.x_mm;

        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 400));  // -> Aligning
        BookOffsetMsg centered{};
        centered.timestamp_ms = (t_ms += 100);
        centered.valid = 1;
        centered.confidence = 0.92f;
        step = skill.onWristTargetOffset(centered);                  // -> PreGrasp
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> Descend
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> CloseClaw
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> Lift
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> MoveToDrop
        LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kMovingToDrop);
        out_drop_x = step.cmds[0].target_pose.x_mm;
        const float drop_y = step.cmds[0].target_pose.y_mm;

        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> Place
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> Release
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> Retract
        step = skill.onCmdAck(makeCompletedAck(step, t_ms += 300));  // -> Scan or ReturnHome

        // Move the picked object from desk_objects to placed_in_slots (using inverse linear map).
        for (auto it = desk_objects.begin(); it != desk_objects.end(); ++it) {
            const float expected_x = 150.0f + 200.0f * it->v_norm;
            if (std::fabs(expected_x - picked_x) < 2.0f) {
                const float slot_u = (150.0f - drop_y) / 250.0f;
                const float slot_v = (out_drop_x - 150.0f) / 200.0f;
                placed_in_slots.push_back(GlobalTargetDet{it->label, slot_u, slot_v, 0.95f});
                desk_objects.erase(it);
                break;
            }
        }
        return step;
    };

    SteadyMs t = 1600;
    float drop1_x = 0.0f;
    float drop2_x = 0.0f;
    float drop3_x = 0.0f;

    out = runOnePickAndPlace(t, drop1_x);
    LUMA_EXPECT_TRUE(std::fabs(drop1_x - 255.0f) < 0.5f);  // cup -> slot_1 (slot_0 reserved for bottle)
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    out = skill.onCmdAck(makeCompletedAck(out, t += 400));

    out = runOnePickAndPlace(t, drop2_x);
    LUMA_EXPECT_TRUE(std::fabs(drop2_x - 190.0f) < 0.5f);  // bottle -> slot_0 (preferred_label)
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    out = skill.onCmdAck(makeCompletedAck(out, t += 400));

    out = runOnePickAndPlace(t, drop3_x);
    LUMA_EXPECT_TRUE(std::fabs(drop3_x - 320.0f) < 0.5f);  // mouse -> slot_2
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{3});
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{3});

    out = skill.onCmdAck(makeCompletedAck(out, t += 500));
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kIdle);
    LUMA_EXPECT_EQ(out.domain_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(out.domain_events[0].detail, std::string("tidied=3"));
}

LUMA_TEST(PP08_PreoccupiedSlotDetectionAvoidsCollisionAndReturnsHomeWhenFull) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.align_stable_frames = 1;
    cfg.detect_preoccupied_drop_slots = true;
    cfg.drop_slots = {
        {"slot_0", "", 190.0f, 130.0f, 110.0f, 55.0f},
        {"slot_1", "", 260.0f, 130.0f, 110.0f, 55.0f},
    };

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    auto out = skill.startSession(1000);
    out = skill.onCmdAck(makeCompletedAck(out, 1500));

    // slot_0 (X=190, Y=130 -> u=0.08, v=0.20) already has a bottle sitting in it.
    // New cup on desk (X=250, Y=0 -> u=0.60, v=0.50) MUST be routed to slot_1 (X=260), NOT slot_0!
    out = skill.onGlobalDetections({
        {"bottle", 0.08f, 0.20f, 0.95f},
        {"cup", 0.60f, 0.50f, 0.85f},
    }, 1600);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(skill.stats().preoccupied_slots_detected, uint32_t{1});

    out = skill.onCmdAck(makeCompletedAck(out, 2000));
    BookOffsetMsg centered{};
    centered.timestamp_ms = 2100;
    centered.valid = 1;
    centered.confidence = 0.90f;
    out = skill.onWristTargetOffset(centered);
    out = skill.onCmdAck(makeCompletedAck(out, 2400));  // Descend
    out = skill.onCmdAck(makeCompletedAck(out, 2700));  // CloseClaw
    out = skill.onCmdAck(makeCompletedAck(out, 3000));  // Lift
    out = skill.onCmdAck(makeCompletedAck(out, 3300));  // MoveToDrop -> MUST target slot_1 (X=260)!
    LUMA_EXPECT_TRUE(std::fabs(out.cmds[0].target_pose.x_mm - 260.0f) < 0.5f);

    out = skill.onCmdAck(makeCompletedAck(out, 3600));  // Place
    out = skill.onCmdAck(makeCompletedAck(out, 3900));  // Release
    out = skill.onCmdAck(makeCompletedAck(out, 4200));  // Retract
    out = skill.onCmdAck(makeCompletedAck(out, 4500));  // Both slots full -> immediate kReturningHome!
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{2});
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
}

LUMA_TEST(PP09_CliConfigParsersAndPodDeskObjectsEntry) {
    const auto labels = luma::skills::parseTargetLabelsCsv(" bottle , cup,, mouse ");
    LUMA_EXPECT_EQ(labels.size(), std::size_t{3});
    LUMA_EXPECT_EQ(labels[0], std::string("bottle"));
    LUMA_EXPECT_EQ(labels[1], std::string("cup"));
    LUMA_EXPECT_EQ(labels[2], std::string("mouse"));

    std::vector<luma::skills::DropZoneSlot> slots;
    LUMA_EXPECT_TRUE(
        luma::skills::parseDropSlotsSpec("190,130,110; 260,130,115,cup", slots).ok());
    LUMA_EXPECT_EQ(slots.size(), std::size_t{2});
    LUMA_EXPECT_TRUE(std::fabs(slots[0].x_mm - 190.0f) < 1e-4f);
    LUMA_EXPECT_EQ(slots[0].preferred_label, std::string(""));
    LUMA_EXPECT_TRUE(std::fabs(slots[1].place_z_mm - 115.0f) < 1e-4f);
    LUMA_EXPECT_EQ(slots[1].preferred_label, std::string("cup"));

    std::vector<luma::skills::DropZoneSlot> bad_slots;
    LUMA_EXPECT_FALSE(luma::skills::parseDropSlotsSpec("190,bad,110", bad_slots).ok());
    LUMA_EXPECT_FALSE(luma::skills::parseDropSlotsSpec("   ", bad_slots).ok());
}

LUMA_TEST_MAIN()
