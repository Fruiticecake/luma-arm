#include "luma/algo/homography_mapper.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/sim/sim_desk_world.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace {

using namespace luma::algo;
using namespace luma::core;
using namespace luma::safety;
using namespace luma::skills;

HomographyMapper makeTestHomography() {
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

std::pair<float, float> deskXyToUv(float x_mm, float y_mm) {
    return {(150.0f - y_mm) / 250.0f, (x_mm - 150.0f) / 200.0f};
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

SkillStepOutput runPickThroughRetract(PickPlaceSkill& skill,
                                      const std::vector<GlobalTargetDet>& scan_dets,
                                      SteadyMs& t_ms,
                                      int& luma_failures) {
    auto out = skill.onGlobalDetections(scan_dets, t_ms += 100);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 300));  // -> kAligningWrist

    BookOffsetMsg centered{};
    centered.timestamp_ms = (t_ms += 100);
    centered.valid = 1;
    centered.confidence = 0.92f;
    out = skill.onWristTargetOffset(centered);          // -> kPreGraspOffset
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kDescending
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kClosingClaw

    ArmPose solid_grip = skill.currentPose();
    solid_grip.claw_deg = -10.0f;
    skill.syncArmPose(solid_grip);
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kLifting
    skill.syncArmPose(solid_grip);
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kMovingToDrop
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kPlacing
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kReleasingClaw
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kRetracting
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kRetracting);
    out = skill.onCmdAck(makeMoveAck(out, t_ms += 250));  // -> kVerifyingPlace
    return out;
}

}  // namespace

// 1. kVerifyingPlace PASS: bottle lands within verify_tol_mm -> marks slot occupied & increments objects_tidied
LUMA_TEST(VT01_PostPlaceVisualVerificationPassWithinToleranceCommitsSlot) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange"};
    cfg.align_stable_frames = 1;
    cfg.enable_place_verification = true;
    cfg.verify_tol_mm = 30.0f;
    cfg.drop_slots = {{"orange_home", "bottle_orange", 200.0f, 120.0f, 110.0f, 45.0f}};

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    const auto [src_u, src_v] = deskXyToUv(260.0f, 10.0f);
    out = runPickThroughRetract(skill, {{"bottle_orange", src_u, src_v, 0.92f, 0.72f}}, t,
                                luma_failures);

    // Must sit in kVerifyingPlace BEFORE committing slot_occupied or objects_tidied!
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kVerifyingPlace);
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{0});
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{0});

    // Global eye re-observes bottle at (212, 112) -> err = hypot(12, -8) = 14.4mm <= 30mm!
    const auto [placed_u, placed_v] = deskXyToUv(212.0f, 112.0f);
    out = skill.onGlobalDetections({{"bottle_orange", placed_u, placed_v, 0.94f, 0.74f}},
                                   t += 120);

    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{1});
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_EQ(skill.stats().place_verifications_passed, uint32_t{1});
    LUMA_EXPECT_EQ(skill.stats().place_verifications_failed, uint32_t{0});
    LUMA_EXPECT_TRUE(skill.lastVerifiedPlaceErrorMm().has_value());
    LUMA_EXPECT_TRUE(*skill.lastVerifiedPlaceErrorMm() <= 15.5f);
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlacePlaceVerified, "status=ok"));
}

// 2. kVerifyingPlace FAIL: placement error > verify_tol_mm OR missing target -> refuses false success
LUMA_TEST(VT02_PostPlaceVerificationRejectsPositionExceedingToleranceAndMissingTarget) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.enable_place_verification = true;
    cfg.verify_tol_mm = 25.0f;
    cfg.drop_slots = {
        {"orange_home", "bottle_orange", 200.0f, 120.0f, 110.0f, 40.0f},
        {"blue_home", "bottle_blue", 270.0f, 120.0f, 110.0f, 40.0f},
    };

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    // Part A: bottle_orange lands way off slot center at (255, 120) -> err = 55mm > 25mm!
    const auto [o_u, o_v] = deskXyToUv(240.0f, 0.0f);
    out = runPickThroughRetract(skill, {{"bottle_orange", o_u, o_v, 0.90f, 0.72f}}, t,
                                luma_failures);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kVerifyingPlace);

    const auto [bad_u, bad_v] = deskXyToUv(255.0f, 120.0f);
    out = skill.onGlobalDetections({{"bottle_orange", bad_u, bad_v, 0.90f, 0.72f}}, t += 120);

    // Must NOT mark slot occupied or increment objects_tidied; emits kPickPlacePlaceVerifyFailed
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{0});
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{0});
    LUMA_EXPECT_EQ(skill.stats().place_verifications_failed, uint32_t{1});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlacePlaceVerifyFailed,
                                    "position_error_exceeded"));

    // Part B: bottle_blue placed, but disappears from camera view during verification -> target_not_detected!
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // finish scan park
    const auto [b_u, b_v] = deskXyToUv(280.0f, 10.0f);
    out = runPickThroughRetract(skill, {{"bottle_blue", b_u, b_v, 0.91f, 0.75f}}, t,
                                luma_failures);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kVerifyingPlace);

    out = skill.onGlobalDetections({}, t += 120);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{0});
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{0});
    LUMA_EXPECT_EQ(skill.stats().place_verifications_failed, uint32_t{2});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlacePlaceVerifyFailed,
                                    "target_not_detected"));
}

// 3. Toppled bottle safe skip + remaining upright bottle tidied & verified end-to-end
LUMA_TEST(VT03_ToppledBottleSafelySkippedWithEventWhileUprightBottleCompletesCycle) {
    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.align_stable_frames = 1;
    cfg.enable_place_verification = true;
    cfg.verify_tol_mm = 30.0f;
    cfg.toppled_min_aspect_ratio = 1.85f;
    cfg.drop_slots = {
        {"orange_home", "bottle_orange", 200.0f, 120.0f, 110.0f, 40.0f},
        {"blue_home", "bottle_blue", 270.0f, 120.0f, 110.0f, 40.0f},
    };

    PickPlaceSkill skill(guard, makeTestHomography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    // Closer bottle_orange at (210, 0) is TOPPLED (aspect_ratio = 2.85 >= 1.85);
    // farther bottle_blue at (290, 20) is UPRIGHT (aspect_ratio = 0.72 < 1.85).
    const auto [toppled_u, toppled_v] = deskXyToUv(210.0f, 0.0f);
    const auto [upright_u, upright_v] = deskXyToUv(290.0f, 20.0f);

    out = skill.onGlobalDetections(
        {
            {"bottle_orange", toppled_u, toppled_v, 0.93f, 2.85f},
            {"bottle_blue", upright_u, upright_v, 0.91f, 0.72f},
        },
        t += 100);

    // Must emit toppled alert event for bottle_orange AND immediately target upright bottle_blue!
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(skill.activeTargetLabel(), std::string("bottle_blue"));
    LUMA_EXPECT_EQ(skill.stats().toppled_bottles_skipped, uint32_t{1});
    LUMA_EXPECT_EQ(skill.stats().targets_skipped, uint32_t{1});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlaceToppledBottleSkipped,
                                    "label=bottle_orange"));

    // Drive upright bottle_blue through placement & verification at blue_home (270, 120)
    out = skill.onCmdAck(makeMoveAck(out, t += 300));  // -> kAligningWrist
    BookOffsetMsg centered{};
    centered.timestamp_ms = (t += 100);
    centered.valid = 1;
    centered.confidence = 0.92f;
    out = skill.onWristTargetOffset(centered);          // -> kPreGraspOffset
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kDescending
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kClosingClaw
    ArmPose grip = skill.currentPose();
    grip.claw_deg = -10.0f;
    skill.syncArmPose(grip);
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kLifting
    skill.syncArmPose(grip);
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kMovingToDrop
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kPlacing
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kReleasingClaw
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kRetracting
    out = skill.onCmdAck(makeMoveAck(out, t += 250));  // -> kVerifyingPlace
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kVerifyingPlace);

    const auto [blue_home_u, blue_home_v] = deskXyToUv(272.0f, 118.0f);
    out = skill.onGlobalDetections(
        {
            {"bottle_orange", toppled_u, toppled_v, 0.93f, 2.85f},
            {"bottle_blue", blue_home_u, blue_home_v, 0.94f, 0.72f},
        },
        t += 120);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_EQ(skill.stats().objects_tidied, uint32_t{1});
    LUMA_EXPECT_EQ(skill.stats().place_verifications_passed, uint32_t{1});
    LUMA_EXPECT_EQ(skill.occupiedSlotCount(), std::size_t{1});

    // Subsequent scan sees only the already-skipped toppled orange bottle and home blue bottle:
    // zero duplicate toppled event spam and clean scan-timeout exit to kReturningHome!
    out = skill.onCmdAck(makeMoveAck(out, t += 300));
    out = skill.onGlobalDetections(
        {
            {"bottle_orange", toppled_u, toppled_v, 0.93f, 2.85f},
            {"bottle_blue", blue_home_u, blue_home_v, 0.94f, 0.72f},
        },
        t += 100);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kScanningGlobal);
    LUMA_EXPECT_TRUE(out.cmds.empty());
    LUMA_EXPECT_EQ(skill.stats().toppled_bottles_skipped, uint32_t{1});

    out = skill.onTick(t + cfg.scan_timeout_ms + 50);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kReturningHome);
}

// 4. End-to-end SimDeskWorld synthetic pixel HSV -> SceneBuilder::buildDeskObjects -> PickPlaceSkill
LUMA_TEST(VT04_SimDeskWorldPixelHsvToppledAspectRatioIntegration) {
    luma::sim::SimDeskWorld world;
    luma::sim::SimDeskObject toppled_orange{};
    toppled_orange.id = "orange_1";
    toppled_orange.label = "bottle_orange";
    toppled_orange.color = luma::sim::SimBottleColor::kOrange;
    toppled_orange.x_mm = 235.0f;
    toppled_orange.y_mm = -25.0f;
    toppled_orange.toppled = true;

    luma::sim::SimDeskObject upright_blue{};
    upright_blue.id = "blue_1";
    upright_blue.label = "bottle_blue";
    upright_blue.color = luma::sim::SimBottleColor::kBlue;
    upright_blue.x_mm = 275.0f;
    upright_blue.y_mm = -55.0f;
    upright_blue.toppled = false;

    world.setObjects({toppled_orange, upright_blue});

    SafetyGuard guard;
    PickPlaceConfig cfg;
    cfg.target_labels = {"bottle_orange", "bottle_blue"};
    cfg.enable_place_verification = true;
    cfg.drop_slots = {
        {"orange_home", "bottle_orange", 315.0f, -20.0f, 115.0f, 35.0f},
        {"blue_home", "bottle_blue", 315.0f, -90.0f, 115.0f, 35.0f},
    };

    PickPlaceSkill skill(guard, world.homography(), cfg);
    SteadyMs t = 1000;
    auto out = skill.startSession(t);
    (void)world.stepSkillCommand(out.cmds[0], t);
    out = skill.onCmdAck(makeMoveAck(out, t += 300));

    // Render 1280x720 synthetic global frame -> HSV segmentation -> DeskObjectsMsg
    const DeskObjectsMsg desk_msg = world.buildGlobalDeskObjectsMsg(t += 100, 1U);
    LUMA_EXPECT_EQ(desk_msg.count, uint8_t{2});

    out = skill.onDeskObjects(desk_msg);
    LUMA_EXPECT_EQ(skill.pickState(), PickPlaceState::kApproachingCoarse);
    LUMA_EXPECT_EQ(skill.activeTargetLabel(), std::string("bottle_blue"));
    LUMA_EXPECT_EQ(skill.stats().toppled_bottles_skipped, uint32_t{1});
    LUMA_EXPECT_TRUE(hasDomainEvent(out, SkillDomainEventType::kPickPlaceToppledBottleSkipped,
                                    "label=bottle_orange"));
}

LUMA_TEST_MAIN()
