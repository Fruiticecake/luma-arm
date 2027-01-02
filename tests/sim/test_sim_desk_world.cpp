#include "luma/sim/sim_desk_world.hpp"

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

#include "luma/algo/visual_servo.hpp"
#include "luma/perception/vision_types.hpp"
#include "test_framework.hpp"

#ifdef LUMA_ENABLE_RKNPU
#include "luma/perception/desk_bottle_detector.hpp"
#endif

namespace {

using luma::core::ArmPose;
using luma::sim::SimBottleColor;
using luma::sim::SimDeskObject;
using luma::sim::SimDeskWorld;
using luma::sim::SimDeskWorldConfig;
using luma::sim::SimDropSlot;
using luma::sim::SimHsvDetector;

}  // namespace

LUMA_TEST(S01_GlobalFrameDimensionsAndHsvHomographyAccuracyUnder5mm) {
    SimDeskWorld world;

    SimDeskObject orange{};
    orange.id = "orange_test";
    orange.label = "bottle_orange";
    orange.color = SimBottleColor::kOrange;
    orange.x_mm = 238.0f;
    orange.y_mm = 22.0f;

    SimDeskObject blue{};
    blue.id = "blue_test";
    blue.label = "bottle_blue";
    blue.color = SimBottleColor::kBlue;
    blue.x_mm = 324.0f;
    blue.y_mm = -76.0f;

    world.setObjects({orange, blue});

    // Park arm in global scan pose so arm link is clear of desk targets
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{140.0f, 0.0f, 290.0f, -30.0f, 0.0f, -50.0f}).ok());

    const auto global_frame = world.renderGlobalFrame(1000);
    LUMA_EXPECT_EQ(global_frame.width, 1280);
    LUMA_EXPECT_EQ(global_frame.height, 720);
    LUMA_EXPECT_EQ(global_frame.data.size(), std::size_t{1280U * 720U * 3U});

    const SimHsvDetector detector;
    const auto dets = detector.detectGlobal(global_frame, world.homography());
    LUMA_EXPECT_EQ(dets.size(), std::size_t{2});

    const auto h = world.homography();
    bool saw_orange = false;
    bool saw_blue = false;

    for (const auto& d : dets) {
        const float u = 0.5f * (d.x1 + d.x2) / static_cast<float>(global_frame.width);
        const float v = (d.y1 + 0.92f * (d.y2 - d.y1)) / static_cast<float>(global_frame.height);
        const auto xy = h.mapNormalizedToDesk(u, v);
        LUMA_EXPECT_TRUE(xy.has_value());

        if (d.label == "bottle_orange") {
            saw_orange = true;
            const float err_mm = std::hypot(xy->x - orange.x_mm, xy->y - orange.y_mm);
            LUMA_EXPECT_TRUE(err_mm <= 5.0f);
        } else if (d.label == "bottle_blue") {
            saw_blue = true;
            const float err_mm = std::hypot(xy->x - blue.x_mm, xy->y - blue.y_mm);
            LUMA_EXPECT_TRUE(err_mm <= 5.0f);
        }
    }
    LUMA_EXPECT_TRUE(saw_orange);
    LUMA_EXPECT_TRUE(saw_blue);

#ifdef LUMA_ENABLE_RKNPU
    // When built on RK3588 with OpenCV, verify direct cv::Mat compatibility with DeskBottleDetector.
    const cv::Mat global_mat = world.renderGlobalMat(1000);
    LUMA_EXPECT_EQ(global_mat.cols, 1280);
    LUMA_EXPECT_EQ(global_mat.rows, 720);
    luma::perception::DeskBottleDetector cv_detector;
    const std::vector<luma::perception::Detection> empty_yolo;
    const auto cv_dets = cv_detector.detectGlobal(global_mat, h, empty_yolo);
    LUMA_EXPECT_EQ(cv_dets.size(), std::size_t{2});
    for (const auto& d : cv_dets) {
        const float u = 0.5f * (d.x1 + d.x2) / static_cast<float>(global_mat.cols);
        const float v = (d.y1 + 0.92f * (d.y2 - d.y1)) / static_cast<float>(global_mat.rows);
        const auto xy = h.mapNormalizedToDesk(u, v);
        LUMA_EXPECT_TRUE(xy.has_value());
        if (d.label == "bottle_orange") {
            LUMA_EXPECT_TRUE(std::hypot(xy->x - orange.x_mm, xy->y - orange.y_mm) <= 5.0f);
        } else if (d.label == "bottle_blue") {
            LUMA_EXPECT_TRUE(std::hypot(xy->x - blue.x_mm, xy->y - blue.y_mm) <= 5.0f);
        }
    }
#endif
}

LUMA_TEST(S02_Wrist6DofIbvsClosedLoopConvergence) {
    SimDeskWorld world;

    SimDeskObject target{};
    target.id = "orange_ibvs";
    target.label = "bottle_orange";
    target.color = SimBottleColor::kOrange;
    target.x_mm = 250.0f;
    target.y_mm = -20.0f;
    world.setObjects({target});

    // Start coarse overhead hover offset by (+32mm, +28mm) from actual bottle position
    ArmPose pose{282.0f, 8.0f, 230.0f, -45.0f, 0.0f, -50.0f};
    LUMA_EXPECT_TRUE(world.commandPose(pose, 1000).ok());

    const auto wrist_initial = world.renderWristFrame(1000);
    LUMA_EXPECT_EQ(wrist_initial.width, 640);
    LUMA_EXPECT_EQ(wrist_initial.height, 480);

    luma::algo::VisualServoConfig servo_cfg{};
    servo_cfg.deadband_norm = 0.03f;
    servo_cfg.kp_y_mm = 35.0f;
    servo_cfg.kp_x_mm = 30.0f;
    servo_cfg.max_step_mm = 12.0f;
    luma::algo::VisualServoController servo(servo_cfg);

    bool converged = false;
    for (int step = 0; step < 18; ++step) {
        const auto offset = world.buildWristTargetOffsetMsg(
            1000 + step * 100, static_cast<uint32_t>(step + 1), "bottle_orange");
        LUMA_EXPECT_TRUE(offset.valid != 0U);
        const auto res = servo.computeStep(pose, offset);
        if (!res.should_move) {
            converged = true;
            break;
        }
        pose = res.next_pose;
        LUMA_EXPECT_TRUE(world.commandPose(pose, 1050 + step * 100).ok());
    }

    LUMA_EXPECT_TRUE(converged);
    const float residual_err_mm = std::hypot(pose.x_mm - target.x_mm, pose.y_mm - target.y_mm);
    LUMA_EXPECT_TRUE(residual_err_mm <= 4.0f);
}

LUMA_TEST(S03_GraspCarryReleaseAndClosedLoopClawProprioception) {
    SimDeskWorld world;

    SimDeskObject blue{};
    blue.id = "blue_pick";
    blue.label = "bottle_blue";
    blue.color = SimBottleColor::kBlue;
    blue.x_mm = 240.0f;
    blue.y_mm = -30.0f;
    world.setObjects({blue});

    // 1. Empty grasp far from bottle reports +12 deg closed-jaw feedback
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{180.0f, 90.0f, 105.0f, -45.0f, 0.0f, 5.0f}, 1000).ok());
    LUMA_EXPECT_FALSE(world.isHoldingObject());
    LUMA_EXPECT_TRUE(world.armState().gripper_pose.claw_deg >= 11.5f);

    // Re-open claw and descend onto actual blue bottle
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{240.0f, -30.0f, 105.0f, -45.0f, 0.0f, -50.0f}, 1200).ok());
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{240.0f, -30.0f, 105.0f, -45.0f, 0.0f, 5.0f}, 1500).ok());
    LUMA_EXPECT_TRUE(world.isHoldingObject());
    LUMA_EXPECT_EQ(world.heldObjectId(), std::string("blue_pick"));
    // Closed-loop physical bottle grasp settles around -10 deg
    LUMA_EXPECT_TRUE(std::fabs(world.armState().gripper_pose.claw_deg - (-10.0f)) < 0.5f);

    // 2. Lift and carry to drop slot (286, -78)
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{286.0f, -78.0f, 250.0f, -45.0f, 0.0f, 5.0f}, 2000).ok());
    const auto mid_objs = world.objects();
    LUMA_EXPECT_EQ(mid_objs.size(), std::size_t{1});
    LUMA_EXPECT_TRUE(mid_objs[0].held_by_gripper);
    LUMA_EXPECT_TRUE(std::fabs(mid_objs[0].x_mm - 286.0f) < 0.1f);
    LUMA_EXPECT_TRUE(std::fabs(mid_objs[0].y_mm - (-78.0f)) < 0.1f);
    LUMA_EXPECT_TRUE(mid_objs[0].z_mm > 100.0f);

    // 3. Place, release claw, and retract to scan pose
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{286.0f, -78.0f, 110.0f, -45.0f, 0.0f, -50.0f}, 2500).ok());
    LUMA_EXPECT_FALSE(world.isHoldingObject());
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{140.0f, 0.0f, 290.0f, -30.0f, 0.0f, -50.0f}, 3000).ok());

    // 4. Verify global HSV detector sees blue bottle at the new drop slot within <= 5mm
    const auto dets = world.detectGlobalBottles({"bottle_blue"});
    LUMA_EXPECT_EQ(dets.size(), std::size_t{1});
    const float u = 0.5f * (dets[0].x1 + dets[0].x2) / 1280.0f;
    const float v = (dets[0].y1 + 0.92f * (dets[0].y2 - dets[0].y1)) / 720.0f;
    const auto placed_xy = world.homography().mapNormalizedToDesk(u, v);
    LUMA_EXPECT_TRUE(placed_xy.has_value());
    LUMA_EXPECT_TRUE(std::hypot(placed_xy->x - 286.0f, placed_xy->y - (-78.0f)) <= 5.0f);
}

LUMA_TEST(S04_ToppledBottleAspectAndSlipInjection) {
    SimDeskWorld world;

    SimDeskObject toppled{};
    toppled.id = "orange_toppled";
    toppled.label = "bottle_orange";
    toppled.color = SimBottleColor::kOrange;
    toppled.x_mm = 260.0f;
    toppled.y_mm = -35.0f;
    toppled.toppled = true;
    world.setObjects({toppled});

    const auto dets = world.detectGlobalBottles({"bottle_orange"});
    LUMA_EXPECT_EQ(dets.size(), std::size_t{1});
    const float bw = dets[0].x2 - dets[0].x1;
    const float bh = dets[0].y2 - dets[0].y1;
    LUMA_EXPECT_TRUE(bh > 10.0f);
    // Toppled bottle exhibits unmistakably wide aspect ratio (> 2.2) and cannot be blindly grasped
    LUMA_EXPECT_TRUE((bw / bh) > 2.2f);
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{260.0f, -35.0f, 105.0f, -45.0f, 0.0f, 5.0f}).ok());
    LUMA_EXPECT_FALSE(world.isHoldingObject());

    // Upright bottle slip injection flips claw feedback from -10 deg to +12 deg
    toppled.toppled = false;
    world.setObjects({toppled});
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{260.0f, -35.0f, 105.0f, -45.0f, 0.0f, -50.0f}).ok());
    LUMA_EXPECT_TRUE(world.commandPose(ArmPose{260.0f, -35.0f, 105.0f, -45.0f, 0.0f, 5.0f}).ok());
    LUMA_EXPECT_TRUE(world.isHoldingObject());
    LUMA_EXPECT_TRUE(world.forceSlipHeldObject());
    LUMA_EXPECT_FALSE(world.isHoldingObject());
    LUMA_EXPECT_TRUE(world.armState().gripper_pose.claw_deg >= 11.5f);
}

LUMA_TEST(S05_VirtualSpotlightHudLuminanceAndJpegRecording) {
    const std::filesystem::path rec_dir =
        std::filesystem::temp_directory_path() / "luma_test_sim_desk_world_rec";
    std::error_code ec;
    std::filesystem::remove_all(rec_dir, ec);

    SimDeskWorldConfig cfg{};
    cfg.record_frames_dir = rec_dir.string();
    SimDeskWorld world(cfg);
    world.setDropSlots({SimDropSlot{"slot_a", "bottle_orange", 340.0f, -20.0f, 35.0f}});

    const auto dark_frame = world.renderGlobalFrame(1000);
    const auto luma_before = dark_frame.toGrayscaleLuma();

    world.setSpotlight(250.0f, -15.0f, 95U, 95.0f);
    LUMA_EXPECT_EQ(world.lightPercent(), uint8_t{95});
    const auto lit_frame = world.renderGlobalFrame(1200);
    const auto luma_after = lit_frame.toGrayscaleLuma();

    const auto metrics = luma::perception::evaluateLightChange(
        luma_before.data(), luma_after.data(), luma_before.size(), 0.8f, 8.0f);
    LUMA_EXPECT_TRUE(metrics.delta_mean > 0.5f);
    LUMA_EXPECT_TRUE(metrics.delta_p95 >= 8.0f);
    LUMA_EXPECT_TRUE(metrics.confirmed_on);

    // Pure C++17 baseline JFIF JPEG validity + --record-frames-dir disk persistence
    const auto pure_jpg = luma::sim::encodeBaselineJpeg(lit_frame, 82);
    LUMA_EXPECT_TRUE(pure_jpg.size() > 2048U);
    LUMA_EXPECT_EQ(pure_jpg[0], uint8_t{0xFF});
    LUMA_EXPECT_EQ(pure_jpg[1], uint8_t{0xD8});
    LUMA_EXPECT_EQ(pure_jpg[pure_jpg.size() - 2U], uint8_t{0xFF});
    LUMA_EXPECT_EQ(pure_jpg[pure_jpg.size() - 1U], uint8_t{0xD9});

    const auto g_jpg = world.renderGlobalJpeg(1300, true);
    const auto w_jpg = world.renderWristJpeg(1400, true);
    LUMA_EXPECT_TRUE(g_jpg.size() > 2048U);
    LUMA_EXPECT_TRUE(w_jpg.size() > 1024U);
    LUMA_EXPECT_EQ(world.recordedFrameCount(), uint64_t{2});
    LUMA_EXPECT_TRUE(std::filesystem::exists(rec_dir / "frame_000001.jpg"));
    LUMA_EXPECT_TRUE(std::filesystem::exists(rec_dir / "frame_000002.jpg"));

    std::filesystem::remove_all(rec_dir, ec);
}

LUMA_TEST_MAIN()
