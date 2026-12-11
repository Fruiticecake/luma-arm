#include "luma/safety/safety_guard.hpp"
#include "test_framework.hpp"

#include <limits>

using namespace luma::core;
using namespace luma::safety;

LUMA_TEST(S01_ValidCenterAndNegativeYawPass) {
    SafetyGuard guard;

    ArmPose center{};
    center.x_mm = 200.0f;
    center.y_mm = 0.0f;
    center.z_mm = 180.0f;
    center.pitch_deg = -45.0f;
    center.roll_deg = 0.0f;
    center.claw_deg = -20.0f;
    LUMA_EXPECT_TRUE(guard.validatePose(center, 1000).ok());

    // Y > 0 侧对应 ID1 负角度（安全空旷侧），例如 (200, +200) -> -45° 必须放行
    ArmPose open_side = center;
    open_side.y_mm = 200.0f;
    LUMA_EXPECT_TRUE(guard.validatePose(open_side, 800).ok());

    // Y < 0 侧在 +25° 以内（未触碰 +28° 缓冲红线）：tan(25°) * 200 ≈ 93.2mm -> y = -90mm 安全
    ArmPose safe_neg_y = center;
    safe_neg_y.y_mm = -90.0f;
    LUMA_EXPECT_TRUE(guard.validatePose(safe_neg_y, 800).ok());
}

LUMA_TEST(S02_RejectBaseYawOver28DegWallRedline) {
    SafetyGuard guard;

    // (X=200, Y=-120) -> atan2(+120, 200) ≈ +30.96° > +28° 红线，必须强制拦截！
    ArmPose hit_wall{};
    hit_wall.x_mm = 200.0f;
    hit_wall.y_mm = -120.0f;
    hit_wall.z_mm = 180.0f;
    hit_wall.pitch_deg = -30.0f;

    const auto st = guard.validatePose(hit_wall, 1000);
    LUMA_EXPECT_FALSE(st.ok());
    LUMA_EXPECT_EQ(st.code, ErrorCode::kSafetyViolation);
}

LUMA_TEST(S03_RejectTableFloorAndNanAndFastSpeed) {
    SafetyGuard guard;

    ArmPose base{};
    base.x_mm = 200.0f;
    base.y_mm = 0.0f;
    base.z_mm = 180.0f;

    // 1. 砸桌红线：Z < 60mm 拦截
    ArmPose hit_table = base;
    hit_table.z_mm = 55.0f;
    LUMA_EXPECT_EQ(guard.validatePose(hit_table, 1000).code, ErrorCode::kSafetyViolation);

    // 2. NaN / Inf 污染拦截
    ArmPose nan_pose = base;
    nan_pose.x_mm = std::numeric_limits<float>::quiet_NaN();
    LUMA_EXPECT_EQ(guard.validatePose(nan_pose, 1000).code, ErrorCode::kSafetyViolation);

    ArmPose inf_pose = base;
    inf_pose.z_mm = std::numeric_limits<float>::infinity();
    LUMA_EXPECT_EQ(guard.validatePose(inf_pose, 1000).code, ErrorCode::kSafetyViolation);

    // 3. 限速防猛甩：duration_ms < 200ms 拦截
    LUMA_EXPECT_EQ(guard.validatePose(base, 50).code, ErrorCode::kSafetyViolation);
}

LUMA_TEST(S04_SingleServoId1PulseRedlineAndBounds) {
    SafetyGuard guard;

    // ID 1 脉冲 <= 2366 放行；> 2366（如 2389 = +30°）强制拦截！
    LUMA_EXPECT_TRUE(guard.validateSingleServo(1, 2048, 500).ok());
    LUMA_EXPECT_TRUE(guard.validateSingleServo(1, 2366, 500).ok());
    LUMA_EXPECT_EQ(guard.validateSingleServo(1, 2367, 500).code, ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(guard.validateSingleServo(1, 2389, 500).code, ErrorCode::kSafetyViolation);

    // 其他舵机（如 ID 2）在 [0, 4095] 内允许超过 2366，但越界仍拦
    LUMA_EXPECT_TRUE(guard.validateSingleServo(2, 3000, 500).ok());
    LUMA_EXPECT_EQ(guard.validateSingleServo(2, 4096, 500).code, ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(guard.validateSingleServo(2, -1, 500).code, ErrorCode::kSafetyViolation);

    // 非法舵机编号 [0, 7] 返回 kInvalidArg
    LUMA_EXPECT_EQ(guard.validateSingleServo(0, 2048, 500).code, ErrorCode::kInvalidArg);
    LUMA_EXPECT_EQ(guard.validateSingleServo(7, 2048, 500).code, ErrorCode::kInvalidArg);

    // 单舵机同样受限速保护
    LUMA_EXPECT_EQ(guard.validateSingleServo(1, 2048, 100).code, ErrorCode::kSafetyViolation);
}

LUMA_TEST(S05_RadialReachEnvelopeAndCustomTorqueCap) {
    SafetyGuard default_guard;

    // 默认最大悬臂半径 420mm：正前 (400, 0) -> R=400mm 合法，
    // 但斜角大悬臂 (350, 350) -> R≈495mm 虽然在矩形盒内，必须拦截防 ID2 过热！
    ArmPose front{};
    front.x_mm = 400.0f;
    front.y_mm = 0.0f;
    front.z_mm = 200.0f;
    LUMA_EXPECT_TRUE(default_guard.validatePose(front, 1000).ok());

    ArmPose diagonal = front;
    diagonal.x_mm = 350.0f;
    diagonal.y_mm = 350.0f;
    LUMA_EXPECT_EQ(default_guard.validatePose(diagonal, 1000).code, ErrorCode::kSafetyViolation);

    // 伴读低力矩模式（ISS-015）：收紧至 R <= 250mm
    SafetyLimits low_torque{};
    low_torque.max_reach_radius_mm = 250.0f;
    SafetyGuard reading_guard(low_torque);

    ArmPose within_250{};
    within_250.x_mm = 200.0f;
    within_250.y_mm = 150.0f;  // R = 250.0mm
    within_250.z_mm = 220.0f;
    LUMA_EXPECT_TRUE(reading_guard.validatePose(within_250, 800).ok());

    ArmPose over_250 = within_250;
    over_250.x_mm = 240.0f;
    over_250.y_mm = 100.0f;    // R = 260.0mm > 250mm
    LUMA_EXPECT_EQ(reading_guard.validatePose(over_250, 800).code, ErrorCode::kSafetyViolation);
}

LUMA_TEST(S06_PoseReadbackDroopProtection) {
    SafetyGuard guard;

    ArmPose cmd{};
    cmd.x_mm = 220.0f;
    cmd.y_mm = 0.0f;
    cmd.z_mm = 215.0f;

    // 正常小幅偏差（30mm <= 35mm）与轻微上冲（actual > cmd）均放行
    ArmPose ok_actual = cmd;
    ok_actual.z_mm = 185.0f;
    LUMA_EXPECT_TRUE(guard.validatePoseReadback(cmd, ok_actual).ok());

    ArmPose overshoot = cmd;
    overshoot.z_mm = 230.0f;
    LUMA_EXPECT_TRUE(guard.validatePoseReadback(cmd, overshoot).ok());

    // ISS-014 典型肩部舵机欠抬（ΔZ = -84mm）必须触发安全熔断
    ArmPose drooped = cmd;
    drooped.z_mm = 131.0f;
    LUMA_EXPECT_EQ(guard.validatePoseReadback(cmd, drooped).code, ErrorCode::kSafetyViolation);

    // 非有限读回拦截
    ArmPose nan_actual = cmd;
    nan_actual.z_mm = std::numeric_limits<float>::quiet_NaN();
    LUMA_EXPECT_EQ(guard.validatePoseReadback(cmd, nan_actual).code, ErrorCode::kSafetyViolation);
}

LUMA_TEST(S07_DisableOptionalRadialAndDroopLimits) {
    SafetyLimits relaxed{};
    relaxed.max_reach_radius_mm = 0.0f;
    relaxed.max_z_droop_mm = 0.0f;
    SafetyGuard guard(relaxed);

    ArmPose diagonal{};
    diagonal.x_mm = 350.0f;
    diagonal.y_mm = 350.0f;
    diagonal.z_mm = 200.0f;
    LUMA_EXPECT_TRUE(guard.validatePose(diagonal, 1000).ok());

    ArmPose drooped = diagonal;
    drooped.z_mm = 80.0f;
    LUMA_EXPECT_TRUE(guard.validatePoseReadback(diagonal, drooped).ok());
}

LUMA_TEST_MAIN()
