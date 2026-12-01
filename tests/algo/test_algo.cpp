#include "luma/algo/debouncer.hpp"
#include "luma/algo/global_hand_eye.hpp"
#include "luma/algo/visual_servo.hpp"
#include "test_framework.hpp"

#include <cmath>
#include <limits>

namespace {

constexpr float kEps = 1e-4f;

bool nearEq(float a, float b) {
    return std::fabs(a - b) <= kEps;
}

}  // namespace

LUMA_TEST(DebouncerRisingHoldAndGlitchRejection) {
    luma::algo::TimeDebouncer db({3000, 1500});
    LUMA_EXPECT_FALSE(db.state());

    // t=1000 开始出现 raw=true，到 t=3999 经过 2999ms，尚未满足 3000ms
    LUMA_EXPECT_FALSE(db.update(true, 1000));
    LUMA_EXPECT_FALSE(db.update(true, 3999));

    // t=3500? 改为单调向前测试：t=3999 后，在 t=4000 之前若先插入一帧抖动 raw=false，
    // 实际上先测试 t=4000 刚好到达前在另一段测试毛刺重置：
    // 在 t=4050 发生 1 帧 false 毛刺 -> 候选计时应被清零
    luma::algo::TimeDebouncer db_glitch({3000, 1500});
    LUMA_EXPECT_FALSE(db_glitch.update(true, 1000));
    LUMA_EXPECT_FALSE(db_glitch.update(true, 3500));
    LUMA_EXPECT_FALSE(db_glitch.update(false, 3600));  // 毛刺清零计时
    LUMA_EXPECT_FALSE(db_glitch.update(true, 4000));   // 重新开始从 4000 计时
    LUMA_EXPECT_FALSE(db_glitch.update(true, 6999));   // 仅 2999ms，仍为 false
    LUMA_EXPECT_TRUE(db_glitch.update(true, 7000));    // 满 3000ms，正式翻转 true
    LUMA_EXPECT_TRUE(db_glitch.state());
}

LUMA_TEST(DebouncerFallingHysteresis) {
    luma::algo::TimeDebouncer db({3000, 1500});
    db.reset(true);
    LUMA_EXPECT_TRUE(db.state());

    // t=10000 开始离开，1499ms 时仍保持 true
    LUMA_EXPECT_TRUE(db.update(false, 10000));
    LUMA_EXPECT_TRUE(db.update(false, 11499));

    // t=11500 闪回一帧 true -> 离开计时清零，保持 true
    LUMA_EXPECT_TRUE(db.update(true, 11500));
    LUMA_EXPECT_TRUE(db.update(false, 12000));
    LUMA_EXPECT_TRUE(db.update(false, 13499));

    // 连续 false 满 1500ms (12000 -> 13500) -> 翻转 false
    LUMA_EXPECT_FALSE(db.update(false, 13500));
    LUMA_EXPECT_FALSE(db.state());
}

LUMA_TEST(DebouncerZeroHoldAndReset) {
    luma::algo::TimeDebouncer db({0, 0});
    LUMA_EXPECT_TRUE(db.update(true, 100));
    LUMA_EXPECT_FALSE(db.update(false, 101));

    luma::algo::TimeDebouncer db2({3000, 1500});
    LUMA_EXPECT_FALSE(db2.update(true, 1000));
    db2.reset(true);
    LUMA_EXPECT_TRUE(db2.state());
    db2.reset(false);
    LUMA_EXPECT_FALSE(db2.state());
}

LUMA_TEST(VisualServoRejectsInvalidLowConfOrNaN) {
    luma::algo::VisualServoController ctrl;
    luma::core::ArmPose cur{180.0f, 10.0f, 220.0f, -35.0f, 0.0f, -30.0f};

    luma::core::BookOffsetMsg invalid_msg{};
    invalid_msg.valid = 0;
    invalid_msg.confidence = 0.90f;
    invalid_msg.dx_norm = 0.5f;
    invalid_msg.dy_norm = 0.5f;
    LUMA_EXPECT_FALSE(ctrl.computeStep(cur, invalid_msg).should_move);

    luma::core::BookOffsetMsg low_conf{};
    low_conf.valid = 1;
    low_conf.confidence = 0.20f;
    low_conf.dx_norm = 0.5f;
    low_conf.dy_norm = 0.5f;
    LUMA_EXPECT_FALSE(ctrl.computeStep(cur, low_conf).should_move);

    luma::core::BookOffsetMsg nan_msg{};
    nan_msg.valid = 1;
    nan_msg.confidence = 0.90f;
    nan_msg.dx_norm = std::numeric_limits<float>::quiet_NaN();
    nan_msg.dy_norm = 0.2f;
    LUMA_EXPECT_FALSE(ctrl.computeStep(cur, nan_msg).should_move);

    luma::core::BookOffsetMsg inf_msg{};
    inf_msg.valid = 1;
    inf_msg.confidence = 0.90f;
    inf_msg.dx_norm = 0.2f;
    inf_msg.dy_norm = std::numeric_limits<float>::infinity();
    LUMA_EXPECT_FALSE(ctrl.computeStep(cur, inf_msg).should_move);
}

LUMA_TEST(VisualServoDeadbandSilence) {
    luma::algo::VisualServoController ctrl;
    luma::core::ArmPose cur{180.0f, 10.0f, 220.0f, -35.0f, 0.0f, -30.0f};

    luma::core::BookOffsetMsg inside{};
    inside.valid = 1;
    inside.confidence = 0.80f;
    inside.dx_norm = 0.05f;
    inside.dy_norm = -0.08f;

    const auto res = ctrl.computeStep(cur, inside);
    LUMA_EXPECT_FALSE(res.should_move);
    LUMA_EXPECT_TRUE(nearEq(res.next_pose.x_mm, cur.x_mm));
    LUMA_EXPECT_TRUE(nearEq(res.next_pose.y_mm, cur.y_mm));
}

LUMA_TEST(VisualServoProportionalStepAndClamp) {
    luma::algo::VisualServoController ctrl;
    const luma::core::ArmPose cur{180.0f, 10.0f, 220.0f, -35.0f, 0.0f, -30.0f};

    // 1. 中等偏差：dx_norm=0.25 -> delta_y = -1.0 * 40.0 * 0.25 = -10.0
    //              dy_norm=-0.20 -> delta_x = -1.0 * 30.0 * (-0.20) = +6.0
    luma::core::BookOffsetMsg moderate{};
    moderate.valid = 1;
    moderate.confidence = 0.85f;
    moderate.dx_norm = 0.25f;
    moderate.dy_norm = -0.20f;

    const auto res_mod = ctrl.computeStep(cur, moderate);
    LUMA_EXPECT_TRUE(res_mod.should_move);
    LUMA_EXPECT_EQ(res_mod.duration_ms, static_cast<uint16_t>(300));
    LUMA_EXPECT_TRUE(nearEq(res_mod.next_pose.y_mm, 0.0f));
    LUMA_EXPECT_TRUE(nearEq(res_mod.next_pose.x_mm, 186.0f));
    LUMA_EXPECT_TRUE(nearEq(res_mod.next_pose.z_mm, cur.z_mm));
    LUMA_EXPECT_TRUE(nearEq(res_mod.next_pose.pitch_deg, cur.pitch_deg));
    LUMA_EXPECT_TRUE(nearEq(res_mod.next_pose.roll_deg, cur.roll_deg));
    LUMA_EXPECT_TRUE(nearEq(res_mod.next_pose.claw_deg, cur.claw_deg));

    // 2. 单轴在死区内：dx_norm=0.05 (静默), dy_norm=0.30 (delta_x = -9.0)
    luma::core::BookOffsetMsg single_axis{};
    single_axis.valid = 1;
    single_axis.confidence = 0.85f;
    single_axis.dx_norm = 0.05f;
    single_axis.dy_norm = 0.30f;

    const auto res_single = ctrl.computeStep(cur, single_axis);
    LUMA_EXPECT_TRUE(res_single.should_move);
    LUMA_EXPECT_TRUE(nearEq(res_single.next_pose.y_mm, 10.0f));
    LUMA_EXPECT_TRUE(nearEq(res_single.next_pose.x_mm, 171.0f));

    // 3. 极端偏差：dx_norm=1.0 -> 限幅 -15.0; dy_norm=-1.0 -> 限幅 +15.0
    luma::core::BookOffsetMsg extreme{};
    extreme.valid = 1;
    extreme.confidence = 0.95f;
    extreme.dx_norm = 1.0f;
    extreme.dy_norm = -1.0f;

    const auto res_ext = ctrl.computeStep(cur, extreme);
    LUMA_EXPECT_TRUE(res_ext.should_move);
    LUMA_EXPECT_TRUE(nearEq(res_ext.next_pose.y_mm, -5.0f));
    LUMA_EXPECT_TRUE(nearEq(res_ext.next_pose.x_mm, 195.0f));
}

LUMA_TEST(GlobalHandEyeMapperLinearBoundsAndSweep) {
    luma::algo::GlobalHandEyeConfig cfg{};
    cfg.x_at_u0_mm = 180.0f;
    cfg.x_at_u1_mm = 260.0f;
    cfg.y_at_v0_mm = 40.0f;
    cfg.y_at_v1_mm = -100.0f;
    cfg.swap_xy = false;
    cfg.min_confidence = 0.25f;

    luma::algo::GlobalHandEyeMapper mapper(cfg);

    // Reject low confidence or NaN
    LUMA_EXPECT_FALSE(mapper.mapNormalizedPoint(0.5f, 0.5f, 0.10f).has_value());
    LUMA_EXPECT_FALSE(
        mapper.mapNormalizedPoint(std::numeric_limits<float>::quiet_NaN(), 0.5f, 0.90f).has_value());

    // Center (0.5, 0.5) -> X=220, Y=-30
    const auto center = mapper.mapNormalizedPoint(0.5f, 0.5f, 0.80f);
    LUMA_EXPECT_TRUE(center.has_value());
    LUMA_EXPECT_TRUE(nearEq(center->x_mm, 220.0f));
    LUMA_EXPECT_TRUE(nearEq(center->y_mm, -30.0f));

    // Out-of-range coordinates clamp to [0, 1]
    const auto clamped = mapper.mapNormalizedPoint(1.8f, -0.4f, 0.90f);
    LUMA_EXPECT_TRUE(clamped.has_value());
    LUMA_EXPECT_TRUE(nearEq(clamped->x_mm, 180.0f));
    LUMA_EXPECT_TRUE(nearEq(clamped->y_mm, -100.0f));

    // Local sweep builds 5 bounded waypoints starting at center
    const auto sweep = mapper.buildLocalSweep(*center);
    LUMA_EXPECT_EQ(sweep.size(), std::size_t{5});
    LUMA_EXPECT_TRUE(nearEq(sweep[0].x_mm, 220.0f));
    LUMA_EXPECT_TRUE(nearEq(sweep[0].y_mm, -30.0f));
}

LUMA_TEST_MAIN()
