#include "test_framework.hpp"

#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/safety/safety_guard.hpp"

#include <cmath>
#include <cstdio>
#include <limits>
#include <string>
#include <unistd.h>
#include <vector>

namespace {

using namespace luma::algo;
using namespace luma::safety;

}  // namespace

LUMA_TEST(M01_AngleWrapAndPulseConversionMatchesSafetyGuard) {
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle180(0.0f) - 0.0f) < 1e-4f);
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle180(350.0f) - (-10.0f)) < 1e-4f);
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle180(-190.0f) - 170.0f) < 1e-4f);
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle360(-30.0f) - 330.0f) < 1e-4f);

    // 关键核验：+28° 必须精确对应 SafetyLimits::id1_pulse_max (2366)，不越红线
    const SafetyGuard guard{};
    const int16_t p0 = DoaYawMapper::yawDegToPulse(0.0f);
    const int16_t p28 = DoaYawMapper::yawDegToPulse(28.0f);
    const int16_t p30 = DoaYawMapper::yawDegToPulse(30.0f);
    const int16_t pm115 = DoaYawMapper::yawDegToPulse(-115.0f);

    LUMA_EXPECT_EQ(p0, int16_t{2048});
    LUMA_EXPECT_EQ(p28, guard.limits().id1_pulse_max);
    LUMA_EXPECT_EQ(p30, int16_t{2389});
    LUMA_EXPECT_TRUE(guard.validateSingleServo(1, p28, 800).ok());
    LUMA_EXPECT_FALSE(guard.validateSingleServo(1, p30, 800).ok());
    LUMA_EXPECT_TRUE(guard.validateSingleServo(1, pm115, 800).ok());
}

LUMA_TEST(M02_FixedBaseSignZeroOffsetAndNearWallClamp) {
    DoaYawConfig cfg{};
    cfg.zero_offset_deg = 20.0f;
    cfg.angle_sign = -1.0f;  // R1 逆时针递增 -> NexArm 负向(Y>0开阔侧)
    cfg.min_yaw_deg = -115.0f;
    cfg.max_yaw_deg = 28.0f;
    cfg.reject_rear_margin_deg = 35.0f;
    cfg.deadband_deg = 5.0f;
    const DoaYawMapper mapper(cfg);
    const SafetyGuard guard{};

    // 1. 左侧开阔区：raw=60° -> rel = -1 * (60 - 20) = -40°（开阔侧，允许直转）
    const auto left = mapper.planTurn(60.0f, 0.0f);
    LUMA_EXPECT_TRUE(left.should_move);
    LUMA_EXPECT_EQ(static_cast<int>(left.status), static_cast<int>(DoaPlanStatus::kMove));
    LUMA_EXPECT_FALSE(left.clamped);
    LUMA_EXPECT_TRUE(std::fabs(left.target_yaw_deg - (-40.0f)) < 1e-3f);
    LUMA_EXPECT_TRUE(guard.validateSingleServo(1, left.target_id1_pulse, left.duration_ms).ok());

    // 2. 临近靠墙侧超限：raw=340° -> wrap180(-1 * (340 - 20)) = +40° > +28°，
    //    超限量 12° <= 35° 裕度 -> 安全钳位到 +28° (2366) 且通过 SafetyGuard
    const auto near_wall = mapper.planTurn(340.0f, 0.0f);
    LUMA_EXPECT_TRUE(near_wall.should_move);
    LUMA_EXPECT_TRUE(near_wall.clamped);
    LUMA_EXPECT_TRUE(std::fabs(near_wall.target_yaw_deg - 28.0f) < 1e-3f);
    LUMA_EXPECT_EQ(near_wall.target_id1_pulse, int16_t{2366});
    LUMA_EXPECT_TRUE(
        guard.validateSingleServo(1, near_wall.target_id1_pulse, near_wall.duration_ms).ok());

    // 3. 墙后/正后方盲区：raw=260° -> wrap180(-1 * (260 - 20)) = +120°，
    //    超限量 92° > 35° 裕度 -> 直接拒止，防止误向墙边猛转
    const auto rear_wall = mapper.planTurn(260.0f, 0.0f);
    LUMA_EXPECT_FALSE(rear_wall.should_move);
    LUMA_EXPECT_EQ(static_cast<int>(rear_wall.status),
                   static_cast<int>(DoaPlanStatus::kRejectedOutOfRange));
}

LUMA_TEST(M03_DeadbandStepLimitAndSmoothDuration) {
    DoaYawConfig cfg{};
    cfg.zero_offset_deg = 0.0f;
    cfg.angle_sign = -1.0f;
    cfg.deadband_deg = 5.0f;
    cfg.max_step_deg = 15.0f;
    cfg.max_yaw_speed_deg_per_sec = 30.0f;
    cfg.min_duration_ms = 600;
    cfg.max_duration_ms = 3000;
    const DoaYawMapper mapper(cfg);

    // 死区内不动
    const auto small = mapper.planTurn(3.0f, 0.0f);
    LUMA_EXPECT_FALSE(small.should_move);
    LUMA_EXPECT_EQ(static_cast<int>(small.status), static_cast<int>(DoaPlanStatus::kInDeadband));

    // 大角度受单步 15° 限幅保护（首次真机微动场景）
    const auto capped = mapper.planTurn(60.0f, 0.0f);
    LUMA_EXPECT_TRUE(capped.should_move);
    LUMA_EXPECT_TRUE(capped.step_limited);
    LUMA_EXPECT_TRUE(std::fabs(capped.target_yaw_deg - (-15.0f)) < 1e-3f);
    LUMA_EXPECT_TRUE(capped.duration_ms >= 600U);

    // NaN 输入拦截
    const auto bad = mapper.planTurn(std::numeric_limits<float>::quiet_NaN(), 0.0f);
    LUMA_EXPECT_FALSE(bad.should_move);
    LUMA_EXPECT_EQ(static_cast<int>(bad.status), static_cast<int>(DoaPlanStatus::kInvalidInput));
}

LUMA_TEST(M04_RotatingArmMountModeRelativeTurn) {
    DoaYawConfig cfg{};
    cfg.mount_mode = DoaMountMode::kRotatingArm;
    cfg.zero_offset_deg = 0.0f;
    cfg.angle_sign = -1.0f;
    cfg.min_yaw_deg = -115.0f;
    cfg.max_yaw_deg = 28.0f;
    const DoaYawMapper mapper(cfg);

    // 当前在 -20°，阵列报相对左侧 +30°（即 -30°）-> 目标 -50°
    const auto rel = mapper.planTurn(30.0f, -20.0f);
    LUMA_EXPECT_TRUE(rel.should_move);
    LUMA_EXPECT_TRUE(std::fabs(rel.target_yaw_deg - (-50.0f)) < 1e-3f);
}

LUMA_TEST(M05_MultiAngleCalibrationFitAndWrapAround) {
    // 1. 跨越 0°/360° 的多方位样本（真值 zero_offset=350°, sign=-1.0，叠加 ±1.5° 噪声）
    const std::vector<DoaCalibrationSample> samples_neg = {
        {351.0f, 0.0f},    // front 0°
        {19.5f, -30.0f},   // open left -30°
        {51.0f, -60.0f},   // open left -60°
        {79.0f, -90.0f},   // open left -90°
        {330.5f, 20.0f},   // near wall +20°
        {309.0f, 40.0f},   // near wall +40°
    };
    float zero_off = 0.0f;
    float sign = 0.0f;
    DoaCalibrationStats stats{};
    LUMA_EXPECT_TRUE(
        DoaYawMapper::calibrateFromSamples(samples_neg, zero_off, sign, &stats).ok());
    LUMA_EXPECT_EQ(stats.num_samples, std::size_t{6});
    LUMA_EXPECT_TRUE(std::fabs(sign - (-1.0f)) < 1e-4f);
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle180(zero_off - 350.0f)) < 1.5f);
    LUMA_EXPECT_TRUE(stats.rms_error_deg < 2.0f);
    LUMA_EXPECT_TRUE(stats.max_error_deg < 2.5f);

    // 2. 自动识别正极性（sign=+1.0, zero_offset=15°）
    const std::vector<DoaCalibrationSample> samples_pos = {
        {15.0f, 0.0f},
        {345.0f, -30.0f},
        {315.0f, -60.0f},
        {35.0f, 20.0f},
    };
    LUMA_EXPECT_TRUE(
        DoaYawMapper::calibrateFromSamples(samples_pos, zero_off, sign, &stats).ok());
    LUMA_EXPECT_TRUE(std::fabs(sign - 1.0f) < 1e-4f);
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle180(zero_off - 15.0f)) < 1e-2f);
    LUMA_EXPECT_TRUE(stats.rms_error_deg < 1e-2f);

    // 3. 单点标定默认保持 R1 极性 -1.0
    LUMA_EXPECT_TRUE(
        DoaYawMapper::calibrateFromSamples({{42.0f, -30.0f}}, zero_off, sign, &stats).ok());
    LUMA_EXPECT_TRUE(std::fabs(sign - (-1.0f)) < 1e-4f);
    LUMA_EXPECT_TRUE(std::fabs(DoaYawMapper::wrapAngle180(zero_off - 12.0f)) < 1e-2f);

    // 4. 非法输入拦截
    LUMA_EXPECT_FALSE(DoaYawMapper::calibrateFromSamples({}, zero_off, sign).ok());
    LUMA_EXPECT_FALSE(
        DoaYawMapper::calibrateFromSamples({{std::numeric_limits<float>::quiet_NaN(), 0.0f}},
                                           zero_off, sign)
            .ok());
}

LUMA_TEST(M06_ConfigSerializeLoadAndFileRoundTrip) {
    DoaYawConfig cfg{};
    cfg.zero_offset_deg = 27.5f;
    cfg.angle_sign = -1.0f;
    cfg.mount_mode = DoaMountMode::kFixedBase;
    cfg.min_yaw_deg = -115.0f;
    cfg.max_yaw_deg = 28.0f;
    cfg.deadband_deg = 6.0f;
    cfg.max_step_deg = 20.0f;
    cfg.out_of_range_policy = DoaOutOfRangePolicy::kClamp;
    cfg.reject_rear_margin_deg = 35.0f;
    cfg.max_yaw_speed_deg_per_sec = 40.0f;
    cfg.min_duration_ms = 650;
    cfg.max_duration_ms = 2800;

    const std::vector<DoaCalibrationSample> samples = {
        {27.5f, 0.0f},
        {57.5f, -30.0f},
    };
    DoaCalibrationStats stats{2, 27.5f, -1.0f, 0.0f, 0.0f};

    const std::string path =
        "/tmp/luma_test_doa_cfg_" + std::to_string(static_cast<long>(::getpid())) + ".cfg";
    LUMA_EXPECT_TRUE(DoaYawMapper::saveConfigToFile(path, cfg, samples, &stats).ok());

    DoaYawConfig loaded{};
    std::vector<DoaCalibrationSample> loaded_samples;
    LUMA_EXPECT_TRUE(DoaYawMapper::loadConfigFromFile(path, loaded, &loaded_samples).ok());
    (void)std::remove(path.c_str());

    LUMA_EXPECT_TRUE(std::fabs(loaded.zero_offset_deg - 27.5f) < 1e-2f);
    LUMA_EXPECT_TRUE(std::fabs(loaded.angle_sign - (-1.0f)) < 1e-3f);
    LUMA_EXPECT_EQ(static_cast<int>(loaded.mount_mode), static_cast<int>(DoaMountMode::kFixedBase));
    LUMA_EXPECT_TRUE(std::fabs(loaded.min_yaw_deg - (-115.0f)) < 1e-2f);
    LUMA_EXPECT_TRUE(std::fabs(loaded.max_yaw_deg - 28.0f) < 1e-2f);
    LUMA_EXPECT_TRUE(std::fabs(loaded.deadband_deg - 6.0f) < 1e-2f);
    LUMA_EXPECT_TRUE(std::fabs(loaded.max_step_deg - 20.0f) < 1e-2f);
    LUMA_EXPECT_TRUE(std::fabs(loaded.reject_rear_margin_deg - 35.0f) < 1e-2f);
    LUMA_EXPECT_EQ(loaded.min_duration_ms, uint16_t{650});
    LUMA_EXPECT_EQ(loaded.max_duration_ms, uint16_t{2800});
    LUMA_EXPECT_EQ(loaded_samples.size(), std::size_t{2});

    // 非法配置拦截
    DoaYawConfig bad{};
    LUMA_EXPECT_FALSE(DoaYawMapper::loadConfigFromText("unknown_key 123\n", bad).ok());
    LUMA_EXPECT_FALSE(DoaYawMapper::loadConfigFromText("min_yaw_deg 30\nmax_yaw_deg 10\n", bad).ok());
    LUMA_EXPECT_FALSE(DoaYawMapper::loadConfigFromText("min_duration_ms 50\n", bad).ok());
    LUMA_EXPECT_FALSE(DoaYawMapper::loadConfigFromFile("/tmp/nonexistent_luma_doa_99999.cfg", bad).ok());
}

LUMA_TEST_MAIN()
