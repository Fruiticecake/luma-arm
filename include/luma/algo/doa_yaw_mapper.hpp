#pragma once

#include <cstdint>

#include "luma/core/types.hpp"

namespace luma::algo {

enum class DoaMountMode : uint8_t {
    kFixedBase = 0,    // 麦克风阵列固定在桌面/底座旁（DOA 直接映射为基座绝对偏航角）
    kRotatingArm = 1,  // 麦克风阵列固定在随底座 ID1 旋转的臂身上（相对当前偏航增量转向）
};

enum class DoaOutOfRangePolicy : uint8_t {
    kClamp = 0,   // 临近越界钳位到安全边界（可配合 reject_rear_margin_deg 拒止后向盲区）
    kReject = 1,  // 凡超出 [min_yaw_deg, max_yaw_deg] 一律拒绝转向
};

enum class DoaPlanStatus : uint8_t {
    kMove = 0,
    kInDeadband = 1,
    kRejectedOutOfRange = 2,
    kInvalidInput = 3,
};

const char* doaPlanStatusName(DoaPlanStatus status) noexcept;

struct DoaYawConfig {
    // 零偏标定角：声源位于机械臂正前方 (+X, ID1=2048/0°) 时，R1 上报的原始 DOA 角度。
    float zero_offset_deg = 0.0f;

    // 旋转极性：R1 俯视逆时针递增 (0->60->120)，NexArm ID1 正角朝 Y<0 (俯视顺时针)，
    // 因此默认 angle_sign = -1.0f；可通过 --dry-run 双位置实测确认并覆盖。
    float angle_sign = -1.0f;

    DoaMountMode mount_mode = DoaMountMode::kFixedBase;

    // 安全偏航角区间（必须收紧在 SafetyLimits::id1_min_deg / id1_max_deg 内）
    float min_yaw_deg = -115.0f;
    float max_yaw_deg = 28.0f;

    // 死区（deg）：R1 定位标称误差 ±10°，小于死区不触发微抖转向
    float deadband_deg = 5.0f;

    // 单次最大转角步长（deg）：<= 0 表示不额外限制；首次微动验证建议设为 15°~20°
    float max_step_deg = 0.0f;

    DoaOutOfRangePolicy out_of_range_policy = DoaOutOfRangePolicy::kClamp;

    // 后向盲区拒止裕度（deg，仅在 kClamp 下生效；<= 0 关闭）：
    // 若原始目标偏航超出安全区间超过该裕度（例如靠墙侧 > 28+35=63° 或背后 < -115-35=-150°），
    // 直接拒绝转向而非盲目顶向限位边界。
    float reject_rear_margin_deg = 35.0f;

    // 平滑限速参数
    float max_yaw_speed_deg_per_sec = 45.0f;
    uint16_t min_duration_ms = 600;
    uint16_t max_duration_ms = 3000;

    // NexArm ID1 底座脉冲映射基准（与 SafetyLimits / daemon_nodes.cpp 严格一致：
    // 2048 = 0°, +28° = 2366, +30° = 2389, 即 11.3667 pulse/deg）
    int16_t id1_center_pulse = 2048;
    float pulses_per_deg = 11.3667f;
};

struct DoaYawPlan {
    bool should_move = false;
    DoaPlanStatus status = DoaPlanStatus::kInvalidInput;
    bool clamped = false;
    bool step_limited = false;
    float raw_doa_deg = 0.0f;
    float relative_deg = 0.0f;
    float current_yaw_deg = 0.0f;
    float unclamped_target_yaw_deg = 0.0f;
    float target_yaw_deg = 0.0f;
    float delta_yaw_deg = 0.0f;
    int16_t current_id1_pulse = 2048;
    int16_t target_id1_pulse = 2048;
    uint16_t duration_ms = 600;
};

// ============================================================================
// DoaYawMapper：声源 DOA 方位角 -> NexArm 底座 ID1 安全偏航规划器（纯数学零 I/O）
// 注意：规划产出的 target_id1_pulse 仍必须经 safety::SafetyGuard::validateSingleServo 终审！
// ============================================================================
class DoaYawMapper final {
public:
    explicit DoaYawMapper(DoaYawConfig cfg = {}) noexcept : cfg_(cfg) {}

    const DoaYawConfig& config() const noexcept { return cfg_; }

    // 作用：将任意有限角度规范化到 (-180, +180]。
    static float wrapAngle180(float deg) noexcept;

    // 作用：将任意有限角度规范化到 [0, 360)。
    static float wrapAngle360(float deg) noexcept;

    // 作用：基座偏航角 <-> ID1 脉冲双向换算。
    static int16_t yawDegToPulse(float yaw_deg,
                                 int16_t center_pulse = 2048,
                                 float pulses_per_deg = 11.3667f) noexcept;
    static float pulseToYawDeg(int16_t pulse,
                               int16_t center_pulse = 2048,
                               float pulses_per_deg = 11.3667f) noexcept;

    // 作用：根据原始 DOA 角度与当前机械臂底座偏航角，规划安全转向脉冲与时长。
    DoaYawPlan planTurn(float raw_doa_deg, float current_yaw_deg) const noexcept;

private:
    DoaYawConfig cfg_{};
};

}  // namespace luma::algo
