#include "luma/algo/doa_yaw_mapper.hpp"

#include <algorithm>
#include <cmath>

namespace luma::algo {

const char* doaPlanStatusName(DoaPlanStatus status) noexcept {
    switch (status) {
        case DoaPlanStatus::kMove:
            return "kMove";
        case DoaPlanStatus::kInDeadband:
            return "kInDeadband";
        case DoaPlanStatus::kRejectedOutOfRange:
            return "kRejectedOutOfRange";
        case DoaPlanStatus::kInvalidInput:
            return "kInvalidInput";
    }
    return "kInvalidInput";
}

float DoaYawMapper::wrapAngle180(float deg) noexcept {
    if (!std::isfinite(deg)) {
        return 0.0f;
    }
    float wrapped = std::fmod(deg, 360.0f);
    if (wrapped > 180.0f) {
        wrapped -= 360.0f;
    } else if (wrapped <= -180.0f) {
        wrapped += 360.0f;
    }
    if (wrapped == -0.0f) {
        wrapped = 0.0f;
    }
    return wrapped;
}

float DoaYawMapper::wrapAngle360(float deg) noexcept {
    if (!std::isfinite(deg)) {
        return 0.0f;
    }
    float wrapped = std::fmod(deg, 360.0f);
    if (wrapped < 0.0f) {
        wrapped += 360.0f;
    }
    if (wrapped >= 360.0f) {
        wrapped = 0.0f;
    }
    return wrapped;
}

int16_t DoaYawMapper::yawDegToPulse(float yaw_deg,
                                    int16_t center_pulse,
                                    float pulses_per_deg) noexcept {
    if (!std::isfinite(yaw_deg) || !std::isfinite(pulses_per_deg)) {
        return center_pulse;
    }
    const long raw = static_cast<long>(center_pulse) +
                     std::lround(static_cast<double>(yaw_deg) * static_cast<double>(pulses_per_deg));
    return static_cast<int16_t>(std::clamp<long>(raw, 0L, 4095L));
}

float DoaYawMapper::pulseToYawDeg(int16_t pulse,
                                  int16_t center_pulse,
                                  float pulses_per_deg) noexcept {
    if (!std::isfinite(pulses_per_deg) || std::fabs(pulses_per_deg) < 1e-6f) {
        return 0.0f;
    }
    return static_cast<float>(static_cast<int>(pulse) - static_cast<int>(center_pulse)) /
           pulses_per_deg;
}

DoaYawPlan DoaYawMapper::planTurn(float raw_doa_deg, float current_yaw_deg) const noexcept {
    DoaYawPlan plan{};
    plan.raw_doa_deg = raw_doa_deg;
    plan.current_yaw_deg = current_yaw_deg;

    if (!std::isfinite(raw_doa_deg) || !std::isfinite(current_yaw_deg) ||
        !std::isfinite(cfg_.zero_offset_deg) || !std::isfinite(cfg_.angle_sign) ||
        std::fabs(cfg_.angle_sign) < 1e-6f || cfg_.min_yaw_deg > cfg_.max_yaw_deg) {
        plan.status = DoaPlanStatus::kInvalidInput;
        return plan;
    }

    const float sign = (cfg_.angle_sign >= 0.0f) ? 1.0f : -1.0f;
    plan.raw_doa_deg = wrapAngle360(raw_doa_deg);
    plan.current_id1_pulse =
        yawDegToPulse(current_yaw_deg, cfg_.id1_center_pulse, cfg_.pulses_per_deg);

    // 1. 相对机械臂正前方的偏航角：delta = wrap180(sign * (raw_doa - zero_offset))
    plan.relative_deg = wrapAngle180(sign * (plan.raw_doa_deg - cfg_.zero_offset_deg));

    // 2. 根据阵列安装方式换算到基座坐标系目标偏航角
    float unclamped = (cfg_.mount_mode == DoaMountMode::kFixedBase)
                          ? plan.relative_deg
                          : wrapAngle180(current_yaw_deg + plan.relative_deg);
    plan.unclamped_target_yaw_deg = unclamped;

    // 3. 安全区间判定：临近越界钳位 + 后向盲区拒止（默认策略）
    const bool below_min = (unclamped < cfg_.min_yaw_deg);
    const bool above_max = (unclamped > cfg_.max_yaw_deg);

    if (below_min || above_max) {
        if (cfg_.out_of_range_policy == DoaOutOfRangePolicy::kReject) {
            plan.status = DoaPlanStatus::kRejectedOutOfRange;
            plan.target_yaw_deg = current_yaw_deg;
            plan.target_id1_pulse = plan.current_id1_pulse;
            return plan;
        }
        // kClamp 模式：若启用后向盲区拒止且超出边界超过 margin，则拒止（防背后说话误顶墙）
        if (cfg_.reject_rear_margin_deg > 0.0f) {
            const float overshoot =
                below_min ? (cfg_.min_yaw_deg - unclamped) : (unclamped - cfg_.max_yaw_deg);
            if (overshoot > cfg_.reject_rear_margin_deg) {
                plan.status = DoaPlanStatus::kRejectedOutOfRange;
                plan.target_yaw_deg = current_yaw_deg;
                plan.target_id1_pulse = plan.current_id1_pulse;
                return plan;
            }
        }
        plan.clamped = true;
        plan.target_yaw_deg = std::clamp(unclamped, cfg_.min_yaw_deg, cfg_.max_yaw_deg);
    } else {
        plan.target_yaw_deg = unclamped;
    }

    // 4. 计算实际需转增量与死区过滤
    float delta = plan.target_yaw_deg - current_yaw_deg;
    const float deadband = std::max(0.0f, cfg_.deadband_deg);
    if (std::fabs(delta) < deadband) {
        plan.status = DoaPlanStatus::kInDeadband;
        plan.delta_yaw_deg = delta;
        plan.target_id1_pulse =
            yawDegToPulse(plan.target_yaw_deg, cfg_.id1_center_pulse, cfg_.pulses_per_deg);
        return plan;
    }

    // 5. 可选单步最大转角限幅（首次真机微动验证用）
    if (cfg_.max_step_deg > 0.0f && std::fabs(delta) > cfg_.max_step_deg) {
        const float limited_delta = (delta >= 0.0f) ? cfg_.max_step_deg : -cfg_.max_step_deg;
        plan.target_yaw_deg =
            std::clamp(current_yaw_deg + limited_delta, cfg_.min_yaw_deg, cfg_.max_yaw_deg);
        delta = plan.target_yaw_deg - current_yaw_deg;
        plan.step_limited = true;
    }

    plan.delta_yaw_deg = delta;
    plan.target_id1_pulse =
        yawDegToPulse(plan.target_yaw_deg, cfg_.id1_center_pulse, cfg_.pulses_per_deg);

    // 6. 按最大角速度计算平滑运动时长
    const float speed = std::max(1.0f, cfg_.max_yaw_speed_deg_per_sec);
    const float raw_dur_ms = (std::fabs(delta) / speed) * 1000.0f;
    const uint16_t lo = std::max<uint16_t>(cfg_.min_duration_ms, 200U);
    const uint16_t hi = std::max<uint16_t>(cfg_.max_duration_ms, lo);
    const long rounded_ms = std::lround(static_cast<double>(raw_dur_ms));
    plan.duration_ms = static_cast<uint16_t>(
        std::clamp<long>(rounded_ms, static_cast<long>(lo), static_cast<long>(hi)));

    plan.should_move = true;
    plan.status = DoaPlanStatus::kMove;
    return plan;
}

}  // namespace luma::algo
