#include "luma/algo/visual_servo.hpp"

#include <algorithm>
#include <cmath>

namespace luma::algo {

VisualServoController::VisualServoController(VisualServoConfig cfg) noexcept : cfg_(cfg) {
    cfg_.deadband_norm = std::max(0.0f, cfg_.deadband_norm);
    cfg_.max_step_mm = std::max(0.0f, cfg_.max_step_mm);
}

ServoStepResult VisualServoController::computeStep(const core::ArmPose& current_pose,
                                                   const core::BookOffsetMsg& offset) const noexcept {
    ServoStepResult result{false, current_pose, cfg_.default_duration_ms};
    if (offset.valid == 0 || offset.confidence < cfg_.min_confidence ||
        !std::isfinite(offset.dx_norm) || !std::isfinite(offset.dy_norm)) {
        return result;
    }

    const bool x_active = std::fabs(offset.dy_norm) > cfg_.deadband_norm;
    const bool y_active = std::fabs(offset.dx_norm) > cfg_.deadband_norm;
    if (!x_active && !y_active) {
        return result;
    }

    if (y_active) {
        const float raw_dy = cfg_.y_sign * cfg_.kp_y_mm * offset.dx_norm;
        result.next_pose.y_mm += std::clamp(raw_dy, -cfg_.max_step_mm, cfg_.max_step_mm);
    }
    if (x_active) {
        const float raw_dx = cfg_.x_sign * cfg_.kp_x_mm * offset.dy_norm;
        result.next_pose.x_mm += std::clamp(raw_dx, -cfg_.max_step_mm, cfg_.max_step_mm);
    }
    result.should_move = true;
    return result;
}

}  // namespace luma::algo
