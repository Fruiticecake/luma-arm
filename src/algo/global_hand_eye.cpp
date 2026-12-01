#include "luma/algo/global_hand_eye.hpp"

#include <algorithm>
#include <cmath>

namespace luma::algo {

std::optional<core::ArmPose> GlobalHandEyeMapper::mapNormalizedPoint(
    float gx_norm01,
    float gy_norm01,
    float confidence) const noexcept {
    if (!std::isfinite(gx_norm01) || !std::isfinite(gy_norm01) || !std::isfinite(confidence)) {
        return std::nullopt;
    }
    if (confidence < cfg_.min_confidence) {
        return std::nullopt;
    }

    const float gx = std::clamp(gx_norm01, 0.0f, 1.0f);
    const float gy = std::clamp(gy_norm01, 0.0f, 1.0f);
    const float u = cfg_.swap_xy ? gx : gy;
    const float v = cfg_.swap_xy ? gy : gx;

    core::ArmPose pose{};
    pose.x_mm = cfg_.x_at_u0_mm + u * (cfg_.x_at_u1_mm - cfg_.x_at_u0_mm);
    pose.y_mm = cfg_.y_at_v0_mm + v * (cfg_.y_at_v1_mm - cfg_.y_at_v0_mm);
    pose.z_mm = cfg_.search_z_mm;
    pose.pitch_deg = cfg_.search_pitch_deg;
    pose.roll_deg = cfg_.search_roll_deg;
    pose.claw_deg = cfg_.search_claw_deg;
    return pose;
}

std::vector<core::ArmPose> GlobalHandEyeMapper::buildLocalSweep(
    const core::ArmPose& center_pose) const {
    std::vector<core::ArmPose> out;
    out.reserve(5);
    out.push_back(center_pose);

    auto shifted = [&](float dx, float dy) {
        core::ArmPose p = center_pose;
        p.x_mm += dx;
        p.y_mm += dy;
        return p;
    };

    out.push_back(shifted(0.0f, -cfg_.sweep_delta_y_mm));
    out.push_back(shifted(0.0f, cfg_.sweep_delta_y_mm));
    out.push_back(shifted(cfg_.sweep_delta_x_mm, 0.0f));
    out.push_back(shifted(-cfg_.sweep_delta_x_mm, 0.0f));
    return out;
}

}  // namespace luma::algo
