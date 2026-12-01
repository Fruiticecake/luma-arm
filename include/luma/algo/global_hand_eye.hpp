#pragma once

#include <optional>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::algo {

/**
 * @brief Configurable coarse hand-eye calibration from global-camera normalized image coordinates
 *        (gx, gy) in [0, 1]^2 to a safe overhead arm observation pose (X, Y, Z, Pitch, Roll, Claw).
 */
struct GlobalHandEyeConfig {
    // Linear workspace endpoints (mm) for normalized global coordinates [0, 1].
    float x_at_u0_mm = 180.0f;
    float x_at_u1_mm = 270.0f;
    float y_at_v0_mm = 40.0f;
    float y_at_v1_mm = -110.0f;

    // If true: u = gx (horizontal) drives X, v = gy (vertical) drives Y.
    // If false (default upright camera): u = gy drives X, v = gx drives Y.
    bool swap_xy = false;

    float search_z_mm = 315.0f;
    float search_pitch_deg = -45.0f;
    float search_roll_deg = 0.0f;
    float search_claw_deg = -50.0f;  // Open gripper to avoid wrist-cam self-occlusion (ISS-005).

    float min_confidence = 0.20f;
    float sweep_delta_x_mm = 35.0f;
    float sweep_delta_y_mm = 40.0f;
};

/**
 * @brief Maps global-eye book detections to coarse arm poses and local refinement waypoints.
 *        Callers MUST still pass every produced ArmPose through safety::SafetyGuard before motion.
 */
class GlobalHandEyeMapper {
public:
    explicit GlobalHandEyeMapper(GlobalHandEyeConfig cfg = {}) noexcept : cfg_(cfg) {}

    const GlobalHandEyeConfig& config() const noexcept { return cfg_; }

    /**
     * @brief Map normalized global book center (gx, gy) in [0, 1]^2 to a coarse overhead pose.
     * @return std::nullopt if inputs are non-finite or confidence is below min_confidence.
     */
    std::optional<core::ArmPose> mapNormalizedPoint(float gx_norm01,
                                                    float gy_norm01,
                                                    float confidence) const noexcept;

    /**
     * @brief Build a bounded 5-point local sweep centered at a coarse pose (center, -Y, +Y, +X, -X)
     *        to catch books sitting near the wrist camera FOV border.
     */
    std::vector<core::ArmPose> buildLocalSweep(const core::ArmPose& center_pose) const;

private:
    GlobalHandEyeConfig cfg_;
};

}  // namespace luma::algo
