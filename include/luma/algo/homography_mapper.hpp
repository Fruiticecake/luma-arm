#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::algo {

/**
 * @brief Single correspondence between normalized global-camera image coordinates (u, v) in [0, 1]^2
 *        and physical desktop coordinates (x_mm, y_mm) in the NexArm base frame.
 */
struct CalibrationPair {
    float u_norm = 0.0f;
    float v_norm = 0.0f;
    float x_mm = 0.0f;
    float y_mm = 0.0f;
};

/**
 * @brief 2D point on the desktop plane (mm, NexArm base frame) or normalized image plane.
 */
struct DeskPoint2f {
    float x = 0.0f;
    float y = 0.0f;
};

enum class HomographyFitMode : uint8_t {
    kAuto = 0,        // Use projective if well-conditioned across image FOV, else 6-DOF affine
    kProjective = 1,  // Strictly 8-DOF projective homography
    kAffine = 2,      // Strictly 6-DOF least-squares affine (w == 1, zero projective poles)
};

/**
 * @brief Fit quality metrics reported after solving planar homography.
 */
struct HomographyFitStats {
    std::size_t num_points = 0;
    float rms_error_mm = 0.0f;
    float max_error_mm = 0.0f;
    bool used_affine_fallback = false;
};

/**
 * @brief Pure C++17 (zero OpenCV dependency) 4+ point planar Homography mapper.
 *
 * Uses Hartley isotropic normalization + Direct Linear Transform (normal equations with
 * partial-pivoting Gaussian elimination) to map global-camera normalized image coordinates
 * (u_norm, v_norm) <-> NexArm desktop plane coordinates (x_mm, y_mm).
 *
 * Callers MUST still validate any resulting ArmPose through safety::SafetyGuard before motion.
 */
class HomographyMapper {
public:
    HomographyMapper() = default;

    /**
     * @brief Fit a planar homography from >= 4 non-collinear calibration correspondences.
     * @return kOk on success; kInvalidArg on <4 points, NaN/Inf, degenerate/collinear geometry.
     */
    core::Status fit(const std::vector<CalibrationPair>& pairs,
                     HomographyFitStats* out_stats = nullptr,
                     HomographyFitMode mode = HomographyFitMode::kAuto);

    /**
     * @brief Whether a valid homography has been fitted.
     */
    bool isValid() const noexcept { return valid_; }

    /**
     * @brief Stored calibration pairs used for the current fit.
     */
    const std::vector<CalibrationPair>& calibrationPairs() const noexcept { return pairs_; }

    /**
     * @brief Last fit statistics (RMS / max reprojection error in mm).
     */
    const HomographyFitStats& lastStats() const noexcept { return stats_; }

    /**
     * @brief Map normalized global-camera coordinates (u_norm, v_norm) to desk base (x_mm, y_mm).
     * @return std::nullopt if invalid, non-finite, or projective denominator w is near zero.
     */
    std::optional<DeskPoint2f> mapNormalizedToDesk(float u_norm, float v_norm) const noexcept;

    /**
     * @brief Inverse map desk base (x_mm, y_mm) to normalized global-camera (u_norm, v_norm).
     *        Useful for projecting fixed drop zones onto the live global camera HUD.
     */
    std::optional<DeskPoint2f> mapDeskToNormalized(float x_mm, float y_mm) const noexcept;

    /**
     * @brief Direct access to the 3x3 row-major homography matrix H (pixel_norm -> desk_mm).
     */
    const std::array<double, 9>& matrix() const noexcept { return h_; }

    /**
     * @brief Serialize calibration points to a human-readable key-value text config.
     */
    std::string serializeConfig() const;

    /**
     * @brief Parse calibration points from config text and immediately refit & validate.
     */
    core::Status loadFromConfigText(const std::string& text,
                                    HomographyFitStats* out_stats = nullptr);

    /**
     * @brief Save calibration config to a file on disk.
     */
    core::Status saveToFile(const std::string& path) const;

    /**
     * @brief Load calibration config from a file on disk and refit.
     */
    core::Status loadFromFile(const std::string& path, HomographyFitStats* out_stats = nullptr);

private:
    bool valid_ = false;
    std::array<double, 9> h_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::array<double, 9> h_inv_{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    std::vector<CalibrationPair> pairs_;
    HomographyFitStats stats_{};
};

}  // namespace luma::algo
