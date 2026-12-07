#include "luma/algo/homography_mapper.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <vector>

namespace luma::algo {

namespace {

constexpr double kMinPivot = 1e-10;
constexpr double kMinDet = 1e-12;
constexpr double kMinProjectiveW = 1e-6;
constexpr double kSqrt2 = 1.4142135623730950488;

using Mat3 = std::array<double, 9>;

Mat3 mat3Mul(const Mat3& a, const Mat3& b) noexcept {
    Mat3 c{};
    for (std::size_t r = 0; r < 3; ++r) {
        for (std::size_t col = 0; col < 3; ++col) {
            c[r * 3 + col] = a[r * 3 + 0] * b[0 * 3 + col] +
                             a[r * 3 + 1] * b[1 * 3 + col] +
                             a[r * 3 + 2] * b[2 * 3 + col];
        }
    }
    return c;
}

double mat3Det(const Mat3& m) noexcept {
    return m[0] * (m[4] * m[8] - m[5] * m[7]) -
           m[1] * (m[3] * m[8] - m[5] * m[6]) +
           m[2] * (m[3] * m[7] - m[4] * m[6]);
}

bool mat3Invert(const Mat3& m, Mat3& out_inv) noexcept {
    const double det = mat3Det(m);
    if (!std::isfinite(det) || std::fabs(det) < kMinDet) {
        return false;
    }
    const double inv_det = 1.0 / det;
    out_inv[0] = (m[4] * m[8] - m[5] * m[7]) * inv_det;
    out_inv[1] = (m[2] * m[7] - m[1] * m[8]) * inv_det;
    out_inv[2] = (m[1] * m[5] - m[2] * m[4]) * inv_det;

    out_inv[3] = (m[5] * m[6] - m[3] * m[8]) * inv_det;
    out_inv[4] = (m[0] * m[8] - m[2] * m[6]) * inv_det;
    out_inv[5] = (m[2] * m[3] - m[0] * m[5]) * inv_det;

    out_inv[6] = (m[3] * m[7] - m[4] * m[6]) * inv_det;
    out_inv[7] = (m[1] * m[6] - m[0] * m[7]) * inv_det;
    out_inv[8] = (m[0] * m[4] - m[1] * m[3]) * inv_det;
    return true;
}

bool solveLinear8x8(std::array<std::array<double, 9>, 8>& aug,
                    std::array<double, 8>& out_x) noexcept {
    for (std::size_t col = 0; col < 8; ++col) {
        std::size_t pivot_row = col;
        double max_abs = std::fabs(aug[col][col]);
        for (std::size_t row = col + 1; row < 8; ++row) {
            const double val = std::fabs(aug[row][col]);
            if (val > max_abs) {
                max_abs = val;
                pivot_row = row;
            }
        }
        if (!std::isfinite(max_abs) || max_abs < kMinPivot) {
            return false;
        }
        if (pivot_row != col) {
            std::swap(aug[col], aug[pivot_row]);
        }

        const double pivot = aug[col][col];
        for (std::size_t j = col; j < 9; ++j) {
            aug[col][j] /= pivot;
        }

        for (std::size_t row = 0; row < 8; ++row) {
            if (row == col) {
                continue;
            }
            const double factor = aug[row][col];
            if (factor == 0.0) {
                continue;
            }
            for (std::size_t j = col; j < 9; ++j) {
                aug[row][j] -= factor * aug[col][j];
            }
        }
    }

    for (std::size_t i = 0; i < 8; ++i) {
        if (!std::isfinite(aug[i][8])) {
            return false;
        }
        out_x[i] = aug[i][8];
    }
    return true;
}

std::optional<DeskPoint2f> applyHomography(const Mat3& m, float x, float y) noexcept {
    if (!std::isfinite(x) || !std::isfinite(y)) {
        return std::nullopt;
    }
    const double dx = static_cast<double>(x);
    const double dy = static_cast<double>(y);
    const double w = m[6] * dx + m[7] * dy + m[8];
    if (!std::isfinite(w) || std::fabs(w) < kMinProjectiveW) {
        return std::nullopt;
    }
    const double ox = (m[0] * dx + m[1] * dy + m[2]) / w;
    const double oy = (m[3] * dx + m[4] * dy + m[5]) / w;
    if (!std::isfinite(ox) || !std::isfinite(oy)) {
        return std::nullopt;
    }
    return DeskPoint2f{static_cast<float>(ox), static_cast<float>(oy)};
}

struct NormTransform {
    double mean_x = 0.0;
    double mean_y = 0.0;
    double scale = 1.0;
    Mat3 T{};
    Mat3 T_inv{};
};

bool computeHartleyNorm(const std::vector<std::pair<double, double>>& pts,
                        NormTransform& out) noexcept {
    if (pts.size() < 4) {
        return false;
    }
    double sum_x = 0.0;
    double sum_y = 0.0;
    for (const auto& p : pts) {
        sum_x += p.first;
        sum_y += p.second;
    }
    const double inv_n = 1.0 / static_cast<double>(pts.size());
    out.mean_x = sum_x * inv_n;
    out.mean_y = sum_y * inv_n;

    double sum_dist = 0.0;
    for (const auto& p : pts) {
        const double dx = p.first - out.mean_x;
        const double dy = p.second - out.mean_y;
        sum_dist += std::hypot(dx, dy);
    }
    const double mean_dist = sum_dist * inv_n;
    if (!std::isfinite(mean_dist) || mean_dist < 1e-9) {
        return false;
    }

    out.scale = kSqrt2 / mean_dist;
    const double inv_scale = 1.0 / out.scale;

    out.T = {
        out.scale, 0.0,       -out.scale * out.mean_x,
        0.0,       out.scale, -out.scale * out.mean_y,
        0.0,       0.0,       1.0,
    };
    out.T_inv = {
        inv_scale, 0.0,       out.mean_x,
        0.0,       inv_scale, out.mean_y,
        0.0,       0.0,       1.0,
    };
    return true;
}

bool solveLinear3x3(std::array<std::array<double, 4>, 3>& aug,
                    std::array<double, 3>& out_x) noexcept {
    for (std::size_t col = 0; col < 3; ++col) {
        std::size_t pivot_row = col;
        double max_abs = std::fabs(aug[col][col]);
        for (std::size_t row = col + 1; row < 3; ++row) {
            const double val = std::fabs(aug[row][col]);
            if (val > max_abs) {
                max_abs = val;
                pivot_row = row;
            }
        }
        if (!std::isfinite(max_abs) || max_abs < kMinPivot) {
            return false;
        }
        if (pivot_row != col) {
            std::swap(aug[col], aug[pivot_row]);
        }
        const double pivot = aug[col][col];
        for (std::size_t j = col; j < 4; ++j) {
            aug[col][j] /= pivot;
        }
        for (std::size_t row = 0; row < 3; ++row) {
            if (row == col) {
                continue;
            }
            const double factor = aug[row][col];
            for (std::size_t j = col; j < 4; ++j) {
                aug[row][j] -= factor * aug[col][j];
            }
        }
    }
    for (std::size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(aug[i][3])) {
            return false;
        }
        out_x[i] = aug[i][3];
    }
    return true;
}

bool fitAffineLeastSquares(const std::vector<CalibrationPair>& pairs, Mat3& out_h) noexcept {
    // Fit x = a*u + b*v + c and y = d*u + e*v + f via normal equations (A^T A) p = A^T b.
    std::array<std::array<double, 4>, 3> aug_x{};
    std::array<std::array<double, 4>, 3> aug_y{};
    for (const auto& p : pairs) {
        const std::array<double, 3> row{static_cast<double>(p.u_norm),
                                        static_cast<double>(p.v_norm), 1.0};
        for (std::size_t r = 0; r < 3; ++r) {
            for (std::size_t c = 0; c < 3; ++c) {
                const double v = row[r] * row[c];
                aug_x[r][c] += v;
                aug_y[r][c] += v;
            }
            aug_x[r][3] += row[r] * static_cast<double>(p.x_mm);
            aug_y[r][3] += row[r] * static_cast<double>(p.y_mm);
        }
    }
    std::array<double, 3> px{};
    std::array<double, 3> py{};
    if (!solveLinear3x3(aug_x, px) || !solveLinear3x3(aug_y, py)) {
        return false;
    }
    out_h = {
        px[0], px[1], px[2],
        py[0], py[1], py[2],
        0.0,   0.0,   1.0,
    };
    return true;
}

bool hasWellConditionedFovProjectiveW(const Mat3& h) noexcept {
    // Verify projective denominator w = h6*u + h7*v + h8 stays strictly positive/same-sign
    // and well-conditioned across the entire usable camera FOV [0.05, 0.95]^2.
    constexpr std::array<std::pair<double, double>, 5> kFovCorners = {{
        {0.50, 0.50},
        {0.05, 0.05},
        {0.95, 0.05},
        {0.95, 0.95},
        {0.05, 0.95},
    }};
    int ref_sign = 0;
    double min_abs_w = 1e30;
    double max_abs_w = 0.0;
    for (const auto& pt : kFovCorners) {
        const double w = h[6] * pt.first + h[7] * pt.second + h[8];
        if (!std::isfinite(w) || std::fabs(w) < kMinProjectiveW) {
            return false;
        }
        const int s = (w > 0.0) ? 1 : -1;
        if (ref_sign == 0) {
            ref_sign = s;
        } else if (s != ref_sign) {
            return false;
        }
        min_abs_w = std::min(min_abs_w, std::fabs(w));
        max_abs_w = std::max(max_abs_w, std::fabs(w));
    }
    return max_abs_w > 0.0 && (min_abs_w / max_abs_w) >= 0.25;
}

}  // namespace

core::Status HomographyMapper::fit(const std::vector<CalibrationPair>& pairs,
                                   HomographyFitStats* out_stats,
                                   HomographyFitMode mode) {
    if (pairs.size() < 4) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "Homography requires at least 4 calibration pairs");
    }

    std::vector<std::pair<double, double>> src_pts;
    std::vector<std::pair<double, double>> dst_pts;
    src_pts.reserve(pairs.size());
    dst_pts.reserve(pairs.size());

    for (const auto& p : pairs) {
        if (!std::isfinite(p.u_norm) || !std::isfinite(p.v_norm) ||
            !std::isfinite(p.x_mm) || !std::isfinite(p.y_mm)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Non-finite value in homography calibration pair");
        }
        src_pts.emplace_back(static_cast<double>(p.u_norm), static_cast<double>(p.v_norm));
        dst_pts.emplace_back(static_cast<double>(p.x_mm), static_cast<double>(p.y_mm));
    }

    NormTransform norm_src{};
    NormTransform norm_dst{};
    if (!computeHartleyNorm(src_pts, norm_src) || !computeHartleyNorm(dst_pts, norm_dst)) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "Degenerate calibration points (zero spread)");
    }

    Mat3 h_candidate{};
    Mat3 h_inv_candidate{};
    bool used_affine = false;

    if (mode == HomographyFitMode::kAffine) {
        if (!fitAffineLeastSquares(pairs, h_candidate) ||
            !mat3Invert(h_candidate, h_inv_candidate)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Collinear or singular affine calibration points");
        }
        used_affine = true;
    } else {
        // Build normal equations (A^T A) h = (A^T b) for normalized correspondences (h22 = 1).
        std::array<std::array<double, 9>, 8> ata_atb{};
        for (std::size_t i = 0; i < pairs.size(); ++i) {
            const double u = (src_pts[i].first - norm_src.mean_x) * norm_src.scale;
            const double v = (src_pts[i].second - norm_src.mean_y) * norm_src.scale;
            const double x = (dst_pts[i].first - norm_dst.mean_x) * norm_dst.scale;
            const double y = (dst_pts[i].second - norm_dst.mean_y) * norm_dst.scale;

            const std::array<double, 8> row1{u, v, 1.0, 0.0, 0.0, 0.0, -u * x, -v * x};
            const std::array<double, 8> row2{0.0, 0.0, 0.0, u, v, 1.0, -u * y, -v * y};

            for (std::size_t r = 0; r < 8; ++r) {
                for (std::size_t c = 0; c < 8; ++c) {
                    ata_atb[r][c] += row1[r] * row1[c] + row2[r] * row2[c];
                }
                ata_atb[r][8] += row1[r] * x + row2[r] * y;
            }
        }

        std::array<double, 8> h_vec{};
        if (!solveLinear8x8(ata_atb, h_vec)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Collinear or singular calibration point configuration");
        }

        const Mat3 h_norm{
            h_vec[0], h_vec[1], h_vec[2],
            h_vec[3], h_vec[4], h_vec[5],
            h_vec[6], h_vec[7], 1.0,
        };

        h_candidate = mat3Mul(mat3Mul(norm_dst.T_inv, h_norm), norm_src.T);
        if (std::fabs(h_candidate[8]) > kMinDet) {
            const double inv_h8 = 1.0 / h_candidate[8];
            for (double& v : h_candidate) {
                v *= inv_h8;
            }
        }

        if (!mat3Invert(h_candidate, h_inv_candidate)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Fitted homography matrix is singular");
        }

        // Reject twisted/bowtie quads whose calibration points themselves straddle w = 0.
        int cal_w_sign = 0;
        for (const auto& p : pairs) {
            const double w = h_candidate[6] * static_cast<double>(p.u_norm) +
                             h_candidate[7] * static_cast<double>(p.v_norm) + h_candidate[8];
            if (!std::isfinite(w) || std::fabs(w) < kMinProjectiveW) {
                return core::Status::Error(core::ErrorCode::kInvalidArg,
                                           "Calibration point falls on projective infinity line");
            }
            const int sign = (w > 0.0) ? 1 : -1;
            if (cal_w_sign == 0) {
                cal_w_sign = sign;
            } else if (sign != cal_w_sign) {
                return core::Status::Error(core::ErrorCode::kInvalidArg,
                                           "Calibration points straddle the horizon (twisted quad)");
            }
        }

        // In kAuto mode: if 8-DOF projective overfits a small/noisy quad and pulls a false
        // vanishing line inside the camera FOV [0.05, 0.95]^2, gracefully fall back to 6-DOF
        // least-squares affine (w == 1, zero poles, honest residual RMS).
        if (mode == HomographyFitMode::kAuto && !hasWellConditionedFovProjectiveW(h_candidate)) {
            Mat3 affine_h{};
            Mat3 affine_inv{};
            if (fitAffineLeastSquares(pairs, affine_h) && mat3Invert(affine_h, affine_inv)) {
                h_candidate = affine_h;
                h_inv_candidate = affine_inv;
                used_affine = true;
            }
        }
    }

    // Verify projective consistency and compute reprojection error on all input points.
    double sum_sq_err = 0.0;
    double max_err = 0.0;
    for (const auto& p : pairs) {
        const auto mapped = applyHomography(h_candidate, p.u_norm, p.v_norm);
        if (!mapped.has_value()) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Failed to project calibration point");
        }
        const double ex = static_cast<double>(mapped->x) - static_cast<double>(p.x_mm);
        const double ey = static_cast<double>(mapped->y) - static_cast<double>(p.y_mm);
        const double err = std::hypot(ex, ey);
        sum_sq_err += err * err;
        max_err = std::max(max_err, err);
    }

    h_ = h_candidate;
    h_inv_ = h_inv_candidate;
    pairs_ = pairs;
    stats_.num_points = pairs.size();
    stats_.rms_error_mm =
        static_cast<float>(std::sqrt(sum_sq_err / static_cast<double>(pairs.size())));
    stats_.max_error_mm = static_cast<float>(max_err);
    stats_.used_affine_fallback = used_affine;
    valid_ = true;

    if (out_stats != nullptr) {
        *out_stats = stats_;
    }
    return core::Status::Ok();
}

std::optional<DeskPoint2f> HomographyMapper::mapNormalizedToDesk(float u_norm,
                                                                 float v_norm) const noexcept {
    if (!valid_) {
        return std::nullopt;
    }
    return applyHomography(h_, u_norm, v_norm);
}

std::optional<DeskPoint2f> HomographyMapper::mapDeskToNormalized(float x_mm,
                                                                 float y_mm) const noexcept {
    if (!valid_) {
        return std::nullopt;
    }
    return applyHomography(h_inv_, x_mm, y_mm);
}

std::string HomographyMapper::serializeConfig() const {
    std::ostringstream oss;
    oss << "# Luma Desk Planar Homography Calibration\n";
    oss << "# Format: point u_norm v_norm x_mm y_mm\n";
    oss << std::fixed << std::setprecision(6);
    if (valid_) {
        oss << "# points=" << stats_.num_points
            << " rms_mm=" << std::setprecision(3) << stats_.rms_error_mm
            << " max_mm=" << stats_.max_error_mm << "\n";
        oss << std::setprecision(6);
    }
    for (const auto& p : pairs_) {
        oss << "point " << p.u_norm << " " << p.v_norm << " "
            << std::setprecision(2) << p.x_mm << " " << p.y_mm << "\n"
            << std::setprecision(6);
    }
    return oss.str();
}

core::Status HomographyMapper::loadFromConfigText(const std::string& text,
                                                  HomographyFitStats* out_stats) {
    std::vector<CalibrationPair> parsed;
    std::istringstream iss(text);
    std::string line;
    int line_no = 0;
    while (std::getline(iss, line)) {
        ++line_no;
        const std::size_t hash_pos = line.find('#');
        if (hash_pos != std::string::npos) {
            line.erase(hash_pos);
        }
        std::istringstream ls(line);
        std::string key;
        if (!(ls >> key)) {
            continue;
        }
        if (key != "point") {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Unknown config key '" + key + "' at line " +
                                           std::to_string(line_no));
        }
        CalibrationPair p{};
        if (!(ls >> p.u_norm >> p.v_norm >> p.x_mm >> p.y_mm)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Malformed point entry at line " + std::to_string(line_no));
        }
        parsed.push_back(p);
    }
    return fit(parsed, out_stats);
}

core::Status HomographyMapper::saveToFile(const std::string& path) const {
    if (!valid_) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "Cannot save invalid/unfitted homography");
    }
    std::ofstream ofs(path, std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "Failed to open homography file for write: " + path);
    }
    ofs << serializeConfig();
    if (!ofs.good()) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "Failed while writing homography file: " + path);
    }
    return core::Status::Ok();
}

core::Status HomographyMapper::loadFromFile(const std::string& path,
                                            HomographyFitStats* out_stats) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return core::Status::Error(core::ErrorCode::kNotFound,
                                   "Failed to open homography file: " + path);
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return loadFromConfigText(oss.str(), out_stats);
}

}  // namespace luma::algo
