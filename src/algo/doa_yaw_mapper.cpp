#include "luma/algo/doa_yaw_mapper.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace luma::algo {

namespace {

constexpr double kDegToRad = 0.017453292519943295769;
constexpr double kRadToDeg = 57.295779513082320877;

bool fitForFixedSign(const std::vector<DoaCalibrationSample>& samples,
                     float sign,
                     float& out_zero_offset_deg,
                     float& out_rms_err_deg,
                     float& out_max_err_deg) noexcept {
    double sum_cos = 0.0;
    double sum_sin = 0.0;
    for (const auto& s : samples) {
        const double raw = static_cast<double>(DoaYawMapper::wrapAngle360(s.raw_doa_deg));
        const double tgt = static_cast<double>(DoaYawMapper::wrapAngle180(s.target_yaw_deg));
        const double theta_deg = raw - static_cast<double>(sign) * tgt;
        const double rad = theta_deg * kDegToRad;
        sum_cos += std::cos(rad);
        sum_sin += std::sin(rad);
    }

    float zero_offset = 0.0f;
    if (std::hypot(sum_cos, sum_sin) >= 1e-6) {
        zero_offset =
            DoaYawMapper::wrapAngle360(static_cast<float>(std::atan2(sum_sin, sum_cos) * kRadToDeg));
    } else {
        const double raw0 = static_cast<double>(DoaYawMapper::wrapAngle360(samples[0].raw_doa_deg));
        const double tgt0 =
            static_cast<double>(DoaYawMapper::wrapAngle180(samples[0].target_yaw_deg));
        zero_offset =
            DoaYawMapper::wrapAngle360(static_cast<float>(raw0 - static_cast<double>(sign) * tgt0));
    }

    double sum_sq = 0.0;
    double max_abs = 0.0;
    for (const auto& s : samples) {
        const float raw = DoaYawMapper::wrapAngle360(s.raw_doa_deg);
        const float pred = DoaYawMapper::wrapAngle180(sign * (raw - zero_offset));
        const float tgt = DoaYawMapper::wrapAngle180(s.target_yaw_deg);
        const double err = static_cast<double>(std::fabs(DoaYawMapper::wrapAngle180(pred - tgt)));
        sum_sq += err * err;
        max_abs = std::max(max_abs, err);
    }

    out_zero_offset_deg = zero_offset;
    out_rms_err_deg = static_cast<float>(std::sqrt(sum_sq / static_cast<double>(samples.size())));
    out_max_err_deg = static_cast<float>(max_abs);
    return true;
}

core::Status validateDoaConfig(const DoaYawConfig& cfg) {
    if (!std::isfinite(cfg.zero_offset_deg) || !std::isfinite(cfg.angle_sign) ||
        std::fabs(cfg.angle_sign) < 1e-6f) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA config zero_offset_deg or angle_sign is invalid");
    }
    if (!std::isfinite(cfg.min_yaw_deg) || !std::isfinite(cfg.max_yaw_deg) ||
        cfg.min_yaw_deg > cfg.max_yaw_deg) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA config min_yaw_deg/max_yaw_deg is invalid");
    }
    if (!std::isfinite(cfg.deadband_deg) || cfg.deadband_deg < 0.0f ||
        !std::isfinite(cfg.max_step_deg) || cfg.max_step_deg < 0.0f ||
        !std::isfinite(cfg.reject_rear_margin_deg) || cfg.reject_rear_margin_deg < 0.0f) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA config deadband/max_step/rear_margin must be non-negative");
    }
    if (!std::isfinite(cfg.max_yaw_speed_deg_per_sec) || cfg.max_yaw_speed_deg_per_sec <= 0.0f ||
        cfg.min_duration_ms < 200U || cfg.max_duration_ms < cfg.min_duration_ms) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA config speed/duration bounds are invalid");
    }
    if (!std::isfinite(cfg.pulses_per_deg) || std::fabs(cfg.pulses_per_deg) < 1e-6f ||
        cfg.id1_center_pulse < 0 || cfg.id1_center_pulse > 4095) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA config ID1 pulse mapping parameters are invalid");
    }
    return core::Status::Ok();
}

}  // namespace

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

core::Status DoaYawMapper::calibrateFromSamples(const std::vector<DoaCalibrationSample>& samples,
                                                float& out_zero_offset_deg,
                                                float& out_angle_sign,
                                                DoaCalibrationStats* out_stats,
                                                float fixed_sign) {
    if (samples.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA calibration requires at least 1 sample");
    }
    if (!std::isfinite(fixed_sign)) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "DOA calibration fixed_sign is non-finite");
    }
    for (const auto& s : samples) {
        if (!std::isfinite(s.raw_doa_deg) || !std::isfinite(s.target_yaw_deg)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Non-finite angle in DOA calibration sample");
        }
    }

    float best_sign = -1.0f;
    float best_zero = 0.0f;
    float best_rms = 0.0f;
    float best_max = 0.0f;

    if (fixed_sign > 0.0f) {
        best_sign = 1.0f;
        (void)fitForFixedSign(samples, best_sign, best_zero, best_rms, best_max);
    } else if (fixed_sign < 0.0f || samples.size() == 1U) {
        best_sign = -1.0f;
        (void)fitForFixedSign(samples, best_sign, best_zero, best_rms, best_max);
    } else {
        float neg_zero = 0.0f;
        float neg_rms = 0.0f;
        float neg_max = 0.0f;
        (void)fitForFixedSign(samples, -1.0f, neg_zero, neg_rms, neg_max);

        float pos_zero = 0.0f;
        float pos_rms = 0.0f;
        float pos_max = 0.0f;
        (void)fitForFixedSign(samples, 1.0f, pos_zero, pos_rms, pos_max);

        if (pos_rms + 1e-4f < neg_rms) {
            best_sign = 1.0f;
            best_zero = pos_zero;
            best_rms = pos_rms;
            best_max = pos_max;
        } else {
            best_sign = -1.0f;
            best_zero = neg_zero;
            best_rms = neg_rms;
            best_max = neg_max;
        }
    }

    out_zero_offset_deg = best_zero;
    out_angle_sign = best_sign;
    if (out_stats != nullptr) {
        out_stats->num_samples = samples.size();
        out_stats->zero_offset_deg = best_zero;
        out_stats->angle_sign = best_sign;
        out_stats->rms_error_deg = best_rms;
        out_stats->max_error_deg = best_max;
    }
    return core::Status::Ok();
}

std::string DoaYawMapper::serializeConfig(const DoaYawConfig& cfg,
                                          const std::vector<DoaCalibrationSample>& samples,
                                          const DoaCalibrationStats* stats) {
    const float norm_zero = wrapAngle360(cfg.zero_offset_deg);
    const float norm_sign = (cfg.angle_sign >= 0.0f) ? 1.0f : -1.0f;

    std::ostringstream oss;
    oss << "# Luma Linggou R1 6-Mic DOA Calibration Config\n";
    oss << "# Safety invariant: min_yaw_deg >= -115.0, max_yaw_deg <= 28.0 (+28deg=2366, wall=+30deg/2389)\n";
    oss << std::fixed << std::setprecision(2);
    if (stats != nullptr && stats->num_samples > 0U) {
        oss << "# samples=" << stats->num_samples << " rms_deg=" << stats->rms_error_deg
            << " max_deg=" << stats->max_error_deg << "\n";
    }
    oss << "zero_offset_deg " << norm_zero << "\n";
    oss << "angle_sign " << std::setprecision(1) << norm_sign << "\n";
    oss << "mount_mode "
        << (cfg.mount_mode == DoaMountMode::kRotatingArm ? "rotating" : "fixed") << "\n";
    oss << "min_yaw_deg " << cfg.min_yaw_deg << "\n";
    oss << "max_yaw_deg " << cfg.max_yaw_deg << "\n";
    oss << "deadband_deg " << cfg.deadband_deg << "\n";
    oss << "max_step_deg " << cfg.max_step_deg << "\n";
    oss << "out_of_range_policy "
        << (cfg.out_of_range_policy == DoaOutOfRangePolicy::kReject ? "reject" : "clamp") << "\n";
    oss << "reject_rear_margin_deg " << cfg.reject_rear_margin_deg << "\n";
    oss << "max_yaw_speed_deg_per_sec " << cfg.max_yaw_speed_deg_per_sec << "\n";
    oss << "min_duration_ms " << cfg.min_duration_ms << "\n";
    oss << "max_duration_ms " << cfg.max_duration_ms << "\n";
    oss << "id1_center_pulse " << cfg.id1_center_pulse << "\n";
    oss << "pulses_per_deg " << std::setprecision(4) << cfg.pulses_per_deg << "\n";
    if (!samples.empty()) {
        oss << "# Calibration samples: sample <raw_doa_deg> <target_yaw_deg>\n";
        oss << std::setprecision(2);
        for (const auto& s : samples) {
            oss << "sample " << wrapAngle360(s.raw_doa_deg) << " " << wrapAngle180(s.target_yaw_deg)
                << "\n";
        }
    }
    return oss.str();
}

core::Status DoaYawMapper::loadConfigFromText(const std::string& text,
                                              DoaYawConfig& out_cfg,
                                              std::vector<DoaCalibrationSample>* out_samples) {
    DoaYawConfig parsed{};
    std::vector<DoaCalibrationSample> parsed_samples;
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
        auto failLine = [&](const std::string& reason) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       reason + " at line " + std::to_string(line_no));
        };

        if (key == "zero_offset_deg") {
            if (!(ls >> parsed.zero_offset_deg)) return failLine("Malformed zero_offset_deg");
        } else if (key == "angle_sign") {
            if (!(ls >> parsed.angle_sign)) return failLine("Malformed angle_sign");
        } else if (key == "mount_mode") {
            std::string val;
            if (!(ls >> val)) return failLine("Malformed mount_mode");
            if (val == "fixed") {
                parsed.mount_mode = DoaMountMode::kFixedBase;
            } else if (val == "rotating") {
                parsed.mount_mode = DoaMountMode::kRotatingArm;
            } else {
                return failLine("Unknown mount_mode '" + val + "'");
            }
        } else if (key == "min_yaw_deg") {
            if (!(ls >> parsed.min_yaw_deg)) return failLine("Malformed min_yaw_deg");
        } else if (key == "max_yaw_deg") {
            if (!(ls >> parsed.max_yaw_deg)) return failLine("Malformed max_yaw_deg");
        } else if (key == "deadband_deg") {
            if (!(ls >> parsed.deadband_deg)) return failLine("Malformed deadband_deg");
        } else if (key == "max_step_deg") {
            if (!(ls >> parsed.max_step_deg)) return failLine("Malformed max_step_deg");
        } else if (key == "out_of_range_policy") {
            std::string val;
            if (!(ls >> val)) return failLine("Malformed out_of_range_policy");
            if (val == "clamp") {
                parsed.out_of_range_policy = DoaOutOfRangePolicy::kClamp;
            } else if (val == "reject") {
                parsed.out_of_range_policy = DoaOutOfRangePolicy::kReject;
            } else {
                return failLine("Unknown out_of_range_policy '" + val + "'");
            }
        } else if (key == "reject_rear_margin_deg") {
            if (!(ls >> parsed.reject_rear_margin_deg)) {
                return failLine("Malformed reject_rear_margin_deg");
            }
        } else if (key == "max_yaw_speed_deg_per_sec") {
            if (!(ls >> parsed.max_yaw_speed_deg_per_sec)) {
                return failLine("Malformed max_yaw_speed_deg_per_sec");
            }
        } else if (key == "min_duration_ms") {
            unsigned long v = 0;
            if (!(ls >> v) || v > 65535UL) return failLine("Malformed min_duration_ms");
            parsed.min_duration_ms = static_cast<uint16_t>(v);
        } else if (key == "max_duration_ms") {
            unsigned long v = 0;
            if (!(ls >> v) || v > 65535UL) return failLine("Malformed max_duration_ms");
            parsed.max_duration_ms = static_cast<uint16_t>(v);
        } else if (key == "id1_center_pulse") {
            int v = 0;
            if (!(ls >> v) || v < 0 || v > 4095) return failLine("Malformed id1_center_pulse");
            parsed.id1_center_pulse = static_cast<int16_t>(v);
        } else if (key == "pulses_per_deg") {
            if (!(ls >> parsed.pulses_per_deg)) return failLine("Malformed pulses_per_deg");
        } else if (key == "sample") {
            DoaCalibrationSample s{};
            if (!(ls >> s.raw_doa_deg >> s.target_yaw_deg) || !std::isfinite(s.raw_doa_deg) ||
                !std::isfinite(s.target_yaw_deg)) {
                return failLine("Malformed sample entry");
            }
            parsed_samples.push_back(s);
        } else {
            return failLine("Unknown DOA config key '" + key + "'");
        }
    }

    if (const auto vst = validateDoaConfig(parsed); !vst.ok()) {
        return vst;
    }
    parsed.zero_offset_deg = wrapAngle360(parsed.zero_offset_deg);
    parsed.angle_sign = (parsed.angle_sign >= 0.0f) ? 1.0f : -1.0f;

    out_cfg = parsed;
    if (out_samples != nullptr) {
        *out_samples = std::move(parsed_samples);
    }
    return core::Status::Ok();
}

core::Status DoaYawMapper::saveConfigToFile(const std::string& path,
                                            const DoaYawConfig& cfg,
                                            const std::vector<DoaCalibrationSample>& samples,
                                            const DoaCalibrationStats* stats) {
    if (const auto vst = validateDoaConfig(cfg); !vst.ok()) {
        return vst;
    }
    std::ofstream ofs(path, std::ios::out | std::ios::trunc);
    if (!ofs.is_open()) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "Failed to open DOA calibration file for write: " + path);
    }
    ofs << serializeConfig(cfg, samples, stats);
    if (!ofs.good()) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "Failed while writing DOA calibration file: " + path);
    }
    return core::Status::Ok();
}

core::Status DoaYawMapper::loadConfigFromFile(const std::string& path,
                                              DoaYawConfig& out_cfg,
                                              std::vector<DoaCalibrationSample>* out_samples) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return core::Status::Error(core::ErrorCode::kNotFound,
                                   "Failed to open DOA calibration file: " + path);
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return loadConfigFromText(oss.str(), out_cfg, out_samples);
}

}  // namespace luma::algo
