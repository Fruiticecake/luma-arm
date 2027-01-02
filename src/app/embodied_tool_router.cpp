#include "luma/app/embodied_tool_router.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <sstream>
#include <utility>

namespace luma::app {

namespace {

bool extractJsonString(const std::string& json, const std::string& key, std::string& out) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) {
        return false;
    }
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) {
        return false;
    }
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {
        ++pos;
    }
    if (pos >= json.size() || json[pos] != '"') {
        return false;
    }
    ++pos;
    std::size_t end = json.find('"', pos);
    if (end == std::string::npos) {
        return false;
    }
    out = json.substr(pos, end - pos);
    return true;
}

bool extractJsonNumber(const std::string& json, const std::string& key, double& out) {
    const std::string needle = "\"" + key + "\"";
    std::size_t pos = json.find(needle);
    if (pos == std::string::npos) {
        return false;
    }
    pos = json.find(':', pos + needle.size());
    if (pos == std::string::npos) {
        return false;
    }
    ++pos;
    while (pos < json.size() && std::isspace(static_cast<unsigned char>(json[pos]))) {
        ++pos;
    }
    if (pos >= json.size()) {
        return false;
    }
    char* end_ptr = nullptr;
    const double val = std::strtod(json.c_str() + pos, &end_ptr);
    if (end_ptr == json.c_str() + pos || !std::isfinite(val)) {
        return false;
    }
    out = val;
    return true;
}

bool isAllowedGesture(const std::string& g) {
    return g == "look_at_speaker" || g == "lamp_breathe" || g == "lamp_set" ||
           g == "double_nod" || g == "sleep_park";
}

bool isAllowedSkill(const std::string& s) {
    return s == "tidy_desk" || s == "reading_assist" || s == "home" || s == "stop";
}

uint8_t clampLightPct(double raw) noexcept {
    if (!std::isfinite(raw)) {
        return 0;
    }
    const double clamped = std::max(0.0, std::min(100.0, raw));
    return static_cast<uint8_t>(std::lround(clamped));
}

}  // namespace

EmbodiedToolRouter::EmbodiedToolRouter(core::ITransportBridge& bridge,
                                       const safety::SafetyGuard& safety_guard,
                                       EmbodiedToolCallbacks callbacks,
                                       EmbodiedToolRouterConfig cfg)
    : bridge_(bridge),
      safety_guard_(safety_guard),
      callbacks_(std::move(callbacks)),
      cfg_(cfg) {}

core::Status EmbodiedToolRouter::registerAll() {
    bridge_.setSafetyValidator(
        [this](const core::ToolQueryRequest& req) { return validateRequestSafety(req); });

    core::Status st = bridge_.registerQueryable(
        EmbodiedToolKeys::kExpressState,
        [this](const core::ToolQueryRequest& req) { return handleExpressState(req); });
    if (!st.ok()) return st;

    st = bridge_.registerQueryable(
        EmbodiedToolKeys::kSnapCamera,
        [this](const core::ToolQueryRequest& req) { return handleSnapCamera(req); });
    if (!st.ok()) return st;

    st = bridge_.registerQueryable(
        EmbodiedToolKeys::kSpotlightPoint,
        [this](const core::ToolQueryRequest& req) { return handleSpotlightPoint(req); });
    if (!st.ok()) return st;

    st = bridge_.registerQueryable(
        EmbodiedToolKeys::kRunSkill,
        [this](const core::ToolQueryRequest& req) { return handleRunSkill(req); });
    return st;
}

bool EmbodiedToolRouter::isHoldingObject() const noexcept {
    return callbacks_.is_holding_object ? callbacks_.is_holding_object() : false;
}

core::Status EmbodiedToolRouter::validateRequestSafety(const core::ToolQueryRequest& req) const {
    if (req.key_expr == EmbodiedToolKeys::kSpotlightPoint) {
        double x = 200.0;
        double y = 0.0;
        double z = cfg_.default_spotlight_z_mm;
        if (!extractJsonNumber(req.args_json, "x_mm", x) ||
            !extractJsonNumber(req.args_json, "y_mm", y)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "spotlight_point requires numeric x_mm and y_mm");
        }
        (void)extractJsonNumber(req.args_json, "z_mm", z);

        core::ArmPose pose{};
        pose.x_mm = static_cast<float>(x);
        pose.y_mm = static_cast<float>(y);
        pose.z_mm = static_cast<float>(z);
        pose.pitch_deg = -45.0f;
        pose.roll_deg = 0.0f;
        pose.claw_deg = -50.0f;
        const core::Status pst =
            safety_guard_.validatePose(pose, cfg_.default_move_duration_ms);
        if (!pst.ok()) {
            return pst;
        }
    }

    if (req.key_expr == EmbodiedToolKeys::kExpressState) {
        double yaw_deg = 0.0;
        if (extractJsonNumber(req.args_json, "yaw_deg", yaw_deg)) {
            const auto& lim = safety_guard_.limits();
            if (yaw_deg < lim.id1_min_deg || yaw_deg > lim.id1_max_deg) {
                return core::Status::Error(core::ErrorCode::kSafetyViolation,
                                           "express_state yaw_deg exceeds safety fence");
            }
        }
    }

    return core::Status::Ok();
}

core::ToolQueryResponse EmbodiedToolRouter::handleExpressState(const core::ToolQueryRequest& req) {
    std::string gesture;
    if (!extractJsonString(req.args_json, "gesture", gesture) || !isAllowedGesture(gesture)) {
        return core::ToolQueryResponse{core::ErrorCode::kInvalidArg, false,
                                       "Invalid or missing gesture", ""};
    }

    // Hard holding-object lock: refuse gestures while carrying an object.
    if (isHoldingObject()) {
        return core::ToolQueryResponse{core::ErrorCode::kBusy, false,
                                       "Holding object lock active: express_state rejected", ""};
    }

    double light_raw = 0.0;
    const bool has_light = extractJsonNumber(req.args_json, "light_pct", light_raw);
    const uint8_t light_pct = has_light ? clampLightPct(light_raw) : 0U;

    double yaw_raw = 0.0;
    const bool has_yaw = extractJsonNumber(req.args_json, "yaw_deg", yaw_raw);
    const float yaw_deg = has_yaw ? static_cast<float>(yaw_raw) : 0.0f;

    if (callbacks_.on_express_state_ex) {
        const core::Status st = callbacks_.on_express_state_ex(gesture, light_pct, has_yaw, yaw_deg);
        if (!st.ok()) {
            return core::ToolQueryResponse{st.code, false, st.message, ""};
        }
    } else if (callbacks_.on_express_state) {
        const core::Status st = callbacks_.on_express_state(gesture, light_pct);
        if (!st.ok()) {
            return core::ToolQueryResponse{st.code, false, st.message, ""};
        }
    }

    // Explicit sleep_park cancels any active spotlight lease.
    if (gesture == "sleep_park") {
        std::lock_guard<std::mutex> lock(mu_);
        lease_.active = false;
    }

    std::ostringstream oss;
    oss << "{\"ok\":true,\"gesture\":\"" << gesture << "\",\"light_pct\":"
        << static_cast<unsigned>(light_pct) << "}";
    return core::ToolQueryResponse{core::ErrorCode::kOk, false, "ok", oss.str()};
}

core::ToolQueryResponse EmbodiedToolRouter::handleSnapCamera(const core::ToolQueryRequest& req) {
    std::string camera = "global";
    (void)extractJsonString(req.args_json, "camera", camera);
    if (camera != "global" && camera != "wrist") {
        return core::ToolQueryResponse{core::ErrorCode::kInvalidArg, false,
                                       "camera must be \"global\" or \"wrist\"", ""};
    }

    std::string b64;
    if (callbacks_.on_snap_camera) {
        b64 = callbacks_.on_snap_camera(camera);
    }

    std::ostringstream oss;
    oss << "{\"ok\":true,\"camera\":\"" << camera << "\",\"has_image\":"
        << (b64.empty() ? "false" : "true") << ",\"jpeg_b64\":\"" << b64 << "\"}";
    return core::ToolQueryResponse{core::ErrorCode::kOk, false, "ok", oss.str()};
}

core::ToolQueryResponse EmbodiedToolRouter::handleSpotlightPoint(
    const core::ToolQueryRequest& req) {
    // Hard holding-object lock: refuse spotlight moves while carrying an object.
    if (isHoldingObject()) {
        return core::ToolQueryResponse{core::ErrorCode::kBusy, false,
                                       "Holding object lock active: spotlight_point rejected", ""};
    }

    double x = 0.0;
    double y = 0.0;
    double z = cfg_.default_spotlight_z_mm;
    double light_raw = 85.0;
    double ttl_raw = static_cast<double>(cfg_.default_spotlight_ttl_ms);

    if (!extractJsonNumber(req.args_json, "x_mm", x) ||
        !extractJsonNumber(req.args_json, "y_mm", y)) {
        return core::ToolQueryResponse{core::ErrorCode::kInvalidArg, false,
                                       "Missing numeric x_mm/y_mm", ""};
    }
    (void)extractJsonNumber(req.args_json, "z_mm", z);
    (void)extractJsonNumber(req.args_json, "light_pct", light_raw);
    (void)extractJsonNumber(req.args_json, "ttl_ms", ttl_raw);

    const uint8_t light_pct = clampLightPct(light_raw);
    const uint32_t ttl_ms = static_cast<uint32_t>(
        std::max(100.0, std::min(static_cast<double>(cfg_.max_spotlight_ttl_ms), ttl_raw)));

    if (callbacks_.on_spotlight_point) {
        const core::Status st = callbacks_.on_spotlight_point(
            static_cast<float>(x), static_cast<float>(y), static_cast<float>(z), light_pct, ttl_ms);
        if (!st.ok()) {
            return core::ToolQueryResponse{st.code, false, st.message, ""};
        }
    }

    // Guard against cross-machine wall-clock Unix epoch ms (> 1e12, post-2001)
    // leaking into board-local monotonic SteadyMs lease deadlines while keeping
    // deterministic small monotonic timestamps in offline unit tests intact.
    constexpr core::SteadyMs kUnixEpochMsThreshold = 1000000000000LL;
    const core::SteadyMs now_ms =
        (req.issued_ms > 0 && req.issued_ms < kUnixEpochMsThreshold) ? req.issued_ms
                                                                     : core::steadyNowMs();
    {
        std::lock_guard<std::mutex> lock(mu_);
        lease_.active = true;
        lease_.x_mm = static_cast<float>(x);
        lease_.y_mm = static_cast<float>(y);
        lease_.z_mm = static_cast<float>(z);
        lease_.light_pct = light_pct;
        lease_.expires_at_ms = now_ms + static_cast<core::SteadyMs>(ttl_ms);
    }

    std::ostringstream oss;
    oss << "{\"ok\":true,\"x_mm\":" << x << ",\"y_mm\":" << y << ",\"z_mm\":" << z
        << ",\"light_pct\":" << static_cast<unsigned>(light_pct) << ",\"ttl_ms\":" << ttl_ms << "}";
    return core::ToolQueryResponse{core::ErrorCode::kOk, false, "ok", oss.str()};
}

core::ToolQueryResponse EmbodiedToolRouter::handleRunSkill(const core::ToolQueryRequest& req) {
    std::string skill;
    if (!extractJsonString(req.args_json, "skill", skill) || !isAllowedSkill(skill)) {
        return core::ToolQueryResponse{core::ErrorCode::kInvalidArg, false,
                                       "Invalid or missing skill name", ""};
    }

    // Emergency stop ALWAYS bypasses holding-object lock; both stop and home cancel any active spotlight lease.
    if (skill == "stop" || skill == "home") {
        std::lock_guard<std::mutex> lock(mu_);
        lease_.active = false;
    }

    if (callbacks_.on_run_skill) {
        const core::Status st = callbacks_.on_run_skill(skill);
        if (!st.ok()) {
            return core::ToolQueryResponse{st.code, false, st.message, ""};
        }
    }

    std::ostringstream oss;
    oss << "{\"accepted\":true,\"skill\":\"" << skill << "\"}";
    return core::ToolQueryResponse{core::ErrorCode::kOk, false, "ok", oss.str()};
}

bool EmbodiedToolRouter::tick(core::SteadyMs now_ms) {
    bool expired = false;
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (lease_.active && now_ms >= lease_.expires_at_ms) {
            lease_.active = false;
            expired = true;
        }
    }
    if (expired && callbacks_.on_spotlight_release) {
        callbacks_.on_spotlight_release();
    }
    return expired;
}

SpotlightLeaseState EmbodiedToolRouter::spotlightLease() const {
    std::lock_guard<std::mutex> lock(mu_);
    return lease_;
}

void EmbodiedToolRouter::cancelSpotlightLease() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    lease_.active = false;
}

}  // namespace luma::app
