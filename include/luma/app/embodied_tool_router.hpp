#pragma once

#include <cstdint>
#include <functional>
#include <mutex>
#include <string>

#include "luma/core/transport_bridge.hpp"
#include "luma/core/types.hpp"
#include "luma/safety/safety_guard.hpp"

namespace luma::app {

// ============================================================================
// V4 Three-Layer Controlled Embodied Tool Router (Issue #26)
//
// Exposes strictly bounded Queryable tools on ITransportBridge:
//   Layer 1: luma/v3/agent/tool/express_state   (look_at_speaker, lamp_breathe,
//                                                lamp_set, double_nod, sleep_park)
//   Layer 2: luma/v3/agent/tool/snap_camera     (global | wrist, zero-copy SHM callback)
//            luma/v3/agent/tool/spotlight_point (x_mm, y_mm, light_pct, ttl_ms lease)
//   Layer 3: luma/v3/agent/tool/run_skill       (tidy_desk, reading_assist, home, stop)
//
// Hard Safety Invariants:
//   1. SafetyGuard validates every spatial pose (`Z >= 60mm`, yaw `[-115°, +28°]`, reach)
//      in setSafetyValidator() BEFORE handlers execute.
//   2. Holding-Object Lock: when holding_object_fn() returns true (e.g. PickPlaceSkill
//      carrying a bottle), express_state and spotlight_point are rejected with kBusy;
//      run_skill("stop") is ALWAYS permitted.
//   3. Spotlight Lease: spotlight_point binds a monotonic ttl_ms expiry; tick(now_ms)
//      automatically emits release/park when the lease expires.
// ============================================================================
struct EmbodiedToolKeys {
    static constexpr const char* kExpressState = "luma/v3/agent/tool/express_state";
    static constexpr const char* kSnapCamera = "luma/v3/agent/tool/snap_camera";
    static constexpr const char* kSpotlightPoint = "luma/v3/agent/tool/spotlight_point";
    static constexpr const char* kRunSkill = "luma/v3/agent/tool/run_skill";
};

struct SpotlightLeaseState {
    bool active = false;
    float x_mm = 0.0f;
    float y_mm = 0.0f;
    float z_mm = 0.0f;
    uint8_t light_pct = 0;
    core::SteadyMs expires_at_ms = 0;
};

struct EmbodiedToolCallbacks {
    std::function<bool()> is_holding_object;
    std::function<core::Status(const std::string& gesture, uint8_t light_pct)> on_express_state;
    std::function<core::Status(const std::string& gesture, uint8_t light_pct, bool has_yaw, float yaw_deg)>
        on_express_state_ex;
    std::function<std::string(const std::string& camera)> on_snap_camera;
    std::function<core::Status(float x_mm, float y_mm, float z_mm, uint8_t light_pct, uint32_t ttl_ms)> on_spotlight_point;
    std::function<void()> on_spotlight_release;
    std::function<core::Status(const std::string& skill)> on_run_skill;
};

struct EmbodiedToolRouterConfig {
    float default_spotlight_z_mm = 180.0f;
    uint16_t default_move_duration_ms = 800;
    uint32_t default_spotlight_ttl_ms = 8000;
    uint32_t max_spotlight_ttl_ms = 30000;
};

class EmbodiedToolRouter final {
public:
    EmbodiedToolRouter(core::ITransportBridge& bridge,
                       const safety::SafetyGuard& safety_guard,
                       EmbodiedToolCallbacks callbacks = {},
                       EmbodiedToolRouterConfig cfg = {});

    core::Status registerAll();

    // Checks active spotlight_point ttl_ms lease; invokes on_spotlight_release on expiry.
    // Returns true if a lease expired during this tick.
    bool tick(core::SteadyMs now_ms);

    // Immediately cancels any active spotlight lease (used by board-local offline emergency stop).
    void cancelSpotlightLease() noexcept;

    SpotlightLeaseState spotlightLease() const;

private:
    core::Status validateRequestSafety(const core::ToolQueryRequest& req) const;
    bool isHoldingObject() const noexcept;

    core::ToolQueryResponse handleExpressState(const core::ToolQueryRequest& req);
    core::ToolQueryResponse handleSnapCamera(const core::ToolQueryRequest& req);
    core::ToolQueryResponse handleSpotlightPoint(const core::ToolQueryRequest& req);
    core::ToolQueryResponse handleRunSkill(const core::ToolQueryRequest& req);

    core::ITransportBridge& bridge_;
    const safety::SafetyGuard& safety_guard_;
    EmbodiedToolCallbacks callbacks_;
    EmbodiedToolRouterConfig cfg_;

    mutable std::mutex mu_;
    SpotlightLeaseState lease_{};
};

}  // namespace luma::app
