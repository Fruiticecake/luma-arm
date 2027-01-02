#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "luma/algo/homography_mapper.hpp"
#include "luma/core/transport_bridge.hpp"
#include "luma/core/types.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/sim/sim_desk_world.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/reading_assist_skill.hpp"
#include "luma/skills/skill_registry.hpp"

namespace luma::app {

struct V4BridgeActuatorCallbacks {
    // Executes a single SkillCmdMsg on hardware/sim and returns resulting 0x0B actual ArmPose.
    std::function<core::Status(const core::SkillCmdMsg& cmd,
                               core::SteadyMs now_ms,
                               core::ArmPose& out_actual_pose)>
        execute_skill_cmd;

    // Queries current live 6-DOF ArmPose (including 0x0B claw_deg readback).
    std::function<core::ArmPose(core::SteadyMs now_ms)> query_arm_pose;

    // Queries global overhead DeskObjectsMsg (for PickPlaceSkill kScanningGlobal & kVerifyingPlace).
    std::function<std::optional<core::DeskObjectsMsg>(core::SteadyMs now_ms, uint32_t seq)>
        query_desk_objects;

    // Queries wrist-eye IBVS target offset (for PickPlaceSkill kAligningWrist).
    std::function<std::optional<core::BookOffsetMsg>(
        core::SteadyMs now_ms, uint32_t seq, const std::string& expected_label)>
        query_wrist_offset;

    // Optional external SceneStateMsg provider for ReadingAssistSkill.
    std::function<std::optional<core::SceneStateMsg>(core::SteadyMs now_ms)> query_scene_state;

    // Optional VLM confirmation resolver for ReadingAssistSkill (defaults to kConfirmReading on explicit RPC).
    std::function<skills::VlmConfirmResult(const skills::VlmConfirmRequest& req,
                                           core::SteadyMs now_ms)>
        resolve_vlm_confirm;

    // Invoked on emergency stop WHILE holding an object: must halt motion, turn off lamp,
    // keep servo torque enabled, and preserve hold_pose.claw_deg so the object never drops.
    std::function<core::Status(const core::ArmPose& hold_pose, core::SteadyMs now_ms)>
        on_holding_estop;

    // Invoked on emergency stop or home while NOT holding an object: turns off lamp & parks safely.
    std::function<core::Status(core::SteadyMs now_ms)> on_idle_park;

    // Optional telemetry sink (e.g. ITransportBridge::publishTelemetry).
    std::function<void(const std::string& key_expr,
                       const std::string& payload_json,
                       core::SteadyMs now_ms)>
        publish_telemetry;
};

struct V4BridgeSkillRuntimeConfig {
    skills::SkillRegistryConfig registry_cfg{};
    skills::PickPlaceConfig pick_place_cfg{};
    skills::ReadingAssistConfig reading_cfg{};
    algo::HomographyMapper homography{};

    int64_t global_detect_interval_ms = 220;
    int64_t synth_reading_scene_interval_ms = 900;
    float claw_release_threshold_deg = -20.0f;

    static void populateForSimWorld(const sim::SimDeskWorld& world,
                                    V4BridgeSkillRuntimeConfig& out_cfg);
    static V4BridgeSkillRuntimeConfig makeForSimWorld(const sim::SimDeskWorld& world);
};

struct V4BridgeSkillSnapshot {
    std::string active_skill;
    std::string skill_state;
    bool has_active_skill = false;
    bool is_holding_object = false;
    bool in_safety_fault = false;
    uint64_t registry_epoch = 1;
    core::ArmPose last_pose{};
    float preserved_claw_deg = -50.0f;
    skills::PickPlaceStats pick_stats{};
    skills::ReadingState reading_state = skills::ReadingState::kIdle;
};

// ============================================================================
// V4BridgeSkillRuntime: Modular SkillRegistry Controller for luma_v4_bridge (F05 / #40)
//
// Responsibilities:
//   1. Owns and drives a real luma::skills::SkillRegistry wired with PickPlaceSkill
//      ("tidy_desk" -> "pick_place") and ReadingAssistSkill ("reading_assist"),
//      plus extensible plugin registration via registerSkill().
//   2. Exposes lock-free isHoldingObject() bound to EmbodiedToolRouter so any
//      express_state (e.g. double_nod) or spotlight_point preemption attempt while
//      carrying an object is deterministically rejected with ErrorCode::kBusy.
//   3. Enforces claw-preserving holding emergency stop: when stop / emergencyStop
//      fires while holding an object, queued trajectory commands are purged immediately
//      and the gripper holds its current pose & closed claw_deg without releasing!
//   4. Streams real-time state transitions (luma/v3/telemetry/skill_state) and
//      contract-compliant domain events (luma/v3/telemetry/skill_event).
// ============================================================================
class V4BridgeSkillRuntime final {
public:
    V4BridgeSkillRuntime(const safety::SafetyGuard& safety_guard,
                         V4BridgeSkillRuntimeConfig cfg = {},
                         std::shared_ptr<sim::SimDeskWorld> sim_world = nullptr,
                         V4BridgeActuatorCallbacks callbacks = {});

    V4BridgeSkillRuntime(const V4BridgeSkillRuntime&) = delete;
    V4BridgeSkillRuntime& operator=(const V4BridgeSkillRuntime&) = delete;

    // Register an additional pluggable ISkill into the underlying SkillRegistry.
    core::Status registerSkill(std::unique_ptr<skills::ISkill> skill);

    // Bind an ITransportBridge to automatically publish skill_event & skill_state telemetry.
    void bindTransportBridge(core::ITransportBridge& bridge);

    // Synchronize HomographyMapper and DropZoneSlots from an attached SimDeskWorld.
    void syncFromSimWorld();

    std::size_t registeredSkillCount() const;

    // O(1) lock-free query safe to call from EmbodiedToolRouter on any RPC thread.
    bool isHoldingObject() const noexcept {
        return holding_atomic_.load(std::memory_order_acquire);
    }

    V4BridgeSkillSnapshot snapshot() const;
    std::string activeSkillName() const;
    std::string activeSkillStateName() const;

    // Entry point for EmbodiedToolRouter run_skill("tidy_desk" | "reading_assist" | "home" | "stop").
    core::Status runSkill(const std::string& skill_name, core::SteadyMs now_ms = 0);

    // Claw-preserving emergency stop (callable by run_skill("stop") and board-local KWS "停下来").
    core::Status emergencyStop(const char* reason_tag = "emergency_stop",
                               core::SteadyMs now_ms = 0);

    // Advances the active skill state machine by one non-blocking control step.
    // Returns true if any command, perception update, or state transition occurred.
    bool step(core::SteadyMs now_ms = 0);

    // Explicit operator handover release after a holding emergency stop once object is secured.
    core::Status releaseHeldObjectAfterHandover(core::SteadyMs now_ms = 0);

    // Feed external scene / safety events when available.
    void pushSceneState(const core::SceneStateMsg& scene);
    void pushSafetyEvent(const core::SafetyEventMsg& safety_ev);

private:
    struct OutgoingTelemetry {
        std::string key_expr;
        std::string json;
        core::SteadyMs timestamp_ms = 0;
    };

    static core::SteadyMs resolveNowMs(core::SteadyMs now_ms) noexcept;

    core::ArmPose queryPoseLocked(core::SteadyMs now_ms) const;
    core::Status executeCmdLocked(const core::SkillCmdMsg& cmd,
                                  core::SteadyMs now_ms,
                                  core::ArmPose& out_actual_pose);
    void updateHoldingStateLocked(const core::SkillCmdMsg* executed_cmd,
                                  const core::ArmPose& actual_pose,
                                  core::SteadyMs now_ms,
                                  std::vector<OutgoingTelemetry>& out_telemetry);
    void ingestStepOutputLocked(skills::SkillStepOutput& step_out,
                                core::SteadyMs now_ms,
                                std::vector<OutgoingTelemetry>& out_telemetry);
    void maybeRecordStateTelemetryLocked(core::SteadyMs now_ms,
                                         const std::string& reason,
                                         std::vector<OutgoingTelemetry>& out_telemetry);
    void flushTelemetryUnlocked(const std::vector<OutgoingTelemetry>& batch) const;

    const safety::SafetyGuard& safety_guard_;
    V4BridgeSkillRuntimeConfig cfg_;
    std::shared_ptr<sim::SimDeskWorld> sim_world_;
    V4BridgeActuatorCallbacks callbacks_;

    mutable std::mutex mu_;
    skills::SkillRegistry registry_;
    skills::PickPlaceSkill* pick_skill_ = nullptr;
    skills::ReadingAssistSkill* reading_skill_ = nullptr;

    std::deque<core::SkillCmdMsg> pending_cmds_;
    std::optional<skills::VlmConfirmRequest> pending_vlm_;

    std::atomic<bool> holding_atomic_{false};
    bool latched_holding_ = false;
    float latched_closed_claw_deg_ = -10.0f;
    std::string latched_held_label_;
    core::ArmPose last_pose_{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -50.0f};

    bool explicit_reading_requested_ = false;
    bool has_external_scene_ = false;
    core::SteadyMs reading_illuminated_since_ms_ = 0;
    core::SteadyMs last_global_detect_ms_ = 0;
    core::SteadyMs last_synth_scene_ms_ = 0;
    uint32_t vision_seq_ = 0;

    std::string last_reported_skill_;
    std::string last_reported_state_ = "kIdle";
};

}  // namespace luma::app
