#include "luma/app/v4_bridge_skill_runtime.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <utility>

#include "luma/core/tcp_json_bridge.hpp"

namespace luma::app {

namespace {

constexpr const char* kSkillEventKey = "luma/v3/telemetry/skill_event";
constexpr const char* kSkillStateKey = "luma/v3/telemetry/skill_state";

core::SceneStateMsg makeSyntheticDarkReadingScene(core::SteadyMs now_ms) noexcept {
    core::SceneStateMsg scene{};
    scene.timestamp_ms = now_ms;
    scene.ambient_lux = 18.0f;
    scene.person_head_3d = core::Point3f{200.0f, -180.0f, 380.0f, 1U};
    scene.book_center_3d = core::Point3f{190.0f, 0.0f, 0.0f, 1U};
    scene.phone_center_3d = core::Point3f{0.0f, 0.0f, 0.0f, 0U};
    scene.has_person = 1U;
    scene.has_book = 1U;
    scene.has_phone = 0U;
    scene.reading_debounced = 1U;
    scene.camera_id = 0U;
    return scene;
}

std::string buildHoldingEventJson(core::SteadyMs ts_ms, bool holding, const std::string& label) {
    std::ostringstream oss;
    oss << "{\"kind\":\"holding_object\",\"timestamp_ms\":" << ts_ms
        << ",\"holding\":" << (holding ? "true" : "false");
    if (!label.empty()) {
        oss << ",\"label\":\"" << core::TcpJsonBridge::escapeJsonString(label) << "\"";
    }
    oss << "}";
    return oss.str();
}

std::string buildTidyDeskEventJson(core::SteadyMs ts_ms,
                                   uint32_t items_moved,
                                   const char* status,
                                   const std::string& detail) {
    std::ostringstream oss;
    oss << "{\"kind\":\"tidy_desk\",\"timestamp_ms\":" << ts_ms
        << ",\"items_moved\":" << items_moved
        << ",\"status\":\"" << status << "\"";
    if (!detail.empty()) {
        oss << ",\"detail\":\"" << core::TcpJsonBridge::escapeJsonString(detail) << "\"";
    }
    oss << "}";
    return oss.str();
}

std::string buildReadingSessionEventJson(core::SteadyMs ts_ms,
                                         int64_t duration_ms,
                                         float ambient_lux,
                                         const std::string& detail) {
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1);
    oss << "{\"kind\":\"reading_session\",\"timestamp_ms\":" << ts_ms
        << ",\"duration_ms\":" << std::max<int64_t>(0, duration_ms)
        << ",\"ambient_lux\":" << ambient_lux;
    if (!detail.empty()) {
        oss << ",\"detail\":\"" << core::TcpJsonBridge::escapeJsonString(detail) << "\"";
    }
    oss << "}";
    return oss.str();
}

}  // namespace

void V4BridgeSkillRuntimeConfig::populateForSimWorld(const sim::SimDeskWorld& world,
                                                     V4BridgeSkillRuntimeConfig& cfg) {
    cfg.homography = world.homography();
    cfg.pick_place_cfg.target_labels = {
        "bottle_orange", "bottle_blue", "bottle", "cup", "mouse", "remote",
    };
    cfg.pick_place_cfg.enable_claw_closed_loop = true;
    cfg.pick_place_cfg.enable_place_verification = true;
    cfg.pick_place_cfg.verify_park_at_scan_pose = true;
    cfg.pick_place_cfg.verify_tol_mm = 38.0f;
    cfg.pick_place_cfg.enable_toppled_bottle_skip = true;
    cfg.pick_place_cfg.toppled_min_aspect_ratio = 1.85f;
    cfg.pick_place_cfg.enable_obstacle_corridor = true;
    cfg.pick_place_cfg.enable_open_claw_precheck = true;
    cfg.pick_place_cfg.align_stable_frames = 2;
    cfg.pick_place_cfg.align_step_interval_ms = 40;
    cfg.pick_place_cfg.scan_timeout_ms = 1000;

    const auto sim_slots = world.dropSlots();
    if (!sim_slots.empty()) {
        cfg.pick_place_cfg.drop_slots.clear();
        for (const auto& s : sim_slots) {
            skills::DropZoneSlot ds{};
            ds.name = s.name;
            ds.preferred_label = s.preferred_label;
            ds.x_mm = s.x_mm;
            ds.y_mm = s.y_mm;
            ds.place_z_mm = 110.0f;
            // Keep exclusion radius tight enough (< 27mm initial blue offset) so un-tidied bottles
            // outside slot centers are picked while post-place (< 5mm error) commits cleanly.
            ds.exclusion_radius_mm = std::min(s.radius_mm, 22.0f);
            cfg.pick_place_cfg.drop_slots.push_back(std::move(ds));
        }
    }

    cfg.reading_cfg.treat_missing_lux_as_dark = true;
    cfg.reading_cfg.default_light_percent = 75U;
}

V4BridgeSkillRuntimeConfig V4BridgeSkillRuntimeConfig::makeForSimWorld(
    const sim::SimDeskWorld& world) {
    V4BridgeSkillRuntimeConfig cfg{};
    populateForSimWorld(world, cfg);
    return cfg;
}

V4BridgeSkillRuntime::V4BridgeSkillRuntime(const safety::SafetyGuard& safety_guard,
                                           V4BridgeSkillRuntimeConfig cfg,
                                           std::shared_ptr<sim::SimDeskWorld> sim_world,
                                           V4BridgeActuatorCallbacks callbacks)
    : safety_guard_(safety_guard),
      cfg_(std::move(cfg)),
      sim_world_(std::move(sim_world)),
      callbacks_(std::move(callbacks)),
      registry_(cfg_.registry_cfg) {
    if (sim_world_ && !cfg_.homography.isValid()) {
        cfg_.homography = sim_world_->homography();
    }

    auto reading = std::make_unique<skills::ReadingAssistSkill>(safety_guard_, cfg_.reading_cfg);
    reading_skill_ = reading.get();
    (void)registry_.registerSkill(std::move(reading));

    auto pick = std::make_unique<skills::PickPlaceSkill>(safety_guard_, cfg_.homography,
                                                         cfg_.pick_place_cfg);
    pick_skill_ = pick.get();
    (void)registry_.registerSkill(std::move(pick));

    if (sim_world_) {
        last_pose_ = sim_world_->armState().gripper_pose;
    }
    registry_.syncArmPose(last_pose_);
}

core::SteadyMs V4BridgeSkillRuntime::resolveNowMs(core::SteadyMs now_ms) noexcept {
    return (now_ms > 0) ? now_ms : core::steadyNowMs();
}

core::Status V4BridgeSkillRuntime::registerSkill(std::unique_ptr<skills::ISkill> skill) {
    std::lock_guard<std::mutex> lock(mu_);
    return registry_.registerSkill(std::move(skill));
}

void V4BridgeSkillRuntime::bindTransportBridge(core::ITransportBridge& bridge) {
    std::lock_guard<std::mutex> lock(mu_);
    callbacks_.publish_telemetry = [&bridge](const std::string& key_expr,
                                             const std::string& payload_json,
                                             core::SteadyMs now_ms) {
        core::TelemetryEnvelope env{};
        env.key_expr = key_expr;
        env.qos = (key_expr == kSkillEventKey) ? core::TransportQos::kBlockRealtime
                                               : core::TransportQos::kDropTelemetry;
        env.timestamp_ms = now_ms;
        env.payload.assign(payload_json.begin(), payload_json.end());
        (void)bridge.publishTelemetry(env);
    };
}

void V4BridgeSkillRuntime::syncFromSimWorld() {
    if (!sim_world_) {
        return;
    }
    std::lock_guard<std::mutex> lock(mu_);
    cfg_.homography = sim_world_->homography();
    if (pick_skill_ != nullptr) {
        pick_skill_->setHomography(cfg_.homography);
        last_pose_ = sim_world_->armState().gripper_pose;
        pick_skill_->setCurrentPose(last_pose_);
    }
}

std::size_t V4BridgeSkillRuntime::registeredSkillCount() const {
    std::lock_guard<std::mutex> lock(mu_);
    return registry_.skillCount();
}

V4BridgeSkillSnapshot V4BridgeSkillRuntime::snapshot() const {
    std::lock_guard<std::mutex> lock(mu_);
    V4BridgeSkillSnapshot snap{};
    snap.active_skill = registry_.activeSkillName();
    snap.skill_state = registry_.activeSkillStateName();
    snap.has_active_skill = registry_.hasActiveSkill();
    snap.is_holding_object = holding_atomic_.load(std::memory_order_acquire);
    snap.in_safety_fault = registry_.inSafetyFault();
    snap.registry_epoch = registry_.currentEpoch();
    snap.last_pose = last_pose_;
    snap.preserved_claw_deg = latched_closed_claw_deg_;
    if (pick_skill_ != nullptr) {
        snap.pick_stats = pick_skill_->stats();
    }
    if (reading_skill_ != nullptr) {
        snap.reading_state = reading_skill_->readingState();
    }
    return snap;
}

std::string V4BridgeSkillRuntime::activeSkillName() const {
    std::lock_guard<std::mutex> lock(mu_);
    return registry_.activeSkillName();
}

std::string V4BridgeSkillRuntime::activeSkillStateName() const {
    std::lock_guard<std::mutex> lock(mu_);
    return registry_.activeSkillStateName();
}

core::ArmPose V4BridgeSkillRuntime::queryPoseLocked(core::SteadyMs now_ms) const {
    if (callbacks_.query_arm_pose) {
        return callbacks_.query_arm_pose(now_ms);
    }
    if (sim_world_) {
        return sim_world_->armState(now_ms).gripper_pose;
    }
    return last_pose_;
}

core::Status V4BridgeSkillRuntime::executeCmdLocked(const core::SkillCmdMsg& cmd,
                                                    core::SteadyMs now_ms,
                                                    core::ArmPose& out_actual_pose) {
    if (callbacks_.execute_skill_cmd) {
        const core::Status st = callbacks_.execute_skill_cmd(cmd, now_ms, out_actual_pose);
        if (st.ok()) {
            last_pose_ = out_actual_pose;
        }
        return st;
    }

    if (sim_world_) {
        if (cmd.action == core::SkillAction::kMovePose) {
            const core::Status vst =
                safety_guard_.validatePose(cmd.target_pose, std::max<uint16_t>(cmd.duration_ms, 200U));
            if (!vst.ok()) {
                out_actual_pose = sim_world_->armState(now_ms).gripper_pose;
                return vst;
            }
        } else if (cmd.action == core::SkillAction::kLookAtYaw) {
            const auto& lim = safety_guard_.limits();
            if (cmd.target_yaw_deg < lim.id1_min_deg || cmd.target_yaw_deg > lim.id1_max_deg) {
                out_actual_pose = sim_world_->armState(now_ms).gripper_pose;
                return core::Status::Error(core::ErrorCode::kSafetyViolation,
                                           "kLookAtYaw exceeds base yaw safety fence");
            }
        }
        const core::Status st = sim_world_->stepSkillCommand(cmd, now_ms);
        out_actual_pose = sim_world_->armState(now_ms).gripper_pose;
        if (st.ok()) {
            last_pose_ = out_actual_pose;
        }
        return st;
    }

    // Fallback pure in-memory pose simulation when neither SimDeskWorld nor hardware is attached.
    switch (cmd.action) {
        case core::SkillAction::kMovePose: {
            const core::Status vst =
                safety_guard_.validatePose(cmd.target_pose, std::max<uint16_t>(cmd.duration_ms, 200U));
            if (!vst.ok()) {
                out_actual_pose = last_pose_;
                return vst;
            }
            last_pose_ = cmd.target_pose;
            break;
        }
        case core::SkillAction::kHome:
            if (!latched_holding_) {
                last_pose_ = core::ArmPose{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -50.0f};
            }
            break;
        default:
            break;
    }
    out_actual_pose = last_pose_;
    return core::Status::Ok();
}

void V4BridgeSkillRuntime::updateHoldingStateLocked(
    const core::SkillCmdMsg* executed_cmd,
    const core::ArmPose& actual_pose,
    core::SteadyMs now_ms,
    std::vector<OutgoingTelemetry>& out_telemetry) {
    const bool prev_holding = latched_holding_;
    const bool skill_holding = registry_.isHoldingObject();
    const bool sim_holding = (sim_world_ != nullptr) && sim_world_->isHoldingObject();

    if (skill_holding || sim_holding) {
        latched_holding_ = true;
        latched_closed_claw_deg_ = actual_pose.claw_deg;
        if (pick_skill_ != nullptr && !pick_skill_->activeTargetLabel().empty()) {
            latched_held_label_ = pick_skill_->activeTargetLabel();
        } else if (sim_world_ != nullptr && !sim_world_->heldObjectId().empty()) {
            latched_held_label_ = sim_world_->heldObjectId();
        }
    } else if (executed_cmd != nullptr &&
               executed_cmd->action == core::SkillAction::kMovePose &&
               executed_cmd->target_pose.claw_deg <= cfg_.claw_release_threshold_deg) {
        latched_holding_ = false;
    }

    holding_atomic_.store(latched_holding_, std::memory_order_release);

    if (latched_holding_ != prev_holding) {
        out_telemetry.push_back(OutgoingTelemetry{
            kSkillEventKey,
            buildHoldingEventJson(now_ms, latched_holding_, latched_held_label_),
            now_ms,
        });
        if (!latched_holding_) {
            latched_held_label_.clear();
        }
    }
}

void V4BridgeSkillRuntime::maybeRecordStateTelemetryLocked(
    core::SteadyMs now_ms,
    const std::string& reason,
    std::vector<OutgoingTelemetry>& out_telemetry) {
    const std::string cur_skill = registry_.activeSkillName();
    const std::string cur_state = registry_.activeSkillStateName();

    if (reading_skill_ != nullptr) {
        if (reading_skill_->readingState() == skills::ReadingState::kIlluminatingTrack &&
            reading_illuminated_since_ms_ == 0) {
            reading_illuminated_since_ms_ = now_ms;
        } else if (reading_skill_->readingState() == skills::ReadingState::kIdle) {
            reading_illuminated_since_ms_ = 0;
            if (cur_skill != "reading_assist") {
                explicit_reading_requested_ = false;
            }
        }
    }

    if (cur_skill == last_reported_skill_ && cur_state == last_reported_state_ && reason.empty()) {
        return;
    }
    last_reported_skill_ = cur_skill;
    last_reported_state_ = cur_state;

    const uint32_t tidied = (pick_skill_ != nullptr) ? pick_skill_->stats().objects_tidied : 0U;
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2);
    oss << "{\"timestamp_ms\":" << now_ms
        << ",\"active_skill\":\"" << core::TcpJsonBridge::escapeJsonString(cur_skill) << "\""
        << ",\"skill_state\":\"" << core::TcpJsonBridge::escapeJsonString(cur_state) << "\""
        << ",\"holding_object\":" << (latched_holding_ ? "true" : "false")
        << ",\"claw_deg\":" << last_pose_.claw_deg
        << ",\"objects_tidied\":" << tidied
        << ",\"registry_epoch\":" << registry_.currentEpoch();
    if (!reason.empty()) {
        oss << ",\"reason\":\"" << core::TcpJsonBridge::escapeJsonString(reason) << "\"";
    }
    oss << "}";

    out_telemetry.push_back(OutgoingTelemetry{kSkillStateKey, oss.str(), now_ms});
}

void V4BridgeSkillRuntime::ingestStepOutputLocked(skills::SkillStepOutput& step_out,
                                                  core::SteadyMs now_ms,
                                                  std::vector<OutgoingTelemetry>& out_telemetry) {
    for (const auto& cmd : step_out.cmds) {
        pending_cmds_.push_back(cmd);
    }
    if (step_out.vlm_request.has_value()) {
        pending_vlm_ = std::move(step_out.vlm_request);
    }

    for (const auto& ev : step_out.domain_events) {
        switch (ev.type) {
            case skills::SkillDomainEventType::kPickPlaceSessionEnded: {
                const uint32_t moved =
                    (pick_skill_ != nullptr) ? pick_skill_->stats().objects_tidied : 0U;
                out_telemetry.push_back(OutgoingTelemetry{
                    kSkillEventKey,
                    buildTidyDeskEventJson(now_ms, moved, "completed", ev.detail),
                    now_ms,
                });
                break;
            }
            case skills::SkillDomainEventType::kReadingSessionEnded: {
                const int64_t dur = (reading_illuminated_since_ms_ > 0 &&
                                     now_ms >= reading_illuminated_since_ms_)
                                        ? (now_ms - reading_illuminated_since_ms_)
                                        : 0;
                reading_illuminated_since_ms_ = 0;
                out_telemetry.push_back(OutgoingTelemetry{
                    kSkillEventKey,
                    buildReadingSessionEventJson(now_ms, dur, 18.0f, ev.detail),
                    now_ms,
                });
                break;
            }
            case skills::SkillDomainEventType::kPickPlaceGraspFailed:
            case skills::SkillDomainEventType::kPickPlacePlaceVerifyFailed: {
                const uint32_t moved =
                    (pick_skill_ != nullptr) ? pick_skill_->stats().objects_tidied : 0U;
                out_telemetry.push_back(OutgoingTelemetry{
                    kSkillEventKey,
                    buildTidyDeskEventJson(now_ms, moved, "failed", ev.detail),
                    now_ms,
                });
                break;
            }
            default:
                maybeRecordStateTelemetryLocked(now_ms, ev.detail, out_telemetry);
                break;
        }
    }

    maybeRecordStateTelemetryLocked(now_ms, "", out_telemetry);
}

void V4BridgeSkillRuntime::flushTelemetryUnlocked(
    const std::vector<OutgoingTelemetry>& batch) const {
    if (!callbacks_.publish_telemetry || batch.empty()) {
        return;
    }
    for (const auto& item : batch) {
        callbacks_.publish_telemetry(item.key_expr, item.json, item.timestamp_ms);
    }
}

core::Status V4BridgeSkillRuntime::runSkill(const std::string& skill_name, core::SteadyMs now_ms) {
    const core::SteadyMs ts = resolveNowMs(now_ms);

    if (skill_name == "stop") {
        return emergencyStop("run_skill_stop", ts);
    }

    std::vector<OutgoingTelemetry> telemetry;
    core::Status result = core::Status::Ok();

    {
        std::lock_guard<std::mutex> lock(mu_);
        if (latched_holding_ || registry_.isHoldingObject() ||
            (sim_world_ != nullptr && sim_world_->isHoldingObject())) {
            return core::Status::Error(
                core::ErrorCode::kBusy,
                "Holding object lock active: cannot run '" + skill_name +
                    "' while gripper is holding an object");
        }

        last_pose_ = queryPoseLocked(ts);
        registry_.syncArmPose(last_pose_);

        if (skill_name == "home") {
            explicit_reading_requested_ = false;
            pending_cmds_.clear();
            pending_vlm_.reset();
            auto stop_out = registry_.onVoiceCommand(
                skills::VoiceCommandEvent{ts, skills::VoiceCommandType::kStop, false, 0.0f});
            (void)stop_out;

            if (callbacks_.on_idle_park) {
                result = callbacks_.on_idle_park(ts);
                last_pose_ = queryPoseLocked(ts);
            } else {
                core::SkillCmdMsg home_cmd{};
                home_cmd.cmd_seq = 1U;
                home_cmd.issued_ms = ts;
                home_cmd.ttl_ms = 2000U;
                home_cmd.action = core::SkillAction::kHome;
                if (sim_world_ != nullptr) {
                    sim_world_->clearSpotlight();
                }
                core::ArmPose actual{};
                result = executeCmdLocked(home_cmd, ts, actual);
            }
            registry_.syncArmPose(last_pose_);
            maybeRecordStateTelemetryLocked(ts, "run_skill_home", telemetry);
        } else if (skill_name == "tidy_desk") {
            explicit_reading_requested_ = false;
            pending_cmds_.clear();
            pending_vlm_.reset();
            last_global_detect_ms_ = 0;

            auto out = registry_.onVoiceCommand(
                skills::VoiceCommandEvent{ts, skills::VoiceCommandType::kTidyDesk, false, 0.0f});
            ingestStepOutputLocked(out, ts, telemetry);
            maybeRecordStateTelemetryLocked(ts, "run_skill_tidy_desk", telemetry);
        } else if (skill_name == "reading_assist") {
            explicit_reading_requested_ = true;
            has_external_scene_ = false;
            pending_cmds_.clear();
            pending_vlm_.reset();
            last_synth_scene_ms_ = 0;

            auto out = registry_.onVoiceCommand(
                skills::VoiceCommandEvent{ts, skills::VoiceCommandType::kWake, false, 0.0f});
            ingestStepOutputLocked(out, ts, telemetry);
            maybeRecordStateTelemetryLocked(ts, "run_skill_reading_assist", telemetry);
        } else {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "Unknown skill: " + skill_name);
        }
    }

    flushTelemetryUnlocked(telemetry);
    return result;
}

core::Status V4BridgeSkillRuntime::emergencyStop(const char* reason_tag, core::SteadyMs now_ms) {
    const core::SteadyMs ts = resolveNowMs(now_ms);
    std::vector<OutgoingTelemetry> telemetry;
    core::Status act_status = core::Status::Ok();

    {
        std::lock_guard<std::mutex> lock(mu_);
        const core::ArmPose current_pose = queryPoseLocked(ts);
        const bool was_holding = latched_holding_ || registry_.isHoldingObject() ||
                                 (sim_world_ != nullptr && sim_world_->isHoldingObject());
        const std::string prev_skill = registry_.activeSkillName();
        const uint32_t tidied_so_far =
            (pick_skill_ != nullptr) ? pick_skill_->stats().objects_tidied : 0U;

        // 1. Immediately purge all queued motion commands & VLM requests so trajectory stops NOW.
        pending_cmds_.clear();
        pending_vlm_.reset();
        explicit_reading_requested_ = false;

        // 2. Preempt SkillRegistry cleanly (invalidates epoch & active skill).
        //    We discard any kHome emitted during preemption when holding so claw NEVER opens!
        auto pre_out = registry_.onVoiceCommand(
            skills::VoiceCommandEvent{ts, skills::VoiceCommandType::kStop, false, 0.0f});
        (void)pre_out;

        if (was_holding) {
            // CRITICAL CLAW-PRESERVING HOLDING EMERGENCY STOP:
            // Hover in place with closed claw_deg preserved; NEVER park to -30/-50 deg open claw!
            core::ArmPose hold_pose = current_pose;
            if (hold_pose.claw_deg <= cfg_.claw_release_threshold_deg) {
                hold_pose.claw_deg = latched_closed_claw_deg_;
            } else {
                latched_closed_claw_deg_ = hold_pose.claw_deg;
            }
            latched_holding_ = true;
            holding_atomic_.store(true, std::memory_order_release);

            if (callbacks_.on_holding_estop) {
                act_status = callbacks_.on_holding_estop(hold_pose, ts);
            } else if (sim_world_ != nullptr) {
                sim_world_->clearSpotlight();
                core::SkillCmdMsg stop_cmd{};
                stop_cmd.issued_ms = ts;
                stop_cmd.action = core::SkillAction::kStop;
                act_status = sim_world_->stepSkillCommand(stop_cmd, ts);
                hold_pose = sim_world_->armState(ts).gripper_pose;
            }
            last_pose_ = hold_pose;
            registry_.syncArmPose(last_pose_);

            telemetry.push_back(OutgoingTelemetry{
                kSkillEventKey,
                buildHoldingEventJson(ts, true, latched_held_label_),
                ts,
            });
            telemetry.push_back(OutgoingTelemetry{
                kSkillEventKey,
                buildTidyDeskEventJson(
                    ts, tidied_so_far, "aborted",
                    std::string(reason_tag != nullptr ? reason_tag : "emergency_stop") +
                        ":holding_claw_preserved"),
                ts,
            });
            maybeRecordStateTelemetryLocked(ts, "holding_estop_claw_preserved", telemetry);
        } else {
            latched_holding_ = false;
            holding_atomic_.store(false, std::memory_order_release);
            latched_held_label_.clear();

            if (callbacks_.on_idle_park) {
                act_status = callbacks_.on_idle_park(ts);
                last_pose_ = queryPoseLocked(ts);
            } else if (sim_world_ != nullptr) {
                sim_world_->clearSpotlight();
                core::SkillCmdMsg home_cmd{};
                home_cmd.issued_ms = ts;
                home_cmd.action = core::SkillAction::kHome;
                act_status = sim_world_->stepSkillCommand(home_cmd, ts);
                last_pose_ = sim_world_->armState(ts).gripper_pose;
            } else {
                last_pose_ = core::ArmPose{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -50.0f};
            }
            registry_.syncArmPose(last_pose_);

            if (prev_skill == "pick_place") {
                telemetry.push_back(OutgoingTelemetry{
                    kSkillEventKey,
                    buildTidyDeskEventJson(
                        ts, tidied_so_far, "aborted",
                        reason_tag != nullptr ? reason_tag : "emergency_stop"),
                    ts,
                });
            }
            maybeRecordStateTelemetryLocked(ts, "idle_estop_parked", telemetry);
        }
    }

    flushTelemetryUnlocked(telemetry);
    return act_status;
}

core::Status V4BridgeSkillRuntime::releaseHeldObjectAfterHandover(core::SteadyMs now_ms) {
    const core::SteadyMs ts = resolveNowMs(now_ms);
    std::vector<OutgoingTelemetry> telemetry;
    core::Status st = core::Status::Ok();

    {
        std::lock_guard<std::mutex> lock(mu_);
        core::ArmPose open_pose = queryPoseLocked(ts);
        open_pose.claw_deg = -50.0f;

        core::SkillCmdMsg open_cmd{};
        open_cmd.cmd_seq = 1U;
        open_cmd.issued_ms = ts;
        open_cmd.ttl_ms = 1500U;
        open_cmd.action = core::SkillAction::kMovePose;
        open_cmd.target_pose = open_pose;
        open_cmd.duration_ms = 600U;

        core::ArmPose actual{};
        st = executeCmdLocked(open_cmd, ts, actual);
        latched_holding_ = false;
        holding_atomic_.store(false, std::memory_order_release);
        telemetry.push_back(OutgoingTelemetry{
            kSkillEventKey,
            buildHoldingEventJson(ts, false, latched_held_label_),
            ts,
        });
        latched_held_label_.clear();
        maybeRecordStateTelemetryLocked(ts, "handover_released", telemetry);
    }

    flushTelemetryUnlocked(telemetry);
    return st;
}

void V4BridgeSkillRuntime::pushSceneState(const core::SceneStateMsg& scene) {
    const core::SteadyMs ts = resolveNowMs(scene.timestamp_ms);
    std::vector<OutgoingTelemetry> telemetry;
    {
        std::lock_guard<std::mutex> lock(mu_);
        has_external_scene_ = true;
        auto out = registry_.onSceneState(scene);
        ingestStepOutputLocked(out, ts, telemetry);
    }
    flushTelemetryUnlocked(telemetry);
}

void V4BridgeSkillRuntime::pushSafetyEvent(const core::SafetyEventMsg& safety_ev) {
    const core::SteadyMs ts = resolveNowMs(safety_ev.timestamp_ms);
    std::vector<OutgoingTelemetry> telemetry;
    {
        std::lock_guard<std::mutex> lock(mu_);
        pending_cmds_.clear();
        pending_vlm_.reset();
        explicit_reading_requested_ = false;
        auto out = registry_.onSafetyEvent(safety_ev);
        // Execute only kStop commands (SkillRegistry already strips kHome/kMovePose on kSafetyFault).
        for (const auto& cmd : out.cmds) {
            if (cmd.action == core::SkillAction::kStop) {
                core::ArmPose actual{};
                (void)executeCmdLocked(cmd, ts, actual);
            }
        }
        maybeRecordStateTelemetryLocked(ts, "safety_fault_tripped", telemetry);
    }
    flushTelemetryUnlocked(telemetry);
}

bool V4BridgeSkillRuntime::step(core::SteadyMs now_ms) {
    const core::SteadyMs ts = resolveNowMs(now_ms);
    std::vector<OutgoingTelemetry> telemetry;
    bool did_work = false;

    bool need_global_detect = false;
    bool need_wrist_detect = false;
    std::string expected_wrist_label;
    uint32_t seq_for_vision = 0;

    {
        std::lock_guard<std::mutex> lock(mu_);
        last_pose_ = queryPoseLocked(ts);
        registry_.syncArmPose(last_pose_);

        // 1. Mid-lift 0x0B slip check BEFORE executing next queued trajectory command!
        if (registry_.activeSkillName() == "pick_place" && pick_skill_ != nullptr &&
            pick_skill_->pickState() == skills::PickPlaceState::kLifting) {
            auto slip_out = pick_skill_->onClawFeedback(last_pose_.claw_deg, ts);
            if (!slip_out.cmds.empty() || !slip_out.domain_events.empty()) {
                pending_cmds_.clear();
                ingestStepOutputLocked(slip_out, ts, telemetry);
                did_work = true;
            }
        }

        // 2. Execute at most ONE pending actuator command per step for fine-grained preemption.
        if (!did_work && !pending_cmds_.empty()) {
            const core::SkillCmdMsg cmd = pending_cmds_.front();
            pending_cmds_.pop_front();

            core::ArmPose actual_pose{};
            const core::Status exec_st = executeCmdLocked(cmd, ts, actual_pose);
            registry_.syncArmPose(actual_pose);
            if (cmd.action == core::SkillAction::kMovePose) {
                last_global_detect_ms_ = 0;
            }

            core::SkillCmdAckMsg ack{};
            ack.cmd_seq = cmd.cmd_seq;
            ack.timestamp_ms = ts;
            ack.result = exec_st.code;
            ack.safety_code = exec_st.ok() ? core::SafetyViolationCode::kNone
                                           : core::SafetyViolationCode::kWorkspaceX;
            ack.state = exec_st.ok() ? core::CmdAckState::kCompleted : core::CmdAckState::kRejected;

            auto ack_out = registry_.onCmdAck(ack);
            updateHoldingStateLocked(&cmd, actual_pose, ts, telemetry);
            ingestStepOutputLocked(ack_out, ts, telemetry);
            did_work = true;
        }

        // 3. Resolve pending VLM confirmation for ReadingAssistSkill.
        if (!did_work && pending_vlm_.has_value()) {
            const skills::VlmConfirmRequest req = std::move(*pending_vlm_);
            pending_vlm_.reset();

            skills::VlmConfirmResult res{};
            if (callbacks_.resolve_vlm_confirm) {
                res = callbacks_.resolve_vlm_confirm(req, ts);
            } else {
                res.request_epoch = req.request_epoch;
                res.intent = explicit_reading_requested_ ? skills::VlmIntent::kConfirmReading
                                                         : skills::VlmIntent::kNone;
                res.degraded_to_fallback = false;
                res.reply_tts = "好的，我来为你开启伴读灯光";
            }
            auto vlm_out = registry_.onVlmResult(res, ts);
            ingestStepOutputLocked(vlm_out, ts, telemetry);
            did_work = true;
        }

        // 4. Determine whether active skill needs a fresh perception frame (computed outside mu_).
        if (!did_work && registry_.hasActiveSkill()) {
            const std::string active = registry_.activeSkillName();
            if (active == "pick_place" && pick_skill_ != nullptr) {
                const auto pstate = pick_skill_->pickState();
                if (pstate == skills::PickPlaceState::kVerifyingPlace) {
                    need_global_detect = true;
                    seq_for_vision = ++vision_seq_;
                } else if (pstate == skills::PickPlaceState::kScanningGlobal &&
                           (last_global_detect_ms_ == 0 ||
                            (ts - last_global_detect_ms_) >= cfg_.global_detect_interval_ms)) {
                    last_global_detect_ms_ = ts;
                    need_global_detect = true;
                    seq_for_vision = ++vision_seq_;
                } else if (pstate == skills::PickPlaceState::kAligningWrist) {
                    need_wrist_detect = true;
                    expected_wrist_label = pick_skill_->activeTargetLabel();
                    seq_for_vision = ++vision_seq_;
                }
            } else if (active == "reading_assist" && reading_skill_ != nullptr) {
                const auto rstate = reading_skill_->readingState();
                const bool need_scene =
                    !has_external_scene_ && explicit_reading_requested_ &&
                    (rstate == skills::ReadingState::kOrienting ||
                     rstate == skills::ReadingState::kObserving ||
                     (rstate == skills::ReadingState::kIlluminatingTrack &&
                      (last_synth_scene_ms_ == 0 ||
                       (ts - last_synth_scene_ms_) >= cfg_.synth_reading_scene_interval_ms)));
                if (need_scene) {
                    last_synth_scene_ms_ = ts;
                    core::SceneStateMsg scene =
                        callbacks_.query_scene_state && callbacks_.query_scene_state(ts).has_value()
                            ? *callbacks_.query_scene_state(ts)
                            : makeSyntheticDarkReadingScene(ts);
                    auto scene_out = registry_.onSceneState(scene);
                    ingestStepOutputLocked(scene_out, ts, telemetry);
                    did_work = true;
                }
            }
        }
    }

    // 5. Run global/wrist HSV detection OUTSIDE mu_ so emergencyStop() is never blocked by vision!
    if (need_global_detect) {
        std::optional<core::DeskObjectsMsg> desk_msg;
        if (callbacks_.query_desk_objects) {
            desk_msg = callbacks_.query_desk_objects(ts, seq_for_vision);
        } else if (sim_world_ != nullptr) {
            desk_msg = sim_world_->buildGlobalDeskObjectsMsg(ts, seq_for_vision);
        }
        if (desk_msg.has_value()) {
            std::lock_guard<std::mutex> lock(mu_);
            if (registry_.activeSkillName() == "pick_place" && pick_skill_ != nullptr &&
                (pick_skill_->pickState() == skills::PickPlaceState::kScanningGlobal ||
                 pick_skill_->pickState() == skills::PickPlaceState::kVerifyingPlace)) {
                auto out = registry_.onDeskObjects(*desk_msg);
                ingestStepOutputLocked(out, ts, telemetry);
                did_work = true;
            }
        }
    } else if (need_wrist_detect) {
        std::optional<core::BookOffsetMsg> wrist_msg;
        if (callbacks_.query_wrist_offset) {
            wrist_msg = callbacks_.query_wrist_offset(ts, seq_for_vision, expected_wrist_label);
        } else if (sim_world_ != nullptr) {
            wrist_msg =
                sim_world_->buildWristTargetOffsetMsg(ts, seq_for_vision, expected_wrist_label);
        }
        if (wrist_msg.has_value()) {
            std::lock_guard<std::mutex> lock(mu_);
            if (registry_.activeSkillName() == "pick_place" && pick_skill_ != nullptr &&
                pick_skill_->pickState() == skills::PickPlaceState::kAligningWrist) {
                auto out = registry_.onWristTargetOffset(*wrist_msg);
                ingestStepOutputLocked(out, ts, telemetry);
                did_work = true;
            }
        }
    }

    // 6. Drive periodic timers (scan_timeout_ms, verify_timeout_ms, VLM fallback guard, safety review).
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (registry_.hasActiveSkill() || registry_.inSafetyFault()) {
            const std::string prev_state = registry_.activeSkillStateName();
            auto tick_out = registry_.onTick(ts);
            if (!tick_out.cmds.empty() || !tick_out.domain_events.empty() ||
                tick_out.vlm_request.has_value() ||
                prev_state != registry_.activeSkillStateName()) {
                ingestStepOutputLocked(tick_out, ts, telemetry);
                did_work = true;
            }
        }
    }

    flushTelemetryUnlocked(telemetry);
    return did_work;
}

}  // namespace luma::app
