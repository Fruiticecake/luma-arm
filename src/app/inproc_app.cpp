#include "luma/app/inproc_app.hpp"

#include <algorithm>
#include <chrono>
#include <utility>

namespace luma::app {

namespace {

constexpr std::size_t kMaxBrainEventQueue = 64;

}  // namespace

// ============================================================================
// MockArmExecutor
// ============================================================================
MockArmExecutor::MockArmExecutor(const safety::SafetyLimits& limits,
                                 algo::VisualServoConfig servo_cfg) noexcept
    : guard_(limits), servo_(servo_cfg) {}

core::Status MockArmExecutor::executeCommand(const core::SkillCmdMsg& cmd,
                                             core::SkillCmdAckMsg& out_ack) {
    out_ack = core::SkillCmdAckMsg{};
    out_ack.cmd_seq = cmd.cmd_seq;
    out_ack.timestamp_ms = cmd.issued_ms;
    out_ack.result = core::ErrorCode::kOk;
    out_ack.safety_code = core::SafetyViolationCode::kNone;
    out_ack.state = core::CmdAckState::kCompleted;

    std::lock_guard<std::mutex> lock(mu_);
    cmds_.push_back(cmd);

    switch (cmd.action) {
        case core::SkillAction::kMovePose: {
            const core::Status st = guard_.validatePose(cmd.target_pose, cmd.duration_ms);
            if (!st.ok()) {
                out_ack.result = st.code;
                out_ack.safety_code = core::SafetyViolationCode::kWorkspaceX;
                out_ack.state = core::CmdAckState::kRejected;
                return st;
            }
            pose_ = cmd.target_pose;
            break;
        }
        case core::SkillAction::kLookAtYaw: {
            const auto& lim = guard_.limits();
            if (cmd.target_yaw_deg < lim.id1_min_deg || cmd.target_yaw_deg > lim.id1_max_deg) {
                out_ack.result = core::ErrorCode::kSafetyViolation;
                out_ack.safety_code = core::SafetyViolationCode::kBaseYawLimit;
                out_ack.state = core::CmdAckState::kRejected;
                return core::Status::Error(core::ErrorCode::kSafetyViolation,
                                           "look-at yaw out of ID1 limits");
            }
            break;
        }
        case core::SkillAction::kHome:
            tracking_active_ = false;
            pose_ = home_pose_;
            break;
        case core::SkillAction::kStop:
        case core::SkillAction::kEmergencyTorqueOff:
            tracking_active_ = false;
            break;
        case core::SkillAction::kTrackBookStart:
            tracking_active_ = true;
            break;
        case core::SkillAction::kTrackBookStop:
            tracking_active_ = false;
            break;
        case core::SkillAction::kSetLightPwm:
            light_percent_ = std::min<uint8_t>(cmd.light_percent, 100);
            break;
        case core::SkillAction::kSpeakText:
            last_tts_ = cmd.tts_text;
            break;
        case core::SkillAction::kSetPrivacyCover:
        case core::SkillAction::kGentleNudge:
            break;
    }

    return core::Status::Ok();
}

core::Status MockArmExecutor::executeServoStep(const core::BookOffsetMsg& offset) {
    core::ArmPose cur{};
    {
        std::lock_guard<std::mutex> lock(mu_);
        if (!tracking_active_) {
            return core::Status::Ok();
        }
        cur = pose_;
    }

    const algo::ServoStepResult step = servo_.computeStep(cur, offset);
    if (!step.should_move) {
        return core::Status::Ok();
    }

    const core::Status st = guard_.validatePose(step.next_pose, step.duration_ms);
    if (!st.ok()) {
        return st;
    }

    std::lock_guard<std::mutex> lock(mu_);
    if (tracking_active_) {
        pose_ = step.next_pose;
        ++servo_steps_;
    }
    return core::Status::Ok();
}

core::ArmPose MockArmExecutor::currentPose() const {
    std::lock_guard<std::mutex> lock(mu_);
    return pose_;
}

uint8_t MockArmExecutor::currentLightPercent() const {
    std::lock_guard<std::mutex> lock(mu_);
    return light_percent_;
}

bool MockArmExecutor::isTrackingActive() const {
    std::lock_guard<std::mutex> lock(mu_);
    return tracking_active_;
}

uint64_t MockArmExecutor::servoSteps() const {
    std::lock_guard<std::mutex> lock(mu_);
    return servo_steps_;
}

std::string MockArmExecutor::lastTts() const {
    std::lock_guard<std::mutex> lock(mu_);
    return last_tts_;
}

std::vector<core::SkillCmdMsg> MockArmExecutor::executedCommands() const {
    std::lock_guard<std::mutex> lock(mu_);
    return cmds_;
}

// ============================================================================
// InProcApp
// ============================================================================
InProcApp::InProcApp(const safety::SafetyLimits& safety_limits,
                     std::shared_ptr<IArmExecutor> executor,
                     std::shared_ptr<cognition::IModelProvider> primary_vlm,
                     InProcAppConfig cfg,
                     cognition::ClockFn clock_fn)
    : cfg_(cfg),
      clock_fn_(std::move(clock_fn)),
      safety_guard_(safety_limits),
      executor_(std::move(executor)),
      harness_(safety_guard_,
               std::move(primary_vlm),
               std::make_shared<cognition::RuleFallbackProvider>(cfg_.fallback_cfg),
               cfg_.harness_cfg,
               clock_fn_),
      sm_(safety_guard_, cfg_.reading_cfg),
      reading_debouncer_(cfg_.reading_debounce_cfg) {
    if (!executor_) {
        executor_ = std::make_shared<MockArmExecutor>(safety_limits);
    }
}

InProcApp::~InProcApp() {
    stop();
}

core::SteadyMs InProcApp::nowMs() const {
    return clock_fn_ ? clock_fn_() : core::steadyNowMs();
}

skills::VlmIntent InProcApp::toSkillIntent(cognition::ModelIntent intent) noexcept {
    switch (intent) {
        case cognition::ModelIntent::kConfirmReading:
            return skills::VlmIntent::kConfirmReading;
        case cognition::ModelIntent::kDenyPlayingPhone:
            return skills::VlmIntent::kDenyPlayingPhone;
        case cognition::ModelIntent::kStopAssist:
            return skills::VlmIntent::kStopAssist;
        case cognition::ModelIntent::kNone:
        case cognition::ModelIntent::kGeneralChatReply:
            return skills::VlmIntent::kNone;
    }
    return skills::VlmIntent::kNone;
}

core::Status InProcApp::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return core::Status::Error(core::ErrorCode::kAlreadyExists, "InProcApp already running");
    }

    const core::Status harness_st = harness_.start();
    if (!harness_st.ok()) {
        running_.store(false, std::memory_order_release);
        return harness_st;
    }

    brain_thread_ = std::thread(&InProcApp::brainLoop, this);
    return core::Status::Ok();
}

void InProcApp::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (!was_running && !brain_thread_.joinable()) {
        return;
    }

    harness_.stop();

    {
        std::lock_guard<std::mutex> lock(event_mu_);
        event_queue_.clear();
    }
    event_cv_.notify_all();

    if (brain_thread_.joinable()) {
        brain_thread_.join();
    }
    tracking_active_.store(false, std::memory_order_release);
}

void InProcApp::enqueueEvent(BrainEvent ev) {
    if (!running_.load(std::memory_order_acquire)) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(event_mu_);
        if (event_queue_.size() >= kMaxBrainEventQueue) {
            event_queue_.pop_front();
        }
        event_queue_.push_back(std::move(ev));
    }
    event_cv_.notify_one();
}

void InProcApp::pushRawDetections(std::vector<perception::Detection> dets,
                                  core::SteadyMs now_ms,
                                  uint8_t camera_id) {
    enqueueEvent(RawDetectionsEvent{std::move(dets), now_ms, camera_id});
}

void InProcApp::pushSceneState(core::SceneStateMsg scene) {
    if (scene.ambient_lux < 0.0f && cfg_.lux_override >= 0.0f) {
        scene.ambient_lux = cfg_.lux_override;
    }
    enqueueEvent(scene);
}

void InProcApp::pushBookOffset(const core::BookOffsetMsg& offset) {
    bus_.publishTyped(core::TopicId::kPerceptionBookOffset, offset);
    if (!running_.load(std::memory_order_acquire) ||
        !tracking_active_.load(std::memory_order_acquire)) {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(servo_mu_);
        if (last_servo_ms_ != 0 && (offset.timestamp_ms - last_servo_ms_) < cfg_.servo_min_interval_ms) {
            return;
        }
        last_servo_ms_ = offset.timestamp_ms;
    }

    if (executor_->executeServoStep(offset).ok()) {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.servo_steps;
    }
}

void InProcApp::pushVoiceCommand(const skills::VoiceCommandEvent& voice) {
    enqueueEvent(voice);
}

void InProcApp::pushSafetyEvent(const core::SafetyEventMsg& safety_ev) {
    enqueueEvent(safety_ev);
}

void InProcApp::pushTick(core::SteadyMs now_ms) {
    enqueueEvent(TickEvent{now_ms});
}

AppStats InProcApp::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
}

void InProcApp::handleSceneOnBrainThread(core::SceneStateMsg scene) {
    if (scene.ambient_lux < 0.0f && cfg_.lux_override >= 0.0f) {
        scene.ambient_lux = cfg_.lux_override;
    }
    bus_.publishTyped(core::TopicId::kPerceptionSceneState, scene);
    {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.scenes_processed;
    }
    dispatchOutputs(sm_.onSceneState(scene), scene.timestamp_ms);
}

void InProcApp::dispatchOutputs(skills::ReadingStepOutput initial_out, core::SteadyMs now_ms) {
    std::deque<skills::ReadingStepOutput> pending_outputs;
    pending_outputs.push_back(std::move(initial_out));

    while (!pending_outputs.empty() && running_.load(std::memory_order_acquire)) {
        auto out = std::move(pending_outputs.front());
        pending_outputs.pop_front();

        cached_state_.store(out.curr_state, std::memory_order_release);
        if (out.curr_state == skills::ReadingState::kSafeFault ||
            out.curr_state == skills::ReadingState::kIdle ||
            out.curr_state == skills::ReadingState::kRetreating) {
            tracking_active_.store(false, std::memory_order_release);
        }

        if (out.epoch_invalidated) {
            (void)harness_.invalidateEpoch();
        }

        if (out.vlm_request.has_value()) {
            const auto& vlm_req = *out.vlm_request;
            cognition::ModelRequest mreq{};
            mreq.request_epoch = vlm_req.request_epoch;
            mreq.created_ms = vlm_req.created_ms;
            mreq.timeout_ms = cfg_.harness_cfg.vlm_timeout_ms;
            mreq.trigger_reason = vlm_req.trigger_reason;
            mreq.scene_state = vlm_req.scene_snapshot;

            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.vlm_requests;
            }

            const core::Status sub_st = harness_.submitAsync(
                std::move(mreq), [this](const cognition::HarnessResult& hres) {
                    if (!running_.load(std::memory_order_acquire)) {
                        return;
                    }
                    skills::VlmConfirmResult cres{};
                    cres.request_epoch = hres.response.request_epoch;
                    cres.intent = toSkillIntent(hres.response.decision.intent);
                    cres.degraded_to_fallback = hres.response.degraded_to_fallback;
                    cres.reply_tts = hres.response.decision.reply_tts;
                    enqueueEvent(VlmResultEvent{std::move(cres), nowMs()});
                });
            (void)sub_st;
        }

        for (const auto& cmd : out.cmds) {
            if (cmd.action == core::SkillAction::kTrackBookStart) {
                tracking_active_.store(true, std::memory_order_release);
            } else if (cmd.action == core::SkillAction::kTrackBookStop ||
                       cmd.action == core::SkillAction::kStop ||
                       cmd.action == core::SkillAction::kHome ||
                       cmd.action == core::SkillAction::kEmergencyTorqueOff) {
                tracking_active_.store(false, std::memory_order_release);
            }

            bus_.publishTyped(core::TopicId::kMotionSkillCmd, cmd);
            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.cmds_dispatched;
            }

            core::SkillCmdAckMsg ack{};
            (void)executor_->executeCommand(cmd, ack);
            bus_.publishTyped(core::TopicId::kMotionCmdAck, ack);

            auto ack_out = sm_.onCmdAck(ack);
            cached_state_.store(ack_out.curr_state, std::memory_order_release);
            if (!ack_out.cmds.empty() || ack_out.vlm_request.has_value() ||
                ack_out.epoch_invalidated) {
                pending_outputs.push_back(std::move(ack_out));
            }
        }
    }
    (void)now_ms;
}

void InProcApp::brainLoop() {
    while (running_.load(std::memory_order_acquire)) {
        std::optional<BrainEvent> ev;
        {
            std::unique_lock<std::mutex> lock(event_mu_);
            if (event_queue_.empty()) {
                event_cv_.wait_for(lock, std::chrono::milliseconds(cfg_.tick_interval_ms), [this]() {
                    return !running_.load(std::memory_order_acquire) || !event_queue_.empty();
                });
            }
            if (!running_.load(std::memory_order_acquire) && event_queue_.empty()) {
                break;
            }
            if (!event_queue_.empty()) {
                ev.emplace(std::move(event_queue_.front()));
                event_queue_.pop_front();
            }
        }

        if (!running_.load(std::memory_order_acquire)) {
            break;
        }

        if (!ev.has_value()) {
            if (cfg_.enable_auto_tick) {
                const core::SteadyMs t = nowMs();
                dispatchOutputs(sm_.onTick(t), t);
            }
            continue;
        }

        if (auto* raw = std::get_if<RawDetectionsEvent>(&*ev)) {
            core::SceneStateMsg scene =
                perception::SceneBuilder::buildSceneState(raw->dets, raw->now_ms, raw->camera_id);
            scene.ambient_lux = cfg_.lux_override;
            const bool raw_reading = (scene.has_person != 0 && scene.has_book != 0);
            scene.reading_debounced = reading_debouncer_.update(raw_reading, raw->now_ms) ? 1 : 0;
            handleSceneOnBrainThread(scene);
        } else if (auto* scene = std::get_if<core::SceneStateMsg>(&*ev)) {
            handleSceneOnBrainThread(*scene);
        } else if (auto* voice = std::get_if<skills::VoiceCommandEvent>(&*ev)) {
            dispatchOutputs(sm_.onVoiceCommand(*voice), voice->timestamp_ms);
        } else if (auto* vlm = std::get_if<VlmResultEvent>(&*ev)) {
            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.vlm_results;
            }
            dispatchOutputs(sm_.onVlmResult(vlm->result, vlm->now_ms), vlm->now_ms);
        } else if (auto* safety_ev = std::get_if<core::SafetyEventMsg>(&*ev)) {
            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.safety_events;
            }
            dispatchOutputs(sm_.onSafetyEvent(*safety_ev), safety_ev->timestamp_ms);
        } else if (auto* tick = std::get_if<TickEvent>(&*ev)) {
            dispatchOutputs(sm_.onTick(tick->now_ms), tick->now_ms);
        }

        processed_events_.fetch_add(1, std::memory_order_release);
    }
}

}  // namespace luma::app
