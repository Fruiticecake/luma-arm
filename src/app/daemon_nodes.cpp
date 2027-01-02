#include "luma/app/daemon_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <utility>

#include <unistd.h>

#include "luma/hal/audio_device.hpp"
#include "luma/perception/kws_engine.hpp"

#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/execution/sherpa_tts_engine.hpp"
#endif

namespace luma::app {

namespace {

struct LookAtGuardOptions {
    float max_radius_mm = execution::NexArmDriver::kLowTorqueFoldbackMaxRadiusMm;
    int64_t settle_ms = 250;
    int16_t max_pulse_err = 35;
    int max_attempts = 2;
    int readback_timeout_ms = 1000;
};

// ============================================================================
// RealMotionArmExecutor：luma-motiond 真机执行器（NexArm 串口 + LCUS-1 继电器）
// ============================================================================
class RealMotionArmExecutor final : public IArmExecutor {
public:
    RealMotionArmExecutor(execution::NexArmDriver* driver,
                          hal::LcusRelayLight* relay,
                          const safety::SafetyLimits& limits,
                          algo::VisualServoConfig servo_cfg,
                          bool execute,
                          LookAtGuardOptions look_at_opts,
                          const std::atomic<bool>* running_flag,
                          std::shared_ptr<MotionDaemonStats> stats,
                          std::mutex* stats_mu,
                          core::ArmPose initial_pose = {93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f},
                          int16_t initial_id1_pulse = 2048) noexcept
        : driver_(driver),
          relay_(relay),
          guard_(limits),
          servo_(servo_cfg),
          execute_(execute),
          look_at_opts_(look_at_opts),
          running_flag_(running_flag),
          stats_(std::move(stats)),
          stats_mu_(stats_mu),
          pose_(initial_pose),
          current_id1_pulse_(initial_id1_pulse) {}

    core::Status executeCommand(const core::SkillCmdMsg& cmd,
                                core::SkillCmdAckMsg& out_ack) override {
        out_ack = core::SkillCmdAckMsg{};
        out_ack.cmd_seq = cmd.cmd_seq;
        out_ack.timestamp_ms = core::steadyNowMs();
        out_ack.result = core::ErrorCode::kOk;
        out_ack.safety_code = core::SafetyViolationCode::kNone;
        out_ack.state = core::CmdAckState::kCompleted;

        std::lock_guard<std::mutex> lock(mu_);
        switch (cmd.action) {
            case core::SkillAction::kMovePose: {
                const auto st = guard_.validatePose(cmd.target_pose, cmd.duration_ms);
                if (!st.ok()) {
                    out_ack.result = st.code;
                    out_ack.safety_code = core::SafetyViolationCode::kWorkspaceX;
                    out_ack.state = core::CmdAckState::kRejected;
                    return st;
                }
                core::ArmPose settled_pose = cmd.target_pose;
                if (execute_ && driver_ != nullptr) {
                    const bool verify_gripper_move = (cmd.tcp_type == core::TcpType::kGripper);
                    bool got_readback = false;
                    auto sendAndCheck = [&](core::ArmStateMsg& out_st,
                                            float& out_dz,
                                            float& out_dp) -> core::Status {
                        const auto drv_st = driver_->moveToPose(cmd.target_pose, cmd.duration_ms);
                        if (!drv_st.ok()) {
                            return drv_st;
                        }
                        torque_enabled_ = true;
                        if (!verify_gripper_move) {
                            return core::Status::Ok();
                        }
                        const int64_t wait_ms = static_cast<int64_t>(cmd.duration_ms) +
                                                std::max<int64_t>(look_at_opts_.settle_ms, 250);
                        sleepInterruptibleMs(wait_ms);
                        core::ArmStateMsg rd{};
                        if (readStateWithRetry(rd, 2)) {
                            got_readback = true;
                            out_st = rd;
                            out_dz = std::fabs(rd.gripper_pose.z_mm - cmd.target_pose.z_mm);
                            out_dp =
                                std::fabs(rd.gripper_pose.pitch_deg - cmd.target_pose.pitch_deg);
                        } else {
                            out_dz = 0.0f;
                            out_dp = 0.0f;
                        }
                        return core::Status::Ok();
                    };

                    core::ArmStateMsg rd_st{};
                    float dz = 0.0f;
                    float dp = 0.0f;
                    auto drv_st = sendAndCheck(rd_st, dz, dp);
                    if (drv_st.ok() && verify_gripper_move && (dz > 50.0f || dp > 22.0f)) {
                        sleepInterruptibleMs(80);
                        drv_st = sendAndCheck(rd_st, dz, dp);
                    }
                    if (!drv_st.ok()) {
                        out_ack.result = drv_st.code;
                        out_ack.state = core::CmdAckState::kRejected;
                        return drv_st;
                    }
                    if (verify_gripper_move && (dz > 85.0f || dp > 28.0f)) {
                        out_ack.result = core::ErrorCode::kHardwareFault;
                        out_ack.state = core::CmdAckState::kRejected;
                        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                                   "kMovePose gripper readback sag/stall");
                    }
                    if (got_readback && std::isfinite(rd_st.gripper_pose.claw_deg)) {
                        settled_pose.claw_deg = rd_st.gripper_pose.claw_deg;
                    }
                }
                pose_ = settled_pose;
                current_id1_pulse_ = algo::DoaYawMapper::yawDegToPulse(
                    safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm, pose_.y_mm));
                break;
            }
            case core::SkillAction::kLookAtYaw: {
                if (stats_ && stats_mu_) {
                    std::lock_guard<std::mutex> sl(*stats_mu_);
                    ++stats_->look_at_cmds;
                }
                if (!std::isfinite(cmd.target_yaw_deg)) {
                    out_ack.result = core::ErrorCode::kSafetyViolation;
                    out_ack.safety_code = core::SafetyViolationCode::kBaseYawLimit;
                    out_ack.state = core::CmdAckState::kRejected;
                    return core::Status::Error(core::ErrorCode::kSafetyViolation,
                                               "Non-finite target_yaw_deg");
                }
                const uint16_t base_dur_ms = (cmd.duration_ms >= 200U) ? cmd.duration_ms : 800U;
                const int16_t pulse = algo::DoaYawMapper::yawDegToPulse(cmd.target_yaw_deg);
                const auto st = guard_.validateSingleServo(1, pulse, base_dur_ms);
                if (!st.ok()) {
                    out_ack.result = st.code;
                    out_ack.safety_code = core::SafetyViolationCode::kBaseYawLimit;
                    out_ack.state = core::CmdAckState::kRejected;
                    return st;
                }
                if (!execute_ || driver_ == nullptr) {
                    current_id1_pulse_ = pulse;
                    std::cout << "[MOTIOND] kLookAtYaw deg=" << cmd.target_yaw_deg
                              << " pulse=" << pulse << " dur=" << base_dur_ms << "ms [DRY]\n"
                              << std::flush;
                    break;
                }

                // 1) 刷新 0x0B 当前姿态并实施低力矩姿态护栏（ISS-015：R <= 250mm 再扫转底座）
                core::ArmStateMsg cur_state{};
                if (readStateWithRetry(cur_state, 2)) {
                    pose_ = cur_state.gripper_pose;
                    current_id1_pulse_ = cur_state.servo_pulses[0];
                }
                const float reach_mm =
                    safety::SafetyGuard::computeHorizontalRadiusMm(pose_.x_mm, pose_.y_mm);
                if (look_at_opts_.max_radius_mm > 0.0f && reach_mm > look_at_opts_.max_radius_mm) {
                    const core::ArmPose fold_pose = buildLowTorqueFoldbackPose(pose_, reach_mm);
                    const uint16_t fold_dur_ms = 1000U;
                    std::cout << "[MOTIOND] kLookAtYaw reach=" << reach_mm
                              << "mm > " << look_at_opts_.max_radius_mm
                              << "mm -> folding back to low-torque posture (" << fold_pose.x_mm
                              << "," << fold_pose.y_mm << "," << fold_pose.z_mm << ")\n"
                              << std::flush;
                    const auto fold_st = driver_->foldbackToSafePose(fold_pose, fold_dur_ms);
                    if (!fold_st.ok()) {
                        out_ack.result = fold_st.code;
                        out_ack.safety_code = core::SafetyViolationCode::kWorkspaceX;
                        out_ack.state = core::CmdAckState::kRejected;
                        return fold_st;
                    }
                    torque_enabled_ = true;
                    if (stats_ && stats_mu_) {
                        std::lock_guard<std::mutex> sl(*stats_mu_);
                        ++stats_->look_at_foldbacks;
                    }
                    const int64_t fold_wait_ms =
                        (look_at_opts_.settle_ms > 0)
                            ? (static_cast<int64_t>(fold_dur_ms) + look_at_opts_.settle_ms)
                            : 0;
                    if (fold_wait_ms > 0) {
                        sleepInterruptibleMs(fold_wait_ms);
                    }
                    core::ArmStateMsg folded_state{};
                    if (readStateWithRetry(folded_state, 2)) {
                        pose_ = folded_state.gripper_pose;
                        current_id1_pulse_ = folded_state.servo_pulses[0];
                    } else {
                        pose_ = fold_pose;
                    }
                }

                // 2) ISS-017：单舵机 0x33 在卸力态不自动上电，执行前确保 0x3D 力矩已锁止
                if (!torque_enabled_) {
                    const auto tq_st = driver_->setTorque(true);
                    if (!tq_st.ok()) {
                        out_ack.result = tq_st.code;
                        out_ack.state = core::CmdAckState::kRejected;
                        return tq_st;
                    }
                    torque_enabled_ = true;
                    const int64_t tq_wait_ms =
                        std::min<int64_t>(std::max<int64_t>(0, look_at_opts_.settle_ms), 150);
                    if (tq_wait_ms > 0) {
                        sleepInterruptibleMs(tq_wait_ms);
                    }
                }

                // 3) 大跨度偏航自动限速平滑（不超过 45 deg/s，封顶 3000ms）
                const float delta_deg = std::fabs(
                    algo::DoaYawMapper::pulseToYawDeg(pulse) -
                    algo::DoaYawMapper::pulseToYawDeg(current_id1_pulse_));
                const uint16_t speed_dur_ms = static_cast<uint16_t>(std::clamp<long>(
                    std::lround(static_cast<double>(delta_deg) / 45.0 * 1000.0), 200L, 3000L));
                const uint16_t dur_ms = std::max(base_dur_ms, speed_dur_ms);
                const auto dur_st = guard_.validateSingleServo(1, pulse, dur_ms);
                if (!dur_st.ok()) {
                    out_ack.result = dur_st.code;
                    out_ack.safety_code = core::SafetyViolationCode::kBaseYawLimit;
                    out_ack.state = core::CmdAckState::kRejected;
                    return dur_st;
                }

                // 4) 闭环 0x0B 到位读回 + 进度感知轮询（适配 NexArm 0x33 ~10-15deg/s 实际爬坡）+ 失配重试
                const int max_attempts = std::max(1, look_at_opts_.max_attempts);
                constexpr int16_t kMinProgressPulses = 6;
                constexpr int64_t kPollStepMs = 300;
                const int64_t delta_pulses =
                    std::abs(static_cast<int>(pulse) - static_cast<int>(current_id1_pulse_));
                const int64_t extra_slew_budget_ms =
                    std::clamp<int64_t>(delta_pulses * 14, 1500, 12000);
                bool arrived = false;
                int16_t attempt_start = current_id1_pulse_;
                int16_t last_actual = current_id1_pulse_;
                int16_t last_err = 0;
                bool any_readback = false;

                for (int attempt = 1; attempt <= max_attempts; ++attempt) {
                    if (attempt > 1 && stats_ && stats_mu_) {
                        std::lock_guard<std::mutex> sl(*stats_mu_);
                        ++stats_->look_at_retries;
                    }
                    const auto drv_st = driver_->moveSingleServo(1, pulse, dur_ms);
                    if (!drv_st.ok()) {
                        out_ack.result = drv_st.code;
                        out_ack.state = core::CmdAckState::kRejected;
                        return drv_st;
                    }
                    const int64_t wait_ms =
                        (look_at_opts_.settle_ms > 0)
                            ? (static_cast<int64_t>(dur_ms) + look_at_opts_.settle_ms)
                            : 0;
                    if (wait_ms > 0) {
                        sleepInterruptibleMs(wait_ms);
                    }

                    core::ArmStateMsg rd{};
                    if (readStateWithRetry(rd, 2)) {
                        any_readback = true;
                        pose_ = rd.gripper_pose;
                        current_id1_pulse_ = rd.servo_pulses[0];
                        last_actual = rd.servo_pulses[0];
                        last_err = static_cast<int16_t>(std::abs(last_actual - pulse));
                        if (last_err <= look_at_opts_.max_pulse_err) {
                            arrived = true;
                            std::cout << "[MOTIOND] kLookAtYaw OK deg=" << cmd.target_yaw_deg
                                      << " target=" << pulse << " actual=" << last_actual
                                      << " err=" << last_err << " attempt=" << attempt
                                      << " [EXEC]\n"
                                      << std::flush;
                            break;
                        }
                        const int16_t initial_err =
                            static_cast<int16_t>(std::abs(attempt_start - pulse));
                        if (look_at_opts_.settle_ms > 0 &&
                            last_err + kMinProgressPulses <= initial_err) {
                            int16_t best_err = last_err;
                            int stalled_polls = 0;
                            const auto poll_deadline = core::steadyNowMs() + extra_slew_budget_ms;
                            while ((running_flag_ == nullptr ||
                                    running_flag_->load(std::memory_order_acquire)) &&
                                   core::steadyNowMs() < poll_deadline) {
                                sleepInterruptibleMs(kPollStepMs);
                                core::ArmStateMsg prd{};
                                if (!readStateWithRetry(prd, 2)) {
                                    continue;
                                }
                                pose_ = prd.gripper_pose;
                                current_id1_pulse_ = prd.servo_pulses[0];
                                last_actual = prd.servo_pulses[0];
                                last_err = static_cast<int16_t>(std::abs(last_actual - pulse));
                                if (last_err <= look_at_opts_.max_pulse_err) {
                                    arrived = true;
                                    break;
                                }
                                if (last_err + kMinProgressPulses <= best_err) {
                                    best_err = last_err;
                                    stalled_polls = 0;
                                } else {
                                    ++stalled_polls;
                                    if (stalled_polls >= 2) {
                                        break;
                                    }
                                }
                            }
                            if (arrived) {
                                std::cout << "[MOTIOND] kLookAtYaw OK deg=" << cmd.target_yaw_deg
                                          << " target=" << pulse << " actual=" << last_actual
                                          << " err=" << last_err << " attempt=" << attempt
                                          << " [EXEC]\n"
                                          << std::flush;
                                break;
                            }
                        }
                        attempt_start = last_actual;
                        std::cerr << "[MOTIOND-WARN] kLookAtYaw readback mismatch attempt="
                                  << attempt << "/" << max_attempts << " target=" << pulse
                                  << " actual=" << last_actual << " err=" << last_err << "\n"
                                  << std::flush;
                    } else {
                        std::cerr << "[MOTIOND-WARN] kLookAtYaw 0x0B readback failed attempt="
                                  << attempt << "/" << max_attempts << "\n"
                                  << std::flush;
                    }
                }

                if (arrived) {
                    if (stats_ && stats_mu_) {
                        std::lock_guard<std::mutex> sl(*stats_mu_);
                        ++stats_->look_at_readback_ok;
                    }
                } else {
                    if (stats_ && stats_mu_) {
                        std::lock_guard<std::mutex> sl(*stats_mu_);
                        ++stats_->look_at_readback_fail;
                    }
                    out_ack.result = any_readback ? core::ErrorCode::kHardwareFault
                                                  : core::ErrorCode::kTimeout;
                    out_ack.state = core::CmdAckState::kRejected;
                    return core::Status::Error(
                        out_ack.result,
                        any_readback ? "kLookAtYaw ID1 readback did not converge"
                                     : "kLookAtYaw 0x0B readback timed out");
                }
                break;
            }
            case core::SkillAction::kHome:
                tracking_active_ = false;
                if (execute_ && driver_ != nullptr) {
                    (void)driver_->moveToPose(home_pose_, 1200);
                    torque_enabled_ = true;
                }
                pose_ = home_pose_;
                current_id1_pulse_ = algo::DoaYawMapper::yawDegToPulse(
                    safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm, pose_.y_mm));
                break;
            case core::SkillAction::kStop:
            case core::SkillAction::kEmergencyTorqueOff:
                tracking_active_ = false;
                if (execute_ && driver_ != nullptr &&
                    cmd.action == core::SkillAction::kEmergencyTorqueOff) {
                    (void)driver_->setTorque(false);
                    torque_enabled_ = false;
                }
                break;
            case core::SkillAction::kTrackBookStart:
                tracking_active_ = true;
                break;
            case core::SkillAction::kTrackBookStop:
                tracking_active_ = false;
                break;
            case core::SkillAction::kSetLightPwm:
                light_percent_ = std::min<uint8_t>(cmd.light_percent, 100);
                if (execute_ && relay_ != nullptr) {
                    (void)relay_->setPercent(light_percent_);
                }
                break;
            case core::SkillAction::kSetPrivacyCover:
            case core::SkillAction::kGentleNudge:
            case core::SkillAction::kSpeakText:
                break;
        }
        return core::Status::Ok();
    }

    core::Status executeServoStep(const core::BookOffsetMsg& offset) override {
        core::ArmPose cur{};
        {
            std::lock_guard<std::mutex> lock(mu_);
            if (!tracking_active_) {
                return core::Status::Ok();
            }
            cur = pose_;
        }
        const auto step = servo_.computeStep(cur, offset);
        if (!step.should_move) {
            return core::Status::Ok();
        }
        const auto st = guard_.validatePose(step.next_pose, step.duration_ms);
        if (!st.ok()) {
            return st;
        }
        std::lock_guard<std::mutex> lock(mu_);
        if (!tracking_active_) {
            return core::Status::Ok();
        }
        if (execute_ && driver_ != nullptr) {
            const auto drv_st = driver_->moveToPose(step.next_pose, step.duration_ms);
            if (!drv_st.ok()) {
                return drv_st;
            }
            torque_enabled_ = true;
        }
        pose_ = step.next_pose;
        current_id1_pulse_ = algo::DoaYawMapper::yawDegToPulse(
            safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm, pose_.y_mm));
        return core::Status::Ok();
    }

    core::ArmPose currentPose() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return pose_;
    }

    uint8_t currentLightPercent() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return light_percent_;
    }

private:
    bool readStateWithRetry(core::ArmStateMsg& out_state, int attempts) {
        if (driver_ == nullptr) {
            return false;
        }
        const int n = std::max(1, attempts);
        for (int i = 0; i < n; ++i) {
            if (driver_->getCurrentState(out_state, look_at_opts_.readback_timeout_ms).ok()) {
                return true;
            }
            if (i + 1 < n && look_at_opts_.settle_ms > 0) {
                sleepInterruptibleMs(std::min<int64_t>(look_at_opts_.settle_ms, 100));
            }
        }
        return false;
    }

    void sleepInterruptibleMs(int64_t total_ms) const {
        if (total_ms <= 0) {
            return;
        }
        const core::SteadyMs end_ms = core::steadyNowMs() + total_ms;
        while (core::steadyNowMs() < end_ms) {
            if (running_flag_ != nullptr && !running_flag_->load(std::memory_order_acquire)) {
                break;
            }
            const int64_t remain = end_ms - core::steadyNowMs();
            const int64_t slice = std::min<int64_t>(remain, 25);
            if (slice > 0) {
                std::this_thread::sleep_for(std::chrono::milliseconds(slice));
            }
        }
    }

    core::ArmPose buildLowTorqueFoldbackPose(const core::ArmPose& cur,
                                             float cur_reach_mm) const noexcept {
        core::ArmPose cand = cur;
        const float target_r = std::min(220.0f, look_at_opts_.max_radius_mm - 20.0f);
        if (cur_reach_mm > 1e-3f && target_r > 80.0f) {
            const float scale = target_r / cur_reach_mm;
            cand.x_mm = cur.x_mm * scale;
            cand.y_mm = cur.y_mm * scale;
        }
        cand.z_mm = std::clamp(cur.z_mm, 150.0f, 260.0f);
        cand.pitch_deg = std::clamp(cur.pitch_deg, -65.0f, -25.0f);
        cand.roll_deg = 0.0f;
        if (guard_.validatePose(cand, 1000).ok() &&
            safety::SafetyGuard::computeHorizontalRadiusMm(cand.x_mm, cand.y_mm) <=
                look_at_opts_.max_radius_mm) {
            return cand;
        }
        return home_pose_;
    }

    execution::NexArmDriver* driver_;
    hal::LcusRelayLight* relay_;
    safety::SafetyGuard guard_;
    algo::VisualServoController servo_;
    bool execute_;
    LookAtGuardOptions look_at_opts_{};
    const std::atomic<bool>* running_flag_ = nullptr;
    std::shared_ptr<MotionDaemonStats> stats_;
    std::mutex* stats_mu_ = nullptr;
    mutable std::mutex mu_;
    core::ArmPose home_pose_{93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f};
    core::ArmPose pose_{93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f};
    int16_t current_id1_pulse_ = 2048;
    uint8_t light_percent_ = 0;
    bool tracking_active_ = false;
    bool torque_enabled_ = false;
};

core::UdsHubConfig makeHubConfig(const MotionDaemonConfig& cfg) {
    core::UdsHubConfig hub_cfg;
    hub_cfg.socket_path = cfg.socket_path;
    hub_cfg.hub_process_id = core::ProcessId::kMotiond;
    hub_cfg.epoll_wait_ms = 25;
    return hub_cfg;
}

core::UdsClientConfig makeClientConfig(const std::string& socket_path, core::ProcessId pid) {
    core::UdsClientConfig cfg;
    cfg.socket_path = socket_path;
    cfg.process_id = pid;
    cfg.reconnect_interval_ms = 30;
    cfg.epoll_wait_ms = 25;
    return cfg;
}

skills::VlmIntent toSkillIntent(cognition::ModelIntent intent) noexcept {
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

skills::VoiceCommandType toSkillVoiceType(core::AudioVoiceKind kind) noexcept {
    switch (kind) {
        case core::AudioVoiceKind::kWake:
            return skills::VoiceCommandType::kWake;
        case core::AudioVoiceKind::kStop:
            return skills::VoiceCommandType::kStop;
        case core::AudioVoiceKind::kResume:
            return skills::VoiceCommandType::kResume;
        case core::AudioVoiceKind::kTidyDesk:
            return skills::VoiceCommandType::kTidyDesk;
    }
    return skills::VoiceCommandType::kWake;
}

}  // namespace

// ============================================================================
// 1. MotionDaemon
// ============================================================================
MotionDaemon::MotionDaemon(MotionDaemonConfig cfg)
    : cfg_(std::move(cfg)),
      hub_(makeHubConfig(cfg_)),
      watchdog_(MotionWatchdogConfig{cfg_.watchdog_timeout_ms, cfg_.watchdog_timeout_ms,
                                     cfg_.watchdog_timeout_ms}) {
    if (cfg_.mock_mode ||
        (safety::NightGuard::isActive(cfg_.sim_silent) &&
         cfg_.arm_transport_override == nullptr && !cfg_.execute)) {
        executor_ = std::make_shared<MockArmExecutor>(cfg_.safety_limits, cfg_.servo_cfg);
    }
}

MotionDaemon::~MotionDaemon() {
    stop();
}

core::Status MotionDaemon::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return core::Status::Error(core::ErrorCode::kAlreadyExists, "MotionDaemon already running");
    }

    const bool night_silent = safety::NightGuard::isActive(cfg_.sim_silent);
    if (night_silent && cfg_.arm_transport_override == nullptr) {
        if (cfg_.execute) {
            running_.store(false, std::memory_order_release);
            return core::Status::Error(
                core::ErrorCode::kSafetyViolation,
                "[NIGHT-GUARD] MotionDaemon physical execute forbidden in silent-night mode");
        }
        if (!executor_) {
            executor_ = std::make_shared<MockArmExecutor>(cfg_.safety_limits, cfg_.servo_cfg);
        }
    }

    if (!cfg_.mock_mode && !executor_) {
        arm_transport_ = cfg_.arm_transport_override;
        if (arm_transport_ == nullptr) {
            arm_transport_ =
                std::make_shared<hal::PosixSerialTransport>(cfg_.serial_port, cfg_.serial_baud);
        }
        if (cfg_.execute && !arm_transport_->isOpen()) {
            const auto st = arm_transport_->open();
            if (!st.ok()) {
                running_.store(false, std::memory_order_release);
                return st;
            }
        }
        arm_driver_ = std::make_unique<execution::NexArmDriver>(
            *arm_transport_, safety::SafetyGuard(cfg_.safety_limits));
        core::ArmPose init_pose{93.0f, 0.0f, 149.0f, -28.4f, 0.0f, -30.0f};
        int16_t init_id1 = 2048;
        if (cfg_.execute && arm_driver_->isConnected()) {
            core::ArmStateMsg arm_st{};
            for (int attempt = 0; attempt < 4; ++attempt) {
                if (arm_driver_->getCurrentState(arm_st, cfg_.look_at_readback_timeout_ms).ok()) {
                    init_pose = arm_st.gripper_pose;
                    init_id1 = arm_st.servo_pulses[0];
                    break;
                }
                if (attempt + 1 < 4 && cfg_.look_at_settle_ms > 0) {
                    std::this_thread::sleep_for(
                        std::chrono::milliseconds(std::min<int64_t>(cfg_.look_at_settle_ms, 250)));
                }
            }
        }
        if (!cfg_.relay_port.empty() && !night_silent) {
            relay_serial_ =
                std::make_shared<hal::PosixSerialTransport>(cfg_.relay_port, cfg_.relay_baud);
            if (cfg_.execute) {
                if (relay_serial_->open().ok()) {
                    relay_ = std::make_unique<hal::LcusRelayLight>(relay_serial_);
                }
            } else {
                relay_ = std::make_unique<hal::LcusRelayLight>(relay_serial_);
            }
        }
        LookAtGuardOptions look_opts{};
        look_opts.max_radius_mm = cfg_.look_at_max_radius_mm;
        look_opts.settle_ms = cfg_.look_at_settle_ms;
        look_opts.max_pulse_err = cfg_.look_at_max_pulse_err;
        look_opts.max_attempts = cfg_.look_at_max_attempts;
        look_opts.readback_timeout_ms = cfg_.look_at_readback_timeout_ms;
        executor_ = std::make_shared<RealMotionArmExecutor>(
            arm_driver_.get(), relay_.get(), cfg_.safety_limits, cfg_.servo_cfg, cfg_.execute,
            look_opts, &running_, motion_stats_, &motion_stats_mu_, init_pose, init_id1);
    }

    hub_.setOnPeerConnected([this](const core::UdsPeerInfo& peer) {
        const auto act = watchdog_.onPeerConnected(peer, core::steadyNowMs());
        if (act.hasAnyEffect()) {
            applyWatchdogAction(act);
        }
    });

    hub_.setOnPeerDisconnected([this](const core::UdsPeerInfo& peer) {
        const auto act = watchdog_.onPeerDisconnected(peer, core::steadyNowMs());
        if (act.hasAnyEffect()) {
            applyWatchdogAction(act);
        }
    });

    subs_.push_back(hub_.subscribeTyped<core::HeartbeatMsg>(
        core::TopicId::kSysHeartbeat, [this](const core::HeartbeatMsg& hb) {
            watchdog_.onHeartbeat(hb, core::steadyNowMs());
        }));

    subs_.push_back(hub_.subscribeTyped<core::HeadPoseMsg>(
        core::TopicId::kPerceptionHeadPose, [this](const core::HeadPoseMsg& hp) {
            std::lock_guard<std::mutex> lock(head_mu_);
            latest_head_ = hp;
        }));

    subs_.push_back(hub_.subscribeTyped<core::BookOffsetMsg>(
        core::TopicId::kPerceptionBookOffset, [this](const core::BookOffsetMsg& offset) {
            handleBookOffset(offset);
        }));

    subs_.push_back(hub_.subscribeTyped<core::SkillCmdMsg>(
        core::TopicId::kMotionSkillCmd, [this](const core::SkillCmdMsg& cmd) {
            {
                std::lock_guard<std::mutex> lock(queue_mu_);
                pending_cmds_.push_back(cmd);
            }
            queue_cv_.notify_one();
        }));

    const core::Status st = hub_.start();
    if (!st.ok()) {
        subs_.clear();
        running_.store(false, std::memory_order_release);
        return st;
    }

    ctrl_thread_ = std::thread(&MotionDaemon::controlLoop, this);
    return core::Status::Ok();
}

void MotionDaemon::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (!was_running && !ctrl_thread_.joinable()) {
        return;
    }

    queue_cv_.notify_all();
    if (ctrl_thread_.joinable()) {
        ctrl_thread_.join();
    }

    subs_.clear();
    hub_.stop();

    if (arm_transport_) {
        arm_transport_->close();
    }
    if (relay_serial_) {
        relay_serial_->close();
    }
}

MotionDaemonStats MotionDaemon::motionStats() const {
    std::lock_guard<std::mutex> lock(motion_stats_mu_);
    return motion_stats_ ? *motion_stats_ : MotionDaemonStats{};
}

void MotionDaemon::applyWatchdogAction(const WatchdogAction& action) {
    if (action.stop_arm || action.stop_tracking || action.turn_off_lamp) {
        std::lock_guard<std::mutex> lock(exec_mu_);
        const core::SteadyMs now = core::steadyNowMs();
        if (action.stop_arm || action.stop_tracking) {
            tracking_active_.store(false, std::memory_order_release);
            core::SkillCmdMsg stop_cmd{};
            stop_cmd.issued_ms = now;
            stop_cmd.ttl_ms = 2000;
            stop_cmd.action = core::SkillAction::kStop;
            core::SkillCmdAckMsg ack{};
            (void)executor_->executeCommand(stop_cmd, ack);
        }
        if (action.turn_off_lamp) {
            core::SkillCmdMsg off_cmd{};
            off_cmd.issued_ms = now;
            off_cmd.ttl_ms = 2000;
            off_cmd.action = core::SkillAction::kSetLightPwm;
            off_cmd.light_percent = 0;
            core::SkillCmdAckMsg ack{};
            (void)executor_->executeCommand(off_cmd, ack);
        }
    }

    for (const auto& ev : action.safety_events) {
        (void)hub_.publishTyped(core::TopicId::kSafetyEvent, ev);
    }
    publishArmStateSnapshot(core::steadyNowMs());
}

void MotionDaemon::handleBookOffset(const core::BookOffsetMsg& offset) {
    if (!running_.load(std::memory_order_acquire) ||
        !tracking_active_.load(std::memory_order_acquire)) {
        return;
    }
    if (watchdog_.isBrainFaultLatched() || watchdog_.isVisionDegraded()) {
        return;
    }

    std::lock_guard<std::mutex> lock(exec_mu_);
    if (!tracking_active_.load(std::memory_order_acquire)) {
        return;
    }
    const core::SteadyMs now_ms =
        (offset.timestamp_ms > 0) ? offset.timestamp_ms : core::steadyNowMs();
    if (last_servo_ms_ != 0 && (now_ms - last_servo_ms_) < cfg_.servo_min_interval_ms) {
        return;
    }
    last_servo_ms_ = now_ms;
    (void)executor_->executeServoStep(offset);
}

void MotionDaemon::handleSkillCmd(const core::SkillCmdMsg& cmd) {
    const core::SteadyMs now_ms = core::steadyNowMs();
    core::SkillCmdAckMsg ack{};
    ack.cmd_seq = cmd.cmd_seq;
    ack.timestamp_ms = now_ms;

    // 方案 2A：motiond 严禁处理音频指令，确保音频故障域与高保活控臂底盘解耦
    if (cmd.action == core::SkillAction::kSpeakText) {
        ack.result = core::ErrorCode::kNotSupported;
        ack.state = core::CmdAckState::kRejected;
        (void)hub_.publishTyped(core::TopicId::kMotionCmdAck, ack);
        return;
    }

    if (cmd.ttl_ms > 0 && cmd.issued_ms > 0 &&
        (now_ms - cmd.issued_ms) > static_cast<int64_t>(cmd.ttl_ms)) {
        ack.result = core::ErrorCode::kTimeout;
        ack.state = core::CmdAckState::kExpired;
        (void)hub_.publishTyped(core::TopicId::kMotionCmdAck, ack);
        return;
    }

    if (!watchdog_.isCommandAllowed(cmd.action)) {
        ack.result = core::ErrorCode::kSafetyViolation;
        ack.safety_code = core::SafetyViolationCode::kHeartbeatTimeout;
        ack.state = core::CmdAckState::kRejected;
        (void)hub_.publishTyped(core::TopicId::kMotionCmdAck, ack);
        return;
    }

    // L3 头部防撞球校验
    if (cmd.action == core::SkillAction::kMovePose) {
        core::HeadPoseMsg head{};
        {
            std::lock_guard<std::mutex> lock(head_mu_);
            head = latest_head_;
        }
        if (head.valid != 0 && head.head_center_3d.valid != 0 &&
            (now_ms - head.timestamp_ms) < 2000) {
            const float dx = cmd.target_pose.x_mm - head.head_center_3d.x_mm;
            const float dy = cmd.target_pose.y_mm - head.head_center_3d.y_mm;
            const float dz = cmd.target_pose.z_mm - head.head_center_3d.z_mm;
            const float dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            const float min_dist = head.head_radius_mm + 40.0f;
            if (dist < min_dist) {
                ack.result = core::ErrorCode::kSafetyViolation;
                ack.safety_code = core::SafetyViolationCode::kHeadExclusionZone;
                ack.state = core::CmdAckState::kRejected;
                (void)hub_.publishTyped(core::TopicId::kMotionCmdAck, ack);

                core::SafetyEventMsg sev{};
                sev.timestamp_ms = now_ms;
                sev.code = core::SafetyViolationCode::kHeadExclusionZone;
                sev.severity = 2;
                sev.source_layer = core::SafetyLayer::kExecutionFinalGate;
                sev.related_cmd_seq = cmd.cmd_seq;
                sev.measured_value = dist;
                sev.limit_value = min_dist;
                std::snprintf(sev.detail, sizeof(sev.detail),
                              "L3 head exclusion zone violated");
                (void)hub_.publishTyped(core::TopicId::kSafetyEvent, sev);
                return;
            }
        }
    }

    core::Status exec_st;
    {
        std::lock_guard<std::mutex> lock(exec_mu_);
        exec_st = executor_->executeCommand(cmd, ack);
        if (exec_st.ok()) {
            if (cmd.action == core::SkillAction::kTrackBookStart) {
                tracking_active_.store(true, std::memory_order_release);
            } else if (cmd.action == core::SkillAction::kTrackBookStop ||
                       cmd.action == core::SkillAction::kStop ||
                       cmd.action == core::SkillAction::kHome ||
                       cmd.action == core::SkillAction::kEmergencyTorqueOff) {
                tracking_active_.store(false, std::memory_order_release);
            }
        }
    }

    if (exec_st.ok()) {
        (void)watchdog_.tryClearBrainFault(cmd.action);
    }

    // Publish latest 0x0B arm state BEFORE CmdAck so BrainDaemon's PickPlaceSkill observes
    // real claw_deg readback when evaluating kClosingClaw / kLifting completion.
    publishArmStateSnapshot(now_ms);
    (void)hub_.publishTyped(core::TopicId::kMotionCmdAck, ack);
}

void MotionDaemon::publishArmStateSnapshot(core::SteadyMs now_ms) {
    core::ArmStateMsg st{};
    st.timestamp_ms = now_ms;
    st.link_ok = 1;
    st.is_moving = tracking_active_.load(std::memory_order_acquire) ? 1 : 0;
    {
        std::lock_guard<std::mutex> lock(exec_mu_);
        st.gripper_pose = executor_->currentPose();
        st.light_percent = executor_->currentLightPercent();
    }
    st.reserved[0] = watchdog_.isBrainFaultLatched() ? 1 : 0;
    st.reserved[1] = watchdog_.isVisionDegraded() ? 1 : 0;
    (void)hub_.publishTyped(core::TopicId::kMotionArmState, st);
}

void MotionDaemon::controlLoop() {
    core::SteadyMs last_arm_state_ms = 0;

    while (running_.load(std::memory_order_acquire)) {
        std::deque<core::SkillCmdMsg> batch;
        {
            std::unique_lock<std::mutex> lock(queue_mu_);
            if (pending_cmds_.empty()) {
                queue_cv_.wait_for(lock, std::chrono::milliseconds(20), [this]() {
                    return !running_.load(std::memory_order_acquire) || !pending_cmds_.empty();
                });
            }
            if (!running_.load(std::memory_order_acquire) && pending_cmds_.empty()) {
                break;
            }
            batch.swap(pending_cmds_);
        }

        for (const auto& cmd : batch) {
            if (!running_.load(std::memory_order_acquire)) {
                break;
            }
            handleSkillCmd(cmd);
        }

        const core::SteadyMs now_ms = core::steadyNowMs();
        const auto wd_act = watchdog_.checkTimeouts(now_ms);
        if (wd_act.hasAnyEffect()) {
            applyWatchdogAction(wd_act);
        }

        if (last_arm_state_ms == 0 || (now_ms - last_arm_state_ms) >= cfg_.arm_state_interval_ms) {
            last_arm_state_ms = now_ms;
            publishArmStateSnapshot(now_ms);
        }
    }
}

// ============================================================================
// 2. BrainDaemon
// ============================================================================
BrainDaemon::BrainDaemon(BrainDaemonConfig cfg)
    : cfg_(std::move(cfg)),
      safety_guard_(cfg_.safety_limits),
      harness_(safety_guard_,
               nullptr,
               std::make_shared<cognition::RuleFallbackProvider>(cfg_.fallback_cfg),
               cfg_.harness_cfg),
      bus_(makeClientConfig(cfg_.socket_path, core::ProcessId::kBraind)),
      registry_(skills::SkillRegistryConfig{5000, cfg_.reading_cfg.default_cmd_ttl_ms}),
      reading_debouncer_(cfg_.reading_debounce_cfg) {
    auto reading = std::make_unique<skills::ReadingAssistSkill>(safety_guard_, cfg_.reading_cfg);
    reading_skill_ = reading.get();
    (void)registry_.registerSkill(std::move(reading));
    if (cfg_.enable_curiosity) {
        (void)registry_.registerSkill(
            std::make_unique<skills::PostReadingCuriositySkill>(safety_guard_, cfg_.curiosity_cfg));
    }
    if (cfg_.enable_pick_place) {
        algo::HomographyMapper homography = cfg_.homography_override;
        if (!homography.isValid() && !cfg_.homography_path.empty()) {
            const auto hst = homography.loadFromFile(cfg_.homography_path);
            if (!hst.ok()) {
                std::cerr << "[BRAIND-WARN] Failed to load homography " << cfg_.homography_path
                          << ": " << hst.message << "\n"
                          << std::flush;
            }
        }
        auto pick = std::make_unique<skills::PickPlaceSkill>(safety_guard_, std::move(homography),
                                                             cfg_.pick_place_cfg);
        pick_place_skill_ = pick.get();
        (void)registry_.registerSkill(std::move(pick));
    }
}

BrainDaemon::~BrainDaemon() {
    stop();
}

core::Status BrainDaemon::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return core::Status::Error(core::ErrorCode::kAlreadyExists, "BrainDaemon already running");
    }

    const core::Status hst = harness_.start();
    if (!hst.ok()) {
        running_.store(false, std::memory_order_release);
        return hst;
    }

    subs_.push_back(bus_.subscribeTyped<core::SceneStateMsg>(
        core::TopicId::kPerceptionSceneState, [this](const core::SceneStateMsg& scene) {
            enqueueEvent(scene, false);
        }));

    subs_.push_back(bus_.subscribeTyped<core::DeskObjectsMsg>(
        core::TopicId::kPerceptionDeskObjects, [this](const core::DeskObjectsMsg& objects) {
            enqueueEvent(objects, false);
        }));

    subs_.push_back(bus_.subscribeTyped<core::BookOffsetMsg>(
        core::TopicId::kPerceptionWristTarget, [this](const core::BookOffsetMsg& offset) {
            enqueueEvent(WristTargetEvent{offset}, false);
        }));

    subs_.push_back(bus_.subscribeTyped<core::ArmStateMsg>(
        core::TopicId::kMotionArmState, [this](const core::ArmStateMsg& arm) {
            enqueueEvent(arm, false);
        }));

    subs_.push_back(bus_.subscribeTyped<core::AudioVoiceEventMsg>(
        core::TopicId::kAudioVoiceEvent, [this](const core::AudioVoiceEventMsg& av) {
            skills::VoiceCommandEvent vcmd{};
            vcmd.timestamp_ms = (av.timestamp_ms > 0) ? av.timestamp_ms : core::steadyNowMs();
            vcmd.type = toSkillVoiceType(av.kind);
            vcmd.has_doa = (av.has_doa != 0);
            vcmd.doa_angle_deg = av.doa_angle_deg;
            const bool high = (vcmd.type == skills::VoiceCommandType::kStop);
            enqueueEvent(vcmd, high);
        }));

    subs_.push_back(bus_.subscribeTyped<core::SkillCmdAckMsg>(
        core::TopicId::kMotionCmdAck, [this](const core::SkillCmdAckMsg& ack) {
            enqueueEvent(ack, false);
        }));

    subs_.push_back(bus_.subscribeTyped<core::SafetyEventMsg>(
        core::TopicId::kSafetyEvent, [this](const core::SafetyEventMsg& sev) {
            enqueueEvent(sev, sev.severity >= 2);
        }));

    subs_.push_back(bus_.subscribeTyped<core::HeartbeatMsg>(
        core::TopicId::kSysHeartbeat, [this](const core::HeartbeatMsg& hb) {
            if (hb.process_id == core::ProcessId::kVisiond) {
                const uint32_t prev = last_vision_hb_seq_.exchange(hb.seq, std::memory_order_acq_rel);
                if (hb.state == core::ProcessState::kInit || hb.seq <= prev) {
                    enqueueEvent(VisionRestartEvent{hb.seq}, false);
                }
            }
        }));

    const core::Status bst = bus_.start();
    if (!bst.ok()) {
        subs_.clear();
        harness_.stop();
        running_.store(false, std::memory_order_release);
        return bst;
    }

    brain_thread_ = std::thread(&BrainDaemon::brainLoop, this);
    hb_thread_ = std::thread(&BrainDaemon::heartbeatLoop, this);
    return core::Status::Ok();
}

void BrainDaemon::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (!was_running && !brain_thread_.joinable() && !hb_thread_.joinable()) {
        return;
    }

    event_cv_.notify_all();
    if (hb_thread_.joinable()) {
        hb_thread_.join();
    }
    if (brain_thread_.joinable()) {
        brain_thread_.join();
    }

    subs_.clear();
    bus_.stop();
    harness_.stop();
    global_shm_.reset();
    wrist_shm_.reset();
}

BrainDaemonStats BrainDaemon::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    return stats_;
}

void BrainDaemon::enqueueEvent(BrainEvent ev, bool high_priority) {
    if (!running_.load(std::memory_order_acquire)) {
        return;
    }
    {
        std::lock_guard<std::mutex> lock(event_mu_);
        if (high_priority) {
            if (high_prio_queue_.size() >= 64U) {
                high_prio_queue_.pop_front();
            }
            high_prio_queue_.push_back(std::move(ev));
        } else {
            if (event_queue_.size() >= 64U) {
                event_queue_.pop_front();
            }
            event_queue_.push_back(std::move(ev));
        }
    }
    event_cv_.notify_one();
}

void BrainDaemon::ensureShmAttached(uint8_t camera_id, bool force_recheck) {
    const std::string& shm_name = (camera_id == 0) ? cfg_.global_shm_name : cfg_.wrist_shm_name;
    std::unique_ptr<core::ShmFramePool>& slot = (camera_id == 0) ? global_shm_ : wrist_shm_;
    if (shm_name.empty()) {
        return;
    }

    uint32_t disk_pid = 0;
    const core::Status pst = core::ShmFramePool::peekWriterPid(shm_name, disk_pid);
    if (!pst.ok() || disk_pid == 0) {
        return;
    }

    if (slot != nullptr && !force_recheck && slot->writerPid() == disk_pid) {
        return;
    }
    if (slot != nullptr && slot->writerPid() == disk_pid) {
        return;
    }

    const uint32_t old_pid = (slot != nullptr) ? slot->writerPid() : 0U;
    std::unique_ptr<core::ShmFramePool> next_pool;
    if (core::ShmFramePool::attach(shm_name, next_pool).ok() && next_pool != nullptr) {
        slot = std::move(next_pool);
        const uint32_t new_pid = slot->writerPid();
        {
            std::lock_guard<std::mutex> lock(stats_mu_);
            if (old_pid != 0 && old_pid != new_pid) {
                ++stats_.shm_reattaches;
            }
            if (camera_id == 0) {
                stats_.global_writer_pid = new_pid;
            } else {
                stats_.wrist_writer_pid = new_pid;
            }
        }
        std::cout << "[BRAIND] SHM attached " << shm_name << " writer_pid=" << old_pid << "->"
                  << new_pid << "\n"
                  << std::flush;
    }
}

void BrainDaemon::verifyShmKeyframe(const core::SceneStateMsg& scene) {
    if (scene.keyframe.seq == 0) {
        return;
    }
    const uint8_t cam = (scene.camera_id == 0) ? 0U : 1U;
    const bool seq_reset = (scene.keyframe.seq <= last_seen_frame_seq_[cam]);
    last_seen_frame_seq_[cam] = scene.keyframe.seq;

    ensureShmAttached(cam, seq_reset);

    std::unique_ptr<core::ShmFramePool>& pool = (cam == 0) ? global_shm_ : wrist_shm_;
    if (!pool) {
        return;
    }

    core::FrameMeta meta{};
    std::vector<uint8_t> pixels;
    core::Status st = pool->readFrame(scene.keyframe, meta, pixels);
    if (st.code == core::ErrorCode::kStaleFrame || st.code == core::ErrorCode::kNotConnected) {
        ensureShmAttached(cam, true);
        if (pool) {
            st = pool->readFrame(scene.keyframe, meta, pixels);
        }
    }
    if (st.ok()) {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.shm_frames_read;
        if (cam == 0) {
            stats_.global_writer_pid = pool->writerPid();
        } else {
            stats_.wrist_writer_pid = pool->writerPid();
        }
    }
}

void BrainDaemon::handleSceneOnBrainThread(core::SceneStateMsg scene) {
    if (scene.ambient_lux < 0.0f && cfg_.lux_override >= 0.0f) {
        scene.ambient_lux = cfg_.lux_override;
    }
    const bool raw_reading = (scene.has_person != 0 && scene.has_book != 0);
    if (scene.reading_debounced == 0) {
        scene.reading_debounced = reading_debouncer_.update(raw_reading, scene.timestamp_ms) ? 1 : 0;
    } else {
        (void)reading_debouncer_.update(raw_reading, scene.timestamp_ms);
    }

    verifyShmKeyframe(scene);

    {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.scenes_processed;
    }
    dispatchOutputs(registry_.onSceneState(scene), scene.timestamp_ms);

    // 若物理安全熔断到期请求全景复检且全局 SHM 能读到最新干净帧，则由 Brain 显式放行
    if (registry_.safetyReviewRequested()) {
        ensureShmAttached(0, true);
        if (global_shm_) {
            core::FrameMeta gmeta{};
            std::vector<uint8_t> gpix;
            if (global_shm_->readLatest(gmeta, gpix).ok() && scene.has_person == 0) {
                const core::SteadyMs now = core::steadyNowMs();
                dispatchOutputs(registry_.onSafetyCleared(now), now);
            }
        }
    }
}

void BrainDaemon::dispatchOutputs(skills::SkillStepOutput initial_out, core::SteadyMs now_ms) {
    std::deque<skills::SkillStepOutput> pending;
    pending.push_back(std::move(initial_out));

    while (!pending.empty() && running_.load(std::memory_order_acquire)) {
        auto out = std::move(pending.front());
        pending.pop_front();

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

            (void)harness_.submitAsync(
                std::move(mreq), [this](const cognition::HarnessResult& hres) {
                    if (!running_.load(std::memory_order_acquire)) {
                        return;
                    }
                    skills::VlmConfirmResult cres{};
                    cres.request_epoch = hres.response.request_epoch;
                    cres.intent = toSkillIntent(hres.response.decision.intent);
                    cres.degraded_to_fallback = hres.response.degraded_to_fallback;
                    cres.reply_tts = hres.response.decision.reply_tts;
                    enqueueEvent(VlmResultEvent{std::move(cres), core::steadyNowMs()}, false);
                });
        }

        for (const auto& cmd : out.cmds) {
            // 方案 2A：出口分流——语音走 kAudioTtsCmd 直达 audiod，运动/台灯走 kMotionSkillCmd
            if (cmd.action == core::SkillAction::kSpeakText) {
                core::AudioTtsCmdMsg tts{};
                tts.cmd_seq = cmd.cmd_seq;
                tts.cancel_current = 0;
                tts.timestamp_ms = now_ms;
                std::snprintf(tts.text, sizeof(tts.text), "%s", cmd.tts_text);
                if (bus_.publishTyped(core::TopicId::kAudioTtsCmd, tts).ok()) {
                    std::lock_guard<std::mutex> lock(stats_mu_);
                    ++stats_.tts_cmds_sent;
                }

                core::SkillCmdAckMsg local_ack{};
                local_ack.cmd_seq = cmd.cmd_seq;
                local_ack.timestamp_ms = now_ms;
                local_ack.result = core::ErrorCode::kOk;
                local_ack.state = core::CmdAckState::kCompleted;
                auto ack_out = registry_.onCmdAck(local_ack);
                if (!ack_out.cmds.empty() || ack_out.vlm_request.has_value() ||
                    ack_out.epoch_invalidated || !ack_out.domain_events.empty()) {
                    pending.push_back(std::move(ack_out));
                }
                continue;
            }

            if (bus_.publishTyped(core::TopicId::kMotionSkillCmd, cmd).ok()) {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.motion_cmds_sent;
            }

            if (cmd.action == core::SkillAction::kStop ||
                cmd.action == core::SkillAction::kEmergencyTorqueOff) {
                core::AudioTtsCmdMsg cancel_tts{};
                cancel_tts.cmd_seq = cmd.cmd_seq;
                cancel_tts.cancel_current = 1;
                cancel_tts.timestamp_ms = now_ms;
                (void)bus_.publishTyped(core::TopicId::kAudioTtsCmd, cancel_tts);
            }
        }
    }
    syncBrainStatsSnapshot();
}

void BrainDaemon::syncBrainStatsSnapshot() {
    std::lock_guard<std::mutex> lock(stats_mu_);
    stats_.active_skill = registry_.activeSkillName();
    stats_.active_skill_state = registry_.activeSkillStateName();
    if (pick_place_skill_ != nullptr) {
        stats_.pick_place_objects_tidied = pick_place_skill_->stats().objects_tidied;
    }
}

void BrainDaemon::publishClearLatchHandshake(core::SteadyMs now_ms) {
    if (!cfg_.clear_latch_on_start) {
        return;
    }
    // 使用保留 cmd_seq=0 发送显式安全停机确认，用于解除 motiond 重启前的看门狗锁存
    core::SkillCmdMsg clear_cmd{};
    clear_cmd.cmd_seq = 0;
    clear_cmd.issued_ms = now_ms;
    clear_cmd.ttl_ms = 2000;
    clear_cmd.action = core::SkillAction::kStop;
    (void)bus_.publishTyped(core::TopicId::kMotionSkillCmd, clear_cmd);
}

void BrainDaemon::heartbeatLoop() {
    uint32_t hb_seq = 0;
    while (running_.load(std::memory_order_acquire)) {
        const bool connected = bus_.isConnected();
        const bool prev_connected = was_bus_connected_.exchange(connected, std::memory_order_acq_rel);
        const core::SteadyMs now_ms = core::steadyNowMs();

        if (connected) {
            core::HeartbeatMsg hb{};
            hb.process_id = core::ProcessId::kBraind;
            hb.state = prev_connected ? core::ProcessState::kRunning : core::ProcessState::kInit;
            hb.seq = ++hb_seq;
            hb.timestamp_ms = now_ms;
            (void)bus_.publishTyped(core::TopicId::kSysHeartbeat, hb);

            if (!prev_connected) {
                publishClearLatchHandshake(now_ms);
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.heartbeat_interval_ms));
    }
}

void BrainDaemon::brainLoop() {
    while (running_.load(std::memory_order_acquire)) {
        std::optional<BrainEvent> ev;
        {
            std::unique_lock<std::mutex> lock(event_mu_);
            if (high_prio_queue_.empty() && event_queue_.empty()) {
                event_cv_.wait_for(lock, std::chrono::milliseconds(cfg_.tick_interval_ms), [this]() {
                    return !running_.load(std::memory_order_acquire) || !high_prio_queue_.empty() ||
                           !event_queue_.empty();
                });
            }
            if (!running_.load(std::memory_order_acquire) && high_prio_queue_.empty() &&
                event_queue_.empty()) {
                break;
            }
            if (!high_prio_queue_.empty()) {
                ev.emplace(std::move(high_prio_queue_.front()));
                high_prio_queue_.pop_front();
            } else if (!event_queue_.empty()) {
                ev.emplace(std::move(event_queue_.front()));
                event_queue_.pop_front();
            }
        }

        if (!running_.load(std::memory_order_acquire)) {
            break;
        }

        if (!ev.has_value()) {
            const core::SteadyMs t = core::steadyNowMs();
            dispatchOutputs(registry_.onTick(t), t);
            continue;
        }

        if (auto* scene = std::get_if<core::SceneStateMsg>(&*ev)) {
            handleSceneOnBrainThread(*scene);
        } else if (auto* desk = std::get_if<core::DeskObjectsMsg>(&*ev)) {
            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.desk_objects_processed;
            }
            dispatchOutputs(registry_.onDeskObjects(*desk), desk->timestamp_ms);
        } else if (auto* wrist = std::get_if<WristTargetEvent>(&*ev)) {
            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.wrist_targets_processed;
            }
            dispatchOutputs(registry_.onWristTargetOffset(wrist->offset),
                            wrist->offset.timestamp_ms);
        } else if (auto* arm = std::get_if<core::ArmStateMsg>(&*ev)) {
            registry_.syncArmPose(arm->gripper_pose);
        } else if (auto* voice = std::get_if<skills::VoiceCommandEvent>(&*ev)) {
            dispatchOutputs(registry_.onVoiceCommand(*voice), voice->timestamp_ms);
        } else if (auto* vlm = std::get_if<VlmResultEvent>(&*ev)) {
            dispatchOutputs(registry_.onVlmResult(vlm->result, vlm->now_ms), vlm->now_ms);
        } else if (auto* ack = std::get_if<core::SkillCmdAckMsg>(&*ev)) {
            dispatchOutputs(registry_.onCmdAck(*ack), ack->timestamp_ms);
        } else if (auto* sev = std::get_if<core::SafetyEventMsg>(&*ev)) {
            dispatchOutputs(registry_.onSafetyEvent(*sev), sev->timestamp_ms);
        } else if (std::get_if<VisionRestartEvent>(&*ev) != nullptr) {
            // 方案 3A：收到 visiond 新建连/心跳重排立即校验并重挂新 SHM inode
            ensureShmAttached(0, true);
            ensureShmAttached(1, true);
        } else if (auto* tick = std::get_if<TickEvent>(&*ev)) {
            dispatchOutputs(registry_.onTick(tick->now_ms), tick->now_ms);
        }
    }
}

// ============================================================================
// 3. VisionDaemon
// ============================================================================
VisionDaemon::VisionDaemon(VisionDaemonConfig cfg)
    : cfg_(std::move(cfg)),
      bus_(makeClientConfig(cfg_.socket_path, core::ProcessId::kVisiond)) {}

VisionDaemon::~VisionDaemon() {
    stop();
}

core::Status VisionDaemon::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return core::Status::Error(core::ErrorCode::kAlreadyExists, "VisionDaemon already running");
    }

    core::Status st = core::ShmFramePool::create(cfg_.global_shm_name, 0, cfg_.slot_count,
                                                 cfg_.slot_capacity, global_shm_, true);
    if (!st.ok()) {
        running_.store(false, std::memory_order_release);
        return st;
    }

    st = core::ShmFramePool::create(cfg_.wrist_shm_name, 1, cfg_.slot_count, cfg_.slot_capacity,
                                    wrist_shm_, true);
    if (!st.ok()) {
        global_shm_.reset();
        running_.store(false, std::memory_order_release);
        return st;
    }

    if (cfg_.mock_mode && cfg_.mock_scenario == "tidy") {
        {
            std::lock_guard<std::mutex> lock(tidy_mu_);
            mock_tidy_objects_ = {
                {"bottle", 0.25f, 0.25f, 200.0f, 0.0f, false},
                {"cup",    0.50f, 0.50f, 240.0f, 40.0f, false},
                {"mouse",  0.75f, 0.25f, 280.0f, 0.0f, false},
            };
        }
        subs_.push_back(bus_.subscribeTyped<core::ArmStateMsg>(
            core::TopicId::kMotionArmState, [this](const core::ArmStateMsg& arm) {
                std::lock_guard<std::mutex> lock(tidy_mu_);
                latest_arm_pose_ = arm.gripper_pose;
                if (arm.gripper_pose.claw_deg >= 0.0f && arm.gripper_pose.z_mm <= 135.0f) {
                    for (auto& obj : mock_tidy_objects_) {
                        if (!obj.picked &&
                            std::hypot(arm.gripper_pose.x_mm - obj.desk_x_mm,
                                       arm.gripper_pose.y_mm - obj.desk_y_mm) <= 50.0f) {
                            obj.picked = true;
                            break;
                        }
                    }
                }
            }));
    }

    st = bus_.start();
    if (!st.ok()) {
        subs_.clear();
        wrist_shm_.reset();
        global_shm_.reset();
        running_.store(false, std::memory_order_release);
        return st;
    }

    cap_thread_ = std::thread(&VisionDaemon::captureLoop, this);
    hb_thread_ = std::thread(&VisionDaemon::heartbeatLoop, this);
    return core::Status::Ok();
}

void VisionDaemon::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (!was_running && !cap_thread_.joinable() && !hb_thread_.joinable()) {
        return;
    }

    if (hb_thread_.joinable()) {
        hb_thread_.join();
    }
    if (cap_thread_.joinable()) {
        cap_thread_.join();
    }

    subs_.clear();
    bus_.stop();
    wrist_shm_.reset();
    global_shm_.reset();
}

void VisionDaemon::heartbeatLoop() {
    uint32_t hb_seq = 0;
    bool sent_init = false;
    while (running_.load(std::memory_order_acquire)) {
        if (bus_.isConnected()) {
            core::HeartbeatMsg hb{};
            hb.process_id = core::ProcessId::kVisiond;
            hb.state = sent_init ? core::ProcessState::kRunning : core::ProcessState::kInit;
            hb.seq = ++hb_seq;
            hb.timestamp_ms = core::steadyNowMs();
            if (bus_.publishTyped(core::TopicId::kSysHeartbeat, hb).ok()) {
                sent_init = true;
            }
        } else {
            sent_init = false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.heartbeat_interval_ms));
    }
}

void VisionDaemon::captureLoop() {
    const int fps = std::max(1, cfg_.fps);
    const int64_t period_ms = 1000 / fps;
    const uint32_t pid = static_cast<uint32_t>(::getpid());

    constexpr uint32_t kMockW = 64;
    constexpr uint32_t kMockH = 48;
    const std::size_t frame_bytes = std::min<std::size_t>(kMockW * kMockH * 3U, cfg_.slot_capacity);
    std::vector<uint8_t> pixels(frame_bytes, 0x2AU);
    uint32_t frame_seq = 0;

    while (running_.load(std::memory_order_acquire)) {
        const core::SteadyMs now_ms = core::steadyNowMs();
        ++frame_seq;
        if (pixels.size() >= 8U) {
            std::memcpy(pixels.data(), &pid, sizeof(pid));
            std::memcpy(pixels.data() + 4, &frame_seq, sizeof(frame_seq));
        }

        core::FrameMeta gmeta{};
        gmeta.width = kMockW;
        gmeta.height = kMockH;
        gmeta.stride = kMockW * 3U;
        gmeta.format = core::PixelFormat::kBgr888;
        gmeta.camera_id = 0;
        gmeta.timestamp_ms = now_ms;
        core::FrameRef gref{};
        if (global_shm_) {
            (void)global_shm_->writeFrame(gmeta, pixels.data(), pixels.size(), gref);
        }

        core::FrameMeta wmeta = gmeta;
        wmeta.camera_id = 1;
        core::FrameRef wref{};
        if (wrist_shm_) {
            (void)wrist_shm_->writeFrame(wmeta, pixels.data(), pixels.size(), wref);
        }

        if (bus_.isConnected()) {
            core::SceneStateMsg scene{};
            scene.timestamp_ms = now_ms;
            scene.keyframe = wref;
            scene.camera_id = 1;
            scene.ambient_lux = 12.0f;

            if (cfg_.mock_scenario == "reading") {
                scene.has_person = 1;
                scene.has_book = 1;
                scene.book_center_3d = {220.0f, -15.0f, 95.0f, 1, {0, 0, 0}};
            } else if (cfg_.mock_scenario == "phone") {
                scene.has_person = 1;
                scene.has_phone = 1;
            }
            (void)bus_.publishTyped(core::TopicId::kPerceptionSceneState, scene);

            if (scene.has_book != 0) {
                core::BookOffsetMsg off{};
                off.timestamp_ms = now_ms;
                off.seq = frame_seq;
                off.dx_norm = 0.25f;
                off.dy_norm = -0.10f;
                off.area_ratio = 0.12f;
                off.confidence = 0.90f;
                off.valid = 1;
                off.camera_id = 1;
                (void)bus_.publishTyped(core::TopicId::kPerceptionBookOffset, off);
            }

            if (cfg_.mock_scenario == "tidy") {
                core::DeskObjectsMsg desk_msg{};
                desk_msg.timestamp_ms = now_ms;
                desk_msg.seq = frame_seq;
                desk_msg.camera_id = 0;

                core::BookOffsetMsg wrist_off{};
                wrist_off.timestamp_ms = now_ms;
                wrist_off.seq = frame_seq;
                wrist_off.camera_id = 1;
                wrist_off.valid = 0;

                {
                    std::lock_guard<std::mutex> lock(tidy_mu_);
                    const MockTidyObject* nearest = nullptr;
                    float best_dist = 1e9f;
                    for (const auto& obj : mock_tidy_objects_) {
                        if (obj.picked) {
                            continue;
                        }
                        if (desk_msg.count < core::kMaxDeskObjects) {
                            auto& item = desk_msg.items[desk_msg.count++];
                            item.u_norm = obj.u_norm;
                            item.v_norm = obj.v_norm;
                            item.confidence = 0.92f;
                            const std::size_t n =
                                std::min(obj.label.size(), sizeof(item.label) - 1);
                            std::memcpy(item.label, obj.label.data(), n);
                            item.label[n] = '\0';
                        }
                        const float dist = std::hypot(latest_arm_pose_.x_mm - obj.desk_x_mm,
                                                      latest_arm_pose_.y_mm - obj.desk_y_mm);
                        if (dist < best_dist) {
                            best_dist = dist;
                            nearest = &obj;
                        }
                    }

                    if (nearest != nullptr && best_dist <= 120.0f) {
                        // 与默认 VisualServoConfig(x_sign=-1, y_sign=-1) 匹配：
                        // dy_norm < 0 使 +X 前伸，dx_norm < 0 使 +Y 左移，闭环收敛入死区
                        wrist_off.dx_norm = std::clamp(
                            (latest_arm_pose_.y_mm - nearest->desk_y_mm) / 100.0f, -1.0f, 1.0f);
                        wrist_off.dy_norm = std::clamp(
                            (latest_arm_pose_.x_mm - nearest->desk_x_mm) / 100.0f, -1.0f, 1.0f);
                        wrist_off.area_ratio = 0.10f;
                        wrist_off.confidence = 0.90f;
                        wrist_off.valid = 1;
                    }
                }

                (void)bus_.publishTyped(core::TopicId::kPerceptionDeskObjects, desk_msg);
                if (wrist_off.valid != 0) {
                    (void)bus_.publishTyped(core::TopicId::kPerceptionWristTarget, wrist_off);
                }
            }
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(period_ms));
    }
}

// ============================================================================
// 4. AudioDaemon
// ============================================================================
AudioDaemon::AudioDaemon(AudioDaemonConfig cfg)
    : cfg_(std::move(cfg)),
      bus_(makeClientConfig(cfg_.socket_path, core::ProcessId::kAudiod)),
      doa_mapper_(cfg_.doa_yaw_cfg) {}

AudioDaemon::~AudioDaemon() {
    stop();
}

core::Status AudioDaemon::start() {
    bool expected = false;
    if (!running_.compare_exchange_strong(expected, true, std::memory_order_acq_rel)) {
        return core::Status::Error(core::ErrorCode::kAlreadyExists, "AudioDaemon already running");
    }

    const bool night_silent = safety::NightGuard::isActive(cfg_.sim_silent);
    execution::AsyncTtsConfig tts_cfg{};
    tts_cfg.audio_cfg.device_name = cfg_.alsa_device;
    tts_cfg.audio_cfg.direction = hal::AudioDirection::kPlayback;
    tts_cfg.audio_cfg.enable_es8388_i2c_fix = !night_silent && cfg_.enable_es8388_i2c_fix;
    tts_cfg.gain = cfg_.tts_gain;

#ifdef LUMA_HAS_ALSA
    if (!cfg_.mock_mode && !night_silent) {
        audio_dev_ = std::make_shared<hal::AlsaAudioDevice>();
    } else {
        audio_dev_ = std::make_shared<hal::MockAudioDevice>(2);
    }
#else
    audio_dev_ = std::make_shared<hal::MockAudioDevice>(2);
#endif

    if (!cfg_.tts_model_dir.empty()) {
#ifdef LUMA_HAS_SHERPA_ONNX
        auto sherpa = std::make_shared<execution::SherpaTtsEngine>();
        execution::SherpaTtsConfig scfg{};
        scfg.model_dir = cfg_.tts_model_dir;
        scfg.num_threads = cfg_.tts_threads;
        const auto init_st = sherpa->init(scfg);
        if (!init_st.ok()) {
            running_.store(false, std::memory_order_release);
            return init_st;
        }
        tts_engine_ = std::move(sherpa);
#else
        tts_engine_ = std::make_shared<execution::ToneFallbackTtsEngine>(16000);
#endif
    } else {
        tts_engine_ = std::make_shared<execution::ToneFallbackTtsEngine>(16000);
    }

    speaker_ = std::make_unique<execution::AsyncTtsSpeaker>(tts_engine_, audio_dev_, tts_cfg);

    const core::Status sp_st = speaker_->start();
    if (!sp_st.ok()) {
        running_.store(false, std::memory_order_release);
        return sp_st;
    }

    subs_.push_back(bus_.subscribeTyped<core::AudioTtsCmdMsg>(
        core::TopicId::kAudioTtsCmd, [this](const core::AudioTtsCmdMsg& cmd) {
            {
                std::lock_guard<std::mutex> lock(stats_mu_);
                ++stats_.tts_cmds_received;
                if (cmd.cancel_current != 0) {
                    ++stats_.tts_cancelled;
                }
            }
            if (speaker_) {
                if (cmd.cancel_current != 0) {
                    speaker_->cancelCurrent();
                }
                if (cmd.text[0] != '\0') {
                    (void)speaker_->enqueue(cmd.text, cmd.cancel_current != 0);
                }
            }
        }));

    const core::Status bst = bus_.start();
    if (!bst.ok()) {
        subs_.clear();
        speaker_->stop();
        running_.store(false, std::memory_order_release);
        return bst;
    }

    // 聆构 R1 六麦 DOA 串口接入（可选：配置了串口路径或测试注入了 transport 时启用；静默夜锁严禁打开真实串口）
    std::shared_ptr<hal::ITransport> doa_transport = cfg_.doa_transport_override;
    if (doa_transport == nullptr && !cfg_.doa_serial_port.empty() && !night_silent) {
        doa_transport =
            std::make_shared<hal::PosixSerialTransport>(cfg_.doa_serial_port, cfg_.doa_serial_baud);
    }
    if (doa_transport != nullptr) {
        perception::LinggouDoaSourceConfig dcfg{};
        dcfg.min_score = cfg_.doa_min_score;
        dcfg.cooldown_ms = cfg_.doa_cooldown_ms;
        dcfg.auto_handshake_ack = true;
        doa_source_ = std::make_unique<perception::LinggouDoaSource>(std::move(doa_transport), dcfg);
        if (cfg_.doa_enable_half_duplex_gate && speaker_ != nullptr) {
            (void)doa_source_->setMuteGate([this](core::SteadyMs now_ms) {
                return speaker_ != nullptr && speaker_->isSpeakingOrCooling(now_ms);
            });
        }
        const core::Status dst = doa_source_->start(
            [this](const perception::linggou::WakeupEvent& ev) { handleDoaWakeup(ev); });
        if (!dst.ok()) {
            doa_source_.reset();
            subs_.clear();
            bus_.stop();
            speaker_->stop();
            running_.store(false, std::memory_order_release);
            return dst;
        }
    }

    worker_thread_ = std::thread(&AudioDaemon::workerLoop, this);
    return core::Status::Ok();
}

void AudioDaemon::stop() {
    const bool was_running = running_.exchange(false, std::memory_order_acq_rel);
    if (!was_running && !worker_thread_.joinable() && !doa_source_) {
        return;
    }
    if (doa_source_) {
        doa_source_->stop();
        doa_source_.reset();
    }
    if (worker_thread_.joinable()) {
        worker_thread_.join();
    }
    subs_.clear();
    bus_.stop();
    if (speaker_) {
        speaker_->stop();
    }
}

void AudioDaemon::handleDoaWakeup(const perception::linggou::WakeupEvent& ev) {
    // 固定摆放模式下，以 0° 基准规划安全偏航角；若声源在后向盲区被拒止则置 has_doa=0
    // （仍触发语音唤醒，避免盲目向墙边硬顶）。
    const auto plan = doa_mapper_.planTurn(ev.angle_deg, 0.0f);
    const bool doa_usable = (plan.status == algo::DoaPlanStatus::kMove ||
                             plan.status == algo::DoaPlanStatus::kInDeadband);

    {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.doa_events_received;
        if (!doa_usable) {
            ++stats_.doa_events_rejected_rear;
        }
    }

    if (!bus_.isConnected()) {
        return;
    }

    core::AudioVoiceEventMsg av{};
    av.timestamp_ms = ev.timestamp_ms;
    const auto cmd_kind = perception::classifyAudioKeyword(ev.keyword);
    if (cmd_kind == perception::AudioCommandKind::kStop) {
        av.kind = core::AudioVoiceKind::kStop;
    } else if (cmd_kind == perception::AudioCommandKind::kTidyDesk) {
        av.kind = core::AudioVoiceKind::kTidyDesk;
    } else if (cmd_kind == perception::AudioCommandKind::kResume) {
        av.kind = core::AudioVoiceKind::kResume;
    } else {
        av.kind = core::AudioVoiceKind::kWake;
    }
    av.has_doa = doa_usable ? 1U : 0U;
    av.doa_angle_deg = doa_usable ? plan.target_yaw_deg : 0.0f;
    av.confidence = ev.has_score ? ev.score : 0.95f;
    std::snprintf(av.keyword, sizeof(av.keyword), "%s",
                  ev.keyword.empty() ? "你好露玛" : ev.keyword.c_str());

    if (bus_.publishTyped(core::TopicId::kAudioVoiceEvent, av).ok()) {
        std::lock_guard<std::mutex> lock(stats_mu_);
        ++stats_.voice_events_sent;
    }
}

AudioDaemonStats AudioDaemon::stats() const {
    std::lock_guard<std::mutex> lock(stats_mu_);
    AudioDaemonStats s = stats_;
    if (speaker_) {
        s.tts_spoken = speaker_->stats().spoken_count;
    }
    return s;
}

void AudioDaemon::workerLoop() {
    uint32_t hb_seq = 0;
    bool sent_init = false;
    core::SteadyMs connected_since_ms = -1;
    bool wake_sent = false;
    bool stop_sent = false;
    bool resume_sent = false;
    bool tidy_sent = false;

    while (running_.load(std::memory_order_acquire)) {
        const core::SteadyMs now_ms = core::steadyNowMs();
        if (bus_.isConnected()) {
            if (connected_since_ms < 0) {
                connected_since_ms = now_ms;
            }
            core::HeartbeatMsg hb{};
            hb.process_id = core::ProcessId::kAudiod;
            hb.state = sent_init ? core::ProcessState::kRunning : core::ProcessState::kInit;
            hb.seq = ++hb_seq;
            hb.timestamp_ms = now_ms;
            if (bus_.publishTyped(core::TopicId::kSysHeartbeat, hb).ok()) {
                sent_init = true;
            }

            const int64_t elapsed = now_ms - connected_since_ms;
            auto maybeSendVoice = [&](int64_t trigger_ms, bool& sent_flag,
                                      core::AudioVoiceKind kind, const char* kw) {
                if (trigger_ms >= 0 && !sent_flag && elapsed >= trigger_ms) {
                    sent_flag = true;
                    core::AudioVoiceEventMsg av{};
                    av.timestamp_ms = now_ms;
                    av.kind = kind;
                    av.confidence = 0.95f;
                    std::snprintf(av.keyword, sizeof(av.keyword), "%s", kw);
                    if (bus_.publishTyped(core::TopicId::kAudioVoiceEvent, av).ok()) {
                        std::lock_guard<std::mutex> lock(stats_mu_);
                        ++stats_.voice_events_sent;
                    }
                }
            };
            maybeSendVoice(cfg_.inject_wake_ms, wake_sent, core::AudioVoiceKind::kWake,
                           "你好露玛");
            maybeSendVoice(cfg_.inject_stop_ms, stop_sent, core::AudioVoiceKind::kStop,
                           "关闭台灯");
            maybeSendVoice(cfg_.inject_resume_ms, resume_sent, core::AudioVoiceKind::kResume,
                           "恢复伴读");
            maybeSendVoice(cfg_.inject_tidy_ms, tidy_sent, core::AudioVoiceKind::kTidyDesk,
                           "整理桌面");
        } else {
            sent_init = false;
            connected_since_ms = -1;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(cfg_.heartbeat_interval_ms));
    }
}

}  // namespace luma::app
