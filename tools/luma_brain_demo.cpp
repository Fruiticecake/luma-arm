#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/algo/global_hand_eye.hpp"
#include "luma/algo/homography_mapper.hpp"
#include "luma/algo/visual_servo.hpp"
#include "luma/app/inproc_app.hpp"
#include "luma/app/latest_frame_slot.hpp"
#include "luma/cognition/cloud_vlm_provider.hpp"
#include "luma/core/types.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/hal/lcus_relay_light.hpp"
#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/execution/sherpa_tts_engine.hpp"
#endif
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/desk_bottle_detector.hpp"
#include "luma/perception/kws_engine.hpp"
#include "luma/perception/linggou_doa_source.hpp"
#include "luma/perception/mjpeg_stream_server.hpp"
#include "luma/perception/rknn_yolov5_detector.hpp"
#include "luma/perception/vision_types.hpp"
#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/perception/sherpa_kws_engine.hpp"
#endif
#include "luma/safety/night_guard.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/post_reading_curiosity_skill.hpp"
#include "luma/skills/reading_assist_sm.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSigInt(int) {
    g_stop = 1;
}

struct CapturedFrame {
    cv::Mat bgr;
    luma::core::SteadyMs timestamp_ms = 0;
};

struct GlobalObservation {
    bool valid = false;
    bool has_person = false;
    bool has_book = false;
    bool has_phone = false;
    float book_gx = 0.5f;
    float book_gy = 0.5f;
    float book_conf = 0.0f;
    float phone_conf = 0.0f;
    uint64_t frames_processed = 0;
    cv::Mat gray;
    cv::Mat hud_bgr;
};

void applyRotation(cv::Mat& img, int deg) {
    if (deg == 90) {
        cv::rotate(img, img, cv::ROTATE_90_CLOCKWISE);
    } else if (deg == 180) {
        cv::rotate(img, img, cv::ROTATE_180);
    } else if (deg == 270) {
        cv::rotate(img, img, cv::ROTATE_90_COUNTERCLOCKWISE);
    }
}

void warmupCameraFrames(cv::VideoCapture& cap, int max_frames, int64_t max_ms) {
    if (max_frames <= 0 || max_ms <= 0) {
        return;
    }
    const auto t0 = luma::core::steadyNowMs();
    int dropped = 0;
    cv::Mat discard;
    while (dropped < max_frames && (luma::core::steadyNowMs() - t0) < max_ms && g_stop == 0) {
        if (cap.read(discard) && !discard.empty()) {
            ++dropped;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }
    const auto elapsed = luma::core::steadyNowMs() - t0;
    std::cout << "[INIT] Camera AE warmup dropped " << dropped << " frames in " << elapsed
              << "ms\n";
}

bool openCamera(cv::VideoCapture& cap, int width, int height, const std::string& dev,
                std::string& out_backend, bool& out_is_gstreamer) {
    out_is_gstreamer = false;
    if (!luma::safety::NightGuard::validateDeviceOpen(dev).ok()) {
        return false;
    }
    if (cap.open(dev, cv::CAP_V4L2)) {
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1.0);
        cap.set(cv::CAP_PROP_FRAME_WIDTH, static_cast<double>(width));
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, static_cast<double>(height));
        cv::Mat probe;
        if (cap.read(probe) && !probe.empty()) {
            out_backend = "OpenCV-V4L2(BUFFERSIZE=1)";
            return true;
        }
        cap.release();
    }

    const std::string gst_io4 =
        "v4l2src device=" + dev +
        " io-mode=4 ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
    if (cap.open(gst_io4, cv::CAP_GSTREAMER)) {
        out_backend = "OpenCV-GStreamer(io-mode=4)";
        out_is_gstreamer = true;
        return true;
    }

    const std::string gst_plain =
        "v4l2src device=" + dev +
        " ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
    if (cap.open(gst_plain, cv::CAP_GSTREAMER)) {
        out_backend = "OpenCV-GStreamer(plain)";
        out_is_gstreamer = true;
        return true;
    }

    return false;
}

struct ServoPolicyConfig {
    float max_x_mm = 240.0f;               // 低力矩舒适区前伸上限，大幅降低肩部 ID2 重力力矩
    float max_radius_mm = 250.0f;          // 低力矩水平圆弧上限
    float pitch_min_deg = -55.0f;          // 腕部灯头最大下俯角
    float pitch_max_deg = -20.0f;          // 腕部灯头最大前扬角（远距投光用轻负载手腕摆角替代大臂前伸）
    float pitch_kp_deg = 16.0f;            // 触及低力矩前伸上限后，腕部俯仰投光增益 (deg/norm)
    float pitch_max_step_deg = 5.0f;       // 单步腕部俯仰最大摆角 (deg)
    float relock_offset_thresh = 0.28f;    // 锁定后书本明显偏离阈值（小幅翻页绝不触发）
    float relock_min_conf = 0.30f;         // 锁定后重定位最低置信度
    int64_t settle_hold_ms = 450;          // 居中或触边稳定维持时长 -> 立即锁定静默
    int64_t align_budget_ms = 3500;        // 单次对齐最长时间硬上限（彻底杜绝持续拉锯发热）
    int64_t relock_dwell_ms = 2000;        // 书本明显挪位且人手撤离后，持续稳定确认时长
    int64_t relock_cooldown_ms = 4000;     // 两次重定位间最小冷却时间
    uint16_t align_duration_ms = 500;      // 初始居中柔和时长
    uint16_t reposition_duration_ms = 800; // 大位移重定位慢速时长（避免突兀惊吓）
};

class NexArmExecutor final : public luma::app::IArmExecutor {
public:
    NexArmExecutor(luma::execution::NexArmDriver* driver,
                   luma::hal::LcusRelayLight* relay,
                   luma::execution::AsyncTtsSpeaker* speaker,
                   const luma::safety::SafetyLimits& limits,
                   luma::algo::VisualServoConfig servo_cfg,
                   ServoPolicyConfig policy_cfg,
                   bool execute,
                   bool keep_target_on_approach,
                   luma::core::ArmPose initial_pose,
                   int16_t initial_id1_pulse = 2048)
        : driver_(driver),
          relay_(relay),
          speaker_(speaker),
          guard_(limits),
          servo_(servo_cfg),
          policy_(policy_cfg),
          execute_(execute),
          keep_target_on_approach_(keep_target_on_approach),
          comfort_park_pose_(initial_pose),
          pose_(initial_pose),
          current_id1_pulse_(initial_id1_pulse) {}

    void setBookInView(bool visible) noexcept {
        book_in_view_.store(visible, std::memory_order_release);
    }

    void setWristPersonInView(bool visible) noexcept {
        wrist_person_in_view_.store(visible, std::memory_order_release);
    }

    void markDoaWakeOrient(luma::core::SteadyMs now_ms, float target_yaw_deg) noexcept {
        std::lock_guard<std::mutex> lock(mu_);
        last_doa_wake_ms_ = now_ms;
        last_doa_target_yaw_deg_ = target_yaw_deg;
    }

    bool recentDoaOrient(luma::core::SteadyMs now_ms,
                         int64_t window_ms,
                         float& out_yaw_deg) const noexcept {
        std::lock_guard<std::mutex> lock(mu_);
        if (last_doa_wake_ms_ <= 0 || (now_ms - last_doa_wake_ms_) > window_ms) {
            return false;
        }
        out_yaw_deg = last_doa_target_yaw_deg_;
        return true;
    }

    float currentYawDeg() const noexcept {
        std::lock_guard<std::mutex> lock(mu_);
        return luma::algo::DoaYawMapper::pulseToYawDeg(current_id1_pulse_);
    }

    uint64_t lookAtOkCount() const noexcept {
        return look_at_ok_.load(std::memory_order_acquire);
    }

    uint64_t lookAtFailCount() const noexcept {
        return look_at_fail_.load(std::memory_order_acquire);
    }

    void setCuriosityActiveProbe(std::function<bool()> fn) {
        std::lock_guard<std::mutex> lock(probe_mu_);
        curiosity_probe_ = std::move(fn);
    }

    void setPickPlaceActiveProbe(std::function<bool()> fn) {
        std::lock_guard<std::mutex> lock(probe_mu_);
        pick_place_probe_ = std::move(fn);
    }

    void setActivePickLabelReader(std::function<std::string()> fn) {
        std::lock_guard<std::mutex> lock(probe_mu_);
        pick_label_reader_ = std::move(fn);
    }

    std::string cachedPickTargetLabel() const {
        std::lock_guard<std::mutex> lock(probe_mu_);
        return cached_pick_label_;
    }

    luma::core::Status moveSafePose(const luma::core::ArmPose& target, uint16_t duration_ms,
                                    const char* tag) {
        const auto st = guard_.validatePose(target, duration_ms);
        if (!st.ok()) {
            std::cout << "[GUARD-REJECT] " << tag << " reason=" << st.message << "\n";
            return st;
        }
        std::lock_guard<std::mutex> lock(mu_);
        if (execute_ && driver_ != nullptr) {
            const auto drv_st = driver_->moveToPose(target, duration_ms);
            if (!drv_st.ok()) {
                return drv_st;
            }
        }
        pose_ = target;
        std::cout << "[" << tag << "] X=" << pose_.x_mm << " Y=" << pose_.y_mm
                  << " Z=" << pose_.z_mm << " Pitch=" << pose_.pitch_deg
                  << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
        return luma::core::Status::Ok();
    }

    luma::core::Status executeCommand(const luma::core::SkillCmdMsg& cmd,
                                      luma::core::SkillCmdAckMsg& out_ack) override {
        out_ack = luma::core::SkillCmdAckMsg{};
        out_ack.cmd_seq = cmd.cmd_seq;
        out_ack.timestamp_ms = luma::core::steadyNowMs();
        out_ack.result = luma::core::ErrorCode::kOk;
        out_ack.state = luma::core::CmdAckState::kCompleted;

        const bool in_curiosity = isCuriosityActive();
        const bool in_pick_place = isPickPlaceActive();
        refreshCachedPickLabel();
        std::lock_guard<std::mutex> lock(mu_);
        if (!in_curiosity) {
            curiosity_lifted_ = false;
        }
        switch (cmd.action) {
            case luma::core::SkillAction::kMovePose: {
                luma::core::ArmPose target = cmd.target_pose;
                if (!in_curiosity && !in_pick_place && keep_target_on_approach_ &&
                    book_in_view_.load(std::memory_order_acquire) &&
                    guard_.validatePose(pose_, cmd.duration_ms).ok()) {
                    // 仅在伴读态保持已锁定方位并收紧至低力矩舒适区，好奇歪头凝视态与抓取态保留完整目标位姿
                    target.x_mm = std::clamp(pose_.x_mm, 160.0f, policy_.max_x_mm);
                    target.y_mm = pose_.y_mm;
                    target.z_mm = std::clamp(pose_.z_mm, 230.0f, 290.0f);
                    target.pitch_deg =
                        std::clamp(pose_.pitch_deg, policy_.pitch_min_deg, policy_.pitch_max_deg);
                }
                const auto st = guard_.validatePose(target, cmd.duration_ms);
                if (!st.ok()) {
                    out_ack.result = st.code;
                    out_ack.state = luma::core::CmdAckState::kRejected;
                    return st;
                }
                if (execute_ && driver_ != nullptr) {
                    const bool verify_gripper =
                        (cmd.tcp_type == luma::core::TcpType::kGripper);
                    auto sendOnce = [&](luma::core::ArmStateMsg& out_st,
                                        float& out_dz,
                                        float& out_dp) -> luma::core::Status {
                        const auto drv_st = driver_->moveToPose(target, cmd.duration_ms);
                        if (!drv_st.ok()) {
                            return drv_st;
                        }
                        torque_enabled_ = true;
                        if (!verify_gripper) {
                            return luma::core::Status::Ok();
                        }
                        std::this_thread::sleep_for(
                            std::chrono::milliseconds(static_cast<int>(cmd.duration_ms) + 300));
                        if (readArmStateRetry(out_st, 2)) {
                            out_dz = std::fabs(out_st.gripper_pose.z_mm - target.z_mm);
                            out_dp = std::fabs(out_st.gripper_pose.pitch_deg - target.pitch_deg);
                        } else {
                            out_dz = 0.0f;
                            out_dp = 0.0f;
                        }
                        return luma::core::Status::Ok();
                    };

                    luma::core::ArmStateMsg actual_st{};
                    float dz = 0.0f;
                    float dp = 0.0f;
                    auto drv_st = sendOnce(actual_st, dz, dp);
                    if (drv_st.ok() && verify_gripper && (dz > 50.0f || dp > 22.0f)) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(80));
                        drv_st = sendOnce(actual_st, dz, dp);
                    }
                    if (!drv_st.ok()) {
                        out_ack.result = drv_st.code;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        return drv_st;
                    }
                    if (verify_gripper && (dz > 85.0f || dp > 28.0f)) {
                        out_ack.result = luma::core::ErrorCode::kHardwareFault;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        return luma::core::Status::Error(
                            luma::core::ErrorCode::kHardwareFault,
                            "kMovePose gripper readback sag/stall");
                    }
                }
                pose_ = target;
                current_id1_pulse_ = luma::algo::DoaYawMapper::yawDegToPulse(
                    luma::safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm, pose_.y_mm));
                std::cout << "[CMD] kMovePose X=" << pose_.x_mm << " Y=" << pose_.y_mm
                          << " Z=" << pose_.z_mm << " Pitch=" << pose_.pitch_deg
                          << " Roll=" << pose_.roll_deg << " Claw=" << pose_.claw_deg
                          << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                break;
            }
            case luma::core::SkillAction::kLookAtYaw: {
                const luma::core::SteadyMs now_look_ms = luma::core::steadyNowMs();
                const bool fresh_doa_wake =
                    (last_doa_wake_ms_ > 0 && (now_look_ms - last_doa_wake_ms_) <= 2500);
                // 仅在非好奇探索态且非显式 DOA 语音唤醒时，才因视野已有书短路保持
                if (!in_curiosity && !fresh_doa_wake &&
                    book_in_view_.load(std::memory_order_acquire)) {
                    std::cout << "[CMD] kLookAtYaw (book already in view, holding pose)\n";
                    break;
                }
                if (in_curiosity && !curiosity_lifted_) {
                    const luma::core::ArmPose lift_pose{175.0f, 0.0f, 230.0f, -15.0f, 0.0f, -45.0f};
                    if (guard_.validatePose(lift_pose, 900).ok()) {
                        bool lift_ok = true;
                        if (execute_ && driver_ != nullptr) {
                            lift_ok = driver_->moveToPose(lift_pose, 900).ok();
                            if (lift_ok) {
                                torque_enabled_ = true;
                            }
                        }
                        if (lift_ok) {
                            pose_ = lift_pose;
                            current_id1_pulse_ = luma::algo::DoaYawMapper::yawDegToPulse(
                                luma::safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm,
                                                                             pose_.y_mm));
                            curiosity_lifted_ = true;
                            std::cout << "[CMD] kLookAtYaw curiosity pitch-lift -> X="
                                      << pose_.x_mm << " Y=" << pose_.y_mm
                                      << " Z=" << pose_.z_mm << " Pitch=" << pose_.pitch_deg
                                      << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                            if (execute_) {
                                std::this_thread::sleep_for(std::chrono::milliseconds(950));
                            }
                        }
                    }
                }
                if (!std::isfinite(cmd.target_yaw_deg)) {
                    out_ack.result = luma::core::ErrorCode::kSafetyViolation;
                    out_ack.safety_code = luma::core::SafetyViolationCode::kBaseYawLimit;
                    out_ack.state = luma::core::CmdAckState::kRejected;
                    return luma::core::Status::Error(luma::core::ErrorCode::kSafetyViolation,
                                                     "Non-finite target_yaw_deg");
                }
                const int16_t pulse = luma::algo::DoaYawMapper::yawDegToPulse(cmd.target_yaw_deg);
                const uint16_t base_dur_ms = (cmd.duration_ms >= 200U) ? cmd.duration_ms : 800U;
                const auto st = guard_.validateSingleServo(1, pulse, base_dur_ms);
                if (!st.ok()) {
                    out_ack.result = st.code;
                    out_ack.safety_code = luma::core::SafetyViolationCode::kBaseYawLimit;
                    out_ack.state = luma::core::CmdAckState::kRejected;
                    return st;
                }
                if (!execute_ || driver_ == nullptr) {
                    current_id1_pulse_ = pulse;
                    std::cout << "[CMD] kLookAtYaw deg=" << std::fixed << std::setprecision(1)
                              << cmd.target_yaw_deg << " pulse=" << pulse
                              << " dur=" << base_dur_ms << "ms [DRY]\n"
                              << std::flush;
                    break;
                }

                // 避让 USB 喇叭播报窗（防 ISS-016 同 Hub 串口丢包）
                if (speaker_ != nullptr && speaker_->isSpeaking()) {
                    const auto wait_end = luma::core::steadyNowMs() + 1500;
                    while (speaker_->isSpeaking() && luma::core::steadyNowMs() < wait_end &&
                           g_stop == 0) {
                        std::this_thread::sleep_for(std::chrono::milliseconds(20));
                    }
                }

                // 1) 读回 0x0B 同步真实位姿 + 低力矩姿态护栏（ISS-015：R <= 250mm）
                luma::core::ArmStateMsg cur_state{};
                if (readArmStateRetry(cur_state, 2)) {
                    pose_ = cur_state.gripper_pose;
                    current_id1_pulse_ = cur_state.servo_pulses[0];
                }
                const float reach_mm =
                    luma::safety::SafetyGuard::computeHorizontalRadiusMm(pose_.x_mm, pose_.y_mm);
                if (reach_mm > luma::execution::NexArmDriver::kLowTorqueFoldbackMaxRadiusMm) {
                    luma::core::ArmPose fold = pose_;
                    const float scale = 220.0f / std::max(reach_mm, 1e-3f);
                    fold.x_mm = pose_.x_mm * scale;
                    fold.y_mm = pose_.y_mm * scale;
                    fold.z_mm = std::clamp(pose_.z_mm, 150.0f, 260.0f);
                    fold.pitch_deg = std::clamp(pose_.pitch_deg, -65.0f, -25.0f);
                    fold.roll_deg = 0.0f;
                    if (!guard_.validatePose(fold, 1000).ok()) {
                        fold = comfort_park_pose_;
                        if (!guard_.validatePose(fold, 1000).ok()) {
                            fold = luma::core::ArmPose{130.0f, 0.0f, 180.0f, -35.0f, 0.0f, -30.0f};
                        }
                    }
                    std::cout << "[CMD] kLookAtYaw reach=" << reach_mm
                              << "mm > 250mm -> foldback (" << fold.x_mm << "," << fold.y_mm << ","
                              << fold.z_mm << ")\n"
                              << std::flush;
                    const auto fst = driver_->foldbackToSafePose(fold, 1000);
                    if (!fst.ok()) {
                        out_ack.result = fst.code;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        return fst;
                    }
                    torque_enabled_ = true;
                    std::this_thread::sleep_for(std::chrono::milliseconds(1200));
                    luma::core::ArmStateMsg folded{};
                    if (readArmStateRetry(folded, 2)) {
                        pose_ = folded.gripper_pose;
                        current_id1_pulse_ = folded.servo_pulses[0];
                    } else {
                        pose_ = fold;
                    }
                }

                // 2) ISS-017：单舵机 0x33 需前置 0x3D 力矩使能
                if (!torque_enabled_) {
                    const auto tq_st = driver_->setTorque(true);
                    if (!tq_st.ok()) {
                        out_ack.result = tq_st.code;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        return tq_st;
                    }
                    torque_enabled_ = true;
                    std::this_thread::sleep_for(std::chrono::milliseconds(150));
                }

                // 3) 按 <= 45 deg/s 平滑限速计算时长，并执行闭环 0x0B 读回 + 失配一次重试
                const float delta_deg = std::fabs(
                    luma::algo::DoaYawMapper::pulseToYawDeg(pulse) -
                    luma::algo::DoaYawMapper::pulseToYawDeg(current_id1_pulse_));
                const uint16_t speed_dur_ms = static_cast<uint16_t>(std::clamp<long>(
                    std::lround(static_cast<double>(delta_deg) / 45.0 * 1000.0), 600L, 3000L));
                const uint16_t dur_ms = std::max(base_dur_ms, speed_dur_ms);

                constexpr int16_t kMaxPulseErr = 35;
                constexpr int16_t kMinProgressPulses = 6;
                constexpr int64_t kPollStepMs = 300;
                const int64_t delta_pulses =
                    std::abs(static_cast<int>(pulse) - static_cast<int>(current_id1_pulse_));
                const int64_t extra_slew_budget_ms =
                    std::clamp<int64_t>(delta_pulses * 14, 1500, 12000);
                bool arrived = false;
                int16_t attempt_start = current_id1_pulse_;
                int16_t actual_pulse = current_id1_pulse_;
                int16_t pulse_err = 0;

                for (int attempt = 1; attempt <= 2; ++attempt) {
                    const auto drv_st = driver_->moveSingleServo(1, pulse, dur_ms);
                    if (!drv_st.ok()) {
                        out_ack.result = drv_st.code;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        look_at_fail_.fetch_add(1, std::memory_order_relaxed);
                        return drv_st;
                    }
                    std::this_thread::sleep_for(std::chrono::milliseconds(dur_ms + 250U));
                    luma::core::ArmStateMsg rd{};
                    if (readArmStateRetry(rd, 3)) {
                        pose_ = rd.gripper_pose;
                        actual_pulse = rd.servo_pulses[0];
                        current_id1_pulse_ = actual_pulse;
                        pulse_err = static_cast<int16_t>(std::abs(actual_pulse - pulse));
                        if (pulse_err <= kMaxPulseErr) {
                            arrived = true;
                            std::cout << "[CMD] kLookAtYaw OK deg=" << std::fixed
                                      << std::setprecision(1) << cmd.target_yaw_deg
                                      << " target=" << pulse << " actual=" << actual_pulse
                                      << " err=" << pulse_err << " attempt=" << attempt
                                      << " [EXEC]\n"
                                      << std::flush;
                            break;
                        }
                        const int16_t initial_err =
                            static_cast<int16_t>(std::abs(attempt_start - pulse));
                        if (pulse_err + kMinProgressPulses <= initial_err) {
                            int16_t best_err = pulse_err;
                            int stalled_polls = 0;
                            const auto poll_deadline =
                                luma::core::steadyNowMs() + extra_slew_budget_ms;
                            while (g_stop == 0 && luma::core::steadyNowMs() < poll_deadline) {
                                std::this_thread::sleep_for(std::chrono::milliseconds(kPollStepMs));
                                luma::core::ArmStateMsg prd{};
                                if (!readArmStateRetry(prd, 2)) {
                                    continue;
                                }
                                pose_ = prd.gripper_pose;
                                actual_pulse = prd.servo_pulses[0];
                                current_id1_pulse_ = actual_pulse;
                                pulse_err = static_cast<int16_t>(std::abs(actual_pulse - pulse));
                                if (pulse_err <= kMaxPulseErr) {
                                    arrived = true;
                                    break;
                                }
                                if (pulse_err + kMinProgressPulses <= best_err) {
                                    best_err = pulse_err;
                                    stalled_polls = 0;
                                } else {
                                    ++stalled_polls;
                                    if (stalled_polls >= 2) {
                                        break;
                                    }
                                }
                            }
                            if (arrived) {
                                std::cout << "[CMD] kLookAtYaw OK deg=" << std::fixed
                                          << std::setprecision(1) << cmd.target_yaw_deg
                                          << " target=" << pulse << " actual=" << actual_pulse
                                          << " err=" << pulse_err << " attempt=" << attempt
                                          << " [EXEC]\n"
                                          << std::flush;
                                break;
                            }
                        }
                        attempt_start = actual_pulse;
                        std::cerr << "[WARN] kLookAtYaw readback mismatch attempt=" << attempt
                                  << " target=" << pulse << " actual=" << actual_pulse
                                  << " err=" << pulse_err << "\n"
                                  << std::flush;
                    } else {
                        std::cerr << "[WARN] kLookAtYaw 0x0B readback failed attempt=" << attempt
                                  << "\n"
                                  << std::flush;
                    }
                }
                if (arrived) {
                    look_at_ok_.fetch_add(1, std::memory_order_relaxed);
                } else {
                    look_at_fail_.fetch_add(1, std::memory_order_relaxed);
                    out_ack.result = luma::core::ErrorCode::kHardwareFault;
                    out_ack.state = luma::core::CmdAckState::kRejected;
                    return luma::core::Status::Error(luma::core::ErrorCode::kHardwareFault,
                                                     "kLookAtYaw readback did not converge");
                }
                break;
            }
            case luma::core::SkillAction::kHome: {
                tracking_active_ = false;
                curiosity_lifted_ = false;
                luma::core::ArmPose park = comfort_park_pose_;
                if (!guard_.validatePose(park, 1200).ok()) {
                    park = luma::core::ArmPose{130.0f, 0.0f, 180.0f, -35.0f, 0.0f, -30.0f};
                }
                if (execute_ && driver_ != nullptr) {
                    (void)driver_->moveToPose(park, 1200);
                    torque_enabled_ = true;
                }
                pose_ = park;
                current_id1_pulse_ = luma::algo::DoaYawMapper::yawDegToPulse(
                    luma::safety::SafetyGuard::computeBaseYawDeg(pose_.x_mm, pose_.y_mm));
                std::cout << "[CMD] kHome -> X=" << pose_.x_mm << " Y=" << pose_.y_mm
                          << " Z=" << pose_.z_mm << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                break;
            }
            case luma::core::SkillAction::kStop:
            case luma::core::SkillAction::kEmergencyTorqueOff: {
                tracking_active_ = false;
                curiosity_lifted_ = false;
                if (speaker_ != nullptr) {
                    speaker_->cancelCurrent();
                }
                if (execute_ && driver_ != nullptr &&
                    cmd.action == luma::core::SkillAction::kEmergencyTorqueOff) {
                    (void)driver_->setTorque(false);
                    torque_enabled_ = false;
                }
                std::cout << "[CMD] STOP/ESTOP\n";
                break;
            }
            case luma::core::SkillAction::kTrackBookStart:
                tracking_active_ = true;
                servo_locked_ = false;
                is_repositioning_ = false;
                align_start_ms_ = 0;
                in_deadband_since_ms_ = 0;
                relock_shift_since_ms_ = 0;
                std::cout << "[CMD] kTrackBookStart (settle-and-lock low-torque mode)\n";
                break;
            case luma::core::SkillAction::kTrackBookStop:
                tracking_active_ = false;
                servo_locked_ = false;
                std::cout << "[CMD] kTrackBookStop\n";
                break;
            case luma::core::SkillAction::kSetLightPwm: {
                light_percent_ = std::min<uint8_t>(cmd.light_percent, 100);
                std::cout << "[CMD] kSetLightPwm pct=" << static_cast<int>(light_percent_)
                          << " fade=" << cmd.light_fade_ms << "ms\n";
                if (execute_ && relay_ != nullptr) {
                    const auto rst = relay_->setPercent(light_percent_);
                    if (rst.ok()) {
                        std::cout << "[RELAY] -> " << (light_percent_ > 0 ? "ON" : "OFF") << "\n";
                    } else {
                        std::cerr << "[RELAY-ERR] " << rst.message << "\n";
                    }
                }
                break;
            }
            case luma::core::SkillAction::kSpeakText:
                std::cout << "[TTS] " << cmd.tts_text << "\n";
                if (speaker_ != nullptr && cmd.tts_text[0] != '\0') {
                    (void)speaker_->enqueue(cmd.tts_text, false);
                }
                break;
            case luma::core::SkillAction::kSetPrivacyCover:
                break;
            case luma::core::SkillAction::kGentleNudge: {
                if (std::fabs(pose_.roll_deg) >= 10.0f) {
                    std::cout << "[CMD] kGentleNudge (holding playful roll=" << pose_.roll_deg
                              << "deg)\n";
                    break;
                }
                luma::core::ArmPose nudge = pose_;
                nudge.roll_deg = std::clamp(pose_.roll_deg + 12.0f, guard_.limits().roll_min_deg,
                                            guard_.limits().roll_max_deg);
                if (guard_.validatePose(nudge, 500).ok()) {
                    if (execute_ && driver_ != nullptr) {
                        (void)driver_->moveToPose(nudge, 500);
                    }
                    pose_ = nudge;
                    std::cout << "[CMD] kGentleNudge in-place roll=" << pose_.roll_deg
                              << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                }
                break;
            }
        }
        return luma::core::Status::Ok();
    }

    luma::core::Status executeServoStep(const luma::core::BookOffsetMsg& offset) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!tracking_active_) {
            return luma::core::Status::Ok();
        }
        // 人手避让安全门禁：腕部相机看到人手/肢体在灯头正下方时立刻静默暂停运动，防止翻页/伸手被吓到
        if (wrist_person_in_view_.load(std::memory_order_acquire)) {
            relock_shift_since_ms_ = 0;
            in_deadband_since_ms_ = 0;
            return luma::core::Status::Ok();
        }

        const luma::core::SteadyMs now_ms =
            (offset.timestamp_ms > 0) ? offset.timestamp_ms : luma::core::steadyNowMs();

        // 1) 静默锁定态（kLocked）：看书期间零电机指令、零微抖、低发热；
        //    仅当无手遮挡 + 书本发生明显大位移(>28%)并持续静止 >=2s 时，才缓慢重定位一次再锁死。
        if (servo_locked_) {
            const bool valid_shift =
                offset.valid != 0 && offset.confidence >= policy_.relock_min_conf &&
                std::isfinite(offset.dx_norm) && std::isfinite(offset.dy_norm) &&
                (std::fabs(offset.dx_norm) > policy_.relock_offset_thresh ||
                 std::fabs(offset.dy_norm) > policy_.relock_offset_thresh);
            if (valid_shift && (now_ms - locked_since_ms_) >= policy_.relock_cooldown_ms) {
                if (relock_shift_since_ms_ == 0) {
                    relock_shift_since_ms_ = now_ms;
                } else if ((now_ms - relock_shift_since_ms_) >= policy_.relock_dwell_ms) {
                    servo_locked_ = false;
                    is_repositioning_ = true;
                    align_start_ms_ = now_ms;
                    in_deadband_since_ms_ = 0;
                    relock_shift_since_ms_ = 0;
                    std::cout << std::fixed << std::setprecision(2)
                              << "[SERVO-UNLOCK] Book shifted (dx=" << offset.dx_norm
                              << ", dy=" << offset.dy_norm
                              << ") & settled -> gentle reposition\n";
                }
            } else {
                relock_shift_since_ms_ = 0;
            }
            if (servo_locked_) {
                return luma::core::Status::Ok();
            }
        }

        // 2) 对齐/重定位态：硬上限时长保护（默认 3.5s），彻底杜绝高频拉锯烤机
        if (align_start_ms_ == 0) {
            align_start_ms_ = now_ms;
        }
        if ((now_ms - align_start_ms_) >= policy_.align_budget_ms) {
            lockServoLocked(now_ms, "budget");
            return luma::core::Status::Ok();
        }

        auto step = servo_.computeStep(pose_, offset);
        step.duration_ms =
            is_repositioning_ ? policy_.reposition_duration_ms : policy_.align_duration_ms;
        if (!step.should_move) {
            if (offset.valid != 0 && offset.confidence >= servo_.config().min_confidence &&
                std::isfinite(offset.dx_norm) && std::isfinite(offset.dy_norm)) {
                if (in_deadband_since_ms_ == 0) {
                    in_deadband_since_ms_ = now_ms;
                } else if ((now_ms - in_deadband_since_ms_) >= policy_.settle_hold_ms) {
                    lockServoLocked(now_ms, "centered");
                }
            }
            return luma::core::Status::Ok();
        }

        // 3) 低力矩舒适区钳位（X<=240mm, R<=250mm）+ 远距腕部俯仰投光（用轻负载 ID4 抬角替代肩部 ID2 前伸）
        const auto& lim = guard_.limits();
        const float x_cap = std::min(lim.x_max_mm, policy_.max_x_mm);
        const float raw_want_x = step.next_pose.x_mm;
        step.next_pose.x_mm = std::clamp(step.next_pose.x_mm, lim.x_min_mm, x_cap);
        step.next_pose.y_mm = std::clamp(step.next_pose.y_mm, lim.y_min_mm, lim.y_max_mm);
        const float planar_r = std::hypot(step.next_pose.x_mm, step.next_pose.y_mm);
        if (planar_r > policy_.max_radius_mm && planar_r > 1e-3f) {
            const float scale = policy_.max_radius_mm / planar_r;
            step.next_pose.x_mm *= scale;
            step.next_pose.y_mm *= scale;
        }

        const bool want_farther =
            (offset.dy_norm < -servo_.config().deadband_norm) &&
            (raw_want_x > x_cap - 1.0f || planar_r >= policy_.max_radius_mm - 1.0f);
        const bool want_closer_pitch =
            (offset.dy_norm > servo_.config().deadband_norm) && (pose_.pitch_deg > -45.0f);
        if (want_farther) {
            const float dp =
                std::clamp(-offset.dy_norm * policy_.pitch_kp_deg, 0.0f, policy_.pitch_max_step_deg);
            step.next_pose.pitch_deg =
                std::clamp(pose_.pitch_deg + dp, policy_.pitch_min_deg, policy_.pitch_max_deg);
        } else if (want_closer_pitch) {
            const float dp =
                std::clamp(offset.dy_norm * policy_.pitch_kp_deg, 0.0f, policy_.pitch_max_step_deg);
            step.next_pose.pitch_deg =
                std::clamp(pose_.pitch_deg - dp, -45.0f, policy_.pitch_max_deg);
        }

        auto st = guard_.validatePose(step.next_pose, step.duration_ms);
        if (!st.ok()) {
            // 若触及动态偏航角墙（如 ID1<=+28°），尝试单轴回退
            luma::core::ArmPose x_only = step.next_pose;
            x_only.y_mm = pose_.y_mm;
            luma::core::ArmPose y_only = step.next_pose;
            y_only.x_mm = pose_.x_mm;
            if (std::fabs(y_only.y_mm - pose_.y_mm) >= 1.5f &&
                guard_.validatePose(y_only, step.duration_ms).ok()) {
                step.next_pose = y_only;
                st = luma::core::Status::Ok();
            } else if ((std::fabs(x_only.x_mm - pose_.x_mm) >= 1.5f ||
                        std::fabs(x_only.pitch_deg - pose_.pitch_deg) >= 1.0f) &&
                       guard_.validatePose(x_only, step.duration_ms).ok()) {
                step.next_pose = x_only;
                st = luma::core::Status::Ok();
            } else {
                return st;
            }
        }
        if (std::fabs(step.next_pose.x_mm - pose_.x_mm) < 1.5f &&
            std::fabs(step.next_pose.y_mm - pose_.y_mm) < 1.5f &&
            std::fabs(step.next_pose.pitch_deg - pose_.pitch_deg) < 1.0f) {
            if (in_deadband_since_ms_ == 0) {
                in_deadband_since_ms_ = now_ms;
            } else if ((now_ms - in_deadband_since_ms_) >= policy_.settle_hold_ms) {
                lockServoLocked(now_ms, "boundary_settled");
            }
            return luma::core::Status::Ok();
        }
        in_deadband_since_ms_ = 0;

        if (execute_ && driver_ != nullptr) {
            const auto drv_st = driver_->moveToPose(step.next_pose, step.duration_ms);
            if (!drv_st.ok()) {
                return drv_st;
            }
        }
        pose_ = step.next_pose;
        std::cout << std::fixed << std::setprecision(3)
                  << "[SERVO] dx=" << offset.dx_norm << " dy=" << offset.dy_norm
                  << " -> X=" << std::setprecision(1) << pose_.x_mm
                  << " Y=" << pose_.y_mm << " Z=" << pose_.z_mm
                  << " Pitch=" << pose_.pitch_deg
                  << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
        return luma::core::Status::Ok();
    }

    luma::core::ArmPose currentPose() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return pose_;
    }

    uint8_t currentLightPercent() const override {
        std::lock_guard<std::mutex> lock(mu_);
        return light_percent_;
    }

private:
    void lockServoLocked(luma::core::SteadyMs now_ms, const char* reason) {
        servo_locked_ = true;
        is_repositioning_ = false;
        locked_since_ms_ = now_ms;
        in_deadband_since_ms_ = 0;
        relock_shift_since_ms_ = 0;
        std::cout << std::fixed << std::setprecision(1)
                  << "[SERVO-LOCK] Settled (" << reason << ") at X=" << pose_.x_mm
                  << " Y=" << pose_.y_mm << " Z=" << pose_.z_mm
                  << " Pitch=" << pose_.pitch_deg << " (quiet locked reading hold)\n";
    }

    bool readArmStateRetry(luma::core::ArmStateMsg& out_state, int max_attempts) const {
        if (driver_ == nullptr) {
            return false;
        }
        for (int i = 0; i < max_attempts; ++i) {
            if (driver_->getCurrentState(out_state, 1000).ok()) {
                return true;
            }
            if (i + 1 < max_attempts) {
                std::this_thread::sleep_for(std::chrono::milliseconds(150));
            }
        }
        return false;
    }

    bool isCuriosityActive() const {
        std::function<bool()> fn;
        {
            std::lock_guard<std::mutex> lock(probe_mu_);
            fn = curiosity_probe_;
        }
        return fn ? fn() : false;
    }

    bool isPickPlaceActive() const {
        std::function<bool()> fn;
        {
            std::lock_guard<std::mutex> lock(probe_mu_);
            fn = pick_place_probe_;
        }
        return fn ? fn() : false;
    }

    void refreshCachedPickLabel() {
        std::function<std::string()> fn;
        {
            std::lock_guard<std::mutex> lock(probe_mu_);
            fn = pick_label_reader_;
        }
        if (fn) {
            std::string lbl = fn();
            std::lock_guard<std::mutex> lock(probe_mu_);
            cached_pick_label_ = std::move(lbl);
        }
    }

    luma::execution::NexArmDriver* driver_;
    luma::hal::LcusRelayLight* relay_;
    luma::execution::AsyncTtsSpeaker* speaker_;
    luma::safety::SafetyGuard guard_;
    luma::algo::VisualServoController servo_;
    ServoPolicyConfig policy_;
    bool execute_;
    bool keep_target_on_approach_;
    std::atomic<bool> book_in_view_{false};
    std::atomic<bool> wrist_person_in_view_{false};
    std::atomic<uint64_t> look_at_ok_{0};
    std::atomic<uint64_t> look_at_fail_{0};
    mutable std::mutex probe_mu_;
    std::function<bool()> pick_place_probe_;
    std::function<std::string()> pick_label_reader_;
    std::string cached_pick_label_;
    std::function<bool()> curiosity_probe_;
    mutable std::mutex mu_;
    luma::core::ArmPose comfort_park_pose_;
    luma::core::ArmPose pose_;
    int16_t current_id1_pulse_ = 2048;
    bool torque_enabled_ = false;
    luma::core::SteadyMs last_doa_wake_ms_ = 0;
    float last_doa_target_yaw_deg_ = 0.0f;
    uint8_t light_percent_ = 0;
    bool tracking_active_ = false;
    bool servo_locked_ = false;
    bool is_repositioning_ = false;
    luma::core::SteadyMs align_start_ms_ = 0;
    luma::core::SteadyMs in_deadband_since_ms_ = 0;
    luma::core::SteadyMs locked_since_ms_ = 0;
    luma::core::SteadyMs relock_shift_since_ms_ = 0;
    bool curiosity_lifted_ = false;
};

void drawBrainHud(cv::Mat& vis,
                  const luma::perception::DetectionFrame& det_frame,
                  luma::skills::ReadingState sm_state,
                  const std::string& active_skill,
                  const std::string& active_skill_state,
                  uint8_t light_pct,
                  float lux,
                  uint64_t dropped_frames,
                  const luma::app::AppStats& stats,
                  bool execute) {
    for (const auto& d : det_frame.detections) {
        const cv::Point p1(static_cast<int>(d.x1), static_cast<int>(d.y1));
        const cv::Point p2(static_cast<int>(d.x2), static_cast<int>(d.y2));
        cv::rectangle(vis, p1, p2, cv::Scalar(0, 220, 90), 2);
        std::ostringstream oss;
        oss << d.label << " " << std::fixed << std::setprecision(2) << d.confidence;
        cv::putText(vis, oss.str(), cv::Point(p1.x, std::max(38, p1.y - 6)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.52, cv::Scalar(0, 255, 110), 2);
    }

    cv::rectangle(vis, cv::Point(0, 0), cv::Point(vis.cols, 28), cv::Scalar(20, 20, 20), -1);
    std::ostringstream top;
    top << (execute ? "EXEC" : "DRY") << " ";
    if (!active_skill.empty()) {
        top << active_skill << "[" << active_skill_state << "]";
    } else {
        top << "state=" << luma::skills::readingStateName(sm_state);
    }
    top << " lux=" << std::fixed << std::setprecision(1) << lux
        << " pwm=" << static_cast<int>(light_pct) << "%"
        << " vlm=" << stats.vlm_requests << "/" << stats.vlm_results
        << " servo=" << stats.servo_steps << " drop=" << dropped_frames;
    cv::putText(vis, top.str(), cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.44,
                cv::Scalar(240, 240, 240), 1);
}

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --model <path.rknn>   (default /root/luma-arm/assets/yolov5s-640-640.rknn)\n"
              << "  --camera <dev>        (default /dev/video81)\n"
              << "  --serial <dev>        (default /dev/ttyUSB0)\n"
              << "  --baud <rate>         (default 1000000)\n"
              << "  --width <W>           (default 640)\n"
              << "  --height <H>          (default 480)\n"
              << "  --rotate <deg>        (0|90|180|270, default 0)\n"
              << "  --conf <float>        (default 0.25, enter threshold)\n"
              << "  --track-conf <float>  (default 0.18, book maintain threshold during lit tracking)\n"
              << "  --phone-conf <float>  (default 0.14, cell phone recall floor during curiosity observation)\n"
              << "  --book-lost-ms <ms>   (default 18000, continuous book-closed timeout before lamp off)\n"
              << "  --lux <float>         (default -1.0 = missing sensor -> dark allowed)\n"
              << "  --x-sign <1|-1>       (default -1.0)\n"
              << "  --y-sign <1|-1>       (default -1.0)\n"
              << "  --deadband <float>    (default 0.08, normalized center deadband for visual servo)\n"
              << "  --mjpeg-port <port>   (default 8088, 0=off)\n"
              << "  --duration-sec <S>    (default 0 = run until Ctrl-C)\n"
              << "  --assume-person       (inject person presence when testing with desk wrist cam)\n"
              << "  --auto-search         (safe SafetyGuard-checked sweep if book not initially visible)\n"
              << "  --save-snap <prefix>  (save initial & latest annotated HUD JPEGs)\n"
              << "  --goto <X,Y,Z,P,C>    (move safely to pose before capture loop when --execute)\n"
              << "  --collect-dir <dir>   (save raw clean frames without HUD for dataset capture)\n"
              << "  --collect-interval-ms <ms> (default 800)\n"
              << "  --gripper-mask-ratio <r> (default 0.78, filter bottom gripper cell phone false-positive; 0=off)\n"
              << "  --vlm-url <url>       (optional OpenAI/Gemini compatible endpoint)\n"
              << "  --vlm-model <name>    (default gemini-2.5-flash)\n"
              << "  --dry-run             (default: safe simulation, 0 move bytes sent)\n"
              << "  --relay-serial <dev>  (optional LCUS-1 USB relay e.g. /dev/ttyUSB1)\n"
              << "  --relay-baud <baud>   (default 9600)\n"
              << "  --tts-model-dir <dir> (optional sherpa-onnx TTS dir for voice output)\n"
              << "  --audio-device <alsa> (default hw:CARD=rockchipes8388,DEV=0)\n"
              << "  --tts-gain <float>    (default 0.65)\n"
              << "  --tts-tail-hold-ms <ms> (default 300, half-duplex post-TTS cooldown)\n"
              << "  --no-tts              (disable audio TTS speaker)\n"
              << "  --kws-model-dir <dir> (optional sherpa-onnx KWS dir for wake/interrupt)\n"
              << "  --kws-keywords <file> (optional KWS keywords.txt path)\n"
              << "  --kws-threshold <f>   (default 0.05)\n"
              << "  --kws-score <float>   (default 3.5)\n"
              << "  --kws-input-gain <f>  (default 2.5)\n"
              << "  --kws-threads <N>     (default 2)\n"
              << "  --no-half-duplex-gate (disable anti-self-excitation gate during TTS)\n"
              << "  --no-i2c-fix          (disable ES8388 i2c-7 fix, auto-off for non-ES8388 USB speakers)\n"
              << "  --doa-serial <dev>    (optional Linggou R1 6-mic DOA UART, e.g. /dev/luma_doa)\n"
              << "  --doa-baud <rate>     (default 115200)\n"
              << "  --doa-config <path>   (optional DOA calibration cfg; auto-loads config/doa_calibration.cfg)\n"
              << "  --doa-zero-offset <d> (override calibrated zero_offset_deg)\n"
              << "  --doa-sign <+1|-1>    (override calibrated angle_sign)\n"
              << "  --doa-yaw-min <deg>   (override soft min yaw inside [-115, +28])\n"
              << "  --doa-yaw-max <deg>   (override soft max yaw inside [-115, +28])\n"
              << "  --doa-rear-margin <d> (override rear blind zone reject margin, default 35.0)\n"
              << "  --doa-min-score <f>   (override min wakeup score, 0=off)\n"
              << "  --doa-cooldown-ms <m> (DOA wakeup cooldown ms, default 800)\n"
              << "  --no-doa-gate         (disable half-duplex mute gate on DOA source)\n"
              << "  --global-camera <dev> (optional global eye camera, e.g. /dev/video62)\n"
              << "  --global-model <path> (optional RKNN model for global eye; defaults to --model)\n"
              << "  --global-width <W>    (default 1280)\n"
              << "  --global-height <H>   (default 720)\n"
              << "  --global-rotate <deg> (0|90|180|270, default 270)\n"
              << "  --global-conf <float> (default 0.25)\n"
              << "  --global-roi-ymin <r> (default 0.30, ignore upper-wall book false positives)\n"
              << "  --global-x-u0 <mm>    (default 180.0)\n"
              << "  --global-x-u1 <mm>    (default 265.0)\n"
              << "  --global-y-v0 <mm>    (default 40.0)\n"
              << "  --global-y-v1 <mm>    (default -100.0)\n"
              << "  --global-swap-xy      (map global X->arm X and global Y->arm Y)\n"
              << "  --simulate-wake-ms <ms> (optional simulated kWake injection after ms; 0=off)\n"
              << "  --simulate-stop-after-lit-sec <S> (optional auto kStop after S sec lit; 0=off)\n"
              << "  --e2e-self-wake <text> (optional acoustic self-wake utterance via speaker)\n"
              << "  --enable-curiosity    (mount V2 PostReadingCuriositySkill for 4A/4C live show)\n"
              << "  --curiosity-demo-fast (short thresholds for quick live demo: book_lost=5s, phone=6s, gaze=3s)\n"
              << "  --curiosity-phone-ms <ms> (default 60000, continuous person+phone before VLM)\n"
              << "  --curiosity-gaze-ms <ms>  (default 3000, silent playful gaze duration)\n"
              << "  --curiosity-scan-dwell-ms <ms> (default 2000, dwell time per search yaw)\n"
              << "  --enable-pick-place   (mount V3 PickPlaceSkill triggered by voice '整理桌面')\n"
              << "  --homography <path>   (load desk_homography.cfg and enable PickPlaceSkill)\n"
              << "  --pick-targets <csv>  (comma-separated target labels, default bottle,cup,mouse,remote)\n"
              << "  --pick-max-objects <N> (max objects per tidy session, default 6)\n"
              << "  --pick-drop-slots <s> (semicolon-separated x,y,z[,label] drop slots)\n"
              << "  --pick-detect-preoccupied (auto-mark preoccupied drop slots during global scan)\n"
              << "  --simulate-tidy-ms <ms> (optional simulated kTidyDesk injection after ms; 0=off)\n"
              << "  --warmup-frames <N>   (AE warmup drop frames, -1=auto: 0 for V4L2, 25 for MIPI/GStreamer)\n"
              << "  --execute             (drive physical arm)\n"
              << "  --no-arm              (skip serial connect)\n";
}

}  // namespace

int main(int argc, char** argv) {
    bool silent_night = false;
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv, &silent_night);
        ng_rc != 0) {
        return ng_rc;
    }
    std::string model_path = "/root/luma-arm/assets/yolov5s-640-640.rknn";
    std::string camera_dev = "/dev/video81";
    std::string global_camera_dev;
    std::string global_model_path;
    int global_width = 1280;
    int global_height = 720;
    int global_rotate_deg = 270;
    float global_conf_thresh = 0.25f;
    float global_roi_ymin = 0.30f;
    luma::algo::GlobalHandEyeConfig global_he_cfg{};
    int64_t simulate_wake_ms = 0;
    int64_t simulate_tidy_ms = 0;
    int64_t simulate_stop_after_lit_sec = 0;
    std::string e2e_self_wake_phrase;
    std::string serial_dev = "/dev/ttyUSB0";
    uint32_t baud = 1000000U;
    std::string relay_serial;
    uint32_t relay_baud = 9600U;
    std::string tts_model_dir;
    std::string audio_device = "hw:CARD=rockchipes8388,DEV=0";
    float tts_gain = 0.65f;
    int64_t tts_tail_hold_ms = 300;
    bool no_tts = false;
    std::string kws_model_dir;
    std::string kws_keywords;
    float kws_threshold = 0.05f;
    float kws_score = 3.5f;
    float kws_input_gain = 2.5f;
    int32_t kws_threads = 2;
    bool half_duplex_gate = true;
    bool no_i2c_fix = false;
    std::string doa_serial;
    uint32_t doa_baud = 115200U;
    std::string doa_config_path;
    luma::algo::DoaYawConfig cli_doa_cfg{};
    bool doa_zero_set = false;
    bool doa_sign_set = false;
    bool doa_yaw_min_set = false;
    bool doa_yaw_max_set = false;
    bool doa_rear_margin_set = false;
    float doa_min_score = 0.0f;
    int64_t doa_cooldown_ms = 800;
    bool doa_gate_enabled = true;
    int width = 640;
    int height = 480;
    int rotate_deg = 0;
    float conf_thresh = 0.25f;
    float track_conf_thresh = 0.18f;
    float phone_conf_thresh = 0.14f;
    int64_t book_lost_ms = 18000;
    bool book_lost_ms_set = false;
    bool enable_curiosity = false;
    bool curiosity_demo_fast = false;
    int64_t curiosity_phone_ms = 60000;
    bool curiosity_phone_ms_set = false;
    int64_t curiosity_gaze_ms = 3000;
    int64_t curiosity_scan_dwell_ms = 2000;
    bool enable_pick_place = false;
    std::string homography_path;
    luma::skills::PickPlaceConfig pick_cfg{};
    float lux_override = -1.0f;
    float x_sign = -1.0f;
    float y_sign = -1.0f;
    float servo_deadband = 0.08f;
    uint16_t mjpeg_port = 8088;
    int duration_sec = 0;
    int warmup_frames = -1;
    bool assume_person = false;
    bool auto_search = false;
    std::string snap_prefix;
    std::string goto_spec;
    std::string collect_dir;
    int64_t collect_interval_ms = 800;
    float gripper_mask_ratio = 0.78f;
    bool execute = false;
    bool no_arm = false;
    luma::cognition::CloudVlmConfig vlm_cfg{};

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--model") model_path = needVal("--model");
        else if (arg == "--camera") camera_dev = needVal("--camera");
        else if (arg == "--serial") serial_dev = needVal("--serial");
        else if (arg == "--baud") baud = static_cast<uint32_t>(std::stoul(needVal("--baud")));
        else if (arg == "--relay-serial") relay_serial = needVal("--relay-serial");
        else if (arg == "--relay-baud")
            relay_baud = static_cast<uint32_t>(std::stoul(needVal("--relay-baud")));
        else if (arg == "--tts-model-dir") tts_model_dir = needVal("--tts-model-dir");
        else if (arg == "--audio-device") audio_device = needVal("--audio-device");
        else if (arg == "--tts-gain") tts_gain = std::stof(needVal("--tts-gain"));
        else if (arg == "--tts-tail-hold-ms")
            tts_tail_hold_ms = std::stoll(needVal("--tts-tail-hold-ms"));
        else if (arg == "--no-tts") no_tts = true;
        else if (arg == "--kws-model-dir") kws_model_dir = needVal("--kws-model-dir");
        else if (arg == "--kws-keywords") kws_keywords = needVal("--kws-keywords");
        else if (arg == "--kws-threshold") kws_threshold = std::stof(needVal("--kws-threshold"));
        else if (arg == "--kws-score") kws_score = std::stof(needVal("--kws-score"));
        else if (arg == "--kws-input-gain") kws_input_gain = std::stof(needVal("--kws-input-gain"));
        else if (arg == "--kws-threads") kws_threads = std::stoi(needVal("--kws-threads"));
        else if (arg == "--no-half-duplex-gate") half_duplex_gate = false;
        else if (arg == "--no-i2c-fix") no_i2c_fix = true;
        else if (arg == "--doa-serial") doa_serial = needVal("--doa-serial");
        else if (arg == "--doa-baud")
            doa_baud = static_cast<uint32_t>(std::stoul(needVal("--doa-baud")));
        else if (arg == "--doa-config") doa_config_path = needVal("--doa-config");
        else if (arg == "--doa-zero-offset") {
            cli_doa_cfg.zero_offset_deg = std::stof(needVal("--doa-zero-offset"));
            doa_zero_set = true;
        } else if (arg == "--doa-sign") {
            cli_doa_cfg.angle_sign = std::stof(needVal("--doa-sign"));
            doa_sign_set = true;
        } else if (arg == "--doa-yaw-min") {
            cli_doa_cfg.min_yaw_deg = std::stof(needVal("--doa-yaw-min"));
            doa_yaw_min_set = true;
        } else if (arg == "--doa-yaw-max") {
            cli_doa_cfg.max_yaw_deg = std::stof(needVal("--doa-yaw-max"));
            doa_yaw_max_set = true;
        } else if (arg == "--doa-rear-margin") {
            cli_doa_cfg.reject_rear_margin_deg = std::stof(needVal("--doa-rear-margin"));
            doa_rear_margin_set = true;
        } else if (arg == "--doa-min-score") doa_min_score = std::stof(needVal("--doa-min-score"));
        else if (arg == "--doa-cooldown-ms")
            doa_cooldown_ms = std::stoll(needVal("--doa-cooldown-ms"));
        else if (arg == "--no-doa-gate") doa_gate_enabled = false;
        else if (arg == "--global-camera") global_camera_dev = needVal("--global-camera");
        else if (arg == "--global-model") global_model_path = needVal("--global-model");
        else if (arg == "--global-width") global_width = std::stoi(needVal("--global-width"));
        else if (arg == "--global-height") global_height = std::stoi(needVal("--global-height"));
        else if (arg == "--global-rotate") global_rotate_deg = std::stoi(needVal("--global-rotate"));
        else if (arg == "--global-conf") global_conf_thresh = std::stof(needVal("--global-conf"));
        else if (arg == "--global-roi-ymin") global_roi_ymin = std::stof(needVal("--global-roi-ymin"));
        else if (arg == "--global-x-u0") global_he_cfg.x_at_u0_mm = std::stof(needVal("--global-x-u0"));
        else if (arg == "--global-x-u1") global_he_cfg.x_at_u1_mm = std::stof(needVal("--global-x-u1"));
        else if (arg == "--global-y-v0") global_he_cfg.y_at_v0_mm = std::stof(needVal("--global-y-v0"));
        else if (arg == "--global-y-v1") global_he_cfg.y_at_v1_mm = std::stof(needVal("--global-y-v1"));
        else if (arg == "--global-swap-xy") global_he_cfg.swap_xy = true;
        else if (arg == "--simulate-wake-ms")
            simulate_wake_ms = std::stoll(needVal("--simulate-wake-ms"));
        else if (arg == "--simulate-tidy-ms")
            simulate_tidy_ms = std::stoll(needVal("--simulate-tidy-ms"));
        else if (arg == "--simulate-stop-after-lit-sec")
            simulate_stop_after_lit_sec = std::stoll(needVal("--simulate-stop-after-lit-sec"));
        else if (arg == "--e2e-self-wake") e2e_self_wake_phrase = needVal("--e2e-self-wake");
        else if (arg == "--width") width = std::stoi(needVal("--width"));
        else if (arg == "--height") height = std::stoi(needVal("--height"));
        else if (arg == "--rotate") rotate_deg = std::stoi(needVal("--rotate"));
        else if (arg == "--conf") conf_thresh = std::stof(needVal("--conf"));
        else if (arg == "--track-conf") track_conf_thresh = std::stof(needVal("--track-conf"));
        else if (arg == "--phone-conf") phone_conf_thresh = std::stof(needVal("--phone-conf"));
        else if (arg == "--book-lost-ms") {
            book_lost_ms = std::stoll(needVal("--book-lost-ms"));
            book_lost_ms_set = true;
        } else if (arg == "--enable-curiosity") {
            enable_curiosity = true;
        } else if (arg == "--curiosity-demo-fast") {
            enable_curiosity = true;
            curiosity_demo_fast = true;
        } else if (arg == "--curiosity-phone-ms") {
            curiosity_phone_ms = std::stoll(needVal("--curiosity-phone-ms"));
            curiosity_phone_ms_set = true;
        } else if (arg == "--curiosity-gaze-ms") {
            curiosity_gaze_ms = std::stoll(needVal("--curiosity-gaze-ms"));
        } else if (arg == "--curiosity-scan-dwell-ms") {
            curiosity_scan_dwell_ms = std::stoll(needVal("--curiosity-scan-dwell-ms"));
        } else if (arg == "--enable-pick-place") {
            enable_pick_place = true;
        } else if (arg == "--homography") {
            homography_path = needVal("--homography");
            enable_pick_place = true;
        } else if (arg == "--pick-targets") {
            pick_cfg.target_labels = luma::skills::parseTargetLabelsCsv(needVal("--pick-targets"));
        } else if (arg == "--pick-max-objects") {
            pick_cfg.max_objects_per_session = std::stoi(needVal("--pick-max-objects"));
        } else if (arg == "--pick-drop-slots") {
            std::vector<luma::skills::DropZoneSlot> slots;
            const auto slot_st =
                luma::skills::parseDropSlotsSpec(needVal("--pick-drop-slots"), slots);
            if (!slot_st.ok()) {
                std::cerr << "[FAIL] Invalid --pick-drop-slots: " << slot_st.message << "\n";
                return 2;
            }
            pick_cfg.drop_slots = std::move(slots);
        } else if (arg == "--pick-layout") {
            luma::skills::DeskLayoutSnapshot layout{};
            const auto lst = luma::skills::loadDeskLayoutFromFile(needVal("--pick-layout"), layout);
            if (!lst.ok()) {
                std::cerr << "[FAIL] Invalid --pick-layout: " << lst.message << "\n";
                return 2;
            }
            pick_cfg.drop_slots = std::move(layout.slots);
            pick_cfg.staging_slot = layout.staging_slot;
            pick_cfg.detect_preoccupied_drop_slots = true;
            enable_pick_place = true;
        } else if (arg == "--pick-grasp-z-map") {
            const auto gst = luma::skills::parseLabelGraspZSpec(needVal("--pick-grasp-z-map"),
                                                                pick_cfg.label_grasp_z_mm);
            if (!gst.ok()) {
                std::cerr << "[FAIL] Invalid --pick-grasp-z-map: " << gst.message << "\n";
                return 2;
            }
        } else if (arg == "--pick-hover-z") {
            pick_cfg.hover_z_mm = std::stof(needVal("--pick-hover-z"));
        } else if (arg == "--pick-hover-pitch") {
            pick_cfg.hover_pitch_deg = std::stof(needVal("--pick-hover-pitch"));
        } else if (arg == "--pick-pre-grasp-z") {
            pick_cfg.pre_grasp_z_mm = std::stof(needVal("--pick-pre-grasp-z"));
        } else if (arg == "--pick-grasp-z") {
            pick_cfg.grasp_z_mm = std::stof(needVal("--pick-grasp-z"));
        } else if (arg == "--pick-grasp-pitch") {
            pick_cfg.grasp_pitch_deg = std::stof(needVal("--pick-grasp-pitch"));
        } else if (arg == "--pick-transit-z") {
            pick_cfg.transit_z_mm = std::stof(needVal("--pick-transit-z"));
        } else if (arg == "--pick-claw-open") {
            pick_cfg.claw_open_deg = std::stof(needVal("--pick-claw-open"));
        } else if (arg == "--pick-claw-close") {
            pick_cfg.claw_close_deg = std::stof(needVal("--pick-claw-close"));
        } else if (arg == "--pick-offset-x") {
            pick_cfg.grasp_offset_x_mm = std::stof(needVal("--pick-offset-x"));
        } else if (arg == "--pick-offset-y") {
            pick_cfg.grasp_offset_y_mm = std::stof(needVal("--pick-offset-y"));
        } else if (arg == "--pick-align-dx") {
            pick_cfg.align_target_dx_norm = std::stof(needVal("--pick-align-dx"));
        } else if (arg == "--pick-align-dy") {
            pick_cfg.align_target_dy_norm = std::stof(needVal("--pick-align-dy"));
        } else if (arg == "--pick-detect-preoccupied") {
            pick_cfg.detect_preoccupied_drop_slots = true;
        }
        else if (arg == "--lux") lux_override = std::stof(needVal("--lux"));
        else if (arg == "--x-sign") x_sign = std::stof(needVal("--x-sign"));
        else if (arg == "--y-sign") y_sign = std::stof(needVal("--y-sign"));
        else if (arg == "--deadband") servo_deadband = std::stof(needVal("--deadband"));
        else if (arg == "--mjpeg-port")
            mjpeg_port = static_cast<uint16_t>(std::stoul(needVal("--mjpeg-port")));
        else if (arg == "--duration-sec") duration_sec = std::stoi(needVal("--duration-sec"));
        else if (arg == "--warmup-frames") warmup_frames = std::stoi(needVal("--warmup-frames"));
        else if (arg == "--assume-person") assume_person = true;
        else if (arg == "--auto-search") auto_search = true;
        else if (arg == "--save-snap") snap_prefix = needVal("--save-snap");
        else if (arg == "--goto") goto_spec = needVal("--goto");
        else if (arg == "--collect-dir") collect_dir = needVal("--collect-dir");
        else if (arg == "--collect-interval-ms")
            collect_interval_ms = std::stoll(needVal("--collect-interval-ms"));
        else if (arg == "--gripper-mask-ratio") gripper_mask_ratio = std::stof(needVal("--gripper-mask-ratio"));
        else if (arg == "--vlm-url") vlm_cfg.endpoint_url = needVal("--vlm-url");
        else if (arg == "--vlm-model") vlm_cfg.model_name = needVal("--vlm-model");
        else if (arg == "--dry-run" || arg == "--sim-silent") {
            execute = false;
            if (arg == "--sim-silent") {
                no_arm = true;
                no_tts = true;
            }
        }
        else if (arg == "--execute") execute = true;
        else if (arg == "--no-arm") no_arm = true;
        else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    std::signal(SIGINT, onSigInt);

    luma::perception::Yolov5Config yolo_cfg{};
    yolo_cfg.conf_threshold =
        std::min(conf_thresh, std::min(track_conf_thresh, phone_conf_thresh));
    if (!global_camera_dev.empty()) {
        yolo_cfg.npu_core_mask = 1;  // Pin wrist eye to NPU Core 0
    }
    luma::perception::RknnYolov5Detector detector;
    if (const auto st = detector.init(model_path, yolo_cfg); !st.ok()) {
        std::cerr << "[FAIL] detector.init: " << st.message << "\n";
        return 1;
    }

    cv::VideoCapture cap;
    std::string cam_backend;
    bool is_gstreamer = false;
    if (!openCamera(cap, width, height, camera_dev, cam_backend, is_gstreamer)) {
        std::cerr << "[FAIL] Unable to open camera: " << camera_dev << "\n";
        return 1;
    }
    std::cout << "[INIT] Wrist Camera: " << camera_dev << " via " << cam_backend << "\n";
    const int effective_warmup = (warmup_frames >= 0) ? warmup_frames : (is_gstreamer ? 25 : 0);
    if (effective_warmup > 0) {
        warmupCameraFrames(cap, effective_warmup, 1500);
    }

    // Optional Global Eye (IMX415 /dev/video62) on NPU Core 1
    std::unique_ptr<luma::perception::RknnYolov5Detector> global_detector;
    cv::VideoCapture global_cap;
    bool global_cam_ready = false;
    if (!global_camera_dev.empty()) {
        luma::perception::Yolov5Config g_cfg{};
        g_cfg.conf_threshold = std::min(global_conf_thresh, phone_conf_thresh);
        g_cfg.npu_core_mask = 2;  // Pin global eye to NPU Core 1
        global_detector = std::make_unique<luma::perception::RknnYolov5Detector>();
        const std::string g_model = global_model_path.empty() ? model_path : global_model_path;
        if (const auto gst = global_detector->init(g_model, g_cfg); !gst.ok()) {
            std::cerr << "[FAIL] global_detector.init: " << gst.message << "\n";
            return 1;
        }
        std::string g_backend;
        bool g_is_gst = false;
        if (!openCamera(global_cap, global_width, global_height, global_camera_dev, g_backend,
                        g_is_gst)) {
            std::cerr << "[FAIL] Unable to open global camera: " << global_camera_dev << "\n";
            return 1;
        }
        std::cout << "[INIT] Global Camera: " << global_camera_dev << " via " << g_backend
                  << " (rotate=" << global_rotate_deg << ", NPU=Core1)\n";
        if (g_is_gst) {
            warmupCameraFrames(global_cap, 25, 1500);
        }
        global_cam_ready = true;
    }

    luma::perception::MjpegStreamServer mjpeg_server;
    if (mjpeg_port > 0 && !mjpeg_server.start(mjpeg_port)) {
        std::cerr << "[FAIL] Cannot bind MJPEG port " << mjpeg_port << "\n";
        return 1;
    }

    luma::core::ArmPose initial_pose{140.0f, 0.0f, 165.0f, -35.0f, 0.0f, -30.0f};
    int16_t initial_id1_pulse = 2048;
    std::unique_ptr<luma::hal::PosixSerialTransport> serial;
    std::unique_ptr<luma::execution::NexArmDriver> driver;
    if (!no_arm) {
        serial = std::make_unique<luma::hal::PosixSerialTransport>(serial_dev, baud);
        driver = std::make_unique<luma::execution::NexArmDriver>(*serial);
        if (driver->connect().ok()) {
            luma::core::ArmStateMsg arm_state{};
            for (int attempt = 0; attempt < 4; ++attempt) {
                if (driver->getCurrentState(arm_state, 1000).ok()) {
                    initial_pose = arm_state.gripper_pose;
                    initial_id1_pulse = arm_state.servo_pulses[0];
                    std::cout << "[INIT] Arm ready X=" << initial_pose.x_mm
                              << " Y=" << initial_pose.y_mm << " Z=" << initial_pose.z_mm
                              << " Pitch=" << initial_pose.pitch_deg
                              << " ID1=" << initial_id1_pulse
                              << " V=" << arm_state.supply_mv << "mV\n";
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
            }
        } else if (execute) {
            std::cerr << "[FAIL] Serial connect failed in --execute mode\n";
            mjpeg_server.stop();
            return 1;
        }
    }

    std::shared_ptr<luma::hal::PosixSerialTransport> relay_transport;
    std::unique_ptr<luma::hal::LcusRelayLight> relay;
    if (!relay_serial.empty()) {
        relay_transport =
            std::make_shared<luma::hal::PosixSerialTransport>(relay_serial, relay_baud);
        const auto rst = relay_transport->open();
        if (rst.ok()) {
            relay = std::make_unique<luma::hal::LcusRelayLight>(relay_transport);
            if (execute) {
                (void)relay->setOn(false, true);
                std::cout << "[INIT] Relay ready " << relay_serial << " @ " << relay_baud
                          << "bps (initial=OFF)\n";
            } else {
                std::cout << "[INIT] Relay opened " << relay_serial << " @ " << relay_baud
                          << "bps [DRY-RUN]\n";
            }
        } else if (execute) {
            std::cerr << "[FAIL] Relay open failed (" << relay_serial << "): " << rst.message
                      << "\n";
            mjpeg_server.stop();
            return 1;
        }
    }

    std::unique_ptr<luma::execution::AsyncTtsSpeaker> speaker;
#ifdef LUMA_HAS_ALSA
    if (!no_tts) {
        std::shared_ptr<luma::execution::ITtsEngine> tts_engine;
        if (!tts_model_dir.empty()) {
#ifdef LUMA_HAS_SHERPA_ONNX
            auto sherpa = std::make_shared<luma::execution::SherpaTtsEngine>();
            luma::execution::SherpaTtsConfig scfg{};
            scfg.model_dir = tts_model_dir;
            if (sherpa->init(scfg).ok()) {
                tts_engine = sherpa;
                std::cout << "[INIT] SherpaTtsEngine ready from " << tts_model_dir << "\n";
            } else {
                std::cerr << "[WARN] SherpaTtsEngine init failed, falling back to tone\n";
            }
#else
            std::cerr << "[WARN] Built without LUMA_ENABLE_SHERPA_ONNX, using tone fallback\n";
#endif
        }
        if (tts_engine == nullptr) {
            tts_engine = std::make_shared<luma::execution::ToneFallbackTtsEngine>(16000);
        }
        auto audio_dev = std::make_shared<luma::hal::AlsaAudioDevice>();
        luma::execution::AsyncTtsConfig tcfg{};
        tcfg.audio_cfg.device_name = audio_device;
        tcfg.audio_cfg.enable_es8388_i2c_fix =
            !no_i2c_fix && (audio_device.find("es8388") != std::string::npos ||
                            audio_device.find("ES8388") != std::string::npos);
        tcfg.gain = tts_gain;
        tcfg.speaking_tail_hold_ms = tts_tail_hold_ms;
        speaker = std::make_unique<luma::execution::AsyncTtsSpeaker>(tts_engine, audio_dev, tcfg);
        if (!speaker->start().ok()) {
            std::cerr << "[WARN] AsyncTtsSpeaker start failed, disabling TTS\n";
            speaker.reset();
        }
    }
#else
    (void)tts_model_dir;
    (void)audio_device;
    (void)tts_gain;
    (void)tts_tail_hold_ms;
    (void)no_tts;
#endif

    luma::safety::SafetyLimits limits{};
    luma::algo::VisualServoConfig servo_cfg{};
    // 与开灯态滞回阈值对齐：避免暖光反光把 book 置信度压到 [track_conf, conf) 区间时保灯不关却停止追书
    servo_cfg.min_confidence = std::min(conf_thresh, track_conf_thresh);
    servo_cfg.deadband_norm = servo_deadband;
    servo_cfg.x_sign = x_sign;
    servo_cfg.y_sign = y_sign;
    servo_cfg.default_duration_ms = 500;
    ServoPolicyConfig servo_policy{};
    servo_policy.relock_min_conf = conf_thresh;

    auto executor = std::make_shared<NexArmExecutor>(driver.get(), relay.get(), speaker.get(),
                                                     limits, servo_cfg, servo_policy, execute,
                                                     true, initial_pose, initial_id1_pulse);
    if (!goto_spec.empty()) {
        luma::core::ArmPose gp{};
        char comma = 0;
        std::istringstream gss(goto_spec);
        if (gss >> gp.x_mm >> comma >> gp.y_mm >> comma >> gp.z_mm >> comma >> gp.pitch_deg >>
            comma >> gp.claw_deg) {
            gp.roll_deg = 0.0f;
            if (!executor->moveSafePose(gp, 1200, "GOTO").ok()) {
                mjpeg_server.stop();
                return 1;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1400));
            if (execute && driver != nullptr) {
                luma::core::ArmStateMsg settled{};
                if (driver->getCurrentState(settled, 1000).ok()) {
                    std::cout << "[GOTO-SETTLED] X=" << settled.gripper_pose.x_mm
                              << " Y=" << settled.gripper_pose.y_mm
                              << " Z=" << settled.gripper_pose.z_mm
                              << " Pitch=" << settled.gripper_pose.pitch_deg << "\n";
                }
            }
        } else {
            std::cerr << "[FAIL] Invalid --goto format, expected X,Y,Z,Pitch,Claw\n";
            mjpeg_server.stop();
            return 2;
        }
    }
    auto cloud_vlm = std::make_shared<luma::cognition::CloudVlmProvider>(vlm_cfg);
    std::cout << "[INIT] CloudVlmProvider available=" << (cloud_vlm->isAvailable() ? 1 : 0)
              << " (fallback=RuleFallbackProvider)\n";

    if (curiosity_demo_fast) {
        if (!book_lost_ms_set) {
            book_lost_ms = 5000;
        }
        if (!curiosity_phone_ms_set) {
            curiosity_phone_ms = 6000;
        }
        if (curiosity_scan_dwell_ms == 2000) {
            curiosity_scan_dwell_ms = 1800;
        }
    }

    const luma::safety::SafetyGuard demo_safety_guard(limits);
    luma::app::InProcAppConfig app_cfg{};
    app_cfg.lux_override = lux_override;
    app_cfg.reading_cfg.book_lost_confirm_ms = book_lost_ms;
    app_cfg.reading_cfg.require_person_during_tracking = false;
    app_cfg.reading_cfg.require_debounced_on_scene_trigger = true;
    // 实机桌面低力矩俯拍伴读默认位姿：收紧 X=220/Z=270 减轻肩部 ID2 重力力矩，远距靠腕部 Pitch 抬角投光
    app_cfg.reading_cfg.fallback_reading_pose =
        luma::core::ArmPose{220.0f, 0.0f, 270.0f, -45.0f, 0.0f, -45.0f};
    if (global_cam_ready || auto_search) {
        app_cfg.reading_cfg.orient_timeout_ms = 20000;
    }
    luma::app::InProcApp app(limits, executor, cloud_vlm, app_cfg);
    if (enable_curiosity) {
        luma::skills::PostReadingCuriosityConfig ccfg{};
        ccfg.scan_dwell_ms = curiosity_scan_dwell_ms;
        ccfg.phone_confirm_ms = curiosity_phone_ms;
        ccfg.gaze_hold_ms = curiosity_gaze_ms;
        if (curiosity_demo_fast) {
            ccfg.person_lost_ms = 4000;
            ccfg.observe_max_ms = 30000;
            ccfg.remind_hold_ms = 2500;
            ccfg.phone_dropout_grace_ms = 2000;
        }
        const auto reg_st = app.registerSkill(
            std::make_unique<luma::skills::PostReadingCuriositySkill>(demo_safety_guard, ccfg));
        if (!reg_st.ok()) {
            std::cerr << "[FAIL] registerSkill(PostReadingCuriositySkill): " << reg_st.message
                      << "\n";
            mjpeg_server.stop();
            return 1;
        }
        std::cout << "[INIT] PostReadingCuriositySkill mounted (demo_fast="
                  << (curiosity_demo_fast ? 1 : 0)
                  << ", book_lost_ms=" << book_lost_ms
                  << ", phone_ms=" << curiosity_phone_ms
                  << ", gaze_ms=" << curiosity_gaze_ms << ")\n";
    }
    luma::algo::HomographyMapper global_homography_readonly{};
    luma::perception::DeskBottleDetector desk_bottle_detector;
    luma::skills::PickPlaceSkill* pick_skill_raw = nullptr;
    if (enable_pick_place) {
        luma::algo::HomographyMapper homography{};
        if (!homography_path.empty()) {
            const auto hst = homography.loadFromFile(homography_path);
            if (!hst.ok()) {
                std::cerr << "[FAIL] Failed to load --homography " << homography_path << ": "
                          << hst.message << "\n";
                mjpeg_server.stop();
                return 1;
            }
        }
        global_homography_readonly = homography;
        auto pick_skill = std::make_unique<luma::skills::PickPlaceSkill>(
            demo_safety_guard, std::move(homography), pick_cfg);
        pick_skill_raw = pick_skill.get();
        const auto reg_st = app.registerSkill(std::move(pick_skill));
        if (!reg_st.ok()) {
            std::cerr << "[FAIL] registerSkill(PickPlaceSkill): " << reg_st.message << "\n";
            mjpeg_server.stop();
            return 1;
        }
        std::cout << "[INIT] PickPlaceSkill mounted (homography="
                  << (homography_path.empty() ? "uncalibrated" : homography_path)
                  << ", slots=" << pick_cfg.drop_slots.size()
                  << ", staging=" << (pick_cfg.staging_slot.has_value() ? 1 : 0)
                  << ", max_objects=" << pick_cfg.max_objects_per_session
                  << ", detect_preoccupied="
                  << (pick_cfg.detect_preoccupied_drop_slots ? 1 : 0) << ")\n";
    }
    executor->setCuriosityActiveProbe(
        [&app]() { return app.activeSkillName() == "post_reading_curiosity"; });
    executor->setPickPlaceActiveProbe(
        [&app]() { return app.activeSkillName() == "pick_place"; });
    if (pick_skill_raw != nullptr) {
        executor->setActivePickLabelReader(
            [pick_skill_raw]() { return pick_skill_raw->activeTargetLabel(); });
    }
    if (const auto st = app.start(); !st.ok()) {
        std::cerr << "[FAIL] InProcApp::start: " << st.message << "\n";
        mjpeg_server.stop();
        return 1;
    }

    std::atomic<bool> self_wake_bypass_gate{false};
    std::unique_ptr<luma::perception::AudioFrontEnd> audio_frontend;
#if defined(LUMA_HAS_ALSA) && defined(LUMA_HAS_SHERPA_ONNX)
    if (!kws_model_dir.empty()) {
        auto kws_engine = std::make_shared<luma::perception::SherpaKwsEngine>();
        luma::perception::SherpaKwsConfig kcfg{};
        kcfg.model_dir = kws_model_dir;
        kcfg.keywords_file = kws_keywords;
        kcfg.num_threads = kws_threads;
        kcfg.keywords_score = kws_score;
        kcfg.keywords_threshold = kws_threshold;
        if (const auto kst = kws_engine->init(kcfg); kst.ok()) {
            auto kws_audio_dev = std::make_shared<luma::hal::AlsaAudioDevice>();
            luma::perception::AudioFrontEndConfig fe_cfg{};
            fe_cfg.audio_cfg.device_name = audio_device;
            fe_cfg.input_gain = kws_input_gain;
            fe_cfg.enable_half_duplex_gate = half_duplex_gate;

            audio_frontend = std::make_unique<luma::perception::AudioFrontEnd>(
                kws_audio_dev, kws_engine, fe_cfg);
            if (half_duplex_gate && speaker != nullptr) {
                (void)audio_frontend->setMuteGate(
                    [sp = speaker.get(), &self_wake_bypass_gate](luma::core::SteadyMs now_ms) {
                        if (self_wake_bypass_gate.load(std::memory_order_acquire)) {
                            return false;
                        }
                        return sp->isSpeakingOrCooling(now_ms);
                    });
            }

            const auto fe_st = audio_frontend->start([&](const luma::perception::AudioEvent& ev) {
                std::cout << "[KWS] keyword=" << ev.keyword << " cmd="
                          << luma::perception::audioCommandKindName(ev.command_kind)
                          << " rms=" << std::fixed << std::setprecision(1) << ev.rms_dbfs
                          << "dBFS\n";
                luma::skills::VoiceCommandEvent vcmd{};
                vcmd.timestamp_ms = ev.timestamp_ms;
                vcmd.has_doa = ev.doa_valid;
                vcmd.doa_angle_deg = ev.doa_angle_deg;
                switch (ev.command_kind) {
                    case luma::perception::AudioCommandKind::kStop:
                        if (speaker != nullptr) {
                            speaker->cancelCurrent();
                        }
                        vcmd.type = luma::skills::VoiceCommandType::kStop;
                        app.pushVoiceCommand(vcmd);
                        break;
                    case luma::perception::AudioCommandKind::kResume:
                        vcmd.type = luma::skills::VoiceCommandType::kResume;
                        app.pushVoiceCommand(vcmd);
                        break;
                    case luma::perception::AudioCommandKind::kTidyDesk:
                        self_wake_bypass_gate.store(false, std::memory_order_release);
                        vcmd.type = luma::skills::VoiceCommandType::kTidyDesk;
                        app.pushVoiceCommand(vcmd);
                        break;
                    case luma::perception::AudioCommandKind::kWake:
                        self_wake_bypass_gate.store(false, std::memory_order_release);
                        vcmd.type = luma::skills::VoiceCommandType::kWake;
                        app.pushVoiceCommand(vcmd);
                        break;
                    case luma::perception::AudioCommandKind::kUnknown:
                        break;
                }
            });
            if (fe_st.ok()) {
                std::cout << "[INIT] AudioFrontEnd KWS ready from " << kws_model_dir
                          << " (half_duplex_gate=" << (half_duplex_gate ? 1 : 0) << ")\n";
            } else {
                std::cerr << "[WARN] AudioFrontEnd::start failed: " << fe_st.message << "\n";
                audio_frontend.reset();
            }
        } else {
            std::cerr << "[WARN] SherpaKwsEngine::init failed: " << kst.message << "\n";
        }
    }
#else
    (void)kws_model_dir;
    (void)kws_keywords;
    (void)kws_threshold;
    (void)kws_score;
    (void)kws_input_gain;
    (void)kws_threads;
    (void)half_duplex_gate;
    (void)no_i2c_fix;
#endif

    // Optional Linggou R1 6-Mic DOA Serial Source (enabled when --doa-serial is set)
    std::unique_ptr<luma::perception::LinggouDoaSource> doa_source;
    std::atomic<uint64_t> doa_rx_count{0};
    std::atomic<uint64_t> doa_rear_rej_count{0};
    luma::algo::DoaYawConfig doa_map_cfg{};
    if (!doa_serial.empty()) {
        std::string resolved_cfg = doa_config_path;
        if (resolved_cfg.empty()) {
            const char* auto_paths[] = {
                "config/doa_calibration.cfg",
                "/root/luma-arm/config/doa_calibration.cfg",
            };
            for (const char* p : auto_paths) {
                std::error_code ec;
                if (std::filesystem::exists(p, ec) && std::filesystem::is_regular_file(p, ec)) {
                    resolved_cfg = p;
                    break;
                }
            }
        }
        if (!resolved_cfg.empty()) {
            luma::algo::DoaYawConfig file_cfg{};
            const auto lst = luma::algo::DoaYawMapper::loadConfigFromFile(resolved_cfg, file_cfg);
            if (lst.ok()) {
                doa_map_cfg = file_cfg;
                std::cout << "[INIT] Loaded DOA calibration config " << resolved_cfg << "\n";
            } else if (!doa_config_path.empty()) {
                std::cerr << "[FAIL] Failed to load --doa-config " << resolved_cfg << ": "
                          << lst.message << "\n";
                app.stop();
                mjpeg_server.stop();
                return 1;
            }
        }
        if (doa_zero_set) doa_map_cfg.zero_offset_deg = cli_doa_cfg.zero_offset_deg;
        if (doa_sign_set) doa_map_cfg.angle_sign = cli_doa_cfg.angle_sign;
        if (doa_yaw_min_set) doa_map_cfg.min_yaw_deg = cli_doa_cfg.min_yaw_deg;
        if (doa_yaw_max_set) doa_map_cfg.max_yaw_deg = cli_doa_cfg.max_yaw_deg;
        if (doa_rear_margin_set) {
            doa_map_cfg.reject_rear_margin_deg = cli_doa_cfg.reject_rear_margin_deg;
        }
        doa_map_cfg.min_yaw_deg = std::max(doa_map_cfg.min_yaw_deg, limits.id1_min_deg);
        doa_map_cfg.max_yaw_deg = std::min(doa_map_cfg.max_yaw_deg, limits.id1_max_deg);

        const luma::algo::DoaYawMapper doa_mapper(doa_map_cfg);
        auto doa_transport =
            std::make_shared<luma::hal::PosixSerialTransport>(doa_serial, doa_baud);
        luma::perception::LinggouDoaSourceConfig dcfg{};
        dcfg.min_score = doa_min_score;
        dcfg.cooldown_ms = doa_cooldown_ms;
        dcfg.auto_handshake_ack = true;
        doa_source =
            std::make_unique<luma::perception::LinggouDoaSource>(std::move(doa_transport), dcfg);

        if (doa_gate_enabled && half_duplex_gate && speaker != nullptr) {
            (void)doa_source->setMuteGate(
                [sp = speaker.get(), &self_wake_bypass_gate](luma::core::SteadyMs now_ms) {
                    if (self_wake_bypass_gate.load(std::memory_order_acquire)) {
                        return false;
                    }
                    return sp->isSpeakingOrCooling(now_ms);
                });
        }

        const auto dst = doa_source->start(
            [doa_mapper, &app, &executor, &speaker, &self_wake_bypass_gate, &doa_rx_count,
             &doa_rear_rej_count](const luma::perception::linggou::WakeupEvent& ev) {
                doa_rx_count.fetch_add(1, std::memory_order_relaxed);
                const float cur_yaw = executor->currentYawDeg();
                const auto plan = doa_mapper.planTurn(ev.angle_deg, cur_yaw);
                const bool doa_usable = (plan.status == luma::algo::DoaPlanStatus::kMove ||
                                         plan.status == luma::algo::DoaPlanStatus::kInDeadband);
                if (!doa_usable) {
                    doa_rear_rej_count.fetch_add(1, std::memory_order_relaxed);
                }

                std::cout << "[DOA] raw=" << std::fixed << std::setprecision(1) << ev.angle_deg
                          << "deg rel=" << plan.relative_deg << "deg cur=" << cur_yaw
                          << "deg -> tgt=" << plan.target_yaw_deg << "deg(ID1="
                          << plan.target_id1_pulse << ") status="
                          << luma::algo::doaPlanStatusName(plan.status)
                          << " clamped=" << (plan.clamped ? 1 : 0) << " kw=\"" << ev.keyword
                          << "\"\n"
                          << std::flush;

                luma::skills::VoiceCommandEvent vcmd{};
                vcmd.timestamp_ms = ev.timestamp_ms;
                vcmd.has_doa = doa_usable;
                vcmd.doa_angle_deg = doa_usable ? plan.target_yaw_deg : 0.0f;

                const auto cmd_kind = luma::perception::classifyAudioKeyword(ev.keyword);
                if (cmd_kind == luma::perception::AudioCommandKind::kStop) {
                    if (speaker != nullptr) {
                        speaker->cancelCurrent();
                    }
                    vcmd.type = luma::skills::VoiceCommandType::kStop;
                    app.pushVoiceCommand(vcmd);
                } else if (cmd_kind == luma::perception::AudioCommandKind::kTidyDesk) {
                    self_wake_bypass_gate.store(false, std::memory_order_release);
                    vcmd.type = luma::skills::VoiceCommandType::kTidyDesk;
                    app.pushVoiceCommand(vcmd);
                } else if (cmd_kind == luma::perception::AudioCommandKind::kResume) {
                    vcmd.type = luma::skills::VoiceCommandType::kResume;
                    app.pushVoiceCommand(vcmd);
                } else {
                    self_wake_bypass_gate.store(false, std::memory_order_release);
                    if (doa_usable) {
                        executor->markDoaWakeOrient(ev.timestamp_ms, plan.target_yaw_deg);
                    }
                    vcmd.type = luma::skills::VoiceCommandType::kWake;
                    app.pushVoiceCommand(vcmd);
                }
            });
        if (dst.ok()) {
            std::cout << "[INIT] LinggouDoaSource ready on " << doa_serial
                      << " (zero_offset=" << doa_map_cfg.zero_offset_deg
                      << ", sign=" << doa_map_cfg.angle_sign
                      << ", bounds=[" << doa_map_cfg.min_yaw_deg << "," << doa_map_cfg.max_yaw_deg
                      << "], rear_margin=" << doa_map_cfg.reject_rear_margin_deg
                      << ", gate=" << ((doa_gate_enabled && half_duplex_gate) ? 1 : 0) << ")\n";
        } else {
            std::cerr << "[FAIL] LinggouDoaSource::start(" << doa_serial << "): " << dst.message
                      << "\n";
            app.stop();
            mjpeg_server.stop();
            return 1;
        }
    }

    luma::app::LatestFrameSlot<CapturedFrame> frame_slot;
    std::atomic<bool> cap_running{true};
    std::thread cap_thread([&]() {
        while (cap_running.load(std::memory_order_acquire) && g_stop == 0) {
            cv::Mat bgr;
            if (!cap.read(bgr) || bgr.empty()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
                continue;
            }
            applyRotation(bgr, rotate_deg);
            frame_slot.publish(CapturedFrame{std::move(bgr), luma::core::steadyNowMs()});
        }
        frame_slot.close();
    });

    // Optional Global Eye thread (~5 Hz on NPU Core 1): macro person/book localization + lamp check
    std::mutex global_obs_mu;
    GlobalObservation global_obs{};
    std::atomic<bool> global_running{global_cam_ready};
    std::atomic<bool> curiosity_active_atomic{false};
    std::thread global_thread;
    if (global_cam_ready) {
        global_thread = std::thread([&]() {
            luma::core::SteadyMs last_infer_ms = 0;
            luma::core::SteadyMs last_gdet_log_ms = 0;
            uint32_t g_desk_seq = 0;
            bool prev_g_phone = false;
            while (global_running.load(std::memory_order_acquire) && g_stop == 0) {
                cv::Mat gbgr;
                if (!global_cap.read(gbgr) || gbgr.empty()) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(10));
                    continue;
                }
                const luma::core::SteadyMs now_g = luma::core::steadyNowMs();
                if ((now_g - last_infer_ms) < 200) {
                    continue;
                }
                last_infer_ms = now_g;
                applyRotation(gbgr, global_rotate_deg);

                cv::Mat ggray;
                cv::cvtColor(gbgr, ggray, cv::COLOR_BGR2GRAY);

                luma::perception::DetectionFrame gdet;
                if (!global_detector->detect(gbgr, gdet).ok()) {
                    continue;
                }

                // State-conditioned global filter: keep global_conf_thresh for normal classes,
                // lower cell phone floor to --phone-conf during active Curiosity observation.
                const bool g_curiosity = curiosity_active_atomic.load(std::memory_order_relaxed);
                const float g_phone_min =
                    g_curiosity ? std::min(global_conf_thresh, phone_conf_thresh)
                                : global_conf_thresh;
                gdet.detections.erase(
                    std::remove_if(gdet.detections.begin(), gdet.detections.end(),
                                   [&](const luma::perception::Detection& d) {
                                       const float min_c = (d.label == "cell phone")
                                                               ? g_phone_min
                                                               : global_conf_thresh;
                                       return d.confidence < min_c;
                                   }),
                    gdet.detections.end());

                // Filter out upper-wall false 'book' boxes on horizontally mounted global eye
                if (global_roi_ymin > 0.0f && gdet.image_height > 0) {
                    const float min_cy = global_roi_ymin * static_cast<float>(gdet.image_height);
                    gdet.detections.erase(
                        std::remove_if(gdet.detections.begin(), gdet.detections.end(),
                                       [&](const luma::perception::Detection& d) {
                                           if (d.label != "book") return false;
                                           const float cy = 0.5f * (d.y1 + d.y2);
                                           return cy < min_cy;
                                       }),
                        gdet.detections.end());
                }

                bool g_person = false;
                bool g_book = false;
                bool g_phone = false;
                float best_b_conf = 0.0f;
                float best_p_conf = 0.0f;
                float best_gx = 0.5f;
                float best_gy = 0.5f;
                for (const auto& d : gdet.detections) {
                    if (d.label == "person") g_person = true;
                    if (d.label == "cell phone" && d.confidence > best_p_conf) {
                        g_phone = true;
                        best_p_conf = d.confidence;
                    }
                    if (d.label == "book" && d.confidence > best_b_conf &&
                        gdet.image_width > 0 && gdet.image_height > 0) {
                        g_book = true;
                        best_b_conf = d.confidence;
                        best_gx = 0.5f * (d.x1 + d.x2) / static_cast<float>(gdet.image_width);
                        best_gy = 0.5f * (d.y1 + d.y2) / static_cast<float>(gdet.image_height);
                    }
                }
                if (!gdet.detections.empty() &&
                    ((now_g - last_gdet_log_ms) >= 1000 || (g_phone && !prev_g_phone))) {
                    last_gdet_log_ms = now_g;
                    std::ostringstream glog;
                    glog << "[GDET]";
                    for (const auto& d : gdet.detections) {
                        glog << " " << d.label << ":" << std::fixed << std::setprecision(2)
                             << d.confidence << "[" << static_cast<int>(d.x1) << ","
                             << static_cast<int>(d.y1) << "," << static_cast<int>(d.x2) << ","
                             << static_cast<int>(d.y2) << "]";
                    }
                    glog << "\n";
                    std::cout << glog.str();
                }
                prev_g_phone = g_phone;

                cv::Mat ghud = gbgr.clone();
                for (const auto& d : gdet.detections) {
                    const cv::Point p1(static_cast<int>(d.x1), static_cast<int>(d.y1));
                    const cv::Point p2(static_cast<int>(d.x2), static_cast<int>(d.y2));
                    const cv::Scalar col =
                        (d.label == "book")
                            ? cv::Scalar(0, 220, 90)
                            : ((d.label == "cell phone") ? cv::Scalar(0, 180, 255)
                                                         : cv::Scalar(240, 180, 40));
                    cv::rectangle(ghud, p1, p2, col, 2);
                    std::ostringstream oss;
                    oss << d.label << " " << std::fixed << std::setprecision(2) << d.confidence;
                    cv::putText(ghud, oss.str(), cv::Point(p1.x, std::max(32, p1.y - 6)),
                                cv::FONT_HERSHEY_SIMPLEX, 0.55, col, 2);
                }
                cv::rectangle(ghud, cv::Point(0, 0), cv::Point(ghud.cols, 28),
                              cv::Scalar(20, 20, 20), -1);
                std::ostringstream gtop;
                gtop << "GLOBAL person=" << (g_person ? 1 : 0) << " book=" << (g_book ? 1 : 0)
                     << " phone=" << (g_phone ? 1 : 0);
                if (g_book) {
                    gtop << " (" << std::fixed << std::setprecision(2) << best_gx << "," << best_gy
                         << ")";
                }
                cv::putText(ghud, gtop.str(), cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.50,
                            cv::Scalar(240, 240, 240), 1);

                if (enable_pick_place) {
                    auto desk_dets = gdet.detections;
                    if (global_homography_readonly.isValid()) {
                        const auto color_dets = desk_bottle_detector.detectGlobal(
                            gbgr, global_homography_readonly, gdet.detections, true,
                            pick_cfg.target_labels);
                        for (const auto& c : color_dets) {
                            desk_dets.push_back(c);
                        }
                    }
                    const auto desk_msg = luma::perception::SceneBuilder::buildDeskObjects(
                        desk_dets, gdet.image_width, gdet.image_height, now_g, ++g_desk_seq,
                        0, 0.92f);
                    app.pushDeskObjects(desk_msg);
                }

                std::lock_guard<std::mutex> lock(global_obs_mu);
                global_obs.valid = true;
                global_obs.has_person = g_person;
                global_obs.has_book = g_book;
                global_obs.has_phone = g_phone;
                global_obs.book_gx = best_gx;
                global_obs.book_gy = best_gy;
                global_obs.book_conf = best_b_conf;
                global_obs.phone_conf = best_p_conf;
                ++global_obs.frames_processed;
                global_obs.gray = std::move(ggray);
                global_obs.hud_bgr = std::move(ghud);
            }
        });
    }

    const luma::algo::GlobalHandEyeMapper global_mapper(global_he_cfg);
    // 低力矩安全巡检候选点（收紧 X<=235/Z=285 减轻 ID2 悬臂负载，claw=-50 张开减少夹爪遮挡）
    const std::vector<luma::core::ArmPose> search_waypoints = {
        {215.0f, -20.0f, 285.0f, -45.0f, 0.0f, -50.0f},
        {225.0f, -60.0f, 285.0f, -45.0f, 0.0f, -50.0f},
        {230.0f, -90.0f, 285.0f, -45.0f, 0.0f, -50.0f},
        {225.0f, 20.0f, 285.0f, -45.0f, 0.0f, -50.0f},
        {225.0f, 65.0f, 285.0f, -45.0f, 0.0f, -50.0f},
    };
    std::vector<luma::core::ArmPose> global_guided_sweep;
    std::size_t global_sweep_idx = 0;
    std::size_t search_idx = 0;
    luma::core::SteadyMs last_search_ms = 0;
    luma::core::SteadyMs last_det_log_ms = 0;

    const luma::core::SteadyMs start_ms = luma::core::steadyNowMs();
    luma::core::SteadyMs last_snap_ms = 0;
    luma::core::SteadyMs last_collect_ms = 0;
    uint32_t collected_count = 0;
    bool saved_init_snap = false;
    bool saved_global_before = false;
    bool sim_wake_fired = false;
    bool sim_tidy_fired = false;
    bool self_wake_fired = false;
    luma::core::SteadyMs self_wake_sent_ms = 0;
    bool sim_stop_fired = false;

    uint8_t prev_light_pct = 0;
    luma::core::SteadyMs light_on_since_ms = 0;
    luma::core::SteadyMs light_off_since_ms = 0;
    bool verified_light_on = false;
    bool verified_light_off = false;
    cv::Mat baseline_global_gray;
    cv::Mat lit_global_gray;
    luma::perception::LightVerifyMetrics light_on_metrics{};
    luma::perception::LightVerifyMetrics light_off_metrics{};

    if (!collect_dir.empty()) {
        std::filesystem::create_directories(collect_dir);
        std::cout << "[COLLECT] Saving clean raw frames every " << collect_interval_ms
                  << "ms to " << collect_dir << "\n";
    }
    uint32_t seq = 0;
    auto last_state = app.currentState();
    std::string last_skill_tag = "idle";
    bool ever_saw_book = false;

    while (g_stop == 0) {
        const luma::core::SteadyMs now_ms = luma::core::steadyNowMs();
        if (duration_sec > 0 && (now_ms - start_ms) >= static_cast<int64_t>(duration_sec) * 1000) {
            break;
        }

        // Optional simulated wake injection (e.g., when headset/external mic is bypassed)
        if (simulate_wake_ms > 0 && !sim_wake_fired && (now_ms - start_ms) >= simulate_wake_ms) {
            sim_wake_fired = true;
            luma::skills::VoiceCommandEvent vcmd{};
            vcmd.timestamp_ms = now_ms;
            vcmd.type = luma::skills::VoiceCommandType::kWake;
            app.pushVoiceCommand(vcmd);
            std::cout << "[SIM-WAKE] Injected simulated voice wake (kWake) at t="
                      << (now_ms - start_ms) << "ms\n";
        }
        if (simulate_tidy_ms > 0 && !sim_tidy_fired && (now_ms - start_ms) >= simulate_tidy_ms) {
            sim_tidy_fired = true;
            luma::skills::VoiceCommandEvent vcmd{};
            vcmd.timestamp_ms = now_ms;
            vcmd.type = luma::skills::VoiceCommandType::kTidyDesk;
            app.pushVoiceCommand(vcmd);
            std::cout << "[SIM-TIDY] Injected simulated voice tidy (kTidyDesk) at t="
                      << (now_ms - start_ms) << "ms\n";
        }

        // Optional acoustic self-wake (speaker emits wake phrase once with gate bypassed)
        if (!e2e_self_wake_phrase.empty() && !self_wake_fired && speaker != nullptr &&
            (now_ms - start_ms) >= 1200) {
            self_wake_fired = true;
            self_wake_sent_ms = now_ms;
            self_wake_bypass_gate.store(true, std::memory_order_release);
            (void)speaker->enqueue(e2e_self_wake_phrase, false);
            std::cout << "[E2E-SELF-WAKE] Enqueued speaker wake phrase: \"" << e2e_self_wake_phrase
                      << "\"\n";
        }
        if (self_wake_fired && self_wake_bypass_gate.load(std::memory_order_acquire) &&
            (now_ms - self_wake_sent_ms) >= 5000) {
            self_wake_bypass_gate.store(false, std::memory_order_release);
        }

        CapturedFrame cf;
        if (!frame_slot.waitTake(cf, 100)) {
            continue;
        }

        // 先保存干净原始帧（严禁带 HUD 框/文字），用于 Route 2 数据集采集
        if (!collect_dir.empty() && (now_ms - last_collect_ms) >= collect_interval_ms) {
            std::ostringstream fname;
            fname << collect_dir << "/frame_" << std::setw(4) << std::setfill('0')
                  << (++collected_count) << ".jpg";
            cv::imwrite(fname.str(), cf.bgr);
            last_collect_ms = now_ms;
        }

        luma::perception::DetectionFrame det_frame;
        if (!detector.detect(cf.bgr, det_frame).ok()) {
            continue;
        }

        // ISS-005 修复：过滤腕部相机底部黑色夹爪自遮挡导致的 cell phone 误检
        if (gripper_mask_ratio > 0.0f && det_frame.image_height > 0) {
            const float img_h = static_cast<float>(det_frame.image_height);
            det_frame.detections.erase(
                std::remove_if(det_frame.detections.begin(), det_frame.detections.end(),
                               [&](const luma::perception::Detection& d) {
                                   if (d.label != "cell phone") {
                                       return false;
                                   }
                                   const float cy = 0.5f * (d.y1 + d.y2);
                                   return (cy >= gripper_mask_ratio * img_h) ||
                                          (d.y2 >= 0.92f * img_h && d.y1 >= 0.60f * img_h);
                               }),
                det_frame.detections.end());
        }

        // State-aware hysteresis for book confidence: lower maintain threshold during
        // kIlluminatingTrack so warm LED glare or partial page-turn shadows do not falsely turn off
        // the reading lamp.
        const auto pre_det_state = app.currentState();
        const bool pre_curiosity_running = (app.activeSkillName() == "post_reading_curiosity");
        const float effective_book_conf =
            (pre_det_state == luma::skills::ReadingState::kIlluminatingTrack) ? track_conf_thresh
                                                                             : conf_thresh;
        const float effective_person_conf =
            pre_curiosity_running ? std::min(conf_thresh, 0.20f) : conf_thresh;
        const float effective_phone_conf =
            pre_curiosity_running ? std::min(conf_thresh, phone_conf_thresh) : conf_thresh;
        curiosity_active_atomic.store(pre_curiosity_running, std::memory_order_relaxed);
        det_frame.detections.erase(
            std::remove_if(det_frame.detections.begin(), det_frame.detections.end(),
                           [&](const luma::perception::Detection& d) {
                               float min_c = conf_thresh;
                               if (d.label == "book") {
                                   min_c = effective_book_conf;
                               } else if (d.label == "person") {
                                   min_c = effective_person_conf;
                               } else if (d.label == "cell phone") {
                                   min_c = effective_phone_conf;
                               }
                               return d.confidence < min_c;
                           }),
            det_frame.detections.end());

        bool saw_book = false;
        bool saw_person = false;
        bool saw_phone = false;
        for (const auto& d : det_frame.detections) {
            if (d.label == "book") saw_book = true;
            if (d.label == "person") saw_person = true;
            if (d.label == "cell phone") saw_phone = true;
        }
        if (saw_book && !ever_saw_book) {
            ever_saw_book = true;
            std::cout << "[DETECT] Wrist eye acquired book!\n";
        }
        if (!det_frame.detections.empty() && (now_ms - last_det_log_ms) >= 1000) {
            last_det_log_ms = now_ms;
            std::cout << "[DET]";
            for (const auto& d : det_frame.detections) {
                std::cout << " " << d.label << ":" << std::fixed << std::setprecision(2)
                          << d.confidence << "[" << static_cast<int>(d.x1) << ","
                          << static_cast<int>(d.y1) << "," << static_cast<int>(d.x2) << ","
                          << static_cast<int>(d.y2) << "]";
            }
            std::cout << "\n";
        }
        executor->setBookInView(saw_book);
        executor->setWristPersonInView(saw_person);

        // Snapshot latest Global Eye observation (lock held only for tiny copy/ref-count)
        GlobalObservation gobs_copy{};
        if (global_cam_ready) {
            std::lock_guard<std::mutex> lock(global_obs_mu);
            gobs_copy = global_obs;
        }

        // Fuse person & cell phone presence from Global Eye (or --assume-person fallback)
        const auto pre_state = app.currentState();
        const std::string pre_active_skill = app.activeSkillName();
        const bool curiosity_running = (pre_active_skill == "post_reading_curiosity");
        const bool pick_place_running = (pre_active_skill == "pick_place");
        curiosity_active_atomic.store(curiosity_running, std::memory_order_relaxed);
        auto dets_for_app = det_frame.detections;
        const bool any_phone_visible = saw_phone || (gobs_copy.valid && gobs_copy.has_phone);
        if (!saw_person && ((gobs_copy.valid && gobs_copy.has_person) ||
                            (assume_person && (saw_book || (curiosity_running && any_phone_visible))))) {
            luma::perception::Detection syn{};
            syn.class_id = 0;
            syn.label = "person";
            syn.confidence = 0.99f;
            syn.x1 = 0.0f;
            syn.y1 = 0.0f;
            syn.x2 = static_cast<float>(det_frame.image_width);
            syn.y2 = static_cast<float>(det_frame.image_height);
            dets_for_app.push_back(std::move(syn));
        }
        if (!saw_phone && gobs_copy.valid && gobs_copy.has_phone) {
            luma::perception::Detection syn_p{};
            syn_p.class_id = 67;
            syn_p.label = "cell phone";
            syn_p.confidence = gobs_copy.phone_conf;
            syn_p.x1 = 0.0f;
            syn_p.y1 = 0.0f;
            syn_p.x2 = static_cast<float>(det_frame.image_width);
            syn_p.y2 = static_cast<float>(det_frame.image_height);
            dets_for_app.push_back(std::move(syn_p));
        }

        // Global-to-Wrist Cooperative Search: when wrist does NOT see book during kOrienting
        // (after wake) or --auto-search in kIdle (and Curiosity is NOT running), search desktop.
        // Note: right after a DOA voice orient turn, hold the DOA heading for 4s before sweeping
        // so hardcoded search_waypoints[0] (Y=-20mm) does not immediately pull the arm away.
        float doa_orient_yaw = 0.0f;
        const bool in_doa_hold =
            (pre_state == luma::skills::ReadingState::kOrienting) &&
            executor->recentDoaOrient(now_ms, 4000, doa_orient_yaw);
        const bool should_search =
            !curiosity_running && !pick_place_running && !saw_book && !in_doa_hold &&
            (pre_state == luma::skills::ReadingState::kOrienting ||
             (auto_search && pre_state == luma::skills::ReadingState::kIdle));
        if (should_search && (now_ms - last_search_ms) >= 1500) {
            last_search_ms = now_ms;
            if (gobs_copy.valid && gobs_copy.has_book && global_guided_sweep.empty()) {
                const auto coarse = global_mapper.mapNormalizedPoint(
                    gobs_copy.book_gx, gobs_copy.book_gy, gobs_copy.book_conf);
                if (coarse.has_value()) {
                    global_guided_sweep = global_mapper.buildLocalSweep(*coarse);
                    global_sweep_idx = 0;
                    std::cout << std::fixed << std::setprecision(2)
                              << "[GLOBAL-GUIDE] Global book=(" << gobs_copy.book_gx << ","
                              << gobs_copy.book_gy << ") conf=" << gobs_copy.book_conf
                              << " -> coarse X=" << coarse->x_mm << " Y=" << coarse->y_mm
                              << " Z=" << coarse->z_mm << "\n";
                }
            }
            if (global_sweep_idx < global_guided_sweep.size()) {
                const auto& wp = global_guided_sweep[global_sweep_idx++];
                (void)executor->moveSafePose(wp, 1000, "GLOBAL-GUIDE");
            } else if (pre_state == luma::skills::ReadingState::kOrienting &&
                       executor->recentDoaOrient(now_ms, 12000, doa_orient_yaw)) {
                // DOA 转向后先沿目标偏航方向做一次低力矩俯拍探查（R=215mm <= 250mm）
                const float yaw_rad = doa_orient_yaw * 0.0174532925f;
                const luma::core::ArmPose doa_wp{
                    215.0f * std::cos(yaw_rad),
                    -215.0f * std::sin(yaw_rad),
                    270.0f,
                    -45.0f,
                    0.0f,
                    -50.0f,
                };
                if (demo_safety_guard.validatePose(doa_wp, 1000).ok()) {
                    (void)executor->moveSafePose(doa_wp, 1000, "DOA-SEARCH");
                }
            } else {
                const auto& wp = search_waypoints[search_idx % search_waypoints.size()];
                ++search_idx;
                (void)executor->moveSafePose(wp, 1000, "SEARCH");
            }
        }

        app.pushRawDetections(std::move(dets_for_app), cf.timestamp_ms, 1);
        if (enable_pick_place && pick_place_running) {
            const std::string active_pick_lbl = executor->cachedPickTargetLabel();
            auto wrist_dets = det_frame.detections;
            const auto color_wrist = desk_bottle_detector.detectWrist(
                cf.bgr, gripper_mask_ratio, det_frame.detections, active_pick_lbl);
            luma::core::BookOffsetMsg wrist_target{};
            if (color_wrist.has_value()) {
                wrist_target = luma::perception::SceneBuilder::buildMultiLabelTargetOffset(
                    {*color_wrist}, det_frame.image_width, det_frame.image_height,
                    cf.timestamp_ms, seq, 1, {color_wrist->label});
            } else {
                const std::vector<std::string> w_labels =
                    active_pick_lbl.empty() ? pick_cfg.target_labels
                                            : std::vector<std::string>{active_pick_lbl};
                wrist_target = luma::perception::SceneBuilder::buildMultiLabelTargetOffset(
                    wrist_dets, det_frame.image_width, det_frame.image_height,
                    cf.timestamp_ms, seq, 1, w_labels);
            }
            app.pushWristTargetOffset(wrist_target);
        }

        const auto offset = luma::perception::SceneBuilder::buildTargetOffset(
            det_frame.detections, det_frame.image_width, det_frame.image_height,
            cf.timestamp_ms, ++seq, 1, "book");
        if (offset.valid != 0) {
            app.pushBookOffset(offset);
        }

        const auto cur_state = app.currentState();
        if (cur_state != last_state) {
            std::cout << "[STATE] " << luma::skills::readingStateName(last_state) << " -> "
                      << luma::skills::readingStateName(cur_state) << "\n";
            last_state = cur_state;
        }
        const std::string cur_skill = app.activeSkillName();
        const std::string cur_skill_state = app.activeSkillStateName();
        const std::string cur_skill_tag =
            cur_skill.empty() ? "idle" : (cur_skill + "[" + cur_skill_state + "]");
        if (cur_skill_tag != last_skill_tag) {
            std::cout << "[SKILL] " << last_skill_tag << " -> " << cur_skill_tag << "\n";
            last_skill_tag = cur_skill_tag;
        }

        // Objective Global-Eye Light-On / Light-Off verification
        const uint8_t cur_light_pct = executor->currentLightPercent();
        if (cur_light_pct == 0 && gobs_copy.valid && !gobs_copy.gray.empty() && !verified_light_on) {
            baseline_global_gray = gobs_copy.gray.clone();
            if (!snap_prefix.empty() && !saved_global_before && !gobs_copy.hud_bgr.empty()) {
                cv::imwrite(snap_prefix + "_global_before.jpg", gobs_copy.hud_bgr);
                saved_global_before = true;
            }
        }
        if (prev_light_pct == 0 && cur_light_pct > 0) {
            light_on_since_ms = now_ms;
            verified_light_on = false;
        } else if (prev_light_pct > 0 && cur_light_pct == 0) {
            light_off_since_ms = now_ms;
            verified_light_off = false;
        }
        prev_light_pct = cur_light_pct;

        if (cur_light_pct > 0 && !verified_light_on && (now_ms - light_on_since_ms) >= 900 &&
            gobs_copy.valid && !gobs_copy.gray.empty() && !baseline_global_gray.empty() &&
            gobs_copy.gray.size() == baseline_global_gray.size() &&
            gobs_copy.gray.isContinuous() && baseline_global_gray.isContinuous()) {
            const std::size_t npix =
                static_cast<std::size_t>(gobs_copy.gray.rows) *
                static_cast<std::size_t>(gobs_copy.gray.cols);
            light_on_metrics = luma::perception::evaluateLightChange(
                baseline_global_gray.data, gobs_copy.gray.data, npix);
            lit_global_gray = gobs_copy.gray.clone();
            verified_light_on = true;
            std::cout << std::fixed << std::setprecision(2)
                      << "[LIGHT-VERIFY-ON] mean=" << light_on_metrics.mean_before << "->"
                      << light_on_metrics.mean_after << " (delta=" << light_on_metrics.delta_mean
                      << ") p95=" << light_on_metrics.p95_before << "->"
                      << light_on_metrics.p95_after << " (delta=" << light_on_metrics.delta_p95
                      << ") confirmed=" << (light_on_metrics.confirmed_on ? "YES" : "NO") << "\n";
            if (!snap_prefix.empty()) {
                if (!gobs_copy.hud_bgr.empty()) {
                    cv::imwrite(snap_prefix + "_global_light_on.jpg", gobs_copy.hud_bgr);
                }
                cv::Mat wrist_lit = cf.bgr.clone();
                drawBrainHud(wrist_lit, det_frame, cur_state, cur_skill, cur_skill_state,
                             cur_light_pct, lux_override, frame_slot.droppedCount(), app.stats(),
                             execute);
                cv::imwrite(snap_prefix + "_wrist_lit.jpg", wrist_lit);
            }
        }

        // Optional auto-stop after verifying lamp ON + servo tracking for S seconds
        if (simulate_stop_after_lit_sec > 0 && verified_light_on && !sim_stop_fired &&
            cur_light_pct > 0 &&
            (now_ms - light_on_since_ms) >= simulate_stop_after_lit_sec * 1000) {
            sim_stop_fired = true;
            luma::skills::VoiceCommandEvent vstop{};
            vstop.timestamp_ms = now_ms;
            vstop.type = luma::skills::VoiceCommandType::kStop;
            app.pushVoiceCommand(vstop);
            std::cout << "[SIM-STOP] Injected kStop after " << simulate_stop_after_lit_sec
                      << "s lit to verify lamp OFF & safe return\n";
        }

        if (cur_light_pct == 0 && verified_light_on && !verified_light_off &&
            (now_ms - light_off_since_ms) >= 900 && gobs_copy.valid && !gobs_copy.gray.empty() &&
            !lit_global_gray.empty() && gobs_copy.gray.size() == lit_global_gray.size() &&
            gobs_copy.gray.isContinuous() && lit_global_gray.isContinuous()) {
            const std::size_t npix =
                static_cast<std::size_t>(gobs_copy.gray.rows) *
                static_cast<std::size_t>(gobs_copy.gray.cols);
            light_off_metrics = luma::perception::evaluateLightChange(
                gobs_copy.gray.data, lit_global_gray.data, npix);
            verified_light_off = true;
            std::cout << std::fixed << std::setprecision(2)
                      << "[LIGHT-VERIFY-OFF] mean_lit=" << light_off_metrics.mean_after
                      << "->off=" << light_off_metrics.mean_before
                      << " (drop=" << light_off_metrics.delta_mean
                      << ") p95_drop=" << light_off_metrics.delta_p95
                      << " confirmed_off=" << (light_off_metrics.confirmed_on ? "YES" : "NO")
                      << "\n";
            if (!snap_prefix.empty() && !gobs_copy.hud_bgr.empty()) {
                cv::imwrite(snap_prefix + "_global_light_off.jpg", gobs_copy.hud_bgr);
            }
        }

        if (mjpeg_port > 0 || !snap_prefix.empty()) {
            drawBrainHud(cf.bgr, det_frame, cur_state, cur_skill, cur_skill_state, cur_light_pct,
                         lux_override, frame_slot.droppedCount(), app.stats(), execute);
            if (mjpeg_port > 0) {
                if (gobs_copy.valid && !gobs_copy.hud_bgr.empty()) {
                    cv::Mat g_resized;
                    const int target_h = cf.bgr.rows;
                    const int target_w = std::max(
                        1, (gobs_copy.hud_bgr.cols * target_h) / std::max(1, gobs_copy.hud_bgr.rows));
                    cv::resize(gobs_copy.hud_bgr, g_resized, cv::Size(target_w, target_h));
                    cv::Mat combined;
                    cv::hconcat(g_resized, cf.bgr, combined);
                    mjpeg_server.updateFrame(combined);
                } else {
                    mjpeg_server.updateFrame(cf.bgr);
                }
            }
            if (!snap_prefix.empty()) {
                if (!saved_init_snap) {
                    cv::imwrite(snap_prefix + "_init.jpg", cf.bgr);
                    saved_init_snap = true;
                }
                if ((now_ms - last_snap_ms) >= 1500) {
                    cv::imwrite(snap_prefix + "_latest.jpg", cf.bgr);
                    last_snap_ms = now_ms;
                }
            }
        }
    }

    if (!snap_prefix.empty()) {
        std::cout << "[SNAP] Saved to " << snap_prefix << "_init.jpg and _latest.jpg\n";
    }

    if (doa_source != nullptr) {
        doa_source->stop();
    }
    if (audio_frontend != nullptr) {
        audio_frontend->stop();
    }
    global_running.store(false, std::memory_order_release);
    if (global_thread.joinable()) {
        global_thread.join();
    }
    if (global_cam_ready) {
        global_cap.release();
    }
    cap_running.store(false, std::memory_order_release);
    frame_slot.close();
    if (cap_thread.joinable()) {
        cap_thread.join();
    }

    const auto final_stats = app.stats();
    const auto final_reg_stats = app.registryStats();
    const auto final_pose = executor->currentPose();
    std::cout << "[SUMMARY] final_state=" << luma::skills::readingStateName(app.currentState())
              << " active_skill=" << (app.activeSkillName().empty() ? "idle" : app.activeSkillName())
              << " handoffs=" << final_reg_stats.domain_handoffs
              << " ever_saw_book=" << (ever_saw_book ? 1 : 0)
              << " light=" << static_cast<int>(executor->currentLightPercent()) << "%"
              << " light_verify_on=" << (verified_light_on && light_on_metrics.confirmed_on ? 1 : 0)
              << " light_verify_off="
              << (verified_light_off && light_off_metrics.confirmed_on ? 1 : 0)
              << " scenes=" << final_stats.scenes_processed
              << " vlm=" << final_stats.vlm_requests << "/" << final_stats.vlm_results
              << " cmds=" << final_stats.cmds_dispatched
              << " servo=" << final_stats.servo_steps
              << " dropped=" << frame_slot.droppedCount();
    if (audio_frontend != nullptr) {
        const auto kws_s = audio_frontend->stats();
        std::cout << " kws_triggers=" << kws_s.kws_triggers
                  << " kws_gated=" << kws_s.frames_gated_half_duplex
                  << " kws_xruns=" << kws_s.xrun_recoveries;
    }
    if (doa_source != nullptr) {
        const auto ds = doa_source->stats();
        std::cout << " doa_rx=" << doa_rx_count.load(std::memory_order_relaxed)
                  << " doa_rear_rej=" << doa_rear_rej_count.load(std::memory_order_relaxed)
                  << " doa_gated=" << ds.wakeup_filtered_gate
                  << " look_at_ok=" << executor->lookAtOkCount()
                  << " look_at_fail=" << executor->lookAtFailCount();
    }
    if (speaker != nullptr) {
        const auto tts_s = speaker->stats();
        std::cout << " tts_spoken=" << tts_s.spoken_count
                  << " tts_err=" << tts_s.audio_errors
                  << " tts_synth_err=" << tts_s.synth_errors;
    }
    std::cout << " pose=(" << final_pose.x_mm << "," << final_pose.y_mm << "," << final_pose.z_mm
              << ",P=" << final_pose.pitch_deg << ")\n";

    executor->setCuriosityActiveProbe(nullptr);
    app.stop();
    if (speaker != nullptr) {
        speaker->stop();
    }
    mjpeg_server.stop();
    cap.release();
    std::cout << "[DONE] Clean shutdown.\n";
    return 0;
}
