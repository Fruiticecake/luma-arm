#include "luma/algo/visual_servo.hpp"
#include "luma/app/inproc_app.hpp"
#include "luma/app/latest_frame_slot.hpp"
#include "luma/cognition/cloud_vlm_provider.hpp"
#include "luma/core/types.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/hal/lcus_relay_light.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/mjpeg_stream_server.hpp"
#include "luma/perception/rknn_yolov5_detector.hpp"
#include "luma/perception/vision_types.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/reading_assist_sm.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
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

class NexArmExecutor final : public luma::app::IArmExecutor {
public:
    NexArmExecutor(luma::execution::NexArmDriver* driver,
                   luma::hal::LcusRelayLight* relay,
                   const luma::safety::SafetyLimits& limits,
                   luma::algo::VisualServoConfig servo_cfg,
                   bool execute,
                   bool keep_target_on_approach,
                   luma::core::ArmPose initial_pose)
        : driver_(driver),
          relay_(relay),
          guard_(limits),
          servo_(servo_cfg),
          execute_(execute),
          keep_target_on_approach_(keep_target_on_approach),
          comfort_park_pose_(initial_pose),
          pose_(initial_pose) {}

    void setBookInView(bool visible) noexcept {
        book_in_view_.store(visible, std::memory_order_release);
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

        std::lock_guard<std::mutex> lock(mu_);
        switch (cmd.action) {
            case luma::core::SkillAction::kMovePose: {
                luma::core::ArmPose target = cmd.target_pose;
                if (keep_target_on_approach_ && book_in_view_.load(std::memory_order_acquire) &&
                    guard_.validatePose(pose_, cmd.duration_ms).ok()) {
                    // 保持当前已锁定的方位，仅温和微调高度/俯仰进入伴读区，避免盲切默认方位丢书
                    target.x_mm = std::clamp(pose_.x_mm, 140.0f, 270.0f);
                    target.y_mm = pose_.y_mm;
                    target.z_mm = std::clamp(pose_.z_mm, 220.0f, 330.0f);
                    target.pitch_deg = std::clamp(pose_.pitch_deg, -60.0f, -22.0f);
                }
                const auto st = guard_.validatePose(target, cmd.duration_ms);
                if (!st.ok()) {
                    out_ack.result = st.code;
                    out_ack.state = luma::core::CmdAckState::kRejected;
                    return st;
                }
                if (execute_ && driver_ != nullptr) {
                    const auto drv_st = driver_->moveToPose(target, cmd.duration_ms);
                    if (!drv_st.ok()) {
                        out_ack.result = drv_st.code;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        return drv_st;
                    }
                }
                pose_ = target;
                std::cout << "[CMD] kMovePose X=" << pose_.x_mm << " Y=" << pose_.y_mm
                          << " Z=" << pose_.z_mm << " Pitch=" << pose_.pitch_deg
                          << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                break;
            }
            case luma::core::SkillAction::kLookAtYaw: {
                // 当已经看到书时，保持当前姿态直接完成定向进入观察期
                if (book_in_view_.load(std::memory_order_acquire)) {
                    std::cout << "[CMD] kLookAtYaw (book already in view, holding pose)\n";
                    break;
                }
                const int raw_pulse =
                    2048 + static_cast<int>(std::lround(cmd.target_yaw_deg * 11.3667f));
                const int16_t pulse = static_cast<int16_t>(raw_pulse);
                const auto st = guard_.validateSingleServo(1, pulse, 800);
                if (!st.ok()) {
                    out_ack.result = st.code;
                    out_ack.state = luma::core::CmdAckState::kRejected;
                    return st;
                }
                if (execute_ && driver_ != nullptr) {
                    const auto drv_st = driver_->moveSingleServo(1, pulse, 800);
                    if (!drv_st.ok()) {
                        out_ack.result = drv_st.code;
                        out_ack.state = luma::core::CmdAckState::kRejected;
                        return drv_st;
                    }
                }
                std::cout << "[CMD] kLookAtYaw deg=" << cmd.target_yaw_deg << " pulse=" << pulse
                          << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                break;
            }
            case luma::core::SkillAction::kHome: {
                tracking_active_ = false;
                luma::core::ArmPose park = comfort_park_pose_;
                if (!guard_.validatePose(park, 1200).ok()) {
                    park = luma::core::ArmPose{130.0f, 0.0f, 180.0f, -35.0f, 0.0f, -30.0f};
                }
                if (execute_ && driver_ != nullptr) {
                    (void)driver_->moveToPose(park, 1200);
                }
                pose_ = park;
                std::cout << "[CMD] kHome -> X=" << pose_.x_mm << " Y=" << pose_.y_mm
                          << " Z=" << pose_.z_mm << (execute_ ? " [EXEC]" : " [DRY]") << "\n";
                break;
            }
            case luma::core::SkillAction::kStop:
            case luma::core::SkillAction::kEmergencyTorqueOff: {
                tracking_active_ = false;
                if (execute_ && driver_ != nullptr &&
                    cmd.action == luma::core::SkillAction::kEmergencyTorqueOff) {
                    (void)driver_->setTorque(false);
                }
                std::cout << "[CMD] STOP/ESTOP\n";
                break;
            }
            case luma::core::SkillAction::kTrackBookStart:
                tracking_active_ = true;
                std::cout << "[CMD] kTrackBookStart\n";
                break;
            case luma::core::SkillAction::kTrackBookStop:
                tracking_active_ = false;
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
                break;
            case luma::core::SkillAction::kSetPrivacyCover:
            case luma::core::SkillAction::kGentleNudge:
                break;
        }
        return luma::core::Status::Ok();
    }

    luma::core::Status executeServoStep(const luma::core::BookOffsetMsg& offset) override {
        std::lock_guard<std::mutex> lock(mu_);
        if (!tracking_active_) {
            return luma::core::Status::Ok();
        }
        const auto step = servo_.computeStep(pose_, offset);
        if (!step.should_move) {
            return luma::core::Status::Ok();
        }
        const auto st = guard_.validatePose(step.next_pose, step.duration_ms);
        if (!st.ok()) {
            return st;
        }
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
    luma::execution::NexArmDriver* driver_;
    luma::hal::LcusRelayLight* relay_;
    luma::safety::SafetyGuard guard_;
    luma::algo::VisualServoController servo_;
    bool execute_;
    bool keep_target_on_approach_;
    std::atomic<bool> book_in_view_{false};
    mutable std::mutex mu_;
    luma::core::ArmPose comfort_park_pose_;
    luma::core::ArmPose pose_;
    uint8_t light_percent_ = 0;
    bool tracking_active_ = false;
};

void drawBrainHud(cv::Mat& vis,
                  const luma::perception::DetectionFrame& det_frame,
                  luma::skills::ReadingState sm_state,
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
    top << (execute ? "EXEC" : "DRY") << " state=" << luma::skills::readingStateName(sm_state)
        << " lux=" << std::fixed << std::setprecision(1) << lux
        << " pwm=" << static_cast<int>(light_pct) << "%"
        << " vlm=" << stats.vlm_requests << "/" << stats.vlm_results
        << " servo=" << stats.servo_steps << " drop=" << dropped_frames;
    cv::putText(vis, top.str(), cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.46,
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
              << "  --conf <float>        (default 0.25)\n"
              << "  --lux <float>         (default -1.0 = missing sensor -> dark allowed)\n"
              << "  --x-sign <1|-1>       (default -1.0)\n"
              << "  --y-sign <1|-1>       (default -1.0)\n"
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
              << "  --warmup-frames <N>   (AE warmup drop frames, -1=auto: 0 for V4L2, 25 for MIPI/GStreamer)\n"
              << "  --execute             (drive physical arm)\n"
              << "  --no-arm              (skip serial connect)\n";
}

}  // namespace

int main(int argc, char** argv) {
    std::string model_path = "/root/luma-arm/assets/yolov5s-640-640.rknn";
    std::string camera_dev = "/dev/video81";
    std::string serial_dev = "/dev/ttyUSB0";
    uint32_t baud = 1000000U;
    std::string relay_serial;
    uint32_t relay_baud = 9600U;
    int width = 640;
    int height = 480;
    int rotate_deg = 0;
    float conf_thresh = 0.25f;
    float lux_override = -1.0f;
    float x_sign = -1.0f;
    float y_sign = -1.0f;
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
        else if (arg == "--width") width = std::stoi(needVal("--width"));
        else if (arg == "--height") height = std::stoi(needVal("--height"));
        else if (arg == "--rotate") rotate_deg = std::stoi(needVal("--rotate"));
        else if (arg == "--conf") conf_thresh = std::stof(needVal("--conf"));
        else if (arg == "--lux") lux_override = std::stof(needVal("--lux"));
        else if (arg == "--x-sign") x_sign = std::stof(needVal("--x-sign"));
        else if (arg == "--y-sign") y_sign = std::stof(needVal("--y-sign"));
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
        else if (arg == "--dry-run") execute = false;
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
    yolo_cfg.conf_threshold = conf_thresh;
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
    std::cout << "[INIT] Camera: " << camera_dev << " via " << cam_backend << "\n";
    const int effective_warmup = (warmup_frames >= 0) ? warmup_frames : (is_gstreamer ? 25 : 0);
    if (effective_warmup > 0) {
        warmupCameraFrames(cap, effective_warmup, 1500);
    }

    luma::perception::MjpegStreamServer mjpeg_server;
    if (mjpeg_port > 0 && !mjpeg_server.start(mjpeg_port)) {
        std::cerr << "[FAIL] Cannot bind MJPEG port " << mjpeg_port << "\n";
        return 1;
    }

    luma::core::ArmPose initial_pose{140.0f, 0.0f, 165.0f, -35.0f, 0.0f, -30.0f};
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
                    std::cout << "[INIT] Arm ready X=" << initial_pose.x_mm
                              << " Y=" << initial_pose.y_mm << " Z=" << initial_pose.z_mm
                              << " Pitch=" << initial_pose.pitch_deg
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

    luma::safety::SafetyLimits limits{};
    luma::algo::VisualServoConfig servo_cfg{};
    servo_cfg.min_confidence = conf_thresh;
    servo_cfg.x_sign = x_sign;
    servo_cfg.y_sign = y_sign;
    servo_cfg.default_duration_ms = 250;

    auto executor = std::make_shared<NexArmExecutor>(driver.get(), relay.get(), limits, servo_cfg,
                                                     execute, true, initial_pose);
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

    luma::app::InProcAppConfig app_cfg{};
    app_cfg.lux_override = lux_override;
    luma::app::InProcApp app(limits, executor, cloud_vlm, app_cfg);
    if (const auto st = app.start(); !st.ok()) {
        std::cerr << "[FAIL] InProcApp::start: " << st.message << "\n";
        mjpeg_server.stop();
        return 1;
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

    // 安全巡检候选点（覆盖 -Y 桌面右前方区域，claw=-50 张开减少夹爪遮挡，全部受 SafetyGuard 校验且 ID1 <= +22°）
    const std::vector<luma::core::ArmPose> search_waypoints = {
        {220.0f, -20.0f, 320.0f, -45.0f, 0.0f, -50.0f},
        {240.0f, -65.0f, 320.0f, -45.0f, 0.0f, -50.0f},
        {250.0f, -95.0f, 320.0f, -45.0f, 0.0f, -50.0f},
        {240.0f, 20.0f, 320.0f, -45.0f, 0.0f, -50.0f},
    };
    std::size_t search_idx = 0;
    luma::core::SteadyMs last_search_ms = 0;
    luma::core::SteadyMs last_det_log_ms = 0;

    const luma::core::SteadyMs start_ms = luma::core::steadyNowMs();
    luma::core::SteadyMs last_snap_ms = 0;
    luma::core::SteadyMs last_collect_ms = 0;
    uint32_t collected_count = 0;
    bool saved_init_snap = false;
    if (!collect_dir.empty()) {
        std::filesystem::create_directories(collect_dir);
        std::cout << "[COLLECT] Saving clean raw frames every " << collect_interval_ms
                  << "ms to " << collect_dir << "\n";
    }
    uint32_t seq = 0;
    auto last_state = app.currentState();
    bool ever_saw_book = false;

    while (g_stop == 0) {
        const luma::core::SteadyMs now_ms = luma::core::steadyNowMs();
        if (duration_sec > 0 && (now_ms - start_ms) >= static_cast<int64_t>(duration_sec) * 1000) {
            break;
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

        bool saw_book = false;
        bool saw_person = false;
        for (const auto& d : det_frame.detections) {
            if (d.label == "book") saw_book = true;
            if (d.label == "person") saw_person = true;
        }
        if (saw_book && !ever_saw_book) {
            ever_saw_book = true;
            std::cout << "[DETECT] Book acquired!\n";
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

        // 单腕部摄像头近景验证辅助：看到书但桌面未入镜人体全身时，按标志补入 person 触发伴读闭环
        auto dets_for_app = det_frame.detections;
        if (assume_person && saw_book && !saw_person) {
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

        // 若未找到书且处于 kIdle 且启用了 --auto-search，安全巡检桌面
        if (auto_search && !saw_book && app.currentState() == luma::skills::ReadingState::kIdle &&
            (now_ms - last_search_ms) >= 1400) {
            const auto& wp = search_waypoints[search_idx % search_waypoints.size()];
            ++search_idx;
            last_search_ms = now_ms;
            (void)executor->moveSafePose(wp, 1000, "SEARCH");
        }

        app.pushRawDetections(std::move(dets_for_app), cf.timestamp_ms, 1);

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

        if (mjpeg_port > 0 || !snap_prefix.empty()) {
            drawBrainHud(cf.bgr, det_frame, cur_state, executor->currentLightPercent(),
                         lux_override, frame_slot.droppedCount(), app.stats(), execute);
            if (mjpeg_port > 0) {
                mjpeg_server.updateFrame(cf.bgr);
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

    cap_running.store(false, std::memory_order_release);
    frame_slot.close();
    if (cap_thread.joinable()) {
        cap_thread.join();
    }

    const auto final_stats = app.stats();
    const auto final_pose = executor->currentPose();
    std::cout << "[SUMMARY] final_state=" << luma::skills::readingStateName(app.currentState())
              << " ever_saw_book=" << (ever_saw_book ? 1 : 0)
              << " light=" << static_cast<int>(executor->currentLightPercent()) << "%"
              << " scenes=" << final_stats.scenes_processed
              << " vlm=" << final_stats.vlm_requests << "/" << final_stats.vlm_results
              << " cmds=" << final_stats.cmds_dispatched
              << " servo=" << final_stats.servo_steps
              << " dropped=" << frame_slot.droppedCount()
              << " pose=(" << final_pose.x_mm << "," << final_pose.y_mm << "," << final_pose.z_mm
              << ",P=" << final_pose.pitch_deg << ")\n";

    app.stop();
    mjpeg_server.stop();
    cap.release();
    std::cout << "[DONE] Clean shutdown.\n";
    return 0;
}
