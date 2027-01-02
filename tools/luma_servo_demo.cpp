#include "luma/algo/debouncer.hpp"
#include "luma/algo/visual_servo.hpp"
#include "luma/core/inproc_event_bus.hpp"
#include "luma/core/types.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/mjpeg_stream_server.hpp"
#include "luma/perception/rknn_yolov5_detector.hpp"
#include "luma/perception/vision_types.hpp"
#include "luma/safety/night_guard.hpp"
#include "luma/safety/safety_guard.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSigInt(int) {
    g_stop = 1;
}

void applyRotation(cv::Mat& img, int deg) {
    if (deg == 90) {
        cv::rotate(img, img, cv::ROTATE_90_CLOCKWISE);
    } else if (deg == 180) {
        cv::rotate(img, img, cv::ROTATE_180);
    } else if (deg == 270) {
        cv::rotate(img, img, cv::ROTATE_90_COUNTERCLOCKWISE);
    }
}

bool openCamera(cv::VideoCapture& cap, const std::string& dev, int width, int height,
                std::string& out_backend) {
    if (!luma::safety::NightGuard::validateDeviceOpen(dev).ok()) {
        return false;
    }
    // 1. 优先尝试标准 V4L2（适合腕部 USB UVC 摄像头，如 /dev/video81）
    if (cap.open(dev, cv::CAP_V4L2)) {
        cap.set(cv::CAP_PROP_FRAME_WIDTH, static_cast<double>(width));
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, static_cast<double>(height));
        cv::Mat probe;
        if (cap.read(probe) && !probe.empty()) {
            out_backend = "OpenCV-V4L2";
            return true;
        }
        cap.release();
    }

    // 2. 回退到 GStreamer NV12（适合 RKISP multiplanar 节点，如 IMX415 /dev/video62）
    const std::string gst_io4 =
        "v4l2src device=" + dev +
        " io-mode=4 ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
    if (cap.open(gst_io4, cv::CAP_GSTREAMER)) {
        out_backend = "OpenCV-GStreamer(io-mode=4)";
        return true;
    }

    const std::string gst_plain =
        "v4l2src device=" + dev +
        " ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
    if (cap.open(gst_plain, cv::CAP_GSTREAMER)) {
        out_backend = "OpenCV-GStreamer(plain)";
        return true;
    }

    return false;
}

bool matchesTarget(const std::string& label, const std::string& target_spec) {
    if (target_spec == "any") {
        return true;
    }
    std::size_t start = 0;
    while (start < target_spec.size()) {
        const std::size_t comma = target_spec.find(',', start);
        const std::size_t end = (comma == std::string::npos) ? target_spec.size() : comma;
        if (end > start && label.compare(0, std::string::npos, target_spec, start, end - start) == 0) {
            return true;
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1;
    }
    return false;
}

void drawHudOverlay(cv::Mat& vis,
                    const luma::perception::DetectionFrame& det_frame,
                    const luma::core::BookOffsetMsg& offset,
                    const std::string& target_label,
                    float deadband_norm,
                    bool locked,
                    const luma::algo::ServoStepResult& step,
                    luma::core::ErrorCode guard_code,
                    bool execute,
                    const char* reason) {
    const int w = vis.cols;
    const int h = vis.rows;
    const int cx = w / 2;
    const int cy = h / 2;

    // 1. 画面中心十字与伺服死区矩形
    cv::line(vis, cv::Point(cx - 16, cy), cv::Point(cx + 16, cy), cv::Scalar(200, 180, 90), 1);
    cv::line(vis, cv::Point(cx, cy - 16), cv::Point(cx, cy + 16), cv::Scalar(200, 180, 90), 1);
    const int db_x1 = static_cast<int>((0.5f - deadband_norm * 0.5f) * static_cast<float>(w));
    const int db_y1 = static_cast<int>((0.5f - deadband_norm * 0.5f) * static_cast<float>(h));
    const int db_x2 = static_cast<int>((0.5f + deadband_norm * 0.5f) * static_cast<float>(w));
    const int db_y2 = static_cast<int>((0.5f + deadband_norm * 0.5f) * static_cast<float>(h));
    cv::rectangle(vis, cv::Point(db_x1, db_y1), cv::Point(db_x2, db_y2),
                  cv::Scalar(180, 140, 80), 1);

    // 2. 绘制所有检测框 + 高亮当前锁定目标
    const luma::perception::Detection* chosen = nullptr;
    for (const auto& d : det_frame.detections) {
        const cv::Point p1(static_cast<int>(d.x1), static_cast<int>(d.y1));
        const cv::Point p2(static_cast<int>(d.x2), static_cast<int>(d.y2));
        const bool is_target_cand = matchesTarget(d.label, target_label);
        if (is_target_cand && (chosen == nullptr || d.confidence > chosen->confidence)) {
            chosen = &d;
        }
        cv::rectangle(vis, p1, p2, cv::Scalar(0, 220, 80), 2);

        std::ostringstream oss;
        oss << d.label << " " << std::fixed << std::setprecision(2) << d.confidence;
        cv::putText(vis, oss.str(), cv::Point(p1.x, std::max(38, p1.y - 6)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 100), 2);
    }

    if (offset.valid != 0 && chosen != nullptr) {
        const cv::Point p1(static_cast<int>(chosen->x1), static_cast<int>(chosen->y1));
        const cv::Point p2(static_cast<int>(chosen->x2), static_cast<int>(chosen->y2));
        cv::rectangle(vis, p1, p2, cv::Scalar(0, 235, 255), 3);

        const int tx = static_cast<int>(0.5f * (chosen->x1 + chosen->x2));
        const int ty = static_cast<int>(0.5f * (chosen->y1 + chosen->y2));
        cv::circle(vis, cv::Point(tx, ty), 5, cv::Scalar(0, 235, 255), -1);
        cv::arrowedLine(vis, cv::Point(cx, cy), cv::Point(tx, ty),
                        cv::Scalar(0, 235, 255), 2, cv::LINE_AA, 0, 0.18);
    }

    // 3. 顶部状态栏
    cv::rectangle(vis, cv::Point(0, 0), cv::Point(w, 28), cv::Scalar(20, 20, 20), -1);
    const double ms_total = det_frame.timing.preprocess_ms + det_frame.timing.npu_ms +
                            det_frame.timing.postprocess_ms;
    std::ostringstream top_oss;
    top_oss << (execute ? "EXEC" : "DRY") << " det=" << det_frame.detections.size()
            << " lock=" << (locked ? 1 : 0) << std::fixed << std::setprecision(2)
            << " dx=" << offset.dx_norm << " dy=" << offset.dy_norm
            << " step=" << (step.should_move ? "ON" : "OFF") << "(" << reason << ")"
            << " guard=" << luma::core::errorCodeName(guard_code) << " "
            << std::setprecision(1) << ms_total << "ms";
    cv::putText(vis, top_oss.str(), cv::Point(8, 19), cv::FONT_HERSHEY_SIMPLEX, 0.48,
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
              << "  --target <label>      (default book; also cup / bottle / cell phone / any)\n"
              << "  --conf <float>        (default 0.25; syncs NPU & VisualServo min_confidence)\n"
              << "  --deadband <float>    (default 0.08)\n"
              << "  --frames <N>          (default 15; 0 = run until Ctrl-C)\n"
              << "  --max-step <mm>       (default 10.0)\n"
              << "  --x-sign <1|-1>       (default -1.0)\n"
              << "  --y-sign <1|-1>       (default -1.0)\n"
              << "  --duration <ms>       (default 400)\n"
              << "  --hold-ms <ms>        (default 300)\n"
              << "  --rotate <deg>        (0|90|180|270, default 0; use 180 if camera upside-down)\n"
              << "  --mjpeg-port <port>   (default 0=off; e.g. 8088 starts live browser HUD)\n"
              << "  --dry-run             (default: compute & verify SafetyGuard, 0 move bytes sent)\n"
              << "  --execute             (drive physical arm in closed loop)\n"
              << "  --no-arm              (skip serial connect, use synthetic origin pose)\n";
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
    std::string serial_dev = "/dev/ttyUSB0";
    uint32_t baud = 1000000U;
    int width = 640;
    int height = 480;
    std::string target_label = "book";
    float conf_thresh = 0.25f;
    float deadband_norm = 0.08f;
    int frames = 15;
    float max_step_mm = 10.0f;
    float x_sign = -1.0f;
    float y_sign = -1.0f;
    uint16_t duration_ms = 400;
    int64_t hold_ms = 300;
    int rotate_deg = 0;
    uint16_t mjpeg_port = 0;
    bool execute = false;
    bool no_arm = false;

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
        else if (arg == "--width") width = std::stoi(needVal("--width"));
        else if (arg == "--height") height = std::stoi(needVal("--height"));
        else if (arg == "--target") target_label = needVal("--target");
        else if (arg == "--conf") conf_thresh = std::stof(needVal("--conf"));
        else if (arg == "--deadband") deadband_norm = std::stof(needVal("--deadband"));
        else if (arg == "--frames") frames = std::stoi(needVal("--frames"));
        else if (arg == "--max-step") max_step_mm = std::stof(needVal("--max-step"));
        else if (arg == "--x-sign") x_sign = std::stof(needVal("--x-sign"));
        else if (arg == "--y-sign") y_sign = std::stof(needVal("--y-sign"));
        else if (arg == "--duration") duration_ms = static_cast<uint16_t>(std::stoul(needVal("--duration")));
        else if (arg == "--hold-ms") hold_ms = std::stoll(needVal("--hold-ms"));
        else if (arg == "--rotate") rotate_deg = std::stoi(needVal("--rotate"));
        else if (arg == "--mjpeg-port") mjpeg_port = static_cast<uint16_t>(std::stoul(needVal("--mjpeg-port")));
        else if (arg == "--dry-run" || arg == "--sim-silent") {
            execute = false;
            if (arg == "--sim-silent") {
                no_arm = true;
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

    // 1. 初始化 RKNPU YOLOv5 检测器（与伺服置信度门槛对齐，避免双门槛隐性静默）
    luma::perception::Yolov5Config yolo_cfg{};
    yolo_cfg.conf_threshold = conf_thresh;
    luma::perception::RknnYolov5Detector detector;
    if (const auto st = detector.init(model_path, yolo_cfg); !st.ok()) {
        std::cerr << "[FAIL] detector.init: " << st.message << "\n";
        return 1;
    }
    std::cout << "[INIT] RKNN loaded (" << detector.sdkVersion() << ", conf=" << conf_thresh
              << ")\n";

    // 2. 打开摄像头
    cv::VideoCapture cap;
    std::string cam_backend;
    if (!openCamera(cap, camera_dev, width, height, cam_backend)) {
        std::cerr << "[FAIL] Unable to open camera: " << camera_dev << "\n";
        return 1;
    }
    std::cout << "[INIT] Camera opened: " << camera_dev << " (" << width << "x" << height
              << ", " << cam_backend << ")\n";

    // 3. 按需启动旁路 MJPEG 实时预览服务器
    luma::perception::MjpegStreamServer mjpeg_server;
    if (mjpeg_port > 0) {
        if (!mjpeg_server.start(mjpeg_port)) {
            std::cerr << "[FAIL] Cannot bind MJPEG HTTP port " << mjpeg_port << "\n";
            return 1;
        }
        std::cout << "[INIT] MJPEG HUD stream listening on port " << mjpeg_port
                  << " (open http://<board-ip>:" << mjpeg_port << "/)\n";
    }

    // 4. 连接机械臂（--dry-run 模式下若未通电可优雅降级为仿真起点位姿）
    luma::core::ArmPose tracked_pose{140.0f, 0.0f, 160.0f, -35.0f, 0.0f, -30.0f};
    std::unique_ptr<luma::hal::PosixSerialTransport> serial;
    std::unique_ptr<luma::execution::NexArmDriver> driver;
    bool arm_ready = false;

    if (!no_arm) {
        serial = std::make_unique<luma::hal::PosixSerialTransport>(serial_dev, baud);
        driver = std::make_unique<luma::execution::NexArmDriver>(*serial);
        if (const auto conn_st = driver->connect(); conn_st.ok()) {
            luma::core::ArmStateMsg arm_state{};
            luma::core::Status st =
                luma::core::Status::Error(luma::core::ErrorCode::kTimeout, "uninit");
            for (int attempt = 0; attempt < 4; ++attempt) {
                st = driver->getCurrentState(arm_state, 1000);
                if (st.ok()) {
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(250));
            }
            if (st.ok()) {
                tracked_pose = arm_state.gripper_pose;
                arm_ready = true;
                std::cout << "[INIT] Arm synced (" << serial_dev << "): X=" << tracked_pose.x_mm
                          << " Y=" << tracked_pose.y_mm << " Z=" << tracked_pose.z_mm
                          << " Pitch=" << tracked_pose.pitch_deg << "\n";
            } else if (execute) {
                std::cerr << "[FAIL] getCurrentState in --execute mode: " << st.message << "\n";
                mjpeg_server.stop();
                return 1;
            } else {
                std::cout << "[WARN] getCurrentState failed in --dry-run (" << st.message
                          << "), using synthetic pose.\n";
            }
        } else if (execute) {
            std::cerr << "[FAIL] connect serial in --execute mode: " << conn_st.message << "\n";
            mjpeg_server.stop();
            return 1;
        } else {
            std::cout << "[WARN] serial connect failed in --dry-run (" << conn_st.message
                      << "), using synthetic pose.\n";
        }
    } else {
        std::cout << "[INIT] --no-arm enabled, using synthetic pose.\n";
    }

    // 5. 组装快环：InProcEventBus + TimeDebouncer + VisualServoController + SafetyGuard
    luma::core::InProcEventBus bus;
    luma::algo::TimeDebouncer target_lock({hold_ms, 500});
    luma::algo::VisualServoConfig servo_cfg{};
    servo_cfg.deadband_norm = deadband_norm;
    servo_cfg.min_confidence = conf_thresh;
    servo_cfg.max_step_mm = max_step_mm;
    servo_cfg.x_sign = x_sign;
    servo_cfg.y_sign = y_sign;
    servo_cfg.default_duration_ms = duration_ms;
    luma::algo::VisualServoController servo(servo_cfg);
    luma::safety::SafetyGuard guard;

    std::size_t last_det_count = 0;
    std::string last_top_desc = "none";
    int tick_idx = 0;
    bool last_locked = false;
    luma::algo::ServoStepResult last_step{};
    luma::core::ErrorCode last_guard_code = luma::core::ErrorCode::kOk;
    const char* last_reason = "init";

    const auto sub = bus.subscribeTyped<luma::core::BookOffsetMsg>(
        luma::core::TopicId::kPerceptionBookOffset, [&](const luma::core::BookOffsetMsg& msg) {
            const bool locked = target_lock.update(msg.valid != 0, msg.timestamp_ms);
            const auto step = locked ? servo.computeStep(tracked_pose, msg)
                                     : luma::algo::ServoStepResult{false, tracked_pose, duration_ms};
            const auto guard_st = guard.validatePose(step.next_pose, step.duration_ms);

            const char* reason = "ok";
            if (msg.valid == 0) {
                reason = "no_target";
            } else if (!locked) {
                reason = "debouncing";
            } else if (msg.confidence < servo_cfg.min_confidence) {
                reason = "low_conf";
            } else if (!step.should_move) {
                reason = "deadband";
            } else if (!guard_st.ok()) {
                reason = "guard_blocked";
            }

            const char* action_tag = "IDLE";
            if (locked && step.should_move) {
                if (!guard_st.ok()) {
                    action_tag = "BLOCKED";
                } else if (execute && arm_ready) {
                    const auto mv_st = driver->moveToPose(step.next_pose, step.duration_ms);
                    if (mv_st.ok()) {
                        tracked_pose = step.next_pose;
                        action_tag = "SENT";
                    } else {
                        action_tag = "IO-ERR";
                    }
                } else {
                    action_tag = "DRY-RUN";
                }
            }

            last_locked = locked;
            last_step = step;
            last_guard_code = guard_st.code;
            last_reason = reason;

            // 长跑 MJPEG 模式只在有目标、状态切换或每 15 帧打一次日志，避免刷爆磁盘
            const bool should_log = (frames > 0) || (last_det_count > 0) || (tick_idx % 15 == 1);
            if (should_log) {
                std::cout << "[Tick " << tick_idx << "] det=" << last_det_count
                          << " top=" << last_top_desc
                          << " locked=" << (locked ? 1 : 0) << std::fixed << std::setprecision(3)
                          << " dx=" << msg.dx_norm << " dy=" << msg.dy_norm
                          << " -> move=" << (step.should_move ? 1 : 0)
                          << " (" << reason << ")" << std::setprecision(1)
                          << " next=(" << step.next_pose.x_mm << "," << step.next_pose.y_mm << ","
                          << step.next_pose.z_mm << ")"
                          << " guard=" << luma::core::errorCodeName(guard_st.code) << " ["
                          << action_tag << "]\n"
                          << std::flush;
            }

            if (execute && arm_ready && step.should_move && guard_st.ok()) {
                std::this_thread::sleep_for(std::chrono::milliseconds(step.duration_ms));
            }
        });

    std::cout << "[RUN] Visual servo loop started (" << (execute ? "EXECUTE" : "DRY-RUN")
              << ", target=" << target_label << ", conf=" << conf_thresh
              << ", frames=" << frames << ")...\n"
              << std::flush;

    cv::Mat frame_bgr;
    luma::perception::DetectionFrame det_frame;
    for (int f = 0; !g_stop && (frames == 0 || f < frames); ++f) {
        if (!cap.read(frame_bgr) || frame_bgr.empty()) {
            std::cerr << "[WARN] Camera read failed at frame " << f << "\n";
            break;
        }
        applyRotation(frame_bgr, rotate_deg);
        if (const auto st = detector.detect(frame_bgr, det_frame); !st.ok()) {
            std::cerr << "[FAIL] detect: " << st.message << "\n";
            break;
        }
        tick_idx = f + 1;
        last_det_count = det_frame.detections.size();

        if (!det_frame.detections.empty()) {
            const auto& top = det_frame.detections.front();
            std::ostringstream oss;
            oss << top.label << "(" << std::fixed << std::setprecision(2) << top.confidence << ")";
            last_top_desc = oss.str();
        } else {
            last_top_desc = "none";
        }

        const auto now_ms = luma::core::steadyNowMs();
        std::vector<luma::perception::Detection> filtered_dets;
        filtered_dets.reserve(det_frame.detections.size());
        for (const auto& d : det_frame.detections) {
            if (matchesTarget(d.label, target_label)) {
                filtered_dets.push_back(d);
            }
        }
        const auto offset = luma::perception::SceneBuilder::buildTargetOffset(
            filtered_dets, det_frame.image_width, det_frame.image_height, now_ms,
            static_cast<uint32_t>(tick_idx), 1, "any");
        bus.publishTyped(luma::core::TopicId::kPerceptionBookOffset, offset);

        if (mjpeg_port > 0) {
            cv::Mat vis = frame_bgr.clone();
            drawHudOverlay(vis, det_frame, offset, target_label, deadband_norm,
                           last_locked, last_step, last_guard_code, execute, last_reason);
            mjpeg_server.updateFrame(vis, 75);
        }
    }

    mjpeg_server.stop();
    if (driver && driver->isConnected()) {
        driver->disconnect();
    }
    std::cout << "[DONE] Visual servo loop finished cleanly.\n";
    return 0;
}
