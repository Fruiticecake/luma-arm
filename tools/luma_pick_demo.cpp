#include "luma/algo/homography_mapper.hpp"
#include "luma/core/types.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/desk_bottle_detector.hpp"
#include "luma/perception/mjpeg_stream_server.hpp"
#include "luma/perception/rknn_yolov5_detector.hpp"
#include "luma/perception/vision_types.hpp"
#include "luma/safety/night_guard.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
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

bool openCamera(cv::VideoCapture& cap,
                const std::string& dev,
                int width,
                int height,
                std::string& out_backend,
                bool& out_is_gst) {
    out_is_gst = false;
    if (!luma::safety::NightGuard::validateDeviceOpen(dev).ok()) {
        return false;
    }
    if (cap.open(dev, cv::CAP_V4L2)) {
        cap.set(cv::CAP_PROP_BUFFERSIZE, 1);
        // Prefer MJPG on UVC devices that support it so two USB 2.0 cameras on the same hub
        // do not exhaust USB isochronous bandwidth (-ENOSPC / -28); YUYV-only cameras ignore it.
        cap.set(cv::CAP_PROP_FOURCC,
                static_cast<double>(cv::VideoWriter::fourcc('M', 'J', 'P', 'G')));
        cap.set(cv::CAP_PROP_FRAME_WIDTH, static_cast<double>(width));
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, static_cast<double>(height));
        cv::Mat probe;
        if (cap.read(probe) && !probe.empty()) {
            out_backend = "OpenCV-V4L2";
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
        out_is_gst = true;
        return true;
    }

    const std::string gst_plain =
        "v4l2src device=" + dev +
        " ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
    if (cap.open(gst_plain, cv::CAP_GSTREAMER)) {
        out_backend = "OpenCV-GStreamer(plain)";
        out_is_gst = true;
        return true;
    }

    return false;
}

void warmupCameraFrames(cv::VideoCapture& cap, int warmup_frames, int max_ms) {
    if (warmup_frames <= 0) {
        return;
    }
    const auto t0 = luma::core::steadyNowMs();
    cv::Mat dummy;
    int dropped = 0;
    while (dropped < warmup_frames && (luma::core::steadyNowMs() - t0) < max_ms && !g_stop) {
        if (cap.read(dummy) && !dummy.empty()) {
            ++dropped;
        } else {
            std::this_thread::sleep_for(std::chrono::milliseconds(15));
        }
    }
    std::cout << "[CAM] AE warmup dropped " << dropped << " frames in "
              << (luma::core::steadyNowMs() - t0) << "ms\n";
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

bool readFreshFrame(cv::VideoCapture& cap, cv::Mat& out, int rotate_deg = 0, int flush_grabs = 2) {
    for (int i = 0; i < flush_grabs; ++i) {
        cap.grab();
    }
    if (!cap.read(out) || out.empty()) {
        return false;
    }
    applyRotation(out, rotate_deg);
    return true;
}

struct FrameRecorder {
    std::string dir;
    std::string label;
    int width = 1280;
    int height = 720;
    int next_idx = 1;
    uint64_t written = 0;

    bool init(const std::string& out_dir, const std::string& rec_label) {
        dir = out_dir;
        label = rec_label;
        if (dir.empty()) {
            return false;
        }
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        if (ec) {
            std::cerr << "[REC-WARN] Cannot create record dir " << dir << ": " << ec.message()
                      << "\n";
            dir.clear();
            return false;
        }
        int max_idx = 0;
        for (const auto& ent : std::filesystem::directory_iterator(dir, ec)) {
            const std::string fname = ent.path().filename().string();
            int idx = 0;
            if (std::sscanf(fname.c_str(), "frame_%d.jpg", &idx) == 1 && idx > max_idx) {
                max_idx = idx;
            }
        }
        next_idx = max_idx + 1;
        std::cout << "[REC] Recording frames to " << dir << " starting at frame_" << std::setw(6)
                  << std::setfill('0') << next_idx << ".jpg (label='" << label << "')\n"
                  << std::setfill(' ');
        return true;
    }

    bool enabled() const noexcept { return !dir.empty(); }

    void writeFrame(const cv::Mat& bgr, int repeat = 1) {
        if (!enabled() || bgr.empty() || repeat <= 0) {
            return;
        }
        cv::Mat canvas;
        if (bgr.cols == width && bgr.rows == height) {
            canvas = bgr;
        } else {
            canvas = cv::Mat(height, width, CV_8UC3, cv::Scalar(18, 20, 24));
            const double scale = std::min(static_cast<double>(width) / static_cast<double>(bgr.cols),
                                          static_cast<double>(height) / static_cast<double>(bgr.rows));
            const int rw = std::max(1, std::min(width, static_cast<int>(std::lround(bgr.cols * scale))));
            const int rh = std::max(1, std::min(height, static_cast<int>(std::lround(bgr.rows * scale))));
            cv::Mat resized;
            cv::resize(bgr, resized, cv::Size(rw, rh), 0.0, 0.0, cv::INTER_LINEAR);
            const int ox = (width - rw) / 2;
            const int oy = (height - rh) / 2;
            resized.copyTo(canvas(cv::Rect(ox, oy, rw, rh)));
        }
        std::vector<uchar> jpg_buf;
        static const std::vector<int> kJpgParams{cv::IMWRITE_JPEG_QUALITY, 82};
        if (!cv::imencode(".jpg", canvas, jpg_buf, kJpgParams)) {
            return;
        }
        for (int r = 0; r < repeat; ++r) {
            char name[64];
            std::snprintf(name, sizeof(name), "/frame_%06d.jpg", next_idx++);
            const std::string full = dir + name;
            std::FILE* fp = std::fopen(full.c_str(), "wb");
            if (fp != nullptr) {
                (void)std::fwrite(jpg_buf.data(), 1, jpg_buf.size(), fp);
                std::fclose(fp);
                ++written;
            }
        }
    }
};

struct DualCameraMux {
    std::string global_dev;
    std::string wrist_dev;
    cv::VideoCapture gcap;
    cv::VideoCapture wcap;
    bool global_available = false;
    bool wrist_available = false;
    bool exclusive_mux = false;

    void init(const std::string& gdev, const std::string& wdev) {
        global_dev = gdev;
        wrist_dev = wdev;
        std::string g_backend;
        bool g_is_gst = false;
        if (!global_dev.empty() && global_dev != "/dev/null" &&
            openCamera(gcap, global_dev, 1280, 720, g_backend, g_is_gst)) {
            global_available = true;
            std::cout << "[CAM] Global " << global_dev << " via " << g_backend << "\n";
            if (g_is_gst) {
                warmupCameraFrames(gcap, 25, 1500);
            }
        } else if (!global_dev.empty() && global_dev != "/dev/null") {
            std::cerr << "[WARN] Could not open global camera " << global_dev << "\n";
        }

        std::string w_backend;
        bool w_is_gst = false;
        if (!wrist_dev.empty() && wrist_dev != "/dev/null") {
            if (openCamera(wcap, wrist_dev, 640, 480, w_backend, w_is_gst)) {
                wrist_available = true;
                std::cout << "[CAM] Wrist  " << wrist_dev << " via " << w_backend << "\n";
            } else if (global_available && gcap.isOpened()) {
                // Retry after releasing global to handle shared USB 2.0 hub -ENOSPC (-28).
                gcap.release();
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if (openCamera(wcap, wrist_dev, 640, 480, w_backend, w_is_gst)) {
                    wrist_available = true;
                    exclusive_mux = true;
                    std::cout << "[CAM] Wrist  " << wrist_dev << " via " << w_backend
                              << " (auto USB time-division mux enabled)\n";
                } else {
                    std::cerr << "[WARN] Could not open wrist camera " << wrist_dev << "\n";
                }
            } else {
                std::cerr << "[WARN] Could not open wrist camera " << wrist_dev << "\n";
            }
        }
    }

    bool ensureGlobal(bool fast_reopen = false) {
        if (!global_available) {
            return false;
        }
        if (gcap.isOpened()) {
            return true;
        }
        if (exclusive_mux && wcap.isOpened()) {
            wcap.release();
            std::this_thread::sleep_for(std::chrono::milliseconds(fast_reopen ? 40 : 80));
        }
        std::string backend;
        bool is_gst = false;
        if (!openCamera(gcap, global_dev, 1280, 720, backend, is_gst)) {
            return false;
        }
        if (is_gst) {
            warmupCameraFrames(gcap, fast_reopen ? 4 : 25, fast_reopen ? 300 : 1500);
        } else if (!fast_reopen) {
            warmupCameraFrames(gcap, 4, 400);
        }
        return true;
    }

    bool ensureWrist() {
        if (!wrist_available) {
            return false;
        }
        if (wcap.isOpened()) {
            return true;
        }
        if (exclusive_mux && gcap.isOpened()) {
            gcap.release();
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
        }
        std::string backend;
        bool is_gst = false;
        if (!openCamera(wcap, wrist_dev, 640, 480, backend, is_gst)) {
            return false;
        }
        warmupCameraFrames(wcap, 4, 400);
        return true;
    }
};

std::vector<std::string> splitCsv(const std::string& spec) {
    std::vector<std::string> out;
    std::size_t start = 0;
    while (start < spec.size()) {
        const std::size_t comma = spec.find(',', start);
        const std::size_t end = (comma == std::string::npos) ? spec.size() : comma;
        if (end > start) {
            out.push_back(spec.substr(start, end - start));
        }
        if (comma == std::string::npos) {
            break;
        }
        start = comma + 1;
    }
    return out;
}

bool labelMatchesList(const std::string& label, const std::vector<std::string>& targets) {
    if (targets.empty()) {
        return true;
    }
    for (const auto& t : targets) {
        if (t == "any" || t == label) {
            return true;
        }
    }
    return false;
}

std::vector<luma::perception::Detection> filterGripperMask(
    const std::vector<luma::perception::Detection>& raw,
    int img_h,
    float gripper_mask_ratio) {
    if (img_h <= 0 || gripper_mask_ratio >= 0.999f) {
        return raw;
    }
    std::vector<luma::perception::Detection> filtered;
    filtered.reserve(raw.size());
    const float y_cut = static_cast<float>(img_h) * gripper_mask_ratio;
    for (const auto& d : raw) {
        const float cy = 0.5f * (d.y1 + d.y2);
        if (cy > y_cut) {
            continue;
        }
        filtered.push_back(d);
    }
    return filtered;
}

void mergeColorBottleDetectionsGlobal(
    const cv::Mat& bgr,
    const luma::perception::DeskBottleDetector& bottle_detector,
    const luma::algo::HomographyMapper& homography,
    bool use_bottom_anchor,
    const std::vector<std::string>& allowed_labels,
    const std::string& detector_mode,
    luma::perception::DetectionFrame& gdf) {
    if (detector_mode == "yolo" || !homography.isValid()) {
        return;
    }
    const auto color_dets = bottle_detector.detectGlobal(
        bgr, homography, gdf.detections, use_bottom_anchor, allowed_labels);
    if (color_dets.empty()) {
        return;
    }
    // Remove weak overlapping generic bottle/cup boxes when specific color detections succeed.
    auto& dets = gdf.detections;
    dets.erase(std::remove_if(dets.begin(), dets.end(), [&](const luma::perception::Detection& d) {
                   if (d.label != "bottle" && d.label != "cup") {
                       return false;
                   }
                   const float dcx = 0.5f * (d.x1 + d.x2);
                   const float dcy = 0.5f * (d.y1 + d.y2);
                   for (const auto& c : color_dets) {
                       if (dcx >= c.x1 - 20.0f && dcx <= c.x2 + 20.0f && dcy >= c.y1 - 20.0f &&
                           dcy <= c.y2 + 20.0f) {
                           return true;
                       }
                   }
                   return false;
               }),
               dets.end());
    for (const auto& c : color_dets) {
        dets.push_back(c);
    }
}

float medianFloat(std::vector<float> vals) {
    if (vals.empty()) {
        return 0.0f;
    }
    std::sort(vals.begin(), vals.end());
    const std::size_t mid = vals.size() / 2;
    if (vals.size() % 2 == 1) {
        return vals[mid];
    }
    return 0.5f * (vals[mid - 1] + vals[mid]);
}

bool parseStagingSpec(const std::string& spec, luma::skills::DropZoneSlot& out_slot) {
    std::string s = spec;
    std::replace(s.begin(), s.end(), ',', ' ');
    std::istringstream iss(s);
    out_slot = luma::skills::DropZoneSlot{};
    out_slot.name = "staging";
    out_slot.exclusion_radius_mm = 38.0f;
    if (!(iss >> out_slot.x_mm >> out_slot.y_mm >> out_slot.place_z_mm)) {
        return false;
    }
    float rad = 38.0f;
    if (iss >> rad) {
        if (!std::isfinite(rad) || rad <= 0.0f) {
            return false;
        }
        out_slot.exclusion_radius_mm = rad;
    }
    return std::isfinite(out_slot.x_mm) && std::isfinite(out_slot.y_mm) &&
           std::isfinite(out_slot.place_z_mm);
}

void safeParkArmOnExit(luma::execution::NexArmDriver& arm,
                       const luma::safety::SafetyGuard& guard,
                       bool holding_object,
                       const luma::core::ArmPose& scan_pose) {
    if (holding_object) {
        std::cerr << "[SAFETY-PARK] Arm is holding an object on exit! Keeping claw closed and "
                     "holding position (will NOT drop or blind-home).\n";
        return;
    }
    luma::core::ArmStateMsg cur{};
    const bool has_state = arm.getCurrentState(cur, 800).ok();
    if (has_state && cur.gripper_pose.z_mm < 190.0f && cur.gripper_pose.x_mm > 150.0f) {
        luma::core::ArmPose lift = cur.gripper_pose;
        lift.z_mm = std::max(210.0f, scan_pose.z_mm);
        lift.claw_deg = -50.0f;
        if (guard.validatePose(lift, 1000).ok()) {
            std::cout << "[SAFETY-PARK] Retreating vertically before park...\n";
            (void)arm.moveToPose(lift, 1000);
            std::this_thread::sleep_for(std::chrono::milliseconds(1200));
        }
    }
    luma::core::ArmPose park{140.0f, 0.0f, 220.0f, -40.0f, 0.0f, -50.0f};
    if (guard.validatePose(park, 1200).ok()) {
        std::cout << "[SAFETY-PARK] Moving to low-torque rest park pose (140, 0, 220)...\n";
        (void)arm.moveToPose(park, 1200);
        std::this_thread::sleep_for(std::chrono::milliseconds(1500));
    }
}

luma::core::BookOffsetMsg buildMultiLabelWristOffset(
    const std::vector<luma::perception::Detection>& dets,
    int img_w,
    int img_h,
    luma::core::SteadyMs now_ms,
    uint32_t seq,
    const std::vector<std::string>& targets) {
    luma::core::BookOffsetMsg msg{};
    msg.timestamp_ms = now_ms;
    msg.seq = seq;
    msg.camera_id = 1;
    msg.valid = 0;
    if (img_w <= 0 || img_h <= 0) {
        return msg;
    }
    const luma::perception::Detection* best = nullptr;
    for (const auto& d : dets) {
        if (!labelMatchesList(d.label, targets)) {
            continue;
        }
        if (best == nullptr || d.confidence > best->confidence) {
            best = &d;
        }
    }
    if (best == nullptr) {
        return msg;
    }
    const float w_f = static_cast<float>(img_w);
    const float h_f = static_cast<float>(img_h);
    const float cx = 0.5f * (best->x1 + best->x2);
    const float cy = 0.5f * (best->y1 + best->y2);
    msg.dx_norm = std::clamp((cx / w_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.dy_norm = std::clamp((cy / h_f - 0.5f) * 2.0f, -1.0f, 1.0f);
    msg.area_ratio = std::clamp(((best->x2 - best->x1) * (best->y2 - best->y1)) / (w_f * h_f),
                                0.0f, 1.0f);
    msg.confidence = std::clamp(best->confidence, 0.0f, 1.0f);
    msg.valid = 1;
    return msg;
}

std::vector<luma::skills::GlobalTargetDet> toGlobalTargetDets(
    const luma::perception::DetectionFrame& frame,
    bool use_bottom_anchor) {
    std::vector<luma::skills::GlobalTargetDet> out;
    if (frame.image_width <= 0 || frame.image_height <= 0) {
        return out;
    }
    const float inv_w = 1.0f / static_cast<float>(frame.image_width);
    const float inv_h = 1.0f / static_cast<float>(frame.image_height);
    out.reserve(frame.detections.size());
    for (const auto& d : frame.detections) {
        luma::skills::GlobalTargetDet g{};
        g.label = d.label;
        g.u_norm = 0.5f * (d.x1 + d.x2) * inv_w;
        const float bw = d.x2 - d.x1;
        const float bh = d.y2 - d.y1;
        const float ay = use_bottom_anchor ? (d.y1 + 0.92f * bh) : (0.5f * (d.y1 + d.y2));
        g.v_norm = ay * inv_h;
        g.confidence = d.confidence;
        g.aspect_ratio = (bh > 1e-3f && bw > 0.0f) ? (bw / bh) : 0.0f;
        out.push_back(std::move(g));
    }
    return out;
}

void drawDetectionsOverlay(cv::Mat& vis,
                           const luma::perception::DetectionFrame& frame,
                           const luma::algo::HomographyMapper* homography,
                           const std::vector<luma::skills::DropZoneSlot>* drop_slots,
                           const std::string& banner,
                           bool use_bottom_anchor = false) {
    const int w = vis.cols;
    const int h = vis.rows;

    // 1. 若有单应性矩阵，将收纳区槽位反投到全局画面上便于目视核验
    if (homography != nullptr && homography->isValid() && drop_slots != nullptr) {
        for (const auto& slot : *drop_slots) {
            const auto uv = homography->mapDeskToNormalized(slot.x_mm, slot.y_mm);
            if (uv.has_value()) {
                const cv::Point center(static_cast<int>(uv->x * static_cast<float>(w)),
                                       static_cast<int>(uv->y * static_cast<float>(h)));
                cv::circle(vis, center, 28, cv::Scalar(255, 180, 0), 2);
                cv::putText(vis, slot.name, cv::Point(center.x - 24, center.y - 32),
                            cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 200, 40), 2);
            }
        }
    }

    // 2. 绘制检测框与投影后的桌面坐标 (X, Y)
    for (const auto& d : frame.detections) {
        const cv::Point p1(static_cast<int>(d.x1), static_cast<int>(d.y1));
        const cv::Point p2(static_cast<int>(d.x2), static_cast<int>(d.y2));
        const int cx = static_cast<int>(0.5f * (d.x1 + d.x2));
        const int cy = static_cast<int>(
            use_bottom_anchor ? (d.y1 + 0.92f * (d.y2 - d.y1)) : (0.5f * (d.y1 + d.y2)));
        cv::rectangle(vis, p1, p2, cv::Scalar(0, 230, 90), 2);
        cv::circle(vis, cv::Point(cx, cy), 5, cv::Scalar(0, 255, 255), -1);

        std::ostringstream oss;
        oss << d.label << " " << std::fixed << std::setprecision(2) << d.confidence;
        if (homography != nullptr && homography->isValid() && w > 0 && h > 0) {
            const float u = static_cast<float>(cx) / static_cast<float>(w);
            const float v = static_cast<float>(cy) / static_cast<float>(h);
            const auto xy = homography->mapNormalizedToDesk(u, v);
            if (xy.has_value()) {
                oss << " (" << static_cast<int>(std::lround(xy->x)) << ","
                    << static_cast<int>(std::lround(xy->y)) << ")";
            }
        }
        cv::putText(vis, oss.str(), cv::Point(p1.x, std::max(34, p1.y - 6)),
                    cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 110), 2);
    }

    // 3. 顶部信息栏
    cv::rectangle(vis, cv::Point(0, 0), cv::Point(w, 28), cv::Scalar(20, 20, 20), -1);
    cv::putText(vis, banner, cv::Point(8, 20),
                cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(235, 245, 255), 1);
}

bool connectArmWithRetry(luma::execution::NexArmDriver& arm, luma::core::ArmStateMsg& out_state) {
    if (!arm.connect().ok()) {
        return false;
    }
    // 规避 ISS-002：CH340 打开串口 DTR/RTS 跳变导致 ESP32 冷复位 1~2s
    for (int attempt = 1; attempt <= 6; ++attempt) {
        const auto st = arm.getCurrentState(out_state, 600);
        if (st.ok()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
    }
    return false;
}

bool parseBatchPoints(const std::string& spec,
                      std::vector<luma::algo::CalibrationPair>& out_pairs) {
    out_pairs.clear();
    std::istringstream iss(spec);
    std::string token;
    while (std::getline(iss, token, ';')) {
        if (token.empty()) {
            continue;
        }
        std::replace(token.begin(), token.end(), ',', ' ');
        std::istringstream ps(token);
        luma::algo::CalibrationPair p{};
        if (!(ps >> p.u_norm >> p.v_norm >> p.x_mm >> p.y_mm)) {
            return false;
        }
        out_pairs.push_back(p);
    }
    return out_pairs.size() >= 4;
}

void printPose(const std::string& prefix, const luma::core::ArmPose& p, uint16_t dur_ms) {
    std::cout << prefix << " X=" << std::fixed << std::setprecision(1) << p.x_mm
              << " Y=" << p.y_mm << " Z=" << p.z_mm
              << " Pitch=" << p.pitch_deg << " Roll=" << p.roll_deg
              << " Claw=" << p.claw_deg << " T=" << dur_ms << "ms\n";
}

void printUsage(const char* prog) {
    std::cout
        << "Usage: " << prog << " [options]\n"
        << "Modes:\n"
        << "  --mode inspect      Zero-motion dual-cam + arm inspection (default)\n"
        << "  --mode snapshot     Zero-motion capture current bottles into layout snapshot file\n"
        << "  --mode verify       Zero-motion verify desk bottles match --layout within tolerance\n"
        << "  --mode calibrate    4-point global-eye Homography calibration\n"
        << "  --mode dry-run      Full PickPlaceSkill simulation on live cameras (zero arm motion)\n"
        << "  --mode execute      Real hardware execution (MUST also pass --execute)\n"
        << "  --mode goto         Single SafetyGuard-checked move (requires --pose & --execute)\n"
        << "Options:\n"
        << "  --pose <csv>        Target pose for goto: \"x,y,z,pitch,roll,claw,dur_ms\"\n"
        << "  --save-wrist-snap <p> Optional wrist snap path after goto move\n"
        << "  --layout <path>     Load DeskLayoutSnapshot file (initial / default / scramble)\n"
        << "  --save-snapshot <p> Output path for --mode snapshot\n"
        << "  --staging <csv>     Optional staging slot \"x,y,z[,radius]\" for swap resolution\n"
        << "  --slot-radius <mm>  Default home exclusion radius in snapshot mode (default 35)\n"
        << "  --verify-tol-mm <f> Max allowed position error in verify mode (default 38)\n"
        << "  --grasp-z-map <csv> Per-label grasp Z map, e.g. \"bottle_orange:140,bottle_blue:126\"\n"
        << "  --detect-preoccupied Enable preoccupied/blocking slot detection\n"
        << "  --snap-global <p>   Output path for annotated global evidence JPEG\n"
        << "  --record-frames-dir <d> Save sequential 1280x720 JPEGs for verification video\n"
        << "  --record-label <txt> Banner prefix shown in recorded verification video\n"
        << "  --no-park-on-exit   Do not auto-park arm on execute exit/abort\n"
        << "  --model <path>        RKNN model (default /root/luma-arm/assets/yolov8.rknn)\n"
        << "  --global-cam <dev>    Global camera (default /dev/video62)\n"
        << "  --wrist-cam <dev>     Wrist camera (default /dev/video81)\n"
        << "  --global-rotate <deg> Rotate global image CW: 0/90/180/270 (default 0)\n"
        << "  --wrist-rotate <deg>  Rotate wrist image CW: 0/90/180/270 (default 0)\n"
        << "  --serial <dev>        NexArm serial (default /dev/ttyUSB0)\n"
        << "  --baud <int>          Serial baudrate (default 1000000)\n"
        << "  --no-arm              Skip connecting to NexArm serial\n"
        << "  --homography <path>   Homography config file (default /root/luma-arm/config/desk_homography.cfg)\n"
        << "  --points <spec>       Batch calibration points: \"u1,v1,x1,y1;u2,v2,x2,y2;...\"\n"
        << "  --target <csv>        Target COCO labels (default bottle)\n"
        << "  --anchor <mode>       Global bbox anchor: bottom|center (default bottom, avoids height parallax)\n"
        << "  --conf <float>        Detection confidence threshold (default 0.25)\n"
        << "  --frames <int>        Frames to inspect in inspect mode (default 5)\n"
        << "  --duration-sec <int>  Max run duration for dry-run/execute (default 60)\n"
        << "  --step-pause          Pause for Enter confirmation before each physical phase\n"
        << "  --sim-silent          Zero-hardware silent simulation mode (NightGuard quarantine)\n"
        << "  --execute             Explicit unlock flag for real arm motion\n"
        << "  --hover-z <mm>        IBVS hover height (default 230)\n"
        << "  --hover-pitch <deg>   IBVS hover pitch (default -45)\n"
        << "  --pre-grasp-z <mm>    Pre-grasp height (default 175)\n"
        << "  --grasp-z <mm>        Grasp height (default 105)\n"
        << "  --grasp-pitch <deg>   Grasp pitch (default -45)\n"
        << "  --min-z <mm>          Lamp-panel clearance Z floor (default 75)\n"
        << "  --transit-z <mm>      Carry transit height (default 250)\n"
        << "  --claw-open <deg>     Claw open angle (default -50)\n"
        << "  --claw-close <deg>    Claw close angle (default 5)\n"
        << "  --offset-x <mm>       Camera-to-gripper X offset after IBVS (default 0)\n"
        << "  --offset-y <mm>       Camera-to-gripper Y offset after IBVS (default 0)\n"
        << "  --align-dx <float>    Desired wrist IBVS target dx_norm (default 0.0)\n"
        << "  --align-dy <float>    Desired wrist IBVS target dy_norm (default 0.0)\n"
        << "  --wrist-detector <m>  Wrist target mode: yolo|orange|auto (default auto)\n"
        << "  --max-objects <int>   Max objects to tidy per session (default 6)\n"
        << "  --drop-x <mm>         Primary drop-zone slot X (default 190)\n"
        << "  --drop-y <mm>         Primary drop-zone slot Y (default 130)\n"
        << "  --drop-z <mm>         Primary drop-zone place Z (default 110)\n"
        << "  --x-sign <float>      Wrist IBVS X sign (default -1.0)\n"
        << "  --y-sign <float>      Wrist IBVS Y sign (default -1.0)\n"
        << "  --gripper-mask <f>    Wrist bottom mask ratio (default 0.78)\n"
        << "  --mjpeg-port <int>    Optional MJPEG HUD port (0=disabled, default 0)\n";
}

}  // namespace

int main(int argc, char** argv) {
    bool silent_night = false;
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv, &silent_night);
        ng_rc != 0) {
        return ng_rc;
    }

    std::signal(SIGINT, onSigInt);
    std::signal(SIGTERM, onSigInt);

    bool sim_silent = silent_night;

    std::string mode = "inspect";
    std::string model_path = "/root/luma-arm/assets/yolov8.rknn";
    std::string global_cam_dev = "/dev/video62";
    std::string wrist_cam_dev = "/dev/video81";
    int global_rotate = 0;
    int wrist_rotate = 0;
    std::string serial_dev = "/dev/ttyUSB0";
    int serial_baud = 1000000;
    bool no_arm = false;
    bool execute_flag = false;
    bool step_pause = false;
    std::string homography_path = "/root/luma-arm/config/desk_homography.cfg";
    std::string layout_path;
    std::string save_snapshot_path = "/root/luma-arm/config/desk_snapshot.cfg";
    std::string staging_spec;
    std::string grasp_z_map_spec;
    std::string snap_global_path;
    std::string record_frames_dir;
    std::string record_label;
    std::string save_wrist_snap_path;
    std::string batch_points;
    std::string goto_pose_spec;
    std::string target_csv = "bottle_orange,bottle_blue";
    std::string wrist_detector_mode = "auto";
    bool use_bottom_anchor = true;
    bool custom_drop_slot = false;
    bool park_on_exit = true;
    float slot_radius_mm = 35.0f;
    float verify_tol_mm = 38.0f;
    float conf_thresh = 0.25f;
    float gripper_mask = 0.78f;
    int inspect_frames = 5;
    int duration_sec = 60;
    int mjpeg_port = 0;

    luma::skills::PickPlaceConfig pick_cfg{};
    pick_cfg.target_labels = {"bottle_orange", "bottle_blue"};

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* flag) -> const char* {
            if (i + 1 >= argc) {
                std::cerr << "[ERR] Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };

        if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else if (arg == "--mode") {
            mode = needVal("--mode");
        } else if (arg == "--model") {
            model_path = needVal("--model");
        } else if (arg == "--global-cam") {
            global_cam_dev = needVal("--global-cam");
        } else if (arg == "--wrist-cam") {
            wrist_cam_dev = needVal("--wrist-cam");
        } else if (arg == "--global-rotate") {
            global_rotate = std::atoi(needVal("--global-rotate"));
        } else if (arg == "--wrist-rotate") {
            wrist_rotate = std::atoi(needVal("--wrist-rotate"));
        } else if (arg == "--serial") {
            serial_dev = needVal("--serial");
        } else if (arg == "--baud") {
            serial_baud = std::atoi(needVal("--baud"));
        } else if (arg == "--no-arm") {
            no_arm = true;
        } else if (arg == "--sim-silent") {
            sim_silent = true;
            no_arm = true;
            luma::safety::NightGuard::setSimSilentActive(true);
        } else if (arg == "--execute") {
            execute_flag = true;
        } else if (arg == "--step-pause") {
            step_pause = true;
        } else if (arg == "--homography") {
            homography_path = needVal("--homography");
        } else if (arg == "--layout") {
            layout_path = needVal("--layout");
        } else if (arg == "--save-snapshot") {
            save_snapshot_path = needVal("--save-snapshot");
        } else if (arg == "--staging") {
            staging_spec = needVal("--staging");
        } else if (arg == "--slot-radius") {
            slot_radius_mm = std::strtof(needVal("--slot-radius"), nullptr);
        } else if (arg == "--verify-tol-mm") {
            verify_tol_mm = std::strtof(needVal("--verify-tol-mm"), nullptr);
        } else if (arg == "--grasp-z-map") {
            grasp_z_map_spec = needVal("--grasp-z-map");
        } else if (arg == "--detect-preoccupied") {
            pick_cfg.detect_preoccupied_drop_slots = true;
        } else if (arg == "--snap-global") {
            snap_global_path = needVal("--snap-global");
        } else if (arg == "--record-frames-dir") {
            record_frames_dir = needVal("--record-frames-dir");
        } else if (arg == "--record-label") {
            record_label = needVal("--record-label");
        } else if (arg == "--save-wrist-snap") {
            save_wrist_snap_path = needVal("--save-wrist-snap");
        } else if (arg == "--no-park-on-exit") {
            park_on_exit = false;
        } else if (arg == "--points") {
            batch_points = needVal("--points");
        } else if (arg == "--pose") {
            goto_pose_spec = needVal("--pose");
        } else if (arg == "--target") {
            target_csv = needVal("--target");
            pick_cfg.target_labels = splitCsv(target_csv);
        } else if (arg == "--anchor") {
            const std::string am = needVal("--anchor");
            use_bottom_anchor = (am != "center");
        } else if (arg == "--conf") {
            conf_thresh = std::strtof(needVal("--conf"), nullptr);
        } else if (arg == "--gripper-mask") {
            gripper_mask = std::strtof(needVal("--gripper-mask"), nullptr);
        } else if (arg == "--frames") {
            inspect_frames = std::atoi(needVal("--frames"));
        } else if (arg == "--duration-sec") {
            duration_sec = std::atoi(needVal("--duration-sec"));
        } else if (arg == "--hover-z") {
            pick_cfg.hover_z_mm = std::strtof(needVal("--hover-z"), nullptr);
        } else if (arg == "--hover-pitch") {
            pick_cfg.hover_pitch_deg = std::strtof(needVal("--hover-pitch"), nullptr);
        } else if (arg == "--pre-grasp-z") {
            pick_cfg.pre_grasp_z_mm = std::strtof(needVal("--pre-grasp-z"), nullptr);
        } else if (arg == "--grasp-z") {
            pick_cfg.grasp_z_mm = std::strtof(needVal("--grasp-z"), nullptr);
        } else if (arg == "--grasp-pitch") {
            pick_cfg.grasp_pitch_deg = std::strtof(needVal("--grasp-pitch"), nullptr);
        } else if (arg == "--min-z") {
            pick_cfg.min_lamp_safe_z_mm = std::strtof(needVal("--min-z"), nullptr);
        } else if (arg == "--transit-z") {
            pick_cfg.transit_z_mm = std::strtof(needVal("--transit-z"), nullptr);
        } else if (arg == "--claw-open") {
            pick_cfg.claw_open_deg = std::strtof(needVal("--claw-open"), nullptr);
        } else if (arg == "--claw-close") {
            pick_cfg.claw_close_deg = std::strtof(needVal("--claw-close"), nullptr);
        } else if (arg == "--offset-x") {
            pick_cfg.grasp_offset_x_mm = std::strtof(needVal("--offset-x"), nullptr);
        } else if (arg == "--offset-y") {
            pick_cfg.grasp_offset_y_mm = std::strtof(needVal("--offset-y"), nullptr);
        } else if (arg == "--align-dx") {
            pick_cfg.align_target_dx_norm = std::strtof(needVal("--align-dx"), nullptr);
        } else if (arg == "--align-dy") {
            pick_cfg.align_target_dy_norm = std::strtof(needVal("--align-dy"), nullptr);
        } else if (arg == "--wrist-detector") {
            wrist_detector_mode = needVal("--wrist-detector");
        } else if (arg == "--max-objects") {
            pick_cfg.max_objects_per_session = std::max(1, std::atoi(needVal("--max-objects")));
        } else if (arg == "--drop-x") {
            pick_cfg.drop_slots[0].x_mm = std::strtof(needVal("--drop-x"), nullptr);
            custom_drop_slot = true;
        } else if (arg == "--drop-y") {
            pick_cfg.drop_slots[0].y_mm = std::strtof(needVal("--drop-y"), nullptr);
            custom_drop_slot = true;
        } else if (arg == "--drop-z") {
            pick_cfg.drop_slots[0].place_z_mm = std::strtof(needVal("--drop-z"), nullptr);
            custom_drop_slot = true;
        } else if (arg == "--x-sign") {
            pick_cfg.servo_cfg.x_sign = std::strtof(needVal("--x-sign"), nullptr);
        } else if (arg == "--y-sign") {
            pick_cfg.servo_cfg.y_sign = std::strtof(needVal("--y-sign"), nullptr);
        } else if (arg == "--mjpeg-port") {
            mjpeg_port = std::atoi(needVal("--mjpeg-port"));
        } else {
            std::cerr << "[ERR] Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    pick_cfg.global_min_confidence = conf_thresh;
    pick_cfg.servo_cfg.min_confidence = conf_thresh;
    pick_cfg.enable_place_verification = true;
    pick_cfg.verify_tol_mm = verify_tol_mm;
    pick_cfg.verify_max_missing_frames = 3;
    if (!layout_path.empty()) {
        luma::skills::DeskLayoutSnapshot loaded_layout{};
        const auto lst = luma::skills::loadDeskLayoutFromFile(layout_path, loaded_layout);
        if (!lst.ok()) {
            std::cerr << "[ERR] Failed to load --layout " << layout_path << ": " << lst.message
                      << "\n";
            return 2;
        }
        pick_cfg.drop_slots = std::move(loaded_layout.slots);
        pick_cfg.staging_slot = loaded_layout.staging_slot;
        pick_cfg.detect_preoccupied_drop_slots = true;
        std::cout << "[LAYOUT] Loaded " << layout_path << " (slots=" << pick_cfg.drop_slots.size()
                  << ", staging=" << (pick_cfg.staging_slot.has_value() ? "yes" : "no") << ")\n";
    }
    if (!staging_spec.empty()) {
        luma::skills::DropZoneSlot stg{};
        if (!parseStagingSpec(staging_spec, stg)) {
            std::cerr << "[ERR] Invalid --staging format (expected x,y,z[,radius])\n";
            return 2;
        }
        pick_cfg.staging_slot = stg;
        pick_cfg.detect_preoccupied_drop_slots = true;
    }
    if (!grasp_z_map_spec.empty()) {
        const auto gst = luma::skills::parseLabelGraspZSpec(grasp_z_map_spec,
                                                            pick_cfg.label_grasp_z_mm);
        if (!gst.ok()) {
            std::cerr << "[ERR] Invalid --grasp-z-map: " << gst.message << "\n";
            return 2;
        }
    }
    if (custom_drop_slot && layout_path.empty() && pick_cfg.max_objects_per_session == 1 &&
        pick_cfg.drop_slots.size() > 1) {
        pick_cfg.drop_slots.resize(1);
    }

    if (sim_silent || luma::safety::NightGuard::isActive()) {
        if (execute_flag || mode == "execute" || mode == "goto") {
            std::cerr << "[NIGHT-GUARD] Refusing luma_pick_demo physical execution in silent-night mode.\n";
            return luma::safety::NightGuard::kRefusalExitCode;
        }
        no_arm = true;
    }

    if ((mode == "execute" || mode == "goto") && !execute_flag) {
        std::cerr << "[SAFETY] Refusing --mode " << mode << " without explicit --execute unlock flag.\n";
        return 2;
    }

    luma::safety::SafetyGuard guard;

    // ------------------------------------------------------------------------
    // Mode: goto (single SafetyGuard-checked move + readback actual pose)
    // ------------------------------------------------------------------------
    if (mode == "goto") {
        std::string s = goto_pose_spec;
        std::replace(s.begin(), s.end(), ',', ' ');
        std::istringstream ps(s);
        luma::core::ArmPose target{};
        int dur_ms = 1200;
        if (!(ps >> target.x_mm >> target.y_mm >> target.z_mm >>
              target.pitch_deg >> target.roll_deg >> target.claw_deg)) {
            std::cerr << "[ERR] Invalid --pose format. Expected: x,y,z,pitch,roll,claw[,dur_ms]\n";
            return 2;
        }
        if (ps >> dur_ms) {
            dur_ms = std::max(200, std::min(5000, dur_ms));
        }

        luma::hal::PosixSerialTransport serial_goto(serial_dev, serial_baud);
        luma::execution::NexArmDriver arm_goto(serial_goto, guard);
        luma::core::ArmStateMsg st_before{};
        if (!connectArmWithRetry(arm_goto, st_before)) {
            std::cerr << "[ERR] Failed to connect NexArm on " << serial_dev << "\n";
            return 1;
        }
        printPose("[GOTO BEFORE]", st_before.gripper_pose, 0);
        printPose("[GOTO TARGET]", target, static_cast<uint16_t>(dur_ms));
        const auto mst = arm_goto.moveToPose(target, static_cast<uint16_t>(dur_ms));
        if (!mst.ok()) {
            std::cerr << "[ERR] moveToPose rejected: " << mst.message << "\n";
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(dur_ms + 350));
        luma::core::ArmStateMsg st_after{};
        // Read twice so any stale buffered 0x0B reply is flushed before printing settled pose.
        (void)arm_goto.getCurrentState(st_after, 600);
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
        if (arm_goto.getCurrentState(st_after, 800).ok()) {
            printPose("[GOTO AFTER ]", st_after.gripper_pose, 0);
            const float dz = std::fabs(st_after.gripper_pose.z_mm - target.z_mm);
            const float dp = std::fabs(st_after.gripper_pose.pitch_deg - target.pitch_deg);
            if (dz > 60.0f || dp > 22.0f) {
                std::cerr << "[WARN] Gravity sag detected (|dZ|=" << dz
                          << "mm, |dPitch|=" << dp << "deg).\n";
            }
        }
        if (!save_wrist_snap_path.empty() && !wrist_cam_dev.empty() && wrist_cam_dev != "/dev/null") {
            cv::VideoCapture wcap;
            std::string wb;
            bool wgst = false;
            if (openCamera(wcap, wrist_cam_dev, 640, 480, wb, wgst)) {
                warmupCameraFrames(wcap, 6, 500);
                cv::Mat wf;
                if (readFreshFrame(wcap, wf, wrist_rotate, 3)) {
                    cv::imwrite(save_wrist_snap_path, wf);
                    std::cout << "[SNAP] Saved wrist snap after goto to " << save_wrist_snap_path
                              << "\n";
                }
                wcap.release();
            }
        }
        return 0;
    }

    // ------------------------------------------------------------------------
    // Mode: calibrate (supports offline batch --points OR live interactive 4-pt)
    // ------------------------------------------------------------------------
    if (mode == "calibrate") {
        if (!batch_points.empty()) {
            std::vector<luma::algo::CalibrationPair> pairs;
            if (!parseBatchPoints(batch_points, pairs)) {
                std::cerr << "[ERR] Failed to parse --points (need >=4 u,v,x,y tuples)\n";
                return 1;
            }
            luma::algo::HomographyMapper mapper;
            luma::algo::HomographyFitStats stats{};
            const auto st = mapper.fit(pairs, &stats);
            if (!st.ok()) {
                std::cerr << "[ERR] Homography fit failed: " << st.message << "\n";
                return 1;
            }
            std::cout << "[CAL] Fit OK: points=" << stats.num_points
                      << " rms=" << std::fixed << std::setprecision(2) << stats.rms_error_mm
                      << "mm max=" << stats.max_error_mm << "mm\n";
            const auto sv = mapper.saveToFile(homography_path);
            if (!sv.ok()) {
                std::cerr << "[ERR] " << sv.message << "\n";
                return 1;
            }
            std::cout << "[CAL] Saved to " << homography_path << "\n";
            return 0;
        }

        // Interactive live global-camera 4-point calibration
        luma::perception::RknnYolov5Detector gdet;
        luma::perception::Yolov5Config gcfg{conf_thresh, 0.45f, 2};
        const auto ist = gdet.init(model_path, gcfg);
        if (!ist.ok()) {
            std::cerr << "[ERR] Global RKNN init failed: " << ist.message << "\n";
            return 1;
        }

        cv::VideoCapture gcap;
        std::string backend;
        bool is_gst = false;
        if (!openCamera(gcap, global_cam_dev, 1280, 720, backend, is_gst)) {
            std::cerr << "[ERR] Failed to open global camera " << global_cam_dev << "\n";
            return 1;
        }
        std::cout << "[CAL] Opened global camera " << global_cam_dev << " via " << backend << "\n";
        if (is_gst) {
            warmupCameraFrames(gcap, 25, 1500);
        }

        std::vector<luma::algo::CalibrationPair> pairs;
        std::cout << "[CAL] Place target (" << target_csv
                  << ") at 4 non-collinear desk positions.\n"
                  << "      For each point, enter '<x_mm> <y_mm>' (or 'q' to abort).\n";
        for (int idx = 1; idx <= 4 && !g_stop; ++idx) {
            std::cout << "\n[CAL] Point " << idx << "/4 — place object and type 'x_mm y_mm': "
                      << std::flush;
            std::string line;
            if (!std::getline(std::cin, line) || line == "q") {
                std::cout << "[CAL] Aborted.\n";
                return 1;
            }
            float x_mm = 0.0f;
            float y_mm = 0.0f;
            std::istringstream ls(line);
            if (!(ls >> x_mm >> y_mm)) {
                std::cerr << "[WARN] Invalid coordinates, retrying point " << idx << "\n";
                --idx;
                continue;
            }

            cv::Mat frame;
            if (!readFreshFrame(gcap, frame, global_rotate, 4)) {
                std::cerr << "[ERR] Failed to grab global frame\n";
                return 1;
            }
            luma::perception::DetectionFrame df;
            if (!gdet.detect(frame, df).ok()) {
                std::cerr << "[ERR] RKNN detect failed\n";
                return 1;
            }
            const luma::perception::Detection* best = nullptr;
            for (const auto& d : df.detections) {
                if (labelMatchesList(d.label, pick_cfg.target_labels)) {
                    if (best == nullptr || d.confidence > best->confidence) {
                        best = &d;
                    }
                }
            }
            if (best == nullptr) {
                std::cerr << "[WARN] Target '" << target_csv << "' not detected! Retrying point "
                          << idx << "\n";
                --idx;
                continue;
            }
            const float u = 0.5f * (best->x1 + best->x2) / static_cast<float>(df.image_width);
            const float ay = use_bottom_anchor ? (best->y1 + 0.92f * (best->y2 - best->y1))
                                               : (0.5f * (best->y1 + best->y2));
            const float v = ay / static_cast<float>(df.image_height);
            pairs.push_back({u, v, x_mm, y_mm});
            std::cout << "[CAL] Recorded P" << idx << ": label=" << best->label
                      << " conf=" << std::fixed << std::setprecision(2) << best->confidence
                      << " uv=(" << std::setprecision(4) << u << ", " << v << ") -> desk=("
                      << std::setprecision(1) << x_mm << ", " << y_mm << ")\n";
        }

        luma::algo::HomographyMapper mapper;
        luma::algo::HomographyFitStats stats{};
        const auto fst = mapper.fit(pairs, &stats);
        if (!fst.ok()) {
            std::cerr << "[ERR] Homography fit failed: " << fst.message << "\n";
            return 1;
        }
        std::cout << "[CAL] Fit OK: rms=" << stats.rms_error_mm << "mm max=" << stats.max_error_mm
                  << "mm\n";
        const auto sv = mapper.saveToFile(homography_path);
        if (!sv.ok()) {
            std::cerr << "[ERR] Save failed: " << sv.message << "\n";
            return 1;
        }
        std::cout << "[CAL] Saved to " << homography_path << "\n";
        return 0;
    }

    // ------------------------------------------------------------------------
    // Load optional homography (required for dry-run/execute, optional for inspect)
    // ------------------------------------------------------------------------
    luma::algo::HomographyMapper homography;
    luma::algo::HomographyFitStats hstats{};
    const auto hst = homography.loadFromFile(homography_path, &hstats);
    if (hst.ok()) {
        std::cout << "[HOMO] Loaded " << homography_path << " (pts=" << hstats.num_points
                  << ", rms=" << std::fixed << std::setprecision(2) << hstats.rms_error_mm
                  << "mm, mode=" << (hstats.used_affine_fallback ? "affine_fallback" : "projective")
                  << ")\n";
    } else if (mode != "inspect") {
        std::cerr << "[ERR] Mode '" << mode << "' requires valid homography file at "
                  << homography_path << " (" << hst.message << ")\n"
                  << "      Run --mode calibrate first.\n";
        return 1;
    } else {
        std::cout << "[HOMO] Not loaded (" << hst.message << ") — inspect mode continues without projection.\n";
    }

    // ------------------------------------------------------------------------
    // Initialize dual RKNN detectors (Core 1 global, Core 0 wrist) & cameras
    // ------------------------------------------------------------------------
    luma::perception::DeskBottleDetector bottle_detector;
    luma::perception::RknnYolov5Detector global_det;
    luma::perception::RknnYolov5Detector wrist_det;
    if (!global_det.init(model_path, {conf_thresh, 0.45f, 2}).ok()) {
        std::cerr << "[ERR] Failed to init global RKNN detector: " << model_path << "\n";
        return 1;
    }
    const bool need_wrist_npu = (mode != "snapshot" && mode != "verify");
    if (need_wrist_npu && !wrist_det.init(model_path, {conf_thresh, 0.45f, 1}).ok()) {
        std::cerr << "[ERR] Failed to init wrist RKNN detector: " << model_path << "\n";
        return 1;
    }
    std::cout << "[NPU] Loaded " << model_path << " (" << global_det.sdkVersion() << ")\n";

    DualCameraMux cams;
    cams.init(global_cam_dev, need_wrist_npu ? wrist_cam_dev : "/dev/null");

    FrameRecorder recorder;
    if (!record_frames_dir.empty()) {
        recorder.init(record_frames_dir, record_label);
    }
    auto withRecPrefix = [&](const std::string& s) -> std::string {
        return record_label.empty() ? s : ("[" + record_label + "] " + s);
    };

    // ------------------------------------------------------------------------
    // Mode: snapshot / verify (zero-motion global multi-frame median capture)
    // ------------------------------------------------------------------------
    if (mode == "snapshot" || mode == "verify") {
        if (!cams.global_available || !cams.ensureGlobal()) {
            std::cerr << "[ERR] Mode '" << mode << "' requires global camera.\n";
            return 1;
        }
        if (mode == "verify" && layout_path.empty()) {
            std::cerr << "[ERR] Mode 'verify' requires --layout <path>.\n";
            return 2;
        }
        const int n_frames = std::max(1, inspect_frames);
        std::map<std::string, std::vector<float>> xs_by_label;
        std::map<std::string, std::vector<float>> ys_by_label;
        cv::Mat last_frame;
        luma::perception::DetectionFrame last_gdf;

        for (int f = 1; f <= n_frames && !g_stop; ++f) {
            cv::Mat gframe;
            if (!readFreshFrame(cams.gcap, gframe, global_rotate, 2)) {
                continue;
            }
            luma::perception::DetectionFrame gdf;
            if (!global_det.detect(gframe, gdf).ok()) {
                continue;
            }
            mergeColorBottleDetectionsGlobal(gframe, bottle_detector, homography,
                                             use_bottom_anchor, pick_cfg.target_labels,
                                             wrist_detector_mode, gdf);
            for (const auto& d : gdf.detections) {
                if (d.confidence < conf_thresh || !labelMatchesList(d.label, pick_cfg.target_labels)) {
                    continue;
                }
                const float u = 0.5f * (d.x1 + d.x2) / static_cast<float>(gdf.image_width);
                const float ay = use_bottom_anchor ? (d.y1 + 0.92f * (d.y2 - d.y1))
                                                   : (0.5f * (d.y1 + d.y2));
                const float v = ay / static_cast<float>(gdf.image_height);
                const auto xy = homography.mapNormalizedToDesk(u, v);
                if (xy.has_value()) {
                    xs_by_label[d.label].push_back(xy->x);
                    ys_by_label[d.label].push_back(xy->y);
                }
            }
            last_frame = std::move(gframe);
            last_gdf = std::move(gdf);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        if (mode == "snapshot") {
            luma::skills::DeskLayoutSnapshot snap{};
            if (pick_cfg.staging_slot.has_value()) {
                snap.staging_slot = pick_cfg.staging_slot;
            } else {
                snap.staging_slot = luma::skills::DropZoneSlot{
                    "staging", "", 225.0f, 85.0f, pick_cfg.drop_slots[0].place_z_mm, slot_radius_mm};
            }
            for (const auto& kv : xs_by_label) {
                const std::string& lbl = kv.first;
                const float mx = medianFloat(kv.second);
                const float my = medianFloat(ys_by_label[lbl]);
                luma::skills::DropZoneSlot slot{};
                slot.name = "init_" + lbl;
                slot.preferred_label = lbl;
                slot.x_mm = mx;
                slot.y_mm = my;
                slot.place_z_mm = pick_cfg.drop_slots[0].place_z_mm;
                slot.exclusion_radius_mm = slot_radius_mm;
                snap.slots.push_back(slot);
                std::cout << "[SNAPSHOT] " << lbl << " samples=" << kv.second.size()
                          << " median=(" << std::fixed << std::setprecision(1) << mx << ", " << my
                          << " mm) place_z=" << slot.place_z_mm << "mm\n";
            }
            if (snap.slots.empty()) {
                std::cerr << "[ERR] No matching bottles detected for snapshot!\n";
                return 1;
            }
            const auto sst = luma::skills::saveDeskLayoutToFile(save_snapshot_path, snap);
            if (!sst.ok()) {
                std::cerr << "[ERR] " << sst.message << "\n";
                return 1;
            }
            std::cout << "[SNAPSHOT] Saved " << snap.slots.size() << " slot(s) to "
                      << save_snapshot_path << "\n";
            if (!last_frame.empty()) {
                const std::string out_img =
                    snap_global_path.empty() ? "/tmp/pick_snapshot.jpg" : snap_global_path;
                drawDetectionsOverlay(last_frame, last_gdf, &homography, &snap.slots,
                                      withRecPrefix("LUMA DESK SNAPSHOT [GLOBAL]"),
                                      use_bottom_anchor);
                cv::imwrite(out_img, last_frame);
                recorder.writeFrame(last_frame, 18);
                std::cout << "[SNAP] Saved " << out_img << "\n";
            }
            return 0;
        }

        // mode == "verify"
        bool all_ok = true;
        std::ostringstream summary_line;
        for (const auto& slot : pick_cfg.drop_slots) {
            const auto it = xs_by_label.find(slot.preferred_label);
            if (it == xs_by_label.end() || it->second.empty()) {
                std::cerr << "[VERIFY] FAIL slot=" << slot.name << " label=" << slot.preferred_label
                          << " expected=(" << slot.x_mm << "," << slot.y_mm
                          << ") -> NOT DETECTED\n";
                all_ok = false;
                continue;
            }
            const float mx = medianFloat(it->second);
            const float my = medianFloat(ys_by_label[slot.preferred_label]);
            const float err = std::hypot(mx - slot.x_mm, my - slot.y_mm);
            const bool pass = (err <= verify_tol_mm);
            if (!pass) {
                all_ok = false;
            }
            summary_line << " " << slot.preferred_label << "=" << std::fixed << std::setprecision(1)
                         << err << "mm";
            std::cout << "[VERIFY] " << (pass ? "PASS" : "FAIL") << " slot=" << slot.name
                      << " label=" << slot.preferred_label << " actual=(" << std::fixed
                      << std::setprecision(1) << mx << "," << my << ") expected=(" << slot.x_mm
                      << "," << slot.y_mm << ") err=" << err << "mm tol=" << verify_tol_mm
                      << "mm\n";
        }
        if (!last_frame.empty()) {
            const std::string out_img =
                snap_global_path.empty() ? "/tmp/pick_verify.jpg" : snap_global_path;
            drawDetectionsOverlay(
                last_frame, last_gdf, &homography, &pick_cfg.drop_slots,
                withRecPrefix(std::string("VERIFY: ") + (all_ok ? "PASS" : "FAIL") +
                              summary_line.str()),
                use_bottom_anchor);
            cv::imwrite(out_img, last_frame);
            recorder.writeFrame(last_frame, 20);
            std::cout << "[SNAP] Saved " << out_img << "\n";
        }
        return all_ok ? 0 : 1;
    }

    // Optional NexArm connection
    std::unique_ptr<luma::hal::PosixSerialTransport> serial;
    std::unique_ptr<luma::execution::NexArmDriver> arm;
    luma::core::ArmStateMsg arm_state{};
    bool arm_connected = false;

    if (!no_arm) {
        serial = std::make_unique<luma::hal::PosixSerialTransport>(serial_dev, serial_baud);
        arm = std::make_unique<luma::execution::NexArmDriver>(*serial, guard);
        if (connectArmWithRetry(*arm, arm_state)) {
            arm_connected = true;
            printPose("[ARM] Initial pose:", arm_state.gripper_pose, 0);
            std::cout << "[ARM] Servos:";
            for (int i = 0; i < 6; ++i) {
                std::cout << " ID" << (i + 1) << "=" << arm_state.servo_pulses[i];
            }
            std::cout << "\n";
        } else {
            std::cerr << "[WARN] NexArm not responding on " << serial_dev << "\n";
            if (mode == "execute") {
                std::cerr << "[ERR] Execute mode requires live NexArm connection.\n";
                return 1;
            }
        }
    }

    // ------------------------------------------------------------------------
    // Mode: inspect (zero motion)
    // ------------------------------------------------------------------------
    if (mode == "inspect") {
        const int n_frames = std::max(1, inspect_frames);
        if (cams.global_available && cams.ensureGlobal()) {
            for (int f = 1; f <= n_frames && !g_stop; ++f) {
                cv::Mat gframe;
                if (readFreshFrame(cams.gcap, gframe, global_rotate, 2)) {
                    luma::perception::DetectionFrame gdf;
                    if (global_det.detect(gframe, gdf).ok()) {
                        mergeColorBottleDetectionsGlobal(gframe, bottle_detector, homography,
                                                         use_bottom_anchor, pick_cfg.target_labels,
                                                         wrist_detector_mode, gdf);
                        std::cout << "[GLOBAL #" << f << "] npu=" << std::fixed
                                  << std::setprecision(1) << gdf.timing.npu_ms
                                  << "ms dets=" << gdf.detections.size() << "\n";
                        for (const auto& d : gdf.detections) {
                            const float u = 0.5f * (d.x1 + d.x2) / static_cast<float>(gdf.image_width);
                            const float ay = use_bottom_anchor ? (d.y1 + 0.92f * (d.y2 - d.y1))
                                                               : (0.5f * (d.y1 + d.y2));
                            const float v = ay / static_cast<float>(gdf.image_height);
                            std::cout << "   - " << d.label << " conf=" << std::setprecision(2)
                                      << d.confidence << " uv=(" << std::setprecision(3) << u
                                      << "," << v << ")";
                            if (homography.isValid()) {
                                const auto xy = homography.mapNormalizedToDesk(u, v);
                                if (xy.has_value()) {
                                    std::cout << " desk=(" << std::setprecision(1) << xy->x << ","
                                              << xy->y << "mm)";
                                }
                            }
                            std::cout << "\n";
                        }
                        if (f == n_frames) {
                            const std::string out_img =
                                snap_global_path.empty() ? "/tmp/pick_global.jpg" : snap_global_path;
                            cv::Mat vis = gframe.clone();
                            drawDetectionsOverlay(vis, gdf, &homography, &pick_cfg.drop_slots,
                                                  "LUMA PICK INSPECT [GLOBAL]", use_bottom_anchor);
                            cv::imwrite(out_img, vis);
                            std::cout << "[SNAP] Saved " << out_img << "\n";
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        if (cams.wrist_available && cams.ensureWrist()) {
            for (int f = 1; f <= n_frames && !g_stop; ++f) {
                cv::Mat wframe;
                if (readFreshFrame(cams.wcap, wframe, wrist_rotate, 2)) {
                    luma::perception::DetectionFrame wdf;
                    if (wrist_det.detect(wframe, wdf).ok()) {
                        wdf.detections = filterGripperMask(wdf.detections, wdf.image_height,
                                                           gripper_mask);
                        std::cout << "[WRIST  #" << f << "] npu=" << std::fixed
                                  << std::setprecision(1) << wdf.timing.npu_ms
                                  << "ms dets=" << wdf.detections.size() << "\n";
                        for (const auto& d : wdf.detections) {
                            const float dx = ((d.x1 + d.x2) / static_cast<float>(wdf.image_width)) - 1.0f;
                            const float dy = ((d.y1 + d.y2) / static_cast<float>(wdf.image_height)) - 1.0f;
                            std::cout << "   - " << d.label << " conf=" << std::setprecision(2)
                                      << d.confidence << " dnorm=(" << std::setprecision(3) << dx
                                      << "," << dy << ")\n";
                        }
                        if (f == n_frames) {
                            cv::Mat vis = wframe.clone();
                            drawDetectionsOverlay(vis, wdf, nullptr, nullptr,
                                                  "LUMA PICK INSPECT [WRIST]");
                            cv::imwrite("/tmp/pick_wrist.jpg", vis);
                            std::cout << "[SNAP] Saved /tmp/pick_wrist.jpg\n";
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
        }
        return 0;
    }

    // ------------------------------------------------------------------------
    // Mode: dry-run / execute (driven by PickPlaceSkill)
    // ------------------------------------------------------------------------
    if (!cams.global_available || !cams.wrist_available) {
        std::cerr << "[ERR] Mode '" << mode << "' requires both global and wrist cameras.\n";
        return 1;
    }

    std::unique_ptr<luma::perception::MjpegStreamServer> mjpeg;
    if (mjpeg_port > 0) {
        mjpeg = std::make_unique<luma::perception::MjpegStreamServer>();
        if (mjpeg->start(static_cast<uint16_t>(mjpeg_port))) {
            std::cout << "[HUD] MJPEG stream listening on :" << mjpeg_port << "\n";
        }
    }

    luma::skills::PickPlaceSkill skill(guard, homography, pick_cfg);
    if (arm_connected) {
        skill.setCurrentPose(arm_state.gripper_pose);
    }

    const bool is_exec = (mode == "execute" && execute_flag);
    const auto t_start = luma::core::steadyNowMs();
    uint32_t wrist_seq = 1;

    auto dispatchOutput = [&](luma::skills::SkillStepOutput initial_out) -> bool {
        std::vector<luma::skills::SkillStepOutput> worklist;
        worklist.push_back(std::move(initial_out));

        while (!worklist.empty() && !g_stop) {
            auto cur_out = std::move(worklist.back());
            worklist.pop_back();

            for (const auto& ev : cur_out.domain_events) {
                std::cout << "[EVENT] " << ev.source_skill << ": " << ev.detail << "\n";
            }

            for (const auto& cmd : cur_out.cmds) {
                if (cmd.action == luma::core::SkillAction::kSpeakText) {
                    std::cout << "[TTS] " << cmd.tts_text << "\n";
                    continue;
                }
                if (cmd.action == luma::core::SkillAction::kStop) {
                    std::cout << "[CMD] kStop (state=" << skill.stateName() << ")\n";
                    continue;
                }
                if (cmd.action == luma::core::SkillAction::kMovePose ||
                    cmd.action == luma::core::SkillAction::kHome) {
                    const luma::core::ArmPose pose =
                        (cmd.action == luma::core::SkillAction::kHome) ? pick_cfg.scan_pose
                                                                       : cmd.target_pose;
                    const uint16_t dur =
                        (cmd.action == luma::core::SkillAction::kHome) ? pick_cfg.scan_duration_ms
                                                                       : cmd.duration_ms;

                    const std::string tag =
                        std::string(is_exec ? "[EXEC " : "[DRY  ") + skill.stateName() + "]";
                    printPose(tag, pose, dur);

                    if (is_exec && step_pause &&
                        skill.pickState() != luma::skills::PickPlaceState::kAligningWrist) {
                        std::cout << "  >> Press Enter to execute, or 'q'+Enter to abort: "
                                  << std::flush;
                        std::string ans;
                        if (!std::getline(std::cin, ans) || ans == "q") {
                            std::cout << "[ABORT] Operator cancelled step.\n";
                            return false;
                        }
                    }

                    luma::core::SkillCmdAckMsg ack{};
                    ack.cmd_seq = cmd.cmd_seq;
                    if (is_exec) {
                        // Avoid USB 2.0 hub contention between global UVC (1.4.2) and CH340 1Mbps
                        // NexArm serial (1.4.1) during motion commands.
                        if (cams.gcap.isOpened()) {
                            cams.gcap.release();
                            std::this_thread::sleep_for(std::chrono::milliseconds(40));
                        }
                        auto sendAndVerify = [&](luma::core::ArmStateMsg& out_st,
                                                 float& out_dz,
                                                 float& out_dp) -> luma::core::Status {
                            const auto mst = arm->moveToPose(pose, dur);
                            if (!mst.ok()) {
                                return mst;
                            }
                            const int64_t wait_total_ms = static_cast<int64_t>(dur) + 300;
                            const auto wait_end = luma::core::steadyNowMs() + wait_total_ms;
                            if (recorder.enabled() &&
                                skill.pickState() != luma::skills::PickPlaceState::kAligningWrist &&
                                wait_total_ms >= 500) {
                                // Let the 20-byte UART frame finish TX, then record live overhead
                                // arm motion at ~12 FPS and release gcap before 0x0B readback.
                                std::this_thread::sleep_for(std::chrono::milliseconds(30));
                                if (cams.ensureGlobal(true)) {
                                    std::ostringstream bss;
                                    bss << skill.stateName();
                                    const std::string albl = skill.activeTargetLabel();
                                    if (!albl.empty()) {
                                        bss << " (" << albl << ")";
                                    }
                                    bss << " -> (" << std::fixed << std::setprecision(0)
                                        << pose.x_mm << "," << pose.y_mm << "," << pose.z_mm
                                        << ") Claw=" << pose.claw_deg;
                                    const std::string banner = withRecPrefix(bss.str());
                                    const luma::perception::DetectionFrame empty_df{};
                                    while (!g_stop && (wait_end - luma::core::steadyNowMs()) > 95) {
                                        const auto f_t0 = luma::core::steadyNowMs();
                                        cv::Mat mframe;
                                        if (readFreshFrame(cams.gcap, mframe, global_rotate, 0)) {
                                            drawDetectionsOverlay(mframe, empty_df, &homography,
                                                                  &pick_cfg.drop_slots, banner,
                                                                  use_bottom_anchor);
                                            recorder.writeFrame(mframe);
                                        }
                                        const auto spent = luma::core::steadyNowMs() - f_t0;
                                        const auto rem = wait_end - luma::core::steadyNowMs() - 95;
                                        const int64_t slp = std::min<int64_t>(
                                            std::max<int64_t>(0, 80 - spent),
                                            std::max<int64_t>(0, rem));
                                        if (slp > 5) {
                                            std::this_thread::sleep_for(
                                                std::chrono::milliseconds(slp));
                                        }
                                    }
                                    cams.gcap.release();
                                    std::this_thread::sleep_for(std::chrono::milliseconds(35));
                                }
                            }
                            const int64_t remain_ms = wait_end - luma::core::steadyNowMs();
                            if (remain_ms > 0) {
                                std::this_thread::sleep_for(std::chrono::milliseconds(remain_ms));
                            }
                            (void)arm->getCurrentState(out_st, 500);
                            std::this_thread::sleep_for(std::chrono::milliseconds(60));
                            if (arm->getCurrentState(out_st, 600).ok()) {
                                out_dz = std::fabs(out_st.gripper_pose.z_mm - pose.z_mm);
                                out_dp = std::fabs(out_st.gripper_pose.pitch_deg - pose.pitch_deg);
                            } else {
                                out_dz = 0.0f;
                                out_dp = 0.0f;
                            }
                            return luma::core::Status::Ok();
                        };

                        luma::core::ArmStateMsg actual_st{};
                        float dz = 0.0f;
                        float dp = 0.0f;
                        auto mst = sendAndVerify(actual_st, dz, dp);
                        if (mst.ok() && (dz > 50.0f || dp > 22.0f)) {
                            std::cerr << "[WARN] Pose mismatch after move (|dZ|=" << dz
                                      << "mm, |dPitch|=" << dp
                                      << "deg), retrying command once...\n";
                            std::this_thread::sleep_for(std::chrono::milliseconds(80));
                            mst = sendAndVerify(actual_st, dz, dp);
                        }
                        if (!mst.ok()) {
                            std::cerr << "[ERR] moveToPose rejected: " << mst.message << "\n";
                            ack.result = mst.code;
                            ack.state = luma::core::CmdAckState::kRejected;
                        } else if (dz > 85.0f || dp > 28.0f) {
                            printPose("[FAULT ACTUAL]", actual_st.gripper_pose, 0);
                            std::cerr << "[FAULT] Severe sag/stall detected"
                                      << " (|dZ|=" << dz << "mm, |dPitch|=" << dp
                                      << "deg)! Aborting to protect desk.\n";
                            ack.result = luma::core::ErrorCode::kHardwareFault;
                            ack.state = luma::core::CmdAckState::kRejected;
                        } else {
                            printPose("[EXEC ACTUAL]", actual_st.gripper_pose, 0);
                            skill.syncArmPose(actual_st.gripper_pose);
                            ack.result = luma::core::ErrorCode::kOk;
                            ack.state = luma::core::CmdAckState::kCompleted;
                        }
                    } else {
                        std::this_thread::sleep_for(std::chrono::milliseconds(80));
                        ack.result = luma::core::ErrorCode::kOk;
                        ack.state = luma::core::CmdAckState::kCompleted;
                    }
                    ack.timestamp_ms = luma::core::steadyNowMs();

                    auto follow_out = skill.onCmdAck(ack);
                    if (!follow_out.cmds.empty() || !follow_out.domain_events.empty()) {
                        worklist.push_back(std::move(follow_out));
                    }
                }
            }
        }
        return true;
    };

    std::cout << "[START] Starting PickPlaceSkill in " << (is_exec ? "EXECUTE" : "DRY-RUN")
              << " mode (targets=" << target_csv << ", min_lamp_z=" << pick_cfg.min_lamp_safe_z_mm
              << "mm)\n";
    if (!dispatchOutput(skill.startSession(luma::core::steadyNowMs()))) {
        return 0;
    }

    while (!g_stop && skill.isActive() &&
           (luma::core::steadyNowMs() - t_start) < static_cast<int64_t>(duration_sec) * 1000) {
        const auto now_ms = luma::core::steadyNowMs();
        const auto st = skill.pickState();

        if (st == luma::skills::PickPlaceState::kScanningGlobal ||
            st == luma::skills::PickPlaceState::kVerifyingPlace) {
            cv::Mat gframe;
            if (cams.ensureGlobal() && readFreshFrame(cams.gcap, gframe, global_rotate, 2)) {
                luma::perception::DetectionFrame gdf;
                if (global_det.detect(gframe, gdf).ok()) {
                    mergeColorBottleDetectionsGlobal(gframe, bottle_detector, homography,
                                                     use_bottom_anchor, pick_cfg.target_labels,
                                                     wrist_detector_mode, gdf);
                    if (mjpeg != nullptr || recorder.enabled()) {
                        cv::Mat vis = gframe.clone();
                        drawDetectionsOverlay(vis, gdf, &homography, &pick_cfg.drop_slots,
                                              withRecPrefix(std::string("PICK ") + skill.stateName()),
                                              use_bottom_anchor);
                        if (mjpeg != nullptr) {
                            mjpeg->updateFrame(vis);
                        }
                        recorder.writeFrame(vis, 3);
                    }
                    if (!dispatchOutput(skill.onGlobalDetections(
                            toGlobalTargetDets(gdf, use_bottom_anchor), now_ms))) {
                        break;
                    }
                }
            }
        } else if (st == luma::skills::PickPlaceState::kAligningWrist) {
            cv::Mat wframe;
            if (cams.ensureWrist() && readFreshFrame(cams.wcap, wframe, wrist_rotate, 2)) {
                luma::perception::DetectionFrame wdf;
                wdf.image_width = wframe.cols;
                wdf.image_height = wframe.rows;
                bool ok = true;
                if (wrist_detector_mode != "orange" && wrist_detector_mode != "color") {
                    ok = wrist_det.detect(wframe, wdf).ok();
                }
                if (ok) {
                    const auto raw_yolo = wdf.detections;
                    wdf.detections = filterGripperMask(wdf.detections, wdf.image_height,
                                                       gripper_mask);
                    const std::string active_lbl = skill.activeTargetLabel();
                    const std::vector<std::string> wrist_targets =
                        active_lbl.empty() ? pick_cfg.target_labels
                                           : std::vector<std::string>{active_lbl};
                    luma::core::BookOffsetMsg offset{};
                    // Prefer color-locked wrist detector for specific bottle colors (orange/blue).
                    if (wrist_detector_mode != "yolo") {
                        const auto color_det = bottle_detector.detectWrist(
                            wframe, gripper_mask, raw_yolo, active_lbl);
                        if (color_det.has_value()) {
                            wdf.detections.push_back(*color_det);
                            offset = buildMultiLabelWristOffset(
                                {*color_det}, wdf.image_width, wdf.image_height, now_ms,
                                wrist_seq++, {color_det->label});
                        }
                    }
                    if (offset.valid == 0 && wrist_detector_mode != "orange" &&
                        wrist_detector_mode != "color") {
                        offset = buildMultiLabelWristOffset(
                            wdf.detections, wdf.image_width, wdf.image_height, now_ms, wrist_seq++,
                            wrist_targets);
                    }
                    if (offset.valid != 0) {
                        std::cout << "[IBVS " << (active_lbl.empty() ? "any" : active_lbl)
                                  << "] dx=" << std::fixed << std::setprecision(3)
                                  << offset.dx_norm << " dy=" << offset.dy_norm
                                  << " target=(" << pick_cfg.align_target_dx_norm << ","
                                  << pick_cfg.align_target_dy_norm << ") conf="
                                  << std::setprecision(2) << offset.confidence << "\n";
                    }
                    cv::Mat vis = wframe.clone();
                    drawDetectionsOverlay(
                        vis, wdf, nullptr, nullptr,
                        withRecPrefix(std::string("WRIST IBVS ") + active_lbl));
                    cv::imwrite("/tmp/pick_exec_wrist.jpg", vis);
                    if (!active_lbl.empty()) {
                        cv::imwrite("/tmp/pick_exec_wrist_" + active_lbl + ".jpg", vis);
                    }
                    if (mjpeg != nullptr) {
                        mjpeg->updateFrame(vis);
                    }
                    recorder.writeFrame(vis, 2);
                    if (!dispatchOutput(skill.onWristTargetOffset(offset))) {
                        break;
                    }
                }
            }
        }

        if (!dispatchOutput(skill.onTick(luma::core::steadyNowMs()))) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
    }

    if (is_exec && park_on_exit && arm_connected && arm != nullptr) {
        if (cams.gcap.isOpened()) {
            cams.gcap.release();
        }
        if (cams.wcap.isOpened()) {
            cams.wcap.release();
        }
        safeParkArmOnExit(*arm, guard, skill.isHoldingObject(), pick_cfg.scan_pose);
    }

    std::cout << "[SUMMARY] state=" << skill.stateName()
              << " tidied=" << skill.stats().objects_tidied
              << " staging=" << skill.stats().staging_moves
              << " align_steps=" << skill.stats().align_steps_sent
              << " retries=" << skill.stats().pick_retries
              << " empty_grasps=" << skill.stats().empty_grasps_detected
              << " slips=" << skill.stats().grasp_slips_detected
              << " toppled_skip=" << skill.stats().toppled_bottles_skipped
              << " verify_ok=" << skill.stats().place_verifications_passed
              << " verify_fail=" << skill.stats().place_verifications_failed
              << " skipped=" << skill.stats().targets_skipped
              << " safety_rejects=" << skill.stats().safety_rejects
              << " rec_frames=" << recorder.written << "\n";
    return 0;
}
