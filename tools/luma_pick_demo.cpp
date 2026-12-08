#include "luma/algo/homography_mapper.hpp"
#include "luma/core/types.hpp"
#include "luma/execution/nexarm_driver.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/perception/mjpeg_stream_server.hpp"
#include "luma/perception/rknn_yolov5_detector.hpp"
#include "luma/perception/vision_types.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/pick_place_skill.hpp"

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

    bool ensureGlobal() {
        if (!global_available) {
            return false;
        }
        if (gcap.isOpened()) {
            return true;
        }
        if (exclusive_mux && wcap.isOpened()) {
            wcap.release();
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
        }
        std::string backend;
        bool is_gst = false;
        if (!openCamera(gcap, global_dev, 1280, 720, backend, is_gst)) {
            return false;
        }
        if (is_gst) {
            warmupCameraFrames(gcap, 25, 1500);
        } else {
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

std::optional<luma::perception::Detection> detectOrangeBottleWrist(
    const cv::Mat& bgr,
    float gripper_mask_ratio,
    const std::vector<luma::perception::Detection>& yolo_dets) {
    if (bgr.empty() || bgr.cols <= 0 || bgr.rows <= 0) {
        return std::nullopt;
    }
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask;
    // Calibrated on RK3588 wrist camera for the well-lit orange spray bottle on white desk.
    // V>=138 rejects darker wooden floor visible past the desk edge.
    cv::inRange(hsv, cv::Scalar(6, 52, 138), cv::Scalar(24, 195, 255), mask);

    const int y_cut = std::max(0, std::min(bgr.rows,
        static_cast<int>(static_cast<float>(bgr.rows) * gripper_mask_ratio)));
    if (y_cut < bgr.rows) {
        mask(cv::Rect(0, y_cut, bgr.cols, bgr.rows - y_cut)).setTo(0);
    }
    // Suppress any YOLO-detected person/hand region so nearby skin does not hijack IBVS.
    for (const auto& d : yolo_dets) {
        if (d.label == "person" && d.confidence >= 0.25f) {
            const int x1 = std::max(0, std::min(bgr.cols, static_cast<int>(d.x1)));
            const int y1 = std::max(0, std::min(bgr.rows, static_cast<int>(d.y1)));
            const int x2 = std::max(x1, std::min(bgr.cols, static_cast<int>(d.x2)));
            const int y2 = std::max(y1, std::min(bgr.rows, static_cast<int>(d.y2)));
            if (x2 > x1 && y2 > y1) {
                mask(cv::Rect(x1, y1, x2 - x1, y2 - y1)).setTo(0);
            }
        }
    }

    const cv::Mat k_open = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    const cv::Mat k_close = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(11, 11));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, k_open);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, k_close);

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int n_comp = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
    int best_idx = -1;
    double best_score = 0.0;
    const double ref_cx = 0.5 * static_cast<double>(bgr.cols);
    const double ref_cy = 0.4 * static_cast<double>(bgr.rows);
    for (int i = 1; i < n_comp; ++i) {
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        const int bx = stats.at<int>(i, cv::CC_STAT_LEFT);
        const int bw = stats.at<int>(i, cv::CC_STAT_WIDTH);
        const int bh = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        if (area < 1200 || bw < 20 || bh < 20) {
            continue;
        }
        // Reject tall background strips hugging the far-left edge (wooden floor beyond desk).
        if (bx <= 4 && bh > static_cast<int>(0.45 * static_cast<double>(bgr.rows)) &&
            bw < static_cast<int>(0.35 * static_cast<double>(bgr.cols))) {
            continue;
        }
        const float aspect = static_cast<float>(bw) / static_cast<float>(bh);
        if (aspect < 0.35f || aspect > 2.8f) {
            continue;
        }
        const double cx = centroids.at<double>(i, 0);
        const double cy = centroids.at<double>(i, 1);
        const double dist_norm =
            std::hypot((cx - ref_cx) / static_cast<double>(bgr.cols),
                       (cy - ref_cy) / static_cast<double>(bgr.rows));
        const double score = static_cast<double>(area) / (1.0 + 3.0 * dist_norm);
        if (score > best_score) {
            best_score = score;
            best_idx = i;
        }
    }
    if (best_idx < 0) {
        return std::nullopt;
    }

    luma::perception::Detection det{};
    det.class_id = 39;  // COCO bottle
    det.label = "bottle";
    det.confidence = 0.85f;
    det.x1 = static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_LEFT));
    det.y1 = static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_TOP));
    det.x2 = det.x1 + static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_WIDTH));
    det.y2 = det.y1 + static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_HEIGHT));
    return det;
}

std::optional<luma::perception::Detection> detectOrangeBottleGlobal(
    const cv::Mat& bgr,
    const luma::algo::HomographyMapper& homography,
    const std::vector<luma::perception::Detection>& yolo_dets,
    bool use_bottom_anchor) {
    if (bgr.empty() || bgr.cols <= 0 || bgr.rows <= 0 || !homography.isValid()) {
        return std::nullopt;
    }
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);
    cv::Mat mask;
    // Calibrated on /dev/video83 for the orange spray bottle body against white desk.
    cv::inRange(hsv, cv::Scalar(7, 45, 130), cv::Scalar(23, 195, 255), mask);

    // Mask out YOLO-detected persons so hands/arms on the desk cannot trigger false bottles.
    for (const auto& d : yolo_dets) {
        if (d.label == "person" && d.confidence >= 0.25f) {
            const int x1 = std::max(0, std::min(bgr.cols, static_cast<int>(d.x1)));
            const int y1 = std::max(0, std::min(bgr.rows, static_cast<int>(d.y1)));
            const int x2 = std::max(x1, std::min(bgr.cols, static_cast<int>(d.x2)));
            const int y2 = std::max(y1, std::min(bgr.rows, static_cast<int>(d.y2)));
            if (x2 > x1 && y2 > y1) {
                mask(cv::Rect(x1, y1, x2 - x1, y2 - y1)).setTo(0);
            }
        }
    }

    const cv::Mat k_open = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    const cv::Mat k_close = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(11, 11));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, k_open);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, k_close);

    cv::Mat labels;
    cv::Mat stats;
    cv::Mat centroids;
    const int n_comp = cv::connectedComponentsWithStats(mask, labels, stats, centroids, 8, CV_32S);
    const float inv_w = 1.0f / static_cast<float>(bgr.cols);
    const float inv_h = 1.0f / static_cast<float>(bgr.rows);

    int best_idx = -1;
    int best_area = 0;
    for (int i = 1; i < n_comp; ++i) {
        const int area = stats.at<int>(i, cv::CC_STAT_AREA);
        const int bx = stats.at<int>(i, cv::CC_STAT_LEFT);
        const int by = stats.at<int>(i, cv::CC_STAT_TOP);
        const int bw = stats.at<int>(i, cv::CC_STAT_WIDTH);
        const int bh = stats.at<int>(i, cv::CC_STAT_HEIGHT);
        if (area < 500 || bw < 20 || bh < 20 || bw > 260 || bh > 260) {
            continue;
        }
        const float u = (static_cast<float>(bx) + 0.5f * static_cast<float>(bw)) * inv_w;
        const float ay = use_bottom_anchor
                             ? (static_cast<float>(by) + 0.92f * static_cast<float>(bh))
                             : (static_cast<float>(by) + 0.5f * static_cast<float>(bh));
        const float v = ay * inv_h;
        const auto xy = homography.mapNormalizedToDesk(u, v);
        if (!xy.has_value()) {
            continue;
        }
        // Only accept orange blobs physically inside the arm's reachable white desk workspace.
        if (xy->x < 120.0f || xy->x > 365.0f || xy->y < -140.0f || xy->y > 140.0f) {
            continue;
        }
        if (area > best_area) {
            best_area = area;
            best_idx = i;
        }
    }
    if (best_idx < 0) {
        return std::nullopt;
    }

    luma::perception::Detection det{};
    det.class_id = 39;
    det.label = "bottle";
    det.confidence = 0.80f;
    det.x1 = static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_LEFT));
    det.y1 = static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_TOP));
    det.x2 = det.x1 + static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_WIDTH));
    det.y2 = det.y1 + static_cast<float>(stats.at<int>(best_idx, cv::CC_STAT_HEIGHT));
    return det;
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
        const float ay = use_bottom_anchor ? (d.y1 + 0.92f * (d.y2 - d.y1)) : (0.5f * (d.y1 + d.y2));
        g.v_norm = ay * inv_h;
        g.confidence = d.confidence;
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
        << "  --mode calibrate    4-point global-eye Homography calibration\n"
        << "  --mode dry-run      Full PickPlaceSkill simulation on live cameras (zero arm motion)\n"
        << "  --mode execute      Real hardware execution (MUST also pass --execute)\n"
        << "  --mode goto         Single SafetyGuard-checked move (requires --pose & --execute)\n"
        << "Options:\n"
        << "  --pose <csv>        Target pose for goto: \"x,y,z,pitch,roll,claw,dur_ms\"\n"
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
    std::signal(SIGINT, onSigInt);
    std::signal(SIGTERM, onSigInt);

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
    std::string batch_points;
    std::string goto_pose_spec;
    std::string target_csv = "bottle";
    std::string wrist_detector_mode = "auto";
    bool use_bottom_anchor = true;
    bool custom_drop_slot = false;
    float conf_thresh = 0.25f;
    float gripper_mask = 0.78f;
    int inspect_frames = 5;
    int duration_sec = 60;
    int mjpeg_port = 0;

    luma::skills::PickPlaceConfig pick_cfg{};
    pick_cfg.target_labels = {"bottle"};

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
        } else if (arg == "--execute") {
            execute_flag = true;
        } else if (arg == "--step-pause") {
            step_pause = true;
        } else if (arg == "--homography") {
            homography_path = needVal("--homography");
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
    if (custom_drop_slot && pick_cfg.max_objects_per_session == 1 &&
        pick_cfg.drop_slots.size() > 1) {
        pick_cfg.drop_slots.resize(1);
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
    luma::perception::RknnYolov5Detector global_det;
    luma::perception::RknnYolov5Detector wrist_det;
    if (!global_det.init(model_path, {conf_thresh, 0.45f, 2}).ok()) {
        std::cerr << "[ERR] Failed to init global RKNN detector: " << model_path << "\n";
        return 1;
    }
    if (!wrist_det.init(model_path, {conf_thresh, 0.45f, 1}).ok()) {
        std::cerr << "[ERR] Failed to init wrist RKNN detector: " << model_path << "\n";
        return 1;
    }
    std::cout << "[NPU] Loaded " << model_path << " (" << global_det.sdkVersion() << ")\n";

    DualCameraMux cams;
    cams.init(global_cam_dev, wrist_cam_dev);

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
                        if (wrist_detector_mode == "auto" || wrist_detector_mode == "orange") {
                            bool has_reachable_target = false;
                            for (const auto& d : gdf.detections) {
                                if (!labelMatchesList(d.label, pick_cfg.target_labels)) {
                                    continue;
                                }
                                const float u = 0.5f * (d.x1 + d.x2) / static_cast<float>(gdf.image_width);
                                const float ay = use_bottom_anchor
                                                     ? (d.y1 + 0.92f * (d.y2 - d.y1))
                                                     : (0.5f * (d.y1 + d.y2));
                                const auto xy = homography.mapNormalizedToDesk(
                                    u, ay / static_cast<float>(gdf.image_height));
                                if (xy.has_value() && xy->x >= 120.0f && xy->x <= 365.0f &&
                                    xy->y >= -140.0f && xy->y <= 140.0f) {
                                    has_reachable_target = true;
                                    break;
                                }
                            }
                            if (!has_reachable_target) {
                                const auto orange_g = detectOrangeBottleGlobal(
                                    gframe, homography, gdf.detections, use_bottom_anchor);
                                if (orange_g.has_value()) {
                                    gdf.detections.push_back(*orange_g);
                                }
                            }
                        }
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
                            cv::Mat vis = gframe.clone();
                            drawDetectionsOverlay(vis, gdf, &homography, &pick_cfg.drop_slots,
                                                  "LUMA PICK INSPECT [GLOBAL]", use_bottom_anchor);
                            cv::imwrite("/tmp/pick_global.jpg", vis);
                            std::cout << "[SNAP] Saved /tmp/pick_global.jpg\n";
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
                            std::this_thread::sleep_for(
                                std::chrono::milliseconds(static_cast<int>(dur) + 300));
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

        if (st == luma::skills::PickPlaceState::kScanningGlobal) {
            cv::Mat gframe;
            if (cams.ensureGlobal() && readFreshFrame(cams.gcap, gframe, global_rotate, 2)) {
                luma::perception::DetectionFrame gdf;
                if (global_det.detect(gframe, gdf).ok()) {
                    if (wrist_detector_mode == "auto" || wrist_detector_mode == "orange") {
                        bool has_reachable_target = false;
                        for (const auto& d : gdf.detections) {
                            if (d.confidence < conf_thresh ||
                                !labelMatchesList(d.label, pick_cfg.target_labels)) {
                                continue;
                            }
                            const float u =
                                0.5f * (d.x1 + d.x2) / static_cast<float>(gdf.image_width);
                            const float ay = use_bottom_anchor ? (d.y1 + 0.92f * (d.y2 - d.y1))
                                                               : (0.5f * (d.y1 + d.y2));
                            const auto xy = homography.mapNormalizedToDesk(
                                u, ay / static_cast<float>(gdf.image_height));
                            if (xy.has_value() && xy->x >= 120.0f && xy->x <= 365.0f &&
                                xy->y >= -140.0f && xy->y <= 140.0f) {
                                has_reachable_target = true;
                                break;
                            }
                        }
                        if (!has_reachable_target) {
                            const auto orange_g = detectOrangeBottleGlobal(
                                gframe, homography, gdf.detections, use_bottom_anchor);
                            if (orange_g.has_value()) {
                                gdf.detections.push_back(*orange_g);
                            }
                        }
                    }
                    if (mjpeg != nullptr) {
                        cv::Mat vis = gframe.clone();
                        drawDetectionsOverlay(vis, gdf, &homography, &pick_cfg.drop_slots,
                                              std::string("PICK ") + skill.stateName(),
                                              use_bottom_anchor);
                        mjpeg->updateFrame(vis);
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
                if (wrist_detector_mode != "orange") {
                    ok = wrist_det.detect(wframe, wdf).ok();
                }
                if (ok) {
                    const auto raw_yolo = wdf.detections;
                    wdf.detections = filterGripperMask(wdf.detections, wdf.image_height,
                                                       gripper_mask);
                    auto offset = buildMultiLabelWristOffset(
                        wdf.detections, wdf.image_width, wdf.image_height, now_ms, wrist_seq++,
                        pick_cfg.target_labels);
                    if (offset.valid == 0 &&
                        (wrist_detector_mode == "orange" || wrist_detector_mode == "auto")) {
                        const auto orange =
                            detectOrangeBottleWrist(wframe, gripper_mask, raw_yolo);
                        if (orange.has_value()) {
                            wdf.detections.push_back(*orange);
                            offset = buildMultiLabelWristOffset(
                                {*orange}, wdf.image_width, wdf.image_height, now_ms, wrist_seq - 1,
                                {"bottle"});
                        }
                    }
                    if (offset.valid != 0) {
                        std::cout << "[IBVS] dx=" << std::fixed << std::setprecision(3)
                                  << offset.dx_norm << " dy=" << offset.dy_norm
                                  << " target=(" << pick_cfg.align_target_dx_norm << ","
                                  << pick_cfg.align_target_dy_norm << ") conf="
                                  << std::setprecision(2) << offset.confidence << "\n";
                    }
                    cv::Mat vis = wframe.clone();
                    drawDetectionsOverlay(vis, wdf, nullptr, nullptr,
                                          std::string("PICK ") + skill.stateName());
                    cv::imwrite("/tmp/pick_exec_wrist.jpg", vis);
                    if (mjpeg != nullptr) {
                        mjpeg->updateFrame(vis);
                    }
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

    std::cout << "[SUMMARY] state=" << skill.stateName()
              << " tidied=" << skill.stats().objects_tidied
              << " align_steps=" << skill.stats().align_steps_sent
              << " retries=" << skill.stats().pick_retries
              << " skipped=" << skill.stats().targets_skipped
              << " safety_rejects=" << skill.stats().safety_rejects << "\n";
    return 0;
}
