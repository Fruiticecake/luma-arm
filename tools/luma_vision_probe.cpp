#include "luma/core/types.hpp"
#include "luma/perception/rknn_yolov5_detector.hpp"
#include "luma/perception/vision_types.hpp"
#include "luma/safety/night_guard.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/videoio.hpp>

namespace {

void applyRotation(cv::Mat& img, int deg) {
    if (deg == 90) {
        cv::rotate(img, img, cv::ROTATE_90_CLOCKWISE);
    } else if (deg == 180) {
        cv::rotate(img, img, cv::ROTATE_180);
    } else if (deg == 270) {
        cv::rotate(img, img, cv::ROTATE_90_COUNTERCLOCKWISE);
    }
}

int parseCoreMask(const std::string& s) {
    if (s == "0") return 1;
    if (s == "1") return 2;
    if (s == "2") return 4;
    if (s == "01") return 3;
    if (s == "all" || s == "012") return 7;
    return 0;
}

bool readExactBytes(FILE* fp, unsigned char* dst, size_t total_bytes) {
    size_t got = 0;
    while (got < total_bytes) {
        const size_t n = std::fread(dst + got, 1, total_bytes - got, fp);
        if (n == 0) {
            return false;
        }
        got += n;
    }
    return true;
}

void printDetections(const luma::perception::DetectionFrame& frame,
                     const std::string& target_label,
                     uint32_t seq) {
    const auto now_ms = luma::core::steadyNowMs();
    const auto scene = luma::perception::SceneBuilder::buildSceneState(frame.detections, now_ms, 0);
    const auto offset = luma::perception::SceneBuilder::buildTargetOffset(
        frame.detections, frame.image_width, frame.image_height, now_ms, seq, 0, target_label);

    std::cout << "  Detections (" << frame.detections.size() << "):"
              << " has_person=" << static_cast<int>(scene.has_person)
              << " has_book=" << static_cast<int>(scene.has_book)
              << " has_phone=" << static_cast<int>(scene.has_phone) << "\n";
    for (const auto& d : frame.detections) {
        std::cout << "    - " << d.label << " conf=" << std::fixed << std::setprecision(2)
                  << d.confidence << " box=[" << static_cast<int>(d.x1) << ","
                  << static_cast<int>(d.y1) << "," << static_cast<int>(d.x2) << ","
                  << static_cast<int>(d.y2) << "]\n";
    }
    std::cout << "  TargetOffset(target=" << target_label << "): valid="
              << static_cast<int>(offset.valid) << std::setprecision(3)
              << " dx_norm=" << offset.dx_norm << " dy_norm=" << offset.dy_norm
              << " area_ratio=" << offset.area_ratio << " conf=" << offset.confidence << "\n";
}

int runImageMode(luma::perception::RknnYolov5Detector& detector,
                 const std::string& image_path,
                 int loops,
                 const std::string& target_label) {
    const cv::Mat img = cv::imread(image_path);
    if (img.empty()) {
        std::cerr << "[FAIL] Cannot read image: " << image_path << "\n";
        return 1;
    }

    luma::perception::DetectionFrame frame;
    auto st = detector.detect(img, frame);  // Warmup
    if (!st.ok()) {
        std::cerr << "[FAIL] Warmup inference failed: " << st.message << "\n";
        return 1;
    }

    double sum_pre = 0.0, sum_npu = 0.0, sum_post = 0.0;
    double min_total = 1e9, max_total = 0.0;
    for (int i = 0; i < loops; ++i) {
        st = detector.detect(img, frame);
        if (!st.ok()) {
            std::cerr << "[FAIL] Inference loop " << i << " failed: " << st.message << "\n";
            return 1;
        }
        const double total =
            frame.timing.preprocess_ms + frame.timing.npu_ms + frame.timing.postprocess_ms;
        sum_pre += frame.timing.preprocess_ms;
        sum_npu += frame.timing.npu_ms;
        sum_post += frame.timing.postprocess_ms;
        min_total = std::min(min_total, total);
        max_total = std::max(max_total, total);
    }

    const double inv_n = 1.0 / static_cast<double>(loops);
    const double avg_pre = sum_pre * inv_n;
    const double avg_npu = sum_npu * inv_n;
    const double avg_post = sum_post * inv_n;
    const double avg_total = avg_pre + avg_npu + avg_post;

    std::cout << "=== Image Benchmark (" << img.cols << "x" << img.rows << ", loops=" << loops
              << ") ===\n";
    std::cout << std::fixed << std::setprecision(2)
              << "  Preprocess : " << avg_pre << " ms\n"
              << "  NPU Run    : " << avg_npu << " ms\n"
              << "  Postprocess: " << avg_post << " ms\n"
              << "  Total Avg  : " << avg_total << " ms (" << (1000.0 / avg_total) << " FPS)"
              << " [min=" << min_total << ", max=" << max_total << " ms]\n";
    printDetections(frame, target_label, 1);
    return 0;
}

int runCameraMode(luma::perception::RknnYolov5Detector& detector,
                  const std::string& device,
                  int width,
                  int height,
                  int frames,
                  int rotate_deg,
                  const std::string& target_label) {
    if (!luma::safety::NightGuard::validateDeviceOpen(device).ok()) {
        return luma::safety::NightGuard::kRefusalExitCode;
    }
    // 先尝试 OpenCV + GStreamer 后端，若不可用则回退 GStreamer fdsink 或 V4L2
    cv::VideoCapture cap;
    const std::string gst_io4 =
        "v4l2src device=" + device +
        " io-mode=4 ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";
    const std::string gst_plain =
        "v4l2src device=" + device +
        " ! video/x-raw,format=NV12,width=" + std::to_string(width) +
        ",height=" + std::to_string(height) +
        " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=true max-buffers=1 sync=false";

    std::string backend_name;
    if (cap.open(gst_io4, cv::CAP_GSTREAMER)) {
        backend_name = "OpenCV-GStreamer(io-mode=4)";
    } else if (cap.open(gst_plain, cv::CAP_GSTREAMER)) {
        backend_name = "OpenCV-GStreamer(plain)";
    } else if (cap.open(device, cv::CAP_V4L2)) {
        cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
        cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
        backend_name = "OpenCV-V4L2";
    }

    FILE* gst_pipe = nullptr;
    if (!cap.isOpened()) {
        const std::string cmd =
            "gst-launch-1.0 -q v4l2src device=" + device + " num-buffers=" +
            std::to_string(frames + 5) +
            " ! video/x-raw,format=NV12,width=" + std::to_string(width) +
            ",height=" + std::to_string(height) +
            " ! videoconvert ! video/x-raw,format=BGR ! fdsink fd=1";
        gst_pipe = popen(cmd.c_str(), "r");
        if (gst_pipe == nullptr) {
            std::cerr << "[FAIL] Unable to open camera " << device
                      << " via OpenCV or gst-launch-1.0 pipe.\n";
            return 1;
        }
        backend_name = "gst-launch-1.0-fdsink";
    }

    std::cout << "=== Live Camera Probe (" << device << ", " << width << "x" << height
              << ", backend=" << backend_name << ") ===\n";

    cv::Mat frame_bgr(height, width, CV_8UC3);
    const size_t frame_bytes = static_cast<size_t>(width) * static_cast<size_t>(height) * 3U;

    auto grabFrame = [&]() -> bool {
        if (gst_pipe != nullptr) {
            return readExactBytes(gst_pipe, frame_bgr.data, frame_bytes);
        }
        return cap.read(frame_bgr) && !frame_bgr.empty();
    };

    // 丢弃前 5 帧等待 RKISP 3A 自动曝光收敛
    for (int w = 0; w < 5; ++w) {
        if (!grabFrame()) {
            std::cerr << "[FAIL] Camera stopped during 3A warmup frame " << w << "\n";
            if (gst_pipe != nullptr) pclose(gst_pipe);
            return 1;
        }
    }

    for (int f = 0; f < frames; ++f) {
        const auto t_cap0 = std::chrono::steady_clock::now();
        if (!grabFrame()) {
            std::cerr << "[FAIL] Camera grab failed at frame " << f << "\n";
            if (gst_pipe != nullptr) pclose(gst_pipe);
            return 1;
        }
        const auto t_cap1 = std::chrono::steady_clock::now();
        const double cap_ms = std::chrono::duration<double, std::milli>(t_cap1 - t_cap0).count();
        applyRotation(frame_bgr, rotate_deg);

        luma::perception::DetectionFrame det_frame;
        const auto st = detector.detect(frame_bgr, det_frame);
        if (!st.ok()) {
            std::cerr << "[FAIL] NPU detect failed: " << st.message << "\n";
            if (gst_pipe != nullptr) pclose(gst_pipe);
            return 1;
        }

        std::cout << "[Frame " << (f + 1) << "/" << frames << "] " << std::fixed
                  << std::setprecision(2) << "cap=" << cap_ms << "ms pre="
                  << det_frame.timing.preprocess_ms << "ms npu=" << det_frame.timing.npu_ms
                  << "ms post=" << det_frame.timing.postprocess_ms << "ms\n";
        printDetections(det_frame, target_label, static_cast<uint32_t>(f + 1));
    }

    if (gst_pipe != nullptr) {
        pclose(gst_pipe);
    }
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv); ng_rc != 0) {
        return ng_rc;
    }
    std::string model_path;
    std::string image_path;
    std::string camera_dev;
    std::string target_label = "book";
    std::string core_str = "auto";
    int loops = 20;
    int frames = 5;
    int width = 1280;
    int height = 720;
    int rotate_deg = 0;
    float conf = 0.25f;
    float nms = 0.45f;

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
        else if (arg == "--image") image_path = needVal("--image");
        else if (arg == "--camera") camera_dev = needVal("--camera");
        else if (arg == "--target") target_label = needVal("--target");
        else if (arg == "--core") core_str = needVal("--core");
        else if (arg == "--loops") loops = std::stoi(needVal("--loops"));
        else if (arg == "--frames") frames = std::stoi(needVal("--frames"));
        else if (arg == "--width") width = std::stoi(needVal("--width"));
        else if (arg == "--height") height = std::stoi(needVal("--height"));
        else if (arg == "--rotate") rotate_deg = std::stoi(needVal("--rotate"));
        else if (arg == "--conf") conf = std::stof(needVal("--conf"));
        else if (arg == "--nms") nms = std::stof(needVal("--nms"));
        else if (arg == "--sim-silent") { /* latched in enforceCliEntry */ }
        else {
            std::cerr << "Unknown option: " << arg << "\n";
            return 2;
        }
    }

    if (model_path.empty() || (image_path.empty() && camera_dev.empty())) {
        std::cerr << "Usage: luma_vision_probe --model <path.rknn> "
                     "(--image <jpg> | --camera <dev>) [options]\n";
        return 2;
    }

    luma::perception::Yolov5Config cfg{};
    cfg.conf_threshold = conf;
    cfg.nms_threshold = nms;
    cfg.npu_core_mask = parseCoreMask(core_str);

    luma::perception::RknnYolov5Detector detector;
    const auto st = detector.init(model_path, cfg);
    if (!st.ok()) {
        std::cerr << "[FAIL] Detector init failed: " << st.message << "\n";
        return 1;
    }
    std::cout << "RKNN Loaded: " << detector.sdkVersion() << "\n";

    if (!image_path.empty()) {
        return runImageMode(detector, image_path, std::max(1, loops), target_label);
    }
    return runCameraMode(detector, camera_dev, width, height, std::max(1, frames), rotate_deg,
                         target_label);
}
