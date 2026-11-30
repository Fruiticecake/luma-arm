#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "luma/core/types.hpp"
#include "luma/perception/vision_types.hpp"

namespace luma::perception {

/**
 * @brief RK3588 YOLOv5s NPU 检测器配置。
 */
struct Yolov5Config {
    float conf_threshold = 0.25f;
    float nms_threshold = 0.45f;
    int npu_core_mask = 0;  // 0=AUTO, 1=CORE_0, 2=CORE_1, 4=CORE_2, 7=CORE_0_1_2
};

/**
 * @brief 基于 Rockchip RKNPU2 (librknnrt) 的 YOLOv5s C++17 推理器（跨学科感知黑盒）。
 *
 * 通过预分配 letterbox 缓冲区与纯 C++ NCHW 解码，将传统 Python 后处理从 ~115ms 降至毫秒级。
 */
class RknnYolov5Detector {
public:
    RknnYolov5Detector() = default;
    ~RknnYolov5Detector();

    RknnYolov5Detector(const RknnYolov5Detector&) = delete;
    RknnYolov5Detector& operator=(const RknnYolov5Detector&) = delete;

    /**
     * @brief 加载 .rknn 模型并初始化 NPU 上下文与输出张量元信息。
     */
    core::Status init(const std::string& model_path, Yolov5Config cfg = {});

    /**
     * @brief 对单帧 BGR 图像执行 letterbox 预处理、NPU 推理与 NMS 后处理。
     */
    core::Status detect(const cv::Mat& bgr_image, DetectionFrame& out);

    /**
     * @brief 返回 init() 查询到的 RKNN SDK / 驱动版本描述。
     */
    const std::string& sdkVersion() const noexcept { return sdk_version_; }

    /**
     * @brief 显式释放 NPU 上下文（析构函数亦会自动调用）。
     */
    void release() noexcept;

private:
    struct OutputAttrInfo {
        uint32_t n_elems = 0;
        int grid_h = 0;
        int grid_w = 0;
        int channels = 0;
        bool is_nchw = true;
    };

    Yolov5Config cfg_{};
    uint64_t ctx_ = 0;
    bool initialized_ = false;
    bool is_dfl_model_ = false;
    int input_width_ = 640;
    int input_height_ = 640;
    std::string sdk_version_;
    std::vector<OutputAttrInfo> out_attrs_;

    // 预分配缓冲区，避免每帧推理重复分配堆内存
    cv::Mat letterbox_bgr_;
    cv::Mat letterbox_rgb_;
};

}  // namespace luma::perception
