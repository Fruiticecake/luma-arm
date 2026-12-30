#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::perception {

/**
 * @brief 单条目标检测框（像素坐标系，原点在图像左上角）。
 */
struct Detection {
    int class_id = -1;
    std::string label;
    float confidence = 0.0f;
    float x1 = 0.0f;
    float y1 = 0.0f;
    float x2 = 0.0f;
    float y2 = 0.0f;
};

/**
 * @brief 推理阶段耗时统计（毫秒）。
 */
struct InferenceTiming {
    double preprocess_ms = 0.0;
    double npu_ms = 0.0;
    double postprocess_ms = 0.0;
};

/**
 * @brief 单帧检测输出与性能遥测。
 */
struct DetectionFrame {
    std::vector<Detection> detections;
    int image_width = 0;
    int image_height = 0;
    InferenceTiming timing;
};

/**
 * @brief 感知结果到系统公共 POD DTO 的无状态转换器。
 *
 * 设计约束：
 *   本类只输出客观感知事实（SceneStateMsg / BookOffsetMsg），不包含任何安全策略，
 *   且不依赖 OpenCV 或 RKNN 运行时，可在 x86_64/CI 环境独立编译与单元测试。
 */
class SceneBuilder {
public:
    /**
     * @brief 从检测列表汇总人/书/手机存在标志，构造 SceneStateMsg。
     */
    static core::SceneStateMsg buildSceneState(const std::vector<Detection>& dets,
                                              core::SteadyMs now_ms,
                                              uint8_t camera_id = 0) noexcept;

    /**
     * @brief 从检测列表中挑选置信度最高的指定目标（如 "book" / "person" / "any"），
     *        计算其相对图像光心的归一化偏差 [-1.0, +1.0] 与面积占比，构造 BookOffsetMsg。
     */
    static core::BookOffsetMsg buildTargetOffset(const std::vector<Detection>& dets,
                                                 int img_w,
                                                 int img_h,
                                                 core::SteadyMs now_ms,
                                                 uint32_t seq,
                                                 uint8_t camera_id = 0,
                                                 const std::string& target_label = "book") noexcept;

    /**
     * @brief 从检测列表中挑选置信度最高的白名单目标（支持多类别如 bottle/cup/mouse），
     *        构造腕眼精对准偏移 DTO（allowed_labels 为空时接受任意目标）。
     */
    static core::BookOffsetMsg buildMultiLabelTargetOffset(
        const std::vector<Detection>& dets,
        int img_w,
        int img_h,
        core::SteadyMs now_ms,
        uint32_t seq,
        uint8_t camera_id,
        const std::vector<std::string>& allowed_labels) noexcept;

    /**
     * @brief 将全局相机多目标检测结果打包为固定大小 POD DTO（按置信度降序取前 16 个），
     *        anchor_y_ratio 默认 0.92 使用物体底部贴桌锚点抑制透视高度视差（ISS-014）。
     */
    static core::DeskObjectsMsg buildDeskObjects(const std::vector<Detection>& dets,
                                                 int img_w,
                                                 int img_h,
                                                 core::SteadyMs now_ms,
                                                 uint32_t seq,
                                                 uint8_t camera_id = 0,
                                                 float anchor_y_ratio = 0.92f) noexcept;
};

/**
 * @brief Objective brightness comparison metrics from global-camera grayscale frames to verify
 *        whether the physical desk lamp actually illuminated or turned off.
 */
struct LightVerifyMetrics {
    float mean_before = 0.0f;
    float mean_after = 0.0f;
    float p95_before = 0.0f;
    float p95_after = 0.0f;
    float delta_mean = 0.0f;
    float delta_p95 = 0.0f;
    bool confirmed_on = false;
};

/**
 * @brief Compute mean / P95 luminance delta between two same-sized 8-bit grayscale buffers.
 *        Zero OpenCV dependency so it can be unit-tested on CI/WSL and reused in RK3588 tools.
 */
LightVerifyMetrics evaluateLightChange(const uint8_t* luma_before,
                                       const uint8_t* luma_after,
                                       std::size_t num_pixels,
                                       float min_delta_mean = 3.5f,
                                       float min_delta_p95 = 12.0f) noexcept;

}  // namespace luma::perception
