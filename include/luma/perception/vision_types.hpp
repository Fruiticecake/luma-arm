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
};

}  // namespace luma::perception
