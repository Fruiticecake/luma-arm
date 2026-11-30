#pragma once

#include <cstdint>

#include "luma/core/types.hpp"

namespace luma::algo {

/**
 * @brief 图像空间视觉伺服比例控制器配置。
 */
struct VisualServoConfig {
    float deadband_norm = 0.08f;      // 归一化光心死区：|dx| 与 |dy| 均在此范围内时不输出运动
    float min_confidence = 0.35f;     // 最低允许跟踪的置信度阈值
    float kp_y_mm = 40.0f;            // 图像水平偏差 dx_norm -> 机械臂左右 Y 轴比例增益 (mm)
    float kp_x_mm = 30.0f;            // 图像垂直偏差 dy_norm -> 机械臂前后 X 轴比例增益 (mm)
    float y_sign = -1.0f;             // 像素坐标右偏(+dx) 对应机械臂基座坐标系的符号方向
    float x_sign = -1.0f;             // 像素坐标下偏(+dy) 对应机械臂前后方向符号
    float max_step_mm = 15.0f;        // 单周期最大步长限幅 (mm)，防止剧烈跳变
    uint16_t default_duration_ms = 300;  // 单步插补执行时间 (ms)
};

/**
 * @brief 单拍视觉伺服规划结果。
 */
struct ServoStepResult {
    bool should_move = false;
    core::ArmPose next_pose{};
    uint16_t duration_ms = 300;
};

/**
 * @brief 视觉伺服纯比例步进规划器（Visual Servo Controller）。
 *
 * 职责分离设计：
 *   1. 本类仅负责根据当前位姿与图像归一化偏差（BookOffsetMsg）计算“小步增量目标”，
 *      包含：无效帧/低置信度/NaN 拒止、死区静默防抖、方向符号映射、单步限幅 std::clamp。
 *   2. 本类刻意不校验桌面底线 Z>=60mm 或底座偏航 ID1<=+28° 等物理围栏——这些安全边界
 *      由下游唯一单出口 SafetyGuard 统一兜底，避免策略耦合与双重维护。
 */
class VisualServoController {
public:
    /**
     * @brief 构造视觉伺服控制器（负值死区与步长上限将被钳位为 0）。
     */
    explicit VisualServoController(VisualServoConfig cfg = {}) noexcept;

    /**
     * @brief 计算单步修正后的目标位姿。
     * @param current_pose 当前机械臂末端位姿
     * @param offset       感知层输出的归一化偏差消息
     * @return 是否需要微调以及限幅后的下一拍目标位姿
     */
    ServoStepResult computeStep(const core::ArmPose& current_pose,
                                const core::BookOffsetMsg& offset) const noexcept;

    /**
     * @brief 只读访问当前控制器配置。
     */
    const VisualServoConfig& config() const noexcept { return cfg_; }

private:
    VisualServoConfig cfg_{};
};

}  // namespace luma::algo
