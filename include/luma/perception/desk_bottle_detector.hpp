#pragma once

#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "luma/algo/homography_mapper.hpp"
#include "luma/perception/vision_types.hpp"

namespace luma::perception {

struct HsvColorProfile {
    std::string label;
    int h_min = 0;
    int h_max = 179;
    int s_min = 0;
    int s_max = 255;
    int v_min = 0;
    int v_max = 255;
    bool reject_left_wood_strip = false;
};

struct DeskBottleDetectorConfig {
    // 全局视角（/dev/video83）实机标定 HSV 区间：橙瓶 + 浅天蓝瓶（收窄蓝瓶 H/S 上限，避免深蓝纸巾包误检）
    std::vector<HsvColorProfile> global_profiles{
        {"bottle_orange", 6, 24, 45, 210, 130, 255, false},
        {"bottle_blue", 90, 110, 38, 145, 110, 255, false},
    };

    // 腕部视角（/dev/video81）实机标定 HSV 区间（橙瓶 s_min=68/v_min=112 兼顾臂影防丢与拒止桌面白影拖尾）
    std::vector<HsvColorProfile> wrist_profiles{
        {"bottle_orange", 6, 24, 68, 210, 112, 255, true},
        {"bottle_blue", 88, 112, 35, 165, 95, 255, false},
    };

    // 全局视角允许接受的机械臂安全白桌作业包络（mm）
    // 注：蓝瓶下部为白色标签，HSV 锚点相对瓶底偏 +Y 约 20~25mm，故 Y 上界放宽至 42mm（桌沿在 ~+65mm）
    float workspace_x_min_mm = 135.0f;
    float workspace_x_max_mm = 385.0f;
    float workspace_y_min_mm = -140.0f;
    float workspace_y_max_mm = 42.0f;
    // 屏蔽全局画面顶部桌外木地板区域（v < 0.255），防止桌沿外木地板/拖鞋误检或与瓶体连通
    float global_roi_ymin_norm = 0.255f;

    int global_min_area = 450;
    int wrist_min_area = 900;
    bool mask_yolo_person = true;
    bool mask_yolo_keyboard = true;
    float mask_min_conf = 0.25f;
};

/**
 * @brief 桌面多色瓶体混合检测器（YOLO 语义掩码剔除人手/键盘 + HSV 形态学连通域）。
 *
 * 解决通用 COCO 预训练模型俯拍/顶拍漏检蓝瓶与橙瓶的问题，同时通过 YOLO keyboard/person
 * 掩码彻底消除机械键盘浅蓝键帽与人手肤色对视觉定位和腕眼 IBVS 的干扰。
 */
class DeskBottleDetector {
public:
    explicit DeskBottleDetector(DeskBottleDetectorConfig cfg = {});

    const DeskBottleDetectorConfig& config() const noexcept { return cfg_; }

    // 全局相机检测桌面上的橙瓶/蓝瓶，并按单应性作业区过滤
    std::vector<Detection> detectGlobal(
        const cv::Mat& bgr,
        const algo::HomographyMapper& homography,
        const std::vector<Detection>& yolo_dets,
        bool use_bottom_anchor = true,
        const std::vector<std::string>& allowed_labels = {}) const;

    // 腕部相机定向检测当前目标色瓶体（expected_label 指定时严格锁色防跨瓶吸偏）
    std::optional<Detection> detectWrist(
        const cv::Mat& bgr,
        float gripper_mask_ratio,
        const std::vector<Detection>& yolo_dets,
        const std::string& expected_label = "") const;

private:
    void applySuppressionMasks(cv::Mat& mask,
                               const std::vector<Detection>& yolo_dets,
                               int img_w,
                               int img_h) const;

    DeskBottleDetectorConfig cfg_;
};

}  // namespace luma::perception
