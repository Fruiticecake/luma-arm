#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "luma/algo/homography_mapper.hpp"
#include "luma/core/types.hpp"
#include "luma/perception/vision_types.hpp"

#ifdef LUMA_SIM_HAS_OPENCV
#include <opencv2/core.hpp>
#endif

namespace luma::sim {

/**
 * @brief Zero-dependency 24-bit BGR image buffer (memory-compatible with continuous CV_8UC3).
 */
struct SimImageBgr {
    int width = 0;
    int height = 0;
    std::vector<uint8_t> data;

    bool empty() const noexcept { return width <= 0 || height <= 0 || data.empty(); }

    std::size_t strideBytes() const noexcept {
        return width > 0 ? static_cast<std::size_t>(width) * 3U : 0U;
    }

    uint8_t* rowPtr(int y) noexcept {
        return data.data() + static_cast<std::size_t>(y) * strideBytes();
    }

    const uint8_t* rowPtr(int y) const noexcept {
        return data.data() + static_cast<std::size_t>(y) * strideBytes();
    }

    /**
     * @brief Convert BGR image to 8-bit ITU-R BT.601 luma buffer (compatible with
     *        luma::perception::evaluateLightChange).
     */
    std::vector<uint8_t> toGrayscaleLuma() const;
};

enum class SimBottleColor : uint8_t {
    kOrange = 0,
    kBlue = 1,
};

/**
 * @brief Physical desktop bottle/object state in the NexArm base frame (mm).
 */
struct SimDeskObject {
    std::string id;
    std::string label = "bottle_orange";
    SimBottleColor color = SimBottleColor::kOrange;
    float x_mm = 260.0f;
    float y_mm = 0.0f;
    float z_mm = 0.0f;
    float radius_mm = 28.0f;
    float height_mm = 135.0f;
    bool toppled = false;         // Lying flat horizontally on desk (abnormal wide aspect ratio)
    float toppled_yaw_deg = 0.0f;
    bool held_by_gripper = false;
};

/**
 * @brief Visualized drop-zone slot on the virtual desktop.
 */
struct SimDropSlot {
    std::string name = "slot_0";
    std::string preferred_label;
    float x_mm = 300.0f;
    float y_mm = -20.0f;
    float radius_mm = 35.0f;
};

/**
 * @brief Active virtual desk lamp / spotlight projection cone state.
 */
struct SimSpotlightState {
    bool active = false;
    float target_x_mm = 220.0f;
    float target_y_mm = 0.0f;
    uint8_t light_percent = 0;
    float cone_radius_mm = 70.0f;
};

/**
 * @brief OpenCV-compatible 8-bit HSV color profile (H in [0..179], S/V in [0..255]).
 */
struct SimHsvProfile {
    std::string label;
    int h_min = 0;
    int h_max = 179;
    int s_min = 0;
    int s_max = 255;
    int v_min = 0;
    int v_max = 255;
    bool reject_left_wood_strip = false;
};

/**
 * @brief Mirrors luma::perception::DeskBottleDetectorConfig so real HSV segmentation +
 *        connected-component detection + Homography inverse mapping run identically on
 *        x86_64/WSL/CI (without OpenCV) and RK3588 ARM64.
 */
struct SimHsvDetectorConfig {
    std::vector<SimHsvProfile> global_profiles{
        {"bottle_orange", 6, 24, 45, 210, 130, 255, false},
        {"bottle_blue", 90, 110, 38, 145, 110, 255, false},
    };
    std::vector<SimHsvProfile> wrist_profiles{
        {"bottle_orange", 6, 24, 68, 210, 112, 255, true},
        {"bottle_blue", 88, 112, 35, 165, 95, 255, false},
    };
    float workspace_x_min_mm = 135.0f;
    float workspace_x_max_mm = 385.0f;
    float workspace_y_min_mm = -140.0f;
    float workspace_y_max_mm = 42.0f;
    float global_roi_ymin_norm = 0.255f;
    int global_min_area = 450;
    int wrist_min_area = 900;
};

/**
 * @brief Pure C++17 pixel-level HSV + 3x3 morphological open/close + 8-connected components
 *        bottle detector matching OpenCV DeskBottleDetector conventions.
 */
class SimHsvDetector {
public:
    explicit SimHsvDetector(SimHsvDetectorConfig cfg = {});

    const SimHsvDetectorConfig& config() const noexcept { return cfg_; }

    std::vector<perception::Detection> detectGlobal(
        const SimImageBgr& bgr,
        const algo::HomographyMapper& homography,
        bool use_bottom_anchor = true,
        const std::vector<std::string>& allowed_labels = {}) const;

    std::optional<perception::Detection> detectWrist(
        const SimImageBgr& bgr,
        float gripper_mask_ratio = 0.82f,
        const std::string& expected_label = "") const;

private:
    SimHsvDetectorConfig cfg_;
};

/**
 * @brief Encode a 24-bit BGR image into a standards-compliant baseline JFIF JPEG buffer
 *        using pure C++17 (zero third-party dependencies).
 */
std::vector<uint8_t> encodeBaselineJpeg(const SimImageBgr& img, int quality = 82);

struct SimDeskWorldConfig {
    int global_width = 1280;
    int global_height = 720;
    int wrist_width = 640;
    int wrist_height = 480;

    core::ArmPose initial_pose{135.0f, 0.0f, 180.0f, -35.0f, 0.0f, -50.0f};
    uint16_t supply_mv = 12200U;

    // 6-DOF wrist camera pinhole parameters (~63 deg HFOV 640x480 UVC lens)
    float wrist_focal_px = 520.0f;
    float nominal_wrist_pitch_deg = -45.0f;
    float wrist_cam_offset_x_mm = 0.0f;
    float wrist_cam_offset_y_mm = 0.0f;

    // Closed-loop 0x0B gripper capture & proprioceptive feedback model
    float grasp_capture_radius_mm = 30.0f;
    float grasp_min_z_mm = 60.0f;
    float grasp_max_z_mm = 165.0f;
    float claw_close_threshold_deg = -5.0f;
    float claw_release_threshold_deg = -20.0f;
    float grasped_claw_feedback_deg = -10.0f;      // Physical bottle blocks jaw closure at ~-10 deg
    float empty_closed_claw_feedback_deg = 12.0f;  // Empty or slipped jaw closes fully to +12 deg

    bool draw_hud = true;
    bool draw_arm_overlay = true;
    std::string record_frames_dir;
    int jpeg_quality = 82;
};

/**
 * @brief 6-DOF kinematics + dual-camera synthetic vision digital twin engine for silent
 *        nighttime verification and deterministic CI testing (zero /dev/video* access).
 */
class SimDeskWorld {
public:
    static algo::HomographyMapper makeDefaultHomography();
    static std::vector<SimDeskObject> makeDefaultBottles();
    static std::vector<SimDropSlot> makeDefaultDropSlots();

    explicit SimDeskWorld(SimDeskWorldConfig cfg = {},
                          algo::HomographyMapper homography = makeDefaultHomography());

    SimDeskWorld(const SimDeskWorld&) = delete;
    SimDeskWorld& operator=(const SimDeskWorld&) = delete;

    const SimDeskWorldConfig& config() const noexcept { return cfg_; }

    algo::HomographyMapper homography() const;
    void setHomography(algo::HomographyMapper homography);

    void setObjects(std::vector<SimDeskObject> objects);
    std::vector<SimDeskObject> objects() const;
    bool upsertObject(const SimDeskObject& obj);
    bool removeObject(const std::string& id);

    void setDropSlots(std::vector<SimDropSlot> slots);
    std::vector<SimDropSlot> dropSlots() const;

    /**
     * @brief Command a new 6-DOF arm pose, updating servo pulses, closed-loop 0x0B claw
     *        proprioception (-10 deg grasped vs +12 deg empty), and held bottle position.
     */
    core::Status commandPose(const core::ArmPose& target_pose, core::SteadyMs now_ms = 0);

    /**
     * @brief Execute a high-level SkillCmdMsg against the simulated 6-DOF arm & virtual lamp.
     */
    core::Status stepSkillCommand(const core::SkillCmdMsg& cmd, core::SteadyMs now_ms = 0);

    void setLightPercent(uint8_t percent) noexcept;
    uint8_t lightPercent() const noexcept;

    void setSpotlight(float x_mm,
                      float y_mm,
                      uint8_t light_pct = 85U,
                      float cone_radius_mm = 70.0f) noexcept;
    void clearSpotlight() noexcept;
    SimSpotlightState spotlight() const noexcept;

    /**
     * @brief Fault-injection hooks for testing closed-loop empty-grasp & slip recovery (F03/F35).
     */
    void setSimulateEmptyGrasp(bool enabled) noexcept;
    bool simulateEmptyGrasp() const noexcept;
    bool forceSlipHeldObject() noexcept;

    bool isHoldingObject() const noexcept;
    std::string heldObjectId() const;

    core::ArmStateMsg armState(core::SteadyMs now_ms = 0) const;

    /**
     * @brief Render 1280x720 global overhead synthetic BGR frame via HomographyMapper inverse
     *        projection (bottles, drop slots, arm overlay, virtual spotlight cone, HUD telemetry).
     */
    SimImageBgr renderGlobalFrame(core::SteadyMs now_ms = 0) const;

    /**
     * @brief Render 640x480 wrist-eye synthetic BGR frame responding to 6-DOF TCP pose.
     */
    SimImageBgr renderWristFrame(core::SteadyMs now_ms = 0) const;

#ifdef LUMA_SIM_HAS_OPENCV
    cv::Mat renderGlobalMat(core::SteadyMs now_ms = 0) const;
    cv::Mat renderWristMat(core::SteadyMs now_ms = 0) const;
#endif

    std::vector<uint8_t> renderGlobalJpeg(core::SteadyMs now_ms = 0,
                                          bool record_if_enabled = true);
    std::vector<uint8_t> renderWristJpeg(core::SteadyMs now_ms = 0,
                                         bool record_if_enabled = true);

    void setRecordFramesDir(std::string dir);
    uint64_t recordedFrameCount() const noexcept {
        return recorded_frames_.load(std::memory_order_acquire);
    }

    /**
     * @brief Run pixel-level HSV detection on freshly rendered synthetic frames.
     */
    std::vector<perception::Detection> detectGlobalBottles(
        const std::vector<std::string>& allowed_labels = {},
        const SimHsvDetectorConfig& det_cfg = {}) const;

    std::optional<perception::Detection> detectWristBottle(
        const std::string& expected_label = "",
        float gripper_mask_ratio = 0.82f,
        const SimHsvDetectorConfig& det_cfg = {}) const;

    core::DeskObjectsMsg buildGlobalDeskObjectsMsg(core::SteadyMs now_ms, uint32_t seq) const;
    core::BookOffsetMsg buildWristTargetOffsetMsg(core::SteadyMs now_ms,
                                                  uint32_t seq,
                                                  const std::string& expected_label = "") const;

private:
    void updateGraspAndPoseLocked(const core::ArmPose& target_pose, core::SteadyMs ts_ms);
    void maybeSaveRecordedJpeg(const std::vector<uint8_t>& jpeg_bytes);

    SimDeskWorldConfig cfg_;
    mutable std::mutex mu_;
    algo::HomographyMapper homography_;
    std::vector<SimDeskObject> objects_;
    std::vector<SimDropSlot> drop_slots_;
    core::ArmPose commanded_pose_{};
    core::ArmStateMsg arm_state_{};
    SimSpotlightState spotlight_{};
    std::string held_object_id_;
    bool simulate_empty_grasp_ = false;
    std::atomic<uint64_t> recorded_frames_{0};
};

}  // namespace luma::sim
