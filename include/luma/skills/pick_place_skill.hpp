#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "luma/algo/desk_obstacle_grid.hpp"
#include "luma/algo/homography_mapper.hpp"
#include "luma/algo/visual_servo.hpp"
#include "luma/core/types.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/skill.hpp"

namespace luma::skills {

// ============================================================================
// V3 桌面抓取与多物体整理技能（PickPlaceSkill，优先级 50，对应 ADR-V3-001）
//
// 架构定位：
//   - 实现顶层互斥契约 ISkill，可零侵入注册到 SkillRegistry；
//   - 组合底层纯 C++ 原语：HomographyMapper（全局眼 4 点单应性粗定位）+
//     VisualServoController（腕眼俯拍 IBVS 精对准）+ SafetyGuard（硬安全预检）；
//   - 严格保护夹爪前端暖光灯盘（min_lamp_safe_z_mm）与持物抢占安全（持物不盲目 Home/撒手）。
// ============================================================================
enum class PickPlaceState : uint8_t {
    kIdle = 0,
    kScanningGlobal = 1,
    kApproachingCoarse = 2,
    kAligningWrist = 3,
    kPreGraspOffset = 4,
    kDescending = 5,
    kClosingClaw = 6,
    kLifting = 7,
    kMovingToDrop = 8,
    kPlacing = 9,
    kReleasingClaw = 10,
    kRetracting = 11,
    kVerifyingPlace = 12,
    kReturningHome = 13,
};

const char* pickPlaceStateName(PickPlaceState state) noexcept;

struct DropZoneSlot {
    std::string name = "slot_0";
    std::string preferred_label;       // 为空表示通配任意待整理物体
    float x_mm = 190.0f;
    float y_mm = 130.0f;               // 默认落在 Y > 0 安全左侧（远离 ID1 +28° 墙面）
    float place_z_mm = 110.0f;
    float exclusion_radius_mm = 55.0f; // 落在此半径内的同标签物体视为已归位，扫描时自动忽略
};

struct DeskLayoutSnapshot {
    std::vector<DropZoneSlot> slots;
    std::optional<DropZoneSlot> staging_slot;  // 可选安全暂存位（用于两物互换占用时解死锁）
};

// 解析逗号分隔的目标白名单（例如 "bottle,cup,mouse"）
std::vector<std::string> parseTargetLabelsCsv(const std::string& csv);

// 解析分号分隔的收纳槽规格（例如 "190,130,110;255,130,110,cup"）
core::Status parseDropSlotsSpec(const std::string& spec, std::vector<DropZoneSlot>& out_slots);

// 解析按标签微调的抓取高度（例如 "bottle_orange:140,bottle_blue:125"）
core::Status parseLabelGraspZSpec(const std::string& spec,
                                  std::vector<std::pair<std::string, float>>& out_map);

// 桌面布局快照配置文件持久化（初始模样 / 默认模样 / 测试场景）
core::Status saveDeskLayoutToFile(const std::string& path, const DeskLayoutSnapshot& layout);
core::Status loadDeskLayoutFromFile(const std::string& path, DeskLayoutSnapshot& out_layout);

struct GlobalTargetDet {
    std::string label;
    float u_norm = 0.5f;        // 归一化像素中心 X in [0, 1]
    float v_norm = 0.5f;        // 归一化像素中心 Y in [0, 1]
    float confidence = 0.0f;
    float aspect_ratio = 0.0f;  // 像素边界框宽高比 width / height（<=0 表示未提供）
    bool is_toppled = false;    // 显式倒伏标记（或由 aspect_ratio >= toppled_min_aspect_ratio 判定）

    GlobalTargetDet() = default;
    GlobalTargetDet(std::string lbl,
                    float u,
                    float v,
                    float conf,
                    float aspect_wh = 0.0f,
                    bool toppled = false)
        : label(std::move(lbl)),
          u_norm(u),
          v_norm(v),
          confidence(conf),
          aspect_ratio(aspect_wh),
          is_toppled(toppled) {}
};

struct PickPlaceConfig {
    // 待整理白名单类别（空表示接受所有检测到的物体）
    std::vector<std::string> target_labels{"bottle", "cup", "mouse", "remote"};

    // 固定收纳区槽位列表（按 2A 拍板，默认 3 个安全左侧槽位）
    std::vector<DropZoneSlot> drop_slots{
        {"slot_0", "", 190.0f, 130.0f, 110.0f, 55.0f},
        {"slot_1", "", 255.0f, 130.0f, 110.0f, 55.0f},
        {"slot_2", "", 320.0f, 130.0f, 110.0f, 55.0f},
    };

    // 全局扫描时机械臂退避停泊位姿（避免遮挡全局眼 IMX415 俯视桌面）
    core::ArmPose scan_pose{140.0f, 0.0f, 290.0f, -30.0f, 0.0f, -50.0f};

    // 两段式定位与抓取高度/姿态参数（全参数可配，兼容俯抓与斜抓）
    float hover_z_mm = 230.0f;
    float hover_pitch_deg = -45.0f;
    float hover_roll_deg = 0.0f;

    float pre_grasp_z_mm = 175.0f;
    float grasp_z_mm = 105.0f;         // 喷雾瓶中上部安全抓取高度，远离桌面
    float transit_z_mm = 250.0f;       // 持物水平搬运越障高度
    float grasp_pitch_deg = -45.0f;
    float grasp_roll_deg = 0.0f;

    // 夹爪前端暖光灯盘硬净空底线（叠加在 SafetyLimits::z_min_mm 之上）
    float min_lamp_safe_z_mm = 75.0f;

    // 夹爪开合角度（NexArm 实测：-50° 常用张开，0°~+15° 闭合）
    float claw_open_deg = -50.0f;
    float claw_close_deg = 5.0f;

    // F03: 0x0B 夹爪闭环本体感知防空抓与滑脱重抓（#38 / #21 P0）
    // 实抓水瓶时夹爪受阻停在约 -10°；空抓或抬升滑脱时夹爪闭合越过阈值（例如达到 +12°）。
    bool enable_claw_closed_loop = true;
    float empty_grasp_claw_min_deg = 8.5f;

    // F04: kVerifyingPlace 放置后二次视觉复检与倒伏瓶体安全跳过（#39 / #21 P0/P1）
    bool enable_place_verification = false;
    bool verify_park_at_scan_pose = false;
    bool skip_misplaced_on_verify_fail = true;
    float verify_tol_mm = 38.0f;
    int verify_max_missing_frames = 1;
    int64_t verify_timeout_ms = 2500;

    bool enable_toppled_bottle_skip = true;
    float toppled_min_aspect_ratio = 1.85f;  // 平躺水瓶像素框 width / height >= 1.85（SimDeskWorld 约 2.85）

    // 腕眼精对准收敛后的确定性手眼偏置补偿（camera-to-gripper XY offset, mm）
    float grasp_offset_x_mm = 0.0f;
    float grasp_offset_y_mm = 0.0f;

    // 腕眼 IBVS 期望对准像素偏差中心（默认 0,0 即画面光心）
    float align_target_dx_norm = 0.0f;
    float align_target_dy_norm = 0.0f;

    algo::VisualServoConfig servo_cfg{
        0.07f,   // deadband_norm
        0.25f,   // min_confidence
        35.0f,   // kp_y_mm
        30.0f,   // kp_x_mm
        -1.0f,   // y_sign
        -1.0f,   // x_sign
        12.0f,   // max_step_mm
        300,     // default_duration_ms
    };

    float global_min_confidence = 0.25f;
    int align_stable_frames = 3;
    int max_align_steps = 20;
    int max_pick_retries = 2;
    int max_objects_per_session = 6;
    float skip_target_radius_mm = 45.0f;
    // 腕眼 IBVS 相对全局粗定位锚点的最大允许漂移半径（mm，<=0 表示关闭），防止背景误检把臂拉离桌沿
    float max_ibvs_drift_mm = 45.0f;

    int64_t scan_timeout_ms = 4000;
    int64_t motion_ack_timeout_ms = 4000;
    int64_t wrist_lost_timeout_ms = 3000;
    int64_t align_step_interval_ms = 200;

    uint16_t scan_duration_ms = 1000;
    uint16_t approach_duration_ms = 1200;
    uint16_t pre_grasp_duration_ms = 800;
    uint16_t descend_duration_ms = 1000;
    uint16_t claw_duration_ms = 600;
    uint16_t lift_duration_ms = 900;
    uint16_t transit_duration_ms = 1200;
    uint16_t place_duration_ms = 1000;
    uint16_t retract_duration_ms = 800;
    uint32_t default_cmd_ttl_ms = 2500;

    bool speak_feedback = true;
    // 若为 true，全局扫描发现收纳槽内已有物体时自动识别预占或阻塞，避免叠放碰撞
    bool detect_preoccupied_drop_slots = false;

    // 可选临时安全暂存位：当两件物体互相占住对方目标槽位（2-cycle 死锁）时先借道暂存位破局
    std::optional<DropZoneSlot> staging_slot;
    float slot_collision_radius_mm = 55.0f;
    int max_staging_moves_per_session = 2;

    // 可选按标签指定的抓取高度（空或未命中时回退至 grasp_z_mm）
    std::vector<std::pair<std::string, float>> label_grasp_z_mm;

    // F25: 2.5D 桌面障碍物高度网格、垂直起降安全走廊规划与夹爪张开包络干涉预检（#60）
    bool enable_obstacle_corridor = false;
    bool enable_open_claw_precheck = false;
    float default_obstacle_radius_mm = 28.0f;
    float default_obstacle_height_mm = 135.0f;
    float toppled_obstacle_radius_mm = 48.0f;
    float toppled_obstacle_height_mm = 60.0f;
    algo::DeskObstacleGridConfig obstacle_grid_cfg{};
    std::vector<algo::DeskObstacle25D> static_obstacles;
};

struct PickPlaceStats {
    uint32_t objects_tidied = 0;
    uint32_t align_steps_sent = 0;
    uint32_t pick_retries = 0;
    uint32_t targets_skipped = 0;
    uint32_t safety_rejects = 0;
    uint32_t preoccupied_slots_detected = 0;
    uint32_t staging_moves = 0;
    uint32_t empty_grasps_detected = 0;
    uint32_t grasp_slips_detected = 0;
    uint32_t toppled_bottles_skipped = 0;
    uint32_t place_verifications_passed = 0;
    uint32_t place_verifications_failed = 0;
    uint32_t corridor_overflights = 0;
    uint32_t corridor_detours = 0;
    uint32_t claw_biases_applied = 0;
    uint32_t claw_interference_rejects = 0;
};

class PickPlaceSkill final : public ISkill {
public:
    explicit PickPlaceSkill(const safety::SafetyGuard& safety_guard,
                            algo::HomographyMapper homography = {},
                            PickPlaceConfig cfg = {},
                            int priority = kPriorityPickPlace);

    // ISkill 标准契约
    std::string name() const override { return "pick_place"; }
    int priority() const noexcept override { return priority_; }
    bool isActive() const noexcept override { return state_ != PickPlaceState::kIdle; }
    const char* stateName() const noexcept override { return pickPlaceStateName(state_); }
    bool wantsActivateOnVoice(const VoiceCommandEvent& voice) const noexcept override;
    bool isExplicitVoiceTrigger(VoiceCommandType voice_type) const noexcept override;
    bool canBePreemptedByScene() const noexcept override { return false; }
    bool canBePreemptedByVoice(VoiceCommandType voice_type) const noexcept override;

    SkillStepOutput onSceneState(const core::SceneStateMsg& scene) override;
    SkillStepOutput onDeskObjects(const core::DeskObjectsMsg& objects) override;
    SkillStepOutput onWristTargetOffset(const core::BookOffsetMsg& offset) override;
    void syncArmPose(const core::ArmPose& pose) noexcept override;
    SkillStepOutput onVoiceCommand(const VoiceCommandEvent& voice) override;
    SkillStepOutput onVlmResult(const VlmConfirmResult& result, core::SteadyMs now_ms) override;
    SkillStepOutput onCmdAck(const core::SkillCmdAckMsg& ack) override;
    SkillStepOutput onTick(core::SteadyMs now_ms) override;
    SkillStepOutput onPreempted(PreemptReason reason, core::SteadyMs now_ms) override;

    // V3 抓取专用输入与状态查询
    PickPlaceState pickState() const noexcept { return state_; }
    bool isHoldingObject() const noexcept override { return holding_object_; }
    std::string activeTargetLabel() const;
    bool isActiveTargetStagingMove() const noexcept;
    const PickPlaceConfig& config() const noexcept { return cfg_; }
    const algo::HomographyMapper& homography() const noexcept { return homography_; }
    const PickPlaceStats& stats() const noexcept { return stats_; }
    const core::ArmPose& currentPose() const noexcept { return current_pose_; }
    std::size_t occupiedSlotCount() const noexcept;

    void setHomography(algo::HomographyMapper homography) { homography_ = std::move(homography); }
    void setCurrentPose(const core::ArmPose& pose) noexcept { current_pose_ = pose; }

    // 显式启动一轮桌面整理会话（移动到全局扫描避让位姿）
    SkillStepOutput startSession(core::SteadyMs now_ms);

    // 喂入全局相机目标检测列表（在 kScanningGlobal 态起效）
    SkillStepOutput onGlobalDetections(const std::vector<GlobalTargetDet>& dets,
                                       core::SteadyMs now_ms);

    // 喂入 0x0B 夹爪角度闭环反馈（在 kClosingClaw / kLifting 态识别实抓 vs 空抓/半途滑脱）
    SkillStepOutput onClawFeedback(float actual_claw_deg, core::SteadyMs now_ms);
    SkillStepOutput onArmPoseFeedback(const core::ArmPose& actual_pose, core::SteadyMs now_ms);
    std::optional<float> lastClawReadbackDeg() const noexcept {
        return has_claw_readback_ ? std::optional<float>(latest_readback_claw_deg_) : std::nullopt;
    }
    std::optional<float> lastVerifiedPlaceErrorMm() const noexcept {
        return last_verified_place_err_mm_;
    }
    const algo::DeskObstacleGrid& obstacleGrid() const noexcept { return obstacle_grid_; }
    const std::optional<algo::SafeCorridorPlan>& lastCorridorPlan() const noexcept {
        return last_corridor_plan_;
    }

private:
    struct ActiveTarget {
        std::string label;
        float desk_x_mm = 0.0f;
        float desk_y_mm = 0.0f;
        float grasp_bias_x_mm = 0.0f;
        float grasp_bias_y_mm = 0.0f;
        std::size_t source_det_index = 0;
        std::size_t slot_index = 0;
        bool is_staging_move = false;
        DropZoneSlot drop_slot{};
        int retry_count = 0;
    };

    core::SkillCmdMsg makeCmd(core::SkillAction action, core::SteadyMs now_ms) noexcept;
    core::SkillCmdMsg makeSpeakCmd(const std::string& text, core::SteadyMs now_ms) noexcept;
    float graspZForLabel(const std::string& label) const noexcept;
    bool validateMovePose(const core::ArmPose& pose, uint16_t duration_ms) const noexcept;
    bool emitCheckedMove(const core::ArmPose& pose,
                         uint16_t duration_ms,
                         core::SteadyMs now_ms,
                         SkillStepOutput& out);

    bool isLabelAllowed(const std::string& label) const noexcept;
    bool isToppledDetection(const GlobalTargetDet& det) const noexcept;
    std::optional<std::size_t> matchingHomeSlotIndex(const std::string& label,
                                                     float x_mm,
                                                     float y_mm) const noexcept;
    bool isInsideAnyDropZone(float x_mm, float y_mm) const noexcept;
    bool isTargetSkipped(float x_mm, float y_mm) const noexcept;
    bool allSlotsOccupied() const noexcept;
    std::optional<std::size_t> selectFreeDropSlot(
        const std::string& label,
        const std::vector<bool>* physically_blocked = nullptr) const noexcept;

    void enterScanningGlobal(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterApproachingCoarse(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterAligningWrist(core::SteadyMs now_ms) noexcept;
    void enterPreGraspOffset(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterDescending(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterClosingClaw(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterLifting(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterMovingToDrop(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterPlacing(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterReleasingClaw(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterRetracting(core::SteadyMs now_ms, SkillStepOutput& out);
    void enterVerifyingPlace(core::SteadyMs now_ms, SkillStepOutput& out);
    void completePlacementCommit(core::SteadyMs now_ms, SkillStepOutput& out);
    SkillStepOutput evaluatePlaceVerification(const std::vector<GlobalTargetDet>& dets,
                                              core::SteadyMs now_ms);
    void enterReturningHome(core::SteadyMs now_ms, const std::string& tts, SkillStepOutput& out);
    void handleAlignmentFailure(core::SteadyMs now_ms, SkillStepOutput& out);
    bool isClawReadbackEmptyOrSlipped() const noexcept;
    void handleClawEmptyOrSlip(bool during_lift,
                               float measured_claw_deg,
                               core::SteadyMs now_ms,
                               SkillStepOutput& out);
    void resetToIdle() noexcept;

    const safety::SafetyGuard& safety_guard_;
    algo::HomographyMapper homography_;
    PickPlaceConfig cfg_;
    algo::VisualServoController servo_;
    int priority_ = kPriorityPickPlace;

    PickPlaceState state_ = PickPlaceState::kIdle;
    uint32_t next_cmd_seq_ = 1;
    uint32_t pending_cmd_seq_ = 0;
    bool scan_parked_ = false;
    bool holding_object_ = false;
    bool emit_session_ended_on_idle_ = false;

    core::ArmPose current_pose_{200.0f, 0.0f, 220.0f, -45.0f, 0.0f, -50.0f};
    core::ArmPose pending_target_pose_{};
    bool has_pending_target_pose_ = false;
    float latest_readback_claw_deg_ = -50.0f;
    bool has_claw_readback_ = false;
    bool verify_ready_ = false;
    int verify_missing_frames_ = 0;
    std::optional<float> last_verified_place_err_mm_;
    algo::DeskObstacleGrid obstacle_grid_;
    std::deque<algo::CorridorWaypoint3f> transit_waypoints_;
    std::optional<algo::SafeCorridorPlan> last_corridor_plan_;

    std::optional<ActiveTarget> active_target_;
    std::vector<bool> slot_occupied_;
    std::vector<algo::DeskPoint2f> skipped_targets_;

    core::SteadyMs state_entered_ms_ = 0;
    core::SteadyMs last_wrist_seen_ms_ = 0;
    core::SteadyMs last_align_step_ms_ = 0;
    int align_stable_count_ = 0;
    int align_step_count_ = 0;

    PickPlaceStats stats_{};
};

}  // namespace luma::skills
