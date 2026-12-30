#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/safety/safety_guard.hpp"

namespace luma::skills {

// ============================================================================
// 场景 1：床头暗光伴读精细状态机（8 态）
// 对应设计：14_LLD05_场景1床头伴读精细状态机.mmd
// ============================================================================
enum class ReadingState : uint8_t {
    kIdle = 0,               // 待机监听
    kOrienting = 1,          // 声源 DOA / 记忆先验转向寻人
    kObserving = 2,          // 3s 防抖与施密特滞回暗光判定
    kConfirmingVlm = 3,      // 异步 VLM 确认（超时自动降级本地规则）
    kApproaching = 4,        // L2 安全预检与避人头防眩光逼近
    kIlluminatingTrack = 5,  // 800ms 渐亮 + 20Hz 快环追书伴读
    kRetreating = 6,         // 停追踪 + 1.5s 缓暗关灯 + 安全回位
    kSafeFault = 7,          // 安全熔断静止保持（严禁盲目回 Home）
};

const char* readingStateName(ReadingState state) noexcept;

// ============================================================================
// M2 cognition 解耦纯值契约（不提前强耦合尚未实现的 AgentHarness / ModelProvider）
// ============================================================================
enum class VlmIntent : uint8_t {
    kNone = 0,
    kConfirmReading = 1,     // 确认在看书 -> 进入逼近伴读
    kDenyPlayingPhone = 2,   // 在玩手机或无需伴读 -> 不开灯退回待机
    kStopAssist = 3,         // 明确要求停止协助
};

struct VlmConfirmRequest {
    uint64_t request_epoch = 0;       // 发起时的状态机纪元号，用于丢弃过时回包
    core::SteadyMs created_ms = 0;
    core::SceneStateMsg scene_snapshot{};
    std::string trigger_reason;
};

struct VlmConfirmResult {
    uint64_t request_epoch = 0;
    VlmIntent intent = VlmIntent::kNone;
    bool degraded_to_fallback = false;
    std::string reply_tts;
};

// ============================================================================
// 语音控制输入事件（由 M0 app / KWS 前端投递）
// ============================================================================
enum class VoiceCommandType : uint8_t {
    kWake = 0,
    kStop = 1,
    kResume = 2,
    kTidyDesk = 3,
};

struct VoiceCommandEvent {
    core::SteadyMs timestamp_ms = 0;
    VoiceCommandType type = VoiceCommandType::kWake;
    bool has_doa = false;
    float doa_angle_deg = 0.0f;
};

// ============================================================================
// 单线程 Actor 模型单步输出（状态机自身零锁、零直接 IO，由 M0 app 统一派发总线）
// ============================================================================
struct ReadingStepOutput {
    ReadingState prev_state = ReadingState::kIdle;
    ReadingState curr_state = ReadingState::kIdle;
    std::vector<core::SkillCmdMsg> cmds;
    std::optional<VlmConfirmRequest> vlm_request;
    bool epoch_invalidated = false;

    bool transitioned() const noexcept { return prev_state != curr_state; }
};

// ============================================================================
// 场景 1 伴读参数配置
// ============================================================================
struct ReadingAssistConfig {
    float lux_dark_enter = 35.0f;           // 低于此照度进入暗光判定
    float lux_bright_exit = 80.0f;          // 高于此照度判定环境已足够亮（滞回差 45 lux）
    bool treat_missing_lux_as_dark = true;  // RK3588 未接 BH1750 时 ambient_lux < 0 按暗光允许测试
    int64_t orient_timeout_ms = 12000;      // 寻人超时时间
    int64_t observe_lost_timeout_ms = 5000; // 观察期目标连续丢失退出时间
    int64_t vlm_guard_timeout_ms = 5500;    // VLM 异步等待守护上限（超时降级本地规则）
    int64_t book_lost_confirm_ms = 18000;   // 伴读态合书防抖确认时间（防翻页/手部遮挡误关灯）
    int64_t person_lost_confirm_ms = 8000;  // 伴读态离席防抖确认时间（仅 require_person_during_tracking=true 生效）
    bool require_person_during_tracking = false;  // 书本优先：伴读期间见书即保灯，不因腕部近景看不见人而误关灯
    bool require_debounced_on_scene_trigger = false;  // 为 true 时仅在 3s 防抖 reading_debounced=1 或语音唤醒时激活，防 1 帧杂框误抢占
    int64_t retreat_timeout_ms = 4000;      // 回退等待 kHome 完成超时兜底
    int64_t fault_cooldown_ms = 10000;      // kSafeFault 自动冷却恢复时间
    uint32_t default_cmd_ttl_ms = 2000;     // 下发指令有效期 TTL
    uint8_t default_light_percent = 75;     // 默认伴读暖光亮度百分比
    uint16_t approach_duration_ms = 1400;   // 逼近书本位置插补时长
    uint16_t light_fade_in_ms = 800;        // 柔和渐亮时长
    uint16_t light_fade_out_ms = 1500;      // 柔和渐暗时长
    float lamp_above_book_mm = 210.0f;      // 灯头高于书本平面默认高度
    float lamp_side_offset_mm = 70.0f;      // 侧向偏移避开人眼直射眩光
    float lamp_pitch_deg = -75.0f;          // 灯头俯仰角
    float head_exclusion_radius_mm = 160.0f;// 人头三维球形防碰撞半径
    float default_prior_yaw_deg = 0.0f;     // 默认空间先验偏航角
    core::ArmPose fallback_reading_pose{180.0f, 20.0f, 250.0f, -65.0f, 0.0f, -30.0f};
};

// ============================================================================
// ReadingAssistSM：场景 1 床头暗光伴读状态机
//
// 职责与边界：
//   1. 严格运行在单线程事件泵中，自身无任何锁或线程创建；
//   2. 不直接依赖 HAL/串口/网络，只消费客观事实事件并产出标准化 SkillCmdMsg；
//   3. 通过 SafetyGuard 实施 L2 级目标位姿预检与避人头防眩光双侧选位；
//   4. 严格基于外部注入的 core::SteadyMs 推进计时（CS-004）。
// ============================================================================
class ReadingAssistSM {
public:
    explicit ReadingAssistSM(const safety::SafetyGuard& safety_guard,
                             ReadingAssistConfig cfg = {}) noexcept;

    ReadingAssistSM(const ReadingAssistSM&) = delete;
    ReadingAssistSM& operator=(const ReadingAssistSM&) = delete;

    ReadingState state() const noexcept { return state_; }
    bool isActive() const noexcept { return state_ != ReadingState::kIdle; }
    bool isDark() const noexcept { return is_dark_; }
    uint64_t currentEpoch() const noexcept { return epoch_; }
    uint32_t pendingMoveCmdSeq() const noexcept { return pending_move_cmd_seq_; }
    float priorYawDeg() const noexcept { return prior_yaw_deg_; }
    const ReadingAssistConfig& config() const noexcept { return cfg_; }

    // 注入来自 MemoryStore 的空间方位先验（自动钳位到底座 ID1 安全边界内）
    void setPriorYawDeg(float yaw_deg) noexcept;

    // 施密特滞回照度判定：<35 lux 进暗光，>80 lux 退暗光，[35,80] 保持当前态；
    // ambient_lux < 0 表示照度计未就绪，受 cfg_.treat_missing_lux_as_dark 控制。
    bool updateDarkState(float ambient_lux) noexcept;

    // L2 安全预检与避人头防眩光双侧选位：
    //   1. 若 book_3d.valid == 0，校验并返回 cfg_.fallback_reading_pose；
    //   2. 按 +Y（空旷侧优先）-> -Y（对侧）-> 正上方（无侧偏）构造候选位姿；
    //   3. 依次检查与有效 head_3d 的三维欧氏距离（>= head_exclusion_radius_mm）
    //      以及 SafetyGuard::validatePose(..., cfg_.approach_duration_ms)；
    //   4. 全部被拦截时 Fail-Closed 返回 std::nullopt。
    std::optional<core::ArmPose> selectSafeLampPose(const core::Point3f& book_3d,
                                                    const core::Point3f& head_3d) const;

    // 只读触发探测：用于 SkillRegistry 在不修改状态的前提下判断是否应激活/抢占
    bool wouldTriggerOnScene(const core::SceneStateMsg& scene) const noexcept;

    // 高优技能软抢占交接：作废当前 epoch、若正在追书则发 kTrackBookStop 并切回 kIdle，
    // 严格不发 kHome，避免机械臂先缩回再伸出的无谓抽搐。
    ReadingStepOutput forceSoftPreempt(core::SteadyMs now_ms);

    // 单线程事件泵入口（全部采用值返回输出命令与状态变更）
    ReadingStepOutput onSceneState(const core::SceneStateMsg& scene);
    ReadingStepOutput onVoiceCommand(const VoiceCommandEvent& voice);
    ReadingStepOutput onVlmResult(const VlmConfirmResult& result, core::SteadyMs now_ms);
    ReadingStepOutput onCmdAck(const core::SkillCmdAckMsg& ack);
    ReadingStepOutput onSafetyEvent(const core::SafetyEventMsg& safety_ev);
    ReadingStepOutput onTick(core::SteadyMs now_ms);

private:
    core::SkillCmdMsg makeCmd(core::SkillAction action, core::SteadyMs now_ms) noexcept;
    static void copyTts(core::SkillCmdMsg& cmd, const std::string& text) noexcept;
    void transitionTo(ReadingState next, core::SteadyMs now_ms) noexcept;
    void enterRetreating(ReadingStepOutput& out,
                         core::SteadyMs now_ms,
                         const std::string& goodbye_tts = {});

    const safety::SafetyGuard& safety_guard_;
    ReadingAssistConfig cfg_{};
    ReadingState state_ = ReadingState::kIdle;
    core::SteadyMs state_entered_ms_ = 0;

    // 使用 optional 明确区分“尚未丢失”与“时间戳恰好为 0”
    std::optional<core::SteadyMs> observe_lost_since_ms_;
    std::optional<core::SteadyMs> book_lost_since_ms_;
    std::optional<core::SteadyMs> person_lost_since_ms_;

    uint64_t epoch_ = 1;
    uint32_t cmd_seq_ = 1;
    uint32_t pending_orient_cmd_seq_ = 0;
    uint32_t pending_move_cmd_seq_ = 0;
    uint32_t pending_retreat_cmd_seq_ = 0;
    uint64_t pending_vlm_epoch_ = 0;

    std::string pending_reply_tts_;
    core::SceneStateMsg latest_scene_{};
    bool is_dark_ = false;
    float prior_yaw_deg_ = 0.0f;
};

}  // namespace luma::skills
