#pragma once

#include <array>
#include <cstdint>
#include <string>

#include "luma/core/types.hpp"
#include "luma/safety/safety_guard.hpp"
#include "luma/skills/skill.hpp"

namespace luma::skills {

// ============================================================================
// Stage 2.4：合书后主动寻人交互技能（PostReadingCuriositySkill，优先级 40）
//
// 用户主导定稿流程：
//   kReadingSessionEnded 触发 -> kSearchingUser（3 角度小幅巡检找人）
//     ├─ 扫完无人 -> 4C 离席静默低功耗 kRetreating（0 语音、安静 kHome）
//     └─ 发现人 -> kObservingUser（连续人+手机满 60s 才触发）-> kConfirmingVlm
//           └─ 确认刷手机 -> 两段式 4A：
//                第 1 段 kPlayfulGaze（无声歪头凝视 3s，若放下手机则克制静默退场）
//                第 2 段 kPlayfulRemind（3s 后仍在刷 -> 开口提醒 -> kRetreating）
// ============================================================================
enum class CuriosityState : uint8_t {
    kIdle = 0,
    kSearchingUser = 1,
    kObservingUser = 2,
    kConfirmingVlm = 3,
    kPlayfulGaze = 4,
    kPlayfulRemind = 5,
    kRetreating = 6,
};

const char* curiosityStateName(CuriosityState state) noexcept;

struct PostReadingCuriosityConfig {
    std::array<float, 3> scan_yaws_deg{-20.0f, 0.0f, 20.0f};  // 左右小幅巡检 3 角度（受 ID1<=+28° 约束）
    int64_t scan_dwell_ms = 2000;          // 每个巡检角度停留观察时长
    int64_t phone_confirm_ms = 60000;      // 连续人+手机满 60s 才触发 VLM 思考（防误扰）
    int64_t phone_dropout_grace_ms = 1200; // 短暂人/手机漏检抖动宽限窗，避免 1~2 帧 NPU 漏检清零计时
    int64_t person_lost_ms = 8000;         // 观察期连续无人判定离席静默退场
    int64_t observe_max_ms = 90000;        // 发呆/非刷手机最大观察上限，超时静默退场
    int64_t vlm_guard_timeout_ms = 5500;   // VLM 异步等待守护上限（超时降级本地规则）
    int64_t gaze_hold_ms = 3000;           // 两段式第 1 段：无声歪头凝视持续时间
    int64_t remind_hold_ms = 2000;         // 两段式第 2 段：播报后停留时间
    int64_t retreat_timeout_ms = 4000;     // kHome 回位超时保护
    uint32_t default_cmd_ttl_ms = 2000;
    float playful_tilt_roll_deg = 18.0f;   // 俏皮歪头滚转角
    core::ArmPose gaze_base_pose{200.0f, 0.0f, 230.0f, -15.0f, 18.0f, -45.0f};
    std::string fallback_remind_tts = "书刚合上就刷这么久手机呀，记得早点休息哦";
};

class PostReadingCuriositySkill final : public ISkill {
public:
    explicit PostReadingCuriositySkill(const safety::SafetyGuard& safety_guard,
                                       PostReadingCuriosityConfig cfg = {});

    std::string name() const override { return "post_reading_curiosity"; }
    int priority() const noexcept override { return kPriorityPostReadingCuriosity; }
    bool isActive() const noexcept override { return state_ != CuriosityState::kIdle; }
    const char* stateName() const noexcept override { return curiosityStateName(state_); }
    CuriosityState curiosityState() const noexcept { return state_; }

    bool wantsActivateOnDomainEvent(const SkillDomainEvent& ev) const noexcept override;

    SkillStepOutput onSceneState(const core::SceneStateMsg& scene) override;
    SkillStepOutput onVoiceCommand(const VoiceCommandEvent& voice) override;
    SkillStepOutput onDomainEvent(const SkillDomainEvent& ev) override;
    SkillStepOutput onVlmResult(const VlmConfirmResult& result, core::SteadyMs now_ms) override;
    SkillStepOutput onCmdAck(const core::SkillCmdAckMsg& ack) override;
    SkillStepOutput onTick(core::SteadyMs now_ms) override;
    SkillStepOutput onPreempted(PreemptReason reason, core::SteadyMs now_ms) override;

private:
    core::SkillCmdMsg makeCmd(core::SkillAction action, core::SteadyMs now_ms) noexcept;
    float clampYawDeg(float raw_deg) const noexcept;
    void enterPlayfulGaze(core::SteadyMs now_ms, const std::string& vlm_tts, SkillStepOutput& out);
    void enterRetreating(core::SteadyMs now_ms, SkillStepOutput& out);
    void resetToIdle() noexcept;

    const safety::SafetyGuard& safety_guard_;
    PostReadingCuriosityConfig cfg_;

    CuriosityState state_ = CuriosityState::kIdle;
    uint32_t next_cmd_seq_ = 1;
    uint64_t epoch_ = 1;
    uint32_t pending_home_seq_ = 0;

    std::size_t scan_index_ = 0;
    core::SteadyMs state_entered_ms_ = 0;
    core::SteadyMs scan_step_entered_ms_ = 0;
    core::SteadyMs phone_since_ms_ = 0;
    core::SteadyMs phone_lost_since_ms_ = 0;
    core::SteadyMs person_lost_since_ms_ = 0;

    bool last_has_person_ = false;
    bool last_has_phone_ = false;
    core::SceneStateMsg last_scene_{};
    std::string pending_remind_tts_;
};

}  // namespace luma::skills
