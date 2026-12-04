#pragma once

#include <string>

#include "luma/skills/reading_assist_sm.hpp"
#include "luma/skills/skill.hpp"

namespace luma::skills {

// ============================================================================
// ReadingAssistSkill：将 V1 ReadingAssistSM 无损适配为 V2 ISkill 顶层技能
//
// 关键行为：
//   - 默认优先级 kPriorityReadingAssist (60)；
//   - 仅当经历真实伴读（kIlluminatingTrack）且因自然合书/环境变亮退回 kIdle 时，
//     发布客观领域事件 SkillDomainEventType::kReadingSessionEnded，供下游空闲技能响应；
//   - 支持 kPreemptedByHigherSkill（软交接不发 kHome）、kUserStop（优雅退场）、
//     kSafetyFault（原地熔断严禁 kHome）三种分级清理语义。
// ============================================================================
class ReadingAssistSkill final : public ISkill {
public:
    explicit ReadingAssistSkill(const safety::SafetyGuard& safety_guard,
                                ReadingAssistConfig cfg = {},
                                int priority = kPriorityReadingAssist) noexcept;

    std::string name() const override { return "reading_assist"; }
    int priority() const noexcept override { return priority_; }
    bool isActive() const noexcept override { return sm_.isActive(); }
    const char* stateName() const noexcept override { return readingStateName(sm_.state()); }

    ReadingState readingState() const noexcept { return sm_.state(); }
    ReadingAssistSM& stateMachine() noexcept { return sm_; }
    const ReadingAssistSM& stateMachine() const noexcept { return sm_; }

    bool wantsActivateOnScene(const core::SceneStateMsg& scene) const noexcept override;
    bool wantsActivateOnVoice(const VoiceCommandEvent& voice) const noexcept override;

    SkillStepOutput onSceneState(const core::SceneStateMsg& scene) override;
    SkillStepOutput onVoiceCommand(const VoiceCommandEvent& voice) override;
    SkillStepOutput onVlmResult(const VlmConfirmResult& result, core::SteadyMs now_ms) override;
    SkillStepOutput onCmdAck(const core::SkillCmdAckMsg& ack) override;
    SkillStepOutput onTick(core::SteadyMs now_ms) override;
    SkillStepOutput onPreempted(PreemptReason reason, core::SteadyMs now_ms) override;

private:
    SkillStepOutput convertOutput(ReadingStepOutput raw,
                                  core::SteadyMs now_ms,
                                  bool allow_natural_end_event);

    ReadingAssistSM sm_;
    int priority_ = kPriorityReadingAssist;
    bool session_illuminated_ = false;
    bool natural_retreat_pending_ = false;
};

}  // namespace luma::skills
