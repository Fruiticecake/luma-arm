#include "luma/skills/reading_assist_skill.hpp"

#include <utility>

namespace luma::skills {

ReadingAssistSkill::ReadingAssistSkill(const safety::SafetyGuard& safety_guard,
                                       ReadingAssistConfig cfg,
                                       int priority) noexcept
    : sm_(safety_guard, cfg), priority_(priority) {}

bool ReadingAssistSkill::wantsActivateOnScene(const core::SceneStateMsg& scene) const noexcept {
    return !sm_.isActive() && sm_.wouldTriggerOnScene(scene);
}

bool ReadingAssistSkill::wantsActivateOnVoice(const VoiceCommandEvent& voice) const noexcept {
    return !sm_.isActive() && voice.type == VoiceCommandType::kWake;
}

SkillStepOutput ReadingAssistSkill::convertOutput(ReadingStepOutput raw,
                                                  core::SteadyMs now_ms,
                                                  bool allow_natural_end_event) {
    SkillStepOutput out{};
    out.cmds = std::move(raw.cmds);
    out.vlm_request = std::move(raw.vlm_request);
    out.epoch_invalidated = raw.epoch_invalidated;

    if (raw.curr_state == ReadingState::kIlluminatingTrack) {
        session_illuminated_ = true;
        natural_retreat_pending_ = false;
    }

    if (allow_natural_end_event && raw.prev_state == ReadingState::kIlluminatingTrack &&
        raw.curr_state == ReadingState::kRetreating && session_illuminated_) {
        natural_retreat_pending_ = true;
    }

    if (raw.curr_state == ReadingState::kIdle) {
        if (natural_retreat_pending_ && session_illuminated_) {
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kReadingSessionEnded;
            ev.timestamp_ms = now_ms;
            ev.source_skill = name();
            ev.detail = "reading_session_completed";
            out.domain_events.push_back(std::move(ev));
        }
        session_illuminated_ = false;
        natural_retreat_pending_ = false;
    } else if (raw.curr_state == ReadingState::kSafeFault) {
        session_illuminated_ = false;
        natural_retreat_pending_ = false;
    }

    return out;
}

SkillStepOutput ReadingAssistSkill::onSceneState(const core::SceneStateMsg& scene) {
    return convertOutput(sm_.onSceneState(scene), scene.timestamp_ms, true);
}

SkillStepOutput ReadingAssistSkill::onVoiceCommand(const VoiceCommandEvent& voice) {
    if (voice.type == VoiceCommandType::kStop) {
        natural_retreat_pending_ = false;
    }
    return convertOutput(sm_.onVoiceCommand(voice), voice.timestamp_ms, false);
}

SkillStepOutput ReadingAssistSkill::onVlmResult(const VlmConfirmResult& result,
                                                core::SteadyMs now_ms) {
    return convertOutput(sm_.onVlmResult(result, now_ms), now_ms, false);
}

SkillStepOutput ReadingAssistSkill::onCmdAck(const core::SkillCmdAckMsg& ack) {
    return convertOutput(sm_.onCmdAck(ack), ack.timestamp_ms, false);
}

SkillStepOutput ReadingAssistSkill::onTick(core::SteadyMs now_ms) {
    return convertOutput(sm_.onTick(now_ms), now_ms, true);
}

SkillStepOutput ReadingAssistSkill::onPreempted(PreemptReason reason, core::SteadyMs now_ms) {
    natural_retreat_pending_ = false;
    switch (reason) {
        case PreemptReason::kPreemptedByHigherSkill: {
            const bool was_lit = (sm_.state() == ReadingState::kIlluminatingTrack);
            session_illuminated_ = false;
            auto out = convertOutput(sm_.forceSoftPreempt(now_ms), now_ms, false);
            if (was_lit) {
                core::SkillCmdMsg light_off{};
                light_off.issued_ms = now_ms;
                light_off.ttl_ms = sm_.config().default_cmd_ttl_ms;
                light_off.action = core::SkillAction::kSetLightPwm;
                light_off.tcp_type = core::TcpType::kLamp;
                light_off.light_percent = 0;
                light_off.light_fade_ms = 300;
                out.cmds.push_back(light_off);
            }
            return out;
        }
        case PreemptReason::kUserStop:
            return convertOutput(
                sm_.onVoiceCommand(VoiceCommandEvent{now_ms, VoiceCommandType::kStop, false, 0.0f}),
                now_ms, false);
        case PreemptReason::kSafetyFault: {
            session_illuminated_ = false;
            auto out = convertOutput(sm_.forceSoftPreempt(now_ms), now_ms, false);
            core::SkillCmdMsg stop_cmd{};
            stop_cmd.issued_ms = now_ms;
            stop_cmd.ttl_ms = sm_.config().default_cmd_ttl_ms;
            stop_cmd.action = core::SkillAction::kStop;
            stop_cmd.tcp_type = core::TcpType::kLamp;
            out.cmds.push_back(stop_cmd);
            return out;
        }
    }
    return {};
}

}  // namespace luma::skills
