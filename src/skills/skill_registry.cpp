#include "luma/skills/skill_registry.hpp"

#include <algorithm>
#include <utility>

namespace luma::skills {

namespace {

constexpr std::size_t kMaxInFlightCmds = 64;

}  // namespace

SkillRegistry::SkillRegistry(SkillRegistryConfig cfg) noexcept : cfg_(cfg) {}

core::Status SkillRegistry::registerSkill(std::unique_ptr<ISkill> skill) {
    if (!skill) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "null skill");
    }
    const std::string skill_name = skill->name();
    if (skill_name.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty skill name");
    }
    for (const auto& existing : skills_) {
        if (existing->name() == skill_name) {
            return core::Status::Error(core::ErrorCode::kAlreadyExists,
                                       "duplicate skill name: " + skill_name);
        }
    }

    skills_.push_back(std::move(skill));
    std::stable_sort(skills_.begin(), skills_.end(),
                     [](const std::unique_ptr<ISkill>& a, const std::unique_ptr<ISkill>& b) {
                         return a->priority() > b->priority();
                     });
    return core::Status::Ok();
}

std::string SkillRegistry::activeSkillName() const {
    return (active_skill_ != nullptr) ? active_skill_->name() : std::string();
}

const char* SkillRegistry::activeSkillStateName() const noexcept {
    if (safety_fault_) {
        return "kSafeFault";
    }
    return (active_skill_ != nullptr) ? active_skill_->stateName() : "kIdle";
}

int SkillRegistry::activeSkillPriority() const noexcept {
    if (safety_fault_) {
        return kPrioritySafetyFault;
    }
    return (active_skill_ != nullptr) ? active_skill_->priority() : 0;
}

core::SkillCmdMsg SkillRegistry::makeRegistryCmd(core::SkillAction action,
                                                 core::SteadyMs now_ms) noexcept {
    core::SkillCmdMsg cmd{};
    cmd.cmd_seq = next_global_cmd_seq_++;
    cmd.issued_ms = now_ms;
    cmd.ttl_ms = cfg_.default_cmd_ttl_ms;
    cmd.action = action;
    cmd.tcp_type = core::TcpType::kLamp;
    return cmd;
}

void SkillRegistry::invalidatePendingState() noexcept {
    ++registry_epoch_;
    pending_vlm_.reset();
    inflight_cmds_.clear();
}

void SkillRegistry::stampOutgoingOutput(ISkill* owner,
                                        SkillStepOutput& skill_out,
                                        SkillStepOutput& merged) {
    if (skill_out.epoch_invalidated) {
        ++registry_epoch_;
        pending_vlm_.reset();
        merged.epoch_invalidated = true;
    }

    for (auto& cmd : skill_out.cmds) {
        const uint32_t local_seq = cmd.cmd_seq;
        const uint32_t global_seq = next_global_cmd_seq_++;
        cmd.cmd_seq = global_seq;
        if (owner != nullptr) {
            if (inflight_cmds_.size() >= kMaxInFlightCmds) {
                inflight_cmds_.pop_front();
            }
            inflight_cmds_.push_back(InFlightCmd{global_seq, local_seq, owner});
        }
        merged.cmds.push_back(cmd);
    }

    if (skill_out.vlm_request.has_value()) {
        auto req = std::move(*skill_out.vlm_request);
        const uint64_t local_epoch = req.request_epoch;
        const uint64_t global_epoch = ++registry_epoch_;
        req.request_epoch = global_epoch;
        pending_vlm_ = PendingVlm{owner, global_epoch, local_epoch};
        merged.vlm_request = std::move(req);
    }

    for (auto& ev : skill_out.domain_events) {
        merged.domain_events.push_back(std::move(ev));
    }
}

void SkillRegistry::finalizeActiveSkillStep(ISkill* prev_owner,
                                            SkillStepOutput& skill_out,
                                            SkillStepOutput& merged) {
    if (active_skill_ != nullptr && !active_skill_->isActive()) {
        active_skill_ = nullptr;
        // 堵死 ABA 幽灵包漏洞：技能自然退出后立即作废上一轮在途 Ack 与 VLM epoch，
        // 防止同一技能对象稍后重激活时被旧轮次迟到回包穿透。
        invalidatePendingState();
        merged.epoch_invalidated = true;
    }
    stampOutgoingOutput(active_skill_ != nullptr ? prev_owner : nullptr, skill_out, merged);
    if (active_skill_ == nullptr && !merged.domain_events.empty()) {
        dispatchDomainEvents(merged.domain_events, merged);
    }
}

void SkillRegistry::appendSanitizedPreemptOutput(ISkill* owner,
                                                 PreemptReason reason,
                                                 SkillStepOutput raw_out,
                                                 SkillStepOutput& merged) {
    // 纵深防御过滤：
    // - kPreemptedByHigherSkill（软交接）：严禁残余 kHome 引发先缩回再伸出的机械臂抽搐；
    // - kSafetyFault（物理熔断）：绝对严禁 kHome / kMovePose / kLookAtYaw，防止碰撞二次伤害。
    raw_out.cmds.erase(
        std::remove_if(raw_out.cmds.begin(), raw_out.cmds.end(),
                       [reason](const core::SkillCmdMsg& cmd) {
                           if (reason == PreemptReason::kPreemptedByHigherSkill) {
                               return cmd.action == core::SkillAction::kHome;
                           }
                           if (reason == PreemptReason::kSafetyFault) {
                               return cmd.action == core::SkillAction::kHome ||
                                      cmd.action == core::SkillAction::kMovePose ||
                                      cmd.action == core::SkillAction::kLookAtYaw ||
                                      cmd.action == core::SkillAction::kTrackBookStart;
                           }
                           return false;
                       }),
        raw_out.cmds.end());

    // 抢占清理阶段绝不新发 VLM 请求
    raw_out.vlm_request.reset();

    // kUserStop 允许技能进入异步 kRetreating 并等待 kHome Ack，保留其新发 cmd_seq 映射；
    // 其余两种抢占已彻底撤权，不再为旧技能追踪 Ack。
    ISkill* cmd_owner = (reason == PreemptReason::kUserStop) ? owner : nullptr;
    stampOutgoingOutput(cmd_owner, raw_out, merged);
}

void SkillRegistry::dispatchDomainEvents(std::vector<SkillDomainEvent> events,
                                         SkillStepOutput& merged) {
    if (safety_fault_ || active_skill_ != nullptr || events.empty()) {
        return;
    }

    for (const auto& ev : events) {
        if (active_skill_ != nullptr) {
            break;
        }
        // skills_ 已按 priority() 降序排列，首命中即为最高优响应者
        for (const auto& candidate : skills_) {
            if (candidate->name() == ev.source_skill || candidate->isActive()) {
                continue;
            }
            if (candidate->wantsActivateOnDomainEvent(ev)) {
                auto out = candidate->onDomainEvent(ev);
                if (candidate->isActive()) {
                    active_skill_ = candidate.get();
                    ++stats_.activations;
                    ++stats_.domain_handoffs;
                }
                stampOutgoingOutput(active_skill_, out, merged);
                break;
            }
        }
    }
}

SkillStepOutput SkillRegistry::onSceneState(const core::SceneStateMsg& scene) {
    SkillStepOutput merged{};
    if (safety_fault_) {
        return merged;
    }

    // 1. 探测是否有严格更高优先级的空闲技能需要激活/抢占（先尊重活跃技能的防抢占保护）
    const bool can_preempt_active =
        (active_skill_ == nullptr) || active_skill_->canBePreemptedByScene();
    const int cur_prio = (active_skill_ != nullptr) ? active_skill_->priority() : -1000000;
    ISkill* preemptor = nullptr;
    if (can_preempt_active) {
        for (const auto& candidate : skills_) {
            if (candidate.get() == active_skill_) {
                break;  // skills_ 降序排列，后续优先级均 <= 当前活跃技能
            }
            if (candidate->priority() > cur_prio && !candidate->isActive() &&
                candidate->wantsActivateOnScene(scene)) {
                preemptor = candidate.get();
                break;
            }
        }
    }

    if (preemptor != nullptr) {
        if (active_skill_ != nullptr) {
            auto pre_out = active_skill_->onPreempted(PreemptReason::kPreemptedByHigherSkill,
                                                      scene.timestamp_ms);
            invalidatePendingState();
            merged.epoch_invalidated = true;
            appendSanitizedPreemptOutput(active_skill_, PreemptReason::kPreemptedByHigherSkill,
                                         std::move(pre_out), merged);
            active_skill_ = nullptr;
            ++stats_.preemptions;
        }
        auto act_out = preemptor->onSceneState(scene);
        if (preemptor->isActive()) {
            active_skill_ = preemptor;
            ++stats_.activations;
        }
        stampOutgoingOutput(active_skill_, act_out, merged);
        if (active_skill_ == nullptr && !merged.domain_events.empty()) {
            dispatchDomainEvents(merged.domain_events, merged);
        }
        return merged;
    }

    // 2. 无抢占，转发给当前唯一活跃技能
    if (active_skill_ != nullptr) {
        auto out = active_skill_->onSceneState(scene);
        finalizeActiveSkillStep(active_skill_, out, merged);
    }

    return merged;
}

SkillStepOutput SkillRegistry::onVoiceCommand(const VoiceCommandEvent& voice) {
    SkillStepOutput merged{};

    // 物理熔断态（优先级 100）：忽略一切普通唤醒与停止，仅允许显式 kResume 或 onSafetyCleared 复位归位
    if (safety_fault_) {
        if (voice.type == VoiceCommandType::kResume) {
            return onSafetyCleared(voice.timestamp_ms);
        }
        return merged;
    }

    if (voice.type == VoiceCommandType::kStop) {
        if (active_skill_ != nullptr) {
            ISkill* victim = active_skill_;
            auto pre_out = victim->onPreempted(PreemptReason::kUserStop, voice.timestamp_ms);
            invalidatePendingState();
            merged.epoch_invalidated = true;
            appendSanitizedPreemptOutput(victim, PreemptReason::kUserStop, std::move(pre_out),
                                         merged);
            if (!victim->isActive()) {
                active_skill_ = nullptr;
            }
            ++stats_.preemptions;
        }
        return merged;
    }

    if (voice.type == VoiceCommandType::kWake) {
        const bool can_preempt_active =
            (active_skill_ == nullptr) || active_skill_->canBePreemptedByVoice(voice.type);
        const int cur_prio = (active_skill_ != nullptr) ? active_skill_->priority() : -1000000;
        ISkill* preemptor = nullptr;
        if (can_preempt_active) {
            for (const auto& candidate : skills_) {
                if (candidate.get() == active_skill_) {
                    break;
                }
                if (candidate->priority() > cur_prio && !candidate->isActive() &&
                    candidate->wantsActivateOnVoice(voice)) {
                    preemptor = candidate.get();
                    break;
                }
            }
        }

        if (preemptor != nullptr) {
            if (active_skill_ != nullptr) {
                auto pre_out = active_skill_->onPreempted(PreemptReason::kPreemptedByHigherSkill,
                                                          voice.timestamp_ms);
                invalidatePendingState();
                merged.epoch_invalidated = true;
                appendSanitizedPreemptOutput(active_skill_, PreemptReason::kPreemptedByHigherSkill,
                                             std::move(pre_out), merged);
                active_skill_ = nullptr;
                ++stats_.preemptions;
            }
            auto act_out = preemptor->onVoiceCommand(voice);
            if (preemptor->isActive()) {
                active_skill_ = preemptor;
                ++stats_.activations;
            }
            stampOutgoingOutput(active_skill_, act_out, merged);
            return merged;
        }
    } else if (voice.type != VoiceCommandType::kResume) {
        // 显式指向型语音指令（如 kTidyDesk「整理桌面」）：
        // 若当前活跃技能允许被该语音意图软抢占，则按显式用户意图软交接给对应技能
        const bool can_preempt_active =
            (active_skill_ == nullptr) || active_skill_->canBePreemptedByVoice(voice.type);
        ISkill* preemptor = nullptr;
        if (can_preempt_active) {
            for (const auto& candidate : skills_) {
                if (!candidate->isActive() && candidate->isExplicitVoiceTrigger(voice.type) &&
                    candidate->wantsActivateOnVoice(voice)) {
                    preemptor = candidate.get();
                    break;
                }
            }
        }

        if (preemptor != nullptr) {
            if (active_skill_ != nullptr) {
                auto pre_out = active_skill_->onPreempted(PreemptReason::kPreemptedByHigherSkill,
                                                          voice.timestamp_ms);
                invalidatePendingState();
                merged.epoch_invalidated = true;
                appendSanitizedPreemptOutput(active_skill_, PreemptReason::kPreemptedByHigherSkill,
                                             std::move(pre_out), merged);
                active_skill_ = nullptr;
                ++stats_.preemptions;
            }
            auto act_out = preemptor->onVoiceCommand(voice);
            if (preemptor->isActive()) {
                active_skill_ = preemptor;
                ++stats_.activations;
            }
            stampOutgoingOutput(active_skill_, act_out, merged);
            if (active_skill_ == nullptr && !merged.domain_events.empty()) {
                dispatchDomainEvents(merged.domain_events, merged);
            }
            return merged;
        }
    }

    if (active_skill_ != nullptr) {
        auto out = active_skill_->onVoiceCommand(voice);
        finalizeActiveSkillStep(active_skill_, out, merged);
    }

    return merged;
}

SkillStepOutput SkillRegistry::onDeskObjects(const core::DeskObjectsMsg& objects) {
    SkillStepOutput merged{};
    if (safety_fault_ || active_skill_ == nullptr) {
        return merged;
    }
    auto out = active_skill_->onDeskObjects(objects);
    finalizeActiveSkillStep(active_skill_, out, merged);
    return merged;
}

SkillStepOutput SkillRegistry::onWristTargetOffset(const core::BookOffsetMsg& offset) {
    SkillStepOutput merged{};
    if (safety_fault_ || active_skill_ == nullptr) {
        return merged;
    }
    auto out = active_skill_->onWristTargetOffset(offset);
    finalizeActiveSkillStep(active_skill_, out, merged);
    return merged;
}

void SkillRegistry::syncArmPose(const core::ArmPose& pose) noexcept {
    for (const auto& skill : skills_) {
        skill->syncArmPose(pose);
    }
}

SkillStepOutput SkillRegistry::onVlmResult(const VlmConfirmResult& result,
                                           core::SteadyMs now_ms) {
    SkillStepOutput merged{};
    if (safety_fault_ || active_skill_ == nullptr || !pending_vlm_.has_value() ||
        pending_vlm_->owner != active_skill_ || pending_vlm_->registry_epoch != result.request_epoch) {
        ++stats_.stale_vlm_dropped;
        return merged;
    }

    VlmConfirmResult mapped = result;
    mapped.request_epoch = pending_vlm_->skill_epoch;
    pending_vlm_.reset();

    auto out = active_skill_->onVlmResult(mapped, now_ms);
    finalizeActiveSkillStep(active_skill_, out, merged);
    return merged;
}

SkillStepOutput SkillRegistry::onCmdAck(const core::SkillCmdAckMsg& ack) {
    SkillStepOutput merged{};
    if (safety_fault_ || active_skill_ == nullptr) {
        ++stats_.stale_ack_dropped;
        return merged;
    }

    auto it = std::find_if(inflight_cmds_.begin(), inflight_cmds_.end(),
                           [&](const InFlightCmd& item) { return item.global_seq == ack.cmd_seq; });
    if (it == inflight_cmds_.end() || it->owner != active_skill_) {
        ++stats_.stale_ack_dropped;
        return merged;
    }

    core::SkillCmdAckMsg mapped = ack;
    mapped.cmd_seq = it->skill_seq;
    inflight_cmds_.erase(it);

    auto out = active_skill_->onCmdAck(mapped);
    finalizeActiveSkillStep(active_skill_, out, merged);
    return merged;
}

SkillStepOutput SkillRegistry::onSafetyEvent(const core::SafetyEventMsg& safety_ev) {
    SkillStepOutput merged{};
    if (safety_ev.severity < 2) {
        return merged;
    }

    // 物理熔断为绝对最高优先级（100）：立即夺权、原地 kStop、严禁 kHome
    invalidatePendingState();
    merged.epoch_invalidated = true;

    if (active_skill_ != nullptr) {
        ISkill* victim = active_skill_;
        auto pre_out = victim->onPreempted(PreemptReason::kSafetyFault, safety_ev.timestamp_ms);
        appendSanitizedPreemptOutput(victim, PreemptReason::kSafetyFault, std::move(pre_out),
                                     merged);
        active_skill_ = nullptr;
        ++stats_.preemptions;
    }

    const bool already_has_stop = std::any_of(
        merged.cmds.begin(), merged.cmds.end(),
        [](const core::SkillCmdMsg& c) { return c.action == core::SkillAction::kStop; });
    if (!already_has_stop) {
        merged.cmds.push_back(makeRegistryCmd(core::SkillAction::kStop, safety_ev.timestamp_ms));
    }

    safety_fault_ = true;
    safety_review_requested_ = false;
    safety_fault_entered_ms_ = safety_ev.timestamp_ms;
    ++stats_.safety_faults;
    return merged;
}

SkillStepOutput SkillRegistry::onSafetyCleared(core::SteadyMs now_ms) {
    SkillStepOutput merged{};
    if (!safety_fault_) {
        return merged;
    }
    safety_fault_ = false;
    safety_review_requested_ = false;
    merged.cmds.push_back(makeRegistryCmd(core::SkillAction::kHome, now_ms));
    return merged;
}

SkillStepOutput SkillRegistry::onTick(core::SteadyMs now_ms) {
    SkillStepOutput merged{};
    if (safety_fault_) {
        // 等待期满不盲目 kHome，只触发一次全景摄像头安全复检请求交由 Brain 决策
        if (!safety_review_requested_ &&
            (now_ms - safety_fault_entered_ms_) >= cfg_.safety_review_delay_ms) {
            safety_review_requested_ = true;
            ++stats_.safety_reviews_requested;
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kSafetyReviewRequested;
            ev.timestamp_ms = now_ms;
            ev.source_skill = "SkillRegistry";
            ev.detail = "safety_fault_panoramic_review";
            merged.domain_events.push_back(std::move(ev));
        }
        return merged;
    }

    if (active_skill_ != nullptr) {
        auto out = active_skill_->onTick(now_ms);
        finalizeActiveSkillStep(active_skill_, out, merged);
    }
    return merged;
}

}  // namespace luma::skills
