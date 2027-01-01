#pragma once

#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/skills/skill.hpp"

namespace luma::skills {

struct SkillRegistryConfig {
    int64_t safety_review_delay_ms = 5000;  // 物理安全熔断后触发全景视觉复检的默认等待时间
    uint32_t default_cmd_ttl_ms = 2000;     // 仲裁器生成 kStop / kHome 的默认 TTL
};

struct SkillRegistryStats {
    uint64_t activations = 0;
    uint64_t preemptions = 0;
    uint64_t domain_handoffs = 0;
    uint64_t safety_faults = 0;
    uint64_t safety_reviews_requested = 0;
    uint64_t stale_vlm_dropped = 0;
    uint64_t stale_ack_dropped = 0;
};

// ============================================================================
// SkillRegistry：单线程零锁顶层技能仲裁器（对应 ADR-V2-001）
//
// 强保证 3 条系统不变量：
//   1. 唯一方向盘：任意时刻至多只有 1 个 ISkill 处于 Active 并持有机械臂/台灯控制权；
//   2. 物理熔断最高优（100）：SafetyEvent(severity>=2) 立即抢占一切技能与语音唤醒，
//      原地 kStop 且绝不发 kHome；等待期满仅触发 kSafetyReviewRequested 交由 Brain
//      经全景摄像头复检，仅在 onSafetyCleared() 或显式语音 kResume 确认后才解除并 kHome；
//   3. 无幽灵指令：仲裁器统一接管全局 request_epoch 与全局 cmd_seq 映射；
//      任何抢占/喊停/熔断/自然退出瞬间立即作废旧 epoch 与在途 seq（防 ABA 穿透），
//      迟到 VLM/Ack 100% 静默丢弃。
// ============================================================================
class SkillRegistry {
public:
    explicit SkillRegistry(SkillRegistryConfig cfg = {}) noexcept;

    SkillRegistry(const SkillRegistry&) = delete;
    SkillRegistry& operator=(const SkillRegistry&) = delete;

    // 注册顶层技能（按 priority() 降序维护；重名或空指针返回错误）
    core::Status registerSkill(std::unique_ptr<ISkill> skill);

    std::size_t skillCount() const noexcept { return skills_.size(); }
    bool inSafetyFault() const noexcept { return safety_fault_; }
    bool safetyReviewRequested() const noexcept { return safety_fault_ && safety_review_requested_; }
    bool hasActiveSkill() const noexcept { return active_skill_ != nullptr; }
    bool isHoldingObject() const noexcept {
        return active_skill_ != nullptr && active_skill_->isHoldingObject();
    }
    std::string activeSkillName() const;
    const char* activeSkillStateName() const noexcept;
    int activeSkillPriority() const noexcept;
    uint64_t currentEpoch() const noexcept { return registry_epoch_; }
    SkillRegistryStats stats() const noexcept { return stats_; }

    // 全部为单线程事件泵入口（零内部锁，纯值返回）
    SkillStepOutput onSceneState(const core::SceneStateMsg& scene);
    SkillStepOutput onDeskObjects(const core::DeskObjectsMsg& objects);
    SkillStepOutput onWristTargetOffset(const core::BookOffsetMsg& offset);
    void syncArmPose(const core::ArmPose& pose) noexcept;
    SkillStepOutput onVoiceCommand(const VoiceCommandEvent& voice);
    SkillStepOutput onVlmResult(const VlmConfirmResult& result, core::SteadyMs now_ms);
    SkillStepOutput onCmdAck(const core::SkillCmdAckMsg& ack);
    SkillStepOutput onSafetyEvent(const core::SafetyEventMsg& safety_ev);
    SkillStepOutput onSafetyCleared(core::SteadyMs now_ms);
    SkillStepOutput onTick(core::SteadyMs now_ms);

private:
    struct PendingVlm {
        ISkill* owner = nullptr;
        uint64_t registry_epoch = 0;
        uint64_t skill_epoch = 0;
    };

    struct InFlightCmd {
        uint32_t global_seq = 0;
        uint32_t skill_seq = 0;
        ISkill* owner = nullptr;
    };

    core::SkillCmdMsg makeRegistryCmd(core::SkillAction action, core::SteadyMs now_ms) noexcept;
    void invalidatePendingState() noexcept;
    void stampOutgoingOutput(ISkill* owner, SkillStepOutput& skill_out, SkillStepOutput& merged);
    void finalizeActiveSkillStep(ISkill* prev_owner,
                                 SkillStepOutput& skill_out,
                                 SkillStepOutput& merged);
    void dispatchDomainEvents(std::vector<SkillDomainEvent> events, SkillStepOutput& merged);
    void appendSanitizedPreemptOutput(ISkill* owner,
                                      PreemptReason reason,
                                      SkillStepOutput raw_out,
                                      SkillStepOutput& merged);

    SkillRegistryConfig cfg_{};
    std::vector<std::unique_ptr<ISkill>> skills_;
    ISkill* active_skill_ = nullptr;

    bool safety_fault_ = false;
    bool safety_review_requested_ = false;
    core::SteadyMs safety_fault_entered_ms_ = 0;

    uint64_t registry_epoch_ = 1;
    uint32_t next_global_cmd_seq_ = 1;
    std::optional<PendingVlm> pending_vlm_;
    std::deque<InFlightCmd> inflight_cmds_;
    SkillRegistryStats stats_{};
};

}  // namespace luma::skills
