#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/skills/reading_assist_sm.hpp"

namespace luma::skills {

// ============================================================================
// V2 技能优先级基准（数值越大优先级越高，对应 ADR-V2-001）
// SafetyFault(100) > VoiceStop(90) > VoiceWake(80) > ReadingAssist(60) > PostReadingCuriosity(40)
// ============================================================================
constexpr int kPrioritySafetyFault = 100;
constexpr int kPriorityVoiceStop = 90;
constexpr int kPriorityVoiceWake = 80;
constexpr int kPriorityReadingAssist = 60;
constexpr int kPriorityPickPlace = 50;
constexpr int kPriorityPostReadingCuriosity = 40;
constexpr int kPriorityPostureGuard = 30;

// ============================================================================
// 分级打断/抢占原因（决定软交接 vs 优雅回位 vs 原地熔断）
// ============================================================================
enum class PreemptReason : uint8_t {
    kPreemptedByHigherSkill = 0,  // 高优技能接棒：软件清理 + 停追踪，禁止盲发 kHome
    kUserStop = 1,                // 用户喊停：关追踪 + 关灯 + 优雅 kHome
    kSafetyFault = 2,             // 物理安全熔断：原地 kStop，严禁发 kHome
};

inline const char* preemptReasonName(PreemptReason reason) noexcept {
    switch (reason) {
        case PreemptReason::kPreemptedByHigherSkill:
            return "kPreemptedByHigherSkill";
        case PreemptReason::kUserStop:
            return "kUserStop";
        case PreemptReason::kSafetyFault:
            return "kSafetyFault";
    }
    return "kUnknown";
}

// ============================================================================
// 跨技能解耦领域事件（遵循开闭原则：技能只发客观事实事件，严禁直接互相调用）
// ============================================================================
enum class SkillDomainEventType : uint8_t {
    kReadingSessionEnded = 0,          // 伴读自然合书/环境变亮正常退场完毕
    kSafetyReviewRequested = 1,        // 物理安全熔断等待到期，请求 Brain 经全景摄像头复检现场安全
    kPickPlaceSessionEnded = 2,        // 桌面整理会话完成或桌面已清空
    kPickPlaceGraspRetry = 3,          // 0x0B 闭环检测到空抓或抬升滑脱，自动张爪回退重对准
    kPickPlaceGraspFailed = 4,         // 空抓/滑脱超出最大重试次数，安全跳过目标且不污染槽位
    kPickPlaceToppledBottleSkipped = 5,// 识别到宽高比异常的平躺倒伏瓶体，安全跳过避免误下爪碰撞
    kPickPlacePlaceVerified = 6,       // kVerifyingPlace 放置后二次视觉复检确认落槽误差 <= verify_tol_mm
    kPickPlacePlaceVerifyFailed = 7,   // kVerifyingPlace 复检未见目标、落点超差或放置后倒伏
    kPickPlaceCollisionAvoided = 8,    // F25: 2.5D 障碍物走廊越障/绕障或下爪前夹爪干涉偏置/拒止
};

struct SkillDomainEvent {
    SkillDomainEventType type = SkillDomainEventType::kReadingSessionEnded;
    core::SteadyMs timestamp_ms = 0;
    std::string source_skill;
    std::string detail;
};

// ============================================================================
// 技能单步统一输出（纯值返回，零锁、零直接 IO）
// ============================================================================
struct SkillStepOutput {
    std::vector<core::SkillCmdMsg> cmds;
    std::optional<VlmConfirmRequest> vlm_request;
    std::vector<SkillDomainEvent> domain_events;
    bool epoch_invalidated = false;
};

// ============================================================================
// ISkill：顶层互斥场景技能统一契约
//
// 职责与不变量：
//   1. 由 SkillRegistry 在单线程事件泵中独占驱动，实现内部零互斥锁；
//   2. 任意时刻全系统至多只有 1 个 ISkill 处于 Active 并持有机械臂/台灯所有权；
//   3. 通用能力（寻人规划、手眼映射、安全预检）应作为底层原语被组合，而非平级 ISkill 互调。
// ============================================================================
class ISkill {
public:
    virtual ~ISkill() = default;

    virtual std::string name() const = 0;
    virtual int priority() const noexcept = 0;
    virtual bool isActive() const noexcept = 0;
    virtual const char* stateName() const noexcept = 0;

    // 只读激活意向探测（供 SkillRegistry 仲裁优先级抢占与空闲激活，严禁修改内部状态）
    virtual bool wantsActivateOnScene(const core::SceneStateMsg& scene) const noexcept {
        (void)scene;
        return false;
    }
    virtual bool wantsActivateOnVoice(const VoiceCommandEvent& voice) const noexcept {
        (void)voice;
        return false;
    }
    virtual bool wantsActivateOnDomainEvent(const SkillDomainEvent& ev) const noexcept {
        (void)ev;
        return false;
    }

    // 显式指向型语音触发判定（如 kTidyDesk「整理桌面」允许作为用户显式意图软交接当前普通技能）
    virtual bool isExplicitVoiceTrigger(VoiceCommandType voice_type) const noexcept {
        (void)voice_type;
        return false;
    }

    // 抢占防线钩子（保护持物态或显式用户任务不被被动视觉/无关唤醒中途劫持；
    // 物理安全熔断 kSafetyFault 与急停 kUserStop 永远不可阻挡）
    virtual bool canBePreemptedByScene() const noexcept { return true; }
    virtual bool canBePreemptedByVoice(VoiceCommandType voice_type) const noexcept {
        (void)voice_type;
        return true;
    }
    // 持物硬锁查询（V4 具身原语网关据此拒绝 express_state / spotlight_point 抢占）
    virtual bool isHoldingObject() const noexcept { return false; }

    // 单线程事件处理入口
    virtual SkillStepOutput onSceneState(const core::SceneStateMsg& scene) = 0;
    virtual SkillStepOutput onVoiceCommand(const VoiceCommandEvent& voice) = 0;
    virtual SkillStepOutput onDomainEvent(const SkillDomainEvent& ev) {
        (void)ev;
        return {};
    }
    virtual SkillStepOutput onDeskObjects(const core::DeskObjectsMsg& objects) {
        (void)objects;
        return {};
    }
    virtual SkillStepOutput onWristTargetOffset(const core::BookOffsetMsg& offset) {
        (void)offset;
        return {};
    }
    virtual void syncArmPose(const core::ArmPose& pose) noexcept { (void)pose; }
    virtual SkillStepOutput onVlmResult(const VlmConfirmResult& result, core::SteadyMs now_ms) = 0;
    virtual SkillStepOutput onCmdAck(const core::SkillCmdAckMsg& ack) = 0;
    virtual SkillStepOutput onTick(core::SteadyMs now_ms) = 0;

    // 被高优技能、用户喊停或安全熔断抢占时的分级清理钩子
    virtual SkillStepOutput onPreempted(PreemptReason reason, core::SteadyMs now_ms) = 0;
};

}  // namespace luma::skills
