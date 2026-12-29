#include "luma/skills/pick_place_skill.hpp"
#include "luma/skills/reading_assist_skill.hpp"
#include "luma/skills/skill_registry.hpp"
#include "test_framework.hpp"

#include <algorithm>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

using luma::core::CmdAckState;
using luma::core::ErrorCode;
using luma::core::Point3f;
using luma::core::SafetyEventMsg;
using luma::core::SafetyLayer;
using luma::core::SafetyViolationCode;
using luma::core::SceneStateMsg;
using luma::core::SkillAction;
using luma::core::SkillCmdAckMsg;
using luma::core::SkillCmdMsg;
using luma::core::SteadyMs;
using luma::safety::SafetyGuard;
using luma::skills::ISkill;
using luma::skills::PreemptReason;
using luma::skills::ReadingAssistConfig;
using luma::skills::ReadingAssistSkill;
using luma::skills::SkillDomainEvent;
using luma::skills::SkillDomainEventType;
using luma::skills::SkillRegistry;
using luma::skills::SkillRegistryConfig;
using luma::skills::SkillStepOutput;
using luma::skills::VlmConfirmRequest;
using luma::skills::VlmConfirmResult;
using luma::skills::VlmIntent;
using luma::skills::VoiceCommandEvent;
using luma::skills::VoiceCommandType;

namespace {

bool hasAction(const std::vector<SkillCmdMsg>& cmds, SkillAction action) {
    return std::any_of(cmds.begin(), cmds.end(),
                       [action](const SkillCmdMsg& c) { return c.action == action; });
}

const SkillCmdMsg* findAction(const std::vector<SkillCmdMsg>& cmds, SkillAction action) {
    for (const auto& c : cmds) {
        if (c.action == action) {
            return &c;
        }
    }
    return nullptr;
}

SceneStateMsg makeReadingScene(SteadyMs ts_ms,
                               float lux,
                               uint8_t person,
                               uint8_t book,
                               uint8_t phone,
                               uint8_t reading_debounced) {
    SceneStateMsg s{};
    s.timestamp_ms = ts_ms;
    s.ambient_lux = lux;
    s.has_person = person;
    s.has_book = book;
    s.has_phone = phone;
    s.reading_debounced = reading_debounced;
    s.book_center_3d = Point3f{220.0f, 0.0f, 90.0f, 1, {0, 0, 0}};
    s.person_head_3d = Point3f{260.0f, -150.0f, 320.0f, 1, {0, 0, 0}};
    return s;
}

// 可观测低优好奇探索桩技能（模拟 V2 PostReadingCuriositySkill，优先级 40）
class StubCuriositySkill final : public ISkill {
public:
    explicit StubCuriositySkill(bool misbehave_emit_home_on_preempt = false)
        : misbehave_emit_home_on_preempt_(misbehave_emit_home_on_preempt) {}

    std::string name() const override { return "post_reading_curiosity"; }
    int priority() const noexcept override { return luma::skills::kPriorityPostReadingCuriosity; }
    bool isActive() const noexcept override { return active_; }
    const char* stateName() const noexcept override { return active_ ? "kSearchingUser" : "kIdle"; }

    bool wantsActivateOnScene(const SceneStateMsg& scene) const noexcept override {
        return !active_ && activate_on_phone_scene_ && scene.has_phone != 0;
    }

    bool wantsActivateOnDomainEvent(const SkillDomainEvent& ev) const noexcept override {
        return !active_ && ev.type == SkillDomainEventType::kReadingSessionEnded;
    }

    void setActivateOnPhoneScene(bool enable) noexcept { activate_on_phone_scene_ = enable; }

    SkillStepOutput onSceneState(const SceneStateMsg& scene) override {
        SkillStepOutput out{};
        if (!active_ && activate_on_phone_scene_ && scene.has_phone != 0) {
            active_ = true;
            ++activation_count_;
            SkillCmdMsg look{};
            look.cmd_seq = local_seq_++;
            look.issued_ms = scene.timestamp_ms;
            look.action = SkillAction::kLookAtYaw;
            look.target_yaw_deg = 12.0f;
            out.cmds.push_back(look);
        }
        return out;
    }

    SkillStepOutput onVoiceCommand(const VoiceCommandEvent&) override { return {}; }

    SkillStepOutput onDomainEvent(const SkillDomainEvent& ev) override {
        SkillStepOutput out{};
        if (ev.type == SkillDomainEventType::kReadingSessionEnded) {
            active_ = true;
            ++activation_count_;
            last_domain_source_ = ev.source_skill;
            SkillCmdMsg look{};
            look.cmd_seq = local_seq_++;
            look.issued_ms = ev.timestamp_ms;
            look.action = SkillAction::kLookAtYaw;
            look.target_yaw_deg = -10.0f;
            out.cmds.push_back(look);
            if (request_vlm_on_domain_start_) {
                VlmConfirmRequest req{};
                req.request_epoch = 1;  // 故意使用局部 epoch=1，验证 Registry 全局重映射
                req.created_ms = ev.timestamp_ms;
                req.trigger_reason = "curiosity_check";
                out.vlm_request = req;
            }
        }
        return out;
    }

    SkillStepOutput onVlmResult(const VlmConfirmResult& result, SteadyMs) override {
        ++vlm_received_count_;
        last_vlm_epoch_ = result.request_epoch;
        return {};
    }

    SkillStepOutput onCmdAck(const SkillCmdAckMsg&) override {
        ++ack_received_count_;
        return {};
    }

    SkillStepOutput onTick(SteadyMs) override { return {}; }

    SkillStepOutput onPreempted(PreemptReason reason, SteadyMs now_ms) override {
        SkillStepOutput out{};
        active_ = false;
        ++preempted_count_;
        last_preempt_reason_ = reason;
        out.epoch_invalidated = true;
        if (reason == PreemptReason::kUserStop || misbehave_emit_home_on_preempt_) {
            SkillCmdMsg home{};
            home.cmd_seq = local_seq_++;
            home.issued_ms = now_ms;
            home.action = SkillAction::kHome;
            out.cmds.push_back(home);
        }
        return out;
    }

    void setRequestVlmOnDomainStart(bool v) noexcept { request_vlm_on_domain_start_ = v; }

    int activationCount() const noexcept { return activation_count_; }
    int preemptedCount() const noexcept { return preempted_count_; }
    int vlmReceivedCount() const noexcept { return vlm_received_count_; }
    int ackReceivedCount() const noexcept { return ack_received_count_; }
    uint64_t lastVlmEpoch() const noexcept { return last_vlm_epoch_; }
    PreemptReason lastPreemptReason() const noexcept { return last_preempt_reason_; }
    const std::string& lastDomainSource() const noexcept { return last_domain_source_; }

private:
    bool misbehave_emit_home_on_preempt_ = false;
    bool activate_on_phone_scene_ = false;
    bool request_vlm_on_domain_start_ = false;
    bool active_ = false;
    uint32_t local_seq_ = 1;
    int activation_count_ = 0;
    int preempted_count_ = 0;
    int vlm_received_count_ = 0;
    int ack_received_count_ = 0;
    uint64_t last_vlm_epoch_ = 0;
    PreemptReason last_preempt_reason_ = PreemptReason::kUserStop;
    std::string last_domain_source_;
};

}  // namespace

// ----------------------------------------------------------------------------
// SR01: 不变量 1（唯一方向盘）——同帧多技能同时满足条件，仅最高优技能激活
// ----------------------------------------------------------------------------
LUMA_TEST(SR01_UniqueActiveOwnerHighestPriorityWins) {
    SafetyGuard guard;
    SkillRegistry reg;

    auto curiosity = std::make_unique<StubCuriositySkill>();
    curiosity->setActivateOnPhoneScene(true);
    auto* curiosity_ptr = curiosity.get();

    // 故意先注册低优再注册高优，验证 Registry 内部按 priority() 降序仲裁
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());
    LUMA_EXPECT_TRUE(
        reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());
    // 重复名称应被拒绝
    LUMA_EXPECT_FALSE(
        reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());

    // 同时出现 person + book + cell phone（暗光）：伴读 (60) > 好奇 (40)
    auto out = reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 1, 0));
    LUMA_EXPECT_TRUE(reg.hasActiveSkill());
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
    LUMA_EXPECT_FALSE(curiosity_ptr->isActive());
    LUMA_EXPECT_EQ(curiosity_ptr->activationCount(), 0);
    LUMA_EXPECT_TRUE(hasAction(out.cmds, SkillAction::kLookAtYaw));
}

// ----------------------------------------------------------------------------
// SR02: 高优技能抢占低优技能（软交接 kPreemptedByHigherSkill，严禁夹带 kHome）
// ----------------------------------------------------------------------------
LUMA_TEST(SR02_HigherPriorityPreemptsLowerWithSoftHandoverNoHome) {
    SafetyGuard guard;
    SkillRegistry reg;

    // 故意让低优技能在被抢占时“违规”发出 kHome，验证 Registry 纵深过滤剥离 kHome
    auto curiosity = std::make_unique<StubCuriositySkill>(true);
    curiosity->setActivateOnPhoneScene(true);
    auto* curiosity_ptr = curiosity.get();

    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());

    // 1. 仅发现手机，低优好奇技能激活
    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 0, 1, 0));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("post_reading_curiosity"));
    LUMA_EXPECT_TRUE(curiosity_ptr->isActive());

    // 2. 用户突然摊开书本 -> 伴读 (60) 软抢占好奇 (40)
    auto pre_out = reg.onSceneState(makeReadingScene(2000, 15.0f, 1, 1, 0, 0));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
    LUMA_EXPECT_FALSE(curiosity_ptr->isActive());
    LUMA_EXPECT_EQ(curiosity_ptr->preemptedCount(), 1);
    LUMA_EXPECT_EQ(curiosity_ptr->lastPreemptReason(), PreemptReason::kPreemptedByHigherSkill);
    LUMA_EXPECT_TRUE(pre_out.epoch_invalidated);
    // 铁律验证：软抢占交接绝不发 kHome，防止先缩回再伸出的抽搐
    LUMA_EXPECT_FALSE(hasAction(pre_out.cmds, SkillAction::kHome));
    LUMA_EXPECT_TRUE(hasAction(pre_out.cmds, SkillAction::kLookAtYaw));
    LUMA_EXPECT_EQ(reg.stats().preemptions, uint64_t{1});
}

// ----------------------------------------------------------------------------
// SR03: 事件解耦交棒——伴读自然合书退场发 kReadingSessionEnded，低优好奇技能自动接管
// ----------------------------------------------------------------------------
LUMA_TEST(SR03_EventDrivenHandoffOnNaturalReadingEnd) {
    SafetyGuard guard;
    ReadingAssistConfig rcfg{};
    rcfg.book_lost_confirm_ms = 5000;
    SkillRegistry reg;

    auto curiosity = std::make_unique<StubCuriositySkill>();
    auto* curiosity_ptr = curiosity.get();
    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard, rcfg)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());

    // 走完伴读入场链路：kIdle -> kOrienting -> kObserving -> kConfirmingVlm -> kApproaching -> kIlluminatingTrack
    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    reg.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm_out = reg.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_TRUE(vlm_out.vlm_request.has_value());
    const uint64_t req_epoch = vlm_out.vlm_request->request_epoch;

    auto app_out = reg.onVlmResult({req_epoch, VlmIntent::kConfirmReading, false, "开启伴读"}, 4500);
    const auto* move_cmd = findAction(app_out.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(move_cmd != nullptr);
    reg.onCmdAck({move_cmd != nullptr ? move_cmd->cmd_seq : 0, 5800, ErrorCode::kOk,
                  SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
    LUMA_EXPECT_EQ(std::string(reg.activeSkillStateName()), std::string("kIlluminatingTrack"));

    // 合书 5s 触发自然退场 -> kRetreating 并下发 kHome
    reg.onSceneState(makeReadingScene(6000, 15.0f, 0, 0, 0, 0));
    auto retreat_out = reg.onTick(11000);
    const auto* home_cmd = findAction(retreat_out.cmds, SkillAction::kHome);
    LUMA_EXPECT_TRUE(home_cmd != nullptr);
    LUMA_EXPECT_EQ(curiosity_ptr->activationCount(), 0);

    // kHome 完成 -> reading_assist 回 kIdle 并发 kReadingSessionEnded -> 自动激活 post_reading_curiosity
    auto handoff_out = reg.onCmdAck({home_cmd != nullptr ? home_cmd->cmd_seq : 0, 12500,
                                     ErrorCode::kOk, SafetyViolationCode::kNone,
                                     CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("post_reading_curiosity"));
    LUMA_EXPECT_TRUE(curiosity_ptr->isActive());
    LUMA_EXPECT_EQ(curiosity_ptr->activationCount(), 1);
    LUMA_EXPECT_EQ(curiosity_ptr->lastDomainSource(), std::string("reading_assist"));
    LUMA_EXPECT_TRUE(hasAction(handoff_out.cmds, SkillAction::kLookAtYaw));
    LUMA_EXPECT_EQ(reg.stats().domain_handoffs, uint64_t{1});
}

// ----------------------------------------------------------------------------
// SR04: 不变量 2（物理熔断绝对最高 100）——抢占一切、原地 kStop 禁 kHome、屏蔽唤醒直至复位
// ----------------------------------------------------------------------------
LUMA_TEST(SR04_SafetyFaultHighestPriorityHaltsWithoutHomeAndBlocksWake) {
    SafetyGuard guard;
    SkillRegistryConfig rcfg{};
    rcfg.safety_review_delay_ms = 5000;
    SkillRegistry reg(rcfg);

    auto curiosity = std::make_unique<StubCuriositySkill>(true);
    curiosity->setActivateOnPhoneScene(true);
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());

    // 先激活低优技能
    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 0, 1, 0));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("post_reading_curiosity"));

    // 触发严重安全事件 (severity==2)
    SafetyEventMsg crit{};
    crit.timestamp_ms = 2000;
    crit.severity = 2;
    crit.code = SafetyViolationCode::kHeadExclusionZone;
    crit.source_layer = SafetyLayer::kExecutionFinalGate;
    auto fault_out = reg.onSafetyEvent(crit);

    LUMA_EXPECT_TRUE(reg.inSafetyFault());
    LUMA_EXPECT_FALSE(reg.safetyReviewRequested());
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());
    LUMA_EXPECT_TRUE(fault_out.epoch_invalidated);
    LUMA_EXPECT_TRUE(hasAction(fault_out.cmds, SkillAction::kStop));
    // 铁律：即使低优技能“违规”返回 kHome，Registry 也必须 100% 过滤掉 kHome
    LUMA_EXPECT_FALSE(hasAction(fault_out.cmds, SkillAction::kHome));

    // 熔断期间任何语音唤醒或看书画面都不得激活技能
    auto wake_blocked = reg.onVoiceCommand({3000, VoiceCommandType::kWake, false, 0.0f});
    LUMA_EXPECT_TRUE(reg.inSafetyFault());
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());
    LUMA_EXPECT_TRUE(wake_blocked.cmds.empty());

    auto scene_blocked = reg.onSceneState(makeReadingScene(3500, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_TRUE(reg.inSafetyFault());
    LUMA_EXPECT_TRUE(scene_blocked.cmds.empty());

    // 等待期未满不触发复检也不自动动臂；显式 kResume 立即解除熔断并 kHome
    auto early_tick = reg.onTick(6999);
    LUMA_EXPECT_TRUE(early_tick.cmds.empty());
    LUMA_EXPECT_TRUE(early_tick.domain_events.empty());
    LUMA_EXPECT_TRUE(reg.inSafetyFault());
    auto resume_out = reg.onVoiceCommand({6999, VoiceCommandType::kResume, false, 0.0f});
    LUMA_EXPECT_FALSE(reg.inSafetyFault());
    LUMA_EXPECT_TRUE(hasAction(resume_out.cmds, SkillAction::kHome));

    // 恢复后可正常语音唤醒进入伴读
    reg.onVoiceCommand({7500, VoiceCommandType::kWake, false, 0.0f});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
}

// ----------------------------------------------------------------------------
// SR05: 不变量 3（无幽灵指令）——被抢占或喊停后，迟到 VLM 回包与旧 Ack 100% 丢弃
// ----------------------------------------------------------------------------
LUMA_TEST(SR05_NoGhostVlmOrAckAfterPreemptionAndStop) {
    SafetyGuard guard;
    SkillRegistry reg;

    auto reading = std::make_unique<ReadingAssistSkill>(guard);
    auto curiosity = std::make_unique<StubCuriositySkill>();
    curiosity->setRequestVlmOnDomainStart(true);
    auto* curiosity_ptr = curiosity.get();

    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(reading)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());

    // 1. 伴读进入 kConfirmingVlm，记录全局 epoch
    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    reg.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm_out = reg.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_TRUE(vlm_out.vlm_request.has_value());
    const uint64_t stale_epoch = vlm_out.vlm_request->request_epoch;

    // 2. 用户喊停 -> 立即作废 epoch 且不触发好奇技能
    auto stop_out = reg.onVoiceCommand({4500, VoiceCommandType::kStop, false, 0.0f});
    LUMA_EXPECT_TRUE(stop_out.epoch_invalidated);
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());
    LUMA_EXPECT_EQ(curiosity_ptr->activationCount(), 0);

    // 3. 迟到旧 VLM 回包到达 -> 100% 静默丢弃，绝不死灰复燃开灯
    auto ghost_vlm = reg.onVlmResult({stale_epoch, VlmIntent::kConfirmReading, false, "幽灵开灯"}, 4800);
    LUMA_EXPECT_TRUE(ghost_vlm.cmds.empty());
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());
    LUMA_EXPECT_EQ(reg.stats().stale_vlm_dropped, uint64_t{1});

    // 4. 迟到旧 cmd_seq Ack 到达 -> 100% 静默丢弃
    auto ghost_ack = reg.onCmdAck({1, 4900, ErrorCode::kOk, SafetyViolationCode::kNone,
                                   CmdAckState::kCompleted, 0});
    LUMA_EXPECT_TRUE(ghost_ack.cmds.empty());
    LUMA_EXPECT_EQ(reg.stats().stale_ack_dropped, uint64_t{1});
}

// ----------------------------------------------------------------------------
// SR06: 熔断 5s 后发 kSafetyReviewRequested 交 Brain 全景复检（绝不盲目 kHome），
//       Brain 确认 onSafetyCleared 后才安全归位；且用户喊停伴读不误触发好奇探索
// ----------------------------------------------------------------------------
LUMA_TEST(SR06_PanoramicSafetyReviewAndUserStopDoesNotTriggerCuriosity) {
    SafetyGuard guard;
    SkillRegistryConfig cfg{};
    cfg.safety_review_delay_ms = 5000;
    SkillRegistry reg(cfg);

    auto curiosity = std::make_unique<StubCuriositySkill>();
    auto* curiosity_ptr = curiosity.get();
    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());

    // 伴读亮灯后用户主动喊停
    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    reg.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm = reg.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    auto app = reg.onVlmResult({vlm.vlm_request->request_epoch, VlmIntent::kConfirmReading, false, ""}, 4400);
    const auto* move_cmd = findAction(app.cmds, SkillAction::kMovePose);
    reg.onCmdAck({move_cmd->cmd_seq, 5800, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});

    auto stop_out = reg.onVoiceCommand({6000, VoiceCommandType::kStop, false, 0.0f});
    const auto* home_cmd = findAction(stop_out.cmds, SkillAction::kHome);
    LUMA_EXPECT_TRUE(home_cmd != nullptr);
    reg.onCmdAck({home_cmd->cmd_seq, 7200, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());
    // 用户明确要求关闭台灯退出时，不应继续激活好奇探索打扰用户
    LUMA_EXPECT_EQ(curiosity_ptr->activationCount(), 0);

    // 验证熔断等待 5s 仅请求全景复检，绝不盲目 kHome
    SafetyEventMsg crit{};
    crit.timestamp_ms = 8000;
    crit.severity = 2;
    reg.onSafetyEvent(crit);
    LUMA_EXPECT_TRUE(reg.inSafetyFault());

    auto review_out = reg.onTick(13000);
    LUMA_EXPECT_TRUE(reg.inSafetyFault());
    LUMA_EXPECT_TRUE(reg.safetyReviewRequested());
    LUMA_EXPECT_TRUE(review_out.cmds.empty());
    LUMA_EXPECT_EQ(review_out.domain_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(review_out.domain_events[0].type, SkillDomainEventType::kSafetyReviewRequested);
    LUMA_EXPECT_EQ(reg.stats().safety_reviews_requested, uint64_t{1});

    // 重复 tick 不重复刷屏请求
    auto repeat_tick = reg.onTick(14000);
    LUMA_EXPECT_TRUE(repeat_tick.domain_events.empty());
    LUMA_EXPECT_TRUE(repeat_tick.cmds.empty());

    // Brain 经全景眼确认现场清障后显式调用 onSafetyCleared -> 解除熔断并安全 kHome
    auto cleared_out = reg.onSafetyCleared(14500);
    LUMA_EXPECT_FALSE(reg.inSafetyFault());
    LUMA_EXPECT_FALSE(reg.safetyReviewRequested());
    LUMA_EXPECT_TRUE(hasAction(cleared_out.cmds, SkillAction::kHome));
}

// ----------------------------------------------------------------------------
// SR07: 防 ABA 幽灵包穿透——同一技能自然退出后立刻重激活，上一轮迟到 Ack 与 VLM 必须 100% 丢弃
// ----------------------------------------------------------------------------
LUMA_TEST(SR07_NaturalExitInvalidatesStaleAckAndVlmAgainstABA) {
    class AbaTestSkill final : public ISkill {
    public:
        std::string name() const override { return "aba_skill"; }
        int priority() const noexcept override { return 60; }
        bool isActive() const noexcept override { return active_; }
        const char* stateName() const noexcept override { return active_ ? "kActive" : "kIdle"; }

        bool wantsActivateOnScene(const SceneStateMsg& scene) const noexcept override {
            return !active_ && scene.has_book != 0;
        }

        SkillStepOutput onSceneState(const SceneStateMsg& scene) override {
            SkillStepOutput out{};
            if (!active_ && scene.has_book != 0) {
                active_ = true;
                SkillCmdMsg cmd{};
                cmd.cmd_seq = local_seq_++;
                cmd.issued_ms = scene.timestamp_ms;
                cmd.action = SkillAction::kLookAtYaw;
                out.cmds.push_back(cmd);

                VlmConfirmRequest req{};
                req.request_epoch = local_epoch_++;
                req.created_ms = scene.timestamp_ms;
                req.trigger_reason = "aba_check";
                out.vlm_request = req;
            } else if (active_ && scene.has_book == 0) {
                // 自然退出，故意不手动置 epoch_invalidated，验证 Registry 强制清表
                active_ = false;
            }
            return out;
        }

        SkillStepOutput onVoiceCommand(const VoiceCommandEvent&) override { return {}; }
        SkillStepOutput onVlmResult(const VlmConfirmResult&, SteadyMs) override {
            ++vlm_delivered_;
            return {};
        }
        SkillStepOutput onCmdAck(const SkillCmdAckMsg&) override {
            ++ack_delivered_;
            return {};
        }
        SkillStepOutput onTick(SteadyMs) override { return {}; }
        SkillStepOutput onPreempted(PreemptReason, SteadyMs) override {
            active_ = false;
            return {};
        }

        int ackDelivered() const noexcept { return ack_delivered_; }
        int vlmDelivered() const noexcept { return vlm_delivered_; }

    private:
        bool active_ = false;
        uint32_t local_seq_ = 1;
        uint64_t local_epoch_ = 1;
        int ack_delivered_ = 0;
        int vlm_delivered_ = 0;
    };

    SkillRegistry reg;
    auto skill = std::make_unique<AbaTestSkill>();
    auto* skill_ptr = skill.get();
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(skill)).ok());

    // 第 1 轮激活：产生 global_seq1 与 global_epoch1
    auto run1 = reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    LUMA_EXPECT_EQ(run1.cmds.size(), std::size_t{1});
    LUMA_EXPECT_TRUE(run1.vlm_request.has_value());
    const uint32_t run1_seq = run1.cmds[0].cmd_seq;
    const uint64_t run1_epoch = run1.vlm_request->request_epoch;

    // 第 1 轮自然退出 -> active_skill_ 变 nullptr，Registry 必须作废第 1 轮在途状态
    auto exit_out = reg.onSceneState(makeReadingScene(1200, 15.0f, 1, 0, 0, 0));
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());
    LUMA_EXPECT_TRUE(exit_out.epoch_invalidated);

    // 第 2 轮同一对象重激活 -> active_skill_ 指针再次等于 skill_ptr (ABA)
    auto run2 = reg.onSceneState(makeReadingScene(1500, 15.0f, 1, 1, 0, 0));
    LUMA_EXPECT_TRUE(reg.hasActiveSkill());
    LUMA_EXPECT_EQ(run2.cmds.size(), std::size_t{1});
    LUMA_EXPECT_TRUE(run2.vlm_request.has_value());
    const uint32_t run2_seq = run2.cmds[0].cmd_seq;
    const uint64_t run2_epoch = run2.vlm_request->request_epoch;
    LUMA_EXPECT_TRUE(run2_seq != run1_seq);
    LUMA_EXPECT_TRUE(run2_epoch != run1_epoch);

    // 第 1 轮迟到旧 Ack 与旧 VLM 到达 -> 必须 100% 拦死，绝不打进第 2 轮
    reg.onCmdAck({run1_seq, 1600, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});
    reg.onVlmResult({run1_epoch, VlmIntent::kConfirmReading, false, "ghost"}, 1650);
    LUMA_EXPECT_EQ(skill_ptr->ackDelivered(), 0);
    LUMA_EXPECT_EQ(skill_ptr->vlmDelivered(), 0);
    LUMA_EXPECT_EQ(reg.stats().stale_ack_dropped, uint64_t{1});
    LUMA_EXPECT_EQ(reg.stats().stale_vlm_dropped, uint64_t{1});

    // 第 2 轮合法 Ack 与 VLM 正常送达
    reg.onCmdAck({run2_seq, 1700, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});
    reg.onVlmResult({run2_epoch, VlmIntent::kConfirmReading, false, "valid"}, 1750);
    LUMA_EXPECT_EQ(skill_ptr->ackDelivered(), 1);
    LUMA_EXPECT_EQ(skill_ptr->vlmDelivered(), 1);
}

// ----------------------------------------------------------------------------
// SR08: 开启 require_debounced_on_scene_trigger 后，1 帧杂框书本绝不误抢占低优技能
// ----------------------------------------------------------------------------
LUMA_TEST(SR08_DebouncedTriggerPreventsSingleFrameBookPreemption) {
    SafetyGuard guard;
    ReadingAssistConfig rcfg{};
    rcfg.require_debounced_on_scene_trigger = true;

    SkillRegistry reg;
    auto curiosity = std::make_unique<StubCuriositySkill>();
    curiosity->setActivateOnPhoneScene(true);
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard, rcfg)).ok());

    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 0, 1, 0));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("post_reading_curiosity"));

    // 单帧杂框 book=1 且 reading_debounced=0 -> 绝不抢占好奇技能
    reg.onSceneState(makeReadingScene(2000, 15.0f, 1, 1, 1, 0));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("post_reading_curiosity"));

    // 真正看书防抖满 3s (reading_debounced=1) -> 伴读软抢占接管
    reg.onSceneState(makeReadingScene(5000, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
}

// ----------------------------------------------------------------------------
// SR09: 显式语音「整理桌面」软抢占伴读 + 整理期防被动视觉打断 + 持物期禁 kWake 抢占 + 空爪允许 kWake
// ----------------------------------------------------------------------------
LUMA_TEST(SR09_TidyVoicePreemptsReadingAndHoldingBlocksSoftPreempt) {
    SafetyGuard guard;
    SkillRegistry reg;

    luma::algo::HomographyMapper homography;
    LUMA_EXPECT_TRUE(homography.fit({
        {0.0f, 0.0f, 160.0f, -40.0f},
        {1.0f, 0.0f, 320.0f, -40.0f},
        {1.0f, 1.0f, 320.0f, 120.0f},
        {0.0f, 1.0f, 160.0f, 120.0f},
    }).ok());

    luma::skills::PickPlaceConfig pcfg{};
    pcfg.align_stable_frames = 1;
    auto pick = std::make_unique<luma::skills::PickPlaceSkill>(guard, homography, pcfg);
    auto* pick_ptr = pick.get();

    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard)).ok());
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(pick)).ok());

    // 1. 伴读进入亮灯追踪态（优先级 60）
    reg.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    reg.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm = reg.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_TRUE(vlm.vlm_request.has_value());
    auto app = reg.onVlmResult({vlm.vlm_request->request_epoch, VlmIntent::kConfirmReading, false, ""}, 4400);
    const auto* rmove = findAction(app.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(rmove != nullptr);
    reg.onCmdAck({rmove->cmd_seq, 5800, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));

    // 2. 用户显式语音「整理桌面」-> 软交接打断伴读（严禁残余 kHome），激活 pick_place
    auto tidy_out = reg.onVoiceCommand({6000, VoiceCommandType::kTidyDesk, false, 0.0f});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("pick_place"));
    LUMA_EXPECT_FALSE(hasAction(tidy_out.cmds, SkillAction::kHome));
    const auto* scan_move = findAction(tidy_out.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(scan_move != nullptr);

    // 3. 空爪整理期遇到被动人+书场景 -> 严禁被 ReadingAssist(60) 视觉劫持
    auto blocked_scene = reg.onSceneState(makeReadingScene(6200, 15.0f, 1, 1, 0, 1));
    (void)blocked_scene;
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("pick_place"));

    // 4. 推进到持物态（kClosingClaw 完成 -> kLifting）
    reg.onCmdAck({scan_move->cmd_seq, 6500, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});
    luma::core::DeskObjectsMsg desk{};
    desk.timestamp_ms = 6600;
    desk.count = 1;
    desk.items[0].u_norm = 0.25f;
    desk.items[0].v_norm = 0.25f;
    desk.items[0].confidence = 0.92f;
    std::snprintf(desk.items[0].label, sizeof(desk.items[0].label), "bottle");
    auto approach_out = reg.onDeskObjects(desk);
    const auto* approach_cmd = findAction(approach_out.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(approach_cmd != nullptr);
    reg.onCmdAck({approach_cmd->cmd_seq, 7200, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});

    luma::core::BookOffsetMsg centered{};
    centered.timestamp_ms = 7300;
    centered.valid = 1;
    centered.confidence = 0.90f;
    auto pre_out = reg.onWristTargetOffset(centered);
    const auto* pre_cmd = findAction(pre_out.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(pre_cmd != nullptr);
    auto desc_out = reg.onCmdAck({pre_cmd->cmd_seq, 7800, ErrorCode::kOk, SafetyViolationCode::kNone,
                                  CmdAckState::kCompleted, 0});
    auto close_out = reg.onCmdAck({desc_out.cmds[0].cmd_seq, 8400, ErrorCode::kOk,
                                   SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    auto lift_out = reg.onCmdAck({close_out.cmds[0].cmd_seq, 9000, ErrorCode::kOk,
                                  SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    (void)lift_out;
    LUMA_EXPECT_TRUE(pick_ptr->isHoldingObject());

    // 5. 持物期间：即使显式 kWake 唤醒也严禁软抢占（防止持物乱甩！）
    auto wake_blocked = reg.onVoiceCommand({9100, VoiceCommandType::kWake, false, 0.0f});
    (void)wake_blocked;
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("pick_place"));
    LUMA_EXPECT_TRUE(pick_ptr->isHoldingObject());

    // 6. 持物期间：用户喊停 kStop 必须原地 kStop 悬停，严禁发 kHome
    auto stop_holding = reg.onVoiceCommand({9200, VoiceCommandType::kStop, false, 0.0f});
    LUMA_EXPECT_TRUE(hasAction(stop_holding.cmds, SkillAction::kStop));
    LUMA_EXPECT_FALSE(hasAction(stop_holding.cmds, SkillAction::kHome));
    LUMA_EXPECT_FALSE(reg.hasActiveSkill());

    // 7. 再次发起整理，空爪扫描阶段显式 kWake 允许软抢占切回伴读
    auto tidy_again = reg.onVoiceCommand({9500, VoiceCommandType::kTidyDesk, false, 0.0f});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("pick_place"));
    LUMA_EXPECT_FALSE(pick_ptr->isHoldingObject());
    (void)tidy_again;

    auto wake_preempt = reg.onVoiceCommand({9600, VoiceCommandType::kWake, false, 0.0f});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
    LUMA_EXPECT_FALSE(hasAction(wake_preempt.cmds, SkillAction::kHome));
}

LUMA_TEST_MAIN()
