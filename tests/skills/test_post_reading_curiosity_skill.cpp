#include "luma/skills/post_reading_curiosity_skill.hpp"
#include "luma/skills/reading_assist_skill.hpp"
#include "luma/skills/skill_registry.hpp"
#include "test_framework.hpp"

#include <algorithm>
#include <cmath>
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
using luma::skills::CuriosityState;
using luma::skills::PostReadingCuriosityConfig;
using luma::skills::PostReadingCuriositySkill;
using luma::skills::PreemptReason;
using luma::skills::ReadingAssistConfig;
using luma::skills::ReadingAssistSkill;
using luma::skills::SkillDomainEvent;
using luma::skills::SkillDomainEventType;
using luma::skills::SkillRegistry;
using luma::skills::VlmIntent;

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

SceneStateMsg makeScene(SteadyMs ts,
                        uint8_t person,
                        uint8_t book,
                        uint8_t phone,
                        uint8_t reading_debounced = 0,
                        Point3f head = Point3f{380.0f, -120.0f, 360.0f, 1, {0, 0, 0}}) {
    SceneStateMsg s{};
    s.timestamp_ms = ts;
    s.ambient_lux = 15.0f;
    s.has_person = person;
    s.has_book = book;
    s.has_phone = phone;
    s.reading_debounced = reading_debounced;
    s.person_head_3d = head;
    s.book_center_3d = Point3f{220.0f, 0.0f, 90.0f, 1, {0, 0, 0}};
    return s;
}

SkillDomainEvent makeReadingEnded(SteadyMs ts) {
    return SkillDomainEvent{SkillDomainEventType::kReadingSessionEnded, ts, "reading_assist",
                            "natural_exit"};
}

}  // namespace

// ----------------------------------------------------------------------------
// C01: 4C 离席分支——3 角度左右小幅巡检均无人 -> 静默低功耗回位（0 语音、安静 kHome）
// ----------------------------------------------------------------------------
LUMA_TEST(C01_ThreeAngleScanNoPersonTriggersSilentRetreat4C) {
    SafetyGuard guard;
    PostReadingCuriositySkill skill(guard);

    // 触发后立即扫描角度 0 (-20°)
    auto out0 = skill.onDomainEvent(makeReadingEnded(1000));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kSearchingUser);
    const auto* look0 = findAction(out0.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(look0 != nullptr);
    LUMA_EXPECT_TRUE(std::fabs(look0->target_yaw_deg - (-20.0f)) < 1e-3f);
    LUMA_EXPECT_FALSE(hasAction(out0.cmds, SkillAction::kSpeakText));

    // 2s 后扫描角度 1 (0°)
    auto out1 = skill.onTick(3000);
    const auto* look1 = findAction(out1.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(look1 != nullptr);
    LUMA_EXPECT_TRUE(std::fabs(look1->target_yaw_deg - 0.0f) < 1e-3f);

    // 4s 后扫描角度 2 (+20°)
    auto out2 = skill.onTick(5000);
    const auto* look2 = findAction(out2.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(look2 != nullptr);
    LUMA_EXPECT_TRUE(std::fabs(look2->target_yaw_deg - 20.0f) < 1e-3f);

    // 6s 后 3 个角度全扫完仍无人 -> 4C 静默 kHome，绝不开口打扰
    auto out3 = skill.onTick(7000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kRetreating);
    const auto* home = findAction(out3.cmds, SkillAction::kHome);
    LUMA_EXPECT_TRUE(home != nullptr);
    LUMA_EXPECT_FALSE(hasAction(out3.cmds, SkillAction::kSpeakText));

    // kHome Ack 后回到 kIdle
    skill.onCmdAck({home->cmd_seq, 8000, ErrorCode::kOk, SafetyViolationCode::kNone,
                    CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kIdle);
    LUMA_EXPECT_FALSE(skill.isActive());
}

// ----------------------------------------------------------------------------
// C02: 4A 完整两段式——扫到人 -> 连续 60s 人+手机 -> VLM 确认 -> 无声歪头凝视 3s -> 开口提醒 -> 回位
// ----------------------------------------------------------------------------
LUMA_TEST(C02_FullTwoStagePlayfulGazeAndRemindAfter60sPhone4A) {
    SafetyGuard guard;
    PostReadingCuriositySkill skill(guard);

    skill.onDomainEvent(makeReadingEnded(1000));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kSearchingUser);

    // 第 1 个角度立刻看到人+手机 -> 停扫进入 kObservingUser
    skill.onSceneState(makeScene(1500, 1, 0, 1));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kObservingUser);

    // 59.9s 时还不应触发 VLM
    auto before_60s = skill.onSceneState(makeScene(61499, 1, 0, 1));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kObservingUser);
    LUMA_EXPECT_FALSE(before_60s.vlm_request.has_value());

    // 满 60s (1500 + 60000 = 61500) -> 触发 VLM 思考确认
    auto at_60s = skill.onSceneState(makeScene(61500, 1, 0, 1));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kConfirmingVlm);
    LUMA_EXPECT_TRUE(at_60s.vlm_request.has_value());
    const uint64_t req_epoch = at_60s.vlm_request->request_epoch;

    // VLM 确认在刷手机 -> 两段式第 1 段：无声歪头凝视 (kMovePose roll=+18° + kGentleNudge，0 语音！)
    auto gaze_out =
        skill.onVlmResult({req_epoch, VlmIntent::kDenyPlayingPhone, false, "又在偷偷刷手机啦"}, 62000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kPlayfulGaze);
    const auto* move = findAction(gaze_out.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(move != nullptr);
    LUMA_EXPECT_TRUE(std::fabs(move->target_pose.roll_deg - 18.0f) < 1e-3f);
    LUMA_EXPECT_TRUE(hasAction(gaze_out.cmds, SkillAction::kGentleNudge));
    LUMA_EXPECT_FALSE(hasAction(gaze_out.cmds, SkillAction::kSpeakText));

    // 凝视 3s 期间仍在刷手机 -> 第 2 段开口提醒
    skill.onSceneState(makeScene(64000, 1, 0, 1));
    auto remind_out = skill.onTick(65000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kPlayfulRemind);
    const auto* speak = findAction(remind_out.cmds, SkillAction::kSpeakText);
    LUMA_EXPECT_TRUE(speak != nullptr);
    LUMA_EXPECT_EQ(std::string(speak->tts_text), std::string("又在偷偷刷手机啦"));

    // 播报停留 2s 后自动优雅 kHome 退场
    auto ret_out = skill.onTick(67000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kRetreating);
    const auto* home = findAction(ret_out.cmds, SkillAction::kHome);
    LUMA_EXPECT_TRUE(home != nullptr);
    skill.onCmdAck({home->cmd_seq, 68000, ErrorCode::kOk, SafetyViolationCode::kNone,
                    CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kIdle);
}

// ----------------------------------------------------------------------------
// C03: 两段式克制体验——无声歪头凝视 3s 期间用户放下手机 -> 跳过语音直接静默收拢
// ----------------------------------------------------------------------------
LUMA_TEST(C03_TwoStageRestraintSkipsSpeechIfUserPutsDownPhoneDuringGaze) {
    SafetyGuard guard;
    PostReadingCuriositySkill skill(guard);

    skill.onDomainEvent(makeReadingEnded(1000));
    skill.onSceneState(makeScene(1500, 1, 0, 1));
    auto vlm_req = skill.onSceneState(makeScene(61500, 1, 0, 1));
    skill.onVlmResult({vlm_req.vlm_request->request_epoch, VlmIntent::kDenyPlayingPhone, false, ""},
                      62000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kPlayfulGaze);

    // 凝视到第 2 秒时，用户自觉放下手机 (has_phone=0)
    skill.onSceneState(makeScene(64000, 1, 0, 0));

    // 3s 满 -> 不开口啰嗦，直接静默 kHome
    auto after_gaze = skill.onTick(65000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kRetreating);
    LUMA_EXPECT_FALSE(hasAction(after_gaze.cmds, SkillAction::kSpeakText));
    LUMA_EXPECT_TRUE(hasAction(after_gaze.cmds, SkillAction::kHome));
}

// ----------------------------------------------------------------------------
// C04: 防误扰 60s 连续重置——碎片化看一眼手机中断后清零计时，绝不累加误触
// ----------------------------------------------------------------------------
LUMA_TEST(C04_BriefPhoneGlancesResetContinuous60sTimer) {
    SafetyGuard guard;
    PostReadingCuriositySkill skill(guard);

    skill.onDomainEvent(makeReadingEnded(1000));
    skill.onSceneState(makeScene(2000, 1, 0, 1));   // 开始看手机
    skill.onSceneState(makeScene(32000, 1, 0, 1));  // 看了 30s
    skill.onSceneState(makeScene(33000, 1, 0, 0));  // 放下手机 -> 计时清零
    skill.onSceneState(makeScene(35000, 1, 0, 1));  // 再次拿起
    auto out = skill.onSceneState(makeScene(70000, 1, 0, 1));  // 仅连续 35s，虽总计 >60s 但不应触发
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kObservingUser);
    LUMA_EXPECT_FALSE(out.vlm_request.has_value());
}

// ----------------------------------------------------------------------------
// C05: L2 SafetyGuard 人头防撞降级——人头贴近灯头禁区时禁止 kMovePose，安全降级原地轻提示
// ----------------------------------------------------------------------------
LUMA_TEST(C05_HeadExclusionSafetyGuardSkipsUnsafeGazeMove) {
    SafetyGuard guard;
    PostReadingCuriositySkill skill(guard);

    skill.onDomainEvent(makeReadingEnded(1000));
    // 人头恰好位于默认凝视目标 (200, 0, 230) 极近处 -> 必然触发头部安全禁区
    const Point3f too_close_head{205.0f, 0.0f, 235.0f, 1, {0, 0, 0}};
    skill.onSceneState(makeScene(1500, 1, 0, 1, 0, too_close_head));
    auto vlm_req = skill.onSceneState(makeScene(61500, 1, 0, 1, 0, too_close_head));
    auto gaze_out =
        skill.onVlmResult({vlm_req.vlm_request->request_epoch, VlmIntent::kDenyPlayingPhone, false, ""},
                          62000);

    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kPlayfulGaze);
    // 安全铁律：绝不发出侵入人头禁区的 kMovePose，安全降级为 kGentleNudge
    LUMA_EXPECT_FALSE(hasAction(gaze_out.cmds, SkillAction::kMovePose));
    LUMA_EXPECT_TRUE(hasAction(gaze_out.cmds, SkillAction::kGentleNudge));
}

// ----------------------------------------------------------------------------
// C06: 全链路 SkillRegistry 真实双技能联动——伴读自然合书自动交棒 4A/4C，翻书立刻软抢占回伴读
// ----------------------------------------------------------------------------
LUMA_TEST(C06_RealDualSkillRegistryHandoffAndReopenBookPreemption) {
    SafetyGuard guard;
    ReadingAssistConfig rcfg{};
    rcfg.book_lost_confirm_ms = 5000;

    SkillRegistry reg;
    LUMA_EXPECT_TRUE(reg.registerSkill(std::make_unique<ReadingAssistSkill>(guard, rcfg)).ok());
    auto curiosity = std::make_unique<PostReadingCuriositySkill>(guard);
    auto* curiosity_ptr = curiosity.get();
    LUMA_EXPECT_TRUE(reg.registerSkill(std::move(curiosity)).ok());

    // 1. 跑完伴读入场 -> 亮灯 -> 合书 5s 自然退场
    reg.onSceneState(makeScene(1000, 1, 1, 0, 0));
    reg.onSceneState(makeScene(1200, 1, 1, 0, 0));
    auto vlm = reg.onSceneState(makeScene(4200, 1, 1, 0, 1));
    auto app = reg.onVlmResult({vlm.vlm_request->request_epoch, VlmIntent::kConfirmReading, false, ""},
                               4500);
    const auto* move_cmd = findAction(app.cmds, SkillAction::kMovePose);
    reg.onCmdAck({move_cmd->cmd_seq, 5800, ErrorCode::kOk, SafetyViolationCode::kNone,
                  CmdAckState::kCompleted, 0});

    reg.onSceneState(makeScene(6000, 0, 0, 0, 0));
    auto ret = reg.onTick(11000);
    const auto* home_cmd = findAction(ret.cmds, SkillAction::kHome);
    LUMA_EXPECT_TRUE(home_cmd != nullptr);

    // 2. kHome 完成 -> 自动交棒给真正的 PostReadingCuriositySkill 开始 3 角度巡检
    auto handoff = reg.onCmdAck({home_cmd->cmd_seq, 12000, ErrorCode::kOk,
                                 SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("post_reading_curiosity"));
    LUMA_EXPECT_EQ(curiosity_ptr->curiosityState(), CuriosityState::kSearchingUser);
    LUMA_EXPECT_TRUE(hasAction(handoff.cmds, SkillAction::kLookAtYaw));

    // 3. 巡检途中用户重新摊开书本 -> ReadingAssist (60) 立刻软抢占（绝不发 kHome 抽搐）
    auto preempt_out = reg.onSceneState(makeScene(13000, 1, 1, 0, 0));
    LUMA_EXPECT_EQ(reg.activeSkillName(), std::string("reading_assist"));
    LUMA_EXPECT_EQ(curiosity_ptr->curiosityState(), CuriosityState::kIdle);
    LUMA_EXPECT_FALSE(hasAction(preempt_out.cmds, SkillAction::kHome));
}

// ----------------------------------------------------------------------------
// C07: 云端 VLM 超时本地规则降级 + 物理安全熔断绝不发 kHome
// ----------------------------------------------------------------------------
LUMA_TEST(C07_VlmTimeoutFallbackAndSafetyFaultNoHome) {
    SafetyGuard guard;
    PostReadingCuriositySkill skill(guard);

    skill.onDomainEvent(makeReadingEnded(1000));
    skill.onSceneState(makeScene(1500, 1, 0, 1));
    skill.onSceneState(makeScene(61500, 1, 0, 1));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kConfirmingVlm);

    // 5.5s 无 VLM 回包 -> 超时降级本地规则，自动进第 1 段无声歪头凝视，且默认兜底台词就绪
    auto fb_out = skill.onTick(67000);
    LUMA_EXPECT_TRUE(fb_out.epoch_invalidated);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kPlayfulGaze);

    // 物理熔断抢占 -> 必须发 kStop 且绝不发 kHome
    auto fault_out = skill.onPreempted(PreemptReason::kSafetyFault, 68000);
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kIdle);
    LUMA_EXPECT_TRUE(hasAction(fault_out.cmds, SkillAction::kStop));
    LUMA_EXPECT_FALSE(hasAction(fault_out.cmds, SkillAction::kHome));
}

// ----------------------------------------------------------------------------
// C08: NPU 短暂漏检抖动 (<1.2s) 保留刷手机累计计时，真实放下 (>1.2s) 才清零
// ----------------------------------------------------------------------------
LUMA_TEST(C08_ShortDetectionFlickerPreservesContinuousPhoneTimer) {
    SafetyGuard guard;
    PostReadingCuriosityConfig cfg{};
    cfg.phone_confirm_ms = 6000;
    cfg.phone_dropout_grace_ms = 1200;
    PostReadingCuriositySkill skill(guard, cfg);

    skill.onDomainEvent(makeReadingEnded(1000));
    skill.onSceneState(makeScene(1500, 1, 0, 1));
    // 持续到 4000ms 时短暂漏检 person 400ms、又漏检 phone 500ms（均 < 1200ms 宽限）
    skill.onSceneState(makeScene(4000, 0, 0, 1));
    skill.onSceneState(makeScene(4400, 1, 0, 0));
    skill.onSceneState(makeScene(4900, 1, 0, 1));
    // 仍以最初 1500ms 起算，7500ms 满 6000ms 准时触发
    auto at_6s = skill.onSceneState(makeScene(7500, 1, 0, 1));
    LUMA_EXPECT_EQ(skill.curiosityState(), CuriosityState::kConfirmingVlm);
    LUMA_EXPECT_TRUE(at_6s.vlm_request.has_value());
}

LUMA_TEST_MAIN()
