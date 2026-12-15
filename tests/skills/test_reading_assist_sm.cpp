#include "luma/skills/reading_assist_sm.hpp"
#include "test_framework.hpp"

#include <algorithm>
#include <cmath>

using luma::core::ArmPose;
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
using luma::skills::ReadingAssistConfig;
using luma::skills::ReadingAssistSM;
using luma::skills::ReadingState;
using luma::skills::ReadingStepOutput;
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
                               uint8_t reading_debounced,
                               Point3f book_3d = {220.0f, 0.0f, 90.0f, 1, {0, 0, 0}},
                               Point3f head_3d = {260.0f, -150.0f, 320.0f, 1, {0, 0, 0}}) {
    SceneStateMsg s{};
    s.timestamp_ms = ts_ms;
    s.ambient_lux = lux;
    s.has_person = person;
    s.has_book = book;
    s.has_phone = phone;
    s.reading_debounced = reading_debounced;
    s.book_center_3d = book_3d;
    s.person_head_3d = head_3d;
    return s;
}

}  // namespace

// ----------------------------------------------------------------------------
// R01: 施密特滞回照度门控与未接 BH1750 兼容
// ----------------------------------------------------------------------------
LUMA_TEST(R01_LuxHysteresisSchmittTriggerAndMissingSensor) {
    SafetyGuard guard;
    ReadingAssistConfig cfg{};
    cfg.treat_missing_lux_as_dark = true;
    ReadingAssistSM sm(guard, cfg);

    // 初始非暗光，45 lux 处于死区 [35, 80]，保持 false
    LUMA_EXPECT_FALSE(sm.updateDarkState(45.0f));
    // 跌破 35 lux -> 进入暗光
    LUMA_EXPECT_TRUE(sm.updateDarkState(20.0f));
    // 回升到 60 lux 仍在死区内 -> 保持 true，避免灯头闪烁
    LUMA_EXPECT_TRUE(sm.updateDarkState(60.0f));
    LUMA_EXPECT_TRUE(sm.updateDarkState(80.0f));
    // 严格超过 80 lux -> 退出暗光
    LUMA_EXPECT_FALSE(sm.updateDarkState(80.5f));
    // 回到 40 lux 仍在死区 -> 保持 false
    LUMA_EXPECT_FALSE(sm.updateDarkState(40.0f));

    // 未接传感器 (ambient_lux < 0) 按 treat_missing_lux_as_dark 控制
    LUMA_EXPECT_TRUE(sm.updateDarkState(-1.0f));

    ReadingAssistConfig strict_cfg{};
    strict_cfg.treat_missing_lux_as_dark = false;
    ReadingAssistSM strict_sm(guard, strict_cfg);
    LUMA_EXPECT_FALSE(strict_sm.updateDarkState(-1.0f));
}

// ----------------------------------------------------------------------------
// R02: 避人头防眩光双侧选位 + L2 SafetyGuard Fail-Closed
// ----------------------------------------------------------------------------
LUMA_TEST(R02_SelectSafeLampPoseDualSideFallbackAndHeadExclusion) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    // 1. 书本在 (220, 0, 90)，人头在远处 (-150y, 320z)：首选 +Y 安全空旷侧 (+70mm)
    const Point3f book{220.0f, 0.0f, 90.0f, 1, {0, 0, 0}};
    const Point3f far_head{220.0f, -200.0f, 340.0f, 1, {0, 0, 0}};
    const auto p1 = sm.selectSafeLampPose(book, far_head);
    LUMA_EXPECT_TRUE(p1.has_value());
    LUMA_EXPECT_TRUE(std::fabs(p1->y_mm - 70.0f) < 1e-3f);
    LUMA_EXPECT_TRUE(std::fabs(p1->z_mm - 300.0f) < 1e-3f);
    LUMA_EXPECT_TRUE(guard.validatePose(*p1, sm.config().approach_duration_ms).ok());

    // 2. 人头刚好挡住 +Y 侧候选位 (220, +70, 300)，自动切到 -Y 侧 (220, -70, 300)
    //    atan2(+70, 220) ≈ +17.6° <= +28° 合法
    const Point3f head_blocking_pos_y{220.0f, 90.0f, 300.0f, 1, {0, 0, 0}};
    const auto p2 = sm.selectSafeLampPose(book, head_blocking_pos_y);
    LUMA_EXPECT_TRUE(p2.has_value());
    LUMA_EXPECT_TRUE(std::fabs(p2->y_mm - (-70.0f)) < 1e-3f);
    LUMA_EXPECT_TRUE(guard.validatePose(*p2, sm.config().approach_duration_ms).ok());

    // 3. 书在紧邻 +28° 墙侧 (200, -90, 90)：
    //    -Y 侧 (-160) 与正上方均偏航/被头球挡住，若 +Y 侧也被头球遮挡 -> Fail-Closed 返回 nullopt
    const Point3f wall_book{200.0f, -90.0f, 90.0f, 1, {0, 0, 0}};
    const Point3f head_blocking_left{200.0f, -20.0f, 300.0f, 1, {0, 0, 0}};
    const auto p3 = sm.selectSafeLampPose(wall_book, head_blocking_left);
    LUMA_EXPECT_FALSE(p3.has_value());

    // 4. 3D 坐标尚未标定 (valid == 0) 时回退至合法默认安全伴读位
    const Point3f invalid_book{0.0f, 0.0f, 0.0f, 0, {0, 0, 0}};
    const auto p4 = sm.selectSafeLampPose(invalid_book, far_head);
    LUMA_EXPECT_TRUE(p4.has_value());
    LUMA_EXPECT_TRUE(guard.validatePose(*p4, sm.config().approach_duration_ms).ok());
}

// ----------------------------------------------------------------------------
// R03: 场景 1 完整闭环主干（8 态全链路 + 单调 cmd_seq + 5s 合书确认）
// ----------------------------------------------------------------------------
LUMA_TEST(R03_HappyPathEndToEndBedsideReading) {
    SafetyGuard guard;
    ReadingAssistConfig cfg{};
    cfg.book_lost_confirm_ms = 5000;
    ReadingAssistSM sm(guard, cfg);
    sm.setPriorYawDeg(-15.0f);

    LUMA_EXPECT_EQ(sm.state(), ReadingState::kIdle);

    // 1. 暗光下初现人 + 书 -> kOrienting 并下发 kLookAtYaw(-15°)
    auto out1 = sm.onSceneState(makeReadingScene(1000, 18.0f, 1, 1, 0, 0));
    LUMA_EXPECT_EQ(out1.curr_state, ReadingState::kOrienting);
    const auto* look_cmd = findAction(out1.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(look_cmd != nullptr);
    if (look_cmd != nullptr) {
        LUMA_EXPECT_TRUE(std::fabs(look_cmd->target_yaw_deg - (-15.0f)) < 1e-3f);
    }
    const uint32_t seq1 = (look_cmd != nullptr) ? look_cmd->cmd_seq : 0;

    // 2. 视野见人见书 -> 进入 kObserving
    auto out2 = sm.onSceneState(makeReadingScene(1500, 18.0f, 1, 1, 0, 0));
    LUMA_EXPECT_EQ(out2.curr_state, ReadingState::kObserving);

    // 3. 3s 防抖通过 -> 锁定 epoch 并请求异步 VLM 确认 (kConfirmingVlm)
    auto out3 = sm.onSceneState(makeReadingScene(4500, 18.0f, 1, 1, 0, 1));
    LUMA_EXPECT_EQ(out3.curr_state, ReadingState::kConfirmingVlm);
    LUMA_EXPECT_TRUE(out3.vlm_request.has_value());
    const uint64_t req_epoch = out3.vlm_request.has_value() ? out3.vlm_request->request_epoch : 0;

    // 4. VLM 返回 kConfirmReading -> 选位过 L2 预检并发 kMovePose 切 kApproaching
    VlmConfirmResult vlm_ok{req_epoch, VlmIntent::kConfirmReading, false, "我帮你把灯调亮一点"};
    auto out4 = sm.onVlmResult(vlm_ok, 4800);
    LUMA_EXPECT_EQ(out4.curr_state, ReadingState::kApproaching);
    const auto* move_cmd = findAction(out4.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(move_cmd != nullptr);
    if (move_cmd != nullptr) {
        LUMA_EXPECT_TRUE(move_cmd->cmd_seq > seq1);
        LUMA_EXPECT_TRUE(guard.validatePose(move_cmd->target_pose, move_cmd->duration_ms).ok());
    }

    // 5. motiond 返回 kMovePose Completed -> 渐亮 + 轻声播报 + 开启 20Hz 快环追踪
    SkillCmdAckMsg move_ack{};
    move_ack.cmd_seq = (move_cmd != nullptr) ? move_cmd->cmd_seq : 0;
    move_ack.timestamp_ms = 6200;
    move_ack.result = ErrorCode::kOk;
    move_ack.state = CmdAckState::kCompleted;
    auto out5 = sm.onCmdAck(move_ack);
    LUMA_EXPECT_EQ(out5.curr_state, ReadingState::kIlluminatingTrack);
    const auto* light_on = findAction(out5.cmds, SkillAction::kSetLightPwm);
    LUMA_EXPECT_TRUE(light_on != nullptr);
    if (light_on != nullptr) {
        LUMA_EXPECT_EQ(light_on->light_percent, static_cast<uint8_t>(75));
        LUMA_EXPECT_EQ(light_on->light_fade_ms, static_cast<uint16_t>(800));
    }
    LUMA_EXPECT_TRUE(hasAction(out5.cmds, SkillAction::kSpeakText));
    LUMA_EXPECT_TRUE(hasAction(out5.cmds, SkillAction::kTrackBookStart));

    // 6. 合书持续 4999ms 不退；满 5000ms 进入 kRetreating 并关追踪/缓暗关灯/回 Home
    auto out6a = sm.onSceneState(makeReadingScene(10000, 18.0f, 1, 0, 0, 0));
    LUMA_EXPECT_EQ(out6a.curr_state, ReadingState::kIlluminatingTrack);
    auto out6b = sm.onTick(14999);
    LUMA_EXPECT_EQ(out6b.curr_state, ReadingState::kIlluminatingTrack);
    auto out6c = sm.onTick(15000);
    LUMA_EXPECT_EQ(out6c.curr_state, ReadingState::kRetreating);
    LUMA_EXPECT_TRUE(hasAction(out6c.cmds, SkillAction::kTrackBookStop));
    const auto* light_off = findAction(out6c.cmds, SkillAction::kSetLightPwm);
    LUMA_EXPECT_TRUE(light_off != nullptr);
    if (light_off != nullptr) {
        LUMA_EXPECT_EQ(light_off->light_percent, static_cast<uint8_t>(0));
        LUMA_EXPECT_EQ(light_off->light_fade_ms, static_cast<uint16_t>(1500));
    }
    const auto* home_cmd = findAction(out6c.cmds, SkillAction::kHome);
    LUMA_EXPECT_TRUE(home_cmd != nullptr);

    // 7. kHome 到位 -> 回到 kIdle
    SkillCmdAckMsg home_ack{};
    home_ack.cmd_seq = (home_cmd != nullptr) ? home_cmd->cmd_seq : 0;
    home_ack.timestamp_ms = 16500;
    home_ack.state = CmdAckState::kCompleted;
    auto out7 = sm.onCmdAck(home_ack);
    LUMA_EXPECT_EQ(out7.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_FALSE(sm.isActive());
}

// ----------------------------------------------------------------------------
// R04: 过时 VLM epoch 100% 拦截，以及识别“玩手机”拒亮打扰
// ----------------------------------------------------------------------------
LUMA_TEST(R04_StaleVlmEpochRejectedAndPlayingPhoneDenied) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    sm.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    sm.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto out_vlm = sm.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_EQ(out_vlm.curr_state, ReadingState::kConfirmingVlm);
    LUMA_EXPECT_TRUE(out_vlm.vlm_request.has_value());
    const uint64_t valid_epoch =
        out_vlm.vlm_request.has_value() ? out_vlm.vlm_request->request_epoch : 10;

    // 过时 epoch (valid_epoch - 1 与 valid_epoch + 99) 必须被静默丢弃
    auto stale1 = sm.onVlmResult({valid_epoch - 1, VlmIntent::kConfirmReading, false, ""}, 4300);
    LUMA_EXPECT_EQ(stale1.curr_state, ReadingState::kConfirmingVlm);
    LUMA_EXPECT_TRUE(stale1.cmds.empty());

    auto stale2 = sm.onVlmResult({valid_epoch + 99, VlmIntent::kConfirmReading, false, ""}, 4350);
    LUMA_EXPECT_EQ(stale2.curr_state, ReadingState::kConfirmingVlm);
    LUMA_EXPECT_TRUE(stale2.cmds.empty());

    // 匹配 epoch 返回 kDenyPlayingPhone -> 不开灯不移动，直接退回 kIdle
    auto denied = sm.onVlmResult({valid_epoch, VlmIntent::kDenyPlayingPhone, false, ""}, 4500);
    LUMA_EXPECT_EQ(denied.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_FALSE(hasAction(denied.cmds, SkillAction::kMovePose));
    LUMA_EXPECT_FALSE(hasAction(denied.cmds, SkillAction::kSetLightPwm));
}

// ----------------------------------------------------------------------------
// R05: VLM 超时 5500ms 自动降级本地确定性规则
// ----------------------------------------------------------------------------
LUMA_TEST(R05_VlmTimeoutDegradesToLocalRuleFallback) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    sm.onSceneState(makeReadingScene(1000, 20.0f, 1, 1, 0, 0));
    sm.onSceneState(makeReadingScene(1200, 20.0f, 1, 1, 0, 0));
    auto out_vlm = sm.onSceneState(makeReadingScene(4200, 20.0f, 1, 1, 0, 1));
    LUMA_EXPECT_EQ(out_vlm.curr_state, ReadingState::kConfirmingVlm);

    // 5499ms 仍等待
    auto wait_tick = sm.onTick(4200 + 5499);
    LUMA_EXPECT_EQ(wait_tick.curr_state, ReadingState::kConfirmingVlm);

    // 满 5500ms 触发本地规则降级：reading_debounced==1 && is_dark && !has_phone -> kApproaching
    auto fallback_tick = sm.onTick(4200 + 5500);
    LUMA_EXPECT_EQ(fallback_tick.curr_state, ReadingState::kApproaching);
    LUMA_EXPECT_TRUE(hasAction(fallback_tick.cmds, SkillAction::kMovePose));
}

// ----------------------------------------------------------------------------
// R06: 短时遮挡不误关灯，室内开大灯 (>80 lux) 立即优雅退场
// ----------------------------------------------------------------------------
LUMA_TEST(R06_BriefBookOcclusionDoesNotRetreatAndBrightLightExits) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    sm.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    sm.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm = sm.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    const uint64_t req_epoch = vlm.vlm_request.has_value() ? vlm.vlm_request->request_epoch : 0;
    auto app = sm.onVlmResult({req_epoch, VlmIntent::kConfirmReading, false, ""}, 4400);
    const auto* move_cmd = findAction(app.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(move_cmd != nullptr);
    sm.onCmdAck({move_cmd != nullptr ? move_cmd->cmd_seq : 0, 5800, ErrorCode::kOk,
                 SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(sm.state(), ReadingState::kIlluminatingTrack);

    // 短时遮挡 3s 后恢复，再遮挡 4s：累计未达连续 5s，不能误关灯
    sm.onSceneState(makeReadingScene(6000, 15.0f, 1, 0, 0, 0));
    LUMA_EXPECT_EQ(sm.onTick(9000).curr_state, ReadingState::kIlluminatingTrack);
    sm.onSceneState(makeReadingScene(9200, 15.0f, 1, 1, 0, 1));
    sm.onSceneState(makeReadingScene(10000, 15.0f, 1, 0, 0, 0));
    LUMA_EXPECT_EQ(sm.onTick(14000).curr_state, ReadingState::kIlluminatingTrack);

    // 重新看到书，但用户开了吸顶灯 (ambient_lux = 85 > 80) -> 立即退场
    auto bright_out = sm.onSceneState(makeReadingScene(14500, 85.0f, 1, 1, 0, 1));
    LUMA_EXPECT_EQ(bright_out.curr_state, ReadingState::kRetreating);
    LUMA_EXPECT_TRUE(hasAction(bright_out.cmds, SkillAction::kTrackBookStop));
    LUMA_EXPECT_TRUE(hasAction(bright_out.cmds, SkillAction::kSetLightPwm));
    LUMA_EXPECT_TRUE(hasAction(bright_out.cmds, SkillAction::kHome));
}

// ----------------------------------------------------------------------------
// R07: 语音唤醒越界 DOA 钳位/回退、12s 寻人超时与语音喊停失效 epoch
// ----------------------------------------------------------------------------
LUMA_TEST(R07_VoiceWakeDoaClampingOrientTimeoutAndVoiceStop) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);
    sm.setPriorYawDeg(-20.0f);

    // 1. DOA = +45° 突破底座 +28° 硬红线 -> 回退使用合法先验角 -20°
    auto wake_out = sm.onVoiceCommand({1000, VoiceCommandType::kWake, true, 45.0f});
    LUMA_EXPECT_EQ(wake_out.curr_state, ReadingState::kOrienting);
    const auto* yaw_cmd = findAction(wake_out.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(yaw_cmd != nullptr);
    if (yaw_cmd != nullptr) {
        LUMA_EXPECT_TRUE(yaw_cmd->target_yaw_deg <= guard.limits().id1_max_deg);
        LUMA_EXPECT_TRUE(std::fabs(yaw_cmd->target_yaw_deg - (-20.0f)) < 1e-3f);
    }

    // 2. 12s 未找到人/书 -> kHome 并归回 kIdle
    LUMA_EXPECT_EQ(sm.onTick(12999).curr_state, ReadingState::kOrienting);
    auto timeout_out = sm.onTick(13000);
    LUMA_EXPECT_EQ(timeout_out.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_TRUE(hasAction(timeout_out.cmds, SkillAction::kHome));

    // 3. 在 kConfirmingVlm 期间语音喊停 -> 立即失效 epoch 并发 kHome 退出
    sm.onSceneState(makeReadingScene(20000, 15.0f, 1, 1, 0, 0));
    sm.onSceneState(makeReadingScene(20200, 15.0f, 1, 1, 0, 0));
    auto vlm_out = sm.onSceneState(makeReadingScene(23200, 15.0f, 1, 1, 0, 1));
    LUMA_EXPECT_EQ(vlm_out.curr_state, ReadingState::kConfirmingVlm);
    const uint64_t old_epoch =
        vlm_out.vlm_request.has_value() ? vlm_out.vlm_request->request_epoch : 0;

    auto stop_out = sm.onVoiceCommand({23500, VoiceCommandType::kStop, false, 0.0f});
    LUMA_EXPECT_EQ(stop_out.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_TRUE(stop_out.epoch_invalidated);
    LUMA_EXPECT_TRUE(hasAction(stop_out.cmds, SkillAction::kHome));

    // 随后迟到的 VLM 回包因 epoch 已递增被彻底丢弃
    auto late_vlm = sm.onVlmResult({old_epoch, VlmIntent::kConfirmReading, false, ""}, 24000);
    LUMA_EXPECT_EQ(late_vlm.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_TRUE(late_vlm.cmds.empty());
}

// ----------------------------------------------------------------------------
// R08: 严重安全事件就地熔断静止（严禁盲目 kHome），冷却/人工复位后恢复
// ----------------------------------------------------------------------------
LUMA_TEST(R08_SafetyFaultHaltsInPlaceWithoutBlindHomeAndRecoversAfterCooldown) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    sm.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    sm.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm = sm.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    const uint64_t req_epoch = vlm.vlm_request.has_value() ? vlm.vlm_request->request_epoch : 0;
    auto app = sm.onVlmResult({req_epoch, VlmIntent::kConfirmReading, false, ""}, 4400);
    const auto* move_cmd = findAction(app.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(move_cmd != nullptr);
    sm.onCmdAck({move_cmd != nullptr ? move_cmd->cmd_seq : 0, 5800, ErrorCode::kOk,
                 SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(sm.state(), ReadingState::kIlluminatingTrack);

    // 1. severity==1 仅警告，不应进 kSafeFault
    SafetyEventMsg warn_ev{};
    warn_ev.timestamp_ms = 6000;
    warn_ev.code = SafetyViolationCode::kBaseYawLimit;
    warn_ev.severity = 1;
    warn_ev.source_layer = SafetyLayer::kExecutionFinalGate;
    auto warn_out = sm.onSafetyEvent(warn_ev);
    LUMA_EXPECT_EQ(warn_out.curr_state, ReadingState::kIlluminatingTrack);

    // 2. severity==2 (Critical) -> 立刻停追踪 + kStop 原地保持，绝不能盲发 kHome
    SafetyEventMsg crit_ev{};
    crit_ev.timestamp_ms = 7000;
    crit_ev.code = SafetyViolationCode::kHeadExclusionZone;
    crit_ev.severity = 2;
    crit_ev.source_layer = SafetyLayer::kExecutionFinalGate;
    auto fault_out = sm.onSafetyEvent(crit_ev);
    LUMA_EXPECT_EQ(fault_out.curr_state, ReadingState::kSafeFault);
    LUMA_EXPECT_TRUE(fault_out.epoch_invalidated);
    LUMA_EXPECT_TRUE(hasAction(fault_out.cmds, SkillAction::kTrackBookStop));
    LUMA_EXPECT_TRUE(hasAction(fault_out.cmds, SkillAction::kStop));
    LUMA_EXPECT_FALSE(hasAction(fault_out.cmds, SkillAction::kHome));

    // 3. 9999ms 仍在冷却中，满 10000ms 后发 kHome 归回 kIdle
    LUMA_EXPECT_EQ(sm.onTick(16999).curr_state, ReadingState::kSafeFault);
    auto recover_out = sm.onTick(17000);
    LUMA_EXPECT_EQ(recover_out.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_TRUE(hasAction(recover_out.cmds, SkillAction::kHome));
}

// ----------------------------------------------------------------------------
// R09: 书本优先伴读维持（见书即保灯，不因近景缺少 person 误关灯；合书默认 18s 退出）
// ----------------------------------------------------------------------------
LUMA_TEST(R09_BookPriorityHoldsLampWithoutPersonAndExitsAfter18s) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    LUMA_EXPECT_FALSE(sm.config().require_person_during_tracking);
    LUMA_EXPECT_EQ(sm.config().book_lost_confirm_ms, int64_t{18000});

    // 进入 kIlluminatingTrack
    sm.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    sm.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto vlm = sm.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    const uint64_t req_epoch = vlm.vlm_request.has_value() ? vlm.vlm_request->request_epoch : 0;
    auto app = sm.onVlmResult({req_epoch, VlmIntent::kConfirmReading, false, ""}, 4400);
    const auto* move_cmd = findAction(app.cmds, SkillAction::kMovePose);
    LUMA_EXPECT_TRUE(move_cmd != nullptr);
    sm.onCmdAck({move_cmd != nullptr ? move_cmd->cmd_seq : 0, 5800, ErrorCode::kOk,
                 SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    LUMA_EXPECT_EQ(sm.state(), ReadingState::kIlluminatingTrack);

    // 腕部近景连续 30s 只有书、看不到人 (has_person=0, has_book=1)：严禁误关灯
    sm.onSceneState(makeReadingScene(6000, 15.0f, 0, 1, 0, 0));
    LUMA_EXPECT_EQ(sm.onTick(20000).curr_state, ReadingState::kIlluminatingTrack);
    LUMA_EXPECT_EQ(sm.onSceneState(makeReadingScene(36000, 15.0f, 0, 1, 0, 0)).curr_state,
                   ReadingState::kIlluminatingTrack);

    // 合书后连续 17999ms 不退，满 18000ms 才进入 kRetreating
    sm.onSceneState(makeReadingScene(40000, 15.0f, 0, 0, 0, 0));
    LUMA_EXPECT_EQ(sm.onTick(57999).curr_state, ReadingState::kIlluminatingTrack);
    auto retreat_out = sm.onTick(58000);
    LUMA_EXPECT_EQ(retreat_out.curr_state, ReadingState::kRetreating);
    LUMA_EXPECT_TRUE(hasAction(retreat_out.cmds, SkillAction::kSetLightPwm));

    // 可选显式开启 require_person_during_tracking 时，仍支持 8s 离席退场
    ReadingAssistConfig strict_cfg{};
    strict_cfg.require_person_during_tracking = true;
    ReadingAssistSM strict_sm(guard, strict_cfg);
    strict_sm.onSceneState(makeReadingScene(1000, 15.0f, 1, 1, 0, 0));
    strict_sm.onSceneState(makeReadingScene(1200, 15.0f, 1, 1, 0, 0));
    auto svlm = strict_sm.onSceneState(makeReadingScene(4200, 15.0f, 1, 1, 0, 1));
    const uint64_t sepoch = svlm.vlm_request.has_value() ? svlm.vlm_request->request_epoch : 0;
    auto sapp = strict_sm.onVlmResult({sepoch, VlmIntent::kConfirmReading, false, ""}, 4400);
    const auto* smove = findAction(sapp.cmds, SkillAction::kMovePose);
    strict_sm.onCmdAck({smove != nullptr ? smove->cmd_seq : 0, 5800, ErrorCode::kOk,
                        SafetyViolationCode::kNone, CmdAckState::kCompleted, 0});
    strict_sm.onSceneState(makeReadingScene(6000, 15.0f, 0, 1, 0, 0));
    LUMA_EXPECT_EQ(strict_sm.onTick(13999).curr_state, ReadingState::kIlluminatingTrack);
    LUMA_EXPECT_EQ(strict_sm.onTick(14000).curr_state, ReadingState::kRetreating);
}

// ----------------------------------------------------------------------------
// R10: kOrienting 期间再次收到合法 DOA 唤醒可平滑改向，越界角度保持拦截
// ----------------------------------------------------------------------------
LUMA_TEST(R10_ReorientDuringOrientingOnFreshValidDoaWake) {
    SafetyGuard guard;
    ReadingAssistSM sm(guard);

    auto out1 = sm.onVoiceCommand({1000, VoiceCommandType::kWake, true, -30.0f});
    LUMA_EXPECT_EQ(out1.curr_state, ReadingState::kOrienting);
    const auto* look1 = findAction(out1.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(look1 != nullptr);
    if (look1 != nullptr) {
        LUMA_EXPECT_TRUE(std::fabs(look1->target_yaw_deg - (-30.0f)) < 1e-3f);
    }

    // 寻人途中在另一方向再次唤醒 -> 下发新目标偏航 -65° 并刷新超时起点
    auto out2 = sm.onVoiceCommand({8000, VoiceCommandType::kWake, true, -65.0f});
    LUMA_EXPECT_EQ(out2.curr_state, ReadingState::kOrienting);
    const auto* look2 = findAction(out2.cmds, SkillAction::kLookAtYaw);
    LUMA_EXPECT_TRUE(look2 != nullptr);
    if (look2 != nullptr) {
        LUMA_EXPECT_TRUE(std::fabs(look2->target_yaw_deg - (-65.0f)) < 1e-3f);
    }

    // 越界 +45° 不得在 kOrienting 再次发令
    auto out3 = sm.onVoiceCommand({9000, VoiceCommandType::kWake, true, 45.0f});
    LUMA_EXPECT_EQ(out3.curr_state, ReadingState::kOrienting);
    LUMA_EXPECT_TRUE(out3.cmds.empty());

    // 超时起点已刷新到 8000ms，因此 t=19999ms 仍在 kOrienting，t=20000ms 才归位
    LUMA_EXPECT_EQ(sm.onTick(19999).curr_state, ReadingState::kOrienting);
    auto out4 = sm.onTick(20000);
    LUMA_EXPECT_EQ(out4.curr_state, ReadingState::kIdle);
    LUMA_EXPECT_TRUE(hasAction(out4.cmds, SkillAction::kHome));
}

LUMA_TEST_MAIN()
