#include "luma/skills/post_reading_curiosity_skill.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace luma::skills {

namespace {

constexpr float kRadToDeg = 57.2957795f;

void copyTtsText(char (&dst)[128], const std::string& text) noexcept {
    std::memset(dst, 0, sizeof(dst));
    const std::size_t n = std::min(text.size(), sizeof(dst) - 1U);
    if (n > 0) {
        std::memcpy(dst, text.data(), n);
    }
}

}  // namespace

const char* curiosityStateName(CuriosityState state) noexcept {
    switch (state) {
        case CuriosityState::kIdle:
            return "kIdle";
        case CuriosityState::kSearchingUser:
            return "kSearchingUser";
        case CuriosityState::kObservingUser:
            return "kObservingUser";
        case CuriosityState::kConfirmingVlm:
            return "kConfirmingVlm";
        case CuriosityState::kPlayfulGaze:
            return "kPlayfulGaze";
        case CuriosityState::kPlayfulRemind:
            return "kPlayfulRemind";
        case CuriosityState::kRetreating:
            return "kRetreating";
    }
    return "kUnknown";
}

PostReadingCuriositySkill::PostReadingCuriositySkill(const safety::SafetyGuard& safety_guard,
                                                     PostReadingCuriosityConfig cfg)
    : safety_guard_(safety_guard), cfg_(std::move(cfg)) {}

bool PostReadingCuriositySkill::wantsActivateOnDomainEvent(
    const SkillDomainEvent& ev) const noexcept {
    return state_ == CuriosityState::kIdle &&
           ev.type == SkillDomainEventType::kReadingSessionEnded;
}

core::SkillCmdMsg PostReadingCuriositySkill::makeCmd(core::SkillAction action,
                                                     core::SteadyMs now_ms) noexcept {
    core::SkillCmdMsg cmd{};
    cmd.cmd_seq = next_cmd_seq_++;
    cmd.issued_ms = now_ms;
    cmd.ttl_ms = cfg_.default_cmd_ttl_ms;
    cmd.action = action;
    cmd.tcp_type = core::TcpType::kLamp;
    return cmd;
}

float PostReadingCuriositySkill::clampYawDeg(float raw_deg) const noexcept {
    const auto& lim = safety_guard_.limits();
    return std::clamp(raw_deg, lim.id1_min_deg, lim.id1_max_deg);
}

void PostReadingCuriositySkill::resetToIdle() noexcept {
    state_ = CuriosityState::kIdle;
    pending_home_seq_ = 0;
    scan_index_ = 0;
    state_entered_ms_ = 0;
    scan_step_entered_ms_ = 0;
    phone_since_ms_ = 0;
    phone_lost_since_ms_ = 0;
    person_lost_since_ms_ = 0;
    last_has_person_ = false;
    last_has_phone_ = false;
    pending_remind_tts_.clear();
}

void PostReadingCuriositySkill::enterRetreating(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = CuriosityState::kRetreating;
    state_entered_ms_ = now_ms;
    core::SkillCmdMsg home = makeCmd(core::SkillAction::kHome, now_ms);
    pending_home_seq_ = home.cmd_seq;
    out.cmds.push_back(home);
}

void PostReadingCuriositySkill::enterPlayfulGaze(core::SteadyMs now_ms,
                                                 const std::string& vlm_tts,
                                                 SkillStepOutput& out) {
    state_ = CuriosityState::kPlayfulGaze;
    state_entered_ms_ = now_ms;
    pending_remind_tts_ = vlm_tts.empty() ? cfg_.fallback_remind_tts : vlm_tts;

    // L2 安全预检：构建俏皮歪头凝视位姿（受 SafetyGuard 工作空间与人头球形防撞禁区约束）
    core::ArmPose target = cfg_.gaze_base_pose;
    target.roll_deg = cfg_.playful_tilt_roll_deg;

    bool pose_safe = safety_guard_.validatePose(target, 900).ok();
    if (pose_safe && last_scene_.person_head_3d.valid != 0) {
        constexpr float kHeadExclusionRadiusMm = 150.0f;  // 110mm 人头半径 + 40mm 缓冲
        const float dx = target.x_mm - last_scene_.person_head_3d.x_mm;
        const float dy = target.y_mm - last_scene_.person_head_3d.y_mm;
        const float dz = target.z_mm - last_scene_.person_head_3d.z_mm;
        const float dist_sq = dx * dx + dy * dy + dz * dz;
        if (dist_sq < (kHeadExclusionRadiusMm * kHeadExclusionRadiusMm)) {
            pose_safe = false;
        }
    }

    if (pose_safe) {
        core::SkillCmdMsg move = makeCmd(core::SkillAction::kMovePose, now_ms);
        move.target_pose = target;
        move.duration_ms = 900;
        out.cmds.push_back(move);
    }

    // 两段式第 1 段：无声轻摆头/凝视，绝不提前发 kSpeakText
    core::SkillCmdMsg nudge = makeCmd(core::SkillAction::kGentleNudge, now_ms);
    nudge.nudge_level = 1;
    out.cmds.push_back(nudge);
}

SkillStepOutput PostReadingCuriositySkill::onDomainEvent(const SkillDomainEvent& ev) {
    SkillStepOutput out{};
    if (!wantsActivateOnDomainEvent(ev)) {
        return out;
    }

    state_ = CuriosityState::kSearchingUser;
    state_entered_ms_ = ev.timestamp_ms;
    scan_step_entered_ms_ = ev.timestamp_ms;
    scan_index_ = 0;
    phone_since_ms_ = 0;
    phone_lost_since_ms_ = 0;
    person_lost_since_ms_ = 0;
    last_has_person_ = false;
    last_has_phone_ = false;
    pending_remind_tts_.clear();

    // 第 1 步左右小幅巡检
    core::SkillCmdMsg look = makeCmd(core::SkillAction::kLookAtYaw, ev.timestamp_ms);
    look.target_yaw_deg = clampYawDeg(cfg_.scan_yaws_deg[0]);
    out.cmds.push_back(look);
    return out;
}

SkillStepOutput PostReadingCuriositySkill::onSceneState(const core::SceneStateMsg& scene) {
    SkillStepOutput out{};
    if (state_ == CuriosityState::kIdle || state_ == CuriosityState::kRetreating) {
        return out;
    }

    last_scene_ = scene;
    last_has_person_ = (scene.has_person != 0);
    last_has_phone_ = (scene.has_phone != 0);

    if (state_ == CuriosityState::kSearchingUser) {
        if (last_has_person_) {
            state_ = CuriosityState::kObservingUser;
            state_entered_ms_ = scene.timestamp_ms;
            person_lost_since_ms_ = 0;
            phone_since_ms_ = last_has_phone_ ? scene.timestamp_ms : 0;

            // 若全局眼给出人头 3D 坐标，转向朝向人头（严格夹紧 ID1 <= +28°）
            if (scene.person_head_3d.valid != 0 &&
                (std::fabs(scene.person_head_3d.x_mm) > 1e-3f ||
                 std::fabs(scene.person_head_3d.y_mm) > 1e-3f)) {
                const float yaw_deg =
                    std::atan2(-scene.person_head_3d.y_mm, scene.person_head_3d.x_mm) * kRadToDeg;
                core::SkillCmdMsg look = makeCmd(core::SkillAction::kLookAtYaw, scene.timestamp_ms);
                look.target_yaw_deg = clampYawDeg(yaw_deg);
                out.cmds.push_back(look);
            }
        }
        return out;
    }

    if (state_ == CuriosityState::kObservingUser) {
        if (!last_has_person_) {
            if (phone_since_ms_ != 0) {
                if (phone_lost_since_ms_ == 0) {
                    phone_lost_since_ms_ = scene.timestamp_ms;
                } else if ((scene.timestamp_ms - phone_lost_since_ms_) >=
                           cfg_.phone_dropout_grace_ms) {
                    phone_since_ms_ = 0;
                    phone_lost_since_ms_ = 0;
                }
            }
            if (person_lost_since_ms_ == 0) {
                person_lost_since_ms_ = scene.timestamp_ms;
            } else if ((scene.timestamp_ms - person_lost_since_ms_) >= cfg_.person_lost_ms) {
                // 观察途中确认离席 -> 4C 静默归位
                enterRetreating(scene.timestamp_ms, out);
            }
            return out;
        }

        person_lost_since_ms_ = 0;
        if (last_has_phone_) {
            if (phone_lost_since_ms_ != 0) {
                if ((scene.timestamp_ms - phone_lost_since_ms_) >= cfg_.phone_dropout_grace_ms) {
                    phone_since_ms_ = scene.timestamp_ms;
                }
                phone_lost_since_ms_ = 0;
            }
            if (phone_since_ms_ == 0) {
                phone_since_ms_ = scene.timestamp_ms;
            } else if ((scene.timestamp_ms - phone_since_ms_) >= cfg_.phone_confirm_ms) {
                // 连续人+手机满 60s -> 触发 VLM 慢思考确认
                state_ = CuriosityState::kConfirmingVlm;
                state_entered_ms_ = scene.timestamp_ms;
                VlmConfirmRequest req{};
                req.request_epoch = ++epoch_;
                req.created_ms = scene.timestamp_ms;
                req.scene_snapshot = scene;
                req.trigger_reason = "post_reading_phone_60s";
                out.vlm_request = std::move(req);
            }
        } else if (phone_since_ms_ != 0) {
            if (phone_lost_since_ms_ == 0) {
                phone_lost_since_ms_ = scene.timestamp_ms;
            } else if ((scene.timestamp_ms - phone_lost_since_ms_) >=
                       cfg_.phone_dropout_grace_ms) {
                // 真正放下手机超过宽限窗 -> 清零计时，防止碎片化看一眼手机累计误触
                phone_since_ms_ = 0;
                phone_lost_since_ms_ = 0;
            }
        }
        return out;
    }

    return out;
}

SkillStepOutput PostReadingCuriositySkill::onVlmResult(const VlmConfirmResult& result,
                                                       core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ != CuriosityState::kConfirmingVlm || result.request_epoch != epoch_) {
        return out;
    }

    if (result.intent == VlmIntent::kDenyPlayingPhone) {
        enterPlayfulGaze(now_ms, result.reply_tts, out);
    } else {
        // 未确认刷手机或要求停止 -> 静默退场
        enterRetreating(now_ms, out);
    }
    return out;
}

SkillStepOutput PostReadingCuriositySkill::onTick(core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ == CuriosityState::kIdle) {
        return out;
    }

    if (state_ == CuriosityState::kSearchingUser) {
        if ((now_ms - scan_step_entered_ms_) >= cfg_.scan_dwell_ms) {
            ++scan_index_;
            if (scan_index_ < cfg_.scan_yaws_deg.size()) {
                scan_step_entered_ms_ = now_ms;
                core::SkillCmdMsg look = makeCmd(core::SkillAction::kLookAtYaw, now_ms);
                look.target_yaw_deg = clampYawDeg(cfg_.scan_yaws_deg[scan_index_]);
                out.cmds.push_back(look);
            } else {
                // 3 个巡检角度全扫完仍无人 -> 4C 离席静默低功耗回位（0 语音）
                enterRetreating(now_ms, out);
            }
        }
        return out;
    }

    if (state_ == CuriosityState::kObservingUser) {
        if (phone_since_ms_ != 0 && phone_lost_since_ms_ != 0 &&
            (now_ms - phone_lost_since_ms_) >= cfg_.phone_dropout_grace_ms) {
            phone_since_ms_ = 0;
            phone_lost_since_ms_ = 0;
        }
        if (person_lost_since_ms_ != 0 && (now_ms - person_lost_since_ms_) >= cfg_.person_lost_ms) {
            enterRetreating(now_ms, out);
            return out;
        }
        if (last_has_person_ && last_has_phone_ && phone_since_ms_ != 0 &&
            (now_ms - phone_since_ms_) >= cfg_.phone_confirm_ms) {
            state_ = CuriosityState::kConfirmingVlm;
            state_entered_ms_ = now_ms;
            VlmConfirmRequest req{};
            req.request_epoch = ++epoch_;
            req.created_ms = now_ms;
            req.scene_snapshot = last_scene_;
            req.trigger_reason = "post_reading_phone_60s";
            out.vlm_request = std::move(req);
            return out;
        }
        if ((now_ms - state_entered_ms_) >= cfg_.observe_max_ms) {
            // 超过最大观察窗口（用户在发呆/休息）-> 静默退场不打扰
            enterRetreating(now_ms, out);
        }
        return out;
    }

    if (state_ == CuriosityState::kConfirmingVlm) {
        if ((now_ms - state_entered_ms_) >= cfg_.vlm_guard_timeout_ms) {
            ++epoch_;
            out.epoch_invalidated = true;
            if (last_has_person_ && last_has_phone_) {
                // 云端 VLM 超时降级本地规则：仍见人+手机 -> 进两段式凝视
                enterPlayfulGaze(now_ms, "", out);
            } else {
                enterRetreating(now_ms, out);
            }
        }
        return out;
    }

    if (state_ == CuriosityState::kPlayfulGaze) {
        if ((now_ms - state_entered_ms_) >= cfg_.gaze_hold_ms) {
            if (last_has_person_ && last_has_phone_) {
                // 两段式第 2 段：凝视 3s 后仍在刷手机 -> 开口温柔/俏皮提醒
                state_ = CuriosityState::kPlayfulRemind;
                state_entered_ms_ = now_ms;
                core::SkillCmdMsg speak = makeCmd(core::SkillAction::kSpeakText, now_ms);
                copyTtsText(speak.tts_text, pending_remind_tts_);
                out.cmds.push_back(speak);
            } else {
                // 凝视期间用户已放下手机或离开 -> 克制不啰嗦，直接静默收拢
                enterRetreating(now_ms, out);
            }
        }
        return out;
    }

    if (state_ == CuriosityState::kPlayfulRemind) {
        if ((now_ms - state_entered_ms_) >= cfg_.remind_hold_ms) {
            enterRetreating(now_ms, out);
        }
        return out;
    }

    if (state_ == CuriosityState::kRetreating) {
        if ((now_ms - state_entered_ms_) >= cfg_.retreat_timeout_ms) {
            resetToIdle();
        }
        return out;
    }

    return out;
}

SkillStepOutput PostReadingCuriositySkill::onCmdAck(const core::SkillCmdAckMsg& ack) {
    SkillStepOutput out{};
    if (state_ == CuriosityState::kRetreating && ack.cmd_seq == pending_home_seq_) {
        resetToIdle();
    }
    return out;
}

SkillStepOutput PostReadingCuriositySkill::onVoiceCommand(const VoiceCommandEvent&) {
    return {};
}

SkillStepOutput PostReadingCuriositySkill::onPreempted(PreemptReason reason,
                                                       core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ == CuriosityState::kIdle) {
        return out;
    }
    ++epoch_;
    out.epoch_invalidated = true;

    if (reason == PreemptReason::kPreemptedByHigherSkill) {
        // 软交接给更高优技能（如用户重新摊开书激活伴读）：禁止发 kHome 防抽搐
        resetToIdle();
        return out;
    }

    if (reason == PreemptReason::kUserStop) {
        enterRetreating(now_ms, out);
        return out;
    }

    // kSafetyFault：原地 kStop，严禁发 kHome
    resetToIdle();
    out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
    return out;
}

}  // namespace luma::skills
