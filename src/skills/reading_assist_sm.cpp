#include "luma/skills/reading_assist_sm.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace luma::skills {

const char* readingStateName(ReadingState state) noexcept {
    switch (state) {
        case ReadingState::kIdle:
            return "kIdle";
        case ReadingState::kOrienting:
            return "kOrienting";
        case ReadingState::kObserving:
            return "kObserving";
        case ReadingState::kConfirmingVlm:
            return "kConfirmingVlm";
        case ReadingState::kApproaching:
            return "kApproaching";
        case ReadingState::kIlluminatingTrack:
            return "kIlluminatingTrack";
        case ReadingState::kRetreating:
            return "kRetreating";
        case ReadingState::kSafeFault:
            return "kSafeFault";
    }
    return "kUnknown";
}

ReadingAssistSM::ReadingAssistSM(const safety::SafetyGuard& safety_guard,
                                 ReadingAssistConfig cfg) noexcept
    : safety_guard_(safety_guard), cfg_(cfg) {
    setPriorYawDeg(cfg_.default_prior_yaw_deg);
}

void ReadingAssistSM::setPriorYawDeg(float yaw_deg) noexcept {
    const auto& limits = safety_guard_.limits();
    if (!std::isfinite(yaw_deg)) {
        prior_yaw_deg_ = 0.0f;
        return;
    }
    prior_yaw_deg_ = std::clamp(yaw_deg, limits.id1_min_deg, limits.id1_max_deg);
}

core::SkillCmdMsg ReadingAssistSM::makeCmd(core::SkillAction action,
                                           core::SteadyMs now_ms) noexcept {
    core::SkillCmdMsg cmd{};
    cmd.cmd_seq = cmd_seq_++;
    cmd.issued_ms = now_ms;
    cmd.ttl_ms = cfg_.default_cmd_ttl_ms;
    cmd.action = action;
    cmd.tcp_type = core::TcpType::kLamp;
    return cmd;
}

void ReadingAssistSM::copyTts(core::SkillCmdMsg& cmd, const std::string& text) noexcept {
    std::memset(cmd.tts_text, 0, sizeof(cmd.tts_text));
    if (text.empty()) {
        return;
    }
    const std::size_t n = std::min(text.size(), sizeof(cmd.tts_text) - 1);
    std::memcpy(cmd.tts_text, text.data(), n);
    cmd.tts_text[n] = '\0';
}

void ReadingAssistSM::transitionTo(ReadingState next, core::SteadyMs now_ms) noexcept {
    state_ = next;
    state_entered_ms_ = now_ms;
    observe_lost_since_ms_.reset();
    book_lost_since_ms_.reset();
    person_lost_since_ms_.reset();
    if (next == ReadingState::kIdle) {
        pending_orient_cmd_seq_ = 0;
        pending_move_cmd_seq_ = 0;
        pending_retreat_cmd_seq_ = 0;
        pending_vlm_epoch_ = 0;
        pending_reply_tts_.clear();
    }
}

void ReadingAssistSM::enterRetreating(ReadingStepOutput& out,
                                      core::SteadyMs now_ms,
                                      const std::string& goodbye_tts) {
    ++epoch_;
    out.epoch_invalidated = true;

    if (state_ == ReadingState::kIlluminatingTrack) {
        out.cmds.push_back(makeCmd(core::SkillAction::kTrackBookStop, now_ms));
    }

    auto light_off = makeCmd(core::SkillAction::kSetLightPwm, now_ms);
    light_off.light_percent = 0;
    light_off.light_fade_ms = cfg_.light_fade_out_ms;
    out.cmds.push_back(light_off);

    if (!goodbye_tts.empty()) {
        auto speak = makeCmd(core::SkillAction::kSpeakText, now_ms);
        copyTts(speak, goodbye_tts);
        out.cmds.push_back(speak);
    }

    auto home = makeCmd(core::SkillAction::kHome, now_ms);
    pending_retreat_cmd_seq_ = home.cmd_seq;
    out.cmds.push_back(home);

    transitionTo(ReadingState::kRetreating, now_ms);
}

bool ReadingAssistSM::updateDarkState(float ambient_lux) noexcept {
    if (!std::isfinite(ambient_lux) || ambient_lux < 0.0f) {
        is_dark_ = cfg_.treat_missing_lux_as_dark;
        return is_dark_;
    }
    if (!is_dark_ && ambient_lux < cfg_.lux_dark_enter) {
        is_dark_ = true;
    } else if (is_dark_ && ambient_lux > cfg_.lux_bright_exit) {
        is_dark_ = false;
    }
    return is_dark_;
}

bool ReadingAssistSM::wouldTriggerOnScene(const core::SceneStateMsg& scene) const noexcept {
    if (scene.wake_triggered != 0) {
        return true;
    }
    if (scene.has_person == 0 || scene.has_book == 0) {
        return false;
    }
    if (cfg_.require_debounced_on_scene_trigger && scene.reading_debounced == 0) {
        return false;
    }
    bool next_dark = is_dark_;
    if (!std::isfinite(scene.ambient_lux) || scene.ambient_lux < 0.0f) {
        next_dark = cfg_.treat_missing_lux_as_dark;
    } else if (!next_dark && scene.ambient_lux < cfg_.lux_dark_enter) {
        next_dark = true;
    } else if (next_dark && scene.ambient_lux > cfg_.lux_bright_exit) {
        next_dark = false;
    }
    return next_dark;
}

ReadingStepOutput ReadingAssistSM::forceSoftPreempt(core::SteadyMs now_ms) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    if (state_ == ReadingState::kIdle) {
        out.curr_state = state_;
        return out;
    }
    ++epoch_;
    out.epoch_invalidated = true;
    if (state_ == ReadingState::kIlluminatingTrack) {
        out.cmds.push_back(makeCmd(core::SkillAction::kTrackBookStop, now_ms));
    }
    transitionTo(ReadingState::kIdle, now_ms);
    out.curr_state = state_;
    return out;
}

std::optional<core::ArmPose> ReadingAssistSM::selectSafeLampPose(
    const core::Point3f& book_3d,
    const core::Point3f& head_3d) const {
    const float min_head_dist_sq = cfg_.head_exclusion_radius_mm * cfg_.head_exclusion_radius_mm;
    const auto isHeadClear = [&](const core::ArmPose& pose) -> bool {
        if (head_3d.valid == 0) {
            return true;
        }
        if (!std::isfinite(head_3d.x_mm) || !std::isfinite(head_3d.y_mm) ||
            !std::isfinite(head_3d.z_mm)) {
            return false;
        }
        const float dx = pose.x_mm - head_3d.x_mm;
        const float dy = pose.y_mm - head_3d.y_mm;
        const float dz = pose.z_mm - head_3d.z_mm;
        return (dx * dx + dy * dy + dz * dz) >= min_head_dist_sq;
    };

    if (book_3d.valid == 0) {
        if (isHeadClear(cfg_.fallback_reading_pose) &&
            safety_guard_.validatePose(cfg_.fallback_reading_pose, cfg_.approach_duration_ms)
                .ok()) {
            return cfg_.fallback_reading_pose;
        }
        return std::nullopt;
    }

    if (!std::isfinite(book_3d.x_mm) || !std::isfinite(book_3d.y_mm) ||
        !std::isfinite(book_3d.z_mm)) {
        return std::nullopt;
    }

    const float lamp_z = book_3d.z_mm + cfg_.lamp_above_book_mm;
    const core::ArmPose candidates[3] = {
        {book_3d.x_mm, book_3d.y_mm + cfg_.lamp_side_offset_mm, lamp_z, cfg_.lamp_pitch_deg, 0.0f,
         -30.0f},
        {book_3d.x_mm, book_3d.y_mm - cfg_.lamp_side_offset_mm, lamp_z, cfg_.lamp_pitch_deg, 0.0f,
         -30.0f},
        {book_3d.x_mm, book_3d.y_mm, lamp_z, cfg_.lamp_pitch_deg, 0.0f, -30.0f},
    };

    for (const auto& cand : candidates) {
        if (!isHeadClear(cand)) {
            continue;
        }
        if (safety_guard_.validatePose(cand, cfg_.approach_duration_ms).ok()) {
            return cand;
        }
    }
    return std::nullopt;
}

ReadingStepOutput ReadingAssistSM::onSceneState(const core::SceneStateMsg& scene) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    const core::SteadyMs now_ms = scene.timestamp_ms;

    latest_scene_ = scene;
    updateDarkState(scene.ambient_lux);

    switch (state_) {
        case ReadingState::kIdle: {
            if (scene.wake_triggered != 0 ||
                (scene.has_person != 0 && scene.has_book != 0 && is_dark_)) {
                const auto& limits = safety_guard_.limits();
                float target_yaw = prior_yaw_deg_;
                if (scene.wake_triggered != 0 && std::isfinite(scene.doa_angle_deg) &&
                    scene.doa_angle_deg >= limits.id1_min_deg &&
                    scene.doa_angle_deg <= limits.id1_max_deg) {
                    target_yaw = scene.doa_angle_deg;
                }
                auto look = makeCmd(core::SkillAction::kLookAtYaw, now_ms);
                look.target_yaw_deg = target_yaw;
                pending_orient_cmd_seq_ = look.cmd_seq;
                out.cmds.push_back(look);
                transitionTo(ReadingState::kOrienting, now_ms);
            }
            break;
        }
        case ReadingState::kOrienting: {
            if (scene.has_person != 0 && (scene.has_book != 0 || scene.reading_debounced != 0)) {
                transitionTo(ReadingState::kObserving, now_ms);
            }
            break;
        }
        case ReadingState::kObserving: {
            if (!is_dark_) {
                transitionTo(ReadingState::kIdle, now_ms);
            } else if (scene.reading_debounced != 0) {
                ++epoch_;
                pending_vlm_epoch_ = epoch_;
                VlmConfirmRequest req{};
                req.request_epoch = pending_vlm_epoch_;
                req.created_ms = now_ms;
                req.scene_snapshot = scene;
                req.trigger_reason = "reading_debounced_dark";
                out.vlm_request = std::move(req);
                transitionTo(ReadingState::kConfirmingVlm, now_ms);
            } else if (scene.has_person == 0 || scene.has_book == 0) {
                if (!observe_lost_since_ms_.has_value()) {
                    observe_lost_since_ms_ = now_ms;
                } else if ((now_ms - *observe_lost_since_ms_) >= cfg_.observe_lost_timeout_ms) {
                    transitionTo(ReadingState::kIdle, now_ms);
                }
            } else {
                observe_lost_since_ms_.reset();
            }
            break;
        }
        case ReadingState::kIlluminatingTrack: {
            if (!is_dark_) {
                enterRetreating(out, now_ms, "房间已经亮了，我先关灯归位");
                break;
            }
            if (scene.has_book == 0) {
                if (!book_lost_since_ms_.has_value()) {
                    book_lost_since_ms_ = now_ms;
                }
            } else {
                book_lost_since_ms_.reset();
            }

            if (cfg_.require_person_during_tracking) {
                if (scene.has_person == 0) {
                    if (!person_lost_since_ms_.has_value()) {
                        person_lost_since_ms_ = now_ms;
                    }
                } else {
                    person_lost_since_ms_.reset();
                }
            } else {
                person_lost_since_ms_.reset();
            }

            const bool book_timeout = book_lost_since_ms_.has_value() &&
                                      (now_ms - *book_lost_since_ms_) >= cfg_.book_lost_confirm_ms;
            const bool person_timeout =
                cfg_.require_person_during_tracking && person_lost_since_ms_.has_value() &&
                (now_ms - *person_lost_since_ms_) >= cfg_.person_lost_confirm_ms;
            if (book_timeout || person_timeout) {
                enterRetreating(out, now_ms, "看书结束，晚安");
            }
            break;
        }
        case ReadingState::kConfirmingVlm:
        case ReadingState::kApproaching:
        case ReadingState::kRetreating:
        case ReadingState::kSafeFault:
            break;
    }

    out.curr_state = state_;
    return out;
}

ReadingStepOutput ReadingAssistSM::onVoiceCommand(const VoiceCommandEvent& voice) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    const core::SteadyMs now_ms = voice.timestamp_ms;

    switch (voice.type) {
        case VoiceCommandType::kStop: {
            if (state_ == ReadingState::kIdle || state_ == ReadingState::kSafeFault ||
                state_ == ReadingState::kRetreating) {
                break;
            }
            if (state_ == ReadingState::kApproaching ||
                state_ == ReadingState::kIlluminatingTrack) {
                enterRetreating(out, now_ms, "好的，我先退回");
            } else {
                ++epoch_;
                out.epoch_invalidated = true;
                out.cmds.push_back(makeCmd(core::SkillAction::kHome, now_ms));
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case VoiceCommandType::kWake: {
            const auto& limits = safety_guard_.limits();
            const bool valid_doa = voice.has_doa && std::isfinite(voice.doa_angle_deg) &&
                                   voice.doa_angle_deg >= limits.id1_min_deg &&
                                   voice.doa_angle_deg <= limits.id1_max_deg;
            if (state_ == ReadingState::kIdle) {
                const float target_yaw = valid_doa ? voice.doa_angle_deg : prior_yaw_deg_;
                auto look = makeCmd(core::SkillAction::kLookAtYaw, now_ms);
                look.target_yaw_deg = target_yaw;
                pending_orient_cmd_seq_ = look.cmd_seq;
                out.cmds.push_back(look);
                transitionTo(ReadingState::kOrienting, now_ms);
            } else if (state_ == ReadingState::kOrienting && valid_doa) {
                // 寻人/转向期间收到新方位唤醒词，直接刷新目标偏航并续期寻人窗口
                auto look = makeCmd(core::SkillAction::kLookAtYaw, now_ms);
                look.target_yaw_deg = voice.doa_angle_deg;
                pending_orient_cmd_seq_ = look.cmd_seq;
                out.cmds.push_back(look);
                transitionTo(ReadingState::kOrienting, now_ms);
            }
            break;
        }
        case VoiceCommandType::kResume: {
            if (state_ == ReadingState::kSafeFault) {
                out.cmds.push_back(makeCmd(core::SkillAction::kHome, now_ms));
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case VoiceCommandType::kTidyDesk:
            break;
    }

    out.curr_state = state_;
    return out;
}

ReadingStepOutput ReadingAssistSM::onVlmResult(const VlmConfirmResult& result,
                                               core::SteadyMs now_ms) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    out.curr_state = state_;

    if (state_ != ReadingState::kConfirmingVlm || result.request_epoch != pending_vlm_epoch_) {
        return out;
    }

    if (result.intent == VlmIntent::kConfirmReading) {
        const auto safe_pose =
            selectSafeLampPose(latest_scene_.book_center_3d, latest_scene_.person_head_3d);
        if (safe_pose.has_value()) {
            pending_reply_tts_ = result.reply_tts;
            auto move = makeCmd(core::SkillAction::kMovePose, now_ms);
            move.target_pose = *safe_pose;
            move.duration_ms = cfg_.approach_duration_ms;
            pending_move_cmd_seq_ = move.cmd_seq;
            out.cmds.push_back(move);
            transitionTo(ReadingState::kApproaching, now_ms);
        } else {
            enterRetreating(out, now_ms, "当前位置存在遮挡或越界，我先退回安全位");
        }
    } else {
        if (!result.reply_tts.empty()) {
            auto speak = makeCmd(core::SkillAction::kSpeakText, now_ms);
            copyTts(speak, result.reply_tts);
            out.cmds.push_back(speak);
        }
        transitionTo(ReadingState::kIdle, now_ms);
    }

    out.curr_state = state_;
    return out;
}

ReadingStepOutput ReadingAssistSM::onCmdAck(const core::SkillCmdAckMsg& ack) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    const core::SteadyMs now_ms = ack.timestamp_ms;

    switch (state_) {
        case ReadingState::kOrienting: {
            if (ack.cmd_seq == pending_orient_cmd_seq_ &&
                ack.state == core::CmdAckState::kCompleted && latest_scene_.has_person != 0) {
                transitionTo(ReadingState::kObserving, now_ms);
            }
            break;
        }
        case ReadingState::kApproaching: {
            if (ack.cmd_seq != pending_move_cmd_seq_) {
                break;
            }
            if (ack.state == core::CmdAckState::kCompleted) {
                auto light_on = makeCmd(core::SkillAction::kSetLightPwm, now_ms);
                light_on.light_percent = cfg_.default_light_percent;
                light_on.light_fade_ms = cfg_.light_fade_in_ms;
                out.cmds.push_back(light_on);

                auto speak = makeCmd(core::SkillAction::kSpeakText, now_ms);
                copyTts(speak, pending_reply_tts_.empty() ? std::string("我帮你把灯调亮一点")
                                                          : pending_reply_tts_);
                out.cmds.push_back(speak);
                pending_reply_tts_.clear();

                out.cmds.push_back(makeCmd(core::SkillAction::kTrackBookStart, now_ms));
                transitionTo(ReadingState::kIlluminatingTrack, now_ms);
            } else if (ack.state == core::CmdAckState::kRejected ||
                       ack.state == core::CmdAckState::kCancelled ||
                       ack.state == core::CmdAckState::kExpired) {
                enterRetreating(out, now_ms, "当前位置受限，请稍微调整一下位置");
            }
            break;
        }
        case ReadingState::kRetreating: {
            if (ack.cmd_seq == pending_retreat_cmd_seq_ &&
                ack.state == core::CmdAckState::kCompleted) {
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case ReadingState::kIdle:
        case ReadingState::kObserving:
        case ReadingState::kConfirmingVlm:
        case ReadingState::kIlluminatingTrack:
        case ReadingState::kSafeFault:
            break;
    }

    out.curr_state = state_;
    return out;
}

ReadingStepOutput ReadingAssistSM::onSafetyEvent(const core::SafetyEventMsg& safety_ev) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    out.curr_state = state_;

    if (safety_ev.severity < 2 || state_ == ReadingState::kIdle) {
        return out;
    }

    const core::SteadyMs now_ms = safety_ev.timestamp_ms;
    ++epoch_;
    out.epoch_invalidated = true;

    if (state_ == ReadingState::kIlluminatingTrack) {
        out.cmds.push_back(makeCmd(core::SkillAction::kTrackBookStop, now_ms));
    }
    out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
    transitionTo(ReadingState::kSafeFault, now_ms);

    out.curr_state = state_;
    return out;
}

ReadingStepOutput ReadingAssistSM::onTick(core::SteadyMs now_ms) {
    ReadingStepOutput out{};
    out.prev_state = state_;
    const int64_t elapsed_ms = now_ms - state_entered_ms_;

    switch (state_) {
        case ReadingState::kOrienting: {
            if (elapsed_ms >= cfg_.orient_timeout_ms) {
                out.cmds.push_back(makeCmd(core::SkillAction::kHome, now_ms));
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case ReadingState::kObserving: {
            if (observe_lost_since_ms_.has_value() &&
                (now_ms - *observe_lost_since_ms_) >= cfg_.observe_lost_timeout_ms) {
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case ReadingState::kConfirmingVlm: {
            if (elapsed_ms >= cfg_.vlm_guard_timeout_ms) {
                ++epoch_;
                out.epoch_invalidated = true;
                const bool local_confirm = (latest_scene_.reading_debounced != 0) && is_dark_ &&
                                           (latest_scene_.has_phone == 0);
                if (local_confirm) {
                    const auto safe_pose = selectSafeLampPose(latest_scene_.book_center_3d,
                                                              latest_scene_.person_head_3d);
                    if (safe_pose.has_value()) {
                        pending_reply_tts_.clear();
                        auto move = makeCmd(core::SkillAction::kMovePose, now_ms);
                        move.target_pose = *safe_pose;
                        move.duration_ms = cfg_.approach_duration_ms;
                        pending_move_cmd_seq_ = move.cmd_seq;
                        out.cmds.push_back(move);
                        transitionTo(ReadingState::kApproaching, now_ms);
                    } else {
                        enterRetreating(out, now_ms, "当前位置存在遮挡或越界，我先退回安全位");
                    }
                } else {
                    transitionTo(ReadingState::kIdle, now_ms);
                }
            }
            break;
        }
        case ReadingState::kIlluminatingTrack: {
            const bool book_timeout = book_lost_since_ms_.has_value() &&
                                      (now_ms - *book_lost_since_ms_) >= cfg_.book_lost_confirm_ms;
            const bool person_timeout =
                cfg_.require_person_during_tracking && person_lost_since_ms_.has_value() &&
                (now_ms - *person_lost_since_ms_) >= cfg_.person_lost_confirm_ms;
            if (book_timeout || person_timeout) {
                enterRetreating(out, now_ms, "看书结束，晚安");
            }
            break;
        }
        case ReadingState::kRetreating: {
            if (elapsed_ms >= cfg_.retreat_timeout_ms) {
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case ReadingState::kSafeFault: {
            if (elapsed_ms >= cfg_.fault_cooldown_ms) {
                out.cmds.push_back(makeCmd(core::SkillAction::kHome, now_ms));
                transitionTo(ReadingState::kIdle, now_ms);
            }
            break;
        }
        case ReadingState::kIdle:
        case ReadingState::kApproaching:
            break;
    }

    out.curr_state = state_;
    return out;
}

}  // namespace luma::skills
