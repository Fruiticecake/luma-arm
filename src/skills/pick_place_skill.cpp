#include "luma/skills/pick_place_skill.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <utility>

namespace luma::skills {

const char* pickPlaceStateName(PickPlaceState state) noexcept {
    switch (state) {
        case PickPlaceState::kIdle:
            return "kIdle";
        case PickPlaceState::kScanningGlobal:
            return "kScanningGlobal";
        case PickPlaceState::kApproachingCoarse:
            return "kApproachingCoarse";
        case PickPlaceState::kAligningWrist:
            return "kAligningWrist";
        case PickPlaceState::kPreGraspOffset:
            return "kPreGraspOffset";
        case PickPlaceState::kDescending:
            return "kDescending";
        case PickPlaceState::kClosingClaw:
            return "kClosingClaw";
        case PickPlaceState::kLifting:
            return "kLifting";
        case PickPlaceState::kMovingToDrop:
            return "kMovingToDrop";
        case PickPlaceState::kPlacing:
            return "kPlacing";
        case PickPlaceState::kReleasingClaw:
            return "kReleasingClaw";
        case PickPlaceState::kRetracting:
            return "kRetracting";
        case PickPlaceState::kVerifyingPlace:
            return "kVerifyingPlace";
        case PickPlaceState::kReturningHome:
            return "kReturningHome";
    }
    return "kUnknown";
}

namespace {

std::string trimAscii(const std::string& s) {
    std::size_t b = 0;
    while (b < s.size() && std::isspace(static_cast<unsigned char>(s[b])) != 0) {
        ++b;
    }
    std::size_t e = s.size();
    while (e > b && std::isspace(static_cast<unsigned char>(s[e - 1])) != 0) {
        --e;
    }
    return s.substr(b, e - b);
}

bool parseFloatStrict(const std::string& s, float& out_val) noexcept {
    const std::string trimmed = trimAscii(s);
    if (trimmed.empty()) {
        return false;
    }
    char* end = nullptr;
    const float v = std::strtof(trimmed.c_str(), &end);
    if (end == nullptr || *end != '\0' || !std::isfinite(v)) {
        return false;
    }
    out_val = v;
    return true;
}

}  // namespace

std::vector<std::string> parseTargetLabelsCsv(const std::string& csv) {
    std::vector<std::string> labels;
    std::stringstream ss(csv);
    std::string tok;
    while (std::getline(ss, tok, ',')) {
        std::string t = trimAscii(tok);
        if (!t.empty()) {
            labels.push_back(std::move(t));
        }
    }
    return labels;
}

core::Status parseDropSlotsSpec(const std::string& spec, std::vector<DropZoneSlot>& out_slots) {
    std::vector<DropZoneSlot> parsed;
    std::stringstream ss(spec);
    std::string item;
    std::size_t idx = 0;
    while (std::getline(ss, item, ';')) {
        const std::string trimmed = trimAscii(item);
        if (trimmed.empty()) {
            continue;
        }
        std::vector<std::string> parts;
        std::stringstream ps(trimmed);
        std::string p;
        while (std::getline(ps, p, ',')) {
            parts.push_back(trimAscii(p));
        }
        if (parts.size() < 3 || parts.size() > 4) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "drop slot must be x,y,z[,label]: " + trimmed);
        }
        DropZoneSlot slot{};
        slot.name = "slot_" + std::to_string(idx++);
        if (!parseFloatStrict(parts[0], slot.x_mm) ||
            !parseFloatStrict(parts[1], slot.y_mm) ||
            !parseFloatStrict(parts[2], slot.place_z_mm)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "non-numeric drop slot coordinates: " + trimmed);
        }
        if (parts.size() == 4) {
            slot.preferred_label = parts[3];
        }
        parsed.push_back(std::move(slot));
    }
    if (parsed.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty drop slots specification");
    }
    out_slots = std::move(parsed);
    return core::Status::Ok();
}

core::Status parseLabelGraspZSpec(const std::string& spec,
                                  std::vector<std::pair<std::string, float>>& out_map) {
    std::vector<std::pair<std::string, float>> parsed;
    std::stringstream ss(spec);
    std::string item;
    while (std::getline(ss, item, ',')) {
        const std::string trimmed = trimAscii(item);
        if (trimmed.empty()) {
            continue;
        }
        const std::size_t sep = trimmed.find(':');
        if (sep == std::string::npos || sep == 0 || sep + 1 >= trimmed.size()) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "label grasp_z must be label:z_mm: " + trimmed);
        }
        const std::string label = trimAscii(trimmed.substr(0, sep));
        float z_mm = 0.0f;
        if (label.empty() || !parseFloatStrict(trimmed.substr(sep + 1), z_mm)) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "invalid label:z_mm entry: " + trimmed);
        }
        parsed.emplace_back(label, z_mm);
    }
    if (parsed.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty label grasp_z spec");
    }
    out_map = std::move(parsed);
    return core::Status::Ok();
}

core::Status saveDeskLayoutToFile(const std::string& path, const DeskLayoutSnapshot& layout) {
    if (path.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty desk layout path");
    }
    if (layout.slots.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "cannot save desk layout with zero slots");
    }
    auto sanitizeToken = [](const std::string& raw, const std::string& fallback) {
        std::string s = trimAscii(raw);
        if (s.empty()) {
            return fallback;
        }
        for (char& ch : s) {
            if (std::isspace(static_cast<unsigned char>(ch)) != 0) {
                ch = '_';
            }
        }
        return s;
    };

    std::ofstream ofs(path);
    if (!ofs.is_open()) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "failed to open desk layout for write: " + path);
    }
    ofs << "# Luma Desk Tidy Layout Snapshot\n";
    ofs << "# Format: staging <x_mm> <y_mm> <place_z_mm> <exclusion_radius_mm>\n";
    ofs << "# Format: slot <name> <label_or_*> <x_mm> <y_mm> <place_z_mm> <exclusion_radius_mm>\n";
    ofs << std::fixed << std::setprecision(2);
    if (layout.staging_slot.has_value()) {
        const auto& stg = *layout.staging_slot;
        if (!std::isfinite(stg.x_mm) || !std::isfinite(stg.y_mm) ||
            !std::isfinite(stg.place_z_mm) || !std::isfinite(stg.exclusion_radius_mm) ||
            stg.exclusion_radius_mm <= 0.0f) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "non-finite or invalid staging slot in layout");
        }
        ofs << "staging " << stg.x_mm << " " << stg.y_mm << " " << stg.place_z_mm << " "
            << stg.exclusion_radius_mm << "\n";
    }
    std::size_t idx = 0;
    for (const auto& slot : layout.slots) {
        if (!std::isfinite(slot.x_mm) || !std::isfinite(slot.y_mm) ||
            !std::isfinite(slot.place_z_mm) || !std::isfinite(slot.exclusion_radius_mm) ||
            slot.exclusion_radius_mm <= 0.0f) {
            return core::Status::Error(core::ErrorCode::kInvalidArg,
                                       "non-finite or invalid slot coordinates in layout");
        }
        const std::string name = sanitizeToken(slot.name, "slot_" + std::to_string(idx));
        const std::string label = sanitizeToken(slot.preferred_label, "*");
        ofs << "slot " << name << " " << label << " " << slot.x_mm << " " << slot.y_mm << " "
            << slot.place_z_mm << " " << slot.exclusion_radius_mm << "\n";
        ++idx;
    }
    if (!ofs.good()) {
        return core::Status::Error(core::ErrorCode::kIoError,
                                   "failed writing desk layout file: " + path);
    }
    return core::Status::Ok();
}

core::Status loadDeskLayoutFromFile(const std::string& path, DeskLayoutSnapshot& out_layout) {
    if (path.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty desk layout path");
    }
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return core::Status::Error(core::ErrorCode::kNotFound,
                                   "cannot open desk layout file: " + path);
    }

    DeskLayoutSnapshot parsed{};
    std::string line;
    int line_no = 0;
    while (std::getline(ifs, line)) {
        ++line_no;
        const std::size_t hash = line.find('#');
        if (hash != std::string::npos) {
            line.erase(hash);
        }
        const std::string trimmed = trimAscii(line);
        if (trimmed.empty()) {
            continue;
        }
        std::istringstream iss(trimmed);
        std::string kind;
        iss >> kind;
        if (kind == "staging") {
            DropZoneSlot stg{};
            stg.name = "staging";
            stg.exclusion_radius_mm = 40.0f;
            std::string sx, sy, sz, sr;
            if (!(iss >> sx >> sy >> sz) || !parseFloatStrict(sx, stg.x_mm) ||
                !parseFloatStrict(sy, stg.y_mm) || !parseFloatStrict(sz, stg.place_z_mm)) {
                return core::Status::Error(core::ErrorCode::kProtocolError,
                                           "invalid staging line " + std::to_string(line_no));
            }
            if (iss >> sr) {
                if (!parseFloatStrict(sr, stg.exclusion_radius_mm) ||
                    stg.exclusion_radius_mm <= 0.0f) {
                    return core::Status::Error(core::ErrorCode::kProtocolError,
                                               "invalid staging radius line " +
                                                   std::to_string(line_no));
                }
            }
            parsed.staging_slot = std::move(stg);
        } else if (kind == "slot") {
            DropZoneSlot slot{};
            slot.exclusion_radius_mm = 38.0f;
            std::string label_tok, sx, sy, sz, sr;
            if (!(iss >> slot.name >> label_tok >> sx >> sy >> sz) ||
                !parseFloatStrict(sx, slot.x_mm) || !parseFloatStrict(sy, slot.y_mm) ||
                !parseFloatStrict(sz, slot.place_z_mm)) {
                return core::Status::Error(core::ErrorCode::kProtocolError,
                                           "invalid slot line " + std::to_string(line_no));
            }
            if (label_tok != "*") {
                slot.preferred_label = label_tok;
            }
            if (iss >> sr) {
                if (!parseFloatStrict(sr, slot.exclusion_radius_mm) ||
                    slot.exclusion_radius_mm <= 0.0f) {
                    return core::Status::Error(core::ErrorCode::kProtocolError,
                                               "invalid slot radius line " +
                                                   std::to_string(line_no));
                }
            }
            parsed.slots.push_back(std::move(slot));
        } else {
            return core::Status::Error(core::ErrorCode::kProtocolError,
                                       "unknown directive '" + kind + "' at line " +
                                           std::to_string(line_no));
        }
    }

    if (parsed.slots.empty()) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "desk layout file contains no slots: " + path);
    }
    out_layout = std::move(parsed);
    return core::Status::Ok();
}

PickPlaceSkill::PickPlaceSkill(const safety::SafetyGuard& safety_guard,
                               algo::HomographyMapper homography,
                               PickPlaceConfig cfg,
                               int priority)
    : safety_guard_(safety_guard),
      homography_(std::move(homography)),
      cfg_(std::move(cfg)),
      servo_(cfg_.servo_cfg),
      priority_(priority),
      obstacle_grid_(cfg_.obstacle_grid_cfg),
      slot_occupied_(cfg_.drop_slots.size(), false) {}

core::SkillCmdMsg PickPlaceSkill::makeCmd(core::SkillAction action,
                                          core::SteadyMs now_ms) noexcept {
    core::SkillCmdMsg cmd{};
    cmd.cmd_seq = next_cmd_seq_++;
    cmd.issued_ms = now_ms;
    cmd.ttl_ms = cfg_.default_cmd_ttl_ms;
    cmd.action = action;
    cmd.tcp_type = core::TcpType::kGripper;
    return cmd;
}

core::SkillCmdMsg PickPlaceSkill::makeSpeakCmd(const std::string& text,
                                               core::SteadyMs now_ms) noexcept {
    core::SkillCmdMsg cmd = makeCmd(core::SkillAction::kSpeakText, now_ms);
    const std::size_t n = std::min(text.size(), sizeof(cmd.tts_text) - 1);
    std::memcpy(cmd.tts_text, text.data(), n);
    cmd.tts_text[n] = '\0';
    return cmd;
}

bool PickPlaceSkill::validateMovePose(const core::ArmPose& pose,
                                      uint16_t duration_ms) const noexcept {
    if (pose.z_mm < cfg_.min_lamp_safe_z_mm) {
        return false;
    }
    return safety_guard_.validatePose(pose, duration_ms).ok();
}

bool PickPlaceSkill::emitCheckedMove(const core::ArmPose& pose,
                                     uint16_t duration_ms,
                                     core::SteadyMs now_ms,
                                     SkillStepOutput& out) {
    if (!validateMovePose(pose, duration_ms)) {
        ++stats_.safety_rejects;
        return false;
    }
    core::SkillCmdMsg cmd = makeCmd(core::SkillAction::kMovePose, now_ms);
    cmd.target_pose = pose;
    cmd.duration_ms = duration_ms;
    pending_cmd_seq_ = cmd.cmd_seq;
    pending_target_pose_ = pose;
    has_pending_target_pose_ = true;
    out.cmds.push_back(cmd);
    return true;
}

bool PickPlaceSkill::isLabelAllowed(const std::string& label) const noexcept {
    if (cfg_.target_labels.empty()) {
        return true;
    }
    return std::find(cfg_.target_labels.begin(), cfg_.target_labels.end(), label) !=
           cfg_.target_labels.end();
}

bool PickPlaceSkill::isToppledDetection(const GlobalTargetDet& det) const noexcept {
    if (det.is_toppled) {
        return true;
    }
    if (!cfg_.enable_toppled_bottle_skip) {
        return false;
    }
    if (!std::isfinite(det.aspect_ratio) || det.aspect_ratio <= 0.0f) {
        return false;
    }
    return det.aspect_ratio >= cfg_.toppled_min_aspect_ratio;
}

float PickPlaceSkill::graspZForLabel(const std::string& label) const noexcept {
    for (const auto& kv : cfg_.label_grasp_z_mm) {
        if (kv.first == label && std::isfinite(kv.second)) {
            return kv.second;
        }
    }
    return cfg_.grasp_z_mm;
}

std::string PickPlaceSkill::activeTargetLabel() const {
    return active_target_.has_value() ? active_target_->label : std::string{};
}

bool PickPlaceSkill::isActiveTargetStagingMove() const noexcept {
    return active_target_.has_value() && active_target_->is_staging_move;
}

std::optional<std::size_t> PickPlaceSkill::matchingHomeSlotIndex(const std::string& label,
                                                                 float x_mm,
                                                                 float y_mm) const noexcept {
    // 1. 优先匹配显式绑定该标签的槽位
    for (std::size_t i = 0; i < cfg_.drop_slots.size(); ++i) {
        const auto& slot = cfg_.drop_slots[i];
        if (!slot.preferred_label.empty() && slot.preferred_label == label &&
            std::hypot(x_mm - slot.x_mm, y_mm - slot.y_mm) <= slot.exclusion_radius_mm) {
            return i;
        }
    }
    // 2. 再匹配通配槽位（preferred_label 为空）
    for (std::size_t i = 0; i < cfg_.drop_slots.size(); ++i) {
        const auto& slot = cfg_.drop_slots[i];
        if (slot.preferred_label.empty() &&
            std::hypot(x_mm - slot.x_mm, y_mm - slot.y_mm) <= slot.exclusion_radius_mm) {
            return i;
        }
    }
    return std::nullopt;
}

bool PickPlaceSkill::isInsideAnyDropZone(float x_mm, float y_mm) const noexcept {
    for (const auto& slot : cfg_.drop_slots) {
        const float dist = std::hypot(x_mm - slot.x_mm, y_mm - slot.y_mm);
        if (dist <= slot.exclusion_radius_mm) {
            return true;
        }
    }
    return false;
}

bool PickPlaceSkill::isTargetSkipped(float x_mm, float y_mm) const noexcept {
    for (const auto& pt : skipped_targets_) {
        if (std::hypot(x_mm - pt.x, y_mm - pt.y) <= cfg_.skip_target_radius_mm) {
            return true;
        }
    }
    return false;
}

std::size_t PickPlaceSkill::occupiedSlotCount() const noexcept {
    std::size_t count = 0;
    for (bool occ : slot_occupied_) {
        if (occ) {
            ++count;
        }
    }
    return count;
}

bool PickPlaceSkill::allSlotsOccupied() const noexcept {
    if (slot_occupied_.empty()) {
        return true;
    }
    for (bool occ : slot_occupied_) {
        if (!occ) {
            return false;
        }
    }
    return true;
}

std::optional<std::size_t> PickPlaceSkill::selectFreeDropSlot(
    const std::string& label,
    const std::vector<bool>* physically_blocked) const noexcept {
    auto isSlotAvailable = [&](std::size_t i) -> bool {
        if (i >= slot_occupied_.size() || slot_occupied_[i]) {
            return false;
        }
        if (physically_blocked != nullptr && i < physically_blocked->size() &&
            (*physically_blocked)[i]) {
            return false;
        }
        return true;
    };

    // 1. 优先匹配显式绑定该类别的空闲槽位
    for (std::size_t i = 0; i < cfg_.drop_slots.size(); ++i) {
        if (isSlotAvailable(i) && !cfg_.drop_slots[i].preferred_label.empty() &&
            cfg_.drop_slots[i].preferred_label == label) {
            return i;
        }
    }
    // 2. 回退到任意通配空闲槽位
    for (std::size_t i = 0; i < cfg_.drop_slots.size(); ++i) {
        if (isSlotAvailable(i) && cfg_.drop_slots[i].preferred_label.empty()) {
            return i;
        }
    }
    return std::nullopt;
}

void PickPlaceSkill::enterScanningGlobal(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kScanningGlobal;
    state_entered_ms_ = now_ms;
    pending_cmd_seq_ = 0;
    has_pending_target_pose_ = false;
    has_claw_readback_ = false;
    scan_parked_ = false;
    active_target_.reset();

    if (!emitCheckedMove(cfg_.scan_pose, cfg_.scan_duration_ms, now_ms, out)) {
        // 扫描位姿本身不合法时直接安全归位
        enterReturningHome(now_ms, "扫描停泊位姿超出安全围栏，已取消整理", out);
    }
}

void PickPlaceSkill::enterApproachingCoarse(core::SteadyMs now_ms, SkillStepOutput& out) {
    if (!active_target_.has_value()) {
        enterScanningGlobal(now_ms, out);
        return;
    }
    state_ = PickPlaceState::kApproachingCoarse;
    state_entered_ms_ = now_ms;
    has_claw_readback_ = false;

    core::ArmPose coarse{};
    coarse.x_mm = active_target_->desk_x_mm;
    coarse.y_mm = active_target_->desk_y_mm;
    coarse.z_mm = cfg_.hover_z_mm;
    coarse.pitch_deg = cfg_.hover_pitch_deg;
    coarse.roll_deg = cfg_.hover_roll_deg;
    coarse.claw_deg = cfg_.claw_open_deg;

    if (!emitCheckedMove(coarse, cfg_.approach_duration_ms, now_ms, out)) {
        skipped_targets_.push_back(
            algo::DeskPoint2f{active_target_->desk_x_mm, active_target_->desk_y_mm});
        ++stats_.targets_skipped;
        enterScanningGlobal(now_ms, out);
    }
}

void PickPlaceSkill::enterAligningWrist(core::SteadyMs now_ms) noexcept {
    state_ = PickPlaceState::kAligningWrist;
    state_entered_ms_ = now_ms;
    last_wrist_seen_ms_ = now_ms;
    last_align_step_ms_ = 0;
    align_stable_count_ = 0;
    align_step_count_ = 0;
    pending_cmd_seq_ = 0;
    has_pending_target_pose_ = false;
}

void PickPlaceSkill::enterPreGraspOffset(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kPreGraspOffset;
    state_entered_ms_ = now_ms;

    const float bias_x = active_target_.has_value() ? active_target_->grasp_bias_x_mm : 0.0f;
    const float bias_y = active_target_.has_value() ? active_target_->grasp_bias_y_mm : 0.0f;

    core::ArmPose pre = current_pose_;
    pre.x_mm += cfg_.grasp_offset_x_mm + bias_x;
    pre.y_mm += cfg_.grasp_offset_y_mm + bias_y;
    pre.z_mm = cfg_.pre_grasp_z_mm;
    pre.pitch_deg = cfg_.grasp_pitch_deg;
    pre.roll_deg = cfg_.grasp_roll_deg;
    pre.claw_deg = cfg_.claw_open_deg;

    if (!emitCheckedMove(pre, cfg_.pre_grasp_duration_ms, now_ms, out)) {
        if (active_target_.has_value()) {
            skipped_targets_.push_back(
                algo::DeskPoint2f{active_target_->desk_x_mm, active_target_->desk_y_mm});
            ++stats_.targets_skipped;
        }
        enterScanningGlobal(now_ms, out);
    }
}

void PickPlaceSkill::enterDescending(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kDescending;
    state_entered_ms_ = now_ms;

    core::ArmPose grasp = current_pose_;
    grasp.z_mm = active_target_.has_value() ? graspZForLabel(active_target_->label) : cfg_.grasp_z_mm;
    grasp.pitch_deg = cfg_.grasp_pitch_deg;
    grasp.roll_deg = cfg_.grasp_roll_deg;
    grasp.claw_deg = cfg_.claw_open_deg;

    if (!emitCheckedMove(grasp, cfg_.descend_duration_ms, now_ms, out)) {
        if (active_target_.has_value()) {
            skipped_targets_.push_back(
                algo::DeskPoint2f{active_target_->desk_x_mm, active_target_->desk_y_mm});
            ++stats_.targets_skipped;
        }
        enterScanningGlobal(now_ms, out);
    }
}

void PickPlaceSkill::enterClosingClaw(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kClosingClaw;
    state_entered_ms_ = now_ms;
    has_claw_readback_ = false;

    core::ArmPose closed = current_pose_;
    closed.claw_deg = cfg_.claw_close_deg;

    if (!emitCheckedMove(closed, cfg_.claw_duration_ms, now_ms, out)) {
        enterScanningGlobal(now_ms, out);
    }
}

void PickPlaceSkill::enterLifting(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kLifting;
    state_entered_ms_ = now_ms;
    transit_waypoints_.clear();
    float lift_z = cfg_.transit_z_mm;

    if (cfg_.enable_obstacle_corridor && active_target_.has_value()) {
        auto grid_cfg = cfg_.obstacle_grid_cfg;
        grid_cfg.nominal_transit_z_mm = cfg_.transit_z_mm;
        obstacle_grid_.setConfig(grid_cfg);

        const auto& slot = active_target_->drop_slot;
        const auto pose_ok = [this](float x, float y, float z) {
            core::ArmPose p{x, y, z, cfg_.grasp_pitch_deg, cfg_.grasp_roll_deg, cfg_.claw_close_deg};
            return validateMovePose(p, cfg_.transit_duration_ms);
        };
        const auto plan = obstacle_grid_.planSafeCorridor(
            current_pose_.x_mm, current_pose_.y_mm, slot.x_mm, slot.y_mm, slot.place_z_mm, pose_ok);
        last_corridor_plan_ = plan;

        if (!plan.ok || plan.waypoints.size() < 2U) {
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kPickPlaceCollisionAvoided;
            ev.timestamp_ms = now_ms;
            ev.source_skill = name();
            ev.detail = "corridor_blocked:" + plan.diagnostic;
            out.domain_events.push_back(std::move(ev));
            out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
            resetToIdle();
            return;
        }

        lift_z = plan.cruise_z_mm;
        // Waypoints [1 .. size - 2] are horizontal cruise waypoints ending over drop slot;
        // waypoint [0] is vertical lift, and waypoint [size - 1] is vertical place descent.
        for (std::size_t idx = 1U; idx + 1U < plan.waypoints.size(); ++idx) {
            transit_waypoints_.push_back(plan.waypoints[idx]);
        }

        if (plan.strategy == algo::CorridorStrategy::kElevatedOverflight) {
            ++stats_.corridor_overflights;
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kPickPlaceCollisionAvoided;
            ev.timestamp_ms = now_ms;
            ev.source_skill = name();
            ev.detail = "corridor_overflight z_clear_mm=" + std::to_string(lift_z);
            out.domain_events.push_back(std::move(ev));
        } else if (plan.strategy == algo::CorridorStrategy::kLateralDetour) {
            ++stats_.corridor_detours;
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kPickPlaceCollisionAvoided;
            ev.timestamp_ms = now_ms;
            ev.source_skill = name();
            ev.detail = "corridor_lateral_detour waypoints=" +
                        std::to_string(transit_waypoints_.size());
            out.domain_events.push_back(std::move(ev));
        }
    }

    core::ArmPose lift = current_pose_;
    lift.z_mm = lift_z;
    lift.claw_deg = cfg_.claw_close_deg;

    if (!emitCheckedMove(lift, cfg_.lift_duration_ms, now_ms, out)) {
        out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
        resetToIdle();
    }
}

void PickPlaceSkill::enterMovingToDrop(core::SteadyMs now_ms, SkillStepOutput& out) {
    if (!active_target_.has_value() ||
        (!active_target_->is_staging_move && active_target_->slot_index >= cfg_.drop_slots.size())) {
        out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
        resetToIdle();
        return;
    }
    state_ = PickPlaceState::kMovingToDrop;
    state_entered_ms_ = now_ms;

    core::ArmPose over_drop = current_pose_;
    if (!transit_waypoints_.empty()) {
        const auto wp = transit_waypoints_.front();
        transit_waypoints_.pop_front();
        over_drop.x_mm = wp.x_mm;
        over_drop.y_mm = wp.y_mm;
        over_drop.z_mm = wp.z_mm;
    } else {
        const auto& slot = active_target_->drop_slot;
        over_drop.x_mm = slot.x_mm;
        over_drop.y_mm = slot.y_mm;
        over_drop.z_mm = cfg_.transit_z_mm;
    }
    over_drop.pitch_deg = cfg_.grasp_pitch_deg;
    over_drop.roll_deg = cfg_.grasp_roll_deg;
    over_drop.claw_deg = cfg_.claw_close_deg;

    if (!emitCheckedMove(over_drop, cfg_.transit_duration_ms, now_ms, out)) {
        out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
        resetToIdle();
    }
}

void PickPlaceSkill::enterPlacing(core::SteadyMs now_ms, SkillStepOutput& out) {
    if (!active_target_.has_value() ||
        (!active_target_->is_staging_move && active_target_->slot_index >= cfg_.drop_slots.size())) {
        out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
        resetToIdle();
        return;
    }
    state_ = PickPlaceState::kPlacing;
    state_entered_ms_ = now_ms;

    const auto& slot = active_target_->drop_slot;
    core::ArmPose place = current_pose_;
    place.z_mm = slot.place_z_mm;
    place.claw_deg = cfg_.claw_close_deg;

    if (!emitCheckedMove(place, cfg_.place_duration_ms, now_ms, out)) {
        out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
        resetToIdle();
    }
}

void PickPlaceSkill::enterReleasingClaw(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kReleasingClaw;
    state_entered_ms_ = now_ms;
    has_claw_readback_ = false;

    core::ArmPose open = current_pose_;
    open.claw_deg = cfg_.claw_open_deg;

    if (!emitCheckedMove(open, cfg_.claw_duration_ms, now_ms, out)) {
        out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
        resetToIdle();
    }
}

void PickPlaceSkill::enterRetracting(core::SteadyMs now_ms, SkillStepOutput& out) {
    state_ = PickPlaceState::kRetracting;
    state_entered_ms_ = now_ms;

    core::ArmPose retract = current_pose_;
    retract.z_mm = cfg_.transit_z_mm;
    retract.claw_deg = cfg_.claw_open_deg;

    if (!emitCheckedMove(retract, cfg_.retract_duration_ms, now_ms, out)) {
        enterReturningHome(now_ms, "", out);
    }
}

void PickPlaceSkill::enterVerifyingPlace(core::SteadyMs now_ms, SkillStepOutput& out) {
    if (!active_target_.has_value()) {
        enterScanningGlobal(now_ms, out);
        return;
    }
    state_ = PickPlaceState::kVerifyingPlace;
    state_entered_ms_ = now_ms;
    verify_missing_frames_ = 0;

    if (cfg_.verify_park_at_scan_pose) {
        verify_ready_ = false;
        if (!emitCheckedMove(cfg_.scan_pose, cfg_.scan_duration_ms, now_ms, out)) {
            verify_ready_ = true;
            pending_cmd_seq_ = 0;
            has_pending_target_pose_ = false;
        }
    } else {
        verify_ready_ = true;
        pending_cmd_seq_ = 0;
        has_pending_target_pose_ = false;
    }
}

void PickPlaceSkill::completePlacementCommit(core::SteadyMs now_ms, SkillStepOutput& out) {
    if (active_target_.has_value() && active_target_->is_staging_move) {
        ++stats_.staging_moves;
        enterScanningGlobal(now_ms, out);
        return;
    }
    if (active_target_.has_value() && active_target_->slot_index < slot_occupied_.size()) {
        slot_occupied_[active_target_->slot_index] = true;
    }
    ++stats_.objects_tidied;
    if (static_cast<int>(stats_.objects_tidied) >= cfg_.max_objects_per_session ||
        allSlotsOccupied()) {
        enterReturningHome(now_ms, "桌面整理完成，收纳区已归位", out);
        return;
    }
    enterScanningGlobal(now_ms, out);
}

SkillStepOutput PickPlaceSkill::evaluatePlaceVerification(
    const std::vector<GlobalTargetDet>& dets,
    core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (!active_target_.has_value()) {
        enterScanningGlobal(now_ms, out);
        return out;
    }

    const std::string expected_label = active_target_->label;
    const DropZoneSlot slot = active_target_->drop_slot;

    bool found = false;
    float best_err_mm = std::numeric_limits<float>::infinity();
    float best_x_mm = 0.0f;
    float best_y_mm = 0.0f;
    bool best_toppled = false;
    float best_aspect = 0.0f;

    for (const auto& det : dets) {
        if (!std::isfinite(det.u_norm) || !std::isfinite(det.v_norm) ||
            !std::isfinite(det.confidence)) {
            continue;
        }
        if (det.confidence < cfg_.global_min_confidence || det.label != expected_label) {
            continue;
        }
        const auto desk_pt = homography_.mapNormalizedToDesk(det.u_norm, det.v_norm);
        if (!desk_pt.has_value()) {
            continue;
        }
        const float err = std::hypot(desk_pt->x - slot.x_mm, desk_pt->y - slot.y_mm);
        if (!found || err < best_err_mm) {
            found = true;
            best_err_mm = err;
            best_x_mm = desk_pt->x;
            best_y_mm = desk_pt->y;
            best_toppled = isToppledDetection(det);
            best_aspect = det.aspect_ratio;
        }
    }

    if (!found) {
        ++verify_missing_frames_;
        if (verify_missing_frames_ < std::max(1, cfg_.verify_max_missing_frames)) {
            return out;
        }
        ++stats_.place_verifications_failed;
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(1)
               << "reason=target_not_detected"
               << " slot=" << slot.name
               << " label=" << expected_label
               << " expected_x_mm=" << slot.x_mm
               << " expected_y_mm=" << slot.y_mm
               << " tol_mm=" << cfg_.verify_tol_mm;
        SkillDomainEvent ev{};
        ev.type = SkillDomainEventType::kPickPlacePlaceVerifyFailed;
        ev.timestamp_ms = now_ms;
        ev.source_skill = name();
        ev.detail = detail.str();
        out.domain_events.push_back(std::move(ev));

        enterScanningGlobal(now_ms, out);
        if (cfg_.speak_feedback) {
            out.cmds.push_back(
                makeSpeakCmd("放置后视觉复检未见目标，未确认归位成功", now_ms));
        }
        return out;
    }

    if (best_toppled) {
        ++stats_.place_verifications_failed;
        if (!isTargetSkipped(best_x_mm, best_y_mm)) {
            skipped_targets_.push_back(algo::DeskPoint2f{best_x_mm, best_y_mm});
            ++stats_.targets_skipped;
            ++stats_.toppled_bottles_skipped;
        }
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(2)
               << "reason=toppled_after_place"
               << " slot=" << slot.name
               << " label=" << expected_label
               << " actual_x_mm=" << best_x_mm
               << " actual_y_mm=" << best_y_mm
               << " aspect_ratio=" << best_aspect;
        SkillDomainEvent ev{};
        ev.type = SkillDomainEventType::kPickPlacePlaceVerifyFailed;
        ev.timestamp_ms = now_ms;
        ev.source_skill = name();
        ev.detail = detail.str();
        out.domain_events.push_back(std::move(ev));

        enterScanningGlobal(now_ms, out);
        if (cfg_.speak_feedback) {
            out.cmds.push_back(
                makeSpeakCmd("放置后瓶体发生倒伏，未标记归位并已安全跳过", now_ms));
        }
        return out;
    }

    if (best_err_mm > cfg_.verify_tol_mm) {
        ++stats_.place_verifications_failed;
        if (cfg_.skip_misplaced_on_verify_fail && !isTargetSkipped(best_x_mm, best_y_mm)) {
            skipped_targets_.push_back(algo::DeskPoint2f{best_x_mm, best_y_mm});
            ++stats_.targets_skipped;
        }
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(1)
               << "reason=position_error_exceeded"
               << " slot=" << slot.name
               << " label=" << expected_label
               << " err_mm=" << best_err_mm
               << " tol_mm=" << cfg_.verify_tol_mm
               << " actual_x_mm=" << best_x_mm
               << " actual_y_mm=" << best_y_mm
               << " expected_x_mm=" << slot.x_mm
               << " expected_y_mm=" << slot.y_mm;
        SkillDomainEvent ev{};
        ev.type = SkillDomainEventType::kPickPlacePlaceVerifyFailed;
        ev.timestamp_ms = now_ms;
        ev.source_skill = name();
        ev.detail = detail.str();
        out.domain_events.push_back(std::move(ev));

        enterScanningGlobal(now_ms, out);
        if (cfg_.speak_feedback) {
            out.cmds.push_back(
                makeSpeakCmd("放置落点超出允许误差，未标记归位完成", now_ms));
        }
        return out;
    }

    // Visual re-verification PASSED: err_mm <= verify_tol_mm and upright!
    ++stats_.place_verifications_passed;
    last_verified_place_err_mm_ = best_err_mm;
    {
        std::ostringstream detail;
        detail << std::fixed << std::setprecision(1)
               << "status=ok"
               << " slot=" << slot.name
               << " label=" << expected_label
               << " err_mm=" << best_err_mm
               << " tol_mm=" << cfg_.verify_tol_mm;
        SkillDomainEvent ev{};
        ev.type = SkillDomainEventType::kPickPlacePlaceVerified;
        ev.timestamp_ms = now_ms;
        ev.source_skill = name();
        ev.detail = detail.str();
        out.domain_events.push_back(std::move(ev));
    }
    completePlacementCommit(now_ms, out);
    return out;
}

void PickPlaceSkill::enterReturningHome(core::SteadyMs now_ms,
                                        const std::string& tts,
                                        SkillStepOutput& out) {
    state_ = PickPlaceState::kReturningHome;
    state_entered_ms_ = now_ms;
    has_pending_target_pose_ = false;
    active_target_.reset();

    if (cfg_.speak_feedback && !tts.empty()) {
        out.cmds.push_back(makeSpeakCmd(tts, now_ms));
    }
    core::SkillCmdMsg home = makeCmd(core::SkillAction::kHome, now_ms);
    pending_cmd_seq_ = home.cmd_seq;
    out.cmds.push_back(home);
}

void PickPlaceSkill::handleAlignmentFailure(core::SteadyMs now_ms, SkillStepOutput& out) {
    if (!active_target_.has_value()) {
        enterScanningGlobal(now_ms, out);
        return;
    }
    if (active_target_->retry_count < cfg_.max_pick_retries) {
        ++active_target_->retry_count;
        ++stats_.pick_retries;
        enterApproachingCoarse(now_ms, out);
    } else {
        skipped_targets_.push_back(
            algo::DeskPoint2f{active_target_->desk_x_mm, active_target_->desk_y_mm});
        ++stats_.targets_skipped;
        enterScanningGlobal(now_ms, out);
    }
}

bool PickPlaceSkill::isClawReadbackEmptyOrSlipped() const noexcept {
    if (!cfg_.enable_claw_closed_loop || !has_claw_readback_) {
        return false;
    }
    if (!std::isfinite(latest_readback_claw_deg_)) {
        return true;
    }
    return latest_readback_claw_deg_ >= cfg_.empty_grasp_claw_min_deg;
}

void PickPlaceSkill::handleClawEmptyOrSlip(bool during_lift,
                                           float measured_claw_deg,
                                           core::SteadyMs now_ms,
                                           SkillStepOutput& out) {
    holding_object_ = false;
    has_claw_readback_ = false;
    if (std::isfinite(measured_claw_deg)) {
        current_pose_.claw_deg = measured_claw_deg;
    }

    if (during_lift) {
        ++stats_.grasp_slips_detected;
    } else {
        ++stats_.empty_grasps_detected;
    }

    if (!active_target_.has_value()) {
        enterScanningGlobal(now_ms, out);
        return;
    }

    const std::string target_label = active_target_->label;
    const float target_x = active_target_->desk_x_mm;
    const float target_y = active_target_->desk_y_mm;
    const char* phase = during_lift ? "lifting_slip" : "closing_empty";

    std::ostringstream detail;
    detail << std::fixed << std::setprecision(1)
           << "phase=" << phase
           << " label=" << target_label
           << " claw_deg=" << measured_claw_deg
           << " thresh_deg=" << cfg_.empty_grasp_claw_min_deg;

    if (active_target_->retry_count < cfg_.max_pick_retries) {
        ++active_target_->retry_count;
        ++stats_.pick_retries;
        detail << " retry=" << active_target_->retry_count << "/" << cfg_.max_pick_retries;

        SkillDomainEvent ev{};
        ev.type = SkillDomainEventType::kPickPlaceGraspRetry;
        ev.timestamp_ms = now_ms;
        ev.source_skill = name();
        ev.detail = detail.str();
        out.domain_events.push_back(std::move(ev));

        enterApproachingCoarse(now_ms, out);
        if (cfg_.speak_feedback) {
            out.cmds.push_back(makeSpeakCmd(
                during_lift ? "检测到物品滑脱，已张爪回退重新对准"
                            : "检测到夹爪抓空，已张爪回退重新对准",
                now_ms));
        }
    } else {
        detail << " retries_exhausted=" << cfg_.max_pick_retries;

        SkillDomainEvent ev{};
        ev.type = SkillDomainEventType::kPickPlaceGraspFailed;
        ev.timestamp_ms = now_ms;
        ev.source_skill = name();
        ev.detail = detail.str();
        out.domain_events.push_back(std::move(ev));

        skipped_targets_.push_back(algo::DeskPoint2f{target_x, target_y});
        ++stats_.targets_skipped;

        enterScanningGlobal(now_ms, out);
        if (cfg_.speak_feedback) {
            out.cmds.push_back(
                makeSpeakCmd("多次尝试未能稳固抓取该物品，已安全跳过", now_ms));
        }
    }
}

void PickPlaceSkill::resetToIdle() noexcept {
    state_ = PickPlaceState::kIdle;
    pending_cmd_seq_ = 0;
    scan_parked_ = false;
    has_pending_target_pose_ = false;
    has_claw_readback_ = false;
    verify_ready_ = false;
    verify_missing_frames_ = 0;
    active_target_.reset();
    transit_waypoints_.clear();
    align_stable_count_ = 0;
    align_step_count_ = 0;
    emit_session_ended_on_idle_ = false;
}

SkillStepOutput PickPlaceSkill::startSession(core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ != PickPlaceState::kIdle) {
        return out;
    }
    if (!homography_.isValid()) {
        if (cfg_.speak_feedback) {
            out.cmds.push_back(makeSpeakCmd("尚未完成桌面单应性标定，无法开始整理", now_ms));
        }
        return out;
    }
    slot_occupied_.assign(cfg_.drop_slots.size(), false);
    skipped_targets_.clear();
    transit_waypoints_.clear();
    last_corridor_plan_.reset();
    stats_ = {};
    last_verified_place_err_mm_.reset();
    holding_object_ = false;
    emit_session_ended_on_idle_ = true;

    if (cfg_.speak_feedback) {
        out.cmds.push_back(makeSpeakCmd("开始整理桌面物品", now_ms));
    }
    enterScanningGlobal(now_ms, out);
    return out;
}

SkillStepOutput PickPlaceSkill::onGlobalDetections(const std::vector<GlobalTargetDet>& dets,
                                                   core::SteadyMs now_ms) {
    if (state_ == PickPlaceState::kVerifyingPlace) {
        if (!verify_ready_ || !homography_.isValid()) {
            return {};
        }
        return evaluatePlaceVerification(dets, now_ms);
    }

    SkillStepOutput out{};
    if (state_ != PickPlaceState::kScanningGlobal || !scan_parked_ || !homography_.isValid()) {
        return out;
    }

    struct MappedDet {
        std::string label;
        float x_mm = 0.0f;
        float y_mm = 0.0f;
        float confidence = 0.0f;
        std::optional<std::size_t> matching_home_slot;
    };

    std::vector<MappedDet> mapped;
    std::vector<algo::DeskPoint2f> toppled_obstacles;
    bool newly_skipped_toppled = false;
    mapped.reserve(dets.size());
    for (const auto& det : dets) {
        if (!std::isfinite(det.u_norm) || !std::isfinite(det.v_norm) ||
            !std::isfinite(det.confidence)) {
            continue;
        }
        if (det.confidence < cfg_.global_min_confidence || !isLabelAllowed(det.label)) {
            continue;
        }
        const auto desk_pt = homography_.mapNormalizedToDesk(det.u_norm, det.v_norm);
        if (!desk_pt.has_value()) {
            continue;
        }
        if (isToppledDetection(det)) {
            toppled_obstacles.push_back(*desk_pt);
            if (!isTargetSkipped(desk_pt->x, desk_pt->y)) {
                skipped_targets_.push_back(*desk_pt);
                ++stats_.targets_skipped;
                ++stats_.toppled_bottles_skipped;
                newly_skipped_toppled = true;

                std::ostringstream detail;
                detail << std::fixed << std::setprecision(2)
                       << "reason=toppled_bottle"
                       << " label=" << det.label
                       << " x_mm=" << desk_pt->x
                       << " y_mm=" << desk_pt->y
                       << " aspect_ratio=" << det.aspect_ratio
                       << " min_toppled_aspect=" << cfg_.toppled_min_aspect_ratio;
                SkillDomainEvent ev{};
                ev.type = SkillDomainEventType::kPickPlaceToppledBottleSkipped;
                ev.timestamp_ms = now_ms;
                ev.source_skill = name();
                ev.detail = detail.str();
                out.domain_events.push_back(std::move(ev));
            }
            continue;
        }
        MappedDet m{};
        m.label = det.label;
        m.x_mm = desk_pt->x;
        m.y_mm = desk_pt->y;
        m.confidence = det.confidence;
        m.matching_home_slot = matchingHomeSlotIndex(m.label, m.x_mm, m.y_mm);
        mapped.push_back(std::move(m));
    }

    if (cfg_.detect_preoccupied_drop_slots) {
        for (const auto& m : mapped) {
            if (m.matching_home_slot.has_value()) {
                const std::size_t idx = *m.matching_home_slot;
                if (idx < slot_occupied_.size() && !slot_occupied_[idx]) {
                    slot_occupied_[idx] = true;
                    ++stats_.preoccupied_slots_detected;
                }
            }
        }
    }

    // 已经达到最大整理数或所有正式收纳槽都已有匹配的归位物体
    if (static_cast<int>(stats_.objects_tidied) >= cfg_.max_objects_per_session ||
        allSlotsOccupied()) {
        enterReturningHome(now_ms, "桌面物品整理完成", out);
        return out;
    }

    auto isBlockingSomeSlot = [&](float x_mm, float y_mm) -> bool {
        for (const auto& slot : cfg_.drop_slots) {
            const float r = std::max(slot.exclusion_radius_mm, cfg_.slot_collision_radius_mm);
            if (std::hypot(x_mm - slot.x_mm, y_mm - slot.y_mm) <= r) {
                return true;
            }
        }
        return false;
    };

    // 判断某个槽位是否被除 candidate_idx 之外的其他物体物理占用（搬起 candidate 自身后不会自阻挡）
    auto blockedByOtherFor = [&](std::size_t candidate_idx) -> std::vector<bool> {
        std::vector<bool> blocked(cfg_.drop_slots.size(), false);
        if (!cfg_.detect_preoccupied_drop_slots) {
            return blocked;
        }
        for (std::size_t j = 0; j < mapped.size(); ++j) {
            if (j == candidate_idx) {
                continue;
            }
            for (std::size_t i = 0; i < cfg_.drop_slots.size(); ++i) {
                const auto& slot = cfg_.drop_slots[i];
                const float r = std::max(slot.exclusion_radius_mm, cfg_.slot_collision_radius_mm);
                if (std::hypot(mapped[j].x_mm - slot.x_mm, mapped[j].y_mm - slot.y_mm) <= r) {
                    blocked[i] = true;
                }
            }
        }
        for (const auto& toppled_pt : toppled_obstacles) {
            for (std::size_t i = 0; i < cfg_.drop_slots.size(); ++i) {
                const auto& slot = cfg_.drop_slots[i];
                const float r = std::max(slot.exclusion_radius_mm, cfg_.slot_collision_radius_mm);
                if (std::hypot(toppled_pt.x - slot.x_mm, toppled_pt.y - slot.y_mm) <= r) {
                    blocked[i] = true;
                }
            }
        }
        return blocked;
    };

    std::optional<ActiveTarget> best_direct;
    bool best_direct_is_blocker = false;
    float best_direct_dist = std::numeric_limits<float>::infinity();

    std::optional<ActiveTarget> best_staging;
    bool best_staging_is_blocker = false;
    float best_staging_dist = std::numeric_limits<float>::infinity();

    auto buildObstacleListExcluding =
        [&](std::optional<std::size_t> exclude_mapped_idx) -> std::vector<algo::DeskObstacle25D> {
        std::vector<algo::DeskObstacle25D> obs = cfg_.static_obstacles;
        for (std::size_t j = 0; j < mapped.size(); ++j) {
            if (exclude_mapped_idx.has_value() && j == *exclude_mapped_idx) {
                continue;
            }
            algo::DeskObstacle25D item{};
            item.id = mapped[j].label + "_" + std::to_string(j);
            item.label = mapped[j].label;
            item.x_mm = mapped[j].x_mm;
            item.y_mm = mapped[j].y_mm;
            item.radius_mm = cfg_.default_obstacle_radius_mm;
            item.height_mm = cfg_.default_obstacle_height_mm;
            obs.push_back(std::move(item));
        }
        for (std::size_t t_idx = 0; t_idx < toppled_obstacles.size(); ++t_idx) {
            algo::DeskObstacle25D item{};
            item.id = "toppled_" + std::to_string(t_idx);
            item.label = "toppled_bottle";
            item.x_mm = toppled_obstacles[t_idx].x;
            item.y_mm = toppled_obstacles[t_idx].y;
            item.radius_mm = cfg_.toppled_obstacle_radius_mm;
            item.height_mm = cfg_.toppled_obstacle_height_mm;
            obs.push_back(std::move(item));
        }
        return obs;
    };

    for (std::size_t m_idx = 0; m_idx < mapped.size(); ++m_idx) {
        const auto& m = mapped[m_idx];
        if (m.matching_home_slot.has_value() || isTargetSkipped(m.x_mm, m.y_mm)) {
            continue;
        }

        // 预检粗趋近位姿与抓姿是否在安全围栏内，避免向不可达目标出发
        const float target_grasp_z = graspZForLabel(m.label);
        core::ArmPose probe_hover{m.x_mm, m.y_mm, cfg_.hover_z_mm,
                                  cfg_.hover_pitch_deg, cfg_.hover_roll_deg, cfg_.claw_open_deg};
        core::ArmPose probe_grasp{m.x_mm + cfg_.grasp_offset_x_mm,
                                  m.y_mm + cfg_.grasp_offset_y_mm,
                                  target_grasp_z,
                                  cfg_.grasp_pitch_deg, cfg_.grasp_roll_deg, cfg_.claw_open_deg};
        if (!validateMovePose(probe_hover, cfg_.approach_duration_ms) ||
            !validateMovePose(probe_grasp, cfg_.descend_duration_ms)) {
            ++stats_.safety_rejects;
            continue;
        }

        float cand_bias_x = 0.0f;
        float cand_bias_y = 0.0f;
        if (cfg_.enable_open_claw_precheck) {
            obstacle_grid_.setConfig(cfg_.obstacle_grid_cfg);
            obstacle_grid_.setObstacles(buildObstacleListExcluding(m_idx));
            const auto claw_pose_ok = [this](float x, float y, float z) {
                core::ArmPose p{x, y, z, cfg_.grasp_pitch_deg, cfg_.grasp_roll_deg,
                                cfg_.claw_open_deg};
                return validateMovePose(p, cfg_.descend_duration_ms);
            };
            const auto claw_check = obstacle_grid_.evaluateOpenClawGrasp(
                m.x_mm + cfg_.grasp_offset_x_mm, m.y_mm + cfg_.grasp_offset_y_mm, target_grasp_z,
                claw_pose_ok);
            if (claw_check.status == algo::ClawPrecheckStatus::kCollisionBlocked) {
                ++stats_.claw_interference_rejects;
                SkillDomainEvent ev{};
                ev.type = SkillDomainEventType::kPickPlaceCollisionAvoided;
                ev.timestamp_ms = now_ms;
                ev.source_skill = name();
                ev.detail = claw_check.detail;
                out.domain_events.push_back(std::move(ev));
                continue;
            }
            if (claw_check.status == algo::ClawPrecheckStatus::kBiasedClear) {
                cand_bias_x = claw_check.bias_x_mm;
                cand_bias_y = claw_check.bias_y_mm;
            }
        }

        const bool blocker = isBlockingSomeSlot(m.x_mm, m.y_mm);
        const float dist = std::hypot(m.x_mm, m.y_mm);

        const std::vector<bool> blocked_by_others = blockedByOtherFor(m_idx);
        const std::vector<bool>* block_ptr =
            cfg_.detect_preoccupied_drop_slots ? &blocked_by_others : nullptr;
        const auto free_slot = selectFreeDropSlot(m.label, block_ptr);
        if (free_slot.has_value()) {
            const bool better =
                !best_direct.has_value() ||
                (blocker && !best_direct_is_blocker) ||
                (blocker == best_direct_is_blocker && dist < best_direct_dist);
            if (better) {
                best_direct_is_blocker = blocker;
                best_direct_dist = dist;
                ActiveTarget cand{};
                cand.label = m.label;
                cand.desk_x_mm = m.x_mm;
                cand.desk_y_mm = m.y_mm;
                cand.grasp_bias_x_mm = cand_bias_x;
                cand.grasp_bias_y_mm = cand_bias_y;
                cand.source_det_index = m_idx;
                cand.slot_index = *free_slot;
                cand.is_staging_move = false;
                cand.drop_slot = cfg_.drop_slots[*free_slot];
                best_direct = std::move(cand);
            }
            continue;
        }

        // 若目标槽位当前仅被异标签物体物理占用，记录为暂存位解死锁候选
        if (cfg_.detect_preoccupied_drop_slots && cfg_.staging_slot.has_value() &&
            static_cast<int>(stats_.staging_moves) < cfg_.max_staging_moves_per_session &&
            selectFreeDropSlot(m.label, nullptr).has_value()) {
            const bool better =
                !best_staging.has_value() ||
                (blocker && !best_staging_is_blocker) ||
                (blocker == best_staging_is_blocker && dist < best_staging_dist);
            if (better) {
                best_staging_is_blocker = blocker;
                best_staging_dist = dist;
                ActiveTarget cand{};
                cand.label = m.label;
                cand.desk_x_mm = m.x_mm;
                cand.desk_y_mm = m.y_mm;
                cand.grasp_bias_x_mm = cand_bias_x;
                cand.grasp_bias_y_mm = cand_bias_y;
                cand.source_det_index = m_idx;
                cand.slot_index = 0;
                cand.is_staging_move = true;
                cand.drop_slot = *cfg_.staging_slot;
                best_staging = std::move(cand);
            }
        }
    }

    auto commitObstacleContextForActiveTarget = [&](const ActiveTarget& chosen) {
        if (cfg_.enable_obstacle_corridor || cfg_.enable_open_claw_precheck) {
            obstacle_grid_.setConfig(cfg_.obstacle_grid_cfg);
            obstacle_grid_.setObstacles(buildObstacleListExcluding(chosen.source_det_index));
        }
        if (std::hypot(chosen.grasp_bias_x_mm, chosen.grasp_bias_y_mm) > 1e-3f) {
            ++stats_.claw_biases_applied;
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kPickPlaceCollisionAvoided;
            ev.timestamp_ms = now_ms;
            ev.source_skill = name();
            ev.detail = "claw_bias_applied label=" + chosen.label +
                        " dx_mm=" + std::to_string(chosen.grasp_bias_x_mm) +
                        " dy_mm=" + std::to_string(chosen.grasp_bias_y_mm);
            out.domain_events.push_back(std::move(ev));
        }
    };

    if (best_direct.has_value()) {
        active_target_ = std::move(*best_direct);
        commitObstacleContextForActiveTarget(*active_target_);
        enterApproachingCoarse(now_ms, out);
        if (newly_skipped_toppled && cfg_.speak_feedback) {
            out.cmds.push_back(makeSpeakCmd("检测到平躺倒伏水瓶，已安全跳过并继续整理其余物品", now_ms));
        }
        return out;
    }

    if (best_staging.has_value() && cfg_.staging_slot.has_value()) {
        const auto& stg = *cfg_.staging_slot;
        const float stg_r = std::max(stg.exclusion_radius_mm, cfg_.slot_collision_radius_mm);
        bool staging_occupied = false;
        for (const auto& m : mapped) {
            if (std::hypot(m.x_mm - stg.x_mm, m.y_mm - stg.y_mm) <= stg_r) {
                staging_occupied = true;
                break;
            }
        }
        for (const auto& toppled_pt : toppled_obstacles) {
            if (std::hypot(toppled_pt.x - stg.x_mm, toppled_pt.y - stg.y_mm) <= stg_r) {
                staging_occupied = true;
                break;
            }
        }
        core::ArmPose probe_stg_transit{stg.x_mm, stg.y_mm, cfg_.transit_z_mm,
                                        cfg_.grasp_pitch_deg, cfg_.grasp_roll_deg,
                                        cfg_.claw_close_deg};
        core::ArmPose probe_stg_place{stg.x_mm, stg.y_mm, stg.place_z_mm,
                                      cfg_.grasp_pitch_deg, cfg_.grasp_roll_deg,
                                      cfg_.claw_close_deg};
        if (!staging_occupied && validateMovePose(probe_stg_transit, cfg_.transit_duration_ms) &&
            validateMovePose(probe_stg_place, cfg_.place_duration_ms)) {
            active_target_ = std::move(*best_staging);
            commitObstacleContextForActiveTarget(*active_target_);
            enterApproachingCoarse(now_ms, out);
        }
    }
    if (newly_skipped_toppled && cfg_.speak_feedback) {
        out.cmds.push_back(makeSpeakCmd("检测到平躺倒伏水瓶，已安全跳过避免碰撞", now_ms));
    }
    return out;
}

SkillStepOutput PickPlaceSkill::onWristTargetOffset(const core::BookOffsetMsg& offset) {
    SkillStepOutput out{};
    if (state_ != PickPlaceState::kAligningWrist) {
        return out;
    }

    const core::SteadyMs now_ms = offset.timestamp_ms;

    // 有在途伺服步尚未完成时不叠发
    if (pending_cmd_seq_ != 0) {
        return out;
    }

    if (offset.valid == 0 || offset.confidence < cfg_.servo_cfg.min_confidence ||
        !std::isfinite(offset.dx_norm) || !std::isfinite(offset.dy_norm)) {
        align_stable_count_ = 0;
        if (now_ms - last_wrist_seen_ms_ >= cfg_.wrist_lost_timeout_ms) {
            handleAlignmentFailure(now_ms, out);
        }
        return out;
    }

    last_wrist_seen_ms_ = now_ms;

    core::BookOffsetMsg shifted = offset;
    shifted.dx_norm = offset.dx_norm - cfg_.align_target_dx_norm;
    shifted.dy_norm = offset.dy_norm - cfg_.align_target_dy_norm;

    const auto step = servo_.computeStep(current_pose_, shifted);
    if (!step.should_move) {
        // 已落入光心死区，累计稳定帧
        ++align_stable_count_;
        if (align_stable_count_ >= std::max(1, cfg_.align_stable_frames)) {
            enterPreGraspOffset(now_ms, out);
        }
        return out;
    }

    align_stable_count_ = 0;

    if (align_step_count_ >= cfg_.max_align_steps) {
        handleAlignmentFailure(now_ms, out);
        return out;
    }

    if (last_align_step_ms_ != 0 && (now_ms - last_align_step_ms_) < cfg_.align_step_interval_ms) {
        return out;
    }

    if (cfg_.max_ibvs_drift_mm > 0.0f && active_target_.has_value()) {
        const float drift = std::hypot(step.next_pose.x_mm - active_target_->desk_x_mm,
                                       step.next_pose.y_mm - active_target_->desk_y_mm);
        if (drift > cfg_.max_ibvs_drift_mm) {
            handleAlignmentFailure(now_ms, out);
            return out;
        }
    }

    if (!emitCheckedMove(step.next_pose, step.duration_ms, now_ms, out)) {
        handleAlignmentFailure(now_ms, out);
        return out;
    }

    last_align_step_ms_ = now_ms;
    ++align_step_count_;
    ++stats_.align_steps_sent;
    return out;
}

bool PickPlaceSkill::wantsActivateOnVoice(const VoiceCommandEvent& voice) const noexcept {
    return state_ == PickPlaceState::kIdle && voice.type == VoiceCommandType::kTidyDesk;
}

bool PickPlaceSkill::isExplicitVoiceTrigger(VoiceCommandType voice_type) const noexcept {
    return voice_type == VoiceCommandType::kTidyDesk;
}

bool PickPlaceSkill::canBePreemptedByVoice(VoiceCommandType voice_type) const noexcept {
    // 持物期间绝对禁止软抢占（仅允许 kUserStop / kSafetyFault）；
    // 空爪期间允许显式 kWake 语音打断进入伴读/定向。
    return !holding_object_ && voice_type == VoiceCommandType::kWake;
}

void PickPlaceSkill::syncArmPose(const core::ArmPose& pose) noexcept {
    if (state_ == PickPlaceState::kIdle) {
        current_pose_ = pose;
        return;
    }
    if (state_ == PickPlaceState::kClosingClaw || state_ == PickPlaceState::kLifting) {
        latest_readback_claw_deg_ = pose.claw_deg;
        has_claw_readback_ = true;
    }
}

SkillStepOutput PickPlaceSkill::onClawFeedback(float actual_claw_deg, core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ == PickPlaceState::kClosingClaw || state_ == PickPlaceState::kLifting) {
        latest_readback_claw_deg_ = actual_claw_deg;
        has_claw_readback_ = true;
    }
    if (!cfg_.enable_claw_closed_loop) {
        return out;
    }
    // Mid-lift slip detection: immediately abort lifting and open claw to retreat/re-align
    // before transitioning toward the drop slot.
    if (state_ == PickPlaceState::kLifting && isClawReadbackEmptyOrSlipped()) {
        pending_cmd_seq_ = 0;
        has_pending_target_pose_ = false;
        handleClawEmptyOrSlip(/*during_lift=*/true, latest_readback_claw_deg_, now_ms, out);
    }
    return out;
}

SkillStepOutput PickPlaceSkill::onArmPoseFeedback(const core::ArmPose& actual_pose,
                                                  core::SteadyMs now_ms) {
    syncArmPose(actual_pose);
    return onClawFeedback(actual_pose.claw_deg, now_ms);
}

SkillStepOutput PickPlaceSkill::onDeskObjects(const core::DeskObjectsMsg& objects) {
    if (state_ != PickPlaceState::kScanningGlobal &&
        state_ != PickPlaceState::kVerifyingPlace) {
        return {};
    }
    const std::size_t n =
        std::min<std::size_t>(static_cast<std::size_t>(objects.count), core::kMaxDeskObjects);
    std::vector<GlobalTargetDet> dets;
    dets.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
        const auto& item = objects.items[i];
        std::size_t len = 0;
        while (len < sizeof(item.label) && item.label[len] != '\0') {
            ++len;
        }
        if (len == 0) {
            continue;
        }
        GlobalTargetDet d{};
        d.label.assign(item.label, len);
        d.u_norm = item.u_norm;
        d.v_norm = item.v_norm;
        d.confidence = item.confidence;
        d.aspect_ratio = item.aspect_ratio;
        dets.push_back(std::move(d));
    }
    return onGlobalDetections(dets, objects.timestamp_ms);
}

SkillStepOutput PickPlaceSkill::onSceneState(const core::SceneStateMsg& scene) {
    // 兼容 ISkill 接口：若未接入专用 onGlobalDetections，仅驱动心跳超时逻辑
    return onTick(scene.timestamp_ms);
}

SkillStepOutput PickPlaceSkill::onVoiceCommand(const VoiceCommandEvent& voice) {
    SkillStepOutput out{};
    if (voice.type == VoiceCommandType::kStop) {
        return onPreempted(PreemptReason::kUserStop, voice.timestamp_ms);
    }
    if (voice.type == VoiceCommandType::kTidyDesk && state_ == PickPlaceState::kIdle) {
        return startSession(voice.timestamp_ms);
    }
    return out;
}

SkillStepOutput PickPlaceSkill::onVlmResult(const VlmConfirmResult& result,
                                            core::SteadyMs now_ms) {
    (void)result;
    (void)now_ms;
    return {};
}

SkillStepOutput PickPlaceSkill::onCmdAck(const core::SkillCmdAckMsg& ack) {
    SkillStepOutput out{};
    if (state_ == PickPlaceState::kIdle || pending_cmd_seq_ == 0 ||
        ack.cmd_seq != pending_cmd_seq_) {
        return out;
    }
    if (ack.state == core::CmdAckState::kAccepted) {
        return out;
    }

    pending_cmd_seq_ = 0;
    const core::SteadyMs now_ms = ack.timestamp_ms;

    if (ack.state != core::CmdAckState::kCompleted) {
        has_pending_target_pose_ = false;
        if (holding_object_) {
            // 持物期执行失败：原地急停，绝不空中撒手或盲目回零
            out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
            if (cfg_.speak_feedback) {
                out.cmds.push_back(makeSpeakCmd("搬运指令被拒绝，已原地悬停保护", now_ms));
            }
            resetToIdle();
            return out;
        }
        if (state_ == PickPlaceState::kReturningHome) {
            resetToIdle();
            return out;
        }
        if (active_target_.has_value()) {
            skipped_targets_.push_back(
                algo::DeskPoint2f{active_target_->desk_x_mm, active_target_->desk_y_mm});
            ++stats_.targets_skipped;
        }
        enterScanningGlobal(now_ms, out);
        return out;
    }

    if (has_pending_target_pose_) {
        current_pose_ = pending_target_pose_;
        if (has_claw_readback_ && std::isfinite(latest_readback_claw_deg_)) {
            current_pose_.claw_deg = latest_readback_claw_deg_;
        }
        has_pending_target_pose_ = false;
    }

    switch (state_) {
        case PickPlaceState::kScanningGlobal:
            scan_parked_ = true;
            state_entered_ms_ = now_ms;
            break;
        case PickPlaceState::kApproachingCoarse:
            enterAligningWrist(now_ms);
            break;
        case PickPlaceState::kAligningWrist:
            // 单步 IBVS 到位，等待下一帧腕部视觉反馈
            last_wrist_seen_ms_ = now_ms;
            break;
        case PickPlaceState::kPreGraspOffset:
            enterDescending(now_ms, out);
            break;
        case PickPlaceState::kDescending:
            enterClosingClaw(now_ms, out);
            break;
        case PickPlaceState::kClosingClaw:
            if (isClawReadbackEmptyOrSlipped()) {
                handleClawEmptyOrSlip(/*during_lift=*/false, latest_readback_claw_deg_, now_ms,
                                      out);
                break;
            }
            holding_object_ = true;
            enterLifting(now_ms, out);
            break;
        case PickPlaceState::kLifting:
            if (isClawReadbackEmptyOrSlipped()) {
                handleClawEmptyOrSlip(/*during_lift=*/true, latest_readback_claw_deg_, now_ms,
                                      out);
                break;
            }
            enterMovingToDrop(now_ms, out);
            break;
        case PickPlaceState::kMovingToDrop:
            if (!transit_waypoints_.empty()) {
                enterMovingToDrop(now_ms, out);
                break;
            }
            enterPlacing(now_ms, out);
            break;
        case PickPlaceState::kPlacing:
            enterReleasingClaw(now_ms, out);
            break;
        case PickPlaceState::kReleasingClaw:
            holding_object_ = false;
            enterRetracting(now_ms, out);
            break;
        case PickPlaceState::kRetracting:
            if (cfg_.enable_place_verification) {
                enterVerifyingPlace(now_ms, out);
                break;
            }
            completePlacementCommit(now_ms, out);
            break;
        case PickPlaceState::kVerifyingPlace:
            verify_ready_ = true;
            state_entered_ms_ = now_ms;
            break;
        case PickPlaceState::kReturningHome: {
            const bool emit_event = emit_session_ended_on_idle_;
            resetToIdle();
            if (emit_event) {
                SkillDomainEvent ev{};
                ev.type = SkillDomainEventType::kPickPlaceSessionEnded;
                ev.timestamp_ms = now_ms;
                ev.source_skill = name();
                ev.detail = "tidied=" + std::to_string(stats_.objects_tidied);
                out.domain_events.push_back(std::move(ev));
            }
            break;
        }
        case PickPlaceState::kIdle:
            break;
    }
    return out;
}

SkillStepOutput PickPlaceSkill::onTick(core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ == PickPlaceState::kIdle) {
        return out;
    }

    if (state_ == PickPlaceState::kScanningGlobal) {
        if (pending_cmd_seq_ != 0 && (now_ms - state_entered_ms_) >= cfg_.motion_ack_timeout_ms) {
            enterReturningHome(now_ms, "", out);
            return out;
        }
        if (scan_parked_ && (now_ms - state_entered_ms_) >= cfg_.scan_timeout_ms) {
            const std::string msg =
                (stats_.objects_tidied > 0) ? "桌面物品已整理完毕" : "桌面很整洁，没有需要整理的物品";
            enterReturningHome(now_ms, msg, out);
            return out;
        }
        return out;
    }

    if (state_ == PickPlaceState::kVerifyingPlace) {
        if (pending_cmd_seq_ != 0 && (now_ms - state_entered_ms_) >= cfg_.motion_ack_timeout_ms) {
            pending_cmd_seq_ = 0;
            has_pending_target_pose_ = false;
            verify_ready_ = true;
            state_entered_ms_ = now_ms;
            return out;
        }
        if (verify_ready_ && (now_ms - state_entered_ms_) >= cfg_.verify_timeout_ms) {
            ++stats_.place_verifications_failed;
            SkillDomainEvent ev{};
            ev.type = SkillDomainEventType::kPickPlacePlaceVerifyFailed;
            ev.timestamp_ms = now_ms;
            ev.source_skill = name();
            ev.detail = "reason=verify_timeout slot=" +
                        (active_target_.has_value() ? active_target_->drop_slot.name
                                                    : std::string("unknown")) +
                        " label=" + activeTargetLabel();
            out.domain_events.push_back(std::move(ev));
            enterScanningGlobal(now_ms, out);
            return out;
        }
        return out;
    }

    if (state_ == PickPlaceState::kAligningWrist) {
        if (pending_cmd_seq_ != 0 && (now_ms - last_align_step_ms_) >= cfg_.motion_ack_timeout_ms) {
            pending_cmd_seq_ = 0;
            has_pending_target_pose_ = false;
            handleAlignmentFailure(now_ms, out);
            return out;
        }
        if (pending_cmd_seq_ == 0 && (now_ms - last_wrist_seen_ms_) >= cfg_.wrist_lost_timeout_ms) {
            handleAlignmentFailure(now_ms, out);
            return out;
        }
        return out;
    }

    // 其余确定性运动态的超时守护（及 kLifting 期间异步 syncArmPose 滑脱检测）
    if (state_ == PickPlaceState::kLifting && isClawReadbackEmptyOrSlipped()) {
        pending_cmd_seq_ = 0;
        has_pending_target_pose_ = false;
        handleClawEmptyOrSlip(/*during_lift=*/true, latest_readback_claw_deg_, now_ms, out);
        return out;
    }
    if (pending_cmd_seq_ != 0 && (now_ms - state_entered_ms_) >= cfg_.motion_ack_timeout_ms) {
        pending_cmd_seq_ = 0;
        has_pending_target_pose_ = false;
        if (holding_object_) {
            out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
            resetToIdle();
        } else if (state_ == PickPlaceState::kReturningHome) {
            resetToIdle();
        } else {
            enterReturningHome(now_ms, "", out);
        }
    }
    return out;
}

SkillStepOutput PickPlaceSkill::onPreempted(PreemptReason reason, core::SteadyMs now_ms) {
    SkillStepOutput out{};
    if (state_ == PickPlaceState::kIdle) {
        return out;
    }

    out.epoch_invalidated = true;
    const bool was_holding = holding_object_;
    resetToIdle();

    switch (reason) {
        case PreemptReason::kPreemptedByHigherSkill:
            // 软抢占：严禁发 kHome，防止抽搐；若持物则发 kStop 保持安全
            if (was_holding) {
                out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
            }
            break;
        case PreemptReason::kUserStop:
            if (was_holding) {
                // 持物不盲目回零、不空中松爪，原地停稳提示用户接住
                out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
                if (cfg_.speak_feedback) {
                    out.cmds.push_back(
                        makeSpeakCmd("已暂停，夹爪里还拿着物品，请先接住再复位", now_ms));
                }
            } else {
                out.cmds.push_back(makeCmd(core::SkillAction::kHome, now_ms));
            }
            break;
        case PreemptReason::kSafetyFault:
            // 物理安全熔断：原地 kStop 锁死，严禁 kHome、严禁空中松爪
            out.cmds.push_back(makeCmd(core::SkillAction::kStop, now_ms));
            break;
    }
    return out;
}

}  // namespace luma::skills
