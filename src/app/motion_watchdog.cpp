#include "luma/app/motion_watchdog.hpp"

#include <cstdio>

namespace luma::app {

namespace {

const char* procLabel(core::ProcessId pid) noexcept {
    switch (pid) {
        case core::ProcessId::kBraind:
            return "luma-braind";
        case core::ProcessId::kVisiond:
            return "luma-visiond";
        case core::ProcessId::kAudiod:
            return "luma-audiod";
        case core::ProcessId::kMotiond:
            return "luma-motiond";
        default:
            return "unknown";
    }
}

}  // namespace

MotionWatchdog::MotionWatchdog(MotionWatchdogConfig cfg) noexcept : cfg_(cfg) {
    brain_.process_id = core::ProcessId::kBraind;
    vision_.process_id = core::ProcessId::kVisiond;
    audio_.process_id = core::ProcessId::kAudiod;
}

PeerWatchState* MotionWatchdog::findSlot(core::ProcessId pid) noexcept {
    switch (pid) {
        case core::ProcessId::kBraind:
            return &brain_;
        case core::ProcessId::kVisiond:
            return &vision_;
        case core::ProcessId::kAudiod:
            return &audio_;
        default:
            return nullptr;
    }
}

const PeerWatchState* MotionWatchdog::findSlot(core::ProcessId pid) const noexcept {
    switch (pid) {
        case core::ProcessId::kBraind:
            return &brain_;
        case core::ProcessId::kVisiond:
            return &vision_;
        case core::ProcessId::kAudiod:
            return &audio_;
        default:
            return nullptr;
    }
}

int64_t MotionWatchdog::timeoutFor(core::ProcessId pid) const noexcept {
    switch (pid) {
        case core::ProcessId::kBraind:
            return cfg_.brain_timeout_ms;
        case core::ProcessId::kVisiond:
            return cfg_.vision_timeout_ms;
        case core::ProcessId::kAudiod:
            return cfg_.audio_timeout_ms;
        default:
            return 500;
    }
}

void MotionWatchdog::applyTieredFault(PeerWatchState& slot,
                                      core::SafetyViolationCode code,
                                      core::SteadyMs now_ms,
                                      float measured_ms,
                                      float limit_ms,
                                      WatchdogAction& out) {
    slot.faulted = true;
    ++slot.fault_count;

    core::SafetyEventMsg ev{};
    ev.timestamp_ms = now_ms;
    ev.code = code;
    ev.source_layer = core::SafetyLayer::kWatchdog;
    ev.measured_value = measured_ms;
    ev.limit_value = limit_ms;

    if (slot.process_id == core::ProcessId::kBraind) {
        out.stop_arm = true;
        out.stop_tracking = true;
        out.turn_off_lamp = true;
        out.latch_brain_fault = true;
        brain_fault_latched_ = true;
        ev.severity = 2;
        std::snprintf(ev.detail, sizeof(ev.detail), "%s watchdog trip (latched, lamp OFF)",
                      procLabel(slot.process_id));
    } else if (slot.process_id == core::ProcessId::kVisiond) {
        out.stop_arm = true;
        out.stop_tracking = true;
        ev.severity = 2;
        std::snprintf(ev.detail, sizeof(ev.detail), "%s watchdog trip (lamp preserved)",
                      procLabel(slot.process_id));
    } else if (slot.process_id == core::ProcessId::kAudiod) {
        ev.severity = 1;
        std::snprintf(ev.detail, sizeof(ev.detail), "%s watchdog warn (silent degraded)",
                      procLabel(slot.process_id));
    }

    out.safety_events.push_back(ev);
}

WatchdogAction MotionWatchdog::onPeerConnected(const core::UdsPeerInfo& peer,
                                               core::SteadyMs now_ms) {
    std::lock_guard<std::mutex> lock(mu_);
    WatchdogAction action;
    PeerWatchState* slot = findSlot(peer.process_id);
    if (slot == nullptr) {
        return action;
    }

    slot->ever_connected = true;
    slot->connected = true;
    slot->active_fd = peer.fd;
    slot->sender_pid = peer.sender_pid;
    slot->last_heartbeat_ms = now_ms;
    slot->faulted = false;
    return action;
}

WatchdogAction MotionWatchdog::onPeerDisconnected(const core::UdsPeerInfo& peer,
                                                  core::SteadyMs now_ms) {
    std::lock_guard<std::mutex> lock(mu_);
    WatchdogAction action;
    PeerWatchState* slot = findSlot(peer.process_id);
    if (slot == nullptr || !slot->ever_connected) {
        return action;
    }
    // 防快速重启错杀：若新实例已抢先建连替换了 active_fd，则忽略旧连接的迟到断链回调
    if (slot->active_fd != peer.fd) {
        return action;
    }

    slot->connected = false;
    slot->active_fd = -1;
    applyTieredFault(*slot, core::SafetyViolationCode::kLinkLost, now_ms, 0.0f, 0.0f, action);
    return action;
}

void MotionWatchdog::onHeartbeat(const core::HeartbeatMsg& hb, core::SteadyMs now_ms) {
    std::lock_guard<std::mutex> lock(mu_);
    PeerWatchState* slot = findSlot(hb.process_id);
    if (slot == nullptr) {
        return;
    }
    slot->ever_connected = true;
    slot->last_heartbeat_ms = now_ms;
    if (slot->connected) {
        slot->faulted = false;
    }
}

WatchdogAction MotionWatchdog::checkTimeouts(core::SteadyMs now_ms) {
    std::lock_guard<std::mutex> lock(mu_);
    WatchdogAction action;
    PeerWatchState* slots[3] = {&brain_, &vision_, &audio_};
    for (PeerWatchState* slot : slots) {
        if (!slot->ever_connected || !slot->connected || slot->faulted) {
            continue;
        }
        const int64_t limit_ms = timeoutFor(slot->process_id);
        const int64_t elapsed_ms = now_ms - slot->last_heartbeat_ms;
        if (limit_ms > 0 && elapsed_ms > limit_ms) {
            applyTieredFault(*slot, core::SafetyViolationCode::kHeartbeatTimeout, now_ms,
                             static_cast<float>(elapsed_ms), static_cast<float>(limit_ms), action);
        }
    }
    return action;
}

bool MotionWatchdog::isBrainFaultLatched() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return brain_fault_latched_;
}

bool MotionWatchdog::isVisionDegraded() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return vision_.ever_connected && (!vision_.connected || vision_.faulted);
}

bool MotionWatchdog::isAudioDegraded() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return audio_.ever_connected && (!audio_.connected || audio_.faulted);
}

bool MotionWatchdog::isCommandAllowed(core::SkillAction action) const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    if (!brain_fault_latched_) {
        return true;
    }
    if (action == core::SkillAction::kStop || action == core::SkillAction::kEmergencyTorqueOff) {
        return true;
    }
    if (action == core::SkillAction::kHome && brain_.connected && !brain_.faulted) {
        return true;
    }
    return false;
}

bool MotionWatchdog::tryClearBrainFault(core::SkillAction action) noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    if (!brain_fault_latched_) {
        return true;
    }
    if (!brain_.connected || brain_.faulted) {
        return false;
    }
    if (action == core::SkillAction::kHome || action == core::SkillAction::kStop) {
        brain_fault_latched_ = false;
        return true;
    }
    return false;
}

PeerWatchState MotionWatchdog::peerState(core::ProcessId pid) const {
    std::lock_guard<std::mutex> lock(mu_);
    const PeerWatchState* slot = findSlot(pid);
    if (slot == nullptr) {
        return PeerWatchState{};
    }
    return *slot;
}

}  // namespace luma::app
