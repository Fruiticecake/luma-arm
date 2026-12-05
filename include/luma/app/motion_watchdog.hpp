#pragma once

#include <cstdint>
#include <mutex>
#include <vector>

#include "luma/core/types.hpp"
#include "luma/core/uds_message_bus.hpp"

namespace luma::app {

struct MotionWatchdogConfig {
    int64_t brain_timeout_ms = 500;
    int64_t vision_timeout_ms = 500;
    int64_t audio_timeout_ms = 500;
};

struct PeerWatchState {
    core::ProcessId process_id = core::ProcessId::kUnknown;
    bool ever_connected = false;
    bool connected = false;
    int active_fd = -1;
    uint32_t sender_pid = 0;
    core::SteadyMs last_heartbeat_ms = 0;
    bool faulted = false;
    uint64_t fault_count = 0;
};

struct WatchdogAction {
    bool stop_arm = false;
    bool stop_tracking = false;
    bool turn_off_lamp = false;
    bool latch_brain_fault = false;
    std::vector<core::SafetyEventMsg> safety_events;

    bool hasAnyEffect() const noexcept {
        return stop_arm || stop_tracking || turn_off_lamp || latch_brain_fault ||
               !safety_events.empty();
    }
};

// ============================================================================
// MotionWatchdog：luma-motiond 故障域分级看门狗（方案 1B）
//
// 故障域分级：
//   - kBraind  失联/超时 -> 停臂 + 停伺服 + 熄灯 + 锁存 brain_fault_latched，
//                           重连后须收到显式 kHome/kStop 才允许解栓；
//   - kVisiond 失联/超时 -> 停臂 + 停伺服 + 保持当前台灯亮度，重连恢复心跳自动解降级；
//   - kAudiod  失联/超时 -> 静默降级（仅发 severity=1 告警，不停臂不熄灯）。
// 边界防护：
//   - 冷启动宽限：未曾连上过的角色不触发误熔断；
//   - 快速重启防错杀：按 active_fd 校验断链，旧连接迟到断开不误伤新连接。
// ============================================================================
class MotionWatchdog {
public:
    explicit MotionWatchdog(MotionWatchdogConfig cfg = {}) noexcept;

    WatchdogAction onPeerConnected(const core::UdsPeerInfo& peer, core::SteadyMs now_ms);
    WatchdogAction onPeerDisconnected(const core::UdsPeerInfo& peer, core::SteadyMs now_ms);
    void onHeartbeat(const core::HeartbeatMsg& hb, core::SteadyMs now_ms);
    WatchdogAction checkTimeouts(core::SteadyMs now_ms);

    bool isBrainFaultLatched() const noexcept;
    bool isVisionDegraded() const noexcept;
    bool isAudioDegraded() const noexcept;

    bool isCommandAllowed(core::SkillAction action) const noexcept;
    bool tryClearBrainFault(core::SkillAction action) noexcept;

    PeerWatchState peerState(core::ProcessId pid) const;

private:
    PeerWatchState* findSlot(core::ProcessId pid) noexcept;
    const PeerWatchState* findSlot(core::ProcessId pid) const noexcept;
    int64_t timeoutFor(core::ProcessId pid) const noexcept;
    void applyTieredFault(PeerWatchState& slot,
                          core::SafetyViolationCode code,
                          core::SteadyMs now_ms,
                          float measured_ms,
                          float limit_ms,
                          WatchdogAction& out);

    MotionWatchdogConfig cfg_;
    mutable std::mutex mu_;
    PeerWatchState brain_{};
    PeerWatchState vision_{};
    PeerWatchState audio_{};
    bool brain_fault_latched_ = false;
};

}  // namespace luma::app
