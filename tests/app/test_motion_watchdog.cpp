#include "luma/app/motion_watchdog.hpp"
#include "luma/core/shm_frame_pool.hpp"
#include "luma/hal/i2c_bus_lock.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <chrono>
#include <string>
#include <thread>
#include <unistd.h>

using luma::app::MotionWatchdog;
using luma::app::MotionWatchdogConfig;
using luma::core::ErrorCode;
using luma::core::HeartbeatMsg;
using luma::core::ProcessId;
using luma::core::SafetyViolationCode;
using luma::core::ShmFramePool;
using luma::core::SkillAction;
using luma::core::UdsPeerInfo;
using luma::hal::I2cBusLock;

LUMA_TEST(W01_ColdStartGraceNoFalseTrips) {
    MotionWatchdog wd(MotionWatchdogConfig{500, 500, 500});
    const auto act = wd.checkTimeouts(10000);
    LUMA_EXPECT_FALSE(act.hasAnyEffect());
    LUMA_EXPECT_FALSE(wd.isBrainFaultLatched());
    LUMA_EXPECT_FALSE(wd.isVisionDegraded());
    LUMA_EXPECT_FALSE(wd.isAudioDegraded());
    LUMA_EXPECT_TRUE(wd.isCommandAllowed(SkillAction::kMovePose));
}

LUMA_TEST(W02_BraindDisconnectLatchesAndRequiresExplicitRecovery) {
    MotionWatchdog wd(MotionWatchdogConfig{500, 500, 500});
    UdsPeerInfo brain{10, ProcessId::kBraind, 1001, ""};
    LUMA_EXPECT_FALSE(wd.onPeerConnected(brain, 1000).hasAnyEffect());

    const auto trip = wd.onPeerDisconnected(brain, 1100);
    LUMA_EXPECT_TRUE(trip.stop_arm);
    LUMA_EXPECT_TRUE(trip.stop_tracking);
    LUMA_EXPECT_TRUE(trip.turn_off_lamp);
    LUMA_EXPECT_TRUE(trip.latch_brain_fault);
    LUMA_EXPECT_EQ(trip.safety_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(trip.safety_events[0].severity, uint8_t{2});
    LUMA_EXPECT_EQ(trip.safety_events[0].code, SafetyViolationCode::kLinkLost);
    LUMA_EXPECT_TRUE(wd.isBrainFaultLatched());

    // 锁存态拒绝普通运动与开灯指令，仅允许安全停机
    LUMA_EXPECT_FALSE(wd.isCommandAllowed(SkillAction::kMovePose));
    LUMA_EXPECT_FALSE(wd.isCommandAllowed(SkillAction::kSetLightPwm));
    LUMA_EXPECT_FALSE(wd.isCommandAllowed(SkillAction::kTrackBookStart));
    LUMA_EXPECT_TRUE(wd.isCommandAllowed(SkillAction::kStop));
    LUMA_EXPECT_FALSE(wd.isCommandAllowed(SkillAction::kHome));

    // 仅重连不直接解栓，必须显式下发 kHome 或 kStop
    UdsPeerInfo brain_new{11, ProcessId::kBraind, 1002, ""};
    LUMA_EXPECT_FALSE(wd.onPeerConnected(brain_new, 1300).hasAnyEffect());
    LUMA_EXPECT_TRUE(wd.isBrainFaultLatched());
    LUMA_EXPECT_FALSE(wd.isCommandAllowed(SkillAction::kSetLightPwm));
    LUMA_EXPECT_TRUE(wd.isCommandAllowed(SkillAction::kHome));

    LUMA_EXPECT_TRUE(wd.tryClearBrainFault(SkillAction::kHome));
    LUMA_EXPECT_FALSE(wd.isBrainFaultLatched());
    LUMA_EXPECT_TRUE(wd.isCommandAllowed(SkillAction::kSetLightPwm));
}

LUMA_TEST(W03_BraindHeartbeatTimeoutTripsAt500ms) {
    MotionWatchdog wd(MotionWatchdogConfig{500, 500, 500});
    UdsPeerInfo brain{12, ProcessId::kBraind, 2001, ""};
    (void)wd.onPeerConnected(brain, 1000);

    HeartbeatMsg hb{};
    hb.process_id = ProcessId::kBraind;
    hb.seq = 1;
    wd.onHeartbeat(hb, 1200);

    LUMA_EXPECT_FALSE(wd.checkTimeouts(1650).hasAnyEffect());
    const auto trip = wd.checkTimeouts(1750);
    LUMA_EXPECT_TRUE(trip.stop_arm);
    LUMA_EXPECT_TRUE(trip.turn_off_lamp);
    LUMA_EXPECT_TRUE(trip.latch_brain_fault);
    LUMA_EXPECT_EQ(trip.safety_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(trip.safety_events[0].code, SafetyViolationCode::kHeartbeatTimeout);
    LUMA_EXPECT_EQ(trip.safety_events[0].severity, uint8_t{2});
}

LUMA_TEST(W04_VisiondFaultStopsTrackingPreservesLampAndAutoRecovers) {
    MotionWatchdog wd(MotionWatchdogConfig{500, 500, 500});
    UdsPeerInfo vision{14, ProcessId::kVisiond, 3001, ""};
    (void)wd.onPeerConnected(vision, 1000);

    const auto trip = wd.onPeerDisconnected(vision, 1100);
    LUMA_EXPECT_TRUE(trip.stop_arm);
    LUMA_EXPECT_TRUE(trip.stop_tracking);
    LUMA_EXPECT_FALSE(trip.turn_off_lamp);
    LUMA_EXPECT_FALSE(trip.latch_brain_fault);
    LUMA_EXPECT_EQ(trip.safety_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(trip.safety_events[0].severity, uint8_t{2});
    LUMA_EXPECT_TRUE(wd.isVisionDegraded());
    LUMA_EXPECT_FALSE(wd.isBrainFaultLatched());

    UdsPeerInfo vision_new{15, ProcessId::kVisiond, 3002, ""};
    (void)wd.onPeerConnected(vision_new, 1300);
    LUMA_EXPECT_FALSE(wd.isVisionDegraded());
}

LUMA_TEST(W05_AudiodFaultDegradesSilentlyWithoutDisruptingArmOrLamp) {
    MotionWatchdog wd(MotionWatchdogConfig{500, 500, 500});
    UdsPeerInfo audio{16, ProcessId::kAudiod, 4001, ""};
    (void)wd.onPeerConnected(audio, 1000);

    const auto trip = wd.onPeerDisconnected(audio, 1100);
    LUMA_EXPECT_FALSE(trip.stop_arm);
    LUMA_EXPECT_FALSE(trip.stop_tracking);
    LUMA_EXPECT_FALSE(trip.turn_off_lamp);
    LUMA_EXPECT_FALSE(trip.latch_brain_fault);
    LUMA_EXPECT_EQ(trip.safety_events.size(), std::size_t{1});
    LUMA_EXPECT_EQ(trip.safety_events[0].severity, uint8_t{1});
    LUMA_EXPECT_TRUE(wd.isAudioDegraded());
}

LUMA_TEST(W06_FastRestartStaleFdDoesNotKillNewConnection) {
    MotionWatchdog wd(MotionWatchdogConfig{500, 500, 500});
    UdsPeerInfo old_brain{20, ProcessId::kBraind, 5001, ""};
    UdsPeerInfo new_brain{21, ProcessId::kBraind, 5002, ""};

    (void)wd.onPeerConnected(old_brain, 1000);
    (void)wd.onPeerConnected(new_brain, 1050);

    // 旧 fd 断链迟到时，因 active_fd 已切换为 21，绝不误触发熔断
    const auto stale_act = wd.onPeerDisconnected(old_brain, 1060);
    LUMA_EXPECT_FALSE(stale_act.hasAnyEffect());
    LUMA_EXPECT_FALSE(wd.isBrainFaultLatched());
    LUMA_EXPECT_TRUE(wd.peerState(ProcessId::kBraind).connected);
    LUMA_EXPECT_EQ(wd.peerState(ProcessId::kBraind).active_fd, 21);
}

LUMA_TEST(W07_I2cBusLockAndShmPeekWriterPid) {
    const std::string lock_path =
        "/tmp/luma_test_i2c_" + std::to_string(::getpid()) + ".lock";
    ::unlink(lock_path.c_str());

    {
        I2cBusLock lock1(lock_path, 100);
        LUMA_EXPECT_TRUE(lock1.isLocked());
        // 同进程不同 fd 上 flock LOCK_EX|LOCK_NB 在短超时内应互斥失败
        I2cBusLock lock2(lock_path, 20);
        LUMA_EXPECT_FALSE(lock2.isLocked());
    }
    {
        I2cBusLock lock3(lock_path, 100);
        LUMA_EXPECT_TRUE(lock3.isLocked());
    }
    ::unlink(lock_path.c_str());

    const std::string shm_name = "/luma_wd_shm_" + std::to_string(::getpid());
    std::unique_ptr<ShmFramePool> pool;
    LUMA_EXPECT_TRUE(ShmFramePool::create(shm_name, 1, 2, 1024, pool, true).ok());
    uint32_t peeked_pid = 0;
    LUMA_EXPECT_TRUE(ShmFramePool::peekWriterPid(shm_name, peeked_pid).ok());
    LUMA_EXPECT_EQ(peeked_pid, static_cast<uint32_t>(::getpid()));
    LUMA_EXPECT_EQ(pool->writerPid(), peeked_pid);
    pool.reset();
}

LUMA_TEST_MAIN()
