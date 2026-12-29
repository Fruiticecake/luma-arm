#include "luma/algo/homography_mapper.hpp"
#include "luma/core/shm_frame_pool.hpp"
#include "luma/core/types.hpp"
#include "luma/core/uds_message_bus.hpp"
#include "test_framework.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <mutex>
#include <spawn.h>
#include <string>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

extern char** environ;

using luma::core::ArmStateMsg;
using luma::core::AudioTtsCmdMsg;
using luma::core::BusSubscription;
using luma::core::CmdAckState;
using luma::core::ProcessId;
using luma::core::SafetyEventMsg;
using luma::core::SafetyViolationCode;
using luma::core::ShmFramePool;
using luma::core::SkillAction;
using luma::core::SkillCmdAckMsg;
using luma::core::SkillCmdMsg;
using luma::core::SteadyMs;
using luma::core::TopicId;
using luma::core::UdsClientBus;
using luma::core::UdsClientConfig;
using luma::core::steadyNowMs;

namespace {

template <typename Pred>
bool waitUntil(Pred&& pred, int timeout_ms = 4000) {
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
        if (pred()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return pred();
}

bool fileExists(const std::string& path) {
    struct stat st{};
    return ::stat(path.c_str(), &st) == 0;
}

bool fileContains(const std::string& path, const std::string& needle) {
    std::ifstream ifs(path);
    if (!ifs.is_open()) {
        return false;
    }
    std::string content((std::istreambuf_iterator<char>(ifs)), std::istreambuf_iterator<char>());
    return content.find(needle) != std::string::npos;
}

uint64_t readProcVmRssKb(pid_t pid) {
    if (pid <= 0) {
        return 0;
    }
    std::ifstream ifs("/proc/" + std::to_string(pid) + "/status");
    if (!ifs.is_open()) {
        return 0;
    }
    std::string line;
    while (std::getline(ifs, line)) {
        if (line.rfind("VmRSS:", 0) == 0) {
            unsigned long long kb = 0;
            if (std::sscanf(line.c_str(), "VmRSS:%llu", &kb) == 1) {
                return static_cast<uint64_t>(kb);
            }
        }
    }
    return 0;
}

class ManagedChild {
public:
    ManagedChild() = default;
    ~ManagedChild() { terminateAndWait(); }

    ManagedChild(const ManagedChild&) = delete;
    ManagedChild& operator=(const ManagedChild&) = delete;

    bool spawn(const std::string& bin,
               const std::vector<std::string>& args,
               const std::string& stdout_path = "") {
        terminateAndWait();

        std::vector<std::string> storage;
        storage.reserve(args.size() + 1);
        storage.push_back(bin);
        for (const auto& a : args) {
            storage.push_back(a);
        }
        std::vector<char*> argv_ptrs;
        argv_ptrs.reserve(storage.size() + 1);
        for (auto& s : storage) {
            argv_ptrs.push_back(const_cast<char*>(s.c_str()));
        }
        argv_ptrs.push_back(nullptr);

        posix_spawn_file_actions_t fa;
        ::posix_spawn_file_actions_init(&fa);
        if (!stdout_path.empty()) {
            ::posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, stdout_path.c_str(),
                                               O_WRONLY | O_CREAT | O_TRUNC, 0644);
        }

        pid_t child_pid = -1;
        const int rc =
            ::posix_spawn(&child_pid, bin.c_str(), &fa, nullptr, argv_ptrs.data(), environ);
        ::posix_spawn_file_actions_destroy(&fa);
        if (rc != 0 || child_pid <= 0) {
            return false;
        }
        pid_ = child_pid;
        return true;
    }

    pid_t pid() const noexcept { return pid_; }
    bool alive() const noexcept { return pid_ > 0; }

    bool killSignal(int sig) noexcept {
        if (pid_ <= 0) {
            return false;
        }
        return ::kill(pid_, sig) == 0;
    }

    bool waitReaped(int timeout_ms = 3000) noexcept {
        if (pid_ <= 0) {
            return true;
        }
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (std::chrono::steady_clock::now() < deadline) {
            int status = 0;
            const pid_t r = ::waitpid(pid_, &status, WNOHANG);
            if (r == pid_) {
                pid_ = -1;
                return true;
            }
            if (r < 0) {
                pid_ = -1;
                return true;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return false;
    }

    void terminateAndWait() noexcept {
        if (pid_ <= 0) {
            return;
        }
        (void)::kill(pid_, SIGTERM);
        if (waitReaped(2000)) {
            return;
        }
        (void)::kill(pid_, SIGKILL);
        (void)waitReaped(1000);
    }

private:
    pid_t pid_ = -1;
};

struct MpCluster {
    std::string tag;
    std::string sock;
    std::string gshm;
    std::string wshm;
    std::string brain_log;

    ManagedChild motiond;
    ManagedChild visiond;
    ManagedChild audiod;
    ManagedChild braind;

    std::unique_ptr<UdsClientBus> observer;
    std::vector<BusSubscription> obs_subs;

    std::mutex obs_mu;
    ArmStateMsg last_arm{};
    bool has_arm = false;
    std::vector<SafetyEventMsg> safety_events;
    std::vector<AudioTtsCmdMsg> tts_cmds;
    std::vector<SkillCmdMsg> motion_cmds;
    std::vector<SkillCmdAckMsg> cmd_acks;

    explicit MpCluster(const char* name) {
        static std::atomic<int> id_gen{1};
        const int seq = id_gen.fetch_add(1);
        const std::string base =
            std::to_string(::getpid()) + "_" + std::to_string(seq) + "_" + name;
        tag = base;
        sock = "/tmp/luma_mp_" + base + ".sock";
        gshm = "/luma_mp_g_" + base;
        wshm = "/luma_mp_w_" + base;
        brain_log = "/tmp/luma_mp_braind_" + base + ".log";
        ::unlink(sock.c_str());
        ::unlink(brain_log.c_str());
    }

    ~MpCluster() {
        obs_subs.clear();
        if (observer) {
            observer->stop();
        }
        braind.terminateAndWait();
        audiod.terminateAndWait();
        visiond.terminateAndWait();
        motiond.terminateAndWait();
        ::unlink(sock.c_str());
        ::unlink(brain_log.c_str());
        ::shm_unlink(gshm.c_str());
        ::shm_unlink(wshm.c_str());
    }

    bool bootAll(int64_t watchdog_ms = 300, int64_t wake_ms = 100) {
        if (!motiond.spawn(LUMA_MOTIOND_BIN,
                           {"--socket", sock, "--watchdog-ms", std::to_string(watchdog_ms),
                            "--arm-state-ms", "40", "--mock"})) {
            return false;
        }
        if (!waitUntil([&]() { return fileExists(sock); }, 3000)) {
            return false;
        }

        UdsClientConfig ocfg;
        ocfg.socket_path = sock;
        ocfg.process_id = ProcessId::kUnknown;
        ocfg.reconnect_interval_ms = 20;
        ocfg.epoll_wait_ms = 20;
        observer = std::make_unique<UdsClientBus>(ocfg);

        obs_subs.push_back(observer->subscribeTyped<ArmStateMsg>(
            TopicId::kMotionArmState, [this](const ArmStateMsg& msg) {
                std::lock_guard<std::mutex> lock(obs_mu);
                last_arm = msg;
                has_arm = true;
            }));
        obs_subs.push_back(observer->subscribeTyped<SafetyEventMsg>(
            TopicId::kSafetyEvent, [this](const SafetyEventMsg& msg) {
                std::lock_guard<std::mutex> lock(obs_mu);
                safety_events.push_back(msg);
            }));
        obs_subs.push_back(observer->subscribeTyped<AudioTtsCmdMsg>(
            TopicId::kAudioTtsCmd, [this](const AudioTtsCmdMsg& msg) {
                std::lock_guard<std::mutex> lock(obs_mu);
                tts_cmds.push_back(msg);
            }));
        obs_subs.push_back(observer->subscribeTyped<SkillCmdMsg>(
            TopicId::kMotionSkillCmd, [this](const SkillCmdMsg& msg) {
                std::lock_guard<std::mutex> lock(obs_mu);
                motion_cmds.push_back(msg);
            }));
        obs_subs.push_back(observer->subscribeTyped<SkillCmdAckMsg>(
            TopicId::kMotionCmdAck, [this](const SkillCmdAckMsg& msg) {
                std::lock_guard<std::mutex> lock(obs_mu);
                cmd_acks.push_back(msg);
            }));

        if (!observer->start().ok() || !waitUntil([&]() { return observer->isConnected(); }, 3000)) {
            return false;
        }

        if (!visiond.spawn(LUMA_VISIOND_BIN,
                           {"--socket", sock, "--global-shm", gshm, "--wrist-shm", wshm,
                            "--fps", "20", "--hb-ms", "60", "--scenario", "reading", "--mock"})) {
            return false;
        }
        if (!braind.spawn(LUMA_BRAIND_BIN,
                          {"--socket", sock, "--global-shm", gshm, "--wrist-shm", wshm,
                           "--hb-ms", "60", "--tick-ms", "20", "--debounce-ms", "80",
                           "--observe-ms", "80", "--book-lost-ms", "15000", "--lux", "10",
                           "--mock"},
                          brain_log)) {
            return false;
        }
        if (!audiod.spawn(LUMA_AUDIOD_BIN,
                          {"--socket", sock, "--hb-ms", "60", "--inject-wake-ms",
                           std::to_string(wake_ms), "--mock"})) {
            return false;
        }

        return waitUntil([&]() {
            std::lock_guard<std::mutex> lock(obs_mu);
            return has_arm && last_arm.light_percent > 0 && last_arm.is_moving != 0;
        }, 5000);
    }

    void clearSafetyEvents() {
        std::lock_guard<std::mutex> lock(obs_mu);
        safety_events.clear();
    }
};

}  // namespace

LUMA_TEST(MP01_FourDaemonsE2EAndAudioRouteSplit) {
    MpCluster cluster("mp01");
    LUMA_EXPECT_TRUE(cluster.bootAll(400, 100));

    std::lock_guard<std::mutex> lock(cluster.obs_mu);
    LUMA_EXPECT_TRUE(cluster.last_arm.light_percent > 0);
    LUMA_EXPECT_EQ(cluster.last_arm.is_moving, uint8_t{1});
    LUMA_EXPECT_TRUE(!cluster.tts_cmds.empty());

    // 验证 2A 边界：kSpeakText 绝不发往 kMotionSkillCmd
    for (const auto& mcmd : cluster.motion_cmds) {
        LUMA_EXPECT_TRUE(mcmd.action != SkillAction::kSpeakText);
    }
}

LUMA_TEST(MP02_Kill9AudiodSilentlyDegradesWithoutBreakingLampOrArm) {
    MpCluster cluster("mp02");
    LUMA_EXPECT_TRUE(cluster.bootAll(400, 100));
    cluster.clearSafetyEvents();

    const SteadyMs t0 = steadyNowMs();
    LUMA_EXPECT_TRUE(cluster.audiod.killSignal(SIGKILL));
    LUMA_EXPECT_TRUE(cluster.audiod.waitReaped(2000));

    const bool got_warn = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        for (const auto& ev : cluster.safety_events) {
            if (ev.source_layer == luma::core::SafetyLayer::kWatchdog && ev.severity == 1 &&
                ev.code == SafetyViolationCode::kLinkLost) {
                return true;
            }
        }
        return false;
    }, 2000);
    const SteadyMs dt = steadyNowMs() - t0;
    LUMA_EXPECT_TRUE(got_warn);
    std::cout << "  [METRIC] MP02 kill -9 luma-audiod -> silent warn latency=" << dt << "ms\n";

    std::this_thread::sleep_for(std::chrono::milliseconds(120));
    {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        LUMA_EXPECT_TRUE(cluster.last_arm.light_percent > 0);
        LUMA_EXPECT_EQ(cluster.last_arm.is_moving, uint8_t{1});
        LUMA_EXPECT_EQ(cluster.last_arm.reserved[0], uint8_t{0});
    }

    // 重拉 luma-audiod 验证恢复
    LUMA_EXPECT_TRUE(
        cluster.audiod.spawn(LUMA_AUDIOD_BIN, {"--socket", cluster.sock, "--hb-ms", "60", "--mock"}));
}

LUMA_TEST(MP03_Kill9VisiondPreservesLampAndBraindReattachesNewShmInode) {
    MpCluster cluster("mp03");
    LUMA_EXPECT_TRUE(cluster.bootAll(400, 100));

    const pid_t old_vpid = cluster.visiond.pid();
    uint32_t disk_pid_before = 0;
    LUMA_EXPECT_TRUE(ShmFramePool::peekWriterPid(cluster.wshm, disk_pid_before).ok());
    LUMA_EXPECT_EQ(disk_pid_before, static_cast<uint32_t>(old_vpid));

    cluster.clearSafetyEvents();
    const SteadyMs t0 = steadyNowMs();
    LUMA_EXPECT_TRUE(cluster.visiond.killSignal(SIGKILL));
    LUMA_EXPECT_TRUE(cluster.visiond.waitReaped(2000));

    const bool tripped = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        bool has_ev = false;
        for (const auto& ev : cluster.safety_events) {
            if (ev.source_layer == luma::core::SafetyLayer::kWatchdog && ev.severity == 2 &&
                ev.code == SafetyViolationCode::kLinkLost) {
                has_ev = true;
            }
        }
        return has_ev && cluster.last_arm.is_moving == 0 && cluster.last_arm.reserved[1] == 1;
    }, 2000);
    const SteadyMs dt = steadyNowMs() - t0;
    LUMA_EXPECT_TRUE(tripped);
    std::cout << "  [METRIC] MP03 kill -9 luma-visiond -> stop tracking (lamp ON) latency=" << dt
              << "ms\n";

    // 关键 1B 断言：visiond 崩溃期间台灯保持亮着，严禁灭灯
    {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        LUMA_EXPECT_TRUE(cluster.last_arm.light_percent > 0);
    }

    // 重拉 luma-visiond -> shm_unlink 重建全新 inode -> braind 自动重挂新写者 PID
    LUMA_EXPECT_TRUE(cluster.visiond.spawn(
        LUMA_VISIOND_BIN, {"--socket", cluster.sock, "--global-shm", cluster.gshm, "--wrist-shm",
                           cluster.wshm, "--fps", "20", "--hb-ms", "60", "--scenario", "reading",
                           "--mock"}));
    const pid_t new_vpid = cluster.visiond.pid();
    LUMA_EXPECT_TRUE(new_vpid != old_vpid);

    uint32_t disk_pid_after = 0;
    const bool shm_updated = waitUntil([&]() {
        return ShmFramePool::peekWriterPid(cluster.wshm, disk_pid_after).ok() &&
               disk_pid_after == static_cast<uint32_t>(new_vpid);
    }, 3000);
    LUMA_EXPECT_TRUE(shm_updated);

    const std::string expected_log =
        "writer_pid=" + std::to_string(old_vpid) + "->" + std::to_string(new_vpid);
    const bool brain_reattached =
        waitUntil([&]() { return fileContains(cluster.brain_log, expected_log); }, 3000);
    LUMA_EXPECT_TRUE(brain_reattached);

    const bool vision_recovered = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        return cluster.last_arm.reserved[1] == 0;
    }, 2000);
    LUMA_EXPECT_TRUE(vision_recovered);
}

LUMA_TEST(MP04_Kill9BraindTriggersImmediateEstopLampOffLatchAndExplicitClear) {
    MpCluster cluster("mp04");
    LUMA_EXPECT_TRUE(cluster.bootAll(400, 100));
    cluster.clearSafetyEvents();

    const SteadyMs t0 = steadyNowMs();
    LUMA_EXPECT_TRUE(cluster.braind.killSignal(SIGKILL));
    LUMA_EXPECT_TRUE(cluster.braind.waitReaped(2000));

    const bool estopped = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        bool has_ev = false;
        for (const auto& ev : cluster.safety_events) {
            if (ev.source_layer == luma::core::SafetyLayer::kWatchdog && ev.severity == 2 &&
                ev.code == SafetyViolationCode::kLinkLost) {
                has_ev = true;
            }
        }
        return has_ev && cluster.last_arm.light_percent == 0 && cluster.last_arm.is_moving == 0 &&
               cluster.last_arm.reserved[0] == 1;
    }, 2000);
    const SteadyMs dt = steadyNowMs() - t0;
    LUMA_EXPECT_TRUE(estopped);
    LUMA_EXPECT_TRUE(dt < 300);
    std::cout << "  [METRIC] MP04 kill -9 luma-braind -> EPOLLRDHUP lamp-off latency=" << dt
              << "ms\n";

    // 锁存期间向 motiond 注入开灯指令必须被拒绝
    {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        cluster.cmd_acks.clear();
    }
    SkillCmdMsg rogue{};
    rogue.cmd_seq = 9876;
    rogue.issued_ms = steadyNowMs();
    rogue.ttl_ms = 2000;
    rogue.action = SkillAction::kSetLightPwm;
    rogue.light_percent = 80;
    LUMA_EXPECT_TRUE(cluster.observer->publishTyped(TopicId::kMotionSkillCmd, rogue).ok());

    const bool got_reject = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        for (const auto& ack : cluster.cmd_acks) {
            if (ack.cmd_seq == 9876 && ack.state == CmdAckState::kRejected) {
                return true;
            }
        }
        return false;
    }, 2000);
    LUMA_EXPECT_TRUE(got_reject);

    // 重拉 luma-braind 后自动发显式恢复握手解除锁存
    LUMA_EXPECT_TRUE(cluster.braind.spawn(
        LUMA_BRAIND_BIN,
        {"--socket", cluster.sock, "--global-shm", cluster.gshm, "--wrist-shm", cluster.wshm,
         "--hb-ms", "60", "--tick-ms", "20", "--debounce-ms", "80", "--observe-ms", "80",
         "--book-lost-ms", "15000", "--lux", "10", "--mock"},
        cluster.brain_log));
    const bool latch_cleared = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        return cluster.last_arm.reserved[0] == 0;
    }, 3000);
    LUMA_EXPECT_TRUE(latch_cleared);
}

LUMA_TEST(MP05_SigstopBraindDeadlockTripsHeartbeatWatchdog) {
    MpCluster cluster("mp05");
    LUMA_EXPECT_TRUE(cluster.bootAll(300, 100));
    cluster.clearSafetyEvents();

    // SIGSTOP 冻结进程（socket 仍保持打开，不触发 EPOLLRDHUP，专验 300ms 心跳看门狗）
    const SteadyMs t0 = steadyNowMs();
    LUMA_EXPECT_TRUE(cluster.braind.killSignal(SIGSTOP));

    const bool wd_tripped = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        bool has_timeout_ev = false;
        for (const auto& ev : cluster.safety_events) {
            if (ev.source_layer == luma::core::SafetyLayer::kWatchdog && ev.severity == 2 &&
                ev.code == SafetyViolationCode::kHeartbeatTimeout) {
                has_timeout_ev = true;
            }
        }
        return has_timeout_ev && cluster.last_arm.light_percent == 0 &&
               cluster.last_arm.reserved[0] == 1;
    }, 2500);
    const SteadyMs dt = steadyNowMs() - t0;

    // 清理被 SIGSTOP 冻结的 braind（先 SIGKILL 再回收）
    (void)cluster.braind.killSignal(SIGKILL);
    (void)cluster.braind.waitReaped(2000);

    LUMA_EXPECT_TRUE(wd_tripped);
    LUMA_EXPECT_TRUE(dt >= 200 && dt < 1500);
    std::cout << "  [METRIC] MP05 SIGSTOP luma-braind -> 300ms heartbeat watchdog trip=" << dt
              << "ms\n";
}

LUMA_TEST(MP06_ShortSoakMultiRestartRssAndRecovery) {
    MpCluster cluster("mp06");
    LUMA_EXPECT_TRUE(cluster.bootAll(400, 100));

    const pid_t motion_pid_start = cluster.motiond.pid();
    const uint64_t motion_rss_start_kb = readProcVmRssKb(motion_pid_start);
    LUMA_EXPECT_TRUE(motion_rss_start_kb > uint64_t{0});

    // Cycle 1: kill -9 visiond -> respawn -> verify braind reattaches & lamp stayed alive.
    for (int cycle = 0; cycle < 2; ++cycle) {
        const pid_t prev_vpid = cluster.visiond.pid();
        LUMA_EXPECT_TRUE(cluster.visiond.killSignal(SIGKILL));
        LUMA_EXPECT_TRUE(cluster.visiond.waitReaped(2000));

        LUMA_EXPECT_TRUE(waitUntil([&]() {
            std::lock_guard<std::mutex> lock(cluster.obs_mu);
            return cluster.last_arm.reserved[1] == 1 && cluster.last_arm.light_percent > 0;
        }, 2000));

        LUMA_EXPECT_TRUE(cluster.visiond.spawn(
            LUMA_VISIOND_BIN,
            {"--socket", cluster.sock, "--global-shm", cluster.gshm, "--wrist-shm", cluster.wshm,
             "--fps", "20", "--hb-ms", "60", "--scenario", "reading", "--mock"}));
        LUMA_EXPECT_TRUE(cluster.visiond.pid() != prev_vpid);

        LUMA_EXPECT_TRUE(waitUntil([&]() {
            std::lock_guard<std::mutex> lock(cluster.obs_mu);
            return cluster.last_arm.reserved[1] == 0;
        }, 3000));
    }

    // Cycle 2: kill -9 braind -> E-stop latch -> respawn -> explicit latch clear.
    LUMA_EXPECT_TRUE(cluster.braind.killSignal(SIGKILL));
    LUMA_EXPECT_TRUE(cluster.braind.waitReaped(2000));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        return cluster.last_arm.reserved[0] == 1 && cluster.last_arm.light_percent == 0;
    }, 2000));

    LUMA_EXPECT_TRUE(cluster.braind.spawn(
        LUMA_BRAIND_BIN,
        {"--socket", cluster.sock, "--global-shm", cluster.gshm, "--wrist-shm", cluster.wshm,
         "--hb-ms", "60", "--tick-ms", "20", "--debounce-ms", "80", "--observe-ms", "80",
         "--book-lost-ms", "15000", "--lux", "10", "--mock"},
        cluster.brain_log));
    LUMA_EXPECT_TRUE(waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        return cluster.last_arm.reserved[0] == 0;
    }, 3000));

    // luma-motiond must survive uninterrupted with bounded VmRSS growth across restarts.
    LUMA_EXPECT_EQ(cluster.motiond.pid(), motion_pid_start);
    const uint64_t motion_rss_end_kb = readProcVmRssKb(motion_pid_start);
    LUMA_EXPECT_TRUE(motion_rss_end_kb > uint64_t{0});
    LUMA_EXPECT_TRUE(motion_rss_end_kb <= motion_rss_start_kb + uint64_t{65536});
    std::cout << "  [METRIC] MP06 luma-motiond VmRSS start=" << motion_rss_start_kb
              << "KB end=" << motion_rss_end_kb << "KB\n";
}

LUMA_TEST(MP07_FourDaemonsVoiceTidyDeskFullClosedLoop) {
    MpCluster cluster("mp07");
    const std::string homo_path =
        "/tmp/luma_mp07_homography_" + std::to_string(::getpid()) + ".cfg";

    luma::algo::HomographyMapper homography;
    LUMA_EXPECT_TRUE(homography.fit({
        {0.0f, 0.0f, 160.0f, -40.0f},
        {1.0f, 0.0f, 320.0f, -40.0f},
        {1.0f, 1.0f, 320.0f, 120.0f},
        {0.0f, 1.0f, 160.0f, 120.0f},
    }).ok());
    LUMA_EXPECT_TRUE(homography.saveToFile(homo_path).ok());

    LUMA_EXPECT_TRUE(cluster.motiond.spawn(
        LUMA_MOTIOND_BIN,
        {"--socket", cluster.sock, "--watchdog-ms", "600", "--arm-state-ms", "40", "--mock"}));
    LUMA_EXPECT_TRUE(waitUntil([&]() { return fileExists(cluster.sock); }, 3000));

    UdsClientConfig ocfg{};
    ocfg.socket_path = cluster.sock;
    ocfg.process_id = ProcessId::kUnknown;
    ocfg.reconnect_interval_ms = 20;
    ocfg.epoll_wait_ms = 20;
    cluster.observer = std::make_unique<UdsClientBus>(ocfg);

    cluster.obs_subs.push_back(cluster.observer->subscribeTyped<AudioTtsCmdMsg>(
        TopicId::kAudioTtsCmd, [&](const AudioTtsCmdMsg& msg) {
            std::lock_guard<std::mutex> lock(cluster.obs_mu);
            cluster.tts_cmds.push_back(msg);
        }));
    cluster.obs_subs.push_back(cluster.observer->subscribeTyped<SkillCmdMsg>(
        TopicId::kMotionSkillCmd, [&](const SkillCmdMsg& msg) {
            std::lock_guard<std::mutex> lock(cluster.obs_mu);
            cluster.motion_cmds.push_back(msg);
        }));

    LUMA_EXPECT_TRUE(cluster.observer->start().ok());
    LUMA_EXPECT_TRUE(waitUntil([&]() { return cluster.observer->isConnected(); }, 3000));

    LUMA_EXPECT_TRUE(cluster.visiond.spawn(
        LUMA_VISIOND_BIN,
        {"--socket", cluster.sock, "--global-shm", cluster.gshm, "--wrist-shm", cluster.wshm,
         "--fps", "40", "--hb-ms", "60", "--scenario", "tidy", "--mock"}));
    LUMA_EXPECT_TRUE(cluster.braind.spawn(
        LUMA_BRAIND_BIN,
        {"--socket", cluster.sock, "--global-shm", cluster.gshm, "--wrist-shm", cluster.wshm,
         "--hb-ms", "60", "--tick-ms", "20", "--homography", homo_path,
         "--pick-max-objects", "3", "--pick-detect-preoccupied", "--mock"},
        cluster.brain_log));
    LUMA_EXPECT_TRUE(cluster.audiod.spawn(
        LUMA_AUDIOD_BIN,
        {"--socket", cluster.sock, "--hb-ms", "60", "--inject-tidy-ms", "150", "--mock"}));

    // 等待四进程闭环自动整理完 3 件物体并触发归位完成播报 + kHome
    const bool finished = waitUntil([&]() {
        std::lock_guard<std::mutex> lock(cluster.obs_mu);
        bool saw_done_tts = false;
        for (const auto& t : cluster.tts_cmds) {
            if (std::strstr(t.text, "桌面整理完成") != nullptr ||
                std::strstr(t.text, "整理完毕") != nullptr) {
                saw_done_tts = true;
                break;
            }
        }
        bool saw_home = false;
        for (const auto& m : cluster.motion_cmds) {
            if (m.action == SkillAction::kHome) {
                saw_home = true;
                break;
            }
        }
        return saw_done_tts && saw_home;
    }, 8000);
    LUMA_EXPECT_TRUE(finished);

    // 优雅停止 braind 核对 SUMMARY 统计（必须完整整理 3 件）
    LUMA_EXPECT_TRUE(cluster.braind.killSignal(SIGTERM));
    LUMA_EXPECT_TRUE(cluster.braind.waitReaped(3000));
    std::ifstream ifs(cluster.brain_log);
    const std::string log_text((std::istreambuf_iterator<char>(ifs)),
                               std::istreambuf_iterator<char>());
    LUMA_EXPECT_TRUE(log_text.find("tidied=3") != std::string::npos);

    ::unlink(homo_path.c_str());
}

LUMA_TEST_MAIN()
