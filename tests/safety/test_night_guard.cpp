#include "luma/app/daemon_nodes.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/hal/posix_serial_transport.hpp"
#include "luma/safety/night_guard.hpp"
#include "test_framework.hpp"

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <fcntl.h>
#include <fstream>
#include <optional>
#include <spawn.h>
#include <string>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>
#include <vector>

extern char** environ;

namespace {

using luma::core::ErrorCode;
using luma::safety::NightGuard;

// RAII helper to snapshot and restore LUMA_SILENT_NIGHT + process --sim-silent latch
// so tests remain deterministic whether ctest runs with LUMA_SILENT_NIGHT=1 or unset.
class ScopedNightGuardState {
public:
    ScopedNightGuardState() : prev_latch_(NightGuard::isSimSilentActive()) {
        const char* raw = std::getenv(NightGuard::kEnvVarName);
        if (raw != nullptr) {
            prev_env_ = std::string(raw);
        }
    }

    ~ScopedNightGuardState() {
        if (prev_env_.has_value()) {
            ::setenv(NightGuard::kEnvVarName, prev_env_->c_str(), 1);
        } else {
            ::unsetenv(NightGuard::kEnvVarName);
        }
        NightGuard::setSimSilentActive(prev_latch_);
    }

    ScopedNightGuardState(const ScopedNightGuardState&) = delete;
    ScopedNightGuardState& operator=(const ScopedNightGuardState&) = delete;

private:
    std::optional<std::string> prev_env_;
    bool prev_latch_ = false;
};

struct SpawnResult {
    int exit_code = -1;
    std::string stderr_output;
    std::string stdout_output;
};

SpawnResult runShortChild(const std::string& bin,
                          const std::vector<std::string>& args,
                          const std::vector<std::string>& env_overrides) {
    SpawnResult res{};
    const std::string base =
        "/tmp/luma_ng_test_" + std::to_string(::getpid()) + "_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
    const std::string out_path = base + ".out";
    const std::string err_path = base + ".err";

    std::vector<std::string> argv_store;
    argv_store.reserve(args.size() + 1U);
    argv_store.push_back(bin);
    for (const auto& a : args) {
        argv_store.push_back(a);
    }
    std::vector<char*> argv_ptrs;
    for (auto& s : argv_store) {
        argv_ptrs.push_back(const_cast<char*>(s.c_str()));
    }
    argv_ptrs.push_back(nullptr);

    std::vector<std::string> env_store;
    for (char** ep = environ; ep != nullptr && *ep != nullptr; ++ep) {
        const std::string entry(*ep);
        bool overridden = false;
        for (const auto& ov : env_overrides) {
            const std::size_t eq = ov.find('=');
            const std::string key_prefix = (eq == std::string::npos) ? (ov + "=") : ov.substr(0, eq + 1U);
            if (entry.rfind(key_prefix, 0) == 0) {
                overridden = true;
                break;
            }
        }
        if (!overridden) {
            env_store.push_back(entry);
        }
    }
    for (const auto& ov : env_overrides) {
        if (ov.find('=') != std::string::npos) {
            env_store.push_back(ov);
        }
    }
    std::vector<char*> env_ptrs;
    for (auto& e : env_store) {
        env_ptrs.push_back(const_cast<char*>(e.c_str()));
    }
    env_ptrs.push_back(nullptr);

    posix_spawn_file_actions_t fa;
    ::posix_spawn_file_actions_init(&fa);
    ::posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, out_path.c_str(),
                                       O_WRONLY | O_CREAT | O_TRUNC, 0644);
    ::posix_spawn_file_actions_addopen(&fa, STDERR_FILENO, err_path.c_str(),
                                       O_WRONLY | O_CREAT | O_TRUNC, 0644);

    pid_t pid = -1;
    const int rc = ::posix_spawn(&pid, bin.c_str(), &fa, nullptr, argv_ptrs.data(), env_ptrs.data());
    ::posix_spawn_file_actions_destroy(&fa);
    if (rc == 0 && pid > 0) {
        int status = 0;
        if (::waitpid(pid, &status, 0) == pid && WIFEXITED(status)) {
            res.exit_code = WEXITSTATUS(status);
        }
    }

    {
        std::ifstream ifs(out_path);
        res.stdout_output.assign((std::istreambuf_iterator<char>(ifs)),
                                 std::istreambuf_iterator<char>());
    }
    {
        std::ifstream ifs(err_path);
        res.stderr_output.assign((std::istreambuf_iterator<char>(ifs)),
                                 std::istreambuf_iterator<char>());
    }
    ::unlink(out_path.c_str());
    ::unlink(err_path.c_str());
    return res;
}

}  // namespace

LUMA_TEST(NG01_EnvParsingAndRuntimeLatch) {
    ScopedNightGuardState state_guard;
    NightGuard::setSimSilentActive(false);

    LUMA_EXPECT_TRUE(NightGuard::parseTruthyEnvValue("1"));
    LUMA_EXPECT_TRUE(NightGuard::parseTruthyEnvValue("true"));
    LUMA_EXPECT_TRUE(NightGuard::parseTruthyEnvValue("TRUE"));
    LUMA_EXPECT_TRUE(NightGuard::parseTruthyEnvValue(" yes "));
    LUMA_EXPECT_TRUE(NightGuard::parseTruthyEnvValue("ON"));

    LUMA_EXPECT_FALSE(NightGuard::parseTruthyEnvValue(nullptr));
    LUMA_EXPECT_FALSE(NightGuard::parseTruthyEnvValue(""));
    LUMA_EXPECT_FALSE(NightGuard::parseTruthyEnvValue("0"));
    LUMA_EXPECT_FALSE(NightGuard::parseTruthyEnvValue("false"));
    LUMA_EXPECT_FALSE(NightGuard::parseTruthyEnvValue("off"));

    ::unsetenv(NightGuard::kEnvVarName);
    LUMA_EXPECT_FALSE(NightGuard::isEnvSilentNight());
    LUMA_EXPECT_FALSE(NightGuard::isActive());
    LUMA_EXPECT_TRUE(NightGuard::isActive(true));

    ::setenv(NightGuard::kEnvVarName, "1", 1);
    LUMA_EXPECT_TRUE(NightGuard::isEnvSilentNight());
    LUMA_EXPECT_TRUE(NightGuard::isActive());

    ::setenv(NightGuard::kEnvVarName, "0", 1);
    LUMA_EXPECT_FALSE(NightGuard::isActive());

    NightGuard::setSimSilentActive(true);
    LUMA_EXPECT_TRUE(NightGuard::isSimSilentActive());
    LUMA_EXPECT_TRUE(NightGuard::isActive());
}

LUMA_TEST(NG02_CliEvaluationBlocksExecuteWithExitCode2) {
    ScopedNightGuardState state_guard;
    NightGuard::setSimSilentActive(false);

    // 1. LUMA_SILENT_NIGHT=1 + --execute -> blocked with exit code 2
    {
        const char* argv[] = {"luma_v4_bridge", "--port", "17447", "--execute"};
        const auto v = NightGuard::evaluateCli(4, argv, /*env_silent_override=*/true,
                                               /*use_real_env=*/false);
        LUMA_EXPECT_TRUE(v.silent_active);
        LUMA_EXPECT_TRUE(v.execute_requested);
        LUMA_EXPECT_TRUE(v.blocked);
        LUMA_EXPECT_EQ(v.exit_code, 2);
        LUMA_EXPECT_TRUE(v.reason.find("[NIGHT-GUARD]") != std::string::npos);
    }

    // 2. --sim-silent + --execute (even without env var) -> blocked with exit code 2
    {
        const char* argv[] = {"luma_v4_bridge", "--sim-silent", "--execute"};
        const auto v = NightGuard::evaluateCli(3, argv, /*env_silent_override=*/false,
                                               /*use_real_env=*/false);
        LUMA_EXPECT_TRUE(v.silent_active);
        LUMA_EXPECT_TRUE(v.sim_silent_flag);
        LUMA_EXPECT_TRUE(v.execute_requested);
        LUMA_EXPECT_TRUE(v.blocked);
        LUMA_EXPECT_EQ(v.exit_code, 2);
    }

    // 3. --mode execute and --mode goto under silent-night -> blocked with exit code 2
    {
        const char* argv_exec[] = {"luma_pick_demo", "--mode", "execute"};
        const auto v1 = NightGuard::evaluateCli(3, argv_exec, true, false);
        LUMA_EXPECT_TRUE(v1.blocked);
        LUMA_EXPECT_EQ(v1.exit_code, 2);

        const char* argv_goto[] = {"luma_pick_demo", "--sim-silent", "--mode=goto"};
        const auto v2 = NightGuard::evaluateCli(3, argv_goto, false, false);
        LUMA_EXPECT_TRUE(v2.blocked);
        LUMA_EXPECT_EQ(v2.exit_code, 2);
    }

    // 4. --sim-silent + --dry-run (no --execute) -> allowed (exit_code 0, silent_active true)
    {
        const char* argv[] = {"luma_v4_bridge", "--sim-silent", "--dry-run"};
        const auto v = NightGuard::evaluateCli(3, argv, false, false);
        LUMA_EXPECT_TRUE(v.silent_active);
        LUMA_EXPECT_FALSE(v.execute_requested);
        LUMA_EXPECT_FALSE(v.blocked);
        LUMA_EXPECT_EQ(v.exit_code, 0);
    }

    // 5. Normal daytime --execute (silent off) -> allowed
    {
        const char* argv[] = {"luma_v4_bridge", "--execute"};
        const auto v = NightGuard::evaluateCli(2, argv, false, false);
        LUMA_EXPECT_FALSE(v.silent_active);
        LUMA_EXPECT_TRUE(v.execute_requested);
        LUMA_EXPECT_FALSE(v.blocked);
        LUMA_EXPECT_EQ(v.exit_code, 0);
    }
}

LUMA_TEST(NG03_ForbiddenPhysicalDeviceClassificationAndNormalization) {
    // Physical serial / relay / DOA / arm devices
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/luma_nexarm"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/luma_relay"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/luma_doa"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev//./luma_nexarm"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/ttyUSB0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/ttyACM0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/ttyS2"));

    // Physical cameras & V4L2/GStreamer pipelines
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/video0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/video62"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/video81"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/video83"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/media0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice(
        "v4l2src device=/dev/video62 io-mode=4 ! videoconvert ! appsink"));

    // Physical I2C & ALSA audio devices
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/i2c-7"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("/dev/snd/pcmC0D0p"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("hw:CARD=rockchipes8388,DEV=0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("hw:CARD=L6Microphone,DEV=0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("plughw:CARD=Device,DEV=0"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("default"));
    LUMA_EXPECT_TRUE(NightGuard::isForbiddenPhysicalDevice("sysdefault:CARD=Device"));

    // Safe virtual / temporary / file / socket paths MUST NOT be blocked
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice(""));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("/dev/null"));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("mock"));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("sim"));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("/tmp/luma_bus.sock"));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("/tmp/luma_i2c7.lock"));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("/root/luma-arm/config/desk_homography.cfg"));
    LUMA_EXPECT_FALSE(NightGuard::isForbiddenPhysicalDevice("/opt/luma/models/kws-zh-en-chunk8"));
}

LUMA_TEST(NG04_HalSerialAndDaemonQuarantineEnforcement) {
    ScopedNightGuardState state_guard;
    ::setenv(NightGuard::kEnvVarName, "1", 1);
    NightGuard::setSimSilentActive(true);

    // 1. PosixSerialTransport::open() on forbidden devices is intercepted BEFORE ::open()
    //    with ErrorCode::kSafetyViolation (not kIoError / ENOENT).
    for (const char* dev :
         {"/dev/luma_nexarm", "/dev/luma_relay", "/dev/luma_doa", "/dev/ttyUSB0"}) {
        luma::hal::PosixSerialTransport serial(dev, 1000000U);
        const auto st = serial.open();
        LUMA_EXPECT_FALSE(st.ok());
        LUMA_EXPECT_EQ(st.code, ErrorCode::kSafetyViolation);
        LUMA_EXPECT_FALSE(serial.isOpen());
    }

    // 2. validateDeviceOpen blocks ALSA, V4L2, and I2C paths under silent-night
    LUMA_EXPECT_EQ(NightGuard::validateDeviceOpen("/dev/video83").code,
                   ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(NightGuard::validateDeviceOpen("hw:CARD=rockchipes8388,DEV=0").code,
                   ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(NightGuard::validateDeviceOpen("plughw:CARD=Device,DEV=0").code,
                   ErrorCode::kSafetyViolation);
    LUMA_EXPECT_EQ(NightGuard::validateDeviceOpen("/dev/i2c-7").code,
                   ErrorCode::kSafetyViolation);

    // 3. MotionDaemon refuses un-overridden physical execute=true under NightGuard
    {
        luma::app::MotionDaemonConfig mcfg{};
        mcfg.socket_path =
            "/tmp/luma_ng_motiond_rej_" + std::to_string(::getpid()) + ".sock";
        mcfg.mock_mode = false;
        mcfg.execute = true;
        mcfg.serial_port = "/dev/luma_nexarm";
        mcfg.relay_port = "/dev/luma_relay";
        luma::app::MotionDaemon daemon(mcfg);
        const auto st = daemon.start();
        LUMA_EXPECT_FALSE(st.ok());
        LUMA_EXPECT_EQ(st.code, ErrorCode::kSafetyViolation);
    }

    // 4. Current test process has 0 physical device fds open in /proc/self/fd
    const auto open_phys_fds = NightGuard::auditOpenPhysicalDeviceFds();
    LUMA_EXPECT_TRUE(open_phys_fds.empty());
}

LUMA_TEST(NG05_ProcessEntryRefusalAndZeroFdAuditOnBinaries) {
#ifdef LUMA_V4_BRIDGE_BIN
    // 1. LUMA_SILENT_NIGHT=1 + --execute -> immediate exit code 2 + [NIGHT-GUARD] stderr
    {
        const auto r = runShortChild(LUMA_V4_BRIDGE_BIN, {"--execute"}, {"LUMA_SILENT_NIGHT=1"});
        LUMA_EXPECT_EQ(r.exit_code, 2);
        LUMA_EXPECT_TRUE(r.stderr_output.find("[NIGHT-GUARD]") != std::string::npos);
    }

    // 2. --sim-silent + --execute (even with LUMA_SILENT_NIGHT=0) -> immediate exit code 2
    {
        const auto r = runShortChild(
            LUMA_V4_BRIDGE_BIN, {"--sim-silent", "--execute"}, {"LUMA_SILENT_NIGHT=0"});
        LUMA_EXPECT_EQ(r.exit_code, 2);
        LUMA_EXPECT_TRUE(r.stderr_output.find("[NIGHT-GUARD]") != std::string::npos);
    }

    // 3. Live luma_v4_bridge --sim-silent run: audit /proc/<child_pid>/fd while running -> 0 physical fds!
    {
        const std::string out_path =
            "/tmp/luma_ng_bridge_live_" + std::to_string(::getpid()) + ".out";
        std::vector<std::string> args = {
            LUMA_V4_BRIDGE_BIN, "--sim-silent", "--bind", "127.0.0.1",
            "--port",           "0",            "--udp-port", "0",
            "--duration-sec",   "1",
        };
        std::vector<char*> argv_ptrs;
        for (auto& s : args) {
            argv_ptrs.push_back(const_cast<char*>(s.c_str()));
        }
        argv_ptrs.push_back(nullptr);

        posix_spawn_file_actions_t fa;
        ::posix_spawn_file_actions_init(&fa);
        ::posix_spawn_file_actions_addopen(&fa, STDOUT_FILENO, out_path.c_str(),
                                           O_WRONLY | O_CREAT | O_TRUNC, 0644);
        pid_t child_pid = -1;
        const int rc =
            ::posix_spawn(&child_pid, LUMA_V4_BRIDGE_BIN, &fa, nullptr, argv_ptrs.data(), environ);
        ::posix_spawn_file_actions_destroy(&fa);
        LUMA_EXPECT_EQ(rc, 0);
        LUMA_EXPECT_TRUE(child_pid > 0);

        // Wait until [READY] appears in stdout, then audit /proc/<child_pid>/fd while alive.
        bool saw_ready = false;
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(2500);
        while (std::chrono::steady_clock::now() < deadline) {
            std::ifstream ifs(out_path);
            const std::string txt((std::istreambuf_iterator<char>(ifs)),
                                  std::istreambuf_iterator<char>());
            if (txt.find("[READY]") != std::string::npos) {
                saw_ready = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        LUMA_EXPECT_TRUE(saw_ready);

        const auto child_phys_fds =
            NightGuard::auditOpenPhysicalDeviceFds(static_cast<int>(child_pid));
        LUMA_EXPECT_TRUE(child_phys_fds.empty());

        (void)::kill(child_pid, SIGTERM);
        int status = 0;
        (void)::waitpid(child_pid, &status, 0);
        LUMA_EXPECT_TRUE(WIFEXITED(status));
        LUMA_EXPECT_EQ(WEXITSTATUS(status), 0);
        ::unlink(out_path.c_str());
    }
#endif

#ifdef LUMA_MOTIOND_BIN
    {
        const auto r = runShortChild(LUMA_MOTIOND_BIN, {"--execute"}, {"LUMA_SILENT_NIGHT=1"});
        LUMA_EXPECT_EQ(r.exit_code, 2);
        LUMA_EXPECT_TRUE(r.stderr_output.find("[NIGHT-GUARD]") != std::string::npos);
    }
#endif

#ifdef LUMA_MOVE_DEMO_BIN
    {
        const auto r = runShortChild(
            LUMA_MOVE_DEMO_BIN, {"--serial", "/dev/luma_nexarm", "--execute"},
            {"LUMA_SILENT_NIGHT=1"});
        LUMA_EXPECT_EQ(r.exit_code, 2);
        LUMA_EXPECT_TRUE(r.stderr_output.find("[NIGHT-GUARD]") != std::string::npos);
    }
#endif
}

LUMA_TEST_MAIN()
