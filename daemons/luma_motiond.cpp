#include "luma/app/daemon_nodes.hpp"

#include <chrono>
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

}  // namespace

int main(int argc, char** argv) {
    bool silent_night = false;
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv, &silent_night);
        ng_rc != 0) {
        return ng_rc;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGPIPE, SIG_IGN);

    luma::app::MotionDaemonConfig cfg;
    cfg.sim_silent = silent_night;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--socket" && i + 1 < argc) {
            cfg.socket_path = argv[++i];
        } else if (arg == "--watchdog-ms" && i + 1 < argc) {
            cfg.watchdog_timeout_ms = std::atoll(argv[++i]);
        } else if (arg == "--arm-state-ms" && i + 1 < argc) {
            cfg.arm_state_interval_ms = std::atoll(argv[++i]);
        } else if (arg == "--mock") {
            cfg.mock_mode = true;
            cfg.execute = false;
        } else if (arg == "--sim-silent") {
            cfg.sim_silent = true;
            cfg.mock_mode = true;
            cfg.execute = false;
        } else if (arg == "--dry-run") {
            cfg.mock_mode = false;
            cfg.execute = false;
        } else if (arg == "--execute") {
            cfg.mock_mode = false;
            cfg.execute = true;
        } else if (arg == "--serial" && i + 1 < argc) {
            cfg.serial_port = argv[++i];
        } else if (arg == "--relay" && i + 1 < argc) {
            cfg.relay_port = argv[++i];
        }
    }
    if (cfg.sim_silent || luma::safety::NightGuard::isActive()) {
        if (cfg.execute) {
            std::cerr << "[NIGHT-GUARD] Refusing luma-motiond --execute in silent-night mode.\n";
            return luma::safety::NightGuard::kRefusalExitCode;
        }
        cfg.sim_silent = true;
        cfg.mock_mode = true;
    }

    luma::app::MotionDaemon daemon(cfg);
    const auto st = daemon.start();
    if (!st.ok()) {
        std::cerr << "[MOTIOND] Failed to start: " << st.message << "\n";
        return 1;
    }

    std::cout << "[MOTIOND] Started socket=" << cfg.socket_path
              << " watchdog_ms=" << cfg.watchdog_timeout_ms
              << " mode=" << (cfg.mock_mode ? "mock" : (cfg.execute ? "execute" : "dry-run"))
              << "\n"
              << std::flush;

    while (g_stop == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const auto hs = daemon.hubStats();
    const auto ms = daemon.motionStats();
    daemon.stop();
    std::cout << "[MOTIOND-SUMMARY] routed=" << hs.frames_routed
              << " peers_total=" << hs.peers_connected_total
              << " slow_kicked=" << hs.slow_consumers_kicked
              << " look_at=" << ms.look_at_cmds
              << " foldbacks=" << ms.look_at_foldbacks
              << " retries=" << ms.look_at_retries
              << " readback_ok=" << ms.look_at_readback_ok
              << " readback_fail=" << ms.look_at_readback_fail << "\n"
              << std::flush;
    return 0;
}
