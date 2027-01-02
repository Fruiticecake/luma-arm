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

    luma::app::VisionDaemonConfig cfg;
    cfg.sim_silent = silent_night;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--socket" && i + 1 < argc) {
            cfg.socket_path = argv[++i];
        } else if (arg == "--global-shm" && i + 1 < argc) {
            cfg.global_shm_name = argv[++i];
        } else if (arg == "--wrist-shm" && i + 1 < argc) {
            cfg.wrist_shm_name = argv[++i];
        } else if (arg == "--fps" && i + 1 < argc) {
            cfg.fps = std::atoi(argv[++i]);
        } else if (arg == "--hb-ms" && i + 1 < argc) {
            cfg.heartbeat_interval_ms = std::atoll(argv[++i]);
        } else if (arg == "--scenario" && i + 1 < argc) {
            cfg.mock_scenario = argv[++i];
        } else if (arg == "--mock") {
            cfg.mock_mode = true;
        } else if (arg == "--sim-silent") {
            cfg.sim_silent = true;
            cfg.mock_mode = true;
        }
    }
    if (cfg.sim_silent || luma::safety::NightGuard::isActive()) {
        cfg.sim_silent = true;
        cfg.mock_mode = true;
    }

    luma::app::VisionDaemon daemon(cfg);
    const auto st = daemon.start();
    if (!st.ok()) {
        std::cerr << "[VISIOND] Failed to start: " << st.message << "\n";
        return 1;
    }

    std::cout << "[VISIOND] Started socket=" << cfg.socket_path
              << " global_shm=" << cfg.global_shm_name
              << " wrist_shm=" << cfg.wrist_shm_name
              << " fps=" << cfg.fps
              << " scenario=" << cfg.mock_scenario << "\n"
              << std::flush;

    while (g_stop == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    daemon.stop();
    std::cout << "[VISIOND-SUMMARY] Clean shutdown.\n" << std::flush;
    return 0;
}
