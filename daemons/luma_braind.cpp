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
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::signal(SIGPIPE, SIG_IGN);

    luma::app::BrainDaemonConfig cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--socket" && i + 1 < argc) {
            cfg.socket_path = argv[++i];
        } else if (arg == "--global-shm" && i + 1 < argc) {
            cfg.global_shm_name = argv[++i];
        } else if (arg == "--wrist-shm" && i + 1 < argc) {
            cfg.wrist_shm_name = argv[++i];
        } else if (arg == "--hb-ms" && i + 1 < argc) {
            cfg.heartbeat_interval_ms = std::atoll(argv[++i]);
        } else if (arg == "--tick-ms" && i + 1 < argc) {
            cfg.tick_interval_ms = std::atoll(argv[++i]);
        } else if (arg == "--debounce-ms" && i + 1 < argc) {
            const int64_t ms = std::atoll(argv[++i]);
            cfg.reading_debounce_cfg.on_hold_ms = ms;
            cfg.reading_debounce_cfg.off_hold_ms = ms;
        } else if (arg == "--observe-ms" && i + 1 < argc) {
            cfg.reading_cfg.observe_lost_timeout_ms = std::atoll(argv[++i]);
        } else if (arg == "--book-lost-ms" && i + 1 < argc) {
            cfg.reading_cfg.book_lost_confirm_ms = std::atoll(argv[++i]);
        } else if (arg == "--lux" && i + 1 < argc) {
            cfg.lux_override = static_cast<float>(std::atof(argv[++i]));
        } else if (arg == "--no-curiosity") {
            cfg.enable_curiosity = false;
        } else if (arg == "--no-clear-latch") {
            cfg.clear_latch_on_start = false;
        } else if (arg == "--mock") {
            // BrainDaemon is hardware-agnostic by design; accept --mock for uniform CLI.
        }
    }

    luma::app::BrainDaemon daemon(cfg);
    const auto st = daemon.start();
    if (!st.ok()) {
        std::cerr << "[BRAIND] Failed to start: " << st.message << "\n";
        return 1;
    }

    std::cout << "[BRAIND] Started socket=" << cfg.socket_path
              << " global_shm=" << cfg.global_shm_name
              << " wrist_shm=" << cfg.wrist_shm_name
              << " hb_ms=" << cfg.heartbeat_interval_ms << "\n"
              << std::flush;

    while (g_stop == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const auto s = daemon.stats();
    daemon.stop();
    std::cout << "[BRAIND-SUMMARY] scenes=" << s.scenes_processed
              << " motion_cmds=" << s.motion_cmds_sent
              << " tts_cmds=" << s.tts_cmds_sent
              << " shm_reads=" << s.shm_frames_read
              << " shm_reattaches=" << s.shm_reattaches
              << " wrist_writer_pid=" << s.wrist_writer_pid
              << " global_writer_pid=" << s.global_writer_pid << "\n"
              << std::flush;
    return 0;
}
