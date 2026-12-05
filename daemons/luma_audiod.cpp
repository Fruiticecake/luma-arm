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

    luma::app::AudioDaemonConfig cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--socket" && i + 1 < argc) {
            cfg.socket_path = argv[++i];
        } else if (arg == "--hb-ms" && i + 1 < argc) {
            cfg.heartbeat_interval_ms = std::atoll(argv[++i]);
        } else if (arg == "--inject-wake-ms" && i + 1 < argc) {
            cfg.inject_wake_ms = std::atoll(argv[++i]);
        } else if (arg == "--inject-stop-ms" && i + 1 < argc) {
            cfg.inject_stop_ms = std::atoll(argv[++i]);
        } else if (arg == "--inject-resume-ms" && i + 1 < argc) {
            cfg.inject_resume_ms = std::atoll(argv[++i]);
        } else if (arg == "--alsa-device" && i + 1 < argc) {
            cfg.alsa_device = argv[++i];
            cfg.mock_mode = false;
        } else if (arg == "--mock") {
            cfg.mock_mode = true;
        }
    }

    luma::app::AudioDaemon daemon(cfg);
    const auto st = daemon.start();
    if (!st.ok()) {
        std::cerr << "[AUDIOD] Failed to start: " << st.message << "\n";
        return 1;
    }

    std::cout << "[AUDIOD] Started socket=" << cfg.socket_path
              << " hb_ms=" << cfg.heartbeat_interval_ms
              << " mode=" << (cfg.mock_mode ? "mock" : "alsa") << "\n"
              << std::flush;

    while (g_stop == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const auto s = daemon.stats();
    daemon.stop();
    std::cout << "[AUDIOD-SUMMARY] tts_cmds=" << s.tts_cmds_received
              << " tts_spoken=" << s.tts_spoken
              << " tts_cancelled=" << s.tts_cancelled
              << " voice_sent=" << s.voice_events_sent << "\n"
              << std::flush;
    return 0;
}
