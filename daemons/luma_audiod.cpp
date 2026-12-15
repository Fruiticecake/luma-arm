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
        } else if (arg == "--no-i2c-fix") {
            cfg.enable_es8388_i2c_fix = false;
        } else if (arg == "--tts-model-dir" && i + 1 < argc) {
            cfg.tts_model_dir = argv[++i];
        } else if (arg == "--tts-gain" && i + 1 < argc) {
            cfg.tts_gain = std::stof(argv[++i]);
        } else if (arg == "--doa-serial" && i + 1 < argc) {
            cfg.doa_serial_port = argv[++i];
        } else if (arg == "--doa-baud" && i + 1 < argc) {
            cfg.doa_serial_baud = static_cast<uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--doa-zero-offset" && i + 1 < argc) {
            cfg.doa_yaw_cfg.zero_offset_deg = std::stof(argv[++i]);
        } else if (arg == "--doa-sign" && i + 1 < argc) {
            cfg.doa_yaw_cfg.angle_sign = std::stof(argv[++i]);
        } else if (arg == "--doa-yaw-min" && i + 1 < argc) {
            cfg.doa_yaw_cfg.min_yaw_deg = std::stof(argv[++i]);
        } else if (arg == "--doa-yaw-max" && i + 1 < argc) {
            cfg.doa_yaw_cfg.max_yaw_deg = std::stof(argv[++i]);
        } else if (arg == "--doa-rear-margin" && i + 1 < argc) {
            cfg.doa_yaw_cfg.reject_rear_margin_deg = std::stof(argv[++i]);
        } else if (arg == "--doa-min-score" && i + 1 < argc) {
            cfg.doa_min_score = std::stof(argv[++i]);
        } else if (arg == "--no-doa-gate") {
            cfg.doa_enable_half_duplex_gate = false;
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
              << " mode=" << (cfg.mock_mode ? "mock" : "alsa")
              << " doa=" << (cfg.doa_serial_port.empty() ? "off" : cfg.doa_serial_port) << "\n"
              << std::flush;

    while (g_stop == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const auto s = daemon.stats();
    daemon.stop();
    std::cout << "[AUDIOD-SUMMARY] tts_cmds=" << s.tts_cmds_received
              << " tts_spoken=" << s.tts_spoken
              << " tts_cancelled=" << s.tts_cancelled
              << " voice_sent=" << s.voice_events_sent
              << " doa_rx=" << s.doa_events_received
              << " doa_rear_rej=" << s.doa_events_rejected_rear << "\n"
              << std::flush;
    return 0;
}
