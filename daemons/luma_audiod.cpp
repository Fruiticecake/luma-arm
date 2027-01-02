#include "luma/app/daemon_nodes.hpp"

#include <algorithm>
#include <chrono>
#include <csignal>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <thread>

#include "luma/algo/doa_yaw_mapper.hpp"
#include "luma/safety/safety_guard.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSignal(int) {
    g_stop = 1;
}

std::string resolveAutoDoaConfigPath() {
    const char* candidates[] = {
        "config/doa_calibration.cfg",
        "/root/luma-arm/config/doa_calibration.cfg",
    };
    for (const char* p : candidates) {
        std::error_code ec;
        if (std::filesystem::exists(p, ec) && std::filesystem::is_regular_file(p, ec)) {
            return p;
        }
    }
    return {};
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

    luma::app::AudioDaemonConfig cfg;
    cfg.sim_silent = silent_night;
    std::string doa_config_path;
    luma::algo::DoaYawConfig cli_doa_cfg{};
    bool doa_zero_set = false;
    bool doa_sign_set = false;
    bool doa_yaw_min_set = false;
    bool doa_yaw_max_set = false;
    bool doa_rear_margin_set = false;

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
        } else if (arg == "--inject-tidy-ms" && i + 1 < argc) {
            cfg.inject_tidy_ms = std::atoll(argv[++i]);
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
        } else if (arg == "--doa-config" && i + 1 < argc) {
            doa_config_path = argv[++i];
        } else if (arg == "--doa-zero-offset" && i + 1 < argc) {
            cli_doa_cfg.zero_offset_deg = std::stof(argv[++i]);
            doa_zero_set = true;
        } else if (arg == "--doa-sign" && i + 1 < argc) {
            cli_doa_cfg.angle_sign = std::stof(argv[++i]);
            doa_sign_set = true;
        } else if (arg == "--doa-yaw-min" && i + 1 < argc) {
            cli_doa_cfg.min_yaw_deg = std::stof(argv[++i]);
            doa_yaw_min_set = true;
        } else if (arg == "--doa-yaw-max" && i + 1 < argc) {
            cli_doa_cfg.max_yaw_deg = std::stof(argv[++i]);
            doa_yaw_max_set = true;
        } else if (arg == "--doa-rear-margin" && i + 1 < argc) {
            cli_doa_cfg.reject_rear_margin_deg = std::stof(argv[++i]);
            doa_rear_margin_set = true;
        } else if (arg == "--doa-min-score" && i + 1 < argc) {
            cfg.doa_min_score = std::stof(argv[++i]);
        } else if (arg == "--doa-cooldown-ms" && i + 1 < argc) {
            cfg.doa_cooldown_ms = std::atoll(argv[++i]);
        } else if (arg == "--no-doa-gate") {
            cfg.doa_enable_half_duplex_gate = false;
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
        cfg.enable_es8388_i2c_fix = false;
        cfg.doa_serial_port.clear();
    }

    if (!doa_config_path.empty() || !cfg.doa_serial_port.empty()) {
        const bool explicit_cfg = !doa_config_path.empty();
        const std::string load_path =
            explicit_cfg ? doa_config_path : resolveAutoDoaConfigPath();
        if (!load_path.empty()) {
            luma::algo::DoaYawConfig file_cfg{};
            const auto lst = luma::algo::DoaYawMapper::loadConfigFromFile(load_path, file_cfg);
            if (lst.ok()) {
                cfg.doa_yaw_cfg = file_cfg;
                std::cout << "[AUDIOD] Loaded DOA config " << load_path << "\n";
            } else if (explicit_cfg) {
                std::cerr << "[AUDIOD] Failed to load --doa-config " << load_path << ": "
                          << lst.message << "\n";
                return 1;
            }
        }
    }
    if (doa_zero_set) cfg.doa_yaw_cfg.zero_offset_deg = cli_doa_cfg.zero_offset_deg;
    if (doa_sign_set) cfg.doa_yaw_cfg.angle_sign = cli_doa_cfg.angle_sign;
    if (doa_yaw_min_set) cfg.doa_yaw_cfg.min_yaw_deg = cli_doa_cfg.min_yaw_deg;
    if (doa_yaw_max_set) cfg.doa_yaw_cfg.max_yaw_deg = cli_doa_cfg.max_yaw_deg;
    if (doa_rear_margin_set) {
        cfg.doa_yaw_cfg.reject_rear_margin_deg = cli_doa_cfg.reject_rear_margin_deg;
    }

    const luma::safety::SafetyLimits hard_lim{};
    cfg.doa_yaw_cfg.min_yaw_deg = std::max(cfg.doa_yaw_cfg.min_yaw_deg, hard_lim.id1_min_deg);
    cfg.doa_yaw_cfg.max_yaw_deg = std::min(cfg.doa_yaw_cfg.max_yaw_deg, hard_lim.id1_max_deg);

    luma::app::AudioDaemon daemon(cfg);
    const auto st = daemon.start();
    if (!st.ok()) {
        std::cerr << "[AUDIOD] Failed to start: " << st.message << "\n";
        return 1;
    }

    std::cout << "[AUDIOD] Started socket=" << cfg.socket_path
              << " hb_ms=" << cfg.heartbeat_interval_ms
              << " mode=" << (cfg.mock_mode ? "mock" : "alsa")
              << " doa=" << (cfg.doa_serial_port.empty() ? "off" : cfg.doa_serial_port);
    if (!cfg.doa_serial_port.empty()) {
        std::cout << " zero_offset=" << cfg.doa_yaw_cfg.zero_offset_deg
                  << " sign=" << cfg.doa_yaw_cfg.angle_sign
                  << " bounds=[" << cfg.doa_yaw_cfg.min_yaw_deg << ","
                  << cfg.doa_yaw_cfg.max_yaw_deg << "]"
                  << " rear_margin=" << cfg.doa_yaw_cfg.reject_rear_margin_deg;
    }
    std::cout << "\n" << std::flush;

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
