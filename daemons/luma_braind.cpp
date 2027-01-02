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

    luma::app::BrainDaemonConfig cfg;
    cfg.sim_silent = silent_night;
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
        } else if (arg == "--enable-pick-place") {
            cfg.enable_pick_place = true;
        } else if (arg == "--homography" && i + 1 < argc) {
            cfg.homography_path = argv[++i];
            cfg.enable_pick_place = true;
        } else if (arg == "--pick-targets" && i + 1 < argc) {
            cfg.pick_place_cfg.target_labels = luma::skills::parseTargetLabelsCsv(argv[++i]);
        } else if (arg == "--pick-max-objects" && i + 1 < argc) {
            cfg.pick_place_cfg.max_objects_per_session = std::atoi(argv[++i]);
        } else if (arg == "--pick-drop-slots" && i + 1 < argc) {
            std::vector<luma::skills::DropZoneSlot> slots;
            const auto slot_st = luma::skills::parseDropSlotsSpec(argv[++i], slots);
            if (!slot_st.ok()) {
                std::cerr << "[BRAIND] Invalid --pick-drop-slots: " << slot_st.message << "\n";
                return 1;
            }
            cfg.pick_place_cfg.drop_slots = std::move(slots);
        } else if (arg == "--pick-layout" && i + 1 < argc) {
            luma::skills::DeskLayoutSnapshot layout{};
            const auto lst = luma::skills::loadDeskLayoutFromFile(argv[++i], layout);
            if (!lst.ok()) {
                std::cerr << "[BRAIND] Invalid --pick-layout: " << lst.message << "\n";
                return 1;
            }
            cfg.pick_place_cfg.drop_slots = std::move(layout.slots);
            cfg.pick_place_cfg.staging_slot = layout.staging_slot;
            cfg.pick_place_cfg.detect_preoccupied_drop_slots = true;
            cfg.enable_pick_place = true;
        } else if (arg == "--pick-grasp-z-map" && i + 1 < argc) {
            std::vector<std::pair<std::string, float>> gmap;
            const auto gst = luma::skills::parseLabelGraspZSpec(argv[++i], gmap);
            if (!gst.ok()) {
                std::cerr << "[BRAIND] Invalid --pick-grasp-z-map: " << gst.message << "\n";
                return 1;
            }
            cfg.pick_place_cfg.label_grasp_z_mm = std::move(gmap);
        } else if (arg == "--pick-detect-preoccupied") {
            cfg.pick_place_cfg.detect_preoccupied_drop_slots = true;
        } else if (arg == "--no-clear-latch") {
            cfg.clear_latch_on_start = false;
        } else if (arg == "--mock" || arg == "--sim-silent") {
            // BrainDaemon is hardware-agnostic by design; accept --mock / --sim-silent for uniform CLI.
            if (arg == "--sim-silent") {
                cfg.sim_silent = true;
            }
        }
    }

    if (!cfg.homography_path.empty()) {
        luma::algo::HomographyMapper probe;
        const auto hst = probe.loadFromFile(cfg.homography_path);
        if (!hst.ok()) {
            std::cerr << "[BRAIND] Failed to load --homography " << cfg.homography_path << ": "
                      << hst.message << "\n";
            return 1;
        }
        cfg.homography_override = std::move(probe);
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
              << " hb_ms=" << cfg.heartbeat_interval_ms
              << " pick_place=" << (cfg.enable_pick_place ? "on" : "off") << "\n"
              << std::flush;

    while (g_stop == 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    const auto s = daemon.stats();
    daemon.stop();
    std::cout << "[BRAIND-SUMMARY] scenes=" << s.scenes_processed
              << " desk_objs=" << s.desk_objects_processed
              << " wrist_tgt=" << s.wrist_targets_processed
              << " tidied=" << s.pick_place_objects_tidied
              << " motion_cmds=" << s.motion_cmds_sent
              << " tts_cmds=" << s.tts_cmds_sent
              << " shm_reads=" << s.shm_frames_read
              << " shm_reattaches=" << s.shm_reattaches
              << " wrist_writer_pid=" << s.wrist_writer_pid
              << " global_writer_pid=" << s.global_writer_pid << "\n"
              << std::flush;
    return 0;
}
