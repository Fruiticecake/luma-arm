#include "luma/core/types.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/perception/kws_engine.hpp"
#include "luma/safety/night_guard.hpp"

#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/execution/sherpa_tts_engine.hpp"
#include "luma/perception/sherpa_kws_engine.hpp"
#endif

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void onSigInt(int) {
    g_stop = 1;
}

std::vector<std::string> splitPhrases(const std::string& spec) {
    std::vector<std::string> out;
    std::istringstream iss(spec);
    std::string item;
    while (std::getline(iss, item, '|')) {
        if (!item.empty()) {
            out.push_back(item);
        }
    }
    return out;
}

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --mode <listen|loopback|self-test> (default: listen)\n"
              << "  --kws-model-dir <dir>     (required, sherpa-onnx KWS dir)\n"
              << "  --kws-keywords <file>     (optional keywords.txt path)\n"
              << "  --tts-model-dir <dir>     (required for loopback / self-test)\n"
              << "  --device <alsa>           (default: hw:CARD=rockchipes8388,DEV=0)\n"
              << "  --tts-gain <float>        (default: 0.70)\n"
              << "  --kws-gain <float>        (default: 2.5)\n"
              << "  --kws-threshold <float>   (default: 0.05)\n"
              << "  --kws-score <float>       (default: 3.5)\n"
              << "  --kws-threads <N>         (default: 2)\n"
              << "  --tts-threads <N>         (default: 4)\n"
              << "  --tail-hold-ms <ms>       (default: 300)\n"
              << "  --duration-sec <S>        (listen mode duration, default: 10)\n"
              << "  --phrases <p1|p2|...>     (default: 你好露玛|关闭台灯|恢复伴读)\n"
              << "  --min-recall <N>          (loopback pass threshold, default: all phrases)\n";
}

bool waitForSpokenCount(luma::execution::AsyncTtsSpeaker& speaker,
                        uint64_t target_spoken,
                        int64_t timeout_ms) {
    const auto t0 = luma::core::steadyNowMs();
    while (g_stop == 0) {
        const auto s = speaker.stats();
        if (s.spoken_count >= target_spoken && !speaker.isSpeaking()) {
            return true;
        }
        if (s.synth_errors + s.audio_errors > 0 && !speaker.isSpeaking()) {
            return false;
        }
        if (luma::core::steadyNowMs() - t0 > timeout_ms) {
            return false;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    bool silent_night = false;
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv, &silent_night);
        ng_rc != 0) {
        return ng_rc;
    }
    std::string mode = "listen";
    std::string kws_model_dir;
    std::string kws_keywords;
    std::string tts_model_dir;
    std::string device = "hw:CARD=rockchipes8388,DEV=0";
    float tts_gain = 0.70f;
    float kws_gain = 2.5f;
    float kws_threshold = 0.05f;
    float kws_score = 3.5f;
    int32_t kws_threads = 2;
    int32_t tts_threads = 4;
    int64_t tail_hold_ms = 300;
    int duration_sec = 10;
    std::string phrases_spec = "你好露玛|关闭台灯|恢复伴读";
    int min_recall = -1;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--mode") mode = needVal("--mode");
        else if (arg == "--kws-model-dir") kws_model_dir = needVal("--kws-model-dir");
        else if (arg == "--kws-keywords") kws_keywords = needVal("--kws-keywords");
        else if (arg == "--tts-model-dir") tts_model_dir = needVal("--tts-model-dir");
        else if (arg == "--device") device = needVal("--device");
        else if (arg == "--tts-gain") tts_gain = std::stof(needVal("--tts-gain"));
        else if (arg == "--kws-gain") kws_gain = std::stof(needVal("--kws-gain"));
        else if (arg == "--kws-threshold") kws_threshold = std::stof(needVal("--kws-threshold"));
        else if (arg == "--kws-score") kws_score = std::stof(needVal("--kws-score"));
        else if (arg == "--kws-threads") kws_threads = std::stoi(needVal("--kws-threads"));
        else if (arg == "--tts-threads") tts_threads = std::stoi(needVal("--tts-threads"));
        else if (arg == "--tail-hold-ms") tail_hold_ms = std::stoll(needVal("--tail-hold-ms"));
        else if (arg == "--duration-sec") duration_sec = std::stoi(needVal("--duration-sec"));
        else if (arg == "--phrases") phrases_spec = needVal("--phrases");
        else if (arg == "--min-recall") min_recall = std::stoi(needVal("--min-recall"));
        else if (arg == "--sim-silent") silent_night = true;
        else if (arg == "--help" || arg == "-h") {
            printUsage(argv[0]);
            return 0;
        } else {
            std::cerr << "Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (kws_model_dir.empty()) {
        std::cerr << "[FAIL] --kws-model-dir is required\n";
        printUsage(argv[0]);
        return 2;
    }

    std::signal(SIGINT, onSigInt);

#ifndef LUMA_HAS_SHERPA_ONNX
    (void)kws_keywords;
    (void)tts_model_dir;
    (void)device;
    (void)tts_gain;
    (void)kws_gain;
    (void)kws_threshold;
    (void)kws_score;
    (void)kws_threads;
    (void)tts_threads;
    (void)tail_hold_ms;
    (void)duration_sec;
    (void)phrases_spec;
    (void)min_recall;
    std::cerr << "[FAIL] Built without LUMA_ENABLE_SHERPA_ONNX=ON\n";
    return 1;
#else
    auto kws_engine = std::make_shared<luma::perception::SherpaKwsEngine>();
    luma::perception::SherpaKwsConfig kcfg{};
    kcfg.model_dir = kws_model_dir;
    kcfg.keywords_file = kws_keywords;
    kcfg.num_threads = kws_threads;
    kcfg.keywords_score = kws_score;
    kcfg.keywords_threshold = kws_threshold;
    const auto kws_t0 = luma::core::steadyNowMs();
    if (const auto st = kws_engine->init(kcfg); !st.ok()) {
        std::cerr << "[FAIL] SherpaKwsEngine::init: " << st.message << "\n";
        return 1;
    }
    std::cout << "[INIT] SherpaKwsEngine loaded in " << (luma::core::steadyNowMs() - kws_t0)
              << "ms (thresh=" << kws_threshold << " score=" << kws_score
              << " gain=" << kws_gain << ")\n";

    auto cap_dev = std::make_shared<luma::hal::AlsaAudioDevice>();
    luma::perception::AudioFrontEndConfig fe_cfg{};
    fe_cfg.audio_cfg.device_name = device;
    fe_cfg.input_gain = kws_gain;
    fe_cfg.enable_half_duplex_gate = true;

    luma::perception::AudioFrontEnd frontend(cap_dev, kws_engine, fe_cfg);

    std::mutex ev_mu;
    std::vector<luma::perception::AudioEvent> events;
    auto onAudioEvent = [&](const luma::perception::AudioEvent& ev) {
        std::cout << "[KWS] t=" << ev.timestamp_ms << " keyword=" << ev.keyword
                  << " cmd=" << luma::perception::audioCommandKindName(ev.command_kind)
                  << " rms=" << std::fixed << std::setprecision(1) << ev.rms_dbfs << "dBFS\n";
        std::lock_guard<std::mutex> lock(ev_mu);
        events.push_back(ev);
    };

    if (mode == "listen") {
        if (const auto st = frontend.start(onAudioEvent); !st.ok()) {
            std::cerr << "[FAIL] AudioFrontEnd::start: " << st.message << "\n";
            return 1;
        }
        std::cout << "[LISTEN] Capturing for " << duration_sec << "s on " << device << "...\n";
        const auto start_ms = luma::core::steadyNowMs();
        while (g_stop == 0 &&
               (luma::core::steadyNowMs() - start_ms) < static_cast<int64_t>(duration_sec) * 1000) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            const auto st = frontend.stats();
            std::cout << "[RMS] frames=" << st.frames_captured
                      << " discarded=" << st.frames_discarded_startup
                      << " chunks=" << st.kws_chunks_fed
                      << " triggers=" << st.kws_triggers
                      << " xruns=" << st.xrun_recoveries
                      << " rms=" << std::fixed << std::setprecision(1) << st.last_rms_dbfs
                      << "dBFS\n";
        }
        frontend.stop();
        const auto s = frontend.stats();
        std::cout << "[SUMMARY] mode=listen frames=" << s.frames_captured
                  << " gated=" << s.frames_gated_half_duplex
                  << " triggers=" << s.kws_triggers
                  << " xruns=" << s.xrun_recoveries
                  << " rms=" << std::fixed << std::setprecision(1) << s.last_rms_dbfs << "dBFS\n";
        return 0;
    }

    if (tts_model_dir.empty()) {
        std::cerr << "[FAIL] --tts-model-dir is required for mode=" << mode << "\n";
        return 2;
    }

    auto tts_engine = std::make_shared<luma::execution::SherpaTtsEngine>();
    luma::execution::SherpaTtsConfig scfg{};
    scfg.model_dir = tts_model_dir;
    scfg.num_threads = tts_threads;
    const auto tts_t0 = luma::core::steadyNowMs();
    if (const auto st = tts_engine->init(scfg); !st.ok()) {
        std::cerr << "[FAIL] SherpaTtsEngine::init: " << st.message << "\n";
        return 1;
    }
    std::cout << "[INIT] SherpaTtsEngine loaded in " << (luma::core::steadyNowMs() - tts_t0)
              << "ms\n";

    auto play_dev = std::make_shared<luma::hal::AlsaAudioDevice>();
    luma::execution::AsyncTtsConfig tcfg{};
    tcfg.audio_cfg.device_name = device;
    tcfg.gain = tts_gain;
    tcfg.speaking_tail_hold_ms = tail_hold_ms;
    tcfg.close_when_idle = false;  // Keep full-duplex playback open for repeated probing

    luma::execution::AsyncTtsSpeaker speaker(tts_engine, play_dev, tcfg);
    if (const auto st = speaker.start(); !st.ok()) {
        std::cerr << "[FAIL] AsyncTtsSpeaker::start: " << st.message << "\n";
        return 1;
    }

    std::atomic<bool> gate_enabled{false};
    (void)frontend.setMuteGate([&](luma::core::SteadyMs now_ms) {
        return gate_enabled.load(std::memory_order_acquire) &&
               speaker.isSpeakingOrCooling(now_ms);
    });

    if (const auto st = frontend.start(onAudioEvent); !st.ok()) {
        std::cerr << "[FAIL] AudioFrontEnd::start: " << st.message << "\n";
        speaker.stop();
        return 1;
    }

    // Allow ES8388 startup discard window to finish before speaking.
    std::this_thread::sleep_for(std::chrono::milliseconds(450));

    if (mode == "loopback") {
        const auto phrases = splitPhrases(phrases_spec);
        if (phrases.empty()) {
            std::cerr << "[FAIL] No phrases specified\n";
            frontend.stop();
            speaker.stop();
            return 2;
        }
        const int target_recall = (min_recall >= 0) ? min_recall : static_cast<int>(phrases.size());
        int detected = 0;

        for (std::size_t i = 0; i < phrases.size() && g_stop == 0; ++i) {
            std::size_t ev_before = 0;
            {
                std::lock_guard<std::mutex> lock(ev_mu);
                ev_before = events.size();
            }
            frontend.resetPeakRms();

            const auto t_speak0 = luma::core::steadyNowMs();
            const uint64_t expected_spoken = speaker.stats().spoken_count + 1;
            if (!speaker.enqueue(phrases[i], false).ok()) {
                std::cerr << "[FAIL] enqueue phrase: " << phrases[i] << "\n";
                break;
            }
            (void)waitForSpokenCount(speaker, expected_spoken, 15000);
            std::this_thread::sleep_for(std::chrono::milliseconds(600));

            std::vector<luma::perception::AudioEvent> matched;
            {
                std::lock_guard<std::mutex> lock(ev_mu);
                for (std::size_t k = ev_before; k < events.size(); ++k) {
                    matched.push_back(events[k]);
                }
            }

            const bool hit = !matched.empty();
            if (hit) {
                ++detected;
            }
            const auto fe_stats = frontend.stats();
            std::cout << "[LOOPBACK " << (i + 1) << "/" << phrases.size() << "] phrase=\""
                      << phrases[i] << "\" hit=" << (hit ? "YES" : "NO");
            if (hit) {
                std::cout << " detected=\"" << matched[0].keyword << "\" cmd="
                          << luma::perception::audioCommandKindName(matched[0].command_kind)
                          << " latency_from_enqueue_ms="
                          << (matched[0].timestamp_ms - t_speak0);
            }
            std::cout << " peak_rms=" << std::fixed << std::setprecision(1)
                      << fe_stats.peak_rms_dbfs << "dBFS\n";
            std::this_thread::sleep_for(std::chrono::milliseconds(700));
        }

        const auto sp_stats = speaker.stats();
        frontend.stop();
        speaker.stop();
        const auto fs = frontend.stats();
        std::cout << "[SUMMARY] mode=loopback recall=" << detected << "/" << phrases.size()
                  << " target=" << target_recall << " triggers=" << fs.kws_triggers
                  << " spoken=" << sp_stats.spoken_count << " audio_err=" << sp_stats.audio_errors
                  << " xruns=" << fs.xrun_recoveries << "\n";
        return (detected >= target_recall && fs.xrun_recoveries == 0 && sp_stats.audio_errors == 0)
                   ? 0
                   : 1;
    }

    if (mode == "self-test") {
        const std::string self_utterance =
            "你好露玛，我已经帮你把伴读灯调亮一点，需要结束时请说关闭台灯";

        // Phase A: Gate OFF (control - demonstrate physical self-excitation hazard)
        gate_enabled.store(false, std::memory_order_release);
        std::size_t ev_a0 = 0;
        {
            std::lock_guard<std::mutex> lock(ev_mu);
            ev_a0 = events.size();
        }
        uint64_t next_spoken = speaker.stats().spoken_count + 1;
        (void)speaker.enqueue(self_utterance, false);
        const bool ok_a = waitForSpokenCount(speaker, next_spoken, 20000);
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        std::size_t ev_a1 = 0;
        {
            std::lock_guard<std::mutex> lock(ev_mu);
            ev_a1 = events.size();
        }
        const std::size_t control_triggers = ev_a1 - ev_a0;
        std::cout << "[PHASE-A Control Gate=OFF] spoken_ok=" << (ok_a ? 1 : 0)
                  << " self_triggers=" << control_triggers << "\n";

        std::this_thread::sleep_for(std::chrono::milliseconds(1400));

        // Phase B: Gate ON (treatment - half-duplex mute + tail cooldown)
        gate_enabled.store(true, std::memory_order_release);
        const auto stats_b0 = frontend.stats();
        std::size_t ev_b0 = 0;
        {
            std::lock_guard<std::mutex> lock(ev_mu);
            ev_b0 = events.size();
        }
        next_spoken = speaker.stats().spoken_count + 1;
        (void)speaker.enqueue(self_utterance, false);
        const bool ok_b = waitForSpokenCount(speaker, next_spoken, 20000);
        std::this_thread::sleep_for(std::chrono::milliseconds(tail_hold_ms + 300));
        const bool gate_released_naturally = !frontend.isMutedByGate();
        std::size_t ev_b1 = 0;
        {
            std::lock_guard<std::mutex> lock(ev_mu);
            ev_b1 = events.size();
        }
        const auto stats_b1 = frontend.stats();
        const std::size_t gated_triggers = ev_b1 - ev_b0;
        const uint64_t gated_frames =
            stats_b1.frames_gated_half_duplex - stats_b0.frames_gated_half_duplex;
        std::cout << "[PHASE-B HalfDuplex Gate=ON] spoken_ok=" << (ok_b ? 1 : 0)
                  << " self_triggers=" << gated_triggers << " gated_frames=" << gated_frames
                  << " gate_transitions=" << (stats_b1.gate_transitions - stats_b0.gate_transitions)
                  << " gate_released=" << (gate_released_naturally ? 1 : 0)
                  << " xruns=" << (stats_b1.xrun_recoveries - stats_b0.xrun_recoveries) << "\n";

        // Phase C: Post-cooldown recovery (external utterance simulation with gate bypassed)
        gate_enabled.store(false, std::memory_order_release);
        std::size_t ev_c0 = 0;
        {
            std::lock_guard<std::mutex> lock(ev_mu);
            ev_c0 = events.size();
        }
        next_spoken = speaker.stats().spoken_count + 1;
        (void)speaker.enqueue("你好露玛", false);
        const bool ok_c = waitForSpokenCount(speaker, next_spoken, 15000);
        std::this_thread::sleep_for(std::chrono::milliseconds(600));
        std::size_t ev_c1 = 0;
        {
            std::lock_guard<std::mutex> lock(ev_mu);
            ev_c1 = events.size();
        }
        const std::size_t recovery_triggers = ev_c1 - ev_c0;
        std::cout << "[PHASE-C PostCooldown] spoken_ok=" << (ok_c ? 1 : 0)
                  << " recovery_triggers=" << recovery_triggers << "\n";

        frontend.stop();
        speaker.stop();
        const auto final_fe = frontend.stats();
        const bool pass = ok_a && ok_b && ok_c && (gated_triggers == 0) && (gated_frames > 0) &&
                          gate_released_naturally && (recovery_triggers >= 1) &&
                          (final_fe.xrun_recoveries == 0);
        std::cout << "[SUMMARY] mode=self-test pass=" << (pass ? 1 : 0)
                  << " phase_a_triggers=" << control_triggers
                  << " phase_b_triggers=" << gated_triggers
                  << " phase_c_triggers=" << recovery_triggers
                  << " total_xruns=" << final_fe.xrun_recoveries << "\n";
        return pass ? 0 : 1;
    }

    std::cerr << "[FAIL] Unknown --mode: " << mode << "\n";
    frontend.stop();
    speaker.stop();
    return 2;
#endif
}
