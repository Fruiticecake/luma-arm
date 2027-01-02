#include "luma/core/types.hpp"
#include "luma/execution/tts_engine.hpp"
#include "luma/hal/audio_device.hpp"
#include "luma/safety/night_guard.hpp"

#ifdef LUMA_HAS_SHERPA_ONNX
#include "luma/execution/sherpa_tts_engine.hpp"
#endif

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

namespace {

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --model-dir <dir>   (optional sherpa-onnx TTS dir; omit to use ToneFallback)\n"
              << "  --text <utf8>       (default: 你好，我是 Luma，我帮你把伴读灯调亮一点)\n"
              << "  --device <alsa>     (default: hw:CARD=rockchipes8388,DEV=0)\n"
              << "  --gain <float>      (default: 0.55)\n"
              << "  --speed <float>     (default: 1.0)\n"
              << "  --threads <N>       (default: 4)\n"
              << "  --sid <N>           (default: 0)\n"
              << "  --no-i2c-fix        (disable ES8388 0x17=0x18 calibration)\n";
}

}  // namespace

int main(int argc, char** argv) {
    bool silent_night = false;
    if (const int ng_rc = luma::safety::NightGuard::enforceCliEntry(argc, argv, &silent_night);
        ng_rc != 0) {
        return ng_rc;
    }
    std::string model_dir;
    std::string text = "你好，我是 Luma，我帮你把伴读灯调亮一点";
    std::string device = "hw:CARD=rockchipes8388,DEV=0";
    float gain = 0.55f;
    float speed = 1.0f;
    int32_t threads = 4;
    int32_t sid = 0;
    bool i2c_fix = true;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto needVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--model-dir") model_dir = needVal("--model-dir");
        else if (arg == "--text") text = needVal("--text");
        else if (arg == "--device") device = needVal("--device");
        else if (arg == "--gain") gain = std::stof(needVal("--gain"));
        else if (arg == "--speed") speed = std::stof(needVal("--speed"));
        else if (arg == "--threads") threads = std::stoi(needVal("--threads"));
        else if (arg == "--sid") sid = std::stoi(needVal("--sid"));
        else if (arg == "--no-i2c-fix") i2c_fix = false;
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

    std::shared_ptr<luma::execution::ITtsEngine> engine;
    if (!model_dir.empty()) {
#ifdef LUMA_HAS_SHERPA_ONNX
        auto sherpa = std::make_shared<luma::execution::SherpaTtsEngine>();
        luma::execution::SherpaTtsConfig scfg{};
        scfg.model_dir = model_dir;
        scfg.num_threads = threads;
        scfg.speaker_id = sid;
        scfg.speed = speed;
        const auto t0 = luma::core::steadyNowMs();
        const auto st = sherpa->init(scfg);
        const auto load_ms = luma::core::steadyNowMs() - t0;
        if (!st.ok()) {
            std::cerr << "[FAIL] SherpaTtsEngine::init: " << st.message << "\n";
            return 1;
        }
        std::cout << "[INIT] SherpaTtsEngine loaded in " << load_ms
                  << "ms (model_sr=" << sherpa->sampleRateHz() << "Hz)\n";
        engine = sherpa;
#else
        (void)speed;
        (void)threads;
        (void)sid;
        std::cerr << "[FAIL] Built without LUMA_ENABLE_SHERPA_ONNX=ON\n";
        return 1;
#endif
    } else {
        engine = std::make_shared<luma::execution::ToneFallbackTtsEngine>(16000);
        std::cout << "[INIT] Using ToneFallbackTtsEngine (no --model-dir)\n";
    }

    std::shared_ptr<luma::hal::IAudioDevice> audio_dev;
    std::shared_ptr<luma::hal::AlsaAudioDevice> alsa_dev;
    if (silent_night || luma::safety::NightGuard::isActive()) {
        std::cout << "[NIGHT-GUARD] Silent mode active: routing luma_tts_probe to MockAudioDevice\n";
        audio_dev = std::make_shared<luma::hal::MockAudioDevice>(2);
        i2c_fix = false;
    } else {
        alsa_dev = std::make_shared<luma::hal::AlsaAudioDevice>();
        audio_dev = alsa_dev;
    }
    luma::execution::AsyncTtsConfig tcfg{};
    tcfg.audio_cfg.device_name = device;
    tcfg.audio_cfg.enable_es8388_i2c_fix = i2c_fix;
    tcfg.gain = gain;
    tcfg.close_when_idle = true;

    luma::execution::AsyncTtsSpeaker speaker(engine, audio_dev, tcfg);
    if (const auto st = speaker.start(); !st.ok()) {
        std::cerr << "[FAIL] AsyncTtsSpeaker::start: " << st.message << "\n";
        return 1;
    }

    const auto t_enq0 = luma::core::steadyNowMs();
    if (const auto st = speaker.enqueue(text, false); !st.ok()) {
        std::cerr << "[FAIL] enqueue: " << st.message << "\n";
        return 1;
    }
    const auto enq_ms = luma::core::steadyNowMs() - t_enq0;
    std::cout << "[ENQUEUE] returned in " << enq_ms << "ms (non-blocking)\n";

    // 等待异步合成并播报完成
    const auto wait_start = luma::core::steadyNowMs();
    while (true) {
        const auto s = speaker.stats();
        if (s.spoken_count + s.synth_errors + s.audio_errors >= 1 && !speaker.isSpeaking()) {
            break;
        }
        if (luma::core::steadyNowMs() - wait_start > 30000) {
            std::cerr << "[FAIL] Timeout waiting for TTS playback\n";
            speaker.stop();
            return 1;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }

    const auto s = speaker.stats();
    const double rtf = (s.last_audio_duration_ms > 0)
                           ? (static_cast<double>(s.last_synth_ms) /
                              static_cast<double>(s.last_audio_duration_ms))
                           : 0.0;
    std::cout << "[STATS] spoken=" << s.spoken_count << " synth_err=" << s.synth_errors
              << " audio_err=" << s.audio_errors << " synth_ms=" << s.last_synth_ms
              << " audio_ms=" << s.last_audio_duration_ms << " rtf=" << rtf
              << " i2c_fix_count=" << (alsa_dev ? alsa_dev->i2cFixCount() : 0ULL) << "\n";

    speaker.stop();
    return (s.spoken_count == 1 && s.audio_errors == 0 && s.synth_errors == 0) ? 0 : 1;
}
