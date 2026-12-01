#include "luma/execution/sherpa_tts_engine.hpp"

#include <sherpa-onnx/c-api/c-api.h>

#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace luma::execution {

namespace fs = std::filesystem;

struct SherpaTtsEngine::Impl {
    const SherpaOnnxOfflineTts* tts = nullptr;
};

SherpaTtsEngine::~SherpaTtsEngine() {
    release();
}

void SherpaTtsEngine::release() noexcept {
    if (impl_ != nullptr) {
        if (impl_->tts != nullptr) {
            SherpaOnnxDestroyOfflineTts(impl_->tts);
            impl_->tts = nullptr;
        }
        delete impl_;
        impl_ = nullptr;
    }
    sample_rate_hz_ = 0;
}

core::Status SherpaTtsEngine::init(const SherpaTtsConfig& cfg) {
    if (cfg.model_dir.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "model_dir is empty");
    }

    const fs::path dir(cfg.model_dir);
    if (!fs::exists(dir) || !fs::is_directory(dir)) {
        return core::Status::Error(core::ErrorCode::kNotFound,
                                   "TTS model_dir not found: " + cfg.model_dir);
    }

    std::string model_path;
    if (fs::exists(dir / "model.onnx")) {
        model_path = (dir / "model.onnx").string();
    } else {
        for (const auto& entry : fs::directory_iterator(dir)) {
            if (entry.is_regular_file() && entry.path().extension() == ".onnx") {
                model_path = entry.path().string();
                break;
            }
        }
    }
    const fs::path lexicon_p = dir / "lexicon.txt";
    const fs::path tokens_p = dir / "tokens.txt";
    if (model_path.empty() || !fs::exists(lexicon_p) || !fs::exists(tokens_p)) {
        return core::Status::Error(core::ErrorCode::kNotFound,
                                   "Missing model.onnx / lexicon.txt / tokens.txt in " +
                                       cfg.model_dir);
    }

    const std::string lexicon_path = lexicon_p.string();
    const std::string tokens_path = tokens_p.string();
    std::string dict_dir;
    if (fs::exists(dir / "dict") && fs::is_directory(dir / "dict")) {
        dict_dir = (dir / "dict").string();
    }

    std::string rule_fsts;
    for (const char* fst_name : {"phone.fst", "date.fst", "number.fst"}) {
        const fs::path p = dir / fst_name;
        if (fs::exists(p)) {
            if (!rule_fsts.empty()) {
                rule_fsts.push_back(',');
            }
            rule_fsts += p.string();
        }
    }

    release();

    SherpaOnnxOfflineTtsConfig config;
    std::memset(&config, 0, sizeof(config));
    config.model.vits.model = model_path.c_str();
    config.model.vits.lexicon = lexicon_path.c_str();
    config.model.vits.tokens = tokens_path.c_str();
    config.model.vits.dict_dir = dict_dir.empty() ? "" : dict_dir.c_str();
    config.model.vits.noise_scale = cfg.noise_scale;
    config.model.vits.noise_scale_w = cfg.noise_scale_w;
    config.model.vits.length_scale = cfg.length_scale;
    config.model.num_threads = cfg.num_threads > 0 ? cfg.num_threads : 2;
    config.model.debug = cfg.debug ? 1 : 0;
    config.model.provider = "cpu";
    if (!rule_fsts.empty()) {
        config.rule_fsts = rule_fsts.c_str();
    }

    const SherpaOnnxOfflineTts* handle = SherpaOnnxCreateOfflineTts(&config);
    if (handle == nullptr) {
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "SherpaOnnxCreateOfflineTts failed for " + cfg.model_dir);
    }

    impl_ = new Impl();
    impl_->tts = handle;
    cfg_ = cfg;
    sample_rate_hz_ = SherpaOnnxOfflineTtsSampleRate(handle);
    return core::Status::Ok();
}

bool SherpaTtsEngine::isReady() const noexcept {
    return impl_ != nullptr && impl_->tts != nullptr && sample_rate_hz_ > 0;
}

core::Status SherpaTtsEngine::synthesize(const std::string& text, SynthesizedAudio& out_audio) {
    out_audio.sample_rate_hz = 0;
    out_audio.mono_samples.clear();

    if (!isReady()) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "SherpaTtsEngine not initialized");
    }
    if (text.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "empty tts text");
    }

    const std::string normalized_text = normalizeTtsTextForZhEn(text);

    SherpaOnnxGenerationConfig gen_cfg;
    std::memset(&gen_cfg, 0, sizeof(gen_cfg));
    gen_cfg.sid = cfg_.speaker_id;
    gen_cfg.speed = cfg_.speed;
    gen_cfg.silence_scale = 0.2f;

    const SherpaOnnxGeneratedAudio* audio = SherpaOnnxOfflineTtsGenerateWithConfig(
        impl_->tts, normalized_text.c_str(), &gen_cfg, nullptr, nullptr);
    if (audio == nullptr || audio->n <= 0 || audio->samples == nullptr) {
        if (audio != nullptr) {
            SherpaOnnxDestroyOfflineTtsGeneratedAudio(audio);
        }
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "SherpaOnnxOfflineTtsGenerate failed");
    }

    out_audio.sample_rate_hz = static_cast<uint32_t>(audio->sample_rate);
    out_audio.mono_samples.assign(audio->samples, audio->samples + audio->n);
    SherpaOnnxDestroyOfflineTtsGeneratedAudio(audio);
    return core::Status::Ok();
}

}  // namespace luma::execution
