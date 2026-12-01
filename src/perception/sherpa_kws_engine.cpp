#include "luma/perception/sherpa_kws_engine.hpp"

#include <sherpa-onnx/c-api/c-api.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

namespace luma::perception {

namespace fs = std::filesystem;

namespace {

bool endsWith(const std::string& s, const std::string& suffix) noexcept {
    return s.size() >= suffix.size() &&
           s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

std::string findOnnxByPrefix(const fs::path& dir,
                             const std::string& keyword,
                             bool prefer_int8) {
    std::string preferred;
    std::string fallback;
    for (const auto& entry : fs::directory_iterator(dir)) {
        if (!entry.is_regular_file()) {
            continue;
        }
        const std::string name = entry.path().filename().string();
        if (!endsWith(name, ".onnx")) {
            continue;
        }
        if (name.find(keyword) == std::string::npos) {
            continue;
        }
        const bool is_int8 = (name.find(".int8.onnx") != std::string::npos);
        if (is_int8 == prefer_int8) {
            preferred = entry.path().string();
            break;
        }
        if (fallback.empty()) {
            fallback = entry.path().string();
        }
    }
    return !preferred.empty() ? preferred : fallback;
}

}  // namespace

struct SherpaKwsEngine::Impl {
    const SherpaOnnxKeywordSpotter* spotter = nullptr;
    const SherpaOnnxOnlineStream* stream = nullptr;
};

SherpaKwsEngine::~SherpaKwsEngine() {
    release();
}

void SherpaKwsEngine::release() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    if (impl_ != nullptr) {
        if (impl_->stream != nullptr) {
            SherpaOnnxDestroyOnlineStream(impl_->stream);
            impl_->stream = nullptr;
        }
        if (impl_->spotter != nullptr) {
            SherpaOnnxDestroyKeywordSpotter(impl_->spotter);
            impl_->spotter = nullptr;
        }
        delete impl_;
        impl_ = nullptr;
    }
}

core::Status SherpaKwsEngine::init(const SherpaKwsConfig& cfg) {
    if (cfg.model_dir.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "KWS model_dir is empty");
    }

    const fs::path dir(cfg.model_dir);
    if (!fs::exists(dir) || !fs::is_directory(dir)) {
        return core::Status::Error(core::ErrorCode::kNotFound,
                                   "KWS model_dir not found: " + cfg.model_dir);
    }

    const std::string encoder_path = findOnnxByPrefix(dir, "encoder", true);
    const std::string decoder_path = findOnnxByPrefix(dir, "decoder", false);
    const std::string joiner_path = findOnnxByPrefix(dir, "joiner", true);
    const fs::path tokens_p = dir / "tokens.txt";
    if (encoder_path.empty() || decoder_path.empty() || joiner_path.empty() ||
        !fs::exists(tokens_p)) {
        return core::Status::Error(
            core::ErrorCode::kNotFound,
            "Missing encoder/decoder/joiner .onnx or tokens.txt in " + cfg.model_dir);
    }

    std::string keywords_file_path;
    if (cfg.keywords_buf.empty()) {
        if (!cfg.keywords_file.empty()) {
            keywords_file_path = cfg.keywords_file;
        } else if (fs::exists(dir / "keywords.txt")) {
            keywords_file_path = (dir / "keywords.txt").string();
        } else if (fs::exists(dir / "test_wavs" / "test_keywords.txt")) {
            keywords_file_path = (dir / "test_wavs" / "test_keywords.txt").string();
        }
        if (keywords_file_path.empty() || !fs::exists(keywords_file_path)) {
            return core::Status::Error(core::ErrorCode::kNotFound,
                                       "KWS keywords file not found: " + keywords_file_path);
        }
    }

    release();

    const std::string tokens_path = tokens_p.string();
    SherpaOnnxKeywordSpotterConfig config;
    std::memset(&config, 0, sizeof(config));
    config.feat_config.sample_rate =
        static_cast<int32_t>(cfg.sample_rate_hz > 0 ? cfg.sample_rate_hz : 16000);
    config.feat_config.feature_dim = cfg.feature_dim > 0 ? cfg.feature_dim : 80;

    config.model_config.transducer.encoder = encoder_path.c_str();
    config.model_config.transducer.decoder = decoder_path.c_str();
    config.model_config.transducer.joiner = joiner_path.c_str();
    config.model_config.tokens = tokens_path.c_str();
    config.model_config.num_threads = cfg.num_threads > 0 ? cfg.num_threads : 2;
    config.model_config.provider = "cpu";
    config.model_config.debug = cfg.debug ? 1 : 0;

    config.max_active_paths = cfg.max_active_paths > 0 ? cfg.max_active_paths : 4;
    config.num_trailing_blanks = cfg.num_trailing_blanks >= 0 ? cfg.num_trailing_blanks : 1;
    config.keywords_score = cfg.keywords_score;
    config.keywords_threshold = cfg.keywords_threshold;

    if (!cfg.keywords_buf.empty()) {
        config.keywords_buf = cfg.keywords_buf.c_str();
        config.keywords_buf_size = static_cast<int32_t>(cfg.keywords_buf.size());
    } else {
        config.keywords_file = keywords_file_path.c_str();
    }

    const SherpaOnnxKeywordSpotter* spotter = SherpaOnnxCreateKeywordSpotter(&config);
    if (spotter == nullptr) {
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "SherpaOnnxCreateKeywordSpotter failed for " + cfg.model_dir);
    }

    const SherpaOnnxOnlineStream* stream = SherpaOnnxCreateKeywordStream(spotter);
    if (stream == nullptr) {
        SherpaOnnxDestroyKeywordSpotter(spotter);
        return core::Status::Error(core::ErrorCode::kHardwareFault,
                                   "SherpaOnnxCreateKeywordStream failed");
    }

    std::lock_guard<std::mutex> lock(mu_);
    impl_ = new Impl();
    impl_->spotter = spotter;
    impl_->stream = stream;
    cfg_ = cfg;
    if (cfg_.sample_rate_hz == 0) {
        cfg_.sample_rate_hz = 16000;
    }
    if (cfg_.keywords_file.empty()) {
        cfg_.keywords_file = keywords_file_path;
    }
    return core::Status::Ok();
}

bool SherpaKwsEngine::isReady() const noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    return impl_ != nullptr && impl_->spotter != nullptr && impl_->stream != nullptr;
}

bool SherpaKwsEngine::feedAudio(const float* samples,
                                std::size_t num_samples,
                                std::string& out_keyword,
                                float& out_score) {
    out_keyword.clear();
    out_score = 0.0f;
    if (samples == nullptr || num_samples == 0) {
        return false;
    }

    std::lock_guard<std::mutex> lock(mu_);
    if (impl_ == nullptr || impl_->spotter == nullptr || impl_->stream == nullptr) {
        return false;
    }

    SherpaOnnxOnlineStreamAcceptWaveform(impl_->stream, static_cast<int32_t>(cfg_.sample_rate_hz),
                                         samples, static_cast<int32_t>(num_samples));

    bool triggered = false;
    while (SherpaOnnxIsKeywordStreamReady(impl_->spotter, impl_->stream) != 0) {
        SherpaOnnxDecodeKeywordStream(impl_->spotter, impl_->stream);
        const SherpaOnnxKeywordResult* res =
            SherpaOnnxGetKeywordResult(impl_->spotter, impl_->stream);
        if (res != nullptr) {
            if (res->keyword != nullptr && res->keyword[0] != '\0') {
                out_keyword = res->keyword;
                out_score = 1.0f;
                triggered = true;
                SherpaOnnxResetKeywordStream(impl_->spotter, impl_->stream);
                SherpaOnnxDestroyKeywordResult(res);
                break;
            }
            SherpaOnnxDestroyKeywordResult(res);
        }
    }
    return triggered;
}

void SherpaKwsEngine::reset() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    if (impl_ == nullptr || impl_->spotter == nullptr) {
        return;
    }
    if (impl_->stream != nullptr) {
        SherpaOnnxDestroyOnlineStream(impl_->stream);
        impl_->stream = nullptr;
    }
    impl_->stream = SherpaOnnxCreateKeywordStream(impl_->spotter);
}

}  // namespace luma::perception
