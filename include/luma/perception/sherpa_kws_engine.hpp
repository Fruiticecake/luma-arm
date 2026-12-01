#pragma once

#include <cstdint>
#include <mutex>
#include <string>

#include "luma/core/types.hpp"
#include "luma/perception/kws_engine.hpp"

namespace luma::perception {

struct SherpaKwsConfig {
    std::string model_dir;
    std::string keywords_file;  // Optional override; defaults to <model_dir>/keywords.txt
    std::string keywords_buf;   // Optional inline keywords buffer (overrides keywords_file)
    uint32_t sample_rate_hz = 16000;
    int32_t feature_dim = 80;
    int32_t num_threads = 2;
    int32_t max_active_paths = 8;
    int32_t num_trailing_blanks = 1;
    float keywords_score = 3.5f;
    float keywords_threshold = 0.05f;
    bool debug = false;
};

/**
 * @brief Offline streaming keyword spotter powered by Sherpa-ONNX C API (Zipformer Transducer).
 */
class SherpaKwsEngine final : public IKwsEngine {
public:
    SherpaKwsEngine() = default;
    ~SherpaKwsEngine() override;

    SherpaKwsEngine(const SherpaKwsEngine&) = delete;
    SherpaKwsEngine& operator=(const SherpaKwsEngine&) = delete;

    core::Status init(const SherpaKwsConfig& cfg);
    void release() noexcept;

    bool isReady() const noexcept override;
    uint32_t sampleRateHz() const noexcept override { return cfg_.sample_rate_hz; }

    bool feedAudio(const float* samples,
                   std::size_t num_samples,
                   std::string& out_keyword,
                   float& out_score) override;

    void reset() noexcept override;

private:
    struct Impl;
    mutable std::mutex mu_;
    Impl* impl_ = nullptr;
    SherpaKwsConfig cfg_{};
};

}  // namespace luma::perception
