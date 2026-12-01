#pragma once

#include <cstdint>
#include <string>

#include "luma/core/types.hpp"
#include "luma/execution/tts_engine.hpp"

namespace luma::execution {

struct SherpaTtsConfig {
    std::string model_dir;
    int32_t num_threads = 4;
    int32_t speaker_id = 0;
    float speed = 1.0f;
    float noise_scale = 0.667f;
    float noise_scale_w = 0.8f;
    float length_scale = 1.0f;
    bool debug = false;
};

#ifdef LUMA_HAS_SHERPA_ONNX
/**
 * @brief Offline Chinese/English VITS TTS backend powered by sherpa-onnx C API.
 */
class SherpaTtsEngine final : public ITtsEngine {
public:
    SherpaTtsEngine() = default;
    ~SherpaTtsEngine() override;

    SherpaTtsEngine(const SherpaTtsEngine&) = delete;
    SherpaTtsEngine& operator=(const SherpaTtsEngine&) = delete;

    core::Status init(const SherpaTtsConfig& cfg);
    void release() noexcept;

    core::Status synthesize(const std::string& text, SynthesizedAudio& out_audio) override;
    bool isReady() const noexcept override;
    int32_t sampleRateHz() const noexcept { return sample_rate_hz_; }

private:
    struct Impl;
    Impl* impl_ = nullptr;
    SherpaTtsConfig cfg_{};
    int32_t sample_rate_hz_ = 0;
};
#endif

}  // namespace luma::execution
