#include "luma/perception/aec_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <random>
#include <vector>

#include "test_framework.hpp"

namespace {

using luma::perception::EchoGuardAecEngine;
using luma::perception::EchoGuardConfig;
using luma::perception::kAecFrameSamples20ms;
using luma::perception::kAecSampleRateHz;

constexpr double kTwoPi = 6.28318530717958647692;

int16_t clampSample16(double val) noexcept {
    const double c = std::clamp(val, -32767.0, 32767.0);
    return static_cast<int16_t>(std::lround(c));
}

float computeRms(const int16_t* pcm, std::size_t n) noexcept {
    if (pcm == nullptr || n == 0U) {
        return 0.0f;
    }
    double acc = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double v = static_cast<double>(pcm[i]);
        acc += v * v;
    }
    return static_cast<float>(std::sqrt(acc / static_cast<double>(n)));
}

// Generates realistic syllable-modulated multi-harmonic far-end TTS speech (16kHz)
void synthesizeFarEndTtsFrame(uint32_t frame_idx, int16_t* out_320) noexcept {
    const double frame_sec = static_cast<double>(frame_idx) * 0.020;
    // Periodic sentence cadence: 2.2s speaking bursts + 0.3s inter-sentence pauses
    const double cycle_pos = std::fmod(frame_sec, 2.50);
    if (cycle_pos >= 2.20) {
        std::fill(out_320, out_320 + kAecFrameSamples20ms, int16_t{0});
        return;
    }

    // Syllable envelope (4.5 Hz syllable rate) + pitch intonation contour (165..225 Hz)
    const double syll_env = 0.35 + 0.65 * std::pow(0.5 * (1.0 + std::sin(kTwoPi * 4.5 * frame_sec)), 1.2);
    const double f0 = 185.0 + 32.0 * std::sin(kTwoPi * 0.9 * frame_sec);
    const uint64_t base_sample = static_cast<uint64_t>(frame_idx) * kAecFrameSamples20ms;

    for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
        const uint64_t s_idx = base_sample + i;
        const double t = static_cast<double>(s_idx) / static_cast<double>(kAecSampleRateHz);
        // Deterministic broadband consonant/aspiration component breaking pure-sine pitch aliasing
        const uint32_t hash = static_cast<uint32_t>(s_idx * 2654435761ULL);
        const double aspiration =
            (static_cast<double>(hash & 0xFFFFU) / 32768.0 - 1.0) * 0.16;
        const double raw =
            0.56 * std::sin(kTwoPi * f0 * t + 0.2) +
            0.22 * std::sin(kTwoPi * (2.0 * f0) * t + 0.9) +
            0.12 * std::sin(kTwoPi * (3.0 * f0) * t + 1.7) + aspiration;
        out_320[i] = clampSample16(8200.0 * syll_env * raw);
    }
}

// Synthesizes independent near-end human speech at distinct formant/pitch frequencies
void synthesizeNearEndHumanVoice(uint32_t frame_idx,
                                 double target_rms,
                                 int16_t* out_320) noexcept {
    // Pre-normalized 3-harmonic voiced template (unit RMS = 1.0)
    constexpr double w1 = 0.72;
    constexpr double w2 = 0.48;
    constexpr double w3 = 0.28;
    const double unit_rms = std::sqrt(0.5 * (w1 * w1 + w2 * w2 + w3 * w3));
    const double scale = target_rms / unit_rms;

    const uint64_t base_sample = static_cast<uint64_t>(frame_idx) * kAecFrameSamples20ms;
    for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
        const double t = static_cast<double>(base_sample + i) / static_cast<double>(kAecSampleRateHz);
        // Distinct human voice fundamental (~268 Hz + vibrato) uncorrelated with far-end TTS
        const double f_human = 268.0 + 14.0 * std::cos(kTwoPi * 5.2 * t);
        const double wave =
            w1 * std::sin(kTwoPi * f_human * t + 0.51) +
            w2 * std::sin(kTwoPi * (2.0 * f_human) * t + 1.42) +
            w3 * std::sin(kTwoPi * (3.0 * f_human) * t + 2.33);
        out_320[i] = clampSample16(scale * wave);
    }
}

// Realistic room acoustic echo simulator: arbitrary sample delay (e.g. 63.5ms = 1016 samples) +
// secondary reflection tap (108.25ms = 1732 samples) + mild speaker saturation + mic thermal noise
struct SimulatedRoomEchoChannel {
    std::vector<float> far_ring;
    std::size_t write_pos = 0;
    std::size_t delay1_samples = 1016U;  // 63.5 ms (intentionally non-multiple of 160!)
    std::size_t delay2_samples = 1732U;  // 108.25 ms room reflection
    float gain1 = 0.48f;
    float gain2 = 0.14f;
    std::mt19937 noise_rng{20270103U};
    std::normal_distribution<float> thermal_noise{0.0f, 18.0f};

    SimulatedRoomEchoChannel() : far_ring(8192U, 0.0f) {}

    void renderEchoFrame(const int16_t* far_320, int16_t* out_echo_320) noexcept {
        const std::size_t cap = far_ring.size();
        for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
            // Mild loudspeaker soft-clipping nonlinearity (~3% THD at high volume)
            const float x = static_cast<float>(far_320[i]) / 32768.0f;
            const float nonlin = std::tanh(1.12f * x) * (32768.0f / std::tanh(1.12f));
            far_ring[write_pos] = nonlin;

            const float tap1 = far_ring[(write_pos + cap - delay1_samples) % cap];
            const float tap2 = far_ring[(write_pos + cap - delay2_samples) % cap];
            const float mic = gain1 * tap1 + gain2 * tap2 + thermal_noise(noise_rng);
            out_echo_320[i] = clampSample16(static_cast<double>(mic));

            write_pos = (write_pos + 1U) % cap;
        }
    }
};

}  // namespace

// 1. 3-Minute (9,000 frames x 20ms = 180s) Continuous Single-Talk Echo Soak: STRICTLY 0 Self-Triggers!
LUMA_TEST(DTS01_ThreeMinute9000FrameSingleTalkZeroSelfTriggerSoak) {
    constexpr uint32_t kThreeMinFrames = 9000U;  // 9,000 * 20ms = 180,000 ms (3 minutes)
    constexpr float kVadTriggerRmsThreshold = 150.0f;

    EchoGuardAecEngine aec;
    SimulatedRoomEchoChannel room;

    int16_t far_frame[kAecFrameSamples20ms] = {};
    int16_t mic_echo[kAecFrameSamples20ms] = {};
    int16_t clean_out[kAecFrameSamples20ms] = {};

    uint64_t vad_false_triggers = 0U;
    uint64_t active_echo_frames = 0U;

    for (uint32_t frame = 0; frame < kThreeMinFrames; ++frame) {
        // Slowly drift room acoustic coupling (0.40 .. 0.56) over 3 minutes to test tracking stability
        room.gain1 =
            0.48f + 0.08f * static_cast<float>(std::sin(kTwoPi * static_cast<double>(frame) / 3000.0));
        room.gain2 = 0.28f * room.gain1;

        synthesizeFarEndTtsFrame(frame, far_frame);
        room.renderEchoFrame(far_frame, mic_echo);

        if (computeRms(mic_echo, kAecFrameSamples20ms) >= kVadTriggerRmsThreshold) {
            ++active_echo_frames;
        }

        aec.pushFarEndReference(far_frame, kAecFrameSamples20ms);
        LUMA_EXPECT_TRUE(aec.process20ms(mic_echo, clean_out, kAecFrameSamples20ms).ok());

        const float out_rms = computeRms(clean_out, kAecFrameSamples20ms);
        if (out_rms >= kVadTriggerRmsThreshold) {
            ++vad_false_triggers;
        }
    }

    const auto st = aec.stats();
    // Verify thousands of loud echo frames hit the mic, yet VAD/KWS false triggers == STRICTLY 0!
    LUMA_EXPECT_TRUE(active_echo_frames > 7000U);
    LUMA_EXPECT_EQ(vad_false_triggers, uint64_t{0});
    LUMA_EXPECT_EQ(st.double_talk_subframes, uint64_t{0});
    // Verify sample-accurate delay estimator locked right onto ~1016 samples (63.5ms) within +/- 4 samples!
    LUMA_EXPECT_TRUE(std::abs(static_cast<int64_t>(st.locked_delay_samples) - 1016) <= 4);
}

// 2. +6dB Near-End Human Speech Barge-In: < 80ms (<= 4 frames) DTD Opening & High Output SNR Preservation
LUMA_TEST(DTS02_Plus6dBDoubleTalkBreakthroughUnder80msWithHighSnr) {
    EchoGuardConfig cfg{};
    EchoGuardAecEngine aec(cfg);
    SimulatedRoomEchoChannel room;

    int16_t far_frame[kAecFrameSamples20ms] = {};
    int16_t echo_only[kAecFrameSamples20ms] = {};
    int16_t near_speech[kAecFrameSamples20ms] = {};
    int16_t mixed_mic[kAecFrameSamples20ms] = {};
    int16_t clean_out[kAecFrameSamples20ms] = {};

    // Warm up 40 frames (800ms) of continuous single-talk far-end playback echo
    for (uint32_t f = 0; f < 40U; ++f) {
        synthesizeFarEndTtsFrame(f, far_frame);
        room.renderEchoFrame(far_frame, echo_only);
        aec.pushFarEndReference(far_frame, kAecFrameSamples20ms);
        LUMA_EXPECT_TRUE(aec.process20ms(echo_only, clean_out, kAecFrameSamples20ms).ok());
        LUMA_EXPECT_TRUE(computeRms(clean_out, kAecFrameSamples20ms) == 0.0f);
    }

    // Inject +6 dB near-end human speech barge-in (linear amplitude ratio 10^(6/20) = 1.9953x over echo!)
    constexpr double kPlus6dBRatio = 1.995262315;
    int breakthrough_frames = -1;
    double total_speech_energy = 0.0;
    double total_error_energy = 0.0;

    for (uint32_t dt_idx = 0; dt_idx < 25U; ++dt_idx) {
        const uint32_t f = 40U + dt_idx;
        synthesizeFarEndTtsFrame(f, far_frame);
        room.renderEchoFrame(far_frame, echo_only);

        const float echo_rms = std::max(400.0f, computeRms(echo_only, kAecFrameSamples20ms));
        const double target_speech_rms = static_cast<double>(echo_rms) * kPlus6dBRatio;
        synthesizeNearEndHumanVoice(f, target_speech_rms, near_speech);

        for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
            mixed_mic[i] = clampSample16(static_cast<double>(echo_only[i]) +
                                         static_cast<double>(near_speech[i]));
        }

        aec.pushFarEndReference(far_frame, kAecFrameSamples20ms);
        LUMA_EXPECT_TRUE(aec.process20ms(mixed_mic, clean_out, kAecFrameSamples20ms).ok());

        const float out_rms = computeRms(clean_out, kAecFrameSamples20ms);
        if (breakthrough_frames < 0 && out_rms >= 0.50f * static_cast<float>(target_speech_rms)) {
            breakthrough_frames = static_cast<int>(dt_idx) + 1;  // 1-indexed frame count (20ms/frame)
        }

        // Once gate is open, accumulate output SNR against ground-truth clean near-end speech!
        if (breakthrough_frames > 0 && static_cast<int>(dt_idx) >= breakthrough_frames) {
            for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
                const double s = static_cast<double>(near_speech[i]);
                const double err = static_cast<double>(clean_out[i]) - s;
                total_speech_energy += s * s;
                total_error_energy += err * err;
            }
        }
    }

    // Acceptance Criterion: Double-talk opens strictly in < 80ms (<= 4 frames; typically 2 frames = 30-40ms!)
    LUMA_EXPECT_TRUE(breakthrough_frames >= 1 && breakthrough_frames <= 4);
    const int breakthrough_latency_ms = breakthrough_frames * 20;
    LUMA_EXPECT_TRUE(breakthrough_latency_ms <= 80);

    // Output SNR exceeds +12 dB (up from +6 dB raw input SNR thanks to 2-tap linear echo subtraction!)
    LUMA_EXPECT_TRUE(total_speech_energy > 0.0 && total_error_energy > 0.0);
    const double out_snr_db = 10.0 * std::log10(total_speech_energy / total_error_energy);
    LUMA_EXPECT_TRUE(out_snr_db >= 12.0);
}

// 3. Post-Double-Talk Clean Re-Suppression & Silence Bit-Exact Passthrough
LUMA_TEST(DTS03_PostBargeInReturnToZeroEchoAndSilenceBitExactPassthrough) {
    EchoGuardAecEngine aec;
    SimulatedRoomEchoChannel room;

    int16_t far_frame[kAecFrameSamples20ms] = {};
    int16_t echo_only[kAecFrameSamples20ms] = {};
    int16_t near_speech[kAecFrameSamples20ms] = {};
    int16_t mixed[kAecFrameSamples20ms] = {};
    int16_t clean_out[kAecFrameSamples20ms] = {};

    // Lock filter, trigger +6dB barge-in, then stop near-end speech and let double_talk_hold expire
    for (uint32_t f = 0; f < 25U; ++f) {
        synthesizeFarEndTtsFrame(f, far_frame);
        room.renderEchoFrame(far_frame, echo_only);
        aec.pushFarEndReference(far_frame, kAecFrameSamples20ms);
        (void)aec.process20ms(echo_only, clean_out, kAecFrameSamples20ms);
    }
    for (uint32_t f = 25U; f < 32U; ++f) {
        synthesizeFarEndTtsFrame(f, far_frame);
        room.renderEchoFrame(far_frame, echo_only);
        synthesizeNearEndHumanVoice(f, 5200.0, near_speech);
        for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
            mixed[i] = clampSample16(static_cast<double>(echo_only[i]) +
                                     static_cast<double>(near_speech[i]));
        }
        aec.pushFarEndReference(far_frame, kAecFrameSamples20ms);
        (void)aec.process20ms(mixed, clean_out, kAecFrameSamples20ms);
    }

    // After 45 frames (900ms > 750ms hold), single-talk echo suppression resumes 0 self-triggers
    for (uint32_t f = 32U; f < 85U; ++f) {
        synthesizeFarEndTtsFrame(f, far_frame);
        room.renderEchoFrame(far_frame, echo_only);
        aec.pushFarEndReference(far_frame, kAecFrameSamples20ms);
        LUMA_EXPECT_TRUE(aec.process20ms(echo_only, clean_out, kAecFrameSamples20ms).ok());
        if (f >= 75U) {
            LUMA_EXPECT_TRUE(computeRms(clean_out, kAecFrameSamples20ms) == 0.0f);
        }
    }

    // Reset on barge-in flush -> quiet near-end speech passes bit-exact untouched
    aec.requestReset();
    synthesizeNearEndHumanVoice(100U, 950.0, near_speech);
    LUMA_EXPECT_TRUE(aec.process20ms(near_speech, clean_out, kAecFrameSamples20ms).ok());
    for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
        LUMA_EXPECT_EQ(clean_out[i], near_speech[i]);
    }
}

LUMA_TEST_MAIN()
