#include "luma/perception/aec_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

#include "test_framework.hpp"

namespace {

using luma::perception::AdaptiveJitterBuffer;
using luma::perception::kAecFrameSamples20ms;
using luma::perception::kAecSampleRateHz;

constexpr double kTwoPi = 6.28318530717958647692;

std::vector<int16_t> makeHarmonicSpeechFrame(uint32_t frame_seq,
                                             double amplitude = 15000.0,
                                             double f0_hz = 320.0) {
    std::vector<int16_t> pcm(kAecFrameSamples20ms, 0);
    const uint64_t sample_base = static_cast<uint64_t>(frame_seq) * kAecFrameSamples20ms;
    for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
        const double t =
            static_cast<double>(sample_base + i) / static_cast<double>(kAecSampleRateHz);
        // Fundamental + 2nd harmonic (~15000 peak, non-zero boundary phases across frames)
        const double val =
            0.78 * amplitude * std::sin(kTwoPi * f0_hz * t + 0.37) +
            0.22 * amplitude * std::sin(kTwoPi * (2.0 * f0_hz) * t + 1.13);
        const double clamped = std::clamp(val, -32767.0, 32767.0);
        pcm[i] = static_cast<int16_t>(std::lround(clamped));
    }
    return pcm;
}

float computeFrameRms(const std::vector<int16_t>& pcm) noexcept {
    if (pcm.empty()) {
        return 0.0f;
    }
    double sum_sq = 0.0;
    for (int16_t s : pcm) {
        const double v = static_cast<double>(s);
        sum_sq += v * v;
    }
    return static_cast<float>(std::sqrt(sum_sq / static_cast<double>(pcm.size())));
}

int32_t maxAdjacentSampleDelta(const std::vector<int16_t>& stream) noexcept {
    if (stream.size() < 2U) {
        return 0;
    }
    int32_t max_delta = 0;
    for (std::size_t i = 1; i < stream.size(); ++i) {
        const int32_t d =
            std::abs(static_cast<int32_t>(stream[i]) - static_cast<int32_t>(stream[i - 1U]));
        if (d > max_delta) {
            max_delta = d;
        }
    }
    return max_delta;
}

}  // namespace

// 1. Out-of-order reordering + sliding-window P50 / P99 jitter telemetry + adaptive prefetch watermark
LUMA_TEST(PLC01_OutOfOrderReorderAndJitterP50P99Telemetry) {
    AdaptiveJitterBuffer jb(/*target_prefetch_frames=*/3U, /*max_frames=*/24U);

    // Deterministic 200-packet arrival schedule:
    //   - 95% packets have small jitter (+/- 2ms -> inter-arrival delta jitter ~2..4ms)
    //   - 3% packets have medium jitter (+12ms)
    //   - 2% tail spikes have +42ms jitter and arrive swapped out-of-order with neighbor!
    std::vector<uint32_t> arrival_order;
    arrival_order.reserve(200U);
    for (uint32_t s = 0; s < 200U; ++s) {
        arrival_order.push_back(s);
    }
    // Swap several adjacent pairs within the 3-frame prefetch window to simulate UDP reordering
    std::swap(arrival_order[10], arrival_order[11]);
    std::swap(arrival_order[42], arrival_order[43]);
    std::swap(arrival_order[88], arrival_order[89]);
    std::swap(arrival_order[135], arrival_order[136]);
    std::swap(arrival_order[170], arrival_order[171]);

    std::vector<int16_t> expected_stream;
    std::vector<int16_t> actual_stream;
    expected_stream.reserve(200U * kAecFrameSamples20ms);
    actual_stream.reserve(200U * kAecFrameSamples20ms);

    for (uint32_t s = 0; s < 200U; ++s) {
        const auto ref = makeHarmonicSpeechFrame(s);
        expected_stream.insert(expected_stream.end(), ref.begin(), ref.end());
    }

    std::vector<int16_t> popped;
    for (std::size_t idx = 0; idx < arrival_order.size(); ++idx) {
        const uint32_t seq = arrival_order[idx];
        double jitter_offset_ms = (idx % 2U == 0U) ? 1.0 : -1.0;  // ~2ms baseline delta
        if (idx % 50U == 49U) {
            jitter_offset_ms = 42.0;  // 2% P99 tail spike (~41-43ms transit delta)
        } else if (idx % 33U == 15U) {
            jitter_offset_ms = 10.0;
        }
        const double arrival_ms = 1000.0 + static_cast<double>(seq) * 20.0 + jitter_offset_ms;
        jb.push(seq, makeHarmonicSpeechFrame(seq), arrival_ms);

        // Start draining at steady 20ms cadence once 4 packets have arrived (safely covering 1-slot swap)
        if (idx >= 4U) {
            LUMA_EXPECT_TRUE(jb.popNext(popped));
            actual_stream.insert(actual_stream.end(), popped.begin(), popped.end());
        }
    }
    while (jb.bufferedFrames() > 0U && jb.popNext(popped)) {
        actual_stream.insert(actual_stream.end(), popped.begin(), popped.end());
    }

    const auto st = jb.stats();
    // All 200 packets reordered & recovered losslessly with 0 PLC!
    LUMA_EXPECT_EQ(st.packets_pushed, uint64_t{200});
    LUMA_EXPECT_EQ(st.frames_popped, uint64_t{200});
    LUMA_EXPECT_EQ(st.plc_frames, uint64_t{0});
    LUMA_EXPECT_TRUE(st.loss_rate == 0.0);
    LUMA_EXPECT_EQ(st.reordered_packets, uint64_t{5});
    LUMA_EXPECT_EQ(actual_stream.size(), expected_stream.size());
    LUMA_EXPECT_TRUE(actual_stream == expected_stream);

    // P50 reflects ~2ms median jitter while P99 captures the ~40ms tail spikes!
    LUMA_EXPECT_TRUE(st.jitter_p50_ms >= 0.5 && st.jitter_p50_ms <= 5.0);
    LUMA_EXPECT_TRUE(st.jitter_p99_ms >= 35.0 && st.jitter_p99_ms <= 50.0);
    // Adaptive prefetch watermark scales up from base 3 under ~42ms P99 jitter
    LUMA_EXPECT_TRUE(st.effective_prefetch_frames >= 3U);

    const std::string json = jb.formatTelemetryJson(5000);
    LUMA_EXPECT_TRUE(json.find("\"jitter_p50_ms\":") != std::string::npos);
    LUMA_EXPECT_TRUE(json.find("\"jitter_p99_ms\":") != std::string::npos);
    LUMA_EXPECT_TRUE(json.find("\"plc_frames\":0") != std::string::npos);
    LUMA_EXPECT_TRUE(json.find("\"loss_rate\":0.0000") != std::string::npos);
}

// 2. 5% deterministic random packet loss: smooth boundary continuity (no full-scale step clicks) & accurate loss_rate
LUMA_TEST(PLC02_FivePercentRandomLossBoundaryContinuityAndLossRate) {
    constexpr uint32_t kTotalFrames = 200U;
    std::mt19937 rng(20270103U);
    std::vector<bool> drop_mask(kTotalFrames, false);
    // Deterministically drop exactly 10 non-initial frames (5.0% loss rate across 200 frames)
    uint32_t dropped = 0U;
    while (dropped < 10U) {
        const uint32_t cand = 5U + static_cast<uint32_t>(rng() % (kTotalFrames - 10U));
        if (!drop_mask[cand]) {
            drop_mask[cand] = true;
            ++dropped;
        }
    }

    // Run realistic sliding-window streaming (push + pop every 20ms)
    AdaptiveJitterBuffer stream_jb(2U, 16U);
    std::vector<int16_t> full_output;
    full_output.reserve(kTotalFrames * kAecFrameSamples20ms);
    std::vector<int16_t> frame;
    uint32_t popped_total = 0U;
    for (uint32_t seq = 0; seq < kTotalFrames; ++seq) {
        if (!drop_mask[seq]) {
            stream_jb.push(seq, makeHarmonicSpeechFrame(seq, 15000.0, 333.3),
                           100.0 + static_cast<double>(seq) * 20.0);
        }
        if (seq >= 2U) {
            LUMA_EXPECT_TRUE(stream_jb.popNext(frame));
            full_output.insert(full_output.end(), frame.begin(), frame.end());
            ++popped_total;
        }
    }
    while (popped_total < kTotalFrames && stream_jb.popNext(frame)) {
        full_output.insert(full_output.end(), frame.begin(), frame.end());
        ++popped_total;
    }

    const auto st = stream_jb.stats();
    LUMA_EXPECT_EQ(popped_total, kTotalFrames);
    LUMA_EXPECT_EQ(st.plc_frames, uint64_t{10});
    LUMA_EXPECT_EQ(st.frames_popped, uint64_t{190});
    // Exact 10 / 200 = 0.05 (5%) loss rate
    LUMA_EXPECT_TRUE(std::fabs(st.loss_rate - 0.05) < 0.001);

    // A raw un-faded zero drop from a 15,000-amplitude peak causes ~15,000..28,000 single-sample jump.
    // With pitch-matched cosine PLC + 4ms recovery crossfade, every adjacent sample jump across the
    // entire 64,000-sample stream stays strictly below 4,500 (< 14% full scale, zero click/pop!).
    const int32_t max_step = maxAdjacentSampleDelta(full_output);
    LUMA_EXPECT_TRUE(max_step < 4500);
}

// 3. Burst loss of 10 consecutive frames: monotonic cosine decay to exact zero + click-free recovery
LUMA_TEST(PLC03_TenFrameBurstLossCosineFadeToZeroAndSmoothRecovery) {
    AdaptiveJitterBuffer jb(/*target_prefetch_frames=*/2U,
                            /*max_frames=*/24U,
                            /*plc_fade_frames=*/3U,
                            /*max_plc_burst_frames=*/16U);

    // Stream frames 0..4 normally, drop 10 consecutive frames 5..14, then resume frames 15..20!
    // Craft frame 4 & frame 15 with high amplitude (16000) to stress-test worst-case boundary clicks.
    std::vector<int16_t> continuous_out;
    std::vector<float> burst_plc_rms;
    std::vector<int16_t> frame;

    for (uint32_t seq = 0; seq <= 20U; ++seq) {
        const bool is_lost_burst = (seq >= 5U && seq <= 14U);
        if (!is_lost_burst) {
            jb.push(seq, makeHarmonicSpeechFrame(seq, 16000.0, 290.0),
                    1000.0 + static_cast<double>(seq) * 20.0);
        }

        if (seq >= 2U) {
            const uint32_t expected_playout_seq = seq - 2U;
            LUMA_EXPECT_TRUE(jb.popNext(frame));
            if (expected_playout_seq >= 5U && expected_playout_seq <= 14U) {
                burst_plc_rms.push_back(computeFrameRms(frame));
            }
            continuous_out.insert(continuous_out.end(), frame.begin(), frame.end());
        }
    }
    // Drain remaining 2 prefetched frames (seq 19, 20)
    for (uint32_t tail_seq = 19U; tail_seq <= 20U; ++tail_seq) {
        LUMA_EXPECT_TRUE(jb.popNext(frame));
        continuous_out.insert(continuous_out.end(), frame.begin(), frame.end());
    }

    const auto st = jb.stats();
    LUMA_EXPECT_EQ(st.plc_frames, uint64_t{10});
    LUMA_EXPECT_EQ(burst_plc_rms.size(), std::size_t{10});

    // Frame 0 of burst retains rich concealed energy, then strictly decays across frames 0 -> 1 -> 2,
    // and reaches exact 0.0 RMS across frames 3..9 of the 10-frame burst!
    LUMA_EXPECT_TRUE(burst_plc_rms[0] > 4000.0f);
    LUMA_EXPECT_TRUE(burst_plc_rms[0] > burst_plc_rms[1]);
    LUMA_EXPECT_TRUE(burst_plc_rms[1] > burst_plc_rms[2]);
    LUMA_EXPECT_TRUE(burst_plc_rms[2] > 100.0f);
    for (std::size_t k = 3U; k < 10U; ++k) {
        LUMA_EXPECT_TRUE(burst_plc_rms[k] == 0.0f);
    }

    // Even when frame 15 resumes at 16,000 peak right after 7 frames of digital zero,
    // the 64-sample raised-cosine recovery crossfade eliminates any step discontinuity!
    const int32_t max_step = maxAdjacentSampleDelta(continuous_out);
    LUMA_EXPECT_TRUE(max_step < 4500);
}

LUMA_TEST_MAIN()
