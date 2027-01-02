#include "luma/perception/sim_near_end_injector.hpp"

#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "luma/core/udp_audio_protocol.hpp"
#include "luma/perception/aec_engine.hpp"
#include "luma/safety/night_guard.hpp"
#include "test_framework.hpp"

namespace {

using luma::core::UdpAudioFrameHeader;
using luma::core::encodeUdpAudioHeader;
using luma::core::kUdpAudioFlagBargeInFlush;
using luma::core::kUdpAudioFlagSimNearEndInject;
using luma::core::kUdpAudioHeaderBytes;
using luma::core::writeLe16;
using luma::perception::AudioCommandKind;
using luma::perception::EchoGuardAecEngine;
using luma::perception::IKwsEngine;
using luma::perception::SimNearEndAudioInjector;
using luma::perception::kAecFrameSamples20ms;

// Deterministic mock KWS engine spotting a high-energy 1kHz speech burst as "停下来".
class EnergyStopMockKwsEngine final : public IKwsEngine {
public:
    bool isReady() const noexcept override { return true; }
    uint32_t sampleRateHz() const noexcept override { return 16000U; }

    bool feedAudio(const float* samples,
                   std::size_t num_samples,
                   std::string& out_keyword,
                   float& out_score) override {
        double sum_sq = 0.0;
        for (std::size_t i = 0; i < num_samples; ++i) {
            sum_sq += static_cast<double>(samples[i]) * static_cast<double>(samples[i]);
        }
        const double rms = std::sqrt(sum_sq / static_cast<double>(std::max<std::size_t>(1U, num_samples)));
        if (rms > 0.12) {
            ++active_frames_;
        } else {
            active_frames_ = 0;
        }
        if (active_frames_ >= 3 && !latched_) {
            latched_ = true;
            out_keyword = "停下来";
            out_score = 0.96f;
            return true;
        }
        return false;
    }

    void reset() noexcept override {
        active_frames_ = 0;
        latched_ = false;
    }

private:
    int active_frames_ = 0;
    bool latched_ = false;
};

std::vector<uint8_t> buildLuauPacket(uint32_t seq,
                                     uint8_t flags,
                                     const std::vector<int16_t>& pcm) {
    UdpAudioFrameHeader hdr{};
    hdr.flags = flags;
    hdr.channels = 1U;
    hdr.seq = seq;
    hdr.sample_rate = 16000U;
    hdr.timestamp_ms = static_cast<uint64_t>(seq) * 20ULL;
    hdr.payload_bytes = static_cast<uint16_t>(pcm.size() * 2U);

    std::vector<uint8_t> pkt(kUdpAudioHeaderBytes + pcm.size() * 2U, 0U);
    (void)encodeUdpAudioHeader(hdr, pkt.data(), kUdpAudioHeaderBytes);
    for (std::size_t i = 0; i < pcm.size(); ++i) {
        writeLe16(pkt.data() + kUdpAudioHeaderBytes + i * 2U, static_cast<uint16_t>(pcm[i]));
    }
    return pkt;
}

std::vector<int16_t> makeSineFrame20ms(int16_t amplitude, float freq_hz, uint32_t frame_idx) {
    std::vector<int16_t> pcm(kAecFrameSamples20ms, 0);
    constexpr float kTwoPi = 6.28318530718f;
    const std::size_t base_sample = static_cast<std::size_t>(frame_idx) * kAecFrameSamples20ms;
    for (std::size_t i = 0; i < kAecFrameSamples20ms; ++i) {
        const float t = static_cast<float>(base_sample + i) / 16000.0f;
        pcm[i] = static_cast<int16_t>(std::lround(static_cast<float>(amplitude) * std::sin(kTwoPi * freq_hz * t)));
    }
    return pcm;
}

}  // namespace

LUMA_TEST(SN01_UdpSimNearEndInjectDrivesKwsStopAndEchoGuardAtZeroDb) {
    SimNearEndAudioInjector injector;
    EchoGuardAecEngine aec;
    EnergyStopMockKwsEngine kws;

    // Normal downlink packet WITHOUT kUdpAudioFlagSimNearEndInject MUST NOT be intercepted
    const auto downlink_pkt = buildLuauPacket(1U, 0U, makeSineFrame20ms(3000, 440.0f, 0U));
    LUMA_EXPECT_FALSE(injector.tryIngestUdpPacket(downlink_pkt.data(), downlink_pkt.size()));
    LUMA_EXPECT_EQ(injector.queuedFrames(), std::size_t{0});

    // Barge-in flush packet WITHOUT kUdpAudioFlagSimNearEndInject MUST NOT be intercepted
    const auto flush_pkt = buildLuauPacket(2U, kUdpAudioFlagBargeInFlush, {});
    LUMA_EXPECT_FALSE(injector.tryIngestUdpPacket(flush_pkt.data(), flush_pkt.size()));

    // Inject 5 x 20ms simulated near-end speech frames ("停下来") with kUdpAudioFlagSimNearEndInject
    for (uint32_t f = 0; f < 5U; ++f) {
        const auto sim_pkt =
            buildLuauPacket(10U + f, kUdpAudioFlagSimNearEndInject, makeSineFrame20ms(6500, 950.0f, f));
        LUMA_EXPECT_TRUE(injector.tryIngestUdpPacket(sim_pkt.data(), sim_pkt.size()));
    }
    LUMA_EXPECT_EQ(injector.queuedFrames(), std::size_t{5});

    bool stop_triggered = false;
    std::vector<int16_t> near_frame;
    std::vector<int16_t> clean_frame;
    float max_clean_rms = 0.0f;

    while (injector.popFrame20ms(near_frame)) {
        const auto res = injector.processFrame20ms(near_frame.data(), aec, &kws, 1.0f, clean_frame);
        LUMA_EXPECT_TRUE(res.aec_status.ok());
        if (res.clean_rms > max_clean_rms) {
            max_clean_rms = res.clean_rms;
        }
        if (res.kws_triggered) {
            LUMA_EXPECT_EQ(res.keyword, std::string("停下来"));
            LUMA_EXPECT_EQ(res.command_kind, AudioCommandKind::kStop);
            stop_triggered = true;
        }
    }

    LUMA_EXPECT_TRUE(stop_triggered);
    LUMA_EXPECT_TRUE(max_clean_rms > 3000.0f);
    LUMA_EXPECT_EQ(injector.stats().packets_ingested, uint64_t{5});
    LUMA_EXPECT_EQ(injector.stats().frames_popped, uint64_t{5});
    LUMA_EXPECT_EQ(injector.stats().kws_triggers, uint64_t{1});

    // Verify 0 physical ALSA / serial / camera file descriptors were opened!
    LUMA_EXPECT_TRUE(luma::safety::NightGuard::auditOpenPhysicalDeviceFds().empty());
}

LUMA_TEST(SN02_DoubleTalkBargeInPunchThroughWithActiveFarEndReference) {
    SimNearEndAudioInjector injector;
    EchoGuardAecEngine aec;
    EnergyStopMockKwsEngine kws;

    // Simulate active far-end loudspeaker reference (amp=2500) + louder +6dB human barge-in (amp=8500)
    for (uint32_t f = 0; f < 6U; ++f) {
        const auto far_ref = makeSineFrame20ms(2500, 400.0f, f);
        aec.pushFarEndReference(far_ref.data(), far_ref.size());

        const auto near_speech = makeSineFrame20ms(8500, 1000.0f, f);
        const auto pkt = buildLuauPacket(20U + f, kUdpAudioFlagSimNearEndInject, near_speech);
        LUMA_EXPECT_TRUE(injector.tryIngestUdpPacket(pkt.data(), pkt.size()));
    }

    bool punched_through_aec = false;
    bool kws_hit = false;
    std::vector<int16_t> near_frame;
    std::vector<int16_t> clean_frame;

    while (injector.popFrame20ms(near_frame)) {
        const auto res = injector.processFrame20ms(near_frame.data(), aec, &kws, 1.0f, clean_frame);
        LUMA_EXPECT_TRUE(res.aec_status.ok());
        if (res.clean_rms > 4000.0f) {
            punched_through_aec = true;
        }
        if (res.kws_triggered && res.command_kind == AudioCommandKind::kStop) {
            kws_hit = true;
        }
    }

    LUMA_EXPECT_TRUE(punched_through_aec);
    LUMA_EXPECT_TRUE(kws_hit);
    LUMA_EXPECT_TRUE(aec.stats().double_talk_subframes > 0U);
}

LUMA_TEST_MAIN()
