#include <cstdint>
#include <cstring>
#include <iostream>

#include "luma/core/udp_audio_protocol.hpp"
#include "test_framework.hpp"

LUMA_TEST(UdpAudioHeaderEncodeDecode) {
    using namespace luma::core;

    UdpAudioFrameHeader hdr{};
    hdr.flags = kUdpAudioFlagBargeInFlush | kUdpAudioFlagPttActive;
    hdr.channels = 1;
    hdr.seq = 42U;
    hdr.sample_rate = 16000U;
    hdr.timestamp_ms = 123456789012ULL;
    hdr.payload_bytes = 640U;

    uint8_t wire[kUdpAudioHeaderBytes] = {};
    LUMA_EXPECT_TRUE(encodeUdpAudioHeader(hdr, wire, sizeof(wire)));

    // Verify exact little-endian magic "LUAU" (0x4C554155)
    LUMA_EXPECT_EQ(wire[0], uint8_t{0x55U});
    LUMA_EXPECT_EQ(wire[1], uint8_t{0x41U});
    LUMA_EXPECT_EQ(wire[2], uint8_t{0x55U});
    LUMA_EXPECT_EQ(wire[3], uint8_t{0x4CU});

    UdpAudioFrameHeader decoded{};
    LUMA_EXPECT_TRUE(decodeUdpAudioHeader(wire, sizeof(wire), decoded));
    LUMA_EXPECT_EQ(decoded.magic, kUdpAudioMagic);
    LUMA_EXPECT_EQ(decoded.version, kUdpAudioVersion);
    LUMA_EXPECT_EQ(decoded.flags,
                   static_cast<uint8_t>(kUdpAudioFlagBargeInFlush | kUdpAudioFlagPttActive));
    LUMA_EXPECT_EQ(decoded.channels, uint16_t{1U});
    LUMA_EXPECT_EQ(decoded.seq, uint32_t{42U});
    LUMA_EXPECT_EQ(decoded.sample_rate, uint32_t{16000U});
    LUMA_EXPECT_EQ(decoded.timestamp_ms, uint64_t{123456789012ULL});
    LUMA_EXPECT_EQ(decoded.payload_bytes, uint16_t{640U});

    // Reject truncated and bad-magic frames
    LUMA_EXPECT_FALSE(decodeUdpAudioHeader(wire, 16U, decoded));
    wire[0] ^= 0xFFU;
    LUMA_EXPECT_FALSE(decodeUdpAudioHeader(wire, sizeof(wire), decoded));
}

LUMA_TEST_MAIN()
