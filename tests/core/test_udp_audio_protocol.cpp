#include <cassert>
#include <cstdint>
#include <cstring>
#include <iostream>

#include "luma/core/udp_audio_protocol.hpp"

int main() {
    using namespace luma::core;

    UdpAudioFrameHeader hdr{};
    hdr.flags = kUdpAudioFlagBargeInFlush | kUdpAudioFlagPttActive;
    hdr.channels = 1;
    hdr.seq = 42U;
    hdr.sample_rate = 16000U;
    hdr.timestamp_ms = 123456789012ULL;
    hdr.payload_bytes = 640U;

    uint8_t wire[kUdpAudioHeaderBytes] = {};
    assert(encodeUdpAudioHeader(hdr, wire, sizeof(wire)));

    // Verify exact little-endian magic "LUAU" (0x4C554155)
    assert(wire[0] == 0x55U);
    assert(wire[1] == 0x41U);
    assert(wire[2] == 0x55U);
    assert(wire[3] == 0x4CU);

    UdpAudioFrameHeader decoded{};
    assert(decodeUdpAudioHeader(wire, sizeof(wire), decoded));
    assert(decoded.magic == kUdpAudioMagic);
    assert(decoded.version == kUdpAudioVersion);
    assert(decoded.flags == (kUdpAudioFlagBargeInFlush | kUdpAudioFlagPttActive));
    assert(decoded.channels == 1U);
    assert(decoded.seq == 42U);
    assert(decoded.sample_rate == 16000U);
    assert(decoded.timestamp_ms == 123456789012ULL);
    assert(decoded.payload_bytes == 640U);

    // Reject truncated and bad-magic frames
    assert(!decodeUdpAudioHeader(wire, 16U, decoded));
    wire[0] ^= 0xFFU;
    assert(!decodeUdpAudioHeader(wire, sizeof(wire), decoded));

    std::cout << "test_udp_audio_protocol PASSED\n";
    return 0;
}
