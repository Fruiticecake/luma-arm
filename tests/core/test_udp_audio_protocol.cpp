#include <arpa/inet.h>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <netinet/in.h>
#include <poll.h>
#include <string>
#include <sys/socket.h>
#include <unistd.h>

#include "luma/core/board_discovery.hpp"
#include "luma/core/udp_audio_protocol.hpp"
#include "test_framework.hpp"

LUMA_TEST(UdpAudioHeaderEncodeDecodeAndSimInjectFlag) {
    using namespace luma::core;

    UdpAudioFrameHeader hdr{};
    hdr.flags = kUdpAudioFlagBargeInFlush | kUdpAudioFlagPttActive | kUdpAudioFlagSimNearEndInject;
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
                   static_cast<uint8_t>(kUdpAudioFlagBargeInFlush | kUdpAudioFlagPttActive |
                                        kUdpAudioFlagSimNearEndInject));
    LUMA_EXPECT_TRUE((decoded.flags & kUdpAudioFlagSimNearEndInject) != 0U);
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

LUMA_TEST(BoardDiscoveryResponderSub500msUdpLoopback) {
    using namespace luma::core;

    std::string nonce;
    const std::string json_probe = "{\"magic\":\"LUMA_DISCOVER_V1\",\"nonce\":\"abc_123-XYZ\"}";
    LUMA_EXPECT_TRUE(parseBoardDiscoveryProbe(
        reinterpret_cast<const uint8_t*>(json_probe.data()), json_probe.size(), nonce));
    LUMA_EXPECT_EQ(nonce, std::string("abc_123-XYZ"));

    const std::string bad_probe = "{\"magic\":\"WRONG_MAGIC\"}";
    LUMA_EXPECT_FALSE(parseBoardDiscoveryProbe(
        reinterpret_cast<const uint8_t*>(bad_probe.data()), bad_probe.size(), nonce));

    BoardDiscoveryInfo info{};
    info.board_id = "luma-rk3588-sim";
    info.tcp_port = 17447U;
    info.udp_audio_port = 17448U;
    info.sim_silent = true;
    info.dry_run = true;

    BoardDiscoveryResponder responder("127.0.0.1", 0U, info);
    LUMA_EXPECT_TRUE(responder.start().ok());
    const uint16_t disc_port = responder.boundPort();
    LUMA_EXPECT_TRUE(disc_port > 0U);

    const int cli_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    LUMA_EXPECT_TRUE(cli_fd >= 0);

    sockaddr_in dst{};
    dst.sin_family = AF_INET;
    dst.sin_port = htons(disc_port);
    LUMA_EXPECT_EQ(::inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr), 1);

    const auto t0 = std::chrono::steady_clock::now();
    const ssize_t sent =
        ::sendto(cli_fd, json_probe.data(), json_probe.size(), 0,
                 reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
    LUMA_EXPECT_TRUE(sent > 0);

    pollfd pfd{cli_fd, POLLIN, 0};
    const int prc = ::poll(&pfd, 1, 450);
    LUMA_EXPECT_TRUE(prc > 0);

    char rx[512] = {};
    const ssize_t n = ::recv(cli_fd, rx, sizeof(rx) - 1U, 0);
    const auto t1 = std::chrono::steady_clock::now();
    ::close(cli_fd);
    responder.stop();

    LUMA_EXPECT_TRUE(n > 0);
    const double elapsed_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
    LUMA_EXPECT_TRUE(elapsed_ms < 500.0);

    const std::string reply(rx, static_cast<std::size_t>(n));
    LUMA_EXPECT_TRUE(reply.find("\"magic\":\"LUMA_BOARD_V1\"") != std::string::npos);
    LUMA_EXPECT_TRUE(reply.find("\"nonce\":\"abc_123-XYZ\"") != std::string::npos);
    LUMA_EXPECT_TRUE(reply.find("\"tcp_port\":17447") != std::string::npos);
    LUMA_EXPECT_TRUE(reply.find("\"udp_audio_port\":17448") != std::string::npos);
    LUMA_EXPECT_TRUE(reply.find("\"sim_silent\":true") != std::string::npos);
    LUMA_EXPECT_EQ(responder.probesHandled(), uint64_t{1U});
}

LUMA_TEST_MAIN()
