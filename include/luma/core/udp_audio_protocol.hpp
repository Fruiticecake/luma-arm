#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace luma::core {

// ============================================================================
// Fixed 32-byte binary header for the 20ms UDP low-jitter audio stream (:17448)
// Matches host/packages/contracts/src/udp-audio.ts byte-for-byte (Little-Endian).
// ============================================================================
constexpr uint32_t kUdpAudioMagic = 0x4C554155U;  // "LUAU"
constexpr uint8_t kUdpAudioVersion = 1U;
constexpr std::size_t kUdpAudioHeaderBytes = 32U;
constexpr uint16_t kUdpAudioDefaultPort = 17448U;

constexpr uint8_t kUdpAudioFlagBargeInFlush = 0x01U;
constexpr uint8_t kUdpAudioFlagSilence = 0x02U;
constexpr uint8_t kUdpAudioFlagPttActive = 0x04U;
constexpr uint8_t kUdpAudioFlagSimNearEndInject = 0x08U;

struct UdpAudioFrameHeader {
    uint32_t magic = kUdpAudioMagic;
    uint8_t version = kUdpAudioVersion;
    uint8_t flags = 0;
    uint16_t channels = 1;
    uint32_t seq = 0;
    uint32_t sample_rate = 16000;
    uint64_t timestamp_ms = 0;
    uint16_t payload_bytes = 0;
    uint8_t reserved[6] = {0, 0, 0, 0, 0, 0};
};

static_assert(sizeof(UdpAudioFrameHeader) == kUdpAudioHeaderBytes,
              "UdpAudioFrameHeader must be exactly 32 bytes");
static_assert(std::is_trivially_copyable_v<UdpAudioFrameHeader>,
              "UdpAudioFrameHeader must be trivially copyable");

inline void writeLe16(uint8_t* dst, uint16_t val) noexcept {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
}

inline void writeLe32(uint8_t* dst, uint32_t val) noexcept {
    dst[0] = static_cast<uint8_t>(val & 0xFFU);
    dst[1] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
    dst[2] = static_cast<uint8_t>((val >> 16U) & 0xFFU);
    dst[3] = static_cast<uint8_t>((val >> 24U) & 0xFFU);
}

inline void writeLe64(uint8_t* dst, uint64_t val) noexcept {
    for (unsigned i = 0; i < 8U; ++i) {
        dst[i] = static_cast<uint8_t>((val >> (i * 8U)) & 0xFFU);
    }
}

inline uint16_t readLe16(const uint8_t* src) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(src[0]) |
                                 (static_cast<uint16_t>(src[1]) << 8U));
}

inline uint32_t readLe32(const uint8_t* src) noexcept {
    return static_cast<uint32_t>(src[0]) |
           (static_cast<uint32_t>(src[1]) << 8U) |
           (static_cast<uint32_t>(src[2]) << 16U) |
           (static_cast<uint32_t>(src[3]) << 24U);
}

inline uint64_t readLe64(const uint8_t* src) noexcept {
    uint64_t out = 0;
    for (unsigned i = 0; i < 8U; ++i) {
        out |= (static_cast<uint64_t>(src[i]) << (i * 8U));
    }
    return out;
}

inline bool encodeUdpAudioHeader(const UdpAudioFrameHeader& hdr,
                                 uint8_t* out,
                                 std::size_t out_len) noexcept {
    if (out == nullptr || out_len < kUdpAudioHeaderBytes) {
        return false;
    }
    std::memset(out, 0, kUdpAudioHeaderBytes);
    writeLe32(out + 0, kUdpAudioMagic);
    out[4] = hdr.version;
    out[5] = hdr.flags;
    writeLe16(out + 6, hdr.channels);
    writeLe32(out + 8, hdr.seq);
    writeLe32(out + 12, hdr.sample_rate);
    writeLe64(out + 16, hdr.timestamp_ms);
    writeLe16(out + 24, hdr.payload_bytes);
    return true;
}

inline bool decodeUdpAudioHeader(const uint8_t* data,
                                 std::size_t len,
                                 UdpAudioFrameHeader& out) noexcept {
    if (data == nullptr || len < kUdpAudioHeaderBytes) {
        return false;
    }
    const uint32_t magic = readLe32(data + 0);
    if (magic != kUdpAudioMagic) {
        return false;
    }
    const uint8_t version = data[4];
    if (version != kUdpAudioVersion) {
        return false;
    }
    out = UdpAudioFrameHeader{};
    out.magic = magic;
    out.version = version;
    out.flags = data[5];
    out.channels = readLe16(data + 6);
    out.seq = readLe32(data + 8);
    out.sample_rate = readLe32(data + 12);
    out.timestamp_ms = readLe64(data + 16);
    out.payload_bytes = readLe16(data + 24);
    return true;
}

}  // namespace luma::core
