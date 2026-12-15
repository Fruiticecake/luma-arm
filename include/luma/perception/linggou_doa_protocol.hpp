#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::perception::linggou {

// ============================================================================
// 聆构 R1 六麦阵列串口二进制协议（115200 8N1）
//
// 帧结构：[0xA5] [0x01] [msg_type:1] [msg_len:u16LE] [msg_id:u16LE]
//         [payload:msg_len] [checksum:1]
// 校验和：((~sum(bytes[0..7+msg_len-1])) + 1) & 0xFF（补码校验）
//
// 实机坑点：/dev/ttyUSB2 (/dev/luma_doa) 会混入 R329 内核 ASCII 日志（如 handle_ep0），
//          解析器必须采用 0xA5 0x01 滑动同步 + 头部合理性校验 + 补码校验 + 单字节回退防吞包。
// ============================================================================
constexpr uint8_t kSyncHeader = 0xA5;
constexpr uint8_t kUserId = 0x01;
constexpr std::size_t kHeaderSize = 7;
constexpr std::size_t kMaxSpecPayloadLen = 10232;
constexpr std::size_t kDefaultControlMaxPayloadLen = 4096;
constexpr int kMinWakeupThreshold = 500;
constexpr int kMaxWakeupThreshold = 1500;

enum MsgType : uint8_t {
    kHandshake = 0x01,
    kWakeupEvent = 0x04,
    kUserData = 0x05,
    kAudioData = 0x06,
    kHandshakeAck = 0xFF,
};

struct Frame {
    uint8_t msg_type = 0;
    uint16_t msg_id = 0;
    std::vector<uint8_t> payload;
};

struct WakeupEvent {
    core::SteadyMs timestamp_ms = 0;
    uint16_t msg_id = 0;
    float angle_deg = 0.0f;    // 规范化至 [0, 360)
    int beam = -1;             // 波束索引 0..5（缺失为 -1）
    int physical = -1;         // 物理波束 0..5（缺失为 -1）
    float score = 0.0f;        // 唤醒置信分（score 或 confidence）
    bool has_score = false;
    std::string keyword;       // UTF-8 唤醒词（如 "你好露玛"）
    std::string event_type;    // 如 "aiui_event"
    std::string raw_json;
};

struct UserAck {
    uint16_t msg_id = 0;
    int code = -1;             // 0 表示成功
    std::string content;       // 如 "success" 或固件版本号字符串
    std::string raw_json;
};

// 作用：计算聆构 R1 补码校验和 ((~sum(data[0..len-1])) + 1) & 0xFF。
uint8_t computeChecksum(const uint8_t* data, std::size_t len) noexcept;

// 作用：打包完整 R1 协议帧；payload 超出 kMaxSpecPayloadLen 或参数非法返回空 vector。
std::vector<uint8_t> encodeFrame(uint8_t msg_type, uint16_t msg_id,
                                 const uint8_t* payload, std::size_t payload_len);

inline std::vector<uint8_t> encodeFrame(uint8_t msg_type, uint16_t msg_id,
                                        const std::vector<uint8_t>& payload) {
    return encodeFrame(msg_type, msg_id, payload.data(), payload.size());
}

inline std::vector<uint8_t> encodeJsonFrame(uint8_t msg_type, uint16_t msg_id,
                                            const std::string& json_payload) {
    return encodeFrame(msg_type, msg_id,
                       reinterpret_cast<const uint8_t*>(json_payload.data()),
                       json_payload.size());
}

// 作用：打包 0xFF 握手确认帧（必须复用对端 0x01 握手帧的 msg_id）。
std::vector<uint8_t> encodeHandshakeAck(uint16_t handshake_msg_id);

// 作用：打包 0x05 查询固件版本帧 {"type":"version"}。
std::vector<uint8_t> encodeGetVersion(uint16_t msg_id);

// 作用：打包 0x05 手动唤醒/定波束帧（beam 范围 0..5，越界返回空 vector）。
std::vector<uint8_t> encodeSetBeam(uint16_t msg_id, int beam);

// 作用：打包 0x05 自定义中文唤醒词帧。
// 硬件红线：threshold 必须序列化为 JSON 字符串（"500"~"1500"），否则硬件会卡死！
// 设置后需对麦克风阵列断电重上电生效，掉电保留。
core::Status encodeSetWakeupKeyword(uint16_t msg_id,
                                    const std::string& keyword,
                                    int threshold,
                                    std::vector<uint8_t>& out_frame);

// 作用：零外部依赖解析 0x04 唤醒事件 JSON（兼容双层转义 content.info.ivw / content / 根层三种格式）。
core::Status parseWakeupEventJson(const std::string& json_text, WakeupEvent& out);

// 作用：零外部依赖解析 0x05 客户端应答 JSON {"code":0,"content":"..."}。
core::Status parseUserAckJson(const std::string& json_text, UserAck& out);

struct ParserConfig {
    std::size_t max_payload_len = kDefaultControlMaxPayloadLen;
    std::size_t max_buffer_bytes = 16384;
    bool allow_audio_frames = false;    // 控制串口默认拒绝 0x06 避免伪同步拖长等待
    int64_t stale_frame_timeout_ms = 250;
};

struct ParserStats {
    uint64_t frames_parsed = 0;
    uint64_t checksum_errors = 0;
    uint64_t noise_bytes_skipped = 0;
    uint64_t invalid_header_resyncs = 0;
    uint64_t stale_frame_resyncs = 0;
    uint64_t buffer_overflow_drops = 0;
};

// ============================================================================
// FrameParser：抗串口 ASCII 日志污染的滑动同步帧解析器
//
// 关键不变量：
//   1. 跳过一切非 0xA5 噪声音节，统计 noise_bytes_skipped；
//   2. 对 0xA5 0x01 候选头进行类型/长度/首载荷字节合理性检验；
//   3. 任何校验失败、头部非法或残包超时均只前进 1 字节，绝不吞掉紧跟的真实帧。
// ============================================================================
class FrameParser final {
public:
    explicit FrameParser(ParserConfig cfg = {}) noexcept : cfg_(cfg) {}

    void reset() noexcept;

    // 作用：喂入底层 read() 字节流，产出全部通过校验的完整帧。
    // now_ms <= 0 时不启用超时残帧滑动（纯确定性解析）。
    std::size_t feed(const uint8_t* data, std::size_t len,
                     std::vector<Frame>& out_frames,
                     core::SteadyMs now_ms = 0);

    // 作用：无新字节到达时也可周期性推进超时残帧滑出。
    std::size_t flushStale(core::SteadyMs now_ms, std::vector<Frame>& out_frames);

    const ParserStats& stats() const noexcept { return stats_; }
    std::size_t bufferedBytes() const noexcept { return buf_.size(); }

private:
    std::size_t drainBuffer(std::vector<Frame>& out_frames, core::SteadyMs now_ms);
    bool isKnownMsgType(uint8_t msg_type) const noexcept;
    void slideOneByte() noexcept;

    ParserConfig cfg_{};
    std::vector<uint8_t> buf_;
    core::SteadyMs candidate_since_ms_ = -1;
    ParserStats stats_{};
};

}  // namespace luma::perception::linggou
