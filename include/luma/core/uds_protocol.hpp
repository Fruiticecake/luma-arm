#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

#include "luma/core/types.hpp"

namespace luma::core {

// ============================================================================
// UDS 线上二进制协议（对应 Stage 2.2 架构定稿：AF_UNIX + SOCK_STREAM + 16B 定长头）
//
// 线上传输布局：
//   [ UdsFrameHeader (16 bytes) ] + [ Payload (0..kUdsMaxPayloadBytes bytes) ]
// ============================================================================
constexpr uint16_t kUdsFrameMagic = 0x4C55U;  // ASCII "LU"
constexpr uint8_t kUdsProtocolVersion = 1U;
constexpr uint16_t kUdsMaxPayloadBytes = 1024U;

enum class UdsFrameType : uint8_t {
    kHello = 1,        // 建连身份声明（Payload = UdsHelloPayload）
    kSubscribe = 2,    // 订阅 topic_id（Payload 为空）
    kUnsubscribe = 3,  // 退订 topic_id（Payload 为空）
    kPublish = 4,      // 业务发布（Payload = 冻结 POD 结构体字节）
    kPing = 5,         // 传输层可选探活
};

enum class UdsPriority : uint8_t {
    kNormal = 0,  // 高频状态：拥塞时按 TopicId 新顶旧（Drop-Oldest）
    kHigh = 1,    // 紧急/控制/协议帧：严格插队先发，溢出则判定慢消费者并踢断
};

// 表驱动 Topic 路由与背压策略（全系统唯一策略真相源，Hub 强制查表，绝不盲信客户端帧头）
struct TopicRoutingPolicy {
    TopicId topic = TopicId::kSysHeartbeat;
    UdsPriority priority = UdsPriority::kNormal;
    bool drop_oldest = true;
    uint16_t max_payload_bytes = kUdsMaxPayloadBytes;
};

const TopicRoutingPolicy& lookupTopicPolicy(TopicId topic) noexcept;

struct UdsFrameHeader {
    uint16_t magic = kUdsFrameMagic;
    uint8_t version = kUdsProtocolVersion;
    uint8_t frame_type = 0;
    uint8_t topic_id = 0;
    uint8_t priority = 0;
    uint8_t sender_proc = 0;
    uint8_t flags = 0;
    uint16_t payload_len = 0;
    uint16_t reserved = 0;
    uint32_t seq = 0;
};
static_assert(sizeof(UdsFrameHeader) == 16 && std::is_trivially_copyable_v<UdsFrameHeader>);

struct UdsHelloPayload {
    uint32_t sender_pid = 0;
    uint32_t reserved = 0;
};
static_assert(sizeof(UdsHelloPayload) == 8 && std::is_trivially_copyable_v<UdsHelloPayload>);

struct UdsDecodedFrame {
    UdsFrameHeader header{};
    std::vector<uint8_t> payload;
};

// 编码单帧：校验 payload_len <= kUdsMaxPayloadBytes，返回连续字节块
Status encodeUdsFrame(UdsFrameType type,
                      TopicId topic,
                      UdsPriority priority,
                      ProcessId sender_proc,
                      uint32_t seq,
                      const uint8_t* payload,
                      std::size_t payload_len,
                      std::vector<uint8_t>& out_bytes);

// 校验帧头字段合法性（防错位/非法版本/超长分配）
Status validateUdsHeader(const UdsFrameHeader& header);

// ============================================================================
// UdsStreamParser：SOCK_STREAM 增量拆包与粘包解析器
// ============================================================================
class UdsStreamParser {
public:
    explicit UdsStreamParser(std::size_t max_buffer_bytes = 64U * 1024U);

    // 喂入 recv() 收到的一段字节，将解析出的所有完整帧追加到 out_frames。
    // 若发现 magic/version/frame_type/payload_len 异常，立刻返回 kProtocolError。
    Status feed(const uint8_t* data, std::size_t len, std::vector<UdsDecodedFrame>& out_frames);

    void reset() noexcept;
    std::size_t bufferedBytes() const noexcept { return buf_.size() - read_pos_; }

private:
    std::size_t max_buffer_bytes_ = 64U * 1024U;
    std::vector<uint8_t> buf_;
    std::size_t read_pos_ = 0;
};

// ============================================================================
// UdsTxQueue：单连接三区非阻塞发送队列
//
// 发送顺序铁律：
//   1. partial_buf_（已向 SOCK_STREAM 发出前半截的残余字节）必须先发完，严禁半帧插队破坏流；
//   2. high_prio_queue_（紧急安全/语音/控制/协议帧）严格 FIFO 优先于普通状态发出；
//   3. normal_latest_（高频状态帧）按 TopicId 仅保留最新 1 帧，新帧直接覆盖旧帧（Drop-Oldest）。
// ============================================================================
struct UdsTxQueueStats {
    uint64_t high_enqueued = 0;
    uint64_t normal_enqueued = 0;
    uint64_t normal_overwritten = 0;
    uint64_t high_overflows = 0;
    uint64_t frames_sent = 0;
    uint64_t bytes_sent = 0;
};

class UdsTxQueue {
public:
    explicit UdsTxQueue(std::size_t max_high_prio_frames = 64U) noexcept;

    // 入队：kHigh 超出上限返回 kQueueFull（供 Hub 识别死锁慢消费者并踢断）；
    //       kNormal 同 TopicId 直接覆写旧帧，永不阻塞、永不无限膨胀。
    Status enqueue(UdsPriority priority, TopicId topic, std::vector<uint8_t> frame_bytes);

    // 断线重连后用于将 Hello / Subscribe 握手控制帧置顶到高优队首（同时丢弃旧连接残留半包）
    void prependHigh(std::vector<uint8_t> frame_bytes);
    void discardPartial() noexcept;

    bool hasPending() const noexcept;
    std::size_t highQueueSize() const noexcept { return high_prio_queue_.size(); }
    std::size_t normalTopicCount() const noexcept { return normal_latest_.size(); }
    bool hasPartialInFlight() const noexcept { return partial_offset_ < partial_buf_.size(); }
    UdsTxQueueStats stats() const noexcept { return stats_; }

    // 测试/抽象友好发送接口：writer(ptr, len) 返回 >0 表示写出字节数，0 表示 EAGAIN，<0 表示致命错误
    template <typename WriteFn>
    Status flushWith(WriteFn&& writer, bool& out_would_block) {
        out_would_block = false;
        while (true) {
            if (partial_offset_ >= partial_buf_.size()) {
                partial_buf_.clear();
                partial_offset_ = 0;
                if (!popNextFrame(partial_buf_)) {
                    return Status::Ok();
                }
            }

            const std::size_t rem = partial_buf_.size() - partial_offset_;
            const int64_t n = writer(partial_buf_.data() + partial_offset_, rem);
            if (n > 0) {
                const auto written = static_cast<std::size_t>(n);
                partial_offset_ += written;
                stats_.bytes_sent += written;
                if (partial_offset_ >= partial_buf_.size()) {
                    partial_buf_.clear();
                    partial_offset_ = 0;
                    ++stats_.frames_sent;
                }
                continue;
            }
            if (n == 0) {
                out_would_block = true;
                return Status::Ok();
            }
            return Status::Error(ErrorCode::kIoError, "socket write failed");
        }
    }

    // 直接冲刷到非阻塞 POSIX socket fd（自动带 MSG_NOSIGNAL | MSG_DONTWAIT）
    Status flushToFd(int fd, bool& out_would_block);

    void clear() noexcept;

private:
    bool popNextFrame(std::vector<uint8_t>& out_frame);

    std::size_t max_high_prio_frames_ = 64U;
    std::vector<uint8_t> partial_buf_;
    std::size_t partial_offset_ = 0;
    std::deque<std::vector<uint8_t>> high_prio_queue_;
    std::deque<uint8_t> normal_order_;
    std::unordered_map<uint8_t, std::vector<uint8_t>> normal_latest_;
    UdsTxQueueStats stats_{};
};

}  // namespace luma::core
