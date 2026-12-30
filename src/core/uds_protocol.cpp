#include "luma/core/uds_protocol.hpp"

#include <cerrno>
#include <cstring>
#include <utility>

#include <sys/socket.h>

namespace luma::core {

namespace {

constexpr TopicRoutingPolicy kTopicPolicyTable[] = {
    {TopicId::kPerceptionSceneState,  UdsPriority::kNormal, true, sizeof(SceneStateMsg)},
    {TopicId::kPerceptionBookOffset,  UdsPriority::kNormal, true, sizeof(BookOffsetMsg)},
    {TopicId::kPerceptionHeadPose,    UdsPriority::kNormal, true, sizeof(HeadPoseMsg)},
    {TopicId::kPerceptionDeskObjects, UdsPriority::kNormal, true, sizeof(DeskObjectsMsg)},
    {TopicId::kPerceptionWristTarget, UdsPriority::kNormal, true, sizeof(BookOffsetMsg)},
    {TopicId::kMotionArmState,        UdsPriority::kNormal, true, sizeof(ArmStateMsg)},
    {TopicId::kSysHeartbeat,          UdsPriority::kNormal, true, sizeof(HeartbeatMsg)},
    {TopicId::kMotionSkillCmd,        UdsPriority::kHigh,   false, sizeof(SkillCmdMsg)},
    {TopicId::kMotionCmdAck,          UdsPriority::kHigh,   false, sizeof(SkillCmdAckMsg)},
    {TopicId::kSafetyEvent,           UdsPriority::kHigh,   false, sizeof(SafetyEventMsg)},
    {TopicId::kAudioVoiceEvent,       UdsPriority::kHigh,   false, sizeof(AudioVoiceEventMsg)},
    {TopicId::kAudioTtsCmd,           UdsPriority::kHigh,   false, sizeof(AudioTtsCmdMsg)},
};

// 未注册 Topic 默认按 kNormal + Drop-Oldest 处理，防止异常流量伪装高优打爆控制队列
constexpr TopicRoutingPolicy kDefaultTopicPolicy{
    TopicId::kSysHeartbeat, UdsPriority::kNormal, true, kUdsMaxPayloadBytes};

bool isValidFrameType(uint8_t raw) noexcept {
    return raw >= static_cast<uint8_t>(UdsFrameType::kHello) &&
           raw <= static_cast<uint8_t>(UdsFrameType::kPing);
}

}  // namespace

const TopicRoutingPolicy& lookupTopicPolicy(TopicId topic) noexcept {
    for (const auto& entry : kTopicPolicyTable) {
        if (entry.topic == topic) {
            return entry;
        }
    }
    return kDefaultTopicPolicy;
}

Status validateUdsHeader(const UdsFrameHeader& header) {
    if (header.magic != kUdsFrameMagic) {
        return Status::Error(ErrorCode::kProtocolError, "invalid UDS frame magic");
    }
    if (header.version != kUdsProtocolVersion) {
        return Status::Error(ErrorCode::kProtocolError, "unsupported UDS protocol version");
    }
    if (!isValidFrameType(header.frame_type)) {
        return Status::Error(ErrorCode::kProtocolError, "unknown UDS frame type");
    }
    if (header.payload_len > kUdsMaxPayloadBytes) {
        return Status::Error(ErrorCode::kProtocolError, "UDS payload exceeds max limit");
    }
    return Status::Ok();
}

Status encodeUdsFrame(UdsFrameType type,
                      TopicId topic,
                      UdsPriority priority,
                      ProcessId sender_proc,
                      uint32_t seq,
                      const uint8_t* payload,
                      std::size_t payload_len,
                      std::vector<uint8_t>& out_bytes) {
    if (payload_len > kUdsMaxPayloadBytes) {
        return Status::Error(ErrorCode::kInvalidArg, "UDS payload length exceeds kUdsMaxPayloadBytes");
    }
    if (payload_len > 0 && payload == nullptr) {
        return Status::Error(ErrorCode::kInvalidArg, "null payload with non-zero length");
    }

    UdsFrameHeader hdr{};
    hdr.magic = kUdsFrameMagic;
    hdr.version = kUdsProtocolVersion;
    hdr.frame_type = static_cast<uint8_t>(type);
    hdr.topic_id = static_cast<uint8_t>(topic);
    hdr.priority = static_cast<uint8_t>(priority);
    hdr.sender_proc = static_cast<uint8_t>(sender_proc);
    hdr.flags = 0;
    hdr.payload_len = static_cast<uint16_t>(payload_len);
    hdr.reserved = 0;
    hdr.seq = seq;

    out_bytes.resize(sizeof(UdsFrameHeader) + payload_len);
    std::memcpy(out_bytes.data(), &hdr, sizeof(UdsFrameHeader));
    if (payload_len > 0) {
        std::memcpy(out_bytes.data() + sizeof(UdsFrameHeader), payload, payload_len);
    }
    return Status::Ok();
}

UdsStreamParser::UdsStreamParser(std::size_t max_buffer_bytes)
    : max_buffer_bytes_(max_buffer_bytes) {
    buf_.reserve(4096U);
}

void UdsStreamParser::reset() noexcept {
    buf_.clear();
    read_pos_ = 0;
}

Status UdsStreamParser::feed(const uint8_t* data,
                             std::size_t len,
                             std::vector<UdsDecodedFrame>& out_frames) {
    if (len == 0) {
        return Status::Ok();
    }
    if (data == nullptr) {
        return Status::Error(ErrorCode::kInvalidArg, "null buffer fed to UdsStreamParser");
    }

    if (read_pos_ > 0 && (buf_.size() - read_pos_ + len > max_buffer_bytes_ || read_pos_ >= 4096U)) {
        const std::size_t remaining = buf_.size() - read_pos_;
        if (remaining > 0) {
            std::memmove(buf_.data(), buf_.data() + read_pos_, remaining);
        }
        buf_.resize(remaining);
        read_pos_ = 0;
    }

    if ((buf_.size() - read_pos_) + len > max_buffer_bytes_) {
        reset();
        return Status::Error(ErrorCode::kProtocolError, "UDS stream parser buffer overflow");
    }

    buf_.insert(buf_.end(), data, data + len);

    while ((buf_.size() - read_pos_) >= sizeof(UdsFrameHeader)) {
        UdsFrameHeader hdr{};
        std::memcpy(&hdr, buf_.data() + read_pos_, sizeof(UdsFrameHeader));
        const Status hdr_st = validateUdsHeader(hdr);
        if (!hdr_st.ok()) {
            reset();
            return hdr_st;
        }

        const std::size_t frame_bytes = sizeof(UdsFrameHeader) + static_cast<std::size_t>(hdr.payload_len);
        if ((buf_.size() - read_pos_) < frame_bytes) {
            break;  // 半包，等待后续 recv 补齐
        }

        UdsDecodedFrame frame{};
        frame.header = hdr;
        if (hdr.payload_len > 0) {
            const uint8_t* p = buf_.data() + read_pos_ + sizeof(UdsFrameHeader);
            frame.payload.assign(p, p + hdr.payload_len);
        }
        out_frames.push_back(std::move(frame));
        read_pos_ += frame_bytes;
    }

    if (read_pos_ == buf_.size()) {
        buf_.clear();
        read_pos_ = 0;
    }
    return Status::Ok();
}

UdsTxQueue::UdsTxQueue(std::size_t max_high_prio_frames) noexcept
    : max_high_prio_frames_(max_high_prio_frames == 0 ? 1U : max_high_prio_frames) {}

Status UdsTxQueue::enqueue(UdsPriority priority, TopicId topic, std::vector<uint8_t> frame_bytes) {
    if (priority == UdsPriority::kHigh) {
        if (high_prio_queue_.size() >= max_high_prio_frames_) {
            ++stats_.high_overflows;
            return Status::Error(ErrorCode::kQueueFull, "high-priority TX queue overflow");
        }
        high_prio_queue_.push_back(std::move(frame_bytes));
        ++stats_.high_enqueued;
        return Status::Ok();
    }

    const auto key = static_cast<uint8_t>(topic);
    auto it = normal_latest_.find(key);
    if (it != normal_latest_.end()) {
        it->second = std::move(frame_bytes);
        ++stats_.normal_overwritten;
    } else {
        normal_latest_.emplace(key, std::move(frame_bytes));
        normal_order_.push_back(key);
    }
    ++stats_.normal_enqueued;
    return Status::Ok();
}

void UdsTxQueue::prependHigh(std::vector<uint8_t> frame_bytes) {
    high_prio_queue_.push_front(std::move(frame_bytes));
    ++stats_.high_enqueued;
}

void UdsTxQueue::discardPartial() noexcept {
    partial_buf_.clear();
    partial_offset_ = 0;
}

bool UdsTxQueue::hasPending() const noexcept {
    return (partial_offset_ < partial_buf_.size()) || !high_prio_queue_.empty() ||
           !normal_latest_.empty();
}

bool UdsTxQueue::popNextFrame(std::vector<uint8_t>& out_frame) {
    if (!high_prio_queue_.empty()) {
        out_frame = std::move(high_prio_queue_.front());
        high_prio_queue_.pop_front();
        return true;
    }
    while (!normal_order_.empty()) {
        const uint8_t key = normal_order_.front();
        normal_order_.pop_front();
        auto it = normal_latest_.find(key);
        if (it != normal_latest_.end()) {
            out_frame = std::move(it->second);
            normal_latest_.erase(it);
            return true;
        }
    }
    return false;
}

Status UdsTxQueue::flushToFd(int fd, bool& out_would_block) {
    return flushWith(
        [fd](const uint8_t* ptr, std::size_t len) -> int64_t {
            while (true) {
                const ssize_t n = ::send(fd, ptr, len, MSG_NOSIGNAL | MSG_DONTWAIT);
                if (n > 0) {
                    return static_cast<int64_t>(n);
                }
                if (n < 0 && errno == EINTR) {
                    continue;
                }
                if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
                    return 0;
                }
                return -1;
            }
        },
        out_would_block);
}

void UdsTxQueue::clear() noexcept {
    partial_buf_.clear();
    partial_offset_ = 0;
    high_prio_queue_.clear();
    normal_order_.clear();
    normal_latest_.clear();
}

}  // namespace luma::core
