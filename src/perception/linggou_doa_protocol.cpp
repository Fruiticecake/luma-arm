#include "luma/perception/linggou_doa_protocol.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <utility>

namespace luma::perception::linggou {

namespace {

uint16_t readU16LE(const uint8_t* p) noexcept {
    return static_cast<uint16_t>(static_cast<uint16_t>(p[0]) |
                                 static_cast<uint16_t>(static_cast<uint16_t>(p[1]) << 8U));
}

void appendU16LE(std::vector<uint8_t>& out, uint16_t v) {
    out.push_back(static_cast<uint8_t>(v & 0xFFU));
    out.push_back(static_cast<uint8_t>((v >> 8U) & 0xFFU));
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 16U);
    for (unsigned char c : s) {
        switch (c) {
            case '"':
                out += "\\\"";
                break;
            case '\\':
                out += "\\\\";
                break;
            case '\b':
                out += "\\b";
                break;
            case '\f':
                out += "\\f";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (c < 0x20U) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", static_cast<unsigned int>(c));
                    out += buf;
                } else {
                    out.push_back(static_cast<char>(c));
                }
                break;
        }
    }
    return out;
}

void skipWs(const std::string& s, std::size_t& pos) noexcept {
    while (pos < s.size() && std::isspace(static_cast<unsigned char>(s[pos])) != 0) {
        ++pos;
    }
}

void appendUtf8(std::string& out, uint32_t cp) {
    if (cp <= 0x7FU) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FFU) {
        out.push_back(static_cast<char>(0xC0U | ((cp >> 6U) & 0x1FU)));
        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else if (cp <= 0xFFFFU) {
        out.push_back(static_cast<char>(0xE0U | ((cp >> 12U) & 0x0FU)));
        out.push_back(static_cast<char>(0x80U | ((cp >> 6U) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    } else if (cp <= 0x10FFFFU) {
        out.push_back(static_cast<char>(0xF0U | ((cp >> 18U) & 0x07U)));
        out.push_back(static_cast<char>(0x80U | ((cp >> 12U) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | ((cp >> 6U) & 0x3FU)));
        out.push_back(static_cast<char>(0x80U | (cp & 0x3FU)));
    }
}

bool parseHex4(const std::string& s, std::size_t pos, uint32_t& out) noexcept {
    if (pos + 4U > s.size()) {
        return false;
    }
    uint32_t val = 0;
    for (std::size_t i = 0; i < 4U; ++i) {
        const char ch = s[pos + i];
        val <<= 4U;
        if (ch >= '0' && ch <= '9') {
            val |= static_cast<uint32_t>(ch - '0');
        } else if (ch >= 'a' && ch <= 'f') {
            val |= static_cast<uint32_t>(ch - 'a' + 10);
        } else if (ch >= 'A' && ch <= 'F') {
            val |= static_cast<uint32_t>(ch - 'A' + 10);
        } else {
            return false;
        }
    }
    out = val;
    return true;
}

bool parseJsonString(const std::string& s, std::size_t& pos, std::string& out) {
    skipWs(s, pos);
    if (pos >= s.size() || s[pos] != '"') {
        return false;
    }
    ++pos;
    out.clear();
    while (pos < s.size()) {
        const char c = s[pos++];
        if (c == '"') {
            return true;
        }
        if (c == '\\') {
            if (pos >= s.size()) {
                return false;
            }
            const char esc = s[pos++];
            switch (esc) {
                case '"':
                    out.push_back('"');
                    break;
                case '\\':
                    out.push_back('\\');
                    break;
                case '/':
                    out.push_back('/');
                    break;
                case 'b':
                    out.push_back('\b');
                    break;
                case 'f':
                    out.push_back('\f');
                    break;
                case 'n':
                    out.push_back('\n');
                    break;
                case 'r':
                    out.push_back('\r');
                    break;
                case 't':
                    out.push_back('\t');
                    break;
                case 'u': {
                    uint32_t cp = 0;
                    if (!parseHex4(s, pos, cp)) {
                        return false;
                    }
                    pos += 4U;
                    if (cp >= 0xD800U && cp <= 0xDBFFU && pos + 6U <= s.size() &&
                        s[pos] == '\\' && s[pos + 1U] == 'u') {
                        uint32_t low = 0;
                        if (parseHex4(s, pos + 2U, low) && low >= 0xDC00U && low <= 0xDFFFU) {
                            pos += 6U;
                            cp = 0x10000U + (((cp - 0xD800U) << 10U) | (low - 0xDC00U));
                        }
                    }
                    appendUtf8(out, cp);
                    break;
                }
                default:
                    out.push_back(esc);
                    break;
            }
            continue;
        }
        out.push_back(c);
    }
    return false;
}

bool skipJsonValue(const std::string& s, std::size_t& pos, int depth = 0);

bool skipJsonObject(const std::string& s, std::size_t& pos, int depth) {
    if (depth > 16 || pos >= s.size() || s[pos] != '{') {
        return false;
    }
    ++pos;
    skipWs(s, pos);
    if (pos < s.size() && s[pos] == '}') {
        ++pos;
        return true;
    }
    std::string key;
    while (pos < s.size()) {
        if (!parseJsonString(s, pos, key)) {
            return false;
        }
        skipWs(s, pos);
        if (pos >= s.size() || s[pos] != ':') {
            return false;
        }
        ++pos;
        if (!skipJsonValue(s, pos, depth + 1)) {
            return false;
        }
        skipWs(s, pos);
        if (pos < s.size() && s[pos] == ',') {
            ++pos;
            continue;
        }
        if (pos < s.size() && s[pos] == '}') {
            ++pos;
            return true;
        }
        return false;
    }
    return false;
}

bool skipJsonArray(const std::string& s, std::size_t& pos, int depth) {
    if (depth > 16 || pos >= s.size() || s[pos] != '[') {
        return false;
    }
    ++pos;
    skipWs(s, pos);
    if (pos < s.size() && s[pos] == ']') {
        ++pos;
        return true;
    }
    while (pos < s.size()) {
        if (!skipJsonValue(s, pos, depth + 1)) {
            return false;
        }
        skipWs(s, pos);
        if (pos < s.size() && s[pos] == ',') {
            ++pos;
            continue;
        }
        if (pos < s.size() && s[pos] == ']') {
            ++pos;
            return true;
        }
        return false;
    }
    return false;
}

bool skipJsonValue(const std::string& s, std::size_t& pos, int depth) {
    skipWs(s, pos);
    if (pos >= s.size()) {
        return false;
    }
    const char c = s[pos];
    if (c == '"') {
        std::string tmp;
        return parseJsonString(s, pos, tmp);
    }
    if (c == '{') {
        return skipJsonObject(s, pos, depth);
    }
    if (c == '[') {
        return skipJsonArray(s, pos, depth);
    }
    if (c == 't' && s.compare(pos, 4U, "true") == 0) {
        pos += 4U;
        return true;
    }
    if (c == 'f' && s.compare(pos, 5U, "false") == 0) {
        pos += 5U;
        return true;
    }
    if (c == 'n' && s.compare(pos, 4U, "null") == 0) {
        pos += 4U;
        return true;
    }
    // Number
    const char* begin = s.c_str() + pos;
    char* end = nullptr;
    (void)std::strtod(begin, &end);
    if (end == begin) {
        return false;
    }
    pos = static_cast<std::size_t>(end - s.c_str());
    return true;
}

bool parseJsonNumber(const std::string& s, std::size_t& pos, double& out) noexcept {
    skipWs(s, pos);
    if (pos >= s.size()) {
        return false;
    }
    const char* begin = s.c_str() + pos;
    char* end = nullptr;
    const double val = std::strtod(begin, &end);
    if (end == begin || !std::isfinite(val)) {
        return false;
    }
    pos = static_cast<std::size_t>(end - s.c_str());
    out = val;
    return true;
}

// 查找 JSON 对象顶层某字段的值起止偏移（[val_begin, val_end)）。
bool findTopLevelField(const std::string& obj_json,
                       const char* target_key,
                       std::size_t& out_val_begin,
                       std::size_t& out_val_end) {
    std::size_t pos = 0;
    skipWs(obj_json, pos);
    if (pos >= obj_json.size() || obj_json[pos] != '{') {
        return false;
    }
    ++pos;
    skipWs(obj_json, pos);
    if (pos < obj_json.size() && obj_json[pos] == '}') {
        return false;
    }

    std::string key;
    while (pos < obj_json.size()) {
        if (!parseJsonString(obj_json, pos, key)) {
            return false;
        }
        skipWs(obj_json, pos);
        if (pos >= obj_json.size() || obj_json[pos] != ':') {
            return false;
        }
        ++pos;
        skipWs(obj_json, pos);
        const std::size_t val_begin = pos;
        if (!skipJsonValue(obj_json, pos, 1)) {
            return false;
        }
        const std::size_t val_end = pos;
        if (key == target_key) {
            out_val_begin = val_begin;
            out_val_end = val_end;
            return true;
        }
        skipWs(obj_json, pos);
        if (pos < obj_json.size() && obj_json[pos] == ',') {
            ++pos;
            continue;
        }
        if (pos < obj_json.size() && obj_json[pos] == '}') {
            return false;
        }
        return false;
    }
    return false;
}

bool extractStringField(const std::string& obj_json, const char* key, std::string& out) {
    std::size_t vb = 0;
    std::size_t ve = 0;
    if (!findTopLevelField(obj_json, key, vb, ve)) {
        return false;
    }
    std::size_t p = vb;
    return parseJsonString(obj_json, p, out);
}

bool extractNumberField(const std::string& obj_json, const char* key, double& out) {
    std::size_t vb = 0;
    std::size_t ve = 0;
    if (!findTopLevelField(obj_json, key, vb, ve)) {
        return false;
    }
    if (vb < obj_json.size() && obj_json[vb] == '"') {
        std::string s;
        std::size_t p = vb;
        if (!parseJsonString(obj_json, p, s)) {
            return false;
        }
        std::size_t sp = 0;
        return parseJsonNumber(s, sp, out);
    }
    std::size_t p = vb;
    return parseJsonNumber(obj_json, p, out);
}

bool extractNestedObjectOrJsonString(const std::string& obj_json,
                                     const char* key,
                                     std::string& out_obj_json) {
    std::size_t vb = 0;
    std::size_t ve = 0;
    if (!findTopLevelField(obj_json, key, vb, ve)) {
        return false;
    }
    if (vb >= obj_json.size()) {
        return false;
    }
    if (obj_json[vb] == '{') {
        out_obj_json = obj_json.substr(vb, ve - vb);
        return true;
    }
    if (obj_json[vb] == '"') {
        std::string unescaped;
        std::size_t p = vb;
        if (parseJsonString(obj_json, p, unescaped)) {
            std::size_t up = 0;
            skipWs(unescaped, up);
            if (up < unescaped.size() && unescaped[up] == '{') {
                out_obj_json = std::move(unescaped);
                return true;
            }
        }
    }
    return false;
}

void mergeWakeupFieldsFromObject(const std::string& obj_json,
                                 bool& has_angle,
                                 WakeupEvent& out) {
    double v = 0.0;
    if (extractNumberField(obj_json, "angle", v)) {
        float norm = std::fmod(static_cast<float>(v), 360.0f);
        if (norm < 0.0f) {
            norm += 360.0f;
        }
        if (norm >= 360.0f) {
            norm = 0.0f;
        }
        out.angle_deg = norm;
        has_angle = true;
    }
    if (extractNumberField(obj_json, "beam", v)) {
        out.beam = static_cast<int>(std::lround(v));
    }
    if (extractNumberField(obj_json, "physical", v)) {
        out.physical = static_cast<int>(std::lround(v));
    }
    if (extractNumberField(obj_json, "score", v) ||
        extractNumberField(obj_json, "confidence", v)) {
        out.score = static_cast<float>(v);
        out.has_score = true;
    }
    std::string kw;
    if (extractStringField(obj_json, "keyword", kw) && !kw.empty()) {
        out.keyword = std::move(kw);
    } else if (out.keyword.empty() && extractStringField(obj_json, "result", kw) && !kw.empty()) {
        out.keyword = std::move(kw);
    }
}

}  // namespace

uint8_t computeChecksum(const uint8_t* data, std::size_t len) noexcept {
    uint32_t sum = 0;
    if (data != nullptr) {
        for (std::size_t i = 0; i < len; ++i) {
            sum += data[i];
        }
    }
    return static_cast<uint8_t>(((~sum) + 1U) & 0xFFU);
}

std::vector<uint8_t> encodeFrame(uint8_t msg_type, uint16_t msg_id,
                                 const uint8_t* payload, std::size_t payload_len) {
    if (payload_len > kMaxSpecPayloadLen || (payload_len > 0U && payload == nullptr)) {
        return {};
    }
    std::vector<uint8_t> out;
    out.reserve(kHeaderSize + payload_len + 1U);
    out.push_back(kSyncHeader);
    out.push_back(kUserId);
    out.push_back(msg_type);
    appendU16LE(out, static_cast<uint16_t>(payload_len));
    appendU16LE(out, msg_id);
    if (payload_len > 0U) {
        out.insert(out.end(), payload, payload + payload_len);
    }
    out.push_back(computeChecksum(out.data(), out.size()));
    return out;
}

std::vector<uint8_t> encodeHandshakeAck(uint16_t handshake_msg_id) {
    const uint8_t kAckPayload[4] = {0xA5, 0x00, 0x00, 0x00};
    return encodeFrame(kHandshakeAck, handshake_msg_id, kAckPayload, sizeof(kAckPayload));
}

std::vector<uint8_t> encodeGetVersion(uint16_t msg_id) {
    return encodeJsonFrame(kUserData, msg_id, R"({"type":"version"})");
}

std::vector<uint8_t> encodeSetBeam(uint16_t msg_id, int beam) {
    if (beam < 0 || beam > 5) {
        return {};
    }
    const std::string json =
        std::string(R"({"type":"manual_wakeup","content":{"beam":)") + std::to_string(beam) + "}}";
    return encodeJsonFrame(kUserData, msg_id, json);
}

core::Status encodeSetWakeupKeyword(uint16_t msg_id,
                                    const std::string& keyword,
                                    int threshold,
                                    std::vector<uint8_t>& out_frame) {
    out_frame.clear();
    if (keyword.empty()) {
        return core::Status::Error(core::ErrorCode::kInvalidArg, "Wakeup keyword cannot be empty");
    }
    if (threshold < kMinWakeupThreshold || threshold > kMaxWakeupThreshold) {
        return core::Status::Error(core::ErrorCode::kInvalidArg,
                                   "Wakeup threshold must be in [500, 1500]");
    }
    // 硬件红线：threshold 必须以 JSON 字符串传递（例如 "700"），传数字会导致 R329 卡死！
    const std::string json = std::string(R"({"type":"wakeup_keywords","content":{"keyword":")") +
                             jsonEscape(keyword) + R"(","threshold":")" +
                             std::to_string(threshold) + R"("}})";
    out_frame = encodeJsonFrame(kUserData, msg_id, json);
    if (out_frame.empty()) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "Failed to encode wakeup_keywords frame");
    }
    return core::Status::Ok();
}

core::Status parseWakeupEventJson(const std::string& json_text, WakeupEvent& out) {
    out = WakeupEvent{};
    out.raw_json = json_text;

    std::size_t pos = 0;
    skipWs(json_text, pos);
    if (pos >= json_text.size() || json_text[pos] != '{') {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "Wakeup payload is not a JSON object");
    }

    (void)extractStringField(json_text, "type", out.event_type);

    bool has_angle = false;
    // 1. 根层兜底提取
    mergeWakeupFieldsFromObject(json_text, has_angle, out);

    // 2. content 层（对象或转义字符串）
    std::string content_obj;
    if (extractNestedObjectOrJsonString(json_text, "content", content_obj)) {
        mergeWakeupFieldsFromObject(content_obj, has_angle, out);

        // 3. content.info 层（实机 circle6:1.9.6.f8ef651 为双层转义 JSON 字符串）
        std::string info_obj;
        if (extractNestedObjectOrJsonString(content_obj, "info", info_obj)) {
            mergeWakeupFieldsFromObject(info_obj, has_angle, out);

            std::string ivw_obj;
            if (extractNestedObjectOrJsonString(info_obj, "ivw", ivw_obj)) {
                mergeWakeupFieldsFromObject(ivw_obj, has_angle, out);
            }
        }
    }

    if (out.beam < 0 && out.physical >= 0) {
        out.beam = out.physical;
    }

    if (!has_angle) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "Wakeup JSON missing numeric 'angle' field");
    }
    return core::Status::Ok();
}

core::Status parseUserAckJson(const std::string& json_text, UserAck& out) {
    out = UserAck{};
    out.raw_json = json_text;

    double code_val = 0.0;
    if (!extractNumberField(json_text, "code", code_val)) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "User ack JSON missing 'code' field");
    }
    out.code = static_cast<int>(std::lround(code_val));
    (void)extractStringField(json_text, "content", out.content);
    return core::Status::Ok();
}

void FrameParser::reset() noexcept {
    buf_.clear();
    candidate_since_ms_ = -1;
}

bool FrameParser::isKnownMsgType(uint8_t msg_type) const noexcept {
    switch (msg_type) {
        case kHandshake:
        case kWakeupEvent:
        case kUserData:
        case kHandshakeAck:
            return true;
        case kAudioData:
            return cfg_.allow_audio_frames;
        default:
            return false;
    }
}

void FrameParser::slideOneByte() noexcept {
    if (!buf_.empty()) {
        buf_.erase(buf_.begin());
    }
    candidate_since_ms_ = -1;
}

std::size_t FrameParser::feed(const uint8_t* data, std::size_t len,
                              std::vector<Frame>& out_frames,
                              core::SteadyMs now_ms) {
    if (data != nullptr && len > 0U) {
        if (buf_.size() + len > cfg_.max_buffer_bytes) {
            const std::size_t excess = (buf_.size() + len) - cfg_.max_buffer_bytes;
            const std::size_t drop_from_buf = std::min(excess, buf_.size());
            if (drop_from_buf > 0U) {
                buf_.erase(buf_.begin(),
                           buf_.begin() + static_cast<std::ptrdiff_t>(drop_from_buf));
                stats_.buffer_overflow_drops += drop_from_buf;
                candidate_since_ms_ = -1;
            }
            if (len > cfg_.max_buffer_bytes) {
                const std::size_t skip = len - cfg_.max_buffer_bytes;
                data += skip;
                len -= skip;
                stats_.buffer_overflow_drops += skip;
            }
        }
        buf_.insert(buf_.end(), data, data + len);
    }
    return drainBuffer(out_frames, now_ms);
}

std::size_t FrameParser::flushStale(core::SteadyMs now_ms, std::vector<Frame>& out_frames) {
    return drainBuffer(out_frames, now_ms);
}

std::size_t FrameParser::drainBuffer(std::vector<Frame>& out_frames, core::SteadyMs now_ms) {
    std::size_t parsed = 0;

    while (!buf_.empty()) {
        // 1. 滑动寻找同步头 0xA5，跳过前置 R329 ASCII 内核日志噪音
        const auto sync_it = std::find(buf_.begin(), buf_.end(), kSyncHeader);
        if (sync_it == buf_.end()) {
            stats_.noise_bytes_skipped += buf_.size();
            buf_.clear();
            candidate_since_ms_ = -1;
            break;
        }
        if (sync_it != buf_.begin()) {
            const auto skipped = static_cast<std::size_t>(sync_it - buf_.begin());
            stats_.noise_bytes_skipped += skipped;
            buf_.erase(buf_.begin(), sync_it);
            candidate_since_ms_ = -1;
        }

        // 2. 等待至少 2 字节确认 UserID == 0x01
        if (buf_.size() < 2U) {
            break;
        }
        if (buf_[1] != kUserId) {
            ++stats_.invalid_header_resyncs;
            ++stats_.noise_bytes_skipped;
            slideOneByte();
            continue;
        }

        // 3. 等待完整 7 字节头部
        if (buf_.size() < kHeaderSize) {
            if (now_ms > 0) {
                if (candidate_since_ms_ < 0) {
                    candidate_since_ms_ = now_ms;
                } else if (cfg_.stale_frame_timeout_ms > 0 &&
                           (now_ms - candidate_since_ms_) > cfg_.stale_frame_timeout_ms) {
                    ++stats_.stale_frame_resyncs;
                    ++stats_.noise_bytes_skipped;
                    slideOneByte();
                    continue;
                }
            }
            break;
        }

        const uint8_t msg_type = buf_[2];
        const uint16_t msg_len = readU16LE(buf_.data() + 3);
        const uint16_t msg_id = readU16LE(buf_.data() + 5);

        // 4. 头部语义合理性校验，防止噪声伪造 0xA5 0x01 拖死后续真实帧
        bool header_plausible = isKnownMsgType(msg_type) && (msg_len <= cfg_.max_payload_len);
        if (header_plausible && (msg_type == kHandshake || msg_type == kHandshakeAck)) {
            header_plausible = (msg_len == 4U);
        }
        if (header_plausible && (msg_type == kWakeupEvent || msg_type == kUserData)) {
            header_plausible = (msg_len >= 2U);
        }
        if (!header_plausible) {
            ++stats_.invalid_header_resyncs;
            ++stats_.noise_bytes_skipped;
            slideOneByte();
            continue;
        }

        // 若已有第 1 个载荷字节，尽早核验首字节特征（JSON 必以 '{' 开头，握手必以 0xA5 开头）
        if (buf_.size() > kHeaderSize && msg_len > 0U) {
            const uint8_t first_payload = buf_[kHeaderSize];
            if ((msg_type == kHandshake || msg_type == kHandshakeAck) && first_payload != 0xA5U) {
                ++stats_.invalid_header_resyncs;
                ++stats_.noise_bytes_skipped;
                slideOneByte();
                continue;
            }
            if ((msg_type == kWakeupEvent || msg_type == kUserData) && first_payload != '{') {
                ++stats_.invalid_header_resyncs;
                ++stats_.noise_bytes_skipped;
                slideOneByte();
                continue;
            }
        }

        const std::size_t total_len = kHeaderSize + static_cast<std::size_t>(msg_len) + 1U;
        if (buf_.size() < total_len) {
            if (now_ms > 0) {
                if (candidate_since_ms_ < 0) {
                    candidate_since_ms_ = now_ms;
                } else if (cfg_.stale_frame_timeout_ms > 0 &&
                           (now_ms - candidate_since_ms_) > cfg_.stale_frame_timeout_ms) {
                    ++stats_.stale_frame_resyncs;
                    ++stats_.noise_bytes_skipped;
                    slideOneByte();
                    continue;
                }
            }
            break;
        }

        // 5. 补码校验和检验；失败只滑过 1 字节，绝不吞掉内嵌真实帧
        const uint8_t expected_cs = computeChecksum(buf_.data(), kHeaderSize + msg_len);
        const uint8_t actual_cs = buf_[kHeaderSize + msg_len];
        if (actual_cs != expected_cs) {
            ++stats_.checksum_errors;
            ++stats_.noise_bytes_skipped;
            slideOneByte();
            continue;
        }

        Frame f{};
        f.msg_type = msg_type;
        f.msg_id = msg_id;
        f.payload.assign(buf_.begin() + static_cast<std::ptrdiff_t>(kHeaderSize),
                         buf_.begin() + static_cast<std::ptrdiff_t>(kHeaderSize + msg_len));
        out_frames.push_back(std::move(f));
        ++parsed;
        ++stats_.frames_parsed;

        buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(total_len));
        candidate_since_ms_ = -1;
    }

    return parsed;
}

}  // namespace luma::perception::linggou
