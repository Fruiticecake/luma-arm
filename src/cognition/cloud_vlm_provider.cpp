#include "luma/cognition/cloud_vlm_provider.hpp"

#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>
#include <vector>

#if defined(__unix__) || defined(__APPLE__)
#include <fcntl.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>
#endif

namespace luma::cognition {

namespace {

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 16);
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
                if (c < 0x20) {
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

void skipWs(const std::string& s, std::size_t& pos) {
    while (pos < s.size() && std::isspace(static_cast<unsigned char>(s[pos]))) {
        ++pos;
    }
}

void appendUtf8(std::string& out, uint32_t cp) {
    if (cp <= 0x7Fu) {
        out.push_back(static_cast<char>(cp));
    } else if (cp <= 0x7FFu) {
        out.push_back(static_cast<char>(0xC0u | ((cp >> 6) & 0x1Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0xFFFFu) {
        out.push_back(static_cast<char>(0xE0u | ((cp >> 12) & 0x0Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    } else if (cp <= 0x10FFFFu) {
        out.push_back(static_cast<char>(0xF0u | ((cp >> 18) & 0x07u)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 12) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | ((cp >> 6) & 0x3Fu)));
        out.push_back(static_cast<char>(0x80u | (cp & 0x3Fu)));
    }
}

bool parseHex4(const std::string& s, std::size_t pos, uint32_t& out) {
    if (pos + 4 > s.size()) {
        return false;
    }
    uint32_t val = 0;
    for (std::size_t i = 0; i < 4; ++i) {
        const char ch = s[pos + i];
        val <<= 4;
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

bool parseJsonStringAt(const std::string& s, std::size_t& pos, std::string& out) {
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
                    pos += 4;
                    if (cp >= 0xD800u && cp <= 0xDBFFu && pos + 6 <= s.size() &&
                        s[pos] == '\\' && s[pos + 1] == 'u') {
                        uint32_t low = 0;
                        if (parseHex4(s, pos + 2, low) && low >= 0xDC00u && low <= 0xDFFFu) {
                            pos += 6;
                            cp = 0x10000u + (((cp - 0xD800u) << 10) | (low - 0xDC00u));
                        }
                    }
                    appendUtf8(out, cp);
                    break;
                }
                default:
                    out.push_back(esc);
                    break;
            }
        } else {
            out.push_back(c);
        }
    }
    return false;
}

bool skipJsonValue(const std::string& s, std::size_t& pos) {
    skipWs(s, pos);
    if (pos >= s.size()) {
        return false;
    }
    const char c = s[pos];
    if (c == '"') {
        std::string tmp;
        return parseJsonStringAt(s, pos, tmp);
    }
    if (c == '{' || c == '[') {
        const char open = c;
        const char close = (open == '{') ? '}' : ']';
        int depth = 0;
        while (pos < s.size()) {
            const char cur = s[pos];
            if (cur == '"') {
                std::string tmp;
                if (!parseJsonStringAt(s, pos, tmp)) {
                    return false;
                }
                continue;
            }
            if (cur == open) {
                ++depth;
            } else if (cur == close) {
                --depth;
                ++pos;
                if (depth == 0) {
                    return true;
                }
                continue;
            }
            ++pos;
        }
        return false;
    }
    while (pos < s.size()) {
        const char cur = s[pos];
        if (cur == ',' || cur == '}' || cur == ']' ||
            std::isspace(static_cast<unsigned char>(cur))) {
            return true;
        }
        ++pos;
    }
    return true;
}

// 在一个 JSON 对象区间 [obj_start, obj_end) 顶层查找 key，返回其值切片 [val_start, val_end)
bool findTopLevelKeySlice(const std::string& json,
                          std::size_t obj_start,
                          const std::string& target_key,
                          std::size_t& val_start,
                          std::size_t& val_end) {
    std::size_t pos = obj_start;
    skipWs(json, pos);
    if (pos >= json.size() || json[pos] != '{') {
        return false;
    }
    ++pos;

    while (pos < json.size()) {
        skipWs(json, pos);
        if (pos >= json.size()) {
            return false;
        }
        if (json[pos] == '}') {
            return false;
        }
        if (json[pos] == ',') {
            ++pos;
            continue;
        }
        std::string key;
        if (!parseJsonStringAt(json, pos, key)) {
            return false;
        }
        skipWs(json, pos);
        if (pos >= json.size() || json[pos] != ':') {
            return false;
        }
        ++pos;
        skipWs(json, pos);
        const std::size_t v_begin = pos;
        if (!skipJsonValue(json, pos)) {
            return false;
        }
        const std::size_t v_end = pos;
        if (key == target_key) {
            val_start = v_begin;
            val_end = v_end;
            return true;
        }
    }
    return false;
}

bool extractFirstArrayElemStart(const std::string& json,
                                std::size_t arr_start,
                                std::size_t& elem_start) {
    std::size_t pos = arr_start;
    skipWs(json, pos);
    if (pos >= json.size() || json[pos] != '[') {
        return false;
    }
    ++pos;
    skipWs(json, pos);
    if (pos >= json.size() || json[pos] == ']') {
        return false;
    }
    elem_start = pos;
    return true;
}

bool extractStringField(const std::string& json,
                        std::size_t obj_start,
                        const std::string& key,
                        std::string& out) {
    std::size_t vb = 0;
    std::size_t ve = 0;
    if (!findTopLevelKeySlice(json, obj_start, key, vb, ve)) {
        return false;
    }
    std::size_t pos = vb;
    return parseJsonStringAt(json, pos, out);
}

bool extractBoolField(const std::string& json,
                      std::size_t obj_start,
                      const std::string& key,
                      bool& out) {
    std::size_t vb = 0;
    std::size_t ve = 0;
    if (!findTopLevelKeySlice(json, obj_start, key, vb, ve)) {
        return false;
    }
    const std::string tok = json.substr(vb, ve - vb);
    if (tok == "true") {
        out = true;
        return true;
    }
    if (tok == "false") {
        out = false;
        return true;
    }
    return false;
}

bool extractDoubleField(const std::string& json,
                        std::size_t obj_start,
                        const std::string& key,
                        double& out) {
    std::size_t vb = 0;
    std::size_t ve = 0;
    if (!findTopLevelKeySlice(json, obj_start, key, vb, ve)) {
        return false;
    }
    const std::string tok = json.substr(vb, ve - vb);
    if (tok.empty() || tok == "null" || tok[0] == '"' || tok[0] == '{' || tok[0] == '[') {
        return false;
    }
    char* endptr = nullptr;
    errno = 0;
    const double val = std::strtod(tok.c_str(), &endptr);
    if (errno != 0 || endptr == tok.c_str() || *endptr != '\0') {
        return false;
    }
    out = val;
    return true;
}

std::string stripMarkdownCodeFence(std::string text) {
    std::size_t start = 0;
    skipWs(text, start);
    if (text.compare(start, 3, "```") == 0) {
        const std::size_t nl = text.find('\n', start);
        if (nl != std::string::npos) {
            start = nl + 1;
        }
        const std::size_t end_fence = text.rfind("```");
        if (end_fence != std::string::npos && end_fence > start) {
            return text.substr(start, end_fence - start);
        }
    }
    return text.substr(start);
}

bool mapIntentString(const std::string& intent_str, ModelIntent& out) {
    if (intent_str == "confirm_reading") {
        out = ModelIntent::kConfirmReading;
        return true;
    }
    if (intent_str == "deny_playing_phone") {
        out = ModelIntent::kDenyPlayingPhone;
        return true;
    }
    if (intent_str == "stop_assist") {
        out = ModelIntent::kStopAssist;
        return true;
    }
    if (intent_str == "general_chat_reply") {
        out = ModelIntent::kGeneralChatReply;
        return true;
    }
    if (intent_str == "none") {
        out = ModelIntent::kNone;
        return true;
    }
    return false;
}

#if defined(__unix__) || defined(__APPLE__)
class SubprocessCurlHttpClient final : public IHttpClient {
public:
    core::Status postJson(const std::string& url,
                          const std::vector<std::pair<std::string, std::string>>& headers,
                          const std::string& json_body,
                          uint32_t connect_timeout_ms,
                          uint32_t total_timeout_ms,
                          HttpResponse& out_resp) override {
        out_resp = HttpResponse{};

        char tmp_path[] = "/tmp/luma_vlm_req_XXXXXX";
        const int body_fd = ::mkstemp(tmp_path);
        if (body_fd < 0) {
            return core::Status::Error(core::ErrorCode::kIoError,
                                       "failed to create temp file for VLM request");
        }

        std::size_t written = 0;
        while (written < json_body.size()) {
            const ssize_t n =
                ::write(body_fd, json_body.data() + written, json_body.size() - written);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                ::close(body_fd);
                ::unlink(tmp_path);
                return core::Status::Error(core::ErrorCode::kIoError,
                                           "failed to write VLM request payload");
            }
            written += static_cast<std::size_t>(n);
        }
        ::close(body_fd);

        int stdin_pipe[2] = {-1, -1};
        int stdout_pipe[2] = {-1, -1};
        if (::pipe(stdin_pipe) != 0) {
            ::unlink(tmp_path);
            return core::Status::Error(core::ErrorCode::kIoError, "pipe(stdin) failed");
        }
        if (::pipe(stdout_pipe) != 0) {
            ::close(stdin_pipe[0]);
            ::close(stdin_pipe[1]);
            ::unlink(tmp_path);
            return core::Status::Error(core::ErrorCode::kIoError, "pipe(stdout) failed");
        }

        // 通过 curl --config - 传递 URL / Header / 超时，避免密钥暴露在 argv/ps 中
        std::ostringstream cfg_oss;
        cfg_oss << "url = \"" << url << "\"\n";
        cfg_oss << "request = \"POST\"\n";
        cfg_oss << "silent\n";
        cfg_oss << "show-error\n";
        const double conn_sec = static_cast<double>(connect_timeout_ms) / 1000.0;
        const double max_sec = static_cast<double>(total_timeout_ms) / 1000.0;
        cfg_oss << "connect-timeout = " << (conn_sec > 0.1 ? conn_sec : 0.5) << "\n";
        cfg_oss << "max-time = " << (max_sec > 0.1 ? max_sec : 1.0) << "\n";
        for (const auto& kv : headers) {
            cfg_oss << "header = \"" << kv.first << ": " << kv.second << "\"\n";
        }
        cfg_oss << "data-binary = \"@" << tmp_path << "\"\n";
        cfg_oss << "write-out = \"\\n__LUMA_HTTP_STATUS__:%{http_code}\"\n";
        const std::string cfg_text = cfg_oss.str();

        const pid_t pid = ::fork();
        if (pid < 0) {
            ::close(stdin_pipe[0]);
            ::close(stdin_pipe[1]);
            ::close(stdout_pipe[0]);
            ::close(stdout_pipe[1]);
            ::unlink(tmp_path);
            return core::Status::Error(core::ErrorCode::kIoError, "fork() failed");
        }

        if (pid == 0) {
            ::dup2(stdin_pipe[0], STDIN_FILENO);
            ::dup2(stdout_pipe[1], STDOUT_FILENO);
            ::close(stdin_pipe[0]);
            ::close(stdin_pipe[1]);
            ::close(stdout_pipe[0]);
            ::close(stdout_pipe[1]);

            const char* argv[] = {"curl", "--config", "-", nullptr};
            ::execvp("curl", const_cast<char* const*>(argv));
            ::_exit(127);
        }

        ::close(stdin_pipe[0]);
        ::close(stdout_pipe[1]);

        std::size_t cfg_written = 0;
        while (cfg_written < cfg_text.size()) {
            const ssize_t n = ::write(stdin_pipe[1], cfg_text.data() + cfg_written,
                                      cfg_text.size() - cfg_written);
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            cfg_written += static_cast<std::size_t>(n);
        }
        ::close(stdin_pipe[1]);

        std::string raw_stdout;
        char buf[4096];
        while (true) {
            const ssize_t n = ::read(stdout_pipe[0], buf, sizeof(buf));
            if (n < 0) {
                if (errno == EINTR) {
                    continue;
                }
                break;
            }
            if (n == 0) {
                break;
            }
            raw_stdout.append(buf, static_cast<std::size_t>(n));
        }
        ::close(stdout_pipe[0]);

        int wait_status = 0;
        while (::waitpid(pid, &wait_status, 0) < 0) {
            if (errno != EINTR) {
                break;
            }
        }
        ::unlink(tmp_path);

        if (!WIFEXITED(wait_status)) {
            return core::Status::Error(core::ErrorCode::kIoError, "curl terminated abnormally");
        }
        const int exit_code = WEXITSTATUS(wait_status);
        if (exit_code == 28) {
            return core::Status::Error(core::ErrorCode::kTimeout, "curl request timed out");
        }
        if (exit_code != 0) {
            return core::Status::Error(core::ErrorCode::kIoError,
                                       "curl exited with code " + std::to_string(exit_code));
        }

        const std::string marker = "\n__LUMA_HTTP_STATUS__:";
        const std::size_t marker_pos = raw_stdout.rfind(marker);
        if (marker_pos == std::string::npos) {
            return core::Status::Error(core::ErrorCode::kProtocolError,
                                       "missing HTTP status trailer");
        }

        out_resp.body = raw_stdout.substr(0, marker_pos);
        const std::string code_str = raw_stdout.substr(marker_pos + marker.size());
        out_resp.status_code = std::atoi(code_str.c_str());
        return core::Status::Ok();
    }
};
#endif

}  // namespace

std::shared_ptr<IHttpClient> makeDefaultHttpClient() {
#if defined(__unix__) || defined(__APPLE__)
    return std::make_shared<SubprocessCurlHttpClient>();
#else
    return nullptr;
#endif
}

CloudVlmProvider::CloudVlmProvider(CloudVlmConfig cfg, std::shared_ptr<IHttpClient> http_client)
    : cfg_(std::move(cfg)),
      http_client_(http_client ? std::move(http_client) : makeDefaultHttpClient()) {}

std::string CloudVlmProvider::resolveApiKey() const {
    if (!cfg_.api_key_override.empty()) {
        return cfg_.api_key_override;
    }
    if (cfg_.api_key_env.empty()) {
        return {};
    }
    const char* env_val = std::getenv(cfg_.api_key_env.c_str());
    return (env_val != nullptr) ? std::string(env_val) : std::string{};
}

bool CloudVlmProvider::isAvailable() const noexcept {
    return http_client_ != nullptr && !resolveApiKey().empty();
}

std::string CloudVlmProvider::buildRequestJson(const CloudVlmConfig& cfg,
                                               const ModelRequest& req) {
    std::ostringstream sys_prompt;
    sys_prompt << "You are the cognition advisor for Luma bedside robotic lamp. "
               << "Output ONLY a strict JSON object with fields: "
               << "intent (one of: confirm_reading, deny_playing_phone, stop_assist, "
               << "general_chat_reply, none), confidence (0..1), suggest_move (bool), "
               << "suggested_lamp_pose ({x_mm,y_mm,z_mm,pitch_deg,roll_deg,claw_deg}), "
               << "suggested_light_percent (0..100), reply_tts (short Chinese string), rationale. ";
    if (!req.physical_constraints_prompt.empty()) {
        sys_prompt << req.physical_constraints_prompt;
    }

    std::ostringstream usr_prompt;
    usr_prompt << "trigger_reason=" << req.trigger_reason
               << ", has_person=" << static_cast<int>(req.scene_state.has_person)
               << ", has_book=" << static_cast<int>(req.scene_state.has_book)
               << ", has_phone=" << static_cast<int>(req.scene_state.has_phone)
               << ", reading_debounced=" << static_cast<int>(req.scene_state.reading_debounced)
               << ", ambient_lux=" << req.scene_state.ambient_lux;
    if (!req.user_utterance.empty()) {
        usr_prompt << ", user_utterance=\"" << req.user_utterance << "\"";
    }

    std::ostringstream body;
    body << "{"
         << "\"model\":\"" << jsonEscape(cfg.model_name) << "\","
         << "\"temperature\":" << cfg.temperature << ","
         << "\"max_tokens\":" << cfg.max_tokens << ","
         << "\"response_format\":{\"type\":\"json_object\"},"
         << "\"messages\":["
         << "{\"role\":\"system\",\"content\":\"" << jsonEscape(sys_prompt.str()) << "\"},"
         << "{\"role\":\"user\",\"content\":\"" << jsonEscape(usr_prompt.str()) << "\"}"
         << "]"
         << "}";
    return body.str();
}

core::Status CloudVlmProvider::parseResponseBody(const std::string& raw_body,
                                                 StructuredDecision& out_decision) {
    out_decision = StructuredDecision{};

    std::size_t root = 0;
    skipWs(raw_body, root);
    if (root >= raw_body.size() || raw_body[root] != '{') {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "VLM response is not a JSON object");
    }

    std::string decision_json;
    std::size_t choices_vb = 0;
    std::size_t choices_ve = 0;
    if (findTopLevelKeySlice(raw_body, root, "choices", choices_vb, choices_ve)) {
        std::size_t elem0 = 0;
        if (!extractFirstArrayElemStart(raw_body, choices_vb, elem0)) {
            return core::Status::Error(core::ErrorCode::kProtocolError, "empty choices array");
        }
        std::size_t msg_vb = 0;
        std::size_t msg_ve = 0;
        if (!findTopLevelKeySlice(raw_body, elem0, "message", msg_vb, msg_ve)) {
            return core::Status::Error(core::ErrorCode::kProtocolError,
                                       "missing choices[0].message");
        }
        std::string content;
        if (!extractStringField(raw_body, msg_vb, "content", content)) {
            return core::Status::Error(core::ErrorCode::kProtocolError,
                                       "missing choices[0].message.content");
        }
        decision_json = stripMarkdownCodeFence(std::move(content));
    } else {
        decision_json = raw_body;
    }

    std::size_t dec_root = 0;
    skipWs(decision_json, dec_root);
    if (dec_root >= decision_json.size() || decision_json[dec_root] != '{') {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "decision content is not a JSON object");
    }

    std::string intent_str;
    if (!extractStringField(decision_json, dec_root, "intent", intent_str) ||
        !mapIntentString(intent_str, out_decision.intent)) {
        return core::Status::Error(core::ErrorCode::kProtocolError,
                                   "missing or unknown structured intent");
    }

    double num = 0.0;
    if (extractDoubleField(decision_json, dec_root, "confidence", num)) {
        out_decision.confidence = static_cast<float>(num);
    }
    bool bval = false;
    if (extractBoolField(decision_json, dec_root, "suggest_move", bval)) {
        out_decision.suggest_move = bval;
    }
    if (extractDoubleField(decision_json, dec_root, "suggested_light_percent", num)) {
        const long clamped =
            (num < 0.0) ? 0L : ((num > 100.0) ? 100L : static_cast<long>(num));
        out_decision.suggested_light_percent = static_cast<uint8_t>(clamped);
    }
    if (extractDoubleField(decision_json, dec_root, "suggested_duration_ms", num)) {
        const long clamped =
            (num < 0.0) ? 0L : ((num > 65535.0) ? 65535L : static_cast<long>(num));
        out_decision.suggested_duration_ms = static_cast<uint16_t>(clamped);
    }

    std::size_t pose_vb = 0;
    std::size_t pose_ve = 0;
    if (findTopLevelKeySlice(decision_json, dec_root, "suggested_lamp_pose", pose_vb, pose_ve)) {
        if (extractDoubleField(decision_json, pose_vb, "x_mm", num)) {
            out_decision.suggested_lamp_pose.x_mm = static_cast<float>(num);
        }
        if (extractDoubleField(decision_json, pose_vb, "y_mm", num)) {
            out_decision.suggested_lamp_pose.y_mm = static_cast<float>(num);
        }
        if (extractDoubleField(decision_json, pose_vb, "z_mm", num)) {
            out_decision.suggested_lamp_pose.z_mm = static_cast<float>(num);
        }
        if (extractDoubleField(decision_json, pose_vb, "pitch_deg", num)) {
            out_decision.suggested_lamp_pose.pitch_deg = static_cast<float>(num);
        }
        if (extractDoubleField(decision_json, pose_vb, "roll_deg", num)) {
            out_decision.suggested_lamp_pose.roll_deg = static_cast<float>(num);
        }
        if (extractDoubleField(decision_json, pose_vb, "claw_deg", num)) {
            out_decision.suggested_lamp_pose.claw_deg = static_cast<float>(num);
        }
    }

    (void)extractStringField(decision_json, dec_root, "reply_tts", out_decision.reply_tts);
    (void)extractStringField(decision_json, dec_root, "rationale", out_decision.rationale);
    return core::Status::Ok();
}

core::Status CloudVlmProvider::infer(const ModelRequest& req, ModelResponse& out_resp) {
    out_resp = ModelResponse{};
    out_resp.request_epoch = req.request_epoch;
    out_resp.provider_used = ProviderTier::kCloudVlm;
    out_resp.provider_name = name();

    const std::string api_key = resolveApiKey();
    if (api_key.empty() || !http_client_) {
        out_resp.status = core::Status::Error(core::ErrorCode::kNotConnected,
                                              "CloudVlmProvider unavailable (missing API key)");
        return out_resp.status;
    }

    const std::string body = buildRequestJson(cfg_, req);
    const std::vector<std::pair<std::string, std::string>> headers = {
        {"Content-Type", "application/json"},
        {"Authorization", "Bearer " + api_key},
    };
    const uint32_t total_ms =
        (req.timeout_ms > 0 && req.timeout_ms < cfg_.total_timeout_ms) ? req.timeout_ms
                                                                       : cfg_.total_timeout_ms;

    HttpResponse http_resp{};
    const core::Status post_st = http_client_->postJson(
        cfg_.endpoint_url, headers, body, cfg_.connect_timeout_ms, total_ms, http_resp);
    if (!post_st.ok()) {
        out_resp.status = post_st;
        return out_resp.status;
    }
    if (http_resp.status_code < 200 || http_resp.status_code >= 300) {
        out_resp.status = core::Status::Error(
            core::ErrorCode::kIoError,
            "CloudVlm HTTP status " + std::to_string(http_resp.status_code));
        return out_resp.status;
    }

    StructuredDecision parsed{};
    const core::Status parse_st = parseResponseBody(http_resp.body, parsed);
    if (!parse_st.ok()) {
        out_resp.status = parse_st;
        return out_resp.status;
    }

    out_resp.decision = std::move(parsed);
    out_resp.status = core::Status::Ok();
    return out_resp.status;
}

}  // namespace luma::cognition
