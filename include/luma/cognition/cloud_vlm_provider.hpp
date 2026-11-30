#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "luma/cognition/model_provider.hpp"
#include "luma/core/types.hpp"

namespace luma::cognition {

struct HttpResponse {
    int status_code = 0;
    std::string body;
};

// ============================================================================
// IHttpClient：HTTP POST JSON 抽象接口（零第三方强制依赖，100% 可单测 Mock）
// ============================================================================
class IHttpClient {
public:
    virtual ~IHttpClient() = default;

    virtual core::Status postJson(
        const std::string& url,
        const std::vector<std::pair<std::string, std::string>>& headers,
        const std::string& json_body,
        uint32_t connect_timeout_ms,
        uint32_t total_timeout_ms,
        HttpResponse& out_resp) = 0;
};

// 创建基于 POSIX curl 子进程的默认客户端（通过 stdin --config - 与 0600 临时文件传密钥与载荷，
// 密钥绝不出现在命令行 argv / ps aux 中）。
std::shared_ptr<IHttpClient> makeDefaultHttpClient();

struct CloudVlmConfig {
    std::string endpoint_url =
        "https://generativelanguage.googleapis.com/v1beta/openai/chat/completions";
    std::string model_name = "gemini-2.5-flash";
    std::string api_key_env = "LUMA_VLM_API_KEY";
    std::string api_key_override;  // 仅用于单测或显式注入；为空时读取环境变量 api_key_env
    uint32_t connect_timeout_ms = 1500;
    uint32_t total_timeout_ms = 5000;
    float temperature = 0.1f;
    uint32_t max_tokens = 256;
};

// ============================================================================
// CloudVlmProvider：OpenAI/Gemini 兼容多模态结构化输出客户端
// ============================================================================
class CloudVlmProvider final : public IModelProvider {
public:
    explicit CloudVlmProvider(CloudVlmConfig cfg = {},
                              std::shared_ptr<IHttpClient> http_client = nullptr);

    const char* name() const noexcept override { return "CloudVlmProvider"; }
    ProviderTier tier() const noexcept override { return ProviderTier::kCloudVlm; }
    bool isAvailable() const noexcept override;

    core::Status infer(const ModelRequest& req, ModelResponse& out_resp) override;

    static std::string buildRequestJson(const CloudVlmConfig& cfg, const ModelRequest& req);
    static core::Status parseResponseBody(const std::string& raw_body,
                                          StructuredDecision& out_decision);

private:
    std::string resolveApiKey() const;

    CloudVlmConfig cfg_;
    std::shared_ptr<IHttpClient> http_client_;
};

}  // namespace luma::cognition
