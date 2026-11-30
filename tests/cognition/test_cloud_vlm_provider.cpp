#include "luma/cognition/agent_harness.hpp"
#include "luma/cognition/cloud_vlm_provider.hpp"
#include "test_framework.hpp"

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <string>
#include <vector>

using luma::cognition::AgentHarness;
using luma::cognition::CloudVlmConfig;
using luma::cognition::CloudVlmProvider;
using luma::cognition::HarnessResult;
using luma::cognition::HttpResponse;
using luma::cognition::IHttpClient;
using luma::cognition::ModelIntent;
using luma::cognition::ModelRequest;
using luma::cognition::ModelResponse;
using luma::cognition::ProviderTier;
using luma::cognition::RuleFallbackProvider;
using luma::cognition::StructuredDecision;
using luma::core::ErrorCode;
using luma::core::SceneStateMsg;
using luma::core::Status;
using luma::safety::SafetyGuard;

namespace {

class MockHttpClient final : public IHttpClient {
public:
    using Handler = std::function<Status(const std::string& url,
                                         const std::vector<std::pair<std::string, std::string>>& headers,
                                         const std::string& body,
                                         HttpResponse& out_resp)>;

    explicit MockHttpClient(Handler handler) : handler_(std::move(handler)) {}

    Status postJson(const std::string& url,
                    const std::vector<std::pair<std::string, std::string>>& headers,
                    const std::string& json_body,
                    uint32_t,
                    uint32_t,
                    HttpResponse& out_resp) override {
        ++calls_;
        last_body_ = json_body;
        return handler_(url, headers, json_body, out_resp);
    }

    int calls() const noexcept { return calls_; }
    const std::string& lastBody() const noexcept { return last_body_; }

private:
    Handler handler_;
    int calls_ = 0;
    std::string last_body_;
};

}  // namespace

// ----------------------------------------------------------------------------
// V01: 请求体注入物理红线 + 解析 OpenAI/Gemini 嵌套 choices[0].message.content JSON
// ----------------------------------------------------------------------------
LUMA_TEST(V01_CloudVlmRequestAndOpenAiResponseParsing) {
    auto http = std::make_shared<MockHttpClient>(
        [&](const std::string&,
           const std::vector<std::pair<std::string, std::string>>& headers,
           const std::string& body,
           HttpResponse& out_resp) {
            bool has_auth = false;
            for (const auto& kv : headers) {
                if (kv.first == "Authorization" && kv.second == "Bearer test-secret-key") {
                    has_auth = true;
                }
            }
            LUMA_EXPECT_TRUE(has_auth);
            LUMA_EXPECT_TRUE(body.find("ID1 base yaw") != std::string::npos);

            out_resp.status_code = 200;
            out_resp.body =
                R"({"id":"chatcmpl-1","choices":[{"index":0,"message":{"role":"assistant","content":"{\"intent\":\"confirm_reading\",\"confidence\":0.95,\"suggest_move\":true,\"suggested_lamp_pose\":{\"x_mm\":210,\"y_mm\":40,\"z_mm\":290,\"pitch_deg\":-75,\"roll_deg\":0,\"claw_deg\":-30},\"suggested_light_percent\":80,\"reply_tts\":\"帮您打开伴读灯\",\"rationale\":\"person reading paper book\"}"}}]})";
            return Status::Ok();
        });

    CloudVlmConfig cfg{};
    cfg.api_key_override = "test-secret-key";
    CloudVlmProvider provider(cfg, http);
    LUMA_EXPECT_TRUE(provider.isAvailable());

    SafetyGuard guard;
    AgentHarness harness(guard, std::make_shared<CloudVlmProvider>(cfg, http),
                         std::make_shared<RuleFallbackProvider>());
    ModelRequest req{};
    req.request_epoch = 1;
    req.trigger_reason = "reading_debounced_dark";
    req.physical_constraints_prompt = harness.buildPhysicalConstraintPrompt();
    req.scene_state.has_person = 1;
    req.scene_state.has_book = 1;
    req.scene_state.reading_debounced = 1;
    req.scene_state.ambient_lux = 15.0f;

    ModelResponse resp{};
    const Status st = provider.infer(req, resp);
    LUMA_EXPECT_TRUE(st.ok());
    LUMA_EXPECT_EQ(resp.provider_used, ProviderTier::kCloudVlm);
    LUMA_EXPECT_EQ(resp.decision.intent, ModelIntent::kConfirmReading);
    LUMA_EXPECT_TRUE(resp.decision.suggest_move);
    LUMA_EXPECT_EQ(resp.decision.suggested_light_percent, static_cast<uint8_t>(80));
    LUMA_EXPECT_EQ(resp.decision.reply_tts, std::string("帮您打开伴读灯"));
    LUMA_EXPECT_TRUE(guard.validatePose(resp.decision.suggested_lamp_pose, 1400).ok());
}

// ----------------------------------------------------------------------------
// V02: HTTP 500 或畸形 JSON -> Fail-Closed 报错并无缝降级本地 RuleFallback
// ----------------------------------------------------------------------------
LUMA_TEST(V02_HttpErrorOrMalformedJsonDegradesToFallback) {
    auto http = std::make_shared<MockHttpClient>(
        [&](const std::string&,
           const std::vector<std::pair<std::string, std::string>>&,
           const std::string&,
           HttpResponse& out_resp) {
            out_resp.status_code = 200;
            out_resp.body =
                R"({"choices":[{"message":{"content":"not-valid-json-here"}}]})";
            return Status::Ok();
        });

    CloudVlmConfig cfg{};
    cfg.api_key_override = "test-key";
    auto cloud = std::make_shared<CloudVlmProvider>(cfg, http);

    SafetyGuard guard;
    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>());
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::promise<HarnessResult> p;
    auto fut = p.get_future();
    ModelRequest req{};
    req.request_epoch = 1;
    req.trigger_reason = "reading_debounced_dark";
    req.scene_state.has_person = 1;
    req.scene_state.has_book = 1;
    req.scene_state.reading_debounced = 1;
    req.scene_state.ambient_lux = -1.0f;  // 无光感，默认按暗光

    LUMA_EXPECT_TRUE(harness.submitAsync(req, [&p](const HarnessResult& r) { p.set_value(r); }).ok());
    LUMA_EXPECT_TRUE(fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    const HarnessResult res = fut.get();

    LUMA_EXPECT_TRUE(res.response.degraded_to_fallback);
    LUMA_EXPECT_EQ(res.response.provider_used, ProviderTier::kRuleFallback);
    LUMA_EXPECT_EQ(res.response.decision.intent, ModelIntent::kConfirmReading);

    harness.stop();
}

// ----------------------------------------------------------------------------
// V03: 云端幻觉返回越界坐标 -> L1 SafetyGuard Fail-Closed 剥离 suggest_move
// ----------------------------------------------------------------------------
LUMA_TEST(V03_CloudHallucinatedPoseInterceptedByL1Safety) {
    auto http = std::make_shared<MockHttpClient>(
        [&](const std::string&,
           const std::vector<std::pair<std::string, std::string>>&,
           const std::string&,
           HttpResponse& out_resp) {
            out_resp.status_code = 200;
            // Y=-220, X=140 -> ID1 > +28° 撞墙且 Z=15mm 砸桌
            out_resp.body =
                R"({"choices":[{"message":{"content":"```json\n{\"intent\":\"confirm_reading\",\"confidence\":0.9,\"suggest_move\":true,\"suggested_lamp_pose\":{\"x_mm\":140,\"y_mm\":-220,\"z_mm\":15,\"pitch_deg\":-70,\"roll_deg\":0,\"claw_deg\":-30},\"suggested_light_percent\":75,\"reply_tts\":\"开灯\"}\n```"}}]})";
            return Status::Ok();
        });

    CloudVlmConfig cfg{};
    cfg.api_key_override = "test-key";
    auto cloud = std::make_shared<CloudVlmProvider>(cfg, http);

    SafetyGuard guard;
    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>());
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::promise<HarnessResult> p;
    auto fut = p.get_future();
    ModelRequest req{};
    req.request_epoch = 1;
    req.trigger_reason = "reading_debounced_dark";
    req.scene_state.reading_debounced = 1;

    LUMA_EXPECT_TRUE(harness.submitAsync(req, [&p](const HarnessResult& r) { p.set_value(r); }).ok());
    LUMA_EXPECT_TRUE(fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    const HarnessResult res = fut.get();

    LUMA_EXPECT_TRUE(res.safety_intercepted);
    LUMA_EXPECT_EQ(res.l1_safety_status.code, ErrorCode::kSafetyViolation);
    LUMA_EXPECT_FALSE(res.response.decision.suggest_move);
    LUMA_EXPECT_EQ(res.response.decision.intent, ModelIntent::kConfirmReading);

    harness.stop();
}

// ----------------------------------------------------------------------------
// V04: 无 API Key 时 isAvailable() == false，零 HTTP 调用直走本地规则
// ----------------------------------------------------------------------------
LUMA_TEST(V04_MissingApiKeySkipsHttpAndUsesFallback) {
    auto http = std::make_shared<MockHttpClient>(
        [&](const std::string&,
           const std::vector<std::pair<std::string, std::string>>&,
           const std::string&,
           HttpResponse&) { return Status::Ok(); });

    CloudVlmConfig cfg{};
    cfg.api_key_env = "LUMA_NONEXISTENT_API_KEY_FOR_TEST_999";
    cfg.api_key_override.clear();
    auto cloud = std::make_shared<CloudVlmProvider>(cfg, http);
    LUMA_EXPECT_FALSE(cloud->isAvailable());

    SafetyGuard guard;
    AgentHarness harness(guard, cloud, std::make_shared<RuleFallbackProvider>());
    LUMA_EXPECT_TRUE(harness.start().ok());

    std::promise<HarnessResult> p;
    auto fut = p.get_future();
    ModelRequest req{};
    req.request_epoch = 1;
    req.trigger_reason = "reading_debounced_dark";
    req.scene_state.reading_debounced = 1;
    req.scene_state.ambient_lux = -1.0f;

    LUMA_EXPECT_TRUE(harness.submitAsync(req, [&p](const HarnessResult& r) { p.set_value(r); }).ok());
    LUMA_EXPECT_TRUE(fut.wait_for(std::chrono::seconds(2)) == std::future_status::ready);
    const HarnessResult res = fut.get();

    LUMA_EXPECT_EQ(http->calls(), 0);
    LUMA_EXPECT_TRUE(res.response.degraded_to_fallback);
    LUMA_EXPECT_EQ(res.response.decision.intent, ModelIntent::kConfirmReading);

    harness.stop();
}

LUMA_TEST_MAIN()
