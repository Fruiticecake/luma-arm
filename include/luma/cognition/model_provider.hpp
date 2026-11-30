#pragma once

#include <cstdint>
#include <string>

#include "luma/core/types.hpp"

namespace luma::cognition {

// ============================================================================
// 大模型允许输出的强枚举业务意图（严禁输出未定义自由动作）
// ============================================================================
enum class ModelIntent : uint8_t {
    kNone = 0,               // 无明确动作意图 / 超出兜底范围
    kConfirmReading = 1,     // 确认暗光阅读纸质书 -> 伴读
    kDenyPlayingPhone = 2,   // 正在玩手机或无需伴读 -> 不开灯打扰
    kStopAssist = 3,         // 明确要求停止当前协助
    kGeneralChatReply = 4,   // 纯语音问答（不触发机械臂移动）
};

const char* modelIntentName(ModelIntent intent) noexcept;

enum class ProviderTier : uint8_t {
    kCloudVlm = 1,
    kLocalRkllm = 2,
    kRuleFallback = 3,
};

// ============================================================================
// 发往 IModelProvider 的标准化推理请求
// ============================================================================
struct ModelRequest {
    uint64_t request_epoch = 0;            // 状态机纪元号（防过时回包）
    core::SteadyMs created_ms = 0;         // 创建时刻单调时间戳
    uint32_t timeout_ms = 5000;            // 本次请求硬超时预算
    std::string trigger_reason;            // 如 "reading_debounced_dark" / "voice_chat"
    std::string user_utterance;            // 可选语音转写文本
    core::SceneStateMsg scene_state{};     // 客观感知快照
    std::string physical_constraints_prompt;  // 由 AgentHarness 从 SafetyGuard 动态注入
};

// ============================================================================
// 结构化决策输出（对应 Structured Outputs JSON Schema，须过 L1 SafetyGuard）
// ============================================================================
struct StructuredDecision {
    ModelIntent intent = ModelIntent::kNone;
    float confidence = 0.0f;
    bool suggest_move = false;
    core::ArmPose suggested_lamp_pose{};
    uint16_t suggested_duration_ms = 1400;
    uint8_t suggested_light_percent = 0;
    std::string reply_tts;
    std::string rationale;
};

struct ModelResponse {
    uint64_t request_epoch = 0;
    ProviderTier provider_used = ProviderTier::kRuleFallback;
    std::string provider_name;
    int64_t latency_ms = 0;
    bool degraded_to_fallback = false;
    bool out_of_fallback_scope = false;    // 降级本地规则时超出技能能力边界 -> 明确报网络异常
    core::Status status = core::Status::Ok();
    StructuredDecision decision{};
};

// ============================================================================
// IModelProvider：端云多模型统一多态接口（由 AgentHarness 工作线程调用）
// ============================================================================
class IModelProvider {
public:
    virtual ~IModelProvider() = default;

    virtual const char* name() const noexcept = 0;
    virtual ProviderTier tier() const noexcept = 0;
    virtual bool isAvailable() const noexcept = 0;

    virtual core::Status infer(const ModelRequest& req, ModelResponse& out_resp) = 0;
};

// ============================================================================
// RuleFallbackProvider：本地确定性兜底引擎（<1ms、0 网络、严格限定作用域）
//
// 边界约定（Scoped Fallback）：
//   - 仅处理确定性伴读确认（trigger_reason 为 "reading_debounced_dark" / "reading_confirm"）；
//   - 任何超出确定性规则范围的请求（如开放式语音问答、未知场景），绝不盲猜动作，
//     直接标记 out_of_fallback_scope = true 并返回网络异常提示语音。
// ============================================================================
struct RuleFallbackConfig {
    float lux_dark_enter = 35.0f;
    bool treat_missing_lux_as_dark = true;
    uint8_t default_reading_light_pct = 75;
    std::string reading_confirm_tts = "我帮你把灯调亮一点";
    std::string out_of_scope_tts = "当前网络异常，我暂时只能处理基础伴读";
};

class RuleFallbackProvider final : public IModelProvider {
public:
    explicit RuleFallbackProvider(RuleFallbackConfig cfg = {});

    const char* name() const noexcept override { return "RuleFallbackProvider"; }
    ProviderTier tier() const noexcept override { return ProviderTier::kRuleFallback; }
    bool isAvailable() const noexcept override { return true; }

    core::Status infer(const ModelRequest& req, ModelResponse& out_resp) override;

private:
    static bool isReadingScope(const std::string& trigger_reason) noexcept;
    bool isDark(float ambient_lux) const noexcept;

    RuleFallbackConfig cfg_;
};

}  // namespace luma::cognition
