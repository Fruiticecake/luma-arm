#include "luma/cognition/model_provider.hpp"

#include <cmath>
#include <utility>

namespace luma::cognition {

const char* modelIntentName(ModelIntent intent) noexcept {
    switch (intent) {
        case ModelIntent::kNone:
            return "kNone";
        case ModelIntent::kConfirmReading:
            return "kConfirmReading";
        case ModelIntent::kDenyPlayingPhone:
            return "kDenyPlayingPhone";
        case ModelIntent::kStopAssist:
            return "kStopAssist";
        case ModelIntent::kGeneralChatReply:
            return "kGeneralChatReply";
    }
    return "kUnknown";
}

RuleFallbackProvider::RuleFallbackProvider(RuleFallbackConfig cfg) : cfg_(std::move(cfg)) {}

bool RuleFallbackProvider::isReadingScope(const std::string& trigger_reason) noexcept {
    return trigger_reason == "reading_debounced_dark" || trigger_reason == "reading_confirm";
}

bool RuleFallbackProvider::isDark(float ambient_lux) const noexcept {
    if (!std::isfinite(ambient_lux) || ambient_lux < 0.0f) {
        return cfg_.treat_missing_lux_as_dark;
    }
    return ambient_lux < cfg_.lux_dark_enter;
}

core::Status RuleFallbackProvider::infer(const ModelRequest& req, ModelResponse& out_resp) {
    out_resp = ModelResponse{};
    out_resp.request_epoch = req.request_epoch;
    out_resp.provider_used = ProviderTier::kRuleFallback;
    out_resp.provider_name = name();
    out_resp.latency_ms = 0;
    out_resp.degraded_to_fallback = true;

    if (req.trigger_reason == "post_reading_phone_60s") {
        const auto& scene = req.scene_state;
        if (scene.has_person != 0 && scene.has_phone != 0) {
            out_resp.decision.intent = ModelIntent::kDenyPlayingPhone;
            out_resp.decision.confidence = 0.90f;
            out_resp.decision.suggest_move = false;
            out_resp.decision.rationale = "local rule: post-reading continuous person + phone detected";
            out_resp.status = core::Status::Ok();
            return out_resp.status;
        }
        out_resp.decision.intent = ModelIntent::kNone;
        out_resp.decision.confidence = 0.80f;
        out_resp.decision.suggest_move = false;
        out_resp.decision.rationale = "local rule: post-reading phone no longer present";
        out_resp.status = core::Status::Ok();
        return out_resp.status;
    }

    if (!isReadingScope(req.trigger_reason)) {
        out_resp.out_of_fallback_scope = true;
        out_resp.decision.intent = ModelIntent::kNone;
        out_resp.decision.confidence = 0.0f;
        out_resp.decision.suggest_move = false;
        out_resp.decision.reply_tts = cfg_.out_of_scope_tts;
        out_resp.decision.rationale = "out of deterministic local rule scope";
        out_resp.status = core::Status::Error(
            core::ErrorCode::kNotSupported,
            "network unavailable and trigger out of local fallback scope");
        return out_resp.status;
    }

    const auto& scene = req.scene_state;
    if (scene.has_phone != 0) {
        out_resp.decision.intent = ModelIntent::kDenyPlayingPhone;
        out_resp.decision.confidence = 0.90f;
        out_resp.decision.suggest_move = false;
        out_resp.decision.rationale = "local rule: phone detected, suppress bedside lamp";
        out_resp.status = core::Status::Ok();
        return out_resp.status;
    }

    if (scene.reading_debounced != 0 && isDark(scene.ambient_lux)) {
        out_resp.decision.intent = ModelIntent::kConfirmReading;
        out_resp.decision.confidence = 0.90f;
        out_resp.decision.suggest_move = false;
        out_resp.decision.suggested_light_percent = cfg_.default_reading_light_pct;
        out_resp.decision.reply_tts = cfg_.reading_confirm_tts;
        out_resp.decision.rationale = "local rule: dark + 3s debounced person & book + no phone";
        out_resp.status = core::Status::Ok();
        return out_resp.status;
    }

    out_resp.decision.intent = ModelIntent::kNone;
    out_resp.decision.confidence = 0.80f;
    out_resp.decision.suggest_move = false;
    out_resp.decision.rationale = "local rule: reading conditions not met";
    out_resp.status = core::Status::Ok();
    return out_resp.status;
}

}  // namespace luma::cognition
