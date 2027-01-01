#include "luma/core/zenoh_transport_bridge.hpp"

#ifdef LUMA_HAS_ZENOH

#include <chrono>
#include <utility>
#include <vector>
#include <zenoh.hxx>

namespace luma::core {

struct ZenohTransportBridge::Impl {
    zenoh::Session session;
    std::unordered_map<uint64_t, zenoh::Subscriber<void>> subscribers;
    std::vector<zenoh::Queryable<void>> queryables;
    uint64_t next_sub_id = 1;

    explicit Impl(zenoh::Session s) : session(std::move(s)) {}
};

ZenohTransportBridge::ZenohTransportBridge(ZenohTransportBridgeConfig cfg)
    : cfg_(std::move(cfg)), gate_(cfg_.max_dedup_entries) {}

ZenohTransportBridge::~ZenohTransportBridge() {
    close();
}

Status ZenohTransportBridge::open() {
    std::lock_guard<std::mutex> lock(mu_);
    if (open_.load(std::memory_order_acquire)) {
        return Status::Ok();
    }
    try {
        auto zcfg = zenoh::Config::from_str(cfg_.config_json);
        auto session = zenoh::Session::open(std::move(zcfg));
        impl_ = std::make_unique<Impl>(std::move(session));
        open_.store(true, std::memory_order_release);
        return Status::Ok();
    } catch (const std::exception& e) {
        return Status::Error(ErrorCode::kIoError, std::string("Zenoh open failed: ") + e.what());
    }
}

void ZenohTransportBridge::close() noexcept {
    std::lock_guard<std::mutex> lock(mu_);
    open_.store(false, std::memory_order_release);
    impl_.reset();
}

bool ZenohTransportBridge::isOpen() const noexcept {
    return open_.load(std::memory_order_acquire);
}

Status ZenohTransportBridge::publishTelemetry(const TelemetryEnvelope& env) {
    if (!isOpen()) {
        return Status::Error(ErrorCode::kNotConnected, "Zenoh bridge is not open");
    }
    if (env.key_expr.empty()) {
        return Status::Error(ErrorCode::kInvalidArg, "Telemetry key_expr must not be empty");
    }
    if (cfg_.max_telemetry_payload_bytes > 0 &&
        env.payload.size() > cfg_.max_telemetry_payload_bytes) {
        gate_.recordTelemetryDropped();
        return Status::Error(ErrorCode::kQueueFull,
                             "Oversized telemetry payload dropped by QoS policy");
    }

    try {
        std::lock_guard<std::mutex> lock(mu_);
        if (!impl_) {
            return Status::Error(ErrorCode::kNotConnected, "Zenoh session missing");
        }
        zenoh::Session::PutOptions opts;
        opts.congestion_control = (env.qos == TransportQos::kDropTelemetry)
                                      ? Z_CONGESTION_CONTROL_DROP
                                      : Z_CONGESTION_CONTROL_BLOCK;
        impl_->session.put(zenoh::KeyExpr(env.key_expr),
                           zenoh::Bytes(std::vector<uint8_t>(env.payload)),
                           std::move(opts));
        gate_.recordTelemetryPublished();
        gate_.recordTelemetryDelivered(1);
        return Status::Ok();
    } catch (const std::exception& e) {
        gate_.recordTelemetryDropped();
        return Status::Error(ErrorCode::kIoError, std::string("Zenoh put failed: ") + e.what());
    }
}

uint64_t ZenohTransportBridge::subscribeTelemetry(const std::string& key_expr,
                                                  TelemetryCallback cb) {
    if (!isOpen() || key_expr.empty() || !cb) {
        return 0;
    }
    try {
        std::lock_guard<std::mutex> lock(mu_);
        if (!impl_) {
            return 0;
        }
        auto sub = impl_->session.declare_subscriber(
            zenoh::KeyExpr(key_expr),
            [this, cb = std::move(cb)](const zenoh::Sample& sample) {
                TelemetryEnvelope env{};
                env.key_expr = std::string(sample.get_keyexpr().as_string_view());
                env.qos = TransportQos::kDropTelemetry;
                env.timestamp_ms = steadyNowMs();
                env.payload = sample.get_payload().as_vector();
                gate_.recordTelemetryDelivered(1);
                cb(env);
            },
            zenoh::closures::none);
        const uint64_t id = impl_->next_sub_id++;
        impl_->subscribers.emplace(id, std::move(sub));
        return id;
    } catch (...) {
        return 0;
    }
}

void ZenohTransportBridge::unsubscribeTelemetry(uint64_t sub_id) {
    std::lock_guard<std::mutex> lock(mu_);
    if (!impl_) {
        return;
    }
    impl_->subscribers.erase(sub_id);
}

Status ZenohTransportBridge::registerQueryable(const std::string& key_expr, QueryHandler handler) {
    if (!isOpen() || key_expr.empty() || !handler) {
        return Status::Error(ErrorCode::kInvalidArg, "Invalid Zenoh queryable registration");
    }
    try {
        std::lock_guard<std::mutex> lock(mu_);
        if (!impl_) {
            return Status::Error(ErrorCode::kNotConnected, "Zenoh session missing");
        }
        auto q = impl_->session.declare_queryable(
            zenoh::KeyExpr(key_expr),
            [this, handler = std::move(handler)](const zenoh::Query& query) {
                ToolQueryRequest req{};
                req.key_expr = std::string(query.get_keyexpr().as_string_view());
                req.epoch = gate_.activeEpoch();
                req.issued_ms = steadyNowMs();
                if (auto p = query.get_payload()) {
                    req.args_json = p->get().as_string();
                }
                const ToolQueryResponse resp = gate_.execute(req, handler);
                const std::string body = resp.result_json.empty() ? resp.message : resp.result_json;
                query.reply(query.get_keyexpr(), zenoh::Bytes(body));
            },
            zenoh::closures::none);
        impl_->queryables.push_back(std::move(q));
        return Status::Ok();
    } catch (const std::exception& e) {
        return Status::Error(ErrorCode::kIoError,
                             std::string("Zenoh declare_queryable failed: ") + e.what());
    }
}

ToolQueryResponse ZenohTransportBridge::queryTool(const ToolQueryRequest& req) {
    if (!isOpen()) {
        return ToolQueryResponse{ErrorCode::kNotConnected, false, "Zenoh bridge is not open", ""};
    }
    try {
        std::lock_guard<std::mutex> lock(mu_);
        if (!impl_) {
            return ToolQueryResponse{ErrorCode::kNotConnected, false, "Zenoh session missing", ""};
        }
        zenoh::Session::GetOptions opts;
        opts.payload = zenoh::Bytes(req.args_json);
        opts.timeout_ms = cfg_.query_timeout_ms;
        auto replies = impl_->session.get(zenoh::KeyExpr(req.key_expr), "", zenoh::channels::FifoChannel(4),
                                          std::move(opts));
        auto reply = replies.recv();
        if (auto* ok = std::get_if<zenoh::Reply>(&reply)) {
            if (ok->is_ok()) {
                return ToolQueryResponse{ErrorCode::kOk, false, "",
                                         ok->get_ok().get_payload().as_string()};
            }
            return ToolQueryResponse{ErrorCode::kProtocolError, false,
                                     ok->get_err().get_payload().as_string(), ""};
        }
        return ToolQueryResponse{ErrorCode::kTimeout, false, "Zenoh get timed out", ""};
    } catch (const std::exception& e) {
        return ToolQueryResponse{ErrorCode::kIoError, false, e.what(), ""};
    }
}

void ZenohTransportBridge::setActiveEpoch(uint64_t epoch) noexcept {
    gate_.setActiveEpoch(epoch);
}

uint64_t ZenohTransportBridge::activeEpoch() const noexcept {
    return gate_.activeEpoch();
}

void ZenohTransportBridge::setSafetyValidator(SafetyValidatorFn validator) {
    gate_.setSafetyValidator(std::move(validator));
}

TransportBridgeStats ZenohTransportBridge::stats() const {
    return gate_.stats();
}

}  // namespace luma::core

#endif  // LUMA_HAS_ZENOH
