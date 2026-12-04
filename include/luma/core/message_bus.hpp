#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <type_traits>
#include <utility>

#include "luma/core/inproc_event_bus.hpp"
#include "luma/core/types.hpp"

namespace luma::core {

// ============================================================================
// BusSubscription：通用 Move-Only RAII 退订句柄（屏蔽 InProc / UDS 差异）
// ============================================================================
class BusSubscription {
public:
    BusSubscription() = default;
    explicit BusSubscription(std::function<void()> unsubscribe_fn) noexcept
        : unsubscribe_fn_(std::move(unsubscribe_fn)) {}

    ~BusSubscription() { reset(); }

    BusSubscription(const BusSubscription&) = delete;
    BusSubscription& operator=(const BusSubscription&) = delete;

    BusSubscription(BusSubscription&& other) noexcept
        : unsubscribe_fn_(std::move(other.unsubscribe_fn_)) {
        other.unsubscribe_fn_ = nullptr;
    }

    BusSubscription& operator=(BusSubscription&& other) noexcept {
        if (this == &other) {
            return *this;
        }
        reset();
        unsubscribe_fn_ = std::move(other.unsubscribe_fn_);
        other.unsubscribe_fn_ = nullptr;
        return *this;
    }

    bool valid() const noexcept { return static_cast<bool>(unsubscribe_fn_); }

    void reset() noexcept {
        if (unsubscribe_fn_) {
            auto fn = std::move(unsubscribe_fn_);
            unsubscribe_fn_ = nullptr;
            fn();
        }
    }

private:
    std::function<void()> unsubscribe_fn_;
};

// ============================================================================
// IMessageBus：统一消息总线抽象（支持 --mode=inproc 与 --mode=multiprocess 无缝切换）
// ============================================================================
class IMessageBus {
public:
    virtual ~IMessageBus() = default;

    virtual BusSubscription subscribe(TopicId topic, RawHandler handler) = 0;
    virtual Status publish(TopicId topic, const uint8_t* data, std::size_t len) = 0;

    template <typename T>
    BusSubscription subscribeTyped(TopicId topic, std::function<void(const T&)> handler) {
        static_assert(std::is_trivially_copyable_v<T>, "subscribeTyped requires trivially_copyable T");
        if (!handler) {
            return {};
        }
        return subscribe(topic, [fn = std::move(handler)](TopicId, const uint8_t* data, std::size_t len) {
            if (data == nullptr || len != sizeof(T)) {
                return;
            }
            T msg{};
            std::memcpy(&msg, data, sizeof(T));
            fn(msg);
        });
    }

    template <typename T>
    Status publishTyped(TopicId topic, const T& msg) {
        static_assert(std::is_trivially_copyable_v<T>, "publishTyped requires trivially_copyable T");
        return publish(topic, reinterpret_cast<const uint8_t*>(&msg), sizeof(T));
    }
};

// ============================================================================
// InProcBusAdapter：将既有 InProcEventBus 无侵入适配为 IMessageBus
// ============================================================================
class InProcBusAdapter final : public IMessageBus {
public:
    BusSubscription subscribe(TopicId topic, RawHandler handler) override {
        auto sub = std::make_shared<Subscription>(bus_.subscribe(topic, std::move(handler)));
        if (!sub->valid()) {
            return {};
        }
        return BusSubscription([sub]() mutable { sub->reset(); });
    }

    Status publish(TopicId topic, const uint8_t* data, std::size_t len) override {
        (void)bus_.publish(topic, data, len);
        return Status::Ok();
    }

    InProcEventBus& raw() noexcept { return bus_; }
    const InProcEventBus& raw() const noexcept { return bus_; }

private:
    InProcEventBus bus_;
};

}  // namespace luma::core
