#include "luma/hal/lcus_relay_light.hpp"

#include <utility>

namespace luma::hal {

LcusRelayLight::LcusRelayLight(std::shared_ptr<ITransport> transport)
    : transport_(std::move(transport)) {}

core::Status LcusRelayLight::setOn(bool on, bool force) {
    if (transport_ == nullptr || !transport_->isOpen()) {
        return core::Status::Error(core::ErrorCode::kNotConnected, "Relay transport not open");
    }
    if (!force && has_state_ && is_on_ == on) {
        return core::Status::Ok();
    }
    const auto& frame = on ? kOnFrame : kOffFrame;
    const auto st = transport_->writeAll(frame.data(), frame.size());
    if (!st.ok()) {
        return st;
    }
    has_state_ = true;
    is_on_ = on;
    return core::Status::Ok();
}

core::Status LcusRelayLight::setPercent(uint8_t percent, bool force) {
    return setOn(percent > 0, force);
}

}  // namespace luma::hal
