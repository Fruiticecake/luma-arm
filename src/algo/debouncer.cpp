#include "luma/algo/debouncer.hpp"

#include <algorithm>

namespace luma::algo {

TimeDebouncer::TimeDebouncer(DebounceConfig cfg) noexcept : cfg_(cfg) {
    cfg_.on_hold_ms = std::max<int64_t>(0, cfg_.on_hold_ms);
    cfg_.off_hold_ms = std::max<int64_t>(0, cfg_.off_hold_ms);
}

void TimeDebouncer::reset(bool initial_state) noexcept {
    state_ = initial_state;
    has_pending_ = false;
    pending_target_ = initial_state;
    pending_since_ms_ = 0;
}

bool TimeDebouncer::update(bool raw_active, core::SteadyMs now_ms) noexcept {
    if (raw_active == state_) {
        has_pending_ = false;
        return state_;
    }

    const int64_t required_ms = raw_active ? cfg_.on_hold_ms : cfg_.off_hold_ms;
    if (required_ms == 0) {
        state_ = raw_active;
        has_pending_ = false;
        return state_;
    }

    if (!has_pending_ || pending_target_ != raw_active) {
        has_pending_ = true;
        pending_target_ = raw_active;
        pending_since_ms_ = now_ms;
        return state_;
    }

    if (now_ms - pending_since_ms_ >= required_ms) {
        state_ = raw_active;
        has_pending_ = false;
    }
    return state_;
}

}  // namespace luma::algo
