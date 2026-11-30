#pragma once

#include <array>
#include <cstdint>
#include <memory>

#include "luma/core/types.hpp"
#include "luma/hal/transport.hpp"

namespace luma::hal {

/**
 * @brief USB relay lamp driver using the LCUS-1 4-byte binary protocol (9600 8N1).
 */
class LcusRelayLight final {
public:
    static constexpr std::array<uint8_t, 4> kOnFrame = {0xA0, 0x01, 0x01, 0xA2};
    static constexpr std::array<uint8_t, 4> kOffFrame = {0xA0, 0x01, 0x00, 0xA1};

    explicit LcusRelayLight(std::shared_ptr<ITransport> transport);

    /**
     * @brief Switch the relay ON or OFF, skipping redundant serial writes unless force=true.
     */
    core::Status setOn(bool on, bool force = false);

    /**
     * @brief Map target light percentage (0=OFF, >0=ON) to discrete relay control.
     */
    core::Status setPercent(uint8_t percent, bool force = false);

    bool isOn() const noexcept { return is_on_; }
    bool hasState() const noexcept { return has_state_; }

private:
    std::shared_ptr<ITransport> transport_;
    bool has_state_ = false;
    bool is_on_ = false;
};

}  // namespace luma::hal
