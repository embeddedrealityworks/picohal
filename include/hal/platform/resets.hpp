#pragma once

/// @defgroup resets Resets
/// Peripherals are held in reset until something uses them. The drivers'
/// `init()` calls these; the instance's name is its bit's name in RESETS.
#include <hal/platform/detail/regs.hpp>

#include <pico/mcu.hpp>

namespace erworks::hal {
/// @addtogroup resets
/// @{

/// Takes a peripheral out of reset, if it is in it, and waits until it is
/// ready. Its settings stay: for blocks that several drivers share.
/// @tparam G the instance (`mcu::pwm`...).
template <auto G>
void enable() {
  constexpr auto bit =
    detail::field_mask<"reset", decltype(G)::name, decltype(mcu::resets)>;
  detail::clear_bits<"reset">(mcu::resets, bit);
  while ((detail::get_reg<"reset_done">(mcu::resets) & bit) == 0) {}
}

/// Resets a peripheral to its power-on state, then enables it.
/// @tparam G the instance (`mcu::uart0`...).
template <auto G>
void restart() {
  detail::set_bits<"reset">(
    mcu::resets,
    detail::field_mask<"reset", decltype(G)::name, decltype(mcu::resets)>);
  enable<G>();
}

/// @}
} // namespace erworks::hal
