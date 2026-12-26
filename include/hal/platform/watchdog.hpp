#pragma once

/// @defgroup watchdog Watchdog
/// Pico implementation of <hal/watchdog.hpp>. It counts the crystal's 1 us
/// tick, which hal::system starts, and resets the whole chip but the
/// oscillators.
///
/// @code
/// using dog = hal::iwdg<mcu::watchdog, {.timeout = 2000 * ms}>;
/// if (hal::reset_cause() == hal::ResetCause::iwdg) { ... }
/// dog::start();  // then dog::kick() within the timeout, forever
/// @endcode
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/watchdog.hpp>

#include <pico/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup watchdog
/// @{

namespace detail {
  /// A watchdog reset takes everything but the oscillators (PSM.WDSEL).
  inline void watchdog_resets_all() {
    constexpr auto kept = field_mask<"wdsel", "rosc", decltype(mcu::psm)> |
                          field_mask<"wdsel", "xosc", decltype(mcu::psm)>;
    set_reg<"wdsel">(mcu::psm, known_bits<"wdsel", decltype(mcu::psm)> & ~kept);
  }

  /// The chip's reset register: VREG_AND_CHIP_RESET on RP2040, POWMAN on
  /// RP2350. A template, so that only the chip's own branch is compiled.
  template <auto Watchdog>
  auto reset_cause() -> ResetCause {
    if (get<"reason", "timer">(Watchdog) != 0) {
      return ResetCause::iwdg;
    }
    if (get<"reason", "force">(Watchdog) != 0) {
      return ResetCause::software;
    }
    if constexpr (clocks::rp2040) {
      return get<"chip_reset", "had_run">(mcu::vreg_and_chip_reset) != 0
               ? ResetCause::pin
               : ResetCause::power_on;
    } else {
      return get<"chip_reset", "had_run_low">(mcu::powman) != 0
               ? ResetCause::pin
               : ResetCause::power_on;
    }
  }
} // namespace detail

/// The watchdog.
/// @tparam G the instance (`mcu::watchdog`).
/// @tparam C the timeout; there is no window.
template <auto G, watchdog_config C = watchdog_config{}>
struct iwdg {
  /// @cond INTERNAL
  static constexpr std::uint64_t ms =
    C.timeout.numerical_value_in(mp_units::si::milli<mp_units::si::second>);
  /// @endcond

  /// LOAD: microseconds. RP2040 counts two at each tick (erratum E1).
  static constexpr std::uint64_t load = ms * 1000 * (clocks::rp2040 ? 2 : 1);
  static_assert(load > 0 and load <= 0xFF'FFFF,
                "hal: watchdog timeout 0, or above 8.3 s (RP2350: 16.7 s)");
  static_assert(C.window == milliseconds{}, "hal: this watchdog has no window");

  /// Starts it; it stands still while a debugger halts the cores.
  static void start() {
    detail::clear_bits<"ctrl">(G, enable_bit);
    detail::watchdog_resets_all();
    kick();
    detail::set_bits<"ctrl">(G, enable_bit);
  }

  /// Restarts the countdown.
  static void kick() {
    detail::set_reg<"load">(G, static_cast<std::uint32_t>(load));
  }

private:
  static constexpr std::uint32_t enable_bit = 1U << 30U;
};

/// What reset the chip last. The flags cannot be cleared: they stay until the
/// next reset. A reset by the debugger leaves them as they were.
/// @return the cause; power_on for a brown-out or anything unflagged.
inline auto reset_cause() -> ResetCause {
  return detail::reset_cause<mcu::watchdog>();
}

/// @}
} // namespace erworks::hal
