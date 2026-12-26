#pragma once

/// @defgroup timer Timers
/// Pico implementation of <hal/timer.hpp>: PWM slices, and a periodic tick on
/// the microsecond timer.
/// @code
/// using led = hal::pwm<hal::pwm_slice(25), {.frequency = 1'000 * Hz}>;
/// hal::pin<25>{}.alternate(hal::Function::pwm);
/// led::init();
/// led::duty(hal::pwm_channel(25), 250); // 25 %
///
/// using tick = hal::periodic<mcu::timer0, 100 * Hz>; // RP2040: mcu::timer
/// tick::start();
/// tick::wait(20 * ms);
/// @endcode
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/resets.hpp>
#include <hal/platform/time.hpp>
#include <hal/timer.hpp>

#include <pico/mcu.hpp>

#include <algorithm>
#include <cstdint>

namespace erworks::hal {
/// @addtogroup timer
/// @{

/// The PWM slice of a pin.
/// @param pin the GPIO number.
constexpr auto pwm_slice(unsigned pin) -> unsigned {
  return pin < 32 ? pin / 2 % 8 : 8 + pin / 2 % 4;
}

/// The PWM channel of a pin in its slice.
/// @param pin the GPIO number.
/// @return 0 (A) for even pins, 1 (B) for odd ones.
constexpr auto pwm_channel(unsigned pin) -> unsigned {
  return pin % 2;
}

/// PWM on a slice's two channels: a hal::pwm_output.
/// @tparam Slice 0 to 7, on RP2350 to 11.
/// @tparam C frequency and polarity.
template <unsigned Slice, pwm_config C = pwm_config{}>
struct pwm {
  static_assert(
    detail::has_reg<detail::indexed<"ch", Slice> + stdx::ct_string{"_csr"},
                    decltype(mcu::pwm)>,
    "hal: no such PWM slice on this chip");
  static_assert(hz<C.frequency> > 0, "hal: PWM frequency is 0");

  /// clk_sys cycles in a period.
  static constexpr std::uint32_t cycles  = clocks::sys_hz / hz<C.frequency>;
  /// The divider: the smallest that leaves room for 100 % (top + 1).
  static constexpr std::uint32_t divider = (cycles + 65534) / 65535;
  /// The counter's steps in a period.
  static constexpr std::uint32_t steps =
    cycles / std::max<std::uint32_t>(divider, 1);
  static_assert(divider <= 255, "hal: PWM frequency too low for clk_sys");
  static_assert(steps >= 2, "hal: PWM frequency too high for clk_sys");

  /// Runs the slice, outputs at 0 %.
  static void init() {
    enable<mcu::pwm>(); // the other slices may be running
    set<"_csr">(0U);
    set<"_div">(divider << 4U);
    set<"_top">(steps - 1);
    set<"_cc">(0U);
    set<"_ctr">(0U);
    set<"_csr">((C.inverted ? 0b1100U : 0U) | 1U); // B_INV, A_INV, EN
  }

  /// Sets a channel's duty cycle, from the next period on.
  /// @param channel 0 (A) or 1 (B).
  /// @param permille 0 to 1000, more counts as 1000.
  static void duty(unsigned channel, std::uint16_t permille) {
    auto const level = steps * std::min<std::uint32_t>(permille, 1000) / 1000;
    auto const shift = 16U * (channel & 1U);
    detail::update<reg<"_cc">>(mcu::pwm, 0xFFFFU << shift, level << shift);
  }

private:
  template <stdx::ct_string R>
  static constexpr auto reg = detail::indexed<"ch", Slice> + R;

  template <stdx::ct_string R>
  static void set(std::uint32_t v) {
    detail::set_reg<reg<R>>(mcu::pwm, v);
  }
};

/// A periodic tick: a hal::periodic_timer. It reads the free-running
/// microsecond count and uses up no alarm, so there may be any number.
/// @tparam G the timer (`mcu::timer` on RP2040, `mcu::timer0`...).
/// @tparam Rate ticks per second, a divisor of 1'000'000.
template <auto G, hertz Rate>
struct periodic {
  static_assert(hz<Rate> > 0 and 1'000'000 % hz<Rate> == 0,
                "hal: the tick must be a whole number of microseconds");
  static constexpr std::uint32_t period = 1'000'000 / hz<Rate>; ///< In us.

  /// The first tick comes one period from now.
  static void start() {
    enable<G>();
    next = now() + period;
  }

  /// Until the next tick; at once for each one that has gone by.
  /// @param timeout how long to wait.
  /// @return nothing, or Error::timeout.
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (static_cast<std::int32_t>(now() - next) < 0) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    next = next + period;
    return {};
  }

private:
  static inline std::uint32_t next{};

  static auto now() -> std::uint32_t {
    return detail::get_reg<"timerawl">(G);
  }
};

/// @}
} // namespace erworks::hal
