#pragma once

/// @defgroup timer Timers
/// Pico implementation of <hal/timer.hpp>: PWM slices, a periodic tick on the
/// microsecond timer, and pulses measured by PIO.
/// @code
/// using led = hal::pwm<hal::pwm_slice(25), {.frequency = 1'000 * Hz}>;
/// hal::pin<25>{}.alternate(hal::Function::pwm);
/// led::init();
/// led::duty(hal::pwm_channel(25), 250); // 25 %
///
/// using tick = hal::periodic<mcu::timer0, 100 * Hz>; // RP2040: mcu::timer
/// tick::start();
/// tick::wait(20 * ms);
///
/// using fan = hal::capture<mcu::pio0, 0, 16>; // state machine 0, GPIO16
/// hal::pin<16>{}.input(hal::Pull::up);
/// fan::init();
/// auto p = fan::read(100 * ms); // p->period_us, p->width_us
/// @endcode
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/pio.hpp>
#include <hal/platform/resets.hpp>
#include <hal/platform/time.hpp>
#include <hal/timer.hpp>

#include <pico/mcu.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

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

namespace detail {
  // The same one for every hal::capture. From a low level on; X counts down
  // from ~0, once every two cycles.
  inline constexpr std::array<std::uint16_t, 12> capture_program{
    0x2020, //  0 wait 0 pin 0
    0x20A0, //  1 wait 1 pin 0
    0xA02B, //  2 mov x, ~null
    0x0044, //  3 jmp x-- 4     high:
    0x00C3, //  4 jmp pin 3
    0xA041, //  5 mov y, x
    0x00C8, //  6 jmp pin 8     low:
    0x0046, //  7 jmp x-- 6
    0xA0C2, //  8 mov isr, y
    0x8020, //  9 push block
    0xA0C1, // 10 mov isr, x
    0x8020, // 11 push block
  };
} // namespace detail

/// Period and high time of a signal on a pin: a hal::pulse_capture. A PIO state
/// machine measures one whole period for each read(), to two cycles of clk_sys
/// whatever the cores do meanwhile. The pin needs only its input on: an output
/// of this chip, PWM for one, can be measured on its own pin.
/// Its program takes 12 of the PIO's 32 instructions (hal::pio), the same ones
/// for all captures on it.
/// @tparam G the PIO (`mcu::pio0`...).
/// @tparam Sm its state machine, 0 to 3, for this capture only.
/// @tparam Pin the GPIO, 0 to 31.
template <auto G, unsigned Sm, unsigned Pin>
struct capture {
  static_assert(Pin < mcu::config::pins and Pin < 32,
                "hal: capture on GPIO0 to 31");

  /// The program into the PIO, the state machine set up but off. When the PIO
  /// has no room for the program, read() fails.
  static void init() {
    sm::stop();
    at.reset();
    if (auto const a = pio<G>::load(detail::capture_program)) {
      sm::setup({
        .execctrl =
          Pin << 24U | sm::wrap(*a, detail::capture_program.size()), // JMP_PIN
        .pinctrl = Pin << 15U,                                       // IN_BASE
      });
      at = *a;
    }
  }

  /// Measures the next whole period, from rising edge to rising edge: it takes
  /// up to two of them.
  /// @param timeout how long to wait; below 57 s.
  /// @return the period and the high time, rounded to 1 us; Error::timeout; or
  /// Error::denied without an init() that had room for the program.
  static auto read(milliseconds timeout) -> result<pulse> {
    if (not at) {
      return std::unexpected(Error::denied);
    }
    sm::start(*at);

    auto const                   expired = clock{}.deadline(timeout);
    std::array<std::uint32_t, 2> counts{}; // high; high and low
    for (auto &n : counts) {
      while (sm::rx_empty()) {
        if (expired()) {
          sm::stop();
          return std::unexpected(Error::timeout);
        }
      }
      n = ~sm::pull();
    }
    sm::stop();
    // The cycles outside of the loops.
    return pulse{.period_us = microseconds(2ULL * counts[1] + 3),
                 .width_us  = microseconds(2ULL * counts[0] + 1)};
  }

private:
  using sm = detail::state_machine<G, Sm>;
  static inline std::optional<std::uint8_t> at{}; ///< Where the program is.

  static constexpr auto microseconds(std::uint64_t cycles) -> std::uint32_t {
    return static_cast<std::uint32_t>(
      (cycles * 1'000'000 + clocks::sys_hz / 2) / clocks::sys_hz);
  }
};

/// @}
} // namespace erworks::hal
