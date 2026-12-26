#pragma once

/// @defgroup exti Pin interrupts
/// Edges on one pin, by IO_BANK0: polled (a hal::pin_interrupt), or as a cib
/// component that calls hal::gpio_changed on each edge.
///
/// @code
/// constexpr hal::pin<15> button{}; // low when pressed
/// using press = hal::pin_irq<button, hal::Edge::falling>;
/// button.input(hal::Pull::up);
/// press::enable();
/// // polled: an edge since the last call
/// if (press::wait(0 * ms)) {
///   ...
/// }
///
/// // or: list press as a component, press::irq in hal::interrupts, and extend
/// cib::extend<hal::gpio_changed<press::pin_t>>([] {
///   ...
/// })
/// @endcode
///
/// All pins share one vector (io_irq_bank0); any number may be listed.
#include <hal/exti.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/time.hpp>

#include <pico/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace erworks::hal {
/// @addtogroup exti
/// @{

/// Edges on Pin: polled with wait() (a hal::pin_interrupt), or, as a cib
/// component with its irq in hal::interrupts, calling hal::gpio_changed<pin_t>.
/// @tparam Pin a hal::pin.
/// @tparam E rising, falling or both.
template <auto Pin, Edge E>
struct pin_irq {
  static_assert(E != Edge::none, "hal: a pin interrupt needs an edge");

  using pin_t =
    std::remove_cv_t<decltype(Pin)>; ///< The pin's type, for hal::gpio_changed.

  /// The pin's edges in INTR and PROC0_INTE: four bits a pin, level low and
  /// high, falling and rising.
  static constexpr std::uint32_t bits =
    ((E != Edge::rising ? 0b0100U : 0U) | (E != Edge::falling ? 0b1000U : 0U))
    << (4U * (pin_t::number % 8));

  /// A stale edge cleared, the edges on.
  static void enable() {
    hal::enable<mcu::io_bank0>();
    clear();
    detail::set_bits<inte>(mcu::io_bank0, bits);
  }

  /// No more interrupts.
  static void disable() {
    detail::clear_bits<inte>(mcu::io_bank0, bits);
  }

  /// Until the next edge, or one since the last wait(); 0 ms only looks.
  /// @param timeout how long to wait.
  /// @return nothing, or Error::timeout.
  static auto wait(milliseconds timeout) -> result<> {
    auto const expired = clock{}.deadline(timeout);
    while (not take()) {
      if (expired()) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }

  /// The interrupt: takes the edge and calls the service.
  static void on_irq() {
    if (take()) {
      cib::service<gpio_changed<pin_t>>();
    }
  }

  static constexpr auto name =
    detail::indexed<"gpio", pin_t::number>; ///< "gpio15".

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  /// The bank's interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<"io_irq_bank0">,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      detail::on_irq_of<pin_irq>();
    });

  /// Its cib configuration: the flow, its step, and the service it calls.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow, gpio_changed<pin_t>>,
                cib::extend<irq_flow>(*irq_step));

private:
  static constexpr auto intr = detail::indexed<"intr", pin_t::number / 8>;
  static constexpr auto inte = detail::indexed<"proc0_inte", pin_t::number / 8>;

  /// Whether an edge came since the last call.
  static auto take() -> bool {
    if ((detail::get_reg<intr>(mcu::io_bank0) & bits) == 0) {
      return false;
    }
    clear();
    return true;
  }

  static void clear() { // write 1 to clear
    detail::set_reg<intr>(mcu::io_bank0, bits);
  }
};

/// @}
} // namespace erworks::hal
