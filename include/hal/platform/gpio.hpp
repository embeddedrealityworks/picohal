#pragma once

/// @defgroup gpio GPIO
/// Pico implementation of <hal/gpio.hpp>: SIO drives and reads the pins,
/// IO_BANK0 gives them to a peripheral, PADS_BANK0 sets the pad.
/// @code
/// constexpr hal::pin<25> led{};
/// led.output({.initial = hal::Level::high});
/// led.toggle();
/// @endcode
/// shortcut: pads keep the reset drive strength (4 mA) and slew rate (slow);
/// add them to the setup calls when a board needs more.
#include <hal/gpio.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/resets.hpp>

#include <pico/mcu.hpp>

#include <cstdint>

namespace erworks::hal {
/// @addtogroup gpio
/// @{

/// What a pin can be connected to (FUNCSEL); the datasheet's GPIO function
/// table says which instance and signal each pin has. The two chips agree on
/// these.
enum class Function : std::uint8_t {
  spi  = 1,
  uart = 2,
  i2c  = 3,
  pwm  = 4,
  sio  = 5, ///< The cores: output() and input() select it.
  pio0 = 6,
  pio1 = 7,
  hstx = 0, ///< RP2350 only: GPIO12 to 19.
};

/// One GPIO pin: setup, and read(), write() and toggle() from hal::gpio.
/// Edges: hal::pin_irq (exti.hpp).
/// @tparam N the GPIO number, not the board's pin number.
template <unsigned N>
struct pin : gpio {
  static_assert(N < mcu::config::pins, "hal: no such GPIO on this chip");

  static constexpr unsigned number = N; ///< The GPIO number.

  /// A general-purpose output.
  /// @param c push-pull or open drain, and the level it starts at.
  void output(gpio_output_config c = {}) const {
    open_drain = c.drive == Drive::open_drain;
    if (open_drain) {
      detail::set_reg<sio<"out_clr">>(mcu::sio, bit);
      write_impl(c.initial);
    } else {
      write_impl(c.initial);
      detail::set_reg<sio<"oe_set">>(mcu::sio, bit);
    }
    connect(funcsel(Function::sio), pad_input | drive_4ma);
  }

  /// A general-purpose input.
  /// RP2350 up to stepping A2 (erratum E9): the pull-down cannot bring a pin
  /// low again after it was high; use an external one of 8.2 kOhm or less.
  /// @param p bias.
  void input(Pull p = Pull::none) const {
    detail::set_reg<sio<"oe_clr">>(mcu::sio, bit);
    connect(funcsel(Function::sio), pad_input | drive_4ma | bias(p));
  }

  /// Connects a peripheral, input or output; I2C drives only low by itself.
  /// @param f the function.
  /// @param p bias.
  void alternate(Function f, Pull p = Pull::none) const {
    connect(funcsel(f), pad_input | drive_4ma | bias(p));
  }

  /// Analog mode, for the ADC's pins: the digital input and output are off.
  void analog() const {
    connect(0x1F, 1U << 7U); // no function; OD
  }

  /// hal::gpio_output_driver: drives the pin, atomically. Open drain: high
  /// lets go of it.
  /// @param level the level.
  void write_impl(Level level) const {
    if (open_drain) {
      if (level == Level::high) {
        detail::set_reg<sio<"oe_clr">>(mcu::sio, bit);
      } else {
        detail::set_reg<sio<"oe_set">>(mcu::sio, bit);
      }
    } else if (level == Level::high) {
      detail::set_reg<sio<"out_set">>(mcu::sio, bit);
    } else {
      detail::set_reg<sio<"out_clr">>(mcu::sio, bit);
    }
  }

  /// hal::gpio_output_driver: the level written.
  [[nodiscard]] auto driven_impl() const -> Level {
    if (open_drain) {
      return (detail::get_reg<sio<"oe">>(mcu::sio) & bit) != 0 ? Level::low
                                                               : Level::high;
    }
    return level(detail::get_reg<sio<"out">>(mcu::sio));
  }

  /// hal::gpio_input_driver: the level on the pin.
  [[nodiscard]] auto read_impl() const -> Level {
    return level(detail::get_reg<sio<"in">>(mcu::sio));
  }

private:
  /// The pads have no open drain mode, so writes make one of the output
  /// enable.
  static inline bool open_drain = false;

  static constexpr std::uint32_t bit = 1U << (N % 32);

  /// SIO's register for the pin: "gpio_out_set", from GPIO32 on
  /// "gpio_hi_out_set".
  template <stdx::ct_string R>
  static constexpr auto sio = [] {
    if constexpr (N < 32) {
      return stdx::ct_string{"gpio_"} + R;
    } else {
      return stdx::ct_string{"gpio_hi_"} + R;
    }
  }();

  // PADS_BANK0: IE and SCHMITT, DRIVE, and a pull. ISO (RP2350) stays 0: the
  // pad follows its settings.
  static constexpr std::uint32_t pad_input = 1U << 6U | 1U << 1U,
                                 drive_4ma = 1U << 4U;

  static constexpr auto bias(Pull p) -> std::uint32_t {
    return p == Pull::up ? 1U << 3U : p == Pull::down ? 1U << 2U : 0U;
  }

  static constexpr auto funcsel(Function f) -> std::uint32_t {
    return static_cast<std::uint32_t>(f);
  }

  static void connect(std::uint32_t function, std::uint32_t pad) {
    enable<mcu::io_bank0>();
    enable<mcu::pads_bank0>();
    detail::set_reg<detail::indexed<"gpio", N> + stdx::ct_string{"_ctrl"}>(
      mcu::io_bank0, function);
    detail::set_reg<detail::indexed<"gpio", N>>(mcu::pads_bank0, pad);
  }

  static auto level(std::uint32_t port) -> Level {
    return (port & bit) != 0 ? Level::high : Level::low;
  }
};

/// @}
} // namespace erworks::hal
