// Pins, pin interrupts, PWM and the interrupt controller on mock registers.
#include <hal/platform/exti.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/timer.hpp>

#include "chip.hpp"

#include <cib/cib.hpp>

using namespace hal::units;

// The vector table names them; startup.cpp has them on the chip.
extern "C" {
std::uint32_t _estack;

void _reset() {}

void _default() {}

void _nmi() {}

void _hardfault() {}

void _memmanage() {}

void _busfault() {}

void _usagefault() {}

void _svcall() {}

void _debugmon() {}

void _pendsv() {}

void _systick() {}
}

namespace {
constexpr hal::pin<13> button{};
using press  = hal::pin_irq<button, hal::Edge::falling>;
using change = hal::pin_irq<hal::pin<12>{}, hal::Edge::both>;
static_assert(hal::pin_interrupt<press>);

int presses = 0;

struct app {
  constexpr static auto config =
    cib::config(cib::extend<hal::gpio_changed<press::pin_t>>([] {
      ++presses;
    }));
};

struct project {
  constexpr static auto config = cib::components<press, app>;
};

// SIO's set and clear registers.
void sio() {
  auto const wire = []<stdx::ct_string R>() {
    mock::on_store[at<mcu::sio, R + stdx::ct_string{"_set"}>] =
      [](std::uint32_t &v) {
        reg<mcu::sio, R>() |= v;
      };
    mock::on_store[at<mcu::sio, R + stdx::ct_string{"_clr"}>] =
      [](std::uint32_t &v) {
        reg<mcu::sio, R>() &= ~v;
      };
  };
  wire.operator()<"gpio_out">();
  wire.operator()<"gpio_oe">();
}

// Write 1 to clear.
template <auto G, stdx::ct_string R>
void clears() {
  mock::on_store[at<G, R>] = [](std::uint32_t &v) {
    v = 0;
  };
}
} // namespace

auto main() -> int {
  "output: the level is there before the pin drives"_test = [] {
    power_on();
    sio();
    mock::on_store[at<mcu::io_bank0, "gpio5_ctrl">] = [](std::uint32_t &v) {
      expect(v == 5U);
      expect(reg<mcu::sio, "gpio_out">() == 1U << 5U);
      expect(reg<mcu::sio, "gpio_oe">() == 1U << 5U);
    };
    constexpr hal::pin<5> led{};
    led.output({.initial = hal::Level::high});
    expect(reg<mcu::pads_bank0, "gpio5">() == 0b0101'0010U);
    led.toggle();
    expect(reg<mcu::sio, "gpio_out">() == 0U);
    led.toggle();
    expect(reg<mcu::sio, "gpio_out">() == 1U << 5U);
  };

  "open drain: high lets go, and is never driven"_test = [] {
    power_on();
    sio();
    constexpr hal::pin<6> line{};
    line.output({.drive = hal::Drive::open_drain, .initial = hal::Level::high});
    expect(reg<mcu::sio, "gpio_oe">() == 0U);
    line.toggle();
    expect(reg<mcu::sio, "gpio_oe">() == 1U << 6U);
    expect(reg<mcu::sio, "gpio_out">() == 0U);
    line.toggle();
    expect(reg<mcu::sio, "gpio_oe">() == 0U);
  };

  "input with a pull-up, a peripheral, analog"_test = [] {
    power_on();
    button.input(hal::Pull::up);
    expect(reg<mcu::pads_bank0, "gpio13">() == 0b0101'1010U);
    reg<mcu::sio, "gpio_in">() = 1U << 13U;
    expect(button.read() == hal::Level::high);
    button.alternate(hal::Function::uart);
    expect(reg<mcu::io_bank0, "gpio13_ctrl">() == 2U);
    button.analog();
    expect(reg<mcu::io_bank0, "gpio13_ctrl">() == 0x1FU);
    expect(reg<mcu::pads_bank0, "gpio13">() == 1U << 7U);
  };

  "pin interrupt: its own edge calls the service once"_test = [] {
    cib::nexus<project>{}.init();
    power_on();
    clears<mcu::io_bank0, "intr1">();
    press::enable();
    change::enable();
    expect(reg<mcu::io_bank0, "proc0_inte1">() ==
           (0b0100U << 20U | 0b1100U << 16U));
    reg<mcu::io_bank0, "intr1">() = 0b1100U << 16U; // pin 12's
    press::on_irq();
    expect(presses == 0);
    reg<mcu::io_bank0, "intr1">() = 0b0100U << 20U;
    mock::log.clear();
    press::on_irq();
    press::on_irq();
    expect(presses == 1);
    expect(stores<mcu::io_bank0, "intr1">().size() == 1U);
    change::disable();
    expect(reg<mcu::io_bank0, "proc0_inte1">() == 0b0100U << 20U);
  };

  "NVIC: the priority in the top bits, the others' kept"_test = [] {
    mock::reset();
    reg<mcu::ppb, "nvic_ipr3">() = 0x4040'4040U;
    hal::nvic::irq_init<true, hal::irq_num_t{16 + 13}, hal::nvic::middle>();
    expect(reg<mcu::ppb, "nvic_ipr3">() == 0x4040'8040U);
    if constexpr (rp2040) {
      expect(reg<mcu::ppb, "nvic_iser">() == 1U << 13U);
    } else {
      expect(reg<mcu::ppb, "nvic_iser0">() == 1U << 13U);
    }
  };

  "PWM: period, 100 % and one channel at a time"_test = [] {
    power_on();
    using led = hal::pwm<hal::pwm_slice(25), {.frequency = 1000 * Hz}>;
    static_assert(hal::pwm_slice(25) == 4 and hal::pwm_channel(25) == 1);
    static_assert(led::divider * led::steps <= led::cycles);
    static_assert((led::steps + 1) * led::divider > led::cycles);
    led::init();
    led::duty(1, 1000);
    expect(reg<mcu::pwm, "ch4_cc">() == led::steps << 16U);
    led::duty(0, 500);
    expect(reg<mcu::pwm, "ch4_cc">() == (led::steps << 16U | led::steps / 2));
    led::duty(1, 0);
    expect(reg<mcu::pwm, "ch4_cc">() == led::steps / 2);
  };

  "periodic: a tick each period, none lost to a late caller"_test = [] {
    power_on();
    constexpr std::conditional_t<rp2040, decltype(mcu::timer),
                                 decltype(mcu::timer0)>
      timer{};
    using tick = hal::periodic<timer, 1000 * Hz>;
    auto &now  = reg<timer, "timerawl">();
    now        = 0xFFFF'FF00U; // across the wrap
    tick::start();
    expect(tick::wait(0 * ms).error() == hal::Error::timeout);
    now += 2500;
    expect(tick::wait(0 * ms).has_value());
    expect(tick::wait(0 * ms).has_value());
    expect(not tick::wait(0 * ms).has_value());
  };
}
