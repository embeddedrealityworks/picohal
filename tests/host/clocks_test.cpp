// The clock tree on mock registers: the PLL settings, the order things are
// switched in, and what is left in reset. Then the watchdog and the reset
// cause.
#include <hal/platform/system.hpp>
#include <hal/platform/watchdog.hpp>

#include "chip.hpp"

#include <algorithm>

using namespace hal::units;

namespace {
namespace c = hal::clocks;

// The SDK's settings for the usual speeds.
static_assert(c::pll_for(12'000'000, 125'000'000) == c::pll_config{125, 6, 2});
static_assert(c::pll_for(12'000'000, 150'000'000) == c::pll_config{125, 5, 2});
static_assert(c::pll_for(12'000'000, 48'000'000).fbdiv * 12 ==
              48 * c::pll_for(12'000'000, 48'000'000).postdiv1 *
                c::pll_for(12'000'000, 48'000'000).postdiv2);
static_assert(c::pll_for(12'000'000, 123'456'789).fbdiv == 0);

// Oscillator, PLLs and muxes that do as they are told.
void hardware() {
  power_on();
  mock::on_load[at<mcu::xosc, "status">] = [](std::uint32_t &v) {
    v = reg<mcu::xosc, "ctrl">() == 0xFA'BAA0U ? 1U << 31U : 0U;
  };
  auto const lock = []<auto Pll>() {
    reg<Pll, "pwr">()            = 0x2D; // all off
    mock::on_load[at<Pll, "cs">] = [](std::uint32_t &v) {
      if ((reg<Pll, "pwr">() & 0b100001U) == 0 and
          reg<Pll, "fbdiv_int">() != 0) {
        v |= 1U << 31U;
      }
    };
  };
  lock.operator()<mcu::pll_sys>();
  lock.operator()<mcu::pll_usb>();
  mock::on_load[at<mcu::clocks, "clk_sys_selected">] = [](std::uint32_t &v) {
    v = 1U << (reg<mcu::clocks, "clk_sys_ctrl">() & 1U);
  };
  mock::on_load[at<mcu::clocks, "clk_ref_selected">] = [](std::uint32_t &v) {
    v = 1U << (reg<mcu::clocks, "clk_ref_ctrl">() & 3U);
  };
}

template <auto G, stdx::ct_string R>
auto last_store() -> std::ptrdiff_t {
  auto const it =
    std::find_if(mock::log.rbegin(), mock::log.rend(), [](auto const &a) {
      return a.store and a.address == at<G, R>;
    });
  return mock::log.rend() - it;
}

template <auto Watchdog>
void ticks() {
  if constexpr (rp2040) {
    expect(reg<Watchdog, "tick">() == (1U << 9U | 12U));
  } else {
    expect(reg<mcu::ticks, "timer0_cycles">() == 12U);
    expect(reg<mcu::ticks, "timer0_ctrl">() == 1U);
    expect(reg<mcu::ticks, "watchdog_ctrl">() == 1U);
  }
}

template <auto Watchdog>
void causes() {
  mock::reset();
  expect(hal::reset_cause() == hal::ResetCause::power_on);
  if constexpr (rp2040) {
    reg<mcu::vreg_and_chip_reset, "chip_reset">() = 1U << 16U;
  } else {
    reg<mcu::powman, "chip_reset">() = 1U << 18U;
  }
  expect(hal::reset_cause() == hal::ResetCause::pin);
  reg<Watchdog, "reason">() = 2;
  expect(hal::reset_cause() == hal::ResetCause::software);
  reg<Watchdog, "reason">() = 1;
  expect(hal::reset_cause() == hal::ResetCause::iwdg);
}
} // namespace

auto main() -> int {
  "the tree: PLLs, dividers, and clk_sys last"_test = [] {
    hardware();
    c::apply();
    expect(reg<mcu::pll_sys, "fbdiv_int">() == 125U);
    expect(reg<mcu::pll_sys, "prim">() ==
           ((rp2040 ? 6U : 5U) << 16U | 2U << 12U));
    expect(reg<mcu::pll_sys, "pwr">() == 0b100U); // DSMPD: no fractions
    expect(reg<mcu::clocks, "clk_ref_ctrl">() == 2U);
    expect(reg<mcu::clocks, "clk_sys_ctrl">() == 1U);
    expect(reg<mcu::clocks, "clk_sys_div">() ==
           (rp2040 ? 1U << 8U : 1U << 16U));
    expect(reg<mcu::clocks, "clk_peri_ctrl">() == 1U << 11U);
    expect(reg<mcu::clocks, "clk_adc_ctrl">() == 1U << 11U);
    expect(last_store<mcu::clocks, "clk_sys_ctrl">() >
           last_store<mcu::pll_sys, "pwr">());
    ticks<mcu::watchdog>();
  };

  "clk_sys leaves the PLL before the PLL is reset"_test = [] {
    hardware();
    reg<mcu::clocks, "clk_sys_ctrl">()            = 1; // an earlier program's
    mock::on_store[at<mcu::pll_sys, "fbdiv_int">] = [](std::uint32_t &) {
      expect((reg<mcu::clocks, "clk_sys_ctrl">() & 1U) == 0U);
    };
    c::apply();
  };

  "the flash's pins stay out of reset, the drivers' blocks in it"_test = [] {
    hardware();
    reg<mcu::resets, "reset">() = 0; // an earlier program's
    c::apply();
    using resets  = decltype(mcu::resets);
    auto const in = reg<mcu::resets, "reset">();
    expect((in & d::field_mask<"reset", "io_qspi", resets>) == 0U);
    expect((in & d::field_mask<"reset", "pads_qspi", resets>) == 0U);
    expect((in & d::field_mask<"reset", "pll_sys", resets>) == 0U);
    expect((in & d::field_mask<"reset", "uart0", resets>) != 0U);
    expect((in & d::field_mask<"reset", "io_bank0", resets>) != 0U);
  };

  "watchdog: loaded before it runs, resets all but the oscillators"_test = [] {
    mock::reset();
    using dog = hal::iwdg<mcu::watchdog, {.timeout = 2000 * ms}>;
    dog::start();
    expect(reg<mcu::watchdog, "load">() == (rp2040 ? 4'000'000U : 2'000'000U));
    expect(reg<mcu::watchdog, "ctrl">() == 1U << 30U);
    expect(last_store<mcu::watchdog, "ctrl">() >
           last_store<mcu::watchdog, "load">());
    expect(reg<mcu::psm, "wdsel">() == (rp2040 ? 0x1FFFCU : 0x1FF'FFF3U));
    mock::log.clear();
    dog::kick();
    expect(mock::log.size() == 1U);
  };

  "reset cause"_test = [] {
    causes<mcu::watchdog>();
  };
}
