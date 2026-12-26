#pragma once

/// @defgroup clocks Clocks
/// The clock tree: the crystal, both PLLs, clk_sys and clk_peri at the cross
/// file's `pico_sys_hz` (125 MHz on RP2040, 150 MHz on RP2350 when it gives
/// none), clk_ref on the crystal, clk_usb and clk_adc at 48 MHz, and the 1 us
/// tick of the timers and the watchdog.
///
/// hal::system applies it. The PLL settings are found, and checked against the
/// datasheet's limits, at compile time.
/// shortcut: no speeds that need a higher core voltage; set VREG first when a
/// board wants one.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/resets.hpp>

#include <pico/mcu.hpp>

#include <bit>
#include <cstdint>

namespace erworks::hal::clocks {
/// @addtogroup clocks
/// @{

/// PLL settings: output = crystal * fbdiv / (postdiv1 * postdiv2).
struct pll_config {
  std::uint32_t fbdiv = 0, postdiv1 = 0, postdiv2 = 0;

  /// Field by field.
  friend constexpr auto operator==(pll_config const &, pll_config const &)
    -> bool = default;
};

/// The settings that give exactly hz, with the fastest VCO (the least jitter).
/// The VCO runs at 750 to 1600 MHz, fbdiv is 16 to 320, the dividers 1 to 7.
/// @param xosc the crystal, Hz.
/// @param hz the output, Hz.
/// @return fbdiv 0 when there are none.
constexpr auto pll_for(std::uint32_t xosc, std::uint32_t hz) -> pll_config {
  for (std::uint32_t fbdiv = 320; fbdiv >= 16; --fbdiv) {
    std::uint64_t const vco = std::uint64_t{xosc} * fbdiv;
    if (vco > 1'600'000'000 or vco < 750'000'000) {
      continue;
    }
    for (std::uint32_t d1 = 7; d1 >= 1; --d1) {
      for (std::uint32_t d2 = d1; d2 >= 1; --d2) {
        if (std::uint64_t{hz} * d1 * d2 == vco) {
          return {fbdiv, d1, d2};
        }
      }
    }
  }
  return {};
}

inline constexpr bool rp2040 = mcu::config::chip == "rp2040";  ///< Else RP2350.
inline constexpr std::uint32_t xosc_hz = mcu::config::xosc_hz; ///< The crystal.
inline constexpr std::uint32_t sys_hz  = mcu::config::sys_hz;  ///< The cores.
inline constexpr std::uint32_t peri_hz = sys_hz;     ///< UART and SPI.
inline constexpr std::uint32_t usb_hz  = 48'000'000; ///< USB and ADC.

inline constexpr auto pll_sys = pll_for(xosc_hz, sys_hz);
inline constexpr auto pll_usb = pll_for(xosc_hz, usb_hz);

static_assert(xosc_hz >= 5'000'000 and xosc_hz <= 15'000'000,
              "hal: pico_xosc_hz must be 5 to 15 MHz");
static_assert(xosc_hz % 1'000'000 == 0,
              "hal: the 1 us tick needs a crystal of whole MHz");
static_assert(sys_hz <= (rp2040 ? 133'000'000U : 150'000'000U),
              "hal: pico_sys_hz above the chip's limit (133 or 150 MHz)");
static_assert(pll_sys.fbdiv != 0,
              "hal: no PLL setting gives pico_sys_hz from this crystal");
static_assert(pll_usb.fbdiv != 0,
              "hal: no PLL setting gives 48 MHz from this crystal");

/// @cond INTERNAL
namespace detail {
  using namespace erworks::hal::detail;

  template <auto Pll>
  void start_pll(pll_config c) {
    restart<Pll>();
    set_reg<"cs">(Pll, 1); // REFDIV
    set_reg<"fbdiv_int">(Pll, c.fbdiv);
    using G = decltype(Pll);
    clear_bits<"pwr">(Pll, field_mask<"pwr", "pd", G> |
                             field_mask<"pwr", "vcopd", G>);
    while (get<"cs", "lock">(Pll) == 0) {}
    set_reg<"prim">(Pll, c.postdiv1 << 16U | c.postdiv2 << 12U);
    clear_bits<"pwr">(Pll, field_mask<"pwr", "postdivpd", G>);
  }

  /// A divider to 1 (the integer part's place differs between the chips).
  template <stdx::ct_string R>
  void undivided() {
    if constexpr (has_reg<R,
                          decltype(mcu::clocks)>) { // RP2040: no clk_peri_div
      constexpr auto mask = field_mask<R, "int", decltype(mcu::clocks)>;
      set_reg<R>(mcu::clocks, mask & (~mask + 1U));
    }
  }

  /// clk_sys and clk_ref switch without glitches: wait for the new source.
  template <stdx::ct_string Clock>
  void select(std::uint32_t source) {
    update<Clock + stdx::ct_string{"_ctrl"}>(mcu::clocks, 0b11, source);
    while ((get_reg<Clock + stdx::ct_string{"_selected"}>(mcu::clocks) &
            1U << source) == 0) {}
  }

  /// The others have none: off, its first source (AUXSRC 0), on.
  template <stdx::ct_string Clock>
  void run() {
    constexpr auto ctrl   = Clock + stdx::ct_string{"_ctrl"};
    constexpr auto enable = field_mask<ctrl, "enable", decltype(mcu::clocks)>;
    clear_bits<ctrl>(mcu::clocks, enable);
    // Three cycles of the clock to stop; clk_sys is the crystal here, so a
    // register access takes longer than a cycle of any of them.
    for (int i = 0; i < 3; ++i) {
      static_cast<void>(get_reg<ctrl>(mcu::clocks));
    }
    undivided<Clock + stdx::ct_string{"_div"}>();
    clear_bits<ctrl>(mcu::clocks,
                     field_mask<ctrl, "auxsrc", decltype(mcu::clocks)>);
    set_bits<ctrl>(mcu::clocks, enable);
  }

  template <stdx::ct_string Tick>
  void start_tick() {
    set_reg<Tick + stdx::ct_string{"_cycles"}>(mcu::ticks, xosc_hz / 1'000'000);
    set_reg<Tick + stdx::ct_string{"_ctrl"}>(mcu::ticks, 1); // ENABLE
  }

  // A template, so that only the chip's own branch is compiled.
  template <auto Watchdog>
  void start_ticks() {
    if constexpr (has_reg<"tick", decltype(Watchdog)>) { // RP2040: one for all
      set_reg<"tick">(Watchdog,
                      1U << 9U | xosc_hz / 1'000'000); // ENABLE, CYCLES
    } else {
      start_tick<"watchdog">();
      start_tick<"timer0">();
      start_tick<"timer1">();
    }
  }
} // namespace detail

/// @endcond

/// Runs the chip from the crystal and the PLLs, whatever the boot ROM or an
/// earlier program left: peripherals go back into reset first, but for the
/// flash's pins and what this sets up itself.
inline void apply() {
  using namespace detail;
  using resets        = decltype(mcu::resets);
  // USB too stays: a debugger may be using it to reach the chip.
  constexpr auto kept = field_mask<"reset", "io_qspi", resets> |
                        field_mask<"reset", "pads_qspi", resets> |
                        field_mask<"reset", "pll_sys", resets> |
                        field_mask<"reset", "pll_usb", resets> |
                        field_mask<"reset", "usbctrl", resets> |
                        field_mask<"reset", "syscfg", resets>;
  set_bits<"reset">(mcu::resets, known_bits<"reset", resets> & ~kept);

  set_reg<"clk_sys_resus_ctrl">(mcu::clocks, 0);

  set_reg<"ctrl">(mcu::xosc, 0xAA0); // 1 to 15 MHz
  // About 1 ms, in units of 256 cycles.
  // shortcut: enough for the Pico's crystal; a slow one needs a multiple.
  set_reg<"startup">(mcu::xosc, (xosc_hz / 1000 + 128) / 256);
  set_bits<"ctrl">(mcu::xosc, 0xFABU << 12U); // ENABLE
  while (get<"status", "stable">(mcu::xosc) == 0) {}

  // Off the PLLs before they change.
  select<"clk_sys">(0); // clk_ref
  undivided<"clk_ref_div">();
  select<"clk_ref">(2); // the crystal
  start_pll<mcu::pll_sys>(clocks::pll_sys);
  start_pll<mcu::pll_usb>(clocks::pll_usb);

  run<"clk_peri">(); // clk_sys
  run<"clk_usb">();  // PLL_USB
  run<"clk_adc">();  // PLL_USB

  undivided<"clk_sys_div">();
  clear_bits<"clk_sys_ctrl">(mcu::clocks,
                             field_mask<"clk_sys_ctrl", "auxsrc",
                                        decltype(mcu::clocks)>); // PLL_SYS
  select<"clk_sys">(1);
  start_ticks<mcu::watchdog>();
}

/// @}
} // namespace erworks::hal::clocks
