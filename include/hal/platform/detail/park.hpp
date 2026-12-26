#pragma once

/// @file
/// Core 1 waiting in RAM while the flash cannot be read. hal::core1
/// (<hal/platform/multicore.hpp>) has the interrupt that takes it there.
#include <hal/platform/detail/regs.hpp>

#include <pico/mcu.hpp>

#include <cstdint>

namespace erworks::hal::detail {

/// Set by core 1 but for wanted.
struct park_state {
  std::uint32_t volatile running = 0; ///< Its interrupt is on.
  std::uint32_t volatile wanted  = 0; ///< Core 0 needs the flash.
  std::uint32_t volatile parked  = 0; ///< It is in RAM.
};

inline park_state core1_park{};

/// src/flash_ram.cpp, in RAM: waits there while wanted.
extern "C" void erworks_park();

/// Sends core 1 there if it runs. Clear core1_park.wanted to let it go on.
inline void park_core1() {
  if (core1_park.running == 0) {
    return;
  }
  while (core1_park.parked != 0) {} // still leaving the last time
  core1_park.wanted = 1;
  set_bits<"intf1">(mcu::dma, 1U); // forces DMA_IRQ_1, on in core 1 only
  while (core1_park.parked == 0) {}
  clear_bits<"intf1">(mcu::dma, 1U);
  static_cast<void>(get_reg<"intf1">(mcu::dma)); // it has arrived
}

} // namespace erworks::hal::detail
