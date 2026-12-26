#pragma once

/// @defgroup chip Chip
/// Pico implementation of <hal/system.hpp>: the unique id, the flash size,
/// reset, and the boot ROM's USB drive (BOOTSEL).
///
/// @code
/// auto const id = hal::chip::uid(); // a USB serial number
/// hal::chip::enter_bootloader();    // then copy a .uf2, or `picotool load`
/// @endcode
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/detail/rom.hpp>
#include <hal/platform/flash.hpp>
#include <hal/platform/watchdog.hpp>
#include <hal/system.hpp>

#include <pico/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::hal {
/// @addtogroup chip
/// @{

/// The chip: a hal::chip_info.
struct chip {
  /// The 64-bit unique id, then four zeros: the bytes in the order picotool and
  /// the Pico SDK show them. RP2040 has none itself, it is the flash chip's
  /// (interrupts are off while it is read).
  static auto uid() -> std::array<std::uint8_t, 12> {
    std::array<std::uint8_t, 12> id{};
    if constexpr (clocks::rp2040) {
      detail::run_flash_job({.id = id.data()});
    } else {
      // CHIP_INFO: which words follow, the package, the device id.
      std::array<std::uint32_t, 4> info{};
      auto const                   get_sys_info = detail::rom_function<int(
        std::uint32_t *, std::uint32_t, std::uint32_t)>('G', 'S');
      get_sys_info(info.data(), info.size(), 0x0001);
      for (std::size_t i = 0; i < 8; ++i) {
        id[i] =
          static_cast<std::uint8_t>(info[3 - i / 4] >> (8U * (3 - i % 4)));
      }
    }
    return id;
  }

  /// Flash size in KB, from the cross file: the chip does not know it.
  static auto flash_kb() -> std::uint32_t {
    return mcu::config::flash_kb;
  }

  /// Resets the chip, by its watchdog: a reset of the core alone would leave
  /// the peripherals running.
  [[noreturn]] static void reset() {
    detail::watchdog_resets_all();
    detail::set_bits<"ctrl">(mcu::watchdog, 1U << 31U); // TRIGGER
    halt();
  }

  /// Resets into the boot ROM's USB drive.
  [[noreturn]] static void enter_bootloader() {
    if constexpr (clocks::rp2040) {
      // No activity LED, both interfaces.
      detail::rom_function<void(std::uint32_t, std::uint32_t)>('U', 'B')(0, 0);
    } else {
      // BOOTSEL, does not return; in 10 ms.
      detail::rom_function<int(std::uint32_t, std::uint32_t, std::uint32_t,
                               std::uint32_t)>('R', 'B')(0x102, 10, 0, 0);
    }
    halt();
  }

private:
  [[noreturn]] static void halt() {
    while (true) {
      asm volatile("");
    }
  }
};

/// @}
} // namespace erworks::hal
