#pragma once

/// @file
/// What the USB controller's two modes, device and host, share: its 4 KB of
/// memory and its start.
#include <hal/platform/detail/regs.hpp>

#include <pico/mcu.hpp>

#include <cstddef>
#include <cstdint>

namespace erworks::hal::detail {

struct usb_memory {
  static constexpr std::uint32_t size    = 4096;
  static constexpr std::uint32_t buffers = 0x180; ///< Up to here: controls.

  // Buffer control, with the length in the low 10 bits.
  static constexpr std::uint32_t available = 1U << 10U, stalled = 1U << 11U,
                                 pid1 = 1U << 13U, last = 1U << 14U,
                                 full = 1U << 15U;

  static auto base() -> std::uintptr_t {
    return reg_address<"setup_packet_low">(mcu::usb_device_dpram);
  }

  static auto word(std::uint32_t a) -> std::uint32_t volatile & {
    return *reinterpret_cast<std::uint32_t volatile *>(base() + a);
  }

  static auto byte(std::size_t a) -> std::uint8_t volatile & {
    return *reinterpret_cast<std::uint8_t volatile *>(base() + a);
  }

  /// Three cycles or more of the controller's 48 MHz; one is at most 4 of
  /// clk_sys.
  static void wait() {
    for (int i = 0; i < 4; ++i) {
      asm volatile("nop\n nop\n nop");
    }
  }

  /// Gives the controller a buffer: it must see the rest before AVAILABLE.
  static void hand_over(std::uint32_t volatile &buffer_control,
                        std::uint32_t           v) {
    buffer_control = v;
    wait();
    buffer_control = v | available;
  }
};

/// Out of reset, on the USB pins, the controls cleared, as if VBUS were always
/// there.
template <auto G>
void start_usb(bool host) {
  constexpr auto bit = field_mask<"reset", "usbctrl", decltype(mcu::resets)>;
  set_bits<"reset">(mcu::resets, bit);
  clear_bits<"reset">(mcu::resets, bit);
  while ((get_reg<"reset_done">(mcu::resets) & bit) == 0) {}
  for (std::uint32_t a = 0; a < usb_memory::buffers; a += 4) {
    usb_memory::word(a) = 0;
  }
  set_reg<"usb_muxing">(G, 1U << 3U | 1U);    // SOFTCON, TO_PHY
  set_reg<"usb_pwr">(G, 1U << 3U | 1U << 2U); // VBUS_DETECT, forced
  // HOST_NDEVICE, CONTROLLER_EN; RP2350: PHY_ISO off
  set_reg<"main_ctrl">(G, (host ? 1U << 1U : 0U) | 1U);
}

} // namespace erworks::hal::detail
