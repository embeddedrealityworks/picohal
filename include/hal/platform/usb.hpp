#pragma once

/// @defgroup usb USB
/// The USB controller as a full-speed device: a polled hal::usb_controller
/// (<hal/usb.hpp>). Run it with the middleware `usb` stack; it needs no pins
/// and no interrupt.
///
/// @code
/// usb::device<hal::usb<mcu::usb>, usb::cdc> dev{{.product = "pico"}};
/// dev.init();
/// while (true) { dev.task(); }
/// @endcode
///
/// shortcut: a device only, no host; one buffer for each endpoint; and RP2040
/// silicon from B2 on (B0 and B1 need the workaround for erratum E5).
#include <hal/platform/detail/regs.hpp>
#include <hal/usb.hpp>

#include <pico/mcu.hpp>

#include <algorithm>
#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup usb
/// @{

/// The USB device controller. Its state is in its own 4 KB of memory: one
/// object, and an application calls it from one place.
/// @tparam G the instance (`mcu::usb`).
template <auto G>
struct usb {
  /// Out of reset, on the USB pins, as if VBUS were always there.
  static void init() {
    constexpr auto bit =
      detail::field_mask<"reset", "usbctrl", decltype(mcu::resets)>;
    detail::set_bits<"reset">(mcu::resets, bit);
    detail::clear_bits<"reset">(mcu::resets, bit);
    while ((detail::get_reg<"reset_done">(mcu::resets) & bit) == 0) {}
    for (std::uint32_t a = 0; a < buffers; a += 4) {
      word(a) = 0;
    }
    forget();
    detail::set_reg<"usb_muxing">(G, 1U << 3U | 1U);    // SOFTCON, TO_PHY
    detail::set_reg<"usb_pwr">(G, 1U << 3U | 1U << 2U); // VBUS_DETECT, forced
    detail::set_reg<"main_ctrl">(G, 1U); // CONTROLLER_EN; RP2350: PHY_ISO off
    detail::set_reg<"sie_ctrl">(G, 1U << 29U); // EP0_INT_1BUF
  }

  /// The D+ pull-up: the host sees the device.
  static void connect(bool on) {
    if (on) {
      detail::set_bits<"sie_ctrl">(G, 1U << 16U); // PULLUP_EN
    } else {
      detail::clear_bits<"sie_ctrl">(G, 1U << 16U);
    }
  }

  /// The address given by the host.
  static void set_address(std::uint8_t a) {
    detail::set_reg<"addr_endp">(G, a & 0x7FU);
  }

  /// Opens one direction of ep, from DATA0 (EP0 is always open). Ignored when
  /// the memory is full.
  /// @param max its largest packet: 64, or for iso 1023.
  static void open(std::uint8_t ep, usb_ep_type type, std::uint16_t max) {
    auto const e = index(ep);
    if (e < 2) {
      return;
    }
    // Configured again: the same buffer.
    if (size[e] < max) {
      auto const bytes = (max + 63U) & ~63U;
      if (free + bytes > memory) {
        return;
      }
      at[e]    = static_cast<std::uint16_t>(free);
      size[e]  = max;
      free    += bytes;
    }
    // ENABLE, INTERRUPT_PER_BUFF, ENDPOINT_TYPE, BUFFER_ADDRESS
    endpoint_control(e) =
      1U << 31U | 1U << 29U | static_cast<std::uint32_t>(type) << 26U | at[e];
    data1 &= ~(1U << e);
    if (is_in(e)) {
      buffer_control(e) = 0;
    } else {
      receive(e);
    }
  }

  /// STALL or not, then from DATA0; EP0 in both directions, until the next
  /// SETUP.
  static void stall(std::uint8_t ep, bool on) {
    auto const e = index(ep);
    if (e < 2) {
      if (on) {
        buffer_control(0) = stalled;
        buffer_control(1) = stalled;
        detail::set_reg<"ep_stall_arm">(G, 0b11U);
      }
      return;
    }
    data1 &= ~(1U << e);
    if (on) {
      buffer_control(e) = stalled;
    } else if (is_in(e)) {
      buffer_control(e) = 0;
    } else {
      receive(e);
    }
  }

  /// Gives one packet, of at most the endpoint's size, to the host's next IN.
  /// @return false while the last one waits.
  static auto write(std::uint8_t ep, std::span<std::uint8_t const> tx) -> bool {
    auto const e = index(ep | 0x80U);
    if ((buffer_control(e) & available) != 0) {
      return false;
    }
    for (std::size_t i = 0; i < tx.size(); ++i) {
      byte(at[e] + i) = tx[i];
    }
    arm(e, static_cast<std::uint32_t>(tx.size()) | full);
    return true;
  }

  /// Copies the packet poll() told of, up to rx.size(), and takes the next one.
  /// @return the bytes copied.
  static auto read(std::uint8_t ep, std::span<std::uint8_t> rx) -> std::size_t {
    auto const e = index(ep & 0x7FU);
    if (e == 1 and setup) {
      return read_setup(rx);
    }
    std::size_t const length = buffer_control(e) & 0x3FFU;
    auto const        n      = std::min(length, rx.size());
    for (std::size_t i = 0; i < n; ++i) {
      rx[i] = byte(at[e] + i);
    }
    if (e != 1) {
      receive(e);
    } else {
      ep0_out -= std::min<std::size_t>(ep0_out, length);
      if (ep0_out != 0) {
        receive(1);
      }
    }
    return n;
  }

  /// One event: a bus reset first; then the packets, before a SETUP, which
  /// came after those of EP0; then suspend and resume.
  static auto poll() -> usb_event {
    auto const status = detail::get_reg<"sie_status">(G);
    if ((status & bus_reset) != 0) {
      detail::clear_bits<"sie_status">(G, bus_reset | setup_received);
      detail::clear_bits<"buff_status">(G, ~0U);
      set_address(0);
      for (std::uint32_t a = 8; a < buffers; a += 4) {
        word(a) = 0;
      }
      forget();
      return {usb_event::reset, 0};
    }
    if (auto const done = detail::get_reg<"buff_status">(G); done != 0) {
      auto const e = static_cast<unsigned>(std::countr_zero(done));
      detail::clear_bits<"buff_status">(G, 1U << e);
      auto const n = static_cast<std::uint8_t>(e / 2);
      return is_in(e)
               ? usb_event{usb_event::in, static_cast<std::uint8_t>(n | 0x80U)}
               : usb_event{usb_event::out, n};
    }
    if ((status & setup_received) != 0) {
      detail::clear_bits<"sie_status">(G, setup_received);
      // What was left of the last control transfer.
      buffer_control(0) = 0;
      buffer_control(1) = 0;
      setup             = true;
      return {usb_event::setup, 0};
    }
    auto const changes = detail::get_reg<"intr">(G);
    if ((changes & 1U << 14U) != 0) { // DEV_SUSPEND
      detail::clear_bits<"sie_status">(G, 1U << 4U);
      return {usb_event::suspend, 0};
    }
    if ((changes & 1U << 15U) != 0) { // DEV_RESUME_FROM_HOST
      detail::clear_bits<"sie_status">(G, 1U << 11U);
      return {usb_event::resume, 0};
    }
    return {};
  }

private:
  // SIE_STATUS
  static constexpr std::uint32_t bus_reset      = 1U << 19U,
                                 setup_received = 1U << 17U;
  // Buffer control: LENGTH_0 below them.
  static constexpr std::uint32_t available = 1U << 10U, stalled = 1U << 11U,
                                 pid1 = 1U << 13U, full = 1U << 15U;
  // The memory: SETUP, the controls, EP0's buffer (both ways), the others'.
  static constexpr std::uint32_t ep0_buffer = 0x100, buffers = 0x180,
                                 memory = 4096;

  // Of endpoint n the IN direction is 2n, the OUT direction 2n + 1: the order
  // of BUFF_STATUS and of the controls.
  static inline std::array<std::uint16_t, 32> at{};   ///< Buffers.
  static inline std::array<std::uint16_t, 32> size{}; ///< Largest packets.
  static inline std::uint32_t                 free{};
  static inline std::uint32_t data1{};   ///< The next packet is DATA1.
  static inline std::size_t   ep0_out{}; ///< Data stage bytes to come.
  static inline bool          setup{};   ///< poll() told of one, not read yet.

  static constexpr auto index(unsigned ep) -> unsigned {
    return (ep & 0xFU) * 2 + ((ep & 0x80U) != 0 ? 0 : 1);
  }

  static constexpr auto is_in(unsigned e) -> bool {
    return e % 2 == 0;
  }

  static void forget() {
    size    = {};
    at      = {ep0_buffer, ep0_buffer};
    size[0] = size[1] = 64;
    free              = buffers;
    data1             = 0;
    ep0_out           = 0;
    setup             = false;
  }

  static auto base() -> std::uintptr_t {
    return detail::reg_address<"setup_packet_low">(mcu::usb_device_dpram);
  }

  static auto word(std::uint32_t a) -> std::uint32_t volatile & {
    return *reinterpret_cast<std::uint32_t volatile *>(base() + a);
  }

  static auto byte(std::size_t a) -> std::uint8_t volatile & {
    return *reinterpret_cast<std::uint8_t volatile *>(base() + a);
  }

  static auto endpoint_control(unsigned e) -> std::uint32_t volatile & {
    return word(4 * e); // from EP1
  }

  static auto buffer_control(unsigned e) -> std::uint32_t volatile & {
    return word(0x80 + 4 * e);
  }

  /// Hands the buffer over, with the packet's PID.
  static void arm(unsigned e, std::uint32_t control) {
    control           |= (data1 >> e & 1U) != 0 ? pid1 : 0U;
    data1             ^= 1U << e;
    buffer_control(e)  = control;
    // The controller must see the rest before AVAILABLE: a cycle of its 48 MHz
    // is at most 4 of clk_sys.
    for (int i = 0; i < 4; ++i) {
      asm volatile("nop\n nop\n nop");
    }
    buffer_control(e) = control | available;
  }

  static void receive(unsigned e) {
    arm(e, size[e]);
  }

  /// Takes the SETUP packet, and prepares for the data or status stage that
  /// the host sends. Without one EP0 stays closed to OUT: the next SETUP's data
  /// must not land in a buffer meant for something else.
  static auto read_setup(std::span<std::uint8_t> rx) -> std::size_t {
    setup = false;
    std::array<std::uint8_t, 8> packet{};
    for (std::size_t i = 0; i < packet.size(); ++i) {
      packet[i] = byte(i);
    }
    auto const n = std::min(packet.size(), rx.size());
    std::copy_n(packet.begin(), n, rx.begin());
    data1                     |= 0b11U; // both stages start with DATA1
    std::size_t const length   = packet[6] | packet[7] << 8U;
    bool const        to_host  = (packet[0] & 0x80U) != 0;
    ep0_out                    = to_host ? 0 : length;
    if (length != 0) {
      receive(1);
    }
    return n;
  }
};

/// @}
} // namespace erworks::hal
