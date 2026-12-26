#pragma once

/// @defgroup usb_host USB host
/// The USB controller as a host for one low- or full-speed device: a
/// hal::usb_host_controller (<hal/usb.hpp>). Its calls wait, and need
/// hal::clock running: call them from the main loop, not from an interrupt. It
/// needs no pins and no interrupt.
///
/// @code
/// using host = hal::usb_host<mcu::usb>;
/// host::init();
/// // a device: let its plug settle for 100 ms, then
/// auto speed = host::reset_port(500 * ms);
/// std::array<std::uint8_t, 18> device{};
/// constexpr std::array<std::uint8_t, 8> get{0x80, 6, 0, 1, 0, 0, 8, 0};
/// host::control(0, get, std::span{device}.first(8), 100 * ms);
/// host::open(0, device[7]); // bMaxPacketSize0
/// // SET_ADDRESS, the configuration, SET_CONFIGURATION, then
/// host::open(0x81, 8);
/// auto n = host::transfer(1, 0x81, hal::usb_ep_type::interrupt, report,
///                         10 * ms); // Error::nack: nothing new
/// @endcode
/// The board gives the device its 5 V: a Pico's VBUS pin does not by itself.
///
/// shortcut: one packet at a time and no hub; RP2040's buffers allow two and
/// its polled endpoints several, for when a flash drive must be faster.
#include <hal/platform/detail/usb_memory.hpp>
#include <hal/platform/time.hpp>
#include <hal/usb.hpp>

#include <pico/mcu.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup usb_host
/// @{

/// The USB host controller: one object, called from one place.
/// @tparam G the instance (`mcu::usb`).
template <auto G>
struct usb_host {
  /// Out of reset, with the pull-downs that show a device, and the frames that
  /// keep it awake.
  static void init() {
    detail::start_usb<G>(true);
    detail::set_reg<"sie_ctrl">(G, idle);
    forget();
  }

  /// Whether a device is on the port.
  static auto connected() -> bool {
    return speed() != 0;
  }

  /// Resets the bus: the device answers at address 0, EP0 has 8 bytes. Takes
  /// at least 60 ms.
  /// @param t for the device to come back, from the end of the reset.
  /// @return its speed, Error::absent without one, or Error::timeout.
  static auto reset_port(milliseconds t) -> result<usb_speed> {
    constexpr auto ms = mp_units::si::milli<mp_units::si::second>;
    if (not connected()) {
      return std::unexpected(Error::absent);
    }
    forget();
    detail::set_bits<"sie_ctrl">(G, 1U << 13U); // RESET_BUS
    clock{}.delay(50 * ms);
    auto const late = clock{}.deadline(t);
    while (not connected()) {
      if (late()) {
        return std::unexpected(Error::timeout);
      }
    }
    clock{}.delay(10 * ms); // the device's time to recover
    return speed() == 1 ? usb_speed::low : usb_speed::full;
  }

  /// An endpoint's packet size, from DATA0. Ignored above 1023.
  /// @param ep its address, 0x80 set for IN; 0 is EP0 both ways.
  /// @param max wMaxPacketSize, for EP0 bMaxPacketSize0.
  static void open(std::uint8_t ep, std::uint16_t max) {
    if (max > 1023) {
      return;
    }
    if ((ep & 0xFU) == 0) {
      size[0] = size[1] = max;
      return;
    }
    size[index(ep)]  = max;
    data1           &= ~(1U << index(ep));
  }

  /// A control transfer.
  /// @param addr the device's address.
  /// @param setup the SETUP packet; its wLength is at most data.size().
  /// @param data the data stage, in the direction that setup tells.
  /// @param t for all of it.
  /// @return the bytes of the data stage, or why not: Error::denied (stalled,
  /// or data too small), Error::nack (the device was still busy after t),
  /// Error::timeout (no answer), Error::overrun (longer packets than open()
  /// was told), Error::bus.
  static auto control(std::uint8_t                     addr,
                      std::span<std::uint8_t const, 8> setup,
                      std::span<std::uint8_t>          data,
                      milliseconds t) -> result<std::size_t> {
    std::size_t const length = setup[6] | setup[7] << 8U;
    if (length > data.size()) {
      return std::unexpected(Error::denied);
    }
    auto const late = clock{}.deadline(t);
    for (std::size_t i = 0; i < setup.size(); ++i) {
      m::byte(i) = setup[i];
    }
    if (auto const r = attempt(late,
                               [&] {
                                 start(addr, 0, 1U << 1U); // SEND_SETUP
                               });
        not r) {
      return std::unexpected(r.error());
    }
    data1              |= 0b11U; // both stages start with DATA1
    bool const to_host  = length != 0 and (setup[0] & 0x80U) != 0;
    auto       moved    = result<std::size_t>{0};
    if (length != 0) {
      moved = move(addr, to_host ? 0x80 : 0, usb_ep_type::control,
                   data.first(length), late);
      if (not moved) {
        return moved;
      }
    }
    // The status stage: an empty packet the other way, still at DATA1.
    if (auto const r =
          move(addr, to_host ? 0 : 0x80, usb_ep_type::control, {}, late);
        not r) {
      return r;
    }
    return moved;
  }

  /// Moves data to or from an open endpoint; IN until data is full or a
  /// shorter packet comes.
  /// @param addr the device's address.
  /// @param ep the endpoint's, 0x80 set for IN.
  /// @param type as in its descriptor.
  /// @param data the bytes; for IN a multiple of the packet size.
  /// @param t for all of it.
  /// @return the bytes moved, also when t ends it after the first packet; else
  /// as control(), and Error::denied for an endpoint that is not open.
  static auto transfer(std::uint8_t            addr,
                       std::uint8_t            ep,
                       usb_ep_type             type,
                       std::span<std::uint8_t> data,
                       milliseconds            t) -> result<std::size_t> {
    if ((ep & 0xFU) == 0 or size[index(ep)] == 0) {
      return std::unexpected(Error::denied);
    }
    return move(addr, ep, type, data, clock{}.deadline(t));
  }

private:
  using m                                 = detail::usb_memory;
  // PULLDOWN_EN, KEEP_ALIVE_EN, SOF_EN
  static constexpr std::uint32_t idle     = 1U << 15U | 1U << 10U | 1U << 9U;
  // SIE_STATUS
  static constexpr std::uint32_t sequence = 1U << 31U, stall = 1U << 29U,
                                 nak = 1U << 28U, no_answer = 1U << 27U,
                                 overflow = 1U << 26U, bit_stuff = 1U << 25U,
                                 crc = 1U << 24U, complete = 1U << 18U;
  static constexpr std::uint32_t outcomes =
    sequence | stall | nak | no_answer | overflow | bit_stuff | crc | complete;
  // The memory: the controls and the buffer of the one endpoint used here.
  static constexpr std::uint32_t buffer_control   = 0x80,
                                 endpoint_control = 0x100;

  // OUT n at 2n, IN n at 2n + 1.
  static inline std::array<std::uint16_t, 32> size{}; ///< Largest packets.
  static inline std::uint32_t data1{}; ///< The next packet is DATA1.

  static constexpr auto index(unsigned ep) -> unsigned {
    return (ep & 0xFU) * 2 + ((ep & 0x80U) != 0 ? 1 : 0);
  }

  static void forget() {
    size    = {};
    size[0] = size[1] = 8;
    data1             = 0;
  }

  static auto speed() -> std::uint32_t {
    return detail::get<"sie_status", "speed">(G);
  }

  /// START_TRANS after the rest: the controller's clock is slower.
  static void start(std::uint8_t addr, std::uint8_t ep, std::uint32_t what) {
    detail::set_reg<"addr_endp">(G, (ep & 0xFU) << 16U | (addr & 0x7FU));
    detail::set_reg<"sie_ctrl">(G, idle | what);
    m::wait();
    detail::set_reg<"sie_ctrl">(G, idle | what | 1U);
  }

  /// Begins a transaction and waits for its end; three times when it was
  /// garbled. After a NAK the controller tries again by itself.
  static auto attempt(auto const &late, auto begin) -> result<> {
    auto error = Error::bus;
    for (int i = 0; i < 3; ++i) {
      detail::clear_bits<"sie_status">(G, outcomes);
      detail::clear_bits<"buff_status">(G, 1U);
      begin();
      auto status = detail::get_reg<"sie_status">(G);
      while ((status & (outcomes & ~nak)) == 0) {
        if (late()) {
          detail::set_reg<"sie_ctrl">(G, idle | 1U << 4U); // STOP_TRANS
          m::wait();
          // It may have ended just before.
          status = detail::get_reg<"sie_status">(G);
          if ((status & (outcomes & ~nak)) != 0) {
            break;
          }
          m::word(buffer_control) = 0;
          return std::unexpected((status & nak) != 0 ? Error::nack
                                                     : Error::timeout);
        }
        status = detail::get_reg<"sie_status">(G);
      }
      if ((status & stall) != 0) {
        return std::unexpected(Error::denied);
      }
      if ((status & overflow) != 0) {
        return std::unexpected(Error::overrun);
      }
      if ((status & (sequence | no_answer | bit_stuff | crc)) == 0) {
        return {};
      }
      error = (status & no_answer) != 0 ? Error::timeout : Error::bus;
    }
    return std::unexpected(error);
  }

  static auto move(std::uint8_t            addr,
                   std::uint8_t            ep,
                   usb_ep_type             type,
                   std::span<std::uint8_t> data,
                   auto const             &late) -> result<std::size_t> {
    auto const        e    = index(ep);
    bool const        in   = (ep & 0x80U) != 0;
    std::size_t const max  = size[e];
    std::size_t       done = 0;
    do {
      auto const n = std::min(max, data.size() - done);
      if (not in) {
        for (std::size_t i = 0; i < n; ++i) {
          m::byte(m::buffers + i) = data[done + i];
        }
      }
      auto const r = attempt(late, [&] {
        // ENABLE, INTERRUPT_PER_BUFF, ENDPOINT_TYPE, BUFFER_ADDRESS
        m::word(endpoint_control) = 1U << 31U | 1U << 29U |
                                    static_cast<std::uint32_t>(type) << 26U |
                                    m::buffers;
        m::hand_over(m::word(buffer_control),
                     m::last | ((data1 >> e & 1U) != 0 ? m::pid1 : 0U) |
                       (in ? static_cast<std::uint32_t>(max)
                           : static_cast<std::uint32_t>(n) | m::full));
        start(addr, ep, in ? 1U << 3U : 1U << 2U); // RECEIVE_DATA, SEND_DATA
      });
      if (not r) {
        // What came before counts, or it would be lost.
        if (r.error() == Error::nack and done != 0) {
          return done;
        }
        return std::unexpected(r.error());
      }
      if (type != usb_ep_type::iso) {
        data1 ^= 1U << e;
      }
      if (not in) {
        done += n;
        continue;
      }
      std::size_t const length = m::word(buffer_control) & 0x3FFU;
      if (length > n) {
        return std::unexpected(Error::overrun);
      }
      for (std::size_t i = 0; i < length; ++i) {
        data[done + i] = m::byte(m::buffers + i);
      }
      done += length;
      if (length < max) {
        break;
      }
    } while (done < data.size());
    return done;
  }
};

/// @}
} // namespace erworks::hal
