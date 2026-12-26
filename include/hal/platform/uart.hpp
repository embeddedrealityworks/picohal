#pragma once

/// @defgroup uart UART
/// Pico implementation of <hal/serial.hpp> (PL011), with its 32-byte FIFOs. The
/// application sets the pins (alternate()), calls init() in its RuntimeInit
/// step, and lists the port as a cib component with its irq in hal::interrupts,
/// next to hal::clock.
/// @code
/// using console = hal::uart<mcu::uart0>;
/// constexpr console port{};
/// hal::pin<0>{}.alternate(hal::Function::uart);               // TX
/// hal::pin<1>{}.alternate(hal::Function::uart, hal::Pull::up); // RX
/// console::init();
/// static_cast<void>(port.write("hello") | async::start_detached());
/// // in a component's config:
/// cib::extend<hal::serial_received<console>>(
///   [](hal::result<std::span<std::byte const>> r) {
///     ...
///   })
/// @endcode
/// Received bytes come in groups: at every fourth one, and when the line has
/// been idle for 32 bit times. With a hal::dma channel, writes take one
/// interrupt each instead of one for every 28 bytes:
/// @code
/// using console = hal::uart<mcu::uart0, {}, hal::dma<mcu::dma, 0>>;
/// // hal::interrupts<..., console::irq, console::dma_irq>
/// @endcode
/// shortcut: received bytes always go through the interrupt; the UART cannot
/// tell of an idle line when DMA empties its FIFO.
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>
#include <hal/serial.hpp>

#include <async/just_result_of.hpp>
#include <async/sequence.hpp>
#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <span>
#include <type_traits>

namespace erworks::hal {
/// @addtogroup uart
/// @{

/// A UART port: a hal::serial_driver.
/// @tparam G the instance (`mcu::uart0`...).
/// @tparam C baud rate, data bits, parity, stop bits.
/// @tparam TxDma a hal::dma channel for writes, or no_dma: then list its
/// dma_irq in hal::interrupts too.
template <auto G, serial_config C = serial_config{}, typename TxDma = no_dma>
struct uart : serial {
  static constexpr bool dma =
    not std::is_same_v<TxDma, no_dma>;                   ///< Writes go by DMA.
  static constexpr std::uint32_t baud = hz<C.baud>;      ///< Bit rate.
  static constexpr std::uint32_t clk  = clocks::peri_hz; ///< clk_peri.
  static_assert(C.data_bits >= 5 and C.data_bits <= 8,
                "hal: the UART does 5 to 8 data bits");
  static_assert(baud > 0 and baud <= clk / 16,
                "hal: baud rate above clk_peri / 16");

  /// clk / (16 * baud), in 64ths.
  static constexpr std::uint32_t divisor = (4 * clk + baud / 2) / baud;
  static_assert(divisor >> 6U <= 0xFFFF, "hal: baud rate too low");
  /// The rate it gives.
  static constexpr std::uint32_t actual = 4 * clk / divisor;
  static_assert((actual > baud ? actual - baud : baud - actual) * 100ULL <
                  baud * 2ULL,
                "hal: baud rate off by 2% or more at this clk_peri");

  /// LCR_H: WLEN, FEN, STP2, EPS, PEN.
  static constexpr std::uint32_t lcr_h =
    (C.data_bits - 5U) << 5U | 1U << 4U |
    (C.stop_bits == StopBits::two ? 1U << 3U : 0U) |
    (C.parity == Parity::even ? 1U << 2U : 0U) |
    (C.parity != Parity::none ? 1U << 1U : 0U);

  /// Out of reset, the line settings, both directions and the receive
  /// interrupts on.
  static void init() {
    restart<G>();
    detail::set_reg<"uartibrd">(G, divisor >> 6U);
    detail::set_reg<"uartfbrd">(G, divisor & 0x3FU);
    detail::set_reg<"uartlcr_h">(G, lcr_h); // also takes the divisor
    detail::set_reg<"uartifls">(G, 0U);     // at 4 bytes, both ways
    detail::set_reg<"uartimsc">(G, rx | rx_timeout);
    detail::set_reg<"uartcr">(G, 1U << 9U | 1U << 8U | 1U); // RXE, TXE, UARTEN
    if constexpr (dma) {
      TxDma::init();
      detail::set_reg<"uartdmacr">(G, 1U << 1U); // TXDMAE
    }
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "uart0".
  static constexpr auto trigger =
    name + stdx::ct_string{"_tx"}; ///< The async trigger a write waits on.

  /// The hal::serial_driver hook. No interrupt says that the last stop bit has
  /// left, so after the last byte is in the FIFO it looks once a millisecond.
  /// @param data the bytes.
  [[nodiscard]] static auto write_impl(std::span<std::byte const> data)
    -> async::sender auto {
    return detail::finish_on<trigger>(
             [data] {
               begin(data);
             },
             [] {
               if constexpr (dma) {
                 TxDma::stop();
               } else {
                 detail::clear_bits<"uartimsc">(G, tx);
               }
             }) |
           async::seq(poll_until(async::just_result_of([] {
                                   return (flags() & busy) == 0;
                                 }),
                                 std::identity{}));
  }

  /// The interrupt: received bytes and line errors to serial_received, more of
  /// the write into the FIFO.
  static void on_irq() {
    receive();
    if ((detail::get_reg<"uartmis">(G) & tx) != 0) {
      fill();
      if (pending.empty()) {
        detail::clear_bits<"uartimsc">(G, tx);
        detail::finish<trigger>({});
      }
    }
  }

  /// The DMA channel's interrupt: all is in the FIFO.
  static void on_dma_irq() {
    if constexpr (dma) {
      if (auto const r = TxDma::finished()) {
        detail::finish<trigger>(*r);
      }
    }
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  /// The UART interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name + stdx::ct_string{"_irq"}>,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      detail::on_irq_of<uart>();
    });

  /// Its cib configuration: the flow, its step, and the service it calls.
  /// Naming clock's step makes hal::clock a requirement: writes end on it.
  constexpr static auto config = [] {
    constexpr auto own =
      cib::config(cib::exports<irq_flow, serial_received<uart>>,
                  cib::extend<irq_flow>(*irq_step),
                  cib::extend<cib::EarlyRuntimeInit>(clock::start));
    if constexpr (dma) {
      return cib::config(own, detail::dma_interrupt<uart, name>::config);
    } else {
      return own;
    }
  }();

  /// The TxDma channel's interrupt, for hal::interrupts.
  using dma_irq = typename detail::dma_interrupt<uart, name>::irq;

private:
  static inline std::span<std::byte const> pending{};

  // UARTFR
  static constexpr std::uint32_t busy = 1U << 3U, rx_empty = 1U << 4U,
                                 tx_full = 1U << 5U;
  // UARTIMSC, UARTMIS, UARTICR
  static constexpr std::uint32_t rx = 1U << 4U, tx = 1U << 5U,
                                 rx_timeout = 1U << 6U;

  static auto flags() -> std::uint32_t {
    return detail::get_reg<"uartfr">(G);
  }

  /// The transmit interrupt only comes when the FIFO falls to its level, so
  /// the first bytes go in here; when that is all of them the FIFO may never
  /// have been above it.
  static void begin(std::span<std::byte const> data) {
    if constexpr (dma) {
      if (data.empty()) {
        detail::finish<trigger>({});
      } else {
        TxDma::template start<1>(detail::tx_request<G>,
                                 {detail::reg_address<"uartdr">(G), false},
                                 detail::dma_memory(data.data()),
                                 static_cast<std::uint32_t>(data.size()));
      }
      return;
    }
    pending = data;
    fill();
    if (pending.empty()) {
      detail::finish<trigger>({});
    } else {
      detail::set_bits<"uartimsc">(G, tx);
    }
  }

  static void fill() {
    while (not pending.empty() and (flags() & tx_full) == 0) {
      detail::set_reg<"uartdr">(
        G, std::to_integer<std::uint32_t>(pending.front()));
      pending = pending.subspan(1);
    }
  }

  static void receive() {
    detail::set_reg<"uarticr">(G, rx_timeout);
    std::array<std::byte, 32> bytes; // the FIFO's depth
    std::size_t               n    = 0;
    auto const                pass = [&] {
      if (n != 0) {
        cib::service<serial_received<uart>>(
          result<std::span<std::byte const>>{std::span{bytes}.first(n)});
        n = 0;
      }
    };
    while (n < bytes.size() and (flags() & rx_empty) == 0) {
      auto const dr = detail::get_reg<"uartdr">(G);
      // FE, PE, BE belong to this byte; OE says that later ones were lost.
      if ((dr & 0x700U) == 0) {
        bytes[n++] = static_cast<std::byte>(dr);
      }
      if ((dr & 0xF00U) != 0) {
        pass();
        cib::service<serial_received<uart>>(result<std::span<std::byte const>>{
          std::unexpected((dr & 0x700U) != 0 ? Error::bus : Error::overrun)});
      }
    }
    pass();
  }
};

/// @}
} // namespace erworks::hal
