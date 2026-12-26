#pragma once

/// @defgroup pio_uart PIO UART
/// More UARTs than the chip has: <hal/serial.hpp> on two state machines of a
/// PIO, on any pins. It is used like hal::uart: the application sets the pins,
/// calls init() in its RuntimeInit step, and lists the port as a cib component
/// with its irq in hal::interrupts, next to hal::clock.
/// @code
/// using gps = hal::pio_uart<mcu::pio0, {.tx = 8, .rx = 9,
///                                       .line = {.baud = 9600 * Hz}}>;
/// constexpr gps port{};
/// hal::pin<8>{}.alternate(hal::Function::pio0);
/// hal::pin<9>{}.alternate(hal::Function::pio0, hal::Pull::up);
/// if (not gps::init()) { ... } // no room left in the PIO
/// static_cast<void>(port.write("hello") | async::start_detached());
/// @endcode
/// Received bytes come to hal::serial_received<gps> one or a few at a time.
///
/// shortcut: an interrupt for each byte, both ways; let DMA move them when that
/// costs too much, above some 500 kbaud.
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/pio.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>
#include <hal/serial.hpp>

#include <async/just_result_of.hpp>
#include <async/sequence.hpp>
#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <span>

namespace erworks::hal {
/// @addtogroup pio_uart
/// @{

/// A PIO UART's pins, state machines and line settings.
struct pio_uart_config {
  unsigned tx;          ///< The GPIO it sends on, 0 to 31.
  unsigned rx;          ///< The GPIO it receives on; tx to hear itself.
  unsigned tx_sm = 0;   ///< The state machine that sends, for this port only.
  unsigned rx_sm = 1;   ///< The one that receives, for this port only.
  serial_config line{}; ///< Baud rate, data bits, parity, stop bits.
};

namespace detail {
  // Both run at 8 cycles a bit; N bits between the start and the stop bit.
  template <unsigned N>
  inline constexpr std::array<std::uint16_t, 6> uart_tx_program{
    0x98A0,                                        // 0 pull block  side 1
    static_cast<std::uint16_t>(0xF720 | (N - 1U)), // 1 set x, N-1  side 0 [7]
    0x6001,                                        // 2 out pins, 1
    0x0642,                                        // 3 jmp x-- 2          [6]
    // Two, so that address 0 comes when the stop bit is over, not when it
    // begins: idle() looks at it.
    0xBD42, // 4 nop         side 1 [5]
    0xB842, // 5 nop         side 1
  };

  template <unsigned N>
  inline constexpr std::array<std::uint16_t, 7> uart_rx_program{
    0x20A0,                                        // 0 wait 1 pin 0
    0x2020,                                        // 1 wait 0 pin 0
    static_cast<std::uint16_t>(0xEA20 | (N - 1U)), // 2 set x, N-1 [10]
    0x4001, // 3 in pins, 1                           in the middle of each bit
    0x0643, // 4 jmp x-- 3 [6]
    0x4001, // 5 in pins, 1                           the stop bit
    0x8000, // 6 push noblock
  };
} // namespace detail

/// A UART port on a PIO: a hal::serial_driver.
/// @tparam G the PIO (`mcu::pio0`...).
/// @tparam C pins, state machines, line settings.
template <auto G, pio_uart_config C>
struct pio_uart : serial {
  static constexpr serial_config line = C.line;        ///< Line settings.
  static constexpr std::uint32_t baud = hz<line.baud>; ///< Bit rate.
  static_assert(C.tx < mcu::config::pins and C.tx < 32 and
                  C.rx < mcu::config::pins and C.rx < 32,
                "hal: PIO UART on GPIO0 to 31");
  static_assert(C.tx_sm != C.rx_sm, "hal: a PIO UART needs 2 state machines");
  static_assert(line.data_bits >= 5 and line.data_bits <= 8,
                "hal: the PIO UART does 5 to 8 data bits");
  static_assert(baud >= 1200, "hal: PIO UART baud rate below 1200");
  static_assert(baud <= clocks::sys_hz / 8,
                "hal: PIO UART baud rate above clk_sys / 8");

  /// clk_sys / (8 * baud), in 256ths.
  static constexpr auto divisor =
    static_cast<std::uint32_t>((32ULL * clocks::sys_hz + baud / 2) / baud);

  static constexpr auto name = decltype(G)::name + stdx::ct_string{"_uart"} +
                               detail::num<C.tx_sm>; ///< "pio0_uart0"...
  static constexpr auto trigger =
    name + stdx::ct_string{"_tx"}; ///< The async trigger a write waits on.

  /// The programs into the PIO, both state machines on, the line high, the
  /// receive interrupt on.
  /// @return Error::denied when the PIO has no room for the programs; writes
  /// then fail with it too.
  static auto init() -> result<> {
    tx_at.reset();
    auto const t = pio<G>::load(tx_program);
    auto const r = pio<G>::load(rx_program);
    if (not t or not r) {
      return std::unexpected(Error::denied);
    }
    detail::clear_bits<"irq0_inte">(G, tx_ready | rx_ready);
    tx::setup({
      .clkdiv    = divisor << 8U,
      .execctrl  = 1U << 30U | tx::wrap(*t, tx_program.size()), // SIDE_EN
      .shiftctrl = 1U << 30U | 1U << 19U, // FJOIN_TX, OUT_SHIFTDIR right
      // SIDESET_COUNT 2 with its enable, SET_COUNT and OUT_COUNT 1; the bases.
      .pinctrl =
        2U << 29U | 1U << 26U | 1U << 20U | C.tx << 10U | C.tx << 5U | C.tx,
    });
    tx::execute(0xE001U); // set pins, 1
    tx::execute(0xE081U); // set pindirs, 1
    rx::setup({
      .clkdiv    = divisor << 8U,
      .execctrl  = rx::wrap(*r, rx_program.size()),
      .shiftctrl = 1U << 31U | 1U << 18U, // FJOIN_RX, IN_SHIFTDIR right
      .pinctrl   = C.rx << 15U,           // IN_BASE
    });
    detail::set_reg<"fdebug">(G, rx_lost); // from before
    tx::start(*t);
    rx::start(*r);
    detail::set_bits<"irq0_inte">(G, rx_ready);
    tx_at = *t;
    return {};
  }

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
               detail::clear_bits<"irq0_inte">(G, tx_ready);
             }) |
           async::seq(poll_until(async::just_result_of([] {
                                   return idle();
                                 }),
                                 std::identity{}));
  }

  /// The interrupt, which the PIO's other drivers share: received bytes and
  /// line errors to serial_received, more of the write into the FIFO.
  static void on_irq() {
    auto const now = detail::get_reg<"irq0_ints">(G);
    if ((now & rx_ready) != 0) {
      receive();
    }
    if ((now & tx_ready) != 0) {
      fill();
      if (pending.empty()) {
        detail::clear_bits<"irq0_inte">(G, tx_ready);
        detail::finish<trigger>({});
      }
    }
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  /// The PIO's first interrupt, for hal::interrupts.
  using irq =
    interrupt::irq<name,
                   device_irq<decltype(G)::name + stdx::ct_string{"_irq_0"}>,
                   nvic::middle,
                   interrupt::no_field_t,
                   interrupt::policies<>,
                   irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      detail::on_irq_of<pio_uart>();
    });

  /// Its cib configuration: the flow, its step, and the service it calls.
  /// Naming clock's step makes hal::clock a requirement: writes end on it.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow, serial_received<pio_uart>>,
                cib::extend<irq_flow>(*irq_step),
                cib::extend<cib::EarlyRuntimeInit>(clock::start));

private:
  using tx = detail::state_machine<G, C.tx_sm>;
  using rx = detail::state_machine<G, C.rx_sm>;

  // The parity bit and a second stop bit are made here: to the program they are
  // data. Like other UARTs, it receives with one stop bit.
  static constexpr bool     parity  = line.parity != Parity::none;
  static constexpr unsigned rx_bits = line.data_bits + (parity ? 1U : 0U);
  static constexpr unsigned tx_bits =
    rx_bits + (line.stop_bits == StopBits::two ? 1U : 0U);
  static constexpr auto const &tx_program = detail::uart_tx_program<tx_bits>;
  static constexpr auto const &rx_program = detail::uart_rx_program<rx_bits>;
  static_assert(tx_program.size() + rx_program.size() <= pio<G>::size);

  // IRQ0_INTE, IRQ0_INTS; FDEBUG.RXSTALL
  static constexpr std::uint32_t rx_ready = rx::on, tx_ready = tx::on << 4U,
                                 rx_lost = rx::on;

  static inline std::span<std::byte const>  pending{};
  static inline std::optional<std::uint8_t> tx_at{}; ///< Set by init().

  static constexpr auto parity_of(std::uint32_t data) -> std::uint32_t {
    return (static_cast<unsigned>(std::popcount(data)) +
            (line.parity == Parity::odd ? 1U : 0U)) &
           1U;
  }

  static void begin(std::span<std::byte const> data) {
    if (not tx_at) {
      detail::finish<trigger>(std::unexpected(Error::denied));
      return;
    }
    pending = data;
    fill();
    if (pending.empty()) {
      detail::finish<trigger>({});
    } else {
      detail::set_bits<"irq0_inte">(G, tx_ready);
    }
  }

  static void fill() {
    constexpr std::uint32_t data_mask = (1U << line.data_bits) - 1U;
    while (not pending.empty() and not tx::tx_full()) {
      auto word = std::to_integer<std::uint32_t>(pending.front()) & data_mask;
      if constexpr (parity) {
        word |= parity_of(word) << line.data_bits;
      }
      tx::push(word | 1U << rx_bits); // the second stop bit, if it is sent
      pending = pending.subspan(1);
    }
  }

  /// Everything sent: the program waits for the next byte.
  static auto idle() -> bool {
    return tx::tx_empty() and tx::address() == *tx_at;
  }

  static void receive() {
    std::array<std::byte, 8> bytes; // the FIFO's depth
    std::size_t              n    = 0;
    auto const               pass = [&] {
      if (n != 0) {
        cib::service<serial_received<pio_uart>>(
          result<std::span<std::byte const>>{std::span{bytes}.first(n)});
        n = 0;
      }
    };
    auto const fail = [&](Error e) {
      pass();
      cib::service<serial_received<pio_uart>>(
        result<std::span<std::byte const>>{std::unexpected(e)});
    };
    while (n < bytes.size() and not rx::rx_empty()) {
      // The stop bit came in last, at the top.
      auto const word = rx::pull() >> (31U - rx_bits);
      auto const data = word & ((1U << line.data_bits) - 1U);
      bool const good =
        (word >> rx_bits & 1U) != 0 and
        (not parity or (word >> line.data_bits & 1U) == parity_of(data));
      if (good) {
        bytes[n++] = static_cast<std::byte>(data);
      } else {
        fail(Error::bus);
      }
    }
    pass();
    if ((detail::get_reg<"fdebug">(G) & rx_lost) != 0) {
      detail::set_reg<"fdebug">(G, rx_lost); // write 1 to clear
      fail(Error::overrun);
    }
  }
};

/// @}
} // namespace erworks::hal
