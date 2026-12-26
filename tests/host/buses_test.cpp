// UART, SPI and I2C against models of their FIFOs, driven through the ISR.
#include <hal/platform/i2c.hpp>
#include <hal/platform/spi.hpp>
#include <hal/platform/uart.hpp>

#include "chip.hpp"
#include "run.hpp"

#include <cib/cib.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

using namespace hal::units;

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
using bytes = std::vector<std::byte>;

auto counting(std::size_t n) -> bytes {
  bytes b(n);
  for (std::size_t i = 0; i < n; ++i) {
    b[i] = static_cast<std::byte>(i + 1);
  }
  return b;
}

void ms_later() {
  d::ms_ticks = d::ms_ticks + 1;
  hal::clock::run_timers();
}

// --- UART

using port_t = hal::uart<mcu::uart0>;
constexpr port_t port{};
static_assert(hal::serial_driver<port_t>);

bytes                   heard;
std::vector<hal::Error> errors;

struct app {
  // cib::top's, on the chip.
  constexpr static auto config =
    cib::config(cib::exports<cib::EarlyRuntimeInit>,
                cib::extend<hal::serial_received<port_t>>(
                  [](hal::result<std::span<std::byte const>> r) {
                    if (r) {
                      heard.insert(heard.end(), r->begin(), r->end());
                    } else {
                      errors.push_back(r.error());
                    }
                  }));
};

struct project {
  constexpr static auto config =
    cib::components<hal::system, hal::clock, port_t, app>;
};

struct uart_model {
  static inline std::deque<std::uint32_t> tx, rx;
  static inline bytes                     sent;

  static void start() {
    power_on();
    tx.clear();
    rx.clear();
    sent.clear();
    port_t::init();
    mock::on_store[at<mcu::uart0, "uartdr">] = [](std::uint32_t &v) {
      expect(tx.size() < 32U) << "transmit FIFO overrun";
      tx.push_back(v);
    };
    mock::on_load[at<mcu::uart0, "uartdr">] = [](std::uint32_t &v) {
      v = rx.front();
      rx.pop_front();
    };
    mock::on_load[at<mcu::uart0, "uartfr">] = [](std::uint32_t &v) {
      v = (tx.empty() ? 0U : 1U << 3U) | (rx.empty() ? 1U << 4U : 0U) |
          (tx.size() == 32 ? 1U << 5U : 0U);
    };
  }

  // The line takes a byte; true when the transmit interrupt comes.
  static auto shift() -> bool {
    sent.push_back(static_cast<std::byte>(tx.front()));
    tx.pop_front();
    bool const irq =
      tx.size() == 4 and (reg<mcu::uart0, "uartimsc">() & 1U << 5U) != 0;
    reg<mcu::uart0, "uartmis">() = irq ? 1U << 5U : 0U;
    return irq;
  }
};

// --- SPI

using spi_t = hal::spi_controller<mcu::spi0>;
constexpr spi_t spi_bus{};
static_assert(hal::spi_driver<spi_t>);

// A loopback: what is sent comes back inverted.
struct spi_model {
  static inline std::deque<std::uint32_t> rx;
  static inline bytes                     sent;

  static void start() {
    power_on();
    rx.clear();
    sent.clear();
    spi_t::init();
    mock::on_store[at<mcu::spi0, "sspdr">] = [](std::uint32_t &v) {
      expect(rx.size() < 8U) << "receive FIFO overrun";
      sent.push_back(static_cast<std::byte>(v));
      rx.push_back(~v & 0xFFU);
    };
    mock::on_load[at<mcu::spi0, "sspdr">] = [](std::uint32_t &v) {
      v = rx.front();
      rx.pop_front();
    };
    mock::on_load[at<mcu::spi0, "sspsr">] = [](std::uint32_t &v) {
      v = rx.empty() ? 0U : 1U << 2U;
    };
    mock::on_load[at<mcu::spi0, "sspmis">] = [](std::uint32_t &v) {
      v = rx.empty() ? 0U
                     : reg<mcu::spi0, "sspimsc">() & (rx.size() < 4 ? 2U : 6U);
    };
  }

  static auto raised() -> bool {
    return not rx.empty() and reg<mcu::spi0, "sspimsc">() != 0;
  }
};

// --- I2C

using i2c_t = hal::i2c_controller<mcu::i2c0, {.max_speed = 400 * kHz}>;
constexpr i2c_t i2c_bus{};
static_assert(hal::i2c_driver<i2c_t>);

constexpr std::uint32_t rx_full = 1U << 2U, tx_empty = 1U << 4U,
                        tx_abort = 1U << 6U, stopped = 1U << 9U;

// A device at 0x48 that answers reads by counting from 1, and refuses byte
// refused of a write.
struct i2c_model {
  static inline std::deque<std::uint32_t>  commands, rx;
  static inline bytes                      written;
  static inline std::vector<std::uint32_t> flags; // STOP, RESTART, CMD of each
  static inline std::uint32_t              raw = 0, source = 0;
  static inline std::uint8_t               next    = 0;
  static inline std::size_t                refused = ~0U;
  // The interrupt is served only once the bus has nothing left to do; one
  // command is then out of the FIFO, on the wire.
  static inline bool                       late    = false;
  static inline std::optional<std::uint32_t> shifting;

  static void start() {
    power_on();
    commands.clear();
    shifting.reset();
    rx.clear();
    written.clear();
    flags.clear();
    raw = source = 0;
    next         = 0;
    refused      = ~0U;
    i2c_t::init();
    mock::on_store[at<mcu::i2c0, "ic_data_cmd">] = [](std::uint32_t &v) {
      expect(commands.size() < 16U) << "command FIFO overrun";
      commands.push_back(v);
      shift();
    };
    mock::on_load[at<mcu::i2c0, "ic_data_cmd">] = [](std::uint32_t &v) {
      v = rx.front();
      rx.pop_front();
    };
    mock::on_load[at<mcu::i2c0, "ic_status">] = [](std::uint32_t &v) {
      v = (commands.size() < 16 ? 1U << 1U : 0U) | (rx.empty() ? 0U : 1U << 3U);
    };
    mock::on_load[at<mcu::i2c0, "ic_tx_abrt_source">] = [](std::uint32_t &v) {
      v = source;
    };
    mock::on_load[at<mcu::i2c0, "ic_clr_tx_abrt">] = [](std::uint32_t &) {
      raw &= ~tx_abort;
    };
    mock::on_load[at<mcu::i2c0, "ic_intr_stat">] = [](std::uint32_t &v) {
      v = (raw | (rx.empty() ? 0U : rx_full) |
           (commands.empty() and not shifting ? tx_empty : 0U)) &
          reg<mcu::i2c0, "ic_intr_mask">();
    };
  }

  // The next command leaves the FIFO.
  static void shift() {
    if (not shifting and not commands.empty()) {
      shifting = commands.front();
      commands.pop_front();
    }
  }

  // The bus does one command, or when late all there are.
  static auto raised() -> bool {
    do {
      if (shifting) {
        finish(*shifting);
      }
    } while (late and shifting);
    mock::on_load[at<mcu::i2c0, "ic_intr_stat">](
      reg<mcu::i2c0, "ic_intr_stat">());
    return true;
  }

  static void finish(std::uint32_t c) {
    shifting.reset();
    shift();
    flags.push_back(c >> 8U);
    if ((c & 1U << 9U) != 0) {
      raw |= stopped;
    }
    if (reg<mcu::i2c0, "ic_tar">() != 0x48) {
      abort(1U); // the address
    } else if ((c & 1U << 8U) != 0) {
      expect(rx.size() < 16U) << "receive FIFO overrun";
      rx.push_back(++next);
    } else if (written.size() == refused) {
      abort(1U << 3U);
    } else {
      written.push_back(static_cast<std::byte>(c));
    }
  }

  static void abort(std::uint32_t why) {
    commands.clear();
    shifting.reset();
    source  = why;
    raw    |= tx_abort | (why == 1U << 12U ? 0U : stopped);
  }
};
} // namespace

auto main() -> int {
  cib::nexus<project>{}.init();

  "UART line settings"_test = [] {
    // 125 MHz / (16 * 115200) = 67.82, 150 MHz: 81.38
    static_assert(port_t::divisor == (rp2040 ? 67 * 64 + 52 : 81 * 64 + 24));
    static_assert(port_t::lcr_h == 0b1110000);
    static_assert(
      hal::uart<mcu::uart0, {.data_bits = 7,
                             .parity    = hal::Parity::even,
                             .stop_bits = hal::StopBits::two}>::lcr_h ==
      0b1011110);
  };

  "UART write: a long one through the interrupt, in order"_test = [] {
    uart_model::start();
    auto const data = counting(100);
    outcome    out;
    start(port.write(data), out);
    while (not uart_model::tx.empty()) {
      if (uart_model::shift()) {
        port_t::on_irq();
      }
      expect(out.pending());
    }
    expect(uart_model::sent == data);
    ms_later(); // looks at BUSY again
    ms_later();
    expect(out.ok());
    expect((reg<mcu::uart0, "uartimsc">() & 1U << 5U) == 0U);
  };

  "UART write: one that fits needs no interrupt, but waits for the line"_test =
    [] {
      uart_model::start();
      outcome out;
      start(port.write("hey"), out);
      ms_later();
      ms_later();
      expect(out.pending());
      uart_model::tx.clear();
      ms_later();
      ms_later();
      expect(out.ok());
    };

  "UART write: stopped, the buffer is left alone"_test = [] {
    uart_model::start();
    auto const data = counting(100);
    outcome    out;
    stoppable  op{port.write(data), out};
    op.stop();
    expect(out.stopped);
    expect((reg<mcu::uart0, "uartimsc">() & 1U << 5U) == 0U);
  };

  "UART receive: bytes, then a framing error, then the rest"_test = [] {
    uart_model::start();
    uart_model::rx = {'a', 'b', 'x' | 1U << 8U, 'c', 'd' | 1U << 11U};
    port_t::on_irq();
    expect(heard == bytes{std::byte{'a'}, std::byte{'b'}, std::byte{'c'},
                          std::byte{'d'}});
    expect(errors == std::vector{hal::Error::bus, hal::Error::overrun});
  };

  "SPI dividers: the fastest that is not above"_test = [] {
    constexpr auto hz = [](std::uint32_t max) {
      auto const d = d::spi_dividers_for(125'000'000, max);
      return d.prescale == 0 ? 0 : 125'000'000 / (d.prescale * (d.scr + 1));
    };
    static_assert(hz(100'000'000) == 62'500'000);
    static_assert(hz(62'500'000) == 62'500'000);
    static_assert(hz(62'499'999) == 31'250'000);
    static_assert(hz(1'000'000) == 1'000'000 or hz(1'000'000) == 992'063);
    static_assert(hz(1000) == 0);
  };

  "SPI: longer than the FIFO, both ways"_test = [] {
    for (std::size_t const n : {1U, 3U, 8U, 9U, 100U}) {
      spi_model::start();
      auto const tx = counting(n);
      bytes      rx(n);
      auto const out =
        run(spi_bus.transfer(tx, rx), spi_model::raised, spi_t::on_irq);
      expect(out.ok() and spi_model::sent == tx);
      expect(std::ranges::equal(rx, tx, {}, [](std::byte b) {
        return ~b;
      }));
      expect(reg<mcu::spi0, "sspimsc">() == 0U);
    }
  };

  "SPI: a read sends the filler; nothing at all completes"_test = [] {
    spi_model::start();
    bytes      rx(5);
    auto const out = run(spi_bus.read(rx), spi_model::raised, spi_t::on_irq);
    expect(out.ok() and spi_model::sent == bytes(5, std::byte{0xFF}));
    outcome none;
    start(spi_bus.write({}), none);
    expect(none.ok());
  };

  "I2C timing: never above the speed asked for"_test = [] {
    static_assert(i2c_t::period == (rp2040 ? 313 : 375));
    static_assert(i2c_t::low + i2c_t::high == i2c_t::period);
  };

  "I2C: write, repeated start, a read longer than the FIFO"_test = [] {
    for (bool const late : {false, true}) {
      i2c_model::start();
      i2c_model::late = late;
      auto const tx   = counting(2);
      bytes      rx(40);
      auto const out =
        run(i2c_bus.write_read(0x48, tx, rx), i2c_model::raised, i2c_t::on_irq);
      expect(out.ok());
      expect(i2c_model::written == tx);
      expect(rx == counting(40));
      auto const &f = i2c_model::flags;
      expect(f.size() == 42U);
      expect(f[0] == 0U and f[1] == 0U);
      expect(f[2] == 0b101U); // RESTART, read
      expect(std::ranges::count(f, 0b001U) == 38);
      expect(f.back() == 0b011U); // STOP, read
      expect(reg<mcu::i2c0, "ic_intr_mask">() == 0U);
    }
    i2c_model::late = false;
  };

  "I2C: a long write"_test = [] {
    i2c_model::start();
    auto const tx = counting(50);
    auto const out =
      run(i2c_bus.write(0x48, tx), i2c_model::raised, i2c_t::on_irq);
    expect(out.ok() and i2c_model::written == tx);
    expect(i2c_model::flags.back() == 0b010U);
  };

  "I2C: nobody there, a refused byte, then a good transfer"_test = [] {
    i2c_model::start();
    auto const nobody =
      run(i2c_bus.probe(0x20), i2c_model::raised, i2c_t::on_irq);
    expect(nobody.error == hal::Error::nack);

    i2c_model::start();
    i2c_model::refused = 20;
    auto const tx      = counting(50);
    auto const refused =
      run(i2c_bus.write(0x48, tx), i2c_model::raised, i2c_t::on_irq);
    expect(refused.error == hal::Error::nack);
    expect(i2c_model::written.size() == 20U);

    i2c_model::raw     = 0; // IC_CLR_INTR, at the start of the next
    i2c_model::refused = ~0U;
    i2c_model::written.clear();
    auto const good =
      run(i2c_bus.write(0x48, tx), i2c_model::raised, i2c_t::on_irq);
    expect(good.ok() and i2c_model::written == tx);
    expect(run(i2c_bus.probe(0x48), i2c_model::raised, i2c_t::on_irq).ok());
  };

  "I2C: arbitration lost ends without waiting for a STOP"_test = [] {
    i2c_model::start();
    outcome out;
    start(i2c_bus.write(0x48, counting(3)), out);
    i2c_model::abort(1U << 12U);
    i2c_t::on_irq();
    expect(out.error == hal::Error::arbitration);
  };
}
