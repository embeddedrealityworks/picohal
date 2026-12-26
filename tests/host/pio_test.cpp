// PIO programs side by side in one memory, and the PIO UART: its two state
// machines run on a simulator, wired together.
#include <hal/platform/pio_uart.hpp>
#include <hal/platform/timer.hpp>

#include "chip.hpp"
#include "pio_memory.hpp"
#include "run.hpp"
#include "vectors.hpp"

#include <cib/cib.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <vector>

using namespace hal::units;

namespace {
using bytes = std::vector<std::byte>;

// One state machine, a cycle of its divided clock at a time. It knows the
// instructions that the UART has.
template <unsigned Sm>
struct machine {
  std::deque<std::uint32_t> tx, rx;
  std::uint32_t             pc = 0, x = 0, isr = 0, osr = 0;
  unsigned                  delay = 0;

  static constexpr auto name = d::indexed<"sm", Sm>;

  template <stdx::ct_string R>
  static auto own() -> std::uint32_t & {
    return reg<mcu::pio0, name + R>();
  }

  void cycle(std::array<bool, 32> &pins) {
    if ((reg<mcu::pio0, "ctrl">() >> Sm & 1U) == 0) {
      return;
    }
    if (delay != 0) {
      --delay;
      return;
    }
    auto const i     = memory()[pc];
    auto const exec  = own<"_execctrl">();
    auto const where = own<"_pinctrl">();
    auto       wait  = i >> 8U & 0x1FU;
    if ((exec >> 30U & 1U) != 0) { // SIDE_EN
      expect(where >> 29U == 2U);
      if ((wait >> 4U) != 0) {
        pins[where >> 10U & 0x1FU] = (wait >> 3U & 1U) != 0;
      }
      wait &= 7U;
    }
    bool const in   = pins[where >> 15U & 0x1FU];
    auto       next = pc == (exec >> 12U & 0x1FU) ? exec >> 7U & 0x1FU : pc + 1;
    switch (i & 0xE0E0U) {
    case 0x0040U: // jmp x--
      next = x != 0 ? i & 0x1FU : next;
      --x;
      break;
    case 0x2020U: // wait 0 pin, wait 1 pin
    case 0x20A0U:
      if (in != ((i & 0x80U) != 0)) {
        return;
      }
      break;
    case 0x4000U: // in pins, 1; to the right
      expect((i & 0x1FU) == 1U and (own<"_shiftctrl">() >> 18U & 1U) == 1U);
      isr = isr >> 1U | (in ? 1U << 31U : 0U);
      break;
    case 0x6000U: // out pins, 1; to the right
      expect((i & 0x1FU) == 1U and (own<"_shiftctrl">() >> 19U & 1U) == 1U);
      expect((where >> 20U & 0x3FU) == 1U);
      pins[where & 0x1FU]   = (osr & 1U) != 0;
      osr                 >>= 1U;
      break;
    case 0x8000U: // push noblock
      if (rx.size() == 8) {
        reg<mcu::pio0, "fdebug">() |= 1U << Sm;
      } else {
        rx.push_back(isr);
      }
      isr = 0;
      break;
    case 0x80A0U: // pull block
      if (tx.empty()) {
        return;
      }
      osr = tx.front();
      tx.pop_front();
      break;
    case 0xA040U: // nop
      expect((i & 0x1FU) == 2U);
      break;
    case 0xE020U: // set x
      x = i & 0x1FU;
      break;
    default:
      std::abort();
    }
    pc    = next;
    delay = wait;
  }
};

template <typename Port, unsigned Tx, unsigned Rx, unsigned Pin>
struct model {
  static inline machine<Tx>             sender;
  static inline machine<Rx>             receiver;
  static inline std::array<bool, 32>    pins{};
  static inline std::vector<bool>       line; // the pin in each cycle
  static inline bytes                   heard;
  static inline std::vector<hal::Error> errors;

  struct app {
    constexpr static auto config =
      cib::config(cib::exports<cib::EarlyRuntimeInit>,
                  cib::extend<hal::serial_received<Port>>(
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
      cib::components<hal::system, hal::clock, Port, app>;
  };

  static void start() {
    static cib::nexus<project> nexus{};
    nexus.init();
    sender   = {};
    receiver = {};
    pins.fill(false);
    line.clear();
    heard.clear();
    errors.clear();
    // An instruction given to a state machine that is off: a jump or, for the
    // sender, its pin.
    mock::on_store[at<mcu::pio0,
                      d::indexed<"sm", Tx> + stdx::ct_string{"_instr"}>] =
      [](std::uint32_t &v) {
        if (v == 0xE001U) {
          pins[Pin] = true;
        } else if (v != 0xE081U) {
          expect(v < 32U);
          sender.pc = v;
        }
      };
    mock::on_store[at<mcu::pio0,
                      d::indexed<"sm", Rx> + stdx::ct_string{"_instr"}>] =
      [](std::uint32_t &v) {
        expect(v < 32U);
        receiver.pc = v;
      };
    mock::on_store[at<mcu::pio0, d::indexed<"txf", Tx>>] =
      [](std::uint32_t &v) {
        expect(sender.tx.size() < 8U) << "transmit FIFO overrun";
        sender.tx.push_back(v);
      };
    mock::on_load[at<mcu::pio0, d::indexed<"rxf", Rx>>] = [](std::uint32_t &v) {
      v = receiver.rx.front();
      receiver.rx.pop_front();
    };
    mock::on_load[at<mcu::pio0, "fstat">] = [](std::uint32_t &v) {
      v = (receiver.rx.empty() ? 1U << (8U + Rx) : 0U) |
          (sender.tx.size() == 8 ? 1U << (16U + Tx) : 0U) |
          (sender.tx.empty() ? 1U << (24U + Tx) : 0U);
    };
    mock::on_load[at<mcu::pio0,
                     d::indexed<"sm", Tx> + stdx::ct_string{"_addr"}>] =
      [](std::uint32_t &v) {
        v = sender.pc;
      };
    mock::on_load[at<mcu::pio0, "irq0_ints">] = [](std::uint32_t &v) {
      v = reg<mcu::pio0, "irq0_inte">() &
          ((receiver.rx.empty() ? 0U : 1U << Rx) |
           (sender.tx.size() < 8 ? 1U << (4U + Tx) : 0U));
    };
    mock::on_store[at<mcu::pio0, "fdebug">] = [](std::uint32_t &v) {
      v = 0; // write 1 to clear; only one flag is used
    };
    expect(Port::init().has_value());
  }

  static void cycles(unsigned n, bool interrupts = true) {
    for (unsigned i = 0; i < n; ++i) {
      sender.cycle(pins);
      receiver.cycle(pins);
      line.push_back(pins[Pin]);
      if (interrupts and d::get_reg<"irq0_ints">(mcu::pio0) != 0) {
        Port::on_irq();
      }
    }
  }
};

void ms_later() {
  d::ms_ticks = d::ms_ticks + 1;
  hal::clock::run_timers();
}

auto counting(std::size_t n) -> bytes {
  bytes b(n);
  for (std::size_t i = 0; i < n; ++i) {
    b[i] = static_cast<std::byte>(37 * i + 1);
  }
  return b;
}

// Three in one PIO: 12 + 6 + 7 instructions.
using fan  = hal::capture<mcu::pio0, 0, 16>;
using pump = hal::capture<mcu::pio0, 3, 17>;
using port =
  hal::pio_uart<mcu::pio0, {.tx = 4, .rx = 4, .tx_sm = 1, .rx_sm = 2}>;
using m = model<port, 1, 2, 4>;
static_assert(hal::serial_driver<port>);
static_assert(hal::pulse_capture<fan>);
constexpr port uart{};

// Same data bits and parity bit count: the same receive program.
using wide = hal::pio_uart<mcu::pio0,
                           {
                             .tx    = 5,
                             .rx    = 5,
                             .tx_sm = 0,
                             .rx_sm = 3,
                             .line  = {.data_bits = 7,
                                       .parity    = hal::Parity::even,
                                       .stop_bits = hal::StopBits::two}
}>;
using w    = model<wide, 0, 3, 5>;
constexpr wide wide_uart{};
} // namespace

auto main() -> int {
  "programs share the memory"_test = [] {
    power_on_loaded();
    fan::init();
    m::start();
    pump::init(); // the same program: no room taken
    auto const code = memory();
    expect(code[0] == 0x2020U and code[11] == 0x8020U); // capture, as it is
    expect(code[12] == 0x98A0U and code[18] == 0x20A0U);
    expect(code[12 + 3] == 0x0642U + 12U); // jumps moved, nothing else
    expect(code[12 + 2] == 0x6001U);
    expect(code[18 + 4] == 0x0643U + 18U);
    expect(code[25] == 0U);
    expect(d::get<"sm3_execctrl", "wrap_top">(mcu::pio0) == 11U);
    expect(d::get<"sm1_execctrl", "wrap_bottom">(mcu::pio0) == 12U);
    expect(d::get<"sm1_execctrl", "wrap_top">(mcu::pio0) == 17U);
    expect(d::get<"sm2_execctrl", "wrap_bottom">(mcu::pio0) == 18U);
    expect(d::get<"sm2_execctrl", "wrap_top">(mcu::pio0) == 24U);
    // Again: the same places.
    mock::log.clear();
    fan::init();
    expect(port::init().has_value());
    expect(stores<mcu::pio0, "instr_mem0">().empty() and
           stores<mcu::pio0, "instr_mem12">().empty());
  };

  "a frame: start bit, data from bit 0 on, stop bit, 8 cycles each"_test = [] {
    power_on_loaded();
    m::start();
    m::cycles(20);
    expect(m::line == std::vector<bool>(20, true)); // high before the first
    m::line.clear();
    bytes const data{std::byte{0x35}, std::byte{0xC0}};
    outcome     out;
    start(uart.write(data), out);
    m::cycles(8 * 20 + 1);
    std::vector<bool> expected{true}; // the pull
    for (auto const b : data) {
      auto const frame = std::to_integer<unsigned>(b) << 1U | 1U << 9U;
      for (unsigned i = 0; i < 10; ++i) {
        expected.insert(expected.end(), 8, (frame >> i & 1U) != 0);
      }
    }
    expect(m::line == expected);
    expect(m::heard == data and m::errors.empty());
    ms_later();
    ms_later();
    expect(out.ok());
  };

  "write: done when the last stop bit is over"_test = [] {
    power_on_loaded();
    m::start();
    m::cycles(20);
    outcome     out;
    bytes const one{std::byte{0}};
    start(uart.write(one), out);
    unsigned n = 0;
    while (out.pending() and n < 200) {
      m::cycles(1);
      ms_later();
      ms_later();
      ++n;
    }
    expect(out.ok());
    // The pull, then 10 bits; one cycle of the last may be left.
    expect(n >= 80U and n <= 82U) << n;
  };

  "write: longer than the FIFO, in order; then an empty one"_test = [] {
    power_on_loaded();
    m::start();
    auto const data = counting(100);
    outcome    out;
    start(uart.write(data), out);
    m::cycles(80 * 99);
    ms_later();
    expect(out.pending());
    m::cycles(80 * 2);
    ms_later();
    ms_later();
    expect(out.ok() and m::heard == data and m::errors.empty());
    expect((reg<mcu::pio0, "irq0_inte">() & 1U << 5U) == 0U);
    outcome none;
    start(uart.write(std::span<std::byte const>{}), none);
    ms_later();
    expect(none.ok());
  };

  "write: stopped, the buffer is left alone"_test = [] {
    power_on_loaded();
    m::start();
    auto const data = counting(100);
    outcome    out;
    stoppable  op{uart.write(data), out};
    op.stop();
    expect(out.stopped);
    expect((reg<mcu::pio0, "irq0_inte">() & 1U << 5U) == 0U);
  };

  "receive: a framing error, then the next byte"_test = [] {
    power_on_loaded();
    m::start();
    m::cycles(20);
    auto const hold = [](bool level, unsigned n) {
      for (unsigned i = 0; i < n; ++i) {
        m::pins[4] = level;
        m::receiver.cycle(m::pins);
        if (d::get_reg<"irq0_ints">(mcu::pio0) != 0) {
          port::on_irq();
        }
      }
    };
    hold(false, 8 * 12); // no stop bit
    expect(m::errors == std::vector{hal::Error::bus} and m::heard.empty());
    hold(true, 12);
    hold(false, 8);    // start
    hold(true, 8 * 9); // 0xFF, stop
    expect(m::heard == bytes{std::byte{0xFF}} and m::errors.size() == 1U);
  };

  "receive: more than the FIFO holds"_test = [] {
    power_on_loaded();
    m::start();
    auto const data = counting(12);
    for (auto const b : data) {
      while (m::sender.tx.size() == 8) {
        m::cycles(1, false);
      }
      m::sender.tx.push_back(std::to_integer<std::uint32_t>(b));
    }
    m::cycles(80 * 13, false);
    port::on_irq();
    expect(m::heard == bytes(data.begin(), data.begin() + 8));
    expect(m::errors == std::vector{hal::Error::overrun});
    port::on_irq();
    expect(m::errors.size() == 1U);
  };

  "no room left: denied, and nothing is touched"_test = [] {
    power_on_loaded();
    static constexpr std::array<std::uint16_t, 8> big{};
    expect(hal::pio<mcu::pio0>::load(big).error() == hal::Error::denied);
    expect(stores<mcu::pio0, "instr_mem25">().empty());
    // Its send program fits, 6 of 7; its receive program, 8 bits, is there.
    w::start();
    expect(hal::pio<mcu::pio0>::load(std::span{big}.first(2)).error() ==
           hal::Error::denied);
    expect(hal::pio<mcu::pio0>::load(std::span{big}.first(1)) ==
           std::uint8_t{31});
  };

  "7 bits, even parity, 2 stop bits; a wrong parity"_test = [] {
    power_on_loaded();
    w::start();
    w::cycles(20);
    w::line.clear();
    bytes const data{std::byte{0x07}, std::byte{0x7F}, std::byte{0x41}};
    outcome     out;
    start(wide_uart.write(data), out);
    w::cycles(1 + 3 * 88 + 8);
    expect(w::heard == data and w::errors.empty());
    unsigned const frame = 0x07U << 1U | 1U << 8U | 3U << 9U;
    for (unsigned i = 0; i < 11; ++i) {
      expect(w::line[1 + 8 * i + 4] == ((frame >> i & 1U) != 0)) << i;
    }
    ms_later();
    ms_later();
    expect(out.ok());
    expect(not w::line[1 + 88]);              // the next start bit
    w::sender.tx.push_back(0x07U | 1U << 8U); // parity bit 0
    w::cycles(100);
    expect(w::errors == std::vector{hal::Error::bus});
  };

  "a port without room refuses to write"_test = [] {
    power_on_loaded();
    using late =
      hal::pio_uart<mcu::pio0, {.tx = 6, .rx = 6, .line = {.data_bits = 5}}>;
    expect(late::init().error() == hal::Error::denied);
    outcome        out;
    constexpr late refused{};
    start(refused.write("x"), out);
    expect(out.error == hal::Error::denied);
    // So does a capture.
    using none = hal::capture<mcu::pio0, 2, 7>;
    expect(none::read(1 * ms).error() == hal::Error::denied);
  };

  "the divider"_test = [] {
    constexpr double got = hal::clocks::sys_hz / 8.0 / (port::divisor / 256.0);
    static_assert(got > 115'200 * 0.999 and got < 115'200 * 1.001);
    power_on_loaded();
    expect(port::init().has_value());
    expect(reg<mcu::pio0, "sm1_clkdiv">() == port::divisor << 8U);
  };
}
