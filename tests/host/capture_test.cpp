// The pulse capture: its program runs on a PIO state machine simulated here,
// against a square wave.
#include <hal/platform/timer.hpp>

#include "chip.hpp"

#include <cstdint>
#include <cstdlib>
#include <deque>

namespace {
using namespace hal::units;
using fan = hal::capture<mcu::pio0, 1, 16>;
static_assert(hal::pulse_capture<fan>);

// The signal, in cycles of clk_sys.
struct wave {
  std::uint64_t period, high, phase = 0;

  [[nodiscard]] auto at(std::uint64_t cycle) const -> bool {
    return (cycle + phase) % period < high;
  }
};

std::deque<std::uint32_t> fifo;

template <std::size_t... I>
auto memory(std::index_sequence<I...>) -> std::array<std::uint32_t, 32> {
  return {reg<mcu::pio0, d::indexed<"instr_mem", I>>()...};
}

// The instructions that the program has, a cycle each, until it has pushed
// twice or limit is over.
void state_machine(wave const &w, std::uint64_t limit) {
  auto const    code = memory(std::make_index_sequence<32>{});
  auto const    exec = reg<mcu::pio0, "sm1_execctrl">();
  std::uint32_t pc   = reg<mcu::pio0, "sm1_instr">() & 0x1FU;
  std::uint32_t x = 0, y = 0, isr = 0;
  for (std::uint64_t cycle = 0; cycle < limit and fifo.size() < 2; ++cycle) {
    auto const i    = code[pc];
    bool const pin  = w.at(cycle);
    auto       next = pc == (exec >> 12U & 0x1FU) ? exec >> 7U & 0x1FU : pc + 1;
    switch (i >> 13U) {
    case 0: // JMP
      switch (i >> 5U & 7U) {
      case 2: // x--
        next = x != 0 ? i & 0x1FU : next;
        --x;
        break;
      case 6: // pin
        next = pin ? i & 0x1FU : next;
        break;
      default:
        std::abort();
      }
      break;
    case 1: // WAIT pin 0
      expect((i & 0x7FU) == 0x20U);
      next = pin == ((i & 0x80U) != 0) ? next : pc;
      break;
    case 4: // PUSH block
      expect(i == 0x8020U);
      fifo.push_back(isr);
      break;
    case 5: { // MOV
      auto const from = i & 7U;
      auto const v    = from == 1 ? x : from == 2 ? y : from == 3 ? 0U : 0xBADU;
      auto const out  = (i >> 3U & 3U) == 1 ? ~v : v;
      switch (i >> 5U & 7U) {
      case 1:
        x = out;
        break;
      case 2:
        y = out;
        break;
      case 6:
        isr = out;
        break;
      default:
        std::abort();
      }
      break;
    }
    default:
      std::abort();
    }
    pc = next;
  }
}

void signal(wave w, std::uint64_t limit = 1'000'000'000) {
  power_on();
  fifo = {1, 2, 3}; // from before
  fan::init();
  mock::on_store[at<mcu::pio0, "sm1_shiftctrl">] =
    [joined = 0U](std::uint32_t &v) mutable {
      if ((v & 1U << 31U) != joined) { // a changed FJOIN_RX empties it
        fifo.clear();
      }
      joined = v & 1U << 31U;
    };
  mock::on_store[at<mcu::pio0, "ctrl">] = [=](std::uint32_t &v) {
    v &= 0xFU; // the restart bits clear themselves
    if ((v & 1U << 1U) != 0) {
      state_machine(w, limit);
    }
  };
  mock::on_load[at<mcu::pio0, "fstat">] = [](std::uint32_t &v) {
    v           = fifo.empty() ? 1U << 9U : 0U;
    // Time goes by, for the timeout.
    d::ms_ticks = d::ms_ticks + 1;
  };
  mock::on_load[at<mcu::pio0, "rxf1">] = [](std::uint32_t &v) {
    v = fifo.front();
    fifo.pop_front();
  };
}

constexpr std::uint64_t mhz = hal::clocks::sys_hz / 1'000'000;
} // namespace

auto main() -> int {
  "init: the pin, the wrap, the other state machines left alone"_test = [] {
    power_on();
    reg<mcu::pio0, "ctrl">() = 0b1111U;
    fan::init();
    expect(reg<mcu::pio0, "ctrl">() == 0b1101U);
    expect(d::get<"sm1_execctrl", "jmp_pin">(mcu::pio0) == 16U);
    expect(d::get<"sm1_execctrl", "wrap_top">(mcu::pio0) == 11U);
    expect(d::get<"sm1_execctrl", "wrap_bottom">(mcu::pio0) == 0U);
    expect(d::get<"sm1_pinctrl", "in_base">(mcu::pio0) == 16U);
    expect(reg<mcu::pio0, "sm1_clkdiv">() == 1U << 16U);
  };

  "read: a servo's pulse, wherever in the period it starts"_test = [] {
    for (std::uint64_t const start : {0U, 700U, 1600U, 19999U}) {
      signal({20000 * mhz, 1500 * mhz, start * mhz + 1});
      expect(fan::read(100 * ms) == hal::pulse{20000, 1500}) << start;
      expect((reg<mcu::pio0, "ctrl">() & 0b10U) == 0U);
    }
  };

  "read: short and lopsided ones"_test = [] {
    for (std::uint64_t phase = 0; phase < 4; ++phase) {
      signal({10 * mhz, 1 * mhz, phase});
      expect(fan::read(10 * ms) == hal::pulse{10, 1});
      signal({10 * mhz, 9 * mhz, phase});
      expect(fan::read(10 * ms) == hal::pulse{10, 9});
    }
    // The counts, to two cycles.
    for (std::uint64_t high = 1000; high < 1004; ++high) {
      signal({5001, high});
      fifo.clear();
      state_machine({5001, high}, 100'000);
      auto const width = 2 * std::uint64_t{~fifo[fifo.size() - 2]} + 1;
      auto const all   = 2 * std::uint64_t{~fifo[fifo.size() - 1]} + 3;
      expect(width + 2 >= high and width <= high + 2);
      expect(all + 2 >= 5001 and all <= 5003);
    }
  };

  "read: no signal"_test = [] {
    signal({1'000'000, 0}, 100'000);
    expect(fan::read(5 * ms).error() == hal::Error::timeout);
    signal({1'000'000, 1'000'000}, 100'000);
    expect(fan::read(5 * ms).error() == hal::Error::timeout);
    expect((reg<mcu::pio0, "ctrl">() & 0b10U) == 0U);
  };
}
