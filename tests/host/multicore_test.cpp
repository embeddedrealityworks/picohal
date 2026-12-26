// Core 1's start against a boot ROM that echoes, and parking it for the flash.
#include <hal/platform/multicore.hpp>

#include "chip.hpp"
#include "vectors.hpp"

#include <deque>
#include <vector>

extern "C" void erworks::hal::detail::erworks_park() {}

namespace {
using second = hal::core1<512>;
static_assert(hal::spinlocks::count == (rp2040 ? 31 : 18));

std::deque<std::uint32_t>  to_core0;
std::vector<std::uint32_t> heard; // by core 1
int                        garbled = 0;

void rom() {
  power_on();
  to_core0 = {7, 7}; // left from before
  heard.clear();
  auto const proc1 = d::field_mask<"frce_off", "proc1", decltype(mcu::psm)>;
  mock::on_store[at<mcu::psm, "frce_off">] =
    [=, was = 0U](std::uint32_t &v) mutable {
      if ((was & proc1) != 0 and (v & proc1) == 0) {
        to_core0.push_back(0); // out of reset
      }
      was = v;
    };
  mock::on_load[at<mcu::sio, "fifo_st">] = [](std::uint32_t &v) {
    v = 0b10U | (to_core0.empty() ? 0U : 1U);
  };
  mock::on_load[at<mcu::sio, "fifo_rd">] = [](std::uint32_t &v) {
    v = to_core0.front();
    to_core0.pop_front();
  };
  mock::on_store[at<mcu::sio, "fifo_wr">] = [](std::uint32_t &v) {
    heard.push_back(v);
    to_core0.push_back(heard.size() == 4 and garbled-- > 0 ? ~v : v);
    if (heard.size() >= 6 and v != 0 and v != 1 and
        heard[heard.size() - 4] == 1) {
      d::core1_park.running = 1; // it runs
    }
  };
}
} // namespace

auto main() -> int {
  "start: 0, 0, 1, the vector table, the stack, the entry"_test = [] {
    rom();
    reg<mcu::ppb, "vtor">() = 0x1000'0100U;
    second::start([] {});
    expect(heard.size() == 6U);
    expect(heard[0] == 0U and heard[1] == 0U and heard[2] == 1U);
    expect(heard[3] == 0x1000'0100U and heard[4] % 8 == 0U);
    expect(to_core0.empty());
    // Its interrupt is off on core 0.
    constexpr unsigned n = rp2040 ? 12 : 11;
    if constexpr (rp2040) {
      expect(reg<mcu::ppb, "nvic_icer">() == 1U << n);
    } else {
      expect(reg<mcu::ppb, "nvic_icer0">() == 1U << n);
    }
  };

  "start: over again when a word comes back wrong"_test = [] {
    rom();
    garbled                 = 1;
    reg<mcu::ppb, "vtor">() = 0x1000'0100U;
    second::start([] {});
    expect(heard.size() == 10U);
    expect(heard[4] == 0U and heard[5] == 0U and heard[6] == 1U);
  };

  "parking: only a core that runs, and it lets go"_test = [] {
    rom();
    d::core1_park = {};
    d::park_core1();
    expect(mock::log.empty());
    d::core1_park.running                 = 1;
    mock::on_store[at<mcu::dma, "intf1">] = [](std::uint32_t &v) {
      if (v == 1) {
        expect(d::core1_park.wanted == 1U);
        d::core1_park.parked = 1;
      }
    };
    d::park_core1();
    expect(d::core1_park.wanted == 1U and reg<mcu::dma, "intf1">() == 0U);
    d::core1_park = {};
  };

  "stop: asleep, and not waited for any more"_test = [] {
    rom();
    d::core1_park.running = 1;
    second::stop();
    expect(d::core1_park.running == 0U and to_core0.empty());
  };

  "FIFO: full, empty"_test = [] {
    mock::reset();
    expect(not hal::core_fifo::try_send(1));
    expect(not hal::core_fifo::try_receive().has_value());
    expect(stores<mcu::sio, "fifo_wr">().empty());
  };
}
