// ADC, temperature and random numbers on mock registers, the flash on a buffer.
#include <hal/platform/adc.hpp>
#include <hal/platform/flash.hpp>
#include <hal/platform/rng.hpp>

#include "chip.hpp"
#include "run.hpp"

#include <algorithm>
#include <array>
#include <vector>

using namespace hal::units;

namespace {
using adc = hal::adc<mcu::adc>;
static_assert(hal::adc_device<adc>);
static_assert(hal::temperature_sensor<hal::internal_sensors<adc>>);

constexpr std::conditional_t<rp2040, decltype(mcu::rosc), decltype(mcu::trng)>
  source{};
using rng = hal::rng<source>;

template <auto G>
void random_numbers() {
  power_on();
  if constexpr (rp2040) {
    // Pairs that differ give their first bit: 1, then 0, and so on.
    mock::on_load[at<G, "randombit">] = [n = 0](std::uint32_t &v) mutable {
      auto const sample = n++ / 100; // it looks at every hundredth
      v = std::array<std::uint32_t, 8>{1, 1, 1, 0, 0, 0, 0, 1}[sample % 8];
    };
    rng::init();
    expect(rng::next(1 * ms) == hal::result<std::uint32_t>{0xAAAA'AAAAU});
    mock::reset(); // the oscillator stands still
    expect(rng::next(1 * ms).error() == hal::Error::timeout);
  } else {
    rng::init();
    reg<G, "rng_isr">()   = 1;
    reg<G, "ehr_data5">() = 0x1234;
    expect(rng::next(1 * ms) == hal::result<std::uint32_t>{0x1234U});
    for (int i = 0; i < 5; ++i) {
      expect(rng::next(1 * ms).has_value());
    }
    reg<G, "rng_isr">() = 1U << 2U; // CRNGT_ERR, for the next 192 bits
    expect(rng::next(1 * ms).error() == hal::Error::bus);
  }
}

// Erasing sets bits, programming clears them.
struct ram_flash {
  static inline std::vector<std::uint8_t> memory;
  static inline bool                      works = true;

  static auto base() -> std::uintptr_t {
    return reinterpret_cast<std::uintptr_t>(memory.data());
  }

  static void erase(std::uint32_t offset) {
    if (works) {
      std::fill_n(memory.begin() + offset, 4096, std::uint8_t{0xFF});
    }
  }

  static void program(std::uint32_t                        offset,
                      std::array<std::uint8_t, 256> const &page) {
    for (std::size_t i = 0; i < page.size(); ++i) {
      memory[offset + i] &= page[i];
    }
  }
};

using flash_t = hal::flash<ram_flash>;
constexpr flash_t flash{};
static_assert(hal::flash_memory<flash_t>);

auto now(auto s) -> outcome {
  outcome out;
  start(std::move(s), out);
  return out;
}
} // namespace

auto main() -> int {
  "ADC: a channel's code in millivolts"_test = [] {
    power_on();
    reg<mcu::adc, "cs">()             = 0;
    reg<mcu::adc, "result">()         = 2048;
    mock::on_load[at<mcu::adc, "cs">] = [](std::uint32_t &v) {
      v |= 1U << 8U; // READY
    };
    expect(adc::init().has_value());
    expect(adc{}.read_millivolts(2, 1 * ms) ==
           hal::result<hal::millivolts>{1650 * mV});
    expect(stores<mcu::adc, "cs">().back() == (2U << 12U | 0b111U));
    expect(adc{}.read(adc::temperature_channel + 1, 1 * ms).error() ==
           hal::Error::denied);
    mock::on_load[at<mcu::adc, "cs">] = [](std::uint32_t &v) {
      v |= 0b11U << 8U; // ERR
    };
    expect(adc{}.read(0, 1 * ms).error() == hal::Error::bus);
  };

  "temperature: 0.706 V is 27 degrees"_test = [] {
    using sensor = hal::internal_sensors<adc>;
    static_assert(sensor::millicelsius_from(876) > 26500);
    static_assert(sensor::millicelsius_from(876) < 27500);
    static_assert(sensor::millicelsius_from(800) > 60000); // falls with heat
  };

  "random numbers"_test = [] {
    random_numbers<source>();
  };

  "flash: erase a sector, program pages, read back"_test = [] {
    ram_flash::memory.assign(flash_t::size, 0);
    expect(flash.block_at(5000) == hal::flash_block{4096, 4096});
    expect(now(flash.erase(5000)).ok());
    expect(ram_flash::memory[4095] == 0 and ram_flash::memory[4096] == 0xFF and
           ram_flash::memory[8191] == 0xFF and ram_flash::memory[8192] == 0);
    std::vector<std::byte> in(512), out(512);
    for (std::size_t i = 0; i < in.size(); ++i) {
      in[i] = static_cast<std::byte>(i * 7);
    }
    expect(now(flash.program(4096 + 256, in)).ok());
    expect(now(flash.read(4096 + 256, out)).ok() and in == out);
    // Already programmed: does not read back.
    std::ranges::fill(in, std::byte{0xFF});
    expect(now(flash.program(4096 + 256, in)).error == hal::Error::bus);
  };

  "flash: refuses what is past the end or misaligned"_test = [] {
    std::array<std::byte, 256> page{};
    expect(now(flash.erase(flash_t::size)).error == hal::Error::denied);
    expect(now(flash.program(flash_t::size, page)).error == hal::Error::denied);
    expect(now(flash.program(1, page)).error == hal::Error::denied);
    expect(now(flash.program(0, std::span{page}.first(4))).error ==
           hal::Error::denied);
    expect(now(flash.read(flash_t::size - 255, page)).error ==
           hal::Error::denied);
    expect(now(flash.read(0xFFFF'FF80U, page)).error == hal::Error::denied);
    ram_flash::memory.assign(flash_t::size, 0);
    ram_flash::works = false;
    expect(now(flash.erase(0)).error == hal::Error::bus);
  };
}
