// The RTC on mock registers: the calendar of RP2040, the timer of RP2350.
#include <hal/platform/rtc.hpp>

#include "chip.hpp"
#include "vectors.hpp"

using namespace hal::units;

namespace {
constexpr std::conditional_t<rp2040, decltype(mcu::rtc), decltype(mcu::powman)>
  instance{};
using rtc = hal::rtc<instance>;
static_assert(hal::real_time_clock<rtc>);

constexpr hal::date_time leap_day{2028, 2, 29, 23, 59, 58};

static_assert(d::seconds_from({}) == 0);
static_assert(d::seconds_from({.year = 2026}) == 820'540'800);
static_assert(d::date_from(d::seconds_from(leap_day) + 2) ==
              hal::date_time{2028, 3, 1, 0, 0, 0});
static_assert(d::valid(leap_day));
static_assert(not d::valid({2027, 2, 29}));
static_assert(not d::valid({2100, 2, 29})); // no leap year
static_assert(not d::valid({1999, 12, 31}));
static_assert(not d::valid({2026, 13, 1}));
static_assert(not d::valid({2026, 1, 1, 24}));

template <auto G>
void hardware() {
  power_on();
  if constexpr (rp2040) {
    mock::on_store[at<G, "ctrl">] = [](std::uint32_t &v) {
      if ((v & 1U << 4U) != 0) { // LOAD
        reg<G, "rtc_1">() = reg<G, "setup_0">();
        reg<G, "rtc_0">() = reg<G, "setup_1">();
      }
      v = (v & ~(1U << 4U | 2U)) | (v & 1U) << 1U; // RTC_ACTIVE
    };
  } else {
    // The upper halves are the password's.
    mock::on_store[at<G, "timer">] = [](std::uint32_t &v) {
      v &= 0xFFFFU;
      v |= (v & 1U << 9U) << 7U; // USING_XOSC
      if ((v & 0b10U) != 0) {
        auto const part = [](std::uint32_t r) {
          return r & 0xFFFFU;
        };
        reg<G, "read_time_lower">() = part(reg<G, "set_time_31to16">()) << 16U |
                                      part(reg<G, "set_time_15to0">());
        reg<G, "read_time_upper">() = part(reg<G, "set_time_47to32">());
      }
    };
  }
}

template <auto G>
void chip_specific() {
  if constexpr (rp2040) {
    // clk_rtc from the crystal, whole and in range.
    expect(reg<mcu::clocks, "clk_rtc_div">() == 250U << 8U);
    expect(reg<G, "clkdiv_m1">() == 48000U - 1);
    expect(rtc::set({2100, 2, 28}, 1 * ms).has_value());
    expect((reg<G, "ctrl">() & 1U << 8U) != 0U); // FORCE_NOTLEAPYEAR
    expect(rtc::set(leap_day, 1 * ms).has_value());
    expect((reg<G, "ctrl">() & 1U << 8U) == 0U);
    expect(reg<G, "setup_1">() >> 24U == 2U); // a Tuesday
  } else {
    for (auto const &a : mock::log) {
      if (a.store and a.address == at<G, "set_time_15to0">) {
        expect(a.value >> 16U == 0x5AFEU);
      }
    }
    // Runs on through a reset.
    mock::log.clear();
    expect(rtc::init(1 * ms).has_value());
    expect(stores<G, "timer">().empty());
    // The low half wraps between the reads.
    int reads                               = 0;
    mock::on_load[at<G, "read_time_upper">] = [&](std::uint32_t &v) {
      v = reads++ == 0 ? 0U : 1U;
    };
    reg<G, "read_time_lower">() = 1000;
    expect(rtc::now() == d::date_from(4'294'968));
  }
}

template <auto G>
void alarm_registers() {
  if constexpr (rp2040) {
    expect(reg<G, "irq_setup_0">() ==
           (1U << 28U | 0b111U << 24U | 2028U << 12U | 2U << 8U | 29U));
    expect(reg<G, "irq_setup_1">() ==
           (0b111U << 28U | 23U << 16U | 59U << 8U | 58U));
  } else {
    auto const ms = d::seconds_from(leap_day) * 1000;
    expect((reg<G, "alarm_time_15to0">() & 0xFFFFU) == (ms & 0xFFFFU));
    expect((reg<G, "alarm_time_47to32">() & 0xFFFFU) == ms >> 32U);
    expect((reg<G, "timer">() & 1U << 4U) != 0U);
  }
  expect((reg<G, "inte">() & 0xFFFFU) != 0U);
  rtc::on_irq();
  expect((reg<G, "inte">() & 0xFFFFU) == 0U);
}
} // namespace

auto main() -> int {
  "it counts from 2000 until it is set"_test = [] {
    hardware<instance>();
    expect(rtc::init(1 * ms).has_value());
    expect(rtc::now() == hal::date_time{});
    expect(rtc::set(leap_day, 1 * ms).has_value());
    expect(rtc::now() == leap_day);
    expect(rtc::set({2027, 2, 29}, 1 * ms).error() == hal::Error::denied);
    expect(rtc::now() == leap_day);
    chip_specific<instance>();
  };

  "the alarm goes off once"_test = [] {
    hardware<instance>();
    expect(rtc::init(1 * ms).has_value());
    expect(rtc::alarm({2027, 2, 29}, 1 * ms).error() == hal::Error::denied);
    expect(rtc::alarm(leap_day, 1 * ms).has_value());
    expect(not rtc::alarm_fired());
    alarm_registers<instance>();
    expect(rtc::alarm_fired());
    expect(not rtc::alarm_fired());
  };

  "backup registers"_test = [] {
    mock::reset();
    for (unsigned i = 0; i < rtc::backups; ++i) {
      rtc::backup(i, 100 + i);
    }
    for (unsigned i = 0; i < rtc::backups; ++i) {
      expect(rtc::backup(i) == 100 + i);
    }
    mock::log.clear();
    rtc::backup(rtc::backups, 1);
    expect(rtc::backup(rtc::backups) == 0U and mock::log.empty());
  };
}
