#pragma once
// What the tests share: registers by name, and hardware that is always ready.
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>

#include <boost/ut.hpp>

#include <cstdint>
#include <vector>

using boost::ut::expect;
using boost::ut::operator""_test;
namespace hal = erworks::hal;
namespace d   = erworks::hal::detail;

namespace erworks::hal::detail {
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail

constexpr bool rp2040 = hal::clocks::rp2040;

template <auto G, stdx::ct_string R>
constexpr std::uintptr_t at = d::reg_address<R>(G);

template <auto G, stdx::ct_string R>
auto reg() -> std::uint32_t & {
  return mock::regs[at<G, R>];
}

// The values stored in register R, in order.
template <auto G, stdx::ct_string R>
auto stores() -> std::vector<std::uint32_t> {
  std::vector<std::uint32_t> v;
  for (auto const &a : mock::log) {
    if (a.store and a.address == at<G, R>) {
      v.push_back(a.value);
    }
  }
  return v;
}

// Empty registers; a peripheral is ready once it is out of reset.
void power_on() {
  mock::reset();
  reg<mcu::resets, "reset">()                  = ~0U;
  mock::on_load[at<mcu::resets, "reset_done">] = [](std::uint32_t &v) {
    v = ~reg<mcu::resets, "reset">();
  };
}
