#pragma once
// Force-included before every other header in the host tests, so that groov
// swaps this bus in for the groups listed below: registers live in a map keyed
// by address, every load and store is logged, and on_store and on_load hooks
// play the hardware. The atomic set, clear and xor aliases act on the register
// they belong to.
#include <groov/test.hpp>

#include <async/just_result_of.hpp>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <map>
#include <string_view>
#include <vector>

namespace mock {

struct access {
  std::uintptr_t address;
  std::uint32_t  value; // 0 for loads
  bool           store;
  auto           operator==(access const &) const -> bool = default;
};

inline std::map<std::uintptr_t, std::uint32_t> regs; // unset reads as 0
inline std::vector<access>                     log;
// The value stored, or for an alias the register's new value.
inline std::map<std::uintptr_t, std::function<void(std::uint32_t &)>> on_store;
// Before a load returns: status flags; the hook may change the register.
inline std::map<std::uintptr_t, std::function<void(std::uint32_t &)>> on_load;

// A wait loop the mock never satisfies would grow the log without end.
inline void logged(access a) {
  if (log.size() > 1'000'000) {
    std::fputs("mock: over a million accesses, a wait loop never ends\n",
               stderr);
    std::abort();
  }
  log.push_back(a);
}

inline void reset() {
  regs.clear();
  log.clear();
  on_store.clear();
  on_load.clear();
}

inline auto load(std::uintptr_t a) -> std::uint32_t {
  logged({a, 0, false});
  if (auto const h = on_load.find(a); h != on_load.end()) {
    h->second(regs[a]);
  }
  return regs[a];
}

inline void store(std::uintptr_t a, std::uint32_t v, bool aliases) {
  auto const alias  = aliases ? a & 0x3000U : 0U;
  a                -= alias;
  auto &reg         = regs[a];
  v                 = alias == 0x1000   ? reg ^ v
                      : alias == 0x2000 ? reg | v
                      : alias == 0x3000 ? reg & ~v
                                        : v;
  logged({a, v, true});
  reg = v;
  if (auto const h = on_store.find(a); h != on_store.end()) {
    h->second(reg);
  }
}

// Whole registers only: all that the HAL does.
template <stdx::ct_string Name>
struct bus {
  template <stdx::ct_string, auto Mask>
  static auto read(auto addr) -> async::sender auto {
    return async::just_result_of([=] {
      return load(static_cast<std::uintptr_t>(addr));
    });
  }

  template <stdx::ct_string, auto Mask, auto IdMask, auto IdValue>
  static auto write(auto addr, auto value) -> async::sender auto {
    static_assert(Mask == ~0U, "mock: whole registers only");
    return async::just_result_of([=] -> void {
      constexpr std::string_view name{Name};
      store(static_cast<std::uintptr_t>(addr), value,
            name != "sio" and name != "ppb");
    });
  }
};

} // namespace mock

// Every group the code under test touches; any other group keeps
// groov::mmio_bus and would write real addresses.
namespace groov::test {
template <stdx::ct_string... Names>
using mocks = make_test_bus_list<test_bus<Names, mock::bus<Names>>...>;

using test_bus_list = mocks<"adc",
                            "clocks",
                            "dma",
                            "hstx_ctrl",
                            "i2c0",
                            "i2c1",
                            "io_bank0",
                            "pads_bank0",
                            "pio0",
                            "pll_sys",
                            "pll_usb",
                            "powman",
                            "ppb",
                            "psm",
                            "pwm",
                            "resets",
                            "rosc",
                            "rtc",
                            "sio",
                            "spi0",
                            "spi1",
                            "ticks",
                            "timer",
                            "timer0",
                            "trng",
                            "uart0",
                            "usb",
                            "vreg_and_chip_reset",
                            "watchdog",
                            "xosc">;
} // namespace groov::test
