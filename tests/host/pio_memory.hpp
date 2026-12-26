#pragma once
// PIO0's instruction memory, for the tests that run what is in it.
#include "chip.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <utility>

using pio_code = std::array<std::uint32_t, 32>;

auto memory() -> pio_code {
  return []<std::size_t... I>(std::index_sequence<I...>) {
    return pio_code{reg<mcu::pio0, d::indexed<"instr_mem", I>>()...};
  }(std::make_index_sequence<32>{});
}

// power_on(), but hal::pio, which knows what it has loaded, finds it there.
void power_on_loaded() {
  auto const code = memory();
  power_on();
  [&]<std::size_t... I>(std::index_sequence<I...>) {
    ((reg<mcu::pio0, d::indexed<"instr_mem", I>>() = code[I]), ...);
  }(std::make_index_sequence<32>{});
}
