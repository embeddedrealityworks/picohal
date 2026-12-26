#pragma once

/// @file
/// Functions in the boot ROM, found by their two-letter code.
#include <hal/platform/clocks.hpp>

#include <cstdint>

namespace erworks::hal::detail {

/// The ROM function a, b; nullptr if this ROM has none.
template <typename F>
auto rom_function(char a, char b) -> F * {
  auto const code =
    static_cast<std::uint32_t>(a) | static_cast<std::uint32_t>(b) << 8U;
  // Half-words at fixed places hold the addresses.
  auto const at = [](std::uintptr_t p) -> std::uintptr_t {
    return *reinterpret_cast<std::uint16_t const volatile *>(p);
  };
  if constexpr (clocks::rp2040) {
    auto const lookup =
      reinterpret_cast<void *(*)(std::uintptr_t, std::uint32_t)>(at(0x18));
    return reinterpret_cast<F *>(lookup(at(0x14), code));
  } else {
    constexpr std::uint32_t arm_secure = 0x0004; // RT_FLAG_FUNC_ARM_SEC
    auto const              lookup =
      reinterpret_cast<void *(*)(std::uint32_t, std::uint32_t)>(at(0x16));
    return reinterpret_cast<F *>(lookup(code, arm_secure));
  }
}

} // namespace erworks::hal::detail
