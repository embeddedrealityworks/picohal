#pragma once

/// @file
/// Compile-time register and field names.
#include <stdx/ct_string.hpp>

#include <string_view>

namespace erworks::hal::detail {

/// Decimal digits of N as a ct_string: num<12> is "12".
template <unsigned N>
constexpr auto num = [] {
  constexpr char d[]  = {static_cast<char>('0' + N % 10), 0};
  constexpr auto last = stdx::ct_string<2>{d, 1};
  if constexpr (N < 10) {
    return last;
  } else {
    return num<N / 10> + last;
  }
}();

/// A numbered field name: indexed<"moder", 5> is "moder5".
template <stdx::ct_string S, unsigned N>
constexpr auto indexed = S + num<N>;

static_assert(std::string_view{indexed<"io", 12>} == "io12");

} // namespace erworks::hal::detail
