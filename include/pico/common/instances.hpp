#pragma once

/// @defgroup instances Instances
/// Helpers for the generated chip headers (`<pico/chip.hpp>`). `mcu::uart0` is
/// an empty handle: its Groov group, with every register and field, is built
/// when the code first uses it, so unused instances cost nothing to compile.
#include <stdx/ct_string.hpp>

#include <concepts>
#include <cstdint>
#include <string_view>

namespace erworks::pico {
/// @addtogroup instances
/// @{
namespace detail {
  struct handle {};

  template <typename T>
  struct group_of {
    using type = T;
  };

  template <std::derived_from<handle> T>
  struct group_of<T> {
    using type = decltype(T::group());
  };
} // namespace detail

/// An instance on the chip: `mcu::uart0("uartcr.uarten"_f = 1)` as on its Groov
/// group.
/// @tparam Name the group's name.
/// @tparam Base the base address.
/// @tparam G the group, from the generated peripherals.
template <stdx::ct_string Name,
          std::uint32_t   Base,
          template <stdx::ct_string, std::uint32_t> class G>
struct instance : detail::handle {
  static constexpr auto name = Name; ///< The group's name.

  /// The Groov group.
  static constexpr auto group() {
    return G<Name, Base>{};
  }

  template <typename P>
  static constexpr auto resolve(P p) {
    return decltype(group())::resolve(p);
  }

  template <typename... Ps>
  constexpr auto operator()(Ps const &...ps) const {
    return group()(ps...);
  }

private:
  template <typename P>
  friend constexpr auto operator/(instance, P const &p) {
    return group() / p;
  }
};

/// Stands for an instance that this chip lacks and another has.
struct absent {};

/// The Groov group behind a handle; any other type is itself.
template <typename T>
using group_of_t = typename detail::group_of<T>::type;

/// One of the chip's interrupts, as the SVD names it, in lower case.
struct irq_entry {
  std::string_view name;
  unsigned         number;
};

/// @}
} // namespace erworks::pico
