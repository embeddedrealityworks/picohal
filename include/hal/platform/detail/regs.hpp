#pragma once

/// @file
/// Register access for the implementations: whole registers by SVD name, one
/// bus access each, and the atomic set, clear and xor aliases that every
/// peripheral but SIO and the core's own (PPB) has, so that changing some bits
/// needs no critical section.
#include <hal/error.hpp>
#include <hal/platform/detail/names.hpp>

#include <pico/mcu.hpp>

#include <async/sync_wait.hpp>
#include <groov/groov.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/tuple.hpp>

#include <boost/mp11/algorithm.hpp>
#include <boost/mp11/list.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <string_view>

namespace erworks::hal::detail {

template <class List>
constexpr auto names_of = []<class... Ts>(boost::mp11::mp_list<Ts...>) {
  return std::array<std::string_view, sizeof...(Ts)>{
    std::string_view{Ts::name}...};
}(List{});

/// The position of Name in List, or its size. Comparing names instead of
/// resolving a groov path costs no template per register tried.
template <class List, stdx::ct_string Name>
constexpr std::size_t index_of = [] {
  std::size_t i = 0;
  for (auto const n : names_of<List>) {
    if (n == std::string_view{Name}) {
      break;
    }
    ++i;
  }
  return i;
}();

template <class G>
using registers_of = typename pico::group_of_t<G>::children_t;

template <stdx::ct_string R, class G>
constexpr bool has_reg =
  index_of<registers_of<G>, R> < names_of<registers_of<G>>.size();

/// Register R of the group G.
template <class G, stdx::ct_string R>
struct reg_of {
  static_assert(has_reg<R, G>, "hal: no such register");
  using type =
    boost::mp11::mp_at_c<registers_of<G>, index_of<registers_of<G>, R>>;
};
template <class G, stdx::ct_string R>
using reg_type = typename reg_of<G, R>::type;

template <stdx::ct_string R, stdx::ct_string F, class G>
constexpr bool has_field = [] {
  using fields = typename reg_type<G, R>::children_t;
  return index_of<fields, F> < names_of<fields>.size();
}();

/// The bits field F occupies in register R of G.
template <stdx::ct_string R, stdx::ct_string F, class G>
constexpr std::uint32_t field_mask = [] {
  static_assert(has_field<R, F, G>, "hal: no such field");
  using fields = typename reg_type<G, R>::children_t;
  return boost::mp11::mp_at_c<fields, index_of<fields, F>>::template mask<
    std::uint32_t>;
}();

/// The bits of register R that have a meaning.
template <stdx::ct_string R, class G>
constexpr std::uint32_t known_bits =
  []<class... Fs>(boost::mp11::mp_list<Fs...>) {
    return ((std::string_view{Fs::name}.starts_with("reserved")
               ? 0U
               : Fs::template mask<std::uint32_t>) |
            ...);
  }(boost::mp11::mp_rename<typename reg_type<G, R>::children_t,
                           boost::mp11::mp_list>{});

/// Register R's bus address.
template <stdx::ct_string R, class G>
constexpr auto reg_address(G /*g*/) -> std::uint32_t {
  return static_cast<std::uint32_t>(groov::get_address<reg_type<G, R>>());
}

template <stdx::ct_string R, class G, std::uint32_t Offset = 0>
void set_reg(G g, std::uint32_t v) {
  constexpr std::uint32_t all = ~0U;
  static_cast<void>(pico::group_of_t<G>::bus_t::template write<R, all, 0U, 0U>(
                      std::uintptr_t{reg_address<R>(g)} + Offset, v) |
                    async::sync_wait());
}

template <stdx::ct_string R, class G>
auto get_reg(G g) -> std::uint32_t {
  auto r = pico::group_of_t<G>::bus_t::template read<R, ~0U>(
             std::uintptr_t{reg_address<R>(g)}) |
           async::sync_wait();
  return stdx::get<0>(*r);
}

/// Field F of register R.
template <stdx::ct_string R, stdx::ct_string F, class G>
auto get(G g) -> std::uint32_t {
  constexpr auto mask = field_mask<R, F, G>;
  return (get_reg<R>(g) & mask) >>
         static_cast<unsigned>(std::countr_zero(mask));
}

/// Offsets of a register's atomic aliases.
inline constexpr std::uint32_t xor_alias = 0x1000, set_alias = 0x2000,
                               clear_alias = 0x3000;

template <class G>
constexpr bool has_aliases =
  std::string_view{G::name} != "sio" and std::string_view{G::name} != "ppb";

/// Sets the bits of mask, atomically.
template <stdx::ct_string R, class G>
void set_bits(G g, std::uint32_t mask) {
  static_assert(has_aliases<G>, "hal: SIO and PPB have no atomic aliases");
  set_reg<R, G, set_alias>(g, mask);
}

/// Clears the bits of mask, atomically.
template <stdx::ct_string R, class G>
void clear_bits(G g, std::uint32_t mask) {
  static_assert(has_aliases<G>, "hal: SIO and PPB have no atomic aliases");
  set_reg<R, G, clear_alias>(g, mask);
}

/// Gives the bits of mask the value v (already in place); the others keep
/// theirs, even when an interrupt changes them meanwhile.
template <stdx::ct_string R, class G>
void update(G g, std::uint32_t mask, std::uint32_t v) {
  static_assert(has_aliases<G>, "hal: SIO and PPB have no atomic aliases");
  set_reg<R, G, xor_alias>(g, (get_reg<R>(g) ^ v) & mask);
}

// shortcut: a loop count, not time; at 150 MHz about 10 ms. Use a timer
// when a peripheral needs a real deadline.
inline constexpr std::uint32_t poll_limit = 200'000;

/// Calls ready until it returns true.
/// @return Error::timeout when poll_limit runs out first.
auto poll(auto ready) -> result<> {
  for (std::uint32_t i = 0; i < poll_limit; ++i) {
    if (ready()) {
      return {};
    }
  }
  return std::unexpected(Error::timeout);
}

} // namespace erworks::hal::detail
