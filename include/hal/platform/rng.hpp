#pragma once

/// @defgroup rng RNG
/// Random numbers, a hal::random_source, from what the chip has:
///
/// @code
/// using rng = hal::rng<mcu::trng>; // RP2350; on RP2040 hal::rng<mcu::rosc>
/// rng::init();
/// if (auto r = rng::next(10 * ms)) {
///   use(*r);
/// }
/// @endcode
///
/// RP2350 has a true random number generator with health checks. RP2040 has
/// only the ring oscillator's random bit, which its datasheet says is not for
/// security: good for seeds and back-off times, not for keys.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/resets.hpp>
#include <hal/rng.hpp>

#include <pico/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>

namespace erworks::hal {
/// @addtogroup rng
/// @{

/// @cond INTERNAL
namespace detail {
  /// RP2350's TRNG: 192 bits at a time.
  template <auto G>
  struct rng_trng {
    /// Resets it and starts collecting.
    static void init() {
      left = 0;
      restart<G>();
      // System clocks between samples of the ring oscillator. Too few and
      // neighbouring bits are alike, which the checks report.
      // shortcut: a guess on the safe side, 192 bits in a few ms;
      // characterise it if a product depends on the entropy.
      set_reg<"sample_cnt1">(G, 1000U);
      set_reg<"rnd_source_enable">(G, 1U);
    }

    static auto next(milliseconds /*timeout*/) -> result<std::uint32_t> {
      if (left == 0) {
        std::uint32_t status = 0;
        auto const    r      = poll([&] {
          status = get_reg<"rng_isr">(G);
          return (status & 0xFU) != 0;
        });
        if (not r) {
          return std::unexpected(r.error());
        }
        if ((status & 1U) == 0) { // no EHR_VALID: a check failed
          init();
          return std::unexpected(Error::bus);
        }
        // Reading the last word starts the next collection.
        words = {get_reg<"ehr_data0">(G), get_reg<"ehr_data1">(G),
                 get_reg<"ehr_data2">(G), get_reg<"ehr_data3">(G),
                 get_reg<"ehr_data4">(G), get_reg<"ehr_data5">(G)};
        set_reg<"rng_icr">(G, 0xFU);
        left = words.size();
      }
      return words[--left];
    }

  private:
    static inline std::array<std::uint32_t, 6> words{};
    static inline std::size_t                  left{};
  };

  /// RP2040's ring oscillator bit, unbiased by taking pairs that differ (von
  /// Neumann).
  template <auto G>
  struct rng_rosc {
    static void init() {} // runs since reset

    static auto next(milliseconds /*timeout*/) -> result<std::uint32_t> {
      std::uint32_t word = 0;
      // Half of the pairs differ: 1000 without 32 such means that the
      // oscillator stands still.
      unsigned      bits = 0;
      for (unsigned pairs = 0; bits < 32; ++pairs) {
        if (pairs == 1000) {
          return std::unexpected(Error::timeout);
        }
        if (auto const a = sample(); a != sample()) {
          word = word << 1U | a;
          ++bits;
        }
      }
      return word;
    }

  private:
    /// The oscillator runs at about 6 MHz: far apart, so that neighbouring
    /// bits are not alike.
    static auto sample() -> std::uint32_t {
      std::uint32_t bit = 0;
      for (int i = 0; i < 100; ++i) {
        bit = get_reg<"randombit">(G);
      }
      return bit & 1U;
    }
  };

  template <auto G>
  auto select_rng() {
    if constexpr (has_reg<"rng_isr", decltype(G)>) {
      return rng_trng<G>{};
    } else {
      static_assert(has_reg<"randombit", decltype(G)>,
                    "hal: not a random number source");
      return rng_rosc<G>{};
    }
  }
} // namespace detail

/// @endcond

/// A random number source.
/// @tparam G the instance (`mcu::trng` or `mcu::rosc`).
template <auto G>
struct rng : decltype(detail::select_rng<G>()) {};

/// @}
} // namespace erworks::hal
