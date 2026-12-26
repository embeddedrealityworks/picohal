#pragma once

/// @defgroup concurrency Critical sections
/// Critical sections by masking interrupts and, against the other core, a SIO
/// spinlock; and the policy conc uses them through.
#include <pico/config.hpp>

#include <conc/concurrency.hpp>

#include <concepts>
#include <cstdint>
#include <utility>

namespace erworks::pico {
/// SIO's spinlocks that work, a bit for each. Erratum RP2350-E2: writes to
/// other SIO registers free the rest.
inline constexpr std::uint32_t usable_spinlocks =
  config::chip == "rp2040" ? 0xFFFF'FFFFU : 0xFFFC'0CE0U;
} // namespace erworks::pico

// On the host (tests/host) none of this applies: conc falls back to its
// <mutex> policy.
#if defined(__arm__)
namespace erworks::pico {
/// @addtogroup concurrency
/// @{

/// The core this runs on, 0 or 1 (SIO.CPUID).
inline auto core_id() -> std::uint32_t {
  return *reinterpret_cast<std::uint32_t const volatile *>(0xD000'0000U);
}

/// @cond INTERNAL
namespace detail {
  // SIO.SPINLOCK31: a read takes it (0 when taken), any write gives it back.
  inline auto critical_lock() -> std::uint32_t volatile & {
    return *reinterpret_cast<std::uint32_t volatile *>(0xD000'017CU);
  }

  inline std::uint32_t volatile critical_owner{}; ///< 1 + the core inside.
} // namespace detail

/// @endcond

/// Keeps out this core's interrupts and the other core. They nest. While the
/// other core is inside, this one's interrupts go on.
struct [[nodiscard]] critical_section {
  critical_section() {
    auto const me = core_id() + 1;
    while (true) {
      asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask) : : "memory");
      if (detail::critical_owner == me) {
        return;
      }
      if (detail::critical_lock() != 0) {
        asm volatile("dmb" ::: "memory");
        detail::critical_owner = me;
        outermost              = true;
        return;
      }
      asm volatile("msr primask, %0" : : "r"(primask) : "memory");
    }
  }

  ~critical_section() {
    if (outermost) {
      detail::critical_owner = 0;
      asm volatile("dmb" ::: "memory");
      detail::critical_lock() = 0;
    }
    asm volatile("msr primask, %0" : : "r"(primask) : "memory");
  }

  critical_section(critical_section const &)                     = delete;
  auto operator=(critical_section const &) -> critical_section & = delete;

private:
  std::uint32_t primask;
  bool          outermost = false;
};

/// What each core sets up for itself before it runs C++: the FPU, off after
/// reset; and on RP2350 exclusive accesses (atomics) seen by the other core.
[[gnu::always_inline]] inline void init_core() {
#if defined(__ARM_FP)
  // CPACR: full access to CP10 and CP11.
  *reinterpret_cast<std::uint32_t volatile *>(0xE000'ED88U) |= 0xFU << 20U;
#endif
#if !defined(__ARM_ARCH_6M__)
  // ACTLR.EXTEXCLALL
  *reinterpret_cast<std::uint32_t volatile *>(0xE000'E008U) |= 1U << 29U;
#endif
  asm volatile("dsb\n isb" ::: "memory");
}

/// The policy conc runs critical sections through.
struct concurrency_policy {
  /// One lock for everything: the tag (first template arg) is ignored.
  template <typename = void, std::invocable F, std::predicate... Pred>
  requires(sizeof...(Pred) < 2)
  static auto call_in_critical_section(F &&f, Pred &&...pred)
    -> decltype(std::forward<F>(f)()) {
    while (true) {
      [[maybe_unused]] critical_section cs{};
      if ((... and pred())) {
        return std::forward<F>(f)();
      }
    }
  }
};

/// @}
} // namespace erworks::pico

/// @cond INTERNAL
template <>
inline auto conc::injected_policy<> = erworks::pico::concurrency_policy{};
/// @endcond
#endif
