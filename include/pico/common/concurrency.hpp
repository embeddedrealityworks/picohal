#pragma once

/// @defgroup concurrency Critical sections
/// Critical sections by masking interrupts, and the policy conc uses them
/// through.
#include <conc/concurrency.hpp>

#include <concepts>
#include <cstdint>
#include <utility>

// On the host (tests/host) none of this applies: conc falls back to its
// <mutex> policy.
#if defined(__arm__)
namespace erworks::pico {
/// @addtogroup concurrency
/// @{

/// Saves PRIMASK and restores it on exit, so nested critical sections are safe.
struct [[nodiscard]] critical_section {
  critical_section() {
    asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask) : : "memory");
  }

  ~critical_section() {
    asm volatile("msr primask, %0" : : "r"(primask) : "memory");
  }

  critical_section(critical_section const &)                     = delete;
  auto operator=(critical_section const &) -> critical_section & = delete;

private:
  std::uint32_t primask;
};

struct concurrency_policy {
  /// Global interrupt switch: the tag (first template arg) is ignored.
  /// shortcut: keeps out this core only; take a SIO spinlock too once core 1
  /// runs code that shares data with core 0.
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
