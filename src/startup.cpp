#include <algorithm>
#if __has_include(<__verbose_abort>) // libc++ only
#include <__verbose_abort>
#endif
#include <cstdint>

#include <fmt/base.h>

#include <pico/common/concurrency.hpp>

// Linker-provided symbols

// NOLINTBEGIN:(*-identifier-naming)
extern "C" std::uint32_t _estack;
extern "C" std::uint32_t __data_start_flash;
extern "C" std::uint32_t _sdata;
extern "C" std::uint32_t _edata;
extern "C" std::uint32_t _sbss;
extern "C" std::uint32_t _ebss;
extern "C" std::uint32_t _sisr_vector;

// Forward declaration of functions
extern auto main() -> int;

extern "C" void _reset();
extern "C" void _default();

extern void (*__init_array_start[])();
extern void (*__init_array_end[])();

// forward declaration of the exit function
extern "C" [[noreturn]] void _exit(int);

// Weak aliases for core exception handlers
extern "C" void _nmi() __attribute__((weak, alias("_default")));
extern "C" void _hardfault() __attribute__((weak, alias("_default")));
extern "C" void _memmanage() __attribute__((weak, alias("_default")));
extern "C" void _busfault() __attribute__((weak, alias("_default")));
extern "C" void _usagefault() __attribute__((weak, alias("_default")));
extern "C" void _securefault() __attribute__((weak, alias("_default")));
extern "C" void _svcall() __attribute__((weak, alias("_default")));
extern "C" void _debugmon() __attribute__((weak, alias("_default")));
extern "C" void _pendsv() __attribute__((weak, alias("_default")));
extern "C" void _systick() __attribute__((weak, alias("_default")));

// The vector table is generated in the application from its cib interrupt
// manager: hal::interrupts in <hal/platform/interrupt.hpp>.

extern "C" void _reset() {
  erworks::pico::init_core();
  // A reset of the core alone leaves the spinlocks as they were.
  for (unsigned i = 0; i < 32; ++i) {
    if ((erworks::pico::usable_spinlocks >> i & 1U) != 0) {
      *reinterpret_cast<std::uint32_t volatile *>(0xD000'0100U + 4 * i) = 0;
    }
  }
  // VTOR: this image's vector table, however it was started.
  *reinterpret_cast<std::uint32_t volatile *>(0xE000'ED08U) =
    static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(&_sisr_vector));
  std::copy(&__data_start_flash, &__data_start_flash + (&_edata - &_sdata),
            &_sdata);
  std::fill(&_sbss, &_ebss, 0u);
  std::for_each(__init_array_start, __init_array_end, [](auto init_func) {
    init_func();
  });
  // Calling main: clang warns under -Wmain, GCC under -Wpedantic.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmain"
#pragma GCC diagnostic ignored "-Wpedantic"
  _exit(main());
#pragma GCC diagnostic pop
  while (true) {}
}

extern "C" void _default() {
  // The asm keeps the loop: an empty infinite loop is UB, and under LTO
  // handlers aliased to this compiled to nothing and ran into the next
  // function.
  while (true) {
    asm volatile("");
  }
}

// No semihosting: exit() halts.

extern "C" void _exit(int) {
  asm volatile("cpsid i" ::: "memory");
  while (true) {
    asm volatile("wfi");
  }
}

// No semihosting: abort() and libc++ assertions trap into the HardFault
// handler. Weak, so the HAL can replace them with real debug output later.
#ifdef _LIBCPP_VERSION
[[noreturn]] void std::__libcpp_verbose_abort(char const *, ...) noexcept {
  __builtin_trap();
}
#endif
#ifdef __GLIBCXX__ // libstdc++'s own pulls in fprintf, abort and malloc
[[noreturn]] void std::__glibcxx_assert_fail(char const *,
                                             int,
                                             char const *,
                                             char const *) noexcept {
  __builtin_trap();
}

// libstdc++ calls abort() for exceptions when they are off
// (bad_variant_access); newlib's raises a signal, which needs _kill and
// _getpid.
extern "C" [[noreturn]] void abort() {
  __builtin_trap();
}
#endif

// fmt's assert (FMT_CUSTOM_ASSERT_FAIL, set by meson): no stderr here.
[[noreturn]] void fmt::assert_fail(char const *, int, char const *) {
  __builtin_trap();
}

// NOLINTEND:(*-identifier-naming)
