// The smallest image: startup and linker script from the board's cross file,
// the clock tree through hal::system and the vector table from
// hal::interrupts (no IRQs).
#include <hal/platform/interrupt.hpp>
#include <hal/platform/system.hpp>

#include <cib/top.hpp>

namespace {
struct empty {
  constexpr static auto config =
    cib::components<erworks::hal::system, erworks::hal::interrupts<>>;
};
} // namespace

auto main() -> int {
  cib::top<empty>{}.main();
}
