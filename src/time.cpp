// The millisecond count behind hal::clock (<hal/platform/time.hpp>), counted
// by its SysTick flow.
#include <cstdint>

namespace erworks::hal::detail {
// Written by the SysTick ISR only, read with one 32-bit load: volatile is
// enough.
std::uint32_t volatile ms_ticks{};
} // namespace erworks::hal::detail
