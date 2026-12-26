// The part of flash programming that runs from RAM (linker script: .ram_code),
// while the flash cannot be read: no calls but the ROM's, no library, no
// constants from flash. The order is the Pico SDK's hardware_flash.
#include <hal/platform/flash.hpp>

#include <cstdint>

namespace {
using word = std::uint32_t volatile;

// PADS_QSPI's six pads, and RP2040's XIP_CTRL.CTRL: the ROM changes them.
constexpr bool          rp2040 = erworks::hal::clocks::rp2040;
constexpr std::uint32_t pads   = (rp2040 ? 0x4002'0000U : 0x4004'0000U) + 4;

[[gnu::always_inline]] inline auto at(std::uint32_t address) -> word & {
  return *reinterpret_cast<word *>(address);
}

// The flash chip's own unique id (4Bh, 4 dummy bytes, 8 bytes), through
// RP2040's SSI in the plain mode exit_xip() leaves it in.
[[maybe_unused, gnu::always_inline]] inline void read_id(std::uint8_t *id) {
  constexpr std::uint32_t cs = 0x4001'800C; // IO_QSPI.GPIO_QSPI_SS_CTRL
  constexpr std::uint32_t sr = 0x1800'0028, dr0 = 0x1800'0060;
  auto const              select = [](std::uint32_t outover) {
    at(cs) = (at(cs) & ~(3U << 8U)) | outover << 8U;
  };
  select(2); // low
  for (unsigned i = 0; i < 13; ++i) {
    at(dr0) = i == 0 ? 0x4BU : 0U;
    while ((at(sr) & 1U << 3U) == 0) {} // RFNE
    auto const in = at(dr0);
    if (i >= 5) {
      id[i - 5] = static_cast<std::uint8_t>(in);
    }
  }
  select(3); // high
}
} // namespace

extern "C" [[gnu::section(".ram_code"), gnu::noinline]] void erworks_park() {
  using erworks::hal::detail::core1_park;
  asm volatile("cpsid i" ::: "memory");
  core1_park.parked = 1;
  while (core1_park.wanted != 0) {}
  core1_park.parked = 0;
  asm volatile("cpsie i" ::: "memory");
}

extern "C" [[gnu::section(".ram_code"), gnu::noinline]] void
  erworks_flash_run(erworks::hal::detail::flash_job const *job) {
  std::uint32_t saved[6];
  for (std::uint32_t volatile i = 0; i < 6; i = i + 1) {
    saved[i] = at(pads + 4 * i);
  }
  std::uint32_t const xip = rp2040 ? std::uint32_t{at(0x1400'0000)} : 0U;

  job->connect();
  job->exit_xip();
  if (job->id != nullptr) {
    if constexpr (rp2040) {
      read_id(job->id);
    }
  } else if (job->page != nullptr) {
    job->program(job->offset, job->page, 256);
  } else {
    job->erase(job->offset, 4096, 65536, 0xD8);
  }
  job->flush(); // also gives chip select back
  // Thumb code, in RAM, called as a function.
  reinterpret_cast<void (*)()>(
    reinterpret_cast<std::uintptr_t>(job->xip_setup.data()) | 1U)();

  for (std::uint32_t volatile i = 0; i < 6; i = i + 1) {
    at(pads + 4 * i) = saved[i];
  }
  if constexpr (rp2040) {
    at(0x1400'0000) = xip;
  }
}
