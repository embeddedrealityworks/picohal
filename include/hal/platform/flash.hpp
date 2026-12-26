#pragma once

/// @defgroup flash Flash
/// Pico implementation of <hal/flash.hpp>: the QSPI flash chip the program runs
/// from, erased and programmed by the boot ROM.
/// @code
/// constexpr hal::flash<> flash{};
/// constexpr auto last = hal::flash<>::size - 4096;
/// auto save = flash.erase(last) | async::seq(flash.program(last, settings));
/// @endcode
///
/// The flash cannot be read meanwhile, so interrupts are off for the whole
/// operation: an erase takes about 45 ms, 400 ms at worst, and hal::clock and
/// received bytes lose that time.
/// Core 0 only: from core 1 it does nothing, and fails with Error::bus. Core 1
/// waits in RAM meanwhile (multicore.hpp).
#include <hal/flash.hpp>
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/park.hpp>
#include <hal/platform/detail/rom.hpp>
#include <hal/sender.hpp>

#include <pico/mcu.hpp>

#include <conc/concurrency.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>

namespace erworks::hal {
/// @addtogroup flash
/// @{

/// @cond INTERNAL
namespace detail {
  inline constexpr std::uint32_t flash_sector = 4096, flash_page = 256;

  /// What runs while the flash cannot be read: everything found beforehand.
  struct flash_job {
    void (*connect)()                                                 = nullptr;
    void (*exit_xip)()                                                = nullptr;
    void (*erase)(std::uint32_t,
                  std::size_t,
                  std::uint32_t,
                  std::uint8_t)                                       = nullptr;
    void (*program)(std::uint32_t, std::uint8_t const *, std::size_t) = nullptr;
    void (*flush)()                                                   = nullptr;
    std::uint32_t       offset                                        = 0;
    std::uint8_t const *page = nullptr; ///< In RAM; nullptr to erase.
    std::uint8_t       *id   = nullptr; ///< Else reads the unique ID here.
    std::array<std::uint32_t, 64> xip_setup{}; ///< Code: fast reads on again.
  };

  /// src/flash_ram.cpp, in RAM.
  extern "C" void erworks_flash_run(flash_job const *job);

  /// Runs a job with the interrupts off and core 1 waiting in RAM. On core 1
  /// it does nothing: core 0 cannot be made to wait.
  inline void run_flash_job(flash_job job) {
    if (get_reg<"cpuid">(mcu::sio) != 0) {
      return;
    }
    job.connect  = rom_function<void()>('I', 'F');
    job.exit_xip = rom_function<void()>('E', 'X');
    job.erase    = rom_function<void(std::uint32_t, std::size_t, std::uint32_t,
                                     std::uint8_t)>('R', 'E');
    job.program =
      rom_function<void(std::uint32_t, std::uint8_t const *, std::size_t)>('R',
                                                                           'P');
    job.flush               = rom_function<void()>('F', 'C');
    // What set the flash up at boot: boot2, at the start of the image, or the
    // function RP2350's ROM leaves in the boot RAM.
    auto const *const setup = reinterpret_cast<std::uint32_t const volatile *>(
      clocks::rp2040 ? 0x1000'0000U : 0x400E'0000U);
    for (std::size_t i = 0; i < job.xip_setup.size(); ++i) {
      job.xip_setup[i] = setup[i];
    }
    // Parked first: core 1 cannot come if it waits for this critical section.
    park_core1();
    conc::call_in_critical_section([&] {
      erworks_flash_run(&job);
    });
    core1_park.wanted = 0;
  }
} // namespace detail

/// @endcond

/// The real flash: through the boot ROM. Host tests use a buffer instead.
struct rom_flash {
  /// Where it is mapped.
  static auto base() -> std::uintptr_t {
    return 0x1000'0000U;
  }

  /// Erases a sector.
  /// @param offset its first byte.
  static void erase(std::uint32_t offset) {
    detail::run_flash_job({.offset = offset});
  }

  /// Programs a page.
  /// @param offset its first byte.
  /// @param page the bytes, in RAM.
  static void
    program(std::uint32_t                                       offset,
            std::array<std::uint8_t, detail::flash_page> const &page) {
    detail::run_flash_job({.offset = offset, .page = page.data()});
  }
};

/// The flash chip: a hal::flash_memory. Sectors of 4 KB, programmed by the page
/// of 256 bytes. The image itself is at its start: nothing here protects it.
/// @tparam Rom how it is reached.
template <typename Rom = rom_flash>
struct flash {
  static constexpr std::uint32_t size =
    mcu::config::flash_kb * 1024U; ///< Bytes, from the cross file.
  static constexpr std::uint32_t program_size = detail::flash_page; ///< Bytes.

  /// The sector holding addr.
  static auto block_at(std::uint32_t addr) -> flash_block {
    return {addr / detail::flash_sector * detail::flash_sector,
            detail::flash_sector};
  }

  /// Erases the sector holding addr.
  /// @return a sender; fails with Error::denied past the end, Error::bus when
  /// the sector does not read as erased afterwards.
  static auto erase(std::uint32_t addr) -> async::sender auto {
    return result_of([addr]() -> result<> {
      if (addr >= size) {
        return std::unexpected(Error::denied);
      }
      auto const start = block_at(addr).start;
      Rom::erase(start);
      auto const *const bytes = mapped(start);
      return std::all_of(bytes, bytes + detail::flash_sector,
                         [](std::uint8_t b) {
                           return b == 0xFF;
                         })
               ? result<>{}
               : std::unexpected(Error::bus);
    });
  }

  /// Programs erased memory. The bytes may be anywhere, in flash too.
  /// @param addr a multiple of program_size.
  /// @param in a multiple of program_size bytes.
  /// @return a sender; fails with Error::denied past the end or misaligned,
  /// Error::bus when they do not read back.
  static auto program(std::uint32_t addr, std::span<std::byte const> in)
    -> async::sender auto {
    return result_of([addr, in]() -> result<> {
      if (not inside(addr, in.size()) or addr % program_size != 0 or
          in.size() % program_size != 0) {
        return std::unexpected(Error::denied);
      }
      std::array<std::uint8_t, program_size> page; // the flash is off meanwhile
      for (std::uint32_t done = 0; done < in.size(); done += program_size) {
        std::memcpy(page.data(), in.data() + done, page.size());
        Rom::program(addr + done, page);
        if (std::memcmp(mapped(addr + done), page.data(), page.size()) != 0) {
          return std::unexpected(Error::bus);
        }
      }
      return {};
    });
  }

  /// Copies from flash.
  /// @return a sender; fails with Error::denied past the end.
  static auto read(std::uint32_t addr, std::span<std::byte> out)
    -> async::sender auto {
    return result_of([addr, out]() -> result<> {
      if (not inside(addr, out.size())) {
        return std::unexpected(Error::denied);
      }
      std::memcpy(out.data(), mapped(addr), out.size());
      return {};
    });
  }

private:
  static auto inside(std::uint32_t addr, std::size_t n) -> bool {
    return addr <= size and n <= size - addr;
  }

  static auto mapped(std::uint32_t addr) -> std::uint8_t const * {
    return reinterpret_cast<std::uint8_t const *>(Rom::base() + addr);
  }
};

/// @}
} // namespace erworks::hal
