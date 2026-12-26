#pragma once

/// @defgroup pio PIO
/// What the PIO drivers share: a PIO's 32 instructions and the set-up of a
/// state machine. A driver's init() loads its program where there is room; two
/// drivers with the same program share one copy. State machines are given out
/// by hand, like DMA channels: each to one driver.
/// @code
/// // 12 instructions of pio0 for both captures, 13 for the UART.
/// using fan  = hal::capture<mcu::pio0, 0, 16>;
/// using pump = hal::capture<mcu::pio0, 1, 17>;
/// using gps  = hal::pio_uart<mcu::pio0,
///                            {.tx = 8, .rx = 9, .tx_sm = 2, .rx_sm = 3}>;
/// @endcode
#include <hal/error.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/resets.hpp>

#include <pico/mcu.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

namespace erworks::hal {
/// @addtogroup pio
/// @{

/// A PIO's instruction memory.
/// @tparam G the PIO (`mcu::pio0`...).
template <auto G>
struct pio {
  static constexpr std::size_t size = 32; ///< Instructions.

  /// Puts a program into the memory, once however often it is called, and takes
  /// the PIO out of reset. The PIO's other programs may be running. Call it
  /// from one core, not from interrupts.
  ///
  /// shortcut: a program stays until the chip is reset; add an unload when an
  /// application changes its PIO drivers while it runs.
  /// @param program its instructions, assembled for address 0; they must stay
  /// where they are, as they are known by their address.
  /// @return the address of its first instruction; Error::denied when there is
  /// no room for it.
  static auto load(std::span<std::uint16_t const> program)
    -> result<std::uint8_t> {
    enable<G>();
    for (std::size_t i = 0; i < used; ++i) {
      if (starts[i] == program.data()) {
        return static_cast<std::uint8_t>(i);
      }
    }
    if (program.empty() or program.size() > size - used) {
      return std::unexpected(Error::denied);
    }
    auto const at = used;
    starts[at]    = program.data();
    for (auto const i : program) {
      // JMP (0b000) is the only one with an address in it.
      store(used++, i >> 13U == 0 ? i + static_cast<std::uint32_t>(at) : i);
    }
    return static_cast<std::uint8_t>(at);
  }

private:
  static inline std::array<std::uint16_t const *, size> starts{};
  static inline std::size_t                             used = 0;

  static void store(std::size_t to, std::uint32_t instruction) {
    [&]<std::size_t... I>(std::index_sequence<I...>) {
      ((I == to
          ? detail::set_reg<detail::indexed<"instr_mem", I>>(G, instruction)
          : void()),
       ...);
    }(std::make_index_sequence<size>{});
  }
};

namespace detail {
  /// State machine Sm of the PIO G, for the driver that has it.
  template <auto G, unsigned Sm>
  struct state_machine {
    static_assert(Sm < 4, "hal: a PIO has state machines 0 to 3");
    static constexpr std::uint32_t on = 1U << Sm; ///< CTRL.SM_ENABLE.

    /// Its settings, as in the registers.
    struct settings {
      std::uint32_t clkdiv = 1U << 16U, execctrl = 0, shiftctrl = 0,
                    pinctrl = 0;
    };

    /// EXECCTRL's bits for a program of n instructions at address at, run round
    /// and round.
    static constexpr auto wrap(std::uint32_t at, std::size_t n)
      -> std::uint32_t {
      return (at + static_cast<std::uint32_t>(n) - 1U) << 12U | at << 7U;
    }

    static void stop() {
      clear_bits<"ctrl">(G, on);
    }

    /// Sets it up, off.
    static void setup(settings const &s) {
      stop();
      set<"_clkdiv">(s.clkdiv);
      set<"_execctrl">(s.execctrl);
      set<"_shiftctrl">(s.shiftctrl);
      set<"_pinctrl">(s.pinctrl);
    }

    /// Runs an instruction now, while it is off.
    static void execute(std::uint32_t instruction) {
      set<"_instr">(instruction);
    }

    /// Starts at address at with empty FIFOs, whatever it was doing.
    static void start(std::uint32_t at) {
      stop();
      auto const shiftctrl = get_reg<name + stdx::ct_string{"_shiftctrl"}>(G);
      set<"_shiftctrl">(shiftctrl ^ 1U << 31U); // FJOIN_RX changed: empties
      set<"_shiftctrl">(shiftctrl);
      set_bits<"ctrl">(G, on << 8U | on << 4U); // CLKDIV_RESTART, SM_RESTART
      execute(at);                              // jmp at
      set_bits<"ctrl">(G, on);
    }

    /// The address of the instruction it is at.
    static auto address() -> std::uint32_t {
      return get_reg<name + stdx::ct_string{"_addr"}>(G);
    }

    static auto rx_empty() -> bool {
      return (get_reg<"fstat">(G) & on << 8U) != 0;
    }

    static auto tx_full() -> bool {
      return (get_reg<"fstat">(G) & on << 16U) != 0;
    }

    static auto tx_empty() -> bool {
      return (get_reg<"fstat">(G) & on << 24U) != 0;
    }

    static auto pull() -> std::uint32_t {
      return get_reg<indexed<"rxf", Sm>>(G);
    }

    static void push(std::uint32_t v) {
      set_reg<indexed<"txf", Sm>>(G, v);
    }

  private:
    static constexpr auto name = indexed<"sm", Sm>;

    template <stdx::ct_string R>
    static void set(std::uint32_t v) {
      set_reg<name + R>(G, v);
    }
  };
} // namespace detail

/// @}
} // namespace erworks::hal
