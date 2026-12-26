#pragma once

/// @defgroup interrupt Interrupt
/// Interrupts through cib's interrupt::manager on the NVIC, and the vector
/// table generated from it. hal::interrupts<Irqs...> is a cib component; the
/// components that use an interrupt export its flow and give its config:
///
/// @code
/// cib::components<hal::system, hal::clock, console_t,
///                 hal::interrupts<hal::clock::irq, console_t::irq>, app>
/// @endcode
///
/// Every image lists hal::interrupts (with no irqs if it uses none): it holds
/// the only vector table, initial stack pointer and reset vector included.
/// IRQ numbers are exception numbers: SysTick is 15, device IRQ n is 16 + n.
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/system.hpp>

#include <pico/mcu.hpp>

#include <boost/mp11/algorithm.hpp>
#include <boost/mp11/list.hpp>
#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <interrupt/config.hpp>
#include <interrupt/manager.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/utility.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <iterator>
#include <string_view>
#include <utility>

// startup.cpp; the fault and core handlers are weak, an image may define them.
/// @cond INTERNAL
// NOLINTBEGIN(*-identifier-naming)
extern "C" {
extern std::uint32_t _estack;
void                 _reset();
void                 _default();
void                 _nmi();
void                 _hardfault();
void                 _memmanage();
void                 _busfault();
void                 _usagefault();
void                 _svcall();
void                 _debugmon();
void                 _pendsv();
void                 _systick();
}
// NOLINTEND(*-identifier-naming)
/// @endcond

namespace erworks::hal {
/// @addtogroup interrupt
/// @{

using interrupt::irq_num_t;

/// SysTick's exception number.
inline constexpr irq_num_t systick_irq{15};

/// PendSV's exception number: raised by software, for work that an interrupt
/// leaves to a lower priority.
inline constexpr irq_num_t pendsv_irq{14};

/// The exception number of the chip's device IRQ Name ("uart0_irq", as in
/// `mcu::irqs`).
template <stdx::ct_string Name>
constexpr irq_num_t device_irq = [] {
  constexpr auto const *e =
    std::ranges::find(mcu::irqs, std::string_view{Name}, &mcu::irq_entry::name);
  static_assert(e != std::end(mcu::irqs), "hal: no IRQ of this name");
  return irq_num_t{16U + e->number};
}();

/// cib's interrupt HAL on the NVIC. Top-level IRQs only, without enable or
/// status fields (interrupt::no_field_t): a peripheral enables its own
/// interrupt sources.
struct nvic {
  /// Implemented priority bits: 2 on RP2040, 4 on RP2350.
  static constexpr unsigned    prio_bits = mcu::nvic_prio_bits;
  /// What the drivers use: the middle of the range.
  static constexpr std::size_t middle    = 1U << (prio_bits - 1);

  /// Nothing to set up globally.
  static void init() {}

  /// Sets an IRQ's priority and enables or disables it (core exceptions:
  /// always on).
  /// @tparam Enable on or off.
  /// @tparam Number the exception number.
  /// @tparam Priority 0 (highest) to 2^prio_bits - 1.
  template <bool Enable, irq_num_t Number, std::size_t Priority>
  static void irq_init() {
    constexpr unsigned n = stdx::to_underlying(Number);
    static_assert(Priority < (1U << prio_bits), "hal: IRQ priority too high");
    if constexpr (n >= 16) {
      constexpr unsigned irq   = n - 16;
      constexpr auto     ipr   = detail::indexed<"nvic_ipr", irq / 4>;
      constexpr unsigned shift = 8U * (irq % 4);
      detail::set_reg<ipr>(
        mcu::ppb, (detail::get_reg<ipr>(mcu::ppb) & ~(0xFFU << shift)) |
                    Priority << (shift + 8U - prio_bits));
      // Whole-register writes: a read-modify-write of ICER would write back
      // every enabled bit and disable them all.
      if constexpr (Enable) {
        detail::set_reg<bank<"nvic_iser", irq / 32>>(mcu::ppb,
                                                     1U << (irq % 32));
      } else {
        detail::set_reg<bank<"nvic_icer", irq / 32>>(mcu::ppb,
                                                     1U << (irq % 32));
      }
    } else {
      // Core exceptions are always enabled (SysTick by its own CTRL.TICKINT).
      // SHPR1-3: a byte each from exception 4 on; words only on Cortex-M0.
      static_assert(n >= 4 or Priority == 0,
                    "hal: this exception's priority is fixed");
      if constexpr (Priority != 0) {
        constexpr unsigned shift = 8U * (n % 4);
        auto              &shpr  = *reinterpret_cast<std::uint32_t volatile *>(
          0xE000'ED18U + (n / 4 - 1) * 4);
        shpr = (shpr & ~(0xFFU << shift)) | Priority
                                              << (shift + 8U - prio_bits);
      }
    }
  }

  /// @cond INTERNAL
  // Unused with no_field_t; the manager needs the names.
  template <typename>
  static auto get_field() {}

  template <typename>
  static auto get_register() {}

  template <typename>
  using register_datatype_t = std::uint32_t;
  template <typename, typename>
  static constexpr std::uint32_t mask = 0;

  static auto write(auto, auto) -> void {}

  static auto read(auto) -> bool {
    return true;
  }

  static auto clear(auto) -> void {}

  /// @endcond

private:
  /// RP2040 has one ISER, without a number.
  template <stdx::ct_string R, unsigned N>
  static constexpr auto bank = [] {
    if constexpr (detail::has_reg<R, decltype(mcu::ppb)>) {
      return R;
    } else {
      return detail::indexed<R, N>;
    }
  }();
};

namespace detail {
  /// A stand-in nexus for interrupt::manager: ISRs call the flows cib::top
  /// built (flow::run), so a component can list its own IRQ without naming
  /// the project's nexus, which cib::top keeps private.
  template <typename Flow>
  struct top_flow {
    static constexpr bool active = true;

    void operator()() const {
      flow::run<Flow>();
    }
  };

  struct top_flows {
    template <typename Flow>
    static constexpr top_flow<Flow> service_v{};

    template <typename Flow>
    static void service() {
      service_v<Flow>();
    }
  };

  using handler = void (*)();

  template <std::size_t N>
  struct vector_table {
    std::uint32_t const       *stack;
    std::array<handler, N - 1> vectors; ///< exception 1 (reset) on
  };

  /// Runs each of Irqs that has number N: several share a vector (every
  /// pin has IO_IRQ_BANK0), and the manager would run none of them.
  template <irq_num_t N, typename... Irqs>
  void isr() {
    (
      [] {
        if constexpr (Irqs::irq_number == N) {
          interrupt::manager<interrupt::root<Irqs>, nvic,
                             top_flows>::template run<N>();
        }
      }(),
      ...);
  }

  template <std::size_t I, typename... Irqs>
  constexpr auto vector() -> handler {
    if constexpr (((stdx::to_underlying(Irqs::irq_number) == I) or ...)) {
      return &isr<irq_num_t{I}, Irqs...>;
    } else if constexpr (I == 1) {
      return &_reset;
    } else if constexpr (I == 2) {
      return &_nmi;
    } else if constexpr (I == 3) {
      return &_hardfault;
    } else if constexpr (I == 4) {
      return &_memmanage;
    } else if constexpr (I == 5) {
      return &_busfault;
    } else if constexpr (I == 6) {
      return &_usagefault;
    } else if constexpr (I == 11) {
      return &_svcall;
    } else if constexpr (I == 12) {
      return &_debugmon;
    } else if constexpr (I == 14) {
      return &_pendsv;
    } else if constexpr (I == 15) {
      return &_systick;
    } else if constexpr (I < 16) {
      return nullptr; // reserved
    } else {
      return &_default;
    }
  }

  template <typename... Irqs>
  constexpr auto make_vector_table() {
    constexpr std::size_t n =
      std::max({std::size_t{16},
                (std::size_t{stdx::to_underlying(Irqs::irq_number)} + 1)...});
    return [&]<std::size_t... I>(std::index_sequence<I...>) {
      return vector_table<n>{&_estack, {vector<I + 1, Irqs...>()...}};
    }(std::make_index_sequence<n - 1>{});
  }
} // namespace detail

/// @cond INTERNAL
namespace detail {
  // A driver's ISR step, out of its class: instantiated once the driver's type
  // is complete.
  template <typename Driver>
  void on_irq_of() {
    Driver::on_irq();
  }
} // namespace detail

/// @endcond

/// The cib component that owns the vector table and enables the listed IRQs.
/// Every image lists it, with no IRQs if it uses none.
/// @tparam Irqs each component's `irq` type (hal::clock::irq, a UART's
/// irq...), each once (see hal::interrupts). Those on one vector all run, so
/// each
///   checks its own flags; the last one listed sets the priority.
template <typename... Irqs>
struct interrupts_of {
  /// cib's interrupt manager over the listed IRQs.
  using manager =
    interrupt::manager<interrupt::root<Irqs...>, nvic, detail::top_flows>;

  /// At the start of flash, after RP2040's second stage bootloader (linker
  /// script).
  [[gnu::used,
    gnu::section(".isr_vector")]] static constexpr auto vector_table =
    detail::make_vector_table<Irqs...>();

  /// Instantiates the vector table and enables the IRQs.
  static constexpr auto init = flow::action<"hal_interrupts">([] {
    static_cast<void>(&vector_table); // instantiates the table
    manager::init();
  });

  /// After the clock tree, like the components whose IRQs it enables.
  constexpr static auto config = cib::config(
    cib::extend<cib::EarlyRuntimeInit>(system::clock_tree >> *init));
};

/// hal::interrupts_of over the listed IRQs with repeats dropped.
template <typename... Irqs>
using interrupts =
  boost::mp11::mp_rename<boost::mp11::mp_unique<boost::mp11::mp_list<Irqs...>>,
                         interrupts_of>;

/// @}
} // namespace erworks::hal
