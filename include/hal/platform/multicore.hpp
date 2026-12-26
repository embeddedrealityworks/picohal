#pragma once

/// @defgroup multicore Multicore
/// The second core: hal::core1 starts it, hal::core_fifo passes words between
/// the cores, hal::spinlocks (a hal::hardware_semaphore) guards what they
/// share. Critical sections and atomics hold between the cores by themselves.
///
/// @code
/// using second = hal::core1<>;
/// // cib::components<..., second, hal::core_fifo,
/// //   hal::interrupts<..., second::irq, hal::core_fifo::irq>>
///
/// second::start([] {                       // from core 0, once main() runs
///   while (true) {
///     if (auto const job = hal::core_fifo::try_receive()) {
///       while (not hal::core_fifo::try_send(work(*job))) {}
///     }
///   }
/// });
/// hal::core_fifo::try_send(42);            // the answer: hal::core_message
/// @endcode
///
/// The drivers' interrupts, the clock and the async timers run on core 0, so a
/// driver belongs to core 0: hand its work over. hal::clock::now(), delay() and
/// the pins work on both. Erasing and programming the flash is core 0's too;
/// core 1 waits in RAM meanwhile.
///
/// Core 1 has the same vector table but its own NVIC: to serve an interrupt
/// there, call hal::nvic::irq_init on core 1 to turn it on, and on core 0 to
/// turn it off.
#include <hal/multicore.hpp>
#include <hal/platform/detail/park.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>

#include <pico/common/concurrency.hpp>
#include <pico/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <array>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace erworks::hal {
/// @addtogroup multicore
/// @{

/// What core 0 does with a word from core 1, in the FIFO's interrupt:
/// `cib::extend<hal::core_message>([](std::uint32_t word) {...})`.
struct core_message : callback::service<std::uint32_t> {};

/// The FIFOs between the cores, one each way: 8 words on RP2040, 4 on RP2350.
/// Both cores call the same functions. A cib component: list it, and its irq in
/// hal::interrupts, to get core 1's words as hal::core_message; else core 0
/// calls try_receive() too.
struct core_fifo {
  /// Sends a word to the other core.
  /// @return false when the FIFO is full.
  [[nodiscard]] static auto try_send(std::uint32_t word) -> bool {
    if ((detail::get_reg<"fifo_st">(mcu::sio) & 1U << 1U) == 0) { // RDY
      return false;
    }
    detail::set_reg<"fifo_wr">(mcu::sio, word);
#if defined(__arm__)
    asm volatile("sev"); // the boot ROM waits with WFE
#endif
    return true;
  }

  /// Takes a word from the other core.
  /// @return nothing when there is none.
  [[nodiscard]] static auto try_receive() -> std::optional<std::uint32_t> {
    if ((detail::get_reg<"fifo_st">(mcu::sio) & 1U) == 0) { // VLD
      return std::nullopt;
    }
    return detail::get_reg<"fifo_rd">(mcu::sio);
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow : flow::service<"hal_core_fifo", flow::log_policies::none> {};

  /// @cond INTERNAL
  static constexpr auto irq_name = [] {
    if constexpr (clocks::rp2040) {
      return stdx::ct_string{"sio_irq_proc0"};
    } else {
      return stdx::ct_string{"sio_irq_fifo"};
    }
  };
  /// @endcond

  /// Core 0's FIFO interrupt, for hal::interrupts.
  using irq = interrupt::irq<"core_fifo",
                             device_irq<irq_name()>,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step = flow::action<"hal_core_fifo_step">([] {
    detail::set_reg<"fifo_st">(mcu::sio, 0b1100U); // WOF, ROE
    while (auto const word = try_receive()) {
      cib::service<core_message>(*word);
    }
  });

  /// Its cib configuration: the flow and its step, and the service.
  constexpr static auto config = cib::config(
    cib::exports<irq_flow, core_message>, cib::extend<irq_flow>(*irq_step));
};

/// The second core. A cib component: list it, and its irq in hal::interrupts;
/// without the irq the first flash operation never returns.
/// @tparam StackBytes its stack, a multiple of 8.
template <std::size_t StackBytes = 2048>
struct core1 {
  static_assert(StackBytes % 8 == 0 and StackBytes >= 256,
                "hal: core 1's stack is a multiple of 8 bytes, 256 or more");

  /// Resets core 1 and has it run entry; if that returns, core 1 sleeps. Call
  /// it on core 0, in or after RuntimeInit.
  static void start(void (*entry)()) {
    restart_core();
    main_function = entry;
    enable<mcu::dma>(); // its spare interrupt parks the core
    // hal::interrupts turned it on here.
    nvic::irq_init<false, irq_number, 0>();
    interrupts_off                     quiet{};
    // The boot ROM echoes each word, and starts over at one it does not like.
    std::array<std::uint32_t, 6> const words{
      0,
      0,
      1,
      detail::get_reg<"vtor">(mcu::ppb),
      address_of(stack.data() + stack.size()),
      address_of(&run)};
    for (std::size_t i = 0; i < words.size();) {
      if (words[i] == 0) {
        while (core_fifo::try_receive()) {}
      }
      i = ask(words[i]) == words[i] ? i + 1 : 0;
    }
    while (detail::core1_park.running == 0) {}
  }

  /// Stops core 1 where it is, in reset and then asleep in the boot ROM. What
  /// it was changing stays half done.
  static void stop() {
    restart_core();
  }

  /// The parking interrupt's flow.
  struct irq_flow : flow::service<"hal_core1", flow::log_policies::none> {};

  static constexpr irq_num_t irq_number =
    device_irq<"dma_irq_1">; ///< Not the DMA driver's, which uses DMA_IRQ_0.
  /// The interrupt that keeps core 1 off the flash, for hal::interrupts.
  using irq = interrupt::irq<"core1",
                             irq_number,
                             0,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step = flow::action<"hal_core1_park">([] {
    detail::erworks_park();
  });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));

private:
  alignas(8) static inline std::array<std::uint32_t, StackBytes / 4> stack{};
  static inline void (*volatile main_function)() = nullptr;

  /// This core's interrupts only: core 1 may need the critical section's lock.
  /// They would take the boot ROM's answers.
  struct interrupts_off {
#if defined(__arm__)
    interrupts_off() {
      asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask) : : "memory");
    }

    ~interrupts_off() {
      asm volatile("msr primask, %0" : : "r"(primask) : "memory");
    }

    interrupts_off(interrupts_off const &)                     = delete;
    auto operator=(interrupts_off const &) -> interrupts_off & = delete;

  private:
    std::uint32_t primask;
#endif
  };

  template <typename T>
  static auto address_of(T *p) -> std::uint32_t {
    return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
  }

  static auto receive() -> std::uint32_t {
    while (true) {
      if (auto const word = core_fifo::try_receive()) {
        return *word;
      }
    }
  }

  static auto ask(std::uint32_t word) -> std::uint32_t {
    while (not core_fifo::try_send(word)) {}
    return receive();
  }

  /// Through reset into the boot ROM, which reports with a 0.
  static void restart_core() {
    interrupts_off quiet{};
    constexpr auto proc1 =
      detail::field_mask<"frce_off", "proc1", decltype(mcu::psm)>;
    detail::set_bits<"frce_off">(mcu::psm, proc1);
    while ((detail::get_reg<"frce_off">(mcu::psm) & proc1) == 0) {}
    detail::core1_park.running = 0;
    detail::core1_park.parked  = 0;
#if defined(__arm__)
    if (pico::detail::critical_owner == 2) { // it was inside
      pico::detail::critical_owner  = 0;
      pico::detail::critical_lock() = 0;
    }
#endif
    while (core_fifo::try_receive()) {}
    detail::clear_bits<"frce_off">(mcu::psm, proc1);
    static_cast<void>(receive());
  }

  /// Core 1 starts here.
  static void run() {
#if defined(__arm__)
    pico::init_core();
#endif
    nvic::irq_init<true, irq_number, 0>();
    detail::core1_park.running = 1;
    main_function();
#if defined(__arm__)
    while (true) {
      asm volatile("wfi");
    }
#endif
  }
};

/// SIO's spinlocks: a hal::hardware_semaphore. The HAL keeps one for its
/// critical sections. Mask this core's interrupts too if a handler takes the
/// same lock.
struct spinlocks {
  /// The locks' numbers in SIO: erratum RP2350-E2 leaves out some.
  static constexpr std::uint32_t usable = pico::usable_spinlocks & ~(1U << 31U);
  /// 31 on RP2040, 18 on RP2350.
  static constexpr unsigned      count  = std::popcount(usable);

  /// Takes lock i, one step, never waits.
  /// @return false when either core has it.
  [[nodiscard]] static auto try_lock(unsigned i) -> bool {
    bool const taken = at(i) != 0;
    fence();
    return taken;
  }

  /// Gives lock i back.
  static void unlock(unsigned i) {
    fence();
    at(i) = 0;
  }

private:
  static constexpr auto numbers = [] {
    std::array<std::uint8_t, count> n{};
    for (std::uint8_t lock = 0, i = 0; lock < 32; ++lock) {
      if ((usable >> lock & 1U) != 0) {
        n[i++] = lock;
      }
    }
    return n;
  }();

  static auto at(unsigned i) -> std::uint32_t volatile & {
    return *reinterpret_cast<std::uint32_t volatile *>(
      detail::reg_address<"spinlock0">(mcu::sio) + 4U * numbers[i]);
  }

  static void fence() {
#if defined(__arm__)
    asm volatile("dmb" ::: "memory");
#endif
  }
};

static_assert(hardware_semaphore<spinlocks>);

/// @}
} // namespace erworks::hal
