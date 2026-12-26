#pragma once

/// @defgroup dma DMA
/// A DMA channel: copies memory by itself, or moves a driver's bytes when given
/// to one as a parameter. RP2040 has 12 channels, RP2350 16; all interrupt
/// through DMA_IRQ_0.
///
/// @code
/// using copier = hal::dma<mcu::dma, 0>;
/// // cib::components<..., copier, hal::interrupts<..., copier::irq>>
/// copier::init();
/// copier{}.copy(to, from) | async::then([] { ... });
///
/// using bus = hal::spi_controller<mcu::spi0, {}, hal::dma<mcu::dma, 1>>;
/// @endcode
///
/// Each channel has one user. One that a driver has is not listed itself: the
/// driver has its interrupt (`dma_irq`).
#include <hal/error.hpp>
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>

#include <pico/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

namespace erworks::hal {
/// @addtogroup dma
/// @{

/// A driver's Dma parameter when it moves its bytes itself.
struct no_dma {};

namespace detail {
  /// The transfer request (DREQ) that an SPI's, UART's or I2C's transmit FIFO
  /// gives; its receive FIFO's is the next one.
  template <auto G>
  constexpr std::uint32_t tx_request = [] {
    std::string_view const name{decltype(G)::name};
    std::uint32_t const    first =
      name.starts_with("spi")    ? (clocks::rp2040 ? 16 : 24)
      : name.starts_with("uart") ? (clocks::rp2040 ? 20 : 28)
                                 : (clocks::rp2040 ? 32 : 44); // I2C
    return first + (name.ends_with('1') ? 2U : 0U);
  }();

  /// As fast as the bus goes.
  inline constexpr std::uint32_t unpaced = 63;

  /// An end of a DMA transfer: an address that goes up, or stays.
  struct dma_end {
    std::uint32_t address;
    bool          increment;
  };

  template <typename T>
  auto dma_memory(T *p) -> dma_end {
    return {static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p)),
            true};
  }

  /// The interrupt of the driver Driver for the channel it has, and its flow.
  template <typename Driver, stdx::ct_string Name>
  struct dma_interrupt {
    struct flow_t :
      flow::service<stdx::ct_string{"hal_"} + Name + stdx::ct_string{"_dma"},
                    flow::log_policies::none> {};

    using irq = interrupt::irq<Name + stdx::ct_string{"_dma"},
                               device_irq<"dma_irq_0">,
                               nvic::middle,
                               interrupt::no_field_t,
                               interrupt::policies<>,
                               flow_t>;

    static constexpr auto step = flow::action<stdx::ct_string{"hal_"} + Name +
                                              stdx::ct_string{"_dma_step"}>([] {
      Driver::on_dma_irq();
    });

    constexpr static auto config =
      cib::config(cib::exports<flow_t>, cib::extend<flow_t>(*step));
  };
} // namespace detail

/// A DMA channel.
/// @tparam G the controller (`mcu::dma`).
/// @tparam N the channel, from 0.
template <auto G, unsigned N>
struct dma {
  static_assert(N < (clocks::rp2040 ? 12 : 16), "hal: no such DMA channel");
  static constexpr unsigned channel = N; ///< Its number.

  /// Takes the controller out of reset.
  static void init() {
    enable<G>();
  }

  static constexpr auto name = detail::indexed<"dma", N>; ///< "dma0"...
  static constexpr auto trigger =
    name + stdx::ct_string{"_done"}; ///< The async trigger copy() waits on.

  /// Copies from to to; they must not overlap.
  /// @param to must have room.
  /// @return a sender; fails with Error::denied when to is smaller than from,
  /// Error::bus when there is no memory at an address.
  [[nodiscard]] static auto copy(std::span<std::byte>       to,
                                 std::span<std::byte const> from)
    -> async::sender auto {
    return detail::finish_on<trigger>(
      [=] {
        begin(to, from);
      },
      [] {
        stop();
      });
  }

  /// For drivers: moves n items, one for each request, then interrupts. The
  /// buffers must stay until finished().
  /// @tparam Size bytes in an item: 1, 2 or 4.
  template <unsigned Size>
  static void start(std::uint32_t   request,
                    detail::dma_end to,
                    detail::dma_end from,
                    std::uint32_t   n) {
    static_assert(Size == 1 or Size == 2 or Size == 4);
    std::atomic_signal_fence(std::memory_order_seq_cst); // the buffer's bytes
    detail::set_reg<"intr">(G, bit);
    detail::set_bits<"inte0">(G, bit);
    detail::set_reg<read_addr>(G, from.address);
    detail::set_reg<write_addr>(G, to.address);
    detail::set_reg<count>(G, n);
    detail::set_reg<ctrl>(G,
                          control(request, Size, to.increment, from.increment));
  }

  /// For drivers: the control register's value.
  /// @param size bytes in an item: 1, 2 or 4.
  /// @param next the channel it starts when done; itself: none.
  static constexpr auto control(std::uint32_t request,
                                std::uint32_t size,
                                bool          to_increments,
                                bool          from_increments,
                                std::uint32_t next = N) -> std::uint32_t {
    return field<"treq_sel">(request) | field<"chain_to">(next) |
           field<"incr_write">(to_increments ? 1 : 0) |
           field<"incr_read">(from_increments ? 1 : 0) |
           field<"data_size">(size / 2) | 1U;
  }

  /// For drivers: v in field F of the control register.
  template <stdx::ct_string F>
  static constexpr auto field(std::uint32_t v) -> std::uint32_t {
    return v << static_cast<unsigned>(
             std::countr_zero(detail::field_mask<ctrl, F, decltype(G)>));
  }

  /// For drivers: whether a transfer goes on.
  static auto running() -> bool {
    return detail::get<ctrl, "busy">(G) != 0;
  }

  /// For drivers, in the interrupt: how the transfer ended.
  /// @return nullopt when it has not (another channel's interrupt), else
  /// nothing or Error::bus.
  static auto finished() -> std::optional<result<>> {
    if ((detail::get_reg<"ints0">(G) & bit) == 0) {
      return std::nullopt;
    }
    detail::set_reg<"intr">(G, bit);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    if (detail::get<ctrl, "ahb_error">(G) != 0) {
      detail::set_reg<al1_ctrl>(G, 0b11U << 29U); // READ_ERROR, WRITE_ERROR
      return std::unexpected(Error::bus);
    }
    return result<>{};
  }

  /// Stops a transfer: it leaves the buffers alone from here on.
  static void stop() {
    // The interrupt first: an abort may raise it (RP2040-E13). Disabled before
    // the abort, or it may start again (RP2350-E5).
    detail::clear_bits<"inte0">(G, bit);
    detail::clear_bits<al1_ctrl>(G, 1U); // EN
    detail::set_reg<"chan_abort">(G, bit);
    while ((detail::get_reg<"chan_abort">(G) & bit) != 0 or running()) {}
    detail::set_reg<"intr">(G, bit);
    std::atomic_signal_fence(std::memory_order_seq_cst);
  }

  /// copy()'s interrupt.
  static void on_dma_irq() {
    if (auto const r = finished()) {
      detail::finish<trigger>(*r);
    }
  }

  /// copy()'s interrupt, for hal::interrupts.
  using irq = typename detail::dma_interrupt<dma, name>::irq;

  /// Its cib configuration, for copy().
  constexpr static auto config = [] {
    return detail::dma_interrupt<dma, name>::config;
  }();

private:
  static constexpr std::uint32_t bit = 1U << N;

  static constexpr auto ch         = detail::indexed<"ch", N>;
  static constexpr auto read_addr  = ch + stdx::ct_string{"_read_addr"};
  static constexpr auto write_addr = ch + stdx::ct_string{"_write_addr"};
  static constexpr auto count      = ch + stdx::ct_string{"_trans_count"};
  static constexpr auto ctrl       = ch + stdx::ct_string{"_ctrl_trig"};
  static constexpr auto al1_ctrl   = ch + stdx::ct_string{"_al1_ctrl"};

  static void begin(std::span<std::byte> to, std::span<std::byte const> from) {
    if (from.empty() or to.size() < from.size()) {
      detail::finish<trigger>(from.empty() ? result<>{}
                                           : std::unexpected(Error::denied));
      return;
    }
    auto const d = detail::dma_memory(to.data());
    auto const s = detail::dma_memory(from.data());
    auto const n = static_cast<std::uint32_t>(from.size());
    if (((d.address | s.address | n) & 3U) == 0) {
      start<4>(detail::unpaced, d, s, n / 4);
    } else {
      start<1>(detail::unpaced, d, s, n);
    }
  }
};

/// @}
} // namespace erworks::hal
