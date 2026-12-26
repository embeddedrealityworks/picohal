#pragma once

/// @defgroup spi SPI
/// Pico implementation of <hal/spi.hpp> (PL022), 8-bit frames through its
/// 8-frame FIFOs. The application sets the pins (alternate(); chip select is
/// an output()), calls init() in its RuntimeInit step, and lists the bus as a
/// cib component with its irq in hal::interrupts.
/// @code
/// constexpr hal::spi_controller<mcu::spi0, {.max_speed = 4 * MHz}> bus{};
/// // cs.output({.initial = hal::Level::high})
/// constexpr hal::pin<17>                                           cs{};
/// auto op = hal::with_chip_select(cs, bus.write(command));
/// @endcode
/// shortcut: an interrupt every 4 bytes; use DMA for long fast transfers.
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>
#include <hal/spi.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>
#include <stdx/utility.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup spi
/// @{

namespace detail {
  /// SCK is clk / (prescale * (scr + 1)).
  struct spi_dividers {
    std::uint32_t prescale = 0, scr = 0;
  };

  /// The fastest SCK that is not above max; prescale 0 when all are.
  constexpr auto spi_dividers_for(std::uint32_t clk, std::uint32_t max)
    -> spi_dividers {
    spi_dividers  best{};
    std::uint32_t best_hz = 0;
    for (std::uint32_t prescale  = 2; max != 0 and prescale <= 254;
         prescale               += 2) {
      // Rounded up: never above max.
      auto const n = std::max<std::uint32_t>(
        1,
        static_cast<std::uint32_t>((clk + std::uint64_t{prescale} * max - 1) /
                                   (std::uint64_t{prescale} * max)));
      if (n <= 256 and clk / (prescale * n) > best_hz) {
        best_hz = clk / (prescale * n);
        best    = {prescale, n - 1};
      }
    }
    return best;
  }
} // namespace detail

/// An SPI controller: a hal::spi_driver.
/// @tparam G the instance (`mcu::spi0`...).
/// @tparam C speed, mode, bit order.
/// @tparam TxDma a hal::dma channel for writes without a read, or no_dma: then
/// list its dma_irq in hal::interrupts too.
template <auto G, spi_config C = spi_config{}, typename TxDma = no_dma>
struct spi_controller : spi {
  static constexpr bool dma =
    not std::is_same_v<TxDma, no_dma>; ///< Writes go by DMA.

  static_assert(C.bit_order == BitOrder::msb_first,
                "hal: this SPI sends the most significant bit first only");

  /// The clock dividers.
  static constexpr auto dividers =
    detail::spi_dividers_for(clocks::peri_hz, hz<C.max_speed>);
  static_assert(dividers.prescale != 0,
                "hal: SPI max_speed below clk_peri / 65024");

  /// Out of reset, controller mode, speed, clock polarity and phase, 8 bits.
  static void init() {
    restart<G>();
    auto const mode = std::uint32_t{stdx::to_underlying(C.mode)};
    detail::set_reg<"sspcpsr">(G, dividers.prescale);
    // SCR, SPH, SPO, DSS
    detail::set_reg<"sspcr0">(G, dividers.scr << 8U | (mode & 1U) << 7U |
                                   (mode >> 1U) << 6U | 7U);
    detail::set_reg<"sspcr1">(G, 1U << 1U); // SSE
    if constexpr (dma) {
      TxDma::init();
    }
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "spi0".
  static constexpr auto trigger =
    name + stdx::ct_string{"_done"}; ///< The async trigger a transfer waits on.

  /// The hal::spi_driver hook.
  /// @param tx bytes sent; a short tx is padded with defaults::spi_filler.
  /// @param rx bytes received; what does not fit is dropped.
  [[nodiscard]] static auto transfer_impl(std::span<std::byte const> tx,
                                          std::span<std::byte>       rx)
    -> async::sender auto {
    return detail::finish_on<trigger>(
      [=] {
        begin(tx, rx);
      },
      [] {
        if constexpr (dma) {
          TxDma::stop();
        }
        init(); // empties the FIFOs
      });
  }

  /// The interrupt, at 4 received frames or when fewer have waited for 32 bit
  /// times: takes them, sends more, or ends.
  static void on_irq() {
    if (detail::get_reg<"sspmis">(G) == 0) {
      return;
    }
    detail::set_reg<"sspicr">(G, 0b11U); // RTIC, RORIC
    while (to_receive != 0 and (status() & rx_not_empty) != 0) {
      auto const in = static_cast<std::byte>(detail::get_reg<"sspdr">(G));
      if (not pending_rx.empty()) {
        pending_rx.front() = in;
        pending_rx         = pending_rx.subspan(1);
      }
      --to_receive;
      fill();
    }
    if (to_receive == 0) {
      detail::set_reg<"sspimsc">(G, 0U);
      // The last bit was sampled in the middle: half a bit more.
      static_cast<void>(detail::poll([] {
        return (status() & busy) == 0;
      }));
      detail::finish<trigger>({});
    }
  }

  /// The DMA channel's interrupt: all is in the FIFO.
  static void on_dma_irq() {
    if constexpr (dma) {
      auto const r = TxDma::finished();
      if (not r) {
        return;
      }
      detail::set_reg<"sspdmacr">(G, 0U);
      // shortcut: waits here for the FIFO's last 8 bytes, 64 us at 1 MHz; poll
      // from hal::clock instead if a slow bus holds up other interrupts.
      while ((status() & busy) != 0) {}
      // What came in meanwhile, as much as fitted.
      while ((status() & rx_not_empty) != 0) {
        static_cast<void>(detail::get_reg<"sspdr">(G));
      }
      detail::set_reg<"sspicr">(G, 0b11U); // RTIC, RORIC
      detail::finish<trigger>(*r);
    }
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  /// The SPI interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name + stdx::ct_string{"_irq"}>,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      detail::on_irq_of<spi_controller>();
    });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config = [] {
    constexpr auto own =
      cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));
    if constexpr (dma) {
      return cib::config(own,
                         detail::dma_interrupt<spi_controller, name>::config);
    } else {
      return own;
    }
  }();

  /// The TxDma channel's interrupt, for hal::interrupts.
  using dma_irq = typename detail::dma_interrupt<spi_controller, name>::irq;

private:
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline std::size_t                to_send{}, to_receive{}; ///< Frames.

  // SSPSR
  static constexpr std::uint32_t rx_not_empty = 1U << 2U, busy = 1U << 4U;

  static auto status() -> std::uint32_t {
    return detail::get_reg<"sspsr">(G);
  }

  static void begin(std::span<std::byte const> tx, std::span<std::byte> rx) {
    pending_tx = tx;
    pending_rx = rx;
    to_send = to_receive = std::max(tx.size(), rx.size());
    if (to_send == 0) {
      detail::finish<trigger>({});
      return;
    }
    if constexpr (dma) {
      if (rx.empty()) {
        detail::set_reg<"sspdmacr">(G, 1U << 1U); // TXDMAE
        TxDma::template start<1>(
          detail::spi_tx_request<G>, {detail::reg_address<"sspdr">(G), false},
          detail::dma_memory(tx.data()), static_cast<std::uint32_t>(tx.size()));
        return;
      }
    }
    fill();
    detail::set_reg<"sspimsc">(G, 0b110U); // RXIM, RTIM
  }

  /// At most 8 frames on their way: as many as the receive FIFO holds.
  static void fill() {
    while (to_send != 0 and to_receive - to_send < 8) {
      auto out = defaults::spi_filler;
      if (not pending_tx.empty()) {
        out        = pending_tx.front();
        pending_tx = pending_tx.subspan(1);
      }
      detail::set_reg<"sspdr">(G, std::to_integer<std::uint32_t>(out));
      --to_send;
    }
  }
};

/// What an SPI target does: `exchange(in)`, for each byte received, in the bus
/// interrupt, returns the byte to send next.
/// @tparam H the handler type.
template <typename H>
concept spi_target_handler = requires(std::uint8_t in) {
  { H::exchange(in) } -> std::same_as<std::uint8_t>;
};

/// The chip as an SPI target: another controller gives SCK (at most clk_peri /
/// 12) and chip select. Handler::exchange() for each byte; what it returns goes
/// out in the next one (0xFF before the first). All four pins are
/// alternate(hal::Function::spi); TX is this side's output. A cib component:
/// list it, and its dma_irq in hal::interrupts.
///
/// The FIFO's own interrupts wait for four bytes, so a DMA channel takes each
/// byte and interrupts for it.
/// shortcut: one byte of latency and no frame boundaries (chip select edges);
/// watch that pin with a hal::pin_irq when a protocol needs them.
/// @tparam G the instance.
/// @tparam Handler a hal::spi_target_handler.
/// @tparam RxDma a hal::dma channel.
/// @tparam Mode clock polarity and phase. In modes 0 and 2 this hardware needs
/// chip select high between any two bytes; with 1 and 3 it may stay low.
template <auto G, spi_target_handler Handler, typename RxDma, SpiMode Mode>
struct spi_target {
  /// Out of reset, target mode, 8 bits, the first byte out.
  static void init() {
    restart<G>();
    RxDma::init();
    auto const mode = std::uint32_t{stdx::to_underlying(Mode)};
    detail::set_reg<"sspcpsr">(G, 2U);
    detail::set_reg<"sspcr0">(G, (mode & 1U) << 7U | (mode >> 1U) << 6U | 7U);
    detail::set_reg<"sspcr1">(G, 1U << 2U); // MS
    detail::set_reg<"sspdmacr">(G, 1U);     // RXDMAE
    detail::set_reg<"sspdr">(G, 0xFFU);
    next();
    detail::set_reg<"sspcr1">(G, 1U << 2U | 1U << 1U); // MS, SSE
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "spi0".

  /// A byte came: the handler's answer goes out.
  static void on_dma_irq() {
    if (not RxDma::finished()) {
      return;
    }
    auto const in = received;
    next();
    detail::set_reg<"sspdr">(G, Handler::exchange(in));
  }

  /// The channel's interrupt, for hal::interrupts.
  using dma_irq = typename detail::dma_interrupt<spi_target, name>::irq;

  /// Its cib configuration.
  constexpr static auto config = [] {
    return detail::dma_interrupt<spi_target, name>::config;
  }();

private:
  static inline std::uint8_t volatile received{};

  static void next() {
    RxDma::template start<1>(detail::spi_tx_request<G> + 1,
                             detail::dma_memory(&received),
                             {detail::reg_address<"sspdr">(G), false}, 1);
  }
};

/// @}
} // namespace erworks::hal
