#pragma once

/// @defgroup i2c I2C
/// Pico implementation of <hal/i2c.hpp> (DesignWare I2C), through its 16-entry
/// FIFOs. The application sets the pins (alternate() with a pull-up, or
/// external ones), calls init() in its RuntimeInit step, and lists the bus as a
/// cib component with its irq in hal::interrupts.
/// @code
/// constexpr hal::i2c_controller<mcu::i2c0, {.max_speed = 400 * kHz}> bus{};
/// auto id =
///   bus.read_register(0x68, std::byte{0x75}) | async::then([](std::byte b) {
///     ...
///   });
/// @endcode
/// The controller cannot send only an address: probe() reads one byte.
///
/// Two hal::dma channels take transfers of more than 16 bytes: one the commands
/// (each a byte out or a byte in, the reason that writes cannot go straight
/// from their buffer), one the bytes read.
/// @code
/// using bus = hal::i2c_controller<mcu::i2c0, {}, hal::dma<mcu::dma, 0>,
///                                 hal::dma<mcu::dma, 1>>;
/// // hal::interrupts<..., bus::irq, bus::dma_irq>
/// @endcode
#include <hal/i2c.hpp>
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>

namespace erworks::hal {
/// @addtogroup i2c
/// @{

/// An I2C controller: a hal::i2c_driver.
/// @tparam G the instance (`mcu::i2c0`...).
/// @tparam C the fastest bus speed allowed.
/// @tparam CommandDma a hal::dma channel for the commands, or no_dma.
/// @tparam ReadDma another one for the bytes read; with both, list dma_irq in
/// hal::interrupts too.
template <auto       G,
          i2c_config C        = i2c_config{},
          typename CommandDma = no_dma,
          typename ReadDma    = no_dma>
struct i2c_controller : i2c {
  static constexpr bool dma =
    not std::is_same_v<CommandDma, no_dma>; ///< Long transfers go by DMA.
  static_assert(dma != std::is_same_v<ReadDma, no_dma>,
                "hal: I2C needs two DMA channels, or none");
  static_assert(not dma or not std::is_same_v<CommandDma, ReadDma>,
                "hal: I2C needs two different DMA channels");

  static constexpr std::uint32_t clk = clocks::sys_hz; ///< clk_sys.
  static constexpr std::uint32_t speed =
    std::min(hz<C.max_speed>, 1'000'000U); ///< SCL target, Hz.
  static_assert(speed > 0, "hal: I2C max_speed is 0");

  /// SCL's period in clk_sys cycles, rounded up; low for 3/5 of it.
  static constexpr std::uint32_t period = (clk + speed - 1) / speed;
  static constexpr std::uint32_t low    = period * 3 / 5; ///< IC_FS_SCL_LCNT.
  static constexpr std::uint32_t high   = period - low;   ///< IC_FS_SCL_HCNT.
  static_assert(low <= 0xFFFF, "hal: I2C speed too low for this clk_sys");
  static_assert(high >= 8, "hal: clk_sys too slow for this I2C speed");
  /// Spikes shorter than a sixteenth of the low time are dropped.
  static constexpr std::uint32_t spike = std::max(1U, low / 16);
  /// SDA changes 300 ns after SCL falls; 120 ns in fast mode plus.
  static constexpr std::uint32_t hold  = static_cast<std::uint32_t>(
    std::uint64_t{clk} * (speed < 1'000'000 ? 300 : 120) / 1'000'000'000 + 1);

  /// Out of reset, controller mode, the timing.
  static void init() {
    restart<G>();
    detail::set_reg<"ic_enable">(G, 0U);
    // TX_EMPTY_CTRL, SLAVE_DISABLE, RESTART_EN, SPEED fast, MASTER_MODE. Fast
    // mode's registers do every speed.
    detail::set_reg<"ic_con">(G,
                              1U << 8U | 1U << 6U | 1U << 5U | 2U << 1U | 1U);
    detail::set_reg<"ic_tx_tl">(G, 0U);
    detail::set_reg<"ic_rx_tl">(G, 0U);
    detail::set_reg<"ic_fs_scl_hcnt">(G, high);
    detail::set_reg<"ic_fs_scl_lcnt">(G, low);
    detail::set_reg<"ic_fs_spklen">(G, spike);
    detail::set_reg<"ic_sda_hold">(G, hold);
    detail::set_reg<"ic_intr_mask">(G, 0U);
    if constexpr (dma) {
      CommandDma::init();
    }
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "i2c0".
  static constexpr auto trigger =
    name + stdx::ct_string{"_done"}; ///< The async trigger a transfer waits on.

  /// The hal::i2c_driver hook.
  /// @param addr 7-bit device address.
  /// @param tx bytes written first.
  /// @param rx bytes read after a repeated start; with both empty one byte is
  /// read and dropped.
  /// shortcut: no timeout, a device holding SCL low stalls it; compose with
  /// hal::timeout_after where that matters (a stop resets the controller).
  [[nodiscard]] static auto transfer_impl(std::uint8_t               addr,
                                          std::span<std::byte const> tx,
                                          std::span<std::byte>       rx)
    -> async::sender auto {
    return detail::finish_on<trigger>(
      [=] {
        begin(addr, tx, rx);
      },
      [] {
        stop_dma();
        init();
      });
  }

  /// The interrupt: received bytes out, commands in, until the STOP.
  static void on_irq() {
    auto const status = detail::get_reg<"ic_intr_stat">(G);
    if ((status & tx_abort) != 0) {
      // The FIFO is flushed and held empty until the read below; the
      // controller sends the STOP by itself.
      auto const source = detail::get_reg<"ic_tx_abrt_source">(G);
      stop_dma(); // or it would go on once the FIFO opens
      static_cast<void>(detail::get_reg<"ic_clr_tx_abrt">(G));
      to_send = 0;
      if ((source & 1U << 12U) !=
          0) { // ARB_LOST: the bus is another's, no STOP
        end(std::unexpected(Error::arbitration));
        return;
      }
      // Not acknowledged: the address (0) or a byte (3).
      outcome = std::unexpected((source & (1U << 3U | 1U)) != 0 ? Error::nack
                                                                : Error::bus);
      detail::set_reg<"ic_intr_mask">(G, tx_abort | stopped);
    }
    if (by_dma) {
      if ((status & stopped) != 0) {
        // The last byte may still be on its way to the buffer.
        if constexpr (dma) {
          if (outcome) {
            outcome = detail::poll([] {
              return not ReadDma::running();
            });
          }
          read_errors();
        }
        stop_dma();
        end(outcome);
      }
      return;
    }
    receive();
    if ((status & stopped) != 0) {
      end(outcome);
    } else {
      send();
    }
  }

  /// The DMA channels' interrupt: the next commands.
  static void on_dma_irq() {
    if constexpr (dma) {
      read_errors();
      if (CommandDma::finished() and to_send != 0) {
        send_block();
      }
    }
  }

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  /// The I2C interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name + stdx::ct_string{"_irq"}>,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_step"}>([] {
      detail::on_irq_of<i2c_controller>();
    });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config = [] {
    constexpr auto own =
      cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));
    if constexpr (dma) {
      return cib::config(own,
                         detail::dma_interrupt<i2c_controller, name>::config);
    } else {
      return own;
    }
  }();

  /// Both DMA channels' interrupt, for hal::interrupts.
  using dma_irq = typename detail::dma_interrupt<i2c_controller, name>::irq;

private:
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline std::size_t to_send{};    ///< Commands: a byte out or in each.
  static inline std::size_t to_read{};    ///< Those that read; they come last.
  static inline std::size_t on_the_way{}; ///< Asked for, not received yet.
  static inline bool        first_read{};
  static inline result<>    outcome{};
  static inline bool        by_dma{}; ///< This transfer.
  /// Commands for the DMA. shortcut: an interrupt for every 32 bytes; make it
  /// larger if that is too many.
  static inline std::array<std::uint16_t, 32> block{};

  // IC_INTR_STAT, IC_INTR_MASK
  static constexpr std::uint32_t rx_full = 1U << 2U, tx_empty = 1U << 4U,
                                 tx_abort = 1U << 6U, stopped = 1U << 9U;
  // IC_STATUS
  static constexpr std::uint32_t tx_not_full  = 1U << 1U,
                                 rx_not_empty = 1U << 3U;

  static void begin(std::uint8_t               addr,
                    std::span<std::byte const> tx,
                    std::span<std::byte>       rx) {
    pending_tx = tx;
    pending_rx = rx;
    to_read    = tx.empty() and rx.empty() ? 1 : rx.size();
    to_send    = tx.size() + to_read;
    on_the_way = 0;
    first_read = not tx.empty();
    outcome    = {};
    // The address changes only while off, which also empties the FIFOs.
    detail::set_reg<"ic_enable">(G, 0U);
    detail::set_reg<"ic_tar">(G, addr);
    detail::set_reg<"ic_enable">(G, 1U);
    static_cast<void>(detail::get_reg<"ic_clr_intr">(G));
    if constexpr (dma) {
      by_dma = to_send > 16;
      detail::set_reg<"ic_dma_cr">(G, by_dma ? 0b11U : 0U); // TDMAE, RDMAE
      if (by_dma) {
        if (not rx.empty()) {
          ReadDma::template start<1>(detail::tx_request<G> + 1,
                                     detail::dma_memory(rx.data()), data(),
                                     static_cast<std::uint32_t>(rx.size()));
        }
        send_block();
        detail::set_reg<"ic_intr_mask">(G, tx_abort | stopped);
        return;
      }
    }
    send();
    detail::set_reg<"ic_intr_mask">(G, rx_full | tx_abort | stopped |
                                         (to_send != 0 ? tx_empty : 0U));
  }

  /// The next byte out or in.
  static auto next_command() -> std::uint32_t {
    std::uint32_t command = to_send == 1 ? 1U << 9U : 0U; // STOP
    if (to_send > to_read) {
      command    |= std::to_integer<std::uint32_t>(pending_tx.front());
      pending_tx  = pending_tx.subspan(1);
    } else {
      --to_read;
      command    |= 1U << 8U | (first_read ? 1U << 10U : 0U); // CMD, RESTART
      first_read  = false;
    }
    --to_send;
    return command;
  }

  static auto data() -> detail::dma_end {
    return {detail::reg_address<"ic_data_cmd">(G), false};
  }

  static void send_block() {
    std::uint32_t n = 0;
    while (n < block.size() and to_send != 0) {
      block[n++] = static_cast<std::uint16_t>(next_command());
    }
    CommandDma::template start<2>(detail::tx_request<G>, data(),
                                  detail::dma_memory(block.data()), n);
  }

  static void read_errors() {
    if (auto const r = ReadDma::finished(); r and not *r) {
      outcome = *r;
    }
  }

  static void stop_dma() {
    if constexpr (dma) {
      if (by_dma) {
        CommandDma::stop();
        ReadDma::stop();
      }
    }
  }

  /// Commands while they fit; reads only as many as the receive FIFO holds.
  static void send() {
    if (to_send == 0) {
      return;
    }
    while (to_send != 0 and
           (detail::get_reg<"ic_status">(G) & tx_not_full) != 0) {
      if (to_send <= to_read) {
        if (on_the_way == 16) {
          break;
        }
        ++on_the_way;
      }
      detail::set_reg<"ic_data_cmd">(G, next_command());
    }
    if (to_send == 0) {
      detail::clear_bits<"ic_intr_mask">(G, tx_empty);
    }
  }

  static void receive() {
    while ((detail::get_reg<"ic_status">(G) & rx_not_empty) != 0) {
      auto const in = static_cast<std::byte>(detail::get_reg<"ic_data_cmd">(G));
      --on_the_way;
      if (not pending_rx.empty()) {
        pending_rx.front() = in;
        pending_rx         = pending_rx.subspan(1);
      }
    }
  }

  static void end(result<> r) {
    detail::set_reg<"ic_intr_mask">(G, 0U);
    detail::finish<trigger>(r);
  }
};

/// What an I2C target does with the controller's transfers, in the bus
/// interrupt: `received(bytes)` once a write ends (STOP or a repeated START);
/// `requested()` gives each byte the controller reads.
/// @tparam H the handler type.
template <typename H>
concept i2c_target_handler = requires(std::span<std::uint8_t const> rx) {
  { H::received(rx) } -> std::same_as<void>;
  { H::requested() } -> std::same_as<std::uint8_t>;
};

/// The chip as an I2C target: answers at its own address, and holds SCL low
/// until the Handler has given a byte or taken those received. Pins as for the
/// controller. A cib component: list it, and its irq in hal::interrupts.
/// shortcut: one 7-bit address, no general call, and writes up to N bytes (the
/// rest is dropped).
/// @tparam G the instance.
/// @tparam Address its 7-bit address.
/// @tparam Handler a hal::i2c_target_handler.
/// @tparam N the longest write kept.
template <auto               G,
          std::uint8_t       Address,
          i2c_target_handler Handler,
          std::size_t        N = 32>
struct i2c_target {
  static_assert(Address >= 0x08 and Address <= 0x77,
                "hal: not a 7-bit target address");

  /// Out of reset, target mode, the address, the interrupts.
  static void init() {
    restart<G>();
    size = 0;
    detail::set_reg<"ic_enable">(G, 0U);
    // RX_FIFO_FULL_HLD_CTRL (stretch when full), STOP_DET_IFADDRESSED, SPEED
    // fast; MASTER_MODE and SLAVE_DISABLE 0.
    detail::set_reg<"ic_con">(G, 1U << 9U | 1U << 7U | 2U << 1U);
    detail::set_reg<"ic_sar">(G, Address);
    detail::set_reg<"ic_rx_tl">(G, 0U);
    // SDA changes 300 ns after SCL falls, as the controller's.
    detail::set_reg<"ic_sda_hold">(G, clocks::sys_hz / 1000 * 3 / 10000 + 1);
    detail::set_reg<"ic_intr_mask">(G, rx_full | read_request | tx_abort |
                                         stopped);
    detail::set_reg<"ic_enable">(G, 1U);
  }

  /// The interrupt: received bytes in, an answer out, and what a STOP ends.
  static void on_irq() {
    auto const status = detail::get_reg<"ic_intr_stat">(G);
    if ((status & stopped) != 0) {
      static_cast<void>(detail::get_reg<"ic_clr_stop_det">(G));
    }
    while ((detail::get_reg<"ic_status">(G) & 1U << 3U) != 0) { // RFNE
      auto const in = detail::get_reg<"ic_data_cmd">(G);
      if ((in & 1U << 11U) != 0) { // FIRST_DATA_BYTE: of another write
        deliver();
      }
      if (size < N) {
        bytes[size++] = static_cast<std::uint8_t>(in);
      }
    }
    if ((status & tx_abort) != 0) {
      // An answer the controller did not take: flushed.
      static_cast<void>(detail::get_reg<"ic_clr_tx_abrt">(G));
    }
    if ((status & read_request) != 0) {
      deliver(); // a write before a repeated START
      static_cast<void>(detail::get_reg<"ic_clr_rd_req">(G));
      detail::set_reg<"ic_data_cmd">(G, Handler::requested());
    } else if ((status & stopped) != 0 and
               (detail::get_reg<"ic_status">(G) & 1U << 6U) == 0) {
      // SLV_ACTIVITY 0. Else the next transfer has begun, and some of its bytes
      // may be here: it ends this one.
      deliver();
    }
  }

  static constexpr auto name =
    decltype(G)::name; ///< The instance name, e.g. "i2c0".

  /// The interrupt's flow. Unlogged: a named flow logs start, steps and end on
  /// every run.
  struct irq_flow :
    flow::service<stdx::ct_string{"hal_"} + name, flow::log_policies::none> {};

  /// The I2C interrupt, for hal::interrupts.
  using irq = interrupt::irq<name,
                             device_irq<name + stdx::ct_string{"_irq"}>,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             irq_flow>;

  /// irq_flow's step.
  static constexpr auto irq_step =
    flow::action<stdx::ct_string{"hal_"} + name + stdx::ct_string{"_target"}>(
      [] {
        detail::on_irq_of<i2c_target>();
      });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));

private:
  // IC_INTR_STAT, IC_INTR_MASK
  static constexpr std::uint32_t rx_full = 1U << 2U, read_request = 1U << 5U,
                                 tx_abort = 1U << 6U, stopped = 1U << 9U;

  static inline std::array<std::uint8_t, N> bytes{};
  static inline std::size_t                 size{};

  static void deliver() {
    if (size != 0) {
      Handler::received(std::span{bytes}.first(size));
      size = 0;
    }
  }
};

/// @}
} // namespace erworks::hal
