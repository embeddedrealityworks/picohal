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
#include <hal/i2c.hpp>
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/finish_on.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>
#include <stdx/ct_string.hpp>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup i2c
/// @{

/// An I2C controller: a hal::i2c_driver.
/// @tparam G the instance (`mcu::i2c0`...).
/// @tparam C the fastest bus speed allowed.
template <auto G, i2c_config C = i2c_config{}>
struct i2c_controller : i2c {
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
    receive();
    if ((status & stopped) != 0) {
      end(outcome);
    } else {
      send();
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
  constexpr static auto config =
    cib::config(cib::exports<irq_flow>, cib::extend<irq_flow>(*irq_step));

private:
  static inline std::span<std::byte const> pending_tx{};
  static inline std::span<std::byte>       pending_rx{};
  static inline std::size_t to_send{};    ///< Commands: a byte out or in each.
  static inline std::size_t to_read{};    ///< Those that read; they come last.
  static inline std::size_t on_the_way{}; ///< Asked for, not received yet.
  static inline bool        first_read{};
  static inline result<>    outcome{};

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
    send();
    detail::set_reg<"ic_intr_mask">(G, rx_full | tx_abort | stopped |
                                         (to_send != 0 ? tx_empty : 0U));
  }

  /// Commands while they fit; reads only as many as the receive FIFO holds.
  static void send() {
    if (to_send == 0) {
      return;
    }
    while (to_send != 0 and
           (detail::get_reg<"ic_status">(G) & tx_not_full) != 0) {
      std::uint32_t command = to_send == 1 ? 1U << 9U : 0U; // STOP
      if (to_send > to_read) {
        command    |= std::to_integer<std::uint32_t>(pending_tx.front());
        pending_tx  = pending_tx.subspan(1);
      } else {
        if (on_the_way == 16) {
          break;
        }
        ++on_the_way;
        --to_read;
        command    |= 1U << 8U | (first_read ? 1U << 10U : 0U); // CMD, RESTART
        first_read  = false;
      }
      --to_send;
      detail::set_reg<"ic_data_cmd">(G, command);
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

/// @}
} // namespace erworks::hal
