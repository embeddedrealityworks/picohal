#pragma once

/// @defgroup rtc RTC
/// Pico implementation of <hal/rtc.hpp>, picked by the instance: RP2040's
/// calendar (`mcu::rtc`) or RP2350's always-on millisecond timer
/// (`mcu::powman`), both from the crystal. A cib component: list it, and its
/// irq in hal::interrupts, for the alarm.
///
/// @code
/// using rtc = hal::rtc<mcu::rtc>;                    // RP2350: mcu::powman
/// if (rtc::init(10 * ms) and rtc::now().year == 2000) {
///   rtc::set({.year = 2026, .month = 12, .day = 7, .hour = 12}, 10 * ms);
/// }
/// rtc::alarm({...}, 10 * ms);      // then alarm_fired(), or extend alarm_flow
/// @endcode
///
/// It counts from 2000-01-01 until it is set. RP2350 keeps the time through a
/// reset by the watchdog or software; RP2040 starts over at every reset. The
/// chips have no battery input. The backup registers, RP2040's watchdog
/// scratch registers 0 to 3 and RP2350's POWMAN ones, survive such resets on
/// both.
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/resets.hpp>
#include <hal/rtc.hpp>

#include <pico/mcu.hpp>

#include <cib/cib.hpp>
#include <flow/flow.hpp>

#include <chrono>
#include <cstdint>
#include <utility>

namespace erworks::hal {
/// @addtogroup rtc
/// @{

namespace detail {
  constexpr auto day_of(date_time const &d) -> std::chrono::year_month_day {
    return std::chrono::year{d.year} / d.month / d.day;
  }

  /// RP2040 counts years to 4095.
  constexpr auto valid(date_time const &d) -> bool {
    return d.year >= 2000 and d.year <= 4095 and day_of(d).ok() and
           d.hour < 24 and d.minute < 60 and d.second < 60;
  }

  inline constexpr std::chrono::sys_days rtc_epoch{std::chrono::year{2000} / 1 /
                                                   1};

  constexpr auto seconds_from(date_time const &d) -> std::uint64_t {
    auto const days = (std::chrono::sys_days{day_of(d)} - rtc_epoch).count();
    return static_cast<std::uint64_t>(days) * 86400 + d.hour * 3600U +
           d.minute * 60U + d.second;
  }

  constexpr auto date_from(std::uint64_t seconds) -> date_time {
    std::chrono::year_month_day const day{
      rtc_epoch + std::chrono::days{static_cast<int>(seconds / 86400)}};
    auto const s = static_cast<std::uint32_t>(seconds % 86400);
    return {static_cast<std::uint16_t>(static_cast<int>(day.year())),
            static_cast<std::uint8_t>(static_cast<unsigned>(day.month())),
            static_cast<std::uint8_t>(static_cast<unsigned>(day.day())),
            static_cast<std::uint8_t>(s / 3600),
            static_cast<std::uint8_t>(s / 60 % 60),
            static_cast<std::uint8_t>(s % 60)};
  }

  /// RP2040's calendar.
  template <auto G>
  struct rtc_calendar {
    static constexpr auto     irq_name = stdx::ct_string{"rtc_irq"};
    static constexpr auto     scratch  = mcu::watchdog;
    static constexpr unsigned backups  = 4; ///< The boot ROM uses the others.

    /// The crystal / 250: whole kHz, and below the RTC's 65536 Hz.
    static constexpr std::uint32_t clk = clocks::xosc_hz / 250;

    static auto init() -> result<> {
      constexpr std::uint32_t enable = 1U << 11U;
      set_reg<"clk_rtc_ctrl">(mcu::clocks, 0U);
      set_reg<"clk_rtc_div">(mcu::clocks, 250U << 8U);
      set_reg<"clk_rtc_ctrl">(mcu::clocks, 3U << 5U); // AUXSRC: the crystal
      set_reg<"clk_rtc_ctrl">(mcu::clocks, 3U << 5U | enable);
      restart<G>();
      set_reg<"clkdiv_m1">(G, clk - 1);
      return set({});
    }

    static auto now() -> date_time {
      auto const time = get_reg<"rtc_0">(G); // holds RTC_1 still
      auto const date = get_reg<"rtc_1">(G);
      return {static_cast<std::uint16_t>(date >> 12U),
              static_cast<std::uint8_t>(date >> 8U & 0xFU),
              static_cast<std::uint8_t>(date & 0x1FU),
              static_cast<std::uint8_t>(time >> 16U & 0x1FU),
              static_cast<std::uint8_t>(time >> 8U & 0x3FU),
              static_cast<std::uint8_t>(time & 0x3FU)};
    }

    static auto set(date_time const &d) -> result<> {
      // The RTC takes every fourth year for a leap year.
      // shortcut: set at each set() only, right until the next century's end.
      std::uint32_t const leap =
        d.year % 4 == 0 and not std::chrono::year{d.year}.is_leap() ? 1U << 8U
                                                                    : 0U;
      set_reg<"ctrl">(G, leap);
      auto const off = poll([] {
        return (get_reg<"ctrl">(G) & active) == 0;
      });
      if (not off) {
        return off;
      }
      std::chrono::weekday const w{std::chrono::sys_days{day_of(d)}};
      set_reg<"setup_0">(G, date_bits(d));
      set_reg<"setup_1">(G, w.c_encoding() << 24U | time_bits(d));
      set_reg<"ctrl">(G, leap | 1U << 4U); // LOAD
      set_reg<"ctrl">(G, leap | 1U);       // RTC_ENABLE
      return poll([] {
        return (get_reg<"ctrl">(G) & active) != 0;
      });
    }

    static auto alarm(date_time const &d) -> result<> {
      alarm_off();
      auto const off = poll([] {
        return (get_reg<"irq_setup_0">(G) & 1U << 29U) == 0; // MATCH_ACTIVE
      });
      if (not off) {
        return off;
      }
      // YEAR_ENA, MONTH_ENA, DAY_ENA; HOUR_ENA, MIN_ENA, SEC_ENA
      set_reg<"irq_setup_0">(G, 0b111U << 24U | date_bits(d));
      set_reg<"irq_setup_1">(G, 0b111U << 28U | time_bits(d));
      set_reg<"inte">(G, 1U);
      set_bits<"irq_setup_0">(G, match);
      return {};
    }

    static void alarm_off() {
      clear_bits<"irq_setup_0">(G, match); // the interrupt goes with it
      set_reg<"inte">(G, 0U);
    }

  private:
    static constexpr std::uint32_t active = 1U << 1U;  ///< CTRL.RTC_ACTIVE
    static constexpr std::uint32_t match  = 1U << 28U; ///< MATCH_ENA

    static auto date_bits(date_time const &d) -> std::uint32_t {
      return std::uint32_t{d.year} << 12U | std::uint32_t{d.month} << 8U |
             d.day;
    }

    static auto time_bits(date_time const &d) -> std::uint32_t {
      return std::uint32_t{d.hour} << 16U | std::uint32_t{d.minute} << 8U |
             d.second;
    }
  };

  /// RP2350's always-on timer: milliseconds since 2000. Every write to its
  /// registers has the password in the upper half.
  template <auto G>
  struct rtc_powman {
    static constexpr auto     irq_name = stdx::ct_string{"powman_irq_timer"};
    static constexpr auto     scratch  = G;
    static constexpr unsigned backups  = 8;

    static auto init() -> result<> {
      if ((get_reg<"timer">(G) & (run | using_xosc)) == (run | using_xosc)) {
        return {}; // it ran on through the reset
      }
      clear_bits<"timer">(G, password | run);
      set_reg<"xosc_freq_khz_int">(G, password | clocks::xosc_hz / 1000);
      set_reg<"xosc_freq_khz_frac">(G, password);
      set_time(0);
      set_bits<"timer">(G, password | 1U << 9U); // USE_XOSC
      set_bits<"timer">(G, password | run);
      return poll([] {
        return (get_reg<"timer">(G) & using_xosc) != 0;
      });
    }

    static auto now() -> date_time {
      auto high = get_reg<"read_time_upper">(G);
      while (true) {
        auto const low   = get_reg<"read_time_lower">(G);
        auto const again = get_reg<"read_time_upper">(G);
        if (again == high) {
          return date_from((std::uint64_t{high} << 32U | low) / 1000);
        }
        high = again;
      }
    }

    static auto set(date_time const &d) -> result<> {
      clear_bits<"timer">(G, password | run);
      set_time(seconds_from(d) * 1000);
      set_bits<"timer">(G, password | run);
      return {};
    }

    static auto alarm(date_time const &d) -> result<> {
      alarm_off();
      auto const ms = seconds_from(d) * 1000;
      set_reg<"alarm_time_15to0">(G, password | part(ms, 0));
      set_reg<"alarm_time_31to16">(G, password | part(ms, 16));
      set_reg<"alarm_time_47to32">(G, password | part(ms, 32));
      set_reg<"alarm_time_63to48">(G, password | part(ms, 48));
      set_bits<"inte">(G, password | timer_irq);
      set_bits<"timer">(G, password | alarm_on);
      return {};
    }

    static void alarm_off() {
      clear_bits<"inte">(G, password | timer_irq);
      clear_bits<"timer">(G, password | alarm_on);
      clear_bits<"timer">(G, password | 1U << 6U); // ALARM, the flag
    }

  private:
    static constexpr std::uint32_t password = 0x5AFEU << 16U;
    // TIMER, INTE
    static constexpr std::uint32_t run = 1U << 1U, alarm_on = 1U << 4U,
                                   using_xosc = 1U << 16U, timer_irq = 1U << 1U;

    static auto part(std::uint64_t ms, unsigned shift) -> std::uint32_t {
      return static_cast<std::uint32_t>(ms >> shift) & 0xFFFFU;
    }

    static void set_time(std::uint64_t ms) {
      set_reg<"set_time_15to0">(G, password | part(ms, 0));
      set_reg<"set_time_31to16">(G, password | part(ms, 16));
      set_reg<"set_time_47to32">(G, password | part(ms, 32));
      set_reg<"set_time_63to48">(G, password | part(ms, 48));
    }
  };

  template <auto G>
  auto select_rtc() {
    if constexpr (has_reg<"clkdiv_m1", decltype(G)>) {
      return rtc_calendar<G>{};
    } else {
      static_assert(has_reg<"read_time_lower", decltype(G)>,
                    "hal: not a real-time clock");
      return rtc_powman<G>{};
    }
  }
} // namespace detail

/// The real-time clock: a hal::real_time_clock.
/// @tparam G the instance (`mcu::rtc`, on RP2350 `mcu::powman`).
template <auto G>
struct rtc {
  /// @cond INTERNAL
  using impl = decltype(detail::select_rtc<G>());
  /// @endcond

  /// Starts it at 2000-01-01, or leaves it when it still runs (RP2350).
  /// @return nothing, or Error::timeout when it does not start.
  static auto init(milliseconds /*timeout*/) -> result<> {
    return impl::init();
  }

  /// The time.
  static auto now() -> date_time {
    return impl::now();
  }

  /// Sets the time.
  /// @return nothing, Error::denied for no date from 2000 to 4095, or
  /// Error::timeout.
  static auto set(date_time const &d, milliseconds /*timeout*/) -> result<> {
    if (not detail::valid(d)) {
      return std::unexpected(Error::denied);
    }
    return impl::set(d);
  }

  /// One alarm, once, at d.
  /// @return as set().
  static auto alarm(date_time const &d, milliseconds /*timeout*/) -> result<> {
    if (not detail::valid(d)) {
      return std::unexpected(Error::denied);
    }
    fired = false;
    return impl::alarm(d);
  }

  /// Whether the alarm went off since the last call; needs the irq listed.
  static auto alarm_fired() -> bool {
    bool const f = fired;
    if (f) {
      fired = false;
    }
    return f;
  }

  static constexpr unsigned backups = impl::backups; ///< Backup registers.

  /// Backup register i; 0 past the last.
  static auto backup(unsigned i) -> std::uint32_t {
    std::uint32_t v = 0;
    with(i, [&]<unsigned I>() {
      v = detail::get_reg<detail::indexed<"scratch", I>>(impl::scratch);
    });
    return v;
  }

  /// Sets backup register i.
  static void backup(unsigned i, std::uint32_t v) {
    with(i, [&]<unsigned I>() {
      detail::set_reg<detail::indexed<"scratch", I>>(impl::scratch, v);
    });
  }

  /// The alarm's interrupt: once, then the alarm is off.
  static void on_irq() {
    impl::alarm_off();
    fired = true;
  }

  /// The alarm's flow: extend it to be called, in the interrupt.
  struct alarm_flow :
    flow::service<"hal_rtc_alarm", flow::log_policies::none> {};

  /// The alarm's interrupt, for hal::interrupts.
  using irq = interrupt::irq<"rtc_alarm",
                             device_irq<impl::irq_name>,
                             nvic::middle,
                             interrupt::no_field_t,
                             interrupt::policies<>,
                             alarm_flow>;

  /// alarm_flow's step.
  static constexpr auto irq_step = flow::action<"hal_rtc_alarm_step">([] {
    detail::on_irq_of<rtc>();
  });

  /// Its cib configuration: the flow and its step.
  constexpr static auto config =
    cib::config(cib::exports<alarm_flow>, cib::extend<alarm_flow>(*irq_step));

private:
  static inline bool volatile fired{};

  static void with(unsigned i, auto f) {
    [&]<unsigned... I>(std::integer_sequence<unsigned, I...>) {
      static_cast<void>(
        ((i == I ? (f.template operator()<I>(), true) : false) or ...));
    }(std::make_integer_sequence<unsigned, backups>{});
  }
};

/// @}
} // namespace erworks::hal
