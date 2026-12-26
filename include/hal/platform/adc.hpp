#pragma once

/// @defgroup adc ADC
/// Pico implementation of <hal/adc.hpp>: one conversion at a time, about 2 us.
/// The application sets the pins (analog()) and calls init() in its RuntimeInit
/// step.
/// @code
/// using adc = hal::adc<mcu::adc>;
/// hal::pin<26>{}.analog();
/// adc::init();
/// auto v = adc{}.read_millivolts(0, 1 * ms); // GPIO26
/// auto t = hal::internal_sensors<adc>::temperature();
/// @endcode
/// adc_scan converts all the time instead, by DMA.
///
/// Channels 0 to 3 are GPIO26 to 29 (on a 48-pin RP2350B 0 to 7, GPIO40 to 47).
#include <hal/adc.hpp>
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/resets.hpp>
#include <hal/sender.hpp>
#include <hal/stream.hpp>

#include <pico/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup adc
/// @{

/// ADC settings.
struct adc_config {
  millivolts vref =
    3300 * mp_units::si::milli<mp_units::si::volt>; ///< ADC_VREF, the
                                                    ///< full-scale voltage.
};

/// The ADC: a hal::adc_device.
/// @tparam G the instance (`mcu::adc`).
/// @tparam C its configuration.
template <auto G, adc_config C = adc_config{}>
struct adc : adc_base {
  static constexpr unsigned   bits       = 12;     ///< Resolution.
  static constexpr millivolts full_scale = C.vref; ///< Code 2^bits.
  /// The temperature sensor's channel, after the pins'.
  static constexpr unsigned   temperature_channel =
    mcu::config::pins > 30 ? 8 : 4;

  /// Out of reset, power on, the temperature sensor too.
  /// @return nothing, or Error::timeout without its 48 MHz clock.
  static auto init() -> result<> {
    restart<G>();
    detail::set_reg<"cs">(G, on);
    return ready();
  }

  /// One conversion.
  /// @param channel 0 to temperature_channel.
  /// @return the code, Error::denied for a channel it does not have,
  /// Error::bus when the converter did not settle, or Error::timeout.
  static auto convert(unsigned channel, milliseconds /*timeout*/)
    -> result<std::uint16_t> {
    if (channel > temperature_channel) {
      return std::unexpected(Error::denied);
    }
    detail::set_reg<"cs">(G, on | channel << 12U | 1U << 2U); // START_ONCE
    return ready().and_then([] -> result<std::uint16_t> {
      if (detail::get<"cs", "err">(G) != 0) {
        return std::unexpected(Error::bus);
      }
      return static_cast<std::uint16_t>(detail::get_reg<"result">(G));
    });
  }

private:
  static constexpr std::uint32_t on = 1U << 1U | 1U; // TS_EN, EN

  static auto ready() -> result<> {
    return detail::poll([] {
      return detail::get<"cs", "ready">(G) != 0;
    });
  }
};

/// Continuous scans into two half buffers, a hal::adc_stream and a cib
/// component: list its irq in hal::interrupts. Handler::consume() has each
/// finished half, in the interrupt, while the other one fills.
/// @code
/// struct pots {
///   static void consume(std::span<hal::frame<std::uint16_t, 2> const>);
/// };
/// using scan =
///   hal::adc_scan<mcu::adc,
///                 {.channels = 2, .rate = 1000 * Hz, .order = {0, 1}},
///                 pots, hal::dma<mcu::dma, 4>>;
/// @endcode
/// The converter goes through the channels at an even pace, in ascending
/// order, at 733 to 500000 conversions a second (rate times channels). It is
/// busy: no hal::adc or temperature until stop(). When interrupts are off for
/// longer than its FIFO lasts (4 conversions on RP2040, 8 on RP2350) scans are
/// lost, but never mixed up: it starts over at the first channel.
/// @tparam G the instance (`mcu::adc`).
/// @tparam C channels, order, rate, scans per half.
/// @tparam Handler a stream_sink of its frame_type.
/// @tparam Dma a hal::dma channel.
template <auto G, adc_scan_config C, typename Handler, typename Dma>
struct adc_scan {
  static constexpr adc_scan_config settings = C; ///< The scan settings.
  using frame_type =
    frame<std::uint16_t, C.channels>; ///< One scan's codes, in order.

  static_assert(C.channels >= 1 and
                  C.channels <= adc<G>::temperature_channel + 1,
                "hal: ADC scan of more channels than there are");
  static_assert(
    [] {
      for (unsigned i = 0; i < C.channels; ++i) {
        if (C.order[i] > adc<G>::temperature_channel or
            (i != 0 and C.order[i] <= C.order[i - 1])) {
          return false;
        }
      }
      return true;
    }(),
    "hal: this ADC scans in ascending order: sort adc_scan_config::order");
  static_assert(
    stream_sink<Handler, frame_type>,
    "hal: Handler needs static void consume(std::span<frame_type const>)");
  static_assert(C.frames >= 1, "hal: ADC scan without frames");

  static constexpr std::uint32_t items =
    std::uint32_t{C.channels} * C.frames; ///< Conversions in a half.

  /// Cycles of the 48 MHz clk_adc for a conversion, in 256ths.
  static constexpr std::uint64_t pace =
    std::uint64_t{clocks::usb_hz} * 256 /
    std::max<std::uint64_t>(1, std::uint64_t{hz<C.rate>} * C.channels);
  static_assert(pace >= 96U * 256U,
                "hal: ADC scan above 500000 conversions a second");
  static_assert(pace <= 65536U * 256U,
                "hal: ADC scan below 733 conversions a second: use hal::adc "
                "from a timer");

  /// The converter, its pace, the DMA; from the first channel.
  static void start() {
    static_cast<void>(adc<G>::init());
    Dma::init();
    detail::set_reg<"div">(G, static_cast<std::uint32_t>(pace - 256));
    half = 0;
    go();
  }

  /// Stops at once; the half that was filling is dropped.
  static void stop() {
    detail::clear_bits<"cs">(G, start_many);
    static_cast<void>(detail::poll([] {
      return detail::get<"cs", "ready">(G) != 0;
    }));
    Dma::stop();
    detail::set_reg<"fcs">(G, 0U);
  }

  /// Whether it converts.
  static auto running() -> bool {
    return (detail::get_reg<"cs">(G) & start_many) != 0;
  }

  /// The DMA's interrupt: the next half first, before the FIFO is full.
  static void on_dma_irq() {
    auto const r = Dma::finished();
    if (not r) {
      return;
    }
    auto const done = half;
    half            = 1 - half;
    fill();
    if (detail::get<"fcs", "over">(G) != 0) { // conversions lost: in step again
      stop();
      go();
    }
    if (*r) {
      Handler::consume(
        std::span<frame_type const>{buffer}.subspan(done * C.frames, C.frames));
    }
  }

  static constexpr auto name =
    decltype(G)::name + stdx::ct_string{"_scan"}; ///< "adc_scan".

  /// The DMA channel's interrupt, for hal::interrupts.
  using irq = typename detail::dma_interrupt<adc_scan, name>::irq;

  /// Its cib configuration.
  constexpr static auto config = [] {
    return detail::dma_interrupt<adc_scan, name>::config;
  }();

private:
  static inline std::array<frame_type, 2 * std::size_t{C.frames}> buffer{};
  static_assert(sizeof(buffer) == 4 * items);
  static inline std::size_t half{}; ///< The one that fills.

  static constexpr std::uint32_t start_many = 1U << 3U;

  static void go() {
    // Empties the FIFO first. THRESH 1, OVER cleared, DREQ_EN, EN.
    while (detail::get<"fcs", "empty">(G) == 0) {
      static_cast<void>(detail::get_reg<"fifo">(G));
    }
    detail::set_reg<"fcs">(G, 1U << 24U | 1U << 11U | 1U << 3U | 1U);
    fill();
    std::uint32_t mask = 0;
    for (unsigned i = 0; i < C.channels; ++i) {
      mask |= 1U << C.order[i];
    }
    // RROBIN, from AINSEL; START_MANY, TS_EN, EN.
    detail::set_reg<"cs">(G, (C.channels > 1 ? mask << 16U : 0U) |
                               std::uint32_t{C.order[0]} << 12U | start_many |
                               0b11U);
  }

  static void fill() {
    Dma::template start<2>(clocks::rp2040 ? 36 : 48,
                           detail::dma_memory(buffer.data() + half * C.frames),
                           {detail::reg_address<"fifo">(G), false}, items);
  }
};

/// The chip's temperature: a hal::temperature_sensor. The sensor is not
/// calibrated: expect several degrees off, more when ADC_VREF is.
/// @tparam Adc an initialised hal::adc.
template <typename Adc>
struct internal_sensors {
  /// The die temperature.
  /// @return a sender of millicelsius; fails with the ADC's error.
  static auto temperature() -> async::sender auto {
    return result_of([] {
      return Adc::convert(Adc::temperature_channel, milliseconds{})
        .transform([](std::uint16_t code) -> millicelsius {
          return mp_units::delta<
            mp_units::si::milli<mp_units::si::degree_Celsius>>(
            millicelsius_from(code));
        });
    });
  }

  /// 27 degrees at 0.706 V, 1.721 mV less for each degree more.
  static constexpr auto millicelsius_from(std::uint16_t code) -> std::int32_t {
    auto const uv =
      static_cast<std::int32_t>((std::uint64_t{code} * 1000U *
                                 Adc::full_scale.numerical_value_in(
                                   mp_units::si::milli<mp_units::si::volt>)) >>
                                Adc::bits);
    return 27000 - static_cast<std::int32_t>((std::int64_t{uv} - 706'000) *
                                             1000 / 1721);
  }
};

/// @}
} // namespace erworks::hal
