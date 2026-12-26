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
/// Channels 0 to 3 are GPIO26 to 29 (on a 48-pin RP2350B 0 to 7, GPIO40 to 47).
#include <hal/adc.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/resets.hpp>
#include <hal/sender.hpp>

#include <pico/mcu.hpp>

#include <cstdint>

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
