// Uses every driver once, to check that they build and link for the chip, and
// that they satisfy hal's concepts. Not a program to run: it would write to the
// flash.
#include <hal/platform/adc.hpp>
#include <hal/platform/chip.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/exti.hpp>
#include <hal/platform/flash.hpp>
#include <hal/platform/gpio.hpp>
#include <hal/platform/i2c.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/multicore.hpp>
#include <hal/platform/rng.hpp>
#include <hal/platform/rtc.hpp>
#include <hal/platform/spi.hpp>
#include <hal/platform/system.hpp>
#include <hal/platform/time.hpp>
#include <hal/platform/timer.hpp>
#include <hal/platform/uart.hpp>
#include <hal/platform/usb.hpp>
#include <hal/platform/watchdog.hpp>

#include <async/just_result_of.hpp>
#include <async/let_error.hpp>
#include <async/start_detached.hpp>
#include <async/then.hpp>
#include <cib/top.hpp>

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <type_traits>
#include <utility>

namespace {
namespace hal = erworks::hal;
using namespace hal::units;

using uart   = hal::uart<mcu::uart0>;
using spi    = hal::spi_controller<mcu::spi0, {}, hal::dma<mcu::dma, 0>>;
using i2c    = hal::i2c_controller<mcu::i2c0>;
using adc    = hal::adc<mcu::adc>;
using sensor = hal::internal_sensors<adc>;
using pwm    = hal::pwm<hal::pwm_slice(25)>;
using dog    = hal::iwdg<mcu::watchdog>;
using usb    = hal::usb<mcu::usb>;
using copier = hal::dma<mcu::dma, 2>;
using second = hal::core1<1024>;

struct echo {
  static auto exchange(std::uint8_t in) -> std::uint8_t {
    return in;
  }

  static void received(std::span<std::uint8_t const> rx) {
    last = rx.back();
  }

  static auto requested() -> std::uint8_t {
    return last;
  }

  static inline std::uint8_t last{};
};

using spi_target =
  hal::spi_target<mcu::spi1, echo, hal::dma<mcu::dma, 1>, hal::SpiMode::mode1>;
using i2c_target = hal::i2c_target<mcu::i2c1, 0x42, echo>;

// Named differently on the two chips.
constexpr bool rp2040 = hal::clocks::rp2040;
constexpr std::
  conditional_t<rp2040, decltype(mcu::timer), decltype(mcu::timer0)>
    timer{};
constexpr std::conditional_t<rp2040, decltype(mcu::rosc), decltype(mcu::trng)>
  random{};
constexpr std::conditional_t<rp2040, decltype(mcu::rtc), decltype(mcu::powman)>
  calendar{};
using rtc  = hal::rtc<calendar>;
using tick = hal::periodic<timer, 100 * Hz>;
using rng  = hal::rng<random>;

constexpr hal::pin<15> button{};
constexpr hal::pin<17> chip_select{};
constexpr uart         port{};
constexpr spi          spi_bus{};
constexpr i2c          i2c_bus{};
using press = hal::pin_irq<button, hal::Edge::falling>;

static_assert(hal::serial_driver<uart>);
static_assert(hal::spi_driver<spi>);
static_assert(hal::i2c_driver<i2c>);
static_assert(hal::usb_controller<usb>);
static_assert(hal::real_time_clock<rtc>);
static_assert(hal::adc_device<adc>);
static_assert(hal::temperature_sensor<sensor>);
static_assert(hal::pwm_output<pwm>);
static_assert(hal::periodic_timer<tick>);
static_assert(hal::watchdog<dog>);
static_assert(hal::random_source<rng>);
static_assert(hal::pin_interrupt<press>);
static_assert(hal::flash_memory<hal::flash<>>);
static_assert(hal::chip_info<hal::chip>);
static_assert(hal::monotonic_clock<hal::clock>);
static_assert(hal::gpio_input_driver<decltype(button)>);
static_assert(hal::gpio_output_driver<decltype(button)>);

// Keeps every result alive, so nothing is optimised away.
bool volatile sink{};

// Starts s, once in the image; its outcome goes to sink.
void start(auto s) {
  sink = bool{std::move(s) | async::then([](auto const &...) {
                sink = true;
              }) |
              async::let_error([](hal::Error) {
                return async::just_result_of([] {
                  sink = false;
                });
              }) |
              async::start_detached()};
}

std::array<std::byte, 256> buffer{};

struct app {
  constexpr static auto run = flow::action<"probe">([] {
    sink = hal::reset_cause() == hal::ResetCause::iwdg;
    button.input(hal::Pull::up);
    press::enable();
    chip_select.output({.initial = hal::Level::high});
    hal::pin<26>{}.analog();

    uart::init();
    start(port.write("hi"));
    spi::init();
    start(hal::with_chip_select(chip_select, spi_bus.transfer(buffer, buffer)));
    i2c::init();
    start(i2c_bus.write_read(0x48, buffer, buffer));

    sink = adc::init().has_value();
    sink = adc{}.read_millivolts(0, 1 * ms).has_value();
    start(sensor::temperature());
    pwm::init();
    pwm::duty(hal::pwm_channel(25), 250);
    tick::start();
    sink = tick::wait(20 * ms).has_value();
    rng::init();
    sink = rng::next(10 * ms).has_value();

    start(spi_bus.write(buffer));
    copier::init();
    start(copier::copy(buffer, buffer));
    spi_target::init();
    i2c_target::init();

    sink = rtc::init(10 * ms).has_value();
    sink = rtc::set({.year = 2026}, 10 * ms).has_value();
    sink = rtc::alarm({.year = 2027}, 10 * ms).has_value();
    sink = rtc::now().year == 2026 and not rtc::alarm_fired();
    rtc::backup(0, rtc::backup(1));

    usb::init();
    usb::connect(true);
    usb::open(0x81, hal::usb_ep_type::bulk, 64);
    std::array<std::uint8_t, 64> packet{};
    sink = usb::poll().kind == hal::usb_event::none;
    sink = usb::write(0x81, packet);
    sink = usb::read(0, packet) != 0;
    usb::set_address(1);
    usb::stall(0, true);

    second::start([] {
      while (true) {
        if (auto const word = hal::core_fifo::try_receive()) {
          sink = hal::core_fifo::try_send(*word);
        }
      }
    });
    if (hal::spinlocks::try_lock(0)) {
      hal::spinlocks::unlock(0);
    }

    constexpr hal::flash<> flash{};
    start(flash.erase(hal::flash<>::size - 4096));
    start(flash.program(hal::flash<>::size - 4096, buffer));
    start(flash.read(0, buffer));

    second::stop();
    dog::start();
    dog::kick();
    sink = hal::chip::uid()[0] != 0;
    if (sink) {
      hal::chip::reset();
    }
    hal::chip::enter_bootloader();
  });

  constexpr static auto config =
    cib::config(cib::extend<cib::RuntimeInit>(*run),
                cib::extend<hal::core_message>([](std::uint32_t word) {
                  sink = word != 0;
                }),
                cib::extend<hal::gpio_changed<press::pin_t>>([] {
                  sink = true;
                }));
};

struct probe {
  constexpr static auto config =
    cib::components<hal::system,
                    hal::clock,
                    uart,
                    spi,
                    i2c,
                    press,
                    copier,
                    spi_target,
                    i2c_target,
                    rtc,
                    second,
                    hal::core_fifo,
                    hal::interrupts<hal::clock::irq,
                                    hal::clock::timer_irq,
                                    uart::irq,
                                    spi::irq,
                                    i2c::irq,
                                    press::irq,
                                    spi::dma_irq,
                                    copier::irq,
                                    spi_target::dma_irq,
                                    i2c_target::irq,
                                    rtc::irq,
                                    second::irq,
                                    hal::core_fifo::irq>,
                    app>;
};
} // namespace

auto main() -> int {
  cib::top<probe>{}.main();
}
