// The Pico's LED (GPIO25, not on the W boards) twice a second, and a line on
// UART0 (GPIO0, 115200 baud) each time.
#include <hal/platform/gpio.hpp>
#include <hal/platform/interrupt.hpp>
#include <hal/platform/system.hpp>
#include <hal/platform/time.hpp>
#include <hal/platform/uart.hpp>

#include <async/let_error.hpp>
#include <async/repeat.hpp>
#include <async/sequence.hpp>
#include <async/start_detached.hpp>
#include <async/then.hpp>
#include <cib/top.hpp>

namespace {
namespace hal = erworks::hal;
using namespace hal::units;

using console = hal::uart<mcu::uart0>;
constexpr hal::pin<25> led{};
constexpr console      port{};

struct app {
  constexpr static auto setup = flow::action<"setup">([] {
    led.output();
    hal::pin<0>{}.alternate(hal::Function::uart);
    console::init();
  });

  constexpr static auto start = flow::action<"start">([] {
    static_cast<void>(port.write("blink\r\n") |
                      async::let_error([](hal::Error) {
                        return async::just();
                      }) |
                      async::then([] {
                        led.toggle();
                      }) |
                      async::seq(hal::delay(250 * ms)) | async::repeat() |
                      async::start_detached());
  });

  constexpr static auto config =
    cib::config(cib::extend<cib::RuntimeInit>(*setup >> *start));
};

struct blinky {
  constexpr static auto config = cib::components<
    hal::system,
    hal::clock,
    console,
    hal::interrupts<hal::clock::irq, hal::clock::timer_irq, console::irq>,
    app>;
};
} // namespace

auto main() -> int {
  cib::top<blinky>{}.main();
}
