# picohal

Raspberry Pi RP2040 and RP2350 implementation of the portable `hal` interfaces:
`<hal/platform/...>` headers, register definitions (`chips/`), and the runtime:
startup code (`src/`), the linker script and what the boot ROM needs. RP2350
runs on its Arm cores, in the Secure state.

Applications run through `cib::top` with the `hal::system` component
(`<hal/platform/system.hpp>`), which applies the clock tree in
`cib::EarlyRuntimeInit`, and `hal::interrupts<Irqs...>`
(`<hal/platform/interrupt.hpp>`), which generates the vector table from cib's
`interrupt::manager` and enables the listed IRQs; every image lists it, with no
IRQs if it needs none. See `examples/empty.cpp`, and `examples/blinky.cpp` for
an LED and a UART.

`hal::clock` (`<hal/platform/time.hpp>`) adds SysTick at 1 kHz (its IRQ is
`hal::clock::irq`), `delay()` and `deadline()`, and the timers behind
`hal::delay` and `hal::timeout_after`, which run in PendSV: list
`hal::clock::timer_irq` too, or they never fire.

## Drivers

The buses implement hal's sender interfaces and run on their interrupts. Each
is a cib component: list it, and its `irq` in `hal::interrupts`; an operation
whose interrupt is not listed never completes. The application sets the pins and
calls `init()`.

| Type | hal interface | Notes |
|---|---|---|
| `hal::pin<N>` (`gpio.hpp`) | `gpio_input_driver`, `gpio_output_driver` | `output()`, `input()`, `alternate(hal::Function::uart)`, `analog()` |
| `hal::pin_irq<Pin, Edge>` (`exti.hpp`) | `pin_interrupt` | polled, or calls `hal::gpio_changed` |
| `hal::uart<G, C, TxDma>` (`uart.hpp`) | `serial_driver` | needs `hal::clock`; received bytes go to `hal::serial_received`; writes by DMA with a `hal::dma` channel |
| `hal::pio_uart<G, C>` (`pio_uart.hpp`) | `serial_driver` | more UARTs, on any two pins: two state machines and 13 instructions of a PIO; 1200 baud to `clk_sys` / 8; `init()` says if there was room |
| `hal::spi_controller<G, C, TxDma>` (`spi.hpp`) | `spi_driver` | most significant bit first only; writes by DMA with a `hal::dma` channel |
| `hal::spi_target<G, Handler, RxDma, Mode>` (`spi.hpp`) | | needs a DMA channel; chip select may stay low between bytes in modes 1 and 3 only |
| `hal::i2c_controller<G, C, CommandDma, ReadDma>` (`i2c.hpp`) | `i2c_driver` | up to 1 MHz; `probe()` reads a byte; more than 16 bytes by DMA with two channels |
| `hal::i2c_target<G, Address, Handler, N>` (`i2c.hpp`) | | one 7-bit address |
| `hal::dma<G, N>` (`dma.hpp`) | | `copy()`, or a driver's parameter |
| `hal::usb<G>` (`usb.hpp`) | `usb_controller` | full-speed device, polled; run the middleware `usb` stack on it |
| `hal::rtc<G>` (`rtc.hpp`) | `real_time_clock` | `mcu::rtc` on RP2040, starts over at every reset; `mcu::powman` on RP2350 |
| `hal::usb_host<G>` (`usb_host.hpp`) | `usb_host_controller` | one low- or full-speed device, no hub; the calls wait |
| `hal::dvi<G, Timing, Data, Control>` (`hstx.hpp`) | `framebuffer_display` | RP2350 only; DVI from a frame buffer of half the size, by two DMA channels; 640x480 needs `pico_sys_hz = 126000000` |
| `hal::adc_scan<G, C, Handler, Dma>` (`adc.hpp`) | `adc_stream` | continuous conversions, 733 to 500000 a second |
| `hal::adc<G, C>`, `hal::internal_sensors<Adc>` (`adc.hpp`) | `adc_device`, `temperature_sensor` | 12 bits |
| `hal::capture<G, Sm, Pin>` (`timer.hpp`) | `pulse_capture` | a PIO state machine measures the next period and high time; 12 instructions |
| `hal::pwm<Slice, C>`, `hal::periodic<G, Rate>` (`timer.hpp`) | `pwm_output`, `periodic_timer` | `hal::pwm_slice(pin)`, `hal::pwm_channel(pin)` |
| `hal::iwdg<G, C>`, `hal::reset_cause()` (`watchdog.hpp`) | `watchdog` | up to 8.3 s (RP2040) or 16.7 s |
| `hal::flash<>` (`flash.hpp`) | `flash_memory` | interrupts are off during an erase or a program |
| `hal::rng<G>` (`rng.hpp`) | `random_source` | `mcu::trng` on RP2350; `mcu::rosc` on RP2040, not for keys |
| `hal::core1<StackBytes>`, `hal::core_fifo`, `hal::spinlocks` (`multicore.hpp`) | `hardware_semaphore` (`spinlocks`) | see below |
| `hal::chip` (`chip.hpp`) | `chip_info` | unique id, reset, the USB boot drive |

There is no timeout in the bus drivers: compose one with `hal::timeout_after`; a
stopped operation leaves the buffers alone.

PIO drivers on one PIO share its 32 instructions: `init()` puts each program where
there is room, and equal ones in once (`hal::pio<G>::load()`, for drivers of your
own). Give each state machine to one driver.

Not there yet: HSTX for anything but DVI, USB hubs, and DMA for received
UART bytes.

## The second core

Core 1 stays in the boot ROM until `hal::core1<>::start(entry)`. List that
component and its `irq` in `hal::interrupts`: with it core 0 parks core 1 in RAM
while it erases or programs the flash. Critical sections and atomics hold between
the cores; words go through `hal::core_fifo`.

The drivers, their interrupts and the async timers run on core 0. Core 1 hands
work to it, and may use `hal::clock::now()` and `delay()` and the pins itself.

## Chip, board and clocks

They come from the cross file's `[properties]`:

| Property | Default | |
|---|---|---|
| `pico_mcu` | | `'RP2040'` or `'RP2350'` |
| `pico_flash_kb` | | size of the flash chip |
| `pico_gpios` | 30 | 48 for the RP2350B |
| `pico_xosc_hz` | 12000000 | the crystal: 5 to 15 whole MHz |
| `pico_sys_hz` | 125000000, RP2350 150000000 | the cores, UART and SPI; the PLL settings are found at compile time |
| `pico_stack_size` | 2048 | checked by the linker |

`boards/` has the Pico and the Pico 2; they go after a toolchain file:

```bash
export CC_FOR_BUILD=clang CXX_FOR_BUILD=clang++   # the host tests' compiler
meson subprojects download hal
meson setup build --cross-file subprojects/hal/cross/toolchain-embedded-docker.ini \
                  --cross-file boards/pico2.ini
meson compile -C build
meson test -C build
```

## Loading an image

Each example is built as `.elf`, `.bin` and `.uf2`. Hold BOOTSEL while plugging
the board in and copy the `.uf2` to the drive that appears, or load the `.elf`
with a debug probe or `picotool`.

`scripts/uf2.py` makes the `.uf2` from the `.bin`. RP2040 images start with the
second stage bootloader (`src/boot2.S`, for flash chips like the Pico's
W25Q16JV: quad reads at a quarter of the core clock); `scripts/boot2.py` adds the
checksum. RP2350 images have the block the boot ROM looks for
(`src/image_def.cpp`) after the vector table.

## Registers

`chips/<chip>/include/pico/` has a Groov group per peripheral, generated from the
Pico SDK's SVD files:

```bash
python3 scripts/svd2groov.py -o chips \
  pico-sdk/src/rp2040/hardware_regs/RP2040.svd \
  pico-sdk/src/rp2350/hardware_regs/RP2350.svd
```

`<pico/mcu.hpp>` names the configured chip's instances `mcu::uart0`,
`mcu::sio`..., with the SVD's register and field names in lower case. An
instance costs nothing until code uses it:

```cpp
using namespace groov::literals;
groov::sync_write(mcu::watchdog("scratch0.scratch0"_f = 42U));
```

## Tests

`meson test` runs the drivers of the configured chip on mock registers
(`tests/host/`, with the native compiler) and the scripts' self-checks.

## License

MIT, but for what comes from the Raspberry Pi Pico SDK (`LICENSE.pico-sdk`).
