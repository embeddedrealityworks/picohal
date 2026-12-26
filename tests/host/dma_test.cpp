// DMA channels, the drivers that use them, and the I2C target.
#include <hal/platform/adc.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/i2c.hpp>
#include <hal/platform/spi.hpp>
#include <hal/platform/uart.hpp>

#include "chip.hpp"
#include "run.hpp"
#include "vectors.hpp"

#include <array>
#include <cstddef>
#include <deque>
#include <string>
#include <vector>

namespace {
using D        = decltype(mcu::dma);
using copier   = hal::dma<mcu::dma, 3>;
using spi_dma  = hal::dma<mcu::dma, 1>;
using spi_t    = hal::spi_controller<mcu::spi0, {}, spi_dma>;
using spi_rx_t = hal::dma<mcu::dma, 2>;
constexpr spi_t spi_bus{};

template <stdx::ct_string R, stdx::ct_string F>
auto field() -> std::uint32_t {
  return d::get<R, F>(mcu::dma);
}

// The channel is done.
void ends(unsigned n, bool error = false) {
  reg<mcu::dma, "ints0">() = 1U << n;
  if (error) {
    reg<mcu::dma, "ch3_ctrl_trig">() |= 1U << 31U;
  }
  mock::on_store[at<mcu::dma, "intr">] = [](std::uint32_t &v) {
    reg<mcu::dma, "ints0">() &= ~v;
  };
}

void instant_abort() {
  mock::on_store[at<mcu::dma, "chan_abort">] = [](std::uint32_t &v) {
    v = 0;
  };
}

std::uint32_t low(void const *p) {
  return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
}

struct echo {
  static auto exchange(std::uint8_t in) -> std::uint8_t {
    return static_cast<std::uint8_t>(in + 1);
  }
};

using target = hal::spi_target<mcu::spi1, echo, spi_rx_t, hal::SpiMode::mode3>;

using console = hal::uart<mcu::uart0, {}, hal::dma<mcu::dma, 4>>;
constexpr console port{};

using i2c_dma = hal::
  i2c_controller<mcu::i2c0, {}, hal::dma<mcu::dma, 5>, hal::dma<mcu::dma, 6>>;
constexpr i2c_dma i2c_bus{};

// What the DMA would move from its command block.
auto commands() -> std::uint32_t {
  return reg<mcu::dma, "ch5_trans_count">();
}

using pair = hal::frame<std::uint16_t, 2>;

struct pots {
  static void consume(std::span<pair const> half) {
    halves.push_back(low(half.data()));
    expect(half.size() == 3U);
  }

  static inline std::vector<std::uint32_t> halves;
};

using namespace hal::units;
using scan = hal::adc_scan<
  mcu::adc,
  {
    .channels = 2, .rate = 1000 * Hz, .order = {1, 3},
              .frames = 3
},
  pots,
  hal::dma<mcu::dma, 7>>;
static_assert(hal::adc_stream<scan>);

void adc_ready() {
  mock::on_load[at<mcu::adc, "cs">] = [](std::uint32_t &v) {
    v |= 1U << 8U;
  };
  mock::on_load[at<mcu::adc, "fcs">] = [](std::uint32_t &v) {
    v |= 1U << 8U; // EMPTY
  };
  mock::on_store[at<mcu::adc, "fcs">] = [](std::uint32_t &v) {
    v &= ~(1U << 11U); // OVER: write 1 to clear
  };
  instant_abort();
}

// --- I2C target

std::vector<std::string> told;
std::uint8_t             answer = 0x50;

struct handler {
  static void received(std::span<std::uint8_t const> rx) {
    told.emplace_back(rx.begin(), rx.end());
  }

  static auto requested() -> std::uint8_t {
    told.emplace_back("?");
    return answer++;
  }
};

using i2c_t = hal::i2c_target<mcu::i2c1, 0x42, handler, 4>;

constexpr std::uint32_t rx_full = 1U << 2U, read_request = 1U << 5U,
                        tx_abort = 1U << 6U, stopped = 1U << 9U,
                        first = 1U << 11U;

std::deque<std::uint32_t> fifo;
bool                      active = false; // SLV_ACTIVITY

void i2c_start() {
  power_on();
  told.clear();
  fifo.clear();
  active = false;
  i2c_t::init();
  mock::on_load[at<mcu::i2c1, "ic_status">] = [](std::uint32_t &v) {
    v = (fifo.empty() ? 0U : 1U << 3U) | (active ? 1U << 6U : 0U);
  };
  mock::on_load[at<mcu::i2c1, "ic_data_cmd">] = [](std::uint32_t &v) {
    v = fifo.front();
    fifo.pop_front();
  };
}

void i2c_irq(std::uint32_t status) {
  reg<mcu::i2c1, "ic_intr_stat">() = status;
  i2c_t::on_irq();
}

using strings = std::vector<std::string>;
} // namespace

auto main() -> int {
  "copy: words when it can, bytes when not"_test = [] {
    power_on();
    copier::init();
    alignas(4) std::array<std::byte, 16> a{}, b{};
    outcome                              out;
    start(copier::copy(a, b), out);
    expect(field<"ch3_ctrl_trig", "data_size">() == 2U);
    expect(field<"ch3_ctrl_trig", "incr_read">() == 1U);
    expect(field<"ch3_ctrl_trig", "incr_write">() == 1U);
    expect(field<"ch3_ctrl_trig", "chain_to">() == 3U);
    expect(field<"ch3_ctrl_trig", "treq_sel">() == 63U);
    expect(reg<mcu::dma, "ch3_trans_count">() == 4U);
    expect(reg<mcu::dma, "ch3_read_addr">() == low(b.data()));
    expect(reg<mcu::dma, "ch3_write_addr">() == low(a.data()));
    expect(reg<mcu::dma, "inte0">() == 1U << 3U);

    ends(4); // another channel
    copier::on_dma_irq();
    expect(out.pending());
    ends(3);
    copier::on_dma_irq();
    expect(out.ok() and reg<mcu::dma, "ints0">() == 0U);

    outcome odd;
    start(copier::copy(a, std::span{b}.first(5)), odd);
    expect(field<"ch3_ctrl_trig", "data_size">() == 0U);
    expect(reg<mcu::dma, "ch3_trans_count">() == 5U);
    ends(3, true);
    copier::on_dma_irq();
    expect(odd.error == hal::Error::bus);
  };

  "copy: too much, nothing, stopped"_test = [] {
    power_on();
    std::array<std::byte, 8> a{}, b{};
    outcome                  much, nothing;
    start(copier::copy(std::span{a}.first(4), b), much);
    expect(much.error == hal::Error::denied);
    start(copier::copy(a, {}), nothing);
    expect(nothing.ok() and stores<mcu::dma, "ch3_ctrl_trig">().empty());

    instant_abort();
    outcome   out;
    stoppable op{copier::copy(a, b), out};
    op.stop();
    expect(out.stopped);
    expect(stores<mcu::dma, "chan_abort">().size() == 1U);
    expect(reg<mcu::dma, "inte0">() == 0U);
  };

  "SPI write by DMA; a transfer with a read is not"_test = [] {
    power_on();
    spi_t::init();
    std::array<std::byte, 20> data{};
    outcome                   out;
    start(spi_bus.write(data), out);
    expect(field<"ch1_ctrl_trig", "treq_sel">() == (rp2040 ? 16U : 24U));
    expect(field<"ch1_ctrl_trig", "incr_write">() == 0U);
    expect(reg<mcu::dma, "ch1_write_addr">() == at<mcu::spi0, "sspdr">);
    expect(reg<mcu::dma, "ch1_trans_count">() == 20U);
    expect(reg<mcu::spi0, "sspdmacr">() == 0b10U);
    expect(reg<mcu::spi0, "sspimsc">() == 0U);
    // Still shifting, with stale bytes received.
    int left = 5, stale = 8;
    mock::on_load[at<mcu::spi0, "sspsr">] = [&](std::uint32_t &v) {
      v = left > 0 ? (--left, 1U << 4U) : stale > 0 ? 1U << 2U : 0U;
    };
    mock::on_load[at<mcu::spi0, "sspdr">] = [&](std::uint32_t &) {
      --stale;
    };
    ends(1);
    spi_t::on_dma_irq();
    expect(out.ok() and left == 0 and stale == 0);
    expect(reg<mcu::spi0, "sspdmacr">() == 0U);

    mock::on_load.erase(at<mcu::spi0, "sspsr">);
    mock::log.clear();
    outcome both;
    start(spi_bus.transfer(data, data), both);
    expect(stores<mcu::dma, "ch1_ctrl_trig">().empty());
    expect(stores<mcu::spi0, "sspdr">().size() == 8U);
    instant_abort();
  };

  "UART write by DMA, done when the line is idle"_test = [] {
    power_on();
    console::init();
    expect(reg<mcu::uart0, "uartdmacr">() == 0b10U);
    std::array<std::byte, 100> data{};
    outcome                    out, nothing;
    start(port.write(data), out);
    expect(field<"ch4_ctrl_trig", "treq_sel">() == (rp2040 ? 20U : 28U));
    expect(field<"ch4_ctrl_trig", "data_size">() == 0U);
    expect(reg<mcu::dma, "ch4_write_addr">() == at<mcu::uart0, "uartdr">);
    expect(reg<mcu::dma, "ch4_trans_count">() == 100U);
    reg<mcu::uart0, "uartfr">() = 1U << 3U; // BUSY: the FIFO's rest
    ends(4);
    console::on_dma_irq();
    auto const later = [] {
      d::ms_ticks = d::ms_ticks + 2;
      hal::clock::run_timers();
    };
    later();
    expect(out.pending());
    reg<mcu::uart0, "uartfr">() = 0;
    later();
    expect(out.ok());
    // Never the transmit interrupt.
    expect((reg<mcu::uart0, "uartimsc">() & 1U << 5U) == 0U);
    start(port.write(std::span{data}.first(0)), nothing);
    later();
    expect(nothing.ok());
  };

  "I2C by DMA: commands in blocks, the bytes read to their buffer"_test = [] {
    power_on();
    instant_abort();
    i2c_dma::init();
    std::array<std::byte, 2>  tx{};
    std::array<std::byte, 40> rx{};
    outcome                   out;
    start(i2c_bus.write_read(0x50, tx, rx), out);
    expect(reg<mcu::i2c0, "ic_dma_cr">() == 0b11U);
    expect(stores<mcu::i2c0, "ic_data_cmd">().empty());
    expect(field<"ch5_ctrl_trig", "treq_sel">() == (rp2040 ? 32U : 44U));
    expect(field<"ch6_ctrl_trig", "treq_sel">() == (rp2040 ? 33U : 45U));
    // Halfwords: a byte would be repeated in the command's bits.
    expect(field<"ch5_ctrl_trig", "data_size">() == 1U);
    expect(field<"ch6_ctrl_trig", "data_size">() == 0U);
    expect(field<"ch6_ctrl_trig", "incr_read">() == 0U);
    expect(reg<mcu::dma, "ch6_write_addr">() == low(rx.data()));
    expect(reg<mcu::dma, "ch6_trans_count">() == 40U);
    expect(commands() == 32U);
    ends(5);
    i2c_dma::on_dma_irq();
    expect(commands() == 10U);
    ends(5);
    i2c_dma::on_dma_irq(); // no more
    expect(stores<mcu::dma, "ch5_ctrl_trig">().size() == 2U);
    expect(out.pending());
    // The STOP, with the last byte on its way.
    int busy                                     = 3;
    mock::on_load[at<mcu::dma, "ch6_ctrl_trig">] = [&](std::uint32_t &v) {
      auto const bit  = d::field_mask<"ch6_ctrl_trig", "busy", D>;
      v               = busy > 0 ? v | bit : v & ~bit;
      busy           -= busy > 0 ? 1 : 0;
    };
    reg<mcu::i2c0, "ic_intr_stat">() = 1U << 9U;
    i2c_dma::on_irq();
    expect(out.ok() and busy == 0);
  };

  "I2C by DMA: not acknowledged; short ones by the FIFO"_test = [] {
    power_on();
    instant_abort();
    i2c_dma::init();
    std::array<std::byte, 40> data{};
    outcome                   out, few;
    start(i2c_bus.write(0x50, data), out);
    expect(stores<mcu::dma, "ch6_ctrl_trig">().empty());
    reg<mcu::i2c0, "ic_tx_abrt_source">() = 1U;
    reg<mcu::i2c0, "ic_intr_stat">()      = 1U << 6U;
    mock::log.clear();
    // The DMA stops before the FIFO opens again.
    bool stopped                                   = false;
    mock::on_load[at<mcu::i2c0, "ic_clr_tx_abrt">] = [&](std::uint32_t &) {
      stopped = stores<mcu::dma, "chan_abort">().size() == 2U;
    };
    i2c_dma::on_irq();
    expect(stopped and out.pending());
    reg<mcu::i2c0, "ic_intr_stat">() = 1U << 9U;
    i2c_dma::on_irq();
    expect(out.error == hal::Error::nack);

    mock::log.clear();
    mock::on_load[at<mcu::i2c0, "ic_status">] = [](std::uint32_t &v) {
      v = 1U << 1U; // TFNF
    };
    start(i2c_bus.write(0x50, std::span{data}.first(16)), few);
    expect(stores<mcu::dma, "ch5_ctrl_trig">().empty());
    expect(reg<mcu::i2c0, "ic_dma_cr">() == 0U);
    expect(stores<mcu::i2c0, "ic_data_cmd">().size() == 16U);
    reg<mcu::i2c0, "ic_intr_stat">() = 1U << 9U;
    mock::on_load.erase(at<mcu::i2c0, "ic_status">);
    i2c_dma::on_irq();
    expect(few.ok());
  };

  "ADC scan: the halves in turn, the next one first"_test = [] {
    power_on();
    adc_ready();
    pots::halves.clear();
    scan::start();
    expect(scan::running());
    // 24000 cycles for each of 2 x 1000 conversions a second.
    expect(reg<mcu::adc, "div">() == 23999U << 8U);
    expect((reg<mcu::adc, "cs">() >> 16U) == 0b1010U);
    expect((reg<mcu::adc, "cs">() >> 12U & 0xFU) == 1U);
    expect(field<"ch7_ctrl_trig", "treq_sel">() == (rp2040 ? 36U : 48U));
    expect(field<"ch7_ctrl_trig", "data_size">() == 1U);
    expect(reg<mcu::dma, "ch7_read_addr">() == at<mcu::adc, "fifo">);
    expect(reg<mcu::dma, "ch7_trans_count">() == 6U);
    auto const first = reg<mcu::dma, "ch7_write_addr">();
    for (int i = 0; i < 3; ++i) {
      ends(7);
      scan::on_dma_irq();
    }
    expect(stores<mcu::dma, "ch7_write_addr">() ==
           std::vector{first, first + 12, first, first + 12});
    expect(pots::halves == std::vector{first, first + 12, first});
    scan::on_dma_irq(); // another channel's
    expect(pots::halves.size() == 3U);
    scan::stop();
    expect(not scan::running() and reg<mcu::adc, "fcs">() == 0U);
  };

  "ADC scan: from the first channel again after lost conversions"_test = [] {
    power_on();
    adc_ready();
    pots::halves.clear();
    scan::start();
    reg<mcu::adc, "fcs">() |= 1U << 11U;
    mock::log.clear();
    ends(7);
    scan::on_dma_irq();
    // Stopped, then as at the start.
    auto const cs = stores<mcu::adc, "cs">();
    expect(cs.size() == 2U and (cs[0] & 1U << 3U) == 0U);
    expect((cs[1] >> 12U & 0xFU) == 1U and scan::running());
    expect(stores<mcu::dma, "chan_abort">().size() == 1U);
    expect(pots::halves.size() == 1U);
  };

  "SPI target: 0xFF first, then an answer for each byte"_test = [] {
    power_on();
    target::init();
    expect(reg<mcu::spi1, "sspcr1">() == 0b110U);
    expect(reg<mcu::spi1, "sspcr0">() == 0b1100'0111U);
    expect(field<"ch2_ctrl_trig", "treq_sel">() == (rp2040 ? 19U : 27U));
    expect(field<"ch2_ctrl_trig", "incr_read">() == 0U);
    expect(reg<mcu::dma, "ch2_read_addr">() == at<mcu::spi1, "sspdr">);
    target::on_dma_irq(); // not its channel
    ends(2);
    target::on_dma_irq();
    expect(stores<mcu::spi1, "sspdr">() == std::vector<std::uint32_t>{0xFF, 1});
    expect(stores<mcu::dma, "ch2_ctrl_trig">().size() == 2U);
  };

  "I2C target: its address, and a write that ends with a STOP"_test = [] {
    i2c_start();
    expect(reg<mcu::i2c1, "ic_sar">() == 0x42U);
    // Neither MASTER_MODE nor SLAVE_DISABLE.
    expect((reg<mcu::i2c1, "ic_con">() & 0b1000001U) == 0U);
    fifo = {'a' | first, 'b'};
    i2c_irq(rx_full);
    expect(told.empty());
    fifo = {'c', 'd', 'e'}; // more than it keeps
    i2c_irq(rx_full | stopped);
    expect(told == strings{"abcd"});
    i2c_irq(stopped);
    expect(told.size() == 1U);
  };

  "I2C target: a write, a repeated START, a read"_test = [] {
    i2c_start();
    active = true;
    fifo   = {'r' | first};
    i2c_irq(rx_full | read_request);
    expect(told == strings{"r", "?"});
    i2c_irq(read_request);
    auto const sent = stores<mcu::i2c1, "ic_data_cmd">();
    expect(sent.size() == 2U and sent[1] == sent[0] + 1);
    i2c_irq(tx_abort);
    expect(told.size() == 3U);
  };

  "I2C target: served late, two writes stay two"_test = [] {
    i2c_start();
    // The first one's STOP, and already some of the second.
    active = true;
    fifo   = {'a' | first, 'b', 'c' | first};
    i2c_irq(rx_full | stopped);
    expect(told == strings{"ab"});
    active = false;
    fifo   = {'d'};
    i2c_irq(rx_full | stopped);
    expect(told == strings{"ab", "cd"});
  };
}
