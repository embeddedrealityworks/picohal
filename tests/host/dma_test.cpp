// DMA channels, the SPI writes and SPI target that use them, and the I2C
// target.
#include <hal/platform/dma.hpp>
#include <hal/platform/i2c.hpp>
#include <hal/platform/spi.hpp>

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
