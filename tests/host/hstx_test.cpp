// The DVI output: runs the DMA's blocks for a frame and reads the picture, line
// by line, from what the HSTX command expander gets.
#include <hal/platform/hstx.hpp>

#include "chip.hpp"
#include "vectors.hpp"

#include <array>
#include <vector>

namespace {
// 800 x 480 at 60 Hz with pico2.ini's clk_sys.
constexpr hal::dvi_timing mode{.width    = 800,
                               .height   = 480,
                               .hsync    = 48,
                               .hbp      = 112,
                               .hfp      = 40,
                               .vsync    = 10,
                               .vbp      = 7,
                               .vfp      = 3,
                               .pixel_hz = 30'000'000};
using control = hal::dma<mcu::dma, 15>;
using screen  = hal::dvi<mcu::hstx_ctrl, mode, hal::dma<mcu::dma, 14>, control>;
static_assert(hal::framebuffer_display<screen>);

std::array<hal::rgb565, 400 * 240> picture{};

auto low(void const *p) -> std::uint32_t {
  return static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(p));
}

template <stdx::ct_string F>
auto data_field(std::uint32_t ctrl) -> std::uint32_t {
  constexpr auto mask = d::field_mask<"ch14_ctrl_trig", F, decltype(mcu::dma)>;
  return (ctrl & mask) / (mask & (~mask + 1));
}

struct line {
  unsigned      length = 0, sync = 0; // pixels
  bool          vsync  = false;
  std::uint32_t pixels = 0; // where they are; 0: a blank line
  bool          moves  = false;
};

// A frame, as the expander sees it.
auto frame() -> std::vector<line> {
  std::vector<line> lines;
  auto const       &blocks = screen::blocks;
  std::size_t       i      = 0;
  for (; i < blocks.size() - 1; ++i) {
    auto const &[from, to, count, ctrl] = blocks[i];
    expect(to == at<mcu::hstx_fifo, "fifo">);
    expect(data_field<"treq_sel">(ctrl) == 52U);
    expect(data_field<"chain_to">(ctrl) == 15U);
    expect(data_field<"irq_quiet">(ctrl) == 1U);
    expect(data_field<"incr_write">(ctrl) == 0U);
    expect(data_field<"data_size">(ctrl) == 2U);
    std::uint32_t const *words = nullptr;
    for (auto const &list : {std::span<std::uint32_t>{screen::porch_line},
                             std::span<std::uint32_t>{screen::sync_line},
                             std::span<std::uint32_t>{screen::line_start}}) {
      if (from == low(list.data())) {
        words = list.data();
        expect(count == list.size());
      }
    }
    if (words == nullptr) {
      expect(false) << "an unknown list";
      return lines;
    }
    line l;
    for (std::uint32_t w = 0; w < count; ++w) {
      auto const n  = words[w] & 0xFFFU;
      l.length     += n;
      if (words[w] >> 12U == 1) { // RAW_REPEAT
        ++w;
        // Lane 0's symbols: 00 0x354, 01 0x0AB, 10 0x154, 11 0x2AB (V, H).
        auto const symbol  = words[w] & 0x3FFU;
        l.vsync            = symbol == 0x354 or symbol == 0x0AB;
        l.sync            += symbol == 0x354 or symbol == 0x154 ? n : 0;
        expect(words[w] >> 10U == (0x354U | 0x354U << 10U));
      } else { // TMDS: the next block's halfwords, two pixels each
        expect(words[w] >> 12U == 2U and w + 1 == count);
        auto const &p = blocks[++i];
        expect(p[1] == at<mcu::hstx_fifo, "fifo"> and p[2] * 2 == n);
        expect(data_field<"data_size">(p[3]) == 1U);
        l.pixels = p[0];
        l.moves  = data_field<"incr_read">(p[3]) != 0;
      }
    }
    lines.push_back(l);
  }
  // Back to the start, and the interrupt.
  auto const &back = blocks[i];
  expect(back[0] == low(&screen::first) and screen::first == low(&blocks));
  expect(back[1] == at<mcu::dma, "ch15_al3_read_addr_trig"> and back[2] == 1U);
  expect(data_field<"chain_to">(back[3]) == 14U);
  expect(data_field<"irq_quiet">(back[3]) == 0U);
  return lines;
}

void end_of_frame() {
  reg<mcu::dma, "ints0">() = 1U << 14U;
  screen::on_dma_irq();
}
} // namespace

auto main() -> int {
  "init: the serialiser, the lanes, the colours"_test = [] {
    power_on();
    screen::init();
    expect(reg<mcu::hstx_ctrl, "csr">() == 0x5005'0203U);
    // GPIO12 blue, 14 the clock, 16 red, 18 green; the odd ones inverted.
    expect(reg<mcu::hstx_ctrl, "bit0">() == (0U | 1U << 8U));
    expect(reg<mcu::hstx_ctrl, "bit1">() == (0U | 1U << 8U | 1U << 16U));
    expect(reg<mcu::hstx_ctrl, "bit2">() == 1U << 17U);
    expect(reg<mcu::hstx_ctrl, "bit3">() == 0b11U << 16U);
    expect(reg<mcu::hstx_ctrl, "bit4">() == (20U | 21U << 8U));
    expect(reg<mcu::hstx_ctrl, "bit6">() == (10U | 11U << 8U));
    // Each colour alone comes out at its lane's top bits.
    auto const tmds = reg<mcu::hstx_ctrl, "expand_tmds">();
    auto const lane = [&](unsigned n, hal::rgb565 c) {
      auto const     both = std::uint32_t{c.v} * 0x10001U;
      auto const     f    = tmds >> 8U * n;
      unsigned const bits = (f >> 5U & 7U) + 1;
      return std::rotr(both, static_cast<int>(f & 31U)) & 0xFFU &
             ~(0xFFU >> bits);
    };
    auto const red   = hal::rgb565::from(255, 0, 0),
               green = hal::rgb565::from(0, 255, 0),
               blue  = hal::rgb565::from(0, 0, 255);
    expect(lane(2, red) == 0xF8U and lane(1, red) == 0U and lane(0, red) == 0U);
    expect(lane(1, green) == 0xFCU and lane(0, green) == 0U and
           lane(2, green) == 0U);
    expect(lane(0, blue) == 0xF8U and lane(1, blue) == 0U and
           lane(2, blue) == 0U);
  };

  "init: the control channel loads the data channel"_test = [] {
    expect(reg<mcu::dma, "ch15_read_addr">() == low(&screen::blocks));
    expect(reg<mcu::dma, "ch15_write_addr">() ==
           at<mcu::dma, "ch14_read_addr">);
    expect(at<mcu::dma, "ch14_ctrl_trig"> ==
           at<mcu::dma, "ch14_read_addr"> + 12U);
    expect(reg<mcu::dma, "ch15_trans_count">() == 4U);
    expect(d::get<"ch15_ctrl_trig", "ring_sel">(mcu::dma) == 1U);
    expect(d::get<"ch15_ctrl_trig", "ring_size">(mcu::dma) == 4U);
    expect(d::get<"ch15_ctrl_trig", "data_size">(mcu::dma) == 2U);
    expect(reg<mcu::dma, "inte0">() == 1U << 14U);
  };

  "a frame: 500 lines of 1000 pixels, black"_test = [] {
    auto const lines = frame();
    expect(lines.size() == 500U);
    for (std::size_t y = 0; y < lines.size(); ++y) {
      auto const &l = lines[y];
      expect(l.length == 1000U and l.sync == 48U);
      expect(l.vsync == (y >= 3 and y < 13));
      expect(l.pixels == (y < 20 ? 0U : low(&screen::black)) and not l.moves);
    }
  };

  "show: from the next frame on, each row twice"_test = [] {
    using namespace hal::units;
    screen::show(std::span{picture}.first(100)); // too small
    expect(screen::vsync(0 * ms).has_value());
    screen::show(picture);
    expect(screen::vsync(0 * ms).error() == hal::Error::timeout);
    expect(frame()[20].pixels == low(&screen::black));
    end_of_frame();
    expect(screen::vsync(0 * ms).has_value());
    auto const lines = frame();
    for (std::size_t y = 0; y < 480; ++y) {
      expect(lines[20 + y].moves and
             lines[20 + y].pixels == low(&picture[y / 2 * 400]));
    }
  };
}
