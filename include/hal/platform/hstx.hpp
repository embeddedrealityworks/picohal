#pragma once

/// @defgroup hstx HSTX
/// RP2350's high-speed serial output as a DVI (HDMI) picture: a
/// hal::framebuffer_display (<hal/display.hpp>). Each pixel of the frame buffer
/// is two wide and two high on the screen: 320 x 240 for 640 x 480 pixels.
/// Only DMA feeds it, from RAM: the picture stays whole while the cores are
/// busy, interrupts are off or the flash is erased.
///
/// The TMDS clock is made from clk_sys: 640 x 480 needs `pico_sys_hz =
/// 126000000` in the cross file.
///
/// @code
/// using screen = hal::dvi<mcu::hstx_ctrl, hal::dvi_640x480,
///                         hal::dma<mcu::dma, 14>, hal::dma<mcu::dma, 15>>;
/// // cib::components<..., screen, hal::interrupts<..., screen::irq>>
/// std::array<hal::rgb565, 320 * 240> picture{};
///
/// hal::pin<12>{}.alternate(hal::Function::hstx); // and 13 to 19
/// screen::init();
/// screen::show(picture);
/// @endcode
///
/// shortcut: DVI only, pixels doubled (640 x 480 of 16 bits would not fit into
/// RAM), no sound. HSTX can also drive fast SPI displays: that is a driver of
/// its own.
#if !__has_include(<pico/peripherals/hstx_ctrl.hpp>)
#error "hal: this chip has no HSTX (RP2350 only)"
#endif
#include <hal/display.hpp>
#include <hal/platform/clocks.hpp>
#include <hal/platform/detail/regs.hpp>
#include <hal/platform/dma.hpp>
#include <hal/platform/time.hpp>

#include <pico/mcu.hpp>

#include <stdx/ct_string.hpp>

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <span>

namespace erworks::hal {
/// @addtogroup hstx
/// @{

/// A video mode, in pixels and lines of the screen.
struct dvi_timing {
  std::uint16_t width, height; ///< The visible part.
  std::uint16_t hsync, hbp,
    hfp; ///< Horizontal sync width, back and front porch.
  std::uint16_t vsync, vbp,
    vfp;                  ///< Vertical sync height, back and front porch.
  std::uint32_t pixel_hz; ///< Pixel clock; clk_sys / 5 must be within 1 %.
  bool          hs_high = false; ///< HSYNC active high.
  bool          vs_high = false; ///< VSYNC active high.
};

/// 640 x 480 at 60 Hz, which every screen has.
inline constexpr dvi_timing dvi_640x480{.width    = 640,
                                        .height   = 480,
                                        .hsync    = 96,
                                        .hbp      = 48,
                                        .hfp      = 16,
                                        .vsync    = 2,
                                        .vbp      = 33,
                                        .vfp      = 10,
                                        .pixel_hz = 25'200'000};

/// The GPIO of each pair's + wire; its - is the pair's other pin (12 and 13, 14
/// and 15...). The default is the Pico DVI Sock's.
struct dvi_pins {
  std::uint8_t clock = 14; ///< The pixel clock.
  std::uint8_t d0    = 12; ///< Blue, and the syncs.
  std::uint8_t d1    = 18; ///< Green.
  std::uint8_t d2    = 16; ///< Red.
};

/// DVI output, a cib component; 16 KB of RAM besides the frame buffer.
/// @tparam G the instance (`mcu::hstx_ctrl`).
/// @tparam T the video mode.
/// @tparam Data a hal::dma channel.
/// @tparam Control another one.
/// @tparam P the wiring.
template <auto       G,
          dvi_timing T,
          typename Data,
          typename Control,
          dvi_pins P = dvi_pins{}>
struct dvi {
  using pixel                           = rgb565;      ///< In the frame buffer.
  static constexpr std::uint16_t width  = T.width / 2; ///< Its columns.
  static constexpr std::uint16_t height = T.height / 2; ///< Its rows.

  static_assert(T.width % 4 == 0 and T.height % 2 == 0,
                "hal: DVI width must be a multiple of 4, height of 2");
  static_assert(T.width <= 4095 and T.hbp <= 4095 and T.hfp <= 4095 and
                  T.hsync <= 4095 and T.width + T.hbp <= 4095,
                "hal: DVI line too long");
  static_assert(T.hsync != 0 and T.hbp != 0 and T.hfp != 0 and T.vsync != 0,
                "hal: DVI needs syncs and porches");
  static_assert(Data::channel != Control::channel,
                "hal: DVI needs two different DMA channels");

  /// Two bits for each clk_hstx cycle (clk_sys): 5 cycles for a pixel.
  static constexpr std::uint32_t pixel_hz = clocks::sys_hz / 5;
  static_assert(
    (pixel_hz > T.pixel_hz ? pixel_hz - T.pixel_hz : T.pixel_hz - pixel_hz) <=
      T.pixel_hz / 100,
    "hal: this DVI mode needs pico_sys_hz at 5 times its pixel clock (640x480: "
    "126000000)");

  static constexpr bool on_pair(unsigned pin) {
    return pin >= 12 and pin <= 19;
  } ///< HSTX has GPIO12 to 19.

  static_assert(on_pair(P.clock) and on_pair(P.d0) and on_pair(P.d1) and
                  on_pair(P.d2),
                "hal: HSTX is on GPIO12 to 19");
  static_assert((1U << P.clock / 2 | 1U << P.d0 / 2 | 1U << P.d1 / 2 |
                 1U << P.d2 / 2) == 0b11'1100'0000,
                "hal: each DVI pair has its own two pins");

  /// The clock, the encoder, the DMA: a black picture. Once.
  static void init() {
    constexpr auto bit =
      detail::field_mask<"reset", "hstx", decltype(mcu::resets)>;
    detail::set_bits<"reset">(mcu::resets, bit);
    clocks::detail::run<"clk_hstx">(); // clk_sys
    detail::clear_bits<"reset">(mcu::resets, bit);
    while ((detail::get_reg<"reset_done">(mcu::resets) & bit) == 0) {}

    wire(P.clock, 1U << 17U); // CLK
    wire(P.d0, lane(0));
    wire(P.d1, lane(1));
    wire(P.d2, lane(2));
    // ENC_N_SHIFTS 2, ENC_SHIFT 16: two pixels in a word. RAW: a word each.
    detail::set_reg<"expand_shift">(G, 2U << 24U | 16U << 16U | 1U << 8U);
    // For each colour its bits less one, and the rotation right that puts its
    // top one at bit 7. Lane 2 is red (15:11), 1 green (10:5), 0 blue (4:0).
    detail::set_reg<"expand_tmds">(G, 4U << 21U | 8U << 16U | 5U << 13U |
                                        3U << 8U | 4U << 5U | 29U);
    // CLKDIV 5, N_SHIFTS 5, SHIFT 2, EXPAND_EN, EN
    detail::set_reg<"csr">(G, 5U << 28U | 5U << 16U | 2U << 8U | 1U << 1U | 1U);

    Data::init();
    make_blocks();
    using D = decltype(mcu::dma);
    detail::set_reg<"intr">(mcu::dma, 1U << Data::channel);
    detail::set_bits<"inte0">(mcu::dma, 1U << Data::channel);
    detail::set_reg<reg<Control, "_read_addr">>(mcu::dma, address(&blocks));
    // Each block to the data channel's first four registers, round and round.
    detail::set_reg<reg<Control, "_write_addr">>(
      mcu::dma, detail::reg_address<reg<Data, "_read_addr">>(D{}));
    detail::set_reg<reg<Control, "_trans_count">>(mcu::dma, 4U);
    std::atomic_signal_fence(std::memory_order_seq_cst);
    detail::set_reg<reg<Control, "_ctrl_trig">>(
      mcu::dma, Control::control(detail::unpaced, 4, true, true) |
                  Control::template field<"ring_sel">(1) |
                  Control::template field<"ring_size">(4) |
                  Control::template field<"irq_quiet">(1) |
                  Control::template field<"high_priority">(1));
  }

  /// Shows fb from the next frame on; it must stay, in RAM, and may be drawn
  /// to meanwhile.
  /// @param fb width * height pixels, row by row (a smaller one is not shown).
  static void show(std::span<pixel const> fb) {
    if (fb.size() >= std::size_t{width} * height) {
      next.store(fb.data(), std::memory_order_release);
    }
  }

  /// Waits until what show() was given is on the screen, and the last one is
  /// free.
  /// @return Error::timeout.
  static auto vsync(milliseconds t) -> result<> {
    auto const late = clock{}.deadline(t);
    while (next.load(std::memory_order_acquire) != nullptr) {
      if (late()) {
        return std::unexpected(Error::timeout);
      }
    }
    return {};
  }

  /// The DMA's interrupt, after the last visible line: there is time until the
  /// first one, all of the vertical blanking.
  static void on_dma_irq() {
    if (not Data::finished()) {
      return;
    }
    if (auto const *fb = next.load(std::memory_order_acquire); fb != nullptr) {
      for (std::uint32_t y = 0; y < T.height; ++y) {
        auto &b = blocks[blank_lines + 2 * y + 1];
        b[0]    = address(fb + std::size_t{y / 2} * width);
        b[3]    = pixels_control(true);
      }
      std::atomic_signal_fence(std::memory_order_seq_cst);
      next.store(nullptr, std::memory_order_release);
    }
  }

  static constexpr auto name = stdx::ct_string{"dvi"}; ///< In the flows' names.

  /// The Data channel's interrupt, for hal::interrupts.
  using irq = typename detail::dma_interrupt<dvi, name>::irq;

  /// Its cib configuration.
  constexpr static auto config = [] {
    return detail::dma_interrupt<dvi, name>::config;
  }();

  /// @cond INTERNAL
  // Four registers of the data channel: read and write address, count, control.
  using block = std::array<std::uint32_t, 4>;

  static constexpr std::uint32_t blank_lines = T.vfp + T.vsync + T.vbp;

  // The frame: the blanking, two for each visible line (its start, its pixels),
  // and one that makes the control channel begin again.
  static inline std::array<block, blank_lines + 2 * T.height + 1> blocks{};

  // The command expander: what in 15:12, how many pixels below.
  static constexpr std::uint32_t repeat = 1U << 12U, tmds = 2U << 12U;

  // The syncs as TMDS control symbols: lane 0 has them, the others none.
  static constexpr auto syncs(bool h, bool v) -> std::uint32_t {
    constexpr std::array<std::uint32_t, 4> symbol{0x354, 0x0AB, 0x154, 0x2AB};
    return symbol[(v == T.vs_high ? 2U : 0U) | (h == T.hs_high ? 1U : 0U)] |
           symbol[0] << 10U | symbol[0] << 20U;
  }

  static constexpr auto blank(bool v) -> std::array<std::uint32_t, 6> {
    return {repeat | T.hfp,
            syncs(false, v),
            repeat | T.hsync,
            syncs(true, v),
            repeat | (T.hbp + T.width),
            syncs(false, v)};
  }

  // Not const: in RAM, the flash is not always there.
  static inline std::array<std::uint32_t, 6> porch_line = blank(false);
  static inline std::array<std::uint32_t, 6> sync_line  = blank(true);
  static inline std::array<std::uint32_t, 7> line_start = {
    repeat | T.hfp, syncs(false, false), repeat | T.hsync, syncs(true, false),
    repeat | T.hbp, syncs(false, false), tmds | T.width};
  static inline std::uint32_t black = 0;
  static inline std::uint32_t first = 0; // the address of blocks
  /// @endcond

private:
  static inline std::atomic<pixel const *> next{}; ///< For the next frame.

  template <typename Dma, stdx::ct_string R>
  static constexpr auto reg = detail::indexed<"ch", Dma::channel> + R;

  static auto address(auto const *p) -> std::uint32_t {
    return detail::dma_memory(p).address;
  }

  // Output bits in both halves of a cycle: SEL_P and SEL_N.
  static constexpr auto lane(std::uint32_t n) -> std::uint32_t {
    return n * 10 | (n * 10 + 1) << 8U;
  }

  static void wire(unsigned plus, std::uint32_t what) {
    constexpr std::uint32_t inverted = 1U << 16U;
    auto const              set      = [](unsigned pin, std::uint32_t v) {
      [&]<std::size_t... I>(std::index_sequence<I...>) {
        ((pin == 12 + I ? detail::set_reg<detail::indexed<"bit", I>>(G, v)
                        : void()),
         ...);
      }(std::make_index_sequence<8>{});
    };
    set(plus, what);
    set(plus ^ 1U, what | inverted);
  }

  static constexpr std::uint32_t request = 52; // DREQ_HSTX

  // Quiet: only the last block of a frame interrupts.
  static constexpr auto to_fifo(std::uint32_t size, bool increment)
    -> std::uint32_t {
    return Data::control(request, size, false, increment, Control::channel) |
           Data::template field<"irq_quiet">(1) |
           Data::template field<"high_priority">(1);
  }

  // The DMA writes 16 bits to both halves of the word: one pixel twice.
  static constexpr auto pixels_control(bool increment) -> std::uint32_t {
    return to_fifo(2, increment);
  }

  static void make_blocks() {
    auto const  fifo = detail::reg_address<"fifo">(mcu::hstx_fifo);
    std::size_t n    = 0;
    auto const  add  = [&](auto const &commands) {
      blocks[n++] = {address(commands.data()), fifo,
                     static_cast<std::uint32_t>(commands.size()),
                     to_fifo(4, true)};
    };
    for (std::uint32_t y = 0; y < blank_lines; ++y) {
      add(y >= T.vfp and y < std::uint32_t{T.vfp} + T.vsync ? sync_line
                                                            : porch_line);
    }
    for (std::uint32_t y = 0; y < T.height; ++y) {
      add(line_start);
      blocks[n++] = {address(&black), fifo, width, pixels_control(false)};
    }
    first     = address(&blocks);
    blocks[n] = {
      address(&first),
      detail::reg_address<reg<Control, "_al3_read_addr_trig">>(mcu::dma), 1U,
      Data::control(detail::unpaced, 4, false, false)};
  }
};

/// @}
} // namespace erworks::hal
