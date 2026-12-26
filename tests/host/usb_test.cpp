// The USB device controller: a host's packets against its registers, with its
// memory mapped where the chip has it.
#include <hal/platform/usb.hpp>

#include "chip.hpp"

#include <sys/mman.h>

#include <array>
#include <cstdio>
#include <cstdlib>
#include <vector>

namespace {
using usb = hal::usb<mcu::usb>;
static_assert(hal::usb_controller<usb>);
using event = hal::usb_event;

constexpr std::uintptr_t dpram     = 0x5010'0000;
constexpr std::uint32_t  available = 1U << 10U, stalled = 1U << 11U,
                         data1 = 1U << 13U, full = 1U << 15U;

auto word(std::uint32_t a) -> std::uint32_t volatile & {
  return *reinterpret_cast<std::uint32_t volatile *>(dpram + a);
}

auto bytes(std::uint32_t a) -> std::uint8_t * {
  return reinterpret_cast<std::uint8_t *>(dpram + a);
}

// IN of endpoint n, OUT of endpoint n.
auto in(unsigned n) -> std::uint32_t volatile & {
  return word(0x80 + 8 * n);
}

auto out(unsigned n) -> std::uint32_t volatile & {
  return word(0x84 + 8 * n);
}

auto buffer(unsigned n, bool to_host) -> std::uint32_t {
  return n == 0 ? 0x100U : word(8 * n + (to_host ? 0 : 4)) & 0xFFFFU;
}

void power_up() {
  power_on();
  for (std::uint32_t a = 0; a < 4096; a += 4) {
    word(a) = ~0U;
  }
  usb::init();
}

void reset() {
  power_up();
  reg<mcu::usb, "sie_status">() = 1U << 19U;
  expect(usb::poll().kind == event::reset);
  usb::set_address(0);
  usb::open(0, hal::usb_ep_type::control, 64);
}

void setup(std::array<std::uint8_t, 8> const &packet) {
  std::ranges::copy(packet, bytes(0));
  reg<mcu::usb, "sie_status">() |= 1U << 17U;
}

// The host takes the packet waiting at IN n.
auto host_reads(unsigned n) -> std::vector<std::uint8_t> {
  auto const control = in(n);
  expect((control & available) != 0U and (control & full) != 0U);
  auto const *p                   = bytes(buffer(n, true));
  in(n)                           = control & ~available;
  reg<mcu::usb, "buff_status">() |= 1U << (2 * n);
  return {p, p + (control & 0x3FFU)};
}

// The host sends a packet to OUT n: false when it is not taken (NAK).
auto host_writes(unsigned n, std::vector<std::uint8_t> const &p) -> bool {
  auto const control = out(n);
  if ((control & available) == 0) {
    return false;
  }
  expect(p.size() <= (control & 0x3FFU));
  std::ranges::copy(p, bytes(buffer(n, false)));
  out(n)                          = (control & ~(available | 0x3FFU)) | full |
                                    static_cast<std::uint32_t>(p.size());
  reg<mcu::usb, "buff_status">() |= 1U << (2 * n + 1);
  return true;
}

auto same(event e, event::kind_t kind, unsigned ep) -> bool {
  return e.kind == kind and e.ep == ep;
}
} // namespace

auto main() -> int {
  if (mmap(reinterpret_cast<void *>(dpram), 4096, PROT_READ | PROT_WRITE,
           MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1,
           0) != reinterpret_cast<void *>(dpram)) {
    std::perror("mmap");
    return EXIT_FAILURE;
  }

  "init: the memory cleared, the pull-up only when asked"_test = [] {
    power_up();
    expect(word(0x80) == 0U and word(8) == 0U);
    expect(reg<mcu::usb, "main_ctrl">() == 1U);
    expect(reg<mcu::usb, "sie_ctrl">() == 1U << 29U);
    usb::connect(true);
    expect(reg<mcu::usb, "sie_ctrl">() == (1U << 29U | 1U << 16U));
    usb::connect(false);
    expect(reg<mcu::usb, "sie_ctrl">() == 1U << 29U);
    expect(usb::poll().kind == event::none);
  };

  "a control read: two packets, then the host's status"_test = [] {
    reset();
    setup({0x80, 6, 0, 1, 0, 0, 100, 0});
    expect(not host_writes(0, {}));
    expect(same(usb::poll(), event::setup, 0));
    std::array<std::uint8_t, 8> packet{};
    expect(usb::read(0, packet) == 8U and packet[6] == 100);

    std::array<std::uint8_t, 64> data{};
    data[63] = 9;
    expect(usb::write(0x80, data));
    expect(not usb::write(0x80, data)); // not taken yet
    expect((in(0) & data1) != 0U);
    auto const got = host_reads(0);
    expect(got.size() == 64U and got[63] == 9);
    expect(same(usb::poll(), event::in, 0x80));
    expect(usb::write(0x80, std::span{data}.first(36)));
    expect((in(0) & data1) == 0U);
    expect(host_reads(0).size() == 36U);
    expect(same(usb::poll(), event::in, 0x80));

    expect((out(0) & data1) != 0U);
    expect(host_writes(0, {}));
    expect(same(usb::poll(), event::out, 0));
    expect(usb::read(0, data) == 0U);
    // Closed until the next SETUP says what comes.
    expect(not host_writes(0, {1}));
  };

  "a control write: data, then our status"_test = [] {
    reset();
    setup({0x21, 0x20, 0, 0, 0, 0, 7, 0});
    expect(usb::poll().kind == event::setup);
    std::array<std::uint8_t, 64> data{};
    expect(usb::read(0, data) == 8U);
    expect(host_writes(0, {1, 2, 3, 4, 5, 6, 7}));
    expect(same(usb::poll(), event::out, 0));
    expect(usb::read(0, data) == 7U and data[6] == 7);
    expect((out(0) & available) == 0U);
    expect(usb::write(0x80, {}));
    expect((in(0) & data1) != 0U);
    expect(host_reads(0).empty());
  };

  "SETUP: after the last packet's event, and it drops what waited"_test = [] {
    reset();
    std::array<std::uint8_t, 8> data{};
    setup({0x80, 6, 0, 1, 0, 0, 18, 0});
    expect(usb::poll().kind == event::setup);
    expect(usb::read(0, data) == 8U);
    expect(usb::write(0x80, data));
    static_cast<void>(host_reads(0));
    expect(usb::write(0x80, data)); // the host gives up here
    setup({0x00, 5, 3, 0, 0, 0, 0, 0});
    expect(usb::poll().kind == event::in);
    expect(usb::poll().kind == event::setup);
    expect((in(0) & available) == 0U and (out(0) & available) == 0U);
    expect(usb::read(0, data) == 8U and data[1] == 5);
    expect(not host_writes(0, {})); // no data stage
  };

  "bulk: both ways, the PIDs alternate, NAK until read"_test = [] {
    reset();
    usb::open(0x81, hal::usb_ep_type::bulk, 64);
    usb::open(0x02, hal::usb_ep_type::bulk, 64);
    expect(word(8) >> 26U == 0b101010U >> 0U);
    expect(buffer(1, true) == 0x180U and buffer(2, false) == 0x1C0U);
    std::array<std::uint8_t, 64> data{};
    for (unsigned i = 0; i < 4; ++i) {
      data[0] = static_cast<std::uint8_t>(i);
      expect(usb::write(0x81, std::span{data}.first(1)));
      expect(((in(1) & data1) != 0) == (i % 2 == 1));
      expect(host_reads(1) == std::vector{data[0]});
      expect(same(usb::poll(), event::in, 0x81));

      expect(((out(2) & data1) != 0) == (i % 2 == 1));
      expect(host_writes(2, {data[0], 5}));
      expect(not host_writes(2, {6}));
      expect(same(usb::poll(), event::out, 2));
      expect(usb::read(2, data) == 2U and data[1] == 5);
    }
  };

  "opened again: the same memory; too much: ignored"_test = [] {
    reset();
    for (int i = 0; i < 100; ++i) {
      usb::open(0x81, hal::usb_ep_type::bulk, 64);
    }
    expect(buffer(1, true) == 0x180U);
    for (std::uint8_t n = 2; n < 8; ++n) {
      usb::open(n, hal::usb_ep_type::iso, 1023);
    }
    expect(word(8 * 4 + 4) != 0U and word(8 * 5 + 4) == 0U);
  };

  "stall, and DATA0 after it"_test = [] {
    reset();
    usb::open(0x81, hal::usb_ep_type::bulk, 64);
    expect(usb::write(0x81, {}));
    usb::stall(0x81, true);
    expect(in(1) == stalled);
    usb::stall(0x81, false);
    expect(usb::write(0x81, {}));
    expect((in(1) & data1) == 0U);
    usb::stall(0, true);
    expect(in(0) == stalled and out(0) == stalled);
    expect(reg<mcu::usb, "ep_stall_arm">() == 0b11U);
  };

  "suspend, resume"_test = [] {
    reset();
    reg<mcu::usb, "sie_status">()       = 1U << 4U;
    mock::on_load[at<mcu::usb, "intr">] = [](std::uint32_t &v) {
      auto const s = reg<mcu::usb, "sie_status">();
      v            = (s >> 4U & 1U) << 14U | (s >> 11U & 1U) << 15U;
    };
    expect(usb::poll().kind == event::suspend);
    reg<mcu::usb, "sie_status">() = 1U << 11U;
    expect(usb::poll().kind == event::resume);
    expect(usb::poll().kind == event::none);
  };
}
