// The USB host against a simulated low-speed device: what its registers and
// memory tell the bus, and what the bus does to them.
#include <hal/platform/usb_host.hpp>

#include "chip.hpp"
#include "vectors.hpp"

#include <sys/mman.h>
#include <sys/time.h>

#include <algorithm>
#include <array>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <vector>

namespace {
using host = hal::usb_host<mcu::usb>;
static_assert(hal::usb_host_controller<host>);
using namespace hal::units;
using type  = hal::usb_ep_type;
using bytes = std::vector<std::uint8_t>;
using m     = d::usb_memory;

// A transaction, as the device has it.
struct packet {
  enum pid_t { setup, in, out } pid;

  unsigned addr, ep;
  bool     data1;
  bytes    data;
};

enum class answer { ack, stall, nak, silence, garbled };

std::vector<packet> seen;
std::deque<answer>  answers; // then ack
std::deque<bytes>   to_host; // for IN; then empty packets

constexpr std::uint32_t complete = 1U << 18U, no_answer = 1U << 27U,
                        nak = 1U << 28U, stall = 1U << 29U, crc = 1U << 24U;

void transaction(std::uint32_t &ctrl) {
  if ((ctrl & 1U << 4U) != 0) {
    ctrl &= ~(1U << 4U); // STOP_TRANS
  }
  if ((ctrl & 1U) == 0) {
    return;
  }
  ctrl               &= ~1U;
  auto      &status   = reg<mcu::usb, "sie_status">();
  auto const target   = reg<mcu::usb, "addr_endp">();
  auto       control  = m::word(0x80);
  packet     p{.pid   = (ctrl & 2U) != 0   ? packet::setup
                        : (ctrl & 8U) != 0 ? packet::in
                                           : packet::out,
               .addr  = target & 0x7FU,
               .ep    = target >> 16U,
               .data1 = (control & m::pid1) != 0,
               .data  = {}};
  if (p.pid == packet::setup) {
    for (unsigned i = 0; i < 8; ++i) {
      p.data.push_back(std::uint8_t{m::byte(i)});
    }
  } else {
    expect((control & m::available) != 0U and (control & m::last) != 0U);
    expect(((control & m::full) != 0) == (p.pid == packet::out));
    expect((m::word(0x100) & 0xFFFFU) == 0x180U);
  }
  if (p.pid == packet::out) {
    for (unsigned i = 0; i < (control & 0x3FFU); ++i) {
      p.data.push_back(std::uint8_t{m::byte(0x180 + i)});
    }
  }
  auto a = answer::ack;
  if (not answers.empty()) {
    a = answers.front();
    answers.pop_front();
  }
  if (a == answer::ack and p.pid == packet::in) {
    if (not to_host.empty()) {
      p.data = to_host.front();
      to_host.pop_front();
    }
    for (std::size_t i = 0; i < p.data.size(); ++i) {
      m::byte(0x180 + i) = p.data[i];
    }
    m::word(0x80) = static_cast<std::uint32_t>(p.data.size()) | m::full;
  }
  seen.push_back(p);
  status |= a == answer::ack       ? complete
            : a == answer::stall   ? stall
            : a == answer::nak     ? nak
            : a == answer::silence ? no_answer
                                   : crc;
}

void plug_in() {
  power_on();
  seen.clear();
  answers.clear();
  to_host.clear();
  mock::on_store[at<mcu::usb, "sie_ctrl">] = transaction;
  host::init();
  reg<mcu::usb, "sie_status">() = 1U << 8U; // SPEED: low
}

constexpr std::array<std::uint8_t, 8> get_device{0x80, 6, 0, 1, 0, 0, 18, 0};
constexpr std::array<std::uint8_t, 8> set_address{0, 5, 9, 0, 0, 0, 0, 0};
constexpr std::array<std::uint8_t, 8> set_report{0x21, 9, 0, 2, 0, 0, 10, 0};
} // namespace

auto main() -> int {
  if (mmap(reinterpret_cast<void *>(0x5010'0000), 4096, PROT_READ | PROT_WRITE,
           MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1,
           0) != reinterpret_cast<void *>(0x5010'0000)) {
    std::perror("mmap");
    return EXIT_FAILURE;
  }
  // hal::clock, five times as fast.
  std::signal(SIGALRM, [](int) {
    d::ms_ticks = d::ms_ticks + 1;
  });
  itimerval const every{
    {0, 200},
    {0, 200}
  };
  setitimer(ITIMER_REAL, &every, nullptr);

  "init, connected, reset"_test = [] {
    power_on();
    host::init();
    expect(reg<mcu::usb, "main_ctrl">() == 0b11U);
    expect(reg<mcu::usb, "sie_ctrl">() == (1U << 15U | 1U << 10U | 1U << 9U));
    expect(not host::connected());
    expect(host::reset_port(5 * ms).error() == hal::Error::absent);
    reg<mcu::usb, "sie_status">() = 2U << 8U;
    expect(host::connected());
    expect(host::reset_port(5 * ms) == hal::usb_speed::full);
    expect((reg<mcu::usb, "sie_ctrl">() & 1U << 13U) != 0U);
    plug_in();
    expect(host::reset_port(5 * ms) == hal::usb_speed::low);
    mock::on_store[at<mcu::usb, "sie_ctrl">] = [](std::uint32_t &) {
      reg<mcu::usb, "sie_status">() = 0; // and it stays away
    };
    expect(host::reset_port(5 * ms).error() == hal::Error::timeout);
  };

  "control read: SETUP, DATA1 first, 8 bytes each, the status stage"_test = [] {
    plug_in();
    to_host = {bytes(8, 1), bytes(8, 2), bytes(2, 3)};
    std::array<std::uint8_t, 18> data{};
    expect(host::control(5, get_device, data, 20 * ms) == 18U);
    expect(data[0] == 1 and data[8] == 2 and data[17] == 3);
    expect(seen.size() == 5U);
    expect(seen[0].pid == packet::setup and
           std::ranges::equal(seen[0].data, get_device));
    for (unsigned i = 1; i < 4; ++i) {
      expect(seen[i].pid == packet::in and seen[i].data1 == (i % 2 == 1));
    }
    expect(seen[4].pid == packet::out and seen[4].data1 and
           seen[4].data.empty());
    expect(std::ranges::all_of(seen, [](packet const &p) {
      return p.addr == 5 and p.ep == 0;
    }));
  };

  "control write, and one without data"_test = [] {
    plug_in();
    std::array<std::uint8_t, 10> data{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    expect(host::control(1, set_report, data, 20 * ms) == 10U);
    expect(seen.size() == 4U);
    expect(seen[1].data == bytes{1, 2, 3, 4, 5, 6, 7, 8} and seen[1].data1);
    expect(seen[2].data == bytes{9, 10} and not seen[2].data1);
    expect(seen[3].pid == packet::in and seen[3].data1);
    seen.clear();
    expect(host::control(0, set_address, {}, 20 * ms) == 0U);
    expect(seen.size() == 2U and seen[1].pid == packet::in and seen[1].data1);
    expect(host::control(0, get_device, std::span{data}, 20 * ms).error() ==
           hal::Error::denied); // 18 bytes into 10
  };

  "transfer: the PIDs go on, a short packet ends it"_test = [] {
    plug_in();
    std::array<std::uint8_t, 16> data{};
    expect(host::transfer(1, 0x81, type::bulk, data, 5 * ms).error() ==
           hal::Error::denied); // not open
    host::open(0x81, 8);
    host::open(0x01, 8);
    to_host = {bytes(8, 1), bytes(8, 2), bytes(3, 3)};
    expect(host::transfer(1, 0x81, type::bulk, data, 20 * ms) == 16U);
    expect(host::transfer(1, 0x81, type::bulk, data, 20 * ms) == 3U);
    expect(not seen[0].data1 and seen[1].data1 and not seen[2].data1);
    expect(host::transfer(1, 0x01, type::bulk, data, 20 * ms) == 16U);
    expect(seen.size() == 5U and seen[3].ep == 1U and not seen[3].data1);
    host::open(0x81, 8); // from DATA0
    static_cast<void>(host::transfer(1, 0x81, type::bulk, data, 20 * ms));
    expect(not seen[5].data1);
  };

  "stall, NAK, silence"_test = [] {
    plug_in();
    host::open(0x81, 8);
    std::array<std::uint8_t, 16> data{};
    auto const                   get = [&] {
      return host::transfer(1, 0x81, type::interrupt, data, 5 * ms);
    };
    answers = {answer::stall};
    expect(get().error() == hal::Error::denied);
    answers = {answer::nak};
    expect(get().error() == hal::Error::nack);
    expect(m::word(0x80) == 0U); // the buffer is taken back
    answers = {answer::ack, answer::nak};
    to_host = {bytes(8, 7)};
    expect(get() == 8U and data[7] == 7);
    seen.clear();
    answers = {answer::silence, answer::silence, answer::silence};
    expect(get().error() == hal::Error::timeout);
    expect(seen.size() == 3U);
    // Garbled once: again, with the same PID.
    seen.clear();
    answers = {answer::garbled};
    to_host = {bytes(2, 5)};
    expect(get() == 2U);
    expect(seen.size() == 2U and seen[0].data1 == seen[1].data1);
    // More than asked for.
    to_host = {bytes(8, 5)};
    expect(
      host::transfer(1, 0x81, type::interrupt, std::span{data}.first(4), 5 * ms)
        .error() == hal::Error::overrun);
  };
}
