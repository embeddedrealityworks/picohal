#pragma once
// Starts a driver's sender and runs its interrupt until it completes.
#include <hal/error.hpp>
#include <hal/platform/time.hpp>
#include <hal/sender.hpp>
#include <hal/time.hpp>

#include <async/completion_tags.hpp>
#include <async/concepts.hpp>
#include <async/connect.hpp>
#include <async/env.hpp>
#include <async/just_result_of.hpp>
#include <async/let_error.hpp>
#include <async/start.hpp>
#include <async/start_detached.hpp>
#include <async/stop_token.hpp>
#include <async/then.hpp>
#include <async/type_traits.hpp>

#include <cstdlib>
#include <expected>
#include <optional>
#include <type_traits>
#include <utility>

struct outcome {
  bool                               done    = false;
  bool                               stopped = false;
  std::optional<erworks::hal::Error> error;

  auto ok() const -> bool {
    return done and not error;
  }

  auto pending() const -> bool {
    return not done and not error and not stopped;
  }
};

// Starts s; out must outlive it.
void start(auto s, outcome &out) {
  static_cast<void>(std::move(s) | async::then([&out] {
                      out.done = true;
                    }) |
                    async::let_error([&out](erworks::hal::Error e) {
                      return async::just_result_of([&out, e] {
                        out.error = e;
                      });
                    }) |
                    async::start_detached());
}

// Starts s, then calls isr() while raised() says its interrupt is pending.
auto run(auto s, auto raised, auto isr) -> outcome {
  outcome out;
  start(std::move(s), out);
  for (int n = 0; n < 1000 and out.pending() and raised(); ++n) {
    isr();
  }
  return out;
}

struct receiver {
  using is_receiver = void;
  outcome                    *out;
  async::inplace_stop_source *source;

  void set_value(auto &&...) const {
    out->done = true;
  }

  void set_error(erworks::hal::Error e) const {
    out->error = e;
  }

  void set_stopped() const {
    out->stopped = true;
  }

  [[nodiscard]] auto query(async::get_env_t) const {
    return async::prop{async::get_stop_token_t{}, source->get_token()};
  }
};

// Starts s, for stop(). Not start_detached: its stop handle holds a lock that
// an operation completing inside request_stop() takes again.
template <typename S>
struct stoppable {
  async::inplace_stop_source           source{};
  async::connect_result_t<S, receiver> op;

  stoppable(S s, outcome &out) :
    op{async::connect(std::move(s), receiver{&out, &source})} {
    async::start(op);
  }

  void stop() {
    source.request_stop();
  }
};

// What wait_for() returns for a sender that completes with V...
template <typename Sigs>
struct result_for;

template <>
struct result_for<async::completion_signatures<async::set_value_t()>> {
  using type = erworks::hal::result<>;
};

template <typename V>
struct result_for<async::completion_signatures<async::set_value_t(V)>> {
  using type = erworks::hal::result<std::remove_cvref_t<V>>;
};

template <typename T>
struct result_receiver {
  using is_receiver = void;
  std::optional<T> *out;

  void set_value(auto &&...v) const {
    out->emplace(std::forward<decltype(v)>(v)...);
  }

  void set_error(erworks::hal::Error e) const {
    out->emplace(std::unexpected(e));
  }

  void set_stopped() const {
    std::abort();
  } // only the timeout stops s, and that is an error
};

// Runs s, moving hal::clock a millisecond at a time, until it completes or
// limit has passed: then Error::timeout.
template <async::sender S>
auto wait_for(S                          s,
              erworks::hal::milliseconds limit =
                1000 * mp_units::si::milli<mp_units::si::second>) {
  using T = typename result_for<async::value_signatures_of_t<S>>::type;
  std::optional<T> out;
  auto op = async::connect(std::move(s) | erworks::hal::timeout_after(limit),
                           result_receiver<T>{&out});
  async::start(op);
  while (not out) {
    erworks::hal::detail::ms_ticks = erworks::hal::detail::ms_ticks + 1;
    erworks::hal::clock::run_timers();
  }
  return *out;
}
