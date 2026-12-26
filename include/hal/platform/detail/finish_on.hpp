#pragma once

/// @file
/// The sender of an operation that an interrupt finishes.
#include <hal/error.hpp>

#include <async/concepts.hpp>
#include <async/incite_on.hpp>
#include <async/just.hpp>
#include <async/let_stopped.hpp>
#include <async/let_value.hpp>
#include <async/schedulers/trigger_manager.hpp>
#include <async/schedulers/trigger_scheduler.hpp>
#include <async/variant_sender.hpp>
#include <stdx/ct_string.hpp>

namespace erworks::hal::detail {

/// Ends the operation waiting on Trigger, from its interrupt.
template <stdx::ct_string Trigger>
void finish(result<> outcome) {
  async::run_triggers<Trigger>(outcome);
}

/// A sender that calls begin() to start the hardware, and completes with what
/// the interrupt gives finish<Trigger>(). If it is stopped first it calls
/// abort(), after which the hardware must leave the buffers alone.
template <stdx::ct_string Trigger>
[[nodiscard]] auto finish_on(auto begin, auto abort) -> async::sender auto {
  return async::just([begin] {
           // incite_on calls this even if the wait was stopped before it began.
           if (
             not async::triggers<async::trigger_name<Trigger>, result<>>.empty()) {
             begin();
           }
         }) |
         async::incite_on(async::trigger_scheduler<Trigger, result<>>{}) |
         async::let_value([](result<> outcome) {
           return async::make_variant_sender(
             outcome.has_value(),
             [] {
               return async::just();
             },
             [=] {
               return async::just_error(outcome.error());
             });
         }) |
         async::let_stopped([abort] {
           abort();
           return async::just_stopped();
         });
}

} // namespace erworks::hal::detail
