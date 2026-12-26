#pragma once

/// @defgroup access Field access
/// Field access types. The write function tells Groov which value leaves a bit
/// unchanged (its identity), so a write to one field skips the
/// read-modify-write and never touches the others.
#include <groov/groov.hpp>

namespace erworks::pico::common::access {
/// @addtogroup access
/// @{

/// Read-write: a partial write reads the register back (read-modify-write).
using rw    = groov::w::replace;
/// Read-only.
using ro    = groov::read_only<groov::w::ignore>;
/// Write-only; a partial write needs identities for the other fields.
using wo    = groov::write_only<groov::w::replace>;
/// Writing 1 acts (clears a flag, or a self-clearing start or trigger bit);
/// writing 0 has no effect. The datasheets' WC and SC.
using rc_w1 = groov::w::one_to_clear;

/// @}
} // namespace erworks::pico::common::access
