#pragma once

/// @defgroup bittypes Bit types
/// Types of the 1-bit register fields.

#include <groov/groov.hpp>

namespace erworks::pico::common {
/// @addtogroup bittypes
/// @{

// NOLINTBEGIN(*-identifier-naming)

/// Every 1-bit field but a reserved one has an enum type. bit_flag is a status
/// flag, bit_value a bit with no clearer meaning.
enum class bit_flag : bool {
  CLEAR = false,
  SET   = true,
  zero  = false,
  one   = true,
};

enum class bit_value : bool {
  zero = false,
  one  = true,
};

/// ENABLE/DISABLE are the names groov::enable and groov::disable look for.
enum class bit_enable : bool {
  ENABLE  = true,
  DISABLE = false,
  ON      = true,
  OFF     = false,
  one     = true,
  zero    = false,
};

/// @}
} // namespace erworks::pico::common
  // NOLINTEND(*-identifier-naming)
