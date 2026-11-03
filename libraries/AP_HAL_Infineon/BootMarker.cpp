/*
  Boot progress markers for the Infineon CYT4BB7 HAL.

  The board can hang before the console is usable, and attaching a debugger
  perturbs the target (a debug event raises HFSR.DEBUGVT, which our fault
  handler then reports as a HardFault). To observe the boot sequence without
  keeping SWD attached, the HAL records a monotonically increasing milestone
  in a fixed RAM word. Read it once afterwards and it says how far the
  firmware got.
 */
#include <AP_HAL/AP_HAL.h>

#if CONFIG_HAL_BOARD == HAL_BOARD_INFINEON

#include <stdint.h>

#include "BootMarker.h"

/*
  Placed in .bss. 0 means "not reached"; each stage writes its own id, so the
  final value is the last milestone that was passed.
 */
extern "C" {
volatile uint32_t infineon_boot_marker;
}

namespace {

void mark(uint32_t value)
{
    infineon_boot_marker = value;
}

}  // namespace

void infineon_boot_mark(uint32_t value)
{
    mark(value);
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_INFINEON
