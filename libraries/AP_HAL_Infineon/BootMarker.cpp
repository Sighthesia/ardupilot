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
volatile uint32_t infineon_spi_snapshot[3][6];
volatile uint32_t infineon_wifi_diag[24];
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

/*
  Capture SCB9 and the SPI pin mux straight after the bus is initialised.
  SCB9 is at 0x40690000; the register offsets are CTRL 0x00, SPI_CTRL 0x20,
  HSIOM PRT15 0x403000F0, PRT15 CFG 0x40310044.
 */
extern "C" void infineon_spi_snapshot_take(uint32_t slot)
{
    if (slot > 2) {
        return;
    }
    const volatile uint32_t *const scb9 = (const volatile uint32_t *)0x40690000UL;
    infineon_spi_snapshot[slot][0] = scb9[0x00 / 4];      // SCB_CTRL
    infineon_spi_snapshot[slot][1] = scb9[0x20 / 4];      // SPI_CTRL
    infineon_spi_snapshot[slot][2] = *(volatile uint32_t *)0x403000F0UL;  // HSIOM PRT15
    infineon_spi_snapshot[slot][3] = *(volatile uint32_t *)0x40310044UL;  // PRT15 CFG
    infineon_spi_snapshot[slot][4] = *(volatile uint32_t *)0x40310000UL;  // PRT15 OUT
    infineon_spi_snapshot[slot][5] = *(volatile uint32_t *)0x40300140UL;  // HSIOM PRT20
}

#endif  // CONFIG_HAL_BOARD == HAL_BOARD_INFINEON
