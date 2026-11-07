#pragma once

/*
  Boot progress markers for the Infineon CYT4BB7 HAL.

  The board can stall before the console exists, and attaching SWD perturbs
  the target, so the firmware records how far it got into a RAM word that can
  be read afterwards with a single non-intrusive access.
 */

#include <stdint.h>

enum InfineonBootStage : uint32_t {
    INFINEON_BOOT_NONE = 0,
    INFINEON_BOOT_RUN_ENTER = 1,
    INFINEON_BOOT_BSP_READY = 2,
    INFINEON_BOOT_CONSOLE_READY = 3,
    INFINEON_BOOT_GPIO_READY = 4,
    INFINEON_BOOT_I2C_READY = 5,
    INFINEON_BOOT_SPI_READY = 6,
    INFINEON_BOOT_STORAGE_READY = 7,
    INFINEON_BOOT_ANALOG_READY = 8,
    INFINEON_BOOT_RCIN_READY = 9,
    INFINEON_BOOT_RCOUT_READY = 10,
    INFINEON_BOOT_SCHEDULER_READY = 11,
    INFINEON_BOOT_MAIN_TASK_STARTED = 12,
    INFINEON_BOOT_VEHICLE_SETUP_DONE = 13,
    INFINEON_BOOT_SYSTEM_INITIALISED = 14,
    INFINEON_BOOT_MAIN_LOOP = 15,

    /*
      WIFI SPI bring-up, recorded separately from the numeric stages above so
      it stays readable when setup() parks in throw_error() and the stage
      count never advances past MAIN_TASK_STARTED.
     */
    INFINEON_BOOT_WIFI_SPI_BUS = 16,
    INFINEON_BOOT_WIFI_MODULE_RESET = 17,
    INFINEON_BOOT_WIFI_LINK = 18,

    /*
      Camera bring-up probe, run from the HAL boot path before the scheduler
      exists because setup() can park in the INS path on this board.
     */
    INFINEON_BOOT_CAMERA_PROBED = 19,
};

/*
  Snapshots of the SCB9 / SPI pin state at three points in the boot, so a
  register that gets clobbered later can be pinned to a phase of startup.
  Each slot holds: SCB_CTRL, SPI_CTRL, HSIOM PRT15, PRT15 CFG, PRT15 OUT,
  HSIOM PRT20.

  Slots:
    0 - right after spiDeviceManager.initialize()
    1 - after callbacks->setup() returns
    2 - after set_system_initialized()
 */
extern "C" {
extern volatile uint32_t infineon_boot_marker;
extern volatile uint32_t infineon_spi_snapshot[3][6];
/*
  Where the WIFI module bring-up stopped, and what the module answered.

  [0] last step reached: 1 reset failed, 2 reset ok, 3 SetWiFiInfo rejected,
      4 joined, 5 SetSocketInfo rejected, 6 socket configured
  [1..3] GetVersion / GetMacAddr / GetIPAddr answered (1) or not (0)
  [4] init() completed
  [5] raw reply header of the last rejected command, command<<16 | length,
      0xDEAD when read_reply() itself failed

  A header of 0 means the module returned an all-zero reply: the command went
  out but nothing came back on MISO.
 */
/*
  [0] bring-up stage, [1..3] GetVersion/GetMac/GetIP answered, [4] init done,
  [5] raw reply header of the last rejected command,
  [6..7] spare,
  [8..15] the first 8 raw bytes the module clocked back on that command,
  [16..23] the same 8 bytes from the query phase, for comparison.
 */
extern volatile uint32_t infineon_wifi_diag[24];
void infineon_boot_mark(uint32_t value);
void infineon_spi_snapshot_take(uint32_t slot);
}
