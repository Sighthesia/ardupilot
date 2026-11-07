#pragma once

#include "AP_HAL_Infineon.h"

/*
  Bring-up scaffold for the Longqiu Shenyang MT9V034 camera on the CYT4BB7
  board.

  Why this runs from the HAL boot path instead of a scheduler task: on this
  board the firmware currently parks in AP_Vehicle::setup() (the INS path
  blocks in DelayTimer), so no SCHED_TASK ever runs. To make the camera work
  observable at all, run_probe() is called from HAL_Infineon::run() before
  xTaskCreate(), records its result into a RAM report and returns. Nothing
  here depends on the scheduler.

  Board facts this scaffold is built on, all verified from
  docs/ref/Netlist_2026-10-11.txt and the V1.2.1 schematic page 5:

    D0..D7  P18.0..P18.7   (GPIO port read, whole byte at once)
    PCLK    P6.5           no PERI_TR_IO_INPUT on this part
    VSY     P6.6           has PERI_TR_IO_INPUT8
    HREF    not connected
    P17.1/P17.2            camera UART RX/TX, must stay UART (no rework)

  Because P6.5 cannot drive peri.tr_io_input, the only no-rework route to a
  DMA request is through a TCPWM counter:

    P6.5 (TCPWM0_TR_ONE_CNT_IN6) -> TCPWM0 counter 6 -> tr_out0[6]
         -> DW0 request 8 (TRIG_OUT_MUX_1_PDMA0_TR_IN8)

  Whether that chain actually works has never been measured on this board.
  The probe therefore only sets up the pieces and reports counters; it does
  not claim a frame is captured, and it never reports READY while HREF is
  unconnected.

  Enable with HAL_MT9V034_CAPTURE_ENABLED=1 in the board hwdef.
 */

#ifndef HAL_MT9V034_CAPTURE_ENABLED
#define HAL_MT9V034_CAPTURE_ENABLED 0
#endif

class Infineon::MT9V034Capture {
public:
    enum class Status : uint8_t {
        DISABLED = 0,           // compiled out
        ROUTE_UNVERIFIED,       // PCLK -> TCPWM0 -> DW0 not proven
        CONTROL_UNVERIFIED,     // no confirmed SCCB or UART control path
        FRAME_UNVERIFIED,       // frame start / valid pixel alignment not proven
        READY,                  // only after all of the above are confirmed
    };

    /*
      Result of one bring-up probe, kept in RAM so it can be read over SWD
      without a console. All fields are written by run_probe() only.
     */
    struct Report {
        uint32_t magic;             // report_magic once run_probe() has written
        uint32_t status;            // Status
        uint32_t pclk_count;        // TCPWM0 counter 6 value after the test window
        uint32_t dw0_trigger_seen;  // DW0 channel 8 x-index progress
        uint32_t dma_moved;         // bytes the DW0 channel reported
        uint32_t port18_sample;     // raw GPIO_PRT18 IN during the window
        uint32_t vsy_level;         // GPIO_PRT6 IN bit 6 (VSY)
        uint32_t tcpwm_ctrl;        // TCPWM0 counter 6 CTRL
        uint32_t tcpwm_period;      // TCPWM0 counter 6 PERIOD
        uint32_t dw0_ctrl;          // DW0 channel 8 CTRL
        uint32_t hsiom_prt6;        // HSIOM PRT6 PORT_SEL0
        uint32_t gpio_prt18_cfg;    // GPIO PRT18 CFG (D0..D7 drive mode)

        /*
          Result of driving P6.5 from the CPU and sweeping every TCPWM
          COUNT_SEL encoding. count_sel_hits is a bitmask: bit n set means
          COUNT_SEL=n counted the edges we generated ourselves. This runs
          with the firmware live (no debugger halt), because halting stops
          the peripheral clock and made an earlier sweep report all zeros.
         */
        uint32_t count_sel_hits;
        uint32_t p65_sel_before;    // HSIOM PRT6 SEL1 value for P6.5

        /*
          Self-check for the sweep above. count_sel_hits is only meaningful
          if the counter provably counts at all, so the probe also counts a
          software-triggered run: selftest_sw_count must be non-zero or the
          whole sweep result is discarded as a broken measurement.
         */
        uint32_t selftest_sw_count;
    };

    static constexpr uint32_t report_magic = 0x4D543956UL;  // "MT9V"

    static Report _report;

    // 188x120 8-bit grayscale, from the reference driver.
    static constexpr uint16_t frame_width = 188;
    static constexpr uint16_t frame_height = 120;
    static constexpr uint32_t frame_buffer_size = uint32_t(frame_width) * frame_height;

    /*
      Called once from HAL_Infineon::run(), before the scheduler exists.
      Never blocks: it configures the pins/trigger/DMA, counts PCLK edges for
      a bounded window, fills the report and returns. Safe to call when the
      feature is disabled (it does nothing).
     */
    static void run_probe();

    static const Report &report();

    static Status status();

    // Always nullptr / 0 until a frame route is actually proven.
    static const uint8_t *frame_data();
    static uint32_t frame_size();
};
