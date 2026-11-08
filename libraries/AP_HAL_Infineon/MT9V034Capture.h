#pragma once

#include "AP_HAL_Infineon.h"

/*
  Bring-up scaffold for the MT9V034 camera on the CYT4BB7 board.

  Board facts, verified from docs/ref/Netlist_2026-10-11.txt and the V1.2.1
  schematic page 5:

    D0..D7  P18.0..P18.7   (GPIO port read, whole byte at once)
    PCLK    P6.5           HSIOM function 10 = TCPWM0_TR_ONE_CNT_IN6
    VSY     P6.6           HSIOM function 10 = TCPWM0_TR_ONE_CNT_IN7
    HREF    not connected
    P17.1/P17.2            camera UART RX/TX, must stay UART (no rework)

  The count-input encoding, established from the PDL sources rather than by
  guessing:

  - cyhal_xmc7100_144_teqfp.c maps a pin to a counter with
    cyhal_resource_pin_mapping_t {block_num, channel_num, pin, hsiom}.
    P6.5 is {0, 6, P6_5, P6_5_TCPWM0_TR_ONE_CNT_IN6}: TCPWM0, counter 6.
  - cy_tcpwm.h defines CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2,
    with TCPWM_TR_ONE_CNT_NR = 3 on this part. The value written to
    COUNT_SEL is therefore 2 + n, i.e. 8 for tr_one_cnt_in[6].
  - tr_one_cnt_in[] is a mux destination only (72 entries in
    xmc7100_config.h, all "to tcpwm[0].tr_one_cnt_in[n]", none as a source),
    so the pin reaches the counter without any Cy_TrigMux_Connect call.

  The earlier attempt failed for a measurement reason, not a hardware one:
  it reprogrammed P6.5's HSIOM to plain GPIO in order to drive the pin from
  the CPU, which disconnects tr_one_cnt_in[6] and makes the counter
  genuinely unable to see anything. This version never touches P6.5's
  alternate function.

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
        uint32_t pclk_count;        // TCPWM0 counter 6 value after the window
        uint32_t dw0_trigger_seen;  // 1 if the DW0 channel descriptor ran
        uint32_t dma_moved;         // bytes the DW0 channel reported
        uint32_t port18_sample;     // raw GPIO_PRT18 IN during the window
        uint32_t vsy_level;         // GPIO_PRT6 IN bit 6 (VSY)
        uint32_t tcpwm_ctrl;        // TCPWM0 counter 6 CTRL
        uint32_t tcpwm_period;      // TCPWM0 counter 6 PERIOD
        uint32_t dw0_ctrl;          // DW0 channel CTRL
        uint32_t hsiom_prt6;        // HSIOM PRT6 PORT_SEL1 (holds P6.5)
        uint32_t gpio_prt18_cfg;    // GPIO PRT18 CFG (D0..D7 drive mode)

        /*
          Counter self-test. The counter is briefly driven by its own
          peripheral clock (COUNT_SEL = 1 -> logic 1, LEVEL mode) so it
          counts without any pin. If this is zero the counter itself is not
          running and pclk_count proves nothing.
         */
        uint32_t selftest_sw_count;

        /*
          Diagnostics for the self-test: the Init return code, the CTRL value
          read back right after enabling, and the value after a longer wait.
          A zero counter with a valid CTRL means the counter is enabled but
          has no clock; a zero CTRL means the write did not stick.
         */
        uint32_t selftest_init_status;
        uint32_t selftest_ctrl;
        uint32_t selftest_count_long;

        /*
          Control experiment: the same PDL sequence run on counter 20, which
          no driver uses. If control_count moves while selftest_count_long
          stays zero, the fault is specific to counter 6 rather than to the
          probe code.
         */
        uint32_t control_count;
        uint32_t control_ctrl;
        uint32_t control_init_status;
        uint32_t control_count_late;

        /*
          Raw P6.6 (VSY) level sampled repeatedly over the window, as a
          bitmask of the distinct levels seen: bit0 = a low was seen, bit1 = a
          high was seen. A constant value means the sensor never started a
          frame, which is what a camera that has not been configured over SCCB
          looks like.
         */
        uint32_t vsy_levels_seen;

        /*
          SCCB result. sccb_addr_acked is the ninth-clock SDA sample on the
          address byte; it is the only immediate sign that anything is on the
          bus, because SCCB does not report address misses reliably.
          sccb_chip_version is register 0x00 of the sensor.
         */
        uint32_t sccb_addr_acked;
        uint32_t sccb_chip_version;
        uint32_t sccb_row_start;
        uint32_t sccb_version_reread;
        uint32_t sccb_col_start;
        uint32_t sccb_row_size;
        uint32_t sccb_idle_scl;
        uint32_t sccb_idle_sda;

        /*
          COUNT_SEL sweep against the real PCLK. count_sel_hits counts how many
          of the 256 encodings made the counter advance, count_sel_hit_mask
          records which of the first 32 did, and count_sel_first_hit is the
          first working encoding (0xFFFFFFFF when none worked). The SDK's
          CY_TCPWM_INPUT_TRIG() cannot express tr_one_cnt_in[6] on this part,
          so the encoding has to be found empirically.
         */
        uint32_t count_sel_hits;
        uint32_t count_sel_hit_mask;
        uint32_t count_sel_first_hit;

        /*
          SCCB address scan. sccb_scan_count is how many 7-bit addresses
          acknowledged, sccb_scan_addrs lists the first eight of them, and
          sccb_scan_stuck_low is set when SDA was already low before a probe,
          which invalidates the rest of the scan.
         */
        uint32_t sccb_scan_count;
        uint32_t sccb_scan_addrs[8];
        uint32_t sccb_scan_stuck_low;

        /*
          16-bit chip ID, assembled as [0x00] << 8 | [0xF0] the way the
          reference driver does. Valid MT9V034 values are 0x1324, 0x1311 and
          0x1313.
         */
        uint32_t sccb_chip_id;

        /*
          Result of the write path, one flag per register. A zero means the
          address byte was not acknowledged, so the value never reached the
          sensor. readback_row_size / readback_col_size are what the sensor
          reports after the window was programmed, which catches a write that
          was acknowledged but ignored.
         */
        uint32_t sccb_write_attempted;
        uint32_t sccb_write_unlock;
        uint32_t sccb_write_soft_reset;
        uint32_t sccb_write_row_start;
        uint32_t sccb_write_col_start;
        uint32_t sccb_write_row_size;
        uint32_t sccb_write_col_size;
        uint32_t sccb_write_chip_ctrl;
        uint32_t sccb_readback_row_size;
        uint32_t sccb_readback_col_size;
        uint32_t sccb_write_read_mode;
        uint32_t sccb_readback_read_mode;
        uint32_t sccb_write_hblank;
        uint32_t sccb_write_vblank;
        uint32_t sccb_write_shutter;
        uint32_t sccb_write_exposure;
        uint32_t sccb_readback_hblank;
        uint32_t sccb_readback_shutter;

        /*
          Result of the CPU polled capture. poll_samples is how many bytes were
          stored, poll_distinct is how many different byte values appeared,
          poll_min / poll_max bound the observed range, and poll_transitions
          counts how often the byte changed between consecutive samples. A
          live bus produces many transitions; a stuck or floating one produces
          very few.
         */
        uint32_t poll_samples;
        uint32_t poll_distinct;
        uint32_t poll_min;
        uint32_t poll_max;
        uint32_t poll_transitions;

        /*
          Measured sampling rate of the poll loop in kHz. If this is below the
          pixel clock (6670 kHz) the loop aliased and the captured bytes cannot
          correspond to consecutive pixels.
         */
        uint32_t poll_khz;
        uint32_t sccb_id_ok_after_reset;
        uint32_t sccb_id_after_reset;

        /*
          Number of distinct values seen on P18 while VSY was low, and the
          PCLK-derived counter sampled on each VSY edge. These are the only
          fields that can show real camera activity.
         */
        uint32_t port18_distinct;
        uint32_t pclk_at_vsy_low;
        uint32_t pclk_at_vsy_high;
    };

    static constexpr uint32_t report_magic = 0x4D543956UL;  // "MT9V"

    static Report _report;

    /*
      Buffer for poll_capture(). Sized for a whole frame at full resolution so
      a captured frame can be inspected without truncation.
     */
    static constexpr uint32_t poll_buffer_size = 16384;
    static uint8_t _poll_buffer[poll_buffer_size];
    static uint32_t _poll_len;

    // 188x120 8-bit grayscale, from the reference driver.
    static constexpr uint16_t frame_width = 188;
    static constexpr uint16_t frame_height = 120;
    static constexpr uint32_t frame_buffer_size = uint32_t(frame_width) * frame_height;

    /*
      Called from a scheduler task once the vehicle is up. Never blocks: it
      configures the count input, samples for a bounded window, fills the
      report and returns. Safe to call when the feature is disabled.
     */
    static void run_probe();

    /*
      Poll P18 directly, with no hardware trigger.

      P6.5 carries a 6.67 MHz PIXCLK and PRT6.IN can see it toggling, but no
      COUNT_SEL encoding makes TCPWM0 counter 6 count it, and FRAME_VALID
      never pulses, so there is no hardware event to hang a DMA off. This
      path reads the parallel port from the CPU instead.

      The CPU runs at 250 MHz, so there are about 37 CPU cycles per pixel at
      6.67 MHz. A tight read loop is roughly 5 cycles, giving about 7x
      oversampling, which is enough to decimate back to one sample per pixel.

      What this cannot do is align to a pixel boundary: without PCLK the code
      does not know where a pixel starts, so a captured line may be shifted by
      a fraction of a pixel and consecutive captures may not line up. That is
      acceptable for the question this answers - is there image data on the
      bus at all - and it is not a substitute for a triggered capture.

      Returns the number of samples stored, and fills the report fields that
      describe what was seen.
     */
    static uint32_t poll_capture(uint8_t *dest, uint32_t dest_len);

    static const Report &report();

    static Status status();

    // Polled samples from the last poll_capture(), nullptr until then.
    static const uint8_t *frame_data();
    static uint32_t frame_size();
};
