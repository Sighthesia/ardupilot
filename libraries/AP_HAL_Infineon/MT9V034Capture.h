#pragma once

#include "AP_HAL_Infineon.h"

/*
  MT9V034 parallel camera capture for the UluluDriveDayun CYT4BB7 board.

  Sources this file is derived from (all read, none copied blindly):

    - SeekFree CYT4BB7_Library, E8_camera example
      https://gitee.com/seekfree/CYT4BB7_Library.git
      libraries/zf_device/zf_device_mt9v03x.{c,h}: module command set, SCCB
      byte protocol and window sizes. libraries/zf_driver/zf_driver_dma.c has
      the whole DMA path commented out, so only the call shape survives.
    - CYT4BB7_Air https://github.com/ZhangStudyLife/CYT4BB7_Air.git
      Same driver plus a frame callback that invalidates the cache and copies
      a buffer no code fills.
    - Infineon AN228104, "Triggering P-DMA transfer by TCPWM timer", for the
      group trigger route and the Cy_TrigMux_Connect() usage.
    - CYT4BB7 datasheet Table 17-1/18-1: which trigger mux group and index
      carries a TCPWM tr_out0/tr_out1 to a P-DMA trigger or a counter input.
    - MT9V034 datasheet Table 4: row and frame time in *master clocks*, plus
      Figure 32 for what column binning does to the readout.

  Board mapping, from docs/ref/Netlist_2026-10-11.txt and the V1.2.1 schematic:

    D0..D7  P18.0..P18.7   one byte per pixel, read as GPIO_PRT18.IN
    PCLK    P6.5           HSIOM select 10 = tcpwm[0].tr_one_cnt_in[6]
    VSY     P6.6           HSIOM select 11 = tcpwm[0].tr_one_cnt_in[7]
    HREF    not routed on this connector, so there is no line valid signal
    P17.1/P17.2            SCCB SCL/SDA, bit-banged, never reassigned

  Capture chain:

    P6.5 -> counter 2 count input (slot 0), period 0: one tr_out0 pulse per
            PCLK edge. Counter 2, not counter 6: the one-to-one trigger index is
            not the counter number - `tr_one_cnt_in[n]` belongs to counter n/3 -
            and that was measured on the board.
    counter 2 tr_out0[2] -> trigger mux group 1 -> PDMA0_TR_IN[8]
            -> DW0 channel 8, one byte per edge
    P6.6 sits on the same counter's slot 1 and its level tracks the frame valid
            pin, but that pin never asserts on this module, so the counter is
            started from software and runs free; see configure_pclk_counter().

  What this driver does *not* claim:

  The MT9V034 has no line valid signal on this connector, so nothing
  hardware-observable marks the first pixel of a row. The row period is
  exactly R0x04+R0x05 master clocks, which is a whole number of PIXCLK
  periods, so rows cannot drift relative to each other; but the frame start
  blanking P1 = R0x05-23 master clocks is generally *not* a whole number of
  PIXCLK periods, so how many PIXCLK edges elapse between the frame valid
  edge and the first valid pixel is known only to within one edge. That one
  edge cannot be resolved from the datasheet or from the registers, so no
  capture can be declared a valid image: every capture is raw sample data and
  Status::READY is unreachable until someone calibrates that offset on the
  bench. The API reflects that - there is no "give me the image" accessor,
  only raw access with an explicit completeness result.

  Enable with HAL_MT9V034_CAPTURE_ENABLED=1 in the board hwdef.
 */

#ifndef HAL_MT9V034_CAPTURE_ENABLED
#define HAL_MT9V034_CAPTURE_ENABLED 0
#endif

/*
  One bounded capture at boot, so a bring-up build leaves a report behind
  without a console. Default off: bring-up itself always runs, but a flight
  build should not block the main task for a frame. The UluluDriveDayun hwdef
  turns it on for bench work, where that is the whole point.
 */
#ifndef HAL_MT9V034_BOOT_CAPTURE
#define HAL_MT9V034_BOOT_CAPTURE 0
#endif

/*
  Bench-only sensor determinism run at boot: three captures with the sensor's
  own test pattern (R0x7F) - a fixed byte, then each gray shade - analysed
  against what the pattern must produce, then R0x7F restored to off and read
  back. Default off. A flight build must never see it, because it replaces the
  image with a generated one for the duration.
 */
#ifndef HAL_MT9V034_BOOT_TEST_PATTERN
#define HAL_MT9V034_BOOT_TEST_PATTERN 0
#endif

class Infineon::MT9V034Capture {
public:
    enum class Status : uint8_t {
        DISABLED = 0,        // compiled out
        NO_CONTROL,          // SCCB or sensor provisioning failed
        NO_SYNC,             // sensor configured, no frame valid edge seen
        CAPTURE_TIMEOUT,     // armed, but the chain did not finish
        RAW_UNVERIFIED,      // raw samples captured; the row origin is unproven
    };

    /*
      Why the control path stopped. Reported so a failure does not need a
      disassembly: the register byte in report.control_failed_reg says which
      access failed.
     */
    enum class ControlError : uint8_t {
        NONE = 0,
        NO_ACK,              // no acknowledge on an SCCB byte
        BUS_STUCK,           // SDA or SCL did not idle high
        CHIP_ID,             // the 16-bit chip ID is not an MT9V034 value
        READBACK_MISMATCH,   // a window register read back as something else
        DISABLED,            // camera compiled out: no SCCB path exists
    };

    /*
      R0x7F test pattern, from the register's bit layout (see
      REG_TEST_PATTERN in the implementation). FIXED makes every pixel the
      same byte, so the capture is known exactly per sample; the three GRAY
      patterns make the value depend on one axis, so the row period and the
      row boundary become visible in the data itself, with no instrument.
     */
    enum class TestPattern : uint8_t {
        OFF = 0,
        FIXED,           // USE_DATA: every pixel is fixed_value
        GRAY_VERTICAL,
        GRAY_HORIZONTAL,
        GRAY_DIAGONAL,
    };

    /*
      The byte a FIXED pattern must produce. R0x7F carries a 10-bit value;
      0x155 is 0b0101010101, which is 0x55 whether the module drives the low
      eight bits or the top eight, so a result other than 0x55 is evidence of
      a bit-order or bit-drop fault rather than of the value chosen here.
     */
    static constexpr uint16_t fixed_pattern_value = 0x155;
    static constexpr uint8_t fixed_pattern_byte = 0x55;

    /*
      Sensor timing model, derived from MT9V034 datasheet Table 4 and
      Figure 32. All datasheet timing is in master clocks; PIXCLK is the
      master clock divided by the column binning factor, so every number below
      is in PIXCLK periods except the ones suffixed _master.

      A = R0x04 is the window width in *sensor* columns. With column bin 4
      eight sensor columns become two output pixels (Figure 32), so the output
      is 188 columns wide for a 752 column window; treating R0x04 as the
      output width and capturing 188 edges would take one quarter of a row.
     */
    struct Model {
        uint16_t window_cols;       // R0x04, sensor columns
        uint16_t window_rows;       // R0x03, rows (row binning off)
        uint16_t hblank_master;     // R0x05, master clocks
        uint16_t vblank_rows;       // R0x06, row periods
        uint16_t read_mode;         // R0x0D
        uint8_t column_bin;         // 2 or 4, from R0x0D

        uint16_t output_cols;       // window_cols / column_bin
        uint16_t output_rows;       // window_rows
        uint16_t row_pclk;          // (R0x04 + R0x05) / column_bin
        uint16_t lead_pclk;         // floor((R0x05 - 23) / column_bin)
        uint8_t lead_uncertainty;   // 1: the lead is known only to +-1 edge
        uint32_t chain_pclk;        // PCLK edges the descriptor chain consumes
        uint32_t frame_pclk;        // PCLK edges in one frame period
    };

    static Model model();

    /*
      One capture attempt, kept in RAM for read-back over SWD. Field order is
      mirrored by Tools/scripts/ululu_camera_probe.py and checked by
      Tools/scripts/ululu_camera_report_check.py.
     */
    struct Report {
        uint32_t version;              // report_version
        uint32_t status;               // Status
        uint32_t control_error;        // ControlError
        uint32_t control_failed_reg;   // register byte of the failing access

        // control path
        uint32_t sccb_attempts;
        uint32_t sccb_failures;
        uint32_t chip_id;
        uint32_t sensor_configured;

        // sensor window as programmed and as read back
        uint32_t window_cols;
        uint32_t window_rows;
        uint32_t hblank;
        uint32_t vblank;
        uint32_t read_mode;
        uint32_t chip_control;
        uint32_t readback_cols;
        uint32_t readback_rows;
        uint32_t readback_hblank;
        uint32_t readback_vblank;
        uint32_t readback_read_mode;

        // derived timing, in PIXCLK periods
        uint32_t output_cols;
        uint32_t output_rows;
        uint32_t row_pclk;
        uint32_t lead_pclk;
        uint32_t lead_uncertainty;
        uint32_t chain_pclk;
        uint32_t frame_pclk;

        // measurements
        uint32_t pclk_hz;
        uint32_t pclk_counts[8];   // elapsed DWT cycles per PCLK window
        uint32_t count_sel;
        uint32_t divider_index;
        uint32_t fv_edges;
        uint32_t fv_period_cycles;
        uint32_t measured_frame_pclk;   // diagnostic only, see below
        uint32_t frame_period_ppm;      // signed; proves nothing about alignment

        // capture
        uint32_t seq;                  // completed captures since boot
        uint32_t descriptors_built;
        uint32_t dma_irq_count;
        uint32_t dma_cause;
        uint32_t dma_curr_ptr;
        uint32_t dma_ch_ctl;
        uint32_t dma_bytes_moved;      // 0 while completeness is unproven
        uint32_t dma_complete;         // 1 only with terminal-descriptor evidence
        uint32_t capture_cycles;       // counter enable to terminal descriptor

        // registers, for a post-mortem without a disassembly
        uint32_t tcpwm_ctrl;
        uint32_t tcpwm_period;
        uint32_t trigmux_status;       // Cy_TrigMux_Connect() for the PCLK
                                       // to P-DMA route
        uint32_t hsiom_prt6_sel1;
        uint32_t gpio_prt6_cfg;
        uint32_t gpio_prt18_cfg;

        /*
          Deterministic DMA self-test. The descriptor chain is rebuilt with a
          RAM ramp as the source and the same PCLK trigger, so the destination
          must be exactly 0,1,2,...255,0,1,...

          What that does and does not prove, because an earlier revision of
          this file claimed too much. The source is a RAM array, not the
          sensor, and PCLK runs continuously, so the chain always finishes and
          the ramp always arrives complete however many edges were lost on the
          way: the array is a function of the element count, and a lost trigger
          is made up by a later edge. All it establishes is that the chain
          executed its 512 elements, terminated at the sentinel and copied the
          bytes faithfully - not that one trigger per PCLK edge was delivered.
          The per-edge question is answered by capture_pclk_hz against the
          measured pixel clock, and by the row structure of a real capture.
         */
        uint32_t selftest_ok;          // 1 when every element matched
        uint32_t selftest_moved;       // elements the chain reported
        uint32_t selftest_mismatch;    // first mismatching index, 0xffffffff when none
        uint32_t selftest_expected;
        uint32_t selftest_observed;

        /*
          Sensor-side determinism, from the R0x7F test pattern. Every field
          here is a measurement of the captured bytes, never of the model.

          pattern_written/readback/error describe the FIXED step, not the
          last access of the run: the restore happens afterwards and would
          otherwise overwrite the only access whose produced bytes are known.
          The two read-backs together also say whether the register echoes at
          all - a sensor that answers every value with one constant reads the
          same in both fields.
         */
        uint32_t pattern_written;      // value written to R0x7F for FIXED
        uint32_t pattern_readback;     // R0x7F as read back after that write
        uint32_t pattern_restored;     // 1 when R0x7F read back as 0 after the run
        uint32_t pattern_error;        // ControlError of the FIXED R0x7F access
        uint32_t pattern_restore_readback;  // R0x7F as read back after the restore
        uint32_t pattern_pretest_readback;  // R0x7F as read after the sensor
                                            // reset, before any pattern write

        uint32_t fixed_captured;       // 1 when the FIXED capture completed
        uint32_t fixed_mismatches;     // frame bytes that are not fixed_pattern_byte
        uint32_t fixed_first_bad;      // index of the first, 0xffffffff when none
        uint32_t fixed_observed;       // byte at fixed_first_bad
        uint32_t fixed_gap;            // smallest distance between two mismatch
                                       // runs: the blanking leak period, 0 when
                                       // fewer than two runs were seen

        uint32_t gray_v_captured;
        uint32_t gray_h_captured;
        uint32_t pattern_last;         // TestPattern value in the buffer now

        /*
          Completion time against an independent reference. capture_pclk_hz is
          chain_pclk divided by the DWT cycle count from arming to the
          terminal descriptor, so it is the rate the chain actually consumed
          edges at; a value below pclk_hz is a trigger shortfall. Its
          resolution is bounded by the arm latency, which is not measured, so
          it detects a systematic loss of roughly a thousand ppm and up, not
          a single lost edge. For the absolute answer, measure the row period
          in a captured pattern: Tools/scripts/ululu_camera_probe.py recovers
          it from the shade captures and reports it against row_pclk.
         */
        /*
          Per-element cost of the transfer itself, measured separately from the
          frame path: the same PCLK trigger, the same engine, 2048 elements,
          once from RAM and once from the GPIO data port. Equal times mean the
          trigger path or the engine sets the rate; a much faster RAM run means
          the peripheral read is the cost. moved is zero when the run did not
          finish inside its bound, so a timeout cannot look like a rate.
         */
        /*
          Constant-1 control windows: the same loop with the counter's count
          input tied to logic 1 in level mode, so it counts its own clock. If
          these complete, the multi-window loop itself runs; without that, a zero
          in a PCLK window says nothing about the sensor. Elapsed cycles per
          window, and the count target each window waits for.
         */
        uint32_t pclk_ctrl_cycles[8];
        uint32_t pclk_window_target;

        uint32_t rate_ram_moved;
        uint32_t rate_ram_cycles;
        uint32_t rate_gpio_moved;
        uint32_t rate_gpio_cycles;
        /*
          Whether the benchmark chain actually covered what was asked for.
          capacity is what the descriptors cover, complete is terminal evidence
          (COMPLETION, channel disabled, current pointer zero), verified is the
          RAM byte compare and guard_ok the untouched bytes past the payload.
          moved is zero unless those agree, so a short chain cannot look like a
          fast one.
         */
        uint32_t rate_ram_capacity;
        uint32_t rate_ram_complete;
        uint32_t rate_ram_verified;
        uint32_t rate_ram_guard_ok;
        uint32_t rate_gpio_capacity;
        uint32_t rate_gpio_complete;

        /*
          A continuous run of PCLK edges stored without any row cropping, so the
          row period can be measured on the sample stream itself instead of on a
          crop that already assumed one. raw_elements is zero when the run did
          not finish; the bytes are not an image and are never published as one.
         */
        uint32_t raw_elements;
        uint32_t raw_cycles;
        uint32_t raw_capacity;
        uint32_t raw_complete;
        /*
          Signal check. The verified 16384-sample stream was essentially constant
          (8 distinct values, mean 0.1), which is a scene/exposure question, not a
          transport one: the reference table programs exposure 400 and gain 32.
          One more capture is taken with a longer exposure, the register is read
          back both times and restored afterwards, and the mean and peak of both
          streams are reported so "the data lines carry real pixels" is a
          measurement.
         */
        uint32_t exposure_readback;
        uint32_t exposure_long_readback;
        uint32_t exposure_restored;
        uint32_t raw_mean_short;
        uint32_t raw_max_short;
        uint32_t raw_mean_long;
        uint32_t raw_max_long;

        /*
          Phase and bit-mapping controls.

          The reference writes R0x72 = 0x10, which the Linux mt9v032 driver
          defines for the MT9V034 as PIXEL_CLOCK_INV_PXL_CLK - the sensor's pixel
          clock is inverted relative to its default. Sampling on the rising edge
          of the pin was never verified against that, so the same capture is
          taken on both edges with everything else identical. The fixed pattern
          is then used twice with complementary values (data 0x155 -> byte 0x55,
          data 0x2AA -> byte 0xAA) so a bit that is stuck or misplaced shows up
          as a value that matches neither, instead of one anomalous byte being
          read as a single bad line.
         */
        uint32_t raw_rise_mean;
        uint32_t raw_rise_peak;
        uint32_t raw_rise_distinct;
        uint32_t raw_fall_mean;
        uint32_t raw_fall_peak;
        uint32_t raw_fall_distinct;
        uint32_t pat_a_readback;        // R0x7F after writing 0x2555 (byte 0x55)
        uint32_t pat_a_value_rise;      // dominant sample, rising edge
        uint32_t pat_a_value_fall;      // dominant sample, falling edge
        uint32_t pat_b_readback;        // R0x7F after writing 0x26AA (byte 0xAA)
        uint32_t pat_b_value_rise;
        uint32_t pat_b_value_fall;
        uint32_t pat_restore_readback;

        /*
          Isolated trigger bench. With the camera route released, N software
          trigger pulses are sent into the same channel and the destination is
          inspected after each one, so "one pulse moves one element" is a
          measurement rather than a reading of the configuration. changed* is
          the number of destination bytes that differ from the prefill after
          that many pulses; pause is the same count after a wait with no pulse.
          ctl/xctl/yctl are the descriptor words as they sit in memory, so the
          trigger and loop configuration is visible with its real bit values.
         */
        uint32_t pulse_1d_ctl;
        uint32_t pulse_1d_xctl;
        uint32_t pulse_1d_yctl;
        uint32_t pulse_1d_changed0;
        uint32_t pulse_1d_changed1;
        uint32_t pulse_1d_changed2;
        uint32_t pulse_1d_changed17;
        uint32_t pulse_1d_pause;
        uint32_t pulse_ch_ctl;
        uint32_t pulse_desc_size;
        /* Differential controls: how much moves with no software pulse when the
           camera route is connected, first with the counter stopped and then
           with it running. Both should be zero if the trigger really is a pulse
           stream; anything else identifies which part asserts the line. */
        uint32_t pulse_route_idle_changed;
        uint32_t pulse_counter_changed;
        /* Negative control: the counter started with its count input tied to
           logic 0, so it cannot produce count events. Expected to move nothing;
           anything else would mean the channel is not driven by the counter. */
        uint32_t neg_control_moved;

        uint32_t capture_pclk_hz;
        uint32_t capture_rate_ppm;     // signed; capture_pclk_hz against pclk_hz

        uint32_t raw_head[4];
    };

    static constexpr uint32_t report_version = 15;
    static constexpr uint32_t report_magic = 0x4D543956UL;  // "MT9V"

    static Report _report;

    // Output frame size: 188x120 8-bit grayscale.
    static constexpr uint16_t frame_width = 188;
    static constexpr uint16_t frame_height = 120;
    static constexpr uint32_t frame_buffer_size = uint32_t(frame_width) * frame_height;

    /*
      Bring-up only: pins, SCCB, sensor window, pixel clock measurement, the
      capture chain and the trigger routes. Leaves the DMA idle. With
      HAL_MT9V034_BOOT_CAPTURE it is followed by one bounded capture.

      Called once from HAL_Infineon::init(), before vTaskStartScheduler(), so
      it must not block on anything the scheduler owns; its longest wait is
      the sensor settle timeout.
     */
    static void run_probe();

    /*
      Explicit capture. Arms the chain, waits for a frame valid edge to start
      it in hardware, and waits for the terminal descriptor, all bounded by
      timeout_us. Returns RAW_UNVERIFIED when a full buffer of samples was
      moved but the row origin is unproven (always, see the file comment),
      CAPTURE_TIMEOUT when either wait expired, NO_SYNC when no frame valid
      edge arrived, and NO_CONTROL when bring-up never succeeded.

      Safe to call repeatedly; only the call itself starts a capture.
     */
    static Status capture(uint32_t timeout_us);

    /*
      Write R0x7F, read it back and report the ControlError of that access.
      readback is the register as it reads after the write, so a sensor that
      accepts a write and discards it cannot look like success. TestPattern::OFF
      writes zero. The window registers are not touched.
     */
    static ControlError set_test_pattern(TestPattern pattern, uint16_t &readback);

    /*
      Bench-only: capture with FIXED, GRAY_VERTICAL and GRAY_HORIZONTAL, then
      restore R0x7F and read it back. Each capture is bounded by the caller's
      timeout and the results land in the pattern_* report fields. It requires
      a successful bring-up; with none it records nothing and returns. This is
      what HAL_MT9V034_BOOT_TEST_PATTERN runs.

      A read-back mismatch does not stop a step: the register echo and the
      pixels the sensor produces are two separate measurements, and a sensor
      that does not echo R0x7F can still act on it. Only an SCCB transfer that
      failed outright skips the step, because then nothing was programmed.
     */
    static void run_pattern_bench(uint32_t timeout_us);

    static const Report &report();
    static Status status();

    /*
      Raw DMA samples from the last completed capture.

      raw_size() is the number of bytes the chain demonstrably wrote: it is
      frame_buffer_size only when the terminal descriptor fired and the
      channel status agrees, and 0 otherwise. Bytes past that are stale and
      copy_raw() will not hand them out.
     */
    static const uint8_t *raw_data(uint32_t &bytes_moved);

    /*
      Bounded copy of the raw samples. Returns the number of bytes copied,
      which is min(raw_size(), max_len) and never more than the frame buffer.
      Returns 0 for a null destination or a zero length.
     */
    static uint32_t copy_raw(uint8_t *dest, uint32_t max_len);
};
