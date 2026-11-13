#pragma once

#include "AP_HAL_Infineon.h"

/*
  MT9V034 parallel camera capture for the UluluDriveDayun CYT4BB7 board.

  Sources this file is derived from (all read, none copied blindly):

    - SeekFree CYT4BB7_Library, E8_camera example
      https://gitee.com/seekfree/CYT4BB7_Library.git
      libraries/zf_device/zf_device_mt9v03x.{c,h}: module command set, SCCB
      byte protocol, 188x120 window, TCPWM0 counter 59/60 usage.
      libraries/zf_driver/zf_driver_dma.c: the DMA path is entirely commented
      out; only the historical call shape survives, so nothing was taken from
      it except the knowledge that the vendor's own capture path is missing.
    - CYT4BB7_Air https://github.com/ZhangStudyLife/CYT4BB7_Air.git
      libraries/zf_device/zf_device_mt9v03x.c: same driver plus a frame
      callback that only invalidates the cache and memcpy's a buffer that no
      code fills.
    - Infineon AN228104, "Triggering P-DMA transfer by TCPWM timer": the group
      trigger route (TCPWM tr_out0 -> PERI TR_GR -> P-DMA trigger input) and
      the Cy_TrigMux_Connect() usage.
    - CYT4BB7 datasheet (Traveo II body high), Table 17-1/18-1: which trigger
      mux group and index carries a TCPWM tr_out0 to a P-DMA trigger input.
    - MT9V034 datasheet, Table 4: row and frame timing in pixel clocks.

  Board mapping, from docs/ref/Netlist_2026-10-11.txt and the V1.2.1 schematic:

    D0..D7  P18.0..P18.7   one byte per pixel, read as GPIO_PRT18.IN
    PCLK    P6.5           HSIOM select 10 = tcpwm[0].tr_one_cnt_in[6]
    VSY     P6.6           HSIOM select  0 = GPIO input, port 6 interrupt
    HREF    not routed on this connector, so there is no line valid signal
    P17.1/P17.2            SCCB SCL/SDA, bit-banged, never reassigned

  Capture chain (see MT9V034Capture.cpp for the register-level detail):

    P6.5 -> TCPWM0 counter 6 count input (trig 0, COUNT_SEL 2)
    counter 6 period 0 -> one overflow, hence one tr_out0 pulse, per PCLK edge
    tr_out0[6] -> PERI TR_GR[1].TR_CTL[0] -> PDMA0_TR_IN[8]
    DW0 channel 8, one byte per trigger, source GPIO_PRT18.IN
    descriptor chain discards the blanking edges so only active pixels land in
    the image buffer

  The blanking discard is the reason the image can be reconstructed without a
  line valid signal: Table 4 of the MT9V034 datasheet gives the row period in
  pixel clocks as R0x04 + R0x05, and the frame start blanking as R0x05 - 23,
  both of which are fixed once the window registers are programmed. Those
  numbers are only assumed to hold while the measured frame period agrees with
  them, which is what Status::READY requires; otherwise the DMA buffer is
  published as raw, unverified samples.

  Enable with HAL_MT9V034_CAPTURE_ENABLED=1 in the board hwdef.
 */

#ifndef HAL_MT9V034_CAPTURE_ENABLED
#define HAL_MT9V034_CAPTURE_ENABLED 0
#endif

class Infineon::MT9V034Capture {
public:
    enum class Status : uint8_t {
        DISABLED = 0,        // compiled out
        NO_CONTROL,          // SCCB or sensor provisioning failed
        NO_SYNC,             // sensor configured, no frame valid edge seen
        CAPTURE_TIMEOUT,     // armed, but the descriptor chain did not finish
        RAW_UNVERIFIED,      // chain finished, row model not confirmed
        READY,               // complete frame, row model matched the measurement
    };

    /*
      Sensor timing model. Every number is derived from the window registers
      this driver writes, using MT9V034 datasheet Table 4:

        A  = R0x04            active data time, in PIXCLK periods
        Q  = R0x05            horizontal blanking, in PIXCLK periods
        P1 = R0x05 - 23       frame start blanking
        P2 = 23               frame end blanking (fixed)
        V  = R0x06 * (A + Q) + 4
        F  = V + R0x03 * (A + Q)   total frame time

      row_pclk is one row period, lead_pclk the blanking between the frame
      valid edge and the first active pixel, chain_pclk the number of PCLK
      edges the descriptor chain consumes, and frame_pclk the number of edges
      between two frame valid edges. chain_pclk + P2 + V == frame_pclk.
     */
    struct Model {
        uint16_t col_size;    // R0x04, active columns
        uint16_t row_size;    // R0x03, sensor rows
        uint16_t hblank;      // R0x05, PIXCLK periods
        uint16_t vblank;      // R0x06, row periods
        uint16_t read_mode;   // R0x0D
        uint16_t row_pclk;    // col_size + hblank
        uint16_t lead_pclk;   // hblank - 23
        uint32_t chain_pclk;  // edges consumed by the descriptor chain
        uint32_t frame_pclk;  // edges between two frame valid edges
    };

    static Model model();

    /*
      Result of run_probe(), kept in RAM so it can be read over SWD without a
      console. Field order is mirrored by Tools/scripts/ululu_camera_probe.py
      and checked by Tools/scripts/ululu_camera_report_check.py.
     */
    struct Report {
        uint32_t version;             // report_version
        uint32_t status;              // Status
        uint32_t capture_attempts;
        uint32_t frames_completed;
        uint32_t frames_valid;
        uint32_t timeouts;

        // control path
        uint32_t sccb_addr_acked;
        uint32_t sccb_chip_id;
        uint32_t sccb_writes_attempted;
        uint32_t sccb_writes_failed;
        uint32_t sccb_readback_mismatch;
        uint32_t sensor_configured;

        // timing model as programmed
        uint32_t model_col_size;
        uint32_t model_row_size;
        uint32_t model_hblank;
        uint32_t model_vblank;
        uint32_t model_read_mode;
        uint32_t model_row_pclk;
        uint32_t model_lead_pclk;
        uint32_t model_chain_pclk;
        uint32_t model_frame_pclk;

        // measurements
        uint32_t pclk_hz;             // measured PCLK frequency
        uint32_t pclk_sample_count;   // counter 6 value used for pclk_hz
        uint32_t count_sel;           // COUNT_SEL written for the PCLK input
        uint32_t divider_index;       // 16-bit PERI divider used by counter 6
        uint32_t fv_edges;            // frame valid edges seen
        uint32_t fv_period_cycles;    // DWT cycles between the last two FV edges
        uint32_t measured_frame_pclk; // pclk_hz * fv period
        uint32_t frame_period_error_ppm; // signed, relative to model_frame_pclk

        // DMA
        uint32_t descriptors_built;
        uint32_t descriptors_completed;
        uint32_t dma_bytes_moved;
        uint32_t dma_cause;             // cy_en_dma_intr_cause_t; ACTIVE_CH_DISABLED (7)
                                        // is the normal completion signature here,
                                        // because the last descriptor disables the channel
        uint32_t chain_started_by_fv;   // 1 when a frame valid edge armed the chain

        // registers, for post-mortem without a disassembly
        uint32_t tcpwm_ctrl;
        uint32_t tcpwm_period;
        uint32_t dw0_ch_ctl;
        uint32_t dw0_ch_status;
        uint32_t trigmux_status;        // Cy_TrigMux_Connect() return value
        uint32_t hsiom_prt6_sel1;
        uint32_t gpio_prt6_cfg;
        uint32_t gpio_prt18_cfg;

        // first bytes of the buffer the chain wrote, for a quick sanity check
        uint32_t raw_head[4];
    };

    static constexpr uint32_t report_version = 2;
    static constexpr uint32_t report_magic = 0x4D543956UL;  // "MT9V"

    static Report _report;

    // 188x120 8-bit grayscale, from the reference driver's window.
    static constexpr uint16_t frame_width = 188;
    static constexpr uint16_t frame_height = 120;
    static constexpr uint32_t frame_buffer_size = uint32_t(frame_width) * frame_height;

    /*
      Bounded bring-up: configure the pins, the sensor and the capture chain,
      then attempt one frame. Never blocks for longer than capture_timeout_ms
      plus the sensor setup. Called once from HAL_Infineon::init().
     */
    static void run_probe();

    static const Report &report();
    static Status status();

    /*
      The captured image. Returns nullptr unless the last attempt produced a
      complete frame whose row model the measurement confirmed
      (status() == READY). The pointer stays valid for the life of the
      program; the buffer is owned by this driver and must not be freed.
     */
    static const uint8_t *frame_data();
    static uint32_t frame_size();

    /*
      The same buffer as written by the DMA chain, without the row model
      check. It is only meaningful when status() is RAW_UNVERIFIED or READY,
      and bytes_moved tells how much of it the chain actually filled. Bytes
      past bytes_moved are stale. This is raw sample data, not an image.
     */
    static const uint8_t *raw_data(uint32_t &bytes_moved);
};
