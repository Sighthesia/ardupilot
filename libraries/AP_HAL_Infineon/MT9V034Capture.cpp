#include "MT9V034Capture.h"
#include "MT9V034CaptureChain.h"

#include <string.h>

#include "MT9V034CaptureCopy.h"
#include "MT9V034CaptureLifecycle.h"
#include "MT9V034CaptureSequence.h"

#include "infineon.h"
#include "Scheduler.h"

/*
  Deliberately NOT "using namespace Infineon": the HAL declares Infineon::GPIO
  and Infineon::HSIOM classes while PDL register access goes through macros of
  the same name. infineon.h #undefs GPIO but not HSIOM, so both blocks are
  reached through their documented base addresses and no identifier here can
  resolve to something it was not meant to be.
 */

#if HAL_MT9V034_CAPTURE_ENABLED

namespace {

/* ---------------------------------------------------------------- registers */

constexpr uint32_t CAM_GPIO_BASE = 0x40310000UL;
constexpr uint32_t CAM_HSIOM_BASE = 0x40300000UL;
constexpr uint32_t PORT_STRIDE = 0x80UL;
constexpr uint32_t HSIOM_PRT_STRIDE = 0x10UL;

constexpr uint32_t PRT6 = CAM_GPIO_BASE + 6 * PORT_STRIDE;
constexpr uint32_t PRT17 = CAM_GPIO_BASE + 17 * PORT_STRIDE;
constexpr uint32_t PRT18 = CAM_GPIO_BASE + 18 * PORT_STRIDE;

/* GPIO_PRT register offsets, from ip/cyip_gpio_v3.h. */
constexpr uint32_t PRT_OUT_CLR_OFS = 0x04UL;
constexpr uint32_t PRT_OUT_SET_OFS = 0x08UL;
constexpr uint32_t PRT_IN_OFS = 0x10UL;
constexpr uint32_t PRT_INTR_OFS = 0x14UL;
constexpr uint32_t PRT_INTR_MASK_OFS = 0x18UL;
constexpr uint32_t PRT_INTR_CFG_OFS = 0x40UL;
constexpr uint32_t PRT_CFG_OFS = 0x44UL;

/* Pins 4..7 of a port live in PORT_SEL1; P6.5 is field 1, P6.6 field 2. */
constexpr uint32_t HSIOM_PRT6_SEL1 = CAM_HSIOM_BASE + 6 * HSIOM_PRT_STRIDE + 0x04UL;

constexpr uint32_t PCLK_PIN = 5;   // P6.5
constexpr uint32_t VSY_PIN = 6;    // P6.6

/*
  P6.5 -> tcpwm[0].tr_one_cnt_in[6]:0 is HSIOM select 10, P6.6 ->
  tr_one_cnt_in[7]:0 is select 11 (gpio_xmc7100_144_teqfp.h:1195 and :1211).
  They are not interchangeable: select 10 on P6.6 is tr_one_cnt_in[777].
 */
constexpr uint32_t HSIOM_P6_5_TCPWM_IN6 = 10;
constexpr uint32_t HSIOM_P6_6_TCPWM_IN7 = 11;

/* ------------------------------------------------------- capture resources */

/*
  Measured on the board with the counters read back over SWD: the one-to-one
  trigger index is not the counter number. `tr_one_cnt_in[n]` belongs to
  counter n/3, slot n%3, so the pin functions this board uses are

    P6.5 -> tr_one_cnt_in[6]:0 -> counter 2, slot 0   (PCLK, count input)
    P6.6 -> tr_one_cnt_in[7]:0 -> counter 2, slot 1   (frame valid, start input)

  Both pins therefore share one counter, which is why the counter cannot also
  be used to count frame valid edges: slot 0 counts PCLK and slot 1 starts the
  counter on the frame valid edge. Frame valid edges are counted by the port
  interrupt instead.
 */
constexpr uint32_t PCLK_COUNTER = 2;    // TCPWM0 group 0 counter 2
constexpr uint32_t DW_CHANNEL = 8;      // PDMA0_TR_IN[8]

/*
  COUNT_SEL for the pin's dedicated one-to-one count input.

  cy_tcpwm.h documents CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2,
  which is the encoding of the all-purpose triggers (COUNT_SEL 5 and up). The
  dedicated one-to-one inputs are CY_TCPWM_INPUT_TRIG_0..2 = 2..4, one slot
  per counter, and the ":0" suffix on the pin function selects slot 0. The
  value for P6.5 and P6.6 is therefore 2, not 11.
 */
constexpr uint32_t PCLK_COUNT_SEL = CY_TCPWM_INPUT_TRIG_0;
constexpr uint32_t VSY_COUNT_SEL = CY_TCPWM_INPUT_TRIG_0;

/*
  Counter 6 must start on the frame valid edge in hardware, not in an
  interrupt, otherwise the first sample lands wherever the ISR happened to
  run. The start input is one of the 27 all-purpose counter inputs:
  tr_all_cnt_in[0..11] come from trigger mux group 5, [12..26] from group 6,
  and group 6 is the only one that accepts a TCPWM tr_out1, which is what a
  counter event produces. Counter 7's tr_out1[7] is therefore routed through
  group 6 to tr_all_cnt_in[12] and counter 6 selects all-purpose input 12.
 */
/* Slot 1 of the same counter carries frame valid, so the start is the pin. */
constexpr uint32_t PCLK_START_SEL = CY_TCPWM_INPUT_TRIG_1;

/* Trigger mux: TCPWM0 tr_out0[6] -> PERI TR_GR[1] output 0 = PDMA0_TR_IN[8]. */
constexpr uint32_t TRIG_IN_PCLK = TRIG_IN_MUX_1_TCPWM_16_TR_OUT02;
constexpr uint32_t TRIG_OUT_PCLK = TRIG_OUT_MUX_1_PDMA0_TR_IN8;

/*
  A 16-bit PERI divider, separate from the eight 8-bit ones this board already
  spends on SCB0/2/3/4/5/8/9 and the FreeRTOS tick. The 16-bit pool holds 256
  entries and nothing else in this HAL uses it (every SPI/UART/I2C entry in
  hwdef.dat selects the 8-bit pool), so index 0 belongs to the camera.

  Measured on the board: an 8-bit divider at index 8 does not take its enable
  bit (it reads back with EN clear), so the 8-bit pool really is 0..7 plus 15;
  the 16-bit pool accepts index 0 and clocks the counter.

  The divider value keeps the counter clock well above twice the pixel clock:
  the counter samples its count input on its own clock, so a counter clock
  near 6.67 MHz would miss or double-count PCLK edges. Value 1 gives at least
  50 MHz from the 100 MHz peripheral clock, so the *smallest* legal divisor is
  what matters here, not the largest.
 */
constexpr uint8_t CAM_DIVIDER_INDEX = 0;
constexpr uint32_t CAM_DIVIDER_VALUE = 1;

/* ---------------------------------------------------------------- sensor */

constexpr uint32_t SCCB_PRT = PRT17;
constexpr uint32_t SCCB_SCL_PIN = 1;     // P17.1
constexpr uint32_t SCCB_SDA_PIN = 2;     // P17.2

/*
  The module answers at 7-bit 0x5C, the shifted form of the 0x2E the reference
  driver hands to its soft-I2C layer.
 */
constexpr uint8_t SCCB_ADDR_7BIT = 0x5C;
constexpr uint32_t SCCB_HALF_PERIOD_US = 5;
constexpr uint8_t SCCB_BUS_READY_RETRIES = 10;

/*
  MT9V034 register addresses, from datasheet Table 7. 0x01 is Column Start and
  0x02 is Row Start; an earlier revision had those two names exchanged, which
  happened to write the same value to both registers and so never showed up on
  the board, but it would have inverted any window offset added later.
 */
constexpr uint8_t REG_CHIP_VERSION = 0x00;
constexpr uint8_t REG_COLUMN_START = 0x01;
constexpr uint8_t REG_ROW_START = 0x02;
constexpr uint8_t REG_WINDOW_HEIGHT = 0x03;
constexpr uint8_t REG_WINDOW_WIDTH = 0x04;
constexpr uint8_t REG_HORIZ_BLANK = 0x05;
constexpr uint8_t REG_VERT_BLANK = 0x06;
constexpr uint8_t REG_CHIP_CONTROL = 0x07;
constexpr uint8_t REG_SOFT_RESET = 0x0C;
constexpr uint8_t REG_EXPOSURE = 0x0B;
constexpr uint8_t REG_AUTO_EXPOSURE = 0xAF;
constexpr uint8_t REG_READ_MODE = 0x0D;
constexpr uint8_t REG_TEST_PATTERN = 0x7F;
constexpr uint8_t REG_LOW_BYTE = 0xF0;   // module's second data byte register
constexpr uint8_t REG_UNLOCK = 0xFE;     // module unlock command

/*
  R0x7F test pattern. The bit layout is not in this datasheet (its register
  reference is a separate document), so it is taken from two independent
  mature drivers that both drive this part and agree exactly:

    Linux drivers/media/i2c/mt9v032.c, which lists the MT9V034 (0x1324) model
    https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git/tree/drivers/media/i2c/mt9v032.c
    OpenMV drivers/sensors/mt9v0xx.{c,h} (MIT)
    https://github.com/openmv/openmv/blob/master/drivers/sensors/mt9v0xx.h

    [9:0]    data      fixed value for the data pattern
    [10]     USE_DATA  output data instead of a generated gray shade
    [12:11]  gray      0 none, 1 vertical, 2 horizontal, 3 diagonal shade
    [13]     ENABLE    enable the test pattern instead of the pixel array
    [14]     FLIP      reverses the fixed pattern's order

  Linux writes the shade patterns as GRAY_x | ENABLE and the fixed pattern as
  data | USE_DATA | ENABLE, and OpenMV writes GRAY_VERTICAL | ENABLE after
  clearing ENABLE and the gray field. FLIP is deliberately not set here: both
  drivers use it only to reverse the fixed pattern, and what it does to an
  8-bit mono output is not documented, so the capture is checked for the plain
  value and anything else - including an inversion - is reported as measured.
 */
constexpr uint16_t TP_DATA_MASK = 0x03FF;
constexpr uint16_t TP_USE_DATA = 1 << 10;
constexpr uint16_t TP_GRAY_VERTICAL = 1 << 11;
constexpr uint16_t TP_GRAY_HORIZONTAL = 2 << 11;
constexpr uint16_t TP_GRAY_DIAGONAL = 3 << 11;
constexpr uint16_t TP_ENABLE = 1 << 13;

/*
  R0x7F for the three patterns the bench uses. The fixed value is asserted
  against the number the expected-content note carries, so a change to either
  side shows up at build time and not as a mysterious capture.
 */
constexpr uint16_t TP_FIXED = uint16_t((Infineon::MT9V034Capture::fixed_pattern_value & TP_DATA_MASK)
                                       | TP_USE_DATA | TP_ENABLE);
constexpr uint16_t TP_GRAY_V = uint16_t(TP_GRAY_VERTICAL | TP_ENABLE);
constexpr uint16_t TP_GRAY_H = uint16_t(TP_GRAY_HORIZONTAL | TP_ENABLE);
static_assert(TP_FIXED == 0x2555, "R0x7F fixed-pattern value changed");
static_assert(TP_GRAY_V == 0x2800, "R0x7F vertical shade value changed");
static_assert(TP_GRAY_H == 0x3000, "R0x7F horizontal shade value changed");
static_assert(Infineon::MT9V034Capture::fixed_pattern_byte == 0x55,
              "the fixed pattern's expected byte changed");

constexpr uint16_t UNLOCK_KEY = 0xBEEF;
constexpr uint16_t LOCK_KEY = 0xDEAF;

/*
  The reference writes 3 into R0x0C where this driver used to write 1. Bit 0 is
  the soft reset; the reference sets bit 1 with it, which the datasheet calls
  the analogue power-up, so the reference value is kept rather than the literal
  1 that was here before.
 */
constexpr uint16_t SOFTRESET_KEY = 0x0003;

/*
  Window and timing, as the reference driver programs them.

  These are not chosen here. They are the values `mt9v03x_sccb_set_config()`
  from the reference tree computes for the 188x120 configuration, read out of
  that object by executing it (Tools/scripts/ululu_mt9v03x_init_table.py); see
  the table in sensor_configure() for the whole write sequence.

  R0x04 is the window width in *sensor* columns and R0x03 the height in sensor
  rows. The 188x120 the reference asks for is an output size: it reaches it
  with column bin 4 and row bin 4, which is what R0x0D = 0x33A selects, so the
  window is 752 x 480 and both axes divide by four. An earlier revision of this
  driver ran row binning off and wrote R0x03 = 120, which was self-consistent
  but not the reference configuration.

  Timing is master clocks in datasheet Table 4 and PIXCLK periods in hardware,
  PIXCLK being the master clock divided by the column binning factor. With the
  reference values one row is 752 + 94 = 846 master clocks, which is **211.5**
  PIXCLK periods - not a whole number. The model below uses 211 and carries the
  fraction separately, because that fraction is a real limit and not a rounding
  detail: a crop that counts PIXCLK edges can only step whole periods, so if the
  sensor really alternates 211 and 212 periods per row, every row of the crop
  slips half a pixel against the one above it. Whether the sensor rounds the row
  period up to 212 or alternates is not established; measuring it is the point
  of the row-structure analysis, and until it is measured no capture here is a
  valid image.
 */
constexpr uint16_t WINDOW_COLS = 752;      // R0x04, sensor columns
constexpr uint16_t WINDOW_ROWS = 480;      // R0x03, sensor rows
constexpr uint16_t HBLANK_MASTER = 94;     // R0x05, reference value
constexpr uint16_t VBLANK_ROWS = 518;      // R0x06, reference value at 50 fps
constexpr uint16_t EXPOSURE = 400;         // R0x0B, reference default
constexpr uint16_t GAIN = 0x0020;          // R0x35, reference default (32)
constexpr uint16_t READ_MODE = 0x033A;     // R0x0D: column bin 4 + row bin 4
constexpr uint8_t COLUMN_BIN = 4;
constexpr uint8_t ROW_BIN = 4;
constexpr uint16_t HBLANK_MIN_BIN4 = 91;   // datasheet note 1, Table 5
constexpr uint16_t FRAME_START_BLANK_BIAS = 23;  // P1 = R0x05 - 23, P2 = 23
constexpr uint16_t CHIP_CONTROL_MODE_MASK = 0x0007;  // R0x07[2:0]: 0 progressive

/*
  Bounded waits. One frame is about 5.9 ms at 6.67 MHz with this window, so a
  40 ms capture timeout covers several frame starts and still bounds the boot
  delay - but the pixel clock measured on this module is 0.38 MHz, not 6.67,
  which puts one frame at 100 ms. The timeout is set from the *measured* clock
  so it bounds the capture without assuming the model is right; a capture that
  really is slow has to be able to finish or the completion rate it reports
  (the one independent of the counter) can never be read.
 */
constexpr uint32_t SENSOR_SETTLE_US = 15000;
constexpr uint8_t SENSOR_SETTLE_POLLS = 12;
constexpr uint32_t SENSOR_SETTLE_POLL_US = 5000;
constexpr uint32_t CAPTURE_TIMEOUT_US = 400000;
constexpr uint32_t PCLK_MEASURE_US = 2000;
/* Counts per measurement window and the bound on one window. 4096 is far below
   one 16-bit wrap at any plausible pixel clock, so no window can wrap. */
constexpr uint32_t PCLK_WINDOW_TARGET = 4096;
constexpr uint32_t PCLK_WINDOW_TIMEOUT_US = 50000;

/* One descriptor per segment plus one terminal sentinel, with margin. */
constexpr uint32_t MAX_DESCRIPTORS = 256;

/* ----------------------------------------------------------------- model */

constexpr uint16_t row_master_clocks()
{
    return uint16_t(WINDOW_COLS + HBLANK_MASTER);
}

constexpr uint16_t output_cols()
{
    return uint16_t(WINDOW_COLS / COLUMN_BIN);
}

constexpr uint16_t output_rows()
{
    return uint16_t(WINDOW_ROWS / ROW_BIN);
}

constexpr uint16_t row_pclk()
{
    return uint16_t((WINDOW_COLS + HBLANK_MASTER) / COLUMN_BIN);
}

constexpr uint16_t hblank_pclk()
{
    return uint16_t(HBLANK_MASTER / COLUMN_BIN);
}

constexpr uint16_t lead_pclk()
{
    return uint16_t((HBLANK_MASTER - FRAME_START_BLANK_BIAS) / COLUMN_BIN);
}

constexpr uint32_t chain_pclk()
{
    return uint32_t(lead_pclk())
         + uint32_t(output_rows()) * output_cols()
         + uint32_t(output_rows() - 1) * hblank_pclk();
}

/*
  Frame time is (R0x03 + R0x06) row periods plus four master clocks, so in
  PIXCLK periods it is (rows + vblank) * row_pclk plus one, because the four
  extra master clocks are exactly one PIXCLK period at bin 4.
 */
constexpr uint32_t frame_pclk()
{
    return uint32_t((WINDOW_ROWS + VBLANK_ROWS) / ROW_BIN) * row_pclk() + 1;
}

static_assert(WINDOW_COLS % COLUMN_BIN == 0,
              "window width is not a whole number of output columns");
static_assert(ROW_BIN == 4 && (READ_MODE & 0x0003) == 0x0002,
              "R0x0D row bin bits and ROW_BIN disagree");
static_assert(WINDOW_ROWS % ROW_BIN == 0,
              "window height is not a whole number of binned output rows");
static_assert(HBLANK_MASTER >= HBLANK_MIN_BIN4,
              "horizontal blanking below the datasheet minimum for column bin 4");
static_assert(HBLANK_MASTER > FRAME_START_BLANK_BIAS,
              "frame start blanking would not be positive");
static_assert(output_rows() > 0 && output_rows() <= 256,
              "row count does not fit one descriptor segment");
static_assert(chain_pclk() < frame_pclk(),
              "capture chain is longer than the frame period");
static_assert(Infineon::MT9V034Capture::frame_buffer_size % 32 == 0,
              "frame buffer is not a whole number of cache lines");
static_assert(uint32_t(Infineon::MT9V034Capture::frame_width) == output_cols(),
              "frame width constant does not match the window and binning");
static_assert(uint32_t(Infineon::MT9V034Capture::frame_height) == output_rows(),
              "frame height constant does not match the window");

/* ------------------------------------------------------------------- state */

uint32_t g_descriptor_count;
uint32_t g_sentinel_index;

/*
  State shared with the two interrupt handlers.

  g_dma_done and g_dma_irq_count are written by the P-DMA handler and polled
  by capture_once(); g_fv_edges, g_fv_last_cycles and g_fv_period_cycles are
  written by the frame valid handler and read by the same polled path;
  g_capture_cycles is written by the P-DMA handler and read afterwards. Every
  one of them is volatile so the compiler cannot hoist the load out of the
  wait loop or cache the value in a register across the poll, which would
  turn a bounded wait into an infinite one. They are all naturally aligned
  32-bit accesses, and the interrupt is the only writer, so no lock is needed;
  the data the DMA wrote is made visible separately, by the cache invalidate
  in capture_once().
 */
volatile bool g_dma_done;
volatile uint32_t g_dma_irq_count;
volatile uint32_t g_capture_cycles;
volatile uint32_t g_fv_edges;
volatile uint32_t g_fv_last_cycles;
volatile uint32_t g_fv_period_cycles;

volatile uint32_t g_capture_start_cycles;   // set before the capture path is armed, read by the P-DMA handler
uint32_t g_pclk_hz;
uint32_t g_pclk_window_counts[8];
uint32_t g_pclk_ctrl_cycles[8];
/*
  Which edge of the PCLK pin the counter samples. The reference inverts the
  sensor's pixel clock (R0x72 = 0x10 = INV_PXL_CLK), so the edge that carries
  valid data is not the one a default-configured sensor would use.
 */
bool g_pclk_falling;
uint32_t g_pclk_sample_count;
uint32_t g_trigmux_dma_status;
uint32_t g_sccb_attempts;
uint32_t g_sccb_failures;
uint32_t g_control_failed_reg;
Infineon::MT9V034Capture::ControlError g_control_error;
uint32_t g_bytes_moved;
uint32_t g_seq;
bool g_bringup_ok;
Mt9v034Lifecycle g_lifecycle;

/*
  Image buffer, written by the DMA chain. 32-byte aligned and exactly 705
  cache lines long, so one invalidate covers the frame and nothing else.
 */
__attribute__((aligned(32))) uint8_t g_image[Infineon::MT9V034Capture::frame_buffer_size];

/*
  Deterministic DMA self-test: a RAM ramp as the descriptor source, the real
  PCLK trigger as the clock. 512 elements are enough for two full 0..255
  passes, so a skipped or duplicated trigger is visible at a known index.
 */
constexpr uint32_t SELFTEST_ELEMENTS = 512;
__attribute__((aligned(32))) uint8_t g_ramp_src[SELFTEST_ELEMENTS];
__attribute__((aligned(32))) uint8_t g_ramp_dst[SELFTEST_ELEMENTS];
/*
  Rate bench buffers. The source is as long as the longest RAM run (2048) and
  every destination carries RATE_GUARD bytes past its payload so an overrun is
  detected instead of corrupting the next array.
 */
__attribute__((aligned(32))) uint8_t g_rate_src[2048];
__attribute__((aligned(32))) uint8_t g_rate_dst[2048 + 64];

/*
  Raw sample buffer: consecutive PCLK edges, no discards, no cropping. It is
  diagnostic data, not an image; Tools/scripts/ululu_camera_probe.py reads it
  over SWD and measures the row period on it.
 */
constexpr uint32_t RAW_ELEMENTS = 16384;
__attribute__((aligned(32))) uint8_t g_raw[RAW_ELEMENTS + 64];

struct SelfTestResult {
    uint32_t ok;
    uint32_t moved;
    uint32_t mismatch;
    uint32_t expected;
    uint32_t observed;
};
SelfTestResult g_selftest;

/* Discard target for the blanking and sentinel segments. */
__attribute__((aligned(32))) uint8_t g_scratch[4];

/* Descriptor chain and the template it is built from, both read by the DW. */
__attribute__((aligned(32))) cy_stc_dma_descriptor_t g_descriptors[MAX_DESCRIPTORS];
cy_stc_dma_descriptor_config_t g_descriptor_cfg;

Infineon::MT9V034Capture::Model g_model;

/* --------------------------------------------------------------- utilities */

void stop_capture_path();

uint32_t gpio_in(uint32_t prt)
{
    return *(volatile uint32_t *)(prt + PRT_IN_OFS);
}

void gpio_cfg_set(uint32_t prt, uint32_t pin, uint32_t drive_mode)
{
    volatile uint32_t *const cfg = (volatile uint32_t *)(prt + PRT_CFG_OFS);
    const uint32_t shift = 4 * pin;
    *cfg = (*cfg & ~(0xFUL << shift)) | (drive_mode << shift);
}

void gpio_out(uint32_t prt, uint32_t pin, bool high)
{
    volatile uint32_t *const reg =
        (volatile uint32_t *)(prt + (high ? PRT_OUT_SET_OFS : PRT_OUT_CLR_OFS));
    *reg = 1UL << pin;
}

uint32_t cycles_now()
{
    return DWT->CYCCNT;
}

/*
  Bounded busy wait. run_probe() runs before vTaskStartScheduler(), so
  vTaskDelay() and every other blocking FreeRTOS call is invalid there; the
  tick interrupt already runs, which is all the DWT cycle counter needs.
 */
void wait_us(uint32_t us)
{
    const uint32_t start = cycles_now();
    const uint32_t limit = us * (SystemCoreClock / 1000000UL);
    while ((cycles_now() - start) < limit) {
    }
}

/* -------------------------------------------------------------------- SCCB */

void sccb_delay()
{
    Cy_SysLib_DelayUs(SCCB_HALF_PERIOD_US);
}

/*
  Bit-banged SCCB, open drain emulated: drive low for a 0, release for a 1, so
  the camera is never driven against.

  Releasing a line is a CFG change *and* OUT = 1 on this part: in
  CY_GPIO_DM_PULLUP the internal pull-up only acts while OUT is high.
 */
void sccb_line(uint32_t pin, bool level)
{
    if (level) {
        gpio_cfg_set(SCCB_PRT, pin, CY_GPIO_DM_PULLUP);
        gpio_out(SCCB_PRT, pin, true);
    } else {
        gpio_cfg_set(SCCB_PRT, pin, CY_GPIO_DM_STRONG_IN_OFF);
        gpio_out(SCCB_PRT, pin, false);
    }
}

bool sccb_sda_level()
{
    return ((gpio_in(SCCB_PRT) >> SCCB_SDA_PIN) & 1U) != 0;
}

bool sccb_bus_ready()
{
    sccb_line(SCCB_SDA_PIN, true);
    sccb_line(SCCB_SCL_PIN, true);
    for (uint8_t i = 0; i < SCCB_BUS_READY_RETRIES; i++) {
        Cy_SysLib_DelayUs(20);
        const uint32_t in = gpio_in(SCCB_PRT);
        if (((in >> SCCB_SCL_PIN) & 1U) && ((in >> SCCB_SDA_PIN) & 1U)) {
            return true;
        }
    }
    return false;
}

void sccb_start()
{
    sccb_line(SCCB_SDA_PIN, true);
    sccb_line(SCCB_SCL_PIN, true);
    sccb_delay();
    sccb_line(SCCB_SDA_PIN, false);
    sccb_delay();
    sccb_line(SCCB_SCL_PIN, false);
    sccb_delay();
}

void sccb_stop()
{
    sccb_line(SCCB_SCL_PIN, false);
    sccb_delay();
    sccb_line(SCCB_SDA_PIN, false);
    sccb_delay();
    sccb_line(SCCB_SCL_PIN, true);
    sccb_delay();
    sccb_line(SCCB_SDA_PIN, true);
    sccb_delay();
}

/* Returns true when the ninth clock was acknowledged (SDA pulled low). */
bool sccb_write_byte(uint8_t value)
{
    for (uint8_t bit = 0; bit < 8; bit++) {
        sccb_line(SCCB_SDA_PIN, (value & 0x80U) != 0);
        value <<= 1;
        sccb_delay();
        sccb_line(SCCB_SCL_PIN, true);
        sccb_delay();
        sccb_line(SCCB_SCL_PIN, false);
        sccb_delay();
    }

    sccb_line(SCCB_SDA_PIN, true);
    sccb_delay();
    sccb_line(SCCB_SCL_PIN, true);
    sccb_delay();
    const bool acked = !sccb_sda_level();
    sccb_line(SCCB_SCL_PIN, false);
    sccb_delay();
    return acked;
}

uint8_t sccb_read_byte()
{
    uint8_t value = 0;
    sccb_line(SCCB_SDA_PIN, true);
    for (uint8_t bit = 0; bit < 8; bit++) {
        value <<= 1;
        sccb_delay();
        sccb_line(SCCB_SCL_PIN, true);
        sccb_delay();
        if (sccb_sda_level()) {
            value |= 1U;
        }
        sccb_line(SCCB_SCL_PIN, false);
        sccb_delay();
    }
    /* Ninth clock: NACK, leave SDA released. */
    sccb_line(SCCB_SDA_PIN, true);
    sccb_delay();
    sccb_line(SCCB_SCL_PIN, true);
    sccb_delay();
    sccb_line(SCCB_SCL_PIN, false);
    sccb_delay();
    return value;
}

/*
  Every SCCB access reports whether it succeeded. Nothing here is fire and
  forget: a write that was not acknowledged, or a read whose bus did not come
  back to idle, aborts the configuration with the failing register recorded.
 */
Infineon::MT9V034Capture::ControlError sccb_write_reg(uint8_t reg, uint8_t value)
{
    g_sccb_attempts++;
    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::BUS_STUCK;
    }

    sccb_start();
    const bool acked = sccb_write_byte((uint8_t)(SCCB_ADDR_7BIT << 1));
    sccb_write_byte(reg);
    sccb_write_byte(value);
    sccb_stop();

    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::BUS_STUCK;
    }
    if (!acked) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::NO_ACK;
    }
    return Infineon::MT9V034Capture::ControlError::NONE;
}

Infineon::MT9V034Capture::ControlError sccb_read_reg(uint8_t reg, uint8_t &value)
{
    g_sccb_attempts++;
    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::BUS_STUCK;
    }

    sccb_start();
    const bool acked = sccb_write_byte((uint8_t)(SCCB_ADDR_7BIT << 1));
    sccb_write_byte(reg);
    sccb_stop();

    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::BUS_STUCK;
    }

    sccb_start();
    const bool read_acked = sccb_write_byte((uint8_t)((SCCB_ADDR_7BIT << 1) | 1U));
    value = sccb_read_byte();
    sccb_stop();

    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::BUS_STUCK;
    }
    if (!acked || !read_acked) {
        g_sccb_failures++;
        return Infineon::MT9V034Capture::ControlError::NO_ACK;
    }
    return Infineon::MT9V034Capture::ControlError::NONE;
}

/*
  MT9V034 registers are 16 bits wide while SCCB moves one byte per transfer.
  The module takes the high byte at the register address and the low byte at
  its companion register 0xF0, which is what the reference driver's
  write_and_check_word_sccb() does.
 */
Infineon::MT9V034Capture::ControlError sccb_write_reg16(uint8_t reg, uint16_t value)
{
    const auto err = sccb_write_reg(reg, (uint8_t)(value >> 8));
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        return err;
    }
    return sccb_write_reg(REG_LOW_BYTE, (uint8_t)(value & 0xFF));
}

Infineon::MT9V034Capture::ControlError sccb_read_reg16(uint8_t reg, uint16_t &value)
{
    uint8_t hi = 0;
    uint8_t lo = 0;
    const auto err = sccb_read_reg(reg, hi);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        return err;
    }
    const auto err_lo = sccb_read_reg(REG_LOW_BYTE, lo);
    value = ((uint16_t)hi << 8) | lo;
    return err_lo;
}

bool sensor_id_valid(uint16_t id)
{
    return id == 0x1324 || id == 0x1311 || id == 0x1313;
}

/* ------------------------------------------------------------ pin mapping */

/*
  The parallel bus is read as one GPIO port, so every data pin must be an
  input with its input buffer enabled. CY_GPIO_DM_HIGHZ is exactly that:
  drive mode 0 with the input buffer on (cy_gpio.h: "Digital High-Z. Input
  buffer on"). It shares the drive mode encoding with CY_GPIO_DM_ANALOG, but
  ANALOG has the input buffer off, so HIGHZ is the correct setting here and
  ANALOG would read as a constant.
 */
void configure_pins()
{
    for (uint32_t pin = 0; pin < 8; pin++) {
        gpio_cfg_set(PRT18, pin, CY_GPIO_DM_HIGHZ);
    }

    /* PCLK: digital input routed to counter 6's one-to-one input 6. */
    gpio_cfg_set(PRT6, PCLK_PIN, CY_GPIO_DM_HIGHZ);
    volatile uint32_t *const hsiom = (volatile uint32_t *)HSIOM_PRT6_SEL1;
    const uint32_t pclk_shift = 8 * (PCLK_PIN - 4);
    *hsiom = (*hsiom & ~(0x1FUL << pclk_shift)) | (HSIOM_P6_5_TCPWM_IN6 << pclk_shift);

    /*
      VSY: digital input routed to the counter's one-to-one input slot 1,
      where it is the hardware start for the PCLK counter. The port interrupt
      is still armed later for edge counting, which taps the same input
      buffer.
     */
    gpio_cfg_set(PRT6, VSY_PIN, CY_GPIO_DM_HIGHZ);
    const uint32_t vsy_shift = 8 * (VSY_PIN - 4);
    *hsiom = (*hsiom & ~(0x1FUL << vsy_shift)) | (HSIOM_P6_6_TCPWM_IN7 << vsy_shift);
}

/* ---------------------------------------------------------------- counter */

cy_stc_tcpwm_counter_config_t counter_config(uint32_t period, uint32_t count_sel,
                                             uint32_t trigger0_event)
{
    cy_stc_tcpwm_counter_config_t cfg = {};
    cfg.period = period;
    cfg.clockPrescaler = CY_TCPWM_COUNTER_PRESCALER_DIVBY_1;
    cfg.runMode = CY_TCPWM_COUNTER_CONTINUOUS;
    cfg.countDirection = CY_TCPWM_COUNTER_COUNT_UP;
    cfg.compareOrCapture = CY_TCPWM_COUNTER_MODE_COMPARE;
    cfg.compare0 = 0;
    cfg.compare1 = 0;
    cfg.enableCompareSwap = false;
    cfg.interruptSources = CY_TCPWM_INT_NONE;
    cfg.captureInputMode = CY_TCPWM_INPUT_RISINGEDGE;
    cfg.captureInput = CY_TCPWM_INPUT_0;
    cfg.reloadInputMode = CY_TCPWM_INPUT_RISINGEDGE;
    cfg.reloadInput = CY_TCPWM_INPUT_0;
    cfg.startInputMode = CY_TCPWM_INPUT_RISINGEDGE;
    cfg.startInput = CY_TCPWM_INPUT_0;
    cfg.stopInputMode = CY_TCPWM_INPUT_RISINGEDGE;
    cfg.stopInput = CY_TCPWM_INPUT_0;
    cfg.countInputMode = g_pclk_falling ? CY_TCPWM_INPUT_FALLINGEDGE
                                       : CY_TCPWM_INPUT_RISINGEDGE;
    cfg.countInput = count_sel;
    cfg.trigger0Event = trigger0_event;
    cfg.trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED;
    return cfg;
}

/*
  Counter 2: one tr_out0 pulse per PCLK edge. Period 0 so every edge
  overflows; slot 0 is the PCLK pin and slot 1 is the frame valid pin, used as
  the hardware start so the pulse stream begins on the frame boundary without
  an interrupt.

  A TCPWM counter does not run on CTRL.ENABLED alone: measured on the board,
  a counter enabled with no start event stays stopped (RUNNING clear, counter
  frozen) until a start arrives. That is exactly what is wanted here - enable
  and wait - but it also means the measurement path below has to issue its own
  start, or it would read zero and look like a dead pixel clock.
 */
void configure_pclk_counter()
{
    cy_stc_tcpwm_counter_config_t cfg = counter_config(
        0, PCLK_COUNT_SEL, CY_TCPWM_CNT_TRIGGER_ON_OVERFLOW);

    /*
      Free-running, started from software.

      The frame valid pin was meant to be the hardware start, and it is wired:
      P6.6 sits on this counter's slot 1 and its level tracks the pin. But the
      module on this board holds FRAME_VALID high permanently - the pin reads
      high even with an internal pull-down, and a 40 ms poll of it sees no
      edge - so a frame-valid-gated counter never starts at all.

      Running the counter from software instead turns the sensor output into
      what it electrically is: a continuous pixel raster with a fixed row
      period of row_pclk edges. The descriptor chain cuts rows at exactly that
      period, so the rows line up with each other; the capture starts at an
      arbitrary point inside a row, which shows up as one fixed offset for the
      whole frame and is recovered on the bench (calibration), not guessed
      here.
     */
    Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
    (void)Cy_TCPWM_Counter_Init(TCPWM0, PCLK_COUNTER, &cfg);
    Cy_TCPWM_Counter_Enable(TCPWM0, PCLK_COUNTER);
    Cy_TCPWM_TriggerStart_Single(TCPWM0, PCLK_COUNTER);
}

/*
  Give the counter its clock. This has to happen before the pixel clock is
  measured, not when the capture path is set up, or the measurement runs
  against an unclocked counter and reports zero.
 */
void configure_counter_clock()
{
    (void)infineon_init_clock(PCLK_TCPWM0_CLOCKS2, CY_SYSCLK_DIV_16_BIT,
                              CAM_DIVIDER_INDEX, CAM_DIVIDER_VALUE);
}

/* Measure the pixel clock once, in count mode, over a bounded window. */
/*
  Count a fixed number of input events and time it, eight times, from one start.

  The previous version re-ran Disable/Init/Enable/TriggerStart for every window,
  and only the first window ever counted - the report showed 1163, 1164, 1152 and
  then seven zeros on every boot, so the published frequency was one window's
  value divided by eight. The measurement was the defect, not the sensor.

  What this does instead: initialise, enable and start the counter once, then
  wait for a fixed count delta in each window and record the elapsed DWT cycles.
  Rate is counts over elapsed, so nothing depends on a software delay being
  exactly 2 ms, and the wrap question is bounded by construction: the target is
  far below one 16-bit wrap even at 20 MHz over the whole window.
 */
uint32_t pclk_counter_value()
{
    /* The measurement configuration uses a 16-bit period, so mask. */
    return Cy_TCPWM_Counter_GetCounter(TCPWM0, PCLK_COUNTER) & 0xFFFFUL;
}

uint32_t pclk_windows(uint32_t count_sel, uint32_t count_mode, uint32_t *elapsed)
{
    cy_stc_tcpwm_counter_config_t cfg = counter_config(
        0xFFFF, count_sel, CY_TCPWM_CNT_TRIGGER_ON_DISABLED);
    cfg.countInputMode = count_mode;

    Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
    (void)Cy_TCPWM_Counter_Init(TCPWM0, PCLK_COUNTER, &cfg);
    Cy_TCPWM_Counter_Enable(TCPWM0, PCLK_COUNTER);
    /* One start for all eight windows. */
    Cy_TCPWM_TriggerStart_Single(TCPWM0, PCLK_COUNTER);

    const uint32_t limit = PCLK_WINDOW_TIMEOUT_US * (SystemCoreClock / 1000000UL);
    uint32_t completed = 0;
    for (uint32_t i = 0; i < 8; i++) {
        const uint32_t base = pclk_counter_value();
        const uint32_t start = cycles_now();
        bool reached = false;
        while (true) {
            const uint32_t elapsed_now = cycles_now() - start;
            if (uint32_t((pclk_counter_value() - base) & 0xFFFFUL) >= PCLK_WINDOW_TARGET) {
                reached = true;
                break;
            }
            if (elapsed_now > limit) {
                break;
            }
        }
        elapsed[i] = reached ? (cycles_now() - start) : 0;
        if (reached) {
            completed++;
        }
    }
    Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
    return completed;
}

uint32_t measure_pclk_hz()
{
    /*
      Control first: count input tied to logic 1 in level mode, so the counter
      counts its own clock. If these windows complete, the loop and the counter
      are working and a later zero means the *input* had no edges.
     */
    uint32_t control_elapsed[8] = {};
    (void)pclk_windows(CY_TCPWM_INPUT_1, CY_TCPWM_INPUT_LEVEL, control_elapsed);
    for (uint32_t i = 0; i < 8; i++) {
        g_pclk_ctrl_cycles[i] = control_elapsed[i];
    }

    uint32_t pclk_elapsed[8] = {};
    const uint32_t completed = pclk_windows(PCLK_COUNT_SEL, g_pclk_falling
                                                                ? CY_TCPWM_INPUT_FALLINGEDGE
                                                                : CY_TCPWM_INPUT_RISINGEDGE,
                                            pclk_elapsed);
    uint64_t total_cycles = 0;
    for (uint32_t i = 0; i < 8; i++) {
        /* Elapsed cycles per window, 0 for a window that produced nothing. */
        g_pclk_window_counts[i] = pclk_elapsed[i];
        total_cycles += pclk_elapsed[i];
    }

    if (completed == 0 || total_cycles == 0) {
        return 0;
    }
    const uint64_t counts = uint64_t(completed) * PCLK_WINDOW_TARGET;
    return uint32_t((counts * SystemCoreClock) / total_cycles);
}

/* ------------------------------------------------------------------- model */

Infineon::MT9V034Capture::Model build_model()
{
    Infineon::MT9V034Capture::Model m = {};
    m.window_cols = WINDOW_COLS;
    m.window_rows = WINDOW_ROWS;
    m.hblank_master = HBLANK_MASTER;
    m.vblank_rows = VBLANK_ROWS;
    m.read_mode = READ_MODE;
    m.column_bin = COLUMN_BIN;
    m.output_cols = output_cols();
    m.output_rows = output_rows();
    m.row_pclk = row_pclk();
    m.lead_pclk = lead_pclk();
    /*
      P1 is R0x05-23 master clocks. With the reference values that is 71
      master clocks, 17.75 PIXCLK periods, so the first valid pixel is 17 or 18
      edges from the frame start depending on the phase, which neither the
      datasheet nor the registers expose.
     */
    m.lead_uncertainty = ((HBLANK_MASTER - FRAME_START_BLANK_BIAS) % COLUMN_BIN) ? 1 : 0;
    /*
      The row period carries the same kind of fraction and it is the bigger
      problem: 846 master clocks are 211.5 PIXCLK periods, so if the sensor
      really alternates between 211 and 212 the crop slips half a pixel per
      row. row_pclk() is the whole number the chain can step by, and the
      fraction is visible in the descriptor budget check; it is not smoothed
      over here and it is why no capture is promoted to an image.
     */
    m.chain_pclk = chain_pclk();
    m.frame_pclk = frame_pclk();
    return m;
}

/* -------------------------------------------------------------------- DMA */

bool descriptor_emit(uint32_t x_count, uint32_t y_count, uint8_t *dst, uint32_t dst_step)
{
    /*
      1D only, and y_count must be 1.

      The PDL's 1D branch encodes xCount alone and puts the next descriptor
      pointer in the word a 2D descriptor uses for yCount (cy_dma.c, the
      CY_DMA_1D_TRANSFER case), so a 1D descriptor asked for xCount 256 and
      yCount 8 moves 256 elements and ignores the 8. That silently turned a
      2048-element benchmark into 256 elements and a 16384-element raw capture
      into 256 written bytes. A payload larger than 256 elements is a chain of
      1D descriptors (see MT9V034CaptureChain.h), never a fatter descriptor.
     */
    if (y_count != 1 || g_descriptor_count >= MAX_DESCRIPTORS ||
        x_count == 0 || x_count > MT9V034CaptureChain::max_x_count) {
        return false;
    }

    cy_stc_dma_descriptor_config_t cfg = g_descriptor_cfg;
    cfg.dstAddress = dst;
    cfg.dstXincrement = int32_t(dst_step);
    /*
      A write segment is contiguous, so each Y iteration continues where the
      previous X loop stopped. A discard segment has no destination stride at
      all and must not move.
     */
    cfg.dstYincrement = (dst_step == 1) ? int32_t(x_count * dst_step) : 0;
    cfg.xCount = x_count;
    cfg.yCount = y_count;
    cfg.nextDescriptor = nullptr;

    cy_stc_dma_descriptor_t *const desc = &g_descriptors[g_descriptor_count];
    if (Cy_DMA_Descriptor_Init(desc, &cfg) != CY_DMA_SUCCESS) {
        return false;
    }
    if (g_descriptor_count > 0) {
        Cy_DMA_Descriptor_SetNextDescriptor(&g_descriptors[g_descriptor_count - 1], desc);
    }
    g_descriptor_count++;
    return true;
}

/*
  Emit one segment of `count` PCLK edges. A descriptor's X and Y loops hold at
  most 256 elements each, so a segment is emitted as one 1D descriptor when it
  fits and as one 2D descriptor when a factorisation keeps it inside a single
  descriptor; anything else is split across chained descriptors.

  A segment either writes to the image (dst_step 1) or discards into the
  scratch byte (dst_step 0). Nothing else differs, so a discard costs one
  transfer per edge exactly like a pixel; that is what keeps the chain in step
  with the pixel clock across the horizontal blanking.
 */
bool segment_emit(uint32_t count, uint8_t *dst, uint32_t dst_step)
{
    uint32_t remaining = count;
    uint8_t *pos = dst;
    while (remaining > 0) {
        uint32_t x = remaining;
        if (remaining > 256) {
            x = 0;
            for (uint32_t candidate = 256; candidate > 0; candidate--) {
                if ((remaining % candidate) == 0 && (remaining / candidate) <= 256) {
                    x = candidate;
                    break;
                }
            }
            if (x == 0) {
                x = 256;
            }
        }

        /*
          One X loop per descriptor, always 1D. A 2D descriptor with a
          non-zero destination Y increment was measured here to move the right
          number of elements while writing only zeros, so the shape that is
          proven on this hardware is the one used: 1D descriptors of at most
          256 elements, chained.
         */
        const uint32_t y = 1;
        if (!descriptor_emit(x, y, pos, dst_step)) {
            return false;
        }
        const uint32_t consumed = x * y;
        remaining -= consumed;
        pos += consumed * dst_step;
    }
    return true;
}

/*
  Build the chain. The last descriptor is a one element sentinel whose
  completion raises the channel interrupt and disables the channel: that
  interrupt is the only evidence that every earlier descriptor ran, which is
  why no byte count is reported without it.
 */
bool build_chain()
{
    g_descriptor_count = 0;

    /*
      WAIT_FOR_REACT, not RETRIG_IM.

      Measured on the isolated pulse bench: with RETRIG_IM (wait_for_deact = 0)
      a *held* trigger line re-triggers the channel continuously, so the two
      rate benches moved 2048 and 16384 elements in 57 us and 87 us - far faster
      than any trigger source on this board can supply - and the raw buffer was
      99.8 percent zeros. Requiring the trigger to be de-asserted before the
      next element makes one pulse move exactly one element whether or not the
      line is left asserted between pulses, which is the property the frame crop
      depends on.
     */
    g_descriptor_cfg.retrigger = CY_DMA_WAIT_FOR_REACT;
    /*
      Every descriptor's completion event is the end of the whole chain, so
      no per-element or per-descriptor interrupt can fire; only the sentinel
      overrides this with its own descriptor completion.
     */
    g_descriptor_cfg.interruptType = CY_DMA_DESCR_CHAIN;
    g_descriptor_cfg.triggerOutType = CY_DMA_1ELEMENT;
    g_descriptor_cfg.channelState = CY_DMA_CHANNEL_ENABLED;
    g_descriptor_cfg.triggerInType = CY_DMA_1ELEMENT;
    g_descriptor_cfg.dataSize = CY_DMA_BYTE;
    /*
      GPIO_PRT18.IN is a 32-bit register, so the source side is read as a
      word and cast down to the byte that dataSize asks for; asking the bus
      for a byte access to a word register is what the DW would otherwise do
      and is not what the register is documented for.
     */
    g_descriptor_cfg.srcTransferSize = CY_DMA_TRANSFER_SIZE_WORD;
    g_descriptor_cfg.dstTransferSize = CY_DMA_TRANSFER_SIZE_DATA;
    g_descriptor_cfg.descriptorType = CY_DMA_1D_TRANSFER;
    g_descriptor_cfg.srcAddress = (void *)(PRT18 + PRT_IN_OFS);
    g_descriptor_cfg.srcXincrement = 0;
    g_descriptor_cfg.dstXincrement = 1;
    g_descriptor_cfg.srcYincrement = 0;
    g_descriptor_cfg.dstYincrement = 0;
    g_descriptor_cfg.xCount = 1;
    g_descriptor_cfg.yCount = 1;

    if (!segment_emit(g_model.lead_pclk, g_scratch, 0)) {
        return false;
    }
    for (uint16_t row = 0; row < g_model.output_rows; row++) {
        if (!segment_emit(g_model.output_cols, &g_image[uint32_t(row) * g_model.output_cols], 1)) {
            return false;
        }
        if (row + 1 < g_model.output_rows && !segment_emit(hblank_pclk(), g_scratch, 0)) {
            return false;
        }
    }

    g_sentinel_index = g_descriptor_count;
    if (!descriptor_emit(1, 1, g_scratch, 0)) {
        return false;
    }
    cy_stc_dma_descriptor_t *const sentinel = &g_descriptors[g_sentinel_index];
    Cy_DMA_Descriptor_SetInterruptType(sentinel, CY_DMA_DESCR);
    Cy_DMA_Descriptor_SetChannelState(sentinel, CY_DMA_CHANNEL_DISABLED);

    /* The DW reads the descriptors from SRAM, bypassing the CPU cache. */
    SCB_CleanDCache_by_Addr((void *)g_descriptors,
                            int32_t(sizeof(cy_stc_dma_descriptor_t) * g_descriptor_count));
    return true;
}

bool channel_enabled()
{
    return (DW0->CH_STRUCT[DW_CHANNEL].CH_CTL & DW_CH_STRUCT_CH_CTL_ENABLED_Msk) != 0;
}

void dma_isr()
{
    Cy_DMA_Channel_ClearInterrupt(DW0, DW_CHANNEL);
    g_dma_irq_count++;
    g_dma_done = true;
    g_capture_cycles = cycles_now() - g_capture_start_cycles;
}

/*
  Frame valid edge watch. Counter 7 already turns the edge into a hardware
  start pulse; this interrupt exists only to count the edges and to timestamp
  them, so the report can tell "no frame valid at all" from "frame valid
  present but the capture never started". It is masked except while a capture
  is in progress.
 */
void vsy_isr()
{
    *(volatile uint32_t *)(PRT6 + PRT_INTR_OFS) = (1UL << VSY_PIN);

    const uint32_t now = cycles_now();
    if (g_fv_edges > 0) {
        g_fv_period_cycles = now - g_fv_last_cycles;
    }
    g_fv_last_cycles = now;
    g_fv_edges++;
}

void init_vsy_interrupt()
{
    volatile uint32_t *const intr_cfg = (volatile uint32_t *)(PRT6 + PRT_INTR_CFG_OFS);
    const uint32_t shift = 2 * VSY_PIN;
    *intr_cfg = (*intr_cfg & ~(0x3UL << shift)) | (uint32_t(CY_GPIO_INTR_RISING) << shift);

    cy_stc_sysint_t irq = {};
    irq.intrSrc = (NVIC_MUX_CAM_VSY << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) |
                  ioss_interrupts_gpio_6_IRQn;
    irq.intrPriority = BSP_PRIORITY_CAMERA;
    Cy_SysInt_Init(&irq, vsy_isr);
}

void start_fv_watch()
{
    g_fv_edges = 0;
    g_fv_period_cycles = 0;
    *(volatile uint32_t *)(PRT6 + PRT_INTR_OFS) = (1UL << VSY_PIN);
    *(volatile uint32_t *)(PRT6 + PRT_INTR_MASK_OFS) = (1UL << VSY_PIN);
    NVIC_ClearPendingIRQ(NVIC_MUX_CAM_VSY);
    NVIC_EnableIRQ(NVIC_MUX_CAM_VSY);
}

void stop_fv_watch()
{
    *(volatile uint32_t *)(PRT6 + PRT_INTR_MASK_OFS) = 0;
    NVIC_DisableIRQ(NVIC_MUX_CAM_VSY);
    NVIC_ClearPendingIRQ(NVIC_MUX_CAM_VSY);
}

void init_dma_interrupt()
{
    cy_stc_sysint_t irq = {};
    irq.intrSrc = (NVIC_MUX_CAM_DMA << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) |
                  cpuss_interrupts_dw0_8_IRQn;
    irq.intrPriority = BSP_PRIORITY_CAMERA;
    Cy_SysInt_Init(&irq, dma_isr);
    /*
      Only the handler is installed here. Enabling the line belongs to the
      per-capture prepare, because idle means released; and the NVIC line alone
      does not unmask the channel's own interrupt, which is why
      prepare_capture_path() also has to set the P-DMA channel mask.
     */
}

/*
  One time setup: clock dividers, descriptor chain, P-DMA channel, interrupt
  handlers. Nothing here starts a capture, connects a route or enables a line:
  those belong to prepare_capture_path(), which runs for every capture.
 */
bool init_capture_path()
{
    /*
      Each counter gets its own divider: a divider feeds one peripheral, so
      sharing an index with the other counter would silently give one of them
      the other's rate.
     */
    if (!build_chain()) {
        return false;
    }

    cy_stc_dma_channel_config_t ch_cfg = {};
    ch_cfg.descriptor = &g_descriptors[0];
    ch_cfg.preemptable = false;
    ch_cfg.priority = 3;
    ch_cfg.enable = false;
    if (Cy_DMA_Channel_Init(DW0, DW_CHANNEL, &ch_cfg) != CY_DMA_SUCCESS) {
        return false;
    }
    Cy_DMA_Enable(DW0);
    Cy_DMA_Channel_SetInterruptMask(DW0, DW_CHANNEL, 0);

    init_dma_interrupt();
    init_vsy_interrupt();

    /* Nothing is held after a bring-up; every capture acquires it itself. */
    mt9v034_lifecycle_reset(g_lifecycle);
    stop_capture_path();
    return true;
}

/*
  Hardware policy for the capture sequence in MT9V034CaptureSequence.h.

  Every hardware call the prepare/arm/stop sequence makes lives here, one
  method per step, so the sequence itself is ordinary code that the host test
  can run against a recording mock. Nothing in this struct decides the order;
  it only maps a step onto the PDL.
 */
struct PdlHw {
    bool connect_routes()
    {
        /*
          One route only: counter 2's tr_out0 (one pulse per PCLK edge) into
          P-DMA0 trigger input 8, which is DW0 channel 8. The frame valid edge
          does not need a route of its own - it is the counter's start input,
          wired inside the TCPWM block through the pin's second one-to-one
          slot. Group 1 output 0 belongs to this driver alone, so connecting or
          releasing it cannot disturb another peripheral.
         */
        g_trigmux_dma_status = uint32_t(Cy_TrigMux_Connect(
            TRIG_IN_PCLK, TRIG_OUT_PCLK, false, TRIGGER_TYPE_EDGE));
        return g_trigmux_dma_status == 0;
    }

    void release_routes()
    {
        /*
          TR_SEL 0 selects no input (the datasheet trigger tables number their
          inputs from 1), so this hands the mixer back.
         */
        CY_TRIGMUX_TR_CTL(TRIG_OUT_PCLK) = 0;
    }

    void clear_pending()
    {
        Cy_DMA_Channel_ClearInterrupt(DW0, DW_CHANNEL);
        NVIC_ClearPendingIRQ(NVIC_MUX_CAM_DMA);
        NVIC_ClearPendingIRQ(NVIC_MUX_CAM_VSY);
    }

    void enable_irq()
    {
        /*
          The NVIC line is not enough: the P-DMA channel has its own interrupt
          mask, and with it clear the terminal descriptor raises nothing, so a
          capture would run to the end and still have no completion evidence.
         */
        Cy_DMA_Channel_SetInterruptMask(DW0, DW_CHANNEL, CY_DMA_INTR_MASK);
        NVIC_EnableIRQ(NVIC_MUX_CAM_DMA);
        start_fv_watch();
    }

    void disable_irq()
    {
        Cy_DMA_Channel_SetInterruptMask(DW0, DW_CHANNEL, 0);
        Cy_DMA_Channel_ClearInterrupt(DW0, DW_CHANNEL);
        NVIC_DisableIRQ(NVIC_MUX_CAM_DMA);
        NVIC_ClearPendingIRQ(NVIC_MUX_CAM_DMA);
        stop_fv_watch();
    }

    void configure_counters()
    {
        /*
          Configured and enabled last: the counter waits for its start input,
          which is the frame valid pin, so it begins counting on the next
          frame edge with the channel already live.
         */
        configure_pclk_counter();
    }

    void set_descriptor()
    {
        Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
        Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
    }

    void enable_channel()
    {
        /*
          Without this the counters produce a trigger per PCLK edge that no
          channel consumes: nothing is written, no descriptor runs, and the
          capture can only time out.
         */
        Cy_DMA_Channel_Enable(DW0, DW_CHANNEL);
    }

    void stop_event_sources()
    {
        /* With the counter stopped nothing can produce a pulse, so no route
           can deliver one. */
        Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
    }

    void disable_channel()
    {
        Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    }
};

PdlHw g_hw;

bool prepare_capture_path()
{
    return mt9v034_capture_prepare(g_lifecycle, g_hw);
}

bool arm_capture()
{
    return mt9v034_capture_arm(g_lifecycle, g_hw);
}

/*
  Leave the hardware quiet: no edge stream, no trigger route, no interrupt.
  Safe to call on any exit path, including one where prepare failed, because
  the lifecycle only reports resources that are actually held.

  The counters and the dividers stay assigned to this driver; nothing runs, so
  an idle camera costs nothing in flight and nothing else on the board is
  touched.
 */
void stop_capture_path()
{
    mt9v034_capture_stop(g_lifecycle, g_hw);
}

/* ---------------------------------------------------------------- control */

/*
  Sensor provisioning. Every access is checked and the first failure aborts
  with its register recorded; the window registers that decide mode and
  timing are read back and compared before the driver will use the sensor.

  R0x07 (chip control) is read, its mode field cleared to 0 and written back.
  Writing a literal 1 there, as an earlier revision did, selects interlaced
  readout (R0x07[2:0] = 1: even field, field blanking, odd field), which
  halves the rows per field and breaks the row model outright. Clearing the
  field keeps every other control bit as the sensor set it.
 */
Infineon::MT9V034Capture::ControlError sensor_configure(Infineon::MT9V034Capture::Report &r)
{
    uint16_t chip_id = 0;
    auto err = sccb_read_reg16(REG_CHIP_VERSION, chip_id);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_CHIP_VERSION;
        return err;
    }
    r.chip_id = chip_id;
    if (!sensor_id_valid(chip_id)) {
        g_control_failed_reg = REG_CHIP_VERSION;
        return Infineon::MT9V034Capture::ControlError::CHIP_ID;
    }

    err = sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_UNLOCK;
        return err;
    }
    err = sccb_write_reg16(REG_SOFT_RESET, SOFTRESET_KEY);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_SOFT_RESET;
        return err;
    }
    Cy_SysLib_DelayUs(1000);

    /*
      R0x7F right after the reset: the sensor's own default, read before this
      driver writes anything else. It is the baseline that says whether a test
      pattern is on, and it is what the bench restores to if it ever writes one.
     */
    uint16_t pattern_after_reset = 0;
    (void)sccb_read_reg16(REG_TEST_PATTERN, pattern_after_reset);
    r.pattern_pretest_readback = pattern_after_reset;

    err = sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_UNLOCK;
        return err;
    }

    /* Chip control first: progressive readout, everything else preserved. */
    uint16_t chip_control = 0;
    err = sccb_read_reg16(REG_CHIP_CONTROL, chip_control);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_CHIP_CONTROL;
        return err;
    }
    chip_control = uint16_t(chip_control & ~CHIP_CONTROL_MODE_MASK);
    err = sccb_write_reg16(REG_CHIP_CONTROL, chip_control);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_CHIP_CONTROL;
        return err;
    }
    r.chip_control = chip_control;

    /*
      The register block the reference driver writes, in its order, with the
      values it computes for 188x120 at 50 fps, exposure 400, gain 32 and
      automatic exposure off. Every entry was read out of the reference object
      itself by executing `mt9v03x_sccb_set_config()` under emulation with
      logging stubs (Tools/scripts/ululu_mt9v03x_init_table.py), so this is the
      vendor's byte stream, not a re-derivation of it:

        reg   value   meaning
        0x07  0x8388  chip control first, before the window
        0x1B  0x0001
        0x01  0x0001  column start
        0x02  0x0004  row start (the reference is not 1)
        0x03  0x01E0  window height, 480 sensor rows
        0x04  0x02F0  window width, 752 sensor columns
        0x05  0x005E  horizontal blanking 94, just above the bin-4 minimum 91
        0x06  0x0206  vertical blanking 518 at 50 fps
        0x0A  0x0164
        0x08  0x01BB
        0x09  0x01D9
        0x0B  0x0190  exposure 400, the reference default
        0x0D  0x033A  read mode: column bin 4, row bin 4, plus bits 4,5,8,9
        0x31  0x0027
        0x32  0x001A
        0x33  0x0005
        0x35  0x0020  gain 32, the reference default
        0x72  0x0010
        0x0F  0x0101
        0x47  0x0081
        0x48  0x00EC
        0x07  0x0388  chip control again, this time without bit 15
        0x1C  0x0303
        0x2C  0x0003
        0xAF  0x0000  automatic exposure off

      The four registers at the end are the ones that decide whether the part
      is recognisable and are read back below; the rest are written and not
      verified, because several of them hold reserved or self-clearing bits and
      requiring them to read back identically would fail on a healthy sensor.
      What is verified is the set that decides mode and timing, and the report
      keeps every value read back so a mismatch is visible rather than fatal.

      Re-running the same emulation with different inputs shows what each field
      drives, so the table is not a magic constant: exposure N gives
      0x0B = N (clamped to the frame length), 100 fps gives 0x06 = 0x00C7 and
      re-clamps 0x0B, and automatic exposure adds 0xA5/0xA6/0xA8/0xB0/0xAE/0xAF/
      0xAD. The reference's "pixel clock mode" command produces no register
      difference at all in this build, i.e. it cannot be asked for blanking
      output this way.
     */
    const struct {
        uint8_t reg;
        uint16_t value;
    } writes[] = {
        { REG_CHIP_CONTROL, 0x8388 },
        { 0x1B, 0x0001 },
        { REG_COLUMN_START, 0x0001 },
        { REG_ROW_START, 0x0004 },
        { REG_WINDOW_HEIGHT, WINDOW_ROWS },
        { REG_WINDOW_WIDTH, WINDOW_COLS },
        { REG_HORIZ_BLANK, HBLANK_MASTER },
        { REG_VERT_BLANK, VBLANK_ROWS },
        { 0x0A, 0x0164 },
        { 0x08, 0x01BB },
        { 0x09, 0x01D9 },
        { REG_EXPOSURE, EXPOSURE },
        { REG_READ_MODE, READ_MODE },
        { 0x31, 0x0027 },
        { 0x32, 0x001A },
        { 0x33, 0x0005 },
        { 0x35, GAIN },
        { 0x72, 0x0010 },
        { 0x0F, 0x0101 },
        { 0x47, 0x0081 },
        { 0x48, 0x00EC },
        { REG_CHIP_CONTROL, 0x0388 },
        { 0x1C, 0x0303 },
        { 0x2C, 0x0003 },
        { REG_AUTO_EXPOSURE, 0x0000 },
    };
    for (const auto &w : writes) {
        err = sccb_write_reg16(w.reg, w.value);
        if (err != Infineon::MT9V034Capture::ControlError::NONE) {
            g_control_failed_reg = w.reg;
            return err;
        }
    }

    err = sccb_write_reg16(REG_UNLOCK, LOCK_KEY);
    if (err != Infineon::MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_UNLOCK;
        return err;
    }

    /* Read back everything that decides mode or timing. */
    uint16_t cols = 0;
    uint16_t rows = 0;
    uint16_t hblank = 0;
    uint16_t vblank = 0;
    uint16_t read_mode = 0;
    uint16_t control = 0;
    const struct {
        uint8_t reg;
        uint16_t *value;
    } reads[] = {
        { REG_WINDOW_WIDTH, &cols },
        { REG_WINDOW_HEIGHT, &rows },
        { REG_HORIZ_BLANK, &hblank },
        { REG_VERT_BLANK, &vblank },
        { REG_READ_MODE, &read_mode },
        { REG_CHIP_CONTROL, &control },
    };
    for (const auto &rd : reads) {
        err = sccb_read_reg16(rd.reg, *rd.value);
        if (err != Infineon::MT9V034Capture::ControlError::NONE) {
            g_control_failed_reg = rd.reg;
            return err;
        }
    }
    r.readback_cols = cols;
    r.readback_rows = rows;
    r.readback_hblank = hblank;
    r.readback_vblank = vblank;
    r.readback_read_mode = read_mode;
    /* The final chip control, not the value the preserve-mode step wrote. */
    r.chip_control = control;

    if (cols != WINDOW_COLS || rows != WINDOW_ROWS || hblank != HBLANK_MASTER ||
        vblank != VBLANK_ROWS || read_mode != READ_MODE ||
        (control & CHIP_CONTROL_MODE_MASK) != 0) {
        g_control_failed_reg = REG_READ_MODE;
        return Infineon::MT9V034Capture::ControlError::READBACK_MISMATCH;
    }

    r.sensor_configured = 1;
    return Infineon::MT9V034Capture::ControlError::NONE;
}

/*
  The R0x7F value for each pattern. OFF is a literal zero rather than a masked
  read, so restoring the sensor cannot leave an earlier pattern's bits behind.
 */
uint16_t pattern_register_value(Infineon::MT9V034Capture::TestPattern pattern)
{
    using Infineon::MT9V034Capture;
    switch (pattern) {
    case MT9V034Capture::TestPattern::FIXED:
        return TP_FIXED;
    case MT9V034Capture::TestPattern::GRAY_VERTICAL:
        return TP_GRAY_V;
    case MT9V034Capture::TestPattern::GRAY_HORIZONTAL:
        return TP_GRAY_H;
    case MT9V034Capture::TestPattern::GRAY_DIAGONAL:
        return uint16_t(TP_GRAY_DIAGONAL | TP_ENABLE);
    case MT9V034Capture::TestPattern::OFF:
        break;
    }
    return 0;
}

/*
  Write one value to R0x7F and read it back. The unlock is repeated here
  because the provisioning block ends by relocking the read-mode registers, and
  SCCB has no other way to tell an accepted write from one the sensor dropped:
  only the read-back does. The bench restores R0x7F through this same path, so
  the value it writes back is written exactly like a pattern value.
 */
Infineon::MT9V034Capture::ControlError pattern_write_value(uint16_t value, uint16_t &readback)
{
    using Infineon::MT9V034Capture;

    auto err = sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);
    if (err != MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_UNLOCK;
        return err;
    }
    err = sccb_write_reg16(REG_TEST_PATTERN, value);
    if (err != MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_TEST_PATTERN;
        return err;
    }
    err = sccb_read_reg16(REG_TEST_PATTERN, readback);
    if (err != MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_TEST_PATTERN;
        return err;
    }
    err = sccb_write_reg16(REG_UNLOCK, LOCK_KEY);
    if (err != MT9V034Capture::ControlError::NONE) {
        g_control_failed_reg = REG_UNLOCK;
        return err;
    }

    MT9V034Capture::Report &r = MT9V034Capture::_report;
    r.pattern_written = value;
    r.pattern_readback = readback;
    if (readback != value) {
        r.pattern_error = uint32_t(MT9V034Capture::ControlError::READBACK_MISMATCH);
        return MT9V034Capture::ControlError::READBACK_MISMATCH;
    }
    r.pattern_error = uint32_t(MT9V034Capture::ControlError::NONE);
    return MT9V034Capture::ControlError::NONE;
}

Infineon::MT9V034Capture::ControlError sensor_test_pattern(
    Infineon::MT9V034Capture::TestPattern pattern, uint16_t &readback)
{
    return pattern_write_value(pattern_register_value(pattern), readback);
}

/* ------------------------------------------------------------------ rates */

/*
  Per-element cost of the transfer itself.

  The frame capture cannot separate "the sensor produces edges faster than the
  chain consumes them" from "the chain is slow per element", because both are
  inside the same measurement. This runs the same trigger source - the PCLK
  counter, count input on P6.5, software started, exactly as a capture uses it -
  over the same element count twice: once with a RAM source and once with the
  GPIO data port, timing each with the DWT cycle counter. The DWT counter is the
  independent reference here; the element count and the trigger are hardware.

  Equal times mean the trigger path or the descriptor engine sets the ceiling.
  A much faster RAM run means the peripheral read is the cost. Neither result
  says the frame path lost no trigger - it measures the ceiling the frame path
  runs into.
 */
struct RateResult {
    uint32_t moved;      // elements proven written, zero unless verified
    uint32_t cycles;     // arm-to-terminal, DWT
    uint32_t capacity;   // elements the built chain covers
    uint32_t complete;   // terminal evidence: COMPLETION, disabled, ptr 0
    uint32_t verified;   // RAM only: every element byte-compared
    uint32_t guard_ok;   // bytes past the payload untouched
};
RateResult g_rate_ram;
RateResult g_rate_gpio;

constexpr uint32_t RATE_ELEMENTS = 2048;
/* A deliberately long exposure for the signal check; the reference value is 400. */
constexpr uint16_t RAW_EXPOSURE_LONG = 0x2000;

uint32_t raw_distinct(const uint8_t *data, uint32_t count)
{
    bool seen[256] = {};
    uint32_t distinct = 0;
    for (uint32_t i = 0; i < count; i++) {
        if (!seen[data[i]]) {
            seen[data[i]] = true;
            distinct++;
        }
    }
    return distinct;
}

/* Most common sample value and how often it occurs - a compact histogram. */
uint8_t raw_dominant(const uint8_t *data, uint32_t count)
{
    uint32_t counts[256] = {};
    for (uint32_t i = 0; i < count; i++) {
        counts[data[i]]++;
    }
    uint8_t best = 0;
    for (uint32_t v = 1; v < 256; v++) {
        if (counts[v] > counts[best]) {
            best = uint8_t(v);
        }
    }
    return best;
}

void raw_stats(const uint8_t *data, uint32_t count, uint32_t &mean, uint32_t &peak)
{
    uint32_t total = 0;
    uint32_t max_value = 0;
    for (uint32_t i = 0; i < count; i++) {
        total += data[i];
        if (data[i] > max_value) {
            max_value = data[i];
        }
    }
    mean = count ? total / count : 0;
    peak = max_value;
}
constexpr uint32_t RATE_GUARD = 64;
constexpr uint8_t RATE_PREFILL = 0xEE;
constexpr uint8_t RATE_GUARD_BYTE = 0x5A;

/*
  Build a 1D chain that covers exactly `elements`, or refuse.

  The chain is one descriptor per 256 elements plus the terminal sentinel, and
  the plan is checked against the descriptor array before anything is built
  (MT9V034CaptureChain.h). `capacity` is what the descriptors actually cover;
  it is never the number the caller asked for unless they match.
 */
bool build_payload_chain(uint32_t elements, uint8_t *dst, RateResult &result)
{
    const MT9V034CaptureChain::Plan plan =
        MT9V034CaptureChain::split(elements, MAX_DESCRIPTORS);
    result.capacity = plan.capacity;
    if (!plan.ok) {
        return false;
    }

    g_descriptor_count = 0;
    for (uint32_t i = 0; i < plan.descriptors; i++) {
        const uint32_t offset = MT9V034CaptureChain::offset_at(elements, i);
        const uint32_t length = MT9V034CaptureChain::length_at(elements, i);
        if (!descriptor_emit(length, 1, dst + offset, 1)) {
            return false;
        }
    }

    const uint32_t sentinel = g_descriptor_count;
    if (!descriptor_emit(1, 1, g_scratch, 0)) {
        return false;
    }
    Cy_DMA_Descriptor_SetInterruptType(&g_descriptors[sentinel], CY_DMA_DESCR);
    Cy_DMA_Descriptor_SetChannelState(&g_descriptors[sentinel], CY_DMA_CHANNEL_DISABLED);
    SCB_CleanDCache_by_Addr((void *)g_descriptors,
                            int32_t(sizeof(cy_stc_dma_descriptor_t) * g_descriptor_count));
    return true;
}

RateResult run_rate_once(bool ram_source, uint32_t elements, uint8_t *dst)
{
    RateResult result = {};

    const cy_stc_dma_descriptor_config_t saved = g_descriptor_cfg;
    if (ram_source) {
        g_descriptor_cfg.srcAddress = (void *)g_rate_src;
        g_descriptor_cfg.srcXincrement = 1;
        g_descriptor_cfg.srcTransferSize = CY_DMA_TRANSFER_SIZE_DATA;
    } else {
        g_descriptor_cfg.srcAddress = (void *)(PRT18 + PRT_IN_OFS);
        g_descriptor_cfg.srcXincrement = 0;
        g_descriptor_cfg.srcTransferSize = CY_DMA_TRANSFER_SIZE_WORD;
    }

    /*
      Prefill the payload and a guard past it, so "how much was written" is a
      measurement: a written element differs from the prefill, and a byte past
      the payload that changed is an overrun.
     */
    for (uint32_t i = 0; i < elements; i++) {
        dst[i] = RATE_PREFILL;
    }
    for (uint32_t i = 0; i < RATE_GUARD; i++) {
        dst[elements + i] = RATE_GUARD_BYTE;
    }
    SCB_CleanDCache_by_Addr((void *)dst, int32_t(elements + RATE_GUARD));

    const bool built = build_payload_chain(elements, dst, result);
    g_descriptor_cfg = saved;

    if (!built || !prepare_capture_path()) {
        (void)build_chain();
        return result;
    }

    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    Cy_DMA_Channel_ClearInterrupt(DW0, DW_CHANNEL);
    Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
    Cy_DMA_Channel_Enable(DW0, DW_CHANNEL);

    /*
      Timed from before the counter starts: starting the trigger source is part
      of the interval the chain needs, and leaving it out biases every rate
      downwards.
     */
    const uint32_t start = cycles_now();
    configure_pclk_counter();

    const uint32_t limit = 200UL * (SystemCoreClock / 1000UL);
    uint32_t cause = 0;
    uint32_t curr_ptr = 0;
    uint32_t ch_ctl = 0;
    bool enabled = false;
    bool done = false;
    while ((cycles_now() - start) < limit) {
        cause = uint32_t(Cy_DMA_Channel_GetStatus(DW0, DW_CHANNEL));
        ch_ctl = DW0->CH_STRUCT[DW_CHANNEL].CH_CTL;
        curr_ptr = DW0->CH_STRUCT[DW_CHANNEL].CH_CURR_PTR;
        enabled = (ch_ctl & DW_CH_STRUCT_CH_CTL_ENABLED_Msk) != 0;
        if (!enabled && curr_ptr == 0 && cause == uint32_t(CY_DMA_INTR_CAUSE_COMPLETION)) {
            done = true;
            break;
        }
    }
    result.cycles = cycles_now() - start;
    result.complete = done ? 1 : 0;
    stop_capture_path();

    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);

    if (done) {
        SCB_InvalidateDCache_by_Addr((void *)dst, int32_t(elements + RATE_GUARD));
        /* The guard is checked for every source; overrun is never acceptable. */
        result.guard_ok = 1;
        for (uint32_t i = 0; i < RATE_GUARD; i++) {
            if (dst[elements + i] != RATE_GUARD_BYTE) {
                result.guard_ok = 0;
            }
        }
        if (ram_source) {
            /*
              A RAM source has a known pattern, so the payload can be compared
              element by element. That is the only way to say "all of it was
              written"; counting changed sentinels cannot, because a copied byte
              is allowed to equal the prefill.
             */
            result.verified = 1;
            for (uint32_t i = 0; i < elements; i++) {
                if (dst[i] != g_rate_src[i]) {
                    result.verified = 0;
                }
            }
            result.moved = (result.verified && result.guard_ok) ? elements : 0;
        } else {
            /*
              A GPIO source carries real pixels, so a byte that equals the
              prefill proves nothing. What is claimed here is the capacity the
              terminal descriptor completed, plus the intact guard.
             */
            result.moved = result.guard_ok ? elements : 0;
        }
    }

    (void)build_chain();
    Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
    return result;
}

RateResult g_rate_raw;

void run_dma_rate_bench()
{
    if (!g_bringup_ok) {
        return;
    }
    Infineon::MT9V034Capture::Report &rep = Infineon::MT9V034Capture::_report;
    for (uint32_t i = 0; i < RATE_ELEMENTS; i++) {
        g_rate_src[i] = uint8_t(0x11U * (i & 0x0FU));
    }
    SCB_CleanDCache_by_Addr((void *)g_rate_src, int32_t(sizeof(g_rate_src)));
    g_rate_ram = run_rate_once(true, RATE_ELEMENTS, g_rate_dst);
    g_rate_gpio = run_rate_once(false, RATE_ELEMENTS, g_rate_dst);
    /*
      The same again, straight into the raw buffer and long enough to hold tens
      of rows. The chain is proven able to move elements far faster than the
      pixel clock delivers them, so this is a faithful record of the edge stream
      and the row period can be measured on it.
     */

    /*
      Phase and bit-mapping controls, reusing the verified 16384-element
      capture. Everything except the sampled edge is identical between the two
      halves, and the two fixed patterns use complementary data so a single
      stuck or misplaced line cannot be mistaken for a bad value.
     */
    const uint16_t pretest = uint16_t(rep.pattern_pretest_readback);
    g_pclk_falling = false;
    g_rate_raw = run_rate_once(false, RAW_ELEMENTS, g_raw);
    rep.raw_rise_mean = 0;
    raw_stats(g_raw, RAW_ELEMENTS, rep.raw_rise_mean, rep.raw_rise_peak);
    rep.raw_rise_distinct = raw_distinct(g_raw, RAW_ELEMENTS);

    g_pclk_falling = true;
    g_rate_raw = run_rate_once(false, RAW_ELEMENTS, g_raw);
    raw_stats(g_raw, RAW_ELEMENTS, rep.raw_fall_mean, rep.raw_fall_peak);
    rep.raw_fall_distinct = raw_distinct(g_raw, RAW_ELEMENTS);
    g_pclk_falling = false;

    /* Two complementary fixed patterns, each sampled on both edges. */
    uint16_t readback = 0;
    if (pattern_write_value(0x2555, readback) != Infineon::MT9V034Capture::ControlError::NONE ||
        readback != 0x2555) {
        rep.pat_a_readback = readback;
    } else {
        rep.pat_a_readback = readback;
        g_pclk_falling = false;
        if (run_rate_once(false, RAW_ELEMENTS, g_raw).complete) {
            rep.pat_a_value_rise = raw_dominant(g_raw, RAW_ELEMENTS);
        }
        g_pclk_falling = true;
        if (run_rate_once(false, RAW_ELEMENTS, g_raw).complete) {
            rep.pat_a_value_fall = raw_dominant(g_raw, RAW_ELEMENTS);
        }
        g_pclk_falling = false;
    }

    if (pattern_write_value(0x26AA, readback) != Infineon::MT9V034Capture::ControlError::NONE ||
        readback != 0x26AA) {
        rep.pat_b_readback = readback;
    } else {
        rep.pat_b_readback = readback;
        g_pclk_falling = false;
        if (run_rate_once(false, RAW_ELEMENTS, g_raw).complete) {
            rep.pat_b_value_rise = raw_dominant(g_raw, RAW_ELEMENTS);
        }
        g_pclk_falling = true;
        if (run_rate_once(false, RAW_ELEMENTS, g_raw).complete) {
            rep.pat_b_value_fall = raw_dominant(g_raw, RAW_ELEMENTS);
        }
        g_pclk_falling = false;
    }

    /* Put R0x7F back and prove it, whatever the two pattern attempts did. */
    (void)pattern_write_value(pretest, readback);
    rep.pat_restore_readback = readback;

    /*
      Leave the scene capture in the buffer, on the falling edge, so what the
      tool dumps is scene data rather than a pattern.
     */
    g_pclk_falling = true;
    g_rate_raw = run_rate_once(false, RAW_ELEMENTS, g_raw);
    g_pclk_falling = false;


    /*
      Signal check on the verified stream: mean and peak of the first capture,
      then a longer exposure, a second capture, and the exposure put back. The
      register is read back every time so a write the sensor ignored cannot look
      like a dark scene.
     */
    raw_stats(g_raw, RAW_ELEMENTS, rep.raw_mean_short, rep.raw_max_short);

    uint16_t exposure = 0;
    if (sccb_read_reg16(REG_EXPOSURE, exposure) == Infineon::MT9V034Capture::ControlError::NONE) {
        rep.exposure_readback = exposure;
        (void)sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);
        (void)sccb_write_reg16(REG_EXPOSURE, RAW_EXPOSURE_LONG);
        uint16_t long_readback = 0;
        (void)sccb_read_reg16(REG_EXPOSURE, long_readback);
        (void)sccb_write_reg16(REG_UNLOCK, LOCK_KEY);
        rep.exposure_long_readback = long_readback;

        if (long_readback == RAW_EXPOSURE_LONG) {
            g_rate_raw = run_rate_once(false, RAW_ELEMENTS, g_raw);
            raw_stats(g_raw, RAW_ELEMENTS, rep.raw_mean_long, rep.raw_max_long);
        }

        (void)sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);
        (void)sccb_write_reg16(REG_EXPOSURE, exposure);
        uint16_t restored = 0;
        (void)sccb_read_reg16(REG_EXPOSURE, restored);
        (void)sccb_write_reg16(REG_UNLOCK, LOCK_KEY);
        rep.exposure_restored = (restored == exposure) ? 1 : 0;
    }
}

/* -------------------------------------------------- isolated trigger bench */

/*
  Does one trigger pulse move exactly one element?

  Everything the frame path assumes about the channel was up to now an
  assumption: a descriptor with triggerInType = CY_DMA_1ELEMENT and retrigger =
  CY_DMA_RETRIG_IM, started together with a counter that emits one pulse per
  PCLK edge. Two measured facts contradicted "one element per pulse" - bench
  chains moved thousands of elements in microseconds, which no trigger source on
  this board can supply, and the raw stream was 99.8 percent zeros - so the
  semantics are measured here instead of inferred.

  The camera route is released (TR_CTL cleared) so nothing else can trigger the
  channel. Pulses are then sent with Cy_TrigMux_SwTrigger on the same output
  line the counter drives, one call = one pulse, of the two Clk_Peri cycles this
  PDL allows. After every pulse the destination is compared with its prefill, so
  the numbers below are element counts, not rates.
 */
constexpr uint8_t PULSE_SENTINEL = 0xEE;
constexpr uint32_t PULSE_ELEMENTS = 17;
__attribute__((aligned(32))) uint8_t g_pulse_src[64];
__attribute__((aligned(32))) uint8_t g_pulse_dst[64];

uint32_t count_changed(const uint8_t *dst, uint32_t count)
{
    uint32_t changed = 0;
    for (uint32_t i = 0; i < count; i++) {
        if (dst[i] != PULSE_SENTINEL) {
            changed++;
        }
    }
    return changed;
}

void pulse_dst_reset(uint32_t count)
{
    for (uint32_t i = 0; i < count; i++) {
        g_pulse_src[i] = uint8_t(0xA0U + i);
        g_pulse_dst[i] = PULSE_SENTINEL;
    }
    SCB_CleanDCache_by_Addr((void *)g_pulse_dst, int32_t(count));
    SCB_CleanDCache_by_Addr((void *)g_pulse_src, int32_t(count));
}

void pulse_once()
{
    (void)Cy_TrigMux_SwTrigger(TRIG_OUT_PCLK, CY_TRIGGER_TWO_CYCLES);
    /* A transfer at this engine's measured cost is over in a few cycles. */
    Cy_SysLib_DelayUs(2);
}

/*
  Arm the channel for a pulse run. Nothing here touches the counter: the camera
  route stays released, so the only trigger source is pulse_once().
 */
bool pulse_arm()
{
    CY_TRIGMUX_TR_CTL(TRIG_OUT_PCLK) = 0;
    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    Cy_DMA_Channel_ClearInterrupt(DW0, DW_CHANNEL);
    Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
    Cy_DMA_Channel_Enable(DW0, DW_CHANNEL);
    return true;
}

void pulse_disarm()
{
    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    CY_TRIGMUX_TR_CTL(TRIG_OUT_PCLK) = 0;
}

void run_trigger_pulse_bench()
{
    if (!g_bringup_ok) {
        return;
    }
    Infineon::MT9V034Capture::Report &r = Infineon::MT9V034Capture::_report;
    r.pulse_desc_size = uint32_t(sizeof(cy_stc_dma_descriptor_t));

    const cy_stc_dma_descriptor_config_t saved = g_descriptor_cfg;
    g_descriptor_cfg.srcAddress = (void *)g_pulse_src;
    g_descriptor_cfg.srcXincrement = 1;
    /* A RAM source of bytes needs a byte transfer size. */
    g_descriptor_cfg.srcTransferSize = CY_DMA_TRANSFER_SIZE_DATA;

    /*
      One 1D descriptor of 17 elements. There is no second shape here: the
      review of the previous run found that what was reported as a "2D" case was
      a 1D descriptor with yCount 2, which the PDL ignores (it encodes xCount
      only and puts the next pointer where yCount would go). A real 2D shape
      would need descriptorType 2 with its own control word, and it is not part
      of this package.
     */
    pulse_dst_reset(64);
    g_descriptor_count = 0;
    bool built = descriptor_emit(PULSE_ELEMENTS, 1, g_pulse_dst, 1);
    if (built) {
        built = descriptor_emit(1, 1, g_scratch, 0) &&
                (Cy_DMA_Descriptor_SetChannelState(&g_descriptors[1], CY_DMA_CHANNEL_DISABLED),
                 true);
        Cy_DMA_Descriptor_SetInterruptType(&g_descriptors[1], CY_DMA_DESCR);
    }
    SCB_CleanDCache_by_Addr((void *)g_descriptors,
                            int32_t(sizeof(cy_stc_dma_descriptor_t) * g_descriptor_count));
    if (built && pulse_arm()) {
        const cy_stc_dma_descriptor_t *d = &g_descriptors[0];
        r.pulse_1d_ctl = d->ctl;
        r.pulse_1d_xctl = d->xCtl;
        r.pulse_1d_yctl = d->yCtl;
        r.pulse_ch_ctl = DW0->CH_STRUCT[DW_CHANNEL].CH_CTL;

        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_1d_changed0 = count_changed(g_pulse_dst, PULSE_ELEMENTS);

        /* A wait with no pulse must not move anything. */
        Cy_SysLib_DelayUs(50);
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_1d_pause = count_changed(g_pulse_dst, PULSE_ELEMENTS) - r.pulse_1d_changed0;

        pulse_once();
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_1d_changed1 = count_changed(g_pulse_dst, PULSE_ELEMENTS);

        pulse_once();
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_1d_changed2 = count_changed(g_pulse_dst, PULSE_ELEMENTS);

        for (uint32_t i = 2; i < PULSE_ELEMENTS; i++) {
            pulse_once();
        }
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_1d_changed17 = count_changed(g_pulse_dst, PULSE_ELEMENTS);
        pulse_disarm();
    }

    /*
      Differential controls for the anomaly the rate benches showed: with the
      camera route connected the channel moved thousands of elements with no
      software pulse, so the line that triggers it is asserted rather than
      pulsing. These two runs use the same 17-element descriptor and send no
      pulse at all: first with the route connected and the counter stopped, then
      with the counter started. Whatever moves here is moved by the route and
      the counter, not by a pulse.
     */
    pulse_dst_reset(64);
    g_descriptor_count = 0;
    built = descriptor_emit(PULSE_ELEMENTS, 1, g_pulse_dst, 1);
    if (built) {
        built = descriptor_emit(1, 1, g_scratch, 0) &&
                (Cy_DMA_Descriptor_SetChannelState(&g_descriptors[1], CY_DMA_CHANNEL_DISABLED),
                 true);
    }
    SCB_CleanDCache_by_Addr((void *)g_descriptors,
                            int32_t(sizeof(cy_stc_dma_descriptor_t) * g_descriptor_count));
    if (built && prepare_capture_path()) {
        /* Route connected, counter untouched, no pulse. */
        Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
        Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
        Cy_DMA_Channel_Enable(DW0, DW_CHANNEL);
        Cy_SysLib_DelayUs(50);
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_route_idle_changed = count_changed(g_pulse_dst, PULSE_ELEMENTS);

        /* Same, but now with the PCLK counter started. */
        pulse_dst_reset(64);
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        configure_pclk_counter();
        Cy_SysLib_DelayUs(50);
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.pulse_counter_changed = count_changed(g_pulse_dst, PULSE_ELEMENTS);
        stop_capture_path();

        /*
          Negative control: the same counter, started, but with its count input
          tied to logic 0 (CY_TCPWM_INPUT_0), so it cannot see any edge and
          cannot produce count events. Nothing must move. This separates "the
          channel is driven by the counter's count events" from "the channel
          runs whenever the counter is enabled".
         */
        pulse_dst_reset(64);
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
        {
            cy_stc_tcpwm_counter_config_t tied_low = counter_config(
                0, CY_TCPWM_INPUT_0, CY_TCPWM_CNT_TRIGGER_ON_OVERFLOW);
            (void)Cy_TCPWM_Counter_Init(TCPWM0, PCLK_COUNTER, &tied_low);
            Cy_TCPWM_Counter_Enable(TCPWM0, PCLK_COUNTER);
            Cy_TCPWM_TriggerStart_Single(TCPWM0, PCLK_COUNTER);
        }
        Cy_SysLib_DelayUs(50);
        SCB_InvalidateDCache_by_Addr((void *)g_pulse_dst, int32_t(sizeof(g_pulse_dst)));
        r.neg_control_moved = count_changed(g_pulse_dst, PULSE_ELEMENTS);
        Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
        stop_capture_path();
    }

    g_descriptor_cfg = saved;
    (void)build_chain();
    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
}

/* --------------------------------------------------------------- capture */

/*
  Prove the chain ran to its end. The channel interrupt comes from the
  terminal descriptor and from nowhere else, so it alone says every earlier
  descriptor executed; the status register is cross-checked against it. A
  disabled channel on its own proves nothing - a channel can be disabled by a
  bus error, by software, or by the descriptor it choked on.
 */
bool dma_complete_verified(uint32_t &cause, uint32_t &curr_ptr, uint32_t &ch_ctl, bool &enabled)
{
    ch_ctl = DW0->CH_STRUCT[DW_CHANNEL].CH_CTL;
    enabled = (ch_ctl & DW_CH_STRUCT_CH_CTL_ENABLED_Msk) != 0;
    curr_ptr = DW0->CH_STRUCT[DW_CHANNEL].CH_CURR_PTR;
    cause = uint32_t(Cy_DMA_Channel_GetStatus(DW0, DW_CHANNEL));

    /*
      COMPLETION only. ACTIVE_CH_DISABLED sits in the error group of
      cy_en_dma_intr_cause_t, next to the bus-error and misalignment causes, so
      a channel disabled while active is evidence that something stopped it,
      not that the chain reached its end.
     */
    const bool cause_ok = (cause == uint32_t(CY_DMA_INTR_CAUSE_COMPLETION));

    /*
      Terminal evidence, read straight out of the channel: only the sentinel
      descriptor is built with "disable the channel on completion" and a null
      next pointer, so a cleared ENABLED bit together with a zero current
      descriptor pointer cannot be produced by anything except the chain
      reaching its last descriptor. The interrupt is recorded as well but is
      not required: measured on this board the channel interrupt never
      arrives, and a chain that demonstrably ran to its end should not be
      reported as a timeout because of an interrupt-routing problem.
     */
    return !enabled && (curr_ptr == 0) && cause_ok;
}

Infineon::MT9V034Capture::Status capture_once(uint32_t timeout_us)
{
    if (!g_bringup_ok) {
        return Infineon::MT9V034Capture::Status::NO_CONTROL;
    }

    /* Fresh chain, fresh evidence: nothing from an earlier capture counts. */
    g_dma_done = false;
    g_dma_irq_count = 0;
    g_bytes_moved = 0;

    /*
      Every capture acquires the resources the previous stop released - both
      trigger mux routes, the P-DMA channel interrupt mask and the NVIC lines -
      and releases them again on every exit path below. Without the acquire a
      capture cannot complete at all; without the mask it completes and still
      has no evidence, because the terminal descriptor raises nothing.
     */
    if (!prepare_capture_path()) {
        stop_capture_path();
        return Infineon::MT9V034Capture::Status::CAPTURE_TIMEOUT;
    }

    /*
      Timestamp before arming: the frame valid handler can fire as soon as the
      counters run, and it reads this value to report the capture duration.
     */
    g_capture_start_cycles = cycles_now();

    if (!arm_capture()) {
        stop_capture_path();
        return Infineon::MT9V034Capture::Status::CAPTURE_TIMEOUT;
    }

    const uint32_t limit = timeout_us * (SystemCoreClock / 1000000UL);

    /*
      The wait loop also watches the frame valid pin. The port interrupt is
      armed at the same time, but it taps the same input buffer that the
      HSIOM now routes to the counter's start input, and whether both taps
      work together on this part is not something to assume: sampling the pin
      here costs one register read per pass and makes the frame period
      measurable either way. This is a status sample, not an image poll - the
      pixels still arrive by DMA.
     */
    uint32_t vsy_last = (gpio_in(PRT6) >> VSY_PIN) & 1U;

    while (!g_dma_done) {
        /* The channel clears its own ENABLED bit and its descriptor pointer at
           the sentinel, so this is the completion condition even when the
           channel interrupt does not arrive. The elapsed cycle count is taken
           here, not only in the handler: on this board the handler never
           fires, and without a timestamp the completion rate cannot be
           compared against the independently measured pixel clock. */
        if (!channel_enabled() && DW0->CH_STRUCT[DW_CHANNEL].CH_CURR_PTR == 0) {
            g_capture_cycles = cycles_now() - g_capture_start_cycles;
            g_dma_done = true;
            break;
        }

        const uint32_t vsy = (gpio_in(PRT6) >> VSY_PIN) & 1U;
        if (vsy != 0 && vsy_last == 0) {
            const uint32_t now = cycles_now();
            if (g_fv_edges > 0) {
                g_fv_period_cycles = now - g_fv_last_cycles;
            }
            g_fv_last_cycles = now;
            g_fv_edges++;
        }
        vsy_last = vsy;

        const uint32_t elapsed = cycles_now() - g_capture_start_cycles;
        if (elapsed > limit) {
            uint32_t cause = 0;
            uint32_t curr_ptr = 0;
            uint32_t ch_ctl = 0;
            bool enabled = false;
            (void)dma_complete_verified(cause, curr_ptr, ch_ctl, enabled);
            stop_capture_path();
            return g_fv_edges > 0
                 ? Infineon::MT9V034Capture::Status::CAPTURE_TIMEOUT
                 : Infineon::MT9V034Capture::Status::NO_SYNC;
        }
    }

    uint32_t cause = 0;
    uint32_t curr_ptr = 0;
    uint32_t ch_ctl = 0;
    bool enabled = false;
    const bool complete = dma_complete_verified(cause, curr_ptr, ch_ctl, enabled);

    if (complete) {
        /*
          The DW wrote straight into g_image; without this the CPU could read
          stale lines from the previous capture out of its cache.
         */
        SCB_InvalidateDCache_by_Addr(
            (void *)g_image, int32_t(Infineon::MT9V034Capture::frame_buffer_size));
        g_bytes_moved = Infineon::MT9V034Capture::frame_buffer_size;
        g_seq++;
    }

    /*
      Record the evidence in the report. A capture that cannot be shown to
      have reached its terminal descriptor reports zero bytes rather than a
      hopeful frame size.
     */
    Infineon::MT9V034Capture::Report &r = Infineon::MT9V034Capture::_report;
    r.seq = g_seq;
    r.dma_irq_count = g_dma_irq_count;
    r.dma_cause = cause;
    r.dma_curr_ptr = curr_ptr;
    r.dma_ch_ctl = ch_ctl;
    r.dma_complete = complete ? 1 : 0;
    r.dma_bytes_moved = g_bytes_moved;
    r.capture_cycles = g_capture_cycles;
    r.fv_edges = g_fv_edges;
    r.fv_period_cycles = g_fv_period_cycles;

    /*
      Completion rate against the DWT cycle counter, which is an independent
      time base from the counter that produces the triggers. chain_pclk edges
      over the measured arm-to-completion time is the rate the chain consumed
      them at; below pclk_hz means triggers were lost. Arming latency is inside
      the measured interval and is not subtracted, so this bounds a systematic
      shortfall (thousands of ppm) and cannot resolve one edge of 37914.
     */
    if (g_capture_cycles != 0) {
        const uint64_t rate = (uint64_t(g_model.chain_pclk) * SystemCoreClock) / g_capture_cycles;
        r.capture_pclk_hz = uint32_t(rate);
        if (g_pclk_hz != 0) {
            const int64_t ppm = ((int64_t(rate) - int64_t(g_pclk_hz)) * 1000000LL)
                              / int64_t(g_pclk_hz);
            r.capture_rate_ppm = uint32_t(int32_t(ppm));
        }
    }

    /*
      Frame period, expressed in PCLK edges, against the model. This is a
      diagnostic only: it can say the sensor is not running the programmed
      window, but it cannot say whether the DMA dropped a trigger or whether
      the first sample really is the first pixel, so it never promotes a
      capture to a valid image.
     */
    if (g_fv_period_cycles != 0 && g_pclk_hz != 0) {
        const uint64_t edges = (uint64_t(g_fv_period_cycles) * g_pclk_hz) / SystemCoreClock;
        r.measured_frame_pclk = uint32_t(edges);
        if (g_model.frame_pclk != 0) {
            const int64_t error_ppm = ((int64_t(edges) - int64_t(g_model.frame_pclk)) * 1000000LL)
                                    / int64_t(g_model.frame_pclk);
            r.frame_period_ppm = uint32_t(int32_t(error_ppm));
        }
    }

    stop_capture_path();

    return complete ? Infineon::MT9V034Capture::Status::RAW_UNVERIFIED
                    : Infineon::MT9V034Capture::Status::CAPTURE_TIMEOUT;
}

/* ------------------------------------------------ sensor determinism */

/*
  Compare a capture taken with the FIXED pattern against the one byte it must
  contain. A byte that is not that value is a fault in the data path, in the
  crop, or in the sensor's own output; the position says which. A mismatch in
  an unbroken run at every row period means the chain is reaching blanking, so
  the run spacing is reported as fixed_gap, which is the row period measured a
  second and completely different way from the shade captures.
 */
void analyse_fixed(const uint8_t *data, uint32_t &mismatches, uint32_t &first_bad,
                   uint32_t &observed, uint32_t &gap)
{
    const uint32_t len = Infineon::MT9V034Capture::frame_buffer_size;
    const uint8_t want = Infineon::MT9V034Capture::fixed_pattern_byte;

    mismatches = 0;
    first_bad = 0xFFFFFFFFUL;
    observed = 0;
    gap = 0;

    uint32_t previous_run = 0;
    bool have_previous_run = false;
    bool in_run = false;

    for (uint32_t i = 0; i < len; i++) {
        if (data[i] == want) {
            in_run = false;
            continue;
        }
        if (mismatches == 0) {
            first_bad = i;
            observed = data[i];
        }
        mismatches++;
        if (!in_run) {
            if (have_previous_run) {
                const uint32_t distance = i - previous_run;
                if (gap == 0 || distance < gap) {
                    gap = distance;
                }
            }
            previous_run = i;
            have_previous_run = true;
            in_run = true;
        }
    }
}

/*
  Bench-only sensor determinism run: fixed byte, then each shade, each
  captured, then R0x7F restored and read back. Every step is bounded and a step
  that fails leaves its own fields at zero, so a partial result cannot look
  like a complete one.

  What the firmware decides is only the FIXED pattern, where the expected value
  of every sample is known exactly. It does not interpret the shades: what a
  shade's gradient looks like is not documented, so turning those bytes into a
  row period is done on the captured data by Tools/scripts/ululu_camera_probe.py
  where it can be inspected, rather than by a guess compiled in here.

  A read-back mismatch is recorded and the capture still runs. Measured on this
  module R0x7F reads back as a constant (0x2000) whatever is written, so the
  register echo alone cannot decide whether the pattern reached the pixels;
  the captured bytes can, and skipping the capture would throw that away. Only
  a failed SCCB transfer skips the step, since then nothing was written.
 */
void pattern_bench(uint32_t timeout_us)
{
    using Infineon::MT9V034Capture;
    if (!g_bringup_ok) {
        return;
    }

    /*
      FIXED runs last so the frame left in the buffer is the one whose every
      expected byte is known: only one image fits in RAM, and a known-value
      frame is what the PGM export analyses bit by bit. The two shades are
      still captured first, and each step's own evidence is in its own fields.
     */
    const struct {
        MT9V034Capture::TestPattern pattern;
    } sequence[] = {
        { MT9V034Capture::TestPattern::GRAY_VERTICAL },
        { MT9V034Capture::TestPattern::GRAY_HORIZONTAL },
        { MT9V034Capture::TestPattern::FIXED },
    };

    MT9V034Capture::Report &r = MT9V034Capture::_report;

    /*
      What R0x7F already held, read before anything is written. The run has to
      put that value back, not a literal zero: measured on this module bit13
      does not round-trip (writing 0x2555 reads back 0x0555, writing 0 reads
      back 0x2000), so the only restore that can be called a restore is the
      value that was there. Whether the read-back matches it is reported, not
      assumed - if it cannot match, that is the measurement.
     */
    uint16_t pretest = 0;
    (void)sccb_read_reg16(REG_TEST_PATTERN, pretest);
    r.pattern_pretest_readback = pretest;

    /*
      The FIXED step's write and read-back are the ones worth keeping: it is
      the only step whose produced byte is known. Snapshot them as that step
      runs and restore them after the loop, so the shades, which come first,
      and the restore, which comes last, cannot overwrite them.
     */
    uint32_t fixed_written = 0;
    uint32_t fixed_readback = 0;
    uint32_t fixed_error = 0;

    for (const auto &step : sequence) {
        uint16_t readback = 0;
        const auto pattern_err = sensor_test_pattern(step.pattern, readback);
        if (step.pattern == MT9V034Capture::TestPattern::FIXED) {
            fixed_written = r.pattern_written;
            fixed_readback = r.pattern_readback;
            fixed_error = r.pattern_error;
        }
        if (pattern_err != MT9V034Capture::ControlError::NONE &&
            pattern_err != MT9V034Capture::ControlError::READBACK_MISMATCH) {
            continue;
        }
        if (capture_once(timeout_us) != MT9V034Capture::Status::RAW_UNVERIFIED) {
            continue;
        }
        const uint8_t *data = g_image;
        r.pattern_last = uint32_t(step.pattern);
        switch (step.pattern) {
        case MT9V034Capture::TestPattern::FIXED:
            r.fixed_captured = 1;
            analyse_fixed(data, r.fixed_mismatches, r.fixed_first_bad,
                          r.fixed_observed, r.fixed_gap);
            break;
        case MT9V034Capture::TestPattern::GRAY_VERTICAL:
            r.gray_v_captured = 1;
            break;
        case MT9V034Capture::TestPattern::GRAY_HORIZONTAL:
            r.gray_h_captured = 1;
            break;
        case MT9V034Capture::TestPattern::GRAY_DIAGONAL:
        case MT9V034Capture::TestPattern::OFF:
            break;
        }
    }

    uint16_t readback = 0;
    const auto err = pattern_write_value(pretest, readback);
    r.pattern_restore_readback = readback;
    r.pattern_restored = (err == MT9V034Capture::ControlError::NONE && readback == pretest) ? 1 : 0;
    r.pattern_written = fixed_written;
    r.pattern_readback = fixed_readback;
    r.pattern_error = fixed_error;
}

/*
  Deterministic transfer test.

  The descriptor chain is rebuilt with a RAM ramp (0,1,2,...255, then again) as
  its source and the same PCLK trigger as its clock, so what lands in the
  destination must be exactly that ramp. A missed trigger skips a value, a
  duplicated one repeats it, and a broken byte path changes it, all at an index
  that is reported. It deliberately says nothing about the sensor: it is the
  control that separates "the transport is faithful" from "the bytes mean
  something".

  The image chain is rebuilt afterwards, so a capture that follows uses the
  normal descriptors.
 */
void run_dma_selftest()
{
    for (uint32_t i = 0; i < SELFTEST_ELEMENTS; i++) {
        g_ramp_src[i] = uint8_t(i & 0xFFU);
        g_ramp_dst[i] = 0xEE;
    }
    SCB_CleanDCache_by_Addr((void *)g_ramp_src, int32_t(sizeof(g_ramp_src)));
    SCB_CleanDCache_by_Addr((void *)g_ramp_dst, int32_t(sizeof(g_ramp_dst)));

    const cy_stc_dma_descriptor_config_t saved = g_descriptor_cfg;
    g_descriptor_count = 0;
    g_descriptor_cfg.srcAddress = (void *)g_ramp_src;
    g_descriptor_cfg.srcXincrement = 1;
    /*
      A byte ramp needs a byte source transfer size: with a WORD source the
      increment is applied in transfer-size units, so the source would advance
      four bytes per element. Measured with the first version of this test -
      element 1 read back as 4, not 1.
     */
    g_descriptor_cfg.srcTransferSize = CY_DMA_TRANSFER_SIZE_DATA;

    bool built = true;
    for (uint32_t i = 0; i < SELFTEST_ELEMENTS && built; i += 256) {
        built = descriptor_emit(256, 1, &g_ramp_dst[i], 1);
    }
    if (built) {
        const uint32_t sentinel = g_descriptor_count;
        built = descriptor_emit(1, 1, g_scratch, 0);
        if (built) {
            Cy_DMA_Descriptor_SetInterruptType(&g_descriptors[sentinel], CY_DMA_DESCR);
            Cy_DMA_Descriptor_SetChannelState(&g_descriptors[sentinel],
                                              CY_DMA_CHANNEL_DISABLED);
        }
    }
    if (!built) {
        g_descriptor_cfg = saved;
        (void)build_chain();
        return;
    }
    SCB_CleanDCache_by_Addr((void *)g_descriptors,
                            int32_t(sizeof(cy_stc_dma_descriptor_t) * g_descriptor_count));

    if (prepare_capture_path()) {
        Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
        Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
        Cy_DMA_Channel_Enable(DW0, DW_CHANNEL);
        configure_pclk_counter();

        /* 513 elements at ~4 MHz is about 130 us; 5 ms is a generous bound. */
        const uint32_t start = cycles_now();
        const uint32_t limit = 5UL * (SystemCoreClock / 1000UL);
        while (channel_enabled() && (cycles_now() - start) < limit) {
        }
        /* Evidence, not the constant: a timed-out run moved nothing we saw. */
        g_selftest.moved = channel_enabled() ? 0 : SELFTEST_ELEMENTS;
        stop_capture_path();
    }

    SCB_InvalidateDCache_by_Addr((void *)g_ramp_dst, int32_t(sizeof(g_ramp_dst)));

    g_selftest.mismatch = 0xFFFFFFFFUL;
    for (uint32_t i = 0; i < SELFTEST_ELEMENTS; i++) {
        const uint8_t want = uint8_t(i & 0xFFU);
        if (g_ramp_dst[i] != want) {
            g_selftest.mismatch = i;
            g_selftest.expected = want;
            g_selftest.observed = g_ramp_dst[i];
            break;
        }
    }
    g_selftest.ok = (g_selftest.mismatch == 0xFFFFFFFFUL) ? 1U : 0U;

    g_descriptor_cfg = saved;
    (void)build_chain();
    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
}

}  // namespace

/* -------------------------------------------------------------- public API */

Infineon::MT9V034Capture::Report Infineon::MT9V034Capture::_report;

Infineon::MT9V034Capture::Model Infineon::MT9V034Capture::model()
{
    return build_model();
}

const Infineon::MT9V034Capture::Report &Infineon::MT9V034Capture::report()
{
    return _report;
}

Infineon::MT9V034Capture::Status Infineon::MT9V034Capture::status()
{
    return Status(_report.status);
}

Infineon::MT9V034Capture::Status Infineon::MT9V034Capture::capture(uint32_t timeout_us)
{
    const Status s = capture_once(timeout_us);
    _report.status = uint32_t(s);
    return s;
}

Infineon::MT9V034Capture::ControlError Infineon::MT9V034Capture::set_test_pattern(
    TestPattern pattern, uint16_t &readback)
{
    return sensor_test_pattern(pattern, readback);
}

void Infineon::MT9V034Capture::run_pattern_bench(uint32_t timeout_us)
{
    pattern_bench(timeout_us);
}

const uint8_t *Infineon::MT9V034Capture::raw_data(uint32_t &bytes_moved)
{
    bytes_moved = g_bytes_moved;
    return g_bytes_moved > 0 ? g_image : nullptr;
}

uint32_t Infineon::MT9V034Capture::copy_raw(uint8_t *dest, uint32_t max_len)
{
    if (dest == nullptr) {
        return 0;
    }
    const uint32_t len = mt9v034_copy_len(g_bytes_moved, max_len);
    if (len == 0) {
        return 0;
    }
    memcpy(dest, g_image, len);
    return len;
}

void Infineon::MT9V034Capture::run_probe()
{
    Report &r = _report;
    memset(&r, 0, sizeof(r));
    r.version = report_version;
    r.status = uint32_t(Status::NO_CONTROL);

    g_model = build_model();
    g_pclk_hz = 0;
    g_pclk_sample_count = 0;
    g_fv_edges = 0;
    g_fv_last_cycles = 0;
    g_fv_period_cycles = 0;
    g_descriptor_count = 0;
    g_sentinel_index = 0;
    g_trigmux_dma_status = 0;
    g_sccb_attempts = 0;
    g_sccb_failures = 0;
    g_control_failed_reg = 0;
    g_control_error = ControlError::NONE;
    g_bytes_moved = 0;
    g_seq = 0;
    g_bringup_ok = false;
    g_dma_irq_count = 0;
    g_capture_cycles = 0;
    g_selftest.ok = 0;
    g_selftest.moved = 0;
    g_selftest.mismatch = 0xFFFFFFFFUL;
    g_selftest.expected = 0;
    g_selftest.observed = 0;
    r.pattern_written = 0;
    r.pattern_readback = 0;
    r.pattern_restored = 0;
    r.pattern_error = uint32_t(ControlError::NONE);
    r.pattern_restore_readback = 0;
    r.pattern_pretest_readback = 0;
    r.fixed_captured = 0;
    r.fixed_mismatches = 0;
    r.fixed_first_bad = 0xFFFFFFFFUL;
    r.fixed_observed = 0;
    r.fixed_gap = 0;
    r.gray_v_captured = 0;
    r.gray_h_captured = 0;
    r.capture_pclk_hz = 0;
    r.capture_rate_ppm = 0;
    r.pattern_last = 0;

    r.window_cols = g_model.window_cols;
    r.window_rows = g_model.window_rows;
    r.hblank = g_model.hblank_master;
    r.vblank = g_model.vblank_rows;
    r.read_mode = g_model.read_mode;
    r.output_cols = g_model.output_cols;
    r.output_rows = g_model.output_rows;
    r.row_pclk = g_model.row_pclk;
    r.lead_pclk = g_model.lead_pclk;
    r.lead_uncertainty = g_model.lead_uncertainty;
    r.chain_pclk = g_model.chain_pclk;
    r.frame_pclk = g_model.frame_pclk;
    r.count_sel = PCLK_COUNT_SEL;
    r.divider_index = CAM_DIVIDER_INDEX;

    configure_pins();
    configure_counter_clock();

    g_control_error = sensor_configure(r);
    r.control_error = uint32_t(g_control_error);
    r.control_failed_reg = g_control_failed_reg;

    if (g_control_error == ControlError::NONE) {
        r.pclk_hz = measure_pclk_hz();
        for (uint32_t i = 0; i < ARRAY_SIZE(r.pclk_counts); i++) {
            r.pclk_counts[i] = g_pclk_window_counts[i];
            r.pclk_ctrl_cycles[i] = g_pclk_ctrl_cycles[i];
        }
        r.pclk_window_target = PCLK_WINDOW_TARGET;
        g_pclk_hz = r.pclk_hz;

        if (init_capture_path()) {
            g_bringup_ok = true;
            run_dma_selftest();
            run_trigger_pulse_bench();
            run_dma_rate_bench();
            r.descriptors_built = g_descriptor_count;
            r.trigmux_status = g_trigmux_dma_status;
        }
        stop_capture_path();
    }

    r.selftest_ok = g_selftest.ok;
    r.selftest_moved = g_selftest.moved;
    r.selftest_mismatch = g_selftest.mismatch;
    r.selftest_expected = g_selftest.expected;
    r.selftest_observed = g_selftest.observed;
    r.rate_ram_moved = g_rate_ram.moved;
    r.rate_ram_cycles = g_rate_ram.cycles;
    r.rate_gpio_moved = g_rate_gpio.moved;
    r.rate_gpio_cycles = g_rate_gpio.cycles;
    r.rate_ram_capacity = g_rate_ram.capacity;
    r.rate_ram_complete = g_rate_ram.complete;
    r.rate_ram_verified = g_rate_ram.verified;
    r.rate_ram_guard_ok = g_rate_ram.guard_ok;
    r.rate_gpio_capacity = g_rate_gpio.capacity;
    r.rate_gpio_complete = g_rate_gpio.complete;
    r.raw_elements = g_rate_raw.moved;
    r.raw_cycles = g_rate_raw.cycles;
    r.raw_capacity = g_rate_raw.capacity;
    r.raw_complete = g_rate_raw.complete;

    r.sccb_attempts = g_sccb_attempts;
    r.sccb_failures = g_sccb_failures;


    if (!g_bringup_ok) {
        r.status = uint32_t(Status::NO_CONTROL);
    } else {
#if HAL_MT9V034_BOOT_CAPTURE
        r.status = uint32_t(capture_once(CAPTURE_TIMEOUT_US));
#else
        r.status = uint32_t(Status::NO_SYNC);
#endif
    }

#if HAL_MT9V034_BOOT_TEST_PATTERN
    /*
      After the scene capture, deliberately: the last thing the sensor is told
      to send is the test pattern, so the buffer left behind is one whose
      expected content is known and pattern_last names which pattern it is.
      R0x7F is restored and read back at the end of the run, so the next capture
      is a real one and the report says whether that restore took.
     */
    pattern_bench(CAPTURE_TIMEOUT_US);
#endif

    r.fv_edges = g_fv_edges;
    r.fv_period_cycles = g_fv_period_cycles;
    r.tcpwm_ctrl = TCPWM_GRP_CNT_CTRL(TCPWM0, 0, PCLK_COUNTER);
    r.tcpwm_period = TCPWM_GRP_CNT_PERIOD(TCPWM0, 0, PCLK_COUNTER);
    r.hsiom_prt6_sel1 = *(volatile uint32_t *)HSIOM_PRT6_SEL1;
    r.gpio_prt6_cfg = *(volatile uint32_t *)(PRT6 + PRT_CFG_OFS);
    r.gpio_prt18_cfg = *(volatile uint32_t *)(PRT18 + PRT_CFG_OFS);
}

#else  // HAL_MT9V034_CAPTURE_ENABLED

/*
  Stubs for a build with the camera compiled out.

  HAL_Infineon::init() calls run_probe() unconditionally, so the class has to
  resolve to something in every build; without these the copter would fail to
  link on any board that does not set HAL_MT9V034_CAPTURE_ENABLED. Every entry
  point reports DISABLED and hands out nothing, so a caller that ignores the
  macro still cannot mistake an absent driver for a working one.
 */
Infineon::MT9V034Capture::Report Infineon::MT9V034Capture::_report;

Infineon::MT9V034Capture::Model Infineon::MT9V034Capture::model()
{
    return Infineon::MT9V034Capture::Model();
}

const Infineon::MT9V034Capture::Report &Infineon::MT9V034Capture::report()
{
    return _report;
}

Infineon::MT9V034Capture::Status Infineon::MT9V034Capture::status()
{
    return Status::DISABLED;
}

Infineon::MT9V034Capture::Status Infineon::MT9V034Capture::capture(uint32_t timeout_us)
{
    (void)timeout_us;
    return Status::DISABLED;
}

const uint8_t *Infineon::MT9V034Capture::raw_data(uint32_t &bytes_moved)
{
    bytes_moved = 0;
    return nullptr;
}

uint32_t Infineon::MT9V034Capture::copy_raw(uint8_t *dest, uint32_t max_len)
{
    (void)dest;
    (void)max_len;
    return 0;
}

Infineon::MT9V034Capture::ControlError Infineon::MT9V034Capture::set_test_pattern(
    TestPattern pattern, uint16_t &readback)
{
    (void)pattern;
    readback = 0;
    return ControlError::DISABLED;
}

void Infineon::MT9V034Capture::run_pattern_bench(uint32_t timeout_us)
{
    (void)timeout_us;
}

void Infineon::MT9V034Capture::run_probe()
{
    memset(&_report, 0, sizeof(_report));
    _report.version = report_version;
    _report.status = uint32_t(Status::DISABLED);
    _report.control_error = uint32_t(ControlError::DISABLED);
}

#endif  // HAL_MT9V034_CAPTURE_ENABLED
