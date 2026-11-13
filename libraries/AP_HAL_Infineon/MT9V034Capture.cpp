#include "MT9V034Capture.h"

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
  P6.5 -> tcpwm[0].tr_one_cnt_in[6]:0 is HSIOM select 10, and P6.6 ->
  tr_one_cnt_in[7]:0 is select 11 (gpio_xmc7100_144_teqfp.h:1195 and :1211).
  They are not interchangeable: select 10 on P6.6 is tr_one_cnt_in[777],
  which belongs to none of the counters used here.
 */
constexpr uint32_t HSIOM_P6_5_TCPWM_IN6 = 10;

/*
  VSY is a plain GPIO input, not a counter input. The frame start has to
  re-arm the DMA chain, which is a CPU action: the trigger mux only delivers
  tr_out0 to the P-DMA, and a counter's capture or overflow event cannot
  write a descriptor pointer.
 */
constexpr uint32_t HSIOM_P6_6_GPIO = 0;

/* ------------------------------------------------------- capture resources */

constexpr uint32_t PCLK_COUNTER = 6;    // TCPWM0 group 0, counter 6
constexpr uint32_t DW_CHANNEL = 8;      // PDMA0_TR_IN[8]

/*
  COUNT_SEL for the pin's dedicated one-to-one count input.

  cy_tcpwm.h documents CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2,
  but that is the encoding of the *all purpose* triggers (COUNT_SEL 5 and
  up). The dedicated one-to-one inputs are CY_TCPWM_INPUT_TRIG_0..2 = 2..4,
  one slot per counter, and the ":0" suffix on the pin function name selects
  slot 0. The value for P6.5 is therefore 2, not 11.
 */
constexpr uint32_t PCLK_COUNT_SEL = CY_TCPWM_INPUT_TRIG_0;

/*
  A 16-bit PERI divider, separate from the eight 8-bit ones this board already
  spends on SCB0/2/3/4/5/8/9 and the FreeRTOS tick. The 16-bit pool holds 256
  entries and nothing else in this HAL uses it (every SPI/UART/I2C entry in
  hwdef.dat selects the 8-bit pool), so index 0 belongs to the camera.

  The divider value has to keep the counter clock well above twice the pixel
  clock: the counter samples its count input on its own clock, so a counter
  clock near 6.67 MHz would miss or double-count PCLK edges. Value 1 gives at
  least 50 MHz from the 100 MHz peripheral clock, which is the largest step
  that still leaves the divider in its exclusive slot meaningful; the corner is
  the *smallest* legal divisor, not the largest.
 */
constexpr uint8_t CAM_DIVIDER_INDEX = 0;
constexpr uint32_t CAM_DIVIDER_VALUE = 1;

/* Trigger mux: TCPWM0 tr_out0[6] -> PERI TR_GR[1] output 0 = PDMA0_TR_IN[8]. */
constexpr uint32_t TRIG_IN_PCLK = TRIG_IN_MUX_1_TCPWM_16_TR_OUT06;
constexpr uint32_t TRIG_OUT_PCLK = TRIG_OUT_MUX_1_PDMA0_TR_IN8;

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

/* MT9V034 register addresses, from the datasheet register table. */
constexpr uint8_t REG_CHIP_VERSION = 0x00;
constexpr uint8_t REG_ROW_START = 0x01;
constexpr uint8_t REG_COL_START = 0x02;
constexpr uint8_t REG_ROW_SIZE = 0x03;
constexpr uint8_t REG_COL_SIZE = 0x04;
constexpr uint8_t REG_HORIZ_BLANK = 0x05;
constexpr uint8_t REG_VERT_BLANK = 0x06;
constexpr uint8_t REG_CHIP_CONTROL = 0x07;
constexpr uint8_t REG_COARSE_SHUTTER_1 = 0x08;
constexpr uint8_t REG_COARSE_SHUTTER_2 = 0x09;
constexpr uint8_t REG_SOFT_RESET = 0x0C;
constexpr uint8_t REG_READ_MODE = 0x0D;
constexpr uint8_t REG_GLOBAL_GAIN = 0x35;
constexpr uint8_t REG_LOW_BYTE = 0xF0;   // module's second data byte register
constexpr uint8_t REG_UNLOCK = 0xFE;     // module unlock command

constexpr uint16_t UNLOCK_KEY = 0xBEEF;
constexpr uint16_t LOCK_KEY = 0xDEAF;

/*
  Window and timing. 188x120 is the reference driver's window; the values
  below are the ones that make it agree with MT9V034 datasheet Table 4.

  R0x0D = 0x0008 is column bin 4 only:
    bit2 = column bin 2, bit3 = column bin 4 -> PIXCLK = master / 4 = 6.67 MHz
    bit0/bit1 (row bin 2 / 4) stay 0 so R0x03 is the number of rows read out

  Row binning is deliberately off. The datasheet says that with row binning
  "the number of rows read out is half or one-fourth of the value set in
  R0x03", so the previous revision's 0x000B gave 30 output rows for a 120-row
  window while the rest of the driver assumed 120.

  Column bin 4 is kept because it is what brings the pixel clock down to
  6.67 MHz, and 6.67 M transfers/s is already close to the ~8.33 M/s a P-DMA
  channel manages here. Unbinned, every pixel of a 26.66 MHz clock would be a
  separate P-DMA transfer. Lowering the frame rate would not help: the
  trigger rate is the pixel clock, not the frame rate.

  Blanking: datasheet note 1 under Table 5 gives a minimum row time of 704
  pixel clocks in binning mode and a minimum horizontal blanking of 91 for
  column bin 4. R0x05 = 516 with 188 active columns makes the row exactly 704
  pixel clocks, the smallest legal value, and a whole number of master clock
  periods, so every row is the same number of PCLK edges.
 */
constexpr uint16_t FRAME_COL_SIZE = 188;
constexpr uint16_t FRAME_ROW_SIZE = 120;
constexpr uint16_t FRAME_HBLANK = 516;
constexpr uint16_t FRAME_VBLANK = 4;
constexpr uint16_t FRAME_READ_MODE = 0x0008;
constexpr uint16_t FRAME_PIXCLK_DIV = 4;         // column bin 4
constexpr uint16_t FRAME_ROW_PCLK_MIN = 704;     // datasheet note 1
constexpr uint16_t FRAME_HBLANK_MIN_BIN4 = 91;   // datasheet note 1
constexpr uint16_t FRAME_START_BLANK_BIAS = 23;  // P1 = R0x05 - 23, P2 = 23
constexpr uint16_t FRAME_COARSE_SHUTTER = 112;   // R0x08, below the row count
constexpr uint16_t FRAME_GLOBAL_GAIN = 32;       // R0x35, reference default

/*
  Bounded waits. One frame is about 13 ms at 6.67 MHz, so a 60 ms capture
  timeout covers four frame starts and still bounds the boot delay.
 */
constexpr uint32_t SENSOR_SETTLE_US = 20000;
constexpr uint8_t SENSOR_SETTLE_POLLS = 20;
constexpr uint32_t SENSOR_SETTLE_POLL_US = 5000;
constexpr uint32_t CAPTURE_TIMEOUT_US = 60000;
constexpr uint32_t PCLK_MEASURE_US = 2000;

/* Frame period tolerance for accepting the row model: 2 percent. */
constexpr int32_t FRAME_MODEL_TOLERANCE_PPM = 20000;

/* Descriptor chain: 256 elements per X loop, so at most a few per segment. */
constexpr uint32_t MAX_DESCRIPTORS = 256;

static_assert(FRAME_COL_SIZE + FRAME_HBLANK >= FRAME_ROW_PCLK_MIN,
              "row time below the datasheet minimum");
static_assert(FRAME_HBLANK >= FRAME_HBLANK_MIN_BIN4,
              "horizontal blanking below the datasheet minimum for column bin 4");
static_assert(FRAME_HBLANK > FRAME_START_BLANK_BIAS,
              "frame start blanking would not be positive");
static_assert((FRAME_COL_SIZE + FRAME_HBLANK) % FRAME_PIXCLK_DIV == 0,
              "row period is not a whole number of master clock periods");
static_assert(FRAME_ROW_SIZE > 0 && FRAME_ROW_SIZE <= 256,
              "row count does not fit in one descriptor segment");
static_assert(Infineon::MT9V034Capture::frame_buffer_size % 32 == 0,
              "frame buffer is not a whole number of cache lines");

/*
  The timing model has to close: what the descriptor chain consumes plus the
  frame end blanking and the vertical blanking is exactly one frame period.
  If it does not, either the chain would run into the next frame or the model
  check would compare against the wrong number, so it is a compile-time
  condition rather than a comment.
 */
constexpr uint32_t model_row_pclk()
{
    return FRAME_COL_SIZE + FRAME_HBLANK;
}

constexpr uint32_t model_chain_pclk()
{
    return (FRAME_HBLANK - FRAME_START_BLANK_BIAS)
         + uint32_t(FRAME_ROW_SIZE) * FRAME_COL_SIZE
         + uint32_t(FRAME_ROW_SIZE - 1) * FRAME_HBLANK;
}

constexpr uint32_t model_frame_pclk()
{
    return (uint32_t(FRAME_ROW_SIZE) + FRAME_VBLANK) * model_row_pclk() + 4;
}

static_assert(model_frame_pclk() - model_chain_pclk()
              == FRAME_START_BLANK_BIAS + uint32_t(FRAME_VBLANK) * model_row_pclk() + 4,
              "capture chain plus blanking does not add up to one frame period");
static_assert(model_chain_pclk() < model_frame_pclk(),
              "capture chain is longer than the frame period");

/* ------------------------------------------------------------------- state */

uint32_t g_descriptor_count;
bool g_capture_armed;
bool g_chain_started;
uint32_t g_fv_edges;
uint32_t g_fv_last_cycles;
uint32_t g_fv_period_cycles;
uint32_t g_pclk_hz;
uint32_t g_pclk_sample_count;
uint32_t g_trigmux_status;
uint32_t g_sccb_attempts;
uint32_t g_sccb_failures;

/*
  Image buffer, written by the DMA chain. 32-byte aligned and exactly 705
  cache lines long, so one invalidate covers the frame and nothing else.
 */
__attribute__((aligned(32))) uint8_t g_image[Infineon::MT9V034Capture::frame_buffer_size];

/* Discard target for the blanking segments. */
__attribute__((aligned(32))) uint8_t g_scratch[4];

/* Descriptor chain and the template it is built from, both read by the DW. */
__attribute__((aligned(32))) cy_stc_dma_descriptor_t g_descriptors[MAX_DESCRIPTORS];
cy_stc_dma_descriptor_config_t g_descriptor_cfg;

Infineon::MT9V034Capture::Model g_model;

/* --------------------------------------------------------------- utilities */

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

bool sccb_write_reg(uint8_t reg, uint8_t value)
{
    g_sccb_attempts++;
    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return false;
    }

    sccb_start();
    const bool acked = sccb_write_byte((uint8_t)(SCCB_ADDR_7BIT << 1));
    sccb_write_byte(reg);
    sccb_write_byte(value);
    sccb_stop();

    (void)sccb_bus_ready();
    if (!acked) {
        g_sccb_failures++;
    }
    return acked;
}

bool sccb_read_reg(uint8_t reg, uint8_t &value)
{
    g_sccb_attempts++;
    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return false;
    }

    sccb_start();
    const bool acked = sccb_write_byte((uint8_t)(SCCB_ADDR_7BIT << 1));
    sccb_write_byte(reg);
    sccb_stop();

    if (!sccb_bus_ready()) {
        g_sccb_failures++;
        return false;
    }

    sccb_start();
    sccb_write_byte((uint8_t)((SCCB_ADDR_7BIT << 1) | 1U));
    value = sccb_read_byte();
    sccb_stop();

    (void)sccb_bus_ready();
    if (!acked) {
        g_sccb_failures++;
    }
    return acked;
}

/*
  MT9V034 registers are 16 bits wide while SCCB moves one byte per transfer.
  The module takes the high byte at the register address and the low byte at
  its companion register 0xF0, which is what the reference driver's
  write_and_check_word_sccb() does. Sending both bytes to the same address is
  acknowledged and ignored.
 */
bool sccb_write_reg16(uint8_t reg, uint16_t value)
{
    const bool hi = sccb_write_reg(reg, (uint8_t)(value >> 8));
    const bool lo = sccb_write_reg(REG_LOW_BYTE, (uint8_t)(value & 0xFF));
    return hi && lo;
}

bool sccb_read_reg16(uint8_t reg, uint16_t &value)
{
    uint8_t hi = 0;
    uint8_t lo = 0;
    const bool hi_ok = sccb_read_reg(reg, hi);
    const bool lo_ok = sccb_read_reg(REG_LOW_BYTE, lo);
    value = ((uint16_t)hi << 8) | lo;
    return hi_ok && lo_ok;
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

    /* PCLK: digital input routed to the counter's one-to-one input 6. */
    gpio_cfg_set(PRT6, PCLK_PIN, CY_GPIO_DM_HIGHZ);
    volatile uint32_t *const hsiom = (volatile uint32_t *)HSIOM_PRT6_SEL1;
    const uint32_t pclk_shift = 8 * (PCLK_PIN - 4);
    *hsiom = (*hsiom & ~(0x1FUL << pclk_shift)) | (HSIOM_P6_5_TCPWM_IN6 << pclk_shift);

    /* VSY: digital input on plain GPIO so the port interrupt can see it. */
    gpio_cfg_set(PRT6, VSY_PIN, CY_GPIO_DM_HIGHZ);
    const uint32_t vsy_shift = 8 * (VSY_PIN - 4);
    *hsiom = (*hsiom & ~(0x1FUL << vsy_shift)) | (HSIOM_P6_6_GPIO << vsy_shift);
}

/* ---------------------------------------------------------------- counter */

/*
  Common counter shape: clocked from the dedicated 16-bit divider, compare
  mode, count input from the pin's one-to-one slot, rising edge.

  With period zero the counter overflows on every count input edge, which
  turns it into an event generator: one tr_out0 pulse per PCLK edge. That is
  the same trick the reference driver uses (period 0 with overflow on
  tr_out0), and it is the only option here because the trigger mux accepts
  tr_out0 and not a counter's capture event.
 */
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
    cfg.countInputMode = CY_TCPWM_INPUT_RISINGEDGE;
    cfg.countInput = count_sel;
    cfg.trigger0Event = trigger0_event;
    cfg.trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED;
    return cfg;
}

void counter_apply(uint32_t counter, uint32_t count_sel, uint32_t period, uint32_t trigger0_event)
{
    cy_stc_tcpwm_counter_config_t cfg = counter_config(period, count_sel, trigger0_event);
    Cy_TCPWM_Counter_Disable(TCPWM0, counter);
    (void)Cy_TCPWM_Counter_Init(TCPWM0, counter, &cfg);
    Cy_TCPWM_Counter_Enable(TCPWM0, counter);
    Cy_TCPWM_TriggerStart_Single(TCPWM0, counter);
}

/* Measure the pixel clock once, in count mode, over a bounded window. */
uint32_t measure_pclk_hz()
{
    counter_apply(PCLK_COUNTER, PCLK_COUNT_SEL, 0xFFFF, CY_TCPWM_CNT_TRIGGER_ON_DISABLED);
    Cy_TCPWM_Counter_SetCounter(TCPWM0, PCLK_COUNTER, 0);

    wait_us(PCLK_MEASURE_US);
    const uint32_t counts = Cy_TCPWM_Counter_GetCounter(TCPWM0, PCLK_COUNTER);
    g_pclk_sample_count = counts;

    Cy_TCPWM_Counter_Disable(TCPWM0, PCLK_COUNTER);
    return uint32_t((uint64_t(counts) * 1000000ULL) / PCLK_MEASURE_US);
}

/* ------------------------------------------------------------------- model */

Infineon::MT9V034Capture::Model build_model()
{
    Infineon::MT9V034Capture::Model m = {};
    m.col_size = FRAME_COL_SIZE;
    m.row_size = FRAME_ROW_SIZE;
    m.hblank = FRAME_HBLANK;
    m.vblank = FRAME_VBLANK;
    m.read_mode = FRAME_READ_MODE;
    m.row_pclk = FRAME_COL_SIZE + FRAME_HBLANK;
    m.lead_pclk = FRAME_HBLANK - FRAME_START_BLANK_BIAS;

    /*
      The chain consumes the frame start blanking, then each active row, with
      one horizontal blanking gap between consecutive rows. The frame end
      blanking and the vertical blanking follow the last active pixel and are
      not captured; they are part of frame_pclk, which is why
      chain_pclk + 23 + R0x06 * row_pclk + 4 == frame_pclk.
     */
    m.chain_pclk = m.lead_pclk
                 + uint32_t(FRAME_ROW_SIZE) * FRAME_COL_SIZE
                 + uint32_t(FRAME_ROW_SIZE - 1) * FRAME_HBLANK;
    m.frame_pclk = (uint32_t(FRAME_ROW_SIZE) + FRAME_VBLANK) * m.row_pclk + 4;
    return m;
}

/* -------------------------------------------------------------------- DMA */

bool descriptor_emit(uint32_t x_count, uint32_t y_count, uint8_t *dst, uint32_t dst_step)
{
    if (g_descriptor_count >= MAX_DESCRIPTORS ||
        x_count == 0 || x_count > 256 || y_count == 0 || y_count > 256) {
        return false;
    }

    cy_stc_dma_descriptor_config_t cfg = g_descriptor_cfg;
    cfg.dstAddress = dst;
    cfg.dstXincrement = int32_t(dst_step);
    cfg.dstYincrement = 0;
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
  descriptor (516 = 172 x 3, 493 = 29 x 17); anything else is split across
  chained descriptors.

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

        const uint32_t y = remaining / x;
        if (!descriptor_emit(x, y, pos, dst_step)) {
            return false;
        }
        const uint32_t consumed = x * y;
        remaining -= consumed;
        pos += consumed * dst_step;
    }
    return true;
}

bool build_chain()
{
    g_descriptor_count = 0;

    g_descriptor_cfg.retrigger = CY_DMA_RETRIG_IM;
    /*
      Every descriptor's completion event is the end of the whole chain, so
      the channel interrupt (which this driver does not use) can only assert
      once per frame rather than once per element. Completion is detected
      through the channel's enabled bit instead; see capture_once().
     */
    g_descriptor_cfg.interruptType = CY_DMA_DESCR_CHAIN;
    g_descriptor_cfg.triggerOutType = CY_DMA_1ELEMENT;
    g_descriptor_cfg.channelState = CY_DMA_CHANNEL_ENABLED;
    g_descriptor_cfg.triggerInType = CY_DMA_1ELEMENT;
    g_descriptor_cfg.dataSize = CY_DMA_BYTE;
    g_descriptor_cfg.srcTransferSize = CY_DMA_TRANSFER_SIZE_DATA;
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
    for (uint16_t row = 0; row < FRAME_ROW_SIZE; row++) {
        if (!segment_emit(FRAME_COL_SIZE, &g_image[uint32_t(row) * FRAME_COL_SIZE], 1)) {
            return false;
        }
        if (row + 1 < FRAME_ROW_SIZE && !segment_emit(FRAME_HBLANK, g_scratch, 0)) {
            return false;
        }
    }

    /*
      The last descriptor turns the channel off when the chain finishes, which
      is the completion flag capture_once() polls. No interrupt is used: an
      interrupt per element would be useless and one per descriptor would be
      240 per frame.
     */
    Cy_DMA_Descriptor_SetChannelState(&g_descriptors[g_descriptor_count - 1],
                                      CY_DMA_CHANNEL_DISABLED);

    /* The DW reads the descriptors from SRAM, bypassing the CPU cache. */
    SCB_CleanDCache_by_Addr((void *)g_descriptors,
                            int32_t(sizeof(cy_stc_dma_descriptor_t) * g_descriptor_count));
    return true;
}

bool channel_enabled()
{
    return (DW0->CH_STRUCT[DW_CHANNEL].CH_CTL & DW_CH_STRUCT_CH_CTL_ENABLED_Msk) != 0;
}

/*
  Frame valid rising edge. The only per-frame work that has to happen in an
  interrupt is pointing the chain at its head right after the frame starts,
  otherwise the leading blanking count would be measured from an arbitrary
  point in the frame.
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

    if (g_capture_armed && !g_chain_started) {
        Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);
        Cy_DMA_Channel_Enable(DW0, DW_CHANNEL);
        g_chain_started = true;
    }
}

/*
  Give counter 6 its own clock before anything measures with it. A counter
  whose peripheral clock divider is not assigned never advances, and the pixel
  clock measurement would then read zero and be indistinguishable from a
  camera that is not streaming.
 */
void configure_counter_clock()
{
    (void)infineon_init_clock(PCLK_TCPWM0_CLOCKS6, CY_SYSCLK_DIV_16_BIT,
                              CAM_DIVIDER_INDEX, CAM_DIVIDER_VALUE);
}

bool init_capture()
{
    g_trigmux_status = uint32_t(Cy_TrigMux_Connect(
        TRIG_IN_PCLK, TRIG_OUT_PCLK, false, TRIGGER_TYPE_EDGE));

    /* Counter 6: one tr_out0 pulse per PCLK edge. */
    counter_apply(PCLK_COUNTER, PCLK_COUNT_SEL, 0, CY_TCPWM_CNT_TRIGGER_ON_OVERFLOW);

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
    return true;
}

void init_vsy_interrupt()
{
    /* Rising edge on P6.6, port interrupt masked to that one pin. */
    volatile uint32_t *const intr_cfg = (volatile uint32_t *)(PRT6 + PRT_INTR_CFG_OFS);
    const uint32_t shift = 2 * VSY_PIN;
    *intr_cfg = (*intr_cfg & ~(0x3UL << shift)) | (uint32_t(CY_GPIO_INTR_RISING) << shift);
    *(volatile uint32_t *)(PRT6 + PRT_INTR_OFS) = (1UL << VSY_PIN);
    *(volatile uint32_t *)(PRT6 + PRT_INTR_MASK_OFS) = (1UL << VSY_PIN);

    cy_stc_sysint_t vsy_irq = {};
    vsy_irq.intrSrc = (NVIC_MUX_CAM_VSY << CY_SYSINT_INTRSRC_MUXIRQ_SHIFT) |
                      ioss_interrupts_gpio_6_IRQn;
    vsy_irq.intrPriority = BSP_PRIORITY_CAMERA;
    Cy_SysInt_Init(&vsy_irq, vsy_isr);
    NVIC_ClearPendingIRQ(NVIC_MUX_CAM_VSY);
    NVIC_EnableIRQ(NVIC_MUX_CAM_VSY);
}

/* ---------------------------------------------------------------- control */

/*
  Sensor provisioning.

  The module speaks the reference driver's command set (MT9V03X_INIT,
  SET_COL, SET_ROW, ... in zf_device_mt9v03x.h) layered on plain MT9V034
  register access, with 0xFE as the unlock key register. That header's
  command enumeration is *not* the SCCB register map: the addresses below come
  from the MT9V034 datasheet register table, and the unlock/lock keys and the
  0xF0 companion byte come from the module behaviour the previous revision
  established by reading the chip ID back.
 */
bool sensor_configure(Infineon::MT9V034Capture::Report &r)
{
    uint16_t chip_id = 0;
    if (!sccb_read_reg16(REG_CHIP_VERSION, chip_id) || !sensor_id_valid(chip_id)) {
        r.sccb_chip_id = chip_id;
        return false;
    }
    r.sccb_chip_id = chip_id;
    r.sccb_addr_acked = 1;

    const uint32_t attempts_before = g_sccb_attempts;
    const uint32_t failures_before = g_sccb_failures;

    (void)sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);
    (void)sccb_write_reg16(REG_SOFT_RESET, 0x0001);
    Cy_SysLib_DelayUs(1000);
    (void)sccb_write_reg16(REG_UNLOCK, UNLOCK_KEY);

    (void)sccb_write_reg16(REG_COL_START, 1);
    (void)sccb_write_reg16(REG_ROW_START, 1);
    (void)sccb_write_reg16(REG_COL_SIZE, FRAME_COL_SIZE);
    (void)sccb_write_reg16(REG_ROW_SIZE, FRAME_ROW_SIZE);
    (void)sccb_write_reg16(REG_HORIZ_BLANK, FRAME_HBLANK);
    (void)sccb_write_reg16(REG_VERT_BLANK, FRAME_VBLANK);
    (void)sccb_write_reg16(REG_COARSE_SHUTTER_1, FRAME_COARSE_SHUTTER);
    (void)sccb_write_reg16(REG_COARSE_SHUTTER_2, FRAME_COARSE_SHUTTER + 1);
    (void)sccb_write_reg16(REG_GLOBAL_GAIN, FRAME_GLOBAL_GAIN);
    (void)sccb_write_reg16(REG_CHIP_CONTROL, 0x0001);
    /* Read mode last: it changes the pixel clock and the row count. */
    (void)sccb_write_reg16(REG_READ_MODE, FRAME_READ_MODE);
    (void)sccb_write_reg16(REG_UNLOCK, LOCK_KEY);

    r.sccb_writes_attempted = g_sccb_attempts - attempts_before;
    r.sccb_writes_failed = g_sccb_failures - failures_before;

    /*
      Read back the three registers the timing model depends on. A module that
      acknowledges writes and ignores them shows up here, and then the model is
      worthless however the DMA behaves.
     */
    uint16_t col_size = 0;
    uint16_t row_size = 0;
    uint16_t read_mode = 0;
    (void)sccb_read_reg16(REG_COL_SIZE, col_size);
    (void)sccb_read_reg16(REG_ROW_SIZE, row_size);
    (void)sccb_read_reg16(REG_READ_MODE, read_mode);

    if (col_size != FRAME_COL_SIZE || row_size != FRAME_ROW_SIZE ||
        read_mode != FRAME_READ_MODE) {
        r.sccb_readback_mismatch = 1;
        return false;
    }

    r.sensor_configured = 1;
    return true;
}

/* --------------------------------------------------------------- capture */

/*
  Accept the frame only when the DMA moved a whole image and the measured
  frame period, converted to PCLK edges, matches the datasheet model within
  two percent. The DWT cycle counter and the PCLK measurement are both far
  better than that, so a larger error means the sensor is not running the
  window this driver programmed and the row cropping is unproven.
 */
bool model_confirmed(uint32_t period_cycles, Infineon::MT9V034Capture::Report &r)
{
    if (period_cycles == 0 || g_pclk_hz == 0 || g_model.frame_pclk == 0) {
        return false;
    }

    const uint64_t edges = (uint64_t(period_cycles) * g_pclk_hz) / SystemCoreClock;
    r.measured_frame_pclk = uint32_t(edges);

    const int64_t expected = int64_t(g_model.frame_pclk);
    const int64_t error_ppm = ((int64_t(edges) - expected) * 1000000LL) / expected;
    r.frame_period_error_ppm = uint32_t(int32_t(error_ppm));

    return error_ppm < FRAME_MODEL_TOLERANCE_PPM && error_ppm > -FRAME_MODEL_TOLERANCE_PPM;
}

Infineon::MT9V034Capture::Status capture_once(Infineon::MT9V034Capture::Report &r)
{
    Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
    Cy_DMA_Channel_ClearInterrupt(DW0, DW_CHANNEL);
    Cy_DMA_Channel_SetDescriptor(DW0, DW_CHANNEL, &g_descriptors[0]);

    g_chain_started = false;
    g_capture_armed = true;

    const uint32_t start = cycles_now();
    const uint32_t limit = CAPTURE_TIMEOUT_US * (SystemCoreClock / 1000000UL);

    /* Wait for a frame valid edge to start the chain. */
    while (!g_chain_started) {
        if ((cycles_now() - start) > limit) {
            g_capture_armed = false;
            r.timeouts++;
            return Infineon::MT9V034Capture::Status::CAPTURE_TIMEOUT;
        }
    }
    g_capture_armed = false;
    r.chain_started_by_fv = 1;

    /* Wait for the last descriptor to turn the channel off. */
    while (channel_enabled()) {
        if ((cycles_now() - start) > limit) {
            Cy_DMA_Channel_Disable(DW0, DW_CHANNEL);
            r.timeouts++;
            r.dma_cause = uint32_t(Cy_DMA_Channel_GetStatus(DW0, DW_CHANNEL));
            return Infineon::MT9V034Capture::Status::CAPTURE_TIMEOUT;
        }
    }
    r.dma_cause = uint32_t(Cy_DMA_Channel_GetStatus(DW0, DW_CHANNEL));

    /*
      The DW wrote straight into g_image; without this the CPU could read
      stale lines from the previous frame out of its cache.
     */
    SCB_InvalidateDCache_by_Addr((void *)g_image,
                                 int32_t(Infineon::MT9V034Capture::frame_buffer_size));

    r.frames_completed++;
    r.descriptors_completed = g_descriptor_count;
    r.dma_bytes_moved = Infineon::MT9V034Capture::frame_buffer_size;

    for (uint32_t i = 0; i < 4; i++) {
        r.raw_head[i] = (uint32_t(g_image[4 * i]) << 24) |
                        (uint32_t(g_image[4 * i + 1]) << 16) |
                        (uint32_t(g_image[4 * i + 2]) << 8) |
                        uint32_t(g_image[4 * i + 3]);
    }

    if (model_confirmed(g_fv_period_cycles, r)) {
        return Infineon::MT9V034Capture::Status::READY;
    }
    return Infineon::MT9V034Capture::Status::RAW_UNVERIFIED;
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

const uint8_t *Infineon::MT9V034Capture::frame_data()
{
    return status() == Status::READY ? g_image : nullptr;
}

uint32_t Infineon::MT9V034Capture::frame_size()
{
    return status() == Status::READY ? frame_buffer_size : 0;
}

const uint8_t *Infineon::MT9V034Capture::raw_data(uint32_t &bytes_moved)
{
    const Status s = status();
    if (s == Status::READY || s == Status::RAW_UNVERIFIED) {
        bytes_moved = frame_buffer_size;
        return g_image;
    }
    bytes_moved = 0;
    return nullptr;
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
    g_trigmux_status = 0;
    g_sccb_attempts = 0;
    g_sccb_failures = 0;
    g_capture_armed = false;
    g_chain_started = false;

    r.model_col_size = g_model.col_size;
    r.model_row_size = g_model.row_size;
    r.model_hblank = g_model.hblank;
    r.model_vblank = g_model.vblank;
    r.model_read_mode = g_model.read_mode;
    r.model_row_pclk = g_model.row_pclk;
    r.model_lead_pclk = g_model.lead_pclk;
    r.model_chain_pclk = g_model.chain_pclk;
    r.model_frame_pclk = g_model.frame_pclk;
    r.count_sel = PCLK_COUNT_SEL;
    r.divider_index = CAM_DIVIDER_INDEX;

    configure_pins();
    configure_counter_clock();

    if (sensor_configure(r)) {
        r.pclk_hz = measure_pclk_hz();
        g_pclk_hz = r.pclk_hz;
    }

    if (r.sensor_configured != 0 && init_capture()) {
        r.descriptors_built = g_descriptor_count;
        r.trigmux_status = g_trigmux_status;
        init_vsy_interrupt();

        /*
          Let the sensor produce frame valid edges with the new window before
          arming anything, then require two edges so a frame period exists.
         */
        wait_us(SENSOR_SETTLE_US);
        for (uint8_t i = 0; i < SENSOR_SETTLE_POLLS && g_fv_edges < 2; i++) {
            wait_us(SENSOR_SETTLE_POLL_US);
        }

        if (g_fv_edges >= 2) {
            r.capture_attempts = 1;
            r.status = uint32_t(capture_once(r));
        } else {
            r.status = uint32_t(Status::NO_SYNC);
        }
    }

    r.fv_edges = g_fv_edges;
    r.fv_period_cycles = g_fv_period_cycles;

    /*
      Stop taking frame valid interrupts once the attempt is over. Leaving the
      port interrupt armed would cost an interrupt per frame for the rest of
      the flight with nobody consuming it, and with no camera fitted P6.6 can
      float and fire far faster than that. Segment 2 re-arms it per capture.
     */
    *(volatile uint32_t *)(PRT6 + PRT_INTR_MASK_OFS) = 0;
    NVIC_DisableIRQ(NVIC_MUX_CAM_VSY);

    r.tcpwm_ctrl = TCPWM_GRP_CNT_CTRL(TCPWM0, 0, PCLK_COUNTER);
    r.tcpwm_period = TCPWM_GRP_CNT_PERIOD(TCPWM0, 0, PCLK_COUNTER);
    r.dw0_ch_ctl = DW0->CH_STRUCT[DW_CHANNEL].CH_CTL;
    r.dw0_ch_status = DW0->CH_STRUCT[DW_CHANNEL].CH_STATUS;
    r.hsiom_prt6_sel1 = *(volatile uint32_t *)HSIOM_PRT6_SEL1;
    r.gpio_prt6_cfg = *(volatile uint32_t *)(PRT6 + PRT_CFG_OFS);
    r.gpio_prt18_cfg = *(volatile uint32_t *)(PRT18 + PRT_CFG_OFS);
}

#endif  // HAL_MT9V034_CAPTURE_ENABLED
