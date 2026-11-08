#include "MT9V034Capture.h"

#include "infineon.h"

/*
  Deliberately NOT "using namespace Infineon": the HAL declares Infineon::GPIO
  and Infineon::HSIOM classes, which shadow the PDL's GPIO/HSIOM register
  block macros of the same name and turn GPIO_PRT18 into a type expression.
  Everything below refers to Infineon::MT9V034Capture explicitly instead.
 */

#if HAL_MT9V034_CAPTURE_ENABLED

/*
  Register blocks. Offsets come from the PDL headers, not from guesses:
  ip/cyip_tcpwm_v2.h puts CTRL at +0x00, COUNTER at +0x08, PERIOD at +0x20,
  TR_IN_SEL0 at +0x44 and TR_IN_EDGE_SEL at +0x4C, but only once the counter
  index is applied through TCPWM_GRP_CNT_*(); the raw GRP base is not the
  counter base.
 */
namespace {

constexpr uint32_t TCPWM_COUNTER = 6;        // P6.5 -> TCPWM0_TR_ONE_CNT_IN6

/*
  Register access is by raw base address on purpose. The HAL declares
  Infineon::GPIO and Infineon::HSIOM classes, and the PDL reaches its blocks
  through macros named GPIO and HSIOM, so those macros expand to the wrong
  thing inside this translation unit. The addresses are the same ones the PDL
  header uses (cyt4bb7cee.h: GPIO_BASE 0x40310000, HSIOM_BASE 0x40300000),
  with the documented per-port stride of 0x80.
 */
constexpr uint32_t CAM_GPIO_BASE = 0x40310000UL;
constexpr uint32_t CAM_HSIOM_BASE = 0x40300000UL;
constexpr uint32_t PORT_STRIDE = 0x80UL;

constexpr uint32_t PRT18 = CAM_GPIO_BASE + 18 * PORT_STRIDE;
constexpr uint32_t PRT6 = CAM_GPIO_BASE + 6 * PORT_STRIDE;
constexpr uint32_t PRT_CFG_OFS = 0x44UL;
constexpr uint32_t PRT_IN_OFS = 0x10UL;
constexpr uint32_t TCPWM0_BASE_ADDR = 0x40580000UL;

constexpr uint32_t CNT_BASE = TCPWM0_BASE_ADDR + TCPWM_COUNTER * 0x80UL;
constexpr uint32_t CNT_CTRL = CNT_BASE + 0x00UL;
constexpr uint32_t CNT_COUNTER = CNT_BASE + 0x08UL;
constexpr uint32_t CNT_PERIOD = CNT_BASE + 0x20UL;
constexpr uint32_t CNT_TR_IN_SEL0 = CNT_BASE + 0x44UL;
constexpr uint32_t CNT_TR_IN_EDGE_SEL = CNT_BASE + 0x4CUL;
constexpr uint32_t CNT_TR_OUT_SEL = CNT_BASE + 0x54UL;

/*
  HSIOM has one 0x10-byte block per port holding PORT_SEL0 (pins 0..3),
  PORT_SEL1 (pins 4..7) and two reserved words. P6.5 therefore lives in
  PORT_SEL1.IO5_SEL (offset +0x04, bits 8..12), not in PORT_SEL0.
 */
constexpr uint32_t HSIOM_PRT6_SEL1 = CAM_HSIOM_BASE + 6 * 0x10UL + 0x04UL;

constexpr uint32_t PCLK_PIN = 5;             // P6.5
constexpr uint32_t VSY_PIN = 6;              // P6.6

/*
  SCCB (the camera's I2C-like control bus) runs on P17.1 = SCL and P17.2 = SDA,
  per the netlist and the reference driver. The netlist names them RXD/TXD
  because they share a connector with a UART, but the camera drives them as
  SCCB and the project requires that they are not reassigned.

  MT9V034 slave address is 0x5C (7-bit 0x2E shifted left), which is what the
  reference driver writes into its soft-I2C object.
 */
constexpr uint32_t SCCB_PRT = CAM_GPIO_BASE + 17 * PORT_STRIDE;
constexpr uint32_t SCCB_SCL_PIN = 1;         // P17.1
constexpr uint32_t SCCB_SDA_PIN = 2;         // P17.2
/*
  SCCB addresses are 8-bit: the 7-bit device address shifted left by one, with
  bit0 as the read/write flag. The reference driver passes 0x2E (7-bit) to its
  soft-I2C layer, which shifts it; the address scan here shifts too, so the
  constant must stay 7-bit. The scan answered at 7-bit 0x5C (wire byte 0xB8),
  which is the shifted form of the reference driver's 0x2E - the reference
  passes 0x2E to a layer that shifts it, and this probe shifts at the call
  site, so 0x5C is the value that belongs in the constant here.
 */
constexpr uint8_t SCCB_ADDR_7BIT = 0x5C;

/* MT9V034 register addresses used by the bring-up. */
constexpr uint8_t REG_CHIP_VERSION = 0x00;
/*
  The reference driver reads a 16-bit register as [reg] << 8 | [0xF0], so the
  chip ID is a 16-bit value and 0x13 in the high byte alone is only half of
  it. Expected IDs are 0x1324, 0x1311 or 0x1313.
 */
constexpr uint8_t REG_LOW_BYTE = 0xF0;

/*
  0xFE is the module's unlock command register. Writing 0xBEEF before a
  configuration block and 0xDEAD after it is what the reference driver does;
  without the unlock the module acknowledges writes but ignores them.
 */
constexpr uint8_t REG_UNLOCK = 0xFE;
constexpr uint8_t REG_ROW_START = 0x01;
constexpr uint8_t REG_COL_START = 0x02;
constexpr uint8_t REG_ROW_SIZE = 0x03;
constexpr uint8_t REG_COL_SIZE = 0x04;
constexpr uint8_t REG_SOFT_RESET = 0x0C;
constexpr uint8_t REG_CHIP_CONTROL = 0x07;
constexpr uint8_t REG_SENSOR_MODE = 0x1B;
constexpr uint8_t REG_READ_MODE = 0x0D;
constexpr uint8_t REG_HORIZ_BLANK = 0x05;
constexpr uint8_t REG_VERT_BLANK = 0x06;
constexpr uint8_t REG_COARSE_SHUTTER_1 = 0x08;
constexpr uint8_t REG_COARSE_SHUTTER_2 = 0x09;
constexpr uint8_t REG_COARSE_SHUTTER_CTRL = 0x0A;
constexpr uint8_t REG_COARSE_SHUTTER_TOTAL = 0x0B;
constexpr uint8_t REG_AEC_AGC_ENABLE = 0xAF;

/*
  Blanking and exposure, derived from the datasheet rather than copied.

  Row time is R0x04 + R0x05 with a minimum of 704 in binning mode, and the
  minimum horizontal blanking is 91 for column bin 4 (p.10). With a 188-pixel
  window that means R0x05 must be at least 704 - 188 = 516; the reference
  driver's 443 is below that and is only valid for a wider window, so it is
  not reused here.

  Integration rows R0x0B must also stay under the active row count plus
  vertical blanking minus overhead (eq.1), otherwise the sensor falls into
  long-integration timing. R0x0B defaults to 0, i.e. zero exposure, which
  cannot produce an image.
 */
constexpr uint16_t HORIZ_BLANK_MIN = 91;      /* column bin 4 */
constexpr uint16_t MIN_ROW_TIME = 704;        /* R0x04 + R0x05 in binning mode */
/*
  Datasheet p.17 recommends programming R0x06 with 4. A large value lengthens
  the frame period by that many row times, so the probe window can end up
  containing no frame boundary at all.
 */
constexpr uint16_t VERT_BLANK_ROWS = 4;

/*
  R0x0D value that yields the lowest PIXCLK. Datasheet p.27-28:
    bit0 = row bin 2      (halves rows, frame rate x2)
    bit1 = row bin 4      (quarters rows, frame rate x4)
    bit2 = column bin 2   (PIXCLK / 2)
    bit3 = column bin 4   (PIXCLK / 4, the slowest available)
    bit4 = row flip, bit5 = column flip (must stay 0)

  0x0B = column bin 4 | row bin 4 | row bin 2, so PIXCLK is one quarter of the
  26.66 MHz master clock (6.67 MHz) and the row count is one quarter, which
  also raises the frame rate.
 */
constexpr uint16_t REG_READ_MODE_SLOWEST_PCLK = 0x000B;

/* Half-period of one SCCB bit. The reference driver uses 400 loop counts. */
constexpr uint32_t SCCB_HALF_PERIOD_US = 5;

/*
  P6.5 -> TCPWM0_TR_ONE_CNT_IN6 is HSIOM function 10 on port 6. This value is
  what the SDK's own pin map uses (cyhal_xmc7100_144_teqfp.c:
  {0u, 6u, P6_5, P6_5_TCPWM0_TR_ONE_CNT_IN6}, where the hsiom enum resolves
  to 10). It must be left in place for the count input to see the pin.
 */
constexpr uint32_t HSIOM_P6_5_TCPWM_IN6 = 10;

/*
  COUNT_SEL for tr_one_cnt_in[6]. cy_tcpwm.h defines
  CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2, and the value is
  written straight into COUNT_SEL, so n = 6 gives 6 + 3 + 2 = 11. Derived
  rather than hard-coded so a part with a different TCPWM_TR_ONE_CNT_NR
  cannot silently break it.
 */
/*
  COUNT_SEL for the pin's dedicated one-to-one input.

  The SDK says CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2, which
  gives 11 for n = 6. That is wrong for this part: TCPWM_TR_ONE_CNT_NR is 3,
  yet the package pin map lists tr_one_cnt_in indices up to 1558, so the macro
  badly under-reports the hardware and its value addresses tr_all_cnt_in[9]
  instead of the dedicated input. The probe therefore sweeps COUNT_SEL over
  the whole 8-bit field and reports which values actually count PCLK, rather
  than trusting one encoding.
 */
constexpr uint32_t COUNT_SEL_SWEEP_MAX = 256;

/*
  Sampling window. At the slowest pixel clock (6.67 MHz) with a 704-pixel row
  time and a 124-row frame, one frame lasts about 13 ms, so a 20 ms window
  covered barely one frame and could easily contain no frame boundary at all.
  100 ms gives about seven frames, which is enough to see VSY toggle.
 */
constexpr uint32_t PROBE_WINDOW_US = 100000;

/*
  Polled capture window. At 6.67 MHz PIXCLK one 188-pixel row takes 28 us and
  one 124-row frame about 3.5 ms of active readout, so 20 ms covers several
  frames. The loop stops early if the buffer fills first.
 */
constexpr uint32_t POLL_WINDOW_US = 20000;
constexpr uint32_t SELFTEST_WINDOW_US = 200;

/*
  Counter 6 needs a peripheral clock divider. Divider 0 is the FreeRTOS tick
  (and DelayTimer), dividers 1..4 belong to the four PWM channels, divider 15
  is the ADC. Only dividers 0..7 exist in this PERI group: writes to
  DIV_8_CTL[8] and above read back as zero, so 6 and 7 are the free ones.

  Cy_SysClk_PeriPclkAssignDivider() only writes PERI_PCLK.CLOCK_CTL to point
  the peripheral at a divider; it does not program or enable the divider
  itself. A divider whose DIV_8_CTL still reads EN = 0 emits no clock, so the
  counter reads back with ENABLED set and never advances. Measured: counter 40
  ran on divider 7 (left enabled by an earlier call) and froze on dividers 8
  and 9 (EN = 0). enable_divider() below does the missing half.
 */
constexpr uint8_t TCPWM_DIVIDER = 7;

/*
  Control counter. Counter 40 is inside GRP0 (40 < 256) but is claimed by no
  driver, so running the identical sequence on it separates "counter 6 has no
  clock" from "this probe sequence never starts any counter".
 */
constexpr uint32_t CONTROL_COUNTER = 40;
constexpr uint8_t CONTROL_DIVIDER = 7;

constexpr uint32_t CAM_PERI_PCLK_BASE = 0x40040000UL;
constexpr uint32_t CAM_PERI_GROUP_STRIDE = 0x2000UL;
constexpr uint32_t CAM_PERI_DIV8_CTL_OFS = 0x1000UL;

/*
  Program and enable one 8-bit divider in the PERI clock group that
  PCLK_TCPWM0_CLOCKS<n> lives in (group 1 for every TCPWM0 clock on this part).
  div_value is the integer divisor; 0 leaves the divider running at full speed.
 */
void enable_divider(uint8_t divider, uint8_t div_value)
{
    const uint32_t group = (uint32_t(PCLK_TCPWM0_CLOCKS6) >> 8) & 0xFUL;
    volatile uint32_t *const ctl = (volatile uint32_t *)(CAM_PERI_PCLK_BASE
        + group * CAM_PERI_GROUP_STRIDE + CAM_PERI_DIV8_CTL_OFS + 4UL * divider);
    /* EN is bit 0, INT8_DIV is bits 8..15. */
    *ctl = (uint32_t(div_value) << 8) | 1UL;
}

/*
  Bit-banged SCCB. It is deliberately plain open-drain emulation: the pins are
  driven low for a 0 and released (input with pull-up) for a 1, so the camera
  can never be driven against.

  SCCB differs from I2C in that the acknowledge bit is a "don't care" ninth
  clock, so no ACK is read back. That is why a wrong slave address still looks
  like a successful transfer here; only the chip-ID read can prove the link.
 */
void sccb_sda_low()
{
    /*
      Drive low with the strong driver (input buffer off) so the sensor sees a
      hard 0, then clear OUT so the pin actually pulls down.
     */
    volatile uint32_t *const cfg = (volatile uint32_t *)(SCCB_PRT + PRT_CFG_OFS);
    volatile uint32_t *const clr = (volatile uint32_t *)(SCCB_PRT + 0x04UL);
    *cfg = (*cfg & ~(0xFUL << (4 * SCCB_SDA_PIN)))
         | ((uint32_t)CY_GPIO_DM_STRONG_IN_OFF << (4 * SCCB_SDA_PIN));
    *clr = 1UL << SCCB_SDA_PIN;
}

void sccb_sda_release()
{
    /*
      Releasing the line is not just a CFG change on this part: in
      CY_GPIO_DM_PULLUP the internal pull-up only takes effect while the OUT
      bit for that pin is 1. Measured: CFG = PULLUP with OUT = 0 reads back 0,
      CFG = PULLUP with OUT = 1 reads back 1, and a strong output driver with
      OUT = 1 also reads 0 because that mode disables the input buffer.

      Leaving OUT at 0 here made the bus look permanently low, so every SCCB
      read returned 0x00 and the address "acknowledge" was a false positive.
     */
    volatile uint32_t *const cfg = (volatile uint32_t *)(SCCB_PRT + PRT_CFG_OFS);
    volatile uint32_t *const set = (volatile uint32_t *)(SCCB_PRT + 0x08UL);
    *cfg = (*cfg & ~(0xFUL << (4 * SCCB_SDA_PIN)))
         | ((uint32_t)CY_GPIO_DM_PULLUP << (4 * SCCB_SDA_PIN));
    *set = 1UL << SCCB_SDA_PIN;
}

void sccb_scl_low()
{
    volatile uint32_t *const cfg = (volatile uint32_t *)(SCCB_PRT + PRT_CFG_OFS);
    volatile uint32_t *const clr = (volatile uint32_t *)(SCCB_PRT + 0x04UL);
    *cfg = (*cfg & ~(0xFUL << (4 * SCCB_SCL_PIN)))
         | ((uint32_t)CY_GPIO_DM_STRONG_IN_OFF << (4 * SCCB_SCL_PIN));
    *clr = 1UL << SCCB_SCL_PIN;
}

void sccb_scl_release()
{
    /* Same pull-up rule as sccb_sda_release(): OUT must be 1. */
    volatile uint32_t *const cfg = (volatile uint32_t *)(SCCB_PRT + PRT_CFG_OFS);
    volatile uint32_t *const set = (volatile uint32_t *)(SCCB_PRT + 0x08UL);
    *cfg = (*cfg & ~(0xFUL << (4 * SCCB_SCL_PIN)))
         | ((uint32_t)CY_GPIO_DM_PULLUP << (4 * SCCB_SCL_PIN));
    *set = 1UL << SCCB_SCL_PIN;
}

bool sccb_sda_level()
{
    return ((*(volatile uint32_t *)(SCCB_PRT + PRT_IN_OFS) >> SCCB_SDA_PIN) & 1U) != 0;
}

void sccb_delay()
{
    Cy_SysLib_DelayUs(SCCB_HALF_PERIOD_US);
}

void sccb_start()
{
    sccb_sda_release();
    sccb_scl_release();
    sccb_delay();
    sccb_sda_low();
    sccb_delay();
    sccb_scl_low();
    sccb_delay();
}

void sccb_stop()
{
    sccb_scl_low();
    sccb_delay();
    sccb_sda_low();
    sccb_delay();
    sccb_scl_release();
    sccb_delay();
    sccb_sda_release();
    sccb_delay();
}

/* Returns true if every bit was acknowledged by SDA being pulled low. */
bool sccb_write_byte(uint8_t value)
{
    bool acked = true;
    for (uint8_t bit = 0; bit < 8; bit++) {
        if (value & 0x80U) {
            sccb_sda_release();
        } else {
            sccb_sda_low();
        }
        value <<= 1;
        sccb_delay();
        sccb_scl_release();
        sccb_delay();
        sccb_scl_low();
        sccb_delay();
    }

    /* Ninth clock: release SDA and sample it. */
    sccb_sda_release();
    sccb_delay();
    sccb_scl_release();
    sccb_delay();
    acked = !sccb_sda_level();
    sccb_scl_low();
    sccb_delay();
    return acked;
}

uint8_t sccb_read_byte()
{
    uint8_t value = 0;
    sccb_sda_release();
    for (uint8_t bit = 0; bit < 8; bit++) {
        value <<= 1;
        sccb_delay();
        sccb_scl_release();
        sccb_delay();
        if (sccb_sda_level()) {
            value |= 1U;
        }
        sccb_scl_low();
        sccb_delay();
    }
    /* Ninth clock: send NACK (leave SDA released). */
    sccb_sda_release();
    sccb_delay();
    sccb_scl_release();
    sccb_delay();
    sccb_scl_low();
    sccb_delay();
    return value;
}

bool sccb_bus_ready();
bool sccb_read_reg(uint8_t reg, uint8_t &value);
bool sccb_read_reg16(uint8_t reg, uint16_t &value);
bool sccb_write_reg(uint8_t reg, uint8_t value);

bool sccb_write_reg(uint8_t reg, uint8_t value)
{
    if (!sccb_bus_ready()) {
        return false;
    }

    sccb_start();
    const bool acked = sccb_write_byte((uint8_t)(SCCB_ADDR_7BIT << 1));
    sccb_write_byte(reg);
    sccb_write_byte(value);
    sccb_stop();

    /* Leave the bus idle so the next transfer starts from a known state. */
    (void)sccb_bus_ready();
    return acked;
}

/*
  Write a 16-bit MT9V034 register.

  Each register is 16 bits wide but SCCB moves one byte per transfer, so the
  value goes out as two consecutive byte writes to the same address: the
  sensor latches the first byte and commits when the second arrives. This is
  the plain datasheet protocol; the SeekFree module adds an unlock command on
  0xFE around it, which is not needed for a bare sensor and is skipped so a
  different module firmware cannot be left in a half-unlocked state.
 */
bool sccb_write_reg16(uint8_t reg, uint16_t value)
{
    /*
      One transaction: START, addr+W, reg, data_hi, data_lo, STOP.

      MT9V034 registers are addressed with one byte and carry two data bytes.
      Sending the two data bytes as two separate transactions repeats the
      register address, so the sensor treats the second address byte as data
      and nothing is written - which is exactly the symptom observed: every
      write acknowledged, every readback unchanged.
     */
    /*
      Two separate transactions, which is what the module expects:

        [reg]  = value >> 8
        [0xF0] = value & 0xFF

      This was recovered from the reference driver's write_and_check_word_sccb().
      Sending both bytes to the same register address, or to the same
      transaction, does not work: the module treats 0xF0 as the companion
      byte of whichever register was addressed last. That is also why a
      single-byte read of a register returned only its high half.
     */
    const bool hi = sccb_write_reg(reg, (uint8_t)(value >> 8));
    const bool lo = sccb_write_reg(REG_LOW_BYTE, (uint8_t)(value & 0xFF));
    return hi && lo;
}

/*
  Read a 16-bit register: START, addr+W, reg, STOP, START, addr+R, hi, lo, STOP.
 */
bool sccb_read_reg16(uint8_t reg, uint16_t &value)
{
    if (!sccb_bus_ready()) {
        return false;
    }

    uint8_t hi = 0;
    uint8_t lo = 0;
    const bool hi_ok = sccb_read_reg(reg, hi);
    const bool lo_ok = sccb_read_reg(REG_LOW_BYTE, lo);
    value = ((uint16_t)hi << 8) | lo;
    return hi_ok && lo_ok;
}

/*
  Put the bus into a known idle state and wait for both lines to actually
  read high. Returns false if SDA stays low, which means a device is holding
  the bus and any transfer that follows would produce false results.
 */
bool sccb_bus_ready()
{
    sccb_sda_release();
    sccb_scl_release();
    for (uint8_t i = 0; i < 10; i++) {
        Cy_SysLib_DelayUs(20);
        const uint32_t in = *(volatile uint32_t *)(SCCB_PRT + PRT_IN_OFS);
        if (((in >> SCCB_SCL_PIN) & 1U) && ((in >> SCCB_SDA_PIN) & 1U)) {
            return true;
        }
    }
    return false;
}

bool sccb_read_reg(uint8_t reg, uint8_t &value)
{
    /*
      The address scan acks at 0x5C while this path did not, and the only
      difference was that the scan released the bus and waited for it to read
      high before each probe. Do the same here instead of starting straight
      from whatever state the previous transfer left.
     */
    if (!sccb_bus_ready()) {
        return false;
    }

    sccb_start();
    const bool acked = sccb_write_byte((uint8_t)(SCCB_ADDR_7BIT << 1));
    sccb_write_byte(reg);
    sccb_stop();

    if (!sccb_bus_ready()) {
        return false;
    }

    sccb_start();
    sccb_write_byte((uint8_t)((SCCB_ADDR_7BIT << 1) | 1U));
    value = sccb_read_byte();
    sccb_stop();

    /* Leave the bus idle for whatever runs next. */
    (void)sccb_bus_ready();
    return acked;
}

}  // namespace

Infineon::MT9V034Capture::Report Infineon::MT9V034Capture::_report;
uint8_t Infineon::MT9V034Capture::_poll_buffer[Infineon::MT9V034Capture::poll_buffer_size];
uint32_t Infineon::MT9V034Capture::_poll_len;

void Infineon::MT9V034Capture::run_probe()
{
    Report &r = _report;
    r.count_sel_first_hit = 0xFFFFFFFFUL;

    /*
      Give counter 6 a clock before touching it. Without a clock the counter
      silently does not advance and every measurement reads zero, which is
      exactly the false negative an earlier probe reported.
     */
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCKS6, CY_SYSCLK_DIV_8_BIT,
                                    TCPWM_DIVIDER);
    enable_divider(TCPWM_DIVIDER, 0);

    volatile uint32_t *const prt18_cfg = (volatile uint32_t *)(PRT18 + PRT_CFG_OFS);
    volatile uint32_t *const prt6_cfg = (volatile uint32_t *)(PRT6 + PRT_CFG_OFS);
    volatile uint32_t *const prt6_hsiom = (volatile uint32_t *)HSIOM_PRT6_SEL1;

    /*
      D0..D7 arrive on P18.0..P18.7 and are read as one byte from the port IN
      register. They must be digital inputs with the input buffer enabled, or
      the port reads as constant zero. CY_GPIO_DM_HIGHZ (1) leaves the input
      buffer on and the output driver off.
     */
    uint32_t cfg18 = 0;
    for (uint8_t i = 0; i < 8; i++) {
        cfg18 |= (uint32_t)CY_GPIO_DM_HIGHZ << (4 * i);
    }
    *prt18_cfg = cfg18;
    r.gpio_prt18_cfg = *prt18_cfg;

    /*
      P6.5 and P6.6 stay on their TCPWM alternate functions with the input
      buffer enabled. Writing the HSIOM field to 10 routes the pin to
      tr_one_cnt_in[6]; the drive mode stays HIGHZ so the camera drives the
      line and nothing here fights it.

      This is the step the earlier probe got wrong: it wrote HSIOM = 0 to
      drive P6.5 from the CPU, which disconnects the count input entirely.
     */
    constexpr uint32_t hsiom_shift = 8 * (PCLK_PIN - 4);   // IO5_SEL for P6.5
    *prt6_cfg = (*prt6_cfg & ~(0xFUL << (4 * PCLK_PIN)))
              | ((uint32_t)CY_GPIO_DM_HIGHZ << (4 * PCLK_PIN));
    *prt6_hsiom = (*prt6_hsiom & ~(0x1FUL << hsiom_shift))
                | (HSIOM_P6_5_TCPWM_IN6 << hsiom_shift);

    /* VSY is only observed; it needs no alternate function. */
    *prt6_cfg = (*prt6_cfg & ~(0xFUL << (4 * VSY_PIN)))
              | ((uint32_t)CY_GPIO_DM_HIGHZ << (4 * VSY_PIN));

    r.hsiom_prt6 = *prt6_hsiom;
    r.vsy_level = (*(volatile uint32_t *)(PRT6 + PRT_IN_OFS) >> VSY_PIN) & 1U;

    /*
      SCCB probe. Read-only: no register is written, so a wrong slave address
      or a miswired bus cannot leave the sensor in a modified state. The chip
      version register is the only thing that proves the control link, because
      SCCB's ninth clock is a don't-care and never reports an address miss.
     */
    {
        uint8_t version = 0;
        uint8_t row_start = 0;
        r.sccb_addr_acked = sccb_read_reg(REG_CHIP_VERSION, version) ? 1UL : 0UL;
        r.sccb_chip_version = version;
        (void)sccb_read_reg(REG_ROW_START, row_start);
        r.sccb_row_start = row_start;
        /*
          Read the same register twice in a row and also read a register that
          the sensor resets to a non-zero default, so "all zeros" can be told
          apart from "the read path never returns anything".
         */
        uint8_t again = 0;
        (void)sccb_read_reg(REG_CHIP_VERSION, again);
        r.sccb_version_reread = again;
        uint8_t col_start = 0;
        (void)sccb_read_reg(REG_COL_START, col_start);
        r.sccb_col_start = col_start;
        uint8_t row_size = 0;
        (void)sccb_read_reg(REG_ROW_SIZE, row_size);
        r.sccb_row_size = row_size;

        /* Read the low half of the 16-bit chip ID, as the reference does. */
        uint8_t id_low = 0;
        (void)sccb_read_reg(REG_LOW_BYTE, id_low);
        r.sccb_chip_id = ((uint32_t)version << 8) | id_low;

        /*
          Configure the sensor for 188x120 greyscale at a modest frame rate.

          This runs after the ID read so a broken write path cannot hide
          behind a failed read. Every step records whether the address byte
          was acknowledged, and the whole block is skipped when the chip ID
          did not look like an MT9V034, so a different module is never
          reconfigured blind.

          Register values follow the MT9V034 datasheet defaults; the only
          deliberate changes are the window size and the read mode that
          selects the row/column binning used by the 188x120 mode.
         */
        /*
          Configure the module using its own command protocol.

          This module is not a bare MT9V034 register map: writes to the
          datasheet registers are acknowledged but change nothing, and the
          chip ID low byte comes from register 0xF0, which the module uses as
          a command register. The sequence below was recovered from the
          reference driver's compiled set_config() and reproduced in the same
          order:

            0xFE = 0xBEEF        unlock
            0x0C = 0x0003        soft reset
            poll 0x00 until it reads 0x1324 / 0x1311 / 0x1313, up to 20 tries
            0x1B = 0x0001        sensor mode
            0x01, 0x02           row / column start
            0x03, 0x04           row / column size (this sets 188x120)
            0x05, 0x06           blanking
            0x0A, 0x08, 0x09     exposure / frame timing
            0x0B                 exposure
            0x0D                 read mode
            0x31, 0x32, 0x33     PLL / analogue settings
            0x35                 global gain
            0x2C, 0x2D, 0x2E ... module-specific
            0xFE = 0xDEAD        lock

          Only the parameters that set the window are derived here; the rest
          are the reference's fixed values for 188x120 greyscale.
         */
        r.sccb_write_attempted = 1;

        /* Unlock, then soft reset. */
        r.sccb_write_unlock = sccb_write_reg16(REG_UNLOCK, 0xBEEF) ? 1UL : 0UL;
        (void)sccb_write_reg16(REG_SOFT_RESET, 0x0003);
        Cy_SysLib_DelayUs(2000);

        /* Wait for the module to come back with a recognised chip ID. */
        uint32_t id_ok = 0;
        for (uint8_t attempt = 0; attempt < 20; attempt++) {
            uint8_t hi = 0;
            uint8_t lo = 0;
            if (sccb_read_reg(REG_CHIP_VERSION, hi) &&
                sccb_read_reg(REG_LOW_BYTE, lo)) {
                const uint32_t id = ((uint32_t)hi << 8) | lo;
                if (id == 0x1324 || id == 0x1311 || id == 0x1313) {
                    r.sccb_id_after_reset = id;
                    id_ok = 1;
                    break;
                }
            }
            Cy_SysLib_DelayUs(1000);
        }
        r.sccb_id_ok_after_reset = id_ok;

        if (id_ok) {
            /*
              Full configuration block, in the reference driver's order. The
              values are its fixed 188x120 greyscale set; only the window size
              is derived from frame_width/frame_height.

              0x1B and 0x0D matter most here: 0x1B selects sensor mode and
              0x0D selects the read mode (row/column binning). A sensor left
              in its power-on read mode does not produce a frame boundary,
              which is the symptom seen before this block ran.
             */
            r.sccb_write_row_start = sccb_write_reg16(REG_ROW_START, 0x0001) ? 1UL : 0UL;
            r.sccb_write_col_start = sccb_write_reg16(REG_COL_START, 0x0004) ? 1UL : 0UL;
            r.sccb_write_row_size = sccb_write_reg16(REG_ROW_SIZE, frame_height) ? 1UL : 0UL;
            r.sccb_write_col_size = sccb_write_reg16(REG_COL_SIZE, frame_width) ? 1UL : 0UL;

            /*
              Full sequence in the reference driver's order. The registers
              after 0x0D are what actually bring the sensor out of its
              power-on state: 0x07 configures chip control, 0x1C and 0x2C
              touch the analogue block, and 0xAE/0xAF/0xAD are the module's
              own PLL and clock settings. Leaving them out is why an earlier
              attempt configured the window and still got no frame boundary.
             */
            (void)sccb_write_reg16(REG_SENSOR_MODE, 0x0001);   /* 0x1B */
            (void)sccb_write_reg16(REG_CHIP_CONTROL, 0x8388);  /* 0x07 */
            (void)sccb_write_reg16(0x31, 0x0027);
            (void)sccb_write_reg16(0x32, 0x001A);
            (void)sccb_write_reg16(0x33, 0x0005);
            (void)sccb_write_reg16(0x35, 0x0020);
            (void)sccb_write_reg16(REG_CHIP_CONTROL, 0x0388);  /* 0x07 again */
            (void)sccb_write_reg16(0x1C, 0x0303);
            (void)sccb_write_reg16(0x2C, 0x0003);
            (void)sccb_write_reg16(0xA5, 0x0000);
            (void)sccb_write_reg16(0xA6, 0x0002);
            (void)sccb_write_reg16(0xA8, 0x0002);
            (void)sccb_write_reg16(0xAE, 0x0014);
            (void)sccb_write_reg16(0xAF, 0x0101);
            (void)sccb_write_reg16(0xAD, 0x0000);

            /*
              Read mode: the lowest PIXCLK the sensor can produce.

              Datasheet p.27-28: PIXCLK is a nominally inverted copy of
              SYSCLK (26.66 MHz default), and column binning 2 or 4
              (R0x0D bit 2 or bit 3) slows it to one half or one quarter:

                bit2 -> PIXCLK 13.33 MHz
                bit3 -> PIXCLK  6.67 MHz   <- lowest available

              Row binning (bit 0 or bit 1) does not change PIXCLK; it halves
              or quarters the row count and raises the frame rate by 2x or
              4x. Bits 4 and 5 are row and column flip and must stay 0.

              0x000B = column bin 4 | row bin 4 | row bin 2.
              The earlier value 0x0300 left bits 2 and 3 clear, so PIXCLK
              stayed at the full master clock.
             */
            const bool read_mode_ok =
                sccb_write_reg16(REG_READ_MODE, REG_READ_MODE_SLOWEST_PCLK) ? 1UL : 0UL;
            r.sccb_write_read_mode = read_mode_ok ? 1UL : 0UL;

            /*
              Blanking and exposure.

              Row time is R0x04 + R0x05 and must reach 704 in binning mode,
              so with a 188-pixel window the horizontal blanking has to be at
              least 516. It is computed here rather than copied, because a
              value tuned for a wider window would leave the row time short
              and the sensor would not start a frame.

              Vertical blanking adds rows between frames. Integration rows
              (R0x0B) are set to the active row count, which is a mid-scale
              exposure: not 0 (no light collected) and not so long that the
              sensor falls into long-integration timing.

              AEC and AGC are disabled so the manual exposure above is what
              the sensor actually uses; left enabled, both loops overwrite
              these registers on every frame.
             */
            uint16_t horiz_blank = MIN_ROW_TIME - frame_width;
            if (horiz_blank < HORIZ_BLANK_MIN) {
                horiz_blank = HORIZ_BLANK_MIN;
            }
            /*
              Recommended register settings from datasheet Table 8 (p.14).
              These are marked "recommended by design" rather than optional
              tuning: 0x20 improves behaviour at low frame rate, 0x24 corrects
              the pixel negative dark offset when global reset is on, and
              0x2B/0x2F improve column and near-saturation FPN.
             */
            (void)sccb_write_reg16(0x20, 0x03C7);
            (void)sccb_write_reg16(0x13, 0x2D2E);
            (void)sccb_write_reg16(0x24, 0x001B);
            (void)sccb_write_reg16(0x2B, 0x0003);
            (void)sccb_write_reg16(0x2F, 0x0003);

            r.sccb_write_hblank = sccb_write_reg16(REG_HORIZ_BLANK, horiz_blank) ? 1UL : 0UL;
            r.sccb_write_vblank = sccb_write_reg16(REG_VERT_BLANK, VERT_BLANK_ROWS) ? 1UL : 0UL;
            r.sccb_write_shutter = sccb_write_reg16(REG_COARSE_SHUTTER_TOTAL, frame_height) ? 1UL : 0UL;
            (void)sccb_write_reg16(REG_COARSE_SHUTTER_CTRL, 0x0000);
            (void)sccb_write_reg16(REG_AEC_AGC_ENABLE, 0x0000);
            r.sccb_write_exposure = 1;

            /* Lock only the read-mode registers, as the datasheet describes. */
            (void)sccb_write_reg16(REG_UNLOCK, 0xDEAF);
            r.sccb_write_chip_ctrl = 1;
        }

        /* Read the window back so a silently ignored write is visible. */
        /*
          Read the window back as 16-bit values. A single-byte read only
          returns the high half, and 188/120 both have a high byte of 0x00,
          so the earlier 0x00 was correct data, not a failed write.
         */
        uint16_t rb_row = 0;
        uint16_t rb_col = 0;
        (void)sccb_read_reg16(REG_ROW_SIZE, rb_row);
        (void)sccb_read_reg16(REG_COL_SIZE, rb_col);
        r.sccb_readback_row_size = rb_row;
        r.sccb_readback_col_size = rb_col;

        /* Read the timing registers back to prove the writes took. */
        uint16_t rb_mode = 0;
        uint16_t rb_hb = 0;
        uint16_t rb_sht = 0;
        (void)sccb_read_reg16(REG_READ_MODE, rb_mode);
        (void)sccb_read_reg16(REG_HORIZ_BLANK, rb_hb);
        (void)sccb_read_reg16(REG_COARSE_SHUTTER_TOTAL, rb_sht);
        r.sccb_readback_read_mode = rb_mode;
        r.sccb_readback_hblank = rb_hb;
        r.sccb_readback_shutter = rb_sht;

        /*
          Bus idle self-check. With both lines released and nothing driving
          them, SDA and SCL must both read high through the pull-ups. If SDA
          reads low here, sccb_read_byte() can never see a 1 bit and every
          register reads 0x00 no matter what the sensor sends.
         */
        sccb_sda_release();
        sccb_scl_release();
        Cy_SysLib_DelayUs(50);
        const uint32_t idle = *(volatile uint32_t *)(SCCB_PRT + PRT_IN_OFS);
        r.sccb_idle_scl = (idle >> SCCB_SCL_PIN) & 1U;
        r.sccb_idle_sda = (idle >> SCCB_SDA_PIN) & 1U;
        /* Release both lines so the sensor owns the bus afterwards. */
        sccb_sda_release();
        sccb_scl_release();

        /*
          Address scan. The sensor does not answer at 0x5C, so find out
          whether anything on the bus answers at all. Each candidate gets a
          bare address byte and the ninth-clock SDA level is sampled; nothing
          is written, so no device is modified.

          The two lines are also re-checked between probes, because a device
          that holds SDA low would otherwise make every later probe look
          acknowledged.
         */
        for (uint8_t addr = 0; addr < 128; addr++) {
            sccb_sda_release();
            sccb_scl_release();
            Cy_SysLib_DelayUs(20);
            const uint32_t pre = *(volatile uint32_t *)(SCCB_PRT + PRT_IN_OFS);
            if (((pre >> SCCB_SDA_PIN) & 1U) == 0U) {
                /* Bus is stuck low; stop before it produces false hits. */
                r.sccb_scan_stuck_low = 1;
                break;
            }
            sccb_start();
            const bool ack = sccb_write_byte((uint8_t)(addr << 1));
            sccb_stop();
            if (ack) {
                if (r.sccb_scan_count < 8) {
                    r.sccb_scan_addrs[r.sccb_scan_count++] = addr;
                }
            }
        }
    }

    /*
      Counter self-test, in PWM mode.

      Counter mode never advances on this board: Cy_TCPWM_Counter_Init() +
      Enable() leaves CTRL with ENABLED set (0x80000000) and the counter frozen
      for every counter tried, including ones no driver owns. The same counter
      configured with Cy_TCPWM_PWM_Init() runs immediately (measured: counter
      40 went 3392 -> 6814). CTRL ends up with MODE = 4 instead of 0, and that
      is the difference that matters here.

      So everything below uses PWM mode with countInput tied to logic 1 and
      LEVEL edge, which makes the counter advance on its own clock.
     */
    {
        const cy_stc_tcpwm_pwm_config_t selftest_cfg = {
            .pwmMode = CY_TCPWM_PWM_MODE_PWM,
            .clockPrescaler = CY_TCPWM_PWM_PRESCALER_DIVBY_1,
            .pwmAlignment = CY_TCPWM_PWM_LEFT_ALIGN,
            .deadTimeClocks = 0,
            .runMode = CY_TCPWM_PWM_CONTINUOUS,
            .period0 = 0xFFFF,
            .period1 = 0,
            .enablePeriodSwap = false,
            .compare0 = 0x8000,
            .compare1 = 0,
            .enableCompareSwap = false,
            .interruptSources = CY_TCPWM_INT_NONE,
            .invertPWMOut = CY_TCPWM_PWM_INVERT_DISABLE,
            .invertPWMOutN = CY_TCPWM_PWM_INVERT_DISABLE,
            .killMode = CY_TCPWM_PWM_STOP_ON_KILL,
            .swapInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .swapInput = CY_TCPWM_INPUT_0,
            .reloadInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .reloadInput = CY_TCPWM_INPUT_0,
            .startInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .startInput = CY_TCPWM_INPUT_0,
            .killInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .killInput = CY_TCPWM_INPUT_0,
            .countInputMode = CY_TCPWM_INPUT_LEVEL,
            .countInput = CY_TCPWM_INPUT_1,
            .trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
            .trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
        };
        r.selftest_init_status = (uint32_t)Cy_TCPWM_PWM_Init(TCPWM0, TCPWM_COUNTER, &selftest_cfg);
        Cy_TCPWM_PWM_Enable(TCPWM0, TCPWM_COUNTER);
        Cy_TCPWM_TriggerStart_Single(TCPWM0, TCPWM_COUNTER);
        r.selftest_ctrl = TCPWM_GRP_CNT_CTRL(TCPWM0, 0, TCPWM_COUNTER);

        Cy_SysLib_DelayUs(SELFTEST_WINDOW_US);
        r.selftest_sw_count = Cy_TCPWM_Counter_GetCounter(TCPWM0, TCPWM_COUNTER);

        Cy_SysLib_DelayUs(2000);
        r.selftest_count_long = Cy_TCPWM_Counter_GetCounter(TCPWM0, TCPWM_COUNTER);

        Cy_TCPWM_PWM_Disable(TCPWM0, TCPWM_COUNTER);
    }

    /*
      Control experiment, done the way RCOutput does it.

      Every counter-mode attempt on this board reads back with ENABLED set and
      never advances, while the four PWM counters (9..12, configured by
      Cy_TCPWM_PWM_Init) do run. Rather than keep guessing at counter-mode
      parameters, this drives counter 40 with the exact PWM configuration
      RCOutput uses. If counter 40 counts here, counter mode is what was
      broken; if it does not, nothing on this part starts a counter outside
      RCOutput's own call path.

      Counter 40 is inside GRP0 but claimed by no driver, and divider 7 is not
      used by anything.
     */
    {
        const cy_stc_tcpwm_pwm_config_t ctrl_cfg = {
            .pwmMode = CY_TCPWM_PWM_MODE_PWM,
            .clockPrescaler = CY_TCPWM_PWM_PRESCALER_DIVBY_1,
            .pwmAlignment = CY_TCPWM_PWM_LEFT_ALIGN,
            .deadTimeClocks = 0,
            .runMode = CY_TCPWM_PWM_CONTINUOUS,
            .period0 = 0xFFFF,
            .period1 = 0,
            .enablePeriodSwap = false,
            .compare0 = 0x8000,
            .compare1 = 0,
            .enableCompareSwap = false,
            .interruptSources = CY_TCPWM_INT_NONE,
            .invertPWMOut = CY_TCPWM_PWM_INVERT_DISABLE,
            .invertPWMOutN = CY_TCPWM_PWM_INVERT_DISABLE,
            .killMode = CY_TCPWM_PWM_STOP_ON_KILL,
            .swapInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .swapInput = CY_TCPWM_INPUT_0,
            .reloadInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .reloadInput = CY_TCPWM_INPUT_0,
            .startInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .startInput = CY_TCPWM_INPUT_0,
            .killInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .killInput = CY_TCPWM_INPUT_0,
            .countInputMode = CY_TCPWM_INPUT_LEVEL,
            .countInput = CY_TCPWM_INPUT_1,
            .trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
            .trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
        };
        Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCKS40, CY_SYSCLK_DIV_8_BIT,
                                        CONTROL_DIVIDER);
        enable_divider(CONTROL_DIVIDER, 0);
        r.control_init_status = (uint32_t)Cy_TCPWM_PWM_Init(TCPWM0, CONTROL_COUNTER, &ctrl_cfg);
        Cy_TCPWM_PWM_Enable(TCPWM0, CONTROL_COUNTER);
        Cy_TCPWM_TriggerStart_Single(TCPWM0, CONTROL_COUNTER);

        /* Sample twice with real time in between, never disabling in between. */
        Cy_SysLib_DelayUs(2000);
        r.control_count = Cy_TCPWM_Counter_GetCounter(TCPWM0, CONTROL_COUNTER);
        r.control_ctrl = TCPWM_GRP_CNT_CTRL(TCPWM0, 0, CONTROL_COUNTER);
        Cy_SysLib_DelayUs(2000);
        r.control_count_late = Cy_TCPWM_Counter_GetCounter(TCPWM0, CONTROL_COUNTER);

        Cy_TCPWM_PWM_Disable(TCPWM0, CONTROL_COUNTER);
    }

    /*
      Real measurement: count rising edges on tr_one_cnt_in[6] for a bounded
      window while sampling P18 and VSY. Nothing here reconfigures P6.5.
     */
    {
        /*
          Same PWM-mode configuration as the self-test, but with the count
          input pointed at tr_one_cnt_in[6] on a rising edge, so the counter
          advances once per PCLK from the camera instead of on its own clock.
         */
        const cy_stc_tcpwm_pwm_config_t pclk_cfg = {
            .pwmMode = CY_TCPWM_PWM_MODE_PWM,
            .clockPrescaler = CY_TCPWM_PWM_PRESCALER_DIVBY_1,
            .pwmAlignment = CY_TCPWM_PWM_LEFT_ALIGN,
            .deadTimeClocks = 0,
            .runMode = CY_TCPWM_PWM_CONTINUOUS,
            .period0 = 0xFFFF,
            .period1 = 0,
            .enablePeriodSwap = false,
            .compare0 = 0x8000,
            .compare1 = 0,
            .enableCompareSwap = false,
            .interruptSources = CY_TCPWM_INT_NONE,
            .invertPWMOut = CY_TCPWM_PWM_INVERT_DISABLE,
            .invertPWMOutN = CY_TCPWM_PWM_INVERT_DISABLE,
            .killMode = CY_TCPWM_PWM_STOP_ON_KILL,
            .swapInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .swapInput = CY_TCPWM_INPUT_0,
            .reloadInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .reloadInput = CY_TCPWM_INPUT_0,
            .startInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .startInput = CY_TCPWM_INPUT_0,
            .killInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .killInput = CY_TCPWM_INPUT_0,
            .countInputMode = CY_TCPWM_INPUT_RISINGEDGE,
            .countInput = 2U,   /* tr_all_cnt_in[0]; the sweep below finds the real one */
            .trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
            .trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
        };
        (void)Cy_TCPWM_PWM_Init(TCPWM0, TCPWM_COUNTER, &pclk_cfg);
        Cy_TCPWM_PWM_Enable(TCPWM0, TCPWM_COUNTER);
        Cy_TCPWM_TriggerStart_Single(TCPWM0, TCPWM_COUNTER);

        uint32_t seen = 0;           // distinct P18 byte values, saturating
        uint32_t last = 0xFFFFFFFFUL;
        uint32_t pclk_low = 0;
        uint32_t pclk_high = 0;
        bool was_low = false;
        bool was_high = false;

        const uint32_t step_us = 50;
        for (uint32_t t = 0; t < PROBE_WINDOW_US; t += step_us) {
            const uint32_t p18 = *(volatile uint32_t *)(PRT18 + PRT_IN_OFS) & 0xFFUL;
            const uint32_t vsy = (*(volatile uint32_t *)(PRT6 + PRT_IN_OFS) >> VSY_PIN) & 1U;
            const uint32_t cnt = Cy_TCPWM_Counter_GetCounter(TCPWM0, TCPWM_COUNTER);

            if (p18 != last) {
                last = p18;
                if (seen < 32) {
                    seen++;
                }
            }
            /* Latch the counter value the first time each VSY level is seen. */
            if (vsy == 0 && !was_low) {
                was_low = true;
                pclk_low = cnt;
            } else if (vsy != 0 && !was_high) {
                was_high = true;
                pclk_high = cnt;
            }
            Cy_SysLib_DelayUs(step_us);
        }

        r.pclk_count = Cy_TCPWM_Counter_GetCounter(TCPWM0, TCPWM_COUNTER);
        r.port18_distinct = seen;
        r.pclk_at_vsy_low = pclk_low;
        r.pclk_at_vsy_high = pclk_high;
        r.vsy_levels_seen = (was_low ? 1UL : 0UL) | (was_high ? 2UL : 0UL);
        r.port18_sample = *(volatile uint32_t *)(PRT18 + PRT_IN_OFS) & 0xFFUL;
        r.tcpwm_ctrl = TCPWM_GRP_CNT_CTRL(TCPWM0, 0, TCPWM_COUNTER);
        r.tcpwm_period = TCPWM_GRP_CNT_PERIOD(TCPWM0, 0, TCPWM_COUNTER);

        Cy_TCPWM_PWM_Disable(TCPWM0, TCPWM_COUNTER);

        /*
          COUNT_SEL sweep against the real PCLK.

          P6.5 is routed to tr_one_cnt_in[6] by HSIOM, but the SDK's
          CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2 encodes 11 for
          n = 6, and TCPWM_TR_ONE_CNT_NR is 3 while the package pin map lists
          tr_one_cnt_in indices up to 1558. The macro therefore cannot express
          this input, so sweep every 8-bit COUNT_SEL value and record which
          ones count while PCLK is actually toggling.

          Nothing here touches P6.5's HSIOM, so the pin keeps feeding the
          trigger matrix throughout.
         */
        uint32_t sweep_hits = 0;
        for (uint32_t sel = 0; sel < COUNT_SEL_SWEEP_MAX; sel++) {
            const cy_stc_tcpwm_pwm_config_t sweep_cfg = {
                .pwmMode = CY_TCPWM_PWM_MODE_PWM,
                .clockPrescaler = CY_TCPWM_PWM_PRESCALER_DIVBY_1,
                .pwmAlignment = CY_TCPWM_PWM_LEFT_ALIGN,
                .deadTimeClocks = 0,
                .runMode = CY_TCPWM_PWM_CONTINUOUS,
                .period0 = 0xFFFF,
                .period1 = 0,
                .enablePeriodSwap = false,
                .compare0 = 0x8000,
                .compare1 = 0,
                .enableCompareSwap = false,
                .interruptSources = CY_TCPWM_INT_NONE,
                .invertPWMOut = CY_TCPWM_PWM_INVERT_DISABLE,
                .invertPWMOutN = CY_TCPWM_PWM_INVERT_DISABLE,
                .killMode = CY_TCPWM_PWM_STOP_ON_KILL,
                .swapInputMode = CY_TCPWM_INPUT_RISINGEDGE,
                .swapInput = CY_TCPWM_INPUT_0,
                .reloadInputMode = CY_TCPWM_INPUT_RISINGEDGE,
                .reloadInput = CY_TCPWM_INPUT_0,
                .startInputMode = CY_TCPWM_INPUT_RISINGEDGE,
                .startInput = CY_TCPWM_INPUT_0,
                .killInputMode = CY_TCPWM_INPUT_RISINGEDGE,
                .killInput = CY_TCPWM_INPUT_0,
                .countInputMode = CY_TCPWM_INPUT_RISINGEDGE,
                .countInput = sel,
                .trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
                .trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
            };
            (void)Cy_TCPWM_PWM_Init(TCPWM0, TCPWM_COUNTER, &sweep_cfg);
            Cy_TCPWM_PWM_Enable(TCPWM0, TCPWM_COUNTER);
            Cy_TCPWM_TriggerStart_Single(TCPWM0, TCPWM_COUNTER);
            Cy_SysLib_DelayUs(300);
            if (Cy_TCPWM_Counter_GetCounter(TCPWM0, TCPWM_COUNTER) != 0) {
                if (sweep_hits < 32) {
                    sweep_hits++;
                }
                r.count_sel_first_hit = (r.count_sel_first_hit == 0xFFFFFFFFUL)
                                      ? sel : r.count_sel_first_hit;
                if (sel < 32) {
                    r.count_sel_hit_mask |= (1UL << sel);
                }
            }
            Cy_TCPWM_PWM_Disable(TCPWM0, TCPWM_COUNTER);
        }
        r.count_sel_hits = sweep_hits;
    }

    /*
      CPU polled capture. This is the only path left once the hardware routes
      are ruled out: P6.5 carries PIXCLK but no TCPWM count input follows it,
      and FRAME_VALID never pulses, so nothing can trigger a DMA.
     */
    (void)poll_capture(_poll_buffer, poll_buffer_size);

    r.vsy_level = (*(volatile uint32_t *)(PRT6 + PRT_IN_OFS) >> VSY_PIN) & 1U;
    r.dw0_ctrl = 0;
    r.dw0_trigger_seen = 0;
    r.dma_moved = 0;

    /*
      Decide the status honestly. A moving counter proves PCLK reaches TCPWM,
      but the DMA half is not wired up and HREF is unconnected, so a frame is
      never claimed.
     */
    if (r.selftest_sw_count == 0) {
        /* The counter itself did not run; nothing else can be concluded. */
        r.status = uint32_t(Status::ROUTE_UNVERIFIED);
    } else if (r.pclk_count == 0) {
        r.status = uint32_t(Status::ROUTE_UNVERIFIED);
    } else {
        r.status = uint32_t(Status::FRAME_UNVERIFIED);
    }

    r.magic = report_magic;
}

const Infineon::MT9V034Capture::Report &Infineon::MT9V034Capture::report()
{
    return _report;
}

Infineon::MT9V034Capture::Status Infineon::MT9V034Capture::status()
{
    if (_report.magic != report_magic) {
        return Status::ROUTE_UNVERIFIED;
    }
    return Status(_report.status);
}

const uint8_t *Infineon::MT9V034Capture::frame_data()
{
    return _poll_buffer;
}

uint32_t Infineon::MT9V034Capture::frame_size()
{
    return _poll_len;
}

uint32_t Infineon::MT9V034Capture::poll_capture(uint8_t *dest, uint32_t dest_len)
{
    Report &r = _report;

    if (dest == nullptr || dest_len == 0) {
        return 0;
    }

    volatile uint32_t *const prt18_in = (volatile uint32_t *)(PRT18 + PRT_IN_OFS);

    /*
      D0..D7 must be digital inputs with the buffer on. HIGHZ (0x08) does
      that; ANALOG (0x00) would leave the buffer off and the port would read
      as constant zero.
     */
    volatile uint32_t *const prt18_cfg = (volatile uint32_t *)(PRT18 + PRT_CFG_OFS);
    uint32_t cfg = 0;
    for (uint8_t i = 0; i < 8; i++) {
        cfg |= (uint32_t)CY_GPIO_DM_HIGHZ << (4 * i);
    }
    *prt18_cfg = cfg;

    /*
      Sample as fast as the loop allows for a bounded time, keeping every
      sample. The caller decides how to decimate; storing everything makes the
      oversampling ratio visible in the report.

      DWT->CYCCNT is a free-running CPU cycle counter that Scheduler::init()
      has already enabled, so the window is measured in real time rather than
      in loop iterations.
     */
    /*
      Tight sampling loop.

      Measured: the previous version ran at 0.82 MHz, one sample per 1.22 us,
      which is 8x SLOWER than the 6.67 MHz pixel clock, so it aliased instead
      of oversampling. The cost was the per-iteration DWT->CYCCNT read plus a
      bounds check and two comparisons, roughly 305 CPU cycles per sample.

      This version reads only the port inside the loop, keeps no running
      statistics there, and bounds the iteration count by dest_len alone, so
      the timing is measured afterwards from the cycle counter.
     */
    const uint32_t start = DWT->CYCCNT;

    for (uint32_t n = 0; n < dest_len; n++) {
        dest[n] = (uint8_t)(*prt18_in & 0xFFUL);
    }

    const uint32_t elapsed_cycles = DWT->CYCCNT - start;

    /* Statistics after the fact, so they cost the loop nothing. */
    uint32_t distinct_bits = 0;
    uint32_t min_v = 0xFF;
    uint32_t max_v = 0;
    uint32_t transitions = 0;
    for (uint32_t n = 0; n < dest_len; n++) {
        const uint32_t v = dest[n];
        distinct_bits |= (1UL << (v & 31UL));
        if (v < min_v) { min_v = v; }
        if (v > max_v) { max_v = v; }
        if (n > 0 && dest[n] != dest[n - 1]) {
            transitions++;
        }
    }
    const uint32_t n = dest_len;

    /* Record how fast the loop actually ran, in samples per second / 1000. */
    r.poll_khz = (elapsed_cycles == 0)
               ? 0
               : uint32_t((uint64_t(n) * (SystemCoreClock / 1000UL)) / elapsed_cycles);

    r.poll_samples = n;
    r.poll_distinct = uint32_t(__builtin_popcount(distinct_bits));
    r.poll_min = min_v;
    r.poll_max = max_v;
    r.poll_transitions = transitions;

    _poll_len = n;
    return n;
}

#else  // HAL_MT9V034_CAPTURE_ENABLED

Infineon::MT9V034Capture::Report Infineon::MT9V034Capture::_report;
uint8_t Infineon::MT9V034Capture::_poll_buffer[Infineon::MT9V034Capture::poll_buffer_size];
uint32_t Infineon::MT9V034Capture::_poll_len;

void Infineon::MT9V034Capture::run_probe() {}

const Infineon::MT9V034Capture::Report &Infineon::MT9V034Capture::report()
{
    return _report;
}

Infineon::MT9V034Capture::Status Infineon::MT9V034Capture::status()
{
    return Status::DISABLED;
}

const uint8_t *Infineon::MT9V034Capture::frame_data()
{
    return nullptr;
}

uint32_t Infineon::MT9V034Capture::frame_size()
{
    return 0;
}

#endif  // HAL_MT9V034_CAPTURE_ENABLED
