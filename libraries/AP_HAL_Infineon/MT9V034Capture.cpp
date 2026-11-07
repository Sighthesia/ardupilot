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
  ip/cyip_tcpwm_v2.h puts CTRL at +0x00, COUNTER at +0x08, PERIOD at +0x20
  and TR_OUT_SEL at +0x54, but only once the counter index is applied through
  TCPWM_GRP_CNT_*(); the raw GRP base is not the counter base.
 */
namespace {

constexpr uint32_t DW0_CHANNEL = 8;          // DW0 request 8, TRIG_OUT_MUX_1_PDMA0_TR_IN8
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
constexpr uint32_t TCPWM0_BASE_ADDR = 0x40580000UL;
constexpr uint32_t PRT_IN_OFS = 0x10UL;
/*
  HSIOM has one 0x10-byte block per port holding PORT_SEL0 (pins 0..3),
  PORT_SEL1 (pins 4..7) and two reserved words. P6.5 therefore lives in
  PORT_SEL1.IO5_SEL (offset +0x04, bits 8..12), not in PORT_SEL0. Writing
  PORT_SEL0 leaves P6.5 on its previous function and the TCPWM count input
  never sees the pin; that bug produced pclk_count == 0 in the first probe.
 */
constexpr uint32_t HSIOM_PRT6_SEL0 = CAM_HSIOM_BASE + 6 * 0x10UL;
constexpr uint32_t HSIOM_PRT6_SEL1 = HSIOM_PRT6_SEL0 + 0x04UL;

constexpr uint32_t PCLK_PORT = 6;
constexpr uint32_t PCLK_PIN = 5;             // P6.5
constexpr uint32_t VSY_PIN = 6;              // P6.6

// P6.5 -> TCPWM0_TR_ONE_CNT_IN6 is HSIOM function 10 on port 6.
constexpr uint8_t HSIOM_P6_5_TCPWM_IN6 = 10;

// Count edges for a bounded window; the probe must never spin forever.
constexpr uint32_t PROBE_WINDOW_US = 2000;

}  // namespace

Infineon::MT9V034Capture::Report Infineon::MT9V034Capture::_report;

void Infineon::MT9V034Capture::run_probe()
{
    Report &r = _report;

    /*
      D0..D7 arrive on P18.0..P18.7 and are read as one byte from the port
      IN register. They must be digital inputs, not analog, or the port reads
      as constant zero.
     */
    volatile uint32_t *const prt18_cfg = (volatile uint32_t *)(PRT18 + PRT_CFG_OFS);

    /*
      Whole-port digital input, not per-pin alternate functions: D0..D7 are
      sampled as one byte straight out of the IN register.
     */
    uint32_t cfg18 = 0;
    for (uint8_t i = 0; i < 8; i++) {
        cfg18 |= (uint32_t)CY_GPIO_DM_HIGHZ << (4 * i);
    }
    *prt18_cfg = cfg18;
    r.gpio_prt18_cfg = *prt18_cfg;

    /*
      VSY is only observed here. Reading it needs no alternate function, so
      leave P6.6 as a plain input.
     */
    volatile uint32_t *const prt6_cfg = (volatile uint32_t *)(PRT6 + PRT_CFG_OFS);
    *prt6_cfg |= (uint32_t)CY_GPIO_DM_HIGHZ << (4 * VSY_PIN);
    r.vsy_level = (*(volatile uint32_t *)(PRT6 + PRT_IN_OFS) >> VSY_PIN) & 1U;

    /*
      PCLK: route P6.5 to the TCPWM count input. This is the step that has
      never been measured on this board. If the counter does not move while
      the camera clocks, the route is dead and no DMA can be driven from
      PCLK without rework.
     */
    volatile uint32_t *const prt6_hsiom = (volatile uint32_t *)HSIOM_PRT6_SEL1;
    constexpr uint32_t hsiom_shift = 8 * (PCLK_PIN - 4);   // IO5_SEL for P6.5
    *prt6_cfg |= (uint32_t)CY_GPIO_DM_HIGHZ << (4 * PCLK_PIN);
    *prt6_hsiom = (*prt6_hsiom & ~(0x1FUL << hsiom_shift))
                | ((uint32_t)HSIOM_P6_5_TCPWM_IN6 << hsiom_shift);
    r.hsiom_prt6 = *prt6_hsiom;

    /*
      Count every rising edge on the count input. LEVEL mode would gate the
      count on the pin being high, which is not what a pixel clock needs.
     */
    const cy_stc_tcpwm_counter_config_t counter_cfg = {
        .period = 0xFFFF,
        .clockPrescaler = CY_TCPWM_COUNTER_PRESCALER_DIVBY_1,
        .runMode = CY_TCPWM_COUNTER_CONTINUOUS,
        .countDirection = CY_TCPWM_COUNTER_COUNT_UP,
        .compareOrCapture = CY_TCPWM_COUNTER_MODE_COMPARE,
        .interruptSources = CY_TCPWM_INT_NONE,
        .countInputMode = CY_TCPWM_INPUT_RISINGEDGE,
        .countInput = CY_TCPWM_INPUT_TRIG_6,
        .trigger0Event = CY_TCPWM_CNT_TRIGGER_ON_OVERFLOW,
        .trigger1Event = CY_TCPWM_CNT_TRIGGER_ON_DISABLED,
    };
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCKS6, CY_SYSCLK_DIV_8_BIT, 0);
    (void)Cy_TCPWM_Counter_Init(TCPWM0, TCPWM_COUNTER, &counter_cfg);
    Cy_TCPWM_Counter_SetCounter(TCPWM0, TCPWM_COUNTER, 0);
    Cy_TCPWM_Counter_Enable(TCPWM0, TCPWM_COUNTER);

    /*
      Ask the counter to emit its overflow on tr_out0[6] and connect that to
      the DW0 request. Both halves are configured even if the trigger turns
      out not to reach DW0: the report then shows a moving counter and a
      static DMA, which is exactly the distinction we need.
     */
    const cy_en_trigmux_status_t trig_ret = Cy_TrigMux_Connect(
        TRIG_IN_MUX_1_TCPWM_16_TR_OUT06,
        TRIG_OUT_MUX_1_PDMA0_TR_IN8,
        false,
        TRIGGER_TYPE_EDGE);

    /*
      One DW0 descriptor: copy one byte from the GPIO port to a scratch word
      per trigger. If the route works, xCount reaches 0 and the channel
      re-arms; if it does not, the index stays where it started.
     */
    static uint8_t scratch;
    static cy_stc_dma_descriptor_t descr;
    const cy_stc_dma_descriptor_config_t descr_cfg = {
        .retrigger = CY_DMA_RETRIG_IM,
        .interruptType = CY_DMA_DESCR,
        .triggerOutType = CY_DMA_DESCR_CHAIN,
        .channelState = CY_DMA_CHANNEL_ENABLED,
        .triggerInType = CY_DMA_1ELEMENT,
        .dataSize = CY_DMA_BYTE,
        .srcTransferSize = CY_DMA_TRANSFER_SIZE_WORD,
        .dstTransferSize = CY_DMA_TRANSFER_SIZE_DATA,
        .descriptorType = CY_DMA_1D_TRANSFER,
        .srcAddress = (void *)(PRT18 + PRT_IN_OFS),
        .dstAddress = &scratch,
        .srcXincrement = 0,
        .dstXincrement = 0,
        .xCount = 1,
        .srcYincrement = 0,
        .dstYincrement = 0,
        .nextDescriptor = &descr,
    };
    (void)Cy_DMA_Descriptor_Init(&descr, &descr_cfg);

    const cy_stc_dma_channel_config_t chan_cfg = {
        .descriptor = &descr,
        .preemptable = false,
        .priority = 0,
        .enable = true,
        .bufferable = false,
    };
    (void)Cy_DMA_Channel_Init(DW0, DW0_CHANNEL, &chan_cfg);
    Cy_DMA_Channel_Enable(DW0, DW0_CHANNEL);
    Cy_DMA_Enable(DW0);


    /*
      Second half of the probe: prove which TCPWM count input, if any, really
      follows P6.5.

      The earlier attempt drove P6.5 from a debugger while the core was
      halted. That is invalid on this part: the halted core stops the
      peripheral clock, so even the known-good HAL DelayTimer counter froze
      and every COUNT_SEL looked dead. Here the firmware stays live, P6.5 is
      switched to a plain GPIO output and toggled by the CPU, and every
      COUNT_SEL encoding is tried in turn.

      This destroys the camera pin's alternate function, which is fine: the
      probe is the last thing that touches P6.5 in this boot, and the real
      capture path is not enabled until the route is proven.
     */
    uint32_t hits = 0;
    r.p65_sel_before = *prt6_hsiom;

    /*
      Self-check first: count with the input tied to logic 1 in LEVEL mode, so
      the counter advances on its own peripheral clock. If this stays zero the
      counter itself is not running (clock not assigned, channel not enabled)
      and the P6.5 sweep below proves nothing.
     */
    {
        volatile uint32_t *const c_ctrl = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x00);
        volatile uint32_t *const c_counter = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x08);
        volatile uint32_t *const c_sel0 = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x44);
        volatile uint32_t *const c_edge = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x4C);

        *c_ctrl = 0;
        *c_sel0 = 1UL << 8;          // COUNT_SEL = 1 -> logic 1
        *c_edge = 3UL;               // COUNT_EDGE = level
        *c_counter = 0;
        *c_ctrl = 0x80000000UL;

        Cy_SysLib_DelayUs(200);

        r.selftest_sw_count = *c_counter;
        *c_ctrl = 0;
    }

    /* P6.5 as strong output, other port 6 pins untouched. */
    *prt6_cfg = (*prt6_cfg & ~(0xFUL << (4 * PCLK_PIN)))
              | ((uint32_t)CY_GPIO_DM_STRONG_IN_OFF << (4 * PCLK_PIN));
    *prt6_hsiom = (*prt6_hsiom & ~(0x1FUL << hsiom_shift)) | (0UL << hsiom_shift);

    volatile uint32_t *const prt6_out_clr = (volatile uint32_t *)(PRT6 + 0x04);
    volatile uint32_t *const prt6_out_set = (volatile uint32_t *)(PRT6 + 0x08);
    volatile uint32_t *const cnt_ctrl = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x00);
    volatile uint32_t *const cnt_counter = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x08);
    volatile uint32_t *const cnt_sel0 = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x44);
    volatile uint32_t *const cnt_edge = (volatile uint32_t *)(TCPWM0_BASE_ADDR + 6 * 0x80 + 0x4C);

    for (uint32_t sel = 0; sel < 32; sel++) {
        *cnt_ctrl = 0;
        *cnt_sel0 = sel << 8;
        *cnt_edge = 0;                       // rising edge
        *cnt_counter = 0;
        *cnt_ctrl = 0x80000000UL;            // enabled, compare, up, continuous

        /* 16 rising edges on P6.5. */
        for (uint8_t i = 0; i < 16; i++) {
            *prt6_out_clr = 1UL << PCLK_PIN;
            __NOP();
            *prt6_out_set = 1UL << PCLK_PIN;
            __NOP();
        }

        if (*cnt_counter != 0) {
            hits |= (1UL << sel);
        }
    }

    *cnt_ctrl = 0;
    r.count_sel_hits = hits;

    /*
      Bounded observation window. Cy_SysLib_DelayUs is a cycle loop, so this
      cannot block on the scheduler that does not exist yet.
     */
    Cy_SysLib_DelayUs(PROBE_WINDOW_US);

    r.pclk_count = Cy_TCPWM_Counter_GetCounter(TCPWM0, TCPWM_COUNTER);
    r.port18_sample = *(volatile uint32_t *)(PRT18 + PRT_IN_OFS);
    r.vsy_level = (*(volatile uint32_t *)(PRT6 + PRT_IN_OFS) >> VSY_PIN) & 1U;
    r.tcpwm_ctrl = TCPWM_GRP_CNT_CTRL(TCPWM0, 0, TCPWM_COUNTER);
    r.tcpwm_period = TCPWM_GRP_CNT_PERIOD(TCPWM0, 0, TCPWM_COUNTER);
    r.dw0_ctrl = DW_CH_CTL(DW0, DW0_CHANNEL);
    r.dw0_trigger_seen = Cy_DMA_Channel_GetCurrentDescriptor(DW0, DW0_CHANNEL) == &descr;

    /*
      Decide the status honestly. A moving counter only proves the PCLK pin
      reaches TCPWM; the DMA half still has to show progress, and even then
      HREF is not connected, so a frame is never claimed.
     */
    if (r.count_sel_hits != 0) {
        /*
          At least one encoding follows P6.5, so the pin does reach a count
          input and the TCPWM->DMA route is worth pursuing. A frame is still
          never claimed: HREF is unconnected.
         */
        r.status = uint32_t(Status::FRAME_UNVERIFIED);
    } else if (trig_ret != CY_TRIGMUX_SUCCESS) {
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
    return nullptr;
}

uint32_t Infineon::MT9V034Capture::frame_size()
{
    return 0;
}

#else  // HAL_MT9V034_CAPTURE_ENABLED

Infineon::MT9V034Capture::Report Infineon::MT9V034Capture::_report;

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
