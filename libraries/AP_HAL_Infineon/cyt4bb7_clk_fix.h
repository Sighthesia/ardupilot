/*
  Correct the peripheral clock targets for the CYT4BB7.

  The PDL device header cyt4bb7cee.h includes xmc7100_config.h, so every
  PCLK_SCB<n>_CLOCK enum comes from the XMC7100 family. The CYT4BB7 is a
  TVII-BH part and its matching clock table is tviibh16m_config.h, where the
  SCB targets sit six entries higher:

      SCB0   0x0118 (xmc7100)  vs  0x011E (tviibh16m)
      ...
      SCB9   0x0121 (xmc7100)  vs  0x0127 (tviibh16m)

  Passing the XMC7100 numbers to Cy_SysClk_PeriPclk*() therefore targets the
  wrong peripheral. For SCB9 the value 0x0121 selects the SCB3 clock slot, so
  SCB9 never receives a divider. The calls still "succeed" because the
  CY_ASSERTs inside infineon_init_clock() compile to nothing under NDEBUG, and
  the SCB keeps running on whatever clock it happened to inherit.

  Only the enum values are overridden here. The GPIO header has to stay
  gpio_xmc7100_144_teqfp.h because that is the only 144-TEQFP pin map in the
  PDL, and the pin names are identical between the families.
 */

#pragma once

#include <cy_device.h>

#if defined(CYT4BB7_BLE_H) || defined(CYT4BB7CAES) || \
    defined(CYT4BB7CEBQ0AESGS) || defined(CYT4BB7)

#undef PCLK_SCB0_CLOCK
#undef PCLK_SCB1_CLOCK
#undef PCLK_SCB2_CLOCK
#undef PCLK_SCB3_CLOCK
#undef PCLK_SCB4_CLOCK
#undef PCLK_SCB5_CLOCK
#undef PCLK_SCB6_CLOCK
#undef PCLK_SCB7_CLOCK
#undef PCLK_SCB8_CLOCK
#undef PCLK_SCB9_CLOCK

#define PCLK_SCB0_CLOCK ((en_clk_dst_t)0x011E)
#define PCLK_SCB1_CLOCK ((en_clk_dst_t)0x011F)
#define PCLK_SCB2_CLOCK ((en_clk_dst_t)0x0120)
#define PCLK_SCB3_CLOCK ((en_clk_dst_t)0x0121)
#define PCLK_SCB4_CLOCK ((en_clk_dst_t)0x0122)
#define PCLK_SCB5_CLOCK ((en_clk_dst_t)0x0123)
#define PCLK_SCB6_CLOCK ((en_clk_dst_t)0x0124)
#define PCLK_SCB7_CLOCK ((en_clk_dst_t)0x0125)
#define PCLK_SCB8_CLOCK ((en_clk_dst_t)0x0126)
#define PCLK_SCB9_CLOCK ((en_clk_dst_t)0x0127)

#endif /* CYT4BB7 */
