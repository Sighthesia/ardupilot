#pragma once

#include "AP_HAL_Infineon.h"

/*
  Compile-time scaffold for the Longqiu Shenyang MT9V034 camera on the
  CYT4BB7 board. Nothing here touches hardware.

  The board interface is not closed yet (see
  docs/superpowers/specs/2026-11-12-mt9v034-cyt4bb7-design.md): the 18-pin
  camera socket carries D0..D7 on P18, PCLK on P6.5 and VSY on P6.6, but HREF
  is not connected, P17.1/P17.2 stay camera UART TX/RX and must not be
  repurposed (no fly-wire), and P6.5 has no PERI_TR_IO_INPUT on this part. A
  capture path therefore depends on the unproven
  P6.5 -> TCPWM0 counter 6 -> TR_OUT0[6] -> DMA0 request route, which needs a
  dedicated hardware experiment before register, GPIO, SCCB or DMA code can
  be written.

  The feature is off by default, so a normal build gets an inert API with no
  frame buffer and no parameters. Unreferenced code is removed by
  -Wl,--gc-sections. A board can switch the macro on from hwdef once the
  hardware route has been experimentally proven.
 */

#ifndef HAL_MT9V034_CAPTURE_ENABLED
#define HAL_MT9V034_CAPTURE_ENABLED 0
#endif

class Infineon::MT9V034Capture {
public:
    enum class Status : uint8_t {
        DISABLED = 0,           // compiled out
        ROUTE_UNVERIFIED,       // PCLK -> TCPWM0 -> DMA0 not proven
        CONTROL_UNVERIFIED,     // no confirmed SCCB or UART control path
        FRAME_UNVERIFIED,       // frame start and valid pixel alignment not proven
        READY,                  // only after all of the above are confirmed
    };

    // Both are inert: the socket brings out no confirmed SCCB pair and
    // P17.1/P17.2 are not repurposed, so there is nothing to probe or to
    // configure, and neither call may write a register or a pin.
    static bool probe();
    static bool init();

    // Always declines. With HREF unconnected the frame boundary and the 188
    // valid pixels per line cannot be proven, so a caller must never be told
    // that a frame is on its way.
    static bool request_frame();

    static Status status();

    // Always nullptr / 0: no frame is ever declared valid in this scaffold.
    static const uint8_t *frame_data();
    static uint32_t frame_size();

    // Intended geometry taken from the reference driver: 188x120 8-bit
    // grayscale, 22560 bytes.
    static constexpr uint16_t frame_width = 188;
    static constexpr uint16_t frame_height = 120;
    static constexpr uint32_t frame_buffer_size = uint32_t(frame_width) * frame_height;

};

// No frame buffer is reserved until a capture route and cache policy are proven.
