#include "MT9V034Capture.h"

using namespace Infineon;

/*
  Every call is a placeholder that reports "not yet". There is no register
  access, no GPIO configuration, no SCCB transfer and no DMA setup, because
  the board interface is unresolved: HREF is unconnected, P17.1/P17.2 remain
  camera UART, and the P6.5 -> TCPWM0 counter 6 -> DMA0 request route still
  has to be proven by a hardware experiment. Reporting READY before that
  would let a caller consume whatever happens to be in memory as pixels.
 */

bool MT9V034Capture::probe()
{
    return false;
}

bool MT9V034Capture::init()
{
    return false;
}

bool MT9V034Capture::request_frame()
{
    return false;
}

MT9V034Capture::Status MT9V034Capture::status()
{
#if HAL_MT9V034_CAPTURE_ENABLED
    // enabling the feature does not prove any of the gates, so it still
    // cannot report READY
    return Status::ROUTE_UNVERIFIED;
#else
    return Status::DISABLED;
#endif
}

const uint8_t *MT9V034Capture::frame_data()
{
    return nullptr;
}

uint32_t MT9V034Capture::frame_size()
{
    return 0;
}
