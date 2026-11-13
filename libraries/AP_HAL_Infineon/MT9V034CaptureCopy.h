#pragma once

#include <stdint.h>

/*
  Bounds decision for MT9V034Capture::copy_raw().

  It lives in its own header, with no PDL and no board dependency, so it can
  be compiled and exercised on the host. The driver itself cannot be: it needs
  the whole PDL and the CYT4BB7 register headers, and the point of this
  function is that a caller can never be handed more bytes than the DMA is
  known to have written.

  available is the number of bytes the capture is proven to have moved, which
  is 0 unless the terminal descriptor fired; max_len is the caller's buffer.
  The result is never larger than either of them.
 */
static inline uint32_t mt9v034_copy_len(uint32_t available, uint32_t max_len)
{
    if (available == 0 || max_len == 0) {
        return 0;
    }
    return max_len < available ? max_len : available;
}
