#pragma once

#include <stdint.h>

#include "MT9V034CaptureLifecycle.h"

/*
  Capture sequence: prepare, arm, stop, over a hardware policy class.

  The order is the point here, and it is not obvious from the register writes:

    prepare  connect both trigger mux routes, clear pending, *then* enable the
             interrupt sources. Clearing has to come first, otherwise an edge
             that arrived while the camera was idle is delivered as though it
             belonged to this capture.
    arm      configure the counters (the PCLK counter is enabled but waits for
             its hardware start input; the frame source is not running yet),
             place the terminal-descriptor chain, clear pending again, enable
             the P-DMA channel, and only then start the frame valid source.
             The channel must be enabled before the first trigger can arrive -
             a disabled channel consumes nothing, so the chain never runs and
             the capture can only time out - and the frame source must be last
             so the first frame valid edge does not find a half-configured
             path.
    stop     stop the event sources, disable the channel, mask the interrupt,
             release the routes. Symmetric with prepare and safe on every exit
             path, including one where prepare failed.

  The driver supplies a policy class mapping these onto PDL calls; the host
  test supplies one that records the calls, so the order above is checked by
  running this code rather than by mirroring a bitmask.
 */

template <typename Hw>
static inline bool mt9v034_capture_prepare(Mt9v034Lifecycle &lifecycle, Hw &hw)
{
    const uint32_t ops = mt9v034_lifecycle_begin(lifecycle);

    if (ops & MT9V034_OP_CONNECT_ROUTES) {
        if (!hw.connect_routes()) {
            /* A route that did not connect can never deliver a trigger. Give
               back whatever was taken and let the caller fail closed. */
            mt9v034_lifecycle_reset(lifecycle);
            hw.release_routes();
            return false;
        }
    }

    /* Clear before enabling: a stale pending interrupt must not be delivered
       as evidence for this capture. */
    if (ops & MT9V034_OP_CLEAR_PENDING) {
        hw.clear_pending();
    }
    if (ops & MT9V034_OP_ENABLE_IRQ) {
        hw.enable_irq();
    }

    return lifecycle.routes_connected && lifecycle.irq_enabled;
}

template <typename Hw>
static inline bool mt9v034_capture_arm(Mt9v034Lifecycle &lifecycle, Hw &hw)
{
    if (!lifecycle.routes_connected || !lifecycle.irq_enabled) {
        return false;
    }

    /* 1. Counters configured and stopped; the PCLK counter is enabled but
          still waiting for its hardware start input. */
    hw.configure_counters();

    /* 2. Terminal descriptor chain, and the cache state the DW reads. */
    hw.set_descriptor();

    /* 3. Nothing stale may be pending at the moment the channel starts. */
    hw.clear_pending();

    /* 4. The channel itself. Without this the counters produce triggers that
          nothing consumes, so the chain never runs. */
    hw.enable_channel();

    /* 5. Last: the frame valid source, so the first edge after arming starts
          a fully configured capture. */
    hw.start_frame_source();

    lifecycle.armed = true;
    return true;
}

template <typename Hw>
static inline void mt9v034_capture_stop(Mt9v034Lifecycle &lifecycle, Hw &hw)
{
    /* Sources first, so nothing can arrive while the path is torn down. */
    hw.stop_event_sources();
    hw.disable_channel();

    const uint32_t ops = mt9v034_lifecycle_end(lifecycle);
    if (ops & MT9V034_OP_MASK_IRQ) {
        hw.disable_irq();
    }
    if (ops & MT9V034_OP_RELEASE_ROUTES) {
        hw.release_routes();
    }
}
