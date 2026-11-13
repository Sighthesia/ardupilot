#pragma once

#include <stdint.h>

/*
  Capture lifecycle for the MT9V034 driver: prepare, arm, stop.

  Three hardware resources survive between captures and are released when the
  camera is idle, so that a camera nobody is using costs nothing: two trigger
  mux routes, the P-DMA channel interrupt mask, and the two NVIC lines. Every
  capture therefore has to re-establish them before it arms the counters, and
  every exit path has to release them again. Getting the first half wrong
  gives a capture that can never complete - no route, so no trigger, so no
  terminal descriptor - and getting the P-DMA mask wrong gives a capture with
  no completion evidence at all, because the NVIC line alone does not unmask
  the channel's own interrupt.

  The decision of *which* operations a transition needs lives here, with no
  PDL and no board dependency, so it can be compiled and driven on the host by
  Tools/scripts/ululu_camera_lifecycle_check.py. The driver maps the returned
  bits onto hardware calls, which keeps the ordering rule - prepare, arm, stop,
  never arm without prepare - in one testable place.
 */

/* Operations the driver has to perform for a transition. */
enum : uint32_t {
    MT9V034_OP_NONE = 0,
    MT9V034_OP_CONNECT_ROUTES = 1u << 0,
    MT9V034_OP_ENABLE_IRQ = 1u << 1,
    MT9V034_OP_CLEAR_PENDING = 1u << 2,
    MT9V034_OP_RELEASE_ROUTES = 1u << 3,
    MT9V034_OP_MASK_IRQ = 1u << 4,
};

struct Mt9v034Lifecycle {
    bool routes_connected;
    bool irq_enabled;
    bool armed;
};

static inline void mt9v034_lifecycle_reset(Mt9v034Lifecycle &lifecycle)
{
    lifecycle.routes_connected = false;
    lifecycle.irq_enabled = false;
    lifecycle.armed = false;
}

/*
  Prepare a capture. Idempotent: resources already held are not re-requested,
  so the returned bits are exactly the work still to do. Pending state is
  always cleared, because an interrupt left over from an earlier capture would
  otherwise be taken as completion evidence for this one.
 */
static inline uint32_t mt9v034_lifecycle_begin(Mt9v034Lifecycle &lifecycle)
{
    uint32_t ops = MT9V034_OP_CLEAR_PENDING;

    if (!lifecycle.routes_connected) {
        ops |= MT9V034_OP_CONNECT_ROUTES;
        lifecycle.routes_connected = true;
    }
    if (!lifecycle.irq_enabled) {
        ops |= MT9V034_OP_ENABLE_IRQ;
        lifecycle.irq_enabled = true;
    }
    return ops;
}

/*
  Arm, after a successful begin. Refuses when the path is not prepared, so a
  missing prepare surfaces as a refused arm instead of a capture that quietly
  waits for a trigger no route can deliver.
 */
static inline bool mt9v034_lifecycle_arm(Mt9v034Lifecycle &lifecycle)
{
    if (!lifecycle.routes_connected || !lifecycle.irq_enabled) {
        return false;
    }
    lifecycle.armed = true;
    return true;
}

/*
  Release the path. Idempotent, and safe on every exit path including a failed
  prepare: the returned bits cover only what is actually held.
 */
static inline uint32_t mt9v034_lifecycle_end(Mt9v034Lifecycle &lifecycle)
{
    uint32_t ops = MT9V034_OP_NONE;

    if (lifecycle.routes_connected) {
        ops |= MT9V034_OP_RELEASE_ROUTES;
        lifecycle.routes_connected = false;
    }
    if (lifecycle.irq_enabled) {
        ops |= MT9V034_OP_MASK_IRQ;
        lifecycle.irq_enabled = false;
    }
    lifecycle.armed = false;
    return ops;
}
