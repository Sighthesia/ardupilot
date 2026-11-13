#!/usr/bin/env python3
"""
Lifecycle test for the camera capture path, run on the host.

The driver acquires three things per capture - both trigger mux routes, the
P-DMA channel interrupt mask and the two NVIC lines - and releases them again
when the camera goes idle. The decision of what to acquire is in
MT9V034CaptureLifecycle.h, which has no PDL and no board dependency, so a mock
can drive it here.

What is checked, in the order the regression that motivated this test
happened:

  * a capture taken after the bring-up has already stopped the path still
    re-acquires both routes and the interrupt, so it can complete at all
  * two captures in a row each re-acquire them
  * a capture is never armed without them, and nothing is left held after a
    capture ends, on the normal path and on the refused one
  * pending state is cleared on every begin, so a stray interrupt from an
    earlier capture cannot be taken as evidence for this one

Removing the re-acquire from the lifecycle makes this fail; that is the
negative case it exists for.

    python3 Tools/scripts/ululu_camera_lifecycle_check.py

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import os
import shutil
import subprocess
import sys
import tempfile

INCLUDE_DIR = 'libraries/AP_HAL_Infineon'

PROGRAM = r'''
#include "MT9V034CaptureLifecycle.h"

#include <cstdio>
#include <cstdint>

static int failures;
static int checks;

static void check(const char *what, bool ok)
{
    checks++;
    if (!ok) {
        std::printf("FAIL %s\n", what);
        failures++;
    }
}

/* Hardware stand-in: remembers what the driver last applied. */
struct MockHw {
    bool routes;
    bool irq;

    void apply(uint32_t ops)
    {
        if (ops & MT9V034_OP_CONNECT_ROUTES) {
            routes = true;
        }
        if (ops & MT9V034_OP_RELEASE_ROUTES) {
            routes = false;
        }
        if (ops & MT9V034_OP_ENABLE_IRQ) {
            irq = true;
        }
        if (ops & MT9V034_OP_MASK_IRQ) {
            irq = false;
        }
    }

    bool ready() const { return routes && irq; }
};

/*
  The driver's capture_once(), reduced to the lifecycle calls: prepare, apply,
  arm, work, stop, apply. The work is a no-op here.
 */
static bool run_capture(Mt9v034Lifecycle &lifecycle, MockHw &hw, bool prepare)
{
    uint32_t ops = MT9V034_OP_NONE;
    if (prepare) {
        ops = mt9v034_lifecycle_begin(lifecycle);
        hw.apply(ops);
    }

    if (!mt9v034_lifecycle_arm(lifecycle)) {
        const uint32_t stop_ops = mt9v034_lifecycle_end(lifecycle);
        hw.apply(stop_ops);
        return false;
    }

    const uint32_t stop_ops = mt9v034_lifecycle_end(lifecycle);
    hw.apply(stop_ops);
    return true;
}

int main()
{
    Mt9v034Lifecycle lc;
    MockHw hw = { false, false };

    /* 1. A fresh path needs both routes and the interrupt, plus a clear. */
    mt9v034_lifecycle_reset(lc);
    hw.routes = false;
    hw.irq = false;
    const uint32_t first = mt9v034_lifecycle_begin(lc);
    check("first begin connects routes",
          (first & MT9V034_OP_CONNECT_ROUTES) != 0);
    check("first begin enables irq",
          (first & MT9V034_OP_ENABLE_IRQ) != 0);
    check("first begin clears pending",
          (first & MT9V034_OP_CLEAR_PENDING) != 0);
    check("first begin arms", mt9v034_lifecycle_arm(lc));
    const uint32_t stopped = mt9v034_lifecycle_end(lc);
    check("end releases routes", (stopped & MT9V034_OP_RELEASE_ROUTES) != 0);
    check("end masks irq", (stopped & MT9V034_OP_MASK_IRQ) != 0);
    check("end disarms", !lc.armed);

    /* 2. The regression: a capture after the path was stopped must rebuild
          both resources, not inherit the released state. */
    mt9v034_lifecycle_reset(lc);
    hw.routes = false;
    hw.irq = false;
    hw.apply(mt9v034_lifecycle_end(lc));          /* idle after bring-up */
    check("idle has no routes", !hw.routes);
    check("idle has no irq", !hw.irq);

    const uint32_t after_stop = mt9v034_lifecycle_begin(lc);
    hw.apply(after_stop);
    check("capture after stop reconnects routes",
          (after_stop & MT9V034_OP_CONNECT_ROUTES) != 0);
    check("capture after stop re-enables irq",
          (after_stop & MT9V034_OP_ENABLE_IRQ) != 0);
    check("capture after stop arms only when ready", hw.ready());
    hw.apply(mt9v034_lifecycle_end(lc));

    /* 3. Two captures in a row: each one re-acquires the resources. */
    mt9v034_lifecycle_reset(lc);
    hw.routes = false;
    hw.irq = false;
    for (int capture = 0; capture < 2; capture++) {
        const uint32_t ops = mt9v034_lifecycle_begin(lc);
        hw.apply(ops);
        check("each capture reconnects routes",
              (ops & MT9V034_OP_CONNECT_ROUTES) != 0);
        check("each capture re-enables irq",
              (ops & MT9V034_OP_ENABLE_IRQ) != 0);
        check("each capture is ready before arming", hw.ready());
        check("each capture arms", mt9v034_lifecycle_arm(lc));
        const uint32_t end_ops = mt9v034_lifecycle_end(lc);
        hw.apply(end_ops);
        check("each capture releases routes",
              (end_ops & MT9V034_OP_RELEASE_ROUTES) != 0);
        check("each capture masks irq", (end_ops & MT9V034_OP_MASK_IRQ) != 0);
        check("nothing is held between captures", !hw.routes && !hw.irq);
    }

    /* 4. Idempotent begin: no duplicate work while the path is held. */
    mt9v034_lifecycle_reset(lc);
    const uint32_t once = mt9v034_lifecycle_begin(lc);
    check("first begin does work", (once & MT9V034_OP_CONNECT_ROUTES) != 0);
    const uint32_t twice = mt9v034_lifecycle_begin(lc);
    check("second begin does not reconnect",
          (twice & MT9V034_OP_CONNECT_ROUTES) == 0);
    check("second begin does not re-enable irq",
          (twice & MT9V034_OP_ENABLE_IRQ) == 0);
    check("second begin still clears pending",
          (twice & MT9V034_OP_CLEAR_PENDING) != 0);
    mt9v034_lifecycle_end(lc);

    /* 5. Arm without prepare is refused, and the refused path leaves nothing
          held. */
    mt9v034_lifecycle_reset(lc);
    hw.routes = false;
    hw.irq = false;
    check("arm without prepare is refused", !mt9v034_lifecycle_arm(lc));
    check("refused capture does not arm the hardware", !lc.armed);
    check("refused capture still runs the stop path", !run_capture(lc, hw, false));
    check("refused capture leaves nothing held", !hw.routes && !hw.irq);

    /* 6. The normal capture path leaves nothing held either. */
    mt9v034_lifecycle_reset(lc);
    check("normal capture completes", run_capture(lc, hw, true));
    check("normal capture leaves nothing held", !hw.routes && !hw.irq);

    /* 7. End without begin releases nothing and claims nothing. */
    mt9v034_lifecycle_reset(lc);
    check("end without begin is empty", mt9v034_lifecycle_end(lc) == MT9V034_OP_NONE);

    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("capture lifecycle: all %d checks passed\n", checks);
    return 0;
}
'''


def main() -> int:
    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        print('no host C++ compiler found, skipping')
        return 0

    header = os.path.join(INCLUDE_DIR, 'MT9V034CaptureLifecycle.h')
    if not os.path.exists(header):
        print('missing %s' % header)
        return 1

    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'lifecycle_check.cpp')
        binary = os.path.join(tmp, 'lifecycle_check')
        with open(source, 'w', encoding='utf-8') as handle:
            handle.write(PROGRAM)

        build = subprocess.run([compiler, '-std=gnu++11', '-Wall', '-Wextra',
                                '-Werror', '-I', INCLUDE_DIR,
                                source, '-o', binary],
                               capture_output=True, text=True)
        if build.returncode != 0:
            print(build.stdout)
            print(build.stderr)
            return 1

        run = subprocess.run([binary], capture_output=True, text=True)
        print(run.stdout.strip())
        if run.returncode != 0:
            print(run.stderr)
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
