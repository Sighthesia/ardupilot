#!/usr/bin/env python3
"""
Sequence test for the camera capture path, run on the host.

This drives the real prepare/arm/stop code from
MT9V034CaptureSequence.h against a mock that records every operation, so what
is checked is the sequence the driver actually executes, not a mirrored
bitmask. It exists because two defects of exactly that shape got through
review:

  * the P-DMA channel was configured and disabled but never enabled, so the
    counters produced a trigger per PCLK edge that nothing consumed and no
    capture could complete
  * the interrupt sources were enabled before pending state was cleared, which
    lets an edge from an earlier capture be delivered as evidence for this one

The ordering required of the arm step, all of it asserted below:

    set_descriptor -> clear_pending -> enable_channel -> configure_counters

with the counter last, since enabling it is what arms the event source: it
starts on the next frame valid edge, so an earlier edge would be counted
against a half-configured path.

Four source-level invariants are checked as well, for the parts that are a
one-line PDL call inside the driver's hardware policy: deleting the enable or
the channel interrupt mask there would not show up in the sequence.

    python3 Tools/scripts/ululu_camera_lifecycle_check.py

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
import tempfile

INCLUDE_DIR = 'libraries/AP_HAL_Infineon'
DRIVER = os.path.join(INCLUDE_DIR, 'MT9V034Capture.cpp')

PROGRAM = r'''
#include "MT9V034CaptureLifecycle.h"
#include "MT9V034CaptureSequence.h"

#include <cstdio>
#include <cstring>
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

struct MockHw {
    const char *log[40];
    int entries;
    bool routes;
    bool irq;
    bool channel;
    bool counters;
    bool routes_ok;

    MockHw()
    {
        reset();
    }

    void reset()
    {
        entries = 0;
        routes = false;
        irq = false;
        channel = false;
        counters = false;
        routes_ok = true;
    }

    void record(const char *name)
    {
        if (entries < 40) {
            log[entries++] = name;
        }
    }

    int index_of(const char *name) const
    {
        for (int i = 0; i < entries; i++) {
            if (std::strcmp(log[i], name) == 0) {
                return i;
            }
        }
        return -1;
    }

    int count_of(const char *name) const
    {
        int n = 0;
        for (int i = 0; i < entries; i++) {
            if (std::strcmp(log[i], name) == 0) {
                n++;
            }
        }
        return n;
    }

    bool before(const char *first, const char *second) const
    {
        const int a = index_of(first);
        const int b = index_of(second);
        return a >= 0 && b >= 0 && a < b;
    }

    bool connect_routes() { record("connect_routes"); if (!routes_ok) { return false; } routes = true; return true; }
    void release_routes() { record("release_routes"); routes = false; }
    void clear_pending() { record("clear_pending"); }
    void enable_irq() { record("enable_irq"); irq = true; }
    void disable_irq() { record("disable_irq"); irq = false; }
    void configure_counters() { record("configure_counters"); counters = true; }
    void set_descriptor() { record("set_descriptor"); }
    void enable_channel() { record("enable_channel"); channel = true; }
    void stop_event_sources() { record("stop_event_sources"); counters = false; }
    void disable_channel() { record("disable_channel"); channel = false; }
};

/* The driver's capture_once(), reduced to the sequence calls. */
static bool run_capture(Mt9v034Lifecycle &lifecycle, MockHw &hw, bool prepare)
{
    if (prepare && !mt9v034_capture_prepare(lifecycle, hw)) {
        mt9v034_capture_stop(lifecycle, hw);
        return false;
    }
    if (!mt9v034_capture_arm(lifecycle, hw)) {
        mt9v034_capture_stop(lifecycle, hw);
        return false;
    }
    mt9v034_capture_stop(lifecycle, hw);
    return true;
}

int main()
{
    Mt9v034Lifecycle lc;
    MockHw hw;

    /* 1. Prepare clears pending before it enables the interrupt. */
    mt9v034_lifecycle_reset(lc);
    hw.reset();
    check("prepare succeeds", mt9v034_capture_prepare(lc, hw));
    check("prepare connects the routes", hw.routes);
    check("prepare enables the interrupt", hw.irq);
    check("prepare clears pending before enabling the interrupt",
          hw.before("clear_pending", "enable_irq"));
    check("prepare connects before clearing", hw.before("connect_routes", "clear_pending"));

    /* 2. Arm: the full order, ending with the frame valid source. */
    hw.entries = 0;
    check("arm succeeds", mt9v034_capture_arm(lc, hw));
    check("arm sets the descriptor first",
          hw.index_of("set_descriptor") == 0);
    check("arm clears pending before enabling the channel",
          hw.before("clear_pending", "enable_channel"));
    check("arm enables the channel", hw.channel);
    check("arm enables the channel exactly once", hw.count_of("enable_channel") == 1);
    check("arm configures the counter last",
          hw.index_of("configure_counters") == hw.entries - 1);
    check("arm enables the channel before the counter runs",
          hw.before("enable_channel", "configure_counters"));
    check("arm leaves the channel enabled", hw.channel);

    /* 3. Stop is symmetric and releases everything. */
    hw.entries = 0;
    mt9v034_capture_stop(lc, hw);
    check("stop stops the sources first", hw.index_of("stop_event_sources") == 0);
    check("stop disables the channel", !hw.channel);
    check("stop masks the interrupt", !hw.irq);
    check("stop releases the routes", !hw.routes);
    check("stop disarms", !lc.armed);

    /* 4. A capture after the path was stopped rebuilds all of it. */
    mt9v034_lifecycle_reset(lc);
    hw.reset();
    mt9v034_capture_stop(lc, hw);          /* idle after bring-up */
    check("idle capture path is released", !hw.routes && !hw.irq && !hw.channel);

    hw.entries = 0;
    check("capture after stop completes", run_capture(lc, hw, true));
    check("capture after stop reconnects the routes",
          hw.count_of("connect_routes") == 1);
    check("capture after stop re-enables the interrupt",
          hw.count_of("enable_irq") == 1);
    check("capture after stop enables the channel",
          hw.count_of("enable_channel") == 1);
    check("capture after stop enables the counter",
          hw.count_of("configure_counters") == 1);
    check("capture after stop leaves nothing held", !hw.routes && !hw.irq && !hw.channel);

    /* 5. Two captures in a row each enable the channel. */
    mt9v034_lifecycle_reset(lc);
    hw.reset();
    check("first capture completes", run_capture(lc, hw, true));
    check("second capture completes", run_capture(lc, hw, true));
    check("each capture enables the channel", hw.count_of("enable_channel") == 2);
    check("each capture connects the routes", hw.count_of("connect_routes") == 2);
    check("each capture enables the interrupt", hw.count_of("enable_irq") == 2);
    check("nothing held after two captures", !hw.routes && !hw.irq && !hw.channel);

    /* 6. Arm without prepare is refused and touches no hardware. */
    mt9v034_lifecycle_reset(lc);
    hw.reset();
    check("arm without prepare is refused", !mt9v034_capture_arm(lc, hw));
    check("refused arm enables no channel", hw.count_of("enable_channel") == 0);
    check("refused arm configures no counter", hw.count_of("configure_counters") == 0);

    /* 7. A route that fails to connect refuses the capture and releases. */
    mt9v034_lifecycle_reset(lc);
    hw.reset();
    hw.routes_ok = false;
    check("failed route refuses the capture", !run_capture(lc, hw, true));
    check("failed route releases what was taken", !hw.routes);
    check("failed route enables no channel", hw.count_of("enable_channel") == 0);
    check("failed route leaves nothing held", !hw.routes && !hw.irq && !hw.channel);

    if (failures != 0) {
        std::printf("%d of %d check(s) failed\n", failures, checks);
        return 1;
    }
    std::printf("capture sequence: all %d checks passed\n", checks);
    return 0;
}
'''


def function_body(text, signature):
    """Return the body of a C++ function, or None."""
    start = text.find(signature)
    if start < 0:
        return None
    brace = text.find('{', start)
    if brace < 0:
        return None
    depth = 0
    for i in range(brace, len(text)):
        if text[i] == '{':
            depth += 1
        elif text[i] == '}':
            depth -= 1
            if depth == 0:
                return text[brace:i + 1]
    return None


def source_invariants():
    """The PDL calls that a sequence test cannot see, because they are inside
    a one-line policy method or a counter configuration."""
    text = open(DRIVER, encoding='utf-8').read()
    problems = []

    enable_channel = function_body(text, 'void enable_channel()')
    if enable_channel is None or 'Cy_DMA_Channel_Enable(' not in enable_channel:
        problems.append('PdlHw::enable_channel does not call Cy_DMA_Channel_Enable()')

    enable_irq = function_body(text, 'void enable_irq()')
    if enable_irq is None:
        problems.append('PdlHw::enable_irq not found')
    else:
        if 'Cy_DMA_Channel_SetInterruptMask(DW0, DW_CHANNEL, CY_DMA_INTR_MASK)' not in enable_irq:
            problems.append('PdlHw::enable_irq does not unmask the P-DMA channel interrupt')
        if 'NVIC_EnableIRQ(NVIC_MUX_CAM_DMA)' not in enable_irq:
            problems.append('PdlHw::enable_irq does not enable the P-DMA NVIC line')

    disable_irq = function_body(text, 'void disable_irq()')
    if disable_irq is None or 'Cy_DMA_Channel_SetInterruptMask(DW0, DW_CHANNEL, 0)' not in disable_irq:
        problems.append('PdlHw::disable_irq does not mask the P-DMA channel interrupt')

    configure_pclk = function_body(text, 'void configure_pclk_counter()')
    if configure_pclk is None:
        problems.append('configure_pclk_counter not found')
    else:
        # Bench-measured: FRAME_VALID on this module never asserts (the pin
        # reads high even with a pull-down), so a counter gated on it never
        # starts and the capture times out with no data at all. The counter has
        # to be started from software.
        if 'TriggerStart_Single(TCPWM0, PCLK_COUNTER)' not in configure_pclk:
            problems.append('configure_pclk_counter does not start the PCLK counter, '
                            'so it stays stopped and every capture times out')
        if 'cfg.startInput = PCLK_START_SEL' in configure_pclk:
            problems.append('configure_pclk_counter gates the counter on the frame valid '
                            'input, which never asserts on this module')

    return problems


def main() -> int:
    failures = source_invariants()
    for problem in failures:
        print('FAIL %s' % problem)

    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        print('no host C++ compiler found, skipping the sequence test')
        return 1 if failures else 0

    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'sequence_check.cpp')
        binary = os.path.join(tmp, 'sequence_check')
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

    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
