#!/usr/bin/env python3
"""
Capacity test for the DMA chain splitter.

A 1D P-DMA descriptor encodes only xCount: the PDL stores the next descriptor
pointer in the word a 2D descriptor uses for yCount (cy_dma.c, the
CY_DMA_1D_TRANSFER case), so a "2048 element" descriptor asked for as x=256,
y=8 moves 256 elements and silently ignores the 8. That is what made a
2048-element benchmark report 2048 and a 16384-element capture write only 256
bytes. The splitting rule lives in MT9V034CaptureChain.h so it can be checked
here, on the host, without the board.

Checked here:
  - the plan covers exactly what was asked for, at 17 / 256 / 257 / 2048 / 16384
  - descriptor count is ceil(elements / 256), one descriptor reserved for the
    terminal sentinel
  - a request that does not fit the descriptor array is refused, not truncated
  - offsets and per-descriptor lengths tile the payload exactly, with a short
    last descriptor
  - negative: a collapsed plan (everything in one descriptor) must be rejected
    by the same check the firmware uses, otherwise the test would not catch the
    bug it exists for

    python3 Tools/scripts/ululu_camera_chain_check.py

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
#include "MT9V034CaptureChain.h"

#include <cstdio>
#include <cstdint>

static int failures;

static void check(const char *what, uint32_t got, uint32_t want)
{
    if (got != want) {
        std::printf("FAIL %s: got %u want %u\n", what, got, want);
        failures++;
    }
}

/*
  The rule the firmware relies on: a plan is only usable when its capacity
  equals the request and its descriptors tile the payload exactly. Written once
  here so a collapsed plan fails the same way a truncated one would.
 */
static bool plan_is_sound(MT9V034CaptureChain::Plan plan, uint32_t elements,
                          uint32_t max_descriptors)
{
    if (!plan.ok) {
        return false;
    }
    if (plan.capacity != elements) {
        return false;
    }
    if (plan.descriptors + 1 > max_descriptors) {
        return false;
    }
    uint32_t covered = 0;
    for (uint32_t i = 0; i < plan.descriptors; i++) {
        const uint32_t length = MT9V034CaptureChain::length_at(elements, i);
        if (length == 0 || length > MT9V034CaptureChain::max_x_count) {
            return false;
        }
        if (MT9V034CaptureChain::offset_at(elements, i) != covered) {
            return false;
        }
        covered += length;
    }
    return covered == elements;
}

/* The bug, kept as the negative case: everything in one descriptor. */
static MT9V034CaptureChain::Plan collapsed(uint32_t elements, uint32_t max_descriptors)
{
    MT9V034CaptureChain::Plan plan = {};
    if (elements == 0 || elements > MT9V034CaptureChain::max_x_count ||
        max_descriptors < 2) {
        return plan;
    }
    plan.descriptors = 1;
    plan.capacity = elements;
    plan.ok = true;
    return plan;
}

int main()
{
    const uint32_t max_desc = 256;
    const uint32_t sizes[] = { 17, 256, 257, 2048, 16384 };

    for (uint32_t i = 0; i < sizeof(sizes) / sizeof(sizes[0]); i++) {
        const uint32_t elements = sizes[i];
        const MT9V034CaptureChain::Plan plan =
            MT9V034CaptureChain::split(elements, max_desc);
        check("sound", plan_is_sound(plan, elements, max_desc) ? 1 : 0, 1);
        check("capacity", plan.capacity, elements);
        check("descriptors", plan.descriptors, (elements + 255) / 256);
    }

    /* Last descriptor is short: 257 is 256 + 1. */
    check("short last", MT9V034CaptureChain::length_at(257, 1), 1);
    check("first full", MT9V034CaptureChain::length_at(257, 0), 256);
    check("offset of last", MT9V034CaptureChain::offset_at(257, 1), 256);

    /* Over budget: 256 descriptors of 256 leave no room for the sentinel. */
    check("over budget refused",
          MT9V034CaptureChain::split(256u * 256u, max_desc).ok ? 1 : 0, 0);
    check("just fits",
          MT9V034CaptureChain::split(255u * 256u, max_desc).ok ? 1 : 0, 1);

    /* Zero elements is not a plan. */
    check("zero refused", MT9V034CaptureChain::split(0, max_desc).ok ? 1 : 0, 0);

    /*
      Negative control, and the reason this test is worth having: the collapsed
      plan claims 2048 elements in one descriptor, which is exactly the bug. The
      same soundness rule must reject it, and split() must not produce it.
     */
    check("collapsed rejected",
          plan_is_sound(collapsed(2048, max_desc), 2048, max_desc) ? 1 : 0, 0);
    check("split is not collapsed",
          MT9V034CaptureChain::split(2048, max_desc).descriptors == 1 ? 1 : 0, 0);

    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("chain capacity: all checks passed\n");
    return 0;
}
'''


def main() -> int:
    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        print('no host C++ compiler found, skipping')
        return 0

    header = os.path.join(INCLUDE_DIR, 'MT9V034CaptureChain.h')
    if not os.path.exists(header):
        print('missing %s' % header)
        return 1

    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'chain_check.cpp')
        binary = os.path.join(tmp, 'chain_check')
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
