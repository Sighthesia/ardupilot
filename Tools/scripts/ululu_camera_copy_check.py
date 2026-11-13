#!/usr/bin/env python3
"""
Boundary test for the camera copy bounds.

MT9V034Capture::copy_raw() must never hand out more bytes than the DMA is
proven to have written. That decision lives in MT9V034CaptureCopy.h precisely
so it can be compiled and run here, on the host, without the board or the PDL:
the rest of the driver needs both and cannot be exercised off-target.

    python3 Tools/scripts/ululu_camera_copy_check.py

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
#include "MT9V034CaptureCopy.h"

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

int main()
{
    const uint32_t frame = 188u * 120u;   /* 22560 */

    /* A proven capture hands out the whole frame, and never more. */
    check("frame/exact", mt9v034_copy_len(frame, frame), frame);
    check("frame/bigger", mt9v034_copy_len(frame, frame + 1u), frame);
    check("frame/saturate", mt9v034_copy_len(frame, UINT32_MAX), frame);

    /* A partial buffer is respected. */
    check("one byte", mt9v034_copy_len(frame, 1), 1);
    check("half", mt9v034_copy_len(frame, frame / 2u), frame / 2u);

    /* Nothing proven: nothing copied, whatever the caller asks for. */
    check("none/exact", mt9v034_copy_len(0, 0), 0);
    check("none/room", mt9v034_copy_len(0, frame), 0);
    check("none/max", mt9v034_copy_len(0, UINT32_MAX), 0);

    /* No room: nothing copied. */
    check("no room", mt9v034_copy_len(frame, 0), 0);

    /* No overflow on either side. */
    check("both max", mt9v034_copy_len(UINT32_MAX, UINT32_MAX), UINT32_MAX);
    check("huge available", mt9v034_copy_len(UINT32_MAX, 1), 1);

    if (failures != 0) {
        std::printf("%d check(s) failed\n", failures);
        return 1;
    }
    std::printf("copy bounds: all checks passed\n");
    return 0;
}
'''


def main() -> int:
    compiler = shutil.which('g++') or shutil.which('c++')
    if compiler is None:
        print('no host C++ compiler found, skipping')
        return 0

    header = os.path.join(INCLUDE_DIR, 'MT9V034CaptureCopy.h')
    if not os.path.exists(header):
        print('missing %s' % header)
        return 1

    with tempfile.TemporaryDirectory() as tmp:
        source = os.path.join(tmp, 'copy_check.cpp')
        binary = os.path.join(tmp, 'copy_check')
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
