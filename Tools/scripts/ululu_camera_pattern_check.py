#!/usr/bin/env python3
"""
Check the row-structure analysis used on a captured test pattern.

row_structure() in ululu_camera_probe.py turns captured bytes into a row period
and a row boundary offset. That is the measurement the row crop depends on, so
it is checked here against synthetic buffers whose structure is known by
construction, with no board and no probe:

  - a row-constant gray shade: value constant within a row, stepping per row;
  - a row-ramp shade: value ramps across the row and wraps at the boundary;
  - a flat buffer, which must report no structure at all;
  - noise, which must not be mistaken for a row period;
  - a shifted row constant, which must report the shift.

The negative check matters as much as the positive ones: the analysis exists to
tell "the crop is right" from "the bytes have no rows in them", and a metric
that reports a period for noise is worse than no measurement.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import os
import random
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from ululu_camera_probe import FRAME_BYTES, FRAME_HEIGHT, FRAME_WIDTH, row_structure  # noqa: E402

failures = []


def check(name, got, want):
    if got != want:
        failures.append('%s: got %r, want %r' % (name, got, want))
        print('FAIL %s: got %r, want %r' % (name, got, want))
    else:
        print('ok   %s -> %r' % (name, got))


def row_constant(period, phase, step=3):
    return bytes(((i - phase) // period * step) & 0xFF for i in range(FRAME_BYTES))


def row_ramp(period, phase):
    out = bytearray()
    for i in range(FRAME_BYTES):
        column = (i - phase) % period
        out.append(min(255, (column * 255) // FRAME_WIDTH) if column < FRAME_WIDTH else 0)
    return bytes(out)


def main() -> int:
    check('frame geometry', (FRAME_WIDTH, FRAME_HEIGHT, FRAME_BYTES), (188, 120, 22560))

    # Row-constant shade, boundaries at a known phase. Every row is one value,
    # so the spacing between changes is the row period.
    check('row-constant period 316 phase 0', row_structure(row_constant(316, 0)), (316, 316, 71))

    # A period shorter than the buffer takes many rows, so the spacing is
    # confirmed over several boundaries rather than one.
    first, spacing, changes = row_structure(row_constant(316, 40))
    check('row-constant period 316 phase 40: spacing', spacing, 316)
    check('row-constant period 316 phase 40: first change', first, 40)

    # A ramp shade wraps once per row: the spacing is the row period even
    # though the value changes every sample inside the row.
    first, spacing, changes = row_structure(row_ramp(316, 122))
    check('row-ramp period 316: spacing', spacing, 316)

    # A shade with sensor noise on it: the row steps are 3 and the noise adds
    # steps of 1, so the metric has to find the row step and not the noise.
    random.seed(3)
    noisy = bytes(max(0, min(255, ((i // 316 * 3) & 0xFF) + random.choice((-1, 0, 0, 1))))
                  for i in range(FRAME_BYTES))
    first, spacing, changes = row_structure(noisy)
    check('noisy row-constant shade: spacing', spacing, 316)

    # A window that is not the programmed one must be detected as such: the
    # model says 316, so a buffer built with 300 has to report 300.
    first, spacing, changes = row_structure(row_constant(300, 7))
    check('wrong period is reported, not rounded to the model', spacing, 300)
    check('wrong period: first boundary', first, 7)

    # Flat: no structure, and specifically not a period.
    check('flat buffer', row_structure(bytes([0x55] * FRAME_BYTES)), (0, 0, 0))

    # Noise: a change at every sample. It must not look like a row period.
    random.seed(7)
    noise = bytes(random.randrange(256) for _ in range(FRAME_BYTES))
    first, spacing, changes = row_structure(noise)
    check('noise reports no usable spacing', spacing <= 2, True)

    # A constant buffer with one anomaly is a fixed-pattern fault, not a shade:
    # it must report the two edges of the anomaly and no usable spacing.
    body = bytearray([0x55] * FRAME_BYTES)
    body[1000] = 0x00
    first, spacing, changes = row_structure(bytes(body))
    check('single anomaly: first edge', first, 1000)
    check('single anomaly: no row period claimed', spacing <= 2, True)

    print()
    if failures:
        print('FAIL: %u checks failed' % len(failures))
        return 1
    print('pattern row structure: all checks passed')
    return 0


if __name__ == '__main__':
    sys.exit(main())
