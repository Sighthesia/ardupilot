#!/usr/bin/env python3
"""
Check that the camera driver, its report and the SWD reader agree.

Everything here is derived from source, nothing from a build:

  1. the word order of MT9V034Capture::Report against the FIELDS list in
     ululu_camera_probe.py, so a new field cannot silently shift the decoder
  2. the report version constant on both sides
  3. the sensor window and the timing model: the constants in
     MT9V034Capture.cpp have to satisfy the MT9V034 datasheet relationships
     for the binning mode in use, and the resulting descriptor chain has to
     fit both the array it lives in and the frame period

It deliberately does not check that the model is *right for this camera*:
that is a bench measurement. A model can be self-consistent and still be
wrong, which is why the driver never promotes a capture to a valid image.

    python3 Tools/scripts/ululu_camera_report_check.py

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import ast
import re
import sys

HEADER = 'libraries/AP_HAL_Infineon/MT9V034Capture.h'
IMPL = 'libraries/AP_HAL_Infineon/MT9V034Capture.cpp'
READER = 'Tools/scripts/ululu_camera_probe.py'


def strip_comments(text):
    text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
    return re.sub(r'//[^\n]*', '', text)


def report_fields():
    text = strip_comments(open(HEADER, encoding='utf-8').read())
    match = re.search(r'struct Report\s*\{(.*?)\n    \};', text, flags=re.S)
    if match is None:
        raise SystemExit('struct Report not found in %s' % HEADER)

    fields = []
    for name, array_len in re.findall(r'uint32_t\s+(\w+)\s*(?:\[\s*(\d+)\s*\])?\s*;', match.group(1)):
        if array_len:
            fields += ['%s%u' % (name, i) for i in range(int(array_len))]
        else:
            fields.append(name)
    return fields


def reader_fields():
    tree = ast.parse(open(READER, encoding='utf-8').read())
    for node in tree.body:
        if not isinstance(node, ast.Assign):
            continue
        if not any(isinstance(t, ast.Name) and t.id == 'FIELDS' for t in node.targets):
            continue
        return list(ast.literal_eval(node.value))
    raise SystemExit('FIELDS not found in %s' % READER)


def constant(text, name):
    match = re.search(r'%s\s*=\s*(\d+)' % re.escape(name), text)
    if match is None:
        raise SystemExit('constant %s not found' % name)
    return int(match.group(1))


def descriptor_count(edges):
    """Same splitting rule as segment_emit(): 1D when it fits, else 2D."""
    total = 0
    remaining = edges
    while remaining > 0:
        x = remaining
        if remaining > 256:
            x = 0
            for candidate in range(256, 0, -1):
                if remaining % candidate == 0 and remaining // candidate <= 256:
                    x = candidate
                    break
            if x == 0:
                x = 256
        total += 1
        remaining -= x * (remaining // x)
    return total


def main() -> int:
    failures = []

    fields = report_fields()
    reader = reader_fields()
    if fields != reader:
        failures.append('Report/FIELDS mismatch:\n  header: %s\n  reader: %s' % (fields, reader))
    else:
        print('report layout: %u words, header and reader agree' % len(fields))

    version = constant(strip_comments(open(HEADER, encoding='utf-8').read()), 'report_version')
    reader_version = constant(strip_comments(open(READER, encoding='utf-8').read()), 'REPORT_VERSION')
    if version != reader_version:
        failures.append('report version mismatch: header %u, reader %u'
                        % (version, reader_version))
    else:
        print('report version: %u' % version)

    impl = strip_comments(open(IMPL, encoding='utf-8').read())
    cols = constant(impl, 'WINDOW_COLS')
    rows = constant(impl, 'WINDOW_ROWS')
    hblank = constant(impl, 'HBLANK_MASTER')
    vblank = constant(impl, 'VBLANK_ROWS')
    column_bin = constant(impl, 'COLUMN_BIN')
    row_bin = constant(impl, 'ROW_BIN')
    bias = constant(impl, 'FRAME_START_BLANK_BIAS')
    max_desc = constant(impl, 'MAX_DESCRIPTORS')

    if cols % column_bin != 0:
        failures.append('window width %u is not a whole number of %u-binned output columns'
                        % (cols, column_bin))
    if rows % row_bin != 0:
        failures.append('window height %u is not a whole number of %u-binned rows'
                        % (rows, row_bin))

    output_cols = cols // column_bin
    output_rows = rows // row_bin
    row_pclk = (cols + hblank) // column_bin
    hblank_pclk = hblank // column_bin
    lead_pclk = (hblank - bias) // column_bin
    chain = lead_pclk + output_rows * output_cols + (output_rows - 1) * hblank_pclk
    frame = ((rows + vblank) // row_bin) * row_pclk + 1

    print('window: %u sensor columns x %u rows, bin %u columns / %u rows -> %u x %u output'
          % (cols, rows, column_bin, row_bin, output_cols, output_rows))
    print('timing: row %u, hblank %u, lead %u (fraction %u), chain %u, frame %u PIXCLK'
          % (row_pclk, hblank_pclk, lead_pclk,
             (hblank - bias) % column_bin, chain, frame))

    if (cols + hblank) % column_bin != 0:
        print('note: the row period is %u master clocks, which is %u%+d/%u PIXCLK periods.'
              % (cols + hblank, (cols + hblank) // column_bin,
                 (cols + hblank) % column_bin, column_bin))
        print('      The chain can only step by whole periods, so if the sensor alternates')
        print('      between %u and %u periods per row the crop slips half a pixel per row.'
              % (row_pclk, row_pclk + 1))
    if (hblank - bias) % column_bin != 0:
        print('note: the frame start blanking is not a whole number of PIXCLK periods,')
        print('      so the first pixel is 0 or 1 edge away from the model and no')
        print('      capture can be called a valid image')

    if hblank < 91:
        failures.append('horizontal blanking %u is below the column-bin-4 minimum of 91'
                        % hblank)
    if chain >= frame:
        failures.append('capture chain %u does not fit one frame period %u' % (chain, frame))

    descriptors = (descriptor_count(lead_pclk)
                   + output_rows * descriptor_count(output_cols)
                   + (output_rows - 1) * descriptor_count(hblank_pclk)
                   + 1)  # terminal sentinel
    if descriptors > max_desc:
        failures.append('chain needs %u descriptors but only %u are allocated'
                        % (descriptors, max_desc))
    else:
        print('chain: %u descriptors, %u of %u allocated, %u bytes per frame'
              % (descriptors, descriptors, max_desc, output_cols * output_rows))

    frame_width = constant(strip_comments(open(READER, encoding='utf-8').read()), 'FRAME_WIDTH')
    frame_height = constant(strip_comments(open(READER, encoding='utf-8').read()), 'FRAME_HEIGHT')
    if (frame_width, frame_height) != (output_cols, output_rows):
        failures.append('reader image size %ux%u does not match the window %ux%u'
                        % (frame_width, frame_height, output_cols, output_rows))
    else:
        print('image size: %ux%u = %u bytes'
              % (frame_width, frame_height, output_cols * output_rows))

    if failures:
        print()
        for failure in failures:
            print('FAIL: %s' % failure)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
