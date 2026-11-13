#!/usr/bin/env python3
"""
Check that the camera driver, its report and the SWD reader agree.

Three things are compared, all from source, none from a build:

  1. the word order of MT9V034Capture::Report against the FIELDS list in
     ululu_camera_probe.py, so a new field cannot silently shift the decoder
  2. the report version constant on both sides
  3. the frame timing model: the constants in MT9V034Capture.cpp have to
     satisfy the MT9V034 datasheet relationships the driver relies on, and
     the resulting descriptor chain has to fit the array it is stored in

Run it after touching the driver or the reader:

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


def constant(path, name):
    text = strip_comments(open(path, encoding='utf-8').read())
    match = re.search(r'%s\s*=\s*(\d+)' % re.escape(name), text)
    if match is None:
        raise SystemExit('constant %s not found in %s' % (name, path))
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

    version = constant(HEADER, 'report_version')
    reader_version = constant(READER, 'REPORT_VERSION')
    if version != reader_version:
        failures.append('report version mismatch: header %u, reader %u'
                        % (version, reader_version))
    else:
        print('report version: %u' % version)

    col = constant(IMPL, 'FRAME_COL_SIZE')
    row = constant(IMPL, 'FRAME_ROW_SIZE')
    hblank = constant(IMPL, 'FRAME_HBLANK')
    vblank = constant(IMPL, 'FRAME_VBLANK')
    bias = constant(IMPL, 'FRAME_START_BLANK_BIAS')
    max_desc = constant(IMPL, 'MAX_DESCRIPTORS')

    row_pclk = col + hblank
    lead = hblank - bias
    chain = lead + row * col + (row - 1) * hblank
    frame = (row + vblank) * row_pclk + 4

    if chain + bias + vblank * row_pclk + 4 != frame:
        failures.append('model does not close: chain %u + tail %u != frame %u'
                        % (chain, bias + vblank * row_pclk + 4, frame))
    else:
        print('model: %ux%u, row %u, lead %u, chain %u, frame %u PCLK edges'
              % (col, row, row_pclk, lead, chain, frame))

    if row_pclk < 704:
        failures.append('row time %u is below the datasheet minimum of 704' % row_pclk)
    if hblank < 91:
        failures.append('horizontal blanking %u is below the column-bin-4 minimum of 91'
                        % hblank)

    descriptors = descriptor_count(lead) + row * descriptor_count(col) \
        + (row - 1) * descriptor_count(hblank)
    if descriptors > max_desc:
        failures.append('chain needs %u descriptors but only %u are allocated'
                        % (descriptors, max_desc))
    else:
        print('chain: %u descriptors, %u of %u allocated, %u bytes per frame'
              % (descriptors, descriptors, max_desc, col * row))

    frame_width = constant(READER, 'FRAME_WIDTH')
    frame_height = constant(READER, 'FRAME_HEIGHT')
    if (frame_width, frame_height) != (col, row):
        failures.append('reader image size %ux%u does not match the window %ux%u'
                        % (frame_width, frame_height, col, row))
    else:
        print('image size: %ux%u = %u bytes' % (col, row, col * row))

    if failures:
        print()
        for failure in failures:
            print('FAIL: %s' % failure)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
