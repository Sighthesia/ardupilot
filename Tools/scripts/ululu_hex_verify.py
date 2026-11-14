#!/usr/bin/env python3
"""
Check that the HEX about to be flashed is the current ELF, byte for byte.

The build regenerates bin/arducopter.hex from bin/arducopter, but an
incremental link can leave the HEX one build behind, and a flashed image that
is one build behind looks exactly like a firmware that misbehaves. So before
writing anything to the board, derive the HEX from the ELF and compare every
LOAD segment against the bytes the HEX actually carries.

What is compared is the ELF program headers' file bytes against the HEX payload
at the segment's load (physical) address, which is what a programmer writes:
  - the segment count and addresses have to match;
  - every byte of every segment has to match;
  - no HEX record may fall outside the segments.

Usage:
  Tools/scripts/ululu_hex_verify.py                # verify the current pair
  Tools/scripts/ululu_hex_verify.py --regenerate   # re-derive the HEX first
  Tools/scripts/ululu_hex_verify.py --elf A --hex B

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import os
import re
import struct
import subprocess
import sys

ELF = 'build/UluluDriveDayun/bin/arducopter'
HEX = 'build/UluluDriveDayun/bin/arducopter.hex'
READELF = 'arm-none-eabi-readelf'
OBJCOPY = 'arm-none-eabi-objcopy'


def load_segments(elf):
    """(offset, load address, file size) for every PT_LOAD segment."""
    out = subprocess.run([READELF, '-lW', elf], capture_output=True, text=True,
                         timeout=120, check=True).stdout
    segments = []
    for line in out.splitlines():
        parts = line.split()
        if len(parts) >= 6 and parts[0] == 'LOAD':
            # Type Offset VirtAddr PhysAddr FileSiz MemSiz Flg Align
            segments.append((int(parts[1], 16), int(parts[3], 16), int(parts[4], 16)))
    if not segments:
        raise SystemExit('no PT_LOAD segments in %s' % elf)
    return segments


def hex_image(path):
    """Bytes carried by an Intel HEX file, keyed by load address."""
    image = {}
    base = 0
    for number, line in enumerate(open(path, 'r', encoding='ascii'), 1):
        line = line.strip()
        if not line.startswith(':'):
            raise SystemExit('%s:%u is not an Intel HEX record' % (path, number))
        record = bytes.fromhex(line[1:])
        if (sum(record) & 0xFF) != 0:
            raise SystemExit('%s:%u has a bad checksum' % (path, number))
        length, address, kind = record[0], (record[1] << 8) | record[2], record[3]
        if kind == 0:
            for i in range(length):
                image[base + address + i] = record[4 + i]
        elif kind == 1:
            break
        elif kind == 2:
            base = ((record[4] << 8) | record[5]) << 4
        elif kind == 4:
            base = ((record[4] << 8) | record[5]) << 16
        elif kind in (3, 5):
            pass        # start address records carry no data
        else:
            raise SystemExit('%s:%u has unsupported record type %u' % (path, number, kind))
    if not image:
        raise SystemExit('%s carries no data records' % path)
    return image


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--elf', default=ELF)
    parser.add_argument('--hex', default=HEX)
    parser.add_argument('--regenerate', action='store_true',
                        help='re-derive the HEX from the ELF before verifying')
    args = parser.parse_args()

    if not os.path.exists(args.elf):
        raise SystemExit('%s does not exist: build it first' % args.elf)

    if args.regenerate:
        subprocess.run([OBJCOPY, '-O', 'ihex', args.elf, args.hex], check=True, timeout=300)
        print('regenerated %s from %s' % (args.hex, args.elf))

    segments = load_segments(args.elf)
    image = hex_image(args.hex)
    elf = open(args.elf, 'rb').read()

    failures = 0
    ranges = [(address, address + size) for _, address, size in segments]
    for index, (offset, address, size) in enumerate(segments):
        body = elf[offset:offset + size]
        if len(body) != size:
            print('FAIL segment %u: ELF is truncated' % index)
            failures += 1
            continue
        missing = 0
        mismatched = 0
        first = None
        for i, want in enumerate(body):
            got = image.get(address + i)
            if got is None:
                missing += 1
                if first is None:
                    first = (i, want, None)
            elif got != want:
                mismatched += 1
                if first is None:
                    first = (i, want, got)
        status = 'ok  ' if not (missing or mismatched) else 'FAIL'
        print('%s segment %u: load 0x%08x, %u bytes, missing %u, mismatched %u'
              % (status, index, address, size, missing, mismatched))
        if first is not None:
            print('     first difference at +%u: ELF 0x%02x, HEX %s'
                  % (first[0], first[1], 'absent' if first[2] is None else '0x%02x' % first[2]))
            failures += 1

    stray = [address for address in image
             if not any(low <= address < high for low, high in ranges)]
    if stray:
        print('FAIL %u HEX bytes fall outside every LOAD segment, first at 0x%08x'
              % (len(stray), stray[0]))
        failures += 1

    total = sum(size for _, _, size in segments)
    elf_sha = subprocess.run(['sha256sum', args.elf], capture_output=True, text=True,
                             timeout=120).stdout.split()[0]
    hex_sha = subprocess.run(['sha256sum', args.hex], capture_output=True, text=True,
                             timeout=120).stdout.split()[0]
    print('elf %s' % elf_sha)
    print('hex %s' % hex_sha)
    print('%u LOAD segments, %u bytes compared' % (len(segments), total))

    if failures:
        print('\nFAIL: the HEX does not carry this ELF; do not flash it')
        return 1
    print('\nHEX matches the ELF byte for byte across every LOAD segment')
    return 0


if __name__ == '__main__':
    sys.exit(main())
