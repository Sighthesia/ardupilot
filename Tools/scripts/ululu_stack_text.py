#!/usr/bin/env python3
"""
Recover the text of the config error that parked setup() in throw_error().

AP_BoardConfig::throw_error() is an intentional infinite loop that reformats
the message into a stack buffer every 5 seconds. The console cannot be used to
read it - P0.0 floats when nothing is wired to it and the DMA RX ring buffer
overflows, which garbles the output - but the buffer itself sits on the main
task stack and is therefore readable over SWD.

This walks the main task stack and prints every printable run it finds, so the
message can be identified without a working console.

Read only, the core keeps running.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

PRINTABLE_MIN = 6


def pyocd(cmds):
    return subprocess.run(
        ['pyocd', 'commander', '--connect', 'attach', '-u', PROBE,
         '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=280).stdout


def read_words(addrs):
    cmds = []
    for a in addrs:
        cmds += ['-c', 'read32 0x%08x' % a]
    out = pyocd(cmds)
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def symbols(binary):
    out = subprocess.run(['arm-none-eabi-nm', binary],
                         capture_output=True, text=True, timeout=180).stdout
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)
    return syms


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('binary', nargs='?',
                    default='build/UluluDriveDayun/bin/arducopter')
    ap.add_argument('--words', type=int, default=1024,
                    help='how many stack words to scan')
    args = ap.parse_args()

    syms = symbols(args.binary)

    # the main task stack is a static array in the HAL, so it can be located
    # by symbol instead of by walking a TCB
    stack_sym = [n for n in syms if 'main_task_stack' in n]
    if not stack_sym:
        raise SystemExit('main task stack symbol not found')
    base = syms[stack_sym[0]]

    # only the live part of the stack matters: everything below
    # pxTopOfStack is still FreeRTOS fill (0xa5a5a5a5). Live frames grow up
    # from pxTopOfStack to the top of the array, so start there.
    tcb = read_words([syms['pxCurrentTCB']])[0]
    px_top_of_stack = read_words([tcb])[0]
    if not (base <= px_top_of_stack < base + 0x4000):
        # the current task is not the main task; fall back to the whole array
        px_top_of_stack = base
    start = px_top_of_stack
    top = base + 0x4000
    args.words = max(args.words, (top - start) // 4)
    print('main task stack 0x%08x..0x%08x, live from 0x%08x' %
          (base, top, start))

    print('scanning %s at 0x%08x..0x%08x (%d words)' %
          (stack_sym[0], start, top, args.words))

    words = read_words([start + 4 * i for i in range(args.words)])
    raw = b''.join(w.to_bytes(4, 'little') for w in words)

    found = 0
    for m in re.finditer(rb'[\x20-\x7e\t]{6,}', raw):
        text = m.group().decode('ascii')
        # skip linker/firmware noise that also looks like text
        if text.strip() in ('', 'null'):
            continue
        print('  @0x%08x  %s' % (start + m.start(), text))
        found += 1

    if not found:
        print('  no printable runs found; the error text may have been')
        print('  overwritten between the 5 second prints')
    return 0


if __name__ == '__main__':
    sys.exit(main())
