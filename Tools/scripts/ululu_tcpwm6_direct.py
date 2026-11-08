#!/usr/bin/env python3
"""
Does TCPWM0 counter 6 count, measured without halting the core?

Halting the core stops the peripheral clock on this part, so every "frozen
counter" measured under a halt is a measurement artefact. This script
therefore splits the work into two attaches: the first writes the counter
configuration and detaches, the core keeps running, and a later attach reads
the counter back. Real wall-clock time passes in between.

Nothing is flashed. The counter is disabled at the end.
"""

from __future__ import annotations

import re
import subprocess
import sys
import time

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

TCPWM0 = 0x40580000
CNT6 = TCPWM0 + 6 * 0x80
CTRL = CNT6 + 0x00
COUNTER = CNT6 + 0x08
PERIOD = CNT6 + 0x20
TR_IN_SEL0 = CNT6 + 0x44
TR_IN_EDGE_SEL = CNT6 + 0x4C


def run(cmds):
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '200k', '-c', 'core 1'] + cmds
    return subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout


def parse(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def write(addr, value):
    run(['-c', 'write32 0x%08x 0x%08x' % (addr, value)])


def read(addr):
    vals = parse(run(['-c', 'read32 0x%08x' % addr]))
    return vals[0] if vals else None


def measure(name, sel, edge, settle_s=1.0):
    write(CTRL, 0)
    write(PERIOD, 0xFFFF)
    write(TR_IN_SEL0, sel << 8)
    write(TR_IN_EDGE_SEL, edge)
    write(COUNTER, 0)
    write(CTRL, 0x80000000)
    time.sleep(settle_s)
    value = read(COUNTER)
    ctrl = read(CTRL)
    print('%-30s sel=%-3d -> counter=%-8s ctrl=0x%08x %s'
          % (name, sel, value, ctrl or 0,
             'COUNTS' if value else 'frozen'))
    return value or 0


def main() -> int:
    a = measure('logic-1 level (own clock)', 1, 3)
    b = measure('tr_one_cnt_in[6] rising', 11, 0)
    write(CTRL, 0)

    print()
    if a:
        print('=> Counter 6 counts from its own clock, so the clock and the')
        print('   register block are fine. The in-firmware self-test that read')
        print('   zero was measuring wrong.')
    else:
        print('=> Counter 6 does not count even from a constant-1 input while')
        print('   the core runs, so it genuinely has no clock.')
    print('   tr_one_cnt_in[6] (idle pin) = %s, 0 expected unless PCLK runs.'
          % ('counts' if b else 'no counts'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
