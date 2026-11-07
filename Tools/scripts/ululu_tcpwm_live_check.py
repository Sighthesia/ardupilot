#!/usr/bin/env python3
"""
Does TCPWM advance while the core is halted?

The previous control test halted the core and expected a TCPWM counter to
keep counting, which produced zero for both counter 6 and the known-good
counter 1. That means the measurement method was wrong, not the hardware:
with the core halted the peripheral clock can stop, so a frozen counter says
nothing.

This script therefore never halts. It resets the counter, detaches, waits in
wall-clock time, then re-attaches and reads the value. Read-only apart from
the counter reset.
"""

from __future__ import annotations

import re
import subprocess
import sys
import time

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

CNT6 = 0x40580000 + 6 * 0x80
CNT1 = 0x40580000 + 1 * 0x80


def pyocd(cmds, timeout=280):
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds
    return subprocess.run(argv, capture_output=True, text=True, timeout=timeout).stdout


def parse(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def read_pair(label):
    """Read counter and CTRL for counter 1 and 6 without halting."""
    out = pyocd(['-c', 'core 1',
                 '-c', 'read32 0x%08X' % (CNT1 + 0x08),
                 '-c', 'read32 0x%08X' % (CNT6 + 0x08),
                 '-c', 'read32 0x%08X' % (CNT1 + 0x00),
                 '-c', 'read32 0x%08X' % (CNT6 + 0x00)])
    v = parse(out)
    if len(v) < 4:
        print('%s: short read %r' % (label, v))
        return None
    print('%s: cnt1=%-6d cnt6=%-6d ctrl1=0x%08X ctrl6=0x%08X'
          % (label, v[0], v[1], v[2], v[3]))
    return v


def main() -> int:
    a = read_pair('sample 1')
    time.sleep(3)
    b = read_pair('sample 2')
    time.sleep(3)
    c = read_pair('sample 3')
    if not (a and b and c):
        return 1
    print()
    moved1 = b[0] != a[0] or c[0] != b[0]
    moved6 = b[1] != a[1] or c[1] != b[1]
    print('counter 1 moves while running: %s' % ('yes' if moved1 else 'no'))
    print('counter 6 moves while running: %s' % ('yes' if moved6 else 'no'))
    if moved1:
        print('\n=> Counters do run with the core running, so a halted-core')
        print('   measurement cannot be used to judge the P6.5 route.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
