#!/usr/bin/env python3
"""
Find which TCPWM0 count-input encoding actually follows P6.5.

The point of the sweep: P6.5 exposes the HSIOM function
P6_5_TCPWM0_TR_ONE_CNT_IN6, but this part reports TCPWM_TR_ONE_CNT_NR = 3,
so a one-to-one input numbered 6 should not exist. This script proves or
disproves that by driving P6.5 as a plain GPIO output and trying every
COUNT_SEL encoding, reading the counter after each attempt.

Everything happens inside one pyocd attach, so the firmware cannot undo the
writes between steps. The core stays halted for the whole sweep.

Read/write only; nothing is flashed.
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

TCPWM0 = 0x40580000
CNT6 = TCPWM0 + 6 * 0x80          # GRP0 counter 6
CNT6_CTRL = CNT6 + 0x00
CNT6_COUNTER = CNT6 + 0x08
CNT6_PERIOD = CNT6 + 0x20
CNT6_TR_IN_SEL0 = CNT6 + 0x44
CNT6_TR_IN_EDGE_SEL = CNT6 + 0x4C

GPIO_PRT6 = 0x40310300
PRT6_OUT = GPIO_PRT6 + 0x00
PRT6_OUT_SET = GPIO_PRT6 + 0x08
PRT6_OUT_CLR = GPIO_PRT6 + 0x04
PRT6_CFG = GPIO_PRT6 + 0x44
PRT6_IN = GPIO_PRT6 + 0x10

HSIOM_PRT6_SEL1 = 0x40300000 + 6 * 0x10 + 0x04

# CTRL: ENABLED(bit31) | MODE=compare(0) | UP_DOWN=up(0) | ONE_SHOT=continuous(0)
CTRL_ENABLED = 0x80000000
# P6.5 as strong output (nibble 5 = 0x6), everything else high-Z
CFG_P65_OUTPUT = 0x00000660


def pyocd(cmds, timeout=280):
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds
    r = subprocess.run(argv, capture_output=True, text=True, timeout=timeout)
    return r.stdout


def parse(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def sweep():
    # One attach: halt, force P6.5 to GPIO output, then try every encoding.
    cmds = ['-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (HSIOM_PRT6_SEL1, 0x00000000),
            '-c', 'write32 0x%08X 0x%08X' % (PRT6_CFG, CFG_P65_OUTPUT),
            '-c', 'write32 0x%08X 0x%08X' % (CNT6_CTRL, 0x00000000),
            '-c', 'write32 0x%08X 0x%08X' % (CNT6_PERIOD, 0xFFFF)]

    results = []
    for sel in range(0, 16):
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (CNT6_TR_IN_SEL0, sel << 8)]
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (CNT6_TR_IN_EDGE_SEL, 0x0)]
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (CNT6_COUNTER, 0)]
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (CNT6_CTRL, CTRL_ENABLED)]
        # 16 rising edges on P6.5
        for _ in range(16):
            cmds += ['-c', 'write32 0x%08X 0x%08X' % (PRT6_OUT_CLR, 0x20)]
            cmds += ['-c', 'write32 0x%08X 0x%08X' % (PRT6_OUT_SET, 0x20)]
        cmds += ['-c', 'read32 0x%08X' % CNT6_COUNTER]

    out = pyocd(cmds)
    values = parse(out)
    # The last 16 reads are the counters, one per COUNT_SEL value.
    counters = values[-16:]
    if len(counters) != 16:
        print('unexpected read count: %d' % len(values))
        return 1
    print('P6.5 driven as GPIO output, 16 rising edges per trial\n')
    print('  COUNT_SEL   counter   moved?')
    any_moved = False
    for sel, value in enumerate(counters):
        moved = value != 0
        any_moved = any_moved or moved
        print('  %9d   %7d   %s' % (sel, value, 'YES' if moved else 'no'))
    print()
    if any_moved:
        print('=> P6.5 does reach a TCPWM count input (see the YES rows).')
    else:
        print('=> No COUNT_SEL follows P6.5. The pin cannot clock TCPWM0 counter 6')
        print('   on this part, so the no-rework TCPWM->DMA route is dead.')
    return 0


if __name__ == '__main__':
    sys.exit(sweep())
