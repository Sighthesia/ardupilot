#!/usr/bin/env python3
"""
Control experiment for the P6.5 sweep.

Before concluding that P6.5 cannot clock TCPWM0 counter 6, prove the counter
itself runs. COUNT_SEL = 1 ties the count input to logic 1, and edge mode
"level" (3) makes the counter advance on every TCPWM clock while that input
is high. If the counter does not move even then, the counter or its clock is
misconfigured and the earlier sweep proved nothing.

Read/write only; nothing is flashed.
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

CNT6 = 0x40580000 + 6 * 0x80
CNT6_CTRL = CNT6 + 0x00
CNT6_COUNTER = CNT6 + 0x08
CNT6_PERIOD = CNT6 + 0x20
CNT6_TR_IN_SEL0 = CNT6 + 0x44
CNT6_TR_IN_EDGE_SEL = CNT6 + 0x4C
CNT6_TR_OUT_SEL = CNT6 + 0x54

CTRL_ENABLED = 0x80000000
CTRL_ENABLED_COMPARE = 0x80000000   # ENABLED | MODE=compare | up | continuous

# Also prove counter 1 (the HAL DelayTimer) counts, as a second control.
CNT1 = 0x40580000 + 1 * 0x80
CNT1_CTRL = CNT1 + 0x00
CNT1_COUNTER = CNT1 + 0x08
CNT1_PERIOD = CNT1 + 0x20
CNT1_TR_IN_SEL0 = CNT1 + 0x44
CNT1_TR_IN_EDGE_SEL = CNT1 + 0x4C


def pyocd(cmds, timeout=280):
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds
    return subprocess.run(argv, capture_output=True, text=True, timeout=timeout).stdout


def parse(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def test_counter(name, ctrl, counter, period, sel0, edge_sel):
    cmds = ['-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (ctrl, 0x00000000),
            '-c', 'write32 0x%08X 0x%08X' % (period, 0xFFFF),
            # COUNT_SEL=1 -> logic 1, COUNT_EDGE=level(3)
            '-c', 'write32 0x%08X 0x%08X' % (sel0, 0x00000100),
            '-c', 'write32 0x%08X 0x%08X' % (edge_sel, 0x00000030),
            '-c', 'write32 0x%08X 0x%08X' % (counter, 0),
            '-c', 'write32 0x%08X 0x%08X' % (ctrl, CTRL_ENABLED)]
    # burn time with SWD reads so the counter can advance
    for _ in range(400):
        cmds += ['-c', 'read32 0x%08X' % counter]
    cmds += ['-c', 'read32 0x%08X' % counter,
             '-c', 'read32 0x%08X' % ctrl]
    out = pyocd(cmds)
    v = parse(out)
    final = v[-2]
    ctrlval = v[-1]
    print('%s: counter=%d  ctrl=0x%08X  %s' %
          (name, final, ctrlval, 'COUNTS' if final else 'does NOT count'))
    return final != 0


def main() -> int:
    ok6 = test_counter('counter 6 (camera PCLK target)', CNT6_CTRL, CNT6_COUNTER,
                       CNT6_PERIOD, CNT6_TR_IN_SEL0, CNT6_TR_IN_EDGE_SEL)
    ok1 = test_counter('counter 1 (HAL DelayTimer, known good)',
                       CNT1_CTRL, CNT1_COUNTER, CNT1_PERIOD,
                       CNT1_TR_IN_SEL0, CNT1_TR_IN_EDGE_SEL)
    print()
    if ok6 and ok1:
        print('=> Both counters run. The P6.5 sweep result is meaningful:')
        print('   P6.5 genuinely does not reach any TCPWM count input.')
    elif ok1 and not ok6:
        print('=> Counter 1 runs but counter 6 does not: counter 6 is the problem,')
        print('   not P6.5. Its peripheral clock divider is likely not assigned.')
    elif not ok1:
        print('=> Even counter 1 does not count with a level-1 input. The test')
        print('   method is wrong (edge mode / halted-core effect), not the pin.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
