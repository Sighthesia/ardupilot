#!/usr/bin/env python3
"""
Find where the PERI clock assignment for TCPWM0 clocks[6] actually lands.

The previous attempt assumed CLOCK_CTL[] sits at group_base + 0xC00 and read
index 44 for PCLK_TCPWM0_CLOCKS6, but the counter still does not count. The
tick counter 512, which demonstrably runs, showed a zero there, so the offset
or the index decoding is wrong.

This scans the whole PERI_PCLK block and reports every non-zero CLOCK_CTL and
DIV_8_CTL word, so the real layout can be read off the hardware instead of
guessed. Read-only.
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

PERI_PCLK_BASE = 0x40040000
GROUP_STRIDE = 0x2000
CLOCK_CTL_OFS = 0x0C00
DIV8_CTL_OFS = 0x1000


def read_many(addrs, chunk=64):
    out_all = []
    for i in range(0, len(addrs), chunk):
        part = addrs[i:i + chunk]
        cmds = ['-c', 'core 1']
        for a in part:
            cmds += ['-c', 'read32 0x%08x' % a]
        argv = ['pyocd', 'commander', '--connect', 'attach',
                '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds
        out = subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout
        out_all += [int(x, 16) for x in
                    re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]
    return out_all


def scan(label, base, count=128):
    addrs = [base + 4 * i for i in range(count)]
    vals = read_many(addrs)
    print('%s  (%d words from 0x%08x)' % (label, count, base))
    hits = [(i, v) for i, v in enumerate(vals) if v]
    if not hits:
        print('   all zero')
    for i, v in hits[:24]:
        print('   [%3d] 0x%08x = 0x%08x' % (i, base + 4 * i, v))
    return hits


def main() -> int:
    # The tick runs from PCLK_TCPWM0_CLOCKS512 with divider 0 set to 99, so
    # 0x00006301 must appear somewhere. Find it rather than assume an offset.
    target = 0x00006301
    for grp in range(4):
        gbase = PERI_PCLK_BASE + grp * GROUP_STRIDE
        for label, ofs, n in (('CLOCK_CTL', CLOCK_CTL_OFS, 128),
                              ('DIV_8_CTL', DIV8_CTL_OFS, 128)):
            base = gbase + ofs
            vals = read_many([base + 4 * i for i in range(n)])
            for i, v in enumerate(vals):
                if v == target:
                    print('0x%08x found at group %d %s[%d] (0x%08x)'
                          % (target, grp, label, i, base + 4 * i))
    print('scan done')
    return 0


if __name__ == '__main__':
    sys.exit(main())
