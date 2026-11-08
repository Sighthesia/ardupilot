#!/usr/bin/env python3
"""
Why does TCPWM0 counter 6 refuse to count?

The probe's own self-test (COUNT_SEL = 1, LEVEL mode) left the counter at 0,
so the counter has no clock. This reads the clock-tree state for
PCLK_TCPWM0_CLOCKS6 and the counter's registers, without writing anything, so
a running firmware is not disturbed.

What to look for:
  - PERI_GRP_DP_CTL for the divider: is the 8-bit divider 3 enabled?
  - PERI_PCLK_CTL for clocks[6]: does it point at the divider we assigned?
  - the counter CTRL: is ENABLED set at all?
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

# PERI clock control (from xmc7100_config.h / cyt4bb7cee.h)
# PERI_PCLK is 16 groups of 0x2000. Within a group CLOCK_CTL[] sits at
# +0xC00 and DIV_8_CTL[] at +0x1000 (ip/cyip_peri_pclk_v4.h).
PERI_PCLK_BASE = 0x40040000
GROUP_STRIDE = 0x2000
CLOCK_CTL_OFS = 0x0C00
DIV8_CTL_OFS = 0x1000

# The en_clk_dst_t value encodes the group in bits 8..11 and the index in
# bits 0..7: PCLK_TCPWM0_CLOCKS6 = 0x012C -> group 1, index 44; the tick's
# PCLK_TCPWM0_CLOCKS512 = 0x0171 -> group 1, index 113.
CLOCKS6_GROUP, CLOCKS6_IDX = (0x012C >> 8) & 0xF, 0x012C & 0xFF
CLOCKS512_GROUP, CLOCKS512_IDX = (0x0171 >> 8) & 0xF, 0x0171 & 0xFF

PERI_PCLK_CTL6 = (PERI_PCLK_BASE + CLOCKS6_GROUP * GROUP_STRIDE
                  + CLOCK_CTL_OFS + 0x04 * CLOCKS6_IDX)
PERI_PCLK_CTL512 = (PERI_PCLK_BASE + CLOCKS512_GROUP * GROUP_STRIDE
                    + CLOCK_CTL_OFS + 0x04 * CLOCKS512_IDX)
PERI_PCLK_DIV8_3 = (PERI_PCLK_BASE + CLOCKS6_GROUP * GROUP_STRIDE
                    + DIV8_CTL_OFS + 0x04 * 3)
PERI_PCLK_DIV8_0 = (PERI_PCLK_BASE + CLOCKS6_GROUP * GROUP_STRIDE
                    + DIV8_CTL_OFS + 0x04 * 0)

TCPWM0 = 0x40580000
CNT6 = TCPWM0 + 6 * 0x80
CNT6_CTRL = CNT6 + 0x00
CNT6_COUNTER = CNT6 + 0x08
CNT6_PERIOD = CNT6 + 0x20
CNT6_TR_IN_SEL0 = CNT6 + 0x44
CNT6_TR_IN_EDGE_SEL = CNT6 + 0x4C

# The tick counter that the HAL proves works, for comparison.
CNT512 = TCPWM0 + 512 * 0x80
CNT512_CTRL = CNT512 + 0x00
CNT512_COUNTER = CNT512 + 0x08

REGS = [
    ('CLOCK_CTL clocks6    ', PERI_PCLK_CTL6),
    ('CLOCK_CTL clocks512  ', PERI_PCLK_CTL512),
    ('PERI_DIV8_CTL[3]    ', PERI_PCLK_DIV8_3),
    ('PERI_DIV8_CTL[0]    ', PERI_PCLK_DIV8_0),
    ('CNT6_CTRL           ', CNT6_CTRL),
    ('CNT6_COUNTER        ', CNT6_COUNTER),
    ('CNT6_PERIOD         ', CNT6_PERIOD),
    ('CNT6_TR_IN_SEL0     ', CNT6_TR_IN_SEL0),
    ('CNT6_TR_IN_EDGE_SEL ', CNT6_TR_IN_EDGE_SEL),
    ('CNT512_CTRL (good)  ', CNT512_CTRL),
    ('CNT512_COUNTER(good)', CNT512_COUNTER),
]


def read(addrs):
    cmds = ['-c', 'core 1']
    for a in addrs:
        cmds += ['-c', 'read32 0x%08x' % a]
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds
    out = subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def main() -> int:
    vals = read([r for _, r in REGS])
    if len(vals) < len(REGS):
        print('short read: %r' % vals)
        return 1
    for (name, _), v in zip(REGS, vals):
        print('%s = 0x%08x' % (name, v))

    print()
    pclk = vals[0]
    pclk512 = vals[1]
    div8_3 = vals[2]
    div8_0 = vals[3]
    ctrl6 = vals[4]
    print('clocks6   divider sel = %d  type = %d' % (pclk & 0xFF, (pclk >> 8) & 0x03))
    print('clocks512 divider sel = %d  type = %d' % (pclk512 & 0xFF, (pclk512 >> 8) & 0x03))
    print('div8_ctl[3] (ours)       = 0x%08x' % div8_3)
    print('div8_ctl[0] (tick)       = 0x%08x' % div8_0)
    print('counter 6 ENABLED        = %d' % (ctrl6 >> 31))
    if ctrl6 >> 31 == 0:
        print('=> counter 6 is not even enabled: the probe wrote CTRL but')
        print('   something cleared it, or the write did not land.')
    elif vals[5] == 0 and vals[10] != 0:
        print('=> counter 6 is enabled but frozen while counter 512 runs,')
        print('   so clocks[6] has no working divider behind it.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
