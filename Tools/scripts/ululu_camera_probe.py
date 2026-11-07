#!/usr/bin/env python3
"""
Read back the MT9V034Capture probe report over SWD.

The report is filled by Infineon::MT9V034Capture::run_probe(), which the HAL
calls before the scheduler starts, so it is available even when setup() parks.
Field offsets follow the Report struct in MT9V034Capture.h.
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
BINARY = 'build/UluluDriveDayun/bin/arducopter'

FIELDS = [
    'magic', 'status', 'pclk_count', 'dw0_trigger_seen', 'dma_moved',
    'port18_sample', 'vsy_level', 'tcpwm_ctrl', 'tcpwm_period',
    'dw0_ctrl', 'hsiom_prt6', 'gpio_prt18_cfg',
    'count_sel_hits', 'p65_sel_before', 'selftest_sw_count',
]

STATUS = {
    0: 'DISABLED',
    1: 'ROUTE_UNVERIFIED',
    2: 'CONTROL_UNVERIFIED',
    3: 'FRAME_UNVERIFIED',
    4: 'READY',
}


def nm():
    out = subprocess.run(['arm-none-eabi-nm', '-C', BINARY],
                         capture_output=True, text=True, timeout=180).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == 'Infineon::MT9V034Capture::_report':
            return int(parts[0], 16)
    raise SystemExit('report symbol not found')


def read_words(addrs):
    cmds = []
    for a in addrs:
        cmds += ['-c', 'read32 0x%08x' % a]
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds
    out = subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def main() -> int:
    base = nm()
    print('report @ 0x%08x' % base)
    words = read_words([base + 4 * i for i in range(len(FIELDS))])
    if len(words) < len(FIELDS):
        print('short read: %r' % words)
        return 1
    for name, value in zip(FIELDS, words):
        extra = ''
        if name == 'status':
            extra = '  (%s)' % STATUS.get(value, '?')
        print('  %-18s 0x%08x %10u%s' % (name, value, value, extra))

    magic = words[0]
    if magic != 0x4D543956:
        print('\nreport magic mismatch: run_probe() did not complete')
        return 1

    pclk = words[2]
    hits = words[12]
    selftest = words[14]
    print('counter self-check (input tied to logic 1): %u' % selftest)
    if selftest == 0:
        print('WARNING: the counter did not advance even with a constant-1 input;')
        print('         the P6.5 sweep below is a broken measurement, not evidence.')
    print('\nPCLK edges counted in the probe window: %u' % pclk)
    print('COUNT_SEL encodings that followed a CPU-driven P6.5: 0x%08x' % hits)
    if hits:
        sel = [n for n in range(32) if hits & (1 << n)]
        print('  working COUNT_SEL values: %s' % sel)
        print('=> P6.5 does reach a TCPWM0 count input; the TCPWM->DMA route is viable.')
    else:
        print('=> No COUNT_SEL followed P6.5 with the firmware live.')
        print('   P6.5 cannot clock TCPWM0 on this part.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
