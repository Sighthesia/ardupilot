#!/usr/bin/env python3
"""
Read the CPUSS system-interrupt configuration for the stuck UART DMA IRQ.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

CPUSS = 0x40200000
CM7_0_SYSTEM_INT_CTL = CPUSS + 0xA000   # CM7_0_SYSTEM_INT_CTL[1023]
CM7_0_INT_STATUS = CPUSS + 0x100        # CM7_0_INT_STATUS[16]
CM7_0_INT_CTL = CPUSS + 0x000           # CM7_0_INT_CTL[16]

SYSINTS = [
    ('uart3 rx dw1.23', 316),
    ('uart1 rx dw1.27', 320),
    ('uart0 rx dw1.17', 310),
    ('tick tcpwm512', 426),
]


def pyocd(cmds):
    return subprocess.run(
        ['pyocd', 'commander', '-u', PROBE, '-t', TARGET] + cmds,
        capture_output=True, text=True, timeout=280).stdout


def words(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


cmds = ['-c', 'core 1']
for _, i in SYSINTS:
    cmds += ['-c', 'read32 0x%08X' % (CM7_0_SYSTEM_INT_CTL + 4 * i)]
cmds += ['-c', 'read32 0x%08X' % CPUSS]                       # CM7_0_STATUS
for irq in range(8):
    cmds += ['-c', 'read32 0x%08X' % (CM7_0_INT_CTL + 4 * irq)]
vals = words(pyocd(cmds))

i = 0
for name, sysint in SYSINTS:
    v = vals[i]
    i += 1
    print('%-18s sys#%-4d CTL=0x%08X  cpuIRQ=%d enabled=%d'
          % (name, sysint, v, v & 7, (v >> 31) & 1))

print()
print('CM7_0_STATUS = 0x%08X' % vals[i])
i += 1
print('CM7_0_INT_CTL[0..7]:')
for irq in range(8):
    print('   IRQ %d = 0x%08X' % (irq, vals[i + irq]))

sys.exit(0)
