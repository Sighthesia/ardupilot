#!/usr/bin/env python3
"""
Dump g_fault_frame after a HardFault so the crash can be decoded over SWD.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
FRAME = 0x2800D65C
NAMES = ['R0', 'R1', 'R2', 'R3', 'R12', 'LR', 'PC', 'xPSR']
SCB = 0xE000ED00


def pyocd(cmds):
    return subprocess.run(
        ['pyocd', 'commander', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=280).stdout


def words(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


cmds = ['-c', 'core 1', '-c', 'halt']
for i in range(8):
    cmds += ['-c', 'read32 0x%08X' % (FRAME + 4 * i)]
cmds += ['-c', 'read32 0x%08X' % (SCB + 0x28)]   # CFSR
cmds += ['-c', 'read32 0x%08X' % (SCB + 0x2C)]   # HFSR
cmds += ['-c', 'read32 0x%08X' % (SCB + 0x34)]   # MMFAR
cmds += ['-c', 'read32 0x%08X' % (SCB + 0x38)]   # BFAR
cmds += ['-c', 'reg pc']
out = pyocd(cmds)

vals = words(out)
print('captured fault frame:')
for name, v in zip(NAMES, vals[:8]):
    print('  %-4s 0x%08X' % (name, v))

print('\nCFSR  0x%08X' % vals[8])
print('HFSR  0x%08X' % vals[9])
print('MMFAR 0x%08X' % vals[10])
print('BFAR  0x%08X' % vals[11])

m = re.search(r'pc = (0x[0-9a-fA-F]+)', out)
print('\ncurrent PC = %s' % (m.group(1) if m else '?'))

sys.exit(0)
