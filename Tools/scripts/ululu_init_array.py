#!/usr/bin/env python3
"""
Dump .init_array entries at runtime and resolve what they point at.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
START = 0x280047FC
END = 0x28004858


def pyocd(cmds):
    return subprocess.run(
        ['pyocd', 'commander', '-u', PROBE, '-t', TARGET] + cmds,
        capture_output=True, text=True, timeout=280).stdout


def words(out):
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


n = (END - START) // 4
cmds = ['-c', 'core 1']
for i in range(n):
    cmds += ['-c', 'read32 0x%08X' % (START + 4 * i)]
vals = words(pyocd(cmds))

print('.init_array @0x%08X, %d entries:' % (START, n))
bad = 0
for i, v in enumerate(vals):
    ok = 0x10000000 <= v < 0x10190000
    if not ok:
        bad += 1
    print('  [%2d] 0x%08X %s' % (i, v, '' if ok else '<-- not code'))

print()
if bad:
    print('%d/%d entries are not valid code addresses' % (bad, n))
sys.exit(0)
