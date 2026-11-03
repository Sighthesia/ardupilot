#!/usr/bin/env python3
"""
Diagnose the UluluDriveDayun boot hang over SWD.

Reads the CM7_0 peripheral-interrupt routing, the Cy_SystemIrqUserTable
entries for the UART DMA channels, and the core state. Read only.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time

PROBE_UID = '134244834153'
TARGET = 'cyt4bb7cee'

CPUSS_INT_STATUS = 0x40200100
SYSIRQ_TABLE = 0x28005D80
DEFAULT_HANDLER = 0x10142531

UART_DMA = [
    ('uart0 rx dw1.17', 310),
    ('uart0 tx dw1.16', 309),
    ('uart1 rx dw1.27', 320),
    ('uart1 tx dw1.26', 319),
    ('uart2 rx dw1.25', 318),
    ('uart2 tx dw1.24', 317),
    ('uart3 rx dw1.23', 316),
    ('uart3 tx dw1.22', 315),
]


def pyocd(cmds: list[str], timeout: int = 280) -> str:
    return subprocess.run(
        ['pyocd', 'commander', '-u', PROBE_UID, '-t', TARGET] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def words(out: str) -> list[int]:
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--reset', action='store_true',
                    help='reset the target first')
    args = ap.parse_args()

    if args.reset:
        pyocd(['-c', 'core 1', '-c', 'reset', '-c', 'go'])
        time.sleep(4)

    out = pyocd(['-c', 'core 1', '-c', 'halt', '-c', 'reg pc'])
    m = re.search(r'pc = (0x[0-9a-fA-F]+)', out)
    print('PC = %s' % (m.group(1) if m else '?'))

    cmds = ['-c', 'core 1']
    for irq in range(8):
        cmds += ['-c', 'read32 0x%08X' % (CPUSS_INT_STATUS + 4 * irq)]
    cmds += ['-c', 'read32 0xE000E200', '-c', 'read32 0xE000E100']
    vals = words(pyocd(cmds))

    print('\nperipheral interrupt routing:')
    for irq in range(min(8, len(vals))):
        iv = vals[irq]
        print('  IRQ %d: valid=%d sys#%d'
              % (irq, (iv >> 31) & 1, iv & 0x3FF))

    print('\nNVIC pending = 0x%08X  enabled = 0x%08X'
          % (vals[8], vals[9]))

    print('\nUART DMA system-interrupt handlers:')
    cmds = ['-c', 'core 1']
    for _, i in UART_DMA:
        cmds += ['-c', 'read32 0x%08X' % (SYSIRQ_TABLE + 4 * i)]
    tbl = words(pyocd(cmds))
    unregistered = []
    for (name, i), v in zip(UART_DMA, tbl):
        tag = ''
        if v == DEFAULT_HANDLER:
            tag = '  <-- DEFAULT, never registered'
            unregistered.append((name, i))
        print('  %-18s sys#%-4d 0x%08X%s' % (name, i, v, tag))

    print()
    if unregistered:
        print('%d UART DMA interrupt(s) have no handler. If one of their'
              % len(unregistered))
        print('channels is enabled, the CPU enters Cy_DefaultUserHandler')
        print('(an infinite loop) the moment that channel completes.')
        for name, i in unregistered:
            print('  - %s (sys#%d)' % (name, i))
    return 0


if __name__ == '__main__':
    sys.exit(main())
