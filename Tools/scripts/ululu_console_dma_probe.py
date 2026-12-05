#!/usr/bin/env python3
"""
Dump the console UART and its TX DMA channel state over SWD.

The main task was found blocked inside GCS::send_textv with the console mutex
held, which means writes are queuing behind a TX DMA transfer that never
completes. This prints the SCB0 UART status plus the DW1 channel registers so
the stall can be attributed: channel still enabled, descriptor exhausted, or
the SCB FIFO not draining.

Read only, the core keeps running.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

SCB0 = 0x40600000
DW1 = 0x40290000

SCB0_REGS = [
    (0x00, 'CTRL'),
    (0x04, 'STATUS'),
    (0x0C, 'INTR_RX'),
    (0x14, 'INTR_TX'),
    (0x208, 'UART_RX_FIFO_STATUS'),
    (0x308, 'UART_TX_FIFO_STATUS'),
    (0x240, 'UART_TX_FIFO_WR'),
    (0x340, 'UART_RX_FIFO_RD'),
    (0x3C, 'UART_FLOW_CTL'),
]

# DW_Type puts the channel array at offset 0x8000 and each DW_CH_STRUCT_Type
# is 0x40 bytes, so channel n starts at 0x8000 + 0x40*n. Computed from the
# real header rather than guessed: 16 * 0x40 + 0x8000 = 0x8400.
DW_CH_BASE = 0x8000
DW_CH_STRIDE = 0x40

CH_REGS = [
    (0x00, 'CH_CTL'),
    (0x04, 'CH_IDX'),
    (0x08, 'CH_CFG'),
    (0x0C, 'CH_SRC'),
    (0x10, 'CH_DST'),
    (0x14, 'CH_SIZE'),
    (0x18, 'CH_STATUS'),
    (0x20, 'INTR'),
    (0x24, 'INTR_SET'),
    (0x28, 'INTR_MASK'),
    (0x2C, 'INTR_MASKED'),
]


def pyocd(cmds):
    return subprocess.run(
        ['pyocd', 'commander', '--connect', 'attach', '-u', PROBE,
         '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=280).stdout


def read_words(addrs):
    cmds = []
    for a in addrs:
        cmds += ['-c', 'read32 0x%08x' % a]
    out = pyocd(cmds)
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def dump(base, regs, title):
    vals = read_words([base + off for off, _ in regs])
    print(title)
    for (off, name), v in zip(regs, vals):
        print('  +0x%03x %-22s 0x%08x' % (off, name, v))
    return dict(zip((n for _, n in regs), vals))


def main() -> int:
    dump(SCB0, SCB0_REGS, 'SCB0 (console UART)')

    # the console channels are DW1 channel 17 (RX) and 16 (TX), see hwdef
    for ch in (16, 17):
        base = DW1 + DW_CH_BASE + DW_CH_STRIDE * ch
        vals = dump(base, CH_REGS, '\nDW1 channel %d (console %s)' % (ch, 'TX' if ch == 16 else 'RX'))
        print('  enabled=%d x_idx=%d y_idx=%d pending=0x%08x' % (
            (vals['CH_CTL'] >> 31) & 1, vals['CH_IDX'] & 0xFF,
            (vals['CH_IDX'] >> 16) & 0xFF, vals['INTR_MASKED']))
    return 0


if __name__ == '__main__':
    sys.exit(main())
