#!/usr/bin/env python3
"""
Decide whether the SCB SPI block itself works, before blaming the sensor.

Both SPI buses on this board report the same symptom: SCLK and MOSI are
driven, the chip select goes low, and MISO reads back as the pull-up level
(0xFF) for every byte. That is either a dead/miswired sensor or a SPI block
that never actually shifts anything out, and register reads cannot tell the
two apart.

LOOPBACK (SPI_CTRL bit16) connects MOSI to MISO inside the peripheral, so the
bytes written to the TX FIFO must come back out of the RX FIFO unchanged. If
they do, the clock, the frame format and the FIFO path are all healthy and the
fault is external to the MCU. If they do not, no amount of sensor probing will
ever succeed.

The chip selects are left high for the whole test: a selected sensor would
drive MISO and fight the internal loopback.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

# SCB block offsets are not the flat 0x100 stride they look like; these come
# from cyip_scb_v2.h, not from arithmetic on the base address.
SCB = {
    7: 0x40670000,
    8: 0x40680000,
    9: 0x40690000,
}
SPI_CTRL = 0x020
TX_FIFO_CTRL = 0x204
TX_FIFO_STATUS = 0x208
TX_FIFO_WR = 0x240
RX_FIFO_CTRL = 0x304
RX_FIFO_STATUS = 0x308
RX_FIFO_RD = 0x340

# the FIFO clear bit is bit16; writing 0x2 only sets the trigger level
FIFO_CLEAR = 0x00010000
LOOPBACK = 0x00010000

# observed on both SCB7 and SCB9: master, Motorola SPI, SCLK mode 3
SPI_CTRL_VALUE = 0x8000001D

PATTERN = [0xA5, 0x5A, 0x3C, 0xC3, 0x0F, 0xF0]

DEBUG = '-v' in sys.argv


def pyocd(cmds, timeout=300):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def parse(out):
    return [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def loopback_test(scb):
    base = SCB[scb]
    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt']

    # snapshot the frame format so the report shows what was actually used
    # CLEAR is a self-clearing pulse: set it and then clear it again. Leaving
    # it set keeps the FIFO held empty, so every write disappears and the test
    # reports "not shifting" no matter how healthy the block is.
    cmds += ['-c', 'read32 0x%08X' % (base + SPI_CTRL),
             '-c', 'write32 0x%08X 0x%08X' % (base + TX_FIFO_CTRL, FIFO_CLEAR),
             '-c', 'write32 0x%08X 0x%08X' % (base + TX_FIFO_CTRL, 0),
             '-c', 'write32 0x%08X 0x%08X' % (base + RX_FIFO_CTRL, FIFO_CLEAR),
             '-c', 'write32 0x%08X 0x%08X' % (base + RX_FIFO_CTRL, 0)]

    # SPI_CTRL is read first in this same command list, so the loopback value
    # is patched in by hand rather than relying on a read-modify-write command
    # pyocd does not have.
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (base + SPI_CTRL,
                                             SPI_CTRL_VALUE | LOOPBACK)]

    for b in PATTERN:
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (base + TX_FIFO_WR, b)]

    # each SWD access costs about a quarter millisecond at 200 kHz, so the
    # peripheral needs a few of them before the RX FIFO has anything in it
    for _ in range(200):
        cmds += ['-c', 'read32 0x%08X' % (base + RX_FIFO_STATUS)]

    cmds += ['-c', 'read32 0x%08X' % (base + RX_FIFO_STATUS),
             '-c', 'read32 0x%08X' % (base + TX_FIFO_STATUS)]

    for _ in PATTERN:
        cmds += ['-c', 'read32 0x%08X' % (base + RX_FIFO_RD)]

    out = pyocd(cmds)
    if DEBUG:
        sys.stderr.write(out)
    v = parse(out)
    if len(v) < 200 + 3 + len(PATTERN):
        return None
    v = v[200:]
    return {
        'spi_ctrl': v[0],
        'rx_status': v[1],
        'tx_status': v[2],
        'bytes': [x & 0xFF for x in v[3:3 + len(PATTERN)]],
    }


def main() -> int:
    print('pattern = %s\n' % ['%02X' % b for b in PATTERN])
    for scb in (9, 7):
        r = loopback_test(scb)
        print('=== SCB%d ===' % scb)
        if r is None:
            print('  read failed\n')
            continue
        print('  SPI_CTRL       = 0x%08X' % r['spi_ctrl'])
        print('  RX_FIFO_STATUS = 0x%08X' % r['rx_status'])
        print('  TX_FIFO_STATUS = 0x%08X' % r['tx_status'])
        print('  read back      = %s' % ['%02X' % b for b in r['bytes']])
        if r['bytes'] == PATTERN:
            print('  LOOPBACK OK    = the SPI block shifts bytes correctly\n')
        else:
            print('  LOOPBACK FAILED = the block is not shifting; a sensor '
                  'probe cannot succeed until this works\n')
    return 0


if __name__ == '__main__':
    sys.exit(main())
