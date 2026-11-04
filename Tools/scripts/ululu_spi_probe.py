#!/usr/bin/env python3
"""
Read the BMI088 accel CHIPID by driving SCB9 over SWD.

This bypasses the ArduPilot driver entirely: assert the chip select, push the
read command and a dummy byte into the TX FIFO, read the bytes back out of the
RX FIFO, and release the chip select. If the value is 0x1E the hardware path
works and the bug is in the driver.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys
import time

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

SCB9 = 0x40690000
TX_FIFO_WR = SCB9 + 0x240
RX_FIFO_RD = SCB9 + 0x340
RX_FIFO_STATUS = SCB9 + 0x308   # RX_FIFO_STATUS
TX_FIFO_STATUS = SCB9 + 0x208   # TX_FIFO_STATUS
SPI_STATUS = SCB9 + 0x24

PRT20 = 0x40310A00
CS_ACC = 2      # P20.2
CS_GYRO = 1     # P20.1


def pyocd(cmds, timeout=280):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def read32(addr):
    out = pyocd(['--connect', 'attach', '-c', 'core 1',
                 '-c', 'read32 0x%08X' % addr])
    m = re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)
    return int(m[0], 16) if m else None


def do_transfer(reg, is_accel):
    """assert CS, clock out reg|0x80 then a dummy byte, read 2 bytes back"""
    cs = CS_ACC if is_accel else CS_GYRO

    cmds = ['-c', 'core 1', '-c', 'halt']
    # clear both FIFOs first
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (SCB9 + 0x204, 0x00000002)]  # TX FIFO clear
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (SCB9 + 0x304, 0x00000002)]  # RX FIFO clear
    # assert chip select
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (PRT20 + 0x04, 1 << cs)]     # OUT_CLR
    # push command + dummy
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, (reg | 0x80))]
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, 0x00)]
    cmds += ['-c', 'read32 0x%08X' % SPI_STATUS]
    cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS]
    pyocd(cmds)
    time.sleep(0.15)

    # release chip select, then read the RX FIFO
    cmds2 = ['-c', 'core 1', '-c', 'halt']
    cmds2 += ['-c', 'write32 0x%08X 0x%08X' % (PRT20 + 0x08, 1 << cs)]     # OUT_SET
    cmds2 += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS]
    cmds2 += ['-c', 'read32 0x%08X' % (RX_FIFO_RD)]
    cmds2 += ['-c', 'read32 0x%08X' % (RX_FIFO_RD)]
    out = pyocd(cmds2)
    return out


def main() -> int:
    print('SCB9 CTRL      = 0x%08X' % read32(SCB9))
    print('SCB9 SPI_CTRL  = 0x%08X' % read32(SCB9 + 0x20))
    print('PRT20 OUT      = 0x%08X' % read32(PRT20))
    print()

    for label, reg, accel in (('accel CHIPID', 0x00, True),
                              ('gyro CHIPID', 0x00, False)):
        out = do_transfer(reg, accel)
        print('--- %s ---' % label)
        print(out.strip())
        print()

    return 0


if __name__ == '__main__':
    sys.exit(main())
