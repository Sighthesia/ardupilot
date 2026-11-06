#!/usr/bin/env python3
"""
Read the BMI088 accel CHIPID with the HSIOM matrix forced to the SPI function.

The running firmware leaves HSIOM PRT15 at 0x00121213, i.e. P15.0 is SCB9 SPI
MISO (sel 19) but P15.1 and P15.2 are SCB9 I2C SDA/SCL (sel 18). MOSI and SCLK
are therefore not connected to the SPI block at all, which is why every
transfer returned zeros.

This script writes the SPI function (sel 19) onto all three pins, rebuilds
SCB_CTRL and performs a CHIPID read. A value of 0x1E means the hardware path
works and only the pin configuration is left to fix.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

SCB9 = 0x40690000
SCB_CTRL = SCB9 + 0x000
TX_FIFO_CTRL = SCB9 + 0x204
# the FIFO clear bit is bit16; writing 0x2 only sets the trigger level
FIFO_CLEAR = 0x00010000
RX_FIFO_CTRL = SCB9 + 0x304
RX_FIFO_STATUS = SCB9 + 0x308
TX_FIFO_WR = SCB9 + 0x240
RX_FIFO_RD = SCB9 + 0x340

HSIOM_PRT15 = 0x403000F0
HSIOM_SPI_ALL = 0x00131313

PRT20 = 0x40310A00
PRT20_OUT_CLR = PRT20 + 0x04
PRT20_OUT_SET = PRT20 + 0x08

CTRL_SPI_OVS8 = 0x81000007
CS_ACC = 2
CS_GYRO = 1


def pyocd(cmds, timeout=270):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def read_vals(addrs):
    cmds = ['--connect', 'attach', '-c', 'core 1']
    for a in addrs:
        cmds += ['-c', 'read32 0x%08X' % a]
    out = pyocd(cmds)
    return [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def read_chipid(cs):
    # force the SPI alternate function onto MOSI/MISO/SCLK and rebuild CTRL
    pyocd(['-c', 'core 1', '-c', 'halt',
           '-c', 'write32 0x%08X 0x%08X' % (HSIOM_PRT15, HSIOM_SPI_ALL),
           '-c', 'write32 0x%08X 0x%08X' % (SCB_CTRL, CTRL_SPI_OVS8)])
    # clear both FIFOs and assert the chip select
    pyocd(['-c', 'core 1', '-c', 'halt',
           '-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_CTRL, FIFO_CLEAR),
           '-c', 'write32 0x%08X 0x%08X' % (RX_FIFO_CTRL, FIFO_CLEAR),
           '-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_CLR, 1 << cs)])
    # register 0x00 read is 0x80, followed by one dummy byte
    pyocd(['-c', 'core 1', '-c', 'halt',
           '-c', 'write32 0x%08X 0x00000080' % TX_FIFO_WR,
           '-c', 'write32 0x%08X 0x00000000' % TX_FIFO_WR])
    # release the chip select, then drain the RX FIFO
    out = pyocd(['-c', 'core 1', '-c', 'halt',
                 '-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_SET, 1 << cs),
                 '-c', 'read32 0x%08X' % RX_FIFO_STATUS,
                 '-c', 'read32 0x%08X' % RX_FIFO_RD,
                 '-c', 'read32 0x%08X' % RX_FIFO_RD])
    vals = [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]
    return vals


def main() -> int:
    print('HSIOM PRT15 before = 0x%08X' % read_vals([HSIOM_PRT15])[0])
    print('SCB9 CTRL before   = 0x%08X' % read_vals([SCB_CTRL])[0])
    print()

    for label, cs in (('accel', CS_ACC), ('gyro', CS_GYRO)):
        vals = read_chipid(cs)
        if len(vals) < 3:
            print('%-6s read failed' % label)
            continue
        status, b0, b1 = vals[0], vals[1], vals[2]
        print('%-6s RX_FIFO_STATUS=0x%08X  bytes=0x%02X,0x%02X'
              % (label, status, b0 & 0xFF, b1 & 0xFF))

    print()
    print('HSIOM PRT15 after  = 0x%08X' % read_vals([HSIOM_PRT15])[0])
    print('expect accel 0x1E, gyro 0x0F')
    return 0


if __name__ == '__main__':
    sys.exit(main())
