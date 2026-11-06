#!/usr/bin/env python3
"""
Exercise the SCB9 SPI path by driving the registers over SWD.

The ArduPilot driver is bypassed completely: rebuild SCB_CTRL, assert the chip
select, push bytes into the TX FIFO, then read the RX FIFO back. If the BMI088
answers with its CHIPID (0x1E) the hardware path works and the fault is in the
driver; if the RX FIFO stays empty the block is not shifting on the bus.

Two things this probe deliberately does that earlier attempts got wrong:

  * the FIFO status registers are at 0x208 (TX) and 0x308 (RX); 0x2C and 0x30
    are SPI_RX_CTRL and reserved space, so reading them proves nothing
  * SCB_CTRL has to be rewritten before the transfer, because the running
    firmware leaves MODE and OVS cleared (0x80000000 instead of 0x81000007)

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
SCB_STATUS = SCB9 + 0x004
SPI_CTRL = SCB9 + 0x020
SPI_STATUS = SCB9 + 0x024
TX_CTRL = SCB9 + 0x200
TX_FIFO_CTRL = SCB9 + 0x204
# the FIFO clear bit is bit16; writing 0x2 only sets the trigger level
FIFO_CLEAR = 0x00010000
TX_FIFO_STATUS = SCB9 + 0x208
TX_FIFO_WR = SCB9 + 0x240
RX_CTRL = SCB9 + 0x300
RX_FIFO_CTRL = SCB9 + 0x304
RX_FIFO_STATUS = SCB9 + 0x308
RX_FIFO_RD = SCB9 + 0x340

PRT20 = 0x40310A00
PRT20_OUT_CLR = PRT20 + 0x04
PRT20_OUT_SET = PRT20 + 0x08
PRT20_IN = PRT20 + 0x10

CS_ACC = 2      # P20.2
CS_GYRO = 1     # P20.1

# ENABLED | MODE=SPI(1)<<24 | OVS=7  -> the value Cy_SCB_SPI_Init produces
CTRL_SPI_OVS8 = 0x81000007

RX_FIFO_STATUS_RX_NOT_EMPTY = 1 << 0
RX_FIFO_STATUS_RX_OVERFLOW = 1 << 2


def pyocd(cmds, timeout=280):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def read_many(addrs):
    """read a list of addresses in one attach, returning the raw output"""
    cmds = ['--connect', 'attach', '-c', 'core 1']
    for a in addrs:
        cmds += ['-c', 'read32 0x%08X' % a]
    out = pyocd(cmds)
    vals = [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]
    return vals


def reg_dump(label):
    vals = read_many([SCB_CTRL, SPI_CTRL, SPI_STATUS,
                      TX_FIFO_STATUS, RX_FIFO_STATUS])
    if len(vals) != 5:
        print('%-22s <read failed>' % label)
        return None
    print('%-22s CTRL=%08X SPI_CTRL=%08X SPI_STATUS=%08X '
          'TXF=%08X RXF=%08X' % (label, *vals))
    return vals


def probe(reg, cs, label):
    print('\n=== %s (reg 0x%02X, CS P20.%d) ===' % (label, reg, cs))

    # rebuild the SCB: MODE and OVS are cleared by the running firmware, and a
    # block without a serializer silently eats whatever is written to the TX
    # FIFO without emitting any SCLK
    pyocd(['-c', 'core 1', '-c', 'halt',
           '-c', 'write32 0x%08X 0x%08X' % (SCB_CTRL, CTRL_SPI_OVS8)])
    reg_dump('after CTRL rebuild')

    # clear both FIFOs, then assert the chip select
    pyocd(['-c', 'core 1', '-c', 'halt',
           '-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_CTRL, FIFO_CLEAR),
           '-c', 'write32 0x%08X 0x%08X' % (RX_FIFO_CTRL, FIFO_CLEAR),
           '-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_CLR, 1 << cs)])

    # BMI088 needs a dummy byte after the address, then the payload follows
    pyocd(['-c', 'core 1', '-c', 'halt',
           '-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, (reg | 0x80)),
           '-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, 0x00)])

    reg_dump('after TX push')

    vals = read_many([RX_FIFO_STATUS])
    count = (vals[0] >> 24) & 0xFF if vals else 0
    print('RX FIFO entries       = %d' % count)

    # release the chip select and drain whatever came back
    cmds = ['-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_SET, 1 << cs)]
    for _ in range(2):
        cmds += ['-c', 'read32 0x%08X' % RX_FIFO_RD]
    out = pyocd(cmds)
    drained = [int(m, 16) for m in
               re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]
    print('RX bytes              = %s' % ['%02X' % (b & 0xFF) for b in drained])

    in_val = read_many([PRT20_IN])
    print('PRT20_IN              = %08X' % (in_val[0] if in_val else 0))
    return drained


def main() -> int:
    print('SCB9 = 0x%08X   CS_ACC = P20.%d   CS_GYRO = P20.%d'
          % (SCB9, CS_ACC, CS_GYRO))
    reg_dump('baseline')

    probe(0x00, CS_ACC, 'BMI088 accel CHIPID')
    probe(0x00, CS_GYRO, 'BMI088 gyro CHIPID')

    print('\nExpect accel CHIPID 0x1E and gyro CHIPID 0x0F.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
