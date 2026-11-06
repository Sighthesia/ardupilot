#!/usr/bin/env python3
"""
Read the BMI088 CHIPIDs with the chip selects driven explicitly.

PRT20_CFG reads 0x660 at run time, which decodes to P20.1 (CS_BMI_GYRO) being
digital high-Z rather than the strong drive the SPIDevice constructor asks for.
A high-Z pin cannot pull the chip select low, so the gyro never sees a frame.
P20.2 (CS_BMI_ACC) is strong, but the accel read still returns zeros.

This forces every relevant pin into the state SPIDevice::SPIDevice() intends,
inside one halted session, and then performs the read. If the CHIPID comes back
correctly the remaining bug is entirely in the initialisation path; if it still
returns 0x00 the bus wiring itself needs to be looked at with a scope.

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
SPI_CTRL = SCB9 + 0x020
TX_FIFO_CTRL = SCB9 + 0x204
# the FIFO clear bit is bit16; writing 0x2 only sets the trigger level
FIFO_CLEAR = 0x00010000
TX_FIFO_STATUS = SCB9 + 0x208
RX_FIFO_CTRL = SCB9 + 0x304
RX_FIFO_STATUS = SCB9 + 0x308
TX_FIFO_WR = SCB9 + 0x240
RX_FIFO_RD = SCB9 + 0x340

HSIOM_PRT15 = 0x403000F0
HSIOM_SPI_ALL = 0x00131313
PRT15_CFG = 0x40310044
PRT15_CFG_SPI = 0x00000078      # P15.0 HIGHZ, P15.1 STRONG_IN_OFF, P15.2 STRONG_IN_OFF

HSIOM_PRT20 = 0x40300140
PRT20 = 0x40310A00
PRT20_CFG = PRT20 + 0x44
PRT20_OUT_CLR = PRT20 + 0x04
PRT20_OUT_SET = PRT20 + 0x08
PRT20_IN = PRT20 + 0x10

# P20.1 and P20.2 as STRONG_IN_OFF (0x6), everything else left alone
PRT20_CFG_IDLE = 0x00000000

CTRL_SPI_OVS8 = 0x81000007
CS_ACC = 2
CS_GYRO = 1


def pyocd(cmds, timeout=270):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def parse(out):
    return [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def read_reg(cs, reg=0x00, nbytes=1, warmup=False):
    """
    One register read with everything forced in a single halted session.

    The warmup flag issues a throwaway read first, which the accel needs before
    its CHIPID becomes readable (datasheet section 3).
    """
    tx = [reg | 0x80] + [0x00] * (1 + nbytes)

    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
            # pin mux and drive modes exactly as SPIBus::init()/SPIDevice() want
            '-c', 'write32 0x%08X 0x%08X' % (HSIOM_PRT15, HSIOM_SPI_ALL),
            '-c', 'write32 0x%08X 0x%08X' % (PRT15_CFG, PRT15_CFG_SPI),
            '-c', 'write32 0x%08X 0x%08X' % (SCB_CTRL, CTRL_SPI_OVS8)]

    for _ in range(2 if warmup else 1):
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_CTRL, FIFO_CLEAR),
                 '-c', 'write32 0x%08X 0x%08X' % (RX_FIFO_CTRL, FIFO_CLEAR)]
        # drive the chip select, both pins explicitly configured first
        cmds += ['-c', 'read32 0x%08X' % PRT20_CFG,
                 '-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_CLR, 1 << cs)]
        for b in tx:
            cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, b)]
        # give the peripheral time to clock the frame out while the core is halted
        for _ in range(150):
            cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS]
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_SET, 1 << cs)]

    cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS,
             '-c', 'read32 0x%08X' % TX_FIFO_STATUS]
    for _ in range(len(tx)):
        cmds += ['-c', 'read32 0x%08X' % RX_FIFO_RD]
    cmds += ['-c', 'read32 0x%08X' % PRT20_CFG,
             '-c', 'read32 0x%08X' % PRT20_IN,
             '-c', 'read32 0x%08X' % SCB_CTRL,
             '-c', 'read32 0x%08X' % HSIOM_PRT15]

    v = parse(pyocd(cmds))
    # each block is: one PRT20_CFG read, then `150` status polls for the delay,
    # then one trailing RX_FIFO_STATUS read. Drop all of those.
    per_block = 1 + 150
    skip = per_block * (2 if warmup else 1)
    if len(v) < skip + 3 + len(tx):
        return None
    v = v[skip:]
    return {
        'rx_status': v[0],
        'tx_status': v[1],
        'bytes': [x & 0xFF for x in v[2:2 + len(tx)]],
        'prt20_cfg': v[2 + len(tx)],
        'prt20_in': v[3 + len(tx)],
        'ctrl': v[4 + len(tx)],
        'hsiom': v[5 + len(tx)],
    }


def main() -> int:
    for label, cs, expect, warm in (('accel', CS_ACC, 0x1E, True),
                                    ('gyro', CS_GYRO, 0x0F, False)):
        r = read_reg(cs, warmup=warm)
        print('=== %s (CS P20.%d, expect 0x%02X) ===' % (label, cs, expect))
        if r is None:
            print('  read failed\n')
            continue
        print('  RX_FIFO_STATUS = 0x%08X' % r['rx_status'])
        print('  TX_FIFO_STATUS = 0x%08X' % r['tx_status'])
        print('  bytes          = %s' % ['%02X' % b for b in r['bytes']])
        print('  PRT20_CFG      = 0x%08X' % r['prt20_cfg'])
        print('  PRT20_IN       = 0x%08X' % r['prt20_in'])
        print('  SCB9_CTRL      = 0x%08X' % r['ctrl'])
        print('  HSIOM PRT15    = 0x%08X' % r['hsiom'])
        if len(r['bytes']) > 1:
            print('  CHIPID         = 0x%02X' % r['bytes'][1])
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
