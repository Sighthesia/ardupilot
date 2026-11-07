#!/usr/bin/env python3
"""
Read the BMI088 CHIPIDs while the CPU stays halted for the whole sequence.

Earlier probes issued each step as a separate pyocd invocation. pyocd resumes
the target when it detaches, so the running firmware had a window between every
step to put SCB_CTRL back to 0x80000000 and HSIOM PRT15 back to 0x00121213.
Whatever the probe wrote was therefore gone before the transfer happened.

Everything below goes into a single pyocd command list, so the core never runs
between writing the configuration and clocking the bytes out.

Expected results: accel CHIPID 0x1E, gyro CHIPID 0x0F.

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
SPI_STATUS = SCB9 + 0x024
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

# P15.0 HIGHZ(0x8) | P15.1 STRONG_IN_OFF(0x6)<<2 | P15.2 STRONG_IN_OFF(0x6)<<4
PRT15_CFG_REG = 0x403107C4
# P15.0 PULLUP(0xA) | P15.1 STRONG_IN_OFF(0x6)<<2 | P15.2 STRONG_IN_OFF(0x6)<<4
# the board has no external pull-up on MISO, so a bare HIGHZ leaves it floating
PRT15_CFG_SPI = 0x0000007A

PRT15 = 0x40310780
PRT15_CFG = PRT15 + 0x44
PRT15_IN = PRT15 + 0x10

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


def parse(out):
    return [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def one_shot(cs, reg=0x00, nbytes=1):
    """
    The whole read in a single attach: pin mux, SCB_CTRL, FIFOs, chip select,
    the address and dummy bytes, then release and drain. The core is halted
    for all of it, so nothing can undo the configuration mid-transfer.
    """
    tx = [reg | 0x80] + [0x00] * (1 + nbytes)

    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (HSIOM_PRT15, HSIOM_SPI_ALL),
            '-c', 'write32 0x%08X 0x%08X' % (PRT15_CFG_REG, PRT15_CFG_SPI),
            '-c', 'write32 0x%08X 0x%08X' % (SCB_CTRL, CTRL_SPI_OVS8),
            '-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_CTRL, FIFO_CLEAR),
            '-c', 'write32 0x%08X 0x%08X' % (RX_FIFO_CTRL, FIFO_CLEAR),
            '-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_CLR, 1 << cs)]

    for b in tx:
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, b)]

    # The peripheral keeps clocking while the core is halted, but each SWD
    # access costs roughly a quarter millisecond at 200 kHz. Reading the FIFO
    # status straight after the push therefore finds it still empty, so burn
    # some time with repeated reads before sampling the result.
    for _ in range(200):
        cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS]

    cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS,
             '-c', 'read32 0x%08X' % TX_FIFO_STATUS]

    for _ in range(len(tx)):
        cmds += ['-c', 'read32 0x%08X' % RX_FIFO_RD]

    cmds += ['-c', 'write32 0x%08X 0x%08X' % (PRT20_OUT_SET, 1 << cs),
             '-c', 'read32 0x%08X' % SCB_CTRL,
             '-c', 'read32 0x%08X' % SPI_CTRL,
             '-c', 'read32 0x%08X' % HSIOM_PRT15,
             '-c', 'read32 0x%08X' % PRT15_CFG,
             '-c', 'read32 0x%08X' % PRT15_IN]

    out = pyocd(cmds)
    v = parse(out)
    # the first 200 entries are the polling reads used as a delay
    if len(v) < 200 + 4 + len(tx):
        return None
    v = v[200:]
    return {
        'rx_status': v[0],
        'tx_status': v[1],
        'bytes': [x & 0xFF for x in v[2:2 + len(tx)]],
        'ctrl': v[2 + len(tx)],
        'spi_ctrl': v[3 + len(tx)],
        'hsiom': v[4 + len(tx)],
        'prt15_cfg': v[5 + len(tx)],
        'prt15_in': v[6 + len(tx)],
    }


def main() -> int:
    for label, cs, expect in (('accel', CS_ACC, 0x1E),
                              ('gyro', CS_GYRO, 0x0F)):
        r = one_shot(cs)
        print('=== %s (CS P20.%d, expect 0x%02X) ===' % (label, cs, expect))
        if r is None:
            print('  read failed\n')
            continue
        print('  RX_FIFO_STATUS = 0x%08X' % r['rx_status'])
        print('  TX_FIFO_STATUS = 0x%08X' % r['tx_status'])
        print('  bytes          = %s' % ['%02X' % b for b in r['bytes']])
        print('  SCB9_CTRL      = 0x%08X' % r['ctrl'])
        print('  SCB9_SPI_CTRL  = 0x%08X' % r['spi_ctrl'])
        print('  HSIOM PRT15    = 0x%08X' % r['hsiom'])
        print('  PRT15_CFG      = 0x%08X' % r['prt15_cfg'])
        print('  PRT15_IN       = 0x%08X' % r['prt15_in'])
        if len(r['bytes']) > 1:
            print('  CHIPID         = 0x%02X' % r['bytes'][1])
        print()
    return 0


if __name__ == '__main__':
    sys.exit(main())
