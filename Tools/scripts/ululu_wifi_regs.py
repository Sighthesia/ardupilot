#!/usr/bin/env python3
"""
Check the SCB7 WIFI bus configuration over SWD.

Reads the SCB7 control registers, the P2 pin routing, the WIFI_INT/RST
GPIO configuration and the SPI2 clock divider assignment, so a bus that
never latches its configuration can be told apart from a wiring fault.

Only read-only accesses are used: halting the core perturbs a running
firmware and would hide the very state being inspected.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

SCB7 = 0x40670000
SCB7_CTRL = SCB7 + 0x00          # not 0x100: the SCB block is not flat
SCB7_STATUS = SCB7 + 0x04
SCB7_SPI_CTRL = SCB7 + 0x20
SCB7_SPI_STATUS = SCB7 + 0x24
SCB7_RX_FIFO_STATUS = SCB7 + 0x2C
SCB7_TX_FIFO_STATUS = SCB7 + 0x30

GPIO = 0x40310000
GPIO_PRT2 = GPIO + 0x100
GPIO_PRT0 = GPIO + 0x000
PRT_OUT = 0x00
PRT_CFG = 0x04
PRT_IN = 0x10
HSIOM_PRT2 = 0x40320000 + 0x100
HSIOM_PRT0 = 0x40320000 + 0x000

# PCLK destinations, CYT4BB7 (tviibh) values as remapped in
# libraries/AP_HAL_Infineon/cyt4bb7_clk_fix.h
PCLK_SCB7_CLOCK = 0x0125
PERI_PCLK_BASE = 0x40040000
PERI_CLOCK_CTL_GR0 = PERI_PCLK_BASE + 0x000  # CLOCK_CTL[n]
PERI_DIV_8_CTL_GR0 = PERI_PCLK_BASE + 0x100  # DIV_8_CTL[n]


def pyocd(cmds, extra=()):
    return subprocess.run(
        ['pyocd', 'commander', '--connect', 'attach', '-u', PROBE,
         '-t', TARGET] + list(extra) + cmds,
        capture_output=True, text=True, timeout=280).stdout


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--clock', default='500k', help='SWD clock')
    args = ap.parse_args()
    extra = ['-f', args.clock]

    def rd(addr):
        return read32(addr, extra)

    print('SCB7_CTRL          = 0x%08x  EN=%d  MODE=%d  OVS=%d' % (
        ctrl := rd(SCB7_CTRL), ctrl >> 31, (ctrl >> 24) & 3, ctrl & 0xFF))
    print('SCB7_SPI_CTRL      = 0x%08x' % rd(SCB7_SPI_CTRL))
    print('SCB7_SPI_STATUS    = 0x%08x  busy=%d' % (
        st := rd(SCB7_SPI_STATUS), st & 1))
    print('SCB7_RX_FIFO_STAT  = 0x%08x  used=%d' % (
        rx := rd(SCB7_RX_FIFO_STATUS), (rx >> 16) & 0xFF))
    print('HSIOM_PRT2         = 0x%08x  (expect 0x00131313: PIN0/1/2/3 sel 19 = SCB7)' %
          rd(HSIOM_PRT2))
    print('GPIO_PRT2_CFG      = 0x%08x' % rd(GPIO_PRT2 + PRT_CFG))
    print('GPIO_PRT2_OUT      = 0x%08x  (bit3 high = WIFI CS deselected)' %
          rd(GPIO_PRT2 + PRT_OUT))
    print('HSIOM_PRT0         = 0x%08x' % rd(HSIOM_PRT0))
    print('GPIO_PRT0_CFG      = 0x%08x  (bit2 = WIFI_INT input, bit3 = WIF_RST output)' %
          rd(GPIO_PRT0 + PRT_CFG))
    print('GPIO_PRT0_OUT      = 0x%08x  (bit3 high = module out of reset)' %
          rd(GPIO_PRT0 + PRT_OUT))
    print('GPIO_PRT0_IN       = 0x%08x  (bit2 high = module idle)' %
          rd(GPIO_PRT0 + PRT_IN))

    # the SCB7 clock destination sits in peripheral group 0, instance 0;
    # the destination number is the low byte of the PCLK enum
    dst = PCLK_SCB7_CLOCK & 0xFF
    ctl = rd(PERI_CLOCK_CTL_GR0 + 4 * dst)
    div_sel = ctl & 0xFF
    type_sel = (ctl >> 8) & 0xFF
    print('PERI_CLOCK_CTL[%d]  = 0x%08x  type=%d div=%d' % (dst, ctl, type_sel, div_sel))
    div_ctl = rd(PERI_DIV_8_CTL_GR0 + 4 * div_sel)
    print('PERI_DIV_8_CTL[%d]  = 0x%08x  int8_div=%d enable=%d' % (
        div_sel, div_ctl, div_ctl & 0xFF, (div_ctl >> 31) & 1))
    return 0


def read32(addr, extra=()):
    out = pyocd(['-c', 'read32 0x%08x' % addr], extra=extra)
    m = re.search(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)
    if m is None:
        raise SystemExit('read32 0x%08x failed:\n%s' % (addr, out))
    return int(m.group(1), 16)


if __name__ == '__main__':
    sys.exit(main())
