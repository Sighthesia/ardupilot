#!/usr/bin/env python3
"""
Pulse the WIFI module's RST pin and query it, in separate pyocd invocations.

The reference driver's init() (zf_device_wifi_spi.c) never sends a Reset
command: it drives RST low for 10 ms, high again, waits 100 ms, and goes
straight to the first real command. It does have a wifi_spi_reset() helper
that writes the magic 0xA5A5 length, but init() does not call it.

Our driver sends that Reset command right after the pin pulse. If the module
answers every subsequent frame with ReplyError (0x81), including GetVersion,
the extra frame is the first thing to remove.

pyocd truncates long command lists, so this runs as several invocations. The
running firmware re-drives RST on its own only during init(), which has
already failed and returned by now, so splitting the steps is safe here.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

SCB7 = 0x40670000
SPI_CTRL = SCB7 + 0x020
TX_FIFO_CTRL = SCB7 + 0x204
TX_FIFO_STATUS = SCB7 + 0x208
TX_FIFO_WR = SCB7 + 0x240
RX_FIFO_CTRL = SCB7 + 0x304
RX_FIFO_STATUS = SCB7 + 0x308
RX_FIFO_RD = SCB7 + 0x340

PRT0 = 0x40310000
PRT0_CFG = PRT0 + 0x44
PRT0_OUT_CLR = PRT0 + 0x04
PRT0_OUT_SET = PRT0 + 0x08
PRT0_OUT = PRT0 + 0x00

PRT2 = 0x40310100
PRT2_CFG = PRT2 + 0x44
PRT2_IN = PRT2 + 0x10

# P0.2 INT HIGHZ+IN_EN(0x8)<<8 | P0.3 RST STRONG_IN_OFF(0x6)<<12
PRT0_CFG_WIFI = 0x00006800
PRT2_CFG_SPI = 0x0000666A

FIFO_CLEAR = 0x00010000
# bit0 SSEL_CONTINUOUS is set in the value the driver programs, which holds
# the hardware chip select asserted across transfers. The reference driver
# raises CS between every frame (it drives CS as a plain GPIO), so the module
# never sees a frame boundary unless this bit is cleared.
SPI_CTRL_SEPARATED = 0x8000001C

RST_BIT = 1 << 3

# PERI clock group 1, 8-bit divider 5 feeds SCB7. EN=1, INT8_DIV=15 gives a
# divide by 16, i.e. 10 MHz from the 160 MHz peripheral clock, which is the
# rate the reference driver asks for.
PCLK_DIV8_5 = 0x40043014
DIV_8_10MHZ = 0x0F01

CMD_GET_VERSION = 0x20
CMD_DATA = 0x02


def pyocd(cmds, timeout=400):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def parse(out):
    return [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def setup():
    """configure the pins and stop the SCB from echoing MOSI back"""
    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (PRT2_CFG, PRT2_CFG_SPI),
            '-c', 'write32 0x%08X 0x%08X' % (PRT0_CFG, PRT0_CFG_WIFI),
            '-c', 'write32 0x%08X 0x%08X' % (SPI_CTRL, SPI_CTRL_SEPARATED),
            '-c', 'write32 0x%08X 0x%08X' % (PCLK_DIV8_5, DIV_8_10MHZ)]
    pyocd(cmds)


def reset_pulse():
    """RST low, hold, RST high, settle - all inside one invocation"""
    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (PRT0_OUT_CLR, RST_BIT)]
    for _ in range(40):
        cmds += ['-c', 'read32 0x%08X' % PRT0_OUT]
    cmds += ['-c', 'write32 0x%08X 0x%08X' % (PRT0_OUT_SET, RST_BIT)]
    # the reference driver waits 100 ms after releasing RST; at 200 kHz
    # each SWD access is about a quarter millisecond, so 900 reads is
    # roughly 220 ms and comfortably past that
    for _ in range(900):
        cmds += ['-c', 'read32 0x%08X' % PRT0_OUT]
    cmds += ['-c', 'read32 0x%08X' % PRT0_OUT]
    v = parse(pyocd(cmds))
    if v:
        print('PRT0_OUT after reset = 0x%08X' % v[-1])


def burst(payload, poll=120):
    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_CTRL, FIFO_CLEAR),
            '-c', 'write32 0x%08X 0' % TX_FIFO_CTRL,
            '-c', 'write32 0x%08X 0x%08X' % (RX_FIFO_CTRL, FIFO_CLEAR),
            '-c', 'write32 0x%08X 0' % RX_FIFO_CTRL]
    for b in payload:
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, b)]
    for _ in range(poll):
        cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS]
    cmds += ['-c', 'read32 0x%08X' % RX_FIFO_STATUS,
             '-c', 'read32 0x%08X' % TX_FIFO_STATUS]
    for _ in payload:
        cmds += ['-c', 'read32 0x%08X' % RX_FIFO_RD]
    v = parse(pyocd(cmds))
    if len(v) < poll + 2 + len(payload):
        return None
    body = v[poll:]
    return body[0], body[1], [x & 0xFF for x in body[2:2 + len(payload)]]


def show(label, r):
    if r is None:
        print('%s: read failed' % label)
        return
    rs, ts, b = r
    print('%s rx=0x%08X tx=0x%08X bytes=%s'
          % (label, rs, ts, ' '.join('%02X' % x for x in b)))


def main() -> int:
    setup()
    reset_pulse()
    # no SPI Reset command here: the reference driver does not send one.
    # Its get_parameter() clocks a fixed 32 byte frame in BOTH directions
    # (WIFI_SPI_RECVIVE_SIZE, marked "do not modify"), not a bare 4 byte
    # header, so try that shape as well as the short one.
    show('GetVersion/4 ', burst([CMD_GET_VERSION, 0x00, 0x00, 0x00]))
    show('DATA/4       ', burst([CMD_DATA, 0x00, 0x00, 0x00]))
    show('GetVersion/32', burst([CMD_GET_VERSION] + [0] * 31))
    show('DATA/32      ', burst([CMD_DATA] + [0] * 31))
    return 0


if __name__ == '__main__':
    sys.exit(main())
