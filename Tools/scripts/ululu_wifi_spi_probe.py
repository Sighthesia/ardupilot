#!/usr/bin/env python3
"""
Clock the SeekFree WIFI module's GetVersion sequence on SCB7 and dump the raw
bytes, so the reply can be compared against the reference driver instead of
being inferred from the driver's own verdict.

The reference driver (zf_device_wifi_spi.c) does this per command:

    wait INT high
    CS low, write 4 byte header + payload, CS high
    wait INT high
    CS low, write DATA header, delay 20us, transfer 32 bytes, CS high

Every reply transfer is a fixed 32 bytes. Reading only the 4 byte header
leaves the module mid-frame, which is one of the differences worth checking
against the real bytes.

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

PRT2 = 0x40310100
PRT2_CFG = PRT2 + 0x44

# P2.0 MISO PULLUP+IN_EN(0xA) | P2.1 MOSI STRONG(0x6)<<4 | P2.2 SCK STRONG(0x6)<<8
# | P2.3 SELECT0 STRONG(0x6)<<12
PRT2_CFG_SPI = 0x0000666A

# CLEAR is a self-clearing pulse; leaving it set holds the FIFO empty forever
FIFO_CLEAR = 0x00010000

# loopback lives in SPI_CTRL bit16. Leaving it set makes MISO echo MOSI, which
# looks exactly like a module that answers with the command it was sent.
SPI_CTRL_NO_LOOPBACK = 0x8000001D

CMD_GET_VERSION = 0x20
CMD_DATA = 0x02
CMD_SET_WIFI_INFO = 0x10


def pyocd(cmds, timeout=400):
    return subprocess.run(
        ['pyocd', 'cmd', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=timeout).stdout


def parse(out):
    return [int(m, 16) for m in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def burst(payload, poll=200):
    cmds = ['--connect', 'attach', '-c', 'core 1', '-c', 'halt',
            '-c', 'write32 0x%08X 0x%08X' % (PRT2_CFG, PRT2_CFG_SPI),
            '-c', 'write32 0x%08X 0x%08X' % (SPI_CTRL, SPI_CTRL_NO_LOOPBACK),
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
    # The reference driver's init() does NOT send a Reset command: it pulses
    # the RST pin, waits 100 ms and goes straight to the first real command.
    # A Reset command after that pulse is an extra frame the module answers
    # with ReplyError, so probe without it.
    show('GetVersion', burst([CMD_GET_VERSION, 0x00, 0x00, 0x00]))
    show('DATA      ', burst([CMD_DATA, 0x00, 0x00, 0x00]))

    # a SetWiFiInfo with a minimal open-network payload: this is the exact
    # command the driver's init() reports as rejected (diag[0] == 3), so its
    # raw reply says whether the module objects to the payload or to the
    # framing.
    payload = b'WIFI\r\n'
    header = [CMD_SET_WIFI_INFO, 0x00, len(payload) & 0xFF, len(payload) >> 8]
    show('SetWiFiInfo', burst(header + list(payload)))
    show('DATA      ', burst([CMD_DATA, 0x00, 0x00, 0x00]))
    return 0


if __name__ == '__main__':
    sys.exit(main())
