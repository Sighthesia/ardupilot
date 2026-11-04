#!/usr/bin/env python3
"""
Write a marker into SCB0's TX FIFO over SWD and listen on the given CDC port.

This separates "firmware never transmits" from "the wire is not connected to
this particular USB serial device".

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import sys
import time

import serial

import subprocess

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
TX_FIFO_WR = 0x40600240
MSG = 'PING-FROM-MCU\r\n'


def main() -> int:
    if len(sys.argv) < 2:
        print('usage: ululu_txloop_check.py <port>')
        return 2
    port = sys.argv[1]

    ser = serial.Serial(port, 115200, timeout=0.5)
    ser.reset_input_buffer()

    cmds = ['-c', 'core 1']
    for ch in MSG:
        cmds += ['-c', 'write32 0x%08X 0x%08X' % (TX_FIFO_WR, ord(ch))]

    subprocess.run(
        ['pyocd', 'commander', '-u', PROBE, '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=180)

    time.sleep(0.5)
    data = ser.read(256)
    ser.close()

    print('%s -> %d bytes: %r' % (port, len(data), data))
    return 0 if data else 1


if __name__ == '__main__':
    sys.exit(main())
