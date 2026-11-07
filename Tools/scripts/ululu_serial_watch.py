#!/usr/bin/env python3
"""
Watch the board's DEBUG UART (SERIAL0, P0.1 TX / P0.0 RX) and decode
whatever ArduPilot prints, optionally resetting the board over SWD first.

Usage (fish):
    python3 /home/Sighthesia/0_Files/Producing/Hardware/MCU/Infineon/ardupilot/\
Tools/scripts/ululu_serial_watch.py /dev/ttyUSB0
    ... --reset      # also reset the MCU over the Horco DAPLink first
    ... --mavlink    # decode MAVLink instead of printing text
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time

PROBE_UID = '134244834153'
TARGET = 'cyt4bb7cee'


def reset_target() -> None:
    """
    Reset the MCU over SWD so the boot banner can be captured.

    "core 1" is mandatory, not cosmetic. CYT4BB7 exposes CM0+ as AHB-AP#1 and
    CM7-0 as AHB-AP#2, and pyocd's default primary_core=0 lands on CM0+. Its
    default connect mode halts every core while "go" resumes only the selected
    one, so a bare "reset; go" leaves CM7-0 halted and the firmware never runs.
    """
    subprocess.run(
        # 200 kHz: the board stops ACKing SWD at the default clock once it
        # has been running for a while (see docs/swd-debugging-notes.md)
        ['pyocd', 'commander', '-u', PROBE_UID, '-t', TARGET,
         '-f', '200k', '-c', 'core 1', '-c', 'reset', '-c', 'go'],
        capture_output=True, text=True, timeout=120)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('port', help='serial device, eg. /dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=10.0)
    ap.add_argument('--reset', action='store_true',
                    help='reset the MCU over SWD before listening')
    ap.add_argument('--mavlink', action='store_true',
                    help='report MAVLink framing instead of raw text')
    args = ap.parse_args()

    try:
        import serial
    except ImportError:
        print('pyserial is required: python3 -m pip install pyserial')
        return 1

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    ser.reset_input_buffer()

    if args.reset:
        print('resetting MCU over SWD...')
        reset_target()

    print('listening on %s @ %d for %.0fs' %
          (args.port, args.baud, args.seconds))
    buf = bytearray()
    end = time.time() + args.seconds
    while time.time() < end:
        buf += ser.read(4096)
    ser.close()

    print('\n--- received %d bytes ---' % len(buf))
    if not buf:
        print('nothing received. Check that:')
        print('  - DAPLink TXD -> board 烧录接口 pin 2 (DEBUG_TX = P0.1)')
        print('  - DAPLink RXD -> board 烧录接口 pin 1 (DEBUG_RX = P0.0)')
        print('  - GND is shared between DAPLink and the board')
        return 1

    if args.mavlink:
        v1 = buf.count(b'\xfe')
        v2 = buf.count(b'\xfd')
        print('MAVLink v1 frames (0xFE): %d' % v1)
        print('MAVLink v2 frames (0xFD): %d' % v2)
        print('first bytes: %s' % buf[:32].hex())

    text = buf.decode('ascii', 'replace')
    printable = re.sub(r'[^\x20-\x7e\r\n\t]', '.', text)
    print('--- text ---')
    print(printable)
    return 0


if __name__ == '__main__':
    sys.exit(main())
