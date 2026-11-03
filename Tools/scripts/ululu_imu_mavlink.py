#!/usr/bin/env python3
"""
Capture MAVLink from the board's debug UART and report the gyro/accel values.

The board runs ArduPilot on SERIAL0 (P0.1 TX) at 115200. This resets the MCU
over SWD, listens, and decodes the IMU-related messages so the BMI088 can be
verified without a GCS.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import struct
import subprocess
import sys
import time

PROBE_UID = '134244834153'
TARGET = 'cyt4bb7cee'

# MAVLink v2 message ids we care about
MSG_HEARTBEAT = 0
MSG_SYS_STATUS = 1
MSG_RAW_IMU = 27
MSG_SCALED_IMU = 26
MSG_SCALED_IMU2 = 116
MSG_SCALED_IMU3 = 129
MSG_SCALED_PRESSURE = 29
MSG_ATTITUDE = 30
MSG_STATUSTEXT = 253

NAMES = {
    MSG_HEARTBEAT: 'HEARTBEAT',
    MSG_RAW_IMU: 'RAW_IMU',
    MSG_SCALED_IMU: 'SCALED_IMU',
    MSG_SCALED_IMU2: 'SCALED_IMU2',
    MSG_SCALED_IMU3: 'SCALED_IMU3',
    MSG_SCALED_PRESSURE: 'SCALED_PRESSURE',
    MSG_ATTITUDE: 'ATTITUDE',
    MSG_STATUSTEXT: 'STATUSTEXT',
}

# payload length (without the 3 byte v2 header crc/seq fields) per message
LENGTHS = {
    MSG_HEARTBEAT: 9,
    MSG_RAW_IMU: 36,
    MSG_SCALED_IMU: 22,
    MSG_SCALED_IMU2: 22,
    MSG_SCALED_IMU3: 22,
    MSG_SCALED_PRESSURE: 14,
    MSG_ATTITUDE: 28,
    MSG_STATUSTEXT: 51,
}


def crc16(data: bytes, extra: int = 0) -> int:
    """MAVLink x25 CRC."""
    crc = 0xFFFF
    for byte in data + bytes([extra]):
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def reset_target() -> None:
    subprocess.run(
        ['pyocd', 'commander', '-u', PROBE_UID, '-t', TARGET,
         '-c', 'core 1', '-c', 'reset', '-c', 'go'],
        capture_output=True, text=True, timeout=120)


def parse(buf: bytearray):
    """yield (msgid, payload) for complete MAVLink v2 frames found in buf."""
    i = 0
    while i < len(buf):
        if buf[i] != 0xFD:
            i += 1
            continue
        if i + 10 > len(buf):
            break
        payload_len = buf[i + 1]
        incompat = buf[i + 2]
        signed = (incompat & 0x01) != 0
        total = 12 + payload_len + (13 if signed else 0)
        if i + total > len(buf):
            break
        msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
        payload = bytes(buf[i + 10:i + 10 + payload_len])
        yield msgid, payload
        i += total


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=12.0)
    ap.add_argument('--no-reset', action='store_true')
    args = ap.parse_args()

    import serial

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    ser.reset_input_buffer()
    time.sleep(0.2)

    if not args.no_reset:
        reset_target()

    buf = bytearray()
    end = time.time() + args.seconds
    while time.time() < end:
        buf += ser.read(4096)
    ser.close()

    print('captured %d bytes' % len(buf))

    counts = {}
    imu = {}
    texts = []
    for msgid, payload in parse(buf):
        counts[msgid] = counts.get(msgid, 0) + 1
        if msgid in (MSG_SCALED_IMU, MSG_SCALED_IMU2, MSG_SCALED_IMU3):
            fmt = '<I6h' if msgid == MSG_SCALED_IMU else '<I9h'
            try:
                vals = struct.unpack_from(fmt, payload)
            except struct.error:
                continue
            imu.setdefault(msgid, []).append(vals)
        elif msgid == MSG_RAW_IMU:
            try:
                imu.setdefault(msgid, []).append(struct.unpack_from('<9h', payload))
            except struct.error:
                pass
        elif msgid == MSG_STATUSTEXT:
            try:
                text = payload[1:51].split(b'\x00')[0].decode('ascii', 'replace')
                sev = payload[0]
                texts.append((sev, text))
            except Exception:
                pass

    print('\nmessages seen:')
    for msgid, n in sorted(counts.items(), key=lambda kv: -kv[1]):
        print('  %-16s id=%-4d count=%d'
              % (NAMES.get(msgid, '?'), msgid, n))

    if texts:
        print('\nSTATUSTEXT:')
        for sev, t in texts[:20]:
            print('  [%d] %s' % (sev, t))

    if imu:
        print('\nIMU samples:')
        for msgid, samples in imu.items():
            name = NAMES.get(msgid, str(msgid))
            print('  %s: %d sample(s)' % (name, len(samples)))
            for s in samples[:4]:
                print('     %s' % (s,))
    else:
        print('\nno IMU messages yet (the board may still be booting;')
        print('try a longer --seconds)')

    return 0


if __name__ == '__main__':
    sys.exit(main())
