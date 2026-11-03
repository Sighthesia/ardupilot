#!/usr/bin/env python3
"""
Request the IMU data streams from the board over the debug UART and decode the
gyro/accel values.

ArduPilot only streams telemetry after a GCS asks for it, so this sends
REQUEST_DATA_STREAM and then decodes RAW_IMU / SCALED_IMU.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import struct
import sys
import time

PROBE_UID = '134244834153'
TARGET = 'cyt4bb7cee'

MSG_HEARTBEAT = 0
MSG_SCALED_IMU = 26
MSG_RAW_IMU = 27
MSG_SCALED_IMU2 = 116
MSG_SCALED_IMU3 = 129
MSG_ATTITUDE = 30
MSG_STATUSTEXT = 253

NAMES = {
    MSG_HEARTBEAT: 'HEARTBEAT',
    MSG_SCALED_IMU: 'SCALED_IMU',
    MSG_RAW_IMU: 'RAW_IMU',
    MSG_SCALED_IMU2: 'SCALED_IMU2',
    MSG_SCALED_IMU3: 'SCALED_IMU3',
    MSG_ATTITUDE: 'ATTITUDE',
    MSG_STATUSTEXT: 'STATUSTEXT',
}

# MAV_DATA_STREAM values
STREAM_RAW_SENSORS = 1
STREAM_EXTENDED_STATUS = 2
STREAM_POSITION = 6


def crc16(data: bytes, extra: int = 0) -> int:
    crc = 0xFFFF
    for byte in data + bytes([extra]):
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


# per-message CRC_EXTRA seeds
CRC_EXTRA = {
    0: 50,     # HEARTBEAT
    26: 170,   # SCALED_IMU
    27: 144,   # RAW_IMU
    30: 39,    # ATTITUDE
    116: 22,   # SCALED_IMU2
    129: 46,   # SCALED_IMU3
    253: 83,   # STATUSTEXT
    66: 148,   # REQUEST_DATA_STREAM
    76: 152,   # COMMAND_LONG
}


def v2_frame(msgid: int, payload: bytes, seq: int) -> bytes:
    """
    Build an unsigned MAVLink v2 frame.

    Layout: magic, len, incompat, compat, seq, sysid, compid,
            msgid low 8, msgid mid 8, msgid high 8, payload, crc16
    """
    header = bytes([
        0xFD,
        len(payload),
        0, 0,
        seq & 0xFF,
        1,      # sysid
        1,      # compid
        msgid & 0xFF,
        (msgid >> 8) & 0xFF,
        (msgid >> 16) & 0xFF,
    ])
    crc = crc16(header[1:] + payload, CRC_EXTRA.get(msgid, 0))
    return header + payload + struct.pack('<H', crc)


def parse(buf: bytearray):
    i = 0
    while i < len(buf):
        if buf[i] != 0xFD:
            i += 1
            continue
        if i + 12 > len(buf):
            break
        payload_len = buf[i + 1]
        incompat = buf[i + 2]
        total = 12 + payload_len + (13 if (incompat & 0x01) else 0)
        if i + total > len(buf):
            break
        msgid = buf[i + 7] | (buf[i + 8] << 8) | (buf[i + 9] << 16)
        yield msgid, bytes(buf[i + 10:i + 10 + payload_len])
        i += total


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=12.0)
    args = ap.parse_args()

    import serial

    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    ser.reset_input_buffer()
    time.sleep(0.3)

    # ask for the raw sensor stream at 10 Hz
    seq = 0
    for stream_id in (STREAM_RAW_SENSORS, STREAM_EXTENDED_STATUS):
        payload = struct.pack('<HBBBB', 10, 1, 1, stream_id, 1)
        ser.write(v2_frame(66, payload, seq))
        seq += 1
        time.sleep(0.2)

    buf = bytearray()
    end = time.time() + args.seconds
    while time.time() < end:
        buf += ser.read(4096)
    ser.close()

    counts = {}
    imu = {}
    att = []
    texts = []
    for msgid, payload in parse(buf):
        counts[msgid] = counts.get(msgid, 0) + 1
        if msgid == MSG_SCALED_IMU:
            try:
                imu.setdefault(msgid, []).append(struct.unpack_from('<I6h', payload))
            except struct.error:
                pass
        elif msgid == MSG_SCALED_IMU2:
            try:
                imu.setdefault(msgid, []).append(struct.unpack_from('<I9h', payload))
            except struct.error:
                pass
        elif msgid == MSG_RAW_IMU:
            try:
                imu.setdefault(msgid, []).append(struct.unpack_from('<9h', payload))
            except struct.error:
                pass
        elif msgid == MSG_ATTITUDE:
            try:
                att.append(struct.unpack_from('<I6f', payload))
            except struct.error:
                pass
        elif msgid == MSG_STATUSTEXT:
            texts.append(payload[1:51].split(b'\x00')[0]
                         .decode('ascii', 'replace'))

    print('captured %d bytes' % len(buf))
    print('\nmessages:')
    for msgid, n in sorted(counts.items(), key=lambda kv: -kv[1]):
        print('  %-14s id=%-4d %d' % (NAMES.get(msgid, '?'), msgid, n))

    if texts:
        print('\nSTATUSTEXT:')
        for t in texts[:15]:
            print('  %s' % t)

    if imu:
        print('\nIMU data:')
        for msgid, samples in imu.items():
            print('  %s (%d samples)' % (NAMES.get(msgid, msgid), len(samples)))
            for s in samples[:5]:
                print('    %s' % (s,))
    if att:
        print('\nATTITUDE (roll, pitch, yaw):')
        for a in att[:5]:
            print('    %.3f  %.3f  %.3f' % (a[1], a[2], a[3]))

    if not imu and not att:
        print('\nstill no IMU/attitude stream; the vehicle may not have')
        print('finished initialising, or SR0_ parameters block the stream')

    return 0


if __name__ == '__main__':
    sys.exit(main())
