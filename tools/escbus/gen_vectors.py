#!/usr/bin/env python3
"""Generate the golden byte vectors for the ESC bus protocol.

`docs/ESC_BUS_PROTOCOL.md` quotes these bytes verbatim and both projects
(ArduPilot/Infineon and AI8051U/AM32) are expected to assert against them in
their unit tests.  Keeping the generator here means the document cannot drift
away from a real encoder: change the protocol, re-run this, and every quoted
frame in the document changes with it.

Usage:
    python3 tools/escbus/gen_vectors.py            # human readable
    python3 tools/escbus/gen_vectors.py --markdown # tables ready to paste

The encoder below is deliberately independent of the firmware implementations.
It is written from the field tables in the document, not from either C file,
so a shared bug has to be made twice before it can hide.
"""

from __future__ import annotations

import argparse
import sys

SYNC = (0xB5, 0xEB)

# Message types.  The wire byte is 0x40 | type, i.e. version 1 in bits 7:6.
TYPES = {
    "CTRL": 0x01,
    "TEL": 0x02,
    "PARAM_REQ": 0x03,
    "PARAM_RSP": 0x04,
    "NODE_CMD": 0x05,
    "NODE_INFO": 0x06,
    "NODE_ACK": 0x07,
}

PROTOCOL_VERSION = 1
VERSION_SHIFT = 6

FC = 0x00
BROADCAST = 0x0F

MAX_PAYLOAD = 32
HEADER_LEN = 6  # sync(2) type(1) node(1) seq(1) len(1)
CRC_LEN = 2


def crc16_ccitt_false(data: bytes) -> int:
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no xorout."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def le16(value: int) -> list[int]:
    return [value & 0xFF, (value >> 8) & 0xFF]


def build_frame(msg_type: str, src: int, dst: int, seq: int, payload: list[int]) -> bytes:
    if not 0 <= src <= 0x0F:
        raise ValueError("src out of range")
    if not 0 <= dst <= 0x0F:
        raise ValueError("dst out of range")
    if not 0 <= seq <= 0xFF:
        raise ValueError("seq out of range")
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload too long")

    type_byte = (PROTOCOL_VERSION << VERSION_SHIFT) | TYPES[msg_type]
    node_byte = ((src & 0x0F) << 4) | (dst & 0x0F)
    body = bytes([type_byte, node_byte, seq, len(payload)]) + bytes(payload)
    crc = crc16_ccitt_false(body)
    return bytes(SYNC) + body + bytes([(crc >> 8) & 0xFF, crc & 0xFF])


def parse_frame(frame: bytes) -> tuple[int, int, int, int, bytes]:
    """Strict decoder.  Raises on anything the firmware must reject."""
    if len(frame) < HEADER_LEN + CRC_LEN:
        raise ValueError("short frame")
    if (frame[0], frame[1]) != SYNC:
        raise ValueError("bad sync")
    if frame[2] >> VERSION_SHIFT != PROTOCOL_VERSION:
        raise ValueError("bad version")
    length = frame[5]
    if length > MAX_PAYLOAD:
        raise ValueError("payload too long")
    if len(frame) != HEADER_LEN + length + CRC_LEN:
        raise ValueError("length mismatch")
    body = frame[2:HEADER_LEN + length]
    want = (frame[HEADER_LEN + length] << 8) | frame[HEADER_LEN + length + 1]
    if crc16_ccitt_false(body) != want:
        raise ValueError("bad crc")
    return (
        frame[2] & 0x3F,
        (frame[3] >> 4) & 0x0F,
        frame[3] & 0x0F,
        frame[4],
        bytes(frame[HEADER_LEN:HEADER_LEN + length]),
    )


# --------------------------------------------------------------------------
# Frame corpus.  Each entry is (label, msg_type, src, dst, seq, payload).
# --------------------------------------------------------------------------

CTRL_50PCT_NODE3 = [0, 0, 128, 0, 0, 0, 0x01, 0x03]
CTRL_DISARMED = [0, 0, 0, 0, 0, 0, 0x00, 0x00]

# status(2) state(1) erpm(2) current(2) voltage(2) temp(1) duty(1) consumed(2) last_seq(1)
TEL_NOMINAL = ([0x00, 0x00, 0x10] + le16(12345) + le16(1150) + le16(1680)
               + [42, 120] + le16(0) + [0x10])
# OVER_TEMP|LOW_VOLTAGE|DRIVER_FAULT = 0x02|0x04|0x20 ; state=LINK_LOST 0x04
TEL_FAULT = ([0x26, 0x00, 0x04] + le16(0) + le16(0) + le16(1500)
             + [95, 0] + le16(7) + [0x11])

PARAM_READ = [0x00, 0x02, 0x00] + le16(0)
PARAM_RSP_OK = [0x00, 0x02, 0x00, 0x00] + le16(42)
PARAM_WRITE = [0x01, 0x02, 0x00] + le16(43)
PARAM_RSP_REFUSED = [0x01, 0x02, 0x03, 0x00] + le16(42)
PARAM_SAVE = [0x02, 0x00, 0x00] + le16(0)

NODE_CMD_SET_ADDR = [0x01, 0x04, 0x00, 0x00]
NODE_ACK_SET_ADDR = [0x01, 0x00, 0x04, 0x00]

# proto_maj proto_min fw_maj fw_min hw_group poles kv_raw addr caps(2) rsv(2)
NODE_INFO_PAYLOAD = [1, 0, 2, 21, 4, 14, 42, 4, 0x07, 0x00, 0x00, 0x00]

CORPUS = [
    ("CTRL 50% node3, ARM, poll=3", "CTRL", FC, BROADCAST, 0x10, CTRL_50PCT_NODE3),
    ("CTRL disarmed", "CTRL", FC, BROADCAST, 0x11, CTRL_DISARMED),
    ("TEL nominal node3", "TEL", 3, FC, 0x20, TEL_NOMINAL),
    ("TEL faulted node3", "TEL", 3, FC, 0x21, TEL_FAULT),
    ("PARAM_REQ read motor_kv", "PARAM_REQ", FC, 3, 0x30, PARAM_READ),
    ("PARAM_RSP read ok", "PARAM_RSP", 3, FC, 0x31, PARAM_RSP_OK),
    ("PARAM_REQ write motor_kv=43", "PARAM_REQ", FC, 3, 0x32, PARAM_WRITE),
    ("PARAM_RSP refused (armed)", "PARAM_RSP", 3, FC, 0x33, PARAM_RSP_REFUSED),
    ("PARAM_REQ save", "PARAM_REQ", FC, 3, 0x34, PARAM_SAVE),
    ("NODE_CMD set address 4", "NODE_CMD", FC, BROADCAST, 0x40, NODE_CMD_SET_ADDR),
    ("NODE_ACK set address 4", "NODE_ACK", 4, FC, 0x41, NODE_ACK_SET_ADDR),
    ("NODE_INFO node4", "NODE_INFO", 4, FC, 0x42, NODE_INFO_PAYLOAD),
]

BAUD = 500_000

# Wire bits per byte depends on the frame format, which is NOT 8N1 on this part
# (see docs/ESC_BUS_PROTOCOL.md §2.1):
#   mode 1 (SM0:SM1 = 01), USARTCR2 = 0x00 -> 1 start + 8 data + 1 stop = 10
#   mode 3 (SM0:SM1 = 11), USARTCR2 = 0x06 -> 1 start + 8 data + 1 parity + 1 stop = 11
BITS_8N1 = 10
BITS_8O1 = 11
BITS_PER_BYTE = BITS_8O1  # what firmware/Mcu/8051u/Src/uart.c currently configures


def byte_us(bits_per_byte: int = BITS_PER_BYTE) -> float:
    return bits_per_byte * 1_000_000.0 / BAUD


def hex_bytes(data: bytes) -> str:
    return " ".join("%02X" % b for b in data)


def emit_markdown() -> None:
    print("### CRC-16/CCITT-FALSE self-test\n")
    print("| input | CRC |")
    print("|---|---|")
    print("| ASCII `123456789` | `%04X` |" % crc16_ccitt_false(b"123456789"))
    print("| `00 01 02 03 04 05 06 07` | `%04X` |" % crc16_ccitt_false(bytes(range(8))))
    print()

    us = byte_us()
    print("### Frame corpus (baud %d, %d wire bits/byte = %.1f us per byte)\n"
          % (BAUD, BITS_PER_BYTE, us))
    print("| frame | bytes | len | wire time |")
    print("|---|---|---|---|")
    for label, msg_type, src, dst, seq, payload in CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        print("| %s | `%s` | %d | %.0f us |"
              % (label, hex_bytes(frame), len(frame), len(frame) * us))
    print()

    print("### Round-trip decode\n")
    print("| frame | type | src | dst | seq | payload len |")
    print("|---|---|---|---|---|---|")
    for label, msg_type, src, dst, seq, payload in CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        t, s, d, q, p = parse_frame(frame)
        assert t == TYPES[msg_type] and s == src and d == dst and q == seq
        assert p == bytes(payload)
        print("| %s | `0x%02X` | %d | `0x%X` | `0x%02X` | %d |"
              % (label, t, s, d, q, len(p)))
    print()

    print("### Timing budget\n")
    print("| format | bits/byte | us/byte | CTRL (16 B) | TEL (22 B) | total | of 1000 us |")
    print("|---|---|---|---|---|---|---|")
    for bits, label in ((BITS_8N1, "8N1 (mode 1)"), (BITS_8O1, "8-O-1 (mode 3)")):
        u = byte_us(bits)
        ctrl, tel = 16 * u, 22 * u
        print("| %s | %d | %.1f | %.0f us | %.0f us | %.0f us | %.1f%% |"
              % (label, bits, u, ctrl, tel, ctrl + tel, (ctrl + tel) / 10))
    print()

    print("### Throttle quantisation\n")
    print("| PWM (us) | byte | decoded back (us) | error |")
    print("|---|---|---|---|")
    for pwm in (1000, 1100, 1250, 1500, 1750, 2000, 2100):
        byte = throttle_to_byte(pwm)
        back = throttle_from_byte(byte)
        print("| %d | %d | %d | %+d |" % (pwm, byte, back, back - min(pwm, 2000)))


def throttle_to_byte(pwm_us: int) -> int:
    """FC side.  Identical arithmetic to AP_AM32Kiss::throttle_to_byte()."""
    clamped = min(max(pwm_us, 1000), 2000) - 1000
    return (clamped * 255 + 500) // 1000


def throttle_from_byte(byte: int) -> int:
    """ESC side.  Must reproduce the FC's 1000..2000 us range within 2 us."""
    return 1000 + (byte * 1000) // 255


def emit_text() -> None:
    print("crc16_ccitt_false('123456789')            = %04X"
          % crc16_ccitt_false(b"123456789"))
    print("crc16_ccitt_false(00..07)                 = %04X"
          % crc16_ccitt_false(bytes(range(8))))
    print()
    us = byte_us()
    print("wire: %d bits/byte at %d baud = %.1f us/byte" % (BITS_PER_BYTE, BAUD, us))
    for bits, label in ((BITS_8N1, "8N1"), (BITS_8O1, "8-O-1")):
        u = byte_us(bits)
        print("  %-6s CTRL %.0f us + TEL %.0f us = %.0f us (%.1f%% of 1 ms)"
              % (label, 16 * u, 22 * u, 38 * u, 38 * u / 10))
    print()
    for label, msg_type, src, dst, seq, payload in CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        parse_frame(frame)
        print("%-30s %2d B %5.0f us  %s"
              % (label, len(frame), len(frame) * us, hex_bytes(frame)))
    print()
    print("throttle quantisation (PWM -> byte -> PWM):")
    for pwm in (1000, 1100, 1250, 1500, 1750, 2000, 2100):
        byte = throttle_to_byte(pwm)
        print("  %4d -> %3d -> %4d us" % (pwm, byte, throttle_from_byte(byte)))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--markdown", action="store_true",
                        help="emit markdown tables instead of plain text")
    args = parser.parse_args()
    if args.markdown:
        emit_markdown()
    else:
        emit_text()
    return 0


if __name__ == "__main__":
    sys.exit(main())
