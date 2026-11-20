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
    python3 tools/escbus/gen_vectors.py --json     # machine readable corpus
    python3 tools/escbus/gen_vectors.py --emit-c   # C header for the host tests

The `--json` and `--emit-c` outputs are what the flight-controller and ESC host
tests both consume, so the two production implementations are checked against
one generator rather than against each other's copies of the algorithm.

The encoder below is deliberately independent of the firmware implementations.
It is written from the field tables in the document, not from either C file,
so a shared bug has to be made twice before it can hide.
"""

from __future__ import annotations

import argparse
import json
import sys

SYNC = (0xB5, 0xEB)

# The compact control frame is a separate, fixed 12-byte broadcast.  It shares
# the CRC definition with the legacy frame but nothing else: no type/version
# byte, no node byte, no length, no poll.  A distinct second sync byte keeps the
# two formats from ever being mistaken for one another on the wire.
COMPACT_SYNC = (0xB5, 0xEC)
COMPACT_FRAME_LEN = 12
COMPACT_CRC_SPAN = 8            # seq(1) flags(1) thr[6] -- every semantic byte
COMPACT_FLAG_ARM = 0x01
COMPACT_FLAG_BRAKE = 0x02
COMPACT_FLAG_DIR_REV = 0x04
COMPACT_FLAG_RESERVED = 0xF8

# Maintenance/update channel (docs/ESC_BUS_PROTOCOL.md §6.4).  A separate type
# range on purpose: a decoder dispatches on TYPE, so a maintenance frame can
# never be read as a throttle snapshot.  Values are fixed here and asserted
# byte-for-byte by both implementations' host tests.
MAINT = {
    "MAINT_LOCK": 0x08,
    "MAINT_HELLO": 0x09,
    "MAINT_ENTER": 0x0A,
    "MAINT_ERASE": 0x0B,
    "MAINT_DATA": 0x0C,
    "MAINT_VERIFY": 0x0D,
    "MAINT_RUN": 0x0E,
    "MAINT_ABORT": 0x0F,
    "MAINT_EXIT": 0x10,
    "MAINT_ACK": 0x11,
}

MAINT_STATUS = {
    "ACCEPTED": 0x00,
    "CRC_MATCHED": 0x01,
    "VERIFIED": 0x02,
    "COMMITTED": 0x03,
    "ERR_KIND": 0x10,
    "ERR_NODE": 0x11,
    "ERR_UID": 0x12,
    "ERR_STATE": 0x13,
    "ERR_NONCE": 0x14,
    "ERR_TOKEN": 0x15,
    "ERR_SEQUENCE": 0x16,
    "ERR_OFFSET": 0x17,
    "ERR_LENGTH": 0x18,
    "ERR_RANGE": 0x19,
    "ERR_CRC": 0x1A,
    "ERR_MANIFEST": 0x1B,
}

# Shared sample identity for the corpus.  The UID is deliberately not a real
# chip id: these bytes are a wire-format fixture, not a device record.
MAINT_NODE = 3
MAINT_UID = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]
MAINT_TOKEN = 0x0102
MAINT_NONCE = 0x1234
MAINT_IMAGE_LENGTH = 0xE600          # ESCUPDATE_MAX_IMAGE_BYTES
MAINT_IMAGE_CRC32 = 0xCBF43926       # CRC32/ISO-HDLC("123456789")
MAINT_ACK_UID = [0x00] * 7           # zero unless the request is HELLO/ENTER

MAINT_DATA_MAX_CHUNK = 22            # ESCUPDATE_MAX_CHUNK_BYTES
MAINT_DATA_HEADER_LEN = 8            # token(2) sequence(2) offset(3) chunk_len(1)
MAINT_ACK_LEN = 14                   # request status node request_seq series token(2) uid(7)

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
TYPES.update(MAINT)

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


def le24(value: int) -> list[int]:
    return [value & 0xFF, (value >> 8) & 0xFF, (value >> 16) & 0xFF]


def le32(value: int) -> list[int]:
    return [value & 0xFF, (value >> 8) & 0xFF, (value >> 16) & 0xFF, (value >> 24) & 0xFF]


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


def build_compact_frame(seq: int, flags: int, thr: list[int]) -> bytes:
    """12-byte fixed control broadcast: SYNC2 SEQ FLAGS THR6 CRC2."""
    if not 0 <= seq <= 0xFF:
        raise ValueError("seq out of range")
    if not 0 <= flags <= 0xFF:
        raise ValueError("flags out of range")
    if flags & COMPACT_FLAG_RESERVED:
        raise ValueError("reserved flags must be zero")
    if len(thr) != 6 or any(not 0 <= value <= 0xFF for value in thr):
        raise ValueError("throttle slots must be six bytes")
    body = bytes([seq, flags] + list(thr))
    crc = crc16_ccitt_false(body)
    return bytes(COMPACT_SYNC) + body + bytes([(crc >> 8) & 0xFF, crc & 0xFF])


def parse_compact_frame(frame: bytes) -> tuple[int, int, bytes]:
    """Strict compact decoder.  Raises on anything the firmware must reject."""
    if len(frame) != COMPACT_FRAME_LEN:
        raise ValueError("wrong compact length")
    if (frame[0], frame[1]) != COMPACT_SYNC:
        raise ValueError("bad compact sync")
    if frame[3] & COMPACT_FLAG_RESERVED:
        raise ValueError("reserved flags must be zero")
    body = frame[2:2 + COMPACT_CRC_SPAN]
    want = (frame[COMPACT_FRAME_LEN - 2] << 8) | frame[COMPACT_FRAME_LEN - 1]
    if crc16_ccitt_false(body) != want:
        raise ValueError("bad compact crc")
    return frame[2], frame[3], bytes(frame[4:10])


def build_maint_frame(msg_type: str, src: int, dst: int, seq: int, payload: list[int]) -> bytes:
    """Maintenance frames use the same envelope; only the type range is new."""
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("maintenance payload too long")
    return build_frame(msg_type, src, dst, seq, payload)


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

# label, seq, flags, thr[0..5].  Chosen to pin the boundaries the two
# implementations can get wrong: a mid slot, all slots, the reserved-flag mask
# and a sequence value one short of the wrap.
COMPACT_CORPUS = [
    ("compact CTRL 50% node3, ARM", 0x10, COMPACT_FLAG_ARM, [0, 0, 128, 0, 0, 0]),
    ("compact CTRL disarmed", 0x11, 0x00, [0, 0, 0, 0, 0, 0]),
    ("compact CTRL all slots, ARM+BRAKE+DIR_REV", 0x12,
     COMPACT_FLAG_ARM | COMPACT_FLAG_BRAKE | COMPACT_FLAG_DIR_REV, [255] * 6),
    ("compact CTRL slot edges, ARM, seq 0xFF", 0xFF, COMPACT_FLAG_ARM, [1, 2, 3, 4, 5, 6]),
]


# --------------------------------------------------------------------------
# Maintenance payload builders.  Written from the field tables in §6.4, not from
# either implementation, so a shared bug has to be made twice.
# --------------------------------------------------------------------------

def maint_lock(node: int) -> list[int]:
    return [node]


def maint_hello(node: int, uid: list[int]) -> list[int]:
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    return [node] + list(uid)


def maint_enter(node: int, uid: list[int], nonce: int) -> list[int]:
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    return [node] + list(uid) + le16(nonce)


def maint_erase(token: int, image_length: int, image_crc32: int) -> list[int]:
    return le16(token) + le16(image_length) + le32(image_crc32)


def maint_data(token: int, sequence: int, offset: int, chunk: list[int]) -> list[int]:
    if not 1 <= len(chunk) <= MAINT_DATA_MAX_CHUNK:
        raise ValueError("chunk length must be 1..%d" % MAINT_DATA_MAX_CHUNK)
    if not 0 <= offset <= 0xFFFFFF:
        raise ValueError("offset must fit 24 bits")
    return (le16(token) + le16(sequence) + le24(offset)
            + [len(chunk)] + list(chunk))


def maint_token(token: int) -> list[int]:
    return le16(token)


def maint_ack(request: str, status: str, node: int, request_seq: int,
              series: int, token: int, uid: list[int]) -> list[int]:
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    return ([MAINT[request], MAINT_STATUS[status], node, request_seq, series]
            + le16(token) + list(uid))


def parse_maint_payload(type_name: str, payload: list[int]) -> dict:
    """Strict decoder for the maintenance payloads, from the document tables."""
    data = bytes(payload)
    out: dict = {}
    if type_name == "MAINT_LOCK":
        if len(data) != 1:
            raise ValueError("lock length")
        out["node"] = data[0]
    elif type_name in ("MAINT_HELLO", "MAINT_ENTER"):
        want = 8 if type_name == "MAINT_HELLO" else 10
        if len(data) != want:
            raise ValueError("identity length")
        out["node"] = data[0]
        out["uid"] = data[1:8]
        if type_name == "MAINT_ENTER":
            out["nonce"] = data[8] | (data[9] << 8)
    elif type_name == "MAINT_ERASE":
        if len(data) != 8:
            raise ValueError("erase length")
        out["token"] = data[0] | (data[1] << 8)
        out["image_length"] = data[2] | (data[3] << 8)
        out["image_crc32"] = (data[4] | (data[5] << 8)
                              | (data[6] << 16) | (data[7] << 24))
    elif type_name == "MAINT_DATA":
        if len(data) < MAINT_DATA_HEADER_LEN:
            raise ValueError("data header length")
        chunk_len = data[7]
        if not 1 <= chunk_len <= MAINT_DATA_MAX_CHUNK:
            raise ValueError("chunk length")
        if len(data) != MAINT_DATA_HEADER_LEN + chunk_len:
            raise ValueError("data length/disagrees with chunk_len")
        out["token"] = data[0] | (data[1] << 8)
        out["sequence"] = data[2] | (data[3] << 8)
        out["offset"] = data[4] | (data[5] << 8) | (data[6] << 16)
        out["chunk_len"] = chunk_len
        out["chunk"] = data[MAINT_DATA_HEADER_LEN:]
    elif type_name in ("MAINT_VERIFY", "MAINT_RUN"):
        if len(data) != 2:
            raise ValueError("token length")
        out["token"] = data[0] | (data[1] << 8)
    elif type_name in ("MAINT_ABORT", "MAINT_EXIT"):
        if data:
            raise ValueError("empty length")
    elif type_name == "MAINT_ACK":
        if len(data) != MAINT_ACK_LEN:
            raise ValueError("ack length")
        out["request"] = data[0]
        out["status"] = data[1]
        out["node"] = data[2]
        out["request_seq"] = data[3]
        out["series"] = data[4]
        out["token"] = data[5] | (data[6] << 8)
        out["uid"] = data[7:14]
    else:
        raise ValueError("unknown maintenance type %s" % type_name)
    return out


def maint_fields(decoded: dict) -> str:
    """One-line field summary for the document table."""
    parts = []
    for key in ("node", "uid", "nonce", "token", "image_length", "image_crc32",
                "sequence", "offset", "chunk_len", "chunk",
                "request", "status", "request_seq", "series"):
        if key not in decoded:
            continue
        value = decoded[key]
        if isinstance(value, (bytes, list)):
            parts.append("%s=%s" % (key, hex_bytes(bytes(value))))
        elif key in ("nonce", "token", "sequence"):
            parts.append("%s=0x%04X" % (key, value))
        elif key == "offset":
            parts.append("%s=0x%06X" % (key, value))
        elif key == "image_length":
            parts.append("%s=0x%04X" % (key, value))
        elif key in ("image_crc32", "request", "status", "request_seq", "series",
                     "node", "chunk_len"):
            parts.append("%s=0x%02X" % (key, value))
        else:
            parts.append("%s=%s" % (key, value))
    return ", ".join(parts)


# label, type, src, dst, seq, payload
MAINT_CORPUS = [
    ("MAINT_LOCK node3", "MAINT_LOCK", FC, MAINT_NODE, 0x50, maint_lock(MAINT_NODE)),
    ("MAINT_HELLO node3", "MAINT_HELLO", FC, MAINT_NODE, 0x51,
     maint_hello(MAINT_NODE, MAINT_UID)),
    ("MAINT_ENTER node3", "MAINT_ENTER", FC, MAINT_NODE, 0x52,
     maint_enter(MAINT_NODE, MAINT_UID, MAINT_NONCE)),
    ("MAINT_ERASE node3", "MAINT_ERASE", FC, MAINT_NODE, 0x53,
     maint_erase(MAINT_TOKEN, MAINT_IMAGE_LENGTH, MAINT_IMAGE_CRC32)),
    ("MAINT_DATA node3 4 bytes at 0", "MAINT_DATA", FC, MAINT_NODE, 0x54,
     maint_data(MAINT_TOKEN, 0x0001, 0x000000, [0xDE, 0xAD, 0xBE, 0xEF])),
    ("MAINT_DATA node3 22 bytes at 0xE5EA", "MAINT_DATA", FC, MAINT_NODE, 0x55,
     maint_data(MAINT_TOKEN, 0x0002, 0xE5EA, list(range(1, 23)))),
    ("MAINT_VERIFY node3", "MAINT_VERIFY", FC, MAINT_NODE, 0x56,
     maint_token(MAINT_TOKEN)),
    ("MAINT_RUN node3", "MAINT_RUN", FC, MAINT_NODE, 0x57,
     maint_token(MAINT_TOKEN)),
    ("MAINT_ABORT node3", "MAINT_ABORT", FC, MAINT_NODE, 0x58, []),
    ("MAINT_EXIT node3", "MAINT_EXIT", FC, MAINT_NODE, 0x59, []),
    ("MAINT_ACK lock accepted", "MAINT_ACK", MAINT_NODE, FC, 0x5A,
     maint_ack("MAINT_LOCK", "ACCEPTED", MAINT_NODE, 0x50, 0x00, 0x0000, MAINT_ACK_UID)),
    ("MAINT_ACK hello ok", "MAINT_ACK", MAINT_NODE, FC, 0x5B,
     maint_ack("MAINT_HELLO", "ACCEPTED", MAINT_NODE, 0x51, 0x00, 0x0000, MAINT_UID)),
    ("MAINT_ACK enter ok", "MAINT_ACK", MAINT_NODE, FC, 0x5C,
     maint_ack("MAINT_ENTER", "ACCEPTED", MAINT_NODE, 0x52, 0x00, MAINT_TOKEN, MAINT_UID)),
    ("MAINT_ACK verify crc matched", "MAINT_ACK", MAINT_NODE, FC, 0x5D,
     maint_ack("MAINT_VERIFY", "CRC_MATCHED", MAINT_NODE, 0x56, 0x00, MAINT_TOKEN, MAINT_ACK_UID)),
    ("MAINT_ACK verify verified", "MAINT_ACK", MAINT_NODE, FC, 0x5E,
     maint_ack("MAINT_VERIFY", "VERIFIED", MAINT_NODE, 0x56, 0x00, MAINT_TOKEN, MAINT_ACK_UID)),
    ("MAINT_ACK data accepted", "MAINT_ACK", MAINT_NODE, FC, 0x5F,
     maint_ack("MAINT_DATA", "ACCEPTED", MAINT_NODE, 0x54, 0x01, MAINT_TOKEN, MAINT_ACK_UID)),
    ("MAINT_ACK run committed", "MAINT_ACK", MAINT_NODE, FC, 0x60,
     maint_ack("MAINT_RUN", "COMMITTED", MAINT_NODE, 0x57, 0x00, MAINT_TOKEN, MAINT_ACK_UID)),
    ("MAINT_ACK data token error", "MAINT_ACK", MAINT_NODE, FC, 0x61,
     maint_ack("MAINT_DATA", "ERR_TOKEN", MAINT_NODE, 0x54, 0x01, 0x0000, MAINT_ACK_UID)),
]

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

    print("### Compact frame corpus (baud %d, %d wire bits/byte = %.1f us per byte)\n"
          % (BAUD, BITS_PER_BYTE, us))
    print("| frame | bytes | len | wire time |")
    print("|---|---|---|---|")
    for label, seq, flags, thr in COMPACT_CORPUS:
        frame = build_compact_frame(seq, flags, thr)
        print("| %s | `%s` | %d | %.0f us |"
              % (label, hex_bytes(frame), len(frame), len(frame) * us))
    print()

    print("### Compact round-trip decode\n")
    print("| frame | seq | flags | thr |")
    print("|---|---|---|---|")
    for label, seq, flags, thr in COMPACT_CORPUS:
        frame = build_compact_frame(seq, flags, thr)
        got_seq, got_flags, got_thr = parse_compact_frame(frame)
        assert got_seq == seq and got_flags == flags and list(got_thr) == thr
        print("| %s | `0x%02X` | `0x%02X` | `%s` |"
              % (label, got_seq, got_flags, hex_bytes(got_thr)))
    print()

    print("### Maintenance frame corpus (baud %d, %d wire bits/byte = %.1f us per byte)\n"
          % (BAUD, BITS_PER_BYTE, us))
    print("| frame | bytes | len | wire time |")
    print("|---|---|---|---|")
    for label, msg_type, src, dst, seq, payload in MAINT_CORPUS:
        frame = build_maint_frame(msg_type, src, dst, seq, payload)
        print("| %s | `%s` | %d | %.0f us |"
              % (label, hex_bytes(frame), len(frame), len(frame) * us))
    print()

    print("### Maintenance round-trip decode\n")
    print("| frame | type | src | dst | seq | fields |")
    print("|---|---|---|---|---|---|")
    for label, msg_type, src, dst, seq, payload in MAINT_CORPUS:
        frame = build_maint_frame(msg_type, src, dst, seq, payload)
        t, s, d, q, p = parse_frame(frame)
        assert t == TYPES[msg_type] and s == src and d == dst and q == seq
        assert p == bytes(payload)
        decoded = parse_maint_payload(msg_type, list(p))
        print("| %s | `0x%02X` | %d | `0x%X` | `0x%02X` | %s |"
              % (label, t, s, d, q, maint_fields(decoded)))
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

    print("### Compact control budget (broadcast only, no reply)\n")
    print("| format | us/byte | compact CTRL (12 B) | legacy CTRL (16 B) | saving |")
    print("|---|---|---|---|---|")
    for bits, label in ((BITS_8N1, "8N1 (mode 1)"), (BITS_8O1, "8-O-1 (mode 3)")):
        u = byte_us(bits)
        print("| %s | %.1f | %.0f us | %.0f us | %.0f us |"
              % (label, u, COMPACT_FRAME_LEN * u, 16 * u, (16 - COMPACT_FRAME_LEN) * u))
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
    for label, seq, flags, thr in COMPACT_CORPUS:
        frame = build_compact_frame(seq, flags, thr)
        parse_compact_frame(frame)
        print("%-44s %2d B %5.0f us  %s"
              % (label, len(frame), len(frame) * us, hex_bytes(frame)))
    print()
    print("throttle quantisation (PWM -> byte -> PWM):")
    for pwm in (1000, 1100, 1250, 1500, 1750, 2000, 2100):
        byte = throttle_to_byte(pwm)
        print("  %4d -> %3d -> %4d us" % (pwm, byte, throttle_from_byte(byte)))


def emit_json() -> None:
    """Machine-readable corpus shared by both repositories' host tests."""
    legacy = []
    for label, msg_type, src, dst, seq, payload in CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        parse_frame(frame)
        legacy.append({"label": label, "bytes": list(frame), "len": len(frame),
                       "wire_us": round(len(frame) * byte_us())})
    compact = []
    for label, seq, flags, thr in COMPACT_CORPUS:
        frame = build_compact_frame(seq, flags, thr)
        parse_compact_frame(frame)
        compact.append({"label": label, "bytes": list(frame), "len": len(frame),
                        "seq": seq, "flags": flags, "thr": thr,
                        "wire_us": round(len(frame) * byte_us())})
    maint = []
    for label, msg_type, src, dst, seq, payload in MAINT_CORPUS:
        frame = build_maint_frame(msg_type, src, dst, seq, payload)
        parse_frame(frame)
        decoded = parse_maint_payload(msg_type, list(payload))
        maint.append({"label": label, "type": TYPES[msg_type], "src": src, "dst": dst,
                      "seq": seq, "bytes": list(frame), "len": len(frame),
                      "wire_us": round(len(frame) * byte_us()),
                      "fields": {k: (list(v) if isinstance(v, (bytes, list)) else v)
                                 for k, v in decoded.items()}})
    json.dump({
        "crc_selftest": {"123456789": crc16_ccitt_false(b"123456789"),
                         "0001020304050607": crc16_ccitt_false(bytes(range(8)))},
        "baud": BAUD,
        "bits_per_byte": BITS_PER_BYTE,
        "legacy": legacy,
        "compact": compact,
        "maint": maint,
    }, sys.stdout, indent=2)
    sys.stdout.write("\n")


def emit_c() -> None:
    """C header consumed by the flight-controller and ESC host tests.

    Emitting C from the same generator both sides already use is what makes the
    cross test real: neither test tree owns a copy of the wire format.
    """
    longest = max(len(build_frame(t, s, d, q, p)) for _, t, s, d, q, p in CORPUS)
    print("/* generated by tools/escbus/gen_vectors.py --emit-c; do not edit */")
    print("#ifndef ESCBUS_GENERATED_VECTORS_H")
    print("#define ESCBUS_GENERATED_VECTORS_H")
    print("#define ESCBUS_GEN_COMPACT_LEN %du" % COMPACT_FRAME_LEN)
    print("#define ESCBUS_GEN_COMPACT_COUNT %du" % len(COMPACT_CORPUS))
    print("#define ESCBUS_GEN_LEGACY_COUNT %du" % len(CORPUS))
    print("#define ESCBUS_GEN_LEGACY_MAX_LEN %du" % longest)
    print("#define ESCBUS_GEN_CRC_SELFTEST 0x%04Xu" % crc16_ccitt_false(b"123456789"))
    print("#define ESCBUS_GEN_CRC_SELFTEST2 0x%04Xu" % crc16_ccitt_false(bytes(range(8))))
    print()
    print("static const unsigned char escbus_gen_compact[%d][%d] = {"
          % (len(COMPACT_CORPUS), COMPACT_FRAME_LEN))
    for _, seq, flags, thr in COMPACT_CORPUS:
        frame = build_compact_frame(seq, flags, thr)
        print("    { %s }," % ", ".join("0x%02X" % b for b in frame))
    print("};")
    print("static const unsigned char escbus_gen_compact_seq[%d] = { %s };"
          % (len(COMPACT_CORPUS), ", ".join("0x%02X" % s for _, s, _, _ in COMPACT_CORPUS)))
    print("static const unsigned char escbus_gen_compact_flags[%d] = { %s };"
          % (len(COMPACT_CORPUS), ", ".join("0x%02X" % f for _, _, f, _ in COMPACT_CORPUS)))
    print("static const unsigned char escbus_gen_compact_thr[%d][6] = {"
          % len(COMPACT_CORPUS))
    for _, _, _, thr in COMPACT_CORPUS:
        print("    { %s }," % ", ".join("0x%02X" % b for b in thr))
    print("};")
    print()
    print("static const unsigned char escbus_gen_legacy[%d][%d] = {"
          % (len(CORPUS), longest))
    for _, msg_type, src, dst, seq, payload in CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        padded = list(frame) + [0] * (longest - len(frame))
        print("    { %s }," % ", ".join("0x%02X" % b for b in padded))
    print("};")
    print("static const unsigned char escbus_gen_legacy_len[%d] = { %s };"
          % (len(CORPUS),
             ", ".join(str(len(build_frame(t, s, d, q, p)))
                       for _, t, s, d, q, p in CORPUS)))
    print()

    maint_max = max(len(build_maint_frame(t, s, d, q, p))
                    for _, t, s, d, q, p in MAINT_CORPUS)
    maint_max_payload = max(len(p) for _, _, _, _, _, p in MAINT_CORPUS)
    print("#define ESCBUS_GEN_MAINT_COUNT %du" % len(MAINT_CORPUS))
    print("#define ESCBUS_GEN_MAINT_MAX_LEN %du" % maint_max)
    print("#define ESCBUS_GEN_MAINT_MAX_PAYLOAD %du" % maint_max_payload)
    print("#define ESCBUS_GEN_MAINT_NODE %du" % MAINT_NODE)
    print("#define ESCBUS_GEN_MAINT_TOKEN 0x%04Xu" % MAINT_TOKEN)
    print("#define ESCBUS_GEN_MAINT_NONCE 0x%04Xu" % MAINT_NONCE)
    print("#define ESCBUS_GEN_MAINT_IMAGE_LENGTH 0x%04Xu" % MAINT_IMAGE_LENGTH)
    print("#define ESCBUS_GEN_MAINT_IMAGE_CRC 0x%08Xul" % MAINT_IMAGE_CRC32)
    print("#define ESCBUS_GEN_MAINT_DATA_CHUNK_MAX %du" % MAINT_DATA_MAX_CHUNK)
    print("static const unsigned char escbus_gen_maint_uid[7] = { %s };"
          % ", ".join("0x%02X" % b for b in MAINT_UID))
    print("static const unsigned char escbus_gen_maint[%d][%d] = {"
          % (len(MAINT_CORPUS), maint_max))
    for _, msg_type, src, dst, seq, payload in MAINT_CORPUS:
        frame = build_maint_frame(msg_type, src, dst, seq, payload)
        padded = list(frame) + [0] * (maint_max - len(frame))
        print("    { %s }," % ", ".join("0x%02X" % b for b in padded))
    print("};")
    print("static const unsigned char escbus_gen_maint_len[%d] = { %s };"
          % (len(MAINT_CORPUS),
             ", ".join(str(len(build_maint_frame(t, s, d, q, p)))
                       for _, t, s, d, q, p in MAINT_CORPUS)))
    print("static const unsigned char escbus_gen_maint_type[%d] = { %s };"
          % (len(MAINT_CORPUS),
             ", ".join("0x%02X" % TYPES[t] for _, t, _, _, _, _ in MAINT_CORPUS)))
    print("static const unsigned char escbus_gen_maint_seq[%d] = { %s };"
          % (len(MAINT_CORPUS),
             ", ".join("0x%02X" % q for _, _, _, _, q, _ in MAINT_CORPUS)))
    print("static const unsigned char escbus_gen_maint_src[%d] = { %s };"
          % (len(MAINT_CORPUS),
             ", ".join("0x%02X" % s for _, _, s, _, _, _ in MAINT_CORPUS)))
    print("static const unsigned char escbus_gen_maint_dst[%d] = { %s };"
          % (len(MAINT_CORPUS),
             ", ".join("0x%02X" % d for _, _, _, d, _, _ in MAINT_CORPUS)))
    print("static const unsigned char escbus_gen_maint_payload[%d][%d] = {"
          % (len(MAINT_CORPUS), maint_max_payload))
    for _, _, _, _, _, payload in MAINT_CORPUS:
        padded = list(payload) + [0] * (maint_max_payload - len(payload))
        print("    { %s }," % ", ".join("0x%02X" % b for b in padded))
    print("};")
    print("static const unsigned char escbus_gen_maint_payload_len[%d] = { %s };"
          % (len(MAINT_CORPUS),
             ", ".join(str(len(p)) for _, _, _, _, _, p in MAINT_CORPUS)))
    print()
    print("#endif /* ESCBUS_GENERATED_VECTORS_H */")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--markdown", action="store_true",
                        help="emit markdown tables instead of plain text")
    parser.add_argument("--json", action="store_true",
                        help="emit the machine-readable corpus")
    parser.add_argument("--emit-c", action="store_true",
                        help="emit a C header of the corpus for the host tests")
    args = parser.parse_args()
    if args.markdown:
        emit_markdown()
    elif args.json:
        emit_json()
    elif args.emit_c:
        emit_c()
    else:
        emit_text()
    return 0


if __name__ == "__main__":
    sys.exit(main())
