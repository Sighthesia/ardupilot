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
import binascii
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
    "ERR_DECLARATION": 0x1C,
    "ERR_IO": 0x1D,
}

# Node provisioning (docs/ESC_BUS_PROTOCOL.md §6.5).  A third type range: the
# whole point is that a node without an identity cannot be addressed, so these
# frames are broadcast from the flight controller and answered to it.
PROV = {
    "PROV_DISCOVER": 0x12,
    "PROV_ANNOUNCE": 0x13,
    "PROV_IDENTIFY": 0x14,
    "PROV_ASSIGN": 0x15,
    "PROV_ACK": 0x16,
}

PROV_STATUS = {
    "OK": 0,
    "ERR_ARG": 1,
    "ERR_STATE": 2,
    "ERR_FLASH": 3,
}

# The unassigned node's source address on the wire.
UNASSIGNED = 0x0E

# Slot ranges and modes, fixed by §6.5.
PROV_SLOT_MIN = 1
PROV_SLOT_MAX = 32
PROV_SLOT_MS_MIN = 1
PROV_SLOT_MS_MAX = 20
PROV_DURATION_MIN = 1
PROV_DURATION_MAX = 50
PROV_MODE_BOOTLOADER = 1
PROV_MODE_BOOTAPP = 2

PROV_DISCOVER_LEN = 4
PROV_ANNOUNCE_LEN = 10
PROV_IDENTIFY_LEN = 9
PROV_ASSIGN_LEN = 9
PROV_ACK_LEN = 11

# Shared sample identity for the corpus.  The UID is deliberately not a real
# chip id: these bytes are a wire-format fixture, not a device record.
MAINT_NODE = 3
MAINT_UID = [0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77]
MAINT_TOKEN = 0x0102
MAINT_NONCE = 0x1234
MAINT_IMAGE_CRC32 = 0xCBF43926       # CRC32/ISO-HDLC("123456789")
MAINT_ACK_UID = [0x00] * 7           # zero unless the request is HELLO/ENTER

MAINT_DATA_MAX_CHUNK = 22            # ESCUPDATE_MAX_CHUNK_BYTES
MAINT_DATA_HEADER_LEN = 8            # token(2) sequence(2) offset(3) chunk_len(1)
MAINT_ACK_LEN = 14                   # request status node request_seq series token(2) uid(7)

# G6 v2 ERASE declaration.  The image length is the number of bytes between
# the approved origin and APP_LIMIT, and the identity record at +0x200 ends at
# +0x210, so 0x210 is the smallest image that can carry it.
MAINT_ERASE_LEN = 14                 # token(2) len(2) crc32(4) origin(4) abi(2)
MAINT_IMAGE_LENGTH_MIN = 0x210       # 0x200 identity offset + 16-byte record
MAINT_IMAGE_LENGTH_MAX = 0xA600      # ESCUPDATE_APP_LIMIT - ESCUPDATE_APP_ORIGIN
MAINT_IMAGE_LENGTH = MAINT_IMAGE_LENGTH_MAX  # corpus sample length
MAINT_IMAGE_ORIGIN = 0xFF5000        # approved application origin
MAINT_IMAGE_ABI = 1                  # image/layout ABI, distinct from manifest ABI

# G6 v2 records.  The manifest is not a wire frame; these vectors pin the
# encoding both implementations must produce before the commit field is
# written and after it has been read back.
IDENTITY_OFFSET = 0x200
IDENTITY_LEN = 16
IDENTITY_MAGIC = 0x52494241          # wire bytes 41 42 49 52 ("ABIR")
IDENTITY_FORMAT = 1
MANIFEST_LEN = 24
MANIFEST_MAGIC = 0x314D4241          # wire bytes 41 42 4D 31 ("ABM1")
MANIFEST_ABI = 2
MANIFEST_COMMIT = 0xA55A             # wire bytes 5A A5
MANIFEST_PENDING = 0xFFFF
MANIFEST_COMMIT_OFFSET = 22

# Independent synthetic fixture from G6_BYTE_CONTRACT_DRAFT.md §4.  The
# formal application origin stays 0xFF5000; 0xFF3800 appears only here so the
# record can be checked without pretending the origin decision is open.
G6_VECTOR_ORIGIN = 0xFF3800
G6_VECTOR_IMAGE_LENGTH = 17110
G6_VECTOR_GENERATION = 7
G6_VECTOR_RESET = [0x02, 0x38, 0x03, 0x00]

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
TYPES.update(PROV)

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


def crc32_iso_hdlc(data: bytes) -> int:
    """CRC32/ISO-HDLC, the CRC used by the manifest and identity records."""
    return binascii.crc32(data) & 0xFFFFFFFF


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


def maint_erase(token: int, image_length: int, image_crc32: int,
                image_origin: int, image_abi: int) -> list[int]:
    if not MAINT_IMAGE_LENGTH_MIN <= image_length <= MAINT_IMAGE_LENGTH_MAX:
        raise ValueError("image_length outside the 0x210..0xA600 gate")
    if image_origin != MAINT_IMAGE_ORIGIN:
        raise ValueError("image_origin is not the approved origin")
    if image_abi != MAINT_IMAGE_ABI:
        raise ValueError("image_abi is not the approved image ABI")
    return (le16(token) + le16(image_length) + le32(image_crc32)
            + le32(image_origin) + le16(image_abi))


def identity_record(origin: int = G6_VECTOR_ORIGIN,
                    image_abi: int = MAINT_IMAGE_ABI) -> list[int]:
    """16-byte BootApp identity record at APP_ORIGIN + 0x200."""
    body = (le32(IDENTITY_MAGIC) + [IDENTITY_FORMAT, 0]
            + le16(image_abi) + le32(origin))
    if len(body) != IDENTITY_LEN - 4:
        raise ValueError("identity body length")
    return body + le32(crc32_iso_hdlc(bytes(body)))


def synthetic_image() -> bytes:
    """The contract's independent image fixture, with its identity record."""
    image = bytearray(b"\xFF" * G6_VECTOR_IMAGE_LENGTH)
    image[0:len(G6_VECTOR_RESET)] = bytes(G6_VECTOR_RESET)
    image[IDENTITY_OFFSET:IDENTITY_OFFSET + IDENTITY_LEN] = bytes(
        identity_record(G6_VECTOR_ORIGIN, MAINT_IMAGE_ABI))
    return bytes(image)


def manifest_record(image: bytes, commit: int,
                    origin: int = G6_VECTOR_ORIGIN,
                    image_abi: int = MAINT_IMAGE_ABI) -> list[int]:
    """24-byte G6 v2 manifest record.  commit is the last two bytes."""
    body = (le32(MANIFEST_MAGIC) + le16(MANIFEST_ABI) + le16(len(image))
            + le32(crc32_iso_hdlc(image)) + le16(G6_VECTOR_GENERATION)
            + le32(origin) + le16(image_abi) + le16(0))
    if len(body) != MANIFEST_COMMIT_OFFSET:
        raise ValueError("manifest body length")
    return body + le16(commit)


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


# ---- node provisioning builders (§6.5) ----
# The shared identity fixture.  Same bytes as the maintenance corpus on purpose:
# one device answers both channels.
PROV_UID = MAINT_UID
PROV_SEED = 0x1234
PROV_SLOT_COUNT = 6
PROV_SLOT_MS = 3
PROV_DURATION_100MS = 5      # 500 ms of identification blink
PROV_NEW_NODE = 4
PROV_ANNOUNCE_MODE = 1       # the loader


def prov_discover(seed: int, slot_count: int, slot_ms: int) -> list[int]:
    if not PROV_SLOT_MIN <= slot_count <= PROV_SLOT_MAX:
        raise ValueError("slot_count outside 1..32")
    if not PROV_SLOT_MS_MIN <= slot_ms <= PROV_SLOT_MS_MAX:
        raise ValueError("slot_ms outside 1..20")
    return le16(seed) + [slot_count, slot_ms]


def prov_announce(uid: list[int], current_node: int, mode: int) -> list[int]:
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    if current_node != 0 and not 1 <= current_node <= 6:
        raise ValueError("current_node must be 0 or 1..6")
    if mode not in (PROV_MODE_BOOTLOADER, PROV_MODE_BOOTAPP):
        raise ValueError("mode must be 1 (Bootloader) or 2 (BootApp)")
    return list(uid) + [current_node, mode, 0]


def prov_identify(uid: list[int], duration_100ms: int) -> list[int]:
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    if not PROV_DURATION_MIN <= duration_100ms <= PROV_DURATION_MAX:
        raise ValueError("duration_100ms outside 1..50")
    return list(uid) + [duration_100ms, 0]


def prov_assign(uid: list[int], new_node: int) -> list[int]:
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    if not 1 <= new_node <= 6:
        raise ValueError("new_node outside 1..6")
    return list(uid) + [new_node, 0]


def prov_ack(request: str, status: str, request_seq: int, uid: list[int],
             assigned_node: int) -> list[int]:
    if request not in ("PROV_IDENTIFY", "PROV_ASSIGN"):
        raise ValueError("only IDENTIFY and ASSIGN are acknowledged")
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    if assigned_node != 0 and not 1 <= assigned_node <= 6:
        raise ValueError("assigned_node must be 0 or 1..6")
    return ([PROV[request], PROV_STATUS[status], request_seq] + list(uid)
            + [assigned_node])


def prov_slot(uid: list[int], seed: int, slot_count: int) -> int:
    """§6.5 slot hash: crc16(uid[0..6], seed lo, seed hi) % slot_count."""
    if len(uid) != 7:
        raise ValueError("uid must be seven bytes")
    if slot_count < 1:
        raise ValueError("slot_count must be at least 1")
    return crc16_ccitt_false(bytes(list(uid) + le16(seed))) % slot_count


def prov_announce_delay_us(uid: list[int], seed: int, slot_count: int,
                           slot_ms: int) -> int:
    return prov_slot(uid, seed, slot_count) * slot_ms * 1000 + 1000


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
        if len(data) != MAINT_ERASE_LEN:
            raise ValueError("erase length")
        out["token"] = data[0] | (data[1] << 8)
        out["image_length"] = data[2] | (data[3] << 8)
        out["image_crc32"] = (data[4] | (data[5] << 8)
                              | (data[6] << 16) | (data[7] << 24))
        out["image_origin"] = (data[8] | (data[9] << 8)
                               | (data[10] << 16) | (data[11] << 24))
        out["image_abi"] = data[12] | (data[13] << 8)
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


def prov_fields(decoded: dict) -> str:
    """One-line field summary for the provisioning table."""
    parts = []
    for key in ("seed", "slot_count", "slot_ms", "uid", "current_node",
                "mode", "duration_100ms", "new_node", "request", "status",
                "request_seq", "assigned_node"):
        if key not in decoded:
            continue
        value = decoded[key]
        if isinstance(value, (bytes, list)):
            parts.append("%s=%s" % (key, hex_bytes(bytes(value))))
        elif key == "seed":
            parts.append("%s=0x%04X" % (key, value))
        elif key in ("slot_count", "slot_ms", "duration_100ms"):
            parts.append("%s=%d" % (key, value))
        else:
            parts.append("%s=0x%02X" % (key, value))
    return ", ".join(parts)


def parse_prov_payload(type_name: str, payload: list[int]) -> dict:
    """Strict decoder for the provisioning payloads, from the §6.5 tables."""
    data = bytes(payload)
    out: dict = {}
    if type_name == "PROV_DISCOVER":
        if len(data) != PROV_DISCOVER_LEN:
            raise ValueError("discover length")
        if not PROV_SLOT_MIN <= data[2] <= PROV_SLOT_MAX:
            raise ValueError("slot_count outside 1..32")
        if not PROV_SLOT_MS_MIN <= data[3] <= PROV_SLOT_MS_MAX:
            raise ValueError("slot_ms outside 1..20")
        out["seed"] = data[0] | (data[1] << 8)
        out["slot_count"] = data[2]
        out["slot_ms"] = data[3]
    elif type_name == "PROV_ANNOUNCE":
        if len(data) != PROV_ANNOUNCE_LEN:
            raise ValueError("announce length")
        if not any(data[0:7]):
            raise ValueError("uid must be nonzero")
        if data[7] != 0 and not 1 <= data[7] <= 6:
            raise ValueError("current_node must be 0 or 1..6")
        if data[8] not in (PROV_MODE_BOOTLOADER, PROV_MODE_BOOTAPP):
            raise ValueError("mode must be 1 or 2")
        if data[9] != 0:
            raise ValueError("reserved must be zero")
        out["uid"] = data[0:7]
        out["current_node"] = data[7]
        out["mode"] = data[8]
    elif type_name == "PROV_IDENTIFY":
        if len(data) != PROV_IDENTIFY_LEN:
            raise ValueError("identify length")
        if not any(data[0:7]):
            raise ValueError("uid must be nonzero")
        if not PROV_DURATION_MIN <= data[7] <= PROV_DURATION_MAX:
            raise ValueError("duration_100ms outside 1..50")
        if data[8] != 0:
            raise ValueError("reserved must be zero")
        out["uid"] = data[0:7]
        out["duration_100ms"] = data[7]
    elif type_name == "PROV_ASSIGN":
        if len(data) != PROV_ASSIGN_LEN:
            raise ValueError("assign length")
        if not any(data[0:7]):
            raise ValueError("uid must be nonzero")
        if not 1 <= data[7] <= 6:
            raise ValueError("new_node outside 1..6")
        if data[8] != 0:
            raise ValueError("reserved must be zero")
        out["uid"] = data[0:7]
        out["new_node"] = data[7]
    elif type_name == "PROV_ACK":
        if len(data) != PROV_ACK_LEN:
            raise ValueError("prov ack length")
        if data[0] not in (PROV["PROV_IDENTIFY"], PROV["PROV_ASSIGN"]):
            raise ValueError("only IDENTIFY and ASSIGN are acknowledged")
        if data[1] not in tuple(PROV_STATUS.values()):
            raise ValueError("unknown status")
        if not any(data[3:10]):
            raise ValueError("uid must be nonzero")
        if data[10] != 0 and not 1 <= data[10] <= 6:
            raise ValueError("assigned_node must be 0 or 1..6")
        out["request"] = data[0]
        out["status"] = data[1]
        out["request_seq"] = data[2]
        out["uid"] = data[3:10]
        out["assigned_node"] = data[10]
    else:
        raise ValueError("unknown provisioning type %s" % type_name)
    return out


def maint_fields(decoded: dict) -> str:
    """One-line field summary for the document table."""
    parts = []
    for key in ("node", "uid", "nonce", "token", "image_length", "image_crc32",
                "image_origin", "image_abi",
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
        elif key == "image_origin":
            parts.append("%s=0x%08X" % (key, value))
        elif key == "image_abi":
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
     maint_erase(MAINT_TOKEN, MAINT_IMAGE_LENGTH, MAINT_IMAGE_CRC32,
                 MAINT_IMAGE_ORIGIN, MAINT_IMAGE_ABI)),
    ("MAINT_DATA node3 4 bytes at 0", "MAINT_DATA", FC, MAINT_NODE, 0x54,
     maint_data(MAINT_TOKEN, 0x0001, 0x000000, [0xDE, 0xAD, 0xBE, 0xEF])),
    # The largest chunk starts at the last 22 bytes of the maximum image, so a
    # reader can check the end-of-image boundary without a second fixture.
    ("MAINT_DATA node3 22 bytes at 0xA5EA", "MAINT_DATA", FC, MAINT_NODE, 0x55,
     maint_data(MAINT_TOKEN, 0x0002, 0xA5EA, list(range(1, 23)))),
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

# label, type, src, dst, seq, payload
PROV_CORPUS = [
    ("PROV_DISCOVER seed 0x1234, 6 slots x 3 ms", "PROV_DISCOVER", FC,
     BROADCAST, 0x70, prov_discover(PROV_SEED, PROV_SLOT_COUNT, PROV_SLOT_MS)),
    ("PROV_ANNOUNCE unassigned, Bootloader", "PROV_ANNOUNCE", UNASSIGNED, FC,
     0x71, prov_announce(PROV_UID, 0, PROV_MODE_BOOTLOADER)),
    ("PROV_ANNOUNCE node 3, BootApp", "PROV_ANNOUNCE", MAINT_NODE, FC, 0x72,
     prov_announce(PROV_UID, MAINT_NODE, PROV_MODE_BOOTAPP)),
    ("PROV_IDENTIFY uid, 5 x 100 ms", "PROV_IDENTIFY", FC, BROADCAST, 0x73,
     prov_identify(PROV_UID, PROV_DURATION_100MS)),
    ("PROV_ASSIGN uid -> node 4", "PROV_ASSIGN", FC, BROADCAST, 0x74,
     prov_assign(PROV_UID, PROV_NEW_NODE)),
    ("PROV_ACK identify ok", "PROV_ACK", UNASSIGNED, FC, 0x75,
     prov_ack("PROV_IDENTIFY", "OK", 0x73, PROV_UID, 0)),
    ("PROV_ACK assign ok -> node 4", "PROV_ACK", PROV_NEW_NODE, FC, 0x76,
     prov_ack("PROV_ASSIGN", "OK", 0x74, PROV_UID, PROV_NEW_NODE)),
    ("PROV_ACK assign refused (armed)", "PROV_ACK", PROV_NEW_NODE, FC, 0x77,
     prov_ack("PROV_ASSIGN", "ERR_STATE", 0x74, PROV_UID, 0)),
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


def g6_vectors() -> dict:
    """The identity record and both manifest states for one synthetic image."""
    image = synthetic_image()
    return {
        "image": image,
        "image_origin": G6_VECTOR_ORIGIN,
        "image_length": len(image),
        "image_crc32": crc32_iso_hdlc(image),
        "identity": identity_record(G6_VECTOR_ORIGIN, MAINT_IMAGE_ABI),
        "manifest_pending": manifest_record(image, MANIFEST_PENDING),
        "manifest_committed": manifest_record(image, MANIFEST_COMMIT),
    }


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

    print("### Provisioning frame corpus (baud %d, %d wire bits/byte = %.1f us per byte)\n"
          % (BAUD, BITS_PER_BYTE, us))
    print("| frame | bytes | len | wire time |")
    print("|---|---|---|---|")
    for label, msg_type, src, dst, seq, payload in PROV_CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        print("| %s | `%s` | %d | %.0f us |"
              % (label, hex_bytes(frame), len(frame), len(frame) * us))
    print()

    print("### Provisioning round-trip decode\n")
    print("| frame | type | src | dst | seq | fields |")
    print("|---|---|---|---|---|---|")
    for label, msg_type, src, dst, seq, payload in PROV_CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        t, s, d, q, p = parse_frame(frame)
        assert t == TYPES[msg_type] and s == src and d == dst and q == seq
        assert p == bytes(payload)
        decoded = parse_prov_payload(msg_type, list(p))
        print("| %s | `0x%02X` | `0x%X` | `0x%X` | `0x%02X` | %s |"
              % (label, t, s, d, q, prov_fields(decoded)))
    print()

    print("### Provisioning slot hash (§6.5)\n")
    print("| uid | seed | slot_count | slot_ms | slot | announce delay |")
    print("|---|---|---|---|---|---|")
    for slot_count, slot_ms in ((PROV_SLOT_COUNT, PROV_SLOT_MS), (1, 20),
                                (32, 1)):
        slot = prov_slot(PROV_UID, PROV_SEED, slot_count)
        delay = prov_announce_delay_us(PROV_UID, PROV_SEED, slot_count, slot_ms)
        print("| `%s` | `0x%04X` | %d | %d | %d | %.0f us |"
              % (hex_bytes(bytes(PROV_UID)), PROV_SEED, slot_count, slot_ms,
                 slot, delay))
    print()

    g6 = g6_vectors()
    print("### G6 v2 identity and manifest vectors (synthetic origin 0x%08X)\n"
          % g6["image_origin"])
    print("| record | bytes | len |")
    print("|---|---|---|")
    print("| identity record @ origin+0x%X | `%s` | %d |"
          % (IDENTITY_OFFSET, hex_bytes(bytes(g6["identity"])), len(g6["identity"])))
    print("| manifest v2 pending | `%s` | %d |"
          % (hex_bytes(bytes(g6["manifest_pending"])), len(g6["manifest_pending"])))
    print("| manifest v2 committed | `%s` | %d |"
          % (hex_bytes(bytes(g6["manifest_committed"])), len(g6["manifest_committed"])))
    print()
    print("Synthetic image: origin 0x%08X, length %d, CRC32 0x%08X, generation %d.\n"
          % (g6["image_origin"], g6["image_length"], g6["image_crc32"],
             G6_VECTOR_GENERATION))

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
    for label, msg_type, src, dst, seq, payload in PROV_CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        parse_frame(frame)
        parse_prov_payload(msg_type, list(payload))
        print("%-46s %2d B %5.0f us  %s"
              % (label, len(frame), len(frame) * us, hex_bytes(frame)))
    print("prov slot (uid %s, seed 0x%04X, %d slots) = %d, delay %d us"
          % (hex_bytes(bytes(PROV_UID)), PROV_SEED, PROV_SLOT_COUNT,
             prov_slot(PROV_UID, PROV_SEED, PROV_SLOT_COUNT),
             prov_announce_delay_us(PROV_UID, PROV_SEED, PROV_SLOT_COUNT,
                                    PROV_SLOT_MS)))
    print()
    g6 = g6_vectors()
    print("G6 identity record (origin 0x%08X): %s"
          % (g6["image_origin"], hex_bytes(bytes(g6["identity"]))))
    print("G6 manifest pending             : %s"
          % hex_bytes(bytes(g6["manifest_pending"])))
    print("G6 manifest committed           : %s"
          % hex_bytes(bytes(g6["manifest_committed"])))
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
    prov = []
    for label, msg_type, src, dst, seq, payload in PROV_CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        parse_frame(frame)
        decoded = parse_prov_payload(msg_type, list(payload))
        prov.append({"label": label, "type": TYPES[msg_type], "src": src,
                     "dst": dst, "seq": seq, "bytes": list(frame),
                     "len": len(frame),
                     "wire_us": round(len(frame) * byte_us()),
                     "fields": {k: (list(v) if isinstance(v, (bytes, list)) else v)
                                for k, v in decoded.items()}})
    g6 = g6_vectors()
    json.dump({
        "crc_selftest": {"123456789": crc16_ccitt_false(b"123456789"),
                         "0001020304050607": crc16_ccitt_false(bytes(range(8)))},
        "baud": BAUD,
        "bits_per_byte": BITS_PER_BYTE,
        "legacy": legacy,
        "compact": compact,
        "maint": maint,
        "prov": prov,
        "prov_fixture": {
            "uid": PROV_UID,
            "seed": PROV_SEED,
            "slot_count": PROV_SLOT_COUNT,
            "slot_ms": PROV_SLOT_MS,
            "slot": prov_slot(PROV_UID, PROV_SEED, PROV_SLOT_COUNT),
            "announce_delay_us": prov_announce_delay_us(
                PROV_UID, PROV_SEED, PROV_SLOT_COUNT, PROV_SLOT_MS),
            "slot_count_32_slot": prov_slot(PROV_UID, PROV_SEED, 32),
        },
        "g6": {
            "app_origin": MAINT_IMAGE_ORIGIN,
            "image_abi": MAINT_IMAGE_ABI,
            "image_length_min": MAINT_IMAGE_LENGTH_MIN,
            "image_length_max": MAINT_IMAGE_LENGTH_MAX,
            "identity_offset": IDENTITY_OFFSET,
            "identity_len": IDENTITY_LEN,
            "identity": g6["identity"],
            "manifest_len": MANIFEST_LEN,
            "manifest_abi": MANIFEST_ABI,
            "manifest_commit_offset": MANIFEST_COMMIT_OFFSET,
            "manifest_pending": g6["manifest_pending"],
            "manifest_committed": g6["manifest_committed"],
            "synthetic_image": {
                "origin": g6["image_origin"],
                "length": g6["image_length"],
                "crc32": g6["image_crc32"],
                "generation": G6_VECTOR_GENERATION,
            },
        },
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
    print("#define ESCBUS_GEN_MAINT_IMAGE_ORIGIN 0x%08Xul" % MAINT_IMAGE_ORIGIN)
    print("#define ESCBUS_GEN_MAINT_IMAGE_ABI %du" % MAINT_IMAGE_ABI)
    print("#define ESCBUS_GEN_MAINT_IMAGE_LENGTH_MIN 0x%04Xu" % MAINT_IMAGE_LENGTH_MIN)
    print("#define ESCBUS_GEN_MAINT_IMAGE_LENGTH_MAX 0x%04Xu" % MAINT_IMAGE_LENGTH_MAX)
    print("#define ESCBUS_GEN_MAINT_ERASE_LEN %du" % MAINT_ERASE_LEN)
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

    prov_max = max(len(build_frame(t, s, d, q, p))
                   for _, t, s, d, q, p in PROV_CORPUS)
    prov_max_payload = max(len(p) for _, _, _, _, _, p in PROV_CORPUS)
    print("#define ESCBUS_GEN_PROV_COUNT %du" % len(PROV_CORPUS))
    print("#define ESCBUS_GEN_PROV_MAX_LEN %du" % prov_max)
    print("#define ESCBUS_GEN_PROV_MAX_PAYLOAD %du" % prov_max_payload)
    print("#define ESCBUS_GEN_PROV_DISCOVER_LEN %du" % PROV_DISCOVER_LEN)
    print("#define ESCBUS_GEN_PROV_ANNOUNCE_LEN %du" % PROV_ANNOUNCE_LEN)
    print("#define ESCBUS_GEN_PROV_IDENTIFY_LEN %du" % PROV_IDENTIFY_LEN)
    print("#define ESCBUS_GEN_PROV_ASSIGN_LEN %du" % PROV_ASSIGN_LEN)
    print("#define ESCBUS_GEN_PROV_ACK_LEN %du" % PROV_ACK_LEN)
    print("#define ESCBUS_GEN_PROV_SEED 0x%04Xu" % PROV_SEED)
    print("#define ESCBUS_GEN_PROV_SLOT_COUNT %du" % PROV_SLOT_COUNT)
    print("#define ESCBUS_GEN_PROV_SLOT_MS %du" % PROV_SLOT_MS)
    print("#define ESCBUS_GEN_PROV_DURATION 0x%02Xu" % PROV_DURATION_100MS)
    print("#define ESCBUS_GEN_PROV_NEW_NODE %du" % PROV_NEW_NODE)
    print("#define ESCBUS_GEN_PROV_UNASSIGNED 0x%02Xu" % UNASSIGNED)
    print("#define ESCBUS_GEN_PROV_MODE_BOOTLOADER %du" % PROV_MODE_BOOTLOADER)
    print("#define ESCBUS_GEN_PROV_MODE_BOOTAPP %du" % PROV_MODE_BOOTAPP)
    print("#define ESCBUS_GEN_PROV_SLOT %du"
          % prov_slot(PROV_UID, PROV_SEED, PROV_SLOT_COUNT))
    print("#define ESCBUS_GEN_PROV_DELAY_US %dul"
          % prov_announce_delay_us(PROV_UID, PROV_SEED, PROV_SLOT_COUNT,
                                   PROV_SLOT_MS))
    print("#define ESCBUS_GEN_PROV_SLOT32 %du"
          % prov_slot(PROV_UID, PROV_SEED, PROV_SLOT_MAX))
    print("static const unsigned char escbus_gen_prov_uid[7] = { %s };"
          % ", ".join("0x%02X" % b for b in PROV_UID))
    print("static const unsigned char escbus_gen_prov[%d][%d] = {"
          % (len(PROV_CORPUS), prov_max))
    for _, msg_type, src, dst, seq, payload in PROV_CORPUS:
        frame = build_frame(msg_type, src, dst, seq, payload)
        padded = list(frame) + [0] * (prov_max - len(frame))
        print("    { %s }," % ", ".join("0x%02X" % b for b in padded))
    print("};")
    print("static const unsigned char escbus_gen_prov_len[%d] = { %s };"
          % (len(PROV_CORPUS),
             ", ".join(str(len(build_frame(t, s, d, q, p)))
                       for _, t, s, d, q, p in PROV_CORPUS)))
    print("static const unsigned char escbus_gen_prov_type[%d] = { %s };"
          % (len(PROV_CORPUS),
             ", ".join("0x%02X" % TYPES[t] for _, t, _, _, _, _ in PROV_CORPUS)))
    print("static const unsigned char escbus_gen_prov_seq[%d] = { %s };"
          % (len(PROV_CORPUS),
             ", ".join("0x%02X" % q for _, _, _, _, q, _ in PROV_CORPUS)))
    print("static const unsigned char escbus_gen_prov_src[%d] = { %s };"
          % (len(PROV_CORPUS),
             ", ".join("0x%02X" % s for _, _, s, _, _, _ in PROV_CORPUS)))
    print("static const unsigned char escbus_gen_prov_dst[%d] = { %s };"
          % (len(PROV_CORPUS),
             ", ".join("0x%02X" % d for _, _, _, d, _, _ in PROV_CORPUS)))
    print("static const unsigned char escbus_gen_prov_payload[%d][%d] = {"
          % (len(PROV_CORPUS), prov_max_payload))
    for _, _, _, _, _, payload in PROV_CORPUS:
        padded = list(payload) + [0] * (prov_max_payload - len(payload))
        print("    { %s }," % ", ".join("0x%02X" % b for b in padded))
    print("};")
    print("static const unsigned char escbus_gen_prov_payload_len[%d] = { %s };"
          % (len(PROV_CORPUS),
             ", ".join(str(len(p)) for _, _, _, _, _, p in PROV_CORPUS)))
    print()

    g6 = g6_vectors()
    print("#define ESCBUS_GEN_IDENTITY_OFFSET 0x%03Xu" % IDENTITY_OFFSET)
    print("#define ESCBUS_GEN_IDENTITY_LEN %du" % IDENTITY_LEN)
    print("#define ESCBUS_GEN_MANIFEST_LEN %du" % MANIFEST_LEN)
    print("#define ESCBUS_GEN_MANIFEST_ABI %du" % MANIFEST_ABI)
    print("#define ESCBUS_GEN_MANIFEST_COMMIT_OFFSET %du" % MANIFEST_COMMIT_OFFSET)
    print("#define ESCBUS_GEN_MANIFEST_COMMIT 0x%04Xu" % MANIFEST_COMMIT)
    print("#define ESCBUS_GEN_G6_IMAGE_ORIGIN 0x%08Xul" % g6["image_origin"])
    print("#define ESCBUS_GEN_G6_IMAGE_LENGTH %du" % g6["image_length"])
    print("#define ESCBUS_GEN_G6_IMAGE_CRC 0x%08Xul" % g6["image_crc32"])
    print("static const unsigned char escbus_gen_identity[%d] = { %s };"
          % (IDENTITY_LEN, ", ".join("0x%02X" % b for b in g6["identity"])))
    print("static const unsigned char escbus_gen_manifest_pending[%d] = { %s };"
          % (MANIFEST_LEN, ", ".join("0x%02X" % b for b in g6["manifest_pending"])))
    print("static const unsigned char escbus_gen_manifest_committed[%d] = { %s };"
          % (MANIFEST_LEN, ", ".join("0x%02X" % b for b in g6["manifest_committed"])))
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
