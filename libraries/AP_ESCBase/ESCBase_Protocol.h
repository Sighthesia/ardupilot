/*
 * ESC Bus v1, based on the project's mirrored ESC_BUS_PROTOCOL.md and
 * ArduPilot serial ESC patterns: https://github.com/ArduPilot/ardupilot
 */
#pragma once

#include <stdint.h>
#include <string.h>

namespace ESCBus {

constexpr uint8_t NODE_COUNT = 6;
constexpr uint8_t MAX_PAYLOAD = 32;
constexpr uint8_t MAX_FRAME = MAX_PAYLOAD + 8;
constexpr uint32_t PERIOD_US = 1000;
constexpr uint32_t OUTPUT_TIMEOUT_US = 100000;
// The reply window is closed by the next CTRL frame's SEQ, not by this bound:
// it only has to reject a TEL that is not answering the poll it claims to.
// The ESC emits 8-O-1 and its TEL starts after a 352 us CTRL inside a 1 ms
// superframe, so a legal reply can land well past the 950 us the 8N1 timing
// implies.
constexpr uint32_t REPLY_TIMEOUT_US = 1400;

enum Type : uint8_t {
    CTRL = 1, TEL, PARAM_REQ, PARAM_RSP, NODE_CMD, NODE_INFO, NODE_ACK,
    // Maintenance/update channel, docs/ESC_BUS_PROTOCOL.md §6.4.  A distinct
    // type range: dispatch is by TYPE, so a maintenance frame can never be
    // read as a throttle snapshot and vice versa.
    MAINT_LOCK = 0x08, MAINT_HELLO, MAINT_ENTER, MAINT_ERASE, MAINT_DATA,
    MAINT_VERIFY, MAINT_RUN, MAINT_ABORT, MAINT_EXIT, MAINT_ACK,
    // Provisioning passthrough, docs/ESC_BUS_PROTOCOL.md §6.5.  Also a distinct
    // type range, for the same reason.
    PROV_DISCOVER = 0x12, PROV_ANNOUNCE, PROV_IDENTIFY, PROV_ASSIGN, PROV_ACK
};

constexpr uint8_t ADDR_UNASSIGNED = 0x0E;
constexpr uint8_t ADDR_BROADCAST = 0x0F;

constexpr uint8_t MAINT_FIRST_REQUEST = MAINT_LOCK;
constexpr uint8_t MAINT_LAST_REQUEST = MAINT_EXIT;

// Payload lengths.  DATA is the only variable one: 8-byte header + chunk.
constexpr uint8_t MAINT_LOCK_LEN = 1;      // node
constexpr uint8_t MAINT_HELLO_LEN = 8;     // node, uid[7]
constexpr uint8_t MAINT_ENTER_LEN = 10;    // node, uid[7], nonce(2)
constexpr uint8_t MAINT_ERASE_LEN = 14;    // token(2), image_length(2), image_crc32(4), image_origin(4), image_abi(2)
constexpr uint8_t MAINT_DATA_HEADER_LEN = 8;  // token(2), sequence(2), offset(3), chunk_len(1)
constexpr uint8_t MAINT_DATA_MAX_CHUNK = 22;  // ESCUPDATE_MAX_CHUNK_BYTES
constexpr uint8_t MAINT_DATA_MAX_LEN = MAINT_DATA_HEADER_LEN + MAINT_DATA_MAX_CHUNK;
constexpr uint8_t MAINT_TOKEN_LEN = 2;     // VERIFY / RUN
constexpr uint8_t MAINT_EMPTY_LEN = 0;     // ABORT / EXIT
constexpr uint8_t MAINT_ACK_LEN = 14;      // request, status, node, request_seq, series, token(2), uid[7]

// Provisioning payload lengths.  Every frame is fixed length; LEN must equal
// the value below or the whole frame is dropped.
constexpr uint8_t PROV_DISCOVER_LEN = 4;    // seed(2), slot_count, slot_ms
constexpr uint8_t PROV_ANNOUNCE_LEN = 10;   // uid[7], current_node, mode, reserved
constexpr uint8_t PROV_IDENTIFY_LEN = 9;    // uid[7], duration_100ms, reserved
constexpr uint8_t PROV_ASSIGN_LEN = 9;      // uid[7], new_node, reserved
constexpr uint8_t PROV_ACK_LEN = 11;        // request_type, status, request_seq, uid[7], assigned_node

// Slotting is the announcing node's job (it delays its own PROV_ANNOUNCE by
// slot * slot_ms).  The FC only has to bound how long it listens, so these are
// the accepted request ranges, not a scheduling policy.
constexpr uint8_t PROV_SLOT_COUNT_MIN = 1;
constexpr uint8_t PROV_SLOT_COUNT_MAX = 32;
constexpr uint8_t PROV_SLOT_MS_MIN = 1;
constexpr uint8_t PROV_SLOT_MS_MAX = 20;
constexpr uint8_t PROV_DURATION_MIN = 1;   // units of 100 ms
constexpr uint8_t PROV_DURATION_MAX = 50;

// PROV_ACK status.  These are not the MAINT status ladder: provisioning has a
// single success value and three distinct failure reasons.
enum ProvStatus : uint8_t {
    PROV_OK = 0x00,
    PROV_ERR_ARG = 0x01,
    PROV_ERR_STATE = 0x02,
    PROV_ERR_FLASH = 0x03
};

// Which image is answering.  PROV_ANNOUNCE carries it so the operator can tell
// a node that is already running the application from one sitting in the
// bootloader; a request does not.
enum ProvMode : uint8_t {
    PROV_MODE_BOOTLOADER = 1,
    PROV_MODE_BOOTAPP = 2
};

// ACK status.  0x00..0x03 is a monotone success ladder and anything with bit 4
// set is a failure, so "an ACK arrived" can never be read as "flash done".
// ACCEPTED and CRC_MATCHED are not proof of a committed image; only VERIFIED
// (CRC matched and the 16-byte manifest read back) and COMMITTED (RUN
// accepted) are.
enum MaintStatus : uint8_t {
    MAINT_ACCEPTED = 0x00,
    MAINT_CRC_MATCHED = 0x01,
    MAINT_VERIFIED = 0x02,
    MAINT_COMMITTED = 0x03,
    MAINT_ERR_KIND = 0x10,
    MAINT_ERR_NODE = 0x11,
    MAINT_ERR_UID = 0x12,
    MAINT_ERR_STATE = 0x13,
    MAINT_ERR_NONCE = 0x14,
    MAINT_ERR_TOKEN = 0x15,
    MAINT_ERR_SEQUENCE = 0x16,
    MAINT_ERR_OFFSET = 0x17,
    MAINT_ERR_LENGTH = 0x18,
    MAINT_ERR_RANGE = 0x19,
    MAINT_ERR_CRC = 0x1A,
    MAINT_ERR_MANIFEST = 0x1B,
    MAINT_ERR_DECLARATION = 0x1C,
    // A durable callback was missing or reported failure.  Distinct from
    // MAINT_ERR_STATE on purpose: a failed erase/write/readback is not a
    // broken handshake, and reporting both as ERR_STATE hid the real cause.
    MAINT_ERR_IO = 0x1D
};

inline bool is_maint_type(uint8_t type)
{
    return type >= MAINT_LOCK && type <= MAINT_ACK;
}

inline bool is_maint_request(uint8_t type)
{
    return type >= MAINT_FIRST_REQUEST && type <= MAINT_LAST_REQUEST;
}

inline bool is_prov_type(uint8_t type)
{
    return type >= PROV_DISCOVER && type <= PROV_ACK;
}

inline bool is_known_type(uint8_t type)
{
    return (type >= CTRL && type <= NODE_ACK) || is_maint_type(type) || is_prov_type(type);
}

inline bool maint_status_known(uint8_t status)
{
    if (status <= MAINT_COMMITTED) {
        return true;
    }
    return status >= MAINT_ERR_KIND && status <= MAINT_ERR_IO;
}

inline bool maint_status_known(MaintStatus status)
{
    return maint_status_known(uint8_t(status));
}

inline bool maint_status_is_failure(uint8_t status)
{
    return (status & 0x10) != 0;
}

// Each request has exactly one success status; any other level means "not done
// yet".  VERIFY accepts only VERIFIED (CRC_MATCHED is not success), RUN only
// COMMITTED (VERIFIED is not permission to start the app).
inline bool maint_status_is_success_for(uint8_t request, uint8_t status)
{
    switch (request) {
    case MAINT_VERIFY:
        return status == MAINT_VERIFIED;
    case MAINT_RUN:
        return status == MAINT_COMMITTED;
    case MAINT_LOCK:
    case MAINT_HELLO:
    case MAINT_ENTER:
    case MAINT_ERASE:
    case MAINT_DATA:
    case MAINT_ABORT:
    case MAINT_EXIT:
        return status == MAINT_ACCEPTED;
    default:
        return false;
    }
}

inline uint16_t crc16(const uint8_t *p, uint8_t len)
{
    uint16_t crc = 0xFFFF;
    while (len--) {
        crc ^= uint16_t(*p++) << 8;
        for (uint8_t bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000) ? uint16_t((crc << 1) ^ 0x1021) : uint16_t(crc << 1);
        }
    }
    return crc;
}

inline uint16_t le16(const uint8_t *p)
{
    return uint16_t(p[0]) | (uint16_t(p[1]) << 8);
}

inline uint8_t throttle(uint16_t pwm)
{
    if (pwm <= 1000) {
        return 0;
    }
    if (pwm >= 2000) {
        return 255;
    }
    return uint8_t((uint32_t(pwm - 1000) * 255 + 500) / 1000);
}

struct Frame {
    uint8_t type;
    uint8_t src;
    uint8_t dst;
    uint8_t seq;
    uint8_t len;
    uint8_t payload[MAX_PAYLOAD];
};

inline uint8_t encode(uint8_t type, uint8_t src, uint8_t dst, uint8_t seq,
                      const uint8_t *payload, uint8_t len, uint8_t *out)
{
    if (!is_known_type(type) || src > 15 || dst > 15 || len > MAX_PAYLOAD) {
        return 0;
    }
    out[0] = 0xB5;
    out[1] = 0xEB;
    out[2] = 0x40 | type;
    out[3] = (src << 4) | dst;
    out[4] = seq;
    out[5] = len;
    if (len != 0) {
        memcpy(out + 6, payload, len);   // len==0 has no payload pointer to read
    }
    const uint16_t crc = crc16(out + 2, len + 4);
    // The actual ESC and golden vectors transmit CRC most significant byte first.
    out[len + 6] = crc >> 8;
    out[len + 7] = crc & 0xFF;
    return len + 8;
}

class Parser {
public:
    void reset() { _used = 0; }

    bool feed(uint8_t b, uint32_t now, Frame &frame)
    {
        if (_used && uint32_t(now - _last_byte_us) > 3000) {
            reset();
        }
        _last_byte_us = now;
        if (_used == sizeof(_buf)) {
            discard();
        }
        _buf[_used++] = b;
        // Scan every buffered candidate, including one behind an incomplete
        // false header. Never skip a genuine frame based on untrusted LEN.
        for (uint8_t pos = 0; pos + 1 < _used; pos++) {
            if (_buf[pos] != 0xB5 || _buf[pos + 1] != 0xEB || _used - pos < 6) {
                continue;
            }
            const uint8_t *p = _buf + pos;
            const uint8_t len = p[5];
            const uint8_t type = p[2] & 0x3F;
            if ((p[2] >> 6) != 1 || len > MAX_PAYLOAD || !is_known_type(type)) {
                continue;
            }
            const uint8_t size = len + 8;
            if (_used - pos < size || crc16(p + 2, len + 4) != uint16_t((uint16_t(p[len + 6]) << 8) | p[len + 7])) {
                continue;
            }
            frame.type = type;
            frame.src = p[3] >> 4;
            frame.dst = p[3] & 15;
            frame.seq = p[4];
            frame.len = len;
            memcpy(frame.payload, p + 6, len);
            const uint8_t remaining = _used - pos - size;
            memmove(_buf, p + size, remaining);
            _used = remaining;
            // FC only accepts frames addressed to it: a unicast reply from one
            // of its six ESCs, or a provisioning ANNOUNCE/ACK from a node that
            // has no address yet (0x0E).  A frame whose src is the FC address is
            // its own broadcast echo (R30 bridges A and B).
            if (frame.dst != 0) {
                return false;
            }
            if (frame.src >= 1 && frame.src <= NODE_COUNT) {
                return true;
            }
            return frame.src == ADDR_UNASSIGNED &&
                   (frame.type == PROV_ANNOUNCE || frame.type == PROV_ACK);
        }
        return false;
    }

private:
    void discard()
    {
        memmove(_buf, _buf + 1, --_used);
    }
    uint8_t _buf[MAX_FRAME] {};
    uint8_t _used = 0;
    uint32_t _last_byte_us = 0;
};

// --------------------------------------------------------------------------
// Maintenance/update channel (docs/ESC_BUS_PROTOCOL.md §6.4).
//
// Pure protocol layer: no UART, no IAP, no session state.  Every request is
// unicast to one node; only that node replies with a MAINT_ACK.  There is no
// broadcast maintenance frame, so locking all six nodes is FC policy expressed
// as six unicast locks plus MaintLockBarrier below, not as one wire frame.
// --------------------------------------------------------------------------

inline void put_le16(uint8_t *p, uint16_t value)
{
    p[0] = uint8_t(value & 0xFF);
    p[1] = uint8_t(value >> 8);
}

inline void put_le24(uint8_t *p, uint32_t value)
{
    p[0] = uint8_t(value & 0xFF);
    p[1] = uint8_t((value >> 8) & 0xFF);
    p[2] = uint8_t((value >> 16) & 0xFF);
}

inline void put_le32(uint8_t *p, uint32_t value)
{
    p[0] = uint8_t(value & 0xFF);
    p[1] = uint8_t((value >> 8) & 0xFF);
    p[2] = uint8_t((value >> 16) & 0xFF);
    p[3] = uint8_t((value >> 24) & 0xFF);
}

inline uint32_t get_le24(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16);
}

inline uint32_t get_le32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
           (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

inline bool maint_uid_is_zero(const uint8_t uid[7])
{
    for (uint8_t i = 0; i < 7; i++) {
        if (uid[i] != 0) {
            return false;
        }
    }
    return true;
}

inline bool maint_node_valid(uint8_t node)
{
    return node >= 1 && node <= NODE_COUNT;
}

inline uint8_t encode_maint_lock(uint8_t seq, uint8_t node, uint8_t *out)
{
    if (!maint_node_valid(node)) {
        return 0;
    }
    const uint8_t payload[MAINT_LOCK_LEN] = { node };
    return encode(MAINT_LOCK, 0, node, seq, payload, MAINT_LOCK_LEN, out);
}

inline uint8_t encode_maint_hello(uint8_t seq, uint8_t node, const uint8_t uid[7], uint8_t *out)
{
    if (!maint_node_valid(node) || maint_uid_is_zero(uid)) {
        return 0;
    }
    uint8_t payload[MAINT_HELLO_LEN] {};
    payload[0] = node;
    memcpy(payload + 1, uid, 7);
    return encode(MAINT_HELLO, 0, node, seq, payload, MAINT_HELLO_LEN, out);
}

inline uint8_t encode_maint_enter(uint8_t seq, uint8_t node, const uint8_t uid[7],
                                  uint16_t nonce, uint8_t *out)
{
    if (!maint_node_valid(node) || maint_uid_is_zero(uid)) {
        return 0;
    }
    uint8_t payload[MAINT_ENTER_LEN] {};
    payload[0] = node;
    memcpy(payload + 1, uid, 7);
    put_le16(payload + 8, nonce);
    return encode(MAINT_ENTER, 0, node, seq, payload, MAINT_ENTER_LEN, out);
}

// image_length and image_crc32 are two distinct wire fields.  The semantic
// layer carries the CRC in a 32-bit `offset` member; that is never a flash
// address and must not be encoded as one.
inline uint8_t encode_maint_erase(uint8_t seq, uint8_t node, uint16_t token,
                                  uint16_t image_length, uint32_t image_crc32,
                                  uint32_t image_origin, uint16_t image_abi,
                                  uint8_t *out)
{
    if (!maint_node_valid(node)) {
        return 0;
    }
    uint8_t payload[MAINT_ERASE_LEN] {};
    put_le16(payload + 0, token);
    put_le16(payload + 2, image_length);
    put_le32(payload + 4, image_crc32);
    put_le32(payload + 8, image_origin);
    put_le16(payload + 12, image_abi);
    return encode(MAINT_ERASE, 0, node, seq, payload, MAINT_ERASE_LEN, out);
}

inline uint8_t encode_maint_data(uint8_t seq, uint8_t node, uint16_t token,
                                 uint16_t chunk_sequence, uint32_t offset,
                                 const uint8_t *chunk, uint8_t chunk_len,
                                 uint8_t *out)
{
    if (!maint_node_valid(node) || chunk_len == 0 || chunk_len > MAINT_DATA_MAX_CHUNK ||
        offset > 0xFFFFFFU || chunk == nullptr) {
        return 0;
    }
    uint8_t payload[MAINT_DATA_MAX_LEN] {};
    put_le16(payload + 0, token);
    put_le16(payload + 2, chunk_sequence);
    put_le24(payload + 4, offset);
    payload[7] = chunk_len;
    memcpy(payload + MAINT_DATA_HEADER_LEN, chunk, chunk_len);
    return encode(MAINT_DATA, 0, node, seq, payload, uint8_t(MAINT_DATA_HEADER_LEN + chunk_len), out);
}

inline uint8_t encode_maint_token(uint8_t type, uint8_t seq, uint8_t node,
                                  uint16_t token, uint8_t *out)
{
    if ((type != MAINT_VERIFY && type != MAINT_RUN) || !maint_node_valid(node)) {
        return 0;
    }
    uint8_t payload[MAINT_TOKEN_LEN] {};
    put_le16(payload, token);
    return encode(type, 0, node, seq, payload, MAINT_TOKEN_LEN, out);
}

inline uint8_t encode_maint_empty(uint8_t type, uint8_t seq, uint8_t node, uint8_t *out)
{
    if ((type != MAINT_ABORT && type != MAINT_EXIT) || !maint_node_valid(node)) {
        return 0;
    }
    return encode(type, 0, node, seq, nullptr, MAINT_EMPTY_LEN, out);
}

struct MaintAck {
    uint8_t request = 0;
    uint8_t status = 0;
    uint8_t node = 0;
    uint8_t request_seq = 0;
    uint8_t series = 0;
    uint16_t token = 0;
    uint8_t uid[7] {};
};

struct MaintData {
    uint16_t token = 0;
    uint16_t sequence = 0;
    uint32_t offset = 0;
    uint8_t chunk_len = 0;
    uint8_t chunk[MAINT_DATA_MAX_CHUNK] {};
};

// Strict ACK decoder.  An unknown request type or unknown status is rejected
// outright: a future status must never be guessed into "success".
inline bool decode_maint_ack(const Frame &f, MaintAck &out)
{
    if (f.type != MAINT_ACK || f.len != MAINT_ACK_LEN) {
        return false;
    }
    if (!is_maint_request(f.payload[0]) || !maint_status_known(f.payload[1]) ||
        !maint_node_valid(f.payload[2])) {
        return false;
    }
    out.request = f.payload[0];
    out.status = f.payload[1];
    out.node = f.payload[2];
    out.request_seq = f.payload[3];
    out.series = f.payload[4];
    out.token = le16(f.payload + 5);
    memcpy(out.uid, f.payload + 7, 7);
    return true;
}

inline bool decode_maint_data(const Frame &f, MaintData &out)
{
    if (f.type != MAINT_DATA || f.len < MAINT_DATA_HEADER_LEN) {
        return false;
    }
    const uint8_t chunk_len = f.payload[7];
    if (chunk_len == 0 || chunk_len > MAINT_DATA_MAX_CHUNK ||
        f.len != uint8_t(MAINT_DATA_HEADER_LEN + chunk_len)) {
        return false;
    }
    out.token = le16(f.payload + 0);
    out.sequence = le16(f.payload + 2);
    out.offset = get_le24(f.payload + 4);
    out.chunk_len = chunk_len;
    memcpy(out.chunk, f.payload + MAINT_DATA_HEADER_LEN, chunk_len);
    return true;
}

// Outcome of offering a frame to a matcher.  Anything other than COMPLETED is
// not permission to move on: IGNORED/PROGRESS keep the request outstanding and
// FAILED means the caller must abort the session (fail closed).
enum class MaintReply : uint8_t {
    IGNORED = 0,   // not this request's reply (stale, foreign, malformed)
    PROGRESS,      // this request's reply, non-terminal (VERIFY ACCEPTED/CRC_MATCHED)
    COMPLETED,     // this request's reply carrying its terminal success status
    FAILED         // this request's reply contradicts the request or carries an error
};

// Contextual reply matching.  The context a reply must carry differs per
// request, so there are three entry points and a caller cannot pass a token
// where a UID belongs:
//
//   expect()          LOCK / ERASE / VERIFY / RUN / ABORT / EXIT
//   expect_identity() HELLO / ENTER (target UID known, session token not)
//   expect_data()     DATA (session token + block sequence low byte)
//
// ENTER is the one request whose reply introduces a value the sender could not
// know: the node mints a fresh nonzero session token and returns it.  The
// matcher therefore requires "nonzero", not a specific token, and exposes the
// accepted reply so the caller can pick the token up.
class MaintReplyMatcher {
public:
    void expect(uint8_t request, uint8_t node, uint8_t seq, uint16_t token)
    {
        if (request == MAINT_HELLO || request == MAINT_ENTER || request == MAINT_DATA) {
            reset();                    // needs its dedicated entry point
            return;
        }
        if (request == MAINT_LOCK || request == MAINT_ABORT || request == MAINT_EXIT) {
            if (token != 0) {
                reset();                // these replies never carry a token
                return;
            }
        } else if (token == 0) {
            reset();                    // session requests need the minted token
            return;
        }
        arm(request, node, seq);
        _token = token;
    }

    void expect_identity(uint8_t request, uint8_t node, uint8_t seq, const uint8_t uid[7])
    {
        if ((request != MAINT_HELLO && request != MAINT_ENTER) || maint_uid_is_zero(uid)) {
            reset();
            return;
        }
        arm(request, node, seq);
        memcpy(_uid, uid, 7);
        _identity = true;
    }

    void expect_data(uint8_t node, uint8_t seq, uint16_t token, uint16_t chunk_sequence)
    {
        if (token == 0) {
            reset();
            return;
        }
        arm(MAINT_DATA, node, seq);
        _token = token;
        _series = uint8_t(chunk_sequence & 0xFF);
    }

    void reset()
    {
        _pending = false;
        _identity = false;
        _request = 0;
        _node = 0;
        _seq = 0;
        _token = 0;
        _series = 0;
    }

    bool pending() const { return _pending; }
    uint8_t request() const { return _request; }
    // Decoded reply; meaningful after PROGRESS/COMPLETED/FAILED.
    const MaintAck &ack() const { return _ack; }

    MaintReply consume(const Frame &f)
    {
        if (!_pending || f.dst != 0 || f.src != _node) {
            return MaintReply::IGNORED;
        }
        MaintAck ack;
        if (!decode_maint_ack(f, ack)) {
            return MaintReply::IGNORED;
        }
        if (ack.request != _request || ack.node != _node || ack.request_seq != _seq) {
            return MaintReply::IGNORED;   // stale, duplicate or foreign reply
        }

        // Identity: HELLO/ENTER must name the node we addressed; every other
        // reply must leave the UID field empty.
        if (_identity) {
            if (memcmp(ack.uid, _uid, 7) != 0) {
                return finish(MaintReply::FAILED, ack);
            }
        } else if (!maint_uid_is_zero(ack.uid)) {
            return finish(MaintReply::FAILED, ack);
        }

        // Block sequence: only a DATA reply may carry one, and it must be the
        // block that was sent.  ERASE has two series meanings of its own, told
        // apart by the status: ACCEPTED carries the pages erased so far, and
        // MAINT_ERR_IO carries the ESC's flash-failure step code so the cause
        // can be told apart on the bench.  Every other status still requires
        // zero.
        if (_request == MAINT_DATA) {
            if (ack.series != _series) {
                return finish(MaintReply::FAILED, ack);
            }
        } else if (ack.series != 0 && ack.status != MAINT_ERR_IO
                   && !(_request == MAINT_ERASE && ack.status == MAINT_ACCEPTED)) {
            return finish(MaintReply::FAILED, ack);
        }

        // ERR_TOKEN always means failure and always carries a zero token, so it
        // is classified before any token comparison.
        if (ack.status == MAINT_ERR_TOKEN) {
            return finish(MaintReply::FAILED, ack);
        }
        if (_request == MAINT_ENTER) {
            // The reply mints the session token; a success without one is unusable.
            if (!maint_status_is_failure(ack.status) && ack.token == 0) {
                return finish(MaintReply::FAILED, ack);
            }
        } else if (_request == MAINT_ERASE || _request == MAINT_DATA ||
                   _request == MAINT_VERIFY || _request == MAINT_RUN) {
            if (ack.token != _token) {
                return finish(MaintReply::FAILED, ack);
            }
        } else if (ack.token != 0) {
            return finish(MaintReply::FAILED, ack);   // LOCK/HELLO/ABORT/EXIT
        }

        if (maint_status_is_failure(ack.status)) {
            return finish(MaintReply::FAILED, ack);
        }
        if (_request == MAINT_ERASE && ack.status == MAINT_ACCEPTED
            && ack.series != 0) {
            // A staged ERASE answers once per erased page.  ACCEPTED with a
            // nonzero series says pages are still to come; only ACCEPTED with
            // series 0 means the whole window is erased.  The request stays
            // outstanding, exactly like VERIFY's CRC progress, and the caller
            // must not start the data phase on this reply.
            _ack = ack;
            return MaintReply::PROGRESS;
        }
        if (maint_status_is_success_for(_request, ack.status)) {
            return finish(MaintReply::COMPLETED, ack);
        }
        if (_request == MAINT_VERIFY && ack.status <= MAINT_CRC_MATCHED) {
            // Progress only: stay pending for the terminal reply.  The caller
            // must not treat this as verified and must not send RUN yet.
            _ack = ack;
            return MaintReply::PROGRESS;
        }
        return finish(MaintReply::FAILED, ack);
    }

private:
    void arm(uint8_t request, uint8_t node, uint8_t seq)
    {
        reset();
        _request = request;
        _node = node;
        _seq = seq;
        _pending = is_maint_request(request) && maint_node_valid(node);
    }

    MaintReply finish(MaintReply result, const MaintAck &ack)
    {
        _ack = ack;
        _pending = false;
        _identity = false;
        return result;
    }

    uint8_t _request = 0;
    uint8_t _node = 0;
    uint8_t _seq = 0;
    uint16_t _token = 0;
    uint8_t _series = 0;
    uint8_t _uid[7] {};
    bool _pending = false;
    bool _identity = false;
    MaintAck _ack {};
};

// All-node lock barrier.  The protocol has no broadcast LOCK, so a session may
// only proceed after every node acknowledged its own unicast LOCK.  The barrier
// owns a matcher, so a reply only counts when it is the contextual answer to
// the LOCK that was armed: same node, dst=0, echoed request SEQ, ACCEPTED
// status, and no token/UID/series payload.  Stale or foreign replies leave the
// barrier closed; an error reply is reported so the caller aborts the update.
class MaintLockBarrier {
public:
    void reset()
    {
        _acked = 0;
        _armed_node = 0;
        _matcher.reset();
    }

    // Cancel only the outstanding arm.  Locks that were already acknowledged
    // stay set, so an aborted session still knows every node that must be
    // explicitly exited before normal control can resume.
    void cancel()
    {
        _armed_node = 0;
        _matcher.reset();
    }

    // Arm for the next unicast LOCK.  Refuses an invalid node, a node that is
    // already locked, or a second arm before the outstanding reply arrives.
    bool arm(uint8_t node, uint8_t seq)
    {
        if (_matcher.pending() || !maint_node_valid(node) ||
            (_acked & node_bit(node)) != 0) {
            return false;
        }
        _matcher.expect(MAINT_LOCK, node, seq, 0);
        if (!_matcher.pending()) {
            return false;
        }
        _armed_node = node;
        return true;
    }

    // Offer a candidate reply.  Only COMPLETED sets a bit; FAILED is returned
    // so the caller aborts the whole update (the barrier stays closed).
    MaintReply consume(const Frame &f)
    {
        const MaintReply reply = _matcher.consume(f);
        if (reply == MaintReply::COMPLETED) {
            _acked = uint8_t(_acked | node_bit(_armed_node));
            _armed_node = 0;
        } else if (reply == MaintReply::FAILED) {
            _armed_node = 0;
        }
        return reply;
    }

    bool all_locked() const { return _acked == uint8_t((1U << NODE_COUNT) - 1U); }
    uint8_t acked() const { return _acked; }
    uint8_t armed_node() const { return _armed_node; }
    // Last decoded reply, meaningful after a FAILED result.
    const MaintAck &ack() const { return _matcher.ack(); }

private:
    static uint8_t node_bit(uint8_t node) { return uint8_t(1U << (node - 1)); }

    uint8_t _acked = 0;
    uint8_t _armed_node = 0;
    MaintReplyMatcher _matcher;
};

// --------------------------------------------------------------------------
// Provisioning passthrough (docs/ESC_BUS_PROTOCOL.md §6.5).
//
// Pure protocol layer.  The flight controller only relays three broadcast
// requests and reports what answered; it never mints an address.  A node that
// has no address sources its ANNOUNCE from ADDR_UNASSIGNED, so the reply
// matcher keys on the UID rather than on a node number.
// --------------------------------------------------------------------------

inline bool prov_uid_valid(const uint8_t uid[7])
{
    return !maint_uid_is_zero(uid);
}

// current_node / assigned_node: 0 means "still unassigned", 1..6 is an address.
inline bool prov_node_valid(uint8_t node)
{
    return node == 0 || maint_node_valid(node);
}

inline bool prov_slot_count_valid(uint8_t slot_count)
{
    return slot_count >= PROV_SLOT_COUNT_MIN && slot_count <= PROV_SLOT_COUNT_MAX;
}

inline bool prov_slot_ms_valid(uint8_t slot_ms)
{
    return slot_ms >= PROV_SLOT_MS_MIN && slot_ms <= PROV_SLOT_MS_MAX;
}

inline bool prov_duration_valid(uint8_t duration_100ms)
{
    return duration_100ms >= PROV_DURATION_MIN && duration_100ms <= PROV_DURATION_MAX;
}

inline bool prov_mode_valid(uint8_t mode)
{
    return mode == PROV_MODE_BOOTLOADER || mode == PROV_MODE_BOOTAPP;
}

inline bool prov_status_known(uint8_t status)
{
    return status <= PROV_ERR_FLASH;
}

// The announcing node picks its own slot from the seed; the FC does not model
// it, it only bounds how long it listens (see ProvisioningSession).  A local
// slot calculation here would be a second opinion that could trim a round.
inline uint8_t encode_prov_discover(uint8_t seq, uint16_t seed, uint8_t slot_count,
                                    uint8_t slot_ms, uint8_t *out)
{
    if (!prov_slot_count_valid(slot_count) || !prov_slot_ms_valid(slot_ms)) {
        return 0;
    }
    uint8_t payload[PROV_DISCOVER_LEN] {};
    put_le16(payload, seed);
    payload[2] = slot_count;
    payload[3] = slot_ms;
    return encode(PROV_DISCOVER, 0, ADDR_BROADCAST, seq, payload, PROV_DISCOVER_LEN, out);
}

inline uint8_t encode_prov_identify(uint8_t seq, const uint8_t uid[7],
                                    uint8_t duration_100ms, uint8_t *out)
{
    if (uid == nullptr || !prov_uid_valid(uid) || !prov_duration_valid(duration_100ms)) {
        return 0;
    }
    uint8_t payload[PROV_IDENTIFY_LEN] {};
    memcpy(payload, uid, 7);
    payload[7] = duration_100ms;
    return encode(PROV_IDENTIFY, 0, ADDR_BROADCAST, seq, payload, PROV_IDENTIFY_LEN, out);
}

inline uint8_t encode_prov_assign(uint8_t seq, const uint8_t uid[7], uint8_t new_node,
                                  uint8_t *out)
{
    if (uid == nullptr || !prov_uid_valid(uid) || !maint_node_valid(new_node)) {
        return 0;
    }
    uint8_t payload[PROV_ASSIGN_LEN] {};
    memcpy(payload, uid, 7);
    payload[7] = new_node;
    return encode(PROV_ASSIGN, 0, ADDR_BROADCAST, seq, payload, PROV_ASSIGN_LEN, out);
}

struct ProvAnnounce {
    uint8_t uid[7] {};
    uint8_t current_node = 0;   // 0 while unassigned
    uint8_t mode = 0;           // ProvMode
};

struct ProvAck {
    uint8_t request = 0;        // PROV_IDENTIFY or PROV_ASSIGN
    uint8_t status = 0;         // ProvStatus
    uint8_t request_seq = 0;
    uint8_t uid[7] {};
    uint8_t assigned_node = 0;  // 0 unless the assignment took effect
};

// Strict decoders: an unknown mode, an unknown status, a zero UID or a
// nonzero reserved byte drops the whole frame rather than being guessed at.
inline bool decode_prov_announce(const Frame &f, ProvAnnounce &out)
{
    if (f.type != PROV_ANNOUNCE || f.len != PROV_ANNOUNCE_LEN || f.dst != 0) {
        return false;
    }
    if (f.src != ADDR_UNASSIGNED && !maint_node_valid(f.src)) {
        return false;
    }
    if (!prov_uid_valid(f.payload) || !prov_node_valid(f.payload[7]) ||
        !prov_mode_valid(f.payload[8]) || f.payload[9] != 0) {
        return false;
    }
    memcpy(out.uid, f.payload, 7);
    out.current_node = f.payload[7];
    out.mode = f.payload[8];
    return true;
}

inline bool decode_prov_ack(const Frame &f, ProvAck &out)
{
    if (f.type != PROV_ACK || f.len != PROV_ACK_LEN || f.dst != 0) {
        return false;
    }
    if (f.src != ADDR_UNASSIGNED && !maint_node_valid(f.src)) {
        return false;
    }
    const uint8_t request = f.payload[0];
    if (request != PROV_IDENTIFY && request != PROV_ASSIGN) {
        return false;
    }
    if (!prov_status_known(f.payload[1]) || !prov_uid_valid(f.payload + 3) ||
        !prov_node_valid(f.payload[10])) {
        return false;
    }
    out.request = request;
    out.status = f.payload[1];
    out.request_seq = f.payload[2];
    memcpy(out.uid, f.payload + 3, 7);
    out.assigned_node = f.payload[10];
    return true;
}

struct Snapshot {
    uint32_t produced_us = 0;
    uint32_t generation = 0;
    uint8_t slots[NODE_COUNT] {};
    uint8_t channels[NODE_COUNT] {255, 255, 255, 255, 255, 255};
    bool permitted = false;
    bool poll = false;
    uint8_t poles = 0;
    uint8_t caps = 0;
};

// Shared production safety policy, exercised by the host tests.
class Safety {
public:
    void payload(const Snapshot &s, uint32_t now, bool permitted_now, uint8_t poll, uint8_t out[8])
    {
        const bool fresh = s.generation != 0 && uint32_t(now - s.produced_us) < OUTPUT_TIMEOUT_US;
        const bool allowed = fresh && s.permitted && permitted_now;
        if (!allowed) {
            _blocked_generation = s.generation;
        }
        memset(out, 0, 8);
        if (allowed && s.generation != _blocked_generation) {
            memcpy(out, s.slots, NODE_COUNT);
            out[6] = 1;
        }
        out[7] = poll;
    }
private:
    uint32_t _blocked_generation = 0;
};

class Cadence {
public:
    bool due(uint32_t now)
    {
        if (!_started) {
            _started = true;
            _next = now;
        }
        if (int32_t(now - _next) < 0) {
            return false;
        }
        // Do not consume the next slot while waiting for the minimum wire
        // interval after a late send. Otherwise small wake jitter halves rate.
        if (_sent && uint32_t(now - _last) < PERIOD_US) {
            return false;
        }
        // Drop missed slots, preserving the absolute slot grid.
        _next += (uint32_t(now - _next) / PERIOD_US + 1) * PERIOD_US;
        _last = now;
        _sent = true;
        return true;
    }
private:
    uint32_t _next = 0;
    uint32_t _last = 0;
    bool _started = false;
    bool _sent = false;
};

struct ReplyWindow {
    ReplyWindow(uint32_t time = 0, uint8_t address = 0, uint8_t sequence = 0) :
        sent_us(time), node(address), seq(sequence) {}

    uint32_t sent_us = 0;
    uint8_t node = 0;
    uint8_t seq = 0;

    bool accept(const Frame &f, uint32_t now)
    {
        if (!node || f.type != TEL || f.len != 14 || f.src != node || f.dst != 0 ||
            f.payload[13] != seq || uint32_t(now - sent_us) > REPLY_TIMEOUT_US) {
            return false;
        }
        node = 0; // Only one reply for each poll, including across sequence wrap.
        return true;
    }
};

} // namespace ESCBus
