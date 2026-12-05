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
constexpr uint32_t REPLY_TIMEOUT_US = 950;

// Optional fixed 12-byte control broadcast: SYNC(2) SEQ(1) FLAGS(1) THR(6)
// CRC(2).  See docs/ESC_BUS_PROTOCOL.md section 4.2.1.  It carries no node,
// length or poll byte because it is broadcast-only and the receiver never
// replies, so there is nothing to poll.
constexpr uint8_t COMPACT_FRAME_LEN = 12;
constexpr uint8_t COMPACT_SYNC0 = 0xB5;
constexpr uint8_t COMPACT_SYNC1 = 0xEC;
// CRC covers SEQ..THR[5]; SYNC is excluded so it can be used for resync.
constexpr uint8_t COMPACT_CRC_SPAN = 8;

enum Flags : uint8_t {
    FLAG_ARM = 0x01, FLAG_BRAKE = 0x02, FLAG_DIR_REV = 0x04, FLAG_RESERVED = 0xF8
};

enum Type : uint8_t {
    CTRL = 1, TEL, PARAM_REQ, PARAM_RSP, NODE_CMD, NODE_INFO, NODE_ACK
};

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
    if (type < CTRL || type > NODE_ACK || src > 15 || dst > 15 || len > MAX_PAYLOAD) {
        return 0;
    }
    out[0] = 0xB5;
    out[1] = 0xEB;
    out[2] = 0x40 | type;
    out[3] = (src << 4) | dst;
    out[4] = seq;
    out[5] = len;
    memcpy(out + 6, payload, len);
    const uint16_t crc = crc16(out + 2, len + 4);
    // The actual ESC and golden vectors transmit CRC most significant byte first.
    out[len + 6] = crc >> 8;
    out[len + 7] = crc & 0xFF;
    return len + 8;
}

class Parser {
public:
    void reset() { _used = 0; }

    /*
      Counters for diagnosing a silent link. A candidate whose header, framing
      bits and length were all plausible but whose CRC failed is a byte-level
      mismatch; a CRC-valid frame that is not addressed to this node is what a
      wired-or bus echo looks like, so the two must not be confused with a real
      reply.
     */
    uint32_t crc_errors() const { return _crc_errors; }
    uint32_t foreign_frames() const { return _foreign_frames; }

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
            if ((p[2] >> 6) != 1 || len > MAX_PAYLOAD || type < CTRL || type > NODE_ACK) {
                continue;
            }
            const uint8_t size = len + 8;
            if (_used - pos < size) {
                continue;
            }
            if (crc16(p + 2, len + 4) != uint16_t((uint16_t(p[len + 6]) << 8) | p[len + 7])) {
                // Count on the byte that completed the candidate only: the same
                // header stays buffered afterwards and would otherwise be
                // counted once per following byte.
                if (_used - pos == size) {
                    _crc_errors++;
                }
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
            // FC only accepts unicast replies from one of its six ESCs.
            if (frame.src < 1 || frame.src > NODE_COUNT || frame.dst != 0) {
                _foreign_frames++;
                return false;
            }
            return true;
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
    uint32_t _crc_errors = 0;
    uint32_t _foreign_frames = 0;
};

// Encoder for the compact broadcast.  `flags` and `thr` come from the same
// Safety/bench policy the legacy frame uses, so the two formats can never
// disagree about what was permitted.
inline uint8_t encode_compact(uint8_t seq, uint8_t flags, const uint8_t thr[NODE_COUNT],
                              uint8_t *out)
{
    if ((flags & FLAG_RESERVED) != 0) {
        return 0;
    }
    out[0] = COMPACT_SYNC0;
    out[1] = COMPACT_SYNC1;
    out[2] = seq;
    out[3] = flags;
    memcpy(out + 4, thr, NODE_COUNT);
    const uint16_t crc = crc16(out + 2, COMPACT_CRC_SPAN);
    out[COMPACT_FRAME_LEN - 2] = crc >> 8;
    out[COMPACT_FRAME_LEN - 1] = crc & 0xFF;
    return COMPACT_FRAME_LEN;
}

struct CompactFrame {
    uint8_t seq;
    uint8_t flags;
    uint8_t thr[NODE_COUNT];
};

// Strict compact decoder, used by the host tests and by any future FC-side
// consumer of a compact frame.  It is deliberately strict about length and
// reserved bits: a frame that fails either is not a partial command.
inline bool decode_compact(const uint8_t *buf, uint8_t len, CompactFrame &out)
{
    if (len != COMPACT_FRAME_LEN || buf[0] != COMPACT_SYNC0 || buf[1] != COMPACT_SYNC1) {
        return false;
    }
    if ((buf[3] & FLAG_RESERVED) != 0) {
        return false;
    }
    const uint16_t want = uint16_t((uint16_t(buf[COMPACT_FRAME_LEN - 2]) << 8) | buf[COMPACT_FRAME_LEN - 1]);
    if (crc16(buf + 2, COMPACT_CRC_SPAN) != want) {
        return false;
    }
    out.seq = buf[2];
    out.flags = buf[3];
    memcpy(out.thr, buf + 4, NODE_COUNT);
    return true;
}

// Resynchronising byte-stream splitter for the compact format.
//
// A payload may itself contain 0xB5 0xEC, so the sync bytes are not proof of a
// frame start.  What makes this safe is the combination the document requires:
// the length is fixed, the CRC covers every semantic byte, and a rejected
// candidate drops exactly one byte so a false header can never step over a real
// frame.  Bytes are never skipped based on an unvalidated header.
class CompactParser {
public:
    void reset() { _used = 0; }

    bool feed(uint8_t b, CompactFrame &frame)
    {
        if (_used == sizeof(_buf)) {
            discard();
        }
        _buf[_used++] = b;
        for (uint8_t pos = 0; pos + 1 < _used; pos++) {
            if (_buf[pos] != COMPACT_SYNC0 || _buf[pos + 1] != COMPACT_SYNC1) {
                continue;
            }
            if (_used - pos < COMPACT_FRAME_LEN) {
                continue;
            }
            if (!decode_compact(_buf + pos, COMPACT_FRAME_LEN, frame)) {
                continue;
            }
            const uint8_t remaining = _used - pos - COMPACT_FRAME_LEN;
            memmove(_buf, _buf + pos + COMPACT_FRAME_LEN, remaining);
            _used = remaining;
            return true;
        }
        return false;
    }

private:
    void discard()
    {
        memmove(_buf, _buf + 1, --_used);
    }
    // One frame plus a partial candidate is enough: the scan restarts at every
    // buffered byte, so no more history than the longest frame is needed.
    uint8_t _buf[COMPACT_FRAME_LEN] {};
    uint8_t _used = 0;
};

struct Snapshot {
    uint32_t produced_us = 0;
    uint32_t generation = 0;
    uint8_t slots[NODE_COUNT] {};
    uint8_t channels[NODE_COUNT] {255, 255, 255, 255, 255, 255};
    bool permitted = false;
    uint32_t bench_until_us = 0;
    // Bench throttle applies to exactly one node; 0 means "handshake only",
    // which is the historical all-zero bench payload.
    uint8_t bench_node = 0;
    uint8_t bench_throttle = 0;
    bool poll = false;
    uint8_t poles = 0;
    uint8_t caps = 0;
};

// Bench override can only grant permission while the vehicle remains disarmed,
// and cannot outlive either its deadline or its producer. Exactly one node may
// carry a throttle; every other slot is forced to zero so a bench request can
// never spin a second motor, whatever the live outputs say.
inline void bench_payload(const Snapshot &s, uint32_t now, bool vehicle_armed,
                          bool inhibit, uint8_t out[8])
{
    if (s.bench_until_us && int32_t(s.bench_until_us - now) > 0 &&
        s.generation && uint32_t(now - s.produced_us) < OUTPUT_TIMEOUT_US &&
        !vehicle_armed && !inhibit) {
        memset(out, 0, 8);
        if (s.bench_node >= 1 && s.bench_node <= NODE_COUNT) {
            out[s.bench_node - 1] = s.bench_throttle;
        }
        out[6] = 1;
    }
}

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
