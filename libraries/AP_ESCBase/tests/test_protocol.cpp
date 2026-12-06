/* Host tests of production code; vectors from tools/escbus/gen_vectors.py.
 * Reference patterns: https://github.com/ArduPilot/ardupilot
 *
 * The frame corpus is not copied here.  test_fc.py runs the shared generator
 * with --emit-c and compiles this file against its output, so the flight
 * controller's encoder is checked against the same bytes the ESC's parser is
 * checked against.  A copy in each test tree would let the two drift while both
 * stayed green.
 */
#include "../ESCBase_Protocol.h"
#include "../../AP_HAL_Infineon/UARTBaud.h"
#include "escbus_generated_vectors.h"
#include <assert.h>
#include <stdio.h>
#include <vector>

using namespace ESCBus;

static unsigned checks;
#define CHECK(expr) do { checks++; if (!(expr)) { fprintf(stderr, "line %u: %s\n", unsigned(__LINE__), #expr); return 1; } } while (0)

static bool parse(Parser &parser, const std::vector<uint8_t> &bytes, Frame &frame, uint32_t now = 100)
{
    bool found = false;
    for (const uint8_t b : bytes) {
        found |= parser.feed(b, now, frame);
    }
    return found;
}

int main()
{
    const uint8_t control[] = {0xB5,0xEB,0x41,0x0F,0x10,0x08,0,0,0x80,0,0,0,1,3,0xBB,0xE4};
    const uint8_t tel[] = {0xB5,0xEB,0x42,0x30,0x20,0x0E,0,0,0x10,0x39,0x30,0x7E,4,0x90,6,0x2A,0x78,0,0,0x10,0x99,0x3A};
    uint8_t encoded[MAX_FRAME] {};
    const uint8_t payload[] = {0,0,128,0,0,0,1,3};
    CHECK(crc16(reinterpret_cast<const uint8_t *>("123456789"), 9) == 0x29B1);
    CHECK(encode(CTRL, 0, 15, 16, payload, 8, encoded) == 16);
    CHECK(memcmp(encoded, control, sizeof(control)) == 0);
    CHECK(throttle(900) == 0 && throttle(1000) == 0 && throttle(1500) == 128 && throttle(2100) == 255);
    CHECK(encode(CTRL, 0, 15, 0, payload, 33, encoded) == 0);
    Parser parser;
    Frame frame {};
    const std::vector<uint8_t> good(tel, tel + sizeof(tel));
    CHECK(parse(parser, good, frame));
    CHECK(frame.src == 3 && frame.dst == 0 && frame.type == TEL && frame.len == 14);
    CHECK(le16(frame.payload + 3) == 12345 && int8_t(frame.payload[9]) == 42);
    CHECK(!parse(parser, std::vector<uint8_t>(control, control + sizeof(control)), frame));
    for (unsigned bit = 0; bit < sizeof(tel) * 8; bit++) {
        auto corrupt = good;
        corrupt[bit / 8] ^= 1U << (bit % 8);
        parser.reset();
        CHECK(!parse(parser, corrupt, frame));
        CHECK(parse(parser, good, frame));
    }
    // A candidate whose header and length are plausible but whose CRC fails is
    // a byte-level mismatch. It has to be counted exactly once: the same header
    // stays buffered afterwards and every following byte rescans it.
    {
        Parser counting;
        auto corrupt = good;
        corrupt[sizeof(tel) - 1] ^= 0xFF;
        CHECK(!parse(counting, corrupt, frame));
        CHECK(counting.crc_errors() == 1);
        CHECK(counting.foreign_frames() == 0);
        CHECK(parse(counting, good, frame));
        CHECK(counting.crc_errors() == 1);
        CHECK(counting.foreign_frames() == 0);
    }
    // An incomplete bogus header must not hide a complete frame behind it.
    auto nested = std::vector<uint8_t>{0xB5,0xEB,0x42,0x30,0,32,0xB5};
    nested.insert(nested.end(), good.begin(), good.end());
    parser.reset();
    CHECK(parse(parser, nested, frame));
    for (uint8_t version = 0; version < 4; version++) {
        if (version == 1) {
            continue;
        }
        auto wrong = good;
        wrong[2] = (version << 6) | TEL;
        parser.reset();
        CHECK(!parse(parser, wrong, frame));
    }
    for (uint8_t address : {uint8_t(0), uint8_t(7), uint8_t(15)}) {
        const auto len = encode(TEL, address, 0, 1, tel + 6, 14, encoded);
        parser.reset();
        const uint32_t foreign = parser.foreign_frames();
        CHECK(!parse(parser, std::vector<uint8_t>(encoded, encoded + len), frame));
        // A CRC-valid frame that is not one of our six unicast replies is the
        // bus echo the wired-or link produces, never a reply.
        CHECK(parser.foreign_frames() == foreign + 1);
    }
    parser.reset();
    for (unsigned i = 0; i < 10; i++) {
        CHECK(!parser.feed(tel[i], 10, frame));
    }
    CHECK(!parser.feed(tel[10], 4000, frame));
    CHECK(parse(parser, good, frame, 4100));

    // Producer can publish after the worker wakes. The worker must acquire
    // the snapshot first and only then sample the time used for freshness.
    Snapshot published;
    published.generation = 1;
    published.produced_us = 1001;
    published.permitted = true;
    published.slots[0] = 128;
    Safety interleaved;
    uint8_t interleaved_out[8];
    interleaved.payload(published, 1001, true, 0, interleaved_out);
    CHECK(interleaved_out[6] == 1 && interleaved_out[0] == 128);

    Snapshot snapshot;
    snapshot.generation = 1;
    snapshot.produced_us = 100;
    snapshot.permitted = true;
    snapshot.slots[0] = 255;
    Safety safety;
    uint8_t out[8];
    safety.payload(snapshot, 101, true, 0, out);
    CHECK(out[6] == 1 && out[0] == 255);
    safety.payload(snapshot, 102, false, 0, out);
    CHECK(out[6] == 0 && out[0] == 0);
    safety.payload(snapshot, 103, true, 0, out);
    CHECK(out[6] == 0); // Safety release cannot revive a cached command.
    snapshot.generation++;
    safety.payload(snapshot, 104, true, 0, out);
    CHECK(out[6] == 1);
    safety.payload(snapshot, 100100, true, 0, out);
    CHECK(out[6] == 0 && out[0] == 0);
    snapshot.produced_us = UINT32_MAX - 100;
    snapshot.generation++;
    safety.payload(snapshot, 100, true, 0, out);
    CHECK(out[6] == 1); // micros() wrap.
    snapshot.permitted = false;
    safety.payload(snapshot, 101, true, 0, out);
    CHECK(out[6] == 0);

    Cadence cadence;
    CHECK(cadence.due(0));
    CHECK(!cadence.due(999));
    CHECK(cadence.due(1000));
    CHECK(cadence.due(10500));
    CHECK(!cadence.due(11000));
    CHECK(cadence.due(11500));
    CHECK(!cadence.due(12000));
    CHECK(cadence.due(12500));
    Cadence wrap;
    CHECK(wrap.due(UINT32_MAX - 499));
    CHECK(!wrap.due(499));
    CHECK(wrap.due(500));

    parser.reset();
    CHECK(parse(parser, good, frame));
    ReplyWindow reply {100,3,16};
    CHECK(reply.accept(frame, 940));
    CHECK(!reply.accept(frame, 941));
    reply = {100,2,16};
    CHECK(!reply.accept(frame, 940));
    reply = {100,3,17};
    CHECK(!reply.accept(frame, 940));
    reply = {100,3,255};
    frame.payload[13] = 255;
    CHECK(reply.accept(frame, 900));
    // The peer shifts a 22 byte TEL one byte per 50 us tick, so 1.1 ms is the
    // floor for any reply. A window shorter than that rejects every answer.
    reply = {100,3,0};
    frame.payload[13] = 0;
    CHECK(reply.accept(frame, 2900));
    reply = {100,3,0};
    CHECK(!reply.accept(frame, 4000)); // 3900 us: past the peer's worst case
    CHECK(reply.missed == 1);
    CHECK(reply.reject_idle == 1);
    // Only one reply per poll, including across sequence wrap.
    reply = {100,3,16};
    CHECK(reply.accept(frame, 200) == false && reply.reject_seq == 1);

    // A reply that lands after the next control frame still belongs to the poll
    // that asked for it. Matching only the newest poll is what kept the whole
    // stream from ever being accepted.
    {
        ReplyWindow ring;
        frame.src = 3;
        frame.payload[13] = 16;
        ring.arm(1000, 3, 16);
        ring.arm(2000, 4, 17);
        CHECK(ring.accept(frame, 2900));
        CHECK(ring.accepted == 1);
        CHECK(ring.last_age_us == 900);   // relative to the newest poll
        CHECK(!ring.accept(frame, 2901)); // never twice
        CHECK(ring.outstanding() == 1);   // node 4 is still owed an answer
        ring.expire(5001);
        CHECK(ring.outstanding() == 0);
        CHECK(ring.missed == 1);
    }
    // Refusals keep their own count, and a full ring drops the oldest poll.
    {
        ReplyWindow ring;
        frame.src = 4;
        frame.payload[13] = 20;
        ring.arm(1000, 4, 20);
        frame.src = 3;
        CHECK(!ring.accept(frame, 1100));
        CHECK(ring.reject_node == 1);
        frame.src = 4;
        frame.payload[13] = 19;
        CHECK(!ring.accept(frame, 1100));
        CHECK(ring.reject_seq == 1);
        for (uint8_t i = 0; i < ReplyWindow::DEPTH + 1; i++) {
            ring.arm(1200 + 100 * i, uint8_t(i + 1), 0);
        }
        CHECK(ring.outstanding() == ReplyWindow::DEPTH);
        frame.src = 1; // the oldest poll is the one that had to give way
        CHECK(!ring.accept(frame, 1900));
        CHECK(ring.reject_node == 2);
    }

    Snapshot bench;
    bench.generation = 1;
    bench.produced_us = 100;
    bench.bench_until_us = 3000100;
    memset(out, 255, sizeof(out));
    bench_payload(bench, 101, false, false, out);
    // Every slot is zeroed but the poll byte is whatever the policy decided:
    // clearing it is what silenced telemetry for the whole bench window.
    CHECK(out[6] == 1 && out[7] == 255);
    for (unsigned i = 0; i < 6; i++) {
        CHECK(out[i] == 0);
    }
    // The poll byte survives the bench override: clearing it silenced telemetry
    // for the whole window, which is exactly when it is needed.
    memset(out, 0, sizeof(out));
    out[7] = 4;
    bench_payload(bench, 102, false, false, out);
    CHECK(out[7] == 4 && out[6] == 1 && out[2] == 0);
    memset(out, 0, sizeof(out));
    bench_payload(bench, 3000100, false, false, out);
    CHECK(out[6] == 0);
    bench_payload(bench, 102, true, false, out);
    CHECK(out[6] == 0);
    bench_payload(bench, 102, false, true, out);
    CHECK(out[6] == 0);
    bench_payload(bench, 100100, false, false, out);
    CHECK(out[6] == 0);
    bench.produced_us = UINT32_MAX - 100;
    bench.bench_until_us = 2000;
    bench_payload(bench, 100, false, false, out);
    CHECK(out[6] == 1);

    // Bench throttle: exactly one slot may carry a value, all others stay zero.
    bench.bench_node = 3;
    bench.bench_throttle = 128;
    memset(out, 255, sizeof(out));
    bench_payload(bench, 100, false, false, out);
    CHECK(out[6] == 1);
    CHECK(out[2] == 128);
    CHECK(out[0] == 0 && out[1] == 0 && out[3] == 0 && out[4] == 0 && out[5] == 0);
    CHECK(out[7] == 255);   // poll untouched, see above
    // An unnamed node (0) or one past the end keeps the payload all-zero.
    bench.bench_node = 0;
    bench.bench_throttle = 200;
    bench_payload(bench, 100, false, false, out);
    for (unsigned i = 0; i < 6; i++) {
        CHECK(out[i] == 0);
    }
    CHECK(out[6] == 1);
    bench.bench_node = 7;
    bench_payload(bench, 100, false, false, out);
    for (unsigned i = 0; i < 6; i++) {
        CHECK(out[i] == 0);
    }
    // Arming, inhibition, expiry and a stale producer all revoke the throttle.
    bench.bench_node = 1;
    bench.bench_throttle = 255;
    memset(out, 0, sizeof(out));
    bench_payload(bench, 100, true, false, out);
    CHECK(out[0] == 0 && out[6] == 0);
    bench_payload(bench, 100, false, true, out);
    CHECK(out[0] == 0 && out[6] == 0);
    bench_payload(bench, 2000, false, false, out);
    CHECK(out[0] == 0 && out[6] == 0);
    bench_payload(bench, 100100, false, false, out);
    CHECK(out[0] == 0 && out[6] == 0);

    CHECK(Infineon::uart_divider(100000000, 500000) == 24);
    CHECK(Infineon::uart_divider(160000000, 500000) == 39);
    CHECK(Infineon::uart_divider(100000000, 115200) == 108);
    CHECK(Infineon::uart_divider(100000000, 0) == 255);
    CHECK(Infineon::uart_divider(100000000, 1) == 255);
    CHECK(Infineon::uart_divider(100000000, UINT32_MAX) == 0);

    // ---- compact CTRL ----------------------------------------------------
    // The generator is the single source of truth for both sides' bytes.
    CHECK(crc16(reinterpret_cast<const uint8_t *>("123456789"), 9) == ESCBUS_GEN_CRC_SELFTEST);
    CHECK(crc16(nullptr, 0) == 0xFFFF);
    {
        const uint8_t eight[] = {0, 1, 2, 3, 4, 5, 6, 7};
        CHECK(crc16(eight, 8) == ESCBUS_GEN_CRC_SELFTEST2);
    }
    for (unsigned i = 0; i < ESCBUS_GEN_COMPACT_COUNT; i++) {
        uint8_t encoded_compact[COMPACT_FRAME_LEN] {};
        CHECK(encode_compact(escbus_gen_compact_seq[i], escbus_gen_compact_flags[i],
                             escbus_gen_compact_thr[i], encoded_compact) == COMPACT_FRAME_LEN);
        CHECK(memcmp(encoded_compact, escbus_gen_compact[i], COMPACT_FRAME_LEN) == 0);
        CompactFrame decoded {};
        CHECK(decode_compact(escbus_gen_compact[i], COMPACT_FRAME_LEN, decoded));
        CHECK(decoded.seq == escbus_gen_compact_seq[i]);
        CHECK(decoded.flags == escbus_gen_compact_flags[i]);
        CHECK(memcmp(decoded.thr, escbus_gen_compact_thr[i], NODE_COUNT) == 0);
    }
    // Reserved flag bits are a rejection, not a partial apply.
    {
        uint8_t out[COMPACT_FRAME_LEN] {};
        CHECK(encode_compact(1, FLAG_ARM | 0x08, escbus_gen_compact_thr[0], out) == 0);
        CompactFrame decoded {};
        auto reserved = std::vector<uint8_t>(escbus_gen_compact[0],
                                             escbus_gen_compact[0] + COMPACT_FRAME_LEN);
        reserved[3] |= 0x80;
        reserved[COMPACT_FRAME_LEN - 2] = crc16(reserved.data() + 2, COMPACT_CRC_SPAN) >> 8;
        reserved[COMPACT_FRAME_LEN - 1] = crc16(reserved.data() + 2, COMPACT_CRC_SPAN) & 0xFF;
        CHECK(!decode_compact(reserved.data(), COMPACT_FRAME_LEN, decoded));
        // Wrong length in either direction.
        CHECK(!decode_compact(escbus_gen_compact[0], COMPACT_FRAME_LEN - 1, decoded));
        CHECK(!decode_compact(escbus_gen_compact[0], COMPACT_FRAME_LEN + 1, decoded));
        // A legacy frame must not decode as compact, and vice versa.
        CHECK(!decode_compact(escbus_gen_legacy[0], COMPACT_FRAME_LEN, decoded));
        CHECK(encode_compact(0, FLAG_ARM, escbus_gen_compact_thr[0], out) == COMPACT_FRAME_LEN);
        CHECK(out[0] == COMPACT_SYNC0 && out[1] == COMPACT_SYNC1);
        CHECK(out[0] != 0xB5 || out[1] != 0xEB);
    }
    // Every single-bit corruption must be rejected: this is the CRC claim.
    for (unsigned i = 0; i < ESCBUS_GEN_COMPACT_COUNT; i++) {
        for (unsigned bit = 0; bit < COMPACT_FRAME_LEN * 8; bit++) {
            auto corrupt = std::vector<uint8_t>(escbus_gen_compact[i],
                                                escbus_gen_compact[i] + COMPACT_FRAME_LEN);
            corrupt[bit / 8] ^= uint8_t(1U << (bit % 8));
            CompactFrame decoded {};
            const bool accepted = decode_compact(corrupt.data(), COMPACT_FRAME_LEN, decoded);
            // Corrupting a sync byte makes it a different frame, not a valid one.
            CHECK(!accepted);
        }
    }
    // SEQ is not filtered: a duplicate, a jump and a wrap are all valid
    // snapshots.  That matches the legacy receiver and is what makes a replayed
    // frame idempotent rather than a reason to wait another timeout period.
    {
        CompactFrame decoded {};
        uint8_t out[COMPACT_FRAME_LEN] {};
        CHECK(encode_compact(7, FLAG_ARM, escbus_gen_compact_thr[1], out) == COMPACT_FRAME_LEN);
        CHECK(decode_compact(out, COMPACT_FRAME_LEN, decoded) && decoded.seq == 7);
        CHECK(decode_compact(out, COMPACT_FRAME_LEN, decoded) && decoded.seq == 7); // duplicate
        CHECK(encode_compact(0xFF, FLAG_ARM, escbus_gen_compact_thr[1], out) == COMPACT_FRAME_LEN);
        CHECK(decode_compact(out, COMPACT_FRAME_LEN, decoded) && decoded.seq == 0xFF);
        CHECK(encode_compact(0x00, FLAG_ARM, escbus_gen_compact_thr[1], out) == COMPACT_FRAME_LEN);
        CHECK(decode_compact(out, COMPACT_FRAME_LEN, decoded) && decoded.seq == 0x00); // wrap
        CHECK(encode_compact(0x40, FLAG_ARM, escbus_gen_compact_thr[1], out) == COMPACT_FRAME_LEN);
        CHECK(decode_compact(out, COMPACT_FRAME_LEN, decoded) && decoded.seq == 0x40); // jump
    }
    // Byte-stream splitter: arbitrary slicing, embedded SYNC, dropped and
    // inserted bytes, and noise must all still find the real frame.
    for (unsigned i = 0; i < ESCBUS_GEN_COMPACT_COUNT; i++) {
        const uint8_t *frame_bytes = escbus_gen_compact[i];
        for (unsigned split = 0; split <= COMPACT_FRAME_LEN; split++) {
            CompactParser parser;
            CompactFrame decoded {};
            bool found = false;
            for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
                found |= parser.feed(frame_bytes[b], decoded);
                if (b + 1 == split) {
                    parser.reset(); // models a resync boundary between slices
                }
            }
            // Either the whole frame arrived in one slice, or the reset
            // discarded a prefix and the frame is legitimately lost.
            if (split == 0 || split == COMPACT_FRAME_LEN) {
                CHECK(found);
                CHECK(decoded.seq == escbus_gen_compact_seq[i]);
            }
        }
    }
    {
        // A payload containing the sync bytes, a truncated candidate and a bad
        // CRC ahead of a good frame.  Nothing may skip the real frame.
        CompactParser parser;
        CompactFrame decoded {};
        const uint8_t noise[] = {0x00, 0xB5, 0xEC, 0xFF, 0x01, 0x02, 0xB5, 0xEC, 0x10};
        bool found = false;
        for (const uint8_t b : noise) {
            found |= parser.feed(b, decoded);
        }
        CHECK(!found);
        for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
            found |= parser.feed(escbus_gen_compact[0][b], decoded);
        }
        CHECK(found);
        CHECK(decoded.seq == escbus_gen_compact_seq[0]);
        CHECK(memcmp(decoded.thr, escbus_gen_compact_thr[0], NODE_COUNT) == 0);
    }
    {
        // Two frames back to back with no gap must both be found, and a frame
        // whose payload embeds a false header must not yield a phantom frame.
        CompactParser parser;
        CompactFrame decoded {};
        unsigned found = 0;
        for (unsigned i = 0; i < 2; i++) {
            for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
                if (parser.feed(escbus_gen_compact[i][b], decoded)) {
                    found++;
                    CHECK(decoded.seq == escbus_gen_compact_seq[i]);
                }
            }
        }
        CHECK(found == 2);
        // Insert a byte in the middle of a frame: the frame is lost, but the
        // parser must recover on the next one.
        CompactParser recovering;
        found = 0;
        for (unsigned b = 0; b < 5; b++) {
            found += recovering.feed(escbus_gen_compact[0][b], decoded) ? 1 : 0;
        }
        found += recovering.feed(0xAA, decoded) ? 1 : 0;
        for (unsigned b = 5; b < COMPACT_FRAME_LEN; b++) {
            found += recovering.feed(escbus_gen_compact[0][b], decoded) ? 1 : 0;
        }
        CHECK(found == 0);
        for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
            found += recovering.feed(escbus_gen_compact[1][b], decoded) ? 1 : 0;
        }
        CHECK(found == 1);
        CHECK(decoded.seq == escbus_gen_compact_seq[1]);
    }
    {
        // A dropped byte loses the frame but must not stall the parser.
        CompactParser parser;
        CompactFrame decoded {};
        bool found = false;
        for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
            if (b == 6) {
                continue;
            }
            found |= parser.feed(escbus_gen_compact[2][b], decoded);
        }
        CHECK(!found);
        found = false;
        for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
            found |= parser.feed(escbus_gen_compact[2][b], decoded);
        }
        CHECK(found);
        CHECK(decoded.seq == escbus_gen_compact_seq[2]);
    }
    // The legacy parser must be unaffected by the compact additions, and it
    // must not accept a compact frame as a legacy one.
    for (unsigned i = 0; i < ESCBUS_GEN_LEGACY_COUNT; i++) {
        Parser legacy;
        Frame legacy_frame {};
        bool found = false;
        for (unsigned b = 0; b < escbus_gen_legacy_len[i]; b++) {
            found |= legacy.feed(escbus_gen_legacy[i][b], 100, legacy_frame);
        }
        // Only the ESC-sourced replies are accepted by the FC-side parser.
        const uint8_t src = escbus_gen_legacy[i][3] >> 4;
        CHECK(found == (src >= 1 && src <= NODE_COUNT));
    }
    {
        Parser legacy;
        Frame legacy_frame {};
        bool found = false;
        for (unsigned b = 0; b < COMPACT_FRAME_LEN; b++) {
            found |= legacy.feed(escbus_gen_compact[0][b], 100, legacy_frame);
        }
        CHECK(!found);
    }
    // Mixed-format case, kept because "one parser" is not "frame origin
    // authenticated".  The production encoder builds a legal legacy PARAM_RSP
    // whose 32 byte payload begins with a whole compact CTRL (ARM, all six
    // throttles zero), and the compact parser accepts it: a compact frame has
    // no type, destination or length field to check against its container, and
    // the CRC only proves those twelve bytes are self-consistent.  Sending
    // management frames to a compact CTRL-only node is therefore an unsupported
    // configuration; this asserts the known parser behaviour and is not a
    // safety acceptance check.
    {
        uint8_t compact[COMPACT_FRAME_LEN] {};
        const uint8_t zero_thr[NODE_COUNT] {};
        CHECK(encode_compact(0x21, FLAG_ARM, zero_thr, compact) == COMPACT_FRAME_LEN);
        uint8_t payload[MAX_PAYLOAD] {};
        memcpy(payload, compact, COMPACT_FRAME_LEN);
        uint8_t mgmt[MAX_FRAME] {};
        const uint8_t mgmt_len = encode(PARAM_RSP, 1, 0, 0x42, payload, MAX_PAYLOAD, mgmt);
        CHECK(mgmt_len == MAX_FRAME);
        // The container is a well-formed legacy management frame.
        Parser legacy;
        Frame legacy_frame {};
        bool legacy_found = false;
        for (unsigned b = 0; b < mgmt_len; b++) {
            legacy_found |= legacy.feed(mgmt[b], 100, legacy_frame);
        }
        CHECK(legacy_found);
        CHECK(legacy_frame.type == PARAM_RSP);
        CHECK(legacy_frame.len == MAX_PAYLOAD);
        // The same bytes are accepted as a compact CTRL by the compact parser.
        CompactParser compact_parser;
        CompactFrame compact_frame {};
        unsigned accepted = 0;
        for (unsigned b = 0; b < mgmt_len; b++) {
            if (compact_parser.feed(mgmt[b], compact_frame)) {
                accepted++;
            }
        }
        CHECK(accepted == 1);
        CHECK(compact_frame.flags == FLAG_ARM);
        CHECK(compact_frame.seq == 0x21);
        for (unsigned slot = 0; slot < NODE_COUNT; slot++) {
            CHECK(compact_frame.thr[slot] == 0);
        }
    }
    printf("%u production protocol/safety/timing/divider checks passed\n", checks);
}
