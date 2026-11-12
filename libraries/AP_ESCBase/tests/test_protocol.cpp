/* Host tests of production code; vectors from tools/escbus/gen_vectors.py.
 * Reference patterns: https://github.com/ArduPilot/ardupilot
 */
#include "../ESCBase_Protocol.h"
#include "../../AP_HAL_Infineon/UARTBaud.h"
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
        CHECK(!parse(parser, std::vector<uint8_t>(encoded, encoded + len), frame));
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
    reply = {100,3,16};
    CHECK(!reply.accept(frame, 1100));
    reply = {100,3,255};
    frame.payload[13] = 255;
    CHECK(reply.accept(frame, 900));
    reply = {1100,3,0};
    CHECK(!reply.accept(frame, 1900));
    frame.payload[13] = 0;
    CHECK(reply.accept(frame, 1900));

    Snapshot bench;
    bench.generation = 1;
    bench.produced_us = 100;
    bench.bench_until_us = 3000100;
    memset(out, 255, sizeof(out));
    bench_payload(bench, 101, false, false, out);
    CHECK(out[6] == 1 && out[7] == 0);
    for (unsigned i = 0; i < 6; i++) {
        CHECK(out[i] == 0);
    }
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

    CHECK(Infineon::uart_divider(100000000, 500000) == 24);
    CHECK(Infineon::uart_divider(160000000, 500000) == 39);
    CHECK(Infineon::uart_divider(100000000, 115200) == 108);
    CHECK(Infineon::uart_divider(100000000, 0) == 255);
    CHECK(Infineon::uart_divider(100000000, 1) == 255);
    CHECK(Infineon::uart_divider(100000000, UINT32_MAX) == 0);
    printf("%u production protocol/safety/timing/divider checks passed\n", checks);
}
