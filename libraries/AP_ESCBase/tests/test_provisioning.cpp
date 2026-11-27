/* Host tests of the production provisioning passthrough: the 0x12..0x16 wire
 * codecs, the version 2 GCS envelope and the bounded session.  Vectors come
 * from tools/escbus/gen_vectors.py --emit-c, which tools/escbus/test_fc.py
 * runs.  Reference patterns: https://github.com/ArduPilot/ardupilot
 */
#include "../ESCBase_UpdateSession.h"
#include "escbus_generated_vectors.h"
#include <stdio.h>

using namespace ESCBus;

static unsigned checks;

static bool check(bool condition, unsigned line)
{
    checks++;
    if (!condition) {
        fprintf(stderr, "line %u: check failed\n", line);
    }
    return condition;
}

#define CHECK(expr) do { if (!check((expr), unsigned(__LINE__))) { return 1; } } while (0)

static bool feed_bytes(Parser &parser, const uint8_t *bytes, uint8_t len, Frame &frame)
{
    bool found = false;
    for (uint8_t i = 0; i < len; i++) {
        found |= parser.feed(bytes[i], 100, frame);
    }
    return found;
}

// A generated vector, decoded through the production parser, so the framing
// rules are exercised as well as the payload codec.
static bool decode_gen(uint8_t index, Frame &frame)
{
    Parser parser;
    return feed_bytes(parser, escbus_gen_prov[index], escbus_gen_prov_len[index], frame);
}

static Frame announce_frame(uint8_t src, uint8_t uid_first, uint8_t current_node, uint8_t mode)
{
    Frame frame {};
    frame.type = PROV_ANNOUNCE;
    frame.src = src;
    frame.dst = 0;
    frame.len = PROV_ANNOUNCE_LEN;
    for (uint8_t i = 0; i < 7; i++) {
        frame.payload[i] = uint8_t(uid_first + i);
    }
    frame.payload[7] = current_node;
    frame.payload[8] = mode;
    frame.payload[9] = 0;
    return frame;
}

static Frame ack_frame(uint8_t src, uint8_t request, uint8_t status, uint8_t request_seq,
                       const uint8_t *uid, uint8_t assigned_node)
{
    Frame frame {};
    frame.type = PROV_ACK;
    frame.src = src;
    frame.dst = 0;
    frame.len = PROV_ACK_LEN;
    frame.payload[0] = request;
    frame.payload[1] = status;
    frame.payload[2] = request_seq;
    memcpy(frame.payload + 3, uid, 7);
    frame.payload[10] = assigned_node;
    return frame;
}

static bool drain(ProvisioningSession &session, UpdateResult &result)
{
    return session.pop_result(result);
}

int main()
{
    const uint8_t uid[7] {1, 2, 3, 4, 5, 6, 7};
    uint8_t other_uid[7] {};
    memcpy(other_uid, uid, sizeof(other_uid));
    other_uid[0] ^= 0xFF;

    const UpdateRequestContext source(0x2201, 1, 2);

    // ---- wire constants: a distinct type range, one unassigned address
    {
        CHECK(PROV_DISCOVER == 0x12);
        CHECK(PROV_ANNOUNCE == 0x13);
        CHECK(PROV_IDENTIFY == 0x14);
        CHECK(PROV_ASSIGN == 0x15);
        CHECK(PROV_ACK == 0x16);
        CHECK(MAINT_ACK + 1 == PROV_DISCOVER);      // no hole between the ranges
        CHECK(is_prov_type(PROV_DISCOVER) && is_prov_type(PROV_ACK));
        CHECK(!is_prov_type(MAINT_ACK) && !is_prov_type(0x11) && !is_prov_type(0x17));
        CHECK(is_known_type(PROV_ANNOUNCE) && is_known_type(PROV_ACK));
        CHECK(!is_known_type(0x17) && !is_known_type(0x1F));
        CHECK(ADDR_UNASSIGNED == 0x0E && ADDR_UNASSIGNED == ESCBUS_GEN_PROV_UNASSIGNED);
        CHECK(PROV_DISCOVER_LEN == 4);
        CHECK(PROV_ANNOUNCE_LEN == 10);
        CHECK(PROV_IDENTIFY_LEN == 9);
        CHECK(PROV_ASSIGN_LEN == 9);
        CHECK(PROV_ACK_LEN == 11);
        CHECK(PROV_ACK_LEN <= MAX_PAYLOAD);
        CHECK(uint8_t(UpdateCommand::PROV_DISCOVER) == 8);
        CHECK(uint8_t(UpdateCommand::PROV_IDENTIFY) == 9);
        CHECK(uint8_t(UpdateCommand::PROV_ASSIGN) == 10);
        CHECK(ESCBUS_GEN_PROV_COUNT == 8);
        CHECK(ESCBUS_GEN_PROV_MAX_LEN <= MAX_FRAME);
        CHECK(ESCBUS_GEN_PROV_MAX_PAYLOAD <= MAX_PAYLOAD);
        CHECK(PROV_MODE_BOOTLOADER == 1 && PROV_MODE_BOOTAPP == 2);
        CHECK(prov_status_known(PROV_OK) && prov_status_known(PROV_ERR_FLASH));
        CHECK(!prov_status_known(0x04));
        CHECK(prov_node_valid(0) && prov_node_valid(1) && prov_node_valid(NODE_COUNT));
        CHECK(!prov_node_valid(NODE_COUNT + 1));
        CHECK(prov_slot_count_valid(1) && prov_slot_count_valid(32));
        CHECK(!prov_slot_count_valid(0) && !prov_slot_count_valid(33));
        CHECK(prov_slot_ms_valid(1) && prov_slot_ms_valid(20));
        CHECK(!prov_slot_ms_valid(0) && !prov_slot_ms_valid(21));
        CHECK(prov_duration_valid(1) && prov_duration_valid(50));
        CHECK(!prov_duration_valid(0) && !prov_duration_valid(51));
    }

    // ---- encoders must equal the shared generator byte-for-byte
    {
        uint8_t frame[MAX_FRAME] {};
        uint8_t len = encode_prov_discover(0x70, ESCBUS_GEN_PROV_SEED,
                                           ESCBUS_GEN_PROV_SLOT_COUNT,
                                           ESCBUS_GEN_PROV_SLOT_MS, frame);
        CHECK(len == escbus_gen_prov_len[0]);
        CHECK(memcmp(frame, escbus_gen_prov[0], len) == 0);
        CHECK(frame[3] == 0x0F);              // broadcast dst
        CHECK(frame[2] == uint8_t(0x40 | PROV_DISCOVER));
        len = encode_prov_identify(0x73, escbus_gen_prov_uid, ESCBUS_GEN_PROV_DURATION, frame);
        CHECK(len == escbus_gen_prov_len[3]);
        CHECK(memcmp(frame, escbus_gen_prov[3], len) == 0);
        len = encode_prov_assign(0x74, escbus_gen_prov_uid, ESCBUS_GEN_PROV_NEW_NODE, frame);
        CHECK(len == escbus_gen_prov_len[4]);
        CHECK(memcmp(frame, escbus_gen_prov[4], len) == 0);

        // Encoder argument validation: no way to broadcast an empty UID, an
        // out-of-range slot table, duration or address.
        const uint8_t zero_uid[7] {};
        CHECK(encode_prov_discover(1, 0, 0, 3, frame) == 0);
        CHECK(encode_prov_discover(1, 0, 33, 3, frame) == 0);
        CHECK(encode_prov_discover(1, 0, 6, 0, frame) == 0);
        CHECK(encode_prov_discover(1, 0, 6, 21, frame) == 0);
        CHECK(encode_prov_identify(1, nullptr, 10, frame) == 0);
        CHECK(encode_prov_identify(1, zero_uid, 10, frame) == 0);
        CHECK(encode_prov_identify(1, uid, 0, frame) == 0);
        CHECK(encode_prov_identify(1, uid, 51, frame) == 0);
        CHECK(encode_prov_assign(1, nullptr, 1, frame) == 0);
        CHECK(encode_prov_assign(1, zero_uid, 1, frame) == 0);
        CHECK(encode_prov_assign(1, uid, 0, frame) == 0);
        CHECK(encode_prov_assign(1, uid, NODE_COUNT + 1, frame) == 0);
    }

    // ---- announce/ACK decoders: every field, and fail-closed rejection
    {
        Frame generated {};
        ProvAnnounce announce {};
        CHECK(decode_gen(1, generated));
        CHECK(generated.src == ADDR_UNASSIGNED);
        CHECK(decode_prov_announce(generated, announce));
        CHECK(memcmp(announce.uid, escbus_gen_prov_uid, 7) == 0);
        CHECK(announce.current_node == 0 && announce.mode == PROV_MODE_BOOTLOADER);

        CHECK(decode_gen(2, generated));
        CHECK(generated.src == 3);
        CHECK(decode_prov_announce(generated, announce));
        CHECK(announce.current_node == 3 && announce.mode == PROV_MODE_BOOTAPP);

        Frame bad = generated;
        bad.len = PROV_ANNOUNCE_LEN - 1;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.len = PROV_ANNOUNCE_LEN + 1;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.dst = 1;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.src = 0;                                     // FC own echo
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.src = ADDR_BROADCAST;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.type = PROV_ACK;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        memset(bad.payload, 0, 7);                       // zero UID
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.payload[7] = NODE_COUNT + 1;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.payload[8] = 0;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.payload[8] = 3;
        CHECK(!decode_prov_announce(bad, announce));
        bad = generated;
        bad.payload[9] = 1;                              // reserved must be zero
        CHECK(!decode_prov_announce(bad, announce));

        ProvAck ack {};
        CHECK(decode_gen(5, generated));
        CHECK(generated.src == ADDR_UNASSIGNED);
        CHECK(decode_prov_ack(generated, ack));
        CHECK(ack.request == PROV_IDENTIFY && ack.status == PROV_OK);
        CHECK(ack.request_seq == 0x73 && ack.assigned_node == 0);
        CHECK(memcmp(ack.uid, escbus_gen_prov_uid, 7) == 0);

        CHECK(decode_gen(6, generated));
        CHECK(decode_prov_ack(generated, ack));
        CHECK(ack.request == PROV_ASSIGN && ack.status == PROV_OK);
        CHECK(ack.request_seq == 0x74 && ack.assigned_node == ESCBUS_GEN_PROV_NEW_NODE);

        CHECK(decode_gen(7, generated));
        CHECK(decode_prov_ack(generated, ack));
        CHECK(ack.status == PROV_ERR_STATE && ack.assigned_node == 0);

        bad = generated;
        bad.len = PROV_ACK_LEN - 1;
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        bad.dst = ADDR_BROADCAST;
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        bad.src = 0;
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        bad.payload[0] = PROV_ANNOUNCE;                  // not an acknowledged request
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        bad.payload[0] = PROV_DISCOVER;
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        bad.payload[1] = 0x04;                           // unknown status
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        memset(bad.payload + 3, 0, 7);
        CHECK(!decode_prov_ack(bad, ack));
        bad = generated;
        bad.payload[10] = NODE_COUNT + 1;
        CHECK(!decode_prov_ack(bad, ack));
    }

    // ---- parser acceptance: only ANNOUNCE/ACK addressed to the FC, and an
    // unassigned source is admitted for those two types only.
    {
        for (uint8_t i = 0; i < ESCBUS_GEN_PROV_COUNT; i++) {
            Parser parser;
            Frame frame {};
            const bool found = feed_bytes(parser, escbus_gen_prov[i],
                                         escbus_gen_prov_len[i], frame);
            const uint8_t type = escbus_gen_prov_type[i];
            const bool reply = type == PROV_ANNOUNCE || type == PROV_ACK;
            CHECK(found == reply);
            if (found) {
                CHECK(frame.dst == 0);
                CHECK(escbus_gen_prov_dst[i] == 0);
            }
        }

        uint8_t frame_bytes[MAX_FRAME] {};
        Parser parser;
        Frame frame {};
        // Own broadcast echo (src 0): never a reply, not even to itself.
        uint8_t payload[PROV_ANNOUNCE_LEN] {};
        memcpy(payload, escbus_gen_prov_payload[1], sizeof(payload));
        const uint8_t len = encode(PROV_ANNOUNCE, 0, 0, 1, payload, sizeof(payload),
                                   frame_bytes);
        CHECK(len == PROV_ANNOUNCE_LEN + 8);
        CHECK(!feed_bytes(parser, frame_bytes, len, frame));

        // An unassigned announce addressed to another node is not ours.
        parser.reset();
        const uint8_t unicast_len = encode(PROV_ANNOUNCE, ADDR_UNASSIGNED, 3, 1,
                                           payload, sizeof(payload), frame_bytes);
        CHECK(!feed_bytes(parser, frame_bytes, unicast_len, frame));

        // A maintenance ACK from the unassigned address is not admitted: only
        // the two provisioning replies may source from 0x0E.
        parser.reset();
        uint8_t ack_payload[MAINT_ACK_LEN] {};
        ack_payload[0] = MAINT_LOCK;
        ack_payload[2] = 3;
        const uint8_t ack_len = encode(MAINT_ACK, ADDR_UNASSIGNED, 0, 2,
                                       ack_payload, sizeof(ack_payload), frame_bytes);
        CHECK(!feed_bytes(parser, frame_bytes, ack_len, frame));

        // An unknown type is rejected even with a valid CRC.
        parser.reset();
        uint8_t raw[8] {0xB5, 0xEB, uint8_t(0x40 | 0x17), 0x30, 0x01, 0x00, 0, 0};
        const uint16_t crc = crc16(raw + 2, 4);
        raw[6] = uint8_t(crc >> 8);
        raw[7] = uint8_t(crc & 0xFF);
        CHECK(!feed_bytes(parser, raw, sizeof(raw), frame));

        // CRC mutation: every single-bit flip of a provisioning reply must
        // stop being a frame.
        for (uint8_t i = 0; i < ESCBUS_GEN_PROV_COUNT; i++) {
            const uint8_t type = escbus_gen_prov_type[i];
            if (type != PROV_ANNOUNCE && type != PROV_ACK) {
                continue;
            }
            bool any = false;
            for (uint8_t byte_index = 0; byte_index < escbus_gen_prov_len[i]; byte_index++) {
                for (uint8_t bit = 0; bit < 8; bit++) {
                    uint8_t mutated[ESCBUS_GEN_PROV_MAX_LEN] {};
                    memcpy(mutated, escbus_gen_prov[i], escbus_gen_prov_len[i]);
                    mutated[byte_index] ^= uint8_t(1U << bit);
                    Parser mutated_parser;
                    Frame mutated_frame {};
                    any |= feed_bytes(mutated_parser, mutated,
                                      escbus_gen_prov_len[i], mutated_frame);
                }
            }
            CHECK(!any);
        }
    }

    // ---- version 2 GCS envelope: parse and reject
    {
        const uint8_t discover[PROV_DISCOVER_REQUEST_LEN] {
            0xE1, 0x02, uint8_t(UpdateCommand::PROV_DISCOVER),
            0x34, 0x12, 6, 3
        };
        ProvisionRequest request;
        CHECK(PROV_DISCOVER_REQUEST_LEN == 7);
        CHECK(PROV_TARGET_REQUEST_LEN == 12);
        CHECK(parse_provision_request(discover, sizeof(discover), request));
        CHECK(request.command == UpdateCommand::PROV_DISCOVER);
        CHECK(request.seed == 0x1234 && request.slot_count == 6 && request.slot_ms == 3);

        uint8_t changed[PROV_TARGET_REQUEST_LEN] {};
        memcpy(changed, discover, sizeof(discover));
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN - 1, request));
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN + 1, request));
        CHECK(!parse_provision_request(nullptr, PROV_DISCOVER_REQUEST_LEN, request));
        changed[1] = 0x01;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        memcpy(changed, discover, sizeof(discover));
        changed[0] = 0xE2;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        memcpy(changed, discover, sizeof(discover));
        changed[2] = uint8_t(UpdateCommand::EXIT);
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        changed[2] = uint8_t(TransferCommand::RUN);
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        changed[2] = 11;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        memcpy(changed, discover, sizeof(discover));
        changed[5] = 0;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        changed[5] = 33;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        memcpy(changed, discover, sizeof(discover));
        changed[6] = 0;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));
        changed[6] = 21;
        CHECK(!parse_provision_request(changed, PROV_DISCOVER_REQUEST_LEN, request));

        uint8_t identify[PROV_TARGET_REQUEST_LEN] {
            0xE1, 0x02, uint8_t(UpdateCommand::PROV_IDENTIFY),
            1, 2, 3, 4, 5, 6, 7, 10, 0
        };
        CHECK(parse_provision_request(identify, sizeof(identify), request));
        CHECK(request.command == UpdateCommand::PROV_IDENTIFY);
        CHECK(memcmp(request.uid, uid, 7) == 0 && request.duration_100ms == 10);
        memcpy(changed, identify, sizeof(identify));
        changed[10] = 0;
        CHECK(!parse_provision_request(changed, sizeof(changed), request));
        changed[10] = 51;
        CHECK(!parse_provision_request(changed, sizeof(changed), request));
        memcpy(changed, identify, sizeof(identify));
        changed[11] = 1;                                 // reserved must be zero
        CHECK(!parse_provision_request(changed, sizeof(changed), request));
        memcpy(changed, identify, sizeof(identify));
        memset(changed + 3, 0, 7);
        CHECK(!parse_provision_request(changed, sizeof(changed), request));
        CHECK(!parse_provision_request(changed, sizeof(changed) - 1, request));

        uint8_t assign[PROV_TARGET_REQUEST_LEN] {
            0xE1, 0x02, uint8_t(UpdateCommand::PROV_ASSIGN),
            1, 2, 3, 4, 5, 6, 7, 4, 0
        };
        CHECK(parse_provision_request(assign, sizeof(assign), request));
        CHECK(request.command == UpdateCommand::PROV_ASSIGN && request.node == 4);
        memcpy(changed, assign, sizeof(assign));
        changed[10] = 0;
        CHECK(!parse_provision_request(changed, sizeof(changed), request));
        changed[10] = NODE_COUNT + 1;
        CHECK(!parse_provision_request(changed, sizeof(changed), request));
        memcpy(changed, assign, sizeof(assign));
        changed[11] = 1;
        CHECK(!parse_provision_request(changed, sizeof(changed), request));

        // A 12-byte provisioning packet is never read as an update envelope,
        // nor a 7-byte one as a session request.
        TransferRequest transfer;
        UpdateRequest session_request;
        CHECK(!parse_transfer_request(identify, sizeof(identify), transfer));
        CHECK(!parse_transfer_request(assign, sizeof(assign), transfer));
        CHECK(!parse_session_request(identify, sizeof(identify), session_request));
        CHECK(!parse_session_request(discover, sizeof(discover), session_request));

        // The transport gate admits the exact provisioning lengths and still
        // refuses the legacy 9-byte request.
        CHECK(valid_update_transport(0, 0, 0, PROV_DISCOVER_REQUEST_LEN));
        CHECK(valid_update_transport(0, 0, 0, PROV_TARGET_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 0, 0, PROV_DISCOVER_REQUEST_LEN - 1));
        CHECK(!valid_update_transport(0, 0, 0, 9));
        CHECK(!valid_update_transport(1, 0, 0, PROV_DISCOVER_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 115200, 0, PROV_TARGET_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 0, 1, PROV_TARGET_REQUEST_LEN));
    }

    ProvisionRequest discover_request;
    discover_request.command = UpdateCommand::PROV_DISCOVER;
    discover_request.seed = 0x1234;
    discover_request.slot_count = 6;
    discover_request.slot_ms = 3;

    ProvisionRequest identify_request;
    identify_request.command = UpdateCommand::PROV_IDENTIFY;
    memcpy(identify_request.uid, uid, sizeof(identify_request.uid));
    identify_request.duration_100ms = 10;

    ProvisionRequest assign_request;
    assign_request.command = UpdateCommand::PROV_ASSIGN;
    memcpy(assign_request.uid, uid, sizeof(assign_request.uid));
    assign_request.node = 4;

    // ---- admission refuses every unsafe, out-of-range or busy request
    {
        ProvisioningSession session;
        CHECK(!session.begin(source, discover_request, false, true, false, true, 0));
        CHECK(!session.begin(source, discover_request, true, false, false, true, 0));
        CHECK(!session.begin(source, discover_request, true, true, true, true, 0));
        CHECK(!session.begin(UpdateRequestContext(0, 1, 2), discover_request,
                             true, true, false, true, 0));
        // An admitted update session owns the UART and the reply context.
        CHECK(!session.begin(source, discover_request, true, true, false, false, 0));
        CHECK(!session.active());
        CHECK(session.state() == ProvisioningSession::State::IDLE);

        ProvisionRequest bad = discover_request;
        bad.slot_count = 0;
        CHECK(!session.begin(source, bad, true, true, false, true, 0));
        bad = discover_request;
        bad.slot_ms = 21;
        CHECK(!session.begin(source, bad, true, true, false, true, 0));
        bad = discover_request;
        bad.command = UpdateCommand::BEGIN;
        CHECK(!session.begin(source, bad, true, true, false, true, 0));
        bad = identify_request;
        memset(bad.uid, 0, sizeof(bad.uid));
        CHECK(!session.begin(source, bad, true, true, false, true, 0));
        bad = assign_request;
        bad.node = 0;
        CHECK(!session.begin(source, bad, true, true, false, true, 0));
        // A refusal is silent: no QUEUED event was ever produced.
        UpdateResult result;
        CHECK(!drain(session, result));
    }

    // ---- discovery: bounded window, one DISCOVERED per UID, then COMPLETED
    {
        ProvisioningSession session;
        CHECK(session.begin(source, discover_request, true, true, false, true, 1000));
        CHECK(session.active());
        CHECK(session.state() == ProvisioningSession::State::DISCOVERING);
        CHECK(session.window_ms() == 6 * 3 + PROV_DISCOVER_SLACK_MS);
        CHECK(session.owner() == source.owner);

        UpdateResult result;
        CHECK(drain(session, result));
        CHECK(result.owner == source.owner);
        CHECK(result.command == uint8_t(UpdateCommand::PROV_DISCOVER));
        CHECK(result.status == UpdateResultStatus::QUEUED);
        CHECK(result.length == discover_request.seed && result.node == 0);

        ProvisioningSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        uint8_t expected[MAX_FRAME] {};
        const uint8_t expected_len = encode_prov_discover(out.seq, discover_request.seed,
                                                          discover_request.slot_count,
                                                          discover_request.slot_ms, expected);
        CHECK(out.len == expected_len && memcmp(out.bytes, expected, out.len) == 0);
        CHECK(out.request == PROV_DISCOVER);        // wire TYPE, not the GCS command
        CHECK(!session.next_frame(1000, out));      // one request per round

        // Two announcers with distinct UIDs decoded through the production parser.
        Frame announce3 {}, announce_unassigned {};
        CHECK(decode_gen(2, announce3));
        const uint8_t unassigned_uid[7] { 0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16 };
        announce_unassigned = announce_frame(ADDR_UNASSIGNED, 0x10, 0, PROV_MODE_BOOTLOADER);

        session.consume(announce3, 1001);
        CHECK(session.discovered() == 1);
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::DISCOVERED);
        CHECK(result.node == 3 && result.sequence == PROV_MODE_BOOTAPP);
        CHECK(result.length == discover_request.seed && result.esc_status == 0xFF);
        CHECK(memcmp(result.uid, escbus_gen_prov_uid, 7) == 0);

        session.consume(announce3, 1002);            // duplicate UID
        CHECK(session.discovered() == 1);
        CHECK(!drain(session, result));

        session.consume(announce_unassigned, 1003);
        CHECK(session.discovered() == 2);
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::DISCOVERED);
        CHECK(result.node == 0 && result.sequence == PROV_MODE_BOOTLOADER);
        CHECK(memcmp(result.uid, unassigned_uid, 7) == 0);

        // A response that is not an announce carries no discovery.
        session.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, PROV_OK, 1, uid, 0), 1004);
        CHECK(session.discovered() == 2);
        CHECK(!drain(session, result));

        const uint32_t window = session.window_ms();
        session.tick(1000 + window - 1, true, true, false);
        CHECK(session.active());
        session.tick(1000 + window, true, true, false);
        CHECK(!session.active());
        CHECK(session.state() == ProvisioningSession::State::IDLE);
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.length == discover_request.seed && result.node == 0);

        // A late announce is outside the round and is not reported.
        session.consume(announce_frame(ADDR_UNASSIGNED, 0x90, 0, PROV_MODE_BOOTLOADER),
                        1000 + window + 1);
        CHECK(!drain(session, result));
        CHECK(session.discovered() == 2);
    }

    // ---- the listen window follows the request and is capped at 500 ms
    {
        ProvisioningSession quick;
        ProvisionRequest request = discover_request;
        request.slot_count = 1;
        request.slot_ms = 1;
        CHECK(quick.begin(source, request, true, true, false, true, 0));
        CHECK(quick.window_ms() == 1 + PROV_DISCOVER_SLACK_MS);

        ProvisioningSession slow;
        request.slot_count = 32;
        request.slot_ms = 20;
        CHECK(slow.begin(source, request, true, true, false, true, 0));
        CHECK(slow.window_ms() == PROV_DISCOVER_MAX_WINDOW_MS);

        ProvisioningSession mid;
        request.slot_count = 6;
        request.slot_ms = 20;
        CHECK(mid.begin(source, request, true, true, false, true, 0));
        CHECK(mid.window_ms() == 6 * 20 + PROV_DISCOVER_SLACK_MS);

        // The window starts when the request reaches the wire.
        ProvisioningSession late_send;
        CHECK(late_send.begin(source, discover_request, true, true, false, true, 0));
        ProvisioningSession::OutFrame out;
        CHECK(late_send.next_frame(5000, out));
        late_send.tick(5000 + late_send.window_ms() - 1, true, true, false);
        CHECK(late_send.active());
        late_send.tick(5000 + late_send.window_ms(), true, true, false);
        CHECK(!late_send.active());
    }

    // ---- discovery deduplication is bounded by the bus address count
    {
        ProvisioningSession session;
        CHECK(session.begin(source, discover_request, true, true, false, true, 0));
        ProvisioningSession::OutFrame out;
        CHECK(session.next_frame(0, out));
        for (uint8_t node = 1; node <= NODE_COUNT; node++) {
            session.consume(announce_frame(node, uint8_t(0x10 * node), node, PROV_MODE_BOOTAPP), 1);
        }
        CHECK(session.discovered() == NODE_COUNT);
        session.consume(announce_frame(ADDR_UNASSIGNED, 0x80, 0, PROV_MODE_BOOTLOADER), 2);
        CHECK(session.discovered() == NODE_COUNT);   // seventh UID refused
        UpdateResult result;
        uint8_t discovered = 0;
        while (drain(session, result)) {
            if (result.status == UpdateResultStatus::DISCOVERED) {
                discovered++;
            }
        }
        CHECK(discovered == NODE_COUNT);

        // An announce with a zero UID cannot name a node and is not reported.
        ProvisioningSession zero;
        CHECK(zero.begin(source, discover_request, true, true, false, true, 0));
        CHECK(zero.next_frame(0, out));
        Frame zero_uid {};
        zero_uid.type = PROV_ANNOUNCE;
        zero_uid.src = 1;
        zero_uid.dst = 0;
        zero_uid.len = PROV_ANNOUNCE_LEN;
        zero_uid.payload[8] = PROV_MODE_BOOTAPP;
        zero.consume(zero_uid, 1);
        CHECK(zero.discovered() == 0);
        while (drain(zero, result)) {}
        CHECK(zero.discovered() == 0);
    }

    // ---- IDENTIFY matches one ACK, or reports failure/timeout
    {
        ProvisioningSession session;
        CHECK(session.begin(source, identify_request, true, true, false, true, 0));
        CHECK(session.window_ms() == PROV_IDENTIFY_TIMEOUT_MS);
        UpdateResult result;
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::QUEUED);
        CHECK(result.command == uint8_t(UpdateCommand::PROV_IDENTIFY));
        CHECK(result.length == identify_request.duration_100ms);
        CHECK(memcmp(result.uid, uid, 7) == 0);

        ProvisioningSession::OutFrame out;
        CHECK(session.next_frame(0, out));
        uint8_t expected[MAX_FRAME] {};
        const uint8_t expected_len = encode_prov_identify(out.seq, uid,
                                                          identify_request.duration_100ms,
                                                          expected);
        CHECK(out.len == expected_len && memcmp(out.bytes, expected, out.len) == 0);

        // Stale sequence, another UID and another request type are not this
        // request's answer; none of them may end the round.
        session.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, PROV_OK,
                                  uint8_t(out.seq + 1), uid, 0), 1);
        CHECK(session.active());
        session.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, PROV_OK, out.seq,
                                  other_uid, 0), 2);
        CHECK(session.active());
        session.consume(ack_frame(ADDR_UNASSIGNED, PROV_ASSIGN, PROV_OK, out.seq,
                                  uid, 4), 3);
        CHECK(session.active());
        // An unknown status is not decodable, so it cannot end the round.
        session.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, 0x04, out.seq, uid, 0), 4);
        CHECK(session.active());

        // The matching ACK from an unassigned node reports node 0.
        session.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, PROV_OK, out.seq,
                                  uid, 0), 5);
        CHECK(!session.active());
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.node == 0 && result.esc_status == PROV_OK);

        // An identified node that already has an address reports it.
        ProvisioningSession assigned;
        CHECK(assigned.begin(source, identify_request, true, true, false, true, 0));
        CHECK(drain(assigned, result));              // QUEUED
        CHECK(assigned.next_frame(0, out));
        assigned.consume(ack_frame(3, PROV_IDENTIFY, PROV_OK, out.seq, uid, 0), 1);
        CHECK(drain(assigned, result));
        CHECK(result.status == UpdateResultStatus::COMPLETED && result.node == 3);

        // A refused IDENTIFY carries the node's reason.
        ProvisioningSession refused;
        CHECK(refused.begin(source, identify_request, true, true, false, true, 0));
        CHECK(drain(refused, result));               // QUEUED
        CHECK(refused.next_frame(0, out));
        refused.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, PROV_ERR_STATE,
                                  out.seq, uid, 0), 1);
        CHECK(!refused.active());
        CHECK(drain(refused, result));
        CHECK(result.status == UpdateResultStatus::FAILED);
        CHECK(result.esc_status == PROV_ERR_STATE);

        // Silence is a TIMEOUT, not a success, and a late ACK is not taken.
        ProvisioningSession silent;
        CHECK(silent.begin(source, identify_request, true, true, false, true, 0));
        CHECK(drain(silent, result));                // QUEUED
        CHECK(silent.next_frame(0, out));
        silent.tick(PROV_IDENTIFY_TIMEOUT_MS - 1, true, true, false);
        CHECK(silent.active());
        silent.tick(PROV_IDENTIFY_TIMEOUT_MS, true, true, false);
        CHECK(!silent.active());
        CHECK(drain(silent, result));
        CHECK(result.status == UpdateResultStatus::TIMEOUT && result.esc_status == 0xFF);
        silent.consume(ack_frame(ADDR_UNASSIGNED, PROV_IDENTIFY, PROV_OK, out.seq, uid, 0),
                       PROV_IDENTIFY_TIMEOUT_MS);
        CHECK(!drain(silent, result));

        // A failed write is reported, not retried.
        ProvisioningSession broken;
        CHECK(broken.begin(source, identify_request, true, true, false, true, 0));
        CHECK(drain(broken, result));                // QUEUED
        CHECK(broken.next_frame(0, out));
        broken.send_failed();
        CHECK(!broken.active());
        CHECK(drain(broken, result));
        CHECK(result.status == UpdateResultStatus::FAILED && result.esc_status == 0xFF);
    }

    // ---- ASSIGN reports the assigned node, an error, or a timeout
    {
        ProvisioningSession session;
        CHECK(session.begin(source, assign_request, true, true, false, true, 0));
        CHECK(session.window_ms() == PROV_ASSIGN_TIMEOUT_MS);
        UpdateResult result;
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::QUEUED);
        CHECK(result.command == uint8_t(UpdateCommand::PROV_ASSIGN));
        CHECK(result.length == assign_request.node);

        ProvisioningSession::OutFrame out;
        CHECK(session.next_frame(0, out));
        uint8_t expected[MAX_FRAME] {};
        const uint8_t expected_len = encode_prov_assign(out.seq, uid, assign_request.node,
                                                        expected);
        CHECK(out.len == expected_len && memcmp(out.bytes, expected, out.len) == 0);
        CHECK(out.bytes[3] == ADDR_BROADCAST);

        session.consume(ack_frame(assign_request.node, PROV_ASSIGN, PROV_OK, out.seq,
                                  other_uid, assign_request.node), 1);
        CHECK(session.active());                     // another UID's reply
        session.consume(ack_frame(assign_request.node, PROV_ASSIGN, PROV_OK, out.seq,
                                  uid, assign_request.node), 2);
        CHECK(!session.active());
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.node == assign_request.node && result.esc_status == PROV_OK);

        ProvisioningSession failed;
        CHECK(failed.begin(source, assign_request, true, true, false, true, 0));
        CHECK(drain(failed, result));                // QUEUED
        CHECK(failed.next_frame(0, out));
        failed.consume(ack_frame(ADDR_UNASSIGNED, PROV_ASSIGN, PROV_ERR_FLASH, out.seq,
                                 uid, 0), 1);
        CHECK(!failed.active());
        CHECK(drain(failed, result));
        CHECK(result.status == UpdateResultStatus::FAILED);
        CHECK(result.esc_status == PROV_ERR_FLASH);
        CHECK(result.node == 0);

        ProvisioningSession silent;
        CHECK(silent.begin(source, assign_request, true, true, false, true, 0));
        CHECK(drain(silent, result));                // QUEUED
        CHECK(silent.next_frame(0, out));
        silent.tick(PROV_ASSIGN_TIMEOUT_MS - 1, true, true, false);
        CHECK(silent.active());
        silent.tick(PROV_ASSIGN_TIMEOUT_MS, true, true, false);
        CHECK(!silent.active());
        CHECK(drain(silent, result));
        CHECK(result.status == UpdateResultStatus::TIMEOUT && result.esc_status == 0xFF);
    }

    // ---- an unsafe vehicle aborts the round immediately
    {
        ProvisioningSession session;
        CHECK(session.begin(source, discover_request, true, true, false, true, 0));
        ProvisioningSession::OutFrame out;
        CHECK(session.next_frame(0, out));
        UpdateResult result;
        CHECK(drain(session, result));               // QUEUED
        session.tick(1, true, true, true);           // emergency stop
        CHECK(!session.active());
        CHECK(drain(session, result));
        CHECK(result.status == UpdateResultStatus::ABORTED);

        ProvisioningSession armed;
        CHECK(armed.begin(source, identify_request, true, true, false, true, 0));
        CHECK(armed.next_frame(0, out));
        CHECK(drain(armed, result));                 // QUEUED
        armed.tick(1, false, true, false);           // armed
        CHECK(!armed.active());
        CHECK(drain(armed, result));
        CHECK(result.status == UpdateResultStatus::ABORTED);

        ProvisioningSession safety;
        CHECK(safety.begin(source, assign_request, true, true, false, true, 0));
        CHECK(safety.next_frame(0, out));
        CHECK(drain(safety, result));                // QUEUED
        safety.tick(1, true, false, false);          // safety switch engaged
        CHECK(!safety.active());
        CHECK(drain(safety, result));
        CHECK(result.status == UpdateResultStatus::ABORTED);
    }

    // ---- provisioning and update sessions are mutually exclusive
    {
        UpdateSession update;
        ProvisioningSession provisioning;
        CHECK(update_admission_allowed(update, provisioning));

        UpdateSession::Admission admission;
        admission.source = source;
        admission.node = 3;
        memcpy(admission.uid, uid, sizeof(admission.uid));
        admission.nonce = 0x55;
        CHECK(update.begin(admission, true, true, false, 0));
        CHECK(!update_admission_allowed(update, provisioning));
        CHECK(!provisioning.begin(source, discover_request, true, true, false,
                                  update_admission_allowed(update, provisioning), 0));
        CHECK(!provisioning.active());

        UpdateSession idle;
        ProvisioningSession round;
        CHECK(round.begin(source, discover_request, true, true, false,
                          update_admission_allowed(idle, round), 0));
        CHECK(round.active());
        CHECK(!update_admission_allowed(idle, round));
        // UpdateSession itself knows nothing about provisioning: the FC-level
        // predicate is what refuses BEGIN while a round is active.
        CHECK(idle.begin(admission, true, true, false, 0));
    }

    // ---- provisioning results travel in the fixed 20-byte envelope
    {
        ProvisioningSession session;
        CHECK(session.begin(source, discover_request, true, true, false, true, 0));
        ProvisioningSession::OutFrame out;
        CHECK(session.next_frame(0, out));
        session.consume(announce_frame(ADDR_UNASSIGNED, 0x40, 0, PROV_MODE_BOOTLOADER), 1);

        UpdateResult result;
        CHECK(drain(session, result));               // QUEUED
        CHECK(drain(session, result));               // DISCOVERED
        CHECK(result.status == UpdateResultStatus::DISCOVERED);
        CHECK(uint8_t(result.status) == 6);

        uint8_t encoded[UPDATE_RESULT_LEN] {};
        CHECK(encode_update_result(result, encoded) == UPDATE_RESULT_LEN);
        UpdateResult decoded;
        CHECK(decode_update_result(encoded, sizeof(encoded), decoded));
        CHECK(decoded.command == uint8_t(UpdateCommand::PROV_DISCOVER));
        CHECK(decoded.status == UpdateResultStatus::DISCOVERED);
        CHECK(memcmp(decoded.uid, result.uid, 7) == 0);
        CHECK(decoded.sequence == PROV_MODE_BOOTLOADER);

        // DISCOVERED belongs to PROV_DISCOVER only.
        encoded[2] = uint8_t(UpdateCommand::PROV_ASSIGN);
        CHECK(!decode_update_result(encoded, sizeof(encoded), decoded));

        // An update result still has to name a node and a nonzero UID, so a
        // provisioning-shaped packet cannot impersonate one.
        encoded[2] = uint8_t(UpdateCommand::BEGIN);
        CHECK(!decode_update_result(encoded, sizeof(encoded), decoded));
    }

    printf("%u provisioning passthrough checks passed\n", checks);
    return 0;
}
