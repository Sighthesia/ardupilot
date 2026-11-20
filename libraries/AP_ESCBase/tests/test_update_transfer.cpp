/* Host tests of the offline AP_ESCBase ERASE/DATA/VERIFY/RUN model.
 *
 * The model is deliberately not wired to SERIAL_CONTROL: the production
 * request parser below is exercised only to prove that it still rejects every
 * transfer command.  No test opens a port or touches a flash device.
 *
 * Reference patterns: https://github.com/ArduPilot/ardupilot
 */
#include "../ESCBase_UpdateSession.h"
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
#define REQUIRE(expr) do { if (!check((expr), unsigned(__LINE__))) { return false; } } while (0)

static const uint8_t uid[7] {1, 2, 3, 4, 5, 6, 7};
static const uint32_t owner = 0x1234;
static const uint16_t token = 0xCAFE;

static uint32_t le32(const uint8_t *p)
{
    return uint32_t(p[0]) | (uint32_t(p[1]) << 8) |
           (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

static bool make_ack(uint8_t node, uint8_t request, uint8_t status, uint8_t request_seq,
                     uint8_t series, uint16_t reply_token, const uint8_t *reply_uid,
                     Frame &frame)
{
    uint8_t payload[MAINT_ACK_LEN] {};
    payload[0] = request;
    payload[1] = status;
    payload[2] = node;
    payload[3] = request_seq;
    payload[4] = series;
    payload[5] = uint8_t(reply_token & 0xFF);
    payload[6] = uint8_t(reply_token >> 8);
    if (reply_uid != nullptr) {
        memcpy(payload + 7, reply_uid, 7);
    }
    uint8_t bytes[MAX_FRAME] {};
    const uint8_t len = encode(MAINT_ACK, node, 0, 0x71, payload, MAINT_ACK_LEN, bytes);
    if (len == 0) {
        return false;
    }
    Parser parser;
    bool found = false;
    for (uint8_t i = 0; i < len; i++) {
        found |= parser.feed(bytes[i], 100, frame);
    }
    return found;
}

static bool decode_out(const UpdateSession::OutFrame &out, Frame &frame)
{
    // Parser::feed deliberately accepts only ESC replies (src 1..6, dst 0),
    // so decode the outbound request directly instead of reusing it.
    if (out.len < 8 || out.bytes[0] != 0xB5 || out.bytes[1] != 0xEB) {
        return false;
    }
    const uint8_t len = out.bytes[5];
    if (out.len != uint8_t(len + 8) || (out.bytes[2] >> 6) != 1 ||
        !is_known_type(out.bytes[2] & 0x3F)) {
        return false;
    }
    if (crc16(out.bytes + 2, len + 4) !=
        uint16_t((uint16_t(out.bytes[len + 6]) << 8) | out.bytes[len + 7])) {
        return false;
    }
    frame.type = out.bytes[2] & 0x3F;
    frame.src = out.bytes[3] >> 4;
    frame.dst = out.bytes[3] & 15;
    frame.seq = out.bytes[4];
    frame.len = len;
    memcpy(frame.payload, out.bytes + 6, len);
    return true;
}

static bool reply(UpdateSession &session, const UpdateSession::OutFrame &sent,
                  uint8_t status, uint16_t reply_token = 0, uint8_t series = 0,
                  uint32_t now = 1000, const uint8_t *reply_uid = nullptr)
{
    Frame frame {};
    if (!make_ack(sent.node, sent.request, status, sent.seq, series, reply_token,
                  reply_uid, frame)) {
        return false;
    }
    session.consume(frame, now);
    return true;
}

static bool reply_with_seq(UpdateSession &session, const UpdateSession::OutFrame &sent,
                           uint8_t request_seq, uint8_t status, uint16_t reply_token,
                           uint8_t series, uint32_t now)
{
    Frame frame {};
    if (!make_ack(sent.node, sent.request, status, request_seq, series, reply_token,
                  nullptr, frame)) {
        return false;
    }
    session.consume(frame, now);
    return true;
}

static bool reply_with_envelope(UpdateSession &session, const UpdateSession::OutFrame &sent,
                                uint8_t src, uint8_t dst, uint32_t now)
{
    Frame frame {};
    if (!make_ack(sent.node, sent.request, MAINT_ACCEPTED, sent.seq, 0, 0,
                  nullptr, frame)) {
        return false;
    }
    frame.src = src;
    frame.dst = dst;
    session.consume(frame, now);
    return true;
}

static bool lock_all(UpdateSession &session)
{
    UpdateSession::OutFrame out;
    for (uint8_t node = 1; node <= NODE_COUNT; node++) {
        REQUIRE(session.next_frame(1000, out));
        REQUIRE(out.request == MAINT_LOCK);
        REQUIRE(out.node == node);
        REQUIRE(reply(session, out, MAINT_ACCEPTED));
    }
    return session.locked_mask() == 0x3F;
}

static bool setup_maintenance(UpdateSession &session, uint16_t nonce = 0x55)
{
    UpdateSession::Admission admission;
    admission.owner = owner;
    admission.node = 3;
    memcpy(admission.uid, uid, sizeof(admission.uid));
    admission.nonce = nonce;
    REQUIRE(session.begin(admission, true, true, false, 0));
    REQUIRE(lock_all(session));

    UpdateSession::OutFrame out;
    REQUIRE(session.next_frame(1000, out));
    REQUIRE(out.request == MAINT_HELLO);
    REQUIRE(out.node == 3);
    REQUIRE(reply(session, out, MAINT_ACCEPTED, 0, 0, 1000, uid));

    REQUIRE(session.next_frame(1000, out));
    REQUIRE(out.request == MAINT_ENTER);
    REQUIRE(out.node == 3);
    REQUIRE(reply(session, out, MAINT_ACCEPTED, token, 0, 1000, uid));
    return session.state() == UpdateSession::State::MAINTENANCE &&
           session.token() == token;
}

static TransferRequest erase_request(uint16_t image_length, uint32_t image_crc32)
{
    TransferRequest request;
    request.command = TransferCommand::ERASE;
    request.node = 3;
    memcpy(request.uid, uid, sizeof(request.uid));
    request.image_length = image_length;
    request.image_crc32 = image_crc32;
    return request;
}

static TransferRequest data_request(uint16_t sequence, uint32_t offset, uint8_t chunk_len)
{
    TransferRequest request;
    request.command = TransferCommand::DATA;
    request.node = 3;
    memcpy(request.uid, uid, sizeof(request.uid));
    request.sequence = sequence;
    request.offset = offset;
    request.chunk_len = chunk_len;
    for (uint8_t i = 0; i < chunk_len && i < UPDATE_MAX_CHUNK; i++) {
        request.chunk[i] = uint8_t(0xA5 + i);
    }
    return request;
}

static TransferRequest verify_request()
{
    TransferRequest request;
    request.command = TransferCommand::VERIFY;
    request.node = 3;
    memcpy(request.uid, uid, sizeof(request.uid));
    return request;
}

static TransferRequest run_request()
{
    TransferRequest request;
    request.command = TransferCommand::RUN;
    request.node = 3;
    memcpy(request.uid, uid, sizeof(request.uid));
    return request;
}

static bool start_receiving(UpdateSession &session, uint16_t image_length)
{
    UpdateSession::OutFrame out;
    REQUIRE(session.submit_offline_transfer(owner, erase_request(image_length, 0x11223344), 2000));
    REQUIRE(session.next_frame(2000, out));
    REQUIRE(out.request == MAINT_ERASE);
    REQUIRE(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
    return session.state() == UpdateSession::State::RECEIVING;
}

static bool send_data(UpdateSession &session, UpdateSession::OutFrame &out,
                      uint16_t sequence, uint32_t offset, uint8_t chunk_len,
                      uint8_t status, uint16_t reply_token, uint8_t series,
                      uint32_t now)
{
    REQUIRE(session.submit_offline_transfer(owner, data_request(sequence, offset, chunk_len), now));
    REQUIRE(session.next_frame(now, out));
    REQUIRE(out.request == MAINT_DATA);
    REQUIRE(reply(session, out, status, reply_token, series, now));
    return true;
}

static bool drive_exit(UpdateSession &session, uint32_t now)
{
    UpdateSession::OutFrame out;
    while (session.state() == UpdateSession::State::EXITING) {
        if (!session.next_frame(now, out)) {
            return session.state() != UpdateSession::State::EXITING;
        }
        REQUIRE(out.request == MAINT_EXIT);
        REQUIRE(reply(session, out, MAINT_ACCEPTED, 0, 0, now));
    }
    return session.state() == UpdateSession::State::WAIT_NORMAL_LINK;
}

int main()
{
    // ---- no transfer is reachable before all six LOCK ACKs
    {
        UpdateSession session;
        UpdateSession::Admission admission;
        admission.owner = owner;
        admission.node = 3;
        memcpy(admission.uid, uid, sizeof(admission.uid));
        admission.nonce = 0x55;
        CHECK(session.begin(admission, true, true, false, 0));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(reply(session, out, MAINT_ACCEPTED));
        CHECK(session.locked_mask() == 0x01);
        CHECK(!session.submit_offline_transfer(owner, erase_request(1, 0), 1000));
        CHECK(session.state() == UpdateSession::State::LOCKING);
    }

    // ---- the production request parser still has no transfer command
    {
        const uint8_t raw[UPDATE_REQUEST_LEN] {
            uint8_t(UpdateCommand::BEGIN), 3, 1, 2, 3, 4, 5, 6, 7
        };
        UpdateRequest request;
        CHECK(parse_update_request(raw, sizeof(raw), request));
        for (unsigned command = 0; command < 256; command++) {
            if (command == uint8_t(UpdateCommand::BEGIN) ||
                command == uint8_t(UpdateCommand::ABORT) ||
                command == uint8_t(UpdateCommand::EXIT)) {
                continue;
            }
            uint8_t changed[UPDATE_REQUEST_LEN] {};
            memcpy(changed, raw, sizeof(changed));
            changed[0] = uint8_t(command);
            CHECK(!parse_update_request(changed, sizeof(changed), request));
        }
        CHECK(UPDATE_MAX_IMAGE_LENGTH == 0xE600);
        CHECK(UPDATE_MAX_CHUNK == MAINT_DATA_MAX_CHUNK);
        CHECK(UPDATE_MAX_CHUNK == 22);
        CHECK(uint8_t(TransferCommand::ERASE) == 4);
        CHECK(uint8_t(TransferCommand::DATA) == 5);
        CHECK(uint8_t(TransferCommand::VERIFY) == 6);
        CHECK(uint8_t(TransferCommand::RUN) == 7);
    }

    // ---- the maximum declared image length is accepted
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(session.submit_offline_transfer(
            owner, erase_request(UPDATE_MAX_IMAGE_LENGTH, 0), 2000));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        CHECK(out.len == MAINT_ERASE_LEN + 8);
    }

    // ---- request bounds, exact target and one outstanding transaction
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        CHECK(session.output_blocked());
        CHECK(!session.normal_frame_allowed());
        CHECK(!session.normal_output_allowed());
        CHECK(session.locked_mask() == 0x3F);

        UpdateSession::OutFrame out;
        CHECK(!session.submit_offline_transfer(0, erase_request(4, 0), 2000));
        CHECK(!session.submit_offline_transfer(owner + 1, erase_request(4, 0), 2000));
        TransferRequest bad = erase_request(4, 0);
        bad.node = 4;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        bad = erase_request(4, 0);
        bad.uid[0] ^= 0xFF;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        CHECK(!session.submit_offline_transfer(owner, erase_request(0, 0), 2000));
        CHECK(!session.submit_offline_transfer(owner, erase_request(0xE601, 0), 2000));
        bad = erase_request(4, 0);
        bad.sequence = 1;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        bad = erase_request(4, 0);
        bad.offset = 1;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        bad = erase_request(4, 0);
        bad.chunk_len = 1;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        CHECK(!session.next_frame(2000, out));
        CHECK(!session.request_outstanding());

        // One validated request at a time: a second submit is refused before
        // the first frame is even built.
        CHECK(session.submit_offline_transfer(owner, erase_request(1, 0), 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(!session.submit_offline_transfer(owner, erase_request(1, 0), 2000));
        CHECK(!session.submit_offline_transfer(owner, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        CHECK(out.node == 3);
        CHECK(out.len == MAINT_ERASE_LEN + 8);
        Frame frame {};
        CHECK(decode_out(out, frame));
        CHECK(frame.type == MAINT_ERASE);
        CHECK(frame.src == 0);
        CHECK(frame.dst == 3);
        CHECK(le16(frame.payload) == token);
        CHECK(le16(frame.payload + 2) == 1);
        CHECK(le32(frame.payload + 4) == 0);
        CHECK(!session.submit_offline_transfer(owner, data_request(1, 0, 1), 2000));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.image_length() == 1);
        CHECK(session.next_sequence() == 1);
        CHECK(session.next_offset() == 0);

        CHECK(!session.submit_offline_transfer(owner, data_request(0, 0, 1), 2000));
        CHECK(!session.submit_offline_transfer(owner, data_request(2, 0, 1), 2000));
        CHECK(!session.submit_offline_transfer(owner, data_request(1, 1, 1), 2000));
        CHECK(!session.submit_offline_transfer(owner, data_request(1, 0, 0), 2000));
        CHECK(!session.submit_offline_transfer(owner, data_request(1, 0, 23), 2000));
        CHECK(!session.submit_offline_transfer(owner, data_request(1, 0, 2), 2000));
        bad = data_request(1, 0, 1);
        bad.image_length = 1;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        bad = data_request(1, 0, 1);
        bad.image_crc32 = 1;
        CHECK(!session.submit_offline_transfer(owner, bad, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(!session.next_frame(2000, out));

        // VERIFY before the declared image is complete is refused, as is RUN.
        CHECK(!session.submit_offline_transfer(owner, verify_request(), 2000));
        CHECK(!session.submit_offline_transfer(owner, run_request(), 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);

        CHECK(session.submit_offline_transfer(owner, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        CHECK(out.len == MAINT_DATA_HEADER_LEN + 1 + 8);
        CHECK(!session.submit_offline_transfer(owner, data_request(2, 1, 1), 2000));
        CHECK(decode_out(out, frame));
        CHECK(frame.type == MAINT_DATA);
        CHECK(le16(frame.payload) == token);
        CHECK(le16(frame.payload + 2) == 1);
        CHECK(get_le24(frame.payload + 4) == 0);
        CHECK(frame.payload[7] == 1);
        CHECK(frame.payload[8] == 0xA5);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.next_sequence() == 2);
        CHECK(session.next_offset() == 1);

        CHECK(session.submit_offline_transfer(owner, verify_request(), 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(!session.submit_offline_transfer(owner, run_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.request_outstanding());
        CHECK(!session.verified());
        CHECK(!session.submit_offline_transfer(owner, run_request(), 2000));
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.verified());
        CHECK(session.submit_offline_transfer(owner, run_request(), 2000));
        CHECK(session.state() == UpdateSession::State::RUNNING);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.verified());
    }

    // ---- full ERASE/DATA/VERIFY/RUN path, then explicit recovery
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        const uint32_t image_crc32 = 0xCBF43926;
        UpdateSession::OutFrame out;
        Frame frame {};

        CHECK(session.submit_offline_transfer(owner, erase_request(44, image_crc32), 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        CHECK(decode_out(out, frame));
        CHECK(le16(frame.payload) == token);
        CHECK(le16(frame.payload + 2) == 44);
        CHECK(le32(frame.payload + 4) == image_crc32);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.image_length() == 44);
        CHECK(session.image_crc32() == image_crc32);

        CHECK(session.submit_offline_transfer(owner, data_request(1, 0, 22), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        CHECK(decode_out(out, frame));
        CHECK(le16(frame.payload) == token);
        CHECK(le16(frame.payload + 2) == 1);
        CHECK(get_le24(frame.payload + 4) == 0);
        CHECK(frame.payload[7] == 22);
        CHECK(frame.payload[8] == 0xA5);
        CHECK(frame.payload[8 + 21] == uint8_t(0xA5 + 21));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.next_sequence() == 2);
        CHECK(session.next_offset() == 22);

        CHECK(session.submit_offline_transfer(owner, data_request(2, 22, 22), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 2, 2000));
        CHECK(session.next_sequence() == 3);
        CHECK(session.next_offset() == 44);
        CHECK(!session.submit_offline_transfer(owner, data_request(3, 44, 1), 2000));

        CHECK(session.submit_offline_transfer(owner, verify_request(), 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.request_outstanding());
        CHECK(!session.verified());
        CHECK(!session.submit_offline_transfer(owner, run_request(), 2000));
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.verified());
        CHECK(!session.request_outstanding());

        CHECK(session.submit_offline_transfer(owner, run_request(), 2100));
        CHECK(session.state() == UpdateSession::State::RUNNING);
        CHECK(session.next_frame(2100, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_COMMITTED, token, 0, 2100));
        CHECK(session.state() == UpdateSession::State::COMMITTED);
        CHECK(session.committed());
        CHECK(!session.submit_offline_transfer(owner, run_request(), 2200));
        CHECK(!session.submit_offline_transfer(owner, erase_request(1, 0), 2200));
        CHECK(session.output_blocked());
        CHECK(!session.normal_frame_allowed());
        CHECK(!session.normal_output_allowed());
        CHECK(!session.request_exit(owner, 3, uid, 2200));

        // RUN success is still not a way back to normal control: ABORT, then
        // EXIT, then a fresh normal-link frame are all required.
        session.note_normal_frame(10);
        CHECK(session.request_abort(owner, 3, uid, 2200));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_frame(2200, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(reply(session, out, MAINT_ACCEPTED, 0, 0, 2200));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.output_blocked());
        CHECK(session.request_exit(owner, 3, uid, 2300));
        CHECK(drive_exit(session, 2300));
        CHECK(session.state() == UpdateSession::State::WAIT_NORMAL_LINK);
        CHECK(session.output_blocked());
        session.note_normal_frame(10);
        CHECK(session.state() == UpdateSession::State::WAIT_NORMAL_LINK);
        session.tick(2400, true, true, false);
        session.note_normal_frame(11);
        CHECK(session.state() == UpdateSession::State::IDLE);
        CHECK(session.normal_output_allowed());
        CHECK(!session.output_blocked());
    }

    // ---- DATA sequence and 8-bit series wrap across 260 chunks
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 260));
        UpdateSession::OutFrame out;
        uint32_t now = 2000;
        uint8_t expected_seq = 0;
        for (uint16_t sequence = 1; sequence <= 260; sequence++) {
            CHECK(session.submit_offline_transfer(
                owner, data_request(sequence, uint32_t(sequence - 1), 1), now));
            CHECK(session.next_frame(now, out));
            CHECK(out.request == MAINT_DATA);
            if (sequence == 1) {
                expected_seq = out.seq;
            }
            CHECK(out.seq == expected_seq);
            if (sequence == 260) {
                // A reply from an earlier window is ignored, not counted.
                UpdateSession::OutFrame stale = out;
                stale.seq = uint8_t(out.seq - 1);
                CHECK(reply(session, stale, MAINT_ACCEPTED, token, 255, now));
                CHECK(session.request_outstanding());
                CHECK(session.next_offset() == 259);
            }
            CHECK(reply(session, out, MAINT_ACCEPTED, token,
                        uint8_t(sequence & 0xFF), now));
            expected_seq = uint8_t(expected_seq + 1);
            now++;
        }
        CHECK(session.next_sequence() == 261);
        CHECK(session.next_offset() == 260);
        CHECK(session.submit_offline_transfer(owner, verify_request(), now));
        CHECK(session.next_frame(now, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, now));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.submit_offline_transfer(owner, run_request(), now));
        CHECK(session.next_frame(now, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_COMMITTED, token, 0, now));
        CHECK(session.state() == UpdateSession::State::COMMITTED);
    }

    // ---- lost ACK: bounded timeout aborts, never replays or succeeds
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, erase_request(4, 0x12345678), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        const UpdateSession::OutFrame erase_sent = out;
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS - 1, true, true, false);
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.request_outstanding());
        CHECK(session.output_blocked());
        // A late ERASE ACK cannot turn the timeout into a success.
        CHECK(reply(session, erase_sent, MAINT_ACCEPTED, token, 0,
                    2000 + UPDATE_REPLY_TIMEOUT_MS));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_frame(2000 + UPDATE_REPLY_TIMEOUT_MS, out));
        CHECK(out.request == MAINT_ABORT);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        const UpdateSession::OutFrame data_sent = out;
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.next_sequence() == 1);
        CHECK(reply(session, data_sent, MAINT_ACCEPTED, token, 1,
                    2000 + UPDATE_REPLY_TIMEOUT_MS));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.next_frame(2000 + UPDATE_REPLY_TIMEOUT_MS, out));
        CHECK(out.request == MAINT_ABORT);
    }

    {
        // A frame that arrives at the timeout boundary is ignored even before
        // tick() runs; the next tick still aborts.
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1,
                    2000 + UPDATE_REPLY_TIMEOUT_MS));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.request_outstanding());
        CHECK(session.next_offset() == 0);
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        // CRC_MATCHED is progress, not verification; losing the terminal ACK
        // aborts instead of being read as VERIFIED.
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 1));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.next_offset() == 1);
        CHECK(session.submit_offline_transfer(owner, verify_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(!session.verified());
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.verified());
        CHECK(session.next_frame(2000 + UPDATE_REPLY_TIMEOUT_MS, out));
        CHECK(out.request == MAINT_ABORT);
    }

    // ---- contradictory ACKs fail closed; stale envelopes are ignored
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, erase_request(4, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply_with_seq(session, out, uint8_t(out.seq + 1), MAINT_ACCEPTED,
                             token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());
        CHECK(reply_with_envelope(session, out, 4, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(reply_with_envelope(session, out, 3, 1, 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, erase_request(4, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, uint16_t(token + 1), 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, erase_request(4, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, erase_request(4, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ERR_TOKEN, 0, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 2, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, uint16_t(token + 1), 1, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 1));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.submit_offline_transfer(owner, verify_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_ERR_CRC, 0, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.verified());
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 1));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.submit_offline_transfer(owner, verify_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.submit_offline_transfer(owner, run_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.committed());
    }

    // ---- safety, ownership and explicit exit remain fail-closed
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        session.tick(2000, false, true, false);   // armed
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        session.tick(2000, true, false, false);   // safety switch engaged
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        session.tick(2000, true, true, true);     // emergency stop
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        CHECK(!session.request_abort(0xBAD, 3, uid, 2000));
        CHECK(!session.request_abort(owner, 4, uid, 2000));
        CHECK(!session.request_abort(owner, 3, nullptr, 2000));
        CHECK(session.request_abort(owner, 3, uid, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(reply(session, out, MAINT_ERR_STATE, 0, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.output_blocked());
        session.note_normal_frame(10);
        CHECK(!session.request_exit(0xBAD, 3, uid, 2100));
        CHECK(!session.request_exit(owner, 4, uid, 2100));
        CHECK(!session.request_exit(owner, 3, nullptr, 2100));
        CHECK(session.request_exit(owner, 3, uid, 2100));
        CHECK(drive_exit(session, 2100));
        CHECK(session.state() == UpdateSession::State::WAIT_NORMAL_LINK);
        CHECK(session.output_blocked());
        session.tick(2200, false, true, false);
        session.note_normal_frame(10);
        CHECK(session.state() == UpdateSession::State::WAIT_NORMAL_LINK);
        session.tick(2210, true, true, false);
        session.note_normal_frame(10);
        CHECK(session.state() == UpdateSession::State::WAIT_NORMAL_LINK);
        session.note_normal_frame(11);
        CHECK(session.state() == UpdateSession::State::IDLE);
    }

    // ---- a failed write is a fault, not a retry
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, 4));
        UpdateSession::OutFrame out;
        CHECK(session.submit_offline_transfer(owner, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        session.send_failed(2000);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);
    }

    printf("%u update-transfer model checks passed\n", checks);
    return 0;
}
