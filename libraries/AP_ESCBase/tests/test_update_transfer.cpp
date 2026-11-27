/* Host tests of the typed AP_ESCBase ERASE/DATA/VERIFY/RUN transfer session.
 *
 * The production path is exercised end to end at the pure layer: the versioned
 * SERIAL_CONTROL request is decoded into a TransferRequest and offered to the
 * session, exactly as AP_ESCBase does.  No test opens a port or touches a
 * flash device.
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
static const UpdateRequestContext source(owner, 1, 2);
static const UpdateRequestContext other_link(owner, 2, 2);
static const UpdateRequestContext other_device(owner, 1, 3);
static const UpdateRequestContext other_owner(owner + 1, 1, 2);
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
    admission.source = source;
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
    request.image_origin = UPDATE_APP_ORIGIN;
    request.image_abi = UPDATE_IMAGE_ABI;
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

// Build the versioned SERIAL_CONTROL envelope independently of the decoder so
// a shared layout mistake cannot hide.  Returns the exact packet length.
static uint8_t make_transfer_request(const TransferRequest &request, uint8_t *out)
{
    put_le16(out, UPDATE_TRANSFER_WORD);
    out[2] = uint8_t(request.command);
    out[3] = request.node;
    memcpy(out + 4, request.uid, 7);
    uint8_t *body = out + UPDATE_TRANSFER_HEADER_LEN;
    switch (request.command) {
    case TransferCommand::ERASE:
        put_le16(body, request.image_length);
        put_le32(body + 2, request.image_crc32);
        put_le32(body + 6, request.image_origin);
        put_le16(body + 10, request.image_abi);
        return UPDATE_TRANSFER_ERASE_LEN;
    case TransferCommand::DATA:
        put_le16(body, request.sequence);
        put_le24(body + 2, request.offset);
        body[5] = request.chunk_len;
        memcpy(body + 6, request.chunk, request.chunk_len);
        return uint8_t(UPDATE_TRANSFER_DATA_FIXED_LEN + request.chunk_len);
    case TransferCommand::VERIFY:
    case TransferCommand::RUN:
        return UPDATE_TRANSFER_HEADER_LEN;
    }
    return 0;
}

static bool start_receiving(UpdateSession &session, uint16_t image_length)
{
    UpdateSession::OutFrame out;
    REQUIRE(session.submit_transfer(source, erase_request(image_length, 0x11223344), 2000));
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
    REQUIRE(session.submit_transfer(source, data_request(sequence, offset, chunk_len), now));
    REQUIRE(session.next_frame(now, out));
    REQUIRE(out.request == MAINT_DATA);
    REQUIRE(reply(session, out, status, reply_token, series, now));
    return true;
}

// Send every remaining block of an admitted image at the minimum legal size.
// Callers that only exercise one block leave the image incomplete on purpose;
// this helper is for the paths that need the declared image to finish before
// VERIFY is admissible.
static bool finish_image(UpdateSession &session, uint32_t now)
{
    UpdateSession::OutFrame out;
    while (session.next_offset() < session.image_length()) {
        const uint32_t offset = session.next_offset();
        const uint16_t sequence = session.next_sequence();
        const uint16_t remaining = uint16_t(session.image_length() - offset);
        const uint8_t chunk_len = remaining > UPDATE_MAX_CHUNK
                                  ? UPDATE_MAX_CHUNK : uint8_t(remaining);
        REQUIRE(send_data(session, out, sequence, offset, chunk_len,
                          MAINT_ACCEPTED, token, uint8_t(sequence & 0xFF), now));
    }
    return true;
}

int main()
{
    // ---- no transfer is reachable before all six LOCK ACKs
    {
        UpdateSession session;
        UpdateSession::Admission admission;
        admission.source = source;
        admission.node = 3;
        memcpy(admission.uid, uid, sizeof(admission.uid));
        admission.nonce = 0x55;
        CHECK(session.begin(admission, true, true, false, 0));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(reply(session, out, MAINT_ACCEPTED));
        CHECK(session.locked_mask() == 0x01);
        CHECK(!session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 1000));
        CHECK(session.state() == UpdateSession::State::LOCKING);
    }

    // ---- version 2 session parsing; legacy, v1 and EXIT are not admitted
    {
        const uint8_t raw[UPDATE_SESSION_REQUEST_LEN] {
            0xE1, 0x02, uint8_t(UpdateCommand::BEGIN), 3, 1, 2, 3, 4, 5, 6, 7
        };
        UpdateRequest request;
        CHECK(parse_session_request(raw, sizeof(raw), request));
        CHECK(request.command == UpdateCommand::BEGIN);
        CHECK(request.node == 3);
        CHECK(memcmp(request.uid, uid, 7) == 0);

        uint8_t changed[UPDATE_SESSION_REQUEST_LEN] {};
        memcpy(changed, raw, sizeof(changed));
        changed[2] = uint8_t(UpdateCommand::ABORT);
        CHECK(parse_session_request(changed, sizeof(changed), request));
        changed[2] = uint8_t(UpdateCommand::EXIT);
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        memcpy(changed, raw, sizeof(changed));
        changed[1] = 0x01;
        CHECK(!parse_session_request(changed, sizeof(changed), request));

        const uint8_t legacy[9] {
            uint8_t(UpdateCommand::BEGIN), 3, 1, 2, 3, 4, 5, 6, 7
        };
        CHECK(!parse_session_request(legacy, sizeof(legacy), request));

        // A v1 transfer packet and a legacy session packet are both rejected
        // by the version 2 transfer parser, and a rejected request cannot
        // produce a LOCK frame or any other session progress.
        uint8_t v1[UPDATE_TRANSFER_MAX_LEN] {};
        const uint8_t v1_len =
            make_transfer_request(erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), v1);
        v1[1] = 0x01;
        TransferRequest transfer;
        CHECK(!parse_transfer_request(v1, v1_len, transfer));
        CHECK(!parse_transfer_request(legacy, sizeof(legacy), transfer));
        UpdateSession idle;
        UpdateSession::OutFrame out;
        CHECK(idle.state() == UpdateSession::State::IDLE);
        CHECK(!idle.next_frame(1000, out));

        CHECK(UPDATE_TRANSFER_WORD == 0x02E1);
        CHECK(UPDATE_TRANSFER_MAGIC == 0xE1);
        CHECK(UPDATE_TRANSFER_VERSION == 0x02);
        CHECK(UPDATE_TRANSFER_MIN_LEN == 11);
        CHECK(UPDATE_TRANSFER_ERASE_LEN == 23);
        CHECK(UPDATE_TRANSFER_MAX_LEN == 39);
        CHECK(UPDATE_MIN_IMAGE_LENGTH == 0x210);
        CHECK(UPDATE_MAX_IMAGE_LENGTH == 0xA600);
        CHECK(UPDATE_APP_ORIGIN == 0xFF5000);
        CHECK(UPDATE_IMAGE_ABI == 1);
        CHECK(UPDATE_MAX_CHUNK == MAINT_DATA_MAX_CHUNK);
        CHECK(UPDATE_MAX_CHUNK == 22);
        CHECK(uint8_t(TransferCommand::ERASE) == 4);
        CHECK(uint8_t(TransferCommand::DATA) == 5);
        CHECK(uint8_t(TransferCommand::VERIFY) == 6);
        CHECK(uint8_t(TransferCommand::RUN) == 7);
    }

    // ---- every typed request round-trips through the versioned envelope
    {
        uint8_t raw[UPDATE_TRANSFER_MAX_LEN + 1] {};
        TransferRequest parsed;

        const TransferRequest erase = erase_request(UPDATE_MAX_IMAGE_LENGTH, 0xCBF43926);
        uint8_t len = make_transfer_request(erase, raw);
        CHECK(len == UPDATE_TRANSFER_ERASE_LEN);
        CHECK(raw[0] == UPDATE_TRANSFER_MAGIC);
        CHECK(raw[1] == UPDATE_TRANSFER_VERSION);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(parsed.command == TransferCommand::ERASE);
        CHECK(parsed.node == 3);
        CHECK(memcmp(parsed.uid, uid, 7) == 0);
        CHECK(parsed.image_length == UPDATE_MAX_IMAGE_LENGTH);
        CHECK(parsed.image_crc32 == 0xCBF43926);
        CHECK(parsed.image_origin == UPDATE_APP_ORIGIN);
        CHECK(parsed.image_abi == UPDATE_IMAGE_ABI);
        CHECK(parsed.sequence == 0);
        CHECK(parsed.offset == 0);
        CHECK(parsed.chunk_len == 0);

        const TransferRequest data = data_request(0x1234, UPDATE_MAX_IMAGE_LENGTH - UPDATE_MAX_CHUNK,
                                                  UPDATE_MAX_CHUNK);
        len = make_transfer_request(data, raw);
        CHECK(len == UPDATE_TRANSFER_MAX_LEN);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(parsed.command == TransferCommand::DATA);
        CHECK(parsed.sequence == 0x1234);
        CHECK(parsed.offset == UPDATE_MAX_IMAGE_LENGTH - UPDATE_MAX_CHUNK);
        CHECK(parsed.chunk_len == UPDATE_MAX_CHUNK);
        CHECK(memcmp(parsed.chunk, data.chunk, UPDATE_MAX_CHUNK) == 0);

        len = make_transfer_request(verify_request(), raw);
        CHECK(len == UPDATE_TRANSFER_MIN_LEN);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(parsed.command == TransferCommand::VERIFY);
        CHECK(parsed.chunk_len == 0);

        len = make_transfer_request(run_request(), raw);
        CHECK(len == UPDATE_TRANSFER_MIN_LEN);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(parsed.command == TransferCommand::RUN);
    }

    // ---- the envelope rejects forged versions, commands, targets and lengths
    {
        uint8_t raw[UPDATE_TRANSFER_MAX_LEN + 1] {};
        uint8_t changed[UPDATE_TRANSFER_MAX_LEN + 1] {};
        TransferRequest parsed;
        uint8_t len = make_transfer_request(erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), raw);
        CHECK(parse_transfer_request(raw, len, parsed));

        memcpy(changed, raw, len);
        changed[0] ^= 0x01;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        changed[1] = UPDATE_TRANSFER_VERSION + 1;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        changed[2] = uint8_t(UpdateCommand::EXIT);
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        changed[2] = 8;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        changed[3] = 0;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        changed[3] = NODE_COUNT + 1;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        memset(changed + 4, 0, 7);
        CHECK(!parse_transfer_request(changed, len, parsed));
        CHECK(!parse_transfer_request(nullptr, len, parsed));

        // Exact length per command: trailing bytes are never ignored.
        CHECK(!parse_transfer_request(raw, uint8_t(len - 1), parsed));
        CHECK(!parse_transfer_request(raw, uint8_t(len + 1), parsed));

        memcpy(changed, raw, len);
        put_le16(changed + UPDATE_TRANSFER_HEADER_LEN, 0);
        CHECK(parse_transfer_request(changed, len, parsed));
        CHECK(parsed.image_length == 0);
        memcpy(changed, raw, len);
        put_le16(changed + UPDATE_TRANSFER_HEADER_LEN, UPDATE_MAX_IMAGE_LENGTH + 1);
        CHECK(parse_transfer_request(changed, len, parsed));
        CHECK(parsed.image_length == UPDATE_MAX_IMAGE_LENGTH + 1);

        TransferRequest data = data_request(1, 0, 1);
        len = make_transfer_request(data, raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!parse_transfer_request(raw, uint8_t(len - 1), parsed));
        CHECK(!parse_transfer_request(raw, uint8_t(len + 1), parsed));

        memcpy(changed, raw, len);
        changed[UPDATE_TRANSFER_HEADER_LEN + 5] = 0;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        changed[UPDATE_TRANSFER_HEADER_LEN + 5] = UPDATE_MAX_CHUNK + 1;
        CHECK(!parse_transfer_request(changed, len, parsed));
        memcpy(changed, raw, len);
        put_le16(changed + UPDATE_TRANSFER_HEADER_LEN, 0);
        CHECK(!parse_transfer_request(changed, len, parsed));

        // The last DATA block must stay inside the 0xA600 image area.
        len = make_transfer_request(
            data_request(1, UPDATE_MAX_IMAGE_LENGTH - 1, 2), raw);
        CHECK(!parse_transfer_request(raw, len, parsed));
        len = make_transfer_request(
            data_request(1, UPDATE_MAX_IMAGE_LENGTH - 2, 2), raw);
        CHECK(parse_transfer_request(raw, len, parsed));

        // VERIFY/RUN carry no body at all.
        len = make_transfer_request(verify_request(), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        raw[len] = 0;
        CHECK(!parse_transfer_request(raw, uint8_t(len + 1), parsed));
        CHECK(!parse_transfer_request(raw, uint8_t(len - 1), parsed));
    }

    // ---- a parsed host request drives exactly one session step
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));

        uint8_t raw[UPDATE_TRANSFER_MAX_LEN] {};
        TransferRequest parsed;
        uint8_t len = make_transfer_request(erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), raw);
        CHECK(parse_transfer_request(raw, len, parsed));

        UpdateSession idle;
        CHECK(!idle.submit_transfer(source, parsed, 0));
        CHECK(!session.submit_transfer(UpdateRequestContext(0, 1, 2), parsed, 2000));
        CHECK(!session.submit_transfer(other_owner, parsed, 2000));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        UpdateSession::OutFrame out;
        CHECK(!session.next_frame(2000, out));

        // A forged node or UID never matches the admitted target.
        TransferRequest forged = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344);
        forged.node = 4;
        len = make_transfer_request(forged, raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!session.submit_transfer(source, parsed, 2000));
        forged = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344);
        forged.uid[6] ^= 0xFF;
        len = make_transfer_request(forged, raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!session.submit_transfer(source, parsed, 2000));

        // ERASE metadata is what the host sent, and a second request is
        // refused while the first is pending or outstanding.
        len = make_transfer_request(erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(session.submit_transfer(source, parsed, 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(!session.submit_transfer(source, parsed, 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        // An identical retry of the outstanding request is re-sent rather than
        // refused: the bus has no retransmission of its own, and nothing has
        // been acknowledged, so the session has not advanced.
        CHECK(session.submit_transfer(source, parsed, 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        // A different request is still refused while one is outstanding.
        {
            TransferRequest other = parsed;
            other.image_length = (uint16_t)(UPDATE_MIN_IMAGE_LENGTH + 22);
            CHECK(!session.submit_transfer(source, other, 2000));
        }
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.image_length() == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(session.image_crc32() == 0x11223344);

        // DATA sequence and offset continuity are enforced on the parsed
        // request: a gap or a replay changes nothing and sends nothing.
        len = make_transfer_request(data_request(2, 0, 1), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!session.submit_transfer(source, parsed, 2000));
        len = make_transfer_request(data_request(1, 1, 1), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!session.submit_transfer(source, parsed, 2000));
        CHECK(!session.next_frame(2000, out));
        CHECK(session.next_sequence() == 1);
        CHECK(session.next_offset() == 0);

        len = make_transfer_request(data_request(1, 0, 22), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(session.submit_transfer(source, parsed, 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        CHECK(out.node == 3);
        // Identical retry: re-sent, not refused (see the ERASE case above).
        CHECK(session.submit_transfer(source, parsed, 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        // A different chunk is still refused while this one is outstanding.
        {
            TransferRequest other = parsed;
            other.chunk[0] = (uint8_t)(other.chunk[0] ^ 0xFF);
            CHECK(!session.submit_transfer(source, other, 2000));
        }
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.next_sequence() == 2);
        CHECK(session.next_offset() == 22);
    }

    // ---- a parsed VERIFY needs the terminal ACK; CRC_MATCHED is progress only
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));

        uint8_t raw[UPDATE_TRANSFER_MAX_LEN] {};
        TransferRequest parsed;
        uint8_t len = make_transfer_request(data_request(1, 0, 1), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(session.submit_transfer(source, parsed, 2000));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(finish_image(session, 2000));

        len = make_transfer_request(verify_request(), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(session.submit_transfer(source, parsed, 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(!session.verified());

        // RUN is not admissible while VERIFY is still outstanding.
        len = make_transfer_request(run_request(), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!session.submit_transfer(source, parsed, 2000));

        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.submit_transfer(source, parsed, 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_COMMITTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::COMMITTED);
    }

    // ---- a lost ACK aborts the parsed request; it is never replayed
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));

        uint8_t raw[UPDATE_TRANSFER_MAX_LEN] {};
        TransferRequest parsed;
        const uint8_t len = make_transfer_request(data_request(1, 0, 1), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(session.submit_transfer(source, parsed, 2000));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        // A DATA chunk is answered only after the node has programmed the
        // chunk, so its window is the transfer window, not the control one.
        // Every timestamp below moves with it: going back to an earlier instant
        // would make the elapsed-time checks meaningless.
        const uint32_t late = 2000 + UPDATE_TRANSFER_TIMEOUT_MS;
        session.tick(late, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.submit_transfer(source, parsed, late));
        CHECK(session.next_frame(late, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(out.request != MAINT_DATA);

        // Recovery is still unsafe: ABORT does not unlock, and EXIT after
        // ABORT terminates in a permanent FAULT with output blocked.
        CHECK(reply(session, out, MAINT_ACCEPTED, 0, 0, late));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.output_blocked());
        CHECK(!session.request_exit(source, 3, uid, late));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.normal_output_allowed());
        CHECK(!session.next_frame(late, out));
        // The failed request cannot be replayed, even after the fault.
        CHECK(!session.submit_transfer(source, parsed, late));
    }

    // ---- a reply that contradicts the parsed request fails closed
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));

        uint8_t raw[UPDATE_TRANSFER_MAX_LEN] {};
        TransferRequest parsed;
        const uint8_t len = make_transfer_request(data_request(1, 0, 1), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(session.submit_transfer(source, parsed, 2000));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));

        // A stale request_seq is not this request's answer: keep waiting.
        CHECK(reply_with_seq(session, out, uint8_t(out.seq + 1), MAINT_ACCEPTED,
                             token, 1, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.request_outstanding());
        CHECK(session.next_offset() == 0);

        // A matching envelope with the wrong token contradicts the session
        // and must abort, not advance the transfer.
        CHECK(reply(session, out, MAINT_ACCEPTED, uint16_t(token + 1), 1, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.next_sequence() == 1);
    }

    // ---- the maximum declared image length is accepted
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(session.submit_transfer(
            source, erase_request(UPDATE_MAX_IMAGE_LENGTH, 0), 2000));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        CHECK(out.len == MAINT_ERASE_LEN + 8);
    }

    // ---- the ERASE declaration must match the approved image contract
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        const uint32_t crc = 0x11223344;

        TransferRequest bad = erase_request(UPDATE_MIN_IMAGE_LENGTH - 1, crc);
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(0, crc);
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MAX_IMAGE_LENGTH + 1, crc);
        CHECK(!session.submit_transfer(source, bad, 2000));
        // One byte over the approved maximum is the explicit oversize case.
        bad = erase_request(0xA601, crc);
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, crc);
        bad.image_origin = UPDATE_APP_ORIGIN - 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        // 0xFF1000 was the previously approved origin; it must now be refused.
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, crc);
        bad.image_origin = 0xFF1000;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, crc);
        bad.image_origin = 0xFF37FF;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, crc);
        bad.image_abi = UPDATE_IMAGE_ABI + 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, crc);
        bad.image_abi = 0;
        CHECK(!session.submit_transfer(source, bad, 2000));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        CHECK(!session.next_frame(2000, out));

        // The floor boundary itself is admissible and keeps the declared
        // origin, ABI and CRC rather than substituting local values.
        CHECK(session.submit_transfer(
            source, erase_request(UPDATE_MIN_IMAGE_LENGTH, crc), 2000));
        CHECK(session.next_frame(2000, out));
        Frame frame {};
        CHECK(decode_out(out, frame));
        CHECK(frame.type == MAINT_ERASE);
        CHECK(frame.len == MAINT_ERASE_LEN);
        CHECK(le16(frame.payload + 2) == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(le32(frame.payload + 4) == crc);
        CHECK(le32(frame.payload + 8) == UPDATE_APP_ORIGIN);
        CHECK(le16(frame.payload + 12) == UPDATE_IMAGE_ABI);
    }

    // ---- an ESC declaration refusal is a known transfer failure
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(
            source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ERR_DECLARATION, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        UpdateResult result;
        bool failed = false;
        while (session.pop_result(result)) {
            if (result.command == uint8_t(TransferCommand::ERASE) &&
                result.status == UpdateResultStatus::FAILED) {
                CHECK(result.esc_status == MAINT_ERR_DECLARATION);
                failed = true;
            }
        }
        CHECK(failed);
        CHECK(!session.image_length());
        CHECK(!session.image_crc32());
    }

    // ---- a node-side durable-operation refusal keeps its own reason
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(
            source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        // The erase itself failed on the node.  That must reach the GCS as
        // ERR_IO and never as ERR_STATE, which would read as "the handshake
        // is gone" and hide a flash failure behind a session problem.  The
        // ACK's series byte carries the flash step that failed and travels
        // with the result so the uploader can tell a refused ERASE command
        // from a read-back mismatch.
        CHECK(reply(session, out, MAINT_ERR_IO, token, 6, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        UpdateResult result;
        bool failed = false;
        while (session.pop_result(result)) {
            if (result.command == uint8_t(TransferCommand::ERASE) &&
                result.status == UpdateResultStatus::FAILED) {
                CHECK(result.esc_status == MAINT_ERR_IO);
                CHECK(result.esc_status != MAINT_ERR_STATE);
                CHECK(result.series == 6);
                failed = true;
            }
        }
        CHECK(failed);
    }

    // ---- results that no ACK produced carry no series byte
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(session.submit_transfer(
            source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        UpdateResult result;
        bool queued = false;
        while (session.pop_result(result)) {
            if (result.command == uint8_t(TransferCommand::ERASE)) {
                CHECK(result.series == 0);
                queued = true;
            }
        }
        CHECK(queued);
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
        CHECK(!session.submit_transfer(UpdateRequestContext(0, 1, 2), erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        CHECK(!session.submit_transfer(other_link, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        CHECK(!session.submit_transfer(other_device, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        CHECK(!session.submit_transfer(other_owner, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        TransferRequest bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0);
        bad.node = 4;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0);
        bad.uid[0] ^= 0xFF;
        CHECK(!session.submit_transfer(source, bad, 2000));
        CHECK(!session.submit_transfer(source, erase_request(0, 0), 2000));
        CHECK(!session.submit_transfer(source, erase_request(0xE601, 0), 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0);
        bad.sequence = 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0);
        bad.offset = 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = erase_request(UPDATE_MIN_IMAGE_LENGTH, 0);
        bad.chunk_len = 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        CHECK(!session.next_frame(2000, out));
        CHECK(!session.request_outstanding());

        // One validated request at a time: a second submit is refused before
        // the first frame is even built.
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(!session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2000));
        CHECK(!session.submit_transfer(source, data_request(1, 0, 1), 2000));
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
        CHECK(le16(frame.payload + 2) == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(le32(frame.payload + 4) == 0);
        CHECK(le32(frame.payload + 8) == UPDATE_APP_ORIGIN);
        CHECK(le16(frame.payload + 12) == UPDATE_IMAGE_ABI);
        CHECK(!session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.image_length() == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(session.next_sequence() == 1);
        CHECK(session.next_offset() == 0);

        CHECK(!session.submit_transfer(source, data_request(0, 0, 1), 2000));
        CHECK(!session.submit_transfer(source, data_request(2, 0, 1), 2000));
        CHECK(!session.submit_transfer(source, data_request(1, 1, 1), 2000));
        CHECK(!session.submit_transfer(source, data_request(1, 0, 0), 2000));
        CHECK(!session.submit_transfer(source, data_request(1, 0, 23), 2000));
        CHECK(!session.submit_transfer(
            source, data_request(1, UPDATE_MIN_IMAGE_LENGTH - 1, 2), 2000));
        bad = data_request(1, 0, 1);
        bad.image_length = 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        bad = data_request(1, 0, 1);
        bad.image_crc32 = 1;
        CHECK(!session.submit_transfer(source, bad, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(!session.next_frame(2000, out));

        // VERIFY before the declared image is complete is refused, as is RUN.
        CHECK(!session.submit_transfer(source, verify_request(), 2000));
        CHECK(!session.submit_transfer(source, run_request(), 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        CHECK(out.len == MAINT_DATA_HEADER_LEN + 1 + 8);
        CHECK(!session.submit_transfer(source, data_request(2, 1, 1), 2000));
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
        CHECK(finish_image(session, 2000));

        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(!session.submit_transfer(source, run_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.request_outstanding());
        CHECK(!session.verified());
        CHECK(!session.submit_transfer(source, run_request(), 2000));
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.verified());
        CHECK(session.submit_transfer(source, run_request(), 2000));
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

        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, image_crc32), 2000));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        CHECK(decode_out(out, frame));
        CHECK(le16(frame.payload) == token);
        CHECK(le16(frame.payload + 2) == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(le32(frame.payload + 4) == image_crc32);
        CHECK(le32(frame.payload + 8) == UPDATE_APP_ORIGIN);
        CHECK(le16(frame.payload + 12) == UPDATE_IMAGE_ABI);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.image_length() == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(session.image_crc32() == image_crc32);

        CHECK(session.submit_transfer(source, data_request(1, 0, 22), 2000));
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

        CHECK(session.submit_transfer(source, data_request(2, 22, 22), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 2, 2000));
        CHECK(session.next_sequence() == 3);
        CHECK(session.next_offset() == 44);
        CHECK(!session.submit_transfer(
            source, data_request(3, UPDATE_MIN_IMAGE_LENGTH, 1), 2000));
        CHECK(finish_image(session, 2000));

        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.request_outstanding());
        CHECK(!session.verified());
        CHECK(!session.submit_transfer(source, run_request(), 2000));
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.verified());
        CHECK(!session.request_outstanding());

        CHECK(session.submit_transfer(source, run_request(), 2100));
        CHECK(session.state() == UpdateSession::State::RUNNING);
        CHECK(session.next_frame(2100, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_COMMITTED, token, 0, 2100));
        CHECK(session.state() == UpdateSession::State::COMMITTED);
        CHECK(session.committed());
        CHECK(!session.submit_transfer(source, run_request(), 2200));
        CHECK(!session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), 2200));
        CHECK(session.output_blocked());
        CHECK(!session.normal_frame_allowed());
        CHECK(!session.normal_output_allowed());
        CHECK(!session.request_exit(source, 3, uid, 2200));

        // RUN success is still not a way back to normal control.  ABORT
        // clears the ESC handshake, and EXIT needs a fresh LOCK/HELLO/ENTER
        // for every locked node.  The FC only has the target UID, so the
        // session terminates permanently blocked without sending MAINT_EXIT.
        CHECK(session.request_abort(source, 3, uid, 2200));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_frame(2200, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(reply(session, out, MAINT_ACCEPTED, 0, 0, 2200));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.output_blocked());
        CHECK(!session.request_exit(source, 3, uid, 2300));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.normal_output_allowed());
        CHECK(!session.next_frame(2300, out));
    }

    // ---- DATA sequence and 8-bit series wrap across the minimum image
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        uint32_t now = 2000;
        uint8_t expected_seq = 0;
        for (uint16_t sequence = 1; sequence <= UPDATE_MIN_IMAGE_LENGTH; sequence++) {
            CHECK(session.submit_transfer(
                source, data_request(sequence, uint32_t(sequence - 1), 1), now));
            CHECK(session.next_frame(now, out));
            CHECK(out.request == MAINT_DATA);
            if (sequence == 1) {
                expected_seq = out.seq;
            }
            CHECK(out.seq == expected_seq);
            if (sequence == UPDATE_MIN_IMAGE_LENGTH) {
                // A reply from an earlier window is ignored, not counted.
                UpdateSession::OutFrame stale = out;
                stale.seq = uint8_t(out.seq - 1);
                CHECK(reply(session, stale, MAINT_ACCEPTED, token, 255, now));
                CHECK(session.request_outstanding());
                CHECK(session.next_offset() == UPDATE_MIN_IMAGE_LENGTH - 1);
            }
            CHECK(reply(session, out, MAINT_ACCEPTED, token,
                        uint8_t(sequence & 0xFF), now));
            expected_seq = uint8_t(expected_seq + 1);
            now++;
        }
        CHECK(session.next_sequence() == UPDATE_MIN_IMAGE_LENGTH + 1);
        CHECK(session.next_offset() == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(session.submit_transfer(source, verify_request(), now));
        CHECK(session.next_frame(now, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, now));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.submit_transfer(source, run_request(), now));
        CHECK(session.next_frame(now, out));
        CHECK(out.request == MAINT_RUN);
        CHECK(reply(session, out, MAINT_COMMITTED, token, 0, now));
        CHECK(session.state() == UpdateSession::State::COMMITTED);
    }

    // ---- staged ERASE progress does not extend the request's own window
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x12345678), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);

        // One answer per erased page: ACCEPTED with a nonzero series is
        // progress, so the request stays outstanding and the session stays in
        // ERASING -- no DATA may be sent on this reply.
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2500));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 2, 3500));
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());

        // Progress refreshes the activity clock, not the request window: a node
        // that stops mid-erase still fails closed on the first deadline.  That
        // deadline is the long-work one, because a single lost progress answer
        // must not end an erase that is still running.
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS - 1, true, true, false);
        CHECK(session.state() == UpdateSession::State::ERASING);
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.request_outstanding());
        CHECK(session.output_blocked());
        CHECK(!session.normal_output_allowed());

        // A late progress answer is not a second admission of the erase.
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 3,
                    2000 + UPDATE_LONG_WORK_TIMEOUT_MS));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
    }

    // ---- an ESC that never sends progress completes on its single ACK
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
    }

    // ---- lost ACK: bounded timeout aborts, never replays or succeeds
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x12345678), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ERASE);
        const UpdateSession::OutFrame erase_sent = out;
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS - 1, true, true, false);
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.request_outstanding());
        CHECK(session.output_blocked());
        // A late ERASE ACK cannot turn the timeout into a success.
        CHECK(reply(session, erase_sent, MAINT_ACCEPTED, token, 0,
                    2000 + UPDATE_LONG_WORK_TIMEOUT_MS));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_frame(2000 + UPDATE_LONG_WORK_TIMEOUT_MS, out));
        CHECK(out.request == MAINT_ABORT);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        const UpdateSession::OutFrame data_sent = out;
        // A DATA chunk waits for the node's program-and-ack, so this window is
        // the transfer one; every timestamp moves with it.
        const uint32_t late = 2000 + UPDATE_TRANSFER_TIMEOUT_MS;
        session.tick(late, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.next_sequence() == 1);
        CHECK(reply(session, data_sent, MAINT_ACCEPTED, token, 1, late));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.next_frame(late, out));
        CHECK(out.request == MAINT_ABORT);
    }

    {
        // A frame that arrives at the timeout boundary is ignored even before
        // tick() runs; the next tick still aborts.
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        const uint32_t late = 2000 + UPDATE_TRANSFER_TIMEOUT_MS;
        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, late));
        CHECK(session.state() == UpdateSession::State::RECEIVING);
        CHECK(session.request_outstanding());
        CHECK(session.next_offset() == 0);
        session.tick(late, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        // CRC_MATCHED is progress, not verification; losing the terminal ACK
        // aborts instead of being read as VERIFIED.
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.next_offset() == 1);
        CHECK(finish_image(session, 2000));
        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(!session.verified());
        // VERIFY has its own, longer window: the node reads the whole image and
        // commits the manifest before it answers.
        const uint32_t verify_deadline = 2000 + UPDATE_LONG_WORK_TIMEOUT_MS;
        session.tick(verify_deadline, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.verified());
        CHECK(session.next_frame(verify_deadline, out));
        CHECK(out.request == MAINT_ABORT);
    }

    // ---- contradictory ACKs fail closed; stale envelopes are ignored
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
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
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, uint16_t(token + 1), 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ERR_TOKEN, 0, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 2, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, uint16_t(token + 1), 1, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(finish_image(session, 2000));
        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_ERR_CRC, 0, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(!session.verified());
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateSession::OutFrame out;
        CHECK(send_data(session, out, 1, 0, 1, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(finish_image(session, 2000));
        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.submit_transfer(source, run_request(), 2000));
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
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        session.tick(2000, false, true, false);   // armed
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);

        // A parsed host request cannot re-enter the aborted session.
        uint8_t raw[UPDATE_TRANSFER_MAX_LEN] {};
        TransferRequest parsed;
        const uint8_t len = make_transfer_request(erase_request(UPDATE_MIN_IMAGE_LENGTH, 0), raw);
        CHECK(parse_transfer_request(raw, len, parsed));
        CHECK(!session.submit_transfer(source, parsed, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        session.tick(2000, true, false, false);   // safety switch engaged
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        session.tick(2000, true, true, true);     // emergency stop
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        CHECK(!session.request_abort(other_owner, 3, uid, 2000));
        CHECK(!session.request_abort(source, 4, uid, 2000));
        CHECK(!session.request_abort(source, 3, nullptr, 2000));
        CHECK(session.request_abort(source, 3, uid, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(reply(session, out, MAINT_ERR_STATE, 0, 0, 2000));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.output_blocked());
        CHECK(!session.request_exit(other_owner, 3, uid, 2100));
        CHECK(!session.request_exit(source, 4, uid, 2100));
        CHECK(!session.request_exit(source, 3, nullptr, 2100));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(!session.request_exit(source, 3, uid, 2100));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.next_frame(2100, out));
    }

    // ---- a failed write is a fault, not a retry
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        UpdateSession::OutFrame out;
        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_DATA);
        session.send_failed(2000);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.next_offset() == 0);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::DATA));
        CHECK(result.status == UpdateResultStatus::FAILED);
        CHECK(result.node == 3);
        CHECK(memcmp(result.uid, uid, 7) == 0);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);
    }

    // ---- host-facing result wire format and bounded queues
    {
        UpdateResult result;
        result.owner = 0x1234;
        result.command = uint8_t(TransferCommand::DATA);
        result.node = 3;
        memcpy(result.uid, uid, sizeof(result.uid));
        result.status = UpdateResultStatus::COMPLETED;
        result.sequence = 0x1234;
        result.offset = 0x00A5EA;
        result.length = 22;
        result.esc_status = MAINT_ACCEPTED;
        result.series = 6;

        uint8_t data[UPDATE_RESULT_LEN] {};
        CHECK(encode_update_result(result, data) == UPDATE_RESULT_LEN);
        CHECK(le16(data) == UPDATE_RESULT_WORD);
        CHECK(data[0] == UPDATE_RESULT_MAGIC);
        CHECK(data[1] == UPDATE_RESULT_VERSION);
        CHECK(UPDATE_RESULT_WORD == 0x02E2);
        CHECK(UPDATE_RESULT_BODY_LEN == 20);
        CHECK(UPDATE_RESULT_LEN == 21);
        CHECK(data[UPDATE_RESULT_BODY_LEN] == result.series);

        UpdateResult parsed;
        CHECK(decode_update_result(data, sizeof(data), parsed));
        CHECK(parsed.command == result.command);
        CHECK(parsed.node == result.node);
        CHECK(memcmp(parsed.uid, result.uid, 7) == 0);
        CHECK(parsed.status == result.status);
        CHECK(parsed.sequence == result.sequence);
        CHECK(parsed.offset == result.offset);
        CHECK(parsed.length == result.length);
        CHECK(parsed.esc_status == result.esc_status);
        CHECK(parsed.series == result.series);

        // A reply that stops at the 20-byte body still decodes with no series,
        // which is what the older uploader accepts.
        CHECK(decode_update_result(data, UPDATE_RESULT_BODY_LEN, parsed));
        CHECK(parsed.series == 0);

        uint8_t changed[UPDATE_RESULT_LEN] {};
        memcpy(changed, data, sizeof(changed));
        changed[0] ^= 0x01;
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        changed[1] = UPDATE_RESULT_VERSION + 1;
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        changed[2] = 0;
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        changed[2] = 11;   // one past PROV_ASSIGN: no such command
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        changed[3] = 0;
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        changed[3] = NODE_COUNT + 1;
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        memset(changed + 4, 0, 7);
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        memcpy(changed, data, sizeof(changed));
        changed[11] = uint8_t(UpdateResultStatus::ABORTED) + 1;
        CHECK(!decode_update_result(changed, sizeof(changed), parsed));
        CHECK(!decode_update_result(data, UPDATE_RESULT_BODY_LEN - 1, parsed));
        CHECK(!decode_update_result(data, UPDATE_RESULT_LEN + 1, parsed));
        CHECK(!decode_update_result(nullptr, sizeof(data), parsed));
    }

    {
        // Results keep their order and the queue drops the oldest event on
        // overflow rather than growing without limit.
        UpdateResultQueue queue;
        for (uint8_t i = 0; i < UPDATE_RESULT_QUEUE_SIZE + 2; i++) {
            UpdateResult result;
            result.sequence = i;
            queue.push(result);
        }
        CHECK(queue.dropped() == 2);
        UpdateResult result;
        for (uint8_t i = 2; i < UPDATE_RESULT_QUEUE_SIZE + 2; i++) {
            CHECK(queue.pop(result));
            CHECK(result.sequence == i);
        }
        CHECK(!queue.pop(result));
        CHECK(queue.empty());
    }

    {
        // A reply carries the requesting GCS channel and device; another
        // channel can never observe it through the queue.
        UpdateReplyQueue queue;
        UpdateReply first;
        first.channel = 1;
        first.device = 103; // SERIAL_CONTROL_SERIAL3, echoed from the request
        first.result.command = uint8_t(TransferCommand::ERASE);
        first.result.status = UpdateResultStatus::COMPLETED;
        queue.push(first);

        UpdateReply second;
        second.channel = 2;
        second.device = 104; // SERIAL_CONTROL_SERIAL4
        second.result.command = uint8_t(TransferCommand::VERIFY);
        second.result.status = UpdateResultStatus::REJECTED;
        queue.push(second);

        UpdateReply peeked;
        CHECK(queue.peek(peeked));
        CHECK(peeked.channel == 1);
        CHECK(peeked.device == 103);
        CHECK(queue.pop(peeked));
        CHECK(peeked.result.status == UpdateResultStatus::COMPLETED);
        CHECK(queue.peek(peeked));
        CHECK(peeked.channel == 2);
        CHECK(peeked.device == 104);
        CHECK(queue.pop(peeked));
        CHECK(!queue.peek(peeked));
        CHECK(queue.empty());
    }

    // ---- result events: admission is QUEUED, never a flash completion
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateResult result;
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::BEGIN));
        CHECK(result.status == UpdateResultStatus::QUEUED);
        CHECK(result.node == 3);
        CHECK(memcmp(result.uid, uid, 7) == 0);
        CHECK(result.esc_status == 0xFF);

        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::BEGIN));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.esc_status == MAINT_ACCEPTED);
        CHECK(!session.pop_result(result));
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateResult result;
        CHECK(session.pop_result(result)); // BEGIN QUEUED
        CHECK(session.pop_result(result)); // BEGIN COMPLETED

        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::ERASE));
        CHECK(result.status == UpdateResultStatus::QUEUED);
        CHECK(result.length == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(result.esc_status == 0xFF);

        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::ERASE));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.length == UPDATE_MIN_IMAGE_LENGTH);
        CHECK(result.esc_status == MAINT_ACCEPTED);
        CHECK(!session.pop_result(result));

        // A duplicate request is refused without a second QUEUED event.
        CHECK(!session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(!session.pop_result(result));
    }

    // ---- VERIFY progress is not COMPLETED; only VERIFIED is
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateResult result;
        CHECK(session.pop_result(result)); // BEGIN QUEUED
        CHECK(session.pop_result(result)); // BEGIN COMPLETED

        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.pop_result(result)); // ERASE QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 0, 2000));
        CHECK(session.pop_result(result)); // ERASE COMPLETED

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.pop_result(result)); // DATA COMPLETED
        CHECK(finish_image(session, 2000));
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::VERIFY));
        CHECK(result.status == UpdateResultStatus::QUEUED);
        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_VERIFY);
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(!session.verified());
        CHECK(!session.pop_result(result)); // progress is not a result

        CHECK(reply(session, out, MAINT_VERIFIED, token, 0, 2000));
        CHECK(session.state() == UpdateSession::State::VERIFIED);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::VERIFY));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.esc_status == MAINT_VERIFIED);
    }

    // ---- an ESC error reports FAILED with the raw status
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ERR_CRC, 0, 0, 2000));
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::DATA));
        CHECK(result.status == UpdateResultStatus::FAILED);
        CHECK(result.esc_status == MAINT_ERR_CRC);
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    // ---- lost ACK is TIMEOUT, never a replay or a late success
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        const uint32_t late = 2000 + UPDATE_TRANSFER_TIMEOUT_MS;
        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        const UpdateSession::OutFrame sent = out;
        session.tick(late, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::DATA));
        CHECK(result.status == UpdateResultStatus::TIMEOUT);

        // A late ACK cannot change the result or advance the transfer.
        CHECK(reply(session, sent, MAINT_ACCEPTED, token, 1, late));
        CHECK(!session.pop_result(result));
        CHECK(session.next_offset() == 0);
        CHECK(session.next_sequence() == 1);
    }

    // ---- ERASE and VERIFY use the larger bounded transfer deadline
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, erase_request(UPDATE_MIN_IMAGE_LENGTH, 0x11223344), 2000));
        CHECK(session.pop_result(result)); // ERASE QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());
        // ERASE answers inside the long-work window, so that is its deadline.
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS - 1, true, true, false);
        CHECK(session.state() == UpdateSession::State::ERASING);
        CHECK(session.request_outstanding());
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::ERASE));
        CHECK(result.status == UpdateResultStatus::TIMEOUT);
    }

    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_ACCEPTED, token, 1, 2000));
        CHECK(session.pop_result(result)); // DATA COMPLETED
        CHECK(finish_image(session, 2000));
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, verify_request(), 2000));
        CHECK(session.pop_result(result)); // VERIFY QUEUED
        CHECK(session.next_frame(2000, out));
        CHECK(reply(session, out, MAINT_CRC_MATCHED, token, 0, 2000));
        session.tick(2000 + UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::VERIFYING);
        CHECK(session.request_outstanding());
        // The VERIFY window is the long one: reading the image and committing
        // the manifest both happen before the terminal answer.
        session.tick(2000 + UPDATE_LONG_WORK_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::VERIFY));
        CHECK(result.status == UpdateResultStatus::TIMEOUT);
    }

    // ---- ABORT reports the outstanding transfer, then the ABORT command
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        CHECK(session.request_abort(source, 3, uid, 2000));

        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::DATA));
        CHECK(result.status == UpdateResultStatus::ABORTED);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::ABORT));
        CHECK(result.status == UpdateResultStatus::QUEUED);

        CHECK(session.next_frame(2000, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(reply(session, out, MAINT_ACCEPTED, 0, 0, 2000));
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::ABORT));
        CHECK(result.status == UpdateResultStatus::COMPLETED);
        CHECK(result.esc_status == MAINT_ACCEPTED);
        CHECK(session.state() == UpdateSession::State::ABORTED);
    }

    // ---- a host ABORT that never reaches the wire still correlates both events
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));

        // The DATA frame was sent, then the host asked to abort.  The worker
        // never offers the ABORT frame: the transfer still reports ABORTED
        // and the ABORT request still ends in a bounded TIMEOUT.
        CHECK(session.request_abort(source, 3, uid, 2000));
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::DATA));
        CHECK(result.status == UpdateResultStatus::ABORTED);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::ABORT));
        CHECK(result.status == UpdateResultStatus::QUEUED);

        uint32_t now = 2000;
        for (uint8_t attempt = 0; attempt < UPDATE_ABORT_ATTEMPTS; attempt++) {
            now += UPDATE_REPLY_TIMEOUT_MS;
            session.tick(now, true, true, false);
        }
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::ABORT));
        CHECK(result.status == UpdateResultStatus::TIMEOUT);
        CHECK(session.output_blocked());
    }

    // ---- safety violation reports ABORTED and keeps output blocked
    {
        UpdateSession session;
        CHECK(setup_maintenance(session));
        CHECK(start_receiving(session, UPDATE_MIN_IMAGE_LENGTH));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.submit_transfer(source, data_request(1, 0, 1), 2000));
        CHECK(session.pop_result(result)); // DATA QUEUED
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(2000, out));
        session.tick(2000, false, true, false); // armed
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(TransferCommand::DATA));
        CHECK(result.status == UpdateResultStatus::ABORTED);
    }

    // ---- raw ESC Bus bytes are never a typed request
    {
        const uint8_t raw[] { 0xB5, 0xEB, 0x40, 0x03, 0x50, 0x01, 0x03, 0x00, 0x00 };
        UpdateRequest request;
        TransferRequest transfer;
        CHECK(!parse_session_request(raw, sizeof(raw), request));
        CHECK(!parse_transfer_request(raw, sizeof(raw), transfer));
        CHECK(!valid_update_transport(1, 0, 0, UPDATE_SESSION_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 115200, 0, UPDATE_SESSION_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 0, 1, UPDATE_SESSION_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 0, 0, 9));
        CHECK(!valid_update_transport(0, 0, 0, UPDATE_TRANSFER_MAX_LEN + 1));
        CHECK(valid_update_transport(0, 0, 0, UPDATE_SESSION_REQUEST_LEN));
        CHECK(valid_update_transport(0, 0, 0, UPDATE_TRANSFER_MIN_LEN));
    }

    printf("%u update-transfer session checks passed\n", checks);
    return 0;
}
