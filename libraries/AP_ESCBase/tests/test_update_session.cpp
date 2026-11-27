/* Host tests of the pure AP_ESCBase update-session admission gate.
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

static bool build_ack(uint8_t node, uint8_t request, uint8_t status, uint8_t seq,
                      uint16_t token, const uint8_t *uid, Frame &frame)
{
    uint8_t payload[MAINT_ACK_LEN] {};
    payload[0] = request;
    payload[1] = status;
    payload[2] = node;
    payload[3] = seq;
    payload[5] = uint8_t(token & 0xFF);
    payload[6] = uint8_t(token >> 8);
    if (uid != nullptr) {
        memcpy(payload + 7, uid, 7);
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

static bool reply(UpdateSession &session, const UpdateSession::OutFrame &sent,
                  uint8_t status, uint16_t token = 0, const uint8_t *uid = nullptr)
{
    Frame frame {};
    if (!build_ack(sent.node, sent.request, status, sent.seq, token, uid, frame)) {
        return false;
    }
    session.consume(frame, 1000);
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

static bool enter_maintenance(UpdateSession &session, const uint8_t *uid, uint16_t token)
{
    REQUIRE(lock_all(session));

    UpdateSession::OutFrame out;
    REQUIRE(session.next_frame(1000, out));
    REQUIRE(out.request == MAINT_HELLO);
    REQUIRE(out.node == 3);
    REQUIRE(reply(session, out, MAINT_ACCEPTED, 0, uid));

    REQUIRE(session.next_frame(1000, out));
    REQUIRE(out.request == MAINT_ENTER);
    REQUIRE(out.node == 3);
    REQUIRE(reply(session, out, MAINT_ACCEPTED, token, uid));
    return session.state() == UpdateSession::State::MAINTENANCE && session.token() == token;
}

static bool abort_session(UpdateSession &session, const UpdateRequestContext &source,
                          const uint8_t *uid)
{
    REQUIRE(session.request_abort(source, 3, uid, 1000));
    UpdateSession::OutFrame out;
    REQUIRE(session.next_frame(1000, out));
    REQUIRE(out.request == MAINT_ABORT);
    REQUIRE(out.node == 3);
    REQUIRE(reply(session, out, MAINT_ERR_STATE));
    return session.state() == UpdateSession::State::ABORTED;
}

int main()
{
    const uint8_t uid[7] {1, 2, 3, 4, 5, 6, 7};
    uint8_t other_uid[7] {};
    memcpy(other_uid, uid, sizeof(other_uid));
    other_uid[0] ^= 0xFF;

    const UpdateRequestContext source(0x1234, 1, 2);
    const UpdateRequestContext other_link(0x1234, 2, 2);
    const UpdateRequestContext other_device(0x1234, 1, 3);
    const UpdateRequestContext other_owner(0x1235, 1, 2);

    // ---- version 2 session parsing refuses legacy, v1, EXIT and malformed
    {
        const uint8_t raw[UPDATE_SESSION_REQUEST_LEN] {
            0xE1, 0x02, uint8_t(UpdateCommand::BEGIN), 3, 1, 2, 3, 4, 5, 6, 7
        };
        UpdateRequest request;
        CHECK(UPDATE_SESSION_REQUEST_LEN == 11);
        CHECK(UPDATE_TRANSFER_VERSION == 0x02);
        CHECK(UPDATE_TRANSFER_WORD == 0x02E1);
        CHECK(UPDATE_RESULT_VERSION == 0x02);
        CHECK(UPDATE_RESULT_WORD == 0x02E2);
        CHECK(UPDATE_TRANSFER_ERASE_LEN == 23);
        CHECK(UPDATE_TRANSFER_MAX_LEN == 39);
        CHECK(parse_session_request(raw, sizeof(raw), request));
        CHECK(request.command == UpdateCommand::BEGIN);
        CHECK(request.node == 3);
        CHECK(memcmp(request.uid, uid, 7) == 0);

        uint8_t changed[UPDATE_SESSION_REQUEST_LEN] {};
        memcpy(changed, raw, sizeof(changed));
        changed[2] = uint8_t(UpdateCommand::ABORT);
        CHECK(parse_session_request(changed, sizeof(changed), request));

        // EXIT is not admitted by the version 2 parser.
        changed[2] = uint8_t(UpdateCommand::EXIT);
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        changed[2] = 0;
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        changed[2] = 4;
        CHECK(!parse_session_request(changed, sizeof(changed), request));

        // A v1 envelope and the legacy 9-byte request are different lengths
        // or versions and never reach the session.
        memcpy(changed, raw, sizeof(changed));
        changed[1] = 0x01;
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        const uint8_t legacy[9] {
            uint8_t(UpdateCommand::BEGIN), 3, 1, 2, 3, 4, 5, 6, 7
        };
        CHECK(!parse_session_request(legacy, sizeof(legacy), request));

        memcpy(changed, raw, sizeof(changed));
        changed[3] = 0;
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        changed[3] = NODE_COUNT + 1;
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        changed[3] = 3;
        memset(changed + 4, 0, 7);
        CHECK(!parse_session_request(changed, sizeof(changed), request));
        CHECK(!parse_session_request(raw, UPDATE_SESSION_REQUEST_LEN - 1, request));
        CHECK(!parse_session_request(raw, UPDATE_SESSION_REQUEST_LEN + 1, request));
        CHECK(!parse_session_request(nullptr, UPDATE_SESSION_REQUEST_LEN, request));

        // The transport gate admits only the v2 bounded range; the legacy
        // 9-byte count is below it and can never configure the UART.
        CHECK(valid_update_transport(0, 0, 0, UPDATE_SESSION_REQUEST_LEN));
        CHECK(valid_update_transport(0, 0, 0, 12));
        CHECK(valid_update_transport(0, 0, 0, UPDATE_TRANSFER_MIN_LEN));
        CHECK(valid_update_transport(0, 0, 0, UPDATE_TRANSFER_ERASE_LEN));
        CHECK(valid_update_transport(0, 0, 0, UPDATE_TRANSFER_MAX_LEN));
        CHECK(!valid_update_transport(0, 0, 0, 0));
        CHECK(!valid_update_transport(0, 0, 0, sizeof(legacy)));
        CHECK(!valid_update_transport(0, 0, 0, UPDATE_TRANSFER_MIN_LEN - 1));
        CHECK(!valid_update_transport(0, 0, 0, UPDATE_TRANSFER_MAX_LEN + 1));
        CHECK(!valid_update_transport(1, 0, 0, UPDATE_SESSION_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 115200, 0, UPDATE_SESSION_REQUEST_LEN));
        CHECK(!valid_update_transport(0, 0, 1, UPDATE_SESSION_REQUEST_LEN));
    }

    UpdateSession::Admission admission;
    admission.source = source;
    admission.node = 3;
    memcpy(admission.uid, uid, sizeof(admission.uid));
    admission.nonce = 0x55;

    // ---- admission refuses every unsafe or unbounded request
    {
        UpdateSession session;
        CHECK(!session.begin(admission, false, true, false, 0));  // armed
        CHECK(!session.begin(admission, true, false, false, 0));  // safety disarmed
        CHECK(!session.begin(admission, true, true, true, 0));    // emergency stop

        UpdateSession::Admission bad = admission;
        bad.source = UpdateRequestContext(0, 1, 2);
        CHECK(!session.begin(bad, true, true, false, 0));
        bad = admission;
        bad.node = 0;
        CHECK(!session.begin(bad, true, true, false, 0));
        bad.node = NODE_COUNT + 1;
        CHECK(!session.begin(bad, true, true, false, 0));
        bad = admission;
        memset(bad.uid, 0, sizeof(bad.uid));
        CHECK(!session.begin(bad, true, true, false, 0));
        bad = admission;
        bad.nonce = 0;
        CHECK(!session.begin(bad, true, true, false, 0));
        CHECK(session.state() == UpdateSession::State::IDLE);

        CHECK(session.begin(admission, true, true, false, 0));
        CHECK(session.state() == UpdateSession::State::LOCKING);
        CHECK(session.output_blocked());
        CHECK(!session.normal_output_allowed());
        CHECK(session.owner() == source.owner);
        CHECK(session.target() == admission.node);
        CHECK(session.locked_mask() == 0);

        UpdateSession::Admission second = admission;
        second.source = other_owner;
        second.nonce = 0x66;
        CHECK(!session.begin(second, true, true, false, 0));
    }

    // ---- six individually acknowledged locks precede target entry
    {
        // A LOCK ACK carrying a token contradicts the context and must never
        // count toward the barrier.
        UpdateSession token_lock;
        CHECK(token_lock.begin(admission, true, true, false, 0));
        UpdateSession::OutFrame token_out;
        CHECK(token_lock.next_frame(1000, token_out));
        CHECK(token_out.request == MAINT_LOCK);
        Frame token_reply {};
        CHECK(build_ack(1, MAINT_LOCK, MAINT_ACCEPTED, token_out.seq, 0xBEEF, nullptr, token_reply));
        token_lock.consume(token_reply, 1000);
        CHECK(token_lock.state() == UpdateSession::State::ABORTING);
        CHECK(token_lock.locked_mask() == 0);

        // An error LOCK ACK is not a lock either.
        UpdateSession error_lock;
        CHECK(error_lock.begin(admission, true, true, false, 0));
        CHECK(error_lock.next_frame(1000, token_out));
        Frame error_reply {};
        CHECK(build_ack(1, MAINT_LOCK, MAINT_ERR_STATE, token_out.seq, 0, nullptr, error_reply));
        error_lock.consume(error_reply, 1000);
        CHECK(error_lock.state() == UpdateSession::State::ABORTING);
        CHECK(error_lock.locked_mask() == 0);

        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));

        UpdateSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(out.node == 1);
        CHECK(out.seq == 1);
        CHECK(out.len == MAINT_LOCK_LEN + 8);
        CHECK(out.bytes[2] == uint8_t(0x40 | MAINT_LOCK));
        CHECK(out.bytes[3] == 0x01);

        Frame wrong {};
        CHECK(build_ack(1, MAINT_LOCK, MAINT_ACCEPTED, out.seq + 1, 0, nullptr, wrong));
        session.consume(wrong, 1000);
        CHECK(session.state() == UpdateSession::State::LOCKING);
        CHECK(session.request_outstanding());
        CHECK(session.locked_mask() == 0);

        CHECK(build_ack(2, MAINT_LOCK, MAINT_ACCEPTED, out.seq, 0, nullptr, wrong));
        session.consume(wrong, 1000);
        CHECK(session.locked_mask() == 0);
        CHECK(session.request_outstanding());

        CHECK(reply(session, out, MAINT_ACCEPTED));
        CHECK(session.locked_mask() == 0x01);
        CHECK(!session.request_outstanding());

        // A duplicate ACK is stale and cannot change the barrier.
        CHECK(build_ack(1, MAINT_LOCK, MAINT_ACCEPTED, out.seq, 0, nullptr, wrong));
        session.consume(wrong, 1000);
        CHECK(session.locked_mask() == 0x01);
        CHECK(!session.request_outstanding());

        for (uint8_t node = 2; node <= 5; node++) {
            CHECK(session.next_frame(1000, out));
            CHECK(out.request == MAINT_LOCK);
            CHECK(out.node == node);
            CHECK(reply(session, out, MAINT_ACCEPTED));
        }
        CHECK(session.locked_mask() == 0x1F);
        CHECK(session.state() == UpdateSession::State::LOCKING);

        // The sixth lock is still a LOCK, never HELLO: the barrier is closed.
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(out.node == 6);
        CHECK(reply(session, out, MAINT_ACCEPTED));
        CHECK(session.locked_mask() == 0x3F);
        CHECK(session.state() == UpdateSession::State::HELLO);
        CHECK(session.output_blocked());

        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_HELLO);
        CHECK(out.node == 3);
        CHECK(out.len == MAINT_HELLO_LEN + 8);
        CHECK(out.bytes[6] == 3);
        CHECK(memcmp(out.bytes + 7, uid, 7) == 0);

        CHECK(build_ack(3, MAINT_HELLO, MAINT_ACCEPTED, out.seq, 0, other_uid, wrong));
        session.consume(wrong, 1000);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());
    }

    // ---- ENTER must issue a nonzero token, and target entry then stops
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 2000));
        CHECK(enter_maintenance(session, uid, 0xCAFE));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        CHECK(session.token() == 0xCAFE);
        CHECK(session.output_blocked());
        UpdateSession::OutFrame out;
        CHECK(!session.next_frame(3000, out));

        UpdateSession zero;
        CHECK(zero.begin(admission, true, true, false, 0));
        CHECK(lock_all(zero));
        CHECK(zero.next_frame(1000, out));
        CHECK(out.request == MAINT_HELLO);
        CHECK(reply(zero, out, MAINT_ACCEPTED, 0, uid));
        CHECK(zero.next_frame(1000, out));
        CHECK(out.request == MAINT_ENTER);
        CHECK(reply(zero, out, MAINT_ACCEPTED, 0, uid));
        CHECK(zero.state() == UpdateSession::State::ABORTING);
        CHECK(zero.output_blocked());
    }

    // ---- admitted source binds owner, link, device, node and UID
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        CHECK(enter_maintenance(session, uid, 0xCAFE));
        UpdateSession::OutFrame out;
        CHECK(!session.request_abort(other_link, 3, uid, 1000));
        CHECK(!session.request_abort(other_device, 3, uid, 1000));
        CHECK(!session.request_abort(other_owner, 3, uid, 1000));
        CHECK(session.state() == UpdateSession::State::MAINTENANCE);
        CHECK(!session.next_frame(1000, out));
        CHECK(session.request_abort(source, 3, uid, 1000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
    }

    // ---- the version 2 result envelope is a 20-byte body plus the series byte
    {
        UpdateResult result;
        result.owner = source.owner;
        result.command = uint8_t(UpdateCommand::BEGIN);
        result.node = 3;
        memcpy(result.uid, uid, sizeof(result.uid));
        result.status = UpdateResultStatus::QUEUED;
        uint8_t encoded[UPDATE_RESULT_LEN] {};
        CHECK(encode_update_result(result, encoded) == UPDATE_RESULT_LEN);
        const uint8_t expected[UPDATE_RESULT_LEN] = {
            0xE2, 0x02, 0x01, 0x03, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06,
            0x07, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFF, 0x00
        };
        CHECK(memcmp(encoded, expected, sizeof(expected)) == 0);
        UpdateResult decoded;
        CHECK(decode_update_result(encoded, sizeof(encoded), decoded));
        CHECK(decoded.command == result.command && decoded.node == result.node);
        CHECK(memcmp(decoded.uid, result.uid, sizeof(result.uid)) == 0);
        CHECK(decoded.status == result.status);
        uint8_t v1[UPDATE_RESULT_LEN] {};
        memcpy(v1, encoded, sizeof(v1));
        v1[1] = 0x01;
        CHECK(!decode_update_result(v1, sizeof(v1), decoded));
    }

    // ---- bounded timeouts abort and stay permanently blocked
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(0, out));
        CHECK(out.request == MAINT_LOCK);
        session.tick(UPDATE_REPLY_TIMEOUT_MS, true, true, false);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.output_blocked());

        uint32_t now = UPDATE_REPLY_TIMEOUT_MS;
        CHECK(session.next_frame(now, out));
        CHECK(out.request == MAINT_ABORT);
        for (uint8_t attempt = 0; attempt < UPDATE_ABORT_ATTEMPTS; attempt++) {
            now += UPDATE_REPLY_TIMEOUT_MS;
            session.tick(now, true, true, false);
            if (session.state() == UpdateSession::State::ABORTED) {
                break;
            }
            CHECK(session.state() == UpdateSession::State::ABORTING);
            CHECK(session.next_frame(now, out));
            CHECK(out.request == MAINT_ABORT);
        }
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.output_blocked());
        CHECK(!session.request_exit(source, 3, uid, now));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.next_frame(now, out));

        UpdateSession admission_timeout;
        CHECK(admission_timeout.begin(admission, true, true, false, 0));
        admission_timeout.tick(UPDATE_ADMISSION_TIMEOUT_MS, true, true, false);
        CHECK(admission_timeout.state() == UpdateSession::State::ABORTING);

        UpdateSession armed;
        CHECK(armed.begin(admission, true, true, false, 0));
        armed.tick(10, false, true, false);
        CHECK(armed.state() == UpdateSession::State::ABORTING);
    }

    // ---- an ABORT that never reaches the wire is still bounded
    {
        // The production worker may be unable to offer the ABORT frame (no
        // resolved UART, a stuck transmitter or a failed thread).  A host
        // request must still get its terminal TIMEOUT instead of staying
        // QUEUED forever.
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        CHECK(enter_maintenance(session, uid, 0xBEEF));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.request_abort(source, 3, uid, 1000));
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::ABORT));
        CHECK(result.status == UpdateResultStatus::QUEUED);

        uint32_t now = 1000;
        for (uint8_t attempt = 0; attempt < UPDATE_ABORT_ATTEMPTS; attempt++) {
            now += UPDATE_REPLY_TIMEOUT_MS;
            session.tick(now, true, true, false);
            if (attempt + 1 < UPDATE_ABORT_ATTEMPTS) {
                CHECK(session.state() == UpdateSession::State::ABORTING);
            }
        }
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.pop_result(result));
        CHECK(result.command == uint8_t(UpdateCommand::ABORT));
        CHECK(result.status == UpdateResultStatus::TIMEOUT);
        CHECK(session.output_blocked());
    }

    // ---- the first ABORT may be sent but never answered
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        CHECK(enter_maintenance(session, uid, 0xBEEF));
        UpdateResult result;
        while (session.pop_result(result)) {}

        CHECK(session.request_abort(source, 3, uid, 1000));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(session.pop_result(result));  // ABORT QUEUED

        // The worker offered the first frame but stopped offering retries.
        uint32_t now = 1000;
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

    // ---- EXIT after ABORT is refused: no safe all-node recovery exists
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        CHECK(enter_maintenance(session, uid, 0xBEEF));
        CHECK(!session.request_exit(source, 3, uid, 1000));  // only ABORTED

        CHECK(abort_session(session, source, uid));
        CHECK(session.output_blocked());
        CHECK(!session.request_abort(other_owner, 3, uid, 1000));
        CHECK(!session.request_abort(source, 4, uid, 1000));
        CHECK(!session.request_abort(source, 3, other_uid, 1000));

        // Wrong context cannot escalate the session or send a frame.
        CHECK(!session.request_exit(other_owner, 3, uid, 1000));
        CHECK(!session.request_exit(source, 4, uid, 1000));
        CHECK(!session.request_exit(source, 3, other_uid, 1000));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        UpdateSession::OutFrame out;
        CHECK(!session.next_frame(1000, out));

        // ABORT cleared the ESC handshake, and EXIT needs a fresh
        // LOCK/HELLO/ENTER for every locked node.  The FC has only the target
        // UID, so a correct EXIT attempt terminates permanently blocked
        // instead of putting MAINT_EXIT on the wire.
        CHECK(!session.request_exit(source, 3, uid, 1000));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.normal_output_allowed());
        CHECK(!session.normal_frame_allowed());
        CHECK(!session.next_frame(1000, out));
        CHECK(!session.request_exit(source, 3, uid, 1100));
        CHECK(!session.request_abort(source, 3, uid, 1100));
        session.tick(1200, true, true, false);
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.begin(admission, true, true, false, 1300));
        // The driver clears the latch before a fresh BEGIN, so one failed
        // session no longer parks every later attempt until a reboot.  begin()
        // itself stays strict: it still refuses until the latch is cleared.
        session.clear_fault(1300);
        CHECK(session.state() == UpdateSession::State::IDLE);
        // The nonce is still single-use, so recovery needs a fresh one exactly
        // as the driver's next_nonce() provides.
        UpdateSession::Admission retry = admission;
        retry.nonce = uint16_t(admission.nonce + 7);
        CHECK(session.begin(retry, true, true, false, 1300));
    }

    // ---- an aborted admission cannot be reused or exited
    {
        UpdateSession::Admission nonce_admission = admission;
        nonce_admission.nonce = 0x77;
        UpdateSession session;
        CHECK(session.begin(nonce_admission, true, true, false, 0));
        CHECK(abort_session(session, source, uid));
        CHECK(!session.request_exit(source, 3, uid, 1000));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.begin(nonce_admission, true, true, false, 2000));
    }

    // ---- abort before the barrier completes also refuses EXIT
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(out.node == 1);
        CHECK(reply(session, out, MAINT_ACCEPTED));
        CHECK(session.locked_mask() == 0x01);

        CHECK(session.request_abort(source, 3, uid, 1000));
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(out.node == 3);
        CHECK(reply(session, out, MAINT_ERR_STATE));
        CHECK(session.state() == UpdateSession::State::ABORTED);
        CHECK(session.locked_mask() == 0x01);

        // Node 1 was locked but never entered; node 3 may have received
        // ABORT.  Neither can be EXITed without a fresh LOCK/HELLO/ENTER, and
        // the FC has no UID for node 1, so no EXIT frame may be sent.
        CHECK(!session.request_exit(source, 3, uid, 1000));
        CHECK(session.state() == UpdateSession::State::FAULT);
        CHECK(session.output_blocked());
        CHECK(!session.next_frame(1000, out));
    }

    // ---- a write failure aborts but preserves acknowledged lock state
    {
        UpdateSession session;
        CHECK(session.begin(admission, true, true, false, 0));
        UpdateSession::OutFrame out;
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(reply(session, out, MAINT_ACCEPTED));
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_LOCK);
        CHECK(out.node == 2);
        session.send_failed(1000);
        CHECK(session.state() == UpdateSession::State::ABORTING);
        CHECK(session.locked_mask() == 0x01);
        CHECK(session.next_frame(1000, out));
        CHECK(out.request == MAINT_ABORT);
        CHECK(out.node == 3);
    }

    printf("%u update-session admission/ownership checks passed\n", checks);
    return 0;
}
