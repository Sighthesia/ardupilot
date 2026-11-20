/*
 * Update-session admission and ownership gate for AP_ESCBase.
 *
 * This layer is deliberately pure: it takes a time in milliseconds, emits
 * frames the caller writes to the ESC Bus UART, and consumes decoded frames.
 * It has no HAL, UART, parameter or IAP dependency so the safety policy can be
 * exercised on the host.  It does not erase, write, verify or run an image;
 * it only admits one owner, proves the six-node lock barrier, enters the
 * target node's maintenance mode, and governs the way back to normal output.
 */
#pragma once

#include "ESCBase_Protocol.h"

namespace ESCBus {

// Fixed SERIAL_CONTROL payload accepted for an ESC Bus port.  Byte 0 is the
// command, byte 1 the exact target node, bytes 2..8 the exact 7-byte UID.
// This is a bounded session request, not a raw byte tunnel.
constexpr uint8_t UPDATE_REQUEST_LEN = 9;

enum class UpdateCommand : uint8_t {
    BEGIN = 1,
    ABORT = 2,
    EXIT = 3,
};

struct UpdateRequest {
    UpdateCommand command = UpdateCommand::BEGIN;
    uint8_t node = 0;
    uint8_t uid[7] {};
};

inline bool parse_update_request(const uint8_t *data, uint8_t len, UpdateRequest &out)
{
    if (data == nullptr || len != UPDATE_REQUEST_LEN) {
        return false;
    }
    const UpdateCommand command = UpdateCommand(data[0]);
    if (command != UpdateCommand::BEGIN && command != UpdateCommand::ABORT &&
        command != UpdateCommand::EXIT) {
        return false;
    }
    if (!maint_node_valid(data[1])) {
        return false;
    }
    uint8_t uid[7] {};
    memcpy(uid, data + 2, sizeof(uid));
    if (maint_uid_is_zero(uid)) {
        return false;
    }
    out.command = command;
    out.node = data[1];
    memcpy(out.uid, uid, sizeof(uid));
    return true;
}

// A SERIAL_CONTROL packet may only carry the bounded request above.  It must
// not configure the UART or tunnel raw bytes, so every other field is rejected
// rather than ignored.
inline bool valid_update_transport(uint8_t flags, uint32_t baudrate,
                                   uint16_t timeout, uint8_t count)
{
    return flags == 0 && baudrate == 0 && timeout == 0 && count == UPDATE_REQUEST_LEN;
}

// A request is retried at most once per reply window.  The admission window
// bounds the whole lock/identity/entry sequence; the maintenance window bounds
// how long an owner may sit in maintenance mode without aborting.
constexpr uint32_t UPDATE_REPLY_TIMEOUT_MS = 20;
constexpr uint32_t UPDATE_ADMISSION_TIMEOUT_MS = 3000;
constexpr uint32_t UPDATE_MAINTENANCE_TIMEOUT_MS = 30000;
constexpr uint32_t UPDATE_NORMAL_LINK_TIMEOUT_MS = 1000;
constexpr uint8_t UPDATE_ABORT_ATTEMPTS = 3;

class UpdateSession {
public:
    enum class State : uint8_t {
        IDLE,
        LOCKING,
        HELLO,
        ENTERING,
        MAINTENANCE,
        ABORTING,
        ABORTED,
        EXITING,
        WAIT_NORMAL_LINK,
        FAULT,
    };

    struct Admission {
        uint32_t owner = 0;
        uint8_t node = 0;
        uint8_t uid[7] {};
        uint16_t nonce = 0;
    };

    struct OutFrame {
        uint8_t bytes[MAX_FRAME] {};
        uint8_t len = 0;
        uint8_t request = 0;
        uint8_t node = 0;
        uint8_t seq = 0;
    };

    // Admission is all-or-nothing.  A nonzero owner is one GCS component; the
    // gate accepts exactly one owner until the explicit exit path completes.
    // safety_switch_not_engaged is the AP_HAL state != SAFETY_DISARMED: the
    // enum names the engaged/safe switch position, not permission to update.
    bool begin(const Admission &admission, bool disarmed, bool safety_switch_not_engaged,
               bool emergency_stop, uint32_t now_ms);

    // Call periodically with the current safety state.  Any safety violation
    // aborts the session; every timeout is fail-closed.
    void tick(uint32_t now_ms, bool disarmed, bool safety_switch_not_engaged,
              bool emergency_stop);

    // Fill the next request to transmit.  The caller must not call this for a
    // frame it cannot write; on a failed write it must call send_failed().
    bool next_frame(uint32_t now_ms, OutFrame &out);

    // Offer a decoded frame.  Only the contextual ACK for the outstanding
    // request can advance the gate; stale, foreign or malformed replies are
    // ignored by the protocol matchers.
    void consume(const Frame &frame, uint32_t now_ms);

    // Owner commands.  They must name the same node and UID that were admitted.
    bool request_abort(uint32_t owner, uint8_t node, const uint8_t uid[7], uint32_t now_ms);
    bool request_exit(uint32_t owner, uint8_t node, const uint8_t uid[7], uint32_t now_ms);

    // Call after a normal CTRL frame has actually been written.  While waiting
    // for a fresh normal link after EXIT, a sequence newer than the one current
    // at EXIT completion releases the output block.  Sequence 0 is invalid.
    void note_normal_frame(uint32_t sequence);

    // The UART rejected an outstanding request.  This is a fault, not a retry:
    // a partial frame is never repaired by queueing more bytes.
    void send_failed(uint32_t now_ms);

    State state() const { return _state; }
    bool output_blocked() const { return _state != State::IDLE; }
    bool normal_output_allowed() const { return _state == State::IDLE; }
    // Zero-valued CTRL frames are still needed while waiting for the fresh
    // post-exit link handshake; throttle/output permission remains blocked.
    bool normal_frame_allowed() const
    {
        return _state == State::IDLE || _state == State::WAIT_NORMAL_LINK;
    }
    uint32_t owner() const { return _owner; }
    uint8_t target() const { return _target; }
    uint16_t token() const { return _token; }
    uint8_t locked_mask() const { return _locks.acked(); }
    bool request_outstanding() const { return _outstanding; }

private:
    static uint8_t node_bit(uint8_t node) { return uint8_t(1U << (node - 1)); }
    static bool elapsed_ms(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms)
    {
        return uint32_t(now_ms - since_ms) >= timeout_ms;
    }

    bool same_target(uint8_t node, const uint8_t uid[7]) const;
    uint8_t next_exit_node() const;
    void start_abort(uint32_t now_ms);
    void fail_closed();
    bool arm_lock(uint8_t node, uint8_t seq);
    bool arm_identity(uint8_t request, uint8_t node, uint8_t seq);
    bool arm_tokenless(uint8_t request, uint8_t node, uint8_t seq);

    State _state = State::IDLE;
    uint32_t _owner = 0;
    uint8_t _target = 0;
    uint8_t _uid[7] {};
    uint16_t _nonce = 0;
    uint16_t _last_accepted_nonce = 0;
    uint16_t _token = 0;

    uint8_t _seq = 0;
    bool _outstanding = false;
    uint8_t _outstanding_node = 0;
    uint32_t _sent_ms = 0;
    uint32_t _started_ms = 0;
    uint32_t _last_activity_ms = 0;
    bool _safety_ok = false;

    MaintLockBarrier _locks;
    MaintReplyMatcher _matcher;

    uint8_t _abort_attempts = 0;
    uint8_t _exit_mask = 0;
    uint8_t _exit_acked = 0;

    uint32_t _normal_link = 0;
    uint32_t _exit_link = 0;
};

inline bool UpdateSession::same_target(uint8_t node, const uint8_t uid[7]) const
{
    return uid != nullptr && node == _target && memcmp(uid, _uid, sizeof(_uid)) == 0;
}

inline bool UpdateSession::begin(const Admission &admission, bool disarmed,
                                 bool safety_switch_not_engaged, bool emergency_stop,
                                 uint32_t now_ms)
{
    if (_state != State::IDLE || admission.owner == 0 ||
        !maint_node_valid(admission.node) || maint_uid_is_zero(admission.uid) ||
        admission.nonce == 0 || admission.nonce == _last_accepted_nonce ||
        !disarmed || !safety_switch_not_engaged || emergency_stop) {
        return false;
    }

    _owner = admission.owner;
    _target = admission.node;
    memcpy(_uid, admission.uid, sizeof(_uid));
    _nonce = admission.nonce;
    _token = 0;
    _seq = 0;
    _outstanding = false;
    _outstanding_node = 0;
    _started_ms = now_ms;
    _last_activity_ms = now_ms;
    _abort_attempts = 0;
    _exit_mask = 0;
    _exit_acked = 0;
    _safety_ok = true;
    _locks.reset();
    _matcher.reset();
    _state = State::LOCKING;
    return true;
}

inline void UpdateSession::start_abort(uint32_t now_ms)
{
    if (_state == State::IDLE || _state == State::FAULT || _state == State::ABORTING ||
        _state == State::ABORTED || _state == State::EXITING ||
        _state == State::WAIT_NORMAL_LINK) {
        return;
    }
    _outstanding = false;
    _matcher.reset();
    // Keep already acknowledged locks: every locked node must still be exited
    // before normal output can return.
    _locks.cancel();
    _abort_attempts = 0;
    _state = State::ABORTING;
    _last_activity_ms = now_ms;
}

inline void UpdateSession::fail_closed()
{
    _state = State::FAULT;
    _outstanding = false;
    _matcher.reset();
    _locks.cancel();
}

inline void UpdateSession::tick(uint32_t now_ms, bool disarmed, bool safety_switch_not_engaged,
                                bool emergency_stop)
{
    _safety_ok = disarmed && safety_switch_not_engaged && !emergency_stop;

    if (_state == State::IDLE || _state == State::FAULT) {
        return;
    }
    if (!_safety_ok) {
        start_abort(now_ms);
        return;
    }

    switch (_state) {
    case State::ABORTING:
        if (_outstanding && elapsed_ms(now_ms, _sent_ms, UPDATE_REPLY_TIMEOUT_MS)) {
            _outstanding = false;
            _matcher.reset();
            _abort_attempts++;
            if (_abort_attempts >= UPDATE_ABORT_ATTEMPTS) {
                // ABORT is a cleanup command: once it has been attempted the
                // session stays stopped.  EXIT is still required to unlock.
                _state = State::ABORTED;
            }
        }
        return;
    case State::EXITING:
        if (_outstanding && elapsed_ms(now_ms, _sent_ms, UPDATE_REPLY_TIMEOUT_MS)) {
            // A node that did not acknowledge EXIT may still interpret CTRL or
            // remain in maintenance; there is no safe automatic recovery.
            fail_closed();
        }
        return;
    case State::WAIT_NORMAL_LINK:
        if (elapsed_ms(now_ms, _last_activity_ms, UPDATE_NORMAL_LINK_TIMEOUT_MS)) {
            fail_closed();
        }
        return;
    case State::MAINTENANCE:
        if (elapsed_ms(now_ms, _last_activity_ms, UPDATE_MAINTENANCE_TIMEOUT_MS)) {
            start_abort(now_ms);
        }
        return;
    case State::LOCKING:
    case State::HELLO:
    case State::ENTERING:
        break;
    default:
        return;
    }

    if (elapsed_ms(now_ms, _started_ms, UPDATE_ADMISSION_TIMEOUT_MS)) {
        start_abort(now_ms);
        return;
    }
    if (_outstanding && elapsed_ms(now_ms, _sent_ms, UPDATE_REPLY_TIMEOUT_MS)) {
        _outstanding = false;
        _locks.cancel();
        _matcher.reset();
        start_abort(now_ms);
    }
}

inline bool UpdateSession::arm_lock(uint8_t node, uint8_t seq)
{
    if (!_locks.arm(node, seq)) {
        fail_closed();
        return false;
    }
    return true;
}

inline bool UpdateSession::arm_identity(uint8_t request, uint8_t node, uint8_t seq)
{
    _matcher.expect_identity(request, node, seq, _uid);
    if (!_matcher.pending()) {
        fail_closed();
        return false;
    }
    return true;
}

inline bool UpdateSession::arm_tokenless(uint8_t request, uint8_t node, uint8_t seq)
{
    _matcher.expect(request, node, seq, 0);
    if (!_matcher.pending()) {
        fail_closed();
        return false;
    }
    return true;
}

inline bool UpdateSession::next_frame(uint32_t now_ms, OutFrame &out)
{
    if (_outstanding) {
        return false;
    }

    if (_state == State::LOCKING && _locks.all_locked()) {
        _state = State::HELLO;
    }
    if (_state == State::EXITING && next_exit_node() == 0) {
        _state = State::WAIT_NORMAL_LINK;
        _exit_link = _normal_link;
        _last_activity_ms = now_ms;
    }

    out = OutFrame {};
    uint8_t request = 0;
    uint8_t node = 0;
    const uint8_t seq = uint8_t(_seq + 1);

    switch (_state) {
    case State::LOCKING:
        for (node = 1; node <= NODE_COUNT; node++) {
            if ((_locks.acked() & node_bit(node)) == 0) {
                break;
            }
        }
        if (node > NODE_COUNT) {
            _state = State::HELLO;
            return next_frame(now_ms, out);
        }
        if (!arm_lock(node, seq)) {
            return false;
        }
        out.len = encode_maint_lock(seq, node, out.bytes);
        request = MAINT_LOCK;
        break;
    case State::HELLO:
        node = _target;
        if (!arm_identity(MAINT_HELLO, node, seq)) {
            return false;
        }
        out.len = encode_maint_hello(seq, node, _uid, out.bytes);
        request = MAINT_HELLO;
        break;
    case State::ENTERING:
        node = _target;
        if (!arm_identity(MAINT_ENTER, node, seq)) {
            return false;
        }
        out.len = encode_maint_enter(seq, node, _uid, _nonce, out.bytes);
        request = MAINT_ENTER;
        break;
    case State::ABORTING:
        node = _target;
        if (!arm_tokenless(MAINT_ABORT, node, seq)) {
            return false;
        }
        out.len = encode_maint_empty(MAINT_ABORT, seq, node, out.bytes);
        request = MAINT_ABORT;
        break;
    case State::EXITING:
        node = next_exit_node();
        if (node == 0) {
            return false;
        }
        if (!arm_tokenless(MAINT_EXIT, node, seq)) {
            return false;
        }
        out.len = encode_maint_empty(MAINT_EXIT, seq, node, out.bytes);
        request = MAINT_EXIT;
        break;
    default:
        return false;
    }

    if (out.len == 0) {
        fail_closed();
        return false;
    }
    _seq = seq;
    _outstanding = true;
    _outstanding_node = node;
    _sent_ms = now_ms;
    _last_activity_ms = now_ms;
    out.request = request;
    out.node = node;
    out.seq = seq;
    return true;
}

inline void UpdateSession::consume(const Frame &frame, uint32_t now_ms)
{
    if (!_outstanding || frame.type != MAINT_ACK) {
        return;
    }

    if (_state == State::LOCKING) {
        const MaintReply reply = _locks.consume(frame);
        if (reply == MaintReply::IGNORED) {
            return;
        }
        if (reply == MaintReply::COMPLETED) {
            _outstanding = false;
            if (_locks.all_locked()) {
                _state = State::HELLO;
            }
            return;
        }
        if (reply == MaintReply::FAILED) {
            start_abort(now_ms);
        }
        return;
    }

    if (_state != State::HELLO && _state != State::ENTERING &&
        _state != State::ABORTING && _state != State::EXITING) {
        return;
    }

    const MaintReply reply = _matcher.consume(frame);
    if (reply == MaintReply::IGNORED || reply == MaintReply::PROGRESS) {
        return;
    }
    _outstanding = false;

    if (_state == State::ABORTING) {
        // ABORT is cleanup; a matching error reply still means the command
        // reached the node, and EXIT remains mandatory before normal output.
        _state = State::ABORTED;
        return;
    }

    if (reply == MaintReply::FAILED) {
        if (_state == State::EXITING) {
            fail_closed();
        } else {
            start_abort(now_ms);
        }
        return;
    }

    if (_state == State::HELLO) {
        _state = State::ENTERING;
        return;
    }
    if (_state == State::ENTERING) {
        if (_matcher.ack().token == 0) {
            fail_closed();
            return;
        }
        _token = _matcher.ack().token;
        _last_accepted_nonce = _nonce;
        _state = State::MAINTENANCE;
        _last_activity_ms = now_ms;
        return;
    }
    if (_state == State::EXITING) {
        _exit_acked = uint8_t(_exit_acked | node_bit(_outstanding_node));
        if ((_exit_acked & _exit_mask) == _exit_mask) {
            _state = State::WAIT_NORMAL_LINK;
            _exit_link = _normal_link;
            _last_activity_ms = now_ms;
        }
    }
}

inline bool UpdateSession::request_abort(uint32_t owner, uint8_t node,
                                         const uint8_t uid[7], uint32_t now_ms)
{
    if (owner == 0 || owner != _owner || !same_target(node, uid)) {
        return false;
    }
    if (_state == State::IDLE || _state == State::FAULT) {
        return false;
    }
    if (_state == State::ABORTING || _state == State::ABORTED ||
        _state == State::EXITING || _state == State::WAIT_NORMAL_LINK) {
        return true;
    }
    start_abort(now_ms);
    return _state == State::ABORTING;
}

inline bool UpdateSession::request_exit(uint32_t owner, uint8_t node,
                                        const uint8_t uid[7], uint32_t now_ms)
{
    if (owner == 0 || owner != _owner || !same_target(node, uid)) {
        return false;
    }
    if (_state != State::ABORTED) {
        return false;
    }

    _outstanding = false;
    _matcher.reset();
    _exit_acked = 0;
    _exit_mask = _locks.acked();
    // The target is included even if it was never acknowledged as locked: it
    // is the only node that could have received ENTER.
    _exit_mask = uint8_t(_exit_mask | node_bit(_target));
    _state = State::EXITING;
    _last_activity_ms = now_ms;
    return true;
}

inline void UpdateSession::note_normal_frame(uint32_t sequence)
{
    if (sequence == 0) {
        return;
    }
    if (_state != State::WAIT_NORMAL_LINK) {
        _normal_link = sequence;
        return;
    }
    if (!_safety_ok || int32_t(sequence - _exit_link) <= 0) {
        return;
    }

    _state = State::IDLE;
    _owner = 0;
    _outstanding = false;
    _matcher.reset();
    _locks.reset();
    _token = 0;
}

inline void UpdateSession::send_failed(uint32_t now_ms)
{
    if (!_outstanding) {
        return;
    }
    _outstanding = false;

    if (_state == State::LOCKING) {
        _locks.cancel();
        start_abort(now_ms);
        return;
    }

    _matcher.reset();
    if (_state == State::EXITING) {
        fail_closed();
    } else if (_state == State::ABORTING) {
        _abort_attempts++;
        if (_abort_attempts >= UPDATE_ABORT_ATTEMPTS) {
            _state = State::ABORTED;
        }
    } else {
        start_abort(now_ms);
    }
}

inline uint8_t UpdateSession::next_exit_node() const
{
    for (uint8_t node = 1; node <= NODE_COUNT; node++) {
        const uint8_t bit = node_bit(node);
        if ((_exit_mask & bit) != 0 && (_exit_acked & bit) == 0) {
            return node;
        }
    }
    return 0;
}

} // namespace ESCBus
