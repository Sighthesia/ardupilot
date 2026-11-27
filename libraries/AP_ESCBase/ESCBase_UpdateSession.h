/*
 * Update-session admission and ownership gate for AP_ESCBase.
 *
 * This layer is deliberately pure: it takes a time in milliseconds, emits
 * frames the caller writes to the ESC Bus UART, and consumes decoded frames.
 * It has no HAL, UART, parameter or IAP dependency so the safety policy can be
 * exercised on the host.  It admits one owner, proves the six-node lock
 * barrier, enters the target node's maintenance mode, and keeps output blocked
 * unless a safe recovery sequence can be proven.  The typed
 * ERASE/DATA/VERIFY/RUN transfer below drives the same session and is reachable
 * from the production SERIAL_CONTROL request parser only through the versioned
 * bounded envelope; it performs no flash operation itself.
 *
 * The provisioning session at the end of this file is the second maintenance
 * consumer of the same UART.  It is mutually exclusive with an update session
 * (see update_admission_allowed) and is likewise reachable only through the
 * bounded version 2 request envelope.
 */
#pragma once

#include "ESCBase_Protocol.h"

namespace ESCBus {

// Identity of one GCS request.  The owner is the requesting sysid/compid, the
// channel is the GCS link index and the device is the SERIAL_CONTROL device.
// The update session binds all three at admission: presenting the same owner,
// node and UID over another link or SERIAL_CONTROL target is a different
// source and cannot advance or abort the admitted session.
struct UpdateRequestContext {
    uint32_t owner;
    uint8_t channel;
    uint8_t device;

    UpdateRequestContext() : owner(0), channel(0), device(0) {}
    UpdateRequestContext(uint32_t owner_, uint8_t channel_, uint8_t device_)
        : owner(owner_), channel(channel_), device(device_) {}

    bool matches(const UpdateRequestContext &other) const
    {
        return owner == other.owner && channel == other.channel &&
               device == other.device;
    }
};

// Version 2 GCS session request.  Bytes 0..1 are the little-endian word 0x02E1
// (wire bytes 0xE1 0x02), byte 2 is BEGIN (1) or ABORT (2), byte 3 the exact
// target node and bytes 4..10 the exact 7-byte UID.  The request is exactly 11
// bytes: a legacy 9-byte session request, a v1 envelope and EXIT (3) are all
// refused before any LOCK is emitted.  EXIT is withheld until an all-node
// recovery sequence is proven.
constexpr uint8_t UPDATE_SESSION_REQUEST_LEN = 11;

// Provisioning passthrough (docs/ESC_BUS_PROTOCOL.md §6.5).  The same 0x02E1
// header, but the body is a broadcast request instead of a node/UID pair:
// PROV_DISCOVER names a seed and slot timing, PROV_IDENTIFY/PROV_ASSIGN name
// one UID.  These two layouts are shorter than every update envelope, so the
// transport gate below admits them by exact length rather than by widening the
// accepted range.
constexpr uint8_t PROV_DISCOVER_REQUEST_LEN = 7;   // word(2), command, seed(2), slot_count, slot_ms
constexpr uint8_t PROV_TARGET_REQUEST_LEN = 12;    // word(2), command, uid[7], value, reserved

enum class UpdateCommand : uint8_t {
    BEGIN = 1,
    ABORT = 2,
    EXIT = 3,
    // Single-shot provisioning passthrough, not part of a session: each one is
    // a bounded round that holds the outputs at zero and returns to idle.
    PROV_DISCOVER = 8,
    PROV_IDENTIFY = 9,
    PROV_ASSIGN = 10,
};

struct UpdateRequest {
    UpdateCommand command = UpdateCommand::BEGIN;
    uint8_t node = 0;
    uint8_t uid[7] {};
};

// Bounded typed host request for one transfer step.  This is not a wire
// format: AP_ESCBase parses the versioned SERIAL_CONTROL envelope below into
// this structure, so an arbitrary payload can never be forwarded to the UART.
// The session token is deliberately absent: it is minted by the target during
// ENTER and remains internal to the admitted session.
constexpr uint16_t UPDATE_MIN_IMAGE_LENGTH = 0x210;  // identity record ends at origin + 0x210
constexpr uint16_t UPDATE_MAX_IMAGE_LENGTH = 0xA600;  // ESCUPDATE_APP_LIMIT - ESCUPDATE_APP_ORIGIN
constexpr uint32_t UPDATE_APP_ORIGIN = 0xFF5000;      // approved application origin
constexpr uint16_t UPDATE_IMAGE_ABI = 1;              // BootApp image/layout contract
constexpr uint8_t UPDATE_MAX_CHUNK = MAINT_DATA_MAX_CHUNK;

enum class TransferCommand : uint8_t {
    ERASE = 4,
    DATA = 5,
    VERIFY = 6,
    RUN = 7,
};

struct TransferRequest {
    TransferCommand command = TransferCommand::ERASE;
    uint8_t node = 0;
    uint8_t uid[7] {};
    uint16_t image_length = 0;   // ERASE: UPDATE_MIN_IMAGE_LENGTH..UPDATE_MAX_IMAGE_LENGTH
    uint32_t image_crc32 = 0;    // ERASE: expected CRC, zero is valid
    uint32_t image_origin = 0;   // ERASE: declared absolute target origin
    uint16_t image_abi = 0;      // ERASE: declared image ABI
    uint16_t sequence = 0;       // DATA: wire sequence, starts at 1
    uint32_t offset = 0;         // DATA: app-relative offset
    uint8_t chunk_len = 0;       // DATA: 1..UPDATE_MAX_CHUNK
    uint8_t chunk[UPDATE_MAX_CHUNK] {};
};

// Version 2 typed GCS envelope.  Bytes 0..1 are the little-endian word 0x02E1
// (wire bytes 0xE1 0x02); byte 2 is the command, byte 3 the exact target node
// and bytes 4..10 the exact 7-byte UID.  Each command then has a fixed body, so
// the packet can never be reinterpreted as a raw byte tunnel:
//
//   BEGIN      none                                  11 bytes total
//   ABORT      none                                  11 bytes total
//   EXIT       refused pending all-node recovery      -
//   ERASE      image_length(2), image_crc32(4),
//              image_origin(4), image_abi(2)         23 bytes total
//   DATA       sequence(2), offset(3), chunk_len(1), chunk[n]  17+n, n<=22
//   VERIFY     none                                  11 bytes total
//   RUN        none                                  11 bytes total
constexpr uint8_t UPDATE_TRANSFER_MAGIC = 0xE1;
constexpr uint8_t UPDATE_TRANSFER_VERSION = 0x02;
constexpr uint16_t UPDATE_TRANSFER_WORD =
    uint16_t(UPDATE_TRANSFER_MAGIC) | (uint16_t(UPDATE_TRANSFER_VERSION) << 8);
constexpr uint8_t UPDATE_TRANSFER_HEADER_LEN = 11; // word(2), command, node, uid[7]
constexpr uint8_t UPDATE_TRANSFER_ERASE_LEN = UPDATE_TRANSFER_HEADER_LEN + 12;
constexpr uint8_t UPDATE_TRANSFER_DATA_FIXED_LEN = UPDATE_TRANSFER_HEADER_LEN + 6;
constexpr uint8_t UPDATE_TRANSFER_MIN_LEN = UPDATE_TRANSFER_HEADER_LEN;
constexpr uint8_t UPDATE_TRANSFER_MAX_LEN = UPDATE_TRANSFER_DATA_FIXED_LEN + UPDATE_MAX_CHUNK;

inline bool parse_session_request(const uint8_t *data, uint8_t len, UpdateRequest &out)
{
    if (data == nullptr || len != UPDATE_SESSION_REQUEST_LEN ||
        le16(data) != UPDATE_TRANSFER_WORD) {
        return false;
    }
    const UpdateCommand command = UpdateCommand(data[2]);
    if (command != UpdateCommand::BEGIN && command != UpdateCommand::ABORT) {
        return false;
    }
    if (!maint_node_valid(data[3])) {
        return false;
    }
    uint8_t uid[7] {};
    memcpy(uid, data + 4, sizeof(uid));
    if (maint_uid_is_zero(uid)) {
        return false;
    }
    out.command = command;
    out.node = data[3];
    memcpy(out.uid, uid, sizeof(uid));
    return true;
}

// Strict decoder for the version 2 typed envelope.  A packet is accepted only
// when the version word, command, node, nonzero UID and exact per-command
// length all match; nothing is inferred from extra bytes.  The declaration
// values are decoded here and validated by the session before an ESC ERASE is
// built, so an incompatible origin or image ABI can never be replaced with a
// local default.
inline bool parse_transfer_request(const uint8_t *data, uint8_t len, TransferRequest &out)
{
    if (data == nullptr || len < UPDATE_TRANSFER_HEADER_LEN ||
        le16(data) != UPDATE_TRANSFER_WORD) {
        return false;
    }

    const TransferCommand command = TransferCommand(data[2]);
    if (command != TransferCommand::ERASE && command != TransferCommand::DATA &&
        command != TransferCommand::VERIFY && command != TransferCommand::RUN) {
        return false;
    }
    if (!maint_node_valid(data[3]) || maint_uid_is_zero(data + 4)) {
        return false;
    }

    TransferRequest request;
    request.command = command;
    request.node = data[3];
    memcpy(request.uid, data + 4, sizeof(request.uid));

    const uint8_t *body = data + UPDATE_TRANSFER_HEADER_LEN;
    switch (command) {
    case TransferCommand::ERASE:
        if (len != UPDATE_TRANSFER_ERASE_LEN) {
            return false;
        }
        request.image_length = le16(body);
        request.image_crc32 = get_le32(body + 2);
        request.image_origin = get_le32(body + 6);
        request.image_abi = le16(body + 10);
        break;
    case TransferCommand::DATA: {
        if (len < UPDATE_TRANSFER_DATA_FIXED_LEN + 1) {
            return false;
        }
        const uint8_t chunk_len = body[5];
        if (chunk_len == 0 || chunk_len > UPDATE_MAX_CHUNK ||
            len != uint8_t(UPDATE_TRANSFER_DATA_FIXED_LEN + chunk_len)) {
            return false;
        }
        request.sequence = le16(body);
        request.offset = get_le24(body + 2);
        request.chunk_len = chunk_len;
        memcpy(request.chunk, body + 6, chunk_len);
        if (request.sequence == 0 ||
            request.offset + request.chunk_len > UPDATE_MAX_IMAGE_LENGTH) {
            return false;
        }
        break;
    }
    case TransferCommand::VERIFY:
    case TransferCommand::RUN:
        if (len != UPDATE_TRANSFER_HEADER_LEN) {
            return false;
        }
        break;
    default:
        return false;
    }

    out = request;
    return true;
}

// A SERIAL_CONTROL packet may only carry one of the bounded version 2
// layouts: an 11-byte BEGIN/ABORT session request, or a typed transfer
// envelope of 11..39 bytes.  It must not configure the UART or tunnel raw
// bytes, so every other field is rejected rather than ignored.  The legacy
// 9-byte request is outside the accepted range.  The exact length for a
// command is validated by parse_session_request()/parse_transfer_request().
inline bool valid_update_transport(uint8_t flags, uint32_t baudrate,
                                   uint16_t timeout, uint8_t count)
{
    if (flags != 0 || baudrate != 0 || timeout != 0) {
        return false;
    }
    if (count == PROV_DISCOVER_REQUEST_LEN) {
        return true;
    }
    return count >= UPDATE_TRANSFER_MIN_LEN && count <= UPDATE_TRANSFER_MAX_LEN;
}

// GCS command number -> wire TYPE.  These are two different number spaces on
// purpose: the SERIAL_CONTROL envelope is versioned on its own, the frame TYPE
// range is tied to the protocol.  Comparing the two directly would make every
// PROV_ACK look foreign.
inline uint8_t provision_wire_type(UpdateCommand command)
{
    switch (command) {
    case UpdateCommand::PROV_DISCOVER:
        return PROV_DISCOVER;
    case UpdateCommand::PROV_IDENTIFY:
        return PROV_IDENTIFY;
    case UpdateCommand::PROV_ASSIGN:
        return PROV_ASSIGN;
    default:
        return 0;
    }
}

// Version 2 provisioning request.  Each command has one fixed body, so a
// packet can never be reinterpreted: DISCOVER carries a seed and slot timing,
// IDENTIFY carries a duration, ASSIGN carries the address to store.
struct ProvisionRequest {
    UpdateCommand command = UpdateCommand::PROV_DISCOVER;
    uint16_t seed = 0;          // DISCOVER: the round's slot seed
    uint8_t slot_count = 0;     // DISCOVER: 1..32
    uint8_t slot_ms = 0;        // DISCOVER: 1..20
    uint8_t uid[7] {};          // IDENTIFY/ASSIGN: exact target UID, nonzero
    uint8_t duration_100ms = 0; // IDENTIFY: 1..50
    uint8_t node = 0;           // ASSIGN: new address 1..6
};

inline bool provision_request_valid(const ProvisionRequest &request)
{
    switch (request.command) {
    case UpdateCommand::PROV_DISCOVER:
        return prov_slot_count_valid(request.slot_count) &&
               prov_slot_ms_valid(request.slot_ms);
    case UpdateCommand::PROV_IDENTIFY:
        return prov_uid_valid(request.uid) && prov_duration_valid(request.duration_100ms);
    case UpdateCommand::PROV_ASSIGN:
        return prov_uid_valid(request.uid) && maint_node_valid(request.node);
    default:
        return false;
    }
}

// Strict decoder.  A reserved byte that is not zero, an out-of-range slot
// count/duration/address or a zero UID refuses the packet before any frame is
// emitted; nothing is clamped into range.
inline bool parse_provision_request(const uint8_t *data, uint8_t len, ProvisionRequest &out)
{
    if (data == nullptr || len < 3 || le16(data) != UPDATE_TRANSFER_WORD) {
        return false;
    }

    ProvisionRequest request;
    switch (UpdateCommand(data[2])) {
    case UpdateCommand::PROV_DISCOVER: {
        if (len != PROV_DISCOVER_REQUEST_LEN) {
            return false;
        }
        request.command = UpdateCommand::PROV_DISCOVER;
        request.seed = le16(data + 3);
        request.slot_count = data[5];
        request.slot_ms = data[6];
        break;
    }
    case UpdateCommand::PROV_IDENTIFY:
    case UpdateCommand::PROV_ASSIGN: {
        if (len != PROV_TARGET_REQUEST_LEN || data[11] != 0) {
            return false;
        }
        uint8_t uid[7] {};
        memcpy(uid, data + 3, sizeof(uid));
        request.command = UpdateCommand(data[2]);
        memcpy(request.uid, uid, sizeof(uid));
        if (request.command == UpdateCommand::PROV_IDENTIFY) {
            request.duration_100ms = data[10];
        } else {
            request.node = data[10];
        }
        break;
    }
    default:
        return false;
    }

    if (!provision_request_valid(request)) {
        return false;
    }
    out = request;
    return true;
}

// Host-facing result for one bounded maintenance request.  A result is an
// event, not a promise: QUEUED only means the request was admitted and will be
// offered to the wire, never that flash changed.  COMPLETED is emitted only
// for the terminal durable ACK defined by the protocol: ACCEPTED for
// ERASE/DATA, VERIFIED for VERIFY and COMMITTED for RUN.  FAILED, TIMEOUT and
// ABORTED are terminal, and the request is never replayed.  For provisioning,
// COMPLETED means the round itself ended (an assignment acknowledged with
// PROV_OK, or discovery's listen window closed) and DISCOVERED is an
// intermediate event, not a completion.
enum class UpdateResultStatus : uint8_t {
    QUEUED = 0,
    COMPLETED = 1,
    REJECTED = 2,
    FAILED = 3,
    TIMEOUT = 4,
    ABORTED = 5,
    // Provisioning only: one node answered PROV_DISCOVER.  It is an event, not
    // a completion; the round still ends with COMPLETED or a failure.
    DISCOVERED = 6,
};

struct UpdateResult {
    uint32_t owner = 0;
    uint8_t command = 0;   // UpdateCommand or TransferCommand
    uint8_t node = 0;
    uint8_t uid[7] {};
    UpdateResultStatus status = UpdateResultStatus::REJECTED;
    uint16_t sequence = 0; // DATA wire sequence, zero for other commands
    uint32_t offset = 0;   // DATA app-relative offset
    uint16_t length = 0;   // ERASE image length or DATA chunk length
    uint8_t esc_status = 0xFF; // raw MAINT_ACK status, 0xFF when not applicable
    uint8_t series = 0;    // MAINT_ACK series byte as received; a refused
                           // ERR_IO ERASE carries the flash-failure step
                           // code there.  Zero when no ACK produced the result.
};

// Bounded event queue.  A slow consumer loses the oldest event rather than
// growing without limit; dropped() lets diagnostics notice that.
constexpr uint8_t UPDATE_RESULT_QUEUE_SIZE = 8;

class UpdateResultQueue {
public:
    void push(const UpdateResult &result)
    {
        if (_count == UPDATE_RESULT_QUEUE_SIZE) {
            _head = uint8_t((_head + 1) % UPDATE_RESULT_QUEUE_SIZE);
            _count--;
            _dropped++;
        }
        _items[(_head + _count) % UPDATE_RESULT_QUEUE_SIZE] = result;
        _count++;
    }

    bool pop(UpdateResult &result)
    {
        if (_count == 0) {
            return false;
        }
        result = _items[_head];
        _head = uint8_t((_head + 1) % UPDATE_RESULT_QUEUE_SIZE);
        _count--;
        return true;
    }

    bool empty() const { return _count == 0; }
    uint32_t dropped() const { return _dropped; }

private:
    UpdateResult _items[UPDATE_RESULT_QUEUE_SIZE] {};
    uint8_t _head = 0;
    uint8_t _count = 0;
    uint32_t _dropped = 0;
};

// MAVLink-facing version 2 result carried in a SERIAL_CONTROL reply.  The
// request envelope starts with word 0x02E1; the result starts with 0x02E2 so a
// request can never be mistaken for a result.  The layout is the fixed 20-byte
// body below plus the series byte appended after it:
//   0..1 word, 2 command, 3 node, 4..10 uid, 11 status,
//   12..13 sequence, 14..16 offset, 17..18 length, 19 esc_status, 20 series.
// A reply that stops at the 20-byte body still decodes and its series reads as
// zero.  The older uploader accepts only the 20-byte body, so it rejects the
// extended reply instead of misreading the trailing byte as part of a field.
constexpr uint8_t UPDATE_RESULT_MAGIC = 0xE2;
constexpr uint8_t UPDATE_RESULT_VERSION = 0x02;
constexpr uint16_t UPDATE_RESULT_WORD =
    uint16_t(UPDATE_RESULT_MAGIC) | (uint16_t(UPDATE_RESULT_VERSION) << 8);
constexpr uint8_t UPDATE_RESULT_BODY_LEN = 20;
constexpr uint8_t UPDATE_RESULT_LEN = UPDATE_RESULT_BODY_LEN + 1;

inline uint8_t encode_update_result(const UpdateResult &result, uint8_t out[UPDATE_RESULT_LEN])
{
    put_le16(out, UPDATE_RESULT_WORD);
    out[2] = result.command;
    out[3] = result.node;
    memcpy(out + 4, result.uid, 7);
    out[11] = uint8_t(result.status);
    put_le16(out + 12, result.sequence);
    put_le24(out + 14, result.offset);
    put_le16(out + 17, result.length);
    out[19] = result.esc_status;
    out[UPDATE_RESULT_BODY_LEN] = result.series;
    return UPDATE_RESULT_LEN;
}

inline bool decode_update_result(const uint8_t *data, uint8_t len, UpdateResult &out)
{
    if (data == nullptr || (len != UPDATE_RESULT_LEN && len != UPDATE_RESULT_BODY_LEN) ||
        le16(data) != UPDATE_RESULT_WORD) {
        return false;
    }
    const uint8_t command = data[2];
    const bool provision = command == uint8_t(UpdateCommand::PROV_DISCOVER) ||
                           command == uint8_t(UpdateCommand::PROV_IDENTIFY) ||
                           command == uint8_t(UpdateCommand::PROV_ASSIGN);
    if (!provision &&
        (command < uint8_t(UpdateCommand::BEGIN) || command > uint8_t(TransferCommand::RUN))) {
        return false;
    }
    // A provisioning result may name no node (an unassigned announcer) and
    // DISCOVER carries no UID at all; an update result always names both.
    if (provision ? !prov_node_valid(data[3]) : !maint_node_valid(data[3])) {
        return false;
    }
    if (!provision && maint_uid_is_zero(data + 4)) {
        return false;
    }
    const uint8_t status = data[11];
    if (status > uint8_t(UpdateResultStatus::DISCOVERED)) {
        return false;
    }
    if (status == uint8_t(UpdateResultStatus::DISCOVERED) &&
        command != uint8_t(UpdateCommand::PROV_DISCOVER)) {
        return false;
    }
    out.owner = 0;
    out.command = command;
    out.node = data[3];
    memcpy(out.uid, data + 4, 7);
    out.status = UpdateResultStatus(status);
    out.sequence = le16(data + 12);
    out.offset = get_le24(data + 14);
    out.length = le16(data + 17);
    out.esc_status = data[19];
    out.series = len > UPDATE_RESULT_BODY_LEN ? data[UPDATE_RESULT_BODY_LEN] : 0;
    return true;
}

// Outbound reply destination for a result.  The channel is a GCS link index
// and the device is the SERIAL_CONTROL device from the request, so the reply
// can be delivered only to the link that asked.  The session binds the same
// context at admission; AP_ESCBase keeps this copy for delivery when it drains
// a result.
struct UpdateReply {
    UpdateResult result;
    uint8_t channel = 0;
    uint8_t device = 0;
};

constexpr uint8_t UPDATE_REPLY_QUEUE_SIZE = 16;

class UpdateReplyQueue {
public:
    void push(const UpdateReply &reply)
    {
        if (_count == UPDATE_REPLY_QUEUE_SIZE) {
            _head = uint8_t((_head + 1) % UPDATE_REPLY_QUEUE_SIZE);
            _count--;
            _dropped++;
        }
        _items[(_head + _count) % UPDATE_REPLY_QUEUE_SIZE] = reply;
        _count++;
    }

    bool peek(UpdateReply &reply) const
    {
        if (_count == 0) {
            return false;
        }
        reply = _items[_head];
        return true;
    }

    bool pop(UpdateReply &reply)
    {
        if (!peek(reply)) {
            return false;
        }
        _head = uint8_t((_head + 1) % UPDATE_REPLY_QUEUE_SIZE);
        _count--;
        return true;
    }

    bool empty() const { return _count == 0; }
    uint32_t dropped() const { return _dropped; }

private:
    UpdateReply _items[UPDATE_REPLY_QUEUE_SIZE] {};
    uint8_t _head = 0;
    uint8_t _count = 0;
    uint32_t _dropped = 0;
};

// A request has one reply window and is never re-sent automatically: an
// ERASE/DATA request may already have modified flash, so a lost ACK is an
// abort, not a replay.  The admission window bounds the whole lock/identity/
// entry sequence; the maintenance window bounds how long an owner may sit in
// maintenance mode without aborting.  ERASE and VERIFY are flash operations
// whose ESC-side duration is not measured yet, so they get an explicit larger
// but still bounded transfer deadline; expiry aborts and is never repaired by
// resending the request.
constexpr uint32_t UPDATE_REPLY_TIMEOUT_MS = 20;
constexpr uint32_t UPDATE_TRANSFER_TIMEOUT_MS = 5000;
// Bounded long-work window: erase progress and the whole-image verify both
// answer inside it, and a single lost answer does not end the session.
constexpr uint32_t UPDATE_LONG_WORK_TIMEOUT_MS = 20000;
constexpr uint32_t UPDATE_ADMISSION_TIMEOUT_MS = 3000;
constexpr uint32_t UPDATE_MAINTENANCE_TIMEOUT_MS = 30000;
constexpr uint32_t UPDATE_NORMAL_LINK_TIMEOUT_MS = 1000;
constexpr uint8_t UPDATE_ABORT_ATTEMPTS = 3;

// One outbound maintenance frame: the encoded bytes plus the request identity
// the reply matcher needs.  Shared by the update and provisioning sessions so
// the worker has exactly one transmit path.
struct MaintenanceFrame {
    uint8_t bytes[MAX_FRAME] {};
    uint8_t len = 0;
    uint8_t request = 0;
    uint8_t node = 0;
    uint8_t seq = 0;
};

class UpdateSession {
public:
    enum class State : uint8_t {
        IDLE,
        LOCKING,
        HELLO,
        ENTERING,
        MAINTENANCE,
        ERASING,
        RECEIVING,
        VERIFYING,
        VERIFIED,
        RUNNING,
        COMMITTED,
        ABORTING,
        ABORTED,
        // Reserved for a future all-node recovery implementation.  request_exit()
        // cannot enter these states until a safe fresh handshake exists for
        // every node that may have received LOCK.
        EXITING,
        WAIT_NORMAL_LINK,
        FAULT,
    };

    struct Admission {
        UpdateRequestContext source;
        uint8_t node = 0;
        uint8_t uid[7] {};
        uint16_t nonce = 0;
    };

    using OutFrame = MaintenanceFrame;

    // Admission is all-or-nothing.  The source must name one nonzero owner;
    // the gate accepts exactly one source until the explicit exit path
    // completes.
    // safety_switch_not_engaged is the AP_HAL state != SAFETY_DISARMED: the
    // enum names the engaged/safe switch position, not permission to update.
    bool begin(const Admission &admission, bool disarmed, bool safety_switch_not_engaged,
               bool emergency_stop, uint32_t now_ms);

    // Call periodically with the current safety state.  Any safety violation
    // aborts the session; every timeout is fail-closed.
    void tick(uint32_t now_ms, bool disarmed, bool safety_switch_not_engaged,
              bool emergency_stop);

    // Production transfer entry point, reached only through the version 2
    // SERIAL_CONTROL request.  The source must match the admitted owner, GCS
    // link and SERIAL_CONTROL device, and the request must name the admitted
    // node and UID.  The ERASE declaration is checked against the approved
    // image contract before the session advances.  Exactly one request may be
    // outstanding, and next_frame() is what actually puts it on the wire.  A
    // rejected request changes nothing.
    // reject_reason, when given, receives the code of the first precondition
    // that refused the request; the driver puts it in the reply's series byte.
    // Two requests are the same transfer when every field that reaches the wire
    // matches; chunk bytes are compared too, so a retry can never smuggle
    // different data under the same sequence number.
    static bool same_transfer(const TransferRequest &a, const TransferRequest &b)
    {
        if (a.command != b.command || a.node != b.node ||
            a.image_length != b.image_length || a.image_crc32 != b.image_crc32 ||
            a.image_origin != b.image_origin || a.image_abi != b.image_abi ||
            a.sequence != b.sequence || a.offset != b.offset ||
            a.chunk_len != b.chunk_len) {
            return false;
        }
        for (uint8_t index = 0; index < sizeof(a.uid); index++) {
            if (a.uid[index] != b.uid[index]) {
                return false;
            }
        }
        for (uint8_t index = 0; index < a.chunk_len; index++) {
            if (a.chunk[index] != b.chunk[index]) {
                return false;
            }
        }
        return true;
    }

    bool submit_transfer(const UpdateRequestContext &source,
                         const TransferRequest &request, uint32_t now_ms,
                         uint8_t *reject_reason = nullptr);

    // Fill the next request to transmit.  The caller must not call this for a
    // frame it cannot write; on a failed write it must call send_failed().
    bool next_frame(uint32_t now_ms, OutFrame &out);

    // Offer a decoded frame.  Only the contextual ACK for the outstanding
    // request can advance the gate; stale, foreign or malformed replies are
    // ignored by the protocol matchers.
    void consume(const Frame &frame, uint32_t now_ms);

    // Owner commands.  They must come from the admitted source and name the
    // same node and UID that were admitted.
    bool request_abort(const UpdateRequestContext &source, uint8_t node,
                       const uint8_t uid[7], uint32_t now_ms);
    // EXIT after ABORT is refused: the ESC clears its handshake on ABORT, and
    // EXIT requires a fresh LOCK/HELLO/ENTER handshake in session ACTIVE.  The
    // FC only knows the target UID, so it cannot prove recovery for the other
    // locked nodes; a correct attempt terminates in FAULT instead of sending
    // an unsafe MAINT_EXIT.
    bool request_exit(const UpdateRequestContext &source, uint8_t node,
                      const uint8_t uid[7], uint32_t now_ms);

    // Call after a normal CTRL frame has actually been written.  While waiting
    // for a fresh normal link after EXIT, a sequence newer than the one current
    // at EXIT completion releases the output block.  Sequence 0 is invalid.
    // The EXIT path is unreachable until all-node recovery is implemented.
    void note_normal_frame(uint32_t sequence);

    // The UART rejected an outstanding request.  This is a fault, not a retry:
    // a partial frame is never repaired by queueing more bytes.
    void send_failed(uint32_t now_ms);

    State state() const { return _state; }
    bool output_blocked() const { return _state != State::IDLE; }
    bool normal_output_allowed() const { return _state == State::IDLE; }
    // Drain one host-facing result event.  The queue is bounded; a slow
    // consumer loses the oldest event rather than growing without limit.
    bool pop_result(UpdateResult &result) { return _results.pop(result); }
    UpdateResultQueue &results() { return _results; }
    uint32_t dropped_results() const { return _results.dropped(); }

    // Nodes whose LOCK must be acknowledged before the session may continue.
    // The default is every node the bus can carry, which is the fail-closed
    // behaviour; a bench with a subset of nodes fitted asks for that subset.
    void set_lock_nodes(uint8_t mask)
    {
        mask = uint8_t(mask & 0x3Fu);
        _lock_nodes = mask == 0 ? uint8_t(0x3Fu) : mask;
    }
    // A session that failed closed latches FAULT, and begin() deliberately
    // refuses to reuse an aborted admission.  The driver calls this only for a
    // fresh BEGIN whose safety gates already hold, so recovery does not weaken
    // that rule: it clears the latch, and the retry must pass every check again.
    void clear_fault(uint32_t now_ms)
    {
        if (_state == State::FAULT) {
            _state = State::IDLE;
            return;
        }
        // A session that timed out waits for the node's ABORT/EXIT answer.  A
        // node that never answers (dead link, latched gate, powered down) would
        // otherwise hold the one session slot until the flight controller is
        // rebooted, which is exactly what happened on the bench.  After the
        // normal-link window with no activity the session is abandoned: outputs
        // stay inhibited because the caller re-asserts that on every BEGIN.
        // Only a session that failed closed may be abandoned.  An active
        // session -- a transfer that is simply slow between two chunks -- must
        // never be dropped: the one-second inactivity window is a fault
        // recovery rule, not a data-phase timeout, and applying it to a live
        // transfer threw the session back to IDLE in the middle of the image.
        const bool recoverable =
            _state == State::ABORTING || _state == State::ABORTED ||
            _state == State::EXITING || _state == State::WAIT_NORMAL_LINK;
        if (recoverable &&
            elapsed_ms(now_ms, _last_activity_ms, UPDATE_NORMAL_LINK_TIMEOUT_MS)) {
            _abort_pending = false;
            _begin_pending = false;
            _transfer_active = false;
            _outstanding = false;
            _matcher.reset();
            _locks.cancel();
            _state = State::IDLE;
        }
    }
    bool locks_complete() const
    {
        return (_locks.acked() & _lock_nodes) == _lock_nodes;
    }

    // Zero-valued CTRL frames are still needed while waiting for the fresh
    // post-exit link handshake; throttle/output permission remains blocked.
    // WAIT_NORMAL_LINK is unreachable until recovery is implemented.
    bool normal_frame_allowed() const
    {
        return _state == State::IDLE || _state == State::WAIT_NORMAL_LINK;
    }
    uint32_t owner() const { return _source.owner; }
    uint8_t target() const { return _target; }
    uint16_t token() const { return _token; }
    uint8_t locked_mask() const { return _locks.acked(); }
    bool request_outstanding() const { return _outstanding; }
    uint16_t image_length() const { return _image_length; }
    uint32_t image_crc32() const { return _image_crc32; }
    uint16_t next_sequence() const { return _next_sequence; }
    uint32_t next_offset() const { return _next_offset; }
    bool verified() const
    {
        return _state == State::VERIFIED || _state == State::RUNNING ||
               _state == State::COMMITTED;
    }
    bool committed() const { return _state == State::COMMITTED; }

private:
    static uint8_t node_bit(uint8_t node) { return uint8_t(1U << (node - 1)); }
    static bool elapsed_ms(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms)
    {
        return uint32_t(now_ms - since_ms) >= timeout_ms;
    }

    bool same_source(const UpdateRequestContext &source) const;
    bool same_target(uint8_t node, const uint8_t uid[7]) const;
    uint8_t next_exit_node() const;
    uint32_t reply_timeout_ms() const;
    void push_result(UpdateResultStatus status, uint8_t command, uint8_t node,
                     const uint8_t uid[7], uint16_t sequence, uint32_t offset,
                     uint16_t length, uint8_t esc_status = 0xFF, uint8_t series = 0);
    void push_active_result(UpdateResultStatus status, uint8_t esc_status = 0xFF,
                            uint8_t series = 0);
    void push_abort_result(UpdateResultStatus status, uint8_t esc_status = 0xFF,
                           uint8_t series = 0);
    void start_abort(uint32_t now_ms,
                     UpdateResultStatus status = UpdateResultStatus::ABORTED,
                     uint8_t esc_status = 0xFF, uint8_t series = 0);
    void fail_closed();
    bool arm_lock(uint8_t node, uint8_t seq);
    bool arm_identity(uint8_t request, uint8_t node, uint8_t seq);
    bool arm_tokenless(uint8_t request, uint8_t node, uint8_t seq);
    bool arm_token(uint8_t request, uint8_t node, uint8_t seq);
    bool arm_data(uint8_t node, uint8_t seq, uint16_t sequence);

    State _state = State::IDLE;
    UpdateRequestContext _source;
    uint8_t _target = 0;
    uint8_t _uid[7] {};
    uint16_t _nonce = 0;
    uint16_t _last_accepted_nonce = 0;
    uint16_t _token = 0;

    // request_seq is 8 bits and wraps.  The matcher accepts only the single
    // armed request, and consume() rejects frames outside the reply window,
    // but a frame delayed by an exact multiple of 256 requests with the same
    // type/token/series is indistinguishable on the wire.  There is no
    // generation field, so this model does not claim arbitrary-window replay
    // protection.
    uint8_t _seq = 0;
    bool _outstanding = false;
    uint8_t _outstanding_node = 0;
    uint32_t _sent_ms = 0;
    uint32_t _started_ms = 0;
    uint32_t _last_activity_ms = 0;
    bool _safety_ok = false;

    MaintLockBarrier _locks;
    uint8_t _lock_nodes = 0x3Fu;
    MaintReplyMatcher _matcher;

    TransferRequest _pending;
    /* The request currently on the wire.  The ESC bus has no retransmission of
     * its own and the node polls its UART while it programs a chunk, so a single
     * corrupted frame would otherwise stall the transfer until the window
     * expires.  Keeping the sent request lets an identical retry be re-sent
     * instead of refused, which changes no safety rule: it is the same command,
     * sequence, offset, length and token. */
    TransferRequest _outstanding_request;
    bool _transfer_pending = false;
    uint16_t _image_length = 0;
    uint32_t _image_crc32 = 0;
    uint16_t _next_sequence = 1;
    uint32_t _next_offset = 0;

    uint8_t _abort_attempts = 0;
    uint8_t _exit_mask = 0;
    uint8_t _exit_acked = 0;

    UpdateResultQueue _results;
    bool _begin_pending = false;
    bool _transfer_active = false;
    bool _abort_pending = false;

    uint32_t _normal_link = 0;
    uint32_t _exit_link = 0;
};

inline bool UpdateSession::same_source(const UpdateRequestContext &source) const
{
    return source.owner != 0 && source.matches(_source);
}

inline bool UpdateSession::same_target(uint8_t node, const uint8_t uid[7]) const
{
    return uid != nullptr && node == _target && memcmp(uid, _uid, sizeof(_uid)) == 0;
}

inline bool UpdateSession::begin(const Admission &admission, bool disarmed,
                                 bool safety_switch_not_engaged, bool emergency_stop,
                                 uint32_t now_ms)
{
    if (_state != State::IDLE || admission.source.owner == 0 ||
        !maint_node_valid(admission.node) || maint_uid_is_zero(admission.uid) ||
        admission.nonce == 0 || admission.nonce == _last_accepted_nonce ||
        !disarmed || !safety_switch_not_engaged || emergency_stop) {
        return false;
    }

    _source = admission.source;
    _target = admission.node;
    memcpy(_uid, admission.uid, sizeof(_uid));
    _nonce = admission.nonce;
    _token = 0;
    _seq = 0;
    _outstanding = false;
    _outstanding_node = 0;
    _pending = TransferRequest {};
    _transfer_pending = false;
    _image_length = 0;
    _image_crc32 = 0;
    _next_sequence = 1;
    _next_offset = 0;
    _started_ms = now_ms;
    _last_activity_ms = now_ms;
    _abort_attempts = 0;
    _exit_mask = 0;
    _exit_acked = 0;
    _begin_pending = true;
    _transfer_active = false;
    _abort_pending = false;
    _safety_ok = true;
    _locks.reset();
    _matcher.reset();
    _state = State::LOCKING;
    push_result(UpdateResultStatus::QUEUED, uint8_t(UpdateCommand::BEGIN),
                _target, _uid, 0, 0, 0);
    return true;
}

inline bool UpdateSession::submit_transfer(const UpdateRequestContext &source,
                                           const TransferRequest &request,
                                           uint32_t now_ms,
                                           uint8_t *reject_reason)
{
    // A refused request answers REJECTED with no other detail, which on the
    // bench is indistinguishable from "the node went away".  The reason code
    // travels in the reply's series byte: 1 source/target, 2 outstanding,
    // 3 transfer pending, 4 safety, 5 token, 6 state, 7 sequence, 8 offset,
    // 9 chunk length, 10 range, 11 fixed header fields, 12 zero sequence.
    if (!same_source(source) || !same_target(request.node, request.uid)) {
        if (reject_reason != nullptr) { *reject_reason = 1; }
        return false;
    }
    if (_outstanding && same_transfer(request, _outstanding_request)) {
        // A retry of the request that is still on the wire.  Nothing has been
        // acknowledged, the session has not advanced, and re-sending the exact
        // same frame is what a lossy bus needs; the matcher is reset so the
        // answer is correlated against this transmission.
        _outstanding = false;
        _pending = request;
        _transfer_pending = true;
        _matcher.reset();
        _last_activity_ms = now_ms;
        const uint16_t retry_length =
            request.command == TransferCommand::ERASE ? request.image_length :
            (request.command == TransferCommand::DATA ? request.chunk_len : 0);
        push_result(UpdateResultStatus::QUEUED, uint8_t(request.command),
                    request.node, request.uid, request.sequence, request.offset,
                    retry_length);
        return true;
    }
    if (_outstanding || _transfer_pending || !_safety_ok || _token == 0) {
        if (reject_reason != nullptr) {
            *reject_reason = _outstanding ? 2 : (_transfer_pending ? 3
                                 : (!_safety_ok ? 4 : 5));
        }
        return false;
    }

    switch (request.command) {
    case TransferCommand::ERASE:
        if (_state != State::MAINTENANCE ||
            request.image_length < UPDATE_MIN_IMAGE_LENGTH ||
            request.image_length > UPDATE_MAX_IMAGE_LENGTH ||
            request.image_origin != UPDATE_APP_ORIGIN ||
            request.image_abi != UPDATE_IMAGE_ABI ||
            request.sequence != 0 || request.offset != 0 || request.chunk_len != 0) {
            return false;
        }
        _state = State::ERASING;
        break;
    case TransferCommand::DATA:
        if (_state != State::RECEIVING) {
            // 20 + the state the session is actually in: knowing it left
            // RECEIVING is not the same as knowing where it went (ABORTING from
            // a safety blip, ABORTED after a timeout, COMMITTED after a RUN...).
            if (reject_reason != nullptr) {
                *reject_reason = uint8_t(20u + uint8_t(_state));
            }
            return false;
        }
        if (request.image_length != 0 || request.image_crc32 != 0 ||
            request.image_origin != 0 || request.image_abi != 0) {
            if (reject_reason != nullptr) { *reject_reason = 11; }
            return false;
        }
        if (request.sequence == 0 || request.sequence != _next_sequence) {
            if (reject_reason != nullptr) { *reject_reason = 7; }
            return false;
        }
        if (request.offset != _next_offset) {
            if (reject_reason != nullptr) { *reject_reason = 8; }
            return false;
        }
        if (request.chunk_len == 0 || request.chunk_len > UPDATE_MAX_CHUNK) {
            if (reject_reason != nullptr) { *reject_reason = 9; }
            return false;
        }
        if (request.offset + request.chunk_len > _image_length) {
            if (reject_reason != nullptr) { *reject_reason = 10; }
            return false;
        }
        break;
    case TransferCommand::VERIFY:
        if (_state != State::RECEIVING || _next_offset != _image_length ||
            request.image_length != 0 || request.image_crc32 != 0 ||
            request.image_origin != 0 || request.image_abi != 0 ||
            request.sequence != 0 || request.offset != 0 || request.chunk_len != 0) {
            return false;
        }
        _state = State::VERIFYING;
        break;
    case TransferCommand::RUN:
        if (_state != State::VERIFIED || request.image_length != 0 ||
            request.image_crc32 != 0 || request.image_origin != 0 ||
            request.image_abi != 0 || request.sequence != 0 ||
            request.offset != 0 || request.chunk_len != 0) {
            return false;
        }
        _state = State::RUNNING;
        break;
    default:
        return false;
    }

    _pending = request;
    _transfer_pending = true;
    _transfer_active = true;
    _last_activity_ms = now_ms;
    const uint16_t length =
        request.command == TransferCommand::ERASE ? request.image_length :
        (request.command == TransferCommand::DATA ? request.chunk_len : 0);
    push_result(UpdateResultStatus::QUEUED, uint8_t(request.command),
                request.node, request.uid, request.sequence, request.offset, length);
    return true;
}

inline void UpdateSession::start_abort(uint32_t now_ms, UpdateResultStatus status,
                                       uint8_t esc_status, uint8_t series)
{
    if (_state == State::IDLE || _state == State::FAULT || _state == State::ABORTING ||
        _state == State::ABORTED || _state == State::EXITING ||
        _state == State::WAIT_NORMAL_LINK) {
        return;
    }
    push_active_result(status, esc_status, series);
    _outstanding = false;
    _transfer_pending = false;
    _pending = TransferRequest {};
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
    push_active_result(UpdateResultStatus::ABORTED);
    push_abort_result(UpdateResultStatus::ABORTED);
    _state = State::FAULT;
    _outstanding = false;
    _transfer_pending = false;
    _pending = TransferRequest {};
    _matcher.reset();
    _locks.cancel();
    _begin_pending = false;
    _transfer_active = false;
    _abort_pending = false;
}

inline void UpdateSession::push_result(UpdateResultStatus status, uint8_t command,
                                       uint8_t node, const uint8_t uid[7],
                                       uint16_t sequence, uint32_t offset,
                                       uint16_t length, uint8_t esc_status, uint8_t series)
{
    UpdateResult result;
    result.owner = _source.owner;
    result.command = command;
    result.node = node;
    if (uid != nullptr) {
        memcpy(result.uid, uid, sizeof(result.uid));
    }
    result.status = status;
    result.sequence = sequence;
    result.offset = offset;
    result.length = length;
    result.esc_status = esc_status;
    result.series = series;
    _results.push(result);
}

inline void UpdateSession::push_active_result(UpdateResultStatus status, uint8_t esc_status,
                                              uint8_t series)
{
    if (_begin_pending) {
        push_result(status, uint8_t(UpdateCommand::BEGIN), _target, _uid,
                    0, 0, 0, esc_status, series);
        _begin_pending = false;
    }
    if (_transfer_active) {
        const uint16_t length =
            _pending.command == TransferCommand::ERASE ? _pending.image_length :
            (_pending.command == TransferCommand::DATA ? _pending.chunk_len : 0);
        push_result(status, uint8_t(_pending.command), _pending.node, _pending.uid,
                    _pending.sequence, _pending.offset, length, esc_status, series);
        _transfer_active = false;
    }
}

inline void UpdateSession::push_abort_result(UpdateResultStatus status, uint8_t esc_status,
                                             uint8_t series)
{
    if (!_abort_pending) {
        return;
    }
    push_result(status, uint8_t(UpdateCommand::ABORT), _target, _uid,
                0, 0, 0, esc_status, series);
    _abort_pending = false;
}

inline uint32_t UpdateSession::reply_timeout_ms() const
{
    switch (_state) {
    case State::ERASING:
        // One progress answer per erased page, but a single lost answer must
        // not end the session: erasing 81 pages is bounded work and the window
        // is the only recovery path the protocol has.
        return UPDATE_LONG_WORK_TIMEOUT_MS;
    // A DATA chunk makes the node program up to a chunk of flash bytes before it
    // answers, and one IAP command per byte costs far more than the 20 ms a
    // control-frame reply needs.  Timing out mid-chunk looked exactly like the
    // node dropping off the bus: no answer, no reset flag, and the next request
    // was served normally once the write finished.
    case State::RECEIVING:
        return UPDATE_TRANSFER_TIMEOUT_MS;
    case State::VERIFYING:
        // VERIFY reads the whole image, compares its CRC and commits the
        // manifest before it answers; that is bounded work but far longer than
        // a page erase, and the node answers progress only once.
        return UPDATE_LONG_WORK_TIMEOUT_MS;
    default:
        return UPDATE_REPLY_TIMEOUT_MS;
    }
}

inline void UpdateSession::tick(uint32_t now_ms, bool disarmed, bool safety_switch_not_engaged,
                                bool emergency_stop)
{
    _safety_ok = disarmed && safety_switch_not_engaged && !emergency_stop;

    if (_state == State::IDLE || _state == State::FAULT) {
        return;
    }
    if (!_safety_ok) {
        start_abort(now_ms, UpdateResultStatus::ABORTED);
        return;
    }

    switch (_state) {
    case State::ABORTING:
        if (_outstanding) {
            if (!elapsed_ms(now_ms, _sent_ms, UPDATE_REPLY_TIMEOUT_MS)) {
                return;
            }
            // The ABORT attempt was sent but never answered.  Count it and
            // start a new window for the next attempt; a caller that cannot
            // offer that attempt must not leave the session unbounded.
            _outstanding = false;
            _matcher.reset();
            _abort_attempts++;
            _last_activity_ms = now_ms;
        } else if (!elapsed_ms(now_ms, _last_activity_ms, UPDATE_REPLY_TIMEOUT_MS)) {
            return;
        } else {
            // No ABORT frame is on the wire.  This happens when the worker is
            // absent, the UART is unresolved or the transmitter stays busy;
            // count a bounded attempt instead of waiting forever.
            _abort_attempts++;
            _last_activity_ms = now_ms;
        }
        if (_abort_attempts >= UPDATE_ABORT_ATTEMPTS) {
            // ABORT is a cleanup command: once it has been attempted the
            // session stays stopped.  EXIT is still required to unlock.
            push_abort_result(UpdateResultStatus::TIMEOUT);
            _state = State::ABORTED;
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
    case State::ERASING:
    case State::RECEIVING:
    case State::VERIFYING:
    case State::VERIFIED:
    case State::RUNNING:
    case State::COMMITTED:
        if (_outstanding && elapsed_ms(now_ms, _sent_ms, reply_timeout_ms())) {
            // No automatic retry: a request that may already have modified
            // flash is never replayed.  ABORT is the only recovery, and it
            // keeps output blocked.
            start_abort(now_ms, UpdateResultStatus::TIMEOUT);
            return;
        }
        if (elapsed_ms(now_ms, _last_activity_ms, UPDATE_MAINTENANCE_TIMEOUT_MS)) {
            start_abort(now_ms, UpdateResultStatus::ABORTED);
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
        start_abort(now_ms, UpdateResultStatus::TIMEOUT);
        return;
    }
    if (_outstanding && elapsed_ms(now_ms, _sent_ms, UPDATE_REPLY_TIMEOUT_MS)) {
        _outstanding = false;
        _locks.cancel();
        _matcher.reset();
        start_abort(now_ms, UpdateResultStatus::TIMEOUT);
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

inline bool UpdateSession::arm_token(uint8_t request, uint8_t node, uint8_t seq)
{
    _matcher.expect(request, node, seq, _token);
    if (!_matcher.pending()) {
        fail_closed();
        return false;
    }
    return true;
}

inline bool UpdateSession::arm_data(uint8_t node, uint8_t seq, uint16_t sequence)
{
    _matcher.expect_data(node, seq, _token, sequence);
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
    if (_transfer_pending && !_safety_ok) {
        start_abort(now_ms);
        return false;
    }

    if (_state == State::LOCKING && locks_complete()) {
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
            if ((_lock_nodes & node_bit(node)) == 0) {
                // Not part of this session's lock set (bench bring-up with a
                // subset of nodes fitted); nothing to wait for.
                continue;
            }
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
    case State::ERASING:
        if (!_transfer_pending || _pending.command != TransferCommand::ERASE) {
            return false;
        }
        node = _target;
        if (!arm_token(MAINT_ERASE, node, seq)) {
            return false;
        }
        out.len = encode_maint_erase(seq, node, _token, _pending.image_length,
                                     _pending.image_crc32, _pending.image_origin,
                                     _pending.image_abi, out.bytes);
        request = MAINT_ERASE;
        break;
    case State::RECEIVING:
        if (!_transfer_pending || _pending.command != TransferCommand::DATA) {
            return false;
        }
        node = _target;
        if (!arm_data(node, seq, _pending.sequence)) {
            return false;
        }
        out.len = encode_maint_data(seq, node, _token, _pending.sequence,
                                    _pending.offset, _pending.chunk,
                                    _pending.chunk_len, out.bytes);
        request = MAINT_DATA;
        break;
    case State::VERIFYING:
        if (!_transfer_pending || _pending.command != TransferCommand::VERIFY) {
            return false;
        }
        node = _target;
        if (!arm_token(MAINT_VERIFY, node, seq)) {
            return false;
        }
        out.len = encode_maint_token(MAINT_VERIFY, seq, node, _token, out.bytes);
        request = MAINT_VERIFY;
        break;
    case State::RUNNING:
        if (!_transfer_pending || _pending.command != TransferCommand::RUN) {
            return false;
        }
        node = _target;
        if (!arm_token(MAINT_RUN, node, seq)) {
            return false;
        }
        out.len = encode_maint_token(MAINT_RUN, seq, node, _token, out.bytes);
        request = MAINT_RUN;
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
    _outstanding_request = _pending;
    _outstanding = true;
    _outstanding_node = node;
    _sent_ms = now_ms;
    _last_activity_ms = now_ms;
    _transfer_pending = false;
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
    // A frame that arrives after the bounded reply window is not an answer to
    // the outstanding request.  tick() aborts the session; accepting a late
    // ACK here would turn a lost reply into a false success.
    if (elapsed_ms(now_ms, _sent_ms, reply_timeout_ms())) {
        return;
    }

    if (_state == State::LOCKING) {
        const MaintReply reply = _locks.consume(frame);
        if (reply == MaintReply::IGNORED) {
            return;
        }
        if (reply == MaintReply::COMPLETED) {
            _outstanding = false;
            if (locks_complete()) {
                _state = State::HELLO;
            }
            return;
        }
        if (reply == MaintReply::FAILED) {
            start_abort(now_ms, UpdateResultStatus::FAILED, _locks.ack().status);
        }
        return;
    }

    if (_state != State::HELLO && _state != State::ENTERING &&
        _state != State::ABORTING && _state != State::EXITING &&
        _state != State::ERASING && _state != State::RECEIVING &&
        _state != State::VERIFYING && _state != State::RUNNING) {
        return;
    }

    const MaintReply reply = _matcher.consume(frame);
    if (reply == MaintReply::IGNORED) {
        return;
    }
    if (reply == MaintReply::PROGRESS) {
        // CRC_MATCHED / ACCEPTED for VERIFY is progress only.  The same
        // request stays outstanding until the terminal VERIFIED reply.
        _last_activity_ms = now_ms;
        return;
    }
    _outstanding = false;

    if (_state == State::ABORTING) {
        // ABORT is cleanup; a matching error reply still means the command
        // reached the node, and EXIT remains mandatory before normal output.
        push_abort_result(UpdateResultStatus::COMPLETED, _matcher.ack().status,
                          _matcher.ack().series);
        _state = State::ABORTED;
        return;
    }

    if (reply == MaintReply::FAILED) {
        if (_state == State::EXITING) {
            fail_closed();
        } else {
            start_abort(now_ms, UpdateResultStatus::FAILED, _matcher.ack().status,
                        _matcher.ack().series);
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
        push_active_result(UpdateResultStatus::COMPLETED, _matcher.ack().status,
                           _matcher.ack().series);
        return;
    }
    if (_state == State::EXITING) {
        _exit_acked = uint8_t(_exit_acked | node_bit(_outstanding_node));
        if ((_exit_acked & _exit_mask) == _exit_mask) {
            _state = State::WAIT_NORMAL_LINK;
            _exit_link = _normal_link;
            _last_activity_ms = now_ms;
        }
        return;
    }

    // A completed transfer ACK advances only the state it answers.  The ACK
    // itself is the durable boundary: ERASE/DATA ACCEPTED is defined as
    // "erase/write completed and readable back", and VERIFY/RUN complete only
    // on VERIFIED/COMMITTED.
    switch (_state) {
    case State::ERASING:
        if (_pending.command != TransferCommand::ERASE) {
            fail_closed();
            return;
        }
        _image_length = _pending.image_length;
        _image_crc32 = _pending.image_crc32;
        _next_sequence = 1;
        _next_offset = 0;
        _state = State::RECEIVING;
        break;
    case State::RECEIVING:
        if (_pending.command != TransferCommand::DATA) {
            fail_closed();
            return;
        }
        _next_sequence = uint16_t(_pending.sequence + 1);
        _next_offset = _pending.offset + _pending.chunk_len;
        break;
    case State::VERIFYING:
        if (_pending.command != TransferCommand::VERIFY) {
            fail_closed();
            return;
        }
        _state = State::VERIFIED;
        break;
    case State::RUNNING:
        if (_pending.command != TransferCommand::RUN) {
            fail_closed();
            return;
        }
        _state = State::COMMITTED;
        break;
    default:
        fail_closed();
        return;
    }
    push_active_result(UpdateResultStatus::COMPLETED, _matcher.ack().status,
                       _matcher.ack().series);
    _pending = TransferRequest {};
    _transfer_pending = false;
    _last_activity_ms = now_ms;
}

inline bool UpdateSession::request_abort(const UpdateRequestContext &source,
                                         uint8_t node, const uint8_t uid[7],
                                         uint32_t now_ms)
{
    if (!same_source(source) || !same_target(node, uid)) {
        return false;
    }
    if (_state == State::IDLE || _state == State::FAULT) {
        return false;
    }
    if (_state == State::ABORTING || _state == State::ABORTED ||
        _state == State::EXITING || _state == State::WAIT_NORMAL_LINK) {
        return true;
    }
    start_abort(now_ms, UpdateResultStatus::ABORTED);
    if (_state == State::ABORTING) {
        _abort_pending = true;
        push_result(UpdateResultStatus::QUEUED, uint8_t(UpdateCommand::ABORT),
                    _target, _uid, 0, 0, 0);
    }
    return _state == State::ABORTING;
}

inline bool UpdateSession::request_exit(const UpdateRequestContext &source,
                                        uint8_t node, const uint8_t uid[7],
                                        uint32_t /*now_ms*/)
{
    if (!same_source(source) || !same_target(node, uid)) {
        return false;
    }
    if (_state != State::ABORTED) {
        return false;
    }

    // ABORT does not unlock a node.  The ESC adapter clears the handshake on
    // ABORT, and EXIT is accepted only in LOCKED with a fresh LOCK/HELLO/ENTER
    // handshake and a session that never started an erase.  The FC only holds
    // the target UID, so it cannot fresh-handshake the five non-target nodes
    // that also received LOCK.  Sending EXIT here would leave them locked (or
    // be rejected) while claiming a recovery that cannot be proven.  Stay
    // permanently blocked instead; recovery needs an all-node UID registry and
    // a per-node LOCK/HELLO/ENTER/EXIT sequence, or a wire-level unlock
    // decision that does not relax the ESC gate.
    fail_closed();
    return false;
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
    _source = UpdateRequestContext {};
    _outstanding = false;
    _transfer_pending = false;
    _pending = TransferRequest {};
    _matcher.reset();
    _locks.reset();
    _token = 0;
    _begin_pending = false;
    _transfer_active = false;
    _abort_pending = false;
}

inline void UpdateSession::send_failed(uint32_t now_ms)
{
    if (!_outstanding) {
        return;
    }
    _outstanding = false;

    if (_state == State::LOCKING) {
        _locks.cancel();
        start_abort(now_ms, UpdateResultStatus::FAILED);
        return;
    }

    _matcher.reset();
    if (_state == State::EXITING) {
        fail_closed();
    } else if (_state == State::ABORTING) {
        _abort_attempts++;
        // Give the next cleanup attempt its own bounded window; the failed
        // write has already consumed this one.
        _last_activity_ms = now_ms;
        if (_abort_attempts >= UPDATE_ABORT_ATTEMPTS) {
            push_abort_result(UpdateResultStatus::FAILED);
            _state = State::ABORTED;
        }
    } else {
        start_abort(now_ms, UpdateResultStatus::FAILED);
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

// --------------------------------------------------------------------------
// Provisioning passthrough (docs/ESC_BUS_PROTOCOL.md §6.5).
//
// Three broadcast requests, one bounded round each.  The FC relays the request
// and reports what answered; it never mints an address and never keeps a
// discovered UID beyond the round.  A round holds the outputs at zero and
// pauses the 1 kHz CTRL cadence, because a node in provisioning mode is told
// to ignore CTRL, so a running throttle stream is addressed to nobody.
// --------------------------------------------------------------------------

constexpr uint32_t PROV_DISCOVER_MAX_WINDOW_MS = 500;
constexpr uint32_t PROV_DISCOVER_SLACK_MS = 40;
// One provisioning request is sent this many times, PROV_REPEAT_MS apart.
constexpr uint8_t PROV_REPEAT_COUNT = 3;
constexpr uint32_t PROV_REPEAT_MS = 5;
constexpr uint32_t PROV_IDENTIFY_TIMEOUT_MS = 80;
constexpr uint32_t PROV_ASSIGN_TIMEOUT_MS = 250;
// One announce per node: the bus carries at most NODE_COUNT nodes, so a
// further distinct UID is a wiring or configuration fault and is dropped
// rather than growing the deduplication table without bound.
constexpr uint8_t PROV_DISCOVERY_MAX_UID = NODE_COUNT;

class ProvisioningSession {
public:
    using OutFrame = MaintenanceFrame;

    enum class State : uint8_t {
        IDLE,
        DISCOVERING,   // PROV_DISCOVER sent, listening for PROV_ANNOUNCE
        WAITING_ACK,   // PROV_IDENTIFY/PROV_ASSIGN sent, waiting for PROV_ACK
    };

    // Admission is all-or-nothing.  update_session_idle is the caller's
    // mutual-exclusion sample: an admitted update owns the UART, the outputs
    // and the GCS reply context, so a round cannot start beside it.
    bool begin(const UpdateRequestContext &source, const ProvisionRequest &request,
               bool disarmed, bool safety_switch_not_engaged, bool emergency_stop,
               bool update_session_idle, uint32_t now_ms);

    // Call periodically with the live safety state.  Any violation ends the
    // round as ABORTED; the listen window is bounded even when the frame never
    // reached the UART.
    void tick(uint32_t now_ms, bool disarmed, bool safety_switch_not_engaged,
              bool emergency_stop);

    // Fill the round's single request.  The caller must not call this for a
    // frame it cannot write; on a failed write it must call send_failed().
    bool next_frame(uint32_t now_ms, OutFrame &out);

    // Offer a decoded frame.  During discovery a duplicate UID is not a second
    // node; while waiting it must be the ACK for the one request sent.
    void consume(const Frame &frame, uint32_t now_ms);

    // The UART rejected the request write.  That is a failure, not a retry.
    void send_failed();

    State state() const { return _state; }
    bool active() const { return _state != State::IDLE; }
    uint8_t command() const { return uint8_t(_command); }
    uint32_t owner() const { return _source.owner; }
    uint32_t window_ms() const { return _window_ms; }
    uint8_t discovered() const { return _discovered; }
    bool pop_result(UpdateResult &result) { return _results.pop(result); }
    UpdateResultQueue &results() { return _results; }
    uint32_t dropped_results() const { return _results.dropped(); }

private:
    static bool elapsed_ms(uint32_t now_ms, uint32_t since_ms, uint32_t timeout_ms)
    {
        return uint32_t(now_ms - since_ms) >= timeout_ms;
    }
    static uint32_t discover_window_ms(uint8_t slot_count, uint8_t slot_ms)
    {
        const uint32_t window = uint32_t(slot_count) * uint32_t(slot_ms) + PROV_DISCOVER_SLACK_MS;
        return window < PROV_DISCOVER_MAX_WINDOW_MS ? window : PROV_DISCOVER_MAX_WINDOW_MS;
    }
    bool uid_seen(const uint8_t uid[7]) const;
    void push_result(UpdateResultStatus status, uint8_t node, const uint8_t uid[7],
                     uint16_t sequence, uint8_t esc_status);
    void finish(UpdateResultStatus status, uint8_t node, uint8_t esc_status);

    State _state = State::IDLE;
    UpdateRequestContext _source;
    UpdateCommand _command = UpdateCommand::PROV_DISCOVER;
    uint8_t _uid[7] {};
    uint16_t _seed = 0;
    uint16_t _length = 0;
    uint8_t _slot_count = 0;
    uint8_t _slot_ms = 0;
    uint8_t _duration_100ms = 0;
    uint8_t _new_node = 0;
    uint8_t _seq = 0;
    bool _sent = false;
    uint8_t _repeats_left = 0;
    uint32_t _repeat_ms = 0;
    uint32_t _since_ms = 0;
    uint32_t _window_ms = 0;
    uint8_t _discovered = 0;
    uint8_t _seen[PROV_DISCOVERY_MAX_UID][7] {};
    UpdateResultQueue _results;
};

inline bool ProvisioningSession::uid_seen(const uint8_t uid[7]) const
{
    for (uint8_t i = 0; i < _discovered; i++) {
        if (memcmp(_seen[i], uid, 7) == 0) {
            return true;
        }
    }
    return false;
}

inline void ProvisioningSession::push_result(UpdateResultStatus status, uint8_t node,
                                             const uint8_t uid[7], uint16_t sequence,
                                             uint8_t esc_status)
{
    UpdateResult result;
    result.owner = _source.owner;
    result.command = uint8_t(_command);
    result.node = node;
    memcpy(result.uid, uid, sizeof(result.uid));
    result.status = status;
    result.sequence = sequence;
    result.offset = 0;
    result.length = _length;
    result.esc_status = esc_status;
    _results.push(result);
}

inline void ProvisioningSession::finish(UpdateResultStatus status, uint8_t node,
                                        uint8_t esc_status)
{
    push_result(status, node, _uid, 0, esc_status);
    _state = State::IDLE;
    _sent = false;
}

inline bool ProvisioningSession::begin(const UpdateRequestContext &source,
                                       const ProvisionRequest &request,
                                       bool disarmed, bool safety_switch_not_engaged,
                                       bool emergency_stop, bool update_session_idle,
                                       uint32_t now_ms)
{
    // Self-heal: a round whose window expired long ago can only mean the
    // worker never ran its tick (a starved thread, a reset of millis, a lost
    // reply).  Clear it rather than refusing every later request until reboot.
    if (_state != State::IDLE
        && elapsed_ms(now_ms, _since_ms,
                      _window_ms + PROV_DISCOVER_MAX_WINDOW_MS)) {
        _state = State::IDLE;
    }
    if (_state != State::IDLE || source.owner == 0 || !update_session_idle ||
        !disarmed || !safety_switch_not_engaged || emergency_stop ||
        !provision_request_valid(request)) {
        return false;
    }

    _source = source;
    _command = request.command;
    memset(_uid, 0, sizeof(_uid));
    _seed = request.seed;
    _slot_count = request.slot_count;
    _slot_ms = request.slot_ms;
    _duration_100ms = request.duration_100ms;
    _new_node = request.node;
    _discovered = 0;
    _sent = false;
    _repeats_left = PROV_REPEAT_COUNT;
    _repeat_ms = now_ms;
    _since_ms = now_ms;
    _seq = uint8_t(_seq + 1);

    switch (request.command) {
    case UpdateCommand::PROV_DISCOVER:
        // No target UID: the frame asks every node to announce itself.
        _length = request.seed;
        _window_ms = discover_window_ms(request.slot_count, request.slot_ms);
        _state = State::DISCOVERING;
        break;
    case UpdateCommand::PROV_IDENTIFY:
        memcpy(_uid, request.uid, sizeof(_uid));
        _length = request.duration_100ms;
        _window_ms = PROV_IDENTIFY_TIMEOUT_MS;
        _state = State::WAITING_ACK;
        break;
    case UpdateCommand::PROV_ASSIGN:
        memcpy(_uid, request.uid, sizeof(_uid));
        _length = request.node;
        _window_ms = PROV_ASSIGN_TIMEOUT_MS;
        _state = State::WAITING_ACK;
        break;
    default:
        return false;
    }

    push_result(UpdateResultStatus::QUEUED, 0, _uid, 0, 0xFF);
    return true;
}

inline void ProvisioningSession::tick(uint32_t now_ms, bool disarmed,
                                      bool safety_switch_not_engaged,
                                      bool emergency_stop)
{
    if (_state == State::IDLE) {
        return;
    }
    if (!disarmed || !safety_switch_not_engaged || emergency_stop) {
        // The outputs may have been driven again; whatever a node is about to
        // announce must not be reported as a clean round.
        finish(UpdateResultStatus::ABORTED, 0, 0xFF);
        return;
    }
    if (!elapsed_ms(now_ms, _since_ms, _window_ms)) {
        return;
    }
    finish(_state == State::DISCOVERING ? UpdateResultStatus::COMPLETED
                                        : UpdateResultStatus::TIMEOUT,
           0, 0xFF);
}

inline bool ProvisioningSession::next_frame(uint32_t now_ms, OutFrame &out)
{
    if (_state == State::IDLE) {
        return false;
    }
    // A provisioning request is a broadcast with an idempotent meaning, so the
    // same bytes are repeated a few times inside the round: single frames were
    // observed to be lost between the flight controller and the node, and a
    // lost request is indistinguishable from a silent node.  Update-session
    // requests are never repeated this way.
    if (_sent) {
        if (_repeats_left == 0 || uint32_t(now_ms - _repeat_ms) < PROV_REPEAT_MS) {
            return false;
        }
    }

    out = OutFrame {};
    uint8_t len = 0;
    switch (_command) {
    case UpdateCommand::PROV_DISCOVER:
        len = encode_prov_discover(_seq, _seed, _slot_count, _slot_ms, out.bytes);
        break;
    case UpdateCommand::PROV_IDENTIFY:
        len = encode_prov_identify(_seq, _uid, _duration_100ms, out.bytes);
        break;
    case UpdateCommand::PROV_ASSIGN:
        len = encode_prov_assign(_seq, _uid, _new_node, out.bytes);
        break;
    default:
        break;
    }
    if (len == 0) {
        // A request that cannot be encoded can never be answered; report it
        // rather than leaving the round open.
        finish(UpdateResultStatus::FAILED, 0, 0xFF);
        return false;
    }

    _sent = true;
    _repeat_ms = now_ms;
    if (_repeats_left != 0) {
        _repeats_left--;
    }
    // The listen window starts when the request is actually on the wire.
    _since_ms = now_ms;
    out.len = len;
    out.request = provision_wire_type(_command);
    out.node = 0;
    out.seq = _seq;
    return true;
}

inline void ProvisioningSession::consume(const Frame &frame, uint32_t now_ms)
{
    if (_state == State::DISCOVERING) {
        if (frame.type != PROV_ANNOUNCE || elapsed_ms(now_ms, _since_ms, _window_ms)) {
            return;
        }
        ProvAnnounce announce;
        if (!decode_prov_announce(frame, announce) || uid_seen(announce.uid)) {
            return;
        }
        if (_discovered == PROV_DISCOVERY_MAX_UID) {
            return;
        }
        memcpy(_seen[_discovered], announce.uid, 7);
        _discovered++;
        // sequence carries the mode, node the address the node reports (0 while
        // it is still unassigned), length echoes the round's seed.
        push_result(UpdateResultStatus::DISCOVERED, announce.current_node, announce.uid,
                    announce.mode, 0xFF);
        return;
    }

    if (_state != State::WAITING_ACK || frame.type != PROV_ACK) {
        return;
    }
    if (elapsed_ms(now_ms, _since_ms, _window_ms)) {
        // tick() turns a silent round into TIMEOUT; a late ACK is not its answer.
        return;
    }

    ProvAck ack;
    if (!decode_prov_ack(frame, ack)) {
        return;
    }
    if (ack.request != provision_wire_type(_command) || ack.request_seq != _seq ||
        memcmp(ack.uid, _uid, sizeof(_uid)) != 0) {
        return;   // stale, duplicate or another UID's reply
    }

    if (ack.status != PROV_OK) {
        finish(UpdateResultStatus::FAILED, 0, ack.status);
        return;
    }
    if (_command == UpdateCommand::PROV_IDENTIFY) {
        // IDENTIFY names no new address: report the answering node when it has
        // one, and 0 when the node is still unassigned.
        const uint8_t node = frame.src <= NODE_COUNT ? frame.src : 0;
        finish(UpdateResultStatus::COMPLETED, node, ack.status);
        return;
    }
    finish(UpdateResultStatus::COMPLETED, ack.assigned_node, ack.status);
}

inline void ProvisioningSession::send_failed()
{
    if (_state == State::IDLE) {
        return;
    }
    finish(UpdateResultStatus::FAILED, 0, 0xFF);
}

// The two maintenance sessions are mutually exclusive: both drive the same ESC
// Bus UART, both hold the outputs at zero and both own the GCS reply context.
// Both ADMISSION paths ask this before touching either session.
inline bool update_admission_allowed(const UpdateSession &session,
                                     const ProvisioningSession &provisioning)
{
    return session.state() == UpdateSession::State::IDLE && !provisioning.active();
}

} // namespace ESCBus
