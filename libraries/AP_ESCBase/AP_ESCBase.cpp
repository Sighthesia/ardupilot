/*
 * Output mapping and ESC telemetry integration follow ArduPilot's AM32Kiss
 * and FETtecOneWire drivers: https://github.com/ArduPilot/ardupilot
 */
#include "AP_ESCBase.h"

#if AP_ESCBASE_ENABLED
#include <AP_SerialManager/AP_SerialManager.h>
#include <SRV_Channel/SRV_Channel.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;

const AP_Param::GroupInfo AP_ESCBase::var_info[] = {
    // @Param: POLL
    // @DisplayName: ESC Bus telemetry polling
    // @Description: Enable only after verifying peer UART timing and removing the R30 TX/RX bridge. The existing AI8051U peer cannot meet the standard reply window. Control output remains enabled with polling disabled.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("POLL", 1, AP_ESCBase, _poll, 0),

    // @Param: POLES
    // @DisplayName: ESC Bus motor poles
    // @Description: Number of magnetic motor poles, shared by all six nodes. Zero disables RPM publication. Must be even. Set while disarmed.
    // @Range: 0 100
    // @User: Advanced
    AP_GROUPINFO("POLES", 2, AP_ESCBase, _poles, 0),

    // @Param: CAPS
    // @DisplayName: ESC Bus sensor capabilities
    // @Description: Explicitly verified sensor capabilities shared by all nodes. No fields are assumed present without configuration because the existing peer does not provide NODE_INFO. Set while disarmed.
    // @Bitmask: 4:Current,5:Voltage,6:Temperature
    // @User: Advanced
    AP_GROUPINFO("CAPS", 3, AP_ESCBase, _caps, 0),

    // @Param: LOCKS
    // @DisplayName: ESC Bus update lock set
    // @Description: Nodes whose LOCK must be acknowledged before a firmware update session may continue. The default requires all six, which is the production behaviour. Reduce it only for a bench with a subset of nodes fitted: a session admits no other node, and a node that is fitted but not in this set is never locked or written.
    // @Bitmask: 0:Node1,1:Node2,2:Node3,3:Node4,4:Node5,5:Node6
    // @Range: 1 63
    // @User: Advanced
    AP_GROUPINFO("LOCKS", 4, AP_ESCBase, _lock_nodes, 0x3F),
    AP_GROUPEND
};

AP_ESCBase::AP_ESCBase()
{
    AP_Param::setup_object_defaults(this, var_info);
}

uint16_t AP_ESCBase::next_nonce()
{
    // The node keeps the last accepted nonce for replay protection, so a
    // counter that restarts at 1 after a flight-controller reboot always
    // collides with the previous session and the node refuses LOCK with
    // ESCBUS_MAINT_ERR_NONCE (0x14).  Seed the sequence from the boot clock,
    // which differs by orders of magnitude between boots, and keep it strictly
    // increasing within one boot.
    if (_nonce == 0) {
        const uint32_t now = AP_HAL::micros();
        _nonce = uint16_t((now ^ (now >> 16)) * 2654435761u);
        if (_nonce == 0) {
            _nonce = 1;
        }
    }
    _nonce++;
    if (_nonce == 0) {
        _nonce++;
    }
    return _nonce;
}

bool AP_ESCBase::safety_switch_not_engaged() const
{
    // AP_HAL names the switch from the output's point of view: SAFETY_DISARMED
    // is the engaged/safe position.  This matches AP_Arming's
    // is_armed_and_safety_off(), and SAFETY_NONE is accepted for boards without
    // a switch.  Maintenance admission follows the same policy as output.
    return hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED;
}

static ESCBus::UpdateResult rejected_session_result(const ESCBus::UpdateRequest &request,
                                                     uint32_t owner)
{
    ESCBus::UpdateResult result;
    result.owner = owner;
    result.command = uint8_t(request.command);
    result.node = request.node;
    memcpy(result.uid, request.uid, sizeof(result.uid));
    result.status = ESCBus::UpdateResultStatus::REJECTED;
    return result;
}

// The GCS thread must never block on the ESC-bus lock.  A stalled ESC-bus write
// holds it for a whole frame period and, with a blocking take, that stops every
// MAVLink transmission on the console link - heartbeats included - which is
// indistinguishable from a hung flight controller.  Busy is answered as a
// refusal and retried by the operator; it never stalls the vehicle.
class ESCBaseTryLock {
public:
    explicit ESCBaseTryLock(HAL_Semaphore *sem) : _sem(sem), _ok(sem != nullptr && sem->take(0)) {}
    ~ESCBaseTryLock() { if (_ok) { _sem->give(); } }
    ESCBaseTryLock(const ESCBaseTryLock &) = delete;
    ESCBaseTryLock &operator=(const ESCBaseTryLock &) = delete;
    bool ok() const { return _ok; }
private:
    HAL_Semaphore *_sem;
    bool _ok;
};

static ESCBus::UpdateResult rejected_transfer_result(const ESCBus::TransferRequest &request,
                                                      uint32_t owner)
{
    ESCBus::UpdateResult result;
    result.owner = owner;
    result.command = uint8_t(request.command);
    result.node = request.node;
    memcpy(result.uid, request.uid, sizeof(result.uid));
    result.status = ESCBus::UpdateResultStatus::REJECTED;
    result.sequence = request.sequence;
    result.offset = request.offset;
    result.length =
        request.command == ESCBus::TransferCommand::ERASE ? request.image_length :
        (request.command == ESCBus::TransferCommand::DATA ? request.chunk_len : 0);
    return result;
}

static ESCBus::UpdateResult rejected_provision_result(const ESCBus::ProvisionRequest &request,
                                                       uint32_t owner)
{
    ESCBus::UpdateResult result;
    result.owner = owner;
    result.command = uint8_t(request.command);
    result.node = 0;
    memcpy(result.uid, request.uid, sizeof(result.uid));
    result.status = ESCBus::UpdateResultStatus::REJECTED;
    result.length =
        request.command == ESCBus::UpdateCommand::PROV_DISCOVER ? request.seed :
        (request.command == ESCBus::UpdateCommand::PROV_IDENTIFY ? request.duration_100ms :
         request.node);
    return result;
}

bool AP_ESCBase::request_update_session(const ESCBus::UpdateRequest &request,
                                        const ESCBus::UpdateRequestContext &context)
{
    if (context.owner == 0) {
        return false;
    }

    const uint32_t now_ms = AP_HAL::millis();
    ESCBaseTryLock lock(_sem);
    if (!lock.ok()) {
        return false;
    }

    bool accepted = false;
    switch (request.command) {
    case ESCBus::UpdateCommand::BEGIN: {
        ESCBus::UpdateSession::Admission admission;
        admission.source = context;
        admission.node = request.node;
        memcpy(admission.uid, request.uid, sizeof(admission.uid));
        admission.nonce = next_nonce();
        const bool disarmed = !hal.util->get_soft_armed();
        const bool safety_switch_not_engaged = this->safety_switch_not_engaged();
        const bool emergency_stop = SRV_Channels::get_emergency_stop();
        // A provisioning round owns the same UART and the same output
        // inhibition, so an update session may not be admitted beside it.
        _session.set_lock_nodes(uint8_t(_lock_nodes));
        if (disarmed && safety_switch_not_engaged && !emergency_stop) {
            // A previous session that failed closed latches FAULT, which would
            // otherwise refuse every later BEGIN until the flight controller is
            // rebooted.  Clearing it here is safe: this path re-checks the same
            // gates and begin() re-inhibits every output.
            _session.clear_fault(now_ms);
        }
        accepted = ESCBus::update_admission_allowed(_session, _provisioning) &&
                   _session.begin(admission, disarmed, safety_switch_not_engaged,
                                  emergency_stop, now_ms);
        if (!accepted) {
            // Temporary bring-up diagnostics: one line naming the condition that
            // refused the session, so a bench failure is not silent.
            GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                          "ESCB begin no: adm=%u sess=%u prov=%u dis=%u sw=%u es=%u own=%lu nonce=%u",
                          unsigned(ESCBus::update_admission_allowed(_session, _provisioning)),
                          unsigned(_session.state() != ESCBus::UpdateSession::State::IDLE),
                          unsigned(_provisioning.active()), unsigned(disarmed),
                          unsigned(safety_switch_not_engaged), unsigned(emergency_stop),
                          (unsigned long)context.owner, unsigned(admission.nonce));
        }
        if (accepted) {
            _reply_context = context;
            // Admission is an output inhibition even before the first
            // maintenance frame leaves the UART.
            _snapshot.permitted = false;
            memset(_snapshot.slots, 0, sizeof(_snapshot.slots));
            _suppress_push = true;
        }
        break;
    }
    case ESCBus::UpdateCommand::ABORT:
        accepted = _session.request_abort(context, request.node, request.uid, now_ms);
        break;
    case ESCBus::UpdateCommand::EXIT:
        // Version 2 refuses EXIT until an all-node recovery sequence is
        // proven.  The parser already withholds it; keep the API fail-closed
        // without disturbing a live session if a caller constructs it.
        accepted = false;
        break;
    default:
        // Provisioning commands never take the session path; they are admitted
        // by request_provisioning().
        accepted = false;
        break;
    }

    if (!accepted) {
        queue_reply(rejected_session_result(request, context.owner), context);
    }
    return accepted;
}

bool AP_ESCBase::request_transfer(const ESCBus::TransferRequest &request,
                                  const ESCBus::UpdateRequestContext &context)
{
    if (context.owner == 0) {
        return false;
    }

    const uint32_t now_ms = AP_HAL::millis();
    ESCBaseTryLock lock(_sem);
    if (!lock.ok()) {
        return false;
    }
    // submit_transfer() sees only the last tick().  Refresh the live safety
    // gate here so a request that may write flash is never admitted on a stale
    // disarmed sample; an unsafe sample aborts the session instead.
    _session.tick(now_ms, !hal.util->get_soft_armed(),
                  safety_switch_not_engaged(),
                  SRV_Channels::get_emergency_stop());
    // A transfer refused or timed out earlier latches the session, and every
    // later ERASE then comes back REJECTED until the flight controller is
    // rebooted.  clear_fault() only abandons a session that has been silent for
    // the normal-link window (or a latched FAULT), so the retry still has to
    // pass every admission check from scratch.
    _session.clear_fault(now_ms);
    uint8_t reason = 0;
    const bool accepted = _session.submit_transfer(context, request, now_ms, &reason);
    if (!accepted) {
        ESCBus::UpdateResult rejected = rejected_transfer_result(request, context.owner);
        // The wire has no field for "why", and on the bench a silent refusal is
        // indistinguishable from a node that stopped answering.  The series
        // byte is free on REJECTED.
        rejected.series = reason;
        queue_reply(rejected, context);
    }
    return accepted;
}

void AP_ESCBase::queue_reply(const ESCBus::UpdateResult &result,
                             const ESCBus::UpdateRequestContext &context)
{
    ESCBus::UpdateReply reply;
    reply.result = result;
    reply.channel = context.channel;
    reply.device = context.device;
    WITH_SEMAPHORE(_reply_sem);
    _replies.push(reply);
}

bool AP_ESCBase::request_provisioning(const ESCBus::ProvisionRequest &request,
                                      const ESCBus::UpdateRequestContext &context)
{
    if (context.owner == 0) {
        return false;
    }

    const uint32_t now_ms = AP_HAL::millis();
    ESCBaseTryLock lock(_sem);
    if (!lock.ok()) {
        return false;
    }
    // Expire a stale round first: the worker may have been starved, and a
    // refused request would otherwise look like a silent, permanent failure.
    _provisioning.tick(now_ms, true, true, false);
    // An update session that the node never answered would otherwise hold the
    // single slot and refuse provisioning too, which is what made a powered-down
    // node need a flight-controller reboot before it could be assigned again.
    _session.clear_fault(now_ms);
    const bool accepted = _provisioning.begin(context, request,
                                              !hal.util->get_soft_armed(),
                                              safety_switch_not_engaged(),
                                              SRV_Channels::get_emergency_stop(),
                                              ESCBus::update_admission_allowed(_session, _provisioning),
                                              now_ms);
    if (accepted) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "ESCB prov begin cmd=%u win=%lu st=%u",
                      unsigned(request.command),
                      (unsigned long)_provisioning.window_ms(),
                      unsigned(_provisioning.state()));
        _reply_context = context;
        // A provisioning round is an output inhibition even before the first
        // frame leaves the UART: the nodes being addressed are told to ignore
        // CTRL, so a live throttle stream must not be waiting to be sent.
        _snapshot.permitted = false;
        memset(_snapshot.slots, 0, sizeof(_snapshot.slots));
        _suppress_push = true;
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                      "ESCB prov no: cmd=%u dis=%u sw=%u es=%u upd=%u prov=%u own=%lu",
                      unsigned(request.command),
                      unsigned(!hal.util->get_soft_armed()),
                      unsigned(safety_switch_not_engaged()),
                      unsigned(SRV_Channels::get_emergency_stop()),
                      unsigned(_session.state() != ESCBus::UpdateSession::State::IDLE),
                      unsigned(_provisioning.active()), (unsigned long)context.owner);
        queue_reply(rejected_provision_result(request, context.owner), context);
    }
    return accepted;
}

void AP_ESCBase::forward_results(ESCBus::UpdateResultQueue &results)
{
    // Move session results into the outbound queue under the session lock.
    // A result is only ever delivered to the owner that admitted it; a
    // mismatch is a programming error, not something to leak to another GCS.
    ESCBus::UpdateResult result;
    while (results.pop(result)) {
        if (result.owner == 0 || result.owner != _reply_context.owner) {
            continue;
        }
        ESCBus::UpdateReply reply;
        reply.result = result;
        reply.channel = _reply_context.channel;
        reply.device = _reply_context.device;
        WITH_SEMAPHORE(_reply_sem);
        _replies.push(reply);
    }
}

void AP_ESCBase::send_pending_replies()
{
    {
        ESCBaseTryLock lock(_sem);
        if (!lock.ok()) {
            // The ESC bus is mid-frame; the results stay queued for the next
            // pass rather than blocking the MAVLink thread on the lock.
            return;
        }
        forward_results(_session.results());
        forward_results(_provisioning.results());
    }

    // Send outside the session lock.  Keep a result queued when MAVLink has
    // no payload space so transient back-pressure does not lose a completion.
    while (true) {
        ESCBus::UpdateReply reply;
        {
            WITH_SEMAPHORE(_reply_sem);
            if (!_replies.peek(reply)) {
                break;
            }
        }

        GCS_MAVLINK *link = gcs().chan(reply.channel);
        if (link == nullptr) {
            // The requesting GCS link is gone; the result cannot be delivered.
            WITH_SEMAPHORE(_reply_sem);
            _replies.pop(reply);
            continue;
        }

#if AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED
        uint8_t data[ESCBus::UPDATE_RESULT_LEN];
        const uint8_t len = ESCBus::encode_update_result(reply.result, data);
        if (!link->send_serial_control_reply(reply.device, data, len)) {
            break;
        }
#endif
        WITH_SEMAPHORE(_reply_sem);
        _replies.pop(reply);
    }
}

bool AP_ESCBase::permitted() const
{
    return hal.util->get_soft_armed() &&
           safety_switch_not_engaged() &&
           !SRV_Channels::get_emergency_stop();
}

void AP_ESCBase::stop_outputs()
{
    WITH_SEMAPHORE(_sem);
    _snapshot.permitted = false;
    memset(_snapshot.slots, 0, sizeof(_snapshot.slots));
    _suppress_push = true;
}

void AP_ESCBase::update()
{
    // Deliver bounded result events even if the UART was never found: a
    // refused request still gets an explicit answer.
    send_pending_replies();

    // Enforce session deadlines from the vehicle loop even when the UART
    // cannot be resolved or the worker has not started.  An admitted request
    // must still reach a bounded TIMEOUT instead of leaving the host waiting
    // forever for a worker that will never transmit.
    const uint32_t now_ms = AP_HAL::millis();
    bool session_blocked = false;
    {
        WITH_SEMAPHORE(_sem);
        _session.tick(now_ms, !hal.util->get_soft_armed(),
                      safety_switch_not_engaged(),
                      SRV_Channels::get_emergency_stop());
        _provisioning.tick(now_ms, !hal.util->get_soft_armed(),
                           safety_switch_not_engaged(),
                           SRV_Channels::get_emergency_stop());
        session_blocked = _session.output_blocked() || _provisioning.active();
    }

    if (!_attempted) {
        _uart = AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_ESCBase, 0);
        if (_uart == nullptr) {
            return;
        }
        _attempted = true;
        uint32_t motor_mask = 0;
        for (uint8_t i = 0; i < ESCBus::NODE_COUNT; i++) {
            motor_mask |= SRV_Channels::get_output_channel_mask(SRV_Channels::get_motor_function(i));
        }
        if (motor_mask) {
            SRV_Channels::set_digital_outputs(motor_mask, 0);
        }
        if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_ESCBase::thread, void),
                                           "ESC Bus", 2048, AP_HAL::Scheduler::PRIORITY_TIMER, 0)) {
            GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "ESC Bus: thread creation failed");
            return;
        }
    }
    if (_uart == nullptr) {
        return;
    }

    ESCBus::Snapshot next;
    next.produced_us = AP_HAL::micros();
    next.generation = ++_generation;
    if (next.generation == 0) {
        next.generation = ++_generation;
    }
    next.permitted = permitted();
    // Keep the configuration stable while armed; worker receives one coherent copy.
    {
        WITH_SEMAPHORE(_sem);
        next.poll = _snapshot.poll;
        next.poles = _snapshot.poles;
        next.caps = _snapshot.caps;
    }
    if (!hal.util->get_soft_armed()) {
        next.poll = _poll.get() == 1;
        const int8_t poles = _poles.get();
        next.poles = poles >= 2 && poles <= 100 && (poles % 2) == 0 ? poles : 0;
        next.caps = uint16_t(_caps.get()) & 0x70;
    }
    bool have_output = false;
    for (uint8_t i = 0; i < ESCBus::NODE_COUNT; i++) {
        uint8_t channel;
        uint16_t pwm;
        const auto function = SRV_Channels::get_motor_function(i);
        if (SRV_Channels::find_channel(function, channel) && SRV_Channels::get_output_pwm(function, pwm)) {
            next.channels[i] = channel;
            next.slots[i] = ESCBus::throttle(pwm);
            have_output |= pwm >= 1000;
        }
    }
    next.permitted &= have_output;
    if (session_blocked) {
        next.permitted = false;
        next.poll = false;
        memset(next.slots, 0, sizeof(next.slots));
    }
    {
        WITH_SEMAPHORE(_sem);
        if (_suppress_push) {
            next.permitted = false;
            memset(next.slots, 0, sizeof(next.slots));
            _suppress_push = false;
        }
        _snapshot = next;
    }
}

void AP_ESCBase::thread()
{
    // begin() sets RX ownership on HALs such as ChibiOS, so do it here.
    _uart->begin(500000, 128, 64);
    if (!_uart->is_initialized()) {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "ESC Bus: UART initialization failed");
        return;
    }
    _uart->configure_parity(1);
    _uart->set_stop_bits(1);
    _uart->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    ESCBus::Snapshot snapshot;
    ESCBus::Cadence cadence;
    while (true) {
        if (_sem.take_nonblocking()) {
            snapshot = _snapshot;
            _sem.give();
        }
        // Sample after the copy: a concurrently published snapshot must never
        // appear to originate in the future and underflow the age calculation.
        const uint32_t now = AP_HAL::micros();
        receive(snapshot, now);
        const uint32_t now_ms = AP_HAL::millis();
        {
            WITH_SEMAPHORE(_sem);
            _session.tick(now_ms, !hal.util->get_soft_armed(),
                          safety_switch_not_engaged(),
                          SRV_Channels::get_emergency_stop());
            _provisioning.tick(now_ms, !hal.util->get_soft_armed(),
                               safety_switch_not_engaged(),
                               SRV_Channels::get_emergency_stop());
        }
        if (cadence.due(now)) {
            if (_reply.node) {
                _missed_replies++;
                _reply.node = 0;
            }

            bool sent_maintenance = false;
            // A maintenance frame is gated on write space only: gating it on
            // tx_pending() let a round expire without ever putting its one
            // request on the wire, which looked like an unanswered node.
            if (_uart->txspace() >= ESCBus::MAX_FRAME) {
                ESCBus::MaintenanceFrame out;
                bool have_maintenance = false;
                {
                    WITH_SEMAPHORE(_sem);
                    // Both sessions are mutually exclusive, so at most one of
                    // these can produce a frame.
                    have_maintenance = _provisioning.next_frame(now_ms, out) ||
                                       _session.next_frame(now_ms, out);
                    if (!have_maintenance && _provisioning.active()) {
                        // The round is open but produced no frame: report why
                        // rather than letting it expire silently.
                        if (uint32_t(now_ms - _prov_report_ms) >= 500u) {
                            _prov_report_ms = now_ms;
                            GCS_SEND_TEXT(MAV_SEVERITY_INFO,
                                          "ESCB prov noframe st=%u win=%lu txp=%u sp=%u",
                                          unsigned(_provisioning.state()),
                                          (unsigned long)_provisioning.window_ms(),
                                          unsigned(_uart->tx_pending()),
                                          unsigned(_uart->txspace()));
                        }
                    }
                }
                if (have_maintenance) {
                    const size_t wrote = _uart->write(out.bytes, out.len);
                    if (wrote != out.len) {
                        GCS_SEND_TEXT(MAV_SEVERITY_WARNING,
                                      "ESCB prov short %u/%u sp=%u",
                                      unsigned(wrote), unsigned(out.len),
                                      unsigned(_uart->txspace()));
                    }
                    if (wrote == out.len) {
                        _sent_frames++;
                        sent_maintenance = true;
                    } else {
                        _tx_errors++;
                        // A partial packet is not repaired by queueing stale bytes.
                        _parser.reset();
                        WITH_SEMAPHORE(_sem);
                        _provisioning.send_failed();
                        _session.send_failed(now_ms);
                    }
                }
            }

            bool normal_frame_allowed = false;
            {
                WITH_SEMAPHORE(_sem);
                // A provisioning round pauses the CTRL cadence: the node being
                // addressed is in provisioning mode and must not see throttle.
                // Diagnostic: keep the CTRL cadence running so the PROV frame is
                // delivered inside the same 1 kHz stream the node already decodes.
                normal_frame_allowed = _session.normal_frame_allowed() &&
                                       !_provisioning.active();
            }
            if (!sent_maintenance && normal_frame_allowed &&
                !_uart->tx_pending() && _uart->txspace() >= 16) {
                uint8_t payload[8];
                const uint8_t poll = snapshot.poll ? _next_node : 0;
                _safety.payload(snapshot, now, permitted(), poll, payload);
                uint8_t frame[16];
                ESCBus::encode(ESCBus::CTRL, 0, 15, _seq, payload, sizeof(payload), frame);
                if (_uart->write(frame, sizeof(frame)) == sizeof(frame)) {
                    _sent_frames++;
                    _reply = {now, poll, _seq};
                    _seq++;
                    if (poll) {
                        _next_node = poll % ESCBus::NODE_COUNT + 1;
                    }
                    const uint32_t sequence = ++_normal_frame_sequence;
                    WITH_SEMAPHORE(_sem);
                    _session.note_normal_frame(sequence);
                } else {
                    _tx_errors++;
                    // A partial packet is not repaired by queueing stale bytes.
                    _parser.reset();
                }
            } else if (!sent_maintenance) {
                _tx_errors++;
            }
        }
        // Service RX within the reply window without busy-spinning the CPU.
        hal.scheduler->delay_microseconds(100);
    }
}

void AP_ESCBase::receive(const ESCBus::Snapshot &snapshot, uint32_t now)
{
    uint8_t buf[128];
    // Infineon available() refreshes the DMA producer position; read() alone
    // cannot see bytes still accounted for by the hardware ring.
    const uint32_t available = _uart->available();
    const uint16_t wanted = available > sizeof(buf) ? sizeof(buf) : available;
    const ssize_t count = wanted ? _uart->read(buf, wanted) : 0;
    ESCBus::Frame frame;
    for (ssize_t i = 0; i < count; i++) {
        if (!_parser.feed(buf[i], now, frame)) {
            continue;
        }
        if (frame.type == ESCBus::MAINT_ACK) {
            WITH_SEMAPHORE(_sem);
            _session.consume(frame, AP_HAL::millis());
            continue;
        }
        if (frame.type == ESCBus::PROV_ANNOUNCE || frame.type == ESCBus::PROV_ACK) {
            WITH_SEMAPHORE(_sem);
            _provisioning.consume(frame, AP_HAL::millis());
            continue;
        }
        if (!_reply.accept(frame, now)) {
            continue;
        }
        _received_frames++;
        const uint8_t node = frame.src - 1;
        const uint8_t channel = snapshot.channels[node];
        const uint8_t *p = frame.payload;
        _status[node] = ESCBus::le16(p);
#if HAL_WITH_ESC_TELEM
        if (channel == 255) {
            continue;
        }
        if (snapshot.poles) {
            update_rpm(channel, float(ESCBus::le16(p + 3)) * 200.0f / snapshot.poles);
        }
        TelemetryData data {};
        uint16_t mask = 0;
        if (snapshot.caps & (1U << 4)) {
            data.current = ESCBus::le16(p + 5) * 0.01f;
            data.consumption_mah = ESCBus::le16(p + 11);
            mask |= CURRENT | CONSUMPTION;
        }
        if (snapshot.caps & (1U << 5)) {
            data.voltage = ESCBus::le16(p + 7) * 0.01f;
            mask |= VOLTAGE;
        }
        if (snapshot.caps & (1U << 6)) {
            data.temperature_cdeg = int16_t(int8_t(p[9])) * 100;
            mask |= TEMPERATURE;
        }
#if AP_EXTENDED_ESC_TELEM_ENABLED
        data.output_duty = p[10];
        mask |= OUTPUT_DUTY;
#endif
        if (mask) {
            update_telem_data(channel, data, mask);
        }
#else
        (void)channel;
#endif
    }
}
#endif // AP_ESCBASE_ENABLED
