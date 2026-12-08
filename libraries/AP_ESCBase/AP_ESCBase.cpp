/*
 * Output mapping and ESC telemetry integration follow ArduPilot's AM32Kiss
 * and FETtecOneWire drivers: https://github.com/ArduPilot/ardupilot
 */
#include "AP_ESCBase.h"

#if AP_ESCBASE_ENABLED
#include <AP_SerialManager/AP_SerialManager.h>
#include <AP_Math/AP_Math.h>
#include <SRV_Channel/SRV_Channel.h>
#include <GCS_MAVLink/GCS.h>

extern const AP_HAL::HAL &hal;

/*
  Bring-up counters, read over SWD with Tools/scripts/ululu_esc_counters.py.

  They have external linkage and are never reset, so one read after a bench run
  answers where a silent link stops: nothing arriving, bytes arriving that never
  form a frame, frames arriving that the reply window rejects, or a transmitter
  that simply is not running at 1 kHz. A static member would be renamed or
  folded away by the optimiser and its address would move every build.
 */
volatile uint32_t escbase_tx_frames;      // frames handed to the UART
volatile uint32_t escbase_tx_errors;      // frames that could not be encoded or written
volatile uint32_t escbase_rx_bytes;       // bytes read from the UART
volatile uint32_t escbase_rx_frames;      // complete CRC-valid frames addressed to us
volatile uint32_t escbase_rx_accepted;    // of those, answered inside the reply window
volatile uint32_t escbase_crc_errors;     // candidates that were complete but failed CRC
volatile uint32_t escbase_poll_frames;    // frames built with a non-zero poll node
volatile uint32_t escbase_rx_foreign;     // CRC-valid frames that are not ours (bus echo)

/*
  Reply matching. `rx_frames` says a reply was parsed; these say whether it was
  the one we asked for. A late reply, a reply from a node we had already moved
  off, and a reply carrying the wrong sequence are three different faults with
  the same symptom, and the driver cannot tell them apart after the fact.
 */
volatile uint32_t escbase_last_src;        // node address of the last parsed frame
volatile uint32_t escbase_reply_missed;    // polls that expired unanswered
volatile uint32_t escbase_reply_age_us;    // age of the last parsed reply
volatile uint32_t escbase_reply_age_min;   // youngest reply seen (0 = none yet)
volatile uint32_t escbase_reply_age_max;   // oldest reply seen
volatile uint32_t escbase_reject_idle;     // replies that arrived with no poll outstanding
volatile uint32_t escbase_reject_shape;    // replies that were not a 14 byte TEL to us
volatile uint32_t escbase_reject_node;     // replies from a node that was not polled
volatile uint32_t escbase_reject_seq;      // replies answering an older control frame

// Which node each control frame actually asked for, and which node answered.
// Six responders are indistinguishable from one without these two.
volatile uint32_t escbase_poll_node_hist[ESCBus::NODE_COUNT];
volatile uint32_t escbase_rx_src_hist[ESCBus::NODE_COUNT];

// Last accepted reply, verbatim. The counters prove the link carries replies;
// these bytes are what says whether the peer is filling its payload or sending
// a structurally valid all-zero frame.
volatile uint8_t escbase_last_payload[ESCBus::MAX_PAYLOAD];
// One snapshot per node. The last-reply copy above is whichever node happened
// to answer most recently, which cannot answer "what does node 3 report".
volatile uint8_t escbase_payload_by_node[ESCBus::NODE_COUNT][ESCBus::MAX_PAYLOAD];
// Rolling copy of the last bytes the UART delivered, header included. Reading a
// payload alone cannot tell a peer that sends zeros from a frame that was
// reassembled out of somebody else's bytes.
volatile uint8_t escbase_last_rx_raw[32];
volatile uint32_t escbase_last_payload_src;
volatile uint32_t escbase_last_payload_len;

// What the producer published for the next control frame. Without these, a
// bench window that refused to open and one that opened but was ignored by the
// peer look identical from outside.
volatile uint32_t escbase_bench_until_us;
volatile uint32_t escbase_bench_node;
volatile uint32_t escbase_bench_throttle;
volatile uint32_t escbase_permitted;
volatile uint32_t escbase_slots;
// The eight payload bytes the worker assembled for the control frame that is
// about to go on the wire. Without this, "the producer published a bench
// throttle" and "the frame carried it" cannot be told apart from outside.
volatile uint8_t escbase_last_tx[8];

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
    // @Param: TEST
    // @DisplayName: ESC Bus zero throttle arming test
    // @Description: Write 1 while disarmed to send zero throttle ARM permission for three seconds, then disarm the ESCs. Does not arm the vehicle. Requires propellers removed and a current limited supply. Automatically resets to zero; ignored on boot.
    // @Values: 0:Inactive,1:Start zero throttle handshake
    // @User: Advanced
    AP_GROUPINFO("TEST", 4, AP_ESCBase, _test, 0),

    // @Param: FMT
    // @DisplayName: ESC Bus control frame format
    // @Description: Wire format of the 1 kHz control broadcast. Legacy is the 16 byte TYPE/NODE/LEN frame that supports polling; Compact is the 12 byte fixed broadcast with no poll field. Takes effect after a reboot: the worker latches this value when it starts so the format cannot change in flight. A compact peer must be built for the same format; the two are not auto-detected.
    // @Values: 0:Legacy 16 byte,1:Compact 12 byte
    // @User: Advanced
    // @RebootRequired: True
    AP_GROUPINFO("FMT", 5, AP_ESCBase, _fmt, 0),

    // @Param: BNOD
    // @DisplayName: Bench throttle node
    // @Description: Node that receives the bench throttle while SERVO_ESCB_TEST is running. Zero keeps the historical all-zero handshake, so the bench can never move a motor unless a node is named explicitly. Reading this parameter is only honoured while the vehicle is disarmed.
    // @Values: 0:Disabled,1:Node 1,2:Node 2,3:Node 3,4:Node 4,5:Node 5,6:Node 6
    // @User: Advanced
    AP_GROUPINFO("BNOD", 6, AP_ESCBase, _bnod, 0),

    // @Param: BTHR
    // @DisplayName: Bench throttle percent
    // @Description: Throttle percentage sent to SERVO_ESCB_BNOD for the duration of the bench window. The five other slots are always forced to zero. The ESC's own bench duty ceiling still applies, so this cannot exceed what the ESC firmware allows.
    // @Range: 0 100
    // @Units: %
    // @User: Advanced
    AP_GROUPINFO("BTHR", 7, AP_ESCBase, _bthr, 0),

    // @Param: BTMO
    // @DisplayName: Bench window timeout
    // @Description: Seconds a SERVO_ESCB_TEST handshake stays valid. The window ends earlier on arming, emergency stop, hardware safety or a stale producer; extending the bench means writing SERVO_ESCB_TEST again.
    // @Range: 1 60
    // @Units: s
    // @User: Advanced
    AP_GROUPINFO("BTMO", 8, AP_ESCBase, _btmo, 8),

    // @Param: PGAP
    // @DisplayName: ESC Bus poll gap
    // @Description: Control frames between two polls, and therefore the telemetry rate: one node is polled every PGAP frames, so each node is refreshed every PGAP x 6 frames, which is 1000/(6xPGAP) Hz. One is safe only when the peer sends its TEL fast enough to fit inside the 1 ms control period, which the DMA image does in 484 us; it measured 1000 accepted replies per second with no CRC errors. A peer that still writes one byte per 50 us main loop tick needs 1.1 ms for the same 22 bytes, and polling it every frame produced 54 CRC errors and 109 lost replies per second, so it needs 2 or more, which halves the rate to 83 Hz per node. Set this to match the firmware actually flashed on the ESCs.
    // @Range: 1 32
    // @Units: frames
    // @User: Advanced
    // @Param: PASS
    // @DisplayName: ESC Bus configuration bridge
    // @Description: Stops the control loop and leaves SERIAL3 open at its ESC Bus framing (500000 8O1) for MAVLink SERIAL_CONTROL, so an ESC can be configured through the flight controller when its CN3 pins are not reachable. While this is 1 no control frames are sent, so the ESC's 100 ms link timeout stops the motor: use it disarmed only, and set it back to 0 afterwards.
    // @Values: 0:Disabled,1:Enabled
    // @User: Advanced
    AP_GROUPINFO("PASS", 10, AP_ESCBase, _pass, 0),

    // @Param: FORCE
    // @DisplayName: ESC Bus bench window force
    // @Description: Bench only. While 1 and the vehicle stays disarmed the bench window is refreshed every loop instead of expiring, so a single write cannot be lost to the one-shot handshake. Ignored when armed, on emergency stop, or when the safety switch reports disarmed.
    // @Values: 0:Disabled,1:Force window open while disarmed
    // @User: Advanced
    AP_GROUPINFO("FORCE", 11, AP_ESCBase, _force, 0),

    AP_GROUPEND
};

AP_ESCBase::AP_ESCBase()
{
    AP_Param::setup_object_defaults(this, var_info);
}

bool AP_ESCBase::permitted() const
{
    return hal.util->get_soft_armed() &&
           hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED &&
           !SRV_Channels::get_emergency_stop();
}

void AP_ESCBase::stop_outputs()
{
    WITH_SEMAPHORE(_sem);
    _snapshot.permitted = false;
    _snapshot.bench_until_us = 0;
    _snapshot.bench_node = 0;
    _snapshot.bench_throttle = 0;
    _test_until_us = 0;
    memset(_snapshot.slots, 0, sizeof(_snapshot.slots));
    _suppress_push = true;
}

void AP_ESCBase::update()
{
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
    if (_test_until_us && int32_t(_test_until_us - next.produced_us) <= 0) {
        _test_until_us = 0;
    }
    if (!_test_initialised) {
        _test_initialised = true;
        _test.set(0); // Never execute a request restored from persistent storage.
    } else if (_test.get() != 0) {
        const bool requested = _test.get() == 1;
        _test.set(0);
        if (requested && !hal.util->get_soft_armed() && !SRV_Channels::get_emergency_stop() &&
            hal.util->safety_switch_state() != AP_HAL::Util::SAFETY_DISARMED) {
            const int8_t seconds = constrain_int16(_btmo.get(), 1, 60);
            _test_until_us = next.produced_us + uint32_t(seconds) * 1000000U;
            GCS_SEND_TEXT(MAV_SEVERITY_NOTICE, "ESC Bus: bench window %ds", int(seconds));
        }
    }
    if (hal.util->get_soft_armed() || SRV_Channels::get_emergency_stop() ||
        hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED) {
        _test_until_us = 0;
    } else if (_force.get() != 0) {
        /* Sticky bench window: the one-shot SERVO_ESCB_TEST handshake proved
         * unreliable on this link (single writes were dropped and the window
         * only opened when the parameter was written hundreds of times). */
        _test_until_us = next.produced_us + 1000000U;
    }
    next.bench_until_us = _test_until_us;
    // A bench throttle is only ever published while disarmed; arming wins over
    // whatever the parameters say, and an unnamed node keeps the payload zero.
    next.bench_node = 0;
    next.bench_throttle = 0;
    if (!hal.util->get_soft_armed()) {
        const int8_t node = _bnod.get();
        if (node >= 1 && node <= int8_t(ESCBus::NODE_COUNT)) {
            const int8_t percent = constrain_int16(_bthr.get(), 0, 100);
            next.bench_node = uint8_t(node);
            next.bench_throttle = uint8_t((uint16_t(percent) * 255U + 50U) / 100U);
        }
    }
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
    escbase_permitted = next.permitted ? 1 : 0;
    escbase_bench_until_us = next.bench_until_us;
    escbase_bench_node = next.bench_node;
    escbase_bench_throttle = next.bench_throttle;
    escbase_slots = uint32_t(next.slots[0]) | (uint32_t(next.slots[1]) << 8) |
                    (uint32_t(next.slots[2]) << 16) | (uint32_t(next.slots[3]) << 24);
    {
        WITH_SEMAPHORE(_sem);
        if (_suppress_push) {
            next.permitted = false;
            next.bench_until_us = 0;
            next.bench_node = 0;
            next.bench_throttle = 0;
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

    // Latch the control frame format once. A parameter change mid-run must not
    // change the wire format, and the parser must not be handed bytes produced
    // for the other format, so discard whatever the UART already holds.
    _compact = _fmt.get() == 1;
    _parser.reset();
    drain_rx();

    ESCBus::Snapshot snapshot;
    ESCBus::Cadence cadence;
    while (true) {
        // Configuration bridge: the port keeps its ESC Bus framing but nothing
        // is transmitted, and nothing is read here either, so MAVLink
        // SERIAL_CONTROL has the wire to itself. The ESC therefore sees no
        // control frame and its link timeout stops it, which is why this is a
        // disarmed-only mode.
        if (_pass.get() != 0) {
            _parser.reset();
            hal.scheduler->delay(5);
            continue;
        }
        if (_sem.take_nonblocking()) {
            snapshot = _snapshot;
            _sem.give();
        }
        // Sample after the copy: a concurrently published snapshot must never
        // appear to originate in the future and underflow the age calculation.
        const uint32_t now = AP_HAL::micros();
        receive(snapshot, now);
        if (cadence.due(now)) {
            // Poll on the gap schedule rather than every frame. The reply needs
            // longer than one superframe on the wire, so a poll every frame
            // means every reply overlaps the following control frame.
            _slot++;
            const int8_t gap = constrain_int16(_pgap.get(), 1, 32);
            // The compact frame has no poll field, so a compact peer is never
            // polled. Forcing the node to zero here keeps that invariant in one
            // place instead of relying on the parameter being set consistently.
            if (!_uart->tx_pending() && _uart->txspace() >= 16) {
                uint8_t payload[8];
                const uint8_t poll = (!_compact && snapshot.poll && (_slot % uint8_t(gap)) == 0) ? _next_node : 0;
                _safety.payload(snapshot, now, permitted(), poll, payload);
                ESCBus::bench_payload(snapshot, now, hal.util->get_soft_armed(),
                    SRV_Channels::get_emergency_stop() ||
                    hal.util->safety_switch_state() == AP_HAL::Util::SAFETY_DISARMED, payload);
                memcpy((void *)escbase_last_tx, payload, sizeof(escbase_last_tx));
                if (poll) {
                    escbase_poll_frames++;
                }
                uint8_t frame[16] {};
                uint8_t frame_len;
                if (_compact) {
                    // payload[6] is the ARM byte and payload[0..5] the six
                    // slots, so both formats share one safety decision.
                    frame_len = ESCBus::encode_compact(_seq, payload[6], payload, frame);
                } else {
                    frame_len = ESCBus::encode(ESCBus::CTRL, 0, 15, _seq, payload, 8, frame);
                }
                if (frame_len == 0) {
                    _tx_errors++;
                    escbase_tx_errors++;
                } else if (_uart->write(frame, frame_len) == frame_len) {
                    escbase_tx_frames++;
                    _sent_frames++;
                    if (poll) {
                        // A peer that answers one superframe late is still
                        // answering the frame that asked; keeping only the
                        // newest poll would discard every reply it sends.
                        _reply.arm(now, poll, _seq);
                        escbase_poll_node_hist[poll - 1]++;
                    }
                    _seq++;
                    if (poll) {
                        _next_node = poll % ESCBus::NODE_COUNT + 1;
                    }
                } else {
                    _tx_errors++;
                    escbase_tx_errors++;
                    // A partial packet is not repaired by queueing stale bytes.
                    _parser.reset();
                }
            } else {
                _tx_errors++;
                escbase_tx_errors++;
            }
        }
        // Service RX within the reply window without busy-spinning the CPU.
        hal.scheduler->delay_microseconds(100);
    }
}

void AP_ESCBase::drain_rx()
{
    // Bytes queued before the format was latched belong to the previous format
    // (or to a previous boot). Feeding them to the parser would be decoding two
    // formats from one stream, so they are dropped unread.
    uint8_t discard[32];
    uint8_t guard = 0;
    while (_uart->available() > 0 && guard++ < 64) {
        const uint32_t available = _uart->available();
        const uint16_t wanted = available > sizeof(discard) ? sizeof(discard) : available;
        if (_uart->read(discard, wanted) <= 0) {
            break;
        }
    }
}

void AP_ESCBase::receive(const ESCBus::Snapshot &snapshot, uint32_t now)
{
    // A compact peer never replies, so there is nothing to parse in that mode.
    // Not running the legacy parser here is what keeps the two formats from
    // being mixed within one stream.
    if (_compact) {
        return;
    }
    uint8_t buf[128];
    // Infineon available() refreshes the DMA producer position; read() alone
    // cannot see bytes still accounted for by the hardware ring.
    const uint32_t available = _uart->available();
    const uint16_t wanted = available > sizeof(buf) ? sizeof(buf) : available;
    const ssize_t count = wanted ? _uart->read(buf, wanted) : 0;
    if (count > 0) {
        escbase_rx_bytes += uint32_t(count);
        const ssize_t keep = count > int(ssize_t(sizeof(escbase_last_rx_raw))) ? ssize_t(sizeof(escbase_last_rx_raw)) : count;
        memcpy((void *)escbase_last_rx_raw, buf + (count - keep), size_t(keep));
    }
    ESCBus::Frame frame;
    for (ssize_t i = 0; i < count; i++) {
        if (!_parser.feed(buf[i], now, frame)) {
            continue;
        }
        escbase_rx_frames++;
        escbase_last_src = frame.src;
        escbase_rx_src_hist[frame.src - 1]++;
        if (!_reply.accept(frame, now)) {
            continue;
        }
        escbase_rx_accepted++;
        _received_frames++;
        escbase_last_payload_src = frame.src;
        escbase_last_payload_len = frame.len;
        memcpy((void *)escbase_last_payload, frame.payload, frame.len);
        const uint8_t node = frame.src - 1;
        memcpy((void *)escbase_payload_by_node[node], frame.payload, frame.len);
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
    escbase_crc_errors = _parser.crc_errors();
    escbase_rx_foreign = _parser.foreign_frames();
    escbase_reply_missed = _reply.missed;
    escbase_reply_age_us = _reply.last_age_us;
    escbase_reply_age_min = _reply.min_age_us;
    escbase_reply_age_max = _reply.max_age_us;
    escbase_reject_idle = _reply.reject_idle;
    escbase_reject_shape = _reply.reject_shape;
    escbase_reject_node = _reply.reject_node;
    escbase_reject_seq = _reply.reject_seq;
}
#endif // AP_ESCBASE_ENABLED
