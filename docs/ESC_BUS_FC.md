# ESC Bus flight-controller driver

`AP_ESCBase` implements the flight-controller CTRL/TEL link using the mirrored
`ESC_BUS_PROTOCOL.md` contract. It does not change the ESC firmware.

## Configuration

- Select `SERIAL3_PROTOCOL=52` and `SERIAL3_BAUD=500` (500000 baud). New parameter
  storage on UluluDriveDayun defaults to this protocol; existing saved parameters
  must be changed explicitly. The worker sets 500000 baud, odd parity, one stop
  bit and no flow control. The UART is owned by the worker.
- Node addresses 1..6 receive logical Motor1..Motor6, regardless of physical
  SERVO placement. Duplicate motor mappings select the first physical channel.
  Missing mappings transmit zero. Throttle mapping uses the fixed
  1000..2000 microsecond range; configure the motor output endpoints accordingly.
- `SERVO_ESCB_POLL=0` is the default. Control transmission does not require
  telemetry. `SERVO_ESCB_POLES=0` disables mechanical RPM publication;
  configure an even pole count for matching motors before enabling RPM.
- `SERVO_ESCB_CAPS` explicitly declares verified sensor capabilities shared by
  all nodes: bit 4 current/consumption, bit 5 voltage, bit 6 temperature. It
  defaults to zero. Different motor poles or sensor capabilities across nodes
  require a future per-node configuration extension. Parameters take effect
  while disarmed.

### Control frame format (`SERVO_ESCB_FMT`)

`SERVO_ESCB_FMT=0` (default) sends the 16 byte legacy CTRL; `SERVO_ESCB_FMT=1`
sends the 12 byte fixed compact CTRL (sync `B5 EC`, no node, length or poll
byte, 264 microseconds at 8-O-1). The choice is a paired-upgrade decision: the
ESC image must be built for the same format, because neither side auto-detects
the other and the two interpretations disagree about what the same bytes mean.
Mixing formats is unsupported, and the current runtime path only ever emits the
8 byte legacy CTRL payload, so no management frame is sent in either mode.

Choosing one format compiles one parser, which is not the same as
authenticating where a frame came from. A compact frame carries no type,
destination or length field, so the compact parser accepts any 12 byte window
that has the sync pair, zero reserved bits and a valid CRC; the CRC proves only
that those bytes are self-consistent. The protocol document's absolute
statements that legacy or management frames are never accepted hold for a node
receiving through the legacy parser, which does check TYPE/dst/LEN. The pinned
host case is a legal legacy `PARAM_RSP` whose payload starts with a compact
CTRL, accepted by `CompactParser` (see `libraries/AP_ESCBase/tests/
test_protocol.cpp`); it asserts known parser behaviour, not a safety property.
ARM permission in an accepted frame still has to pass the ESC's zero-throttle
handshake before a motor turns, so a single foreign frame cannot arm the node
on its own.

It takes effect after a reboot. The worker latches the parameter once, right
after it takes the UART, and discards whatever bytes the port already holds, so
a parameter write cannot change the wire format in flight and a stream produced
for the other format is never handed to the parser. Compact mode forces the
poll node to zero, since the frame has no poll field, and parses no receive at
all, because a compact peer never replies. Not draining RX in compact mode is a
known unmeasured load: with R30 bridging A and B the self-echo fills the DMA
ring and the drops are only counted in the UART driver statistics, never
printed. Both formats are encoded from the same safety snapshot, so they cannot
disagree about whether output was permitted.

A disarmed bench handshake can be requested by writing `SERVO_ESCB_TEST=1`.
It sends ARM permission with polling off; by default every throttle slot is
zero, so the handshake alone moves nothing. The parameter resets to zero
immediately, and a stored value is ignored on boot. Vehicle arming, E-stop,
hardware safety or stale producer output inhibit the test.

`SERVO_ESCB_BNOD` (1..6) names the one node that may carry a throttle during
that window and `SERVO_ESCB_BTHR` (0..100 %) is that throttle; the other five
slots are always forced to zero, so a bench request cannot spin a second motor
whatever the live mixer output says. `SERVO_ESCB_BTMO` (1..60 s) sets how long
one handshake stays valid, and extending a sweep means writing
`SERVO_ESCB_TEST=1` again. The throttle is a step: any ramp belongs to the
caller. `Tools/scripts/ululu_bench_throttle.py` drives that loop over the WiFi
MAVLink link, aborts on arming, heartbeat loss, fault text or low battery, and
writes a `throttle,voltage_V,current_A,rpm` CSV. The ESC's own bench duty
ceiling still bounds the result; a 100 % request is not 100 % duty.
Use only a secured airframe with a current-limited supply and a matching peer.

## Safety and timing

A dedicated HAL thread targets absolute 1 ms control slots independently of
`SRV_Channels::push()`. It retransmits the latest output snapshot. Missed slots
and busy UARTs are skipped; old commands are never queued for catch-up. A short
write is counted as an error and the following slot waits for the UART to drain.
The next valid frame resynchronizes the peer parser.

ARM and all six throttle slots are cleared on disarm, hardware safety, E-stop,
explicit zero-output push or a snapshot age of 100 ms. Restoring safety requires
an output snapshot produced after the worker observed the inhibition. A zero
output push suppresses that push's stale SRV cache. No valid output means no ARM.
The ESC still owns its arming handshake; ARM is permission, not forced arming.

With standard-peer polling explicitly enabled, one node is selected per slot in
order 1..6. A single addressed TEL with the exact CTRL sequence must arrive
within 950 microseconds of submission. Old, duplicate, unsolicited and echoed
frames cannot refresh telemetry. Stopping publication allows the normal
AP_ESC_Telem stale-data timeout to expire. Mechanical RPM is `erpm*200/poles`.
Protocol fault bits remain in driver diagnostics and are not reinterpreted as
ArduPilot generic ESC flags. The driver exposes counters/status in RAM for
software diagnostics; no MAVLink parameter management channel is provided.

## Board wiring and bias

The FC netlist places R2 (4.7 kohm to 3.3 V) on A / P13.1 / TX, while
B / P13.0 / RX has no dedicated pull-up. With U16 unpopulated, R30 (120 ohm)
couples these independent TTL directions. Remove that bridge for independent
TX/RX operation; a populated bridge causes echo and output contention.

Connect FC connector pin 2 / TX to ESC CN3.2 / P1.6 / RX. Connect ESC
CN3.1 / P1.7 / TX to FC connector pin 1 / RX. Check cable continuity against
pin numbers rather than TX/RX labels, whose perspective differs across boards.
P1.7 HDSEL input experiments do not establish reception on the standard cable.

For diode-isolated ESC replies, verify the diode cathode marking on the actual
board. The netlist puts D1.1 on CN3.1 and D1.2 toward P1.7. With the usual
BAT54WS numbering (1 cathode, 2 anode), this is a high-level sourcing path,
not a low-level sinking open drain. An RX pull-up alone cannot make it pull
low. Use a verified sink-only output arrangement and a dedicated FC RX
pull-up to 3.3 V (4.7 kohm is a starting value; validate rise time at 500 kbaud).
Keep ESC 5 V outputs isolated from the FC input. A pull-up on push-pull FC TX
is generally redundant and is not the cause of negative UART levels.

The diode datasheet for the fitted BOM part is available at
https://datasheet.lcsc.com/datasheet/pdf/7faa091588ad02f4716f52e384e3baab.pdf?productCode=C7502694
(pin numbering still requires the footprint/assembly cross-check).

## Current peer and hardware limitations

**Keep polling disabled with the current AI8051U firmware and populated R30.**

- The original ESC application polls a single UART receive register every 50 us,
  while a 500000 baud 8-O-1 character takes 22 us. Use the `escbus_p16_rx`
  variant for the standard CN3.2/P1.6 input: it queues bytes in the UART ISR
  and parses them in foreground. Its zero-throttle arming handshake has bench
  evidence; that does not establish sustained load, motor speed control or flight.
- The original TEL path sends at most one byte per 50 us application tick, so a
  22-byte TEL spans about 1.1 ms. It cannot meet the standard 1 ms superframe.
  The `escbus_p16_rx` receiver deliberately disables TEL transmission.
- R30 bridges A/TX and B/RX with 120 ohms. The FC UART keeps TX actively high
  while idle; scheduling replies after CTRL does not release that output.
  Remove the bridge or verify a suitable electrical release arrangement before
  enabling any ESC replies. Self-source filtering handles echo, not contention.
- `ESC_BUS_ENABLED` defaults to zero in the ESC repository. The ESC must be
  built with the bus enabled, configured for `SERIAL_IN`, and assigned distinct
  compile-time addresses. Its zero-throttle arming handshake remains mandatory.
- The current ESC handles CTRL/TEL only. PARAM_REQ and NODE_* are ignored, so
  automatic discovery, address changes and parameter writes are unavailable.
- Payload integers are little endian; the actual ESC and shared golden vectors
  encode the CRC trailer high byte first. This implementation follows those
  verified bytes rather than the document's blanket endianness statement.

The Infineon UART divider correction uses the PDL's `register + 1` semantics.
For a 100 MHz peripheral clock and 8x oversampling, 500000 baud requires register
24. Both initial setup and baud changes use the same rounded/clamped calculation.

## Verification

Run `python3 tools/escbus/test_fc.py` for the actual C++ codec, safety, scheduling
and divider tests with address/undefined-behavior sanitizers. Run the mirrored
contract check from the original checkout with `python3 tools/escbus/check_sync.py`.
Reconfigure after hwdef edits, then build with the repo-local virtualenv.
When changing a feature macro in hwdef, rebuild all dependent objects: an
incremental build can mix enabled and disabled implementations and fail at link
time. If cleaning removes generated hwdef.h, configure again before building.
UART DMA receive positions must be refreshed through available() before read().
Sample the current time after copying a producer snapshot to prevent an unsigned
age underflow when a concurrent producer publishes between those operations.
Software tests and successful builds do not establish physical bus timing,
actual baud rate, ESC reception, motor operation or electrical compatibility.
Paired bench evidence, including firmware hashes and the distinction between
instrument-observed frames and operator-confirmed ESC response, is archived in
`docs/bench/escbus-zero-throttle-handshake.json`. A successful zero-throttle
handshake does not verify telemetry or nonzero motor control.

Build provenance for the compact format, paired with the ESC image built for the
same format, is recorded in `docs/bench/escbus-compact-build.json`. It holds
source commits and ELF/HEX hashes only: neither image is known to be flashed and
no compact frame has been observed on the wire.
