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

## Maintenance requests

The ESC Bus UART is never exposed as a raw `SERIAL_CONTROL` tunnel. Only the
version 2 bounded layouts are accepted on the configured port; `flags`,
`baudrate` and `timeout` must all be zero and every other length is dropped.
A legacy 9-byte request, a version 1 envelope and EXIT (3) are refused before
any LOCK is emitted. This FC does not downgrade or replay a refused request.

- **Session** (11 bytes): little-endian version word `0x02E1` (wire bytes
  `E1 02`: magic `0xE1`, version `2`), `command` (`1` BEGIN, `2` ABORT),
  `node`, `uid[7]`.
- **Transfer** (11..39 bytes): the same `0x02E1` header, `command` (`4` ERASE,
  `5` DATA, `6` VERIFY, `7` RUN), `node`, `uid[7]`, then the fixed
  per-command body:
  - ERASE (23 bytes total): `image_length` (u16), `image_crc32` (u32),
    absolute `image_origin` (u32) and `image_abi` (u16). The FC requires
    `0x210 <= image_length <= 0xA600`, `image_origin == 0xFF5000` and
    `image_abi == 1`, and forwards those declared values unchanged.
  - DATA: `sequence` (starts at 1), 24-bit app-relative `offset`,
    `chunk_len` (1..22) and exactly that many data bytes.
  - VERIFY / RUN: no body.

On the ESC wire the ERASE payload is 14 bytes: `token` (u16), `image_length`
(u16), `image_crc32` (u32), declared `image_origin` (u32) and declared
`image_abi` (u16). A declaration refusal reported by the ESC as
`ERR_DECLARATION` (`0x1C`) is a known transfer failure, not an unknown status.

BEGIN admits one source (the `sysid`/`compid` owner, GCS link and
`SERIAL_CONTROL` device) only while disarmed, with the safety switch not in its
engaged position and no emergency stop, and requires all six LOCK
acknowledgements before the target node is entered. Every transfer request
must come from that source and repeat the admitted node and exact UID; the
session token stays internal.
At most one request is outstanding: a second request is dropped rather than
queued, and a request whose ACK is lost is never retransmitted because it may
already have erased or written flash. Only a context-matching ACK advances the
session, `CRC_MATCHED` is progress rather than a completed VERIFY, and any
failure keeps all outputs at zero. ABORT ends the transfer and keeps outputs
blocked in `ABORTED` after cleanup. The v2 GCS interface refuses EXIT, and a
new BEGIN requires `IDLE`. All-node recovery remains open.

### Result replies

Every accepted request produces a bounded result event; a refused request
produces one `REJECTED` result. `AP_ESCBase` sends each result back over the
admitting GCS link as a `SERIAL_CONTROL` reply: `flags=SERIAL_CONTROL_FLAG_REPLY`,
the request's `device` echoed, and a fixed 20-byte `data` payload. The request
itself must still use zero `flags`, `baudrate` and `timeout`.

The result payload is little-endian: word `0x02E2` (magic `0xE2`, version `2`),
`command`, `node`, `uid[7]`, `status`, `sequence` (u16), `offset` (u24),
`length` (u16) and the raw ESC `esc_status` (`0xFF` when not applicable).
`length` is the ERASE image length or DATA chunk length. `status` is one of
`QUEUED`, `COMPLETED`, `REJECTED`, `FAILED`, `TIMEOUT` or `ABORTED`, plus
`DISCOVERED` for a node that answered a provisioning round.
`QUEUED` only means the request was admitted and will be offered to the wire;
it is never a flash completion. `COMPLETED` is emitted only for the protocol's
terminal durable ACK: `ACCEPTED` for ERASE/DATA, `VERIFIED` for VERIFY and
`COMMITTED` for RUN. `CRC_MATCHED` is progress, not a result. `FAILED` carries
the ESC error in `esc_status`; `TIMEOUT` and `ABORTED` are fail-closed and the
request is never replayed. The host correlates a result by command, node, UID,
sequence, offset and length; the FC delivers it only to the `sysid`/`compid`
that admitted the session and only over that session's GCS link.

ERASE and VERIFY use a provisional 5000 ms bounded transfer deadline instead of
the 20 ms maintenance reply window. The ESC-side erase/verify duration is still
unmeasured; expiry aborts the session, keeps outputs at zero and never resends
the request. The result and reply queues are fixed-size; overflow drops the
oldest event, which is fail-closed because the host then sees no completion.

Session deadlines are enforced from the vehicle loop, not by the worker. An
admitted request therefore reaches a bounded `TIMEOUT` even when the serial port
cannot be resolved or the worker cannot transmit, rather than remaining
`QUEUED` forever. `ABORT` uses the same three-attempt bounded cleanup: a frame
that is never offered, or is offered but never acknowledged, still ends in
`ABORTED` with a `TIMEOUT` result (a rejected write reports `FAILED` instead),
and all outputs stay blocked.

## Provisioning passthrough

`PROV_DISCOVER`, `PROV_IDENTIFY` and `PROV_ASSIGN` (version 2 commands `8`, `9`,
`10`) are relayed, not interpreted: this driver never assigns an address and
never keeps a discovered UID past the round. The ESC-side identity page and its
persistence are outside this driver.

- **Discover** (7 bytes): `0x02E1`, `8`, `seed` (u16), `slot_count` (1..32),
  `slot_ms` (1..20).
- **Identify** (12 bytes): `0x02E1`, `9`, `uid[7]`, `duration_100ms` (1..50),
  reserved `0`.
- **Assign** (12 bytes): `0x02E1`, `10`, `uid[7]`, `new_node` (1..6),
  reserved `0`.

A packet whose length, reserved byte, UID or value range does not match is
dropped; no value is clamped into range. The transport gate is the same one the
update envelopes use: `flags`, `baudrate` and `timeout` must be zero, and the
ESC Bus UART is still never exposed as a raw tunnel.

A round is admitted only while disarmed, with the safety switch not in its
engaged position, no emergency stop, and no update session admitted. During the
round the driver pauses the 1 kHz CTRL cadence and keeps all six slots at zero,
because the addressed nodes are told to ignore CTRL. Arming, the safety switch
or an emergency stop during a round ends it immediately as `ABORTED`.

One request per round, bounded wait, never retried:

| round | wait | results |
|---|---|---|
| `PROV_DISCOVER` | `min(500, slot_count*slot_ms + 40)` ms | `QUEUED`, one `DISCOVERED` per first-seen UID, then `COMPLETED` |
| `PROV_IDENTIFY` | 80 ms | `QUEUED`, then `COMPLETED`/`FAILED`/`TIMEOUT` |
| `PROV_ASSIGN` | 250 ms | `QUEUED`, then `COMPLETED` (`node=assigned_node`)/`FAILED`/`TIMEOUT` |

`DISCOVERED` carries `node=current_node` (0 while a node is still unassigned),
the answering UID, `sequence=mode` (1 bootloader, 2 BootApp), `length=seed` and
`esc_status=0xFF`. A repeated UID is not reported twice, and at most six
distinct UIDs are reported per round because the bus has six addresses. `FAILED`
carries the node's `PROV_ACK` status in `esc_status` (1 bad argument, 2 bad
state, 3 flash/persistence failure); `TIMEOUT` and `ABORTED` report `0xFF`. The
round is bound to the admitting `sysid`/`compid` and GCS link, like an update
session, so its results cannot be delivered to another host.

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

## Current peer and hardware limitations

**Keep polling disabled with the current AI8051U firmware and populated R30.**

- The current ESC application polls a single UART receive register every 50 us,
  while a 500000 baud 8-O-1 character takes 22 us. Continuous CTRL reception is
  not established by the host codec tests.
- The current ESC sends at most one TEL byte per 50 us application tick, so a
  22-byte TEL spans about 1.1 ms. It cannot meet the standard 1 ms superframe.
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

Run `python3 tools/escbus/test_fc.py` for the actual C++ codec, safety, scheduling,
session, provisioning and divider tests with address/undefined-behavior sanitizers.
Run the mirrored contract check from the original checkout with
`python3 tools/escbus/check_sync.py`.
Reconfigure after hwdef edits, then build with the repo-local virtualenv.
When changing a feature macro in hwdef, rebuild all dependent objects: an
incremental build can mix enabled and disabled implementations and fail at link
time. If cleaning removes generated hwdef.h, configure again before building.
UART DMA receive positions must be refreshed through available() before read().
Sample the current time after copying a producer snapshot to prevent an unsigned
age underflow when a concurrent producer publishes between those operations.
Software tests and successful builds do not establish physical bus timing,
actual baud rate, ESC reception, motor operation or electrical compatibility.
No firmware was flashed as part of this implementation.
