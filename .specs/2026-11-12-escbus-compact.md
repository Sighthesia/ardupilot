# Spec Contract: ESC Bus 12-byte compact CTRL

- **Created**: 2026-11-12
- **Status**: In Progress
- **Paired repos**:
  - FC `/home/Sighthesia/0_Files/Producing/Hardware/MCU/Infineon/ardupilot`, branch `escbus-bench-verify`, base `21bae2d68b`
  - ESC `/home/Sighthesia/0_Files/Producing/Hardware/MCU/STC32/AI8051U_AM32_ESC`, branch `am32-221-upgrade`, base `aa98ab5`
- **Target files**:
  - FC `libraries/AP_ESCBase/{AP_ESCBase.cpp,AP_ESCBase.h,ESCBase_Protocol.h,tests/test_protocol.cpp}`, `tools/escbus/{gen_vectors.py,test_fc.py}`, `docs/{ESC_BUS_PROTOCOL.md,ESC_BUS_FC.md}`
  - ESC `firmware/Src/{escbus.c,escbus_app.c,main.c}`, `firmware/Inc/{escbus.h,escbus_app.h,escbus_ring.h}`, `firmware/Mcu/8051u/Src/{uart.c,input.c}`, `tools/escbus/{gen_vectors.py,run_host_tests.py,test_motor_state.py}`, `firmware/DirectApp/tools/build_escbus_rx.py`, `docs/{ESC_BUS_PROTOCOL.md,ESC_BUS_EXTERNAL_RX.md}`

## 1. Core Objective

Replace the 16-byte CTRL broadcast (352 us at 8-O-1) with an optional
12-byte fixed compact CTRL (264 us) on both sides, defaulting to the legacy
format, and move the ESC receive path's shared-state updates out of a long
`ET4=0` foreground window into a deterministic 20 kHz tick consume, without
raising the 10% bench duty cap, enabling telemetry, or flashing hardware.

## 2. Hard Constraints & Negative Rules (Non-negotiables)

- [x] **C-01**: The 10% bench duty ceiling (`BENCH_DUTY_CEILING`) must not be raised. No `DIRECT_APP_BENCH_ALLOW_OVER_10PCT`.
- [x] **C-02**: `use_sine_start` stays 0; the ESC stays receive-only: no TEL, no printf/SBUF transmit, P1.7 stays high-Z.
- [x] **C-03**: `modules/` untouched; `ref/` untouched; `tools/escbus/__pycache__/` left alone; no flashing, no device operation, no throttle commands, no power changes.
- [x] **C-04**: `docs/ESC_BUS_PROTOCOL.md` and `tools/escbus/gen_vectors.py` byte-identical in both repos; `check_sync.py` PASS on both sides.
- [x] **C-05**: Existing parameter indices are not reused; new FC parameter name <= 16 characters.
- [x] **C-06**: No runtime format switching; no dual-format auto-unlock on the ESC.
- [x] **C-07**: Archived images (`ss15hold`, `escbus_p16_rx`, `escbus_p16_rx_v2`, `escbus_p17_rx`) are not overwritten.
- [x] **C-08**: Default `DirectApp` gates stay closed; BenchRun Define field restored after each build.
- [x] **C-09**: No claim of a fixed 1 kHz cadence, of jitter root cause, or of bench verification from a build.

## 3. Atomized Acceptance Criteria (Checklist)

### AC1 — compact frame definition (shared contract)
- [x] **AC1.1**: New sync `B5 EC`, distinct from legacy `B5 EB`.
- [x] **AC1.2**: Fixed layout `SYNC2 SEQ1 FLAGS1 THR6 CRC16/CCITT-FALSE2` = 12 bytes, 264 us at 22 us/byte 8-O-1.
- [x] **AC1.3**: CRC covers every semantic field (SEQ, FLAGS, THR[0..5]).
- [x] **AC1.4**: No POLL field; broadcast only, implicit FC source, six fixed slots.
- [x] **AC1.5**: 8-bit SEQ kept; ARM/BRAKE/DIR_REV kept at the legacy bit positions; FLAGS reserved bits must be zero or the whole frame is rejected.
- [ ] **AC1.6**: Legacy management extension (PARAM_*, NODE_*, TEL) remains usable in the legacy format, but no mixing may cause arming. — **not met as stated; the strong-isolation reading is withdrawn.** Enforced only as far as "one parser per node": compact mode enumerates no management type and parses no receive, and a legacy node parses only `B5 EB`. It is *not* frame-origin authentication. Both host suites now pin a production-built legal legacy `PARAM_RSP` (40 bytes, `LEN=32`) whose payload begins with a compact CTRL (ARM, all throttles zero): the FC `CompactParser` and the ESC `escbus_compact_feed` both accept it, because a compact frame has no type/dest/len to check against its container and the CRC only proves those 12 bytes are self-consistent. Sending management frames to a compact CTRL-only node is therefore an unsupported configuration. Whether a 16 byte legacy `CTRL` can itself carry a CRC-valid compact window was not established and is not claimed either way. Arming is still gated by the zero-throttle handshake, so no single foreign frame can arm a node, but an accepted frame is applied as a state snapshot without source authentication. See `docs/ESC_BUS_PROTOCOL.md` §4.2.1.

### AC2 — FC side
- [x] **AC2.1**: Legacy 16-byte CTRL stays the default.
- [x] **AC2.2**: `SERVO_ESCB_FMT` = 0 legacy / 1 compact; name <= 16 chars; new index; reboot effective.
- [x] **AC2.3**: Compact forces poll 0.
- [x] **AC2.4**: No runtime switching; stale queue cannot be decoded in the other format.
- [x] **AC2.5**: Existing safety preserved: permitted()/stale-output 100 ms/E-stop/hardware safety, bounded 3 s zero-throttle handshake, `stop_outputs()` suppression.

### AC3 — ESC side
- [ ] **AC3.1**: New variant `escbus_p16_rx_v3_compact` accepts only compact CTRL as motor control; no automatic dual-format unlock. — deferred to reviewer, and the isolation part of the claim is qualified. The image is compact-only by construction (`ESC_BUS_COMPACT_CTRL=1` instantiates only the compact parser and the map lists the legacy decoder chain as uncalled), and no runtime format switching exists, but that is a build-level fact, not a paired hardware demonstration, and it is not a rejection guarantee for legacy bytes: `test_compact_inside_legacy_mgmt` shows a legal legacy `PARAM_RSP` payload carrying a compact CTRL is accepted. That is still not an unlock, because `escbusAppApplyCtrl` only drops armed and the zero-input handshake plus `directAppMotorEnablePermitted()` remain required.
- [x] **AC3.2**: Old images preserved, not overwritten.
- [x] **AC3.3**: Bad CRC, illegal flags and noise do not refresh the 100 ms timeout.
- [x] **AC3.4**: ARM=0 / timeout mask the comparator before stopping ET0 and clearing the bridge; the pending-timer callback guard stays.
- [x] **AC3.5**: After link loss, re-arming requires zero throttle.
- [x] **AC3.6**: Duplicate / jumped / wrapped SEQ policy stated explicitly and not weaker than the legacy protection.

### AC4 — parser robustness
- [x] **AC4.1**: Bounded, no heap, no floating point.
- [x] **AC4.2**: Correct recovery after arbitrary slices, in-frame SYNC, bad CRC, dropped and inserted bytes, and noise.
- [x] **AC4.3**: UART ISR only enqueues into the ring; TX/printf never write SBUF; P1.7 stays high-Z.

### AC5 — receive-path timing
- [ ] **AC5.1**: `escbusAppProcess` no longer holds `ET4=0` across parse + handleCtrl; a short byte-only publish is used. — **not met, deferred and unmeasured.** `escbusAppProcess` still surrounds `escbusAppHandleCompact` with `ET4=0`. No publish/consume split was introduced, so this is a retained window, not an optimised one.
- [ ] **AC5.2**: The 20 kHz tick consumes each published command exactly once. — **deferred**: there is no published command; the foreground path applies the frame inline under the ET4 mask, so this criterion has no implementation to test.
- [ ] **AC5.3**: No 16/32-bit tearing on shared state; immediate-stop semantics preserved. — deferred: immediate-stop ordering is asserted by `test_motor_state.py`, but tearing on the shared state was not measured.
- [x] **AC5.4**: No large parser work added to an ISR; no priority change.
- [x] **AC5.5**: Any window that cannot be removed safely is recorded as an explicit unmeasured item, not presented as a jitter fix.

### AC6 — cross tests
- [x] **AC6.1**: FC production encoder and ESC production parser are exercised against shared vectors, not against copied algorithms.
- [x] **AC6.2**: Coverage: slot boundaries, flags, CRC, wrong format, garbage stream, timeout re-arm, stop-pending, SEQ wrap, duplicate, and the mixed-format PARAM_RSP case described in AC1.6 (asserted as known behaviour, not as a safety acceptance check).
- [x] **AC6.3**: Existing 130 protocol checks, ring tests and motor-state tests retained.
- [ ] **AC6.4**: Default build and feature-off build both compile. — partially met: the default board build succeeds, and `AP_ESCBase.cpp` plus `SRV_Channels.cpp` compile clean with `-DAP_ESCBASE_ENABLED=0`, but no full feature-off board build was run.

### AC7 — documentation
- [x] **AC7.1**: Both `docs/ESC_BUS_PROTOCOL.md` copies byte-identical; both `tools/escbus/gen_vectors.py` copies byte-identical; `check_sync.py` PASS from both repos.
- [x] **AC7.2**: `docs/ESC_BUS_FC.md` and `docs/ESC_BUS_EXTERNAL_RX.md` document mode selection and the paired upgrade.
- [x] **AC7.3**: Borrowed external code is attributed to its source; documents describe the general design, not a work log.
- [x] **AC7.4**: `AGENTS.md` files unchanged unless strictly necessary.

### AC8 — build and archive
- [x] **AC8.1**: FC built with `./build-copter.sh` (no `--configure`, no `clean`; hwdef unchanged).
- [x] **AC8.2**: ESC new route builder entry; new HEX, log, map and source provenance archived; provenance contains the new header hash.
- [x] **AC8.3**: Source committed before archiving; archive committed separately; no uncommitted patch in the provenance.
- [x] **AC8.4**: Default `DirectApp` gate closed, 10% cap retained, old/v2/ss15hold archives unchanged.
- [x] **AC8.5**: Paired source commits plus ELF/HEX hashes recorded; nothing flashed.

### AC9 — evidence
- [x] **AC9.1**: Per-AC evidence recorded here.
- [x] **AC9.2**: Unverified hardware boundaries stated.
- [x] **AC9.3**: A build is never presented as a bench result.

## 4. Edge Cases & Boundary Conditions

- Compact frame has no node field: only valid for a receive-only node (the ESC never transmits). A transmitting node must use the legacy format.
- R30 couples A and B: the FC hears its own compact broadcast. Compact mode therefore parses no RX at all, and the ESC never transmits, so no self-source rule is needed in compact mode.
- A full 12-byte window that fails validation drops exactly one byte and rescans, so noise cannot step over a real header.
- FLAGS reserved bits set with a valid CRC is a rejection, not a partial apply.
- A duplicate compact frame is a complete state snapshot: re-applying it is idempotent and it does refresh the timeout (the link is alive), but it cannot re-arm a timed-out node because AM32's arming handshake still requires zero input.
- SEQ wrap 255 -> 0 changes nothing on the ESC: the receiver does not filter on SEQ.
- FC format latch happens in the worker thread, so a stored parameter value takes effect only after a reboot.

## 5. Execution & Verification Log

- [x] Anchor spec written
- [x] Shared vector generator + protocol document updated, `check_sync.py` PASS
- [x] FC encoder/parser + parameter + thread latch
- [x] ESC compact parser + compact-only app path
- [ ] ESC receive-path publish/consume rework — not done; the `ET4=0` window is retained (AC5.1/AC5.2)
- [x] Host tests on both sides (FC `test_fc.py` 896 checks at the recorded source commit, 910 after the mixed-format case; ESC `run_host_tests.py --strict` 592 checks at the recorded source commit, 605 after the mixed-format case, `verify_direct_app.py` 227 checks, `test_motor_state.py` pass). The added checks are host tests only; the paired build artifacts and hashes below still come from the source commits listed above.
- [x] FC build (`./build-copter.sh`, incremental, hwdef unchanged)
- [x] ESC build + archive (`escbus_p16_rx_v3_compact`, archive `ffb7014`)
- [x] Paired commit/hash record (`docs/bench/escbus-compact-build.json`)
- [x] Mixed-format boundary pinned by host tests on both sides and scoped in both
      documents (FC `ef41927351`, ESC `73bc498`); provenance records the later
      document revision separately from the build artifacts

Paired record, all build outputs only and nothing flashed:

| side | source | artifact | sha256 |
|---|---|---|---|
| FC | `6bdb3f13dfca3f2d9e9437343092545f7bea277f` | ELF | `5ab64d3f3326e3139bd2c30e9fe33883629dccf54d17f18a5f6d2e30d346a0cb` |
| FC | same | HEX | `591da59d2b433cf6da4347bb7f9256dc418e0fe2c0807439cb12a1cf0d22c04c` |
| ESC | `cd98c4f31683cbfd0a832f99429e9042fd42bd1d` | HEX | `433b7800137f7924eba01114f544712df25828fe53d97f322baa9297eca29e80` |

Not verified by any of the above: flashing, any compact frame on the wire,
ESC arming from a compact CTRL, motor motion, worst-case interrupt latency, or
sustained 500 kbaud throughput. Also not established: whether a 16 byte legacy
CTRL can itself carry a CRC-valid compact window (only the management-payload
case is tested), and the CPU/memory cost of the compact-mode FC not draining
RX while R30 echoes its own transmissions.
