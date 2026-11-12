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

- [ ] **C-01**: The 10% bench duty ceiling (`BENCH_DUTY_CEILING`) must not be raised. No `DIRECT_APP_BENCH_ALLOW_OVER_10PCT`.
- [ ] **C-02**: `use_sine_start` stays 0; the ESC stays receive-only: no TEL, no printf/SBUF transmit, P1.7 stays high-Z.
- [ ] **C-03**: `modules/` untouched; `ref/` untouched; `tools/escbus/__pycache__/` left alone; no flashing, no device operation, no throttle commands, no power changes.
- [ ] **C-04**: `docs/ESC_BUS_PROTOCOL.md` and `tools/escbus/gen_vectors.py` byte-identical in both repos; `check_sync.py` PASS on both sides.
- [ ] **C-05**: Existing parameter indices are not reused; new FC parameter name <= 16 characters.
- [ ] **C-06**: No runtime format switching; no dual-format auto-unlock on the ESC.
- [ ] **C-07**: Archived images (`ss15hold`, `escbus_p16_rx`, `escbus_p16_rx_v2`, `escbus_p17_rx`) are not overwritten.
- [ ] **C-08**: Default `DirectApp` gates stay closed; BenchRun Define field restored after each build.
- [ ] **C-09**: No claim of a fixed 1 kHz cadence, of jitter root cause, or of bench verification from a build.

## 3. Atomized Acceptance Criteria (Checklist)

### AC1 — compact frame definition (shared contract)
- [ ] **AC1.1**: New sync `B5 EC`, distinct from legacy `B5 EB`.
- [ ] **AC1.2**: Fixed layout `SYNC2 SEQ1 FLAGS1 THR6 CRC16/CCITT-FALSE2` = 12 bytes, 264 us at 22 us/byte 8-O-1.
- [ ] **AC1.3**: CRC covers every semantic field (SEQ, FLAGS, THR[0..5]).
- [ ] **AC1.4**: No POLL field; broadcast only, implicit FC source, six fixed slots.
- [ ] **AC1.5**: 8-bit SEQ kept; ARM/BRAKE/DIR_REV kept at the legacy bit positions; FLAGS reserved bits must be zero or the whole frame is rejected.
- [ ] **AC1.6**: Legacy management extension (PARAM_*, NODE_*, TEL) remains usable in the legacy format, but no mixing may cause arming.

### AC2 — FC side
- [ ] **AC2.1**: Legacy 16-byte CTRL stays the default.
- [ ] **AC2.2**: `SERVO_ESCB_FMT` = 0 legacy / 1 compact; name <= 16 chars; new index; reboot effective.
- [ ] **AC2.3**: Compact forces poll 0.
- [ ] **AC2.4**: No runtime switching; stale queue cannot be decoded in the other format.
- [ ] **AC2.5**: Existing safety preserved: permitted()/stale-output 100 ms/E-stop/hardware safety, bounded 3 s zero-throttle handshake, `stop_outputs()` suppression.

### AC3 — ESC side
- [ ] **AC3.1**: New variant `escbus_p16_rx_v3_compact` accepts only compact CTRL as motor control; no automatic dual-format unlock.
- [ ] **AC3.2**: Old images preserved, not overwritten.
- [ ] **AC3.3**: Bad CRC, illegal flags and noise do not refresh the 100 ms timeout.
- [ ] **AC3.4**: ARM=0 / timeout mask the comparator before stopping ET0 and clearing the bridge; the pending-timer callback guard stays.
- [ ] **AC3.5**: After link loss, re-arming requires zero throttle.
- [ ] **AC3.6**: Duplicate / jumped / wrapped SEQ policy stated explicitly and not weaker than the legacy protection.

### AC4 — parser robustness
- [ ] **AC4.1**: Bounded, no heap, no floating point.
- [ ] **AC4.2**: Correct recovery after arbitrary slices, in-frame SYNC, bad CRC, dropped and inserted bytes, and noise.
- [ ] **AC4.3**: UART ISR only enqueues into the ring; TX/printf never write SBUF; P1.7 stays high-Z.

### AC5 — receive-path timing
- [ ] **AC5.1**: `escbusAppProcess` no longer holds `ET4=0` across parse + handleCtrl; a short byte-only publish is used.
- [ ] **AC5.2**: The 20 kHz tick consumes each published command exactly once.
- [ ] **AC5.3**: No 16/32-bit tearing on shared state; immediate-stop semantics preserved.
- [ ] **AC5.4**: No large parser work added to an ISR; no priority change.
- [ ] **AC5.5**: Any window that cannot be removed safely is recorded as an explicit unmeasured item, not presented as a jitter fix.

### AC6 — cross tests
- [ ] **AC6.1**: FC production encoder and ESC production parser are exercised against shared vectors, not against copied algorithms.
- [ ] **AC6.2**: Coverage: slot boundaries, flags, CRC, wrong format, garbage stream, timeout re-arm, stop-pending, SEQ wrap, duplicate.
- [ ] **AC6.3**: Existing 130 protocol checks, ring tests and motor-state tests retained.
- [ ] **AC6.4**: Default build and feature-off build both compile.

### AC7 — documentation
- [ ] **AC7.1**: Both `docs/ESC_BUS_PROTOCOL.md` copies byte-identical; both `tools/escbus/gen_vectors.py` copies byte-identical; `check_sync.py` PASS from both repos.
- [ ] **AC7.2**: `docs/ESC_BUS_FC.md` and `docs/ESC_BUS_EXTERNAL_RX.md` document mode selection and the paired upgrade.
- [ ] **AC7.3**: Borrowed external code is attributed to its source; documents describe the general design, not a work log.
- [ ] **AC7.4**: `AGENTS.md` files unchanged unless strictly necessary.

### AC8 — build and archive
- [ ] **AC8.1**: FC built with `./build-copter.sh` (no `--configure`, no `clean`; hwdef unchanged).
- [ ] **AC8.2**: ESC new route builder entry; new HEX, log, map and source provenance archived; provenance contains the new header hash.
- [ ] **AC8.3**: Source committed before archiving; archive committed separately; no uncommitted patch in the provenance.
- [ ] **AC8.4**: Default `DirectApp` gate closed, 10% cap retained, old/v2/ss15hold archives unchanged.
- [ ] **AC8.5**: Paired source commits plus ELF/HEX hashes recorded; nothing flashed.

### AC9 — evidence
- [ ] **AC9.1**: Per-AC evidence recorded here.
- [ ] **AC9.2**: Unverified hardware boundaries stated.
- [ ] **AC9.3**: A build is never presented as a bench result.

## 4. Edge Cases & Boundary Conditions

- Compact frame has no node field: only valid for a receive-only node (the ESC never transmits). A transmitting node must use the legacy format.
- R30 couples A and B: the FC hears its own compact broadcast. Compact mode therefore parses no RX at all, and the ESC never transmits, so no self-source rule is needed in compact mode.
- A full 12-byte window that fails validation drops exactly one byte and rescans, so noise cannot step over a real header.
- FLAGS reserved bits set with a valid CRC is a rejection, not a partial apply.
- A duplicate compact frame is a complete state snapshot: re-applying it is idempotent and it does refresh the timeout (the link is alive), but it cannot re-arm a timed-out node because AM32's arming handshake still requires zero input.
- SEQ wrap 255 -> 0 changes nothing on the ESC: the receiver does not filter on SEQ.
- FC format latch happens in the worker thread, so a stored parameter value takes effect only after a reboot.

## 5. Execution & Verification Log

- [ ] Anchor spec written
- [ ] Shared vector generator + protocol document updated, `check_sync.py` PASS
- [ ] FC encoder/parser + parameter + thread latch
- [ ] ESC compact parser + compact-only app path
- [ ] ESC receive-path publish/consume rework
- [ ] Host tests on both sides
- [ ] FC build
- [ ] ESC build + archive
- [ ] Paired commit/hash record
