# ESC Bus no-motion and apparent RX traffic investigation

## Goal
Diagnose valid nonzero control frames producing no motor response, and establish whether apparent RX traffic is ESC transmission or local coupling. Fix confirmed interrupt-blocking and timeout defects without increasing the user-selected 10% output cap.

## Constraints
- No new nonzero-throttle test or automatic flashing during diagnosis.
- Preserve user-selected 10% duty limit, default DirectApp safety gates and archived firmware.
- Use paired FC / ESC repositories documented in both AGENTS.md files.
- Keep protocol document and golden vector generator mirrored byte-identically.
- Distinguish source facts, host validation, decoded wire frames, operator observations and internal runtime state.

## Acceptance
- [x] Verify current paired source/image identity and last nonzero wire evidence.
- [x] Establish that the P1.6 receiver build has no reachable SBUF transmit path and releases P1.7.
- [x] Establish UART/comparator/commutation interrupt priority ordering from source.
- [x] Identify confirmed blocking code independently of unverified no-motion hypotheses.
- [x] Verify and repair zero-throttle-to-start transition: zero input sets old_routine=1 and allOff; subsequent nonzero input currently skips startMotor when old_routine is 1 but still sets running=1. Regression must prove a first commutation is produced, with output cap unchanged.
- [x] Remove external-RX arming tune's long global-interrupt disable / ISR delay using bounded nonblocking sequencing.
- [x] Prevent the legacy signal-timeout pseudo-reset loop from defeating ESC Bus recovery.
- [x] Add meaningful host/regression checks and build a newly named P1.6 image without replacing archived images.
- [x] Independently inspect critical changes and record source commits, firmware hash, build warnings and remaining hardware checks.

## Findings
- FC source 435dcf208e; HEX SHA256 8055c9c7964267b3da2ee80067ecc61572804b29dc11b2fad082f31385e70d94; full flash readback previously matched 1141288 bytes.
- ESC source 3726ab2 / archive 05fb5fd; receiver HEX SHA256 0e32c987629dcf23e86c1e467b0f65ce7be67de5b6683a7456157f9b131e9b7b. User reports flashing; ESC flash not independently read back.
- Last nonzero test: valid CRC CTRL ARM=1, slots [26,0,0,0,0,0]; operator reported no movement. A valid transmitted ARM permission is not proof of internal ESC armed state.
- P16 RX-only preprocesses out TEL and putchar's SBUF writes. UART ISR reads SBUF, enqueues a byte and clears TI; P1.7 stays high-Z.
- Priorities: commutation TMR0=3, comparator=2, UART1=1, 20kHz TMR4=0. UART can preempt the 20kHz ISR but not comparator/commutation. Actual latency and sustained performance unmeasured.
- C1/C2 decode identical FC CTRL bytes nearly simultaneously; R30 (120 ohm) bridges A/B according to FC netlist. This is coupling/echo evidence, not independent ESC telemetry; populated hardware/actual probe points still need direct confirmation.
- Confirmed defect: playInputTune runs within TMR4 arming code, disables EA, delays 3x100ms, then restores EA. During that interval both UART servicing and foreground parsing stop. TMR3 delay polls a hardware flag and does not inherently need interrupts; permanent deadlock is not established.
- Confirmed legacy-path risk: after bus timeout, main's old signal timeout can still reach NVIC_SystemReset (macro while(1)). Continuous valid CTRL prevents that path; actual timeout occurrence is not established.
- Cell-count rearming hypothesis does not apply to the reviewed bench settings because low_voltage_cut_off is forced to zero.
- Parent source trace: input.c:343..383 zero-input !running sets old_routine=1 and allOff; input.c:299..307 next nonzero running==0 skips startMotor when old_routine=1, yet unconditionally sets running=1. With phase outputs disabled, polling has no initial driven motion. Production-function tests confirm the missed first commutation and pass after repair; reintroducing the original gate fails the first-phase assertion. The operator subsequently confirmed a rotation response on the short trial; smooth sustained operation is not yet established.

## Deliverable and validation

- ESC source commit: `59e887cc6893bb0943c514ff270e81ddb5df5a31`; image archive: `aa98ab5`.
- Variant `escbus_p16_rx_v2`, HEX SHA256 `a0be43789649f1c69bd9d0ab9bf8710443cf7503aff8c67b366617f9041d636e`.
- Keil: 0 errors / 166 warnings, code 18179 bytes. Warnings retained in archived build.log.
- Original 130 protocol checks, production ring tests, actual setInput/startMotor/PeriodElapsedCallback regression, tone boundaries/cancel, negative-start proof passed.
- Static verification 227 checks / 0 failures / 9 warnings; shared protocol/vector sync passed.
- HEX record checksums, reset LJMP and EOF passed; 20923 data bytes in 0xFF0000..0xFF51BA; 96 source file hashes and committed source provenance matched.
- Stop ordering now masks comparator before disabling commutation timer, then clears outputs; pending timer callback returns when disarmed or not running. Independent reviewer confirmed the identified race is closed.
- No output-cap increase, no ESC TEL enable, no new motor command, no flashing. Original P16 image and archived full-speed baseline hashes unchanged.
- Earlier stopped scope capture: 240 TX / 240 RX bytes identical, 15 CRC-valid FC CTRL stopped frames, source=0, no UART errors. No independent ESC response observed. Raw evidence remains in ~/.cache/esc-signal-check/no-motion-rx-check.json; cache is not a durable archive.

## Sustained-operation follow-up

- Operator confirms the flashed file was `escbus_p16_rx_v2` and reports uneven rotation. Image identity is operator-confirmed, not an independent flash readback.
- No TEL request appears in any sampled CTRL (`poll=0`); no ESC-source TEL frame was found. Both P16 archive variants compile out TEL call sites and blocking putchar output. Retain receive-only operation while evaluating commutation.
- UART priority 1 can delay foreground zero-cross polling and the priority-0 20 kHz task, despite not preempting the comparator or TMR0. Comparator priority 2 is explicitly set by `PCMPH=1; PCMP=0` in direct_app.c.
- `escbusAppProcess()` handles up to eight received bytes before the motor polling work, and masks ET4 while handling a completed CTRL, including setInput(). Actual window duration and impact are unmeasured; this is a timing candidate, not an established root cause.
- Runtime polling changeover is initialized to 500 by the active eeprom.c loader; obsolete main.c comments claiming it stays zero must not be used as evidence.
- Sampled consecutive-sequence CTRL start intervals have approximately 1 ms and 2 ms modes, yielding about 580..740 Hz within short windows. Do not claim a measured fixed 1 kHz cadence or continuous coverage of the whole run.
- At the 15 s sample, parent re-decoding gives C1: 191 bytes / 11 valid CTRL / one CRC candidate failure, versus C2: 192 bytes / 12 valid CTRL / zero CRC failures, sequences 30..41 inclusive. The C1 failure is not proof of corruption received by the ESC. Raw waveforms or receiver diagnostics would be needed to locate the error.
- Explicit stop produced flags=0 and all-zero slots, then parameters were restored with no mismatches. The low-battery failsafe message did not end the sampled motor output; the runner also failed the requirement to abort on that critical message. Fix that abort handling before further motor commands.
- Remaining validation: measure receiver/parser execution and motor polling/commutation timing, and correlate them with the mechanical symptom. Do not raise the 10% cap or enable telemetry to obtain these measurements.
- Follow-up evidence cache: ~/.cache/esc-signal-check/sustained-30s-20261112-202742/. No further motion commands or flashing were performed during this audit.
