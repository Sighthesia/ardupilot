# Implementation Plan — Tilted HEXA X Six-DOF Allocator

**Approved design:** `docs/superpowers/specs/2026-11-13-hexa-x-tilted-6dof-design.md` (fb9fa291ad)
**Safety boundary:** software/tests/builds only; no flashing, motor command, arm, or energized hardware.

## Worktree ownership

| Lane | Repository/worktree | Owned files/contracts | Gate |
|---|---|---|---|
| FC allocator | `/home/Sighthesia/.pi/worktrees/hexa-x-6dof/fc` branch `feat/hexa-x-tilted-6dof` | AP_Motors class/factory, allocator and tests, FC frame/node slot mapping | Unit tests, feature-off, dedicated frame build |
| ESC identities | `/home/Sighthesia/.pi/worktrees/hexa-x-6dof/esc` branch `feat/escbus-node-identities` | ESC route builder, per-node compact-only definitions/tests, six uniquely named archives | Builder route tests, strict host tests, six Keil builds/provenance |
| Integration | parent | shared topology/document review, paired hashes, risk/acceptance | Independent reviewers and final audit |

Shared contract: compact CTRL is exactly 12 bytes, slots are ESC Node 1..6, CRC16 unchanged. FC standard HEXA X keeps existing behavior. New allocator is a distinct/default-disabled frame class. ESC images have fixed node address, compact-only RX, no TEL. Existing archives and 10% bench cap remain unchanged.

## Milestones

### 1. FC geometry and pure allocator kernel
- Implement a small, allocation-free, deterministic wrench-to-thrust kernel under `libraries/AP_Motors/`, with explicit six motor positions, unit axes and signed drag torque coefficients.
- Coordinate frame FRD: `r_i=165mm*(cos(theta_i),sin(theta_i),0)`; `e_t=(-sin(theta),cos(theta),0)`; `u_i=e_z*cos30 + sigma_i*e_t*sin30`; `sigma=+1` for nodes 1/3/6 and `-1` for 2/4/5.
- Use force direction `f_i=-T_i*u_i`; torque `r_i×f_i` plus signed reaction torque based on CW/CCW. Unit tests verify exact node/slot/arm/test mapping, equal-thrust lateral-force cancellation, matrix rank, wrench reconstruction for unsaturated requests, saturation bounds and infeasible requests.
- Keep drag coefficient explicit/configurable with an uncalibrated conservative default; never describe yaw authority as calibrated.

### 2. Dedicated default-disabled Copter motor class
- Derive from existing multicopter/matrix foundations only where the call flow and safety invariants are understood. Reuse spool/arming/output lifecycle; do not alter standard `AP_MotorsMatrix` HEXA X.
- Add a dedicated frame class behind a compile-time option default OFF. Register the class and parameter/reporting path in the Copter factory. Feature-off build must compile.
- Consume bounded wrench requests only through a testable allocator seam. This task does not connect navigation or invent new command MAVLink messages. If no safe runtime producer exists, keep the class unavailable/feature-off and expose only the pure allocator API rather than synthesizing arm-time commands.
- Map compact broadcast slots by AP internal motor slot: `[Node1..6] == slots[0..5]`. Motor-test order is separate: `test 1..6 -> node [5,1,4,6,2,3]`.
- Define deterministic control priority under saturation (vertical/roll/pitch first, then yaw, then horizontal translation as recommended default), document it and return per-axis residual/limit flags. Require reviewer acceptance before fixing this priority if it changes expected behavior.

### 3. ESC node identity builder and six images
- Implement `--node1` … `--node6`; each route fixes `ESC_BUS_NODE_ADDRESS` and a unique name, includes Node/motor/arm/spin identity in description/provenance, and accepts only compact CTRL.
- Preserve `--pin16-v3-compact` Node1 route for compatibility and refuse archive overwrite. Test wrong node is ignored, correct node slot is applied, bad CRC does not reset failsafe, ARM0/timeout stop semantics stay unchanged.
- Build six independent Keil HEX images from a committed source tree. Preserve default DirectApp gates, `BENCH_DUTY_CEILING=200`, sine-start OFF, no TEL/printf, P1.7 high impedance. Record each source/protocol hash and image SHA; verify old archives unchanged.

### 4. Integration and validation
- FC: focused allocator test, motor-frame mapping tests, feature-off compile, dedicated copter frame build, standard HEXA X regression.
- ESC: existing strict host suite plus per-node route test; six Keil builds; validate archives and source hashes.
- Re-run shared `tools/escbus/check_sync.py` only if shared protocol files change; do not alter the byte-identical protocol contract for node identity.
- Independent review in each worktree. Resolve all safety/mapping findings before merge.
- Record explicitly that no hardware/SITL/propulsion tuning has occurred. A software implementation/build is not evidence of correct axis direction or safe flight.

## Stop conditions

- If tilt-axis observation convention cannot be translated without ambiguity, stop before enabling the dedicated frame; keep default OFF and request a single static axis-vector/CAD side-view confirmation.
- If the mixer lacks a safe command source, do not wire fictitious six-axis setpoints into Copter; deliver the pure tested allocator only and mark integration blocked.
- If drag coefficient or nonlinear thrust curve is unavailable, keep yaw torque nominal/limited and mark it uncalibrated; no aggressive autonomous flight claims.
- If any archive is already present under a target name, choose a new identity rather than force overwrite.
- Never flash or issue motor commands in this task.
