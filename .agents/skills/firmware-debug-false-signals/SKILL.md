---
name: firmware-debug-false-signals
description: Use when embedded debugging points at a hardware fault that keeps moving, or when a board "doesn't start" / "hangs in setup" / "loses its peripheral config" despite correct-looking code. Covers the measurement traps that manufacture those symptoms (halting the core, stale symbol addresses, wrong register offsets, truncated flash writes, printf from an ISR) and how to rule each one out before touching the driver.
---

# Firmware: debugging traps that manufacture hardware faults

## Context & Symptoms

- **Failure cue**: a peripheral reads as misconfigured (EN=0, PERIOD=0,
  drive-mode ANALOG) even though the init code plainly ran, or the "cause"
  moves every time you look, or the board appears to sit in `setup()` forever.
- **Trigger scenario**: any bring-up where you inspect a running target
  through a debugger, and where the observed state is what you are trying to
  explain. The tool is inside the measurement loop.

Rule these out **before** writing a driver fix. Each of them produces a
plausible-looking hardware fault from correct firmware.

## The Gotchas (Root Cause)

### 1. Halting the core changes what you are measuring

Reading registers "while halted" is not a snapshot of the running system: the
scheduler is frozen, so counters look stuck, ISRs never run, and PC lands
wherever the halt happened (`Reset_Handler`, `prvIdleTask`, `Default_Handler`
are all common and all meaningless).

- **Do**: read **RAM** (counters, boot markers, TCBs) with a non-intrusive
  attach, and let the target keep running.
- **Don't**: conclude "the tick is frozen" or "it crashed in Reset_Handler"
  from a halted PC. Confirm a stall with a counter that should have advanced.

### 2. Register offsets guessed by hand are usually wrong

SoC register blocks are rarely flat or evenly strided. Reading the wrong
offset returns a plausible value and invents a fault.

- **Do**: compute every offset from the vendor header (`offsetof`, the struct
  definition) or grep the reference manual, and write the offset into your
  probe output so the next reader can check it.
- **Don't**: assume `base + 0x100` for the next block, or that `CFG` is at
  `+0x04`. Two real examples: a PRT `CFG` at **0x44** (0x04 is `OUT_CLR`, so
  a correctly driven port reads as ANALOG), and a channel array at a **0x8000**
  block offset with a 0x40 stride (so channel 16 is at `+0x8400`, not `+0xB00`).

### 3. A truncated flash write looks exactly like "the firmware never starts"

If the debugger link drops mid-program, the tail of the image stays erased and
the CPU runs off into blank flash past the image end. PC then sits on
`Reset_Handler` or in unmapped flash, and the boot marker never moves.

- **Do**: after every flash, sample a handful of addresses across the whole
  image range and compare against the source file. Treat a loader timeout as
  unknown, not as success or failure - it can also time out *after* writing.
- **Don't**: trust the loader's exit status, and don't lower the debug clock
  further hoping it helps. Drop to a reliable clock (e.g. 200 kHz) and
  power-cycle the target when it stops ACKing.

### 4. printf from inside an ISR that feeds the same buffer

Printing an overflow *from the RX ring buffer's own interrupt* re-enters the
driver, appends to the buffer, overruns again, and recurses. The console then
shows interleaved fragments of the warning plus a garbled version of the real
message - and the real message is the one you needed.

- **Do**: count the drop in a statistics field and print it from thread
  context.
- **Don't**: log from the error path of a buffer whose writer is the caller.

### 5. A floating RX pin can drown the console

An unconnected UART RX picks up noise, overflows the ring continuously, and
garbles every log line. Before blaming the logging code, check that RX is
actually driven or pulled.

### 6. An intentional fatal loop hides everything downstream

Many firmwares park in an infinite error loop on a config failure. Every
symptom then looks like "task X never runs" or "my new feature does nothing",
because nothing scheduled runs at all.

- **Do**: find the first milestone marker that never advances, then recover
  the error text (it is usually still on the faulting task's stack) before
  debugging the feature.
- **Don't**: add more logging inside a feature that cannot be reached.

### 7. Stale symbol addresses

`nm` addresses move on almost every build. Reading a stale `.bss` address
returns 0 and reads as "never initialised".

- **Do**: re-run `nm`/`addr2line` against the binary you actually flashed,
  immediately before probing.

## Prescribed Pattern (Solution)

Order of operations for any "peripheral looks broken" report:

```text
1. Re-read the symbol/register addresses from the current build.
2. Verify the flash image is complete (sample + compare, whole range).
3. Read RAM state with the core RUNNING; never trust a halted PC.
4. Find the first boot milestone that does not advance.
5. Recover the real error text (task stack / stats counter), do not guess.
6. Only now read the peripheral registers - and compute offsets from headers.
```

Prefer read-only probes. If a probe must write, put the whole
write-then-observe sequence into **one** debugger command list: issuing each
step as a separate invocation resumes the target in between, and the firmware
undoes your write before the transfer happens.

## Verification

- The counter that "was frozen" advances across two reads.
- A flash-image sample across the full range matches the source file.
- The boot marker reaches the stage you expect, and the error text you
  recovered names a real cause rather than "unknown".
- The probe prints the offsets it used, so a reader can check them against the
  vendor header.

## Anti-pattern checklist

- "It must be the hardware" - have you verified the offsets and the image?
- "It crashed at address X" - from a halted PC, or from a captured frame?
- "The register reads 0" - is 0 the reset value, or the wrong address?
- "My feature never runs" - does the scheduler run at all?

## A diagnostic pin that encodes state as "zero" cannot be distinguished from an undriven pin

Encoding a state value as a duty cycle or blink count is a good instrument, but
the *idle* value must not be the one that also means "the pin is not being
driven at all".

Seen on the AI8051U loader: `P41 = (now_us & 0x3FF) < (state << 7)` was meant to
show the UART parser state as a 1 kHz duty cycle. With `state == 0` (idle) the
duty is 0, so the LED is dark - exactly what a pin still left in its reset input
mode looks like. Two wrong conclusions followed from one dark LED, and the
actual fault (the pin-mode setup had been deleted together with a helper
function) stayed hidden until the idle state was given a non-zero duty.

Rules that would have caught it:

- Give every encoded state a non-zero, distinguishable duty, `(state + 1)`
  rather than `state`.
- After deleting a helper function, grep the register writes it owned: pin mode,
  pull-up and peripheral routing are frequently initialised there and nowhere
  else. `P4M0`/`P4M1` for the LED lived inside `bootloader_hw_led_set()`.
- Confirm the pin actually moves before interpreting the pattern: a scope
  channel reading a flat 0 V while every other channel shows traffic means
  "not driven or no ground", not "state 0".
- Check the probe ground per board. On a multi-MCU ESC board the scope ground
  has to be on that board's GND; a floating reference turns every channel
  except the one driven by the other board into noise near 0 V.

## "No reply" is a hardware claim: prove the return path first

A node that never answers looks identical whether the responder logic is broken
or the wire that carries its answer is broken. Everything downstream of that
question - protocol decoders, session state machines, retransmission policies -
is being debugged against a device that physically cannot speak.

Seen on the AI8051U ESC bring-up: `discover` reported `0 ESC answered` for
several sessions while the request frame was proven on the wire (scope decoding
`B5 EB 52 0F ...`, CRC recomputed and matching `3E07`) and the responder LED
showed the loader alive. The PCB's ESC-to-flight-controller TX trace had been
damaged during earlier probing; once the operator mentioned it, every
observation fitted immediately - including that the ESC's TX pin showed only
traffic coupled from the flight controller's own transmissions.

Cheap rulings to apply *before* diagnosing the answering side:

- **Look for coupling-only traffic.** If the "responder" channel shows exactly
  the same bytes as the requester channel and nothing of its own, the responder
  is silent, not answering slowly.
- **Ask about prior hardware damage**, and whether the board ever answered a
  request of any kind. A board that used to unlock and spin proves the receive
  direction, not the return direction.
- **Test the receive direction alone.** A counter on the receiving node (LED duty
  cycle, spare pin, or a debug UART that does not use the broken net) distinguishes
  "hears nothing" from "hears but does not answer" without needing the return path.
- **Multiplexed diagnostic reports need a time reference you can align.** A
  four-slot duty-cycle report could not be aligned to its slots when the capture
  start phase was unknown; a single value that changes on its own (a counter
  cycling while traffic streams) needs no alignment and is the better instrument.
