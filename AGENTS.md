# AGENTS.md — ArduPilot agent notes

Personal fork for experimenting with ArduPilot (vehicles fly/drive/dive). Verify APIs/params/MAVLink against source, don't invent them.

## Layout

- Vehicles: `ArduCopter/`, `ArduPlane/`, `Rover/`, `ArduSub/`, `Blimp/`, `AntennaTracker/`, `Tools/AP_Periph/`. Each has `mode_*.cpp`, `Parameters.*`, `GCS_*.cpp`, `wscript` (library list).
- `libraries/AP_<Name>/` shared drivers, `AC_<Name>/` Copter/QuadPlane control, `AR_<Name>/` Rover. Per library: main class, `*_Backend.*`, `*_config.h` feature flags, optional `tests/` + `examples/`.
- HAL: `libraries/AP_HAL/` interface only; `AP_HAL_ChibiOS/`, `AP_HAL_Linux/`, `AP_HAL_SITL/`, `AP_HAL_ESP32/` are backends. Shared code must use HAL (`AP_HAL::millis()/micros()`), never platform-specific calls.
- `Tools/autotest/` SITL suites (`arducopter.py`, `arduplane.py`, `rover.py`, `ardusub.py`, ...), `Tools/scripts/` CI helpers (`allowed_subsystems.py`, `check_branch_conventions.py`, `build_options.py`), `Tools/CodeStyle/astylerc`.
- ChibiOS hwdefs: `libraries/AP_HAL_ChibiOS/hwdef/`.

## Build (waf, from repo root, never with sudo)

```sh
./waf configure --board sitl && ./waf copter   # plane|rover|sub|heli|antennatracker|AP_Periph
./waf --targets tests/test_math                # single unit-test binary
./waf list_boards; ./waf list                   # boards / all targets
./waf check --alltests                          # build + run all unit tests
```

Incremental builds are the norm; don't `clean`/`distclean` unless configure is broken. Binary lands in `build/<board>/bin/`.

## Test

```sh
Tools/autotest/autotest.py build.Copter test.Copter.RTLYaw   # one SITL test (build.<Vehicle> + test.<Suite>.<Method>)
Tools/autotest/autotest.py build.Copter test.Copter           # full vehicle suite (slow, ~hours)
./build/sitl/tests/test_math                                  # run a built gtest directly
```

SITL suites are slow; prefer one focused test plus relevant `libraries/<lib>/tests/`. Python autotest files carry `AP_FLAKE8_CLEAN`.

## C++ style (`Tools/CodeStyle/astylerc`: linux braces, 4 spaces, LF, `add-braces`)

- `#pragma once`, not `#ifndef` guards. Format only changed lines, not whole files.
- Float compares: `is_zero()/is_positive()/is_negative()`; user messages: `GCS_SEND_TEXT()`; time: `AP_HAL::millis()/micros()`.
- Feature code in `#if AP_<FEATURE>_ENABLED` / `#endif // AP_<FEATURE>_ENABLED`; non-trivial flash cost also needs an entry in `Tools/scripts/build_options.py`. Core code must compile with optional features off.
- Check touched files: `python3 Tools/scripts/run_astyle.py` (or `astyle --options=Tools/CodeStyle/astylerc --dry-run <files>`).

## Python style

- `flake8` max-line-length 127 (see `.flake8`); `ruff` line-length 127 with `force-single-line` isort; `black` line-length 120 applies **only** to `libraries/AP_DDS/**` and `Tools/ros2/**`. New files add the `AP_FLAKE8_CLEAN` marker.

## Parameters

Document above each `AP_GROUPINFO` with `// @Param:`, `@DisplayName:`, `@Description:`, `@Values:`/`@Bitmask:`/`@Range:`, `@Units:`, `@User: Standard|Advanced`, `@RebootRequired:` where applicable. Full name ≤16 chars. Never change existing `AP_GROUPINFO` index numbers (breaks stored configs).

## Commits (personal fork, relaxed)

- No enforced convention; `Subsystem: short description` (e.g. `AP_GPS: fix ...`) is optional but handy for history. Merge commits and `fixup!` are fine.
- Reference: `Tools/scripts/allowed_subsystems.py` only matters if cherry-picking upstream.

## Pitfalls (break things, not policy)

- Don't bypass `AP_<FEATURE>_ENABLED` guards, put platform code in shared libs, or change existing param indices (breaks stored configs).
- Don't touch `modules/` (upstream submodules).
- The ESC bus protocol document `docs/ESC_BUS_PROTOCOL.md` is duplicated in the
  AI8051U ESC repo (`STC32/AI8051U_AM32_ESC`). Both copies and both copies of
  `tools/escbus/gen_vectors.py` must stay byte-identical; run
  `python3 tools/escbus/check_sync.py` before committing either.

## ESC bus: state of this side (2026-11)

**The protocol exists as a document and as ESC-side firmware; the flight
controller side is not written.** Nothing here talks to the ESC bus yet.

| item | state |
|---|---|
| `docs/ESC_BUS_PROTOCOL.md` | present, mirrored in the ESC repo |
| `tools/escbus/gen_vectors.py`, `check_sync.py` | present, shared byte-identically |
| `libraries/AP_ESCBase/` | **does not exist** |
| `SerialProtocol_ESCBase = 52` | **not defined**; highest is `AM32Kiss = 51` |
| `SERIAL3_PROTOCOL` default | still `SerialProtocol_AM32Kiss`, 115200 |
| `HAL_WITH_ESC_TELEM` | **not enabled** in hwdef |

So the copter that builds today carries the old one-way AM32 KISS broadcast
(11 bytes, 6 throttle slots, no telemetry, no parameters), not ESC Bus.

When writing `AP_ESCBase`, the points that are easy to get wrong:

- The link is 500000 baud, not the 115200 currently in hwdef. Both ends
  divide that exactly; 460800 and 921600 do not.
- The ESC side currently emits **8-O-1**, not 8N1 (`SCON = 0xD0` selects
  mode 3 and `USARTCR2 = 0x06` enables odd parity). Either call
  `configure_parity(1)` after `begin()`, or change the ESC to mode 1.
  `Infineon::UARTDriver::configure_parity(1)` maps to
  `CY_SCB_UART_PARITY_ODD` and works, but it must come after `begin()`
  because it disables and re-enables the SCB.
- Frames whose `src` equals our own address must be dropped. R30 (120 ohm)
  bridges A and B with the SIT3088 unpopulated, so every node hears itself.
- Telemetry refresh is 6 ms per node (one poll per 1 ms superframe), not
  1 kHz. Throttle still reaches all six every 1 ms.

`SRV_Channels::push()` is the only existing file that needs a line added
(alongside the current `am32kiss.update()`); everything else is a new
library.

## Infineon CYT4BB7 bring-up status (2026-11)

Board: `UluluDriveDayun`, MCU `CYT4BB7CEBQ0AESGS` (Cortex-M7 + CM0+), flash
via Horco CMSIS-DAP (`pyocd -u 134244834153 -t cyt4bb7cee`).

### Goal of the current work

Drive the BMI088 on the IMU daughter board (SPI) plus the IMU heater, and read
the gyro back over the debug UART.

### Netlist facts already verified

From `docs/ref/Netlist_2026-10-11.txt` cross-checked against the datasheet
144-TEQFP pin table and the PDL HSIOM enums, and confirmed at runtime:

- IMU SPI is **SCB9**: `SCLK_IMU=U1.88=P15.2`, `MOSI_IMU=U1.87=P15.1`,
  `MISO_IMU=U1.86=P15.0`. Runtime `HSIOM PRT15 SEL0 = 0x00131313` (sel 19 =
  SCB9 SPI on all three pins).
- BMI088 chip selects have **no SCB9_SELECT alternate function**, so they are
  plain GPIO: `CS_BMI_ACC=U1.117=P20.2`, `CS_BMI_GYRO=U1.116=P20.1`.
  `CS_ICM=U1.112=P19.2` is the ICM42688P, defined but not probed.
- IMU heater is `PWM_HEAT=U1.83=P14.1`, a plain GPIO, active high.
- Debug console is SERIAL0 on SCB0: `DEBUG_TX=U1.3=P0.1`,
  `DEBUG_RX=U1.2=P0.0`. These only reach the `烧录接口` header, not the DAPLink
  CDC or the on-board CH340, so a wire is needed to read them.
- ESC bus A/B is `U1.75=P13.1` / `U1.74=P13.0` on SCB3; U16 is not populated.
  **`R30` (120 Ω) still bridges A to B** even though the RS485 transceiver is
  gone, so each end hears its own transmissions and `B` idles high through
  `R30 -> A -> R2 (4.7 kΩ) -> 3.3V`. Any node implementing the ESC bus protocol
  must drop frames whose `src` equals its own address. See
  `docs/ESC_BUS_PROTOCOL.md` §2.3.
- I2C0 was moved to **SCB5** (`SCL=P7.2`, `SDA=P7.1`) because the netlist puts
  `CS_ICM` on P19.2 and LC302 on P19.0/P19.1.

`libraries/AP_HAL_Infineon/hwdef/scripts/check_ululu_netlist.py` re-checks all
of this against the netlist and rejects any pin claimed by two peripherals.

### Defects found and fixed so far

All were found over SWD and are committed:

1. `-ffat-lto-objects` was enabled while `-flto` is commented out. GCC then
   emits fat objects whose `.init_array` relocations land `0x30..0x160` below
   the real `_GLOBAL__sub_I_*` functions, so `__libc_init_array()` calls into
   the middle of unrelated code. This is why `copter.flightmode` was garbage
   and `Copter::notify_flight_mode()` faulted. Verify with
   `Tools/scripts/ululu_init_array.py`.
2. `cy_flash_srom.c` only calls `NVIC_EnableIRQ(NvicMux3)` when
   `Cy_SysInt_Init()` *fails*, and it succeeds, so every `Cy_Flash_*` call
   blocked forever waiting for a response IPC. `Storage::init()` now enables
   the line itself.
3. The SDK declares `HardFault_Handler`/`UsageFault_Handler` as weak aliases of
   an infinite loop, and the linker never pulled our definitions out of the
   archive. Added `-Wl,-u` plus `libraries/AP_HAL_Infineon/FaultHandler.cpp`,
   which reports the fault straight into the SCB0 TX FIFO.
4. The main task stack was `configMINIMAL_STACK_SIZE * 8` = 1024 words = 4K.
   At fault time PSP was 228 bytes below the top, and the `StaticTask_t` sits
   directly above the stack, so the overflow corrupted `pxTopOfStack`.
   Now 4096 words (16K).
5. `BSP_PRIORITY_TICKTIMER` was `BSP_PRIORITY_BASE - 2` = numeric 1, below
   FreeRTOS `configMAX_SYSCALL_INTERRUPT_PRIORITY` (numeric 3), so the tick
   stayed pending forever. Keep every FreeRTOS-API ISR at or above the syscall
   threshold.
6. `RCOutput::init()` assigned SCB divider 0 to every PWM channel, the same
   divider `Scheduler::init()` claims for the tick timer. A divider feeds one
   peripheral, so PWM stole the tick clock. Each PWM channel now gets its own.
7. `DMA_RingBuffer::offirq()/onirq()` shared a single `irq` field and could not
   nest. `DEV_PRINTF` inside `movetail()` re-enters through the UART driver, so
   `PRIMASK` could latch at 1 and stop every interrupt. `offirq()` now returns
   the saved mask and `onirq()` takes it. `UARTDriver::_write()` also ran
   `ReloadTxDMA()` with interrupts masked, which stalls the transmitter; the
   critical section now covers only the flag test.

### Current blocker

`Config Error: INS: unable to initialise driver`, recovered from the main task
stack (see `ululu_stack_text.py`). `setup()` calls
`AP_BoardConfig::throw_error()`, which is an **intentional infinite loop**, so
the boot marker stops at 12 (`MAIN_TASK_STARTED`) and no `SCHED_TASK` ever
runs. That is why nothing that needs the scheduler - including the WIFI link -
can be exercised until the IMU probe succeeds.

The tick does **not** freeze; `xTickCount` advances normally. The earlier
"frozen tick" report came from halting the core to read it.

### Debugging cautions

- **Do not use `pyocd ... halt` or `write32` to inspect a running target.**
  Both raise a debug event, which shows up as `HFSR.DEBUGVT` and sends the
  firmware into the fault handler. Read-only inspection must use
  `pyocd commander --connect attach -c "core 1" -c "read32 ..."`.
- Symbol addresses move between builds; always re-read them with
  `arm-none-eabi-nm build/UluluDriveDayun/bin/arducopter`.
- The DAPLink CDC path is proven good: writing a marker into the SCB0 TX FIFO
  over SWD shows up on `/dev/ttyACM0`. `Tools/scripts/ululu_txloop_check.py`.
- 655 bytes of real MAVLink (HEARTBEAT, seq `0x42`..`0x50`) were captured once,
  so the console path works when the firmware gets that far.

### Useful scripts (`Tools/scripts/`)

`ululu_boot_diag.py` (interrupt routing + UART DMA handler table),
`ululu_fault_dump.py` (decode the captured exception frame),
`ululu_init_array.py` (verify constructor pointers at runtime),
`ululu_int_route.py` (CPUSS system-interrupt to NvicMux map),
`ululu_txloop_check.py` (prove the debug UART wiring),
`ululu_serial_watch.py` (listen for the boot banner),
`ululu_imu_mavlink.py` / `ululu_imu_stream.py` (decode MAVLink, the latter's
frame builder is verified byte-for-byte against pymavlink).

The real cause of the "frozen tick" was that `NDEBUG` was never defined for
this board, so FreeRTOS `configASSERT()` stayed live and expands to
`CY_HALT()` = `BKPT 1`. Any failed assertion raised `HFSR.DEBUGVT` and parked
the CPU. This also explains the repeated `xTickCount` "freezes": attaching a
debugger, and any assertion, stops the core. Fixed by defining `NDEBUG=1` in
the Infineon flags.

Also note: **`pyocd` halts the core on every connect**, including
`--connect attach`, which re-sets `DHCSR.C_HALT`. Values read while halted
(`xTickCount`, `ISPR0`, any frozen counter) mean nothing. To observe a running
firmware, use the UART; to sample state, expect the core to stop.

Board has **no barometer** (netlist has no SPL06/BMP/MS5611/DPS). hwdef now
sets `HAL_BARO_ALLOW_INIT_NO_BARO`, otherwise AP_Baro aborts with
"Config Error: Baro: unable to initialise driver". Altitude hold is therefore
unavailable on this board.

Current blocker: **`Config Error: INS: unable to initialise driver`**.

- `spibus0._initialised` and `spibus1._initialised` are both **0**, so
  `SPIBus::init()` failed for both buses.
- `SCB9 CTRL` and `SCB8 CTRL` both read `0x0300400F` with `ENABLED (bit31)=0`,
  i.e. the SCB is left disabled.
- `Cy_SCB_SPI_Init()` + `Cy_SCB_SPI_Enable()` run before `xTaskCreate()`, and
  the only `false` return in `SPIBus::init()` is `xTaskCreate() != pdPASS`.
- Suspects, in order: `xTaskCreate` failing (the `*_PROCESS_STACK_SIZE` values
  are passed straight to `xTaskCreate` as *words*, unlike
  `Scheduler::thread_create` which divides by 4 first), or the generated
  `spi_info`/`SPIBuses` tables.

### Incremental build hazard

Changing `hwdef.dat` does **not** rebuild the libraries that consume the
generated macros. `AP_Baro.cpp.3.o` stayed at its old timestamp after a hwdef
edit and the `HAL_BARO_ALLOW_INIT_NO_BARO` change had no effect until the
object was deleted by hand. After editing hwdef, remove the affected objects
(e.g. `rm build/UluluDriveDayun/libraries/AP_Baro/AP_Baro.cpp.*.o`) or do a
full rebuild.

### Flashing reliability

SWD drops out (`SWD/JTAG communication failure (Unexpected ACK '5')`) at the
default clock, especially after the core has been left halted or locked up.
Flash at `-f 500k` or `-f 200k`; `pyocd cmd -c "reset halt"` recovers a target
that no longer responds.

### SPI clock ordering fix (verified)

`SPIBus::init()` used to call `Cy_SCB_SPI_Init()` **before** configuring the
peripheral clock. An SCB with no clock does not latch configuration writes, so
`SCB_CTRL` stayed at its reset value and the bus never worked. The failure was
silent: the return value was ignored and `CY_ASSERT_L2/L3` compile to nothing
under `NDEBUG`.

Order is now `infineon_init_clock()` -> `Cy_SCB_SPI_Init()` -> `Cy_SCB_SPI_Enable()`.
After the fix:

```
SCB9_CTRL     = 0x81000007   (EN=1, MODE=SPI, OVS=7)
SCB9 SPI_CTRL = 0x8000001D   (master, Motorola, SCLK mode 3, SSEL continuous)
SCB8_CTRL     = 0x81000009
HSIOM PRT15   = 0x00131313   (P15.0/1/2 all sel 19 = SCB9 SPI MISO/MOSI/CLK)
GPIO PRT20 OUT= 0x06         (P20.1/P20.2 chip selects both high = deselected)
```

### Register offset traps

Almost every register in this bring-up has an offset that does not match the
obvious guess. Reading the wrong one produces a plausible-looking value and
sends you chasing a non-existent hardware fault, so decode these with the real
header rather than by hand:

| what | offset | trap |
|---|---|---|
| `SCB_SPI_CTRL` | SCB + **0x20** | not 0x100; 0x100 reads zero and looks like "SPI not configured" |
| `SCB_SPI_STATUS` | SCB + 0x24 | same block, not 0x104 |
| `TCPWM_CNT_PERIOD` | counter + **0x20** | 0x40 is `TR_CMD`; reading 0x40 gave "PERIOD = 0" and a false "tick frozen" |
| `GPIO_PRT.CFG` | PRT + **0x44** | 0x04 is `OUT_CLR`; reading 0x04 made a correctly driven port look ANALOG |
| `GPIO_PRT.IN` | PRT + 0x10 | |
| `GPIO_PRT15` base | **0x40310780** | not 0x403100F0; stride is 0x80 and the index is the base |
| DW1 channel n | **0x40298000 + 0x40*n** | the array sits at 0x8000, so ch16 is 0x40298400, not 0x40290b00 |

`infineon_spi_def_t` is 84 bytes: `scb`@0x30, `prescaler`@0x38, `clock_div`@0x40,
`irq_num`@0x44, `mode`@0x50.

`BootMarker.cpp` still carries the wrong PRT constants for its SPI snapshot
(`0x40310044` for CFG, `0x403100F0` for PRT15), so snapshot slots 0..2 are
meaningless. Either fix them or ignore those columns.

### Clock enum "mismatch" was a false lead (withdrawn)

An earlier version of this file claimed `PCLK_SCB<n>_CLOCK` had to come from
`tviibh16m_config.h` (SCB9 = 0x0127) rather than `xmc7100_config.h` (0x0121),
and added `cyt4bb7_clk_fix.h` to override them.

That was wrong. With the override applied SERIAL0 stopped working entirely:
`SCB0_CTRL` still showed UART mode, but the TX FIFO never drained and the
board went silent on the console. Both config headers document the same enum
as `scb[n].clock`, so the XMC7100 table is the correct one for this part. The
override has been removed; do not reintroduce it.

What the episode did establish: `CY_ASSERT_L2/L3` compile to nothing under
`NDEBUG`, so `infineon_init_clock()` reports success even when every one of its
four steps fails. If a peripheral turns out to have no clock, that function is
where to look - but confirm it by reading the divider assignment back, not by
swapping enum tables.

### SPI bus state (verified healthy)

An earlier version of this file reported a clobber during `setup()` and a
table of snapshot values. That conclusion came from reads through the wrong
PRT15 base address (see the offset table above) and is withdrawn. What holds,
measured at the correct addresses while the firmware runs:

```
SCB9_CTRL   = 0x81000007   (EN=1, SPI mode)
SCB8_CTRL   = 0x81000009
SCB7_CTRL   = 0x81000003
HSIOM PRT15 = 0x00131313   (P15.0/1/2 on SCB9 SPI, sel 19)
PRT15 CFG   = 0x00000668   (P15.0 HIGHZ, P15.1/P15.2 STRONG)
PRT15 OUT   = 0x00000004   (SCLK idle high)
spibus0/1/2._initialised = 1
```

So the SPI bus layer is healthy and nothing clobbers it. The IMU failure is
above it, in the BMI088 probe.

### IMU probe fails before it reaches the bus

The board may simply not have a working BMI088 on the SPI bus. Confirmed on the
netlist:

- `'CS_BMI_ACC' ; 双IMU小板_FPC.14 U1.117` -> P20.2
- `'CS_BMI_GYRO'; 双IMU小板_FPC.13 U1.116` -> P20.1
- `'MISO_IMU'   ; 双IMU小板_FPC.6  U1.86`  -> P15.0
- `'MOSI_IMU'   ; RN1.1 U1.87`             -> P15.1 (through resistor network RN1)
- `'SCLK_IMU'   ; RN1.2 U1.88`             -> P15.2 (through RN1)

The IMU daughter board is powered from `5V` through fuse F1
(`'$3N126' ; 双IMU小板_FPC.1 双IMU小板_FPC.2 ... F1.2`), so firmware does not
gate it. `EXT_PS_CTL0` (P22.1, ball 131) and `DRV_VOUT` (P8.3, ball 130) are
the **core** external regulator control signals from the datasheet, not an IMU
power enable — that was a wrong lead.

What is measured now: `PRT15 CFG = 0x668` and `OUT = 0x04`, so SCK and MOSI
are driven and idle as expected. `PRT20 CFG = 0x000` and `OUT = 0x06`, i.e.
**P20.1/P20.2 are still in ANALOG mode**, so the two chip selects are never
driven at all - the `SPIDevice` constructor that would configure them
(`cs_gpio == true`, confirmed in `spi_dev_bmi088_a`) evidently never ran, which
means `get_device("bmi088_a")` returned null and `probe()` bailed out on its
first line. That is the next thing to chase, not the wiring.

`xFreeBytesRemaining` was 158 KB at the time, so a failed `NEW_NOTHROW` is
unlikely; check the name/busid match in `SPIDeviceManager::get_device_ptr()`
instead.

### FIFO clear is bit16, not a value of 2

`TX_FIFO_CTRL` and `RX_FIFO_CTRL` clear their FIFO with **bit 16**
(`0x00010000`). Writing `0x2` sets only the trigger level and clears nothing,
so a probe that "clears" with 0x2 keeps reading stale bytes from earlier
transfers. This produced a long false trail: the RX FIFO appeared to hold
`0x00` for every byte, which looked like MISO stuck low, when in fact nothing
had been read at all. With `0x10000` the FIFO really empties and an idle bus
reads back `0xFF`, which is what a deasserted chip select should look like.

### Only the accelerometer's chip select gets configured

`AP_InertialSensor_BMI088::probe()` evaluates its arguments left to right:

```cpp
AP_InertialSensor_BMI088::probe(*this,
    hal.spi->get_device("bmi088_a"),
    hal.spi->get_device("bmi088_g"), ...)
```

`SPIDevice`'s constructor is what drives a GPIO chip select high. So if the
accel probe bails out early, `get_device("bmi088_g")` is never evaluated, its
constructor never runs, and P20.1 is left at whatever reset state it had. Seen
directly: `PRT20_CFG = 0x660`, i.e. P20.2 is `STRONG_IN_OFF` but P20.1 is
`HIGHZ`. A `HIGHZ` pin cannot pull the gyro chip select low, so the gyro can
never answer. Treat `P20.1 == HIGHZ` as proof that the accel probe failed
before it got as far as the gyro.

Note this also means `PRT20_CFG == 0` (nothing configured at all) tells you the
IMU probe never ran — which is what happens when `hwdef.dat` has no `"IMU"`
section and the backend is not even linked in.

### hwdef.dat edits are not picked up by a plain rebuild

Beyond needing `waf configure`, note that an in-progress edit to `hwdef.dat`
can leave the tree in a confusing state: if another session removed the `"IMU"`
section and you restore it with `git checkout`, the generated `hwdef.h` still
reflects the removed version until you re-run `configure`. Symptom:
`arm-none-eabi-nm ... | grep AP_InertialSensor_BMI088` returns nothing, and
`PRT20_CFG` reads 0 at run time. Always re-run `configure` after touching
`hwdef.dat`, then confirm the backend symbols are present in the binary.

### SWD drops out

`SWD/JTAG communication failure (Unexpected ACK '5'/'6' or No ACK)` happens
often; `pyocd list` still shows the probe, so it is the target side. Use
`-f 200k` for every pyocd invocation. If the target stops answering even at
that clock, **power-cycle the board** (battery and USB) - and note that a
mid-transfer failure shows up as a **truncated flash write**, which looks
exactly like a firmware that never starts. Verify after flashing.

### hwdef.dat changes need a re-configure

`generate_hwdef()` runs during `waf configure`, not during the build. Deleting
`build/<board>/hwdef.h` and rebuilding does **not** regenerate it, and the
build then fails with `fatal error: hwdef.h: No such file or directory`. Run
`./waf configure --board UluluDriveDayun --disable-Werror` after editing
`hwdef.dat`.

### MISO needs the internal pull-up (root cause of the IMU failure)

The IMU daughter board has **no external pull-up on MISO_IMU**. With the pin
configured as `CY_GPIO_DM_HIGHZ` the line floats: it drifts on leakage, picks
up a ~10 ns glitch from every SCLK edge through crosstalk, and the SPI block
samples that drift instead of a defined level. Every CHIPID read returned
garbage.

`Cy_GPIO_Pin_FastInit(..., CY_GPIO_DM_PULLUP, 0, hsiom)` on MISO fixes it:
drive mode 2 (resistive pull-up) with the input buffer enabled. The sensor's
push-pull output overrides the pull-up while it drives; the pull-up holds the
line high whenever the sensor releases it. The scope decoder then shows the
full probe sequence - MOSI 0x80 answered by MISO 0x1E (accel CHIPID) on both
the dummy and the real read - and the firmware reaches the main loop
(`infineon_boot_marker` = 15) for the first time.

After the sensor releases MISO the line charges back up through the internal
pull-up with an RC time constant of a few microseconds. That slow exponential
ramp on the scope between transfers is normal and harmless; sampling only
happens while the sensor drives the line.

### CAT1C GPIO CFG register: four bits per pin

`GPIO_PRT_CFG` packs each pin as **four bits on a stride of four**:
bits 4n+0..2 are the drive mode, bit 4n+3 is `IN_EN` (input buffer enable).
So `CY_GPIO_DM_PULLUP` (0xA = 0b1010) means drive mode 2 with the input buffer
on. Decode with the `GPIO_PRT_CFG_DRIVE_MODE<n>_Pos` values from
`cyip_gpio_v3.h` (0, 4, 8, ...) and read bit 4n+3 separately; a naive
three-bit mental model makes the fields look overlapping and the decoded
values make no sense.

### Debugging probes

`Tools/scripts/ululu_spi_chipid.py` performs a whole CHIPID read inside a
single pyocd command list, because issuing each step as a separate invocation
lets the firmware resume between them and undo whatever was written.
`ululu_spi_cs_probe.py` does the same with the chip-select drive modes forced.
Both read the FIFO status from the correct offsets: `TX_FIFO_STATUS` 0x208,
`RX_FIFO_STATUS` 0x308, `TX_FIFO_WR` 0x240, `RX_FIFO_RD` 0x340. Reading 0x2C or
0x30 for FIFO status returns `SPI_RX_CTRL` and reserved space and proves
nothing.

Added later, all read-only so they do not perturb a running firmware:

- `ululu_wifi_regs.py` - SCB7 control/status, HSIOM PRT2, the WIFI_INT/RST
  GPIO configuration and the PERI clock divider assignment.
- `ululu_console_dma_probe.py` - SCB0 plus its DW1 RX/TX channels.
- `ululu_task_probe.py` - the running task's TCB and its saved call stack,
  decoded to symbols. Use this instead of sampling PC.
- `ululu_stack_text.py` - printable runs on the main task stack; this is how
  `Config Error: INS: unable to initialise driver` was recovered without a
  console.

## WIFI SPI module (SCB7)

### The console is unreliable for its own reason

`DEBUG_RX` (P0.0) floats when nothing is wired to the `烧录接口` header, so
the DMA RX ring buffer overflows continuously. That used to print
`UART overflow!` **from inside its own RX interrupt**, re-entering the UART
driver and garbling every log line. The print is gone now (counted in
`_rx_stats_dropped_bytes` instead), but a floating RX pin will still fill the
ring with noise; wire the header or expect junk on the console.

### Boot-time probe so a module fault cannot hide behind a board fault

`WiFiDriver::boot_probe()` is called from `AP_Vehicle::setup()` right after
`load_parameters()`, before the peripheral init that can park in
`throw_error()`. It marks `INFINEON_BOOT_WIFI_SPI_BUS` (16),
`..._MODULE_RESET` (17) and `..._LINK` (18) so a wiring fault can be told
apart from a network fault. It does nothing while `WIFI_ENABLE` is 0, which is
the default.

### Reading the boot marker: the address moves

`infineon_boot_marker` is in `.bss` and changes address on almost every build.
Re-read it with
`arm-none-eabi-nm build/UluluDriveDayun/bin/arducopter | grep infineon_boot_marker`
before using it. Reading a stale address returns 0 and looks like "firmware
never started".

### halting perturbs what you are measuring

`pyocd ... halt` plus `reg pc` frequently lands on `Reset_Handler` or inside
`prvIdleTask` purely because of where the halt landed, and `--connect attach`
still halts. Read **RAM** (counters, markers, TCBs) instead of PC whenever the
question is "what is the firmware doing". `Tools/scripts/ululu_task_probe.py`
decodes the current task and its saved call stack from RAM only.

### AP_Param constraints that bite when adding a driver's parameters

- No string type exists anywhere in the tree, so text is a byte array
  terminated by 0 (see `WiFiDriver`, `WIFI_SSID0..31`).
- A nested group has 6 index bits, but **index 0 is reinterpreted as 63**,
  so a nested table can hold at most 63 entries with indices 1..63. A 64-entry
  table fails `check_var_info()` with
  `Duplicate group idx 63 for <last>`.
- A group's `@Path:` file must be listed, and the parameters are visible as
  `<PREFIX><GROUP>_<NAME>`; `WIFI_PASS_PW1` comes from
  `AP_SUBGROUPINFO(params.password, "PASS_", 34, ...)`.

### pyocd build prerequisite

### Build prerequisite: empy/pexpect, and where they live

`Tools/AP_Periph/wscript` imports `em`/`pexpect` at *parse* time, so the whole
build fails with "you need to install empy" even for `--target copter`.
`PYTHON=... ./waf` does not work because `waf` re-execs
`modules/waf/waf-light` with its own interpreter.

**Use `./build-copter.sh`.** It runs waf through a repo-local `.venv`
(`.gitignore` already covers `.venv`) that holds `empy==3.3.4` and `pexpect`:

```sh
./build-copter.sh              # incremental, ~4 s
./build-copter.sh --configure  # REQUIRED after editing hwdef.dat
./build-copter.sh clean        # full rebuild
```

`--configure` is a separate flag because `generate_hwdef()` only runs during
configure; an ordinary rebuild silently reuses the stale `hwdef.h`.

Earlier notes here pointed at `/tmp/apvenv`, which does not survive a reboot
and is not reproducible from the repo. Do not reintroduce a `/tmp` path.

On an Arch host the system Python is PEP 668 protected, so
`pip install --user` is refused and `--break-system-packages` would put
empy 3.3.4 into the distro's site-packages. The repo-local venv avoids both.

### pyocd reset needs `-c "core 1"`: it is a core-selection bug, not a hardware fault

Earlier notes here said a soft reset never restarts this board and that only a
power cycle works. **That was wrong.** The reset works; the core selection did
not.

CYT4BB7 has three cores and the probe exposes them as separate AHB-APs:

| core | AHB-AP | default reset sequence |
|---|---|---|
| CM0+ | 1 | `ResetSystem` (AIRCR SYSRESETREQ, whole device) |
| CM7-0 | 2 | `ResetProcessor` (AIRCR VECTRESET) |
| CM7-1 | 3 | `ResetProcessor` |

pyOCD defaults to `primary_core=0`, and in AHB-AP order that is **CM0+**, not
CM7. Its default connect mode is `halt`, which halts *every* discovered core,
while `go` resumes *only the selected one*. So `-c reset -c go` reset the
device, halted CM7-0, and resumed CM0+ - leaving the application core parked.

The symptom is convincing enough to be mistaken for dead hardware: the boot
marker stays 0, `.ramVectors` (0x28004000) stays 0 because the copy never ran,
and peripheral reads look empty. `DHCSR` (0xE000EDF0) shows the truth:
`S_SLEEP=1`, `S_HALT=0`, `S_LOCKUP=0` - the core is sleeping in the idle loop,
not faulted. `SRSS.RES_CAUSE` (0x40261800) does gain `RESET_SOFT` (bit4) after
the reset, so the reset really was delivered.

Use this and it works, no power cycle needed:

```sh
pyocd cmd -u <probe> -t cyt4bb7cee -f 8m --connect attach -c "core 1" -c "reset" -c "go"
```

Then `.ramVectors` reads 0x28090000 and the boot marker advances to 12 and on
to 15. Any script that resets this board must select core 1 first;
`ululu_boot_diag.py` and `ululu_imu_mavlink.py` already do.

What remains true: a **truncated flash write** still looks exactly like a
firmware that never starts, so verify the image after flashing. And SWD still
drops out at high clock rates - use `-f 8m`, falling back to `-f 200k`.

### Every SCB needs its own clock divider, and the 8-bit ones run out

`PERI_PCLK` gives each peripheral instance a `CLOCK_CTL[inst]` field that
selects a divider *number*, not a divider of its own. The divider hardware is
shared, so two peripherals pointing at the same number get the same rate and
whichever one configures it last wins.

This bit the WIFI bus: hwdef gave SCB2 (UART1) and SCB7 (WIFI SPI) the same
`DIVIDER: 5`. `UARTDriver::begin()` writes `PERIPHERAL_CLOCK/baud/8`, which at
115200 baud from the 100 MHz HF2 clock is 108, so every boot overwrote the SPI
divider:

```
PERI_PCLK DIV_8_CTL[5] expected 0x9F01 (hwdef clock_div 159)
                       actual   0x6C01 (108, the UART rate)
```

SERIAL1 has no protocol assigned on this board and should never have been
configured, but the divider is written anyway. Measured consequence: the WIFI
bus ran at 0.37 MHz instead of the intended rate, and the module answered with
zeros where a hand-set 1.6 MHz produced a valid 0x81.

There are only eight 8-bit dividers per group, and this board already spends
them on SCB0, SCB2, SCB3, SCB4, SCB5, SCB8, SCB9 plus divider 0 for the TCPWM
tick, so they cannot all be exclusive. Use the 16-bit dividers
(`CY_SYSCLK_DIV_16_BIT`, `DIV_16_CTL`, 256 of them, 16-bit resolution) for any
peripheral added from now on rather than reshuffling the 8-bit pool.

Also note `CY_ASSERT` compiles to nothing under `NDEBUG=1`, so
`infineon_init_clock()` reports success even when every one of its four steps
fails and the divider silently keeps whatever value it had.

### The WIFI parameter group needs AP_SUBGROUPPTR, not AP_SUBGROUPINFO

The driver object lives in the HAL, because the SERIAL6 slot has to be filled
during global construction, long before any vehicle exists. AP_Vehicle
therefore holds a pointer, registered with AP_SUBGROUPPTR and bound at the top
of setup() before load_parameters().

AP_SUBGROUPINFO cannot be used for this: it takes __builtin_offsetof of the
member, so a reference or a separate object puts every WIFI_* parameter
somewhere other than the live driver. The symptom is a parameter that reads
back as set over MAVLink while the driver behaves as if it were zero, because
there really are two objects.

The scheduler table has the same trap: SCHED_TASK_CLASS captures its argument
during static initialisation, so binding `vehicle.wifi` there captures a null
pointer and update() is silently never called. Bind the static member instance
directly instead.

### WIFI module: init() fails at SetWiFiInfo, the reply header reads back as zero

An earlier version of this file claimed the WIFI link was verified end to end.
That is withdrawn, and the way it was wrong is worth recording because the
evidence looked convincing.

The claim was "SERIAL6 emits a valid MAVLink2 HEARTBEAT stream, confirmed by
decoding what comes out of the debug UART". Those two halves contradict each
other: the debug UART is SERIAL0, and hwdef sets
`DEFAULT_SERIAL0_PROTOCOL = SerialProtocol_MAVLink2`. So SERIAL0 produces that
HEARTBEAT on its own, with no WIFI module fitted at all. Nothing in that
capture can distinguish SERIAL0 from SERIAL6, so it proved nothing.

The check that would have settled it was already in the tree: `boot_probe()`
only sets `INFINEON_BOOT_WIFI_LINK` (18) if `connect()` returns true, and
`connect()` requires `init()` to succeed, which requires `SetWiFiInfo` to be
answered with `ReplyOK`. Reading the boot marker after a boot with
`WIFIENABLE=1` shows 15 (main loop) and never 18 - the link was never up. A
marker that is asserted only on real success is worth more than a byte stream
that can come from another port.

What is measured now, with the laptop hotspot as the access point:

- the module was once seen to **join**: the hotspot handed it `10.42.0.234`
  over DHCP and the ARP entry was REACHABLE. This is a single observation that
  has **not** been reproduced, and it cannot currently be re-checked because
  the hotspot is off. Treat it as a lead, not as established fact - in
  particular it does not show the module acted on the *SSID we sent*, only
  that something associated at some point.
- `WiFiSPI::init()` still reports failure, because `set_parameter()` requires
  the reply command to be `ReplyOK` and the reply header comes back as **0**
  (command 0, length 0)

So the command reaches the module and the module acts on it, but nothing
appears on MISO. This is the same signature the BMI088 showed before its
pull-up was added, so the next step is a scope on the WIFI bus rather than
more register reading.

`infineon_wifi_diag` (see `BootMarker.h`) records how far the bring-up got and
the raw reply header of the rejected command, so one RAM read after boot tells
the two failure modes apart:

```
[0] 1 reset failed  2 reset ok  3 SetWiFiInfo rejected
    4 joined  5 SetSocketInfo rejected  6 socket configured
[1..3] GetVersion / GetMacAddr / GetIPAddr answered (1) or not (0)
[4] init() completed
[5] raw reply header, command<<16 | length, 0xDEAD if read_reply() failed
```

SCB7 itself is configured correctly, so do not go looking there first:

```
SCB7_CTRL     = 0x81000003   (EN=1, MODE=SPI, OVS=3 for prescaler 4)
SCB7 SPI_CTRL = 0x8000001D   (master, Motorola, SCLK mode 3, SSEL continuous)
HSIOM PRT2    = 0x00131313   (P2.0/1/2 sel 19 = SCB7 SPI, P2.3 sel 0 = GPIO)
PRT2_CFG      = 0x0000666A   (MISO PULLUP+IN_EN, MOSI/SCK/SS strong)
```

### Parameter names for a subgroup have no separator

`AP_SUBGROUPINFO(wifi, "WIFI", 34, ...)` plus `AP_GROUPINFO("ENABLE", ...)`
produces **`WIFIENABLE`**, not `WIFI_ENABLE`. Same for `WIFISSID0..31`,
`WIFIIP0..3`, `WIFIPORT`, `WIFILOCAL_PORT`.

The nested password table is indexed **`PW1..PW63`, there is no `PW0`**: a
nested group has six index bits and index 0 is reinterpreted as 63, so the
first entry is 1.

A group carrying `AP_PARAM_FLAG_ENABLE` (here `WIFIENABLE`) hides all of its
children until it is set to 1, so enable it first or every child write is
rejected with no obvious reason.

## MT9V034 camera: SCCB works, PCLK cannot reach a TCPWM counter

### What is verified

- SCCB (the camera's I2C-like control bus) is bit-banged on P17.1 = SCL and
  P17.2 = SDA. The slave is at 7-bit address **0x5C**.
- `sccb_write_byte()` puts its argument on the wire unchanged, so the address
  constant must already be shifted. Writing `0x5C` into a call that shifts
  again sends the wrong address; the earlier `0x2E` value was equally wrong.
  An address scan over all 7-bit addresses found exactly one responder and is
  what settled this.
- On this part `CY_GPIO_DM_PULLUP` only lets the internal pull-up act while
  the pin's OUT bit is 1. Releasing an SCCB line by changing CFG alone leaves
  OUT at 0, so SDA reads low for the whole transfer, every read bit comes back
  0, and the ninth-clock sample looks like an ACK. `sccb_sda_release()` and
  `sccb_scl_release()` must therefore also set OUT.
- The module is **not** a bare MT9V034 register map. A 16-bit register write
  is two separate transactions: high byte to the register, low byte to
  **0xF0**. `0xFE = 0xBEEF` unlocks before a configuration block and
  `0xFE = 0xDEAF` locks only the read-mode registers afterwards. Without the
  unlock the module acknowledges writes and discards them.
- With the module protocol in place the sensor configures correctly and reads
  back exactly what was written: row size 120, column size 188, read mode
  `0x000B`, horizontal blanking 516, shutter 120, chip ID `0x1324` after the
  soft reset.

### Lowest PCLK

Datasheet p.27-28: PIXCLK is a nominally inverted copy of SYSCLK (26.66 MHz
default), and column binning 2 or 4 (`R0x0D` bit 2 or bit 3) slows it to one
half or one quarter. Row binning (bit 0/1) does not change PIXCLK but halves
or quarters the row count and raises the frame rate. Bits 4 and 5 are row and
column flip.

`R0x0D = 0x000B` gives column bin 4 (PIXCLK 6.67 MHz, the slowest available)
plus row bin 4 and row bin 2. This is confirmed on hardware: P6.5 carries a
6.67 MHz waveform.

### P6.5 does reach the pin, but not any counter

Measured with the sensor configured and PCLK at 6.67 MHz:

- `PRT6.IN` bit 5 toggles between 0 and 1 with HSIOM left at 10, so the pixel
  clock really is present on the pin.
- A full sweep of all **256** `COUNT_SEL` values leaves TCPWM0 counter 6 at
  zero. The counter itself is proven alive by a logic-1 self-test (20024
  counts) and by a counter-40 control running through the same sequence
  (3392 -> 6814).

So the pin is fine and the counter is fine; the one-to-one count input
`tr_one_cnt_in[6]` is what does not work. Note the SDK's
`CY_TCPWM_INPUT_TRIG(n) = n + TCPWM_TR_ONE_CNT_NR + 2` gives 11 for n = 6,
but `TCPWM_TR_ONE_CNT_NR` is 3 while the package pin map lists
`tr_one_cnt_in` indices up to 1558, so the macro addresses `tr_all_cnt_in[9]`
instead. `tr_one_cnt_in[]` also appears only as a trigger-matrix *destination*
in `xmc7100_config.h` (72 entries, none as a source), so it cannot be routed
through `Cy_TrigMux_Connect` either.

### Two measurement traps that produced false results

- **TCPWM counter mode never starts a counter on this part.**
  `Cy_TCPWM_Counter_Init()` + `Enable()` leaves CTRL with ENABLED set and the
  counter frozen, for every counter tried including ones no driver owns. The
  same counter configured with `Cy_TCPWM_PWM_Init()` runs immediately. All
  probe counters now use PWM mode.
- **Only dividers 0..7 exist in this PERI clock group.** Writes to
  `DIV_8_CTL[8]` and above read back as zero. Divider 6 also produced a frozen
  counter while divider 7 worked, so the probe uses 7.
  `Cy_SysClk_PeriPclkAssignDivider()` only writes `CLOCK_CTL`; the divider's
  own `DIV_8_CTL` EN bit must be set separately.

### Frame valid never pulses

P6.6 (FRAME_VALID) sits high permanently, confirmed with a scope across about
seven frame periods, even with every datasheet-recommended register applied
(`R0x20`/`R0x13`/`R0x24`/`R0x2B`/`R0x2F`, vertical blanking 4, horizontal
blanking 516, shutter 120). PCLK runs at 6.67 MHz and P18 shows activity, so
the sensor is streaming; only FV is missing.

The MT9V034 output-enable pin (28) and STANDBY pin (33) are not routed on
this module's FPC connector, so neither explains it. With FV unavailable, a
frame boundary has to be inferred from PCLK counting rather than from P6.6.

### Probe report

`Tools/scripts/ululu_camera_probe.py` reads `Infineon::MT9V034Capture::_report`
over SWD. Keep its `FIELDS` list in step with the `Report` struct - a missing
entry shifts every later field and the script reports nonsense instead of
failing. `run_probe()` runs after `scheduler->init()`, so the tick and the
peripheral clocks are already running when it measures.

### CPU polling P18 is a dead end on this module

`poll_capture()` reads `PRT18.IN` from the CPU, because with no count input
and no frame valid there is nothing to trigger a hardware capture.

Two things were learned, and the second one matters more:

- **Keep the sampling loop empty.** The first version did the `DWT->CYCCNT`
  window check, a bounds check and the running statistics inside the loop.
  That cost about 305 CPU cycles per sample and measured 0.82 MHz - eight
  times slower than the 6.67 MHz pixel clock, so it aliased. Moving all of
  that out of the loop brought it to 6666 kHz.
- **A sampling rate equal to the pixel clock is aliasing, not oversampling.**
  6666 kHz against a 6670 kHz PCLK means each sample lands one pixel period
  apart. Recovering pixels needs several samples per pixel period, which the
  loop does not achieve, so the captured bytes are not consecutive pixels.
  The report carries `poll_khz` so this can never be read as a valid capture.

Measured result: 16384 samples, 4 distinct byte values, 122 transitions.
D0..D7 are essentially static, so the port is not carrying live pixel data.

### Where the camera bring-up actually stands

Verified working: sensor power, SCCB at 7-bit 0x5C, the module's unlock and
two-transaction register protocol, the full register configuration reading
back exactly as written, and PIXCLK at 6.67 MHz on P6.5.

Not working, and not fixable from the firmware side:

| Symptom | Evidence |
|---|---|
| FRAME_VALID never pulses | scope shows a constant high across ~7 frame periods |
| D0..D7 carry no pixel data | 16384 CPU samples, 4 distinct values, 122 transitions |
| PIXCLK reaches no TCPWM counter | all 256 COUNT_SEL values leave counter 6 at zero |

The sensor answers SCCB and emits PIXCLK, so it is running; what is missing is
frame sync and pixel data. OE (pin 28) and STANDBY (pin 33) are not routed on
this module, so neither explains it, and every datasheet-recommended register
is already applied.

The remaining suspects are all outside the firmware: the FPC contacts for the
data and FV lines (PCLK and SCCB share the same cable and do work), or the
module itself. Before spending more time on the driver, prove the module on a
known-good board or swap the cable.

## ESC Bus bench notes (2026-11)

- `AP_ESCBase` parameters are named with a **`SERVO_` prefix**: the subgroup in
  `SRV_Channels.cpp` is `_ESCB_`, so `AP_GROUPINFO("POLL", ...)` becomes
  `SERVO_ESCB_POLL`. Keep the suffix short: the full name is limited to 16
  characters, and one character over does not fail the build. It panics at boot
  in `AP_Param::check_var_info()` with the release-mode text
  `Bad parameter table`, repeated every 200 ms, which looks like a dead UART.
  `SERVO_ESCB_` alone is 11 characters, so only five remain for the name.
- `SERVO_ESCB_LOCKS` (bitmask of nodes whose LOCK must be acknowledged, value
  `0` meaning all six) is the only way to run an update session on a bench with
  a subset of ESCs fitted. Leave the default in the field.
- A failed live update leaves the FC session occupied: provisioning is then
  refused with `REJECTED` until the session aborts or the FC is reset. Reset the
  FC core (`pyocd ... -c "core 1" -c "reset" -c "go"`) between attempts.

### The console goes silent during long update runs without the FC hanging

Bench observation (2026-11-26): during a 1309-chunk SERIAL_CONTROL transfer the
console sometimes stops emitting heartbeats and the uploader reports "no
matching FC heartbeat".  A manual reset brings it back, which made it look like
a hung MCU.

It is not a hang.  Measured while the console was silent:

```
xTickCount        advancing (~1000 ticks/s), task switches between APM_MAIN
                  and Timer Process
SCB0_CTRL         0x82000007   (UART enabled)
UART_TX_FIFO_STATUS 0          (empty)
DW1 ch16 (console TX) enabled=0 (idle)
```

So the scheduler runs and the UART is idle: nobody is writing to SERIAL0.  The
next thing to find is which task holds the GCS link or the ESC-bus semaphore at
that moment - the ESC-bus thread takes `_sem` around every frame at 1 kHz and
the SERIAL_CONTROL path takes the same lock, so a stalled ESC-bus write is the
prime suspect.  `Tools/scripts/ululu_task_probe.py` prints only the running
task; dumping every TCB (or the mutex owner) is what this needs next.

## ESC Bus field update is retired (2026-11)

The ESC-side bootloader chain never completed a `VERIFY` on hardware, so the
update path is parked and the ESCs are delivered as **per-node images with a
compile-time address** (`ESCBUS_FIXED_NODE=n` in the ESC repository), flashed
over STC ISP.  What stays in use here is only the 1 kHz control path: the
flight controller broadcasts `CTRL` frames and each ESC takes the throttle byte
from its own slot (`escbus_ctrl_for_node()`), so **no provisioning and no
`ASSIGN` is involved** in normal operation.

Consequences for this repository:

- `AP_ESCBase`'s update session, provisioning and `SERIAL_CONTROL` typed
  contract remain in the tree but are not exercised; do not build a feature on
  top of them without first re-opening the ESC-side failure.
- The ESC's node id is now a build property, not a runtime one: the
  authoritative mapping is the hand-edited `node_map.json` in the escupdate
  tools repository, and `uid_registry.json` is history.
- The ESC-side failure analysis, the measurements that bounded it and the
  remaining two candidates are recorded in the ESC repository at
  `docs/BOOTLOADER_ARCHIVE.md`; that document is the entry point if the update
  path is ever resumed.

### A stuck update session silently stops the throttle stream

`AP_ESCBase` only transmits the 1 kHz `CTRL` frames while no update session
holds the bus:

```cpp
normal_frame_allowed = _session.normal_frame_allowed() && !_provisioning.active();
```

One `BEGIN` that never reaches a terminal state - a wrong UID, a node that does
not answer `HELLO`, an operator `ABORT` the session does not accept - therefore
stops every throttle frame for as long as that state lasts, and the session
state lives only in RAM, so it survives until the flight controller reboots.

The failure is indistinguishable from dead hardware: the ESCs receive nothing
(lamp dark, no arming tone, no motor response), the flight controller reports a
healthy link, and `SERIAL3_PROTOCOL` is still correct.  Measured on the bench:
the ESC-bus TX pin sits **constantly high** with no bursts, which is the one
direct observation that separates this from a bus or ESC fault.

Before diagnosing an ESC that "stopped answering", reset the flight controller
and confirm the CTRL bursts are back on the scope; treat a probe that ends
without a terminal result as leaving the bus unusable until then.

## ESC Bus bench notes (2026-12)

`AP_ESCBase` now polls telemetry by default (`SERVO_ESCB_POLL=1`,
`SERVO_ESCB_POLES=14`) and publishes ESC fault edges from the vehicle thread;
nothing inside the worker thread calls `GCS_SEND_TEXT` any more.

**Motor test numbering is not the node number.** `MAV_CMD_DO_MOTOR_TEST`
`param1` is the *testing order* from `AP_MotorsMatrix` HEXA/X, and `slot[i]`
in the CTRL frame is `k_motor(i+1)`, so node N reads `slot[N-1]`:

| `DO_MOTOR_TEST` param1 | motor function | ESC Bus node |
|---|---|---|
| 1 | MOTOR5 | node 5 |
| 2 | MOTOR1 | node 1 |
| 3 | MOTOR4 | node 4 |
| 4 | MOTOR6 | node 6 |
| 5 | MOTOR2 | node 2 |
| 6 | MOTOR3 | node 3 |

`param1 = 1` with the `x` field (`num_motors`) set to 6 tests all six motors at
the same throttle, which is the way to check every node at once.

**Never conclude a node is dead from one telemetry message.** ArduPilot splits
ESC telemetry into `ESC_TELEMETRY_1_TO_4` (interval 11030) and
`ESC_TELEMETRY_5_TO_8` (11031); a listener that registers only 11030 can never
see the nodes whose servo channel maps to ESC index 5 or 6. Request both.

**`WIFIENABLE=1` with no access point stalls the main loop for ~1.35 s every
2 s.** `WiFiDriver::connect()` is synchronous and runs from the 50 Hz
`update()` task, so the vehicle thread, `AP_ESCBase::update()` and the ESC Bus
`CTRL` snapshot all stop for that long. It also looks exactly like a bus fault:
a node sees >100 ms without a frame, times out, and drops throttle. Leave
`WIFIENABLE=0` on the bench until the module is being used deliberately.

## ESC Bus throughput: 643 Hz measured, bounded by the worker, not the wire

The link is fast enough for any ArduPilot loop rate (400–1000 Hz), but the
achieved frame rate is well below both the wire limit and the configured
cadence, and the reason is on this side:

| item | value |
|---|---|
| wire limit (CTRL 16 B, 500 kbaud 8-O-1, 22 µs/byte) | ≈2840 frames/s |
| configured cadence (`ESCBus::PERIOD_US`) | 1000 frames/s |
| **measured sustained rate** | **632–657 frames/s (mean 643)** |

`AP_ESCBase::thread()` ends every iteration with
`hal.scheduler->delay_microseconds(100)`, which costs several hundred
microseconds of scheduling, so the loop period is ≈1.55 ms and the 1 kHz
cadence is never reached. `CTRL` is a broadcast frame, so all six nodes still
see ≈643 updates/s each, far above what throttle needs.

Do not "fix" this by shrinking the constants: `PERIOD_US = 500` together with
`delay_microseconds(20)` was tried and **starves the vehicle loop** — the flight
controller stops emitting MAVLink entirely and needs a SWD reset plus a reflash
to recover. Raising the rate requires replacing that delay with a DWT spin, or
pacing the writes from a timer, and needs its own measurement.

## Repository layout (2026-12 onwards)

This fork is checked out at `~/0_Files/Projects/Drone/ardupilot` (GitHub
`Sighthesia/ardupilot`).  Its counterpart, the ESC firmware, is the sibling
`~/0_Files/Projects/Drone/AI8051U_AM32_ESC` (GitHub
`Sighthesia/AI8051U_AM32_ESC`, private).

- **No permanent worktrees any more.**  For parallel work use
  `git worktree add ~/0_Files/Projects/Drone/worktrees/fc/<name> <branch>` and
  remove it afterwards; the SHA and restore command of every retired worktree is
  in `~/0_Files/Projects/Drone/worktrees/RETIRED.md`.
- **The ESC-bus pairing lives on this branch (`master`), not on whatever the
  main checkout has.**  `docs/ESC_BUS_PROTOCOL.md` and `tools/escbus/gen_vectors.py`
  must stay byte-identical to the ESC repo (`70b1d871…` / `e4dca962…` as of the
  last merge); a feature branch that predates a protocol change will differ, and
  that is expected.  Verify against a `master` checkout:

  ```fish
  cd ~/0_Files/Projects/Drone/ardupilot
  git worktree add /tmp/ap-master master
  cd ~/0_Files/Projects/Drone/AI8051U_AM32_ESC
  python3 tools/escbus/check_sync.py --other /tmp/ap-master
  cd ~/0_Files/Projects/Drone/ardupilot; and git worktree remove /tmp/ap-master
  ```
- Every worktree of this repo carries `modules/`, so `git worktree move` refuses
  to touch it: move with `mv` plus `git worktree repair`, and if it then reports
  `gitfile 没有指向一个有效的仓库：modules/<name>/.git`, run
  `git submodule deinit -f modules/<name>` in the moved tree.
