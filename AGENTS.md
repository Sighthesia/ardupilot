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

The firmware reaches the main task (`infineon_boot_marker == 12`, i.e.
`INFINEON_BOOT_MAIN_TASK_STARTED`) and stalls inside `callbacks->setup()`,
before `INFINEON_BOOT_VEHICLE_SETUP_DONE` (13).

The FreeRTOS tick does not advance:

- `xTickCount` frozen, `xSchedulerRunning == 1`, `pxCurrentTCB` valid.
- tick timer counter 512 (TCPWM0 Group 2 Counter 0) reads
  `CTRL = 0x80000000`, **`PERIOD = 0`**, `COUNTER = 0x100`, `INTR = 7`.
- `CTRL` matches what `Cy_TCPWM_Counter_Init()` writes for the configured
  options (CONTINUOUS=0, COMPARE=0, DIVBY_1=0), so the Init ran, but `PERIOD`
  did not stick. Writing `PERIOD` by hand is cleared again immediately.
- Suspect the TCPWM0 clock gate for `PCLK_TCPWM0_CLOCKS512` (`0x0C`), or a
  divider assignment conflict, rather than the init sequence itself.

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

### Update (later in the same session)

The "tick timer PERIOD reads 0" blocker recorded above was a **bad read**, not a
real fault. `TCPWM_CNT_PERIOD` sits at counter offset **0x20**, not 0x40
(0x40 is `TR_CMD`). With the right address the tick counter reads
`CTRL=0x80000000`, `PERIOD=0x1E847F`, and `COUNTER` advancing normally.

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

### Register offset trap

The SCB register map is NOT a flat 0x100-stride block. Verified offsets used
above: `SCB_CTRL` 0x00, `STATUS` 0x04, `SPI_CTRL` **0x20**, `SPI_STATUS` 0x24.
Reading 0x100/0x104 returns zeros and looks like "SPI not configured" when it
is fine. Likewise `TCPWM_CNT_PERIOD` is at counter+**0x20** (0x40 is `TR_CMD`),
and `infineon_spi_def_t` is 84 bytes with `scb`@0x30, `prescaler`@0x38,
`clock_div`@0x40, `irq_num`@0x44, `mode`@0x50. Compute these with the real
header rather than by hand.

### Clock enum mismatch (fixed)

`cyt4bb7cee.h` includes `xmc7100_config.h`, so every `PCLK_SCB<n>_CLOCK` enum
comes from the XMC7100 family. The CYT4BB7 is a TVII-BH part whose matching
table is `tviibh16m_config.h`, and the SCB targets there sit six entries
higher:

```
SCB0   0x0118 (xmc7100)  vs  0x011E (tviibh16m)
SCB3   0x011B            vs  0x0121
SCB5   0x011D            vs  0x0123
SCB8   0x0120            vs  0x0126
SCB9   0x0121            vs  0x0127
```

Passing the XMC7100 value to `Cy_SysClk_PeriPclk*()` targets the wrong
peripheral: for SCB9, `0x0121` is the SCB3 clock slot, so SCB9 never received a
divider. The calls still reported success because the `CY_ASSERT`s inside
`infineon_init_clock()` compile to nothing under `NDEBUG`.

Fixed by `libraries/AP_HAL_Infineon/cyt4bb7_clk_fix.h`, which overrides only
the clock enums and is included from `src/infineon.h` after the PDL headers.
The GPIO header has to stay `gpio_xmc7100_144_teqfp.h` because it is the only
144-TEQFP pin map in the PDL and the pin names match between the families.

After this, `spiDeviceManager.initialize()` really does leave SCB9 in SPI mode.

### Where the SPI configuration is lost

`infineon_spi_snapshot_take(slot)` (see `BootMarker.h`) records SCB9 and the
SPI pin mux at three points in the boot. Reading the three slots after a run
localises a clobber to a phase:

| slot | when | observed |
|---|---|---|
| 0 | after `spiDeviceManager.initialize()` | `CTRL=0x81000007`, `HSIOM=0x00131313` — correct |
| 1 | after `callbacks->setup()` | all zero (never reached) |
| 2 | after `set_system_initialized()` | all zero (never reached) |

`infineon_boot_marker` stays at 12 (`MAIN_TASK_STARTED`), so the firmware hangs
inside `callbacks->setup()`. By the time it is sampled, `SCB_CTRL` reads
`0x80000000` (MODE and OVS cleared) and `HSIOM PRT15` reads `0x00121213`
(P15.1/P15.2 on the SCB9 **I2C** function, 18, instead of SPI, 19). So the
clobber happens during setup(), before the IMU probe even finishes.

Note `PRT15_CFG` is `0x68` in both the snapshot and at run time, i.e. P15.1
(MOSI) is a resistive pull-up rather than the strong drive `SPIBus::init()`
asks for. Decode CFG with a **4-bit** stride from bit 0
(`CY_GPIO_DRIVE_MODE_OFFSET == 2`), not 3 — a 3-bit decode gives nonsense.

### IMU hardware is suspect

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

A scope on P15.2 (SCLK) and P20.2 (CS_ACC) while the firmware runs would settle
whether the MCU emits anything at all.

### SWD drops out

`SWD/JTAG communication failure (Unexpected ACK '5'/'6' or No ACK)` happens
often, and once the target stops answering even `--connect under-reset` and
24 kHz fail. `pyocd list` still shows the probe, so it is the target side.
**Power-cycle the board** (battery and USB) to recover. Flash at `-f 200k`, and
if it fails, wait ~15 s and retry rather than lowering the clock further.

### hwdef.dat changes need a re-configure

`generate_hwdef()` runs during `waf configure`, not during the build. Deleting
`build/<board>/hwdef.h` and rebuilding does **not** regenerate it, and the
build then fails with `fatal error: hwdef.h: No such file or directory`. Run
`./waf configure --board UluluDriveDayun --disable-Werror` after editing
`hwdef.dat`.

### Debugging probes

`Tools/scripts/ululu_spi_chipid.py` performs a whole CHIPID read inside a
single pyocd command list, because issuing each step as a separate invocation
lets the firmware resume between them and undo whatever was written.
`ululu_spi_cs_probe.py` does the same with the chip-select drive modes forced.
Both read the FIFO status from the correct offsets: `TX_FIFO_STATUS` 0x208,
`RX_FIFO_STATUS` 0x308, `TX_FIFO_WR` 0x240, `RX_FIFO_RD` 0x340. Reading 0x2C or
0x30 for FIFO status returns `SPI_RX_CTRL` and reserved space and proves
nothing.

## WIFI SPI module (SCB7) + what the 2026-11 debugging session settled

### The board's real blocker is still the IMU, and it hides everything else

`setup()` stops in `AP_BoardConfig::throw_error()`, which is an **intentional
infinite loop**, so:

- the boot marker never passes 12 (`INFINEON_BOOT_MAIN_TASK_STARTED`);
- no scheduler task runs, so nothing registered with `SCHED_TASK` can be
  tested (this includes the WIFI 50Hz task);
- the error text is only visible if the console works.

`Tools/scripts/ululu_stack_text.py` recovers the message from the main task
stack over SWD without a console. Current output:

```
Config Error: INS: unable to initialise driver
```

The three SPI buses are *not* the cause: `spibus0/1/2._initialised` all read 1
and `SCB7/SCB8/SCB9 CTRL` all read with `ENABLED=1`, so the bus layer (after
the `transfer_fullduplex` fix) is healthy. The failure is inside the BMI088
driver's probe, see below.

### The console is unusable for a different reason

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

### SWD reliability: 200 kHz, not 500 kHz

At the default clock the target stops ACKing after it has been running for a
while (`SWD/JTAG communication failure (No ACK)`). Use `-f 200k` for every
pyocd invocation. 500 kHz sometimes works and then fails mid-transfer, which
shows up as a **truncated flash write**: the tail of the image stays erased
and the CPU runs off into blank flash at an address past the image end. Always
verify after flashing with `Tools/scripts/`-style sampling (compare a few
addresses against the hex) rather than trusting the loader's exit status;
`pyocd load` can also time out **after** the write succeeded.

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

`Tools/AP_Periph/wscript` imports `em`/`pexpect` at *parse* time, so the whole
build fails with "you need to install empy" even for `--target copter`. Run
waf through an interpreter that has them
(`/tmp/apvenv/bin/python modules/waf/waf-light copter`); `PYTHON=... ./waf`
does not work because `waf` re-execs `modules/waf/waf-light` with its own
interpreter.

### WIFI link verified (2026-11)

The module works. With `WIFI_ENABLE=1` the driver brings the link up and
SERIAL6 emits a valid MAVLink2 HEARTBEAT stream, confirmed by decoding what
comes out of the debug UART:

```
HEARTBEAT type=2 (QUADROTOR) autopilot=3 (ArduPilotMega) status=5 (ACTIVE)
```

What is still unverified is only the receive direction from a real ground
station, because the board needs `WIFI_SSID0..31` pointed at an access point
it can actually see (the shipped default is the placeholder `WIFI`).

To watch it, capture the debug UART **while the firmware runs** - resetting
over SWD and then opening the port loses the first packets:

```sh
python3 /tmp/cap5.py 45   # see the capture helper in the session notes
```

### Register offsets that cost time in this session

- `GPIO_PRT_Type.CFG` is at **0x44**, not 0x04 (0x04 is `OUT_CLR`) and
  `IN` is at 0x10. Reading 0x04 and calling it CFG makes a correctly
  configured port look like it is in ANALOG mode.
- `GPIO_PRT15` is at `0x40310780`, not `0x403100F0`; the PRT stride is 0x80
  and the port index is the *base* offset. `BootMarker.cpp` still carries the
  wrong constants for its SPI snapshot (`0x40310044`, `0x403100F0`), so the
  snapshot values in slots 0..2 mean nothing - fix or ignore them.
- `DW_Type` puts the channel array at 0x8000 with a 0x40 stride, so DW1
  channel 16 is at `0x40298400`, not 0x40290b00.
