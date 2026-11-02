# UluluDriveDayun BMI088 + IMU heater

All pin facts below come from `docs/ref/Netlist_2026-10-11.txt` and the
CYT3BB/4BB datasheet (002-26591) pin selector tables.

## IMU SPI bus: SCB9

```text
SCLK_IMU  U1.88 = P15.2 = SCB9_SPI_CLK     (144-TEQFP pin 88)
MOSI_IMU  U1.87 = P15.1 = SCB9_SPI_MOSI    (144-TEQFP pin 87)
MISO_IMU  U1.86 = P15.0 = SCB9_SPI_MISO    (144-TEQFP pin 86)
```

The BMI088 chip selects are **not** on an SCB9 slave-select alternate
function, so they are driven as plain GPIO by the SPI HAL:

```text
CS_BMI_ACC   U1.117 = P20.2   (no SCB9_SELECT alt function on this pin)
CS_BMI_GYRO  U1.116 = P20.1   (no SCB9_SELECT alt function on this pin)
CS_ICM       U1.112 = P19.2   ICM42688P, defined but not probed
```

`CS_BMI_ACC`/`CS_BMI_GYRO` are active low and are idled high by
`SPIDevice` before the first transfer, so the accel/gyro stay deselected
while the bus initialises.

The bus clock is derived from the 160 MHz peripheral clock with the SCB
divider (`peripheral_clock / (1 + clock_div)`) and is further divided by the
SCB oversample factor (`prediv`). The board uses `clock_div = 3` and
`prediv = 8` for 5 MHz SCLK, within the BMI088 10 MHz limit and with margin
for wiring on the FPC link to the IMU daughter board.

## Chip select changes in the HAL

`infineon_spidev_def_t` gained `cs_gpio` / `cs_pin`. A `SPIDEV` entry uses
`"gpio": [port, pin]` instead of `"address": <sel>` when the pin has no
`SCBx_SELECT` alternate function. `SPIBus::transfer_half_duplex()` asserts
either the hardware select or the GPIO, runs the register transfer, then
releases it. The half-duplex scratch buffers are per bus and are only
touched while that bus is locked, so the SCB9 IMU and SCB8 camera/shared bus
can run concurrently and each device only takes the top-level `Device`
semaphore.

Note that this board's `CS_BMI_ACC`/`CS_BMI_GYRO` pair means the two chips
share one bus lock. ArduPilot's BMI088 backend already takes that lock for
the whole accelerometer register sequence and the separate gyro
`read_registers()` calls, so the two chip selects may not be interleaved.

## IMU heater: P14.1

```text
PWM_HEAT  U1.83 = P14.1 = PWM0_49 / TC0_49_TR0   (144-TEQFP pin 83)
```

`P14.1` is a normal GPIO/TCPWM pin, driven high to heat. The thermostat is
the generic ArduPilot one in `AP_BoardConfig/IMU_heater.cpp`, so no new
control loop is added:

- `HAL_HAVE_IMU_HEATER 1`
- `HAL_HEATER_GPIO_PIN MAKE_PIN(14,1)`, `HAL_HEATER_GPIO_ON 1`
- `HAL_IMU_TEMP_DEFAULT 45`, `HAL_IMU_TEMP_MARGIN_LOW_DEFAULT 10`

`GPIO::init()` now configures `HAL_HEATER_GPIO_PIN` as an output and drives
it to the off level, and `HAL_Infineon::run()` calls `gpioDriver.init()`
(in the ChibiOS HAL this happens from `AP_BoardConfig::board_setup()`).

The temperature feedback is the BMI088 accelerometer's internal temperature,
published by `AP_InertialSensor_Backend::_publish_temperature()` for
`AP_HEATER_IMU_INSTANCE` (instance 0). The PI loop then drives the heater
with a randomised duty cycle at 10 Hz. Related parameters:

| Parameter | Meaning |
| --- | --- |
| `BRD_HEAT_TGT` | target temperature, -1 disables the heater |
| `BRD_HEAT_P` / `BRD_HEAT_I` / `BRD_HEAT_IMAX` | PI gains |
| `BRD_HEAT_LOWMGN` | arming blocked below `TGT - LOWMGN` |

## I2C bus moved to SCB5

The previous definition put I2C0 on `SCL = P19.2`, which is `CS_ICM` in this
netlist, and `LC302_TX/LC302_RX` occupy `P19.0/P19.1` (SCB2 RX/TX). I2C0 is
therefore on SCB5:

```text
SCL  U1.42 = P7.2 = SCB5_SCL   (备用I2C pin 4, 144-TEQFP pin 42)
SDA  U1.41 = P7.1 = SCB5_SDA   (备用I2C pin 5, 144-TEQFP pin 41)
```

The UART that previously claimed the same `P4.1/P4.0` pins (SCB5) is gone;
that pin pair is not present in this netlist at all.

## UART list after the change

| id | SCB | pins | netlist |
| ---: | ---: | --- | --- |
| 0 | SCB0 | P0.1 TX / P0.0 RX | DEBUG_TX / DEBUG_RX |
| 1 | SCB2 | P19.1 TX / P19.0 RX | LC302_TX / LC302_RX |
| 2 | SCB4 | P10.1 TX / P10.0 RX | CAM_MOSI / CAM_MISO |
| 3 | SCB3 | P13.1 TX / P13.0 RX | ESC A / ESC B |
