# WIFI (SPI) bring-up design — UluluDriveDayun

Facts verified against `docs/ref/Netlist_2026-10-11.txt`, the CYT4BB7 144-TEQFP
package pin list and the PDL HSIOM enums (`gpio_xmc7100_144_teqfp.h`).

## Pin mapping

| Module pin | Signal | Netlist net | U1 pin | Port | Alternate function |
|---|---|---|---|---|---|
| 1 | MISO | `SCB1_MISO` (name is a schematic typo) | 8 | P2.0 | `P2_0_SCB7_SPI_MISO` = 19 |
| 5 | MOSI | `SCB1_MOSI` | 9 | P2.1 | `P2_1_SCB7_SPI_MOSI` = 19 |
| 3 | SCK | `SCB1_SCLK` | 10 | P2.2 | `P2_2_SCB7_SPI_CLK` = 19 |
| 4 | CS | `SCB1_SEL0` | 11 | P2.3 | `P2_3_SCB7_SPI_SELECT0` = 19 |
| 6 | INT | `WIFI_INT` | 4 | P0.2 | GPIO input, low = host may not clock |
| 10 | RST | `WIF_RST` | 5 | P0.3 | GPIO output, low resets |
| 9 | 5V | `5V` | — | — | |
| 7/8 | GND | `GND` | — | — | |

The bus is **SCB7**, not SCB1: P2.0..P2.3 carry no SCB1 alternate function at
all. The `SCB1_*` net names are a schematic error. This also matches the
vendor demo, which drives the module from `SPI_0`.

## Module protocol (from `zf_device_wifi_spi.c`, SeekFree)

Four byte little-endian header `{command, reserve, length_lo, length_hi}`.

Host -> module:

- `0x01 RESET`, `length = 0xA5A5`
- `0x02 DATA`, payload follows
- `0x10 SET_WIFI_INFORMATION`, payload `ssid\r\npassword\r\n`
- `0x11 SET_SOCKET_INFORMATION`, payload `type\r\nip\r\nport\r\nlocal_port\r\n`
- `0x20/0x21/0x22` GET_VERSION / MAC / IP

Module -> host: `0x80 REPLY_OK`, `0x81 REPLY_ERROR`, `0x90 REPLY_DATA_START`,
`0x91 REPLY_DATA_END`, `0xA0/0xA1/0xA2` version/mac/ip replies.

Handshake: `INT` is low while the module is busy. Every transfer must first
wait for `INT` high, and again after the write, before clocking the reply out.
A plain (non command) transfer of `0x0200xxxx` + payload is the data path: the
reply header carries the same `0x90`/`0x91` framing and the received payload.

## ArduPilot integration

- `SPI[2]`: id 2, SCB7, P2.2/P2.1/P2.0, hardware `SELECT0` on P2.3, mode 3.
  `prediv` (oversample) 4 and `clock_div` 9 give 100 MHz / 10 / 4 = 2.5 MHz,
  inside the datasheet's 30 Mbps mode-0 / 50 Mbps mode-3 limit. SPI2 is used
  because SCB7 must receive divider 2 and SCB9/SCB8 already own dividers 3/7.
- `SPIDEV wifi` on bus 2, `address` 0 (the module's chip select is SCB7_SELECT0).
- `WIFI_*` parameters live in `AP_HAL_Infineon/WiFiDriver.*` and are
  registered from `AP_Vehicle::var_info` index 34 (single writer, no conflicts).
  `AP_Param` has no string type, so SSID/password are byte parameters
  (`WIFI_SSID0..31`, `WIFI_PASS_PW0..63`) terminated by a zero byte; the
  shipped default SSID is the placeholder `WIFI`, so it must be edited before
  the link can come up.
- `WiFiDriver` is an `AP_HAL::UARTDriver` on `SERIAL6`, so
  `SERIAL6_PROTOCOL=1` gives MAVLink over UDP with no GCS changes.

## Build-time hazards to keep in mind

- Changing `hwdef.dat` does not rebuild consumers: delete the affected objects.
- `PCLK_TCPWM1_CLOCKSn` (new enum names) still point into the XMC7100 group;
  only the `PCLK_SCB*` and `PCLK_TCPWM0_CLOCKS512` names used by the HAL are
  remapped in `cyt4bb7_clk_fix.h`.
