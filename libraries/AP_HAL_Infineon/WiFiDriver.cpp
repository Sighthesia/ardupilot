#include "AP_HAL_Infineon.h"

#include <stdio.h>
#include <string.h>

#include <AP_Math/AP_Math.h>

#include "BootMarker.h"
#include "Scheduler.h"
#include "WiFiDriver.h"

using namespace Infineon;

extern const AP_HAL::HAL& hal;

namespace {
    // a MAVLink2 message plus its framing, needed to hold a couple of bursts
    constexpr uint32_t wifi_rx_buffer_size = 1024;
    constexpr uint32_t wifi_tx_buffer_size = 1024;

    // how often the module is polled for received data, and how often the
    // link is retried before it comes up
    constexpr uint32_t wifi_poll_interval_ms = 2;
    constexpr uint32_t wifi_retry_interval_ms = 2000;
    // Enough attempts to ride out a module that is still booting, few enough
    // that a dead or unpowered module cannot starve the main loop.
    constexpr uint8_t wifi_max_connect_failures = 3;

    // never buffer more than this without handing it to the module, so a
    // single slow transfer cannot delay a telemetry stream indefinitely
    constexpr uint32_t wifi_tx_batch = 512;

    // read the zero terminated byte parameter string into buf
    void read_string(const AP_Int8 *param, uint8_t count, char *buf, uint32_t buflen)
    {
        uint32_t i = 0;
        for (; i < count && i + 1 < buflen; i++) {
            const uint8_t c = uint8_t(param[i].get());
            if (c == 0 || c == 0xFF) {
                break;
            }
            buf[i] = char(c);
        }
        buf[i] = '\0';
    }
}

const AP_Param::GroupInfo WiFiDriver::var_info[] = {
    // @Param: ENABLE
    // @DisplayName: WIFI SPI module enable
    // @Description: Enable the SeekFree high speed WIFI SPI module that this board wires onto SERIAL6. Set SERIAL6_PROTOCOL to 2 for MAVLink over UDP. Disabled by default so a board without the module fitted still boots normally.
    // @Values: 0:Disabled,1:Enabled
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO_FLAGS("ENABLE", 1, WiFiDriver, params.enabled, 0, AP_PARAM_FLAG_ENABLE),

    // @Param: SSID0
    // @DisplayName: WIFI SSID byte 1
    // @Description: First byte of the WIFI access point name. The name is zero terminated, so leave the unused bytes at 0. This is a raw ASCII code; see SSID1..SSID31 for the remaining bytes.
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID0", 2, WiFiDriver, params.ssid[0], 'W'),

    // @Param: SSID1
    // @DisplayName: WIFI SSID byte 2
    // @Description: Byte 2 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID1", 3, WiFiDriver, params.ssid[1], 'I'),

    // @Param: SSID2
    // @DisplayName: WIFI SSID byte 3
    // @Description: Byte 3 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID2", 4, WiFiDriver, params.ssid[2], 'F'),

    // @Param: SSID3
    // @DisplayName: WIFI SSID byte 4
    // @Description: Byte 4 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID3", 5, WiFiDriver, params.ssid[3], 'I'),

    // @Param: SSID4
    // @DisplayName: WIFI SSID byte 5
    // @Description: Byte 5 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID4", 6, WiFiDriver, params.ssid[4], 0),

    // @Param: SSID5
    // @DisplayName: WIFI SSID byte 6
    // @Description: Byte 6 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID5", 7, WiFiDriver, params.ssid[5], 0),

    // @Param: SSID6
    // @DisplayName: WIFI SSID byte 7
    // @Description: Byte 7 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID6", 8, WiFiDriver, params.ssid[6], 0),

    // @Param: SSID7
    // @DisplayName: WIFI SSID byte 8
    // @Description: Byte 8 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID7", 9, WiFiDriver, params.ssid[7], 0),

    // @Param: SSID8
    // @DisplayName: WIFI SSID byte 9
    // @Description: Byte 9 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID8", 10, WiFiDriver, params.ssid[8], 0),

    // @Param: SSID9
    // @DisplayName: WIFI SSID byte 10
    // @Description: Byte 10 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID9", 11, WiFiDriver, params.ssid[9], 0),

    // @Param: SSID10
    // @DisplayName: WIFI SSID byte 11
    // @Description: Byte 11 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID10", 12, WiFiDriver, params.ssid[10], 0),

    // @Param: SSID11
    // @DisplayName: WIFI SSID byte 12
    // @Description: Byte 12 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID11", 13, WiFiDriver, params.ssid[11], 0),

    // @Param: SSID12
    // @DisplayName: WIFI SSID byte 13
    // @Description: Byte 13 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID12", 14, WiFiDriver, params.ssid[12], 0),

    // @Param: SSID13
    // @DisplayName: WIFI SSID byte 14
    // @Description: Byte 14 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID13", 15, WiFiDriver, params.ssid[13], 0),

    // @Param: SSID14
    // @DisplayName: WIFI SSID byte 15
    // @Description: Byte 15 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID14", 16, WiFiDriver, params.ssid[14], 0),

    // @Param: SSID15
    // @DisplayName: WIFI SSID byte 16
    // @Description: Byte 16 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID15", 17, WiFiDriver, params.ssid[15], 0),

    // @Param: SSID16
    // @DisplayName: WIFI SSID byte 17
    // @Description: Byte 17 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID16", 18, WiFiDriver, params.ssid[16], 0),

    // @Param: SSID17
    // @DisplayName: WIFI SSID byte 18
    // @Description: Byte 18 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID17", 19, WiFiDriver, params.ssid[17], 0),

    // @Param: SSID18
    // @DisplayName: WIFI SSID byte 19
    // @Description: Byte 19 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID18", 20, WiFiDriver, params.ssid[18], 0),

    // @Param: SSID19
    // @DisplayName: WIFI SSID byte 20
    // @Description: Byte 20 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID19", 21, WiFiDriver, params.ssid[19], 0),

    // @Param: SSID20
    // @DisplayName: WIFI SSID byte 21
    // @Description: Byte 21 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID20", 22, WiFiDriver, params.ssid[20], 0),

    // @Param: SSID21
    // @DisplayName: WIFI SSID byte 22
    // @Description: Byte 22 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID21", 23, WiFiDriver, params.ssid[21], 0),

    // @Param: SSID22
    // @DisplayName: WIFI SSID byte 23
    // @Description: Byte 23 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID22", 24, WiFiDriver, params.ssid[22], 0),

    // @Param: SSID23
    // @DisplayName: WIFI SSID byte 24
    // @Description: Byte 24 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID23", 25, WiFiDriver, params.ssid[23], 0),

    // @Param: SSID24
    // @DisplayName: WIFI SSID byte 25
    // @Description: Byte 25 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID24", 26, WiFiDriver, params.ssid[24], 0),

    // @Param: SSID25
    // @DisplayName: WIFI SSID byte 26
    // @Description: Byte 26 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID25", 27, WiFiDriver, params.ssid[25], 0),

    // @Param: SSID26
    // @DisplayName: WIFI SSID byte 27
    // @Description: Byte 27 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID26", 28, WiFiDriver, params.ssid[26], 0),

    // @Param: SSID27
    // @DisplayName: WIFI SSID byte 28
    // @Description: Byte 28 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID27", 29, WiFiDriver, params.ssid[27], 0),

    // @Param: SSID28
    // @DisplayName: WIFI SSID byte 29
    // @Description: Byte 29 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID28", 30, WiFiDriver, params.ssid[28], 0),

    // @Param: SSID29
    // @DisplayName: WIFI SSID byte 30
    // @Description: Byte 30 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID29", 31, WiFiDriver, params.ssid[29], 0),

    // @Param: SSID30
    // @DisplayName: WIFI SSID byte 31
    // @Description: Byte 31 of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID30", 32, WiFiDriver, params.ssid[30], 0),

    // @Param: SSID31
    // @DisplayName: WIFI SSID byte 32
    // @Description: Last byte of the WIFI access point name
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SSID31", 33, WiFiDriver, params.ssid[31], 0),

    // @Group: PASS_
    // @Path: WiFiDriver_Password.cpp
    AP_SUBGROUPINFO(params.password, "PASS_", 34, WiFiDriver, WiFiPassword),

    // @Param: IP0
    // @DisplayName: Ground station IP byte 1
    // @Description: First byte of the IPv4 address the ground station listens on. This is the address the module sends its datagrams to; see IP1..IP3 for the rest.
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("IP0", 35, WiFiDriver, params.remote_ip[0], 192),

    // @Param: IP1
    // @DisplayName: Ground station IP byte 2
    // @Description: Byte 2 of the ground station IPv4 address
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("IP1", 36, WiFiDriver, params.remote_ip[1], 168),

    // @Param: IP2
    // @DisplayName: Ground station IP byte 3
    // @Description: Byte 3 of the ground station IPv4 address
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("IP2", 37, WiFiDriver, params.remote_ip[2], 137),

    // @Param: IP3
    // @DisplayName: Ground station IP byte 4
    // @Description: Byte 4 of the ground station IPv4 address
    // @Range: 0 255
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("IP3", 38, WiFiDriver, params.remote_ip[3], 1),

    // @Param: PORT
    // @DisplayName: Ground station UDP/TCP port
    // @Description: Port the module sends to and receives from. QGroundControl listens on 14550 by default.
    // @Range: 1 65535
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("PORT", 39, WiFiDriver, params.remote_port, 14550),

    // @Param: LOCAL_PORT
    // @DisplayName: Module local port
    // @Description: Local port the module binds. Only needs changing when several vehicles share one network and the port has to be distinct.
    // @Range: 2048 65535
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("LOCAL_PORT", 40, WiFiDriver, params.local_port, 6666),

    // @Param: PROTOCOL
    // @DisplayName: Socket type
    // @Description: Transport used to reach the ground station. UDP needs no listener; TCP makes the module a client that connects to a TCP server started on the ground station.
    // @Values: 0:UDP,1:TCP
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("PROTOCOL", 41, WiFiDriver, params.protocol, 0),

    AP_GROUPEND
};

Infineon::WiFiDriver::WiFiDriver() :
    _enabled(false),
    _next_retry_ms(0),
    _next_poll_ms(0),
    _udp(true)
{
}

/*
  The single driver instance.

  This is a namespace scope object, not a function local static: the HAL fills
  its SERIAL6 slot during its own construction, which happens in the global
  constructor phase. A function local static would need __cxa_guard_acquire()
  there, and guarding construction of the object that the console might be
  printing through is not worth the risk.
 */
Infineon::WiFiDriver Infineon::WiFiDriver::instance;

Infineon::WiFiDriver &Infineon::WiFiDriver::get_singleton()
{
    return instance;
}

bool Infineon::WiFiDriver::is_initialized()
{
    return _enabled;
}

bool Infineon::WiFiDriver::tx_pending()
{
    return _writebuf.available() > 0;
}

uint32_t Infineon::WiFiDriver::txspace()
{
    const uint32_t space = _writebuf.space();
    // keep the buffer from filling completely, so a caller that writes in
    // large chunks is told to come back instead of being silently truncated
    return space > wifi_tx_batch ? space - wifi_tx_batch : 0;
}

void Infineon::WiFiDriver::_begin(uint32_t baud, uint16_t rx_size, uint16_t tx_size)
{
    if (_readbuf.get_size() == 0) {
        _readbuf.set_size_best(MAX(wifi_rx_buffer_size, uint32_t(rx_size)));
        _writebuf.set_size_best(MAX(wifi_tx_buffer_size, uint32_t(tx_size)));
    }

    _enabled = params.enabled != 0;
    if (!_enabled) {
        hal.console->printf("WIFI: disabled (set WIFI_ENABLE=1)\n");
        return;
    }

    _next_retry_ms = 0;
    _connect_failures = 0;
}

void Infineon::WiFiDriver::_end()
{
    _enabled = false;
}

void Infineon::WiFiDriver::_flush()
{
    // the bytes are already queued for update() to transfer, and flushing
    // here would block a GCS thread on the module handshake, so there is
    // nothing left to do
}

size_t Infineon::WiFiDriver::_write(const uint8_t *buffer, size_t size)
{
    if (!_enabled || buffer == nullptr) {
        return 0;
    }

    uint32_t written = 0;
    {
        WITH_SEMAPHORE(_write_lock);
        written = _writebuf.write(buffer, size);
    }

    // deliberately no SPI transfer here: _write() is called from the GCS
    // threads and a module handshake can take milliseconds, so the bytes are
    // only buffered and update() does the transfer on its own thread
    return written;
}

ssize_t Infineon::WiFiDriver::_read(uint8_t *buffer, uint16_t count)
{
    if (!_enabled || buffer == nullptr) {
        return 0;
    }

    WITH_SEMAPHORE(_read_lock);
    return _readbuf.read(buffer, count);
}

uint32_t Infineon::WiFiDriver::_available()
{
    if (!_enabled) {
        return 0;
    }

    WITH_SEMAPHORE(_read_lock);
    return _readbuf.available();
}

bool Infineon::WiFiDriver::_discard_input()
{
    if (!_enabled) {
        return false;
    }

    WITH_SEMAPHORE(_read_lock);
    _readbuf.clear();
    return true;
}

bool Infineon::WiFiDriver::connect()
{
    char ssid[sizeof(params.ssid) + 1] {};
    char password[sizeof(params.password.pw) + 1] {};
    char ip[16] {};

    read_string(params.ssid, ARRAY_SIZE(params.ssid), ssid, sizeof(ssid));

    read_string(params.password.pw, ARRAY_SIZE(params.password.pw), password, sizeof(password));

    snprintf(ip, sizeof(ip), "%u.%u.%u.%u",
             unsigned(uint8_t(params.remote_ip[0].get())),
             unsigned(uint8_t(params.remote_ip[1].get())),
             unsigned(uint8_t(params.remote_ip[2].get())),
             unsigned(uint8_t(params.remote_ip[3].get())));

    if (ssid[0] == '\0') {
        return false;
    }

    _udp = params.protocol.get() != 1;

    if (!_wifi.init(ssid, password[0] == '\0' ? nullptr : password,
                    ip, uint16_t(params.remote_port.get()), uint16_t(params.local_port.get()),
                    !_udp)) {
        return false;
    }

    // the module answers these as plain ASCII, useful in the boot banner to
    // prove the module really is the one we think it is
    if (hal.console != nullptr) {
        hal.console->printf("WIFI: module %s mac %s ip %s -> %s:%u\n",
                            _wifi.version(), _wifi.mac_addr(), _wifi.ip_addr(),
                            ip, unsigned(uint16_t(params.remote_port.get())));
    }

    return true;
}

void Infineon::WiFiDriver::write_pending()
{
    if (!_enabled || !_wifi.available()) {
        return;
    }

    uint8_t chunk[wifi_tx_batch] {};
    uint32_t taken = 0;
    {
        WITH_SEMAPHORE(_write_lock);
        // flush once a complete message has been queued; the 512 byte batch
        // size bounds how long one transfer can hold the bus
        const uint32_t queued = _writebuf.available();
        if (queued == 0) {
            return;
        }
        taken = _writebuf.read(chunk, MIN(queued, uint32_t(sizeof(chunk))));
    }

    if (taken == 0) {
        return;
    }

    _wifi.send(chunk, taken);

    if (_udp) {
        _wifi.udp_flush();
    }
}

/*
  Drive the link. Called from a scheduler thread, so a blocked SPI transfer
  delays telemetry but never the main loop.
 */
void Infineon::WiFiDriver::update()
{
    // proof that the scheduler actually calls this; diag[6] is otherwise
    // used for the SPI FIFO status, so count in diag[7]
    infineon_wifi_diag[7] = infineon_wifi_diag[7] + 1;

    // Maintain the module's INT/RST GPIO configuration on each update.
    Cy_GPIO_Pin_FastInit(MAKE_PORT(HAL_WIFI_SPI_INT_PIN), MAKE_NUM(HAL_WIFI_SPI_INT_PIN),
                         CY_GPIO_DM_PULLDOWN, 1, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(MAKE_PORT(HAL_WIFI_SPI_RST_PIN), MAKE_NUM(HAL_WIFI_SPI_RST_PIN),
                         CY_GPIO_DM_STRONG_IN_OFF, 1, HSIOM_SEL_GPIO);

    // record what the two pins read back as, from inside the task context
    infineon_wifi_diag[10] = GPIO_PRT_CFG(MAKE_PORT(HAL_WIFI_SPI_INT_PIN));
    infineon_wifi_diag[9]  = (uint32_t)Cy_GPIO_GetHSIOM(MAKE_PORT(HAL_WIFI_SPI_INT_PIN),
                                                       MAKE_NUM(HAL_WIFI_SPI_INT_PIN));

    if (!_enabled) {
        // AP_SerialManager only calls begin() on ports whose SERIALn_PROTOCOL
        // is set, but the module has to be brought up and polled even when
        // the user has not assigned a protocol yet
        if (params.enabled == 0) {
            return;
        }
        begin(115200);
        if (!_enabled) {
            return;
        }
    }

    const uint32_t now = AP_HAL::millis();

    if (!_wifi.available()) {
        if (_connect_failures >= wifi_max_connect_failures) {
            return;
        }
        if (now < _next_retry_ms) {
            return;
        }
        _next_retry_ms = now + wifi_retry_interval_ms;
        if (!connect()) {
            _connect_failures++;
            return;
        }
        _connect_failures = 0;
        // the first poll happens immediately after a successful connect
        _next_poll_ms = now;
    }

    write_pending();

    if (now < _next_poll_ms) {
        return;
    }
    _next_poll_ms = now + wifi_poll_interval_ms;

    // drain in bursts, but leave room for the reader to make progress
    uint8_t inbound[64] {};
    for (uint8_t i = 0; i < 4; i++) {
        const uint32_t received = _wifi.receive(inbound, sizeof(inbound));
        if (received == 0) {
            break;
        }
        WITH_SEMAPHORE(_read_lock);
        if (_readbuf.write(inbound, received) != received) {
            // the consumer is behind; drop the rest rather than growing
            // the buffer, a MAVLink link recovers from a dropped packet
            break;
        }
    }
}

/*
  Bring the link up from the HAL boot path, before callbacks->setup() runs.

  This is not just an optimisation. A Config Error in setup() parks the
  firmware in AP_BoardConfig::throw_error(), an intentional infinite loop, so
  the 50Hz update() task never runs and a module fault would be
  indistinguishable from a board fault. Doing one bring-up attempt here means:

    - the SPI bus, the INT/RST GPIOs and the module handshake are exercised
      and reported even on a board whose IMU/baro still fails;
    - the boot marker tells a wiring fault (bus/module reset) apart from a
      network fault (link), because each step marks its own stage.

  Failure is not fatal: update() keeps retrying from the scheduler once the
  vehicle is actually running.
 */
void Infineon::WiFiDriver::boot_probe()
{
    if (params.enabled == 0) {
        return;
    }

    // the buffers are normally sized by _begin(); do it here because the HAL
    // calls this before AP_SerialManager gets a chance to open the port
    if (_readbuf.get_size() == 0) {
        _readbuf.set_size_best(wifi_rx_buffer_size);
        _writebuf.set_size_best(wifi_tx_buffer_size);
    }

    infineon_boot_mark(INFINEON_BOOT_WIFI_SPI_BUS);

    _enabled = true;
    if (hal.console != nullptr) {
        hal.console->printf("WIFI: probing the SPI module\n");
    }

    infineon_boot_mark(INFINEON_BOOT_WIFI_MODULE_RESET);

    if (!connect()) {
        // connect() already reported what it could; leave the retry to
        // update() and do not advance the marker to LINK
        return;
    }

    infineon_boot_mark(INFINEON_BOOT_WIFI_LINK);

    if (hal.console != nullptr) {
        hal.console->printf("WIFI: link up, waiting for a ground station\n");
    }
}
