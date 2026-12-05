#pragma once

#include <AP_Param/AP_Param.h>

#include "AP_HAL_Infineon.h"
#include "infineon.h"
#include "WiFiSPI.h"

/*
  Present the SPI WIFI module as an ordinary ArduPilot serial port.

  Everything above the HAL (AP_SerialManager, GCS_MAVLink, the MAVLink
  router) talks to it as if it were a UART, so SERIALn_PROTOCOL=2 makes it a
  MAVLink link to a ground station without any vehicle level changes. The
  baud rate is meaningless on SPI and is accepted for compatibility only.

  The port is disabled unless WIFI_ENABLE is set, so a board that has the
  connector but no module fitted boots normally. Its parameters are the
  WIFI_* group in the vehicle table (WIFI_SSID0..31, WIFI_PASS_PW0..63,
  WIFI_IP0..3, WIFI_PORT, WIFI_LOCAL_PORT, WIFI_PROTOCOL).
 */

/*
  The WIFI password, which AP_Param cannot hold as a string. It lives in its
  own table so the group enable flag can hide all 64 bytes at once.
 */
class Infineon::WiFiPassword {
public:
    static const struct AP_Param::GroupInfo var_info[];

    AP_Int8 pw[63];
};

class Infineon::WiFiDriver : public AP_HAL::UARTDriver {
public:
    WiFiDriver();

    //
    //  The WIFI module is one physical thing, so there must be exactly one
    //  driver instance for it. It is created by the HAL (which has to hand a
    //  UARTDriver to the SERIAL6 slot) and AP_Vehicle only holds a reference
    //  to it, so the parameter group, boot_probe(), the 50Hz update() task
    //  and the serial port all act on the same object. Two instances would
    //  put the parameters on one of them and the data path on the other,
    //  which reads as "the parameter is set but the driver still does
    //  nothing".
    //
    static WiFiDriver &get_singleton();

    // The one instance, with static storage duration. Declared here so the
    // scheduler table can bind to it at compile time; a call to
    // get_singleton() would run during static initialisation, before the
    // object is guaranteed to be constructed.
    static WiFiDriver instance;

    // AP_HAL::UARTDriver
    bool is_initialized() override;
    bool tx_pending() override;
    uint32_t txspace() override;
    uint32_t bw_in_bytes_per_second() const override { return 250000; }
    uint32_t get_baud_rate() const override { return 115200; }

    // called from a scheduler thread: brings the link up, then moves data
    // in both directions. Runs whether or not SERIALn_PROTOCOL is set, so
    // the link can be brought up before a GCS attaches.
    void update();

    // one bring-up attempt from the HAL boot path, before setup() can park
    // the firmware in an error loop. Records its progress in the boot marker.
    void boot_probe();

    // AP_Param table, registered from AP_Vehicle::var_info
    static const struct AP_Param::GroupInfo var_info[];

protected:
    void _begin(uint32_t baud, uint16_t rx_size, uint16_t tx_size) override;
    size_t _write(const uint8_t *buffer, size_t size) override;
    ssize_t _read(uint8_t *buffer, uint16_t count) override WARN_IF_UNUSED;
    uint32_t _available() override;
    bool _discard_input() override;
    void _end() override;
    void _flush() override;

private:
    bool connect();
    void write_pending();

    struct {
        // off by default: a board with the connector but no module must
        // still boot
        AP_Int8 enabled;

        // the access point to join, zero terminated
        AP_Int8 ssid[32];
        WiFiPassword password;

        // where the ground station listens
        AP_Int8 remote_ip[4];
        AP_Int16 remote_port;
        AP_Int16 local_port;

        // 0 = UDP, 1 = TCP client; the module has no TCP server mode
        AP_Int8 protocol;
    } params;

    WiFiSPI _wifi;

    bool _enabled;
    uint32_t _next_retry_ms;
    // A module that never answers must not keep stalling the main loop: each
    // failed connect() blocks on its own wait_idle() timeouts, and the scheduler
    // runs this from the main task, so MAVLink starves while it retries.
    uint8_t _connect_failures;
    uint32_t _next_poll_ms;

    // the module is the only writer of these two buffers, so one lock per
    // direction is enough
    ByteBuffer _readbuf{0};
    ByteBuffer _writebuf{0};
    Semaphore _read_lock;
    Semaphore _write_lock;

    // UDP batches the queued bytes into one datagram, so they have to be
    // flushed once a complete message has been written
    bool _udp;
};
