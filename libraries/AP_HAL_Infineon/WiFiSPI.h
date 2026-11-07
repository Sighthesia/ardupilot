#pragma once

#include "AP_HAL_Infineon.h"
#include "infineon.h"

/*
  Driver for the SeekFree "high speed WIFI SPI" module (逐飞科技 高速 WIFI SPI
  模块), the board the UluluDriveDayun hwdef wires onto SCB7.

  The module is a transparent Serial-to-WiFi bridge with a small packet
  protocol on top of SPI: every transfer sends a 4 byte header
  {command, reserve, length_lo, length_hi} followed by a payload, and the
  module answers with the same header layout. The INT pin is low while the
  module is busy, so a transfer has to wait for it to go high before and
  after the write.

  Protocol reference (GPL3, Chengdu SeekFree):
  https://gitee.com/seekfree/CYT4BB7_Library
  libraries/zf_device/zf_device_wifi_spi.c, shipped with the module under
  Docs/高速WIFI SPI模块/例程/CYT4BB7.

  The chip select is the SCB7 hardware select (P2.3 has SCB7_SPI_SELECT0),
  so the bus raises and drops it around each transfer itself.
 */

class Infineon::WiFiSPI {
public:
    enum class Command : uint8_t {
        Invalid1         = 0x00,
        Reset            = 0x01,
        Data             = 0x02,
        UDPSend          = 0x03,
        CloseSocket      = 0x04,
        SetWiFiInfo      = 0x10,
        SetSocketInfo    = 0x11,
        GetVersion       = 0x20,
        GetMacAddr       = 0x21,
        GetIPAddr        = 0x22,
        ReplyOK          = 0x80,
        ReplyError       = 0x81,
        ReplyDataStart   = 0x90,
        ReplyDataEnd     = 0x91,
        ReplyVersion     = 0xA0,
        ReplyMacAddr     = 0xA1,
        ReplyIPAddr      = 0xA2,
        Invalid2         = 0xFF,
    };

    struct Header {
        uint8_t command;
        uint8_t reserve;
        uint16_t length;
    } __attribute__((packed));

    static_assert(sizeof(Header) == 4, "the module header is 4 bytes on the wire");

    // payload of one SPI burst, both the request we clock out and the
    // reply the module clocks back
    static constexpr uint32_t max_payload = 64;

    /*
      A reply is always clocked as a fixed size frame, not just the header.
      The reference driver (zf_device_wifi_spi.c) transfers
      WIFI_SPI_RECVIVE_SIZE = 32 bytes for every reply and marks the value
      "do not modify"; reading only the 4 byte header leaves the module
      mid-frame, so the header that comes back is zero and every command
      looks rejected.
     */
    static constexpr uint32_t reply_frame = 32;
    static constexpr uint32_t max_ssid = 32;
    static constexpr uint32_t max_password = 64;
    static constexpr uint32_t timeouts_100us = 10000;    // one second

    WiFiSPI() {}

    // bring the module up: reset, join the access point, open a socket.
    // Returns false if any step failed; call again to retry.
    bool init(const char *ssid, const char *password,
              const char *remote_ip, uint16_t remote_port, uint16_t local_port,
              bool use_tcp);

    // data path, all of it is a no-op until init() succeeded
    bool available() const { return _initialised; }
    uint32_t send(const uint8_t *buffer, uint32_t length);
    uint32_t receive(uint8_t *buffer, uint32_t length);

    // UDP only: flush the bytes send() batched into one datagram. The
    // module would eventually send them on its own after 2ms of silence,
    // but a prompt flush keeps MAVLink latency low.
    bool udp_flush();

    // Version/MAC/IP strings as reported by the module, filled in during
    // init() for the boot banner. Empty when unknown.
    const char *version() const { return _version; }
    const char *mac_addr() const { return _mac_addr; }
    const char *ip_addr() const { return _ip_addr; }

private:
    bool wait_idle();
    bool burst(const uint8_t *send, uint8_t *recv, uint32_t len);
    bool write_command(Command command, uint16_t length,
                       const uint8_t *payload, uint32_t payload_len);
    bool read_reply(Header &reply, uint8_t *payload, uint32_t payload_len);
    bool set_parameter(Command command, const char *payload);
    bool get_parameter(Command command, Command expect, char *out, uint32_t out_len);
    bool reset_module();
    bool connect_wifi(const char *ssid, const char *password);
    bool connect_socket(const char *remote_ip, uint16_t remote_port, uint16_t local_port,
                        bool use_tcp);

    // INT is low while the module needs time; RST is active low
    static constexpr uint8_t int_pin = HAL_WIFI_SPI_INT_PIN;
    static constexpr uint8_t rst_pin = HAL_WIFI_SPI_RST_PIN;
    static constexpr uint8_t cs_pin = HAL_WIFI_SPI_CS_PIN;

    AP_HAL::OwnPtr<AP_HAL::Device> _dev{nullptr};
    bool _initialised = false;

    // set once the socket is up, so send() can tell UDP batching apart
    bool _udp = false;

    // scratch buffer the transfers go through, never touched concurrently
    uint8_t _tx_buf[sizeof(Header) + max_payload] {};

    char _version[16] {};
    char _mac_addr[24] {};
    char _ip_addr[24] {};
};
