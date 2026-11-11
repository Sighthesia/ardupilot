#include "AP_HAL_Infineon.h"

#include <stdio.h>
#include <string.h>

#include <AP_Math/AP_Math.h>

#include "WiFiSPI.h"
#include "BootMarker.h"

using namespace Infineon;

extern const AP_HAL::HAL& hal;

/*
  The reference driver waits for INT high before writing a command and again
  before fetching its reply.
 */
bool Infineon::WiFiSPI::wait_idle(uint32_t timeout_ms)
{
    const uint32_t polls = timeout_ms * 100;
    for (uint32_t i = 0; i < polls; i++) {
        if (Cy_GPIO_Read(MAKE_PORT(int_pin), MAKE_NUM(int_pin)) != 0) {
            return true;
        }
        Cy_SysLib_DelayUs(10);
    }
    return false;
}

/*
  One SPI burst on a single chip select assertion: clock len bytes out and
  len bytes back. The module answers byte by byte, so the reply header always
  arrives while the request header is being clocked and the caller has to
  keep clocking to receive the payload.
 */
bool Infineon::WiFiSPI::burst(const uint8_t *send, uint8_t *recv, uint32_t len)
{
    if (!_dev) {
        return false;
    }
    if (len > sizeof(_tx_buf)) {
        return false;
    }

    memcpy(_tx_buf, send, len);

    /*
      Full duplex in one chip select assertion: the module shifts its reply
      out while our request is shifted in, so both buffers have to be clocked
      together. The Infineon SPIDevice implements the single buffer form as
      one bus transaction, whereas transfer() would run the halves one after
      the other under separate assertions.
     */
    bool ok;
    {
        WITH_SEMAPHORE(_dev->get_semaphore());
        ok = _dev->transfer_fullduplex(_tx_buf, len);
    }
    if (ok) {
        memcpy(recv, _tx_buf, len);
    }
    return ok;
}

/*
  Reference: https://gitee.com/seekfree/CYT4BB7_Library
  libraries/zf_device/zf_device_wifi_spi.c: wifi_spi_transfer_data(),
  wifi_spi_read_buffer() and wifi_spi_udp_send_now(). Data transactions clock
  at least 32 reply payload bytes under the same CS as the request header.
  A single full-duplex burst also clocks the outgoing tail when it exceeds
  32 bytes; short outgoing payloads are zero padded to 32 bytes.
 */
bool Infineon::WiFiSPI::exchange_data(Command command, const uint8_t *payload,
                                      uint16_t payload_len, Header &reply)
{
    if (payload_len > max_payload || (payload_len > 0 && payload == nullptr)) {
        return false;
    }
    // Reserve a whole reply before sending: send() must not consume incoming
    // data that receive() has not yet had room to return.
    if (_rx_queue.space() < recvive_size) {
        _rx_queue_overflows++;
        return false;
    }
    if (!wait_idle()) {
        return false;
    }

    Header header {};
    header.command = uint8_t(command);
    header.length = payload_len;
    uint8_t tx[sizeof(Header) + max_payload] {};
    uint8_t rx[sizeof(Header) + max_payload] {};
    memcpy(tx, &header, sizeof(Header));
    if (payload_len > 0) {
        memcpy(&tx[sizeof(Header)], payload, payload_len);
    }
    const uint32_t frame = sizeof(Header) + MAX(uint32_t(payload_len), recvive_size);
    if (!burst(tx, rx, frame)) {
        return false;
    }
    Cy_SysLib_DelayUs(20);
    memcpy(&reply, rx, sizeof(Header));
    return queue_data_reply(reply, &rx[sizeof(Header)], recvive_size);
}

bool Infineon::WiFiSPI::queue_data_reply(const Header &reply, const uint8_t *payload,
                                         uint32_t payload_len)
{
    if (reply.command != uint8_t(Command::ReplyDataStart) &&
        reply.command != uint8_t(Command::ReplyDataEnd)) {
        return true;
    }
    if (reply.length > recvive_size || reply.length > payload_len ||
        _rx_queue.space() < reply.length) {
        _rx_queue_overflows++;
        return false;
    }
    return _rx_queue.write(payload, reply.length) == reply.length;
}

/*
  Send a parameter command header plus an optional payload, discarding the
  command phase response. Parameter commands fetch their reply separately.
 */
bool Infineon::WiFiSPI::write_command(Command command, uint16_t length,
                                     const uint8_t *payload, uint32_t payload_len)
{
    if (payload_len > max_payload) {
        return false;
    }

    Header header {};
    header.command = uint8_t(command);
    header.length = length;

    uint8_t tx[sizeof(Header) + max_payload] {};
    uint8_t rx[sizeof(Header) + max_payload] {};

    memcpy(tx, &header, sizeof(Header));
    if (payload != nullptr && payload_len > 0) {
        memcpy(&tx[sizeof(Header)], payload, payload_len);
    }

    const uint32_t cmd_len = sizeof(Header) + payload_len;
    if (!burst(tx, rx, cmd_len)) {
        return false;
    }

    // Record the bytes received during the command phase for diagnostics.
    for (uint32_t i = 0; i < 8 && i < cmd_len; i++) {
        infineon_wifi_diag[16 + i] = rx[i];
    }
    // what the SCB reports right after the command burst
    infineon_wifi_diag[6] = ((CySCB_Type*)0x40670000)->RX_FIFO_STATUS;
    infineon_wifi_diag[7] = ((CySCB_Type*)0x40670000)->SPI_STATUS;

    // the reply header is only valid once the module is idle again, so do
    // not interpret these bytes here
    return true;
}

/*
  Fetch the pending reply. A DATA command with a zero length asks the module
  to hand back whatever it has buffered, framed by REPLY_DATA_START /
  REPLY_DATA_END.
 */
bool Infineon::WiFiSPI::read_reply(Header &reply, uint8_t *payload, uint32_t payload_len)
{
    if (payload_len > max_payload) {
        return false;
    }

    Header header {};
    header.command = uint8_t(Command::Data);
    header.length = 0;

    const uint32_t frame = sizeof(Header) + payload_len;
    if (frame > sizeof(_tx_buf)) {
        return false;
    }

    uint8_t tx[sizeof(Header) + max_payload] {};
    uint8_t rx[sizeof(Header) + max_payload] {};

    memcpy(tx, &header, sizeof(Header));

    if (!burst(tx, rx, frame)) {
        return false;
    }

    // The reference driver waits 20us after the DATA frame.
    Cy_SysLib_DelayUs(20);

    // Record the raw reply bytes alongside the decoded header.
    for (uint32_t i = 0; i < 8 && i < frame; i++) {
        infineon_wifi_diag[8 + i] = rx[i];
    }

    memcpy(&reply, rx, sizeof(Header));

    if (payload != nullptr && payload_len > 0) {
        const uint32_t valid = MIN(uint32_t(reply.length), payload_len);
        memcpy(payload, &rx[sizeof(Header)], valid);
    }

    return true;
}

// a command with a payload, acknowledged with REPLY_OK
bool Infineon::WiFiSPI::set_parameter(Command command, const char *payload,
                                       uint32_t timeout_ms)
{
    const uint32_t length = payload == nullptr ? 0 : strlen(payload);
    if (length > max_payload) {
        return false;
    }

    if (!wait_idle(timeout_ms)) {
        infineon_wifi_diag[5] = 0x1000;      // wait before write timed out
        return false;
    }
    if (!write_command(command, uint16_t(length),
                       reinterpret_cast<const uint8_t *>(payload), length)) {
        infineon_wifi_diag[5] = 0x2000;      // write failed
        return false;
    }
    if (!wait_idle(timeout_ms)) {
        infineon_wifi_diag[5] = 0x3001;      // wait after write timed out
        return false;
    }

    Header reply {};
    if (!read_reply(reply, nullptr, 0)) {
        infineon_wifi_diag[5] = 0xDEAD;      // read_reply failed
        return false;
    }
    infineon_wifi_diag[5] = (uint32_t(reply.command) << 16) | uint32_t(reply.length);

    const bool acknowledged = reply.command == uint8_t(Command::ReplyOK);
    Cy_SysLib_DelayUs(20);
    return acknowledged;
}

// a command that answers with its own command byte and a short string
bool Infineon::WiFiSPI::get_parameter(Command command, Command expect,
                                     char *out, uint32_t out_len)
{
    if (!wait_idle(default_timeout_ms)) {
        return false;
    }
    if (!write_command(command, 0, nullptr, 0)) {
        return false;
    }
    if (!wait_idle(default_timeout_ms)) {
        return false;
    }

    /*
      The reference driver's transfer length is payload bytes after the
      header: WIFI_SPI_RECVIVE_SIZE is 32, for a 36-byte reply frame.
     */
    Header reply {};
    uint8_t payload[max_payload] {};
    if (!read_reply(reply, payload, recvive_size)) {
        return false;
    }

    if (reply.command != uint8_t(expect)) {
        return false;
    }

    const uint32_t valid = MIN(MIN(uint32_t(reply.length), uint32_t(sizeof(payload))), out_len - 1);
    memcpy(out, payload, valid);
    out[valid] = '\0';
    return true;
}

bool Infineon::WiFiSPI::reset_module()
{
    if (!wait_idle(default_timeout_ms)) {
        return false;
    }
    // the reference driver marks a reset with the magic 0xA5A5 length and
    // does not expect a reply
    return write_command(Command::Reset, 0xA5A5, nullptr, 0);
}

bool Infineon::WiFiSPI::connect_wifi(const char *ssid, const char *password)
{
    if (ssid == nullptr || ssid[0] == '\0') {
        return false;
    }
    if (strlen(ssid) > max_ssid) {
        return false;
    }

    // "ssid\r\npassword\r\n", or just "ssid\r\n" for an open network
    char payload[max_ssid + max_password + 4] {};
    if (password != nullptr && password[0] != '\0') {
        if (strlen(password) > max_password) {
            return false;
        }
        snprintf(payload, sizeof(payload), "%s\r\n%s\r\n", ssid, password);
    } else {
        snprintf(payload, sizeof(payload), "%s\r\n", ssid);
    }

    // the payload is longer than one burst only for long credentials, so
    // the slow path is not worth it; truncation is caught above
    return set_parameter(Command::SetWiFiInfo, payload, connect_timeout_ms);
}

bool Infineon::WiFiSPI::connect_socket(const char *remote_ip, uint16_t remote_port,
                                      uint16_t local_port, bool use_tcp)
{
    if (remote_ip == nullptr || remote_ip[0] == '\0') {
        return false;
    }

    // "type\r\nip\r\nport\r\nlocal_port\r\n"
    char payload[64] {};
    snprintf(payload, sizeof(payload), "%s\r\n%s\r\n%u\r\n%u\r\n",
             use_tcp ? "TCP" : "UDP", remote_ip, unsigned(remote_port), unsigned(local_port));

    return set_parameter(Command::SetSocketInfo, payload);
}

bool Infineon::WiFiSPI::init(const char *ssid, const char *password,
                            const char *remote_ip, uint16_t remote_port, uint16_t local_port,
                            bool use_tcp)
{
    /*
      Configure INT as a pull-down input, matching the reference driver's
      gpio_init(WIFI_SPI_INT_PIN, GPI, 0, GPI_PULL_DOWN). RST is a GPIO output.
     */
    Cy_GPIO_Pin_FastInit(MAKE_PORT(int_pin), MAKE_NUM(int_pin),
                         CY_GPIO_DM_PULLDOWN, 1, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(MAKE_PORT(rst_pin), MAKE_NUM(rst_pin),
                         CY_GPIO_DM_STRONG_IN_OFF, 1, HSIOM_SEL_GPIO);

    // read back through the PDL so the compiler cannot fold the two loads
    // together; record the per-pin HSIOM selector and the raw CFG nibbles
    infineon_wifi_diag[14] = (uint32_t)Cy_GPIO_GetHSIOM(MAKE_PORT(int_pin), MAKE_NUM(int_pin)) |
                             ((uint32_t)Cy_GPIO_GetHSIOM(MAKE_PORT(rst_pin), MAKE_NUM(rst_pin)) << 8);
    infineon_wifi_diag[15] = GPIO_PRT_CFG(MAKE_PORT(int_pin));

    if (!_dev) {
        _dev = hal.spi->get_device(HAL_WIFI_SPI_SPIDEV);
        if (!_dev) {
            return false;
        }
        // SPI mode and the high-speed clock rate are configured in hwdef.
        _dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    }

    // Configure chip select as GPIO so each burst can deassert it.
    Cy_GPIO_Pin_FastInit(MAKE_PORT(cs_pin), MAKE_NUM(cs_pin),
                         CY_GPIO_DM_STRONG_IN_OFF, 1, HSIOM_SEL_GPIO);

    // hardware reset, then give the module time to boot its radio
    Cy_GPIO_Write(MAKE_PORT(rst_pin), MAKE_NUM(rst_pin), 0);
    Cy_SysLib_Delay(10);
    Cy_GPIO_Write(MAKE_PORT(rst_pin), MAKE_NUM(rst_pin), 1);
    Cy_SysLib_Delay(100);

    _initialised = false;
    _udp = !use_tcp;

    /*
      Match the reference driver's wifi_spi_init(): pulse RST, wait 100ms,
      then connect WiFi. It does not call the separate wifi_spi_reset().
     */
    infineon_wifi_diag[0] = 2;       // reset pin pulsed, module left to boot
    infineon_wifi_diag[13] = GPIO_PRT_CFG(MAKE_PORT(int_pin));

    infineon_wifi_diag[20] = GPIO_PRT_CFG(MAKE_PORT(int_pin));   // before connect_wifi
    const bool cw = connect_wifi(ssid, password);
    infineon_wifi_diag[21] = GPIO_PRT_CFG(MAKE_PORT(int_pin));   // after connect_wifi
    if (!cw) {
        infineon_wifi_diag[0] = 3;   // SetWiFiInfo rejected
        return false;
    }
    infineon_wifi_diag[0] = 4;       // joined
    if (!connect_socket(remote_ip, remote_port, local_port, use_tcp)) {
        infineon_wifi_diag[0] = 5;   // SetSocketInfo rejected
        return false;
    }
    infineon_wifi_diag[0] = 6;       // socket configured

    /*
      Record what the module reports about itself. These are best effort: a
      timeout here means the module did not answer a diagnostic query, not
      that the link is down, so it must never fail the bring-up.
     */
    infineon_wifi_diag[1] = get_parameter(Command::GetVersion, Command::ReplyVersion, _version, sizeof(_version)) ? 1 : 0;
    infineon_wifi_diag[2] = get_parameter(Command::GetMacAddr, Command::ReplyMacAddr, _mac_addr, sizeof(_mac_addr)) ? 1 : 0;
    infineon_wifi_diag[3] = get_parameter(Command::GetIPAddr, Command::ReplyIPAddr, _ip_addr, sizeof(_ip_addr)) ? 1 : 0;
    // second sample: did anything inside init() undo the pin setup?
    infineon_wifi_diag[13] = GPIO_PRT_CFG(MAKE_PORT(int_pin));
    infineon_wifi_diag[4] = 1;       // init completed

    _initialised = true;
    return true;
}

/*
  Send data to the peer. The module wants at most one burst of payload per
  command, so a longer buffer is split.
 */
uint32_t Infineon::WiFiSPI::send(const uint8_t *buffer, uint32_t length)
{
    if (!_initialised || buffer == nullptr || length == 0) {
        return length;
    }

    uint32_t sent = 0;
    while (sent < length) {
        const uint32_t chunk = MIN(length - sent, max_payload);

        Header reply {};
        if (!exchange_data(Command::Data, &buffer[sent], uint16_t(chunk), reply)) {
            break;
        }
        sent += chunk;
    }

    return length - sent;
}

/*
  Pull whatever the module has buffered for us. The reply is framed with
  REPLY_DATA_START until the last chunk, which is REPLY_DATA_END, so keep
  asking while the module reports more. A short read is normal: call again.
 */
uint32_t Infineon::WiFiSPI::receive(uint8_t *buffer, uint32_t length)
{
    if (!_initialised || buffer == nullptr || length == 0) {
        return 0;
    }

    uint32_t received = _rx_queue.read(buffer, length);

    // Bound exchanges so a chatty peer cannot stall the caller. Each poll is
    // one DATA header + 32-byte reply, with one wait_idle() in exchange_data().
    for (uint8_t i = 0; i < 4 && received < length; i++) {
        Header reply {};
        if (!exchange_data(Command::Data, nullptr, 0, reply)) {
            break;
        }
        received += _rx_queue.read(&buffer[received], length - received);
        if (reply.command != uint8_t(Command::ReplyDataStart)) {
            break;
        }
    }

    return received;
}

/*
  Flush the datagram that send() batched up.

  In UDP mode the module collects the payload of successive DATA commands and
  sends it as one datagram after 2 ms of silence. Waiting that long adds a
  packet worth of latency to every MAVLink message, so the flush is explicit
  once a complete message has been queued.
 */
bool Infineon::WiFiSPI::udp_flush()
{
    if (!_initialised || !_udp) {
        return false;
    }

    // The reference's wifi_spi_udp_send_now() clocks a full 36-byte UDPSend
    // exchange first, retaining any incoming data, then fetches the 4-byte ACK.
    Header reply {};
    if (!exchange_data(Command::UDPSend, nullptr, 0, reply)) {
        return false;
    }
    if (!wait_idle()) {
        return false;
    }

    if (!read_reply(reply, nullptr, 0)) {
        return false;
    }

    return reply.command == uint8_t(Command::ReplyOK);
}
