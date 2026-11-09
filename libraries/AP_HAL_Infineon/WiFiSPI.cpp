#include "AP_HAL_Infineon.h"

#include <stdio.h>
#include <string.h>

#include <AP_Math/AP_Math.h>

#include "WiFiSPI.h"
#include "BootMarker.h"

using namespace Infineon;

extern const AP_HAL::HAL& hal;

/*
  INT is low while the module needs time. It is asserted as soon as the
  request header has been clocked in, so the wait happens twice per command:
  once before the write and once before the reply is fetched. Matching the
  reference driver here matters more than saving the second wait: the module
  fills its reply buffer in the gap and a premature read returns stale bytes.
 */
bool Infineon::WiFiSPI::wait_idle()
{
    for (uint32_t i = 0; i < timeouts_100us; i++) {
        if (Cy_GPIO_Read(MAKE_PORT(int_pin), MAKE_NUM(int_pin)) != 0) {
            return true;
        }
        Cy_SysLib_DelayUs(100);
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
  Send a command header plus an optional payload, discarding whatever the
  module echoes back. This is the write half of every command.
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

    /*
      The command phase also clocks bytes back: the module starts driving
      MISO as soon as it has decoded the header. Recording them shows whether
      the module saw the command at all, separately from whether the reply
      phase could read the answer.
     */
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

    /*
      The reference driver clocks two different reply sizes:

        set_parameter()  -> wifi_spi_transfer_command(head, 0),  i.e. 4 bytes
        get_parameter()  -> wifi_spi_transfer_command(head, 32), i.e. 32 bytes

      so the frame size belongs to the caller, not to this function. Forcing a
      fixed 32 bytes on the acknowledged commands leaves the module shifting
      extra bytes after the reply and the header comes back zero.
     */
    const uint32_t frame = MAX(sizeof(Header), sizeof(Header) + payload_len);
    if (frame > sizeof(_tx_buf)) {
        return false;
    }

    uint8_t tx[sizeof(Header) + max_payload] {};
    uint8_t rx[sizeof(Header) + max_payload] {};

    memcpy(tx, &header, sizeof(Header));

    if (!burst(tx, rx, frame)) {
        return false;
    }

    // the reference driver sleeps 20us after the DATA frame before it reads
    // the reply byte, so the module can fill the rest of the frame
    Cy_SysLib_DelayUs(20);

    /*
      Record the bytes the module actually clocked back, not just the header.
      A header of 0x00000000 is ambiguous on its own: it can mean the module
      replied with zeros, or that the burst returned stale FIFO contents. The
      raw bytes tell those apart, and they are captured under the firmware's
      real timing, which an SWD probe cannot reproduce.
     */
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
bool Infineon::WiFiSPI::set_parameter(Command command, const char *payload)
{
    const uint32_t length = payload == nullptr ? 0 : strlen(payload);
    if (length > max_payload) {
        return false;
    }

    if (!wait_idle()) {
        return false;
    }
    if (!write_command(command, uint16_t(length),
                       reinterpret_cast<const uint8_t *>(payload), length)) {
        return false;
    }
    if (!wait_idle()) {
        return false;
    }

    Header reply {};
    if (!read_reply(reply, nullptr, 0)) {
        infineon_wifi_diag[5] = 0xDEAD;      // read_reply failed
        return false;
    }
    infineon_wifi_diag[5] = (uint32_t(reply.command) << 16) | uint32_t(reply.length);

    return reply.command == uint8_t(Command::ReplyOK);
}

// a command that answers with its own command byte and a short string
bool Infineon::WiFiSPI::get_parameter(Command command, Command expect,
                                     char *out, uint32_t out_len)
{
    if (!wait_idle()) {
        return false;
    }
    if (!write_command(command, 0, nullptr, 0)) {
        return false;
    }
    if (!wait_idle()) {
        return false;
    }

    /*
      get_parameter() in the reference driver clocks WIFI_SPI_RECVIVE_SIZE
      (32) bytes, not the size of the caller's buffer, and marks that value
      "do not modify". Ask for exactly that.
     */
    Header reply {};
    uint8_t payload[max_payload] {};
    if (!read_reply(reply, payload, reply_frame - sizeof(Header))) {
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
    if (!wait_idle()) {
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
    return set_parameter(Command::SetWiFiInfo, payload);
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
      Bring the two handshake pins up before anything else. They are not SPI
      signals, so the bus definition does not own them, and the module will
      not answer at all until INT is a proper input.
     */
    /*
      INT must be a digital input. CY_GPIO_DM_HIGHZ looks like the obvious
      choice but on this IP it is 0x08, whose drive-mode field (bits 0..2) is
      0 - that is CY_GPIO_DM_ANALOG, so the pin ends up in analog mode and
      the level can never be read. PRT0_CFG confirmed it: P0.2 read back as
      nibble 0x0 after this call. PULLUP (0x0A) is drive mode 2 with the
      input buffer on, which is a real digital input.
     */
    Cy_GPIO_Pin_FastInit(MAKE_PORT(int_pin), MAKE_NUM(int_pin),
                         CY_GPIO_DM_PULLUP, 1, HSIOM_SEL_GPIO);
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
        // SPI mode 3 and the clock rate are fixed in hwdef; the module caps
        // out at 50 Mbit/s in mode 3, which 2.5 MHz is far below
        _dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    }

    /*
      INT is an input the module drives and RST an output we drive. Neither
      is a SPI signal, so the bus definition does not own them and they have
      to be configured here, once, before the first handshake.

      Cy_GPIO_Pin_FastInit() does not work for these two pins on this board.
      It is called with the right arguments (verified in the disassembly:
      pinNum 2 and 3, driveMode 0x8 and 0x6, hsiom 0) and it computes the
      right HSIOM address, yet PRT0 reads back unchanged afterwards -
      HSIOM 0x1111 (both pins still on SCB0 UART RTS/CTS, sel 17) and
      CFG 0x666A (P0.2 a strong output with the input buffer off). The same
      writes issued over SWD do stick, so the registers are writable; only
      the call from the firmware is lost. Writing the two registers directly
      is what makes the pins actually change, and with INT on the right
      drive mode the module starts answering on MISO instead of leaving the
      line at its pull-up.
     */
    /*
      The chip select is a plain GPIO, not the SCB7 hardware select: the
      module needs CS raised between frames and a hardware select with
      SSEL_CONTINUOUS stays asserted across transfers. After reset P2.3 still
      carries the SCB7 SELECT0 alternate function, so unless the pin is
      switched to GPIO here the SCB drives it as well and the module sees a
      chip select that never deasserts.
     */
    Cy_GPIO_Pin_FastInit(MAKE_PORT(cs_pin), MAKE_NUM(cs_pin),
                         CY_GPIO_DM_STRONG_IN_OFF, 1, HSIOM_SEL_GPIO);

    // hardware reset, then give the module time to boot its radio
    Cy_GPIO_Write(MAKE_PORT(rst_pin), MAKE_NUM(rst_pin), 0);
    Cy_SysLib_Delay(10);
    Cy_GPIO_Write(MAKE_PORT(rst_pin), MAKE_NUM(rst_pin), 1);
    Cy_SysLib_Delay(100);

    _initialised = false;
    _udp = !use_tcp;

    if (!reset_module()) {
        infineon_wifi_diag[0] = 1;   // reset failed
        return false;
    }
    // a reset needs a moment before the next handshake is answered
    Cy_SysLib_Delay(20);
    infineon_wifi_diag[0] = 2;       // reset ok
    // third sample: reset_module() has run a full SPI transaction by now
    infineon_wifi_diag[13] = GPIO_PRT_CFG(MAKE_PORT(int_pin));

    infineon_wifi_diag[12] = GPIO_PRT_CFG(MAKE_PORT(int_pin));   // before connect_wifi
    const bool cw = connect_wifi(ssid, password);
    infineon_wifi_diag[11] = GPIO_PRT_CFG(MAKE_PORT(int_pin));   // after connect_wifi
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

        if (!wait_idle()) {
            break;
        }
        if (!write_command(Command::Data, uint16_t(chunk), &buffer[sent], chunk)) {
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

    uint32_t received = 0;

    // bound the number of exchanges so a chatty peer cannot stall the caller
    for (uint8_t i = 0; i < 4 && received < length; i++) {
        if (!wait_idle()) {
            break;
        }
        if (!write_command(Command::Data, 0, nullptr, 0)) {
            break;
        }
        if (!wait_idle()) {
            break;
        }

        Header reply {};
        uint8_t payload[max_payload] {};
        if (!read_reply(reply, payload, sizeof(payload))) {
            break;
        }

        if (reply.command != uint8_t(Command::ReplyDataStart) &&
            reply.command != uint8_t(Command::ReplyDataEnd)) {
            break;
        }

        const uint32_t copy = MIN(MIN(uint32_t(reply.length), uint32_t(sizeof(payload))),
                                  length - received);
        if (copy > 0) {
            memcpy(&buffer[received], payload, copy);
            received += copy;
        }

        if (reply.command == uint8_t(Command::ReplyDataEnd)) {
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

    if (!wait_idle()) {
        return false;
    }
    if (!write_command(Command::UDPSend, 0, nullptr, 0)) {
        return false;
    }
    if (!wait_idle()) {
        return false;
    }

    Header reply {};
    if (!read_reply(reply, nullptr, 0)) {
        return false;
    }

    return reply.command == uint8_t(Command::ReplyOK);
}
