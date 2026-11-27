/*
  MAVLink SERIAL_CONTROL handling
 */

/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "GCS_config.h"

#if AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED

#include <AP_HAL/AP_HAL.h>
#include "GCS.h"
#include <AP_GPS/AP_GPS.h>
#include <AP_ESCBase/AP_ESCBase_config.h>
#if AP_ESCBASE_ENABLED
#include <SRV_Channel/SRV_Channel.h>
#endif

extern const AP_HAL::HAL& hal;

#if AP_ESCBASE_ENABLED
/*
  The ESC Bus UART is owned by AP_ESCBase and cannot be used as a raw
  SERIAL_CONTROL tunnel.  Only the version 2 bounded layouts are accepted: the
  11-byte BEGIN/ABORT session request, the version 2 typed transfer request and
  the 7- or 12-byte provisioning request.  The legacy 9-byte request is outside
  the transport bound, and baudrate, timeout and flow-control fields must stay
  zero.
 */
static void handle_escbase_serial_control(const mavlink_serial_control_t &packet,
                                          const mavlink_message_t &msg,
                                          mavlink_channel_t chan)
{
    if (!ESCBus::valid_update_transport(packet.flags, packet.baudrate,
                                        packet.timeout, packet.count)) {
        return;
    }

    if (msg.sysid == 0 || msg.compid == 0) {
        return;
    }
    const uint32_t owner = (uint32_t(msg.sysid) << 8) | msg.compid;
    SRV_Channels *srv = SRV_Channels::get_singleton();
    if (srv == nullptr) {
        return;
    }

    const ESCBus::UpdateRequestContext context(
        owner, uint8_t(chan - MAVLINK_COMM_0), packet.device);
    const uint8_t *data = reinterpret_cast<const uint8_t *>(packet.data);

    ESCBus::UpdateRequest request;
    if (ESCBus::parse_session_request(data, packet.count, request)) {
        srv->get_escbase().request_update_session(request, context);
        return;
    }

    // ERASE/DATA/VERIFY/RUN are admitted one at a time by the session.  A
    // rejected request is never queued or retried: a request that may already
    // have modified flash must not be replayed by the transport.  AP_ESCBase
    // reports the rejection back through the bounded result queue.
    ESCBus::TransferRequest transfer;
    if (ESCBus::parse_transfer_request(data, packet.count, transfer)) {
        srv->get_escbase().request_transfer(transfer, context);
        return;
    }

    // PROV_DISCOVER/PROV_IDENTIFY/PROV_ASSIGN are forwarded, not interpreted:
    // AP_ESCBase re-checks the safety gates, refuses a round while an update
    // session is admitted, and reports every answering node back to this
    // owner and link.
    ESCBus::ProvisionRequest provision;
    if (ESCBus::parse_provision_request(data, packet.count, provision)) {
        srv->get_escbase().request_provisioning(provision, context);
    }
}

static bool is_escbase_control_target(const mavlink_serial_control_t &packet)
{
    AP_HAL::UARTDriver *candidate = nullptr;
    switch (packet.device) {
    case SERIAL_CONTROL_DEV_TELEM1: {
        GCS_MAVLINK *link = gcs().chan(1);
        candidate = link != nullptr ? link->get_uart() : nullptr;
        break;
    }
    case SERIAL_CONTROL_DEV_TELEM2: {
        GCS_MAVLINK *link = gcs().chan(2);
        candidate = link != nullptr ? link->get_uart() : nullptr;
        break;
    }
    case SERIAL_CONTROL_DEV_GPS1:
        candidate = hal.serial(3);
        break;
    case SERIAL_CONTROL_DEV_GPS2:
        candidate = hal.serial(4);
        break;
    case SERIAL_CONTROL_SERIAL0 ... SERIAL_CONTROL_SERIAL9: {
        const uint8_t id = packet.device - SERIAL_CONTROL_SERIAL0;
        const AP_SerialManager::UARTState *state = AP::serialmanager().get_state_by_id(id);
        if (state != nullptr &&
            state->get_protocol() == AP_SerialManager::SerialProtocol_ESCBase) {
            // Reject on the configured protocol even if the UART has not been
            // discovered yet, so a null candidate cannot fall through to the
            // generic raw path.
            return true;
        }
        candidate = AP::serialmanager().get_serial_by_id(id);
        break;
    }
    default:
        return false;
    }
    if (candidate == nullptr) {
        return false;
    }
    return candidate == AP::serialmanager().find_serial(AP_SerialManager::SerialProtocol_ESCBase, 0);
}
#endif  // AP_ESCBASE_ENABLED

bool GCS_MAVLINK::send_serial_control_reply(uint8_t device, const uint8_t *data, uint8_t count)
{
    if (data == nullptr || count == 0) {
        return false;
    }
    mavlink_serial_control_t packet {};
    if (count > sizeof(packet.data)) {
        return false;
    }
    if (!HAVE_PAYLOAD_SPACE(chan, SERIAL_CONTROL)) {
        return false;
    }
    packet.device = device;
    packet.flags = SERIAL_CONTROL_FLAG_REPLY;
    packet.count = count;
    memcpy(packet.data, data, count);
    _mav_finalize_message_chan_send(chan,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL,
                                    (const char *)&packet,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_MIN_LEN,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_LEN,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_CRC);
    return true;
}

/**
   handle a SERIAL_CONTROL message
 */
void GCS_MAVLINK::handle_serial_control(const mavlink_message_t &msg)
{
    mavlink_serial_control_t packet;
    mavlink_msg_serial_control_decode(&msg, &packet);

    AP_HAL::UARTDriver *port = nullptr;
    AP_HAL::BetterStream *stream = nullptr;

    if (packet.flags & SERIAL_CONTROL_FLAG_REPLY) {
        // how did this packet get to us?
        return;
    }

    bool exclusive = (packet.flags & SERIAL_CONTROL_FLAG_EXCLUSIVE) != 0;

#if AP_ESCBASE_ENABLED
    if (is_escbase_control_target(packet)) {
        handle_escbase_serial_control(packet, msg, chan);
        return;
    }
#endif

    switch (packet.device) {
    case SERIAL_CONTROL_DEV_TELEM1: {
        GCS_MAVLINK *link = gcs().chan(1);
        if (link == nullptr) {
            break;
        }
        stream = port = link->get_uart();
        link->lock(exclusive);
        break;
    }
    case SERIAL_CONTROL_DEV_TELEM2: {
        GCS_MAVLINK *link = gcs().chan(2);
        if (link == nullptr) {
            break;
        }
        stream = port = link->get_uart();
        link->lock(exclusive);
        break;
    }
#if AP_GPS_ENABLED
    case SERIAL_CONTROL_DEV_GPS1:
        stream = port = hal.serial(3);
        AP::gps().lock_port(0, exclusive);
        break;
    case SERIAL_CONTROL_DEV_GPS2:
        stream = port = hal.serial(4);
        AP::gps().lock_port(1, exclusive);
        break;
#endif  // AP_GPS_ENABLED
    case SERIAL_CONTROL_SERIAL0 ... SERIAL_CONTROL_SERIAL9: {
        // direct access to a SERIALn port
        stream = port = AP::serialmanager().get_serial_by_id(packet.device - SERIAL_CONTROL_SERIAL0);

        // see if we need to lock mavlink
        for (uint8_t i=0; i<gcs().num_gcs(); i++) {
            GCS_MAVLINK *link = gcs().chan(i);
            if (link == nullptr || link->get_uart() != port) {
                continue;
            }
            link->lock(exclusive);
            break;
        }
        break;
    }

    default:
        // not supported yet
        return;
    }
    if (stream == nullptr) {
        // this is probably very bad
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
        AP_HAL::panic("stream is nullptr");
#endif
        return;
    }

    if (exclusive && port != nullptr) {
        // force flow control off for exclusive access. This protocol
        // is used to talk to bootloaders which may not have flow
        // control support
        port->set_flow_control(AP_HAL::UARTDriver::FLOW_CONTROL_DISABLE);
    }

    // optionally change the baudrate
    if (packet.baudrate != 0 && port != nullptr) {
        port->begin(packet.baudrate);
    }

    // write the data
    if (packet.count != 0) {
        if (packet.count > sizeof(packet.data)) {
            packet.count = sizeof(packet.data);
        }

        if ((packet.flags & SERIAL_CONTROL_FLAG_BLOCKING) == 0) {
            stream->write(packet.data, packet.count);
        } else {
            const uint8_t *data = &packet.data[0];
            uint8_t count = packet.count;
            while (count > 0) {
                while (stream->txspace() <= 0) {
                    hal.scheduler->delay(5);
                }
                uint16_t n = stream->txspace();
                if (n > count) {
                    n = count;
                }
                stream->write(data, n);
                data += n;
                count -= n;
            }
        }
    }

    if ((packet.flags & SERIAL_CONTROL_FLAG_RESPOND) == 0) {
        // no response expected
        return;
    }

    uint8_t flags = packet.flags;

more_data:
    // sleep for the timeout
    while (packet.timeout != 0 && 
           stream->available() < (int16_t)sizeof(packet.data)) {
        hal.scheduler->delay(1);
        packet.timeout--;
    }

    packet.flags = SERIAL_CONTROL_FLAG_REPLY;

    // work out how many bytes are available
    int16_t available = stream->available();
    if (available < 0) {
        available = 0;
    }
    if (available > (int16_t)sizeof(packet.data)) {
        available = sizeof(packet.data);
    }
    if (available == 0 && (flags & SERIAL_CONTROL_FLAG_BLOCKING) == 0) {
        return;
    }

    if (packet.flags & SERIAL_CONTROL_FLAG_BLOCKING) {
        while (!HAVE_PAYLOAD_SPACE(chan, SERIAL_CONTROL)) {
            hal.scheduler->delay(1);
        }
    } else {
        if (!HAVE_PAYLOAD_SPACE(chan, SERIAL_CONTROL)) {
            // no space for reply
            return;
        }
    }

    // read any reply data
    packet.count = 0;
    memset(packet.data, 0, sizeof(packet.data));
    while (available > 0) {
        packet.data[packet.count++] = (uint8_t)stream->read();
        available--;
    }

    // and send the reply
    _mav_finalize_message_chan_send(chan, 
                                    MAVLINK_MSG_ID_SERIAL_CONTROL,
                                    (const char *)&packet,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_MIN_LEN,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_LEN,
                                    MAVLINK_MSG_ID_SERIAL_CONTROL_CRC);
    if ((flags & SERIAL_CONTROL_FLAG_MULTI) && packet.count != 0) {
        if (flags & SERIAL_CONTROL_FLAG_BLOCKING) {
            hal.scheduler->delay(1);
        }
        goto more_data;
    }
}

#endif  // AP_MAVLINK_MSG_SERIAL_CONTROL_ENABLED
