/* Serial ESC integration reference: https://github.com/ArduPilot/ardupilot */
#pragma once

#include "AP_ESCBase_config.h"

#if AP_ESCBASE_ENABLED
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>
#include "ESCBase_Protocol.h"
#include "ESCBase_UpdateSession.h"

class AP_ESCBase : public AP_ESC_Telem_Backend {
public:
    AP_ESCBase();
    CLASS_NO_COPY(AP_ESCBase);
    static const AP_Param::GroupInfo var_info[];
    void update();
    // A zero-output push must not republish the stale SRV output cache.
    void stop_outputs();

    // Context of one GCS request.  The owner is the requesting
    // sysid/compid, the channel is the GCS link index and the device is the
    // SERIAL_CONTROL device echoed in the reply.  AP_ESCBase binds every
    // result to this context so one GCS cannot observe another's update.
    struct UpdateRequestContext {
        uint32_t owner;
        uint8_t channel;
        uint8_t device;
        UpdateRequestContext() : owner(0), channel(0), device(0) {}
        UpdateRequestContext(uint32_t owner_, uint8_t channel_, uint8_t device_)
            : owner(owner_), channel(channel_), device(device_) {}
    };

    // GCS-facing maintenance entry points.  The caller has already parsed the
    // bounded SERIAL_CONTROL request; raw UART access is not accepted here and
    // the ESC Bus UART stays owned by this driver.  BEGIN/ABORT/EXIT use
    // request_update_session(); ERASE/DATA/VERIFY/RUN use request_transfer(),
    // which is admitted only while the session is in maintenance and is bound
    // to the owner, node and UID admitted by BEGIN.  Every accepted request
    // produces bounded result events that update() sends back over the
    // requesting GCS link as SERIAL_CONTROL replies; a refused request
    // produces one REJECTED result.
    bool request_update_session(const ESCBus::UpdateRequest &request,
                                const UpdateRequestContext &context);
    bool request_transfer(const ESCBus::TransferRequest &request,
                          const UpdateRequestContext &context);

private:
    void thread();
    void receive(const ESCBus::Snapshot &snapshot, uint32_t now);
    void send_pending_replies();
    void queue_reply(const ESCBus::UpdateResult &result,
                     const UpdateRequestContext &context);
    bool permitted() const;
    bool safety_switch_not_engaged() const;
    uint16_t next_nonce();

    AP_Int8 _poll;
    AP_Int8 _poles;
    AP_Int16 _caps;
    AP_HAL::UARTDriver *_uart = nullptr;
    HAL_Semaphore _sem;
    HAL_Semaphore _reply_sem;
    ESCBus::Snapshot _snapshot;
    ESCBus::Parser _parser;
    ESCBus::Safety _safety;
    ESCBus::ReplyWindow _reply;
    ESCBus::UpdateSession _session;
    ESCBus::UpdateReplyQueue _replies;
    UpdateRequestContext _reply_context;
    bool _attempted = false;
    bool _suppress_push = false;
    uint32_t _generation = 0;
    uint32_t _normal_frame_sequence = 0;
    uint16_t _nonce = 0;
    uint8_t _seq = 0;
    uint8_t _next_node = 1;
    uint32_t _sent_frames = 0;
    uint32_t _tx_errors = 0;
    uint32_t _missed_replies = 0;
    uint32_t _received_frames = 0;
    uint16_t _status[ESCBus::NODE_COUNT] {};
};
#endif // AP_ESCBASE_ENABLED
