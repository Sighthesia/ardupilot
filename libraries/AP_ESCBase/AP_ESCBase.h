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

    // GCS-facing maintenance entry points.  The caller has already parsed the
    // bounded version 2 SERIAL_CONTROL request; raw UART access is not
    // accepted here and the ESC Bus UART stays owned by this driver.
    // BEGIN/ABORT use request_update_session(); ERASE/DATA/VERIFY/RUN use
    // request_transfer(), which is admitted only while the session is in
    // maintenance and is bound to the owner, GCS link, SERIAL_CONTROL device,
    // node and UID admitted by BEGIN.  Every accepted request produces bounded
    // result events that update() sends back over the requesting GCS link as
    // SERIAL_CONTROL replies; a refused request produces one REJECTED result.
    bool request_update_session(const ESCBus::UpdateRequest &request,
                                const ESCBus::UpdateRequestContext &context);
    bool request_transfer(const ESCBus::TransferRequest &request,
                          const ESCBus::UpdateRequestContext &context);
    // PROV_DISCOVER/PROV_IDENTIFY/PROV_ASSIGN.  One bounded round, mutually
    // exclusive with an update session, admitted only while disarmed with the
    // safety switch not engaged and no emergency stop.  The round holds every
    // output at zero and pauses the 1 kHz CTRL cadence, and reports each
    // answering node back to the same owner and GCS link.
    bool request_provisioning(const ESCBus::ProvisionRequest &request,
                              const ESCBus::UpdateRequestContext &context);

private:
    // Latest TEL snapshot per node.  The worker thread writes it under _sem and
    // the vehicle thread reads it there, because MAVLink text may not be
    // generated from the worker: it runs at timer priority and GCS_SEND_TEXT
    // from there corrupts the GCS stream.
    struct NodeTelem {
        uint16_t status;
        uint8_t state;
        uint16_t erpm;
        uint16_t voltage_cV;
        uint16_t current_cA;
        int8_t temp_c;
        uint8_t duty;
        uint8_t last_seq;
        uint32_t last_rx_ms;
        bool seen;
    };

    void thread();
    void receive(const ESCBus::Snapshot &snapshot, uint32_t now);
    void report_telemetry(const ESCBus::Snapshot &next, uint32_t now_ms);
    void send_pending_replies();
    void forward_results(ESCBus::UpdateResultQueue &results);
    void queue_reply(const ESCBus::UpdateResult &result,
                     const ESCBus::UpdateRequestContext &context);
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
    AP_Int8 _lock_nodes;
    AP_Int8 _bench;
    // The worker may not send text, so a failed UART bring-up is latched here
    // and turned into one STATUSTEXT by update().
    bool _uart_init_failed = false;
    bool _uart_init_reported = false;
    ESCBus::ProvisioningSession _provisioning;
    ESCBus::UpdateReplyQueue _replies;
    ESCBus::UpdateRequestContext _reply_context;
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
    NodeTelem _node_telem[ESCBus::NODE_COUNT] {};
    // Last fault/state values already reported to the GCS, so one STATUSTEXT
    // is sent per edge rather than per poll.
    uint16_t _reported_status[ESCBus::NODE_COUNT] {};
    uint8_t _reported_state[ESCBus::NODE_COUNT] {};
    // BENCH diagnostic pacing and the counters at the previous report, so the
    // dump shows the deltas for the interval it covers.
    uint32_t _last_diag_ms = 0;
    uint32_t _last_diag_sent = 0;
    uint32_t _last_diag_rx = 0;
    uint32_t _last_diag_miss = 0;
};
#endif // AP_ESCBASE_ENABLED
