/* Serial ESC integration reference: https://github.com/ArduPilot/ardupilot */
#pragma once

#include "AP_ESCBase_config.h"

#if AP_ESCBASE_ENABLED
#include <AP_HAL/AP_HAL.h>
#include <AP_Param/AP_Param.h>
#include <AP_ESC_Telem/AP_ESC_Telem_Backend.h>
#include "ESCBase_Protocol.h"

class AP_ESCBase : public AP_ESC_Telem_Backend {
public:
    AP_ESCBase();
    CLASS_NO_COPY(AP_ESCBase);
    static const AP_Param::GroupInfo var_info[];
    void update();
    // A zero-output push must not republish the stale SRV output cache.
    void stop_outputs();

private:
    void thread();
    void receive(const ESCBus::Snapshot &snapshot, uint32_t now);
    void drain_rx();
    bool permitted() const;

    AP_Int8 _test;
    bool _test_initialised = false;
    uint32_t _test_until_us = 0;
    AP_Int8 _bnod;
    AP_Int8 _bthr;
    AP_Int8 _btmo;
    AP_Int8 _fmt;
    AP_Int8 _pgap;
    // Configuration bridge: leaves the port to MAVLink SERIAL_CONTROL and
    // suppresses every control frame, so the wire has exactly one writer.
    AP_Int8 _pass;
    AP_Int8 _force;
    // Latched by the worker on its first pass. Reading the parameter on every
    // slot would let a stray parameter write change the wire format in flight.
    bool _compact = false;
    AP_Int8 _poll;
    AP_Int8 _poles;
    AP_Int16 _caps;
    AP_HAL::UARTDriver *_uart = nullptr;
    HAL_Semaphore _sem;
    ESCBus::Snapshot _snapshot;
    ESCBus::Parser _parser;
    ESCBus::Safety _safety;
    ESCBus::ReplyWindow _reply;
    bool _attempted = false;
    bool _suppress_push = false;
    uint32_t _generation = 0;
    uint8_t _seq = 0;
    uint8_t _next_node = 1;
    // Counts every cadence slot, not every send: the poll gap has to stay a
    // frame count even when a slot is dropped.
    uint32_t _slot = 0;
    uint32_t _sent_frames = 0;
    uint32_t _tx_errors = 0;
    uint32_t _missed_replies = 0;
    uint32_t _received_frames = 0;
    uint16_t _status[ESCBus::NODE_COUNT] {};
};
#endif // AP_ESCBASE_ENABLED
