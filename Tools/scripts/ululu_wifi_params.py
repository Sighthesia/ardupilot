#!/usr/bin/env python3
"""
Set the WIFI_* parameters over MAVLink and report what the module does.

The module is off by default (WIFI_ENABLE is 0) so a board without the module
still boots. That also means wifi_diag stays all zero until the parameter is
set and the board reboots, which makes "the module does nothing" and "the
module was never asked to do anything" look identical.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import sys
import time

from pymavlink import mavutil


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else '/dev/ttyACM0'
    ssid = sys.argv[2] if len(sys.argv) > 2 else None
    password = sys.argv[3] if len(sys.argv) > 3 else ''

    m = mavutil.mavlink_connection(port, baud=115200)
    # the console stream is sparse; retry rather than failing on the first gap
    hb = None
    for _ in range(4):
        hb = m.wait_heartbeat(timeout=20)
        if hb is not None:
            break
    if hb is None:
        print('no heartbeat on %s' % port)
        return 1
    print('heartbeat from system %d component %d' % (m.target_system, m.target_component))

    def set_param(name, value, ptype=mavutil.mavlink.MAV_PARAM_TYPE_REAL32):
        m.mav.param_set_send(m.target_system, m.target_component,
                             name.encode(), float(value), ptype)
        deadline = time.time() + 5
        while time.time() < deadline:
            ack = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=2)
            if ack is None:
                continue
            if ack.param_id.rstrip('\x00') == name:
                print('  %-16s = %s' % (name, ack.param_value))
                return True
        print('  %-16s no PARAM_VALUE echo' % name)
        return False

    set_param('WIFIENABLE', 1)
    if ssid:
        # AP_Param has no string type: the SSID is a byte array WIFISSID0..31.
        # Write a zero terminator too, so a shorter name is not left with the
        # tail of the previous one.
        for i in range(32):
            ch = ord(ssid[i]) if i < len(ssid) else 0
            set_param('WIFISSID%d' % i, ch)
    if password:
        # same story for the password table, WIFIPASS_PW1..PW63 (no PW0)
        for i in range(63):
            ch = ord(password[i]) if i < len(password) else 0
            set_param('WIFIPASS_PW%d' % (i + 1), ch)
    set_param('WIFIPORT', 14550)

    print('\nreboot the board for WIFIENABLE to take effect')
    return 0


if __name__ == '__main__':
    sys.exit(main())
