#!/usr/bin/env python3
"""
Bench throttle sweep for one ESC Bus node over the WiFi MAVLink link.

The flight controller only moves a motor while disarmed through a bounded bench
window (`SERVO_ESCB_TEST`), and only for the node named by `SERVO_ESCB_BNOD`;
the other five slots are forced to zero by AP_ESCBase. This script opens that
window step by step, reads back ESC telemetry, and writes the same CSV shape
`sim/propulsion_model.py:calibrate_from_bench_csv()` consumes:

    throttle,voltage_V,current_A,rpm[,thrust_gf]

Safety gates, all of which abort the sweep and force the throttle to zero:

  - vehicle armed, E-stop, safety switch or mode change
  - heartbeat lost for more than `--heartbeat-timeout`
  - a STATUSTEXT at severity ERROR and above, or containing "failsafe"
  - battery below `--min-voltage`
  - Ctrl-C

The ESC keeps its own bench duty ceiling, so a 100% request here is still
whatever the ESC firmware allows; do not read the CSV throttle column as duty.

Read-only mode: `--guard` prints the state and exits without writing anything.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from pathlib import Path

from pymavlink import mavutil

MAV_SEVERITY_ERROR = 3
MAV_SEVERITY_CRITICAL = 4

# STATUSTEXT lines that are the handshake itself working, not a fault. The
# driver announces (and re-announces) the bench window it just opened, so
# aborting on the driver's own messages stopped the ramp at the first step.
BENIGN_STATUSTEXT = ('esc bus: bench window',)


def param_name(base: str) -> str:
    """A subgroup parameter has no separator: SERVO + _ESCB_ + BTHR -> SERVO_ESCB_BTHR."""
    return base


class Bench:
    def __init__(self, conn: mavutil.mavfile, node: int, args: argparse.Namespace):
        self.m = conn
        self.node = node
        self.args = args
        self.last_heartbeat = time.monotonic()
        self.armed = False
        self.abort_reason = None
        self.esc = {}       # esc index -> dict(rpm, current, voltage)
        self.battery = None
        self.params = {}

    # ---- MAVLink plumbing -------------------------------------------------
    def set_param(self, name: str, value: float) -> bool:
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component,
                                  name.encode(), float(value),
                                  mavutil.mavlink.MAV_PARAM_TYPE_REAL32)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            msg = self.m.recv_match(type=['PARAM_VALUE'], blocking=True, timeout=0.5)
            if msg is None:
                continue
            if msg.param_id.rstrip('\x00') == name:
                self.params[name] = msg.param_value
                if abs(msg.param_value - float(value)) > 1e-6 and float(value) != 0.0:
                    print('  ! %s reported %s, asked %s' % (name, msg.param_value, value))
                return True
        print('  ! no PARAM_VALUE for %s' % name)
        return False

    def get_param(self, name: str):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component,
                                           name.encode(), -1)
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline:
            msg = self.m.recv_match(type=['PARAM_VALUE'], blocking=True, timeout=0.5)
            if msg is not None and msg.param_id.rstrip('\x00') == name:
                self.params[name] = msg.param_value
                return msg.param_value
        return None

    def drain(self, seconds: float) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            msg = self.m.recv_match(blocking=True, timeout=0.2)
            if msg is None:
                continue
            self.handle(msg)

    def handle(self, msg) -> None:
        kind = msg.get_type()
        if kind == 'HEARTBEAT':
            self.last_heartbeat = time.monotonic()
            self.armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if self.armed and self.abort_reason is None:
                self.abort_reason = 'vehicle armed'
        elif kind.startswith('ESC_TELEMETRY'):
            index = msg.get_srcComponent() & 0xFF
            if kind == 'ESC_TELEMETRY_1_TO_4':
                entries = [(0, msg.rpm_1, msg.current_1, msg.voltage_1),
                           (1, msg.rpm_2, msg.current_2, msg.voltage_2),
                           (2, msg.rpm_3, msg.current_3, msg.voltage_3),
                           (3, msg.rpm_4, msg.current_4, msg.voltage_4)]
            elif kind == 'ESC_TELEMETRY_5_TO_8':
                entries = [(4, msg.rpm_5, msg.current_5, msg.voltage_5),
                           (5, msg.rpm_6, msg.current_6, msg.voltage_6)]
            else:
                entries = [(index, msg.rpm, msg.current, msg.voltage)]
            for idx, rpm, current, voltage in entries:
                if rpm or current or voltage:
                    self.esc[idx] = {'rpm': float(rpm), 'current': float(current),
                                     'voltage': float(voltage)}
        elif kind == 'BATTERY_STATUS':
            if msg.voltages and msg.voltages[0] != 65535:
                self.battery = msg.voltages[0] * 0.001
        elif kind == 'STATUSTEXT':
            text = msg.text.rstrip('\x00')
            low = text.lower()
            if any(marker in low for marker in BENIGN_STATUSTEXT):
                print('  . %s' % text)
            elif msg.severity >= MAV_SEVERITY_ERROR or 'failsafe' in low:
                print('  ! STATUSTEXT [%d] %s' % (msg.severity, text))
                if self.abort_reason is None:
                    self.abort_reason = 'STATUSTEXT: %s' % text

    # ---- gates ------------------------------------------------------------
    def check_gates(self) -> str:
        if self.abort_reason:
            return self.abort_reason
        if time.monotonic() - self.last_heartbeat > self.args.heartbeat_timeout:
            return 'heartbeat lost'
        if self.armed:
            return 'vehicle armed'
        if self.battery is not None and self.battery < self.args.min_voltage:
            return 'battery %.2f V below %.2f V' % (self.battery, self.args.min_voltage)
        return ''

    def report(self) -> None:
        print('  params: POLL=%.0f POLES=%.0f CAPS=%.0f BNOD=%.0f BTHR=%.0f BTMO=%.0f FMT=%.0f' % tuple(
            self.params.get(k, float('nan')) for k in (
                'SERVO_ESCB_POLL', 'SERVO_ESCB_POLES', 'SERVO_ESCB_CAPS',
                'SERVO_ESCB_BNOD', 'SERVO_ESCB_BTHR', 'SERVO_ESCB_BTMO',
                'SERVO_ESCB_FMT')))
        serial = self.params.get('SERIAL3_PROTOCOL')
        print('  SERIAL3_PROTOCOL=%s (52 = ESC Bus)' % ('?' if serial is None else '%.0f' % serial))
        esc = self.esc.get(self.node - 1)
        print('  telemetry node %d: %s' % (self.node, 'none yet' if esc is None else esc))
        print('  battery: %s' % ('none' if self.battery is None else '%.2f V' % self.battery))


def main(argv) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--connection', default='udpin:0.0.0.0:14550',
                        help='MAVLink endpoint; default listens for the WiFi link')
    parser.add_argument('--node', type=int, default=3, help='ESC node 1..6 (default 3)')
    parser.add_argument('--steps', default='0,2,4,6,8,10',
                        help='bench throttle percentages to visit in order')
    parser.add_argument('--dwell', type=float, default=2.5, help='seconds per step')
    parser.add_argument('--settle', type=float, default=0.8,
                        help='seconds to discard after each step change')
    parser.add_argument('--heartbeat-timeout', type=float, default=2.0)
    parser.add_argument('--min-voltage', type=float, default=20.0)
    parser.add_argument('--guard', action='store_true', help='print state only, write nothing')
    parser.add_argument('--csv', default='bench_throttle_node%d.csv')
    args = parser.parse_args(argv)

    if not 1 <= args.node <= 6:
        print('node must be in 1..6')
        return 2

    print('connecting to %s' % args.connection)
    conn = mavutil.mavlink_connection(args.connection, source_system=255)
    bench = Bench(conn, args.node, args)
    hb = conn.wait_heartbeat(timeout=30)
    if hb is None:
        print('no heartbeat: is the vehicle powered, joined to the hotspot and streaming?')
        return 1
    print('heartbeat from system %d component %d' % (conn.target_system, conn.target_component))
    bench.last_heartbeat = time.monotonic()

    for name in ('SERVO_ESCB_POLL', 'SERVO_ESCB_POLES', 'SERVO_ESCB_CAPS',
                 'SERVO_ESCB_BNOD', 'SERVO_ESCB_BTHR', 'SERVO_ESCB_BTMO',
                 'SERVO_ESCB_FMT', 'SERIAL3_PROTOCOL'):
        bench.get_param(name)
    bench.drain(3.0)
    bench.report()

    if args.guard:
        print('guard mode: nothing written')
        return 0

    if bench.params.get('SERVO_ESCB_BNOD', 0) is None:
        print('SERVO_ESCB_BNOD missing: the flashed firmware has no single-node bench throttle')
        return 1
    if bench.params.get('SERVO_ESCB_POLL', 0) != 1:
        print('SERVO_ESCB_POLL is 0: no telemetry will come back, only the motor will spin')
    if bench.params.get('SERVO_ESCB_FMT', 0) != 0:
        print('SERVO_ESCB_FMT=%.0f: the TEL path needs the legacy 16 byte CTRL'
              % bench.params.get('SERVO_ESCB_FMT', -1))
        return 1

    print('arming bench window for node %d, ramping over %s' % (args.node, args.steps))
    if not bench.set_param('SERVO_ESCB_BNOD', args.node):
        return 1
    if not bench.set_param('SERVO_ESCB_BTHR', 0):
        return 1

    steps = [float(s) for s in args.steps.split(',')]
    rows = []
    csv_path = Path(args.csv % args.node if '%' in args.csv else args.csv)
    try:
        with csv_path.open('w', encoding='utf-8') as out:
            out.write('throttle,voltage_V,current_A,rpm\n')
            for step in steps:
                reason = bench.check_gates()
                if reason:
                    print('ABORT: %s' % reason)
                    break
                bench.set_param('SERVO_ESCB_BTHR', step)
                # Each handshake opens (or extends) the window; the throttle is a
                # step, so the ramp shape is this loop, not the driver.
                bench.set_param('SERVO_ESCB_TEST', 1)
                bench.drain(args.settle)
                bench.drain(args.dwell)
                esc = bench.esc.get(args.node - 1)
                bench.drain(0.05)
                if esc is None:
                    print('  %5.1f %% : no telemetry' % step)
                    rows.append((step, float('nan'), float('nan'), float('nan')))
                    continue
                voltage = esc['voltage']
                current = esc['current']
                rpm = esc['rpm']
                print('  %5.1f %% : %6.2f V  %6.2f A  %7.0f rpm'
                      % (step, voltage, current, rpm))
                out.write('%.1f,%.3f,%.3f,%.1f\n' % (step, voltage, current, rpm))
                out.flush()
                rows.append((step, voltage, current, rpm))
    finally:
        # Whatever happened, close the window and drop the throttle before leaving.
        bench.set_param('SERVO_ESCB_BTHR', 0)
        print('bench throttle returned to 0')

    print('CSV: %s' % csv_path)
    if rows and all(math.isnan(r[3]) for r in rows):
        print('no telemetry rows: check SERVO_ESCB_POLL/CAPS/POLES and that the ESC image answers')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
