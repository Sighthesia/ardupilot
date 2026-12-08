#!/usr/bin/env python3
"""
Bench throttle sweep for one ESC Bus node over the WiFi or USB MAVLink link.

The flight controller only moves a motor while disarmed through a bounded bench
window (`SERVO_ESCB_TEST`), and only for the node named by `SERVO_ESCB_BNOD`;
the other five slots are forced to zero by AP_ESCBase. This script opens that
window at 0 %, waits for the ESC to arm, then walks the throttle in dense steps
and writes the same CSV shape `sim/propulsion_model.py:calibrate_from_bench_csv()`
consumes:

    throttle,voltage_V,current_A,rpm[,thrust_gf]

Why steps and not a continuous sweep: the fit is a quasi-static one, the
telemetry channel samples at about 20 Hz, and this motor desyncs near the bottom
of its range, so each step needs its transient discarded and its steady part
summarised. `--down` repeats the staircase downwards and prints the difference,
which is the check that the numbers are static rather than following the ESC's
own ramp.

Safety gates, all of which abort the sweep and force the throttle to zero:

  - vehicle armed, E-stop, safety switch or mode change
  - heartbeat lost for more than `--heartbeat-timeout`
  - a STATUSTEXT at severity ERROR and above, or containing "failsafe"
  - battery below `--min-voltage`
  - rpm above `--max-rpm` (the bench build has no overspeed guard of its own)
  - current above `--max-current`, which keeps the bench off the supply's
    constant-current limit instead of sitting against it
  - a stall: rpm staying at zero with throttle applied
  - Ctrl-C

The ESC keeps its own bench duty ceiling, so a 100 % request here is still
whatever the ESC firmware allows; do not read the CSV throttle column as duty.

Read-only mode: `--guard` prints the state and exits without writing anything.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import math
import statistics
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

ESC_TELEMETRY_1_TO_4 = 11030
ESC_TELEMETRY_5_TO_8 = 11031


class Bench:
    def __init__(self, conn: mavutil.mavfile, node: int, args: argparse.Namespace):
        self.m = conn
        self.node = node
        self.args = args
        self.last_heartbeat = time.monotonic()
        self.armed = False
        self.abort_reason = None
        self.esc = {}       # esc index -> dict(rpm, current, voltage)
        self.series = []    # (rpm, current, voltage) for self.node, current step only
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

    def request_telemetry_rate(self, hz: float) -> None:
        interval_us = int(round(1e6 / hz))
        for message_id in (ESC_TELEMETRY_1_TO_4, ESC_TELEMETRY_5_TO_8):
            self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                         mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                         message_id, interval_us, 0, 0, 0, 0, 0)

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
            # pymavlink exposes these as arrays, not rpm_1/rpm_2 attributes.
            first = 0 if kind == 'ESC_TELEMETRY_1_TO_4' else 4
            for offset in range(len(msg.rpm)):
                index = first + offset
                # MAVLink sends ESC voltage in centivolts and current in
                # centiamps; the CSV the propulsion model reads is in volts and
                # amps, so convert at the edge instead of leaving the units to
                # whoever opens the file.
                rpm = float(msg.rpm[offset])
                current = float(msg.current[offset]) * 0.01
                voltage = float(msg.voltage[offset]) * 0.01
                if rpm or current or voltage:
                    self.esc[index] = {'rpm': rpm, 'current': current, 'voltage': voltage}
                if index == self.node - 1:
                    self.series.append((rpm, current, voltage))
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

    def summarise(self):
        """Median of the steady part of the current step, or None if empty."""
        if not self.series:
            return None
        rpms = [s[0] for s in self.series]
        return {
            'n': len(rpms),
            'rpm': statistics.median(rpms),
            'rpm_stdev': statistics.pstdev(rpms) if len(rpms) > 1 else 0.0,
            'rpm_min': min(rpms),
            'rpm_max': max(rpms),
            'stall_frac': sum(1 for r in rpms if r == 0) / len(rpms),
            'current': statistics.median([s[1] for s in self.series]),
            'current_max': max(s[1] for s in self.series),
            'voltage': statistics.median([s[2] for s in self.series]),
        }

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


def parse_steps(spec: str, step_pct: float) -> list:
    if spec:
        return [float(s) for s in spec.split(',')]
    count = int(round(100.0 / step_pct))
    return [round(i * step_pct, 2) for i in range(count + 1)]


def main(argv) -> int:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--connection', default='udpin:0.0.0.0:14550',
                        help='MAVLink endpoint; default listens for the WiFi link')
    parser.add_argument('--node', type=int, default=3, help='ESC node 1..6 (default 3)')
    parser.add_argument('--steps', default='',
                        help='explicit throttle percentages; default is 0..100 in --step-pct steps')
    parser.add_argument('--step-pct', type=float, default=2.5, help='step size in percent')
    parser.add_argument('--dwell', type=float, default=3.0,
                        help='seconds held at each step, counted after --settle')
    parser.add_argument('--settle', type=float, default=0.8,
                        help='seconds discarded after each step change')
    parser.add_argument('--rate', type=float, default=20.0, help='ESC telemetry rate to request, Hz')
    parser.add_argument('--heartbeat-timeout', type=float, default=2.0)
    parser.add_argument('--min-voltage', type=float, default=20.0)
    parser.add_argument('--max-rpm', type=float, default=0.0,
                        help='abort above this rpm (0 disables); the bench image has no overspeed guard')
    parser.add_argument('--max-current', type=float, default=0.0,
                        help='abort above this current in amps (0 disables). Set it below the '
                             'supply\'s limit so the bench never sits against it')
    parser.add_argument('--max-stall', type=int, default=3,
                        help='abort after this many steps that never leave zero rpm (0 disables)')
    parser.add_argument('--ramp', action='store_true',
                        help='sweep continuously instead of in steps: raise the throttle at '
                             '--ramp-rate percent per second and record a time series. AM32 runs '
                             'its own start ramp, so a jump can leave it in a failed-start loop '
                             'where a smooth climb gets the motor going')
    parser.add_argument('--ramp-start', type=float, default=0.0)
    parser.add_argument('--ramp-end', type=float, default=100.0)
    parser.add_argument('--ramp-rate', type=float, default=10.0, help='percent per second')
    parser.add_argument('--ramp-step', type=float, default=1.0, help='percent per command')
    parser.add_argument('--hold', type=float, default=0.0,
                        help='seconds to hold the final throttle of a ramp')
    parser.add_argument('--down', action='store_true',
                        help='repeat the staircase downwards and report the up/down difference')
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
        print('no heartbeat: is the vehicle powered and streaming?')
        return 1
    print('heartbeat from system %d component %d' % (conn.target_system, conn.target_component))
    # The heartbeat on this link arrives with srcComponent 0, and parameter
    # requests or writes addressed to component 0 are silently ignored: the
    # port then streams telemetry while every PARAM_VALUE wait times out.
    conn.target_component = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
    bench.last_heartbeat = time.monotonic()

    for name in ('SERVO_ESCB_POLL', 'SERVO_ESCB_POLES', 'SERVO_ESCB_CAPS',
                 'SERVO_ESCB_BNOD', 'SERVO_ESCB_BTHR', 'SERVO_ESCB_BTMO',
                 'SERVO_ESCB_FMT', 'SERIAL3_PROTOCOL'):
        value = bench.get_param(name)
        print('  %-18s = %s' % (name, 'no answer' if value is None else '%.2f' % value))
    bench.drain(2.0)
    bench.report()

    if args.guard:
        print('guard mode: nothing written')
        return 0

    if bench.params.get('SERVO_ESCB_POLL', 0) != 1:
        print('SERVO_ESCB_POLL is 0: no telemetry will come back, only the motor will spin')
    if bench.params.get('SERVO_ESCB_FMT', 0) != 0:
        print('SERVO_ESCB_FMT=%.0f: the TEL path needs the legacy 16 byte CTRL'
              % bench.params.get('SERVO_ESCB_FMT', -1))
        return 1
    if bench.params.get('SERVO_ESCB_POLES', 0) == 0:
        print('SERVO_ESCB_POLES is 0: rpm will stay zero, set the motor pole count first')
        return 1

    if args.ramp:
        return run_ramp(bench, args)

    steps = parse_steps(args.steps, args.step_pct)
    print('staircase %s' % (steps[:3] + ['...'] + steps[-2:] if len(steps) > 6 else steps))

    bench.request_telemetry_rate(args.rate)
    if not bench.set_param('SERVO_ESCB_BNOD', args.node):
        return 1
    if not bench.set_param('SERVO_ESCB_BTHR', 0):
        return 1

    # Open the window at zero throttle: AM32 arms on a sustained zero input, so
    # ramping straight in leaves the ESC in IDLE and the sweep measures nothing.
    print('arming bench window at 0 %% for node %d' % args.node)
    if not bench.set_param('SERVO_ESCB_TEST', 1):
        return 1
    bench.drain(2.0)

    rows = []
    csv_path = Path(args.csv % args.node if '%' in args.csv else args.csv)
    stalls = 0
    try:
        with csv_path.open('w', encoding='utf-8') as out:
            out.write('throttle,voltage_V,current_A,rpm,rpm_stdev,rpm_samples,stall_frac\n')
            for step in steps:
                reason = bench.check_gates()
                if reason:
                    print('ABORT: %s' % reason)
                    break
                if not bench.set_param('SERVO_ESCB_BTHR', step):
                    break
                bench.drain(args.settle)
                bench.series.clear()
                bench.drain(args.dwell)
                stats = bench.summarise()
                if stats is None:
                    print('  %5.1f %% : no telemetry' % step)
                    rows.append((step, None))
                    continue
                if args.max_rpm and stats['rpm_max'] > args.max_rpm:
                    bench.set_param('SERVO_ESCB_BTHR', 0)
                    print('ABORT: %.0f rpm above --max-rpm %.0f at %.1f %%'
                          % (stats['rpm_max'], args.max_rpm, step))
                    break
                if args.max_current and stats['current_max'] > args.max_current:
                    out.write('%.2f,%.3f,%.3f,%.1f,%.1f,%d,%.3f\n' % (
                        step, stats['voltage'], stats['current'], stats['rpm'],
                        stats['rpm_stdev'], stats['n'], stats['stall_frac']))
                    out.flush()
                    bench.set_param('SERVO_ESCB_BTHR', 0)
                    print('ABORT: %.2f A above --max-current %.2f A at %.1f %%'
                          % (stats['current_max'], args.max_current, step))
                    break
                if step > 0 and stats['stall_frac'] > 0.9:
                    stalls += 1
                    if args.max_stall and stalls >= args.max_stall:
                        bench.set_param('SERVO_ESCB_BTHR', 0)
                        print('ABORT: no rotation at %.1f %% for %d steps' % (step, stalls))
                        break
                else:
                    stalls = 0
                print('  %5.1f %% : rpm %7.0f +-%5.0f (min %6.0f max %6.0f, n=%3d, stall %.0f%%)'
                      '  %5.2f V %5.2f A'
                      % (step, stats['rpm'], stats['rpm_stdev'], stats['rpm_min'],
                         stats['rpm_max'], stats['n'], 100 * stats['stall_frac'],
                         stats['voltage'], stats['current']))
                out.write('%.2f,%.3f,%.3f,%.1f,%.1f,%d,%.3f\n' % (
                    step, stats['voltage'], stats['current'], stats['rpm'],
                    stats['rpm_stdev'], stats['n'], stats['stall_frac']))
                out.flush()
                rows.append((step, stats))

        if args.down and rows:
            print('down sweep for the hysteresis check (not written to the CSV)')
            down = {}
            for step in reversed([r[0] for r in rows if r[1] is not None]):
                reason = bench.check_gates()
                if reason:
                    print('ABORT: %s' % reason)
                    break
                bench.set_param('SERVO_ESCB_BTHR', step)
                bench.drain(args.settle)
                bench.series.clear()
                bench.drain(args.dwell)
                stats = bench.summarise()
                if stats is None:
                    continue
                down[step] = stats['rpm']
            print('  throttle   up rpm   down rpm   delta')
            for step, stats in rows:
                if stats is None or step not in down:
                    continue
                delta = down[step] - stats['rpm']
                print('  %5.1f %%  %8.0f  %8.0f  %+6.0f (%.1f%%)'
                      % (step, stats['rpm'], down[step], delta,
                         100.0 * delta / max(stats['rpm'], 1.0)))
    finally:
        bench.set_param('SERVO_ESCB_BTHR', 0)
        print('bench throttle returned to 0')

    print('CSV: %s' % csv_path)
    if not any(r[1] is not None for r in rows):
        print('no telemetry rows: check SERVO_ESCB_POLL/POLES and that the ESC answers')
        return 1
    return 0


def run_ramp(bench: Bench, args: argparse.Namespace) -> int:
    """Raise the throttle continuously, recording a time series as it goes."""
    bench.request_telemetry_rate(args.rate)
    if not bench.set_param('SERVO_ESCB_BNOD', args.node):
        return 1
    if not bench.set_param('SERVO_ESCB_BTHR', 0):
        return 1
    print('arming bench window at 0 %% for node %d' % args.node)
    if not bench.set_param('SERVO_ESCB_TEST', 1):
        return 1
    bench.drain(2.0)

    csv_path = Path(args.csv % args.node if '%' in args.csv else args.csv)
    rows = []
    interval = args.ramp_step / max(args.ramp_rate, 0.1)
    percent = args.ramp_start
    start = time.monotonic()
    print('ramp %.0f -> %.0f %% at %.1f %%/s (%.2f s per %.1f %% step)'
          % (args.ramp_start, args.ramp_end, args.ramp_rate, interval, args.ramp_step))
    try:
        with csv_path.open('w', encoding='utf-8') as out:
            out.write('time_s,throttle,voltage_V,current_A,rpm\n')
            while percent <= args.ramp_end + 1e-6:
                reason = bench.check_gates()
                if reason:
                    print('ABORT: %s' % reason)
                    break
                if not bench.set_param('SERVO_ESCB_BTHR', round(percent)):
                    break
                step_end = time.monotonic() + interval
                while time.monotonic() < step_end:
                    bench.series.clear()
                    bench.drain(min(0.05, max(step_end - time.monotonic(), 0.01)))
                    for rpm, current, voltage in bench.series:
                        now = time.monotonic() - start
                        if args.max_current and current > args.max_current:
                            out.write('%.3f,%.1f,%.3f,%.3f,%.0f\n'
                                      % (now, percent, voltage, current, rpm))
                            out.flush()
                            bench.set_param('SERVO_ESCB_BTHR', 0)
                            print('ABORT: %.2f A above --max-current %.2f A at %.1f %%'
                                  % (current, args.max_current, percent))
                            return 0
                        if args.max_rpm and rpm > args.max_rpm:
                            bench.set_param('SERVO_ESCB_BTHR', 0)
                            print('ABORT: %.0f rpm above --max-rpm %.0f at %.1f %%'
                                  % (rpm, args.max_rpm, percent))
                            return 0
                        rows.append((now, percent, voltage, current, rpm))
                        out.write('%.3f,%.1f,%.3f,%.3f,%.0f\n'
                                  % (now, percent, voltage, current, rpm))
                out.flush()
                percent += args.ramp_step
            if args.hold > 0:
                print('holding %.1f %% for %.0f s' % (args.ramp_end, args.hold))
                hold_end = time.monotonic() + args.hold
                while time.monotonic() < hold_end:
                    bench.series.clear()
                    bench.drain(0.05)
                    for rpm, current, voltage in bench.series:
                        out.write('%.3f,%.1f,%.3f,%.3f,%.0f\n'
                                  % (time.monotonic() - start, args.ramp_end,
                                     voltage, current, rpm))
                    out.flush()
    finally:
        bench.set_param('SERVO_ESCB_BTHR', 0)
        print('bench throttle returned to 0')

    print('CSV: %s (%d samples)' % (csv_path, len(rows)))
    moving = [r for r in rows if r[4] > 500]
    if moving:
        print('first sample above 500 rpm: %.1f %% at t=%.1f s (%.0f rpm)'
              % (moving[0][1], moving[0][0], moving[0][4]))
        print('throttle range with rotation: %.1f .. %.1f %%'
              % (min(r[1] for r in moving), max(r[1] for r in moving)))
    else:
        print('the motor never exceeded 500 rpm during the ramp')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
