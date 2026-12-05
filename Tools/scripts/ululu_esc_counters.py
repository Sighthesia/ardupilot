#!/usr/bin/env python3
"""
Read the ESC Bus link counters out of the running flight controller over SWD.

The counters live in libraries/AP_ESCBase/AP_ESCBase.cpp with external linkage
on purpose, so their addresses come from the current ELF rather than from a
saved note: they move on almost every build. Only read-only SWD access is used
(attach + read32), and only RAM is touched - halting the core to sample a
peripheral register proves nothing about a running link.

Reading order is the diagnostic: the first counter that is wrong names the
layer, and the verdict column says which layer that is.
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import time

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
BINARY = 'build/UluluDriveDayun/bin/arducopter'

COUNTERS = [
    'escbase_tx_frames',
    'escbase_tx_errors',
    'escbase_poll_frames',
    'escbase_rx_bytes',
    'escbase_rx_foreign',
    'escbase_crc_errors',
    'escbase_rx_frames',
    'escbase_rx_accepted',
]

# What each counter rules out when it is the first one that stays at zero.
MEANING = {
    'escbase_tx_frames': 'nothing reached the UART: TX path starved',
    'escbase_poll_frames': 'frames sent, but never with a poll field: POLL=0 or FMT=compact',
    'escbase_rx_bytes': 'UART delivered no bytes: physical layer (CN3.1 open drain, wiring)',
    'escbase_rx_foreign': 'CRC-valid frames that are not ours: bus echo only, peer silent',
    'escbase_crc_errors': 'candidates with a good header but bad CRC: framing/length/parity',
    'escbase_rx_frames': 'no reply parsed: peer never answers, or answers off-frame',
    'escbase_rx_accepted': 'replies parsed but rejected by the reply window: timing/seq',
}


def symbols(binary):
    out = subprocess.run(['arm-none-eabi-nm', '-C', binary],
                         capture_output=True, text=True, timeout=180).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        if parts[2] in COUNTERS:
            found[parts[2]] = int(parts[0], 16)
    missing = [name for name in COUNTERS if name not in found]
    if missing:
        raise SystemExit('missing symbols in %s: %s\n'
                         'the flashed image predates the link counters'
                         % (binary, ', '.join(missing)))
    return found


def read_words(addrs, probe):
    cmds = []
    for addr in addrs:
        cmds += ['-c', 'read32 0x%08x' % addr]
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', probe, '-t', TARGET, '-f', '8m'] + cmds
    out = subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout
    return [int(x, 16) for x in re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def sample(addrs, probe):
    values = read_words(list(addrs.values()), probe)
    if len(values) != len(addrs):
        raise SystemExit('short read: wanted %u words, got %u' % (len(addrs), len(values)))
    return dict(zip(addrs.keys(), values))


def verdict(values, seconds):
    """First counter that shows the link stopping, in layer order."""
    if values['escbase_tx_frames'] < int(500 * seconds):
        return MEANING['escbase_tx_frames']
    if values['escbase_poll_frames'] == 0 and values['escbase_tx_frames']:
        return MEANING['escbase_poll_frames']
    if values['escbase_rx_bytes'] == 0:
        return MEANING['escbase_rx_bytes']
    if values['escbase_rx_frames'] == 0:
        if values['escbase_crc_errors']:
            return MEANING['escbase_crc_errors']
        if values['escbase_rx_foreign']:
            return MEANING['escbase_rx_foreign']
        return MEANING['escbase_rx_frames']
    if values['escbase_rx_accepted'] == 0:
        return MEANING['escbase_rx_accepted']
    return 'reply accepted: telemetry values are a mapping question (POLES/CAPS/channel)'


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binary', default=BINARY)
    parser.add_argument('--probe', default=PROBE)
    parser.add_argument('--interval', type=float, default=0.0,
                        help='sample again after this many seconds and show deltas')
    args = parser.parse_args(argv)

    addrs = symbols(args.binary)
    first = sample(addrs, args.probe)
    print('counters from %s' % args.binary)
    for name in COUNTERS:
        print('  %-22s %10u' % (name, first[name]))
    if args.interval > 0:
        time.sleep(args.interval)
        second = sample(addrs, args.probe)
        print('\ndeltas over %.2f s' % args.interval)
        delta = {name: second[name] - first[name] for name in COUNTERS}
        for name in COUNTERS:
            rate = delta[name] / args.interval
            print('  %-22s %+10d  %9.1f/s' % (name, delta[name], rate))
        values = second
    else:
        values = first
        delta = None

    print('\nverdict: %s' % verdict(values, args.interval or 1.0))
    if delta is not None and delta['escbase_tx_frames'] > 0:
        # Nominal is one CTRL frame every 1 ms; the worker drops slots rather
        # than queueing, so anything below about 800/s means the loop is late.
        print('expected tx rate: ~1000/s, poll rate: ~160/s')
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
