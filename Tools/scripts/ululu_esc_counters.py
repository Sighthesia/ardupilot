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

# Scalars first; ARRAYS holds the counters that are indexed by node.
ARRAYS = {
    'escbase_poll_node_hist': 6,
    'escbase_rx_src_hist': 6,
}

COUNTERS = [
    'escbase_tx_frames',
    'escbase_tx_errors',
    'escbase_poll_frames',
    'escbase_rx_bytes',
    'escbase_rx_foreign',
    'escbase_crc_errors',
    'escbase_rx_frames',
    'escbase_rx_accepted',
    'escbase_last_src',
    'escbase_reply_missed',
    'escbase_reply_age_us',
    'escbase_reply_age_min',
    'escbase_reply_age_max',
    'escbase_reject_idle',
    'escbase_reject_shape',
    'escbase_reject_node',
    'escbase_reject_seq',
]

# The histograms are not scalars: one word per node.
HISTOGRAMS = ('escbase_poll_node_hist', 'escbase_rx_src_hist')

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

# The reply window refused a parsed reply. Ordered by how much they say about
# the peer: a wrong sequence is an older answer, a late one is a marginal window.
REJECTIONS = [
    ('escbase_reject_seq', 'the polled node answering a frame that expired'),
    ('escbase_reject_node', 'came from a node that was not polled inside the window'),
    ('escbase_reject_shape', 'not a 14 byte TEL addressed to us'),
    ('escbase_reject_idle', 'arrived with no poll outstanding (already answered)'),
]


def symbols(binary):
    out = subprocess.run(['arm-none-eabi-nm', '-C', binary],
                         capture_output=True, text=True, timeout=180).stdout
    found = {}
    wanted = set(COUNTERS) | set(ARRAYS)
    for line in out.splitlines():
        parts = line.split()
        if len(parts) < 3:
            continue
        if parts[2] in wanted:
            found[parts[2]] = int(parts[0], 16)
    missing = sorted(wanted - set(found))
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


def addresses(addrs):
    """Scalar addresses in COUNTERS order, then the histogram words."""
    order = [(name, addrs[name]) for name in COUNTERS]
    for histogram in HISTOGRAMS:
        base = addrs[histogram]
        for index in range(ARRAYS[histogram]):
            order.append(('%s[%u]' % (histogram, index + 1), base + 4 * index))
    return order


def sample(addrs, probe):
    order = addresses(addrs)
    values = read_words([addr for _, addr in order], probe)
    if len(values) != len(order):
        raise SystemExit('short read: wanted %u words, got %u' % (len(order), len(values)))
    return dict(zip([name for name, _ in order], values))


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
        top = max(REJECTIONS, key=lambda item: values[item[0]])
        return 'reply refused, mostly: %s' % top[1]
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
    if args.interval > 0:
        time.sleep(args.interval)
        second = sample(addrs, args.probe)
        span = args.interval
        # The deltas carry the sample latency, so report the elapsed time the
        # counters themselves imply for the 1 kHz transmit instead of trusting
        # the sleep: a rate computed from the sleep reads about 5 % high.
        delta = {name: second[name] - first[name] for name in COUNTERS}
        if delta['escbase_tx_frames'] > 0:
            span = delta['escbase_tx_frames'] / 1000.0
    else:
        second = first
        delta = {name: 0 for name in COUNTERS}
        span = 1.0

    print('counters from %s' % args.binary)
    for name in COUNTERS:
        rate = delta[name] / span
        print('  %-22s %10u  %+9d  %8.1f/s' % (name, second[name], delta[name], rate))
    for histogram in HISTOGRAMS:
        hist = ', '.join('%u:%u' % (index + 1, second['%s[%u]' % (histogram, index + 1)])
                         for index in range(ARRAYS[histogram]))
        print('  %-22s %s' % (histogram, hist))

    print('\nverdict: %s' % verdict(second, span))
    if second['escbase_rx_frames'] and not second['escbase_rx_accepted']:
        print('refusals:')
        for name, text in REJECTIONS:
            print('  %-22s %10u  %s' % (name, second[name], text))
        print('  reply age: last %u us, youngest %u us, oldest %u us'
              % (second['escbase_reply_age_us'], second['escbase_reply_age_min'],
                 second['escbase_reply_age_max']))
    # Nominal is one CTRL every 1 ms; the worker drops a slot rather than
    # queueing, so anything much below 1000/s means the loop is running late.
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
