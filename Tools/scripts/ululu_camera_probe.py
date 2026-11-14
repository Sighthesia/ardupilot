#!/usr/bin/env python3
"""
Read back the MT9V034Capture report over SWD and optionally dump the buffer.

The report is filled by Infineon::MT9V034Capture::run_probe(), which the HAL
calls after scheduler->init(), so the tick and the peripheral clocks are
already running when it measures. Field order follows the Report struct in
MT9V034Capture.h; Tools/scripts/ululu_camera_report_check.py enforces that the
two stay in step.

Only read-only SWD access is used (attach + read32), so a running firmware is
not perturbed beyond the debug event that any attach raises.

The captured buffer is raw sample data, never a validated image: nothing on
this connector marks the first pixel of a row, so the PGM written by --pgm
carries that in its banner.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import re
import struct
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
BINARY = 'build/UluluDriveDayun/bin/arducopter'

REPORT_SYMBOL = 'Infineon::MT9V034Capture::_report'
IMAGE_SYMBOL_SUFFIX = 'g_image'

REPORT_VERSION = 15

# Report field order, one entry per 32-bit word. raw_head[4] expands to four.
FIELDS = [
    'version', 'status', 'control_error', 'control_failed_reg',
    'sccb_attempts', 'sccb_failures', 'chip_id', 'sensor_configured',
    'window_cols', 'window_rows', 'hblank', 'vblank',
    'read_mode', 'chip_control', 'readback_cols', 'readback_rows',
    'readback_hblank', 'readback_vblank', 'readback_read_mode', 'output_cols',
    'output_rows', 'row_pclk', 'lead_pclk', 'lead_uncertainty',
    'chain_pclk', 'frame_pclk', 'pclk_hz', 'pclk_counts0',
    'pclk_counts1', 'pclk_counts2', 'pclk_counts3', 'pclk_counts4',
    'pclk_counts5', 'pclk_counts6', 'pclk_counts7', 'count_sel',
    'divider_index', 'fv_edges', 'fv_period_cycles', 'measured_frame_pclk',
    'frame_period_ppm', 'seq', 'descriptors_built', 'dma_irq_count',
    'dma_cause', 'dma_curr_ptr', 'dma_ch_ctl', 'dma_bytes_moved',
    'dma_complete', 'capture_cycles', 'tcpwm_ctrl', 'tcpwm_period',
    'trigmux_status', 'hsiom_prt6_sel1', 'gpio_prt6_cfg', 'gpio_prt18_cfg',
    'selftest_ok', 'selftest_moved', 'selftest_mismatch', 'selftest_expected',
    'selftest_observed', 'pattern_written', 'pattern_readback', 'pattern_restored',
    'pattern_error', 'pattern_restore_readback', 'pattern_pretest_readback', 'fixed_captured',
    'fixed_mismatches', 'fixed_first_bad', 'fixed_observed', 'fixed_gap',
    'gray_v_captured', 'gray_h_captured', 'pattern_last', 'pclk_ctrl_cycles0',
    'pclk_ctrl_cycles1', 'pclk_ctrl_cycles2', 'pclk_ctrl_cycles3', 'pclk_ctrl_cycles4',
    'pclk_ctrl_cycles5', 'pclk_ctrl_cycles6', 'pclk_ctrl_cycles7', 'pclk_window_target',
    'rate_ram_moved', 'rate_ram_cycles', 'rate_gpio_moved', 'rate_gpio_cycles',
    'rate_ram_capacity', 'rate_ram_complete', 'rate_ram_verified', 'rate_ram_guard_ok',
    'rate_gpio_capacity', 'rate_gpio_complete', 'raw_elements', 'raw_cycles',
    'raw_capacity', 'raw_complete', 'exposure_readback', 'exposure_long_readback',
    'exposure_restored', 'raw_mean_short', 'raw_max_short', 'raw_mean_long',
    'raw_max_long', 'raw_rise_mean', 'raw_rise_peak', 'raw_rise_distinct',
    'raw_fall_mean', 'raw_fall_peak', 'raw_fall_distinct', 'pat_a_readback',
    'pat_a_value_rise', 'pat_a_value_fall', 'pat_b_readback', 'pat_b_value_rise',
    'pat_b_value_fall', 'pat_restore_readback', 'pulse_1d_ctl', 'pulse_1d_xctl',
    'pulse_1d_yctl', 'pulse_1d_changed0', 'pulse_1d_changed1', 'pulse_1d_changed2',
    'pulse_1d_changed17', 'pulse_1d_pause', 'pulse_ch_ctl', 'pulse_desc_size',
    'pulse_route_idle_changed', 'pulse_counter_changed', 'neg_control_moved', 'capture_pclk_hz',
    'capture_rate_ppm', 'raw_head0', 'raw_head1', 'raw_head2',
    'raw_head3',
]

STATUS = {
    0: 'DISABLED',
    1: 'NO_CONTROL',
    2: 'NO_SYNC',
    3: 'CAPTURE_TIMEOUT',
    4: 'RAW_UNVERIFIED',
}

CONTROL_ERROR = {
    0: 'NONE',
    1: 'NO_ACK',
    2: 'BUS_STUCK',
    3: 'CHIP_ID',
    4: 'READBACK_MISMATCH',
    5: 'DISABLED',
}

DMA_CAUSE = {
    0: 'NO_INTR',
    1: 'COMPLETION',
    2: 'SRC_BUS_ERROR',
    3: 'DST_BUS_ERROR',
    4: 'SRC_MISAL',
    5: 'DST_MISAL',
    6: 'CURR_PTR_NULL',
    7: 'ACTIVE_CH_DISABLED',
    8: 'DESCR_BUS_ERROR',
}

FRAME_WIDTH = 188
FRAME_HEIGHT = 120
FRAME_BYTES = FRAME_WIDTH * FRAME_HEIGHT


def symbols():
    out = subprocess.run(['arm-none-eabi-nm', '-C', BINARY],
                         capture_output=True, text=True, timeout=180).stdout
    report = None
    image = None
    core_clock_symbol = None
    for line in out.splitlines():
        # A demangled name can contain spaces ("(anonymous namespace)::g_image"),
        # so split into at most three fields.
        parts = line.split(None, 2)
        if len(parts) != 3:
            continue
        name = parts[2].strip()
        if name == REPORT_SYMBOL:
            report = int(parts[0], 16)
        elif name.endswith(IMAGE_SYMBOL_SUFFIX):
            image = int(parts[0], 16)
        elif name == 'SystemCoreClock':
            core_clock_symbol = int(parts[0], 16)
    if report is None:
        raise SystemExit('report symbol not found in %s' % BINARY)
    return report, image, core_clock_symbol


def read_words(addrs, probe):
    cmds = []
    for addr in addrs:
        cmds += ['-c', 'read32 0x%08x' % addr]
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', probe, '-t', TARGET, '-f', '8m'] + cmds
    out = subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout
    return [int(x, 16) for x in re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def read_bytes(addr, length, probe):
    """Read a byte range. pyocd commander reads words, so round up and trim."""
    words = (length + 3) // 4
    addrs = [addr + 4 * i for i in range(words)]
    data = read_words(addrs, probe)
    if len(data) < words:
        raise SystemExit('short read: wanted %u words, got %u' % (words, len(data)))
    raw = b''.join(struct.pack('<I', w) for w in data)
    return raw[:length]


def signed(value):
    return struct.unpack('<i', struct.pack('<I', value))[0]


def row_structure(body):
    """Row structure of a captured pattern, from the bytes alone.

    The buffer is a *cropped* stream, not the pixel raster: the descriptor
    chain discards the blanking segments, so consecutive samples here are
    consecutive active pixels and a period measured on this buffer is a period
    in kept samples. It is not the PCLK row period, and it cannot be converted
    into one without knowing which samples were dropped - that mapping is the
    descriptor chain's, and it assumes the very row period this is trying to
    measure.

    A gray shade is flat along one axis or ramps along it, so in either case a
    row boundary is a step that stands out from the steps inside a row. Keeping
    the positions of steps at least three times the median step leaves the row
    boundaries and drops both the gradient between them and sensor noise, so
    the most common spacing between consecutive kept positions is the row
    period, and the first of them is where a row boundary falls in the buffer:
    the crop offset the descriptor chain has.

    Returns (first boundary, spacing, boundaries). Spacing is 0 when there is no
    usable period - a flat buffer, noise, or a single anomaly - which is a
    result, not a failure: it says the bytes carry no row structure to read.
    """
    count = len(body)
    steps = [abs(body[i] - body[i - 1]) for i in range(1, count)]
    if not steps:
        return 0, 0, 0
    ordered = sorted(steps)
    median = ordered[len(ordered) // 2]
    threshold = max(3, 3 * median)
    positions = [i + 1 for i, step in enumerate(steps) if step >= threshold]
    first = positions[0] if positions else 0

    # A shade has one boundary per row, so a few dozen positions in a frame.
    # Thousands of them is noise: report the count and no period.
    if len(positions) < 3 or len(positions) > count // 16:
        return first, 0, len(positions)

    counts = {}
    for a, b in zip(positions, positions[1:]):
        counts[b - a] = counts.get(b - a, 0) + 1
    spacing, repeats = max(counts.items(), key=lambda item: item[1])
    if repeats < 2 or spacing <= 2:
        return first, 0, len(positions)
    return first, spacing, len(positions)


def bit_planes(body):
    """Per-bit ones count across a fixed-pattern capture.

    A fixed pattern has one expected byte for every sample, so this is the
    only capture where the value at each bit position is known in advance: a
    stuck, dropped, shifted or inverted data line shows up as a bit whose ones
    count is near zero or near the sample count instead of 50 percent, and a
    value that is a bit permutation of the expected byte shows up as a
    different byte with the same population count.
    """
    counts = [0] * 8
    for value in body:
        for bit in range(8):
            if value & (1 << bit):
                counts[bit] += 1
    return counts


def dump_pattern(v, image_base, path, probe):
    """Save the patterned buffer and report its row structure."""
    if image_base is None:
        raise SystemExit('image symbol not found, cannot dump the pattern')
    if v['dma_bytes_moved'] != FRAME_BYTES or not v['dma_complete']:
        print('  refusing to dump the pattern: bytes_moved=%u dma_complete=%u'
              % (v['dma_bytes_moved'], v['dma_complete']))
        return
    body = read_bytes(image_base, FRAME_BYTES, probe)
    write_pgm(path, body, 'PATTERN %u' % v['pattern_last'])
    values = {}
    for value in body:
        values[value] = values.get(value, 0) + 1
    common = sorted(values.items(), key=lambda item: item[1], reverse=True)[:4]
    print('  values: %u distinct, most common %s'
          % (len(values), ['0x%02x x%u' % (v_, c) for v_, c in common]))
    counts = bit_planes(body)
    print('  bit ones: %s (of %u samples; a fixed pattern expects 0 or 100%%)'
          % (' '.join('b%d=%u' % (bit, counts[bit]) for bit in range(8)), len(body)))
    first_change, spacing, changes = row_structure(body)
    print('  row structure: first change at %u, spacing %u, %u changes'
          % (first_change, spacing, changes))
    if spacing == 1:
        print('    a change at every sample: this is not a shade, so the bytes')
        print('    carry no row structure and the crop cannot be read off them.')
    elif spacing:
        print('    model row period is %u samples; a different spacing means the')
        print('    sensor is not reading out the window that was programmed.')
        print('    first change %u is the row boundary the chain did not expect.'
              % first_change)


def raw_symbol():
    out = subprocess.run(['arm-none-eabi-nm', '-C', BINARY],
                         capture_output=True, text=True, timeout=180).stdout
    for line in out.splitlines():
        parts = line.split(None, 2)
        if len(parts) == 3 and parts[2].strip().endswith('g_raw'):
            return int(parts[0], 16)
    return None


def report_period(body):
    """Row period from a continuous edge stream, by autocorrelation.

    The stream is consecutive PCLK samples with nothing removed, so a row period
    shows up as a lag at which the stream correlates with itself. The crop is
    deliberately not used: it already encodes an assumed period, and measuring a
    period on data cut at that period would only return the assumption.
    """
    values = [float(b) for b in body]
    mean = sum(values) / len(values)
    centred = [v - mean for v in values]
    energy = sum(v * v for v in centred)
    if energy <= 0:
        print('  the raw stream is constant: no structure to measure')
        return
    best = (0, 0.0)
    scores = []
    for lag in range(180, 261):
        num = 0.0
        for i in range(len(centred) - lag):
            num += centred[i] * centred[i + lag]
        score = num / energy
        scores.append((score, lag))
        if score > best[1]:
            best = (lag, score)
    scores.sort(reverse=True)
    print('  autocorrelation over lags 180..260: best lag %u, score %.3f' % best)
    print('  top five: %s' % ['lag %u: %.3f' % (lag, score) for score, lag in scores[:5]])
    print('  (a clear single peak is the row period; a flat set means the stream')
    print('   carries no periodic row structure in that range)')


def write_pgm(path, body, status_name):
    header = ('P5\n'
              '# MT9V034Capture %s: RAW SAMPLES, NOT A VERIFIED IMAGE\n'
              '# nothing on this connector marks the first pixel of a row, so the\n'
              '# row origin is unproven; treat every row as shifted by an unknown\n'
              '# 0 or 1 pixel\n'
              '# %dx%d\n'
              '%d %d\n255\n' % (status_name, FRAME_WIDTH, FRAME_HEIGHT,
                                FRAME_WIDTH, FRAME_HEIGHT))
    with open(path, 'wb') as handle:
        handle.write(header.encode('ascii'))
        handle.write(body)
    print('wrote %s (%u bytes, status %s, RAW)' % (path, len(body), status_name))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', default=PROBE, help='pyocd probe uid')
    parser.add_argument('--pgm', default=None,
                        help='write the raw DMA buffer as a PGM (never a verified image)')
    parser.add_argument('--raw-bin', default=None,
                        help='save the raw edge stream (not an image) to this file')
    parser.add_argument('--pattern-pgm', default=None,
                        help='write the patterned buffer as a PGM and report its row structure')
    args = parser.parse_args()

    base, image_base, core_clock_symbol = symbols()
    print('report @ 0x%08x' % base)
    core_hz = 0
    if core_clock_symbol:
        core_hz = read_words([core_clock_symbol], args.probe)[0]
        print('SystemCoreClock @ 0x%08x = %u Hz (the firmware\'s own value, not an assumption)'
              % (core_clock_symbol, core_hz))
    words = read_words([base + 4 * i for i in range(len(FIELDS))], args.probe)
    if len(words) < len(FIELDS):
        print('short read: %s' % words)
        return 1

    v = dict(zip(FIELDS, words))
    for name, value in zip(FIELDS, words):
        extra = ''
        if name == 'status':
            extra = '  (%s)' % STATUS.get(value, '?')
        elif name == 'control_error':
            extra = '  (%s)' % CONTROL_ERROR.get(value, '?')
        elif name == 'dma_cause':
            extra = '  (%s)' % DMA_CAUSE.get(value, '?')
        elif name == 'frame_period_ppm':
            extra = '  (%+d)' % signed(value)
        print('  %-22s 0x%08x %10u%s' % (name, value, value, extra))

    if v['version'] != REPORT_VERSION:
        print('\nreport version %u, expected %u: the ELF and the firmware disagree'
              % (v['version'], REPORT_VERSION))
        return 1

    status_name = STATUS.get(v['status'], '?')
    print('\nstatus: %s' % status_name)

    print('control: %s at reg 0x%02x, acked=%s chip_id=0x%04x writes=%u failed=%u'
          % (CONTROL_ERROR.get(v['control_error'], '?'), v['control_failed_reg'],
             'yes' if v['chip_id'] else 'no', v['chip_id'],
             v['sccb_attempts'], v['sccb_failures']))
    if v['control_error']:
        print('  The control path aborted at register 0x%02x; nothing below it was'
              % v['control_failed_reg'])
        print('  programmed, and no capture was attempted.')

    print('window: R0x04=%u (sensor columns) R0x03=%u R0x05=%u R0x06=%u R0x0D=0x%04x'
          % (v['window_cols'], v['window_rows'], v['hblank'], v['vblank'], v['read_mode']))
    print('        readback: %u %u %u %u 0x%04x, R0x07 mode field=0x%04x'
          % (v['readback_cols'], v['readback_rows'], v['readback_hblank'],
             v['readback_vblank'], v['readback_read_mode'], v['chip_control'] & 0x7))
    print('output: %ux%u from %u sensor columns, row %u PIXCLK, lead %u +- %u,'
          % (v['output_cols'], v['output_rows'], v['window_cols'], v['row_pclk'],
             v['lead_pclk'], v['lead_uncertainty']))
    print('        chain %u, frame %u PIXCLK' % (v['chain_pclk'], v['frame_pclk']))
    if v['lead_uncertainty']:
        print('  The frame start blanking is not a whole number of PIXCLK periods,')
        print('  so the first pixel is 0 or 1 edge away from the model. No capture')
        print('  can be called a valid image until that is calibrated on the bench.')

    windows = [v['pclk_counts%u' % i] for i in range(8)]
    control = [v['pclk_ctrl_cycles%u' % i] for i in range(8)]
    target = v['pclk_window_target']
    print('pclk windows: each waits for %u counts, value is elapsed DWT cycles:' % target)
    print('  pclk : %s' % windows)
    print('  ctrl : %s  (count input tied to logic 1, so it counts its own clock)' % control)
    if 0 in control:
        print('  a CONTROL window produced nothing: the loop or the counter is not')
        print('  running as intended and the pclk windows prove nothing.')
    elif 0 in windows:
        print('  the control windows all completed, so the loop runs; a 0 here means')
        print('  that input had no edges inside its bound, not that the loop stopped.')
    if core_hz and all(windows) and all(control):
        print('  pclk rate per window: %s MHz'
              % ['%.3f' % (target * core_hz / w / 1e6) for w in windows])
        print('  counter-clock rate per window: %s MHz'
              % ['%.3f' % (target * core_hz / w / 1e6) for w in control])
    print('pclk: %u Hz from the completed windows, count_sel=%u, divider=%u'
          % (v['pclk_hz'], v['count_sel'], v['divider_index']))
    def decode_ctl(ctl):
        return ('wait_for_deact=%u intr=%u tr_out=%u tr_in=%u ch_dis=%u '
                'src_ts=%u dst_ts=%u data_size=%u descr_type=%u'
                % (ctl & 3, (ctl >> 2) & 3, (ctl >> 4) & 3, (ctl >> 6) & 3,
                   (ctl >> 24) & 1, (ctl >> 26) & 1, (ctl >> 27) & 1,
                   (ctl >> 28) & 3, (ctl >> 30) & 3))

    print('isolated pulse bench (camera route released, one SW pulse per step):')
    print('  descriptor struct size %u bytes; 1D ctl 0x%08x (%s)'
          % (v['pulse_desc_size'], v['pulse_1d_ctl'], decode_ctl(v['pulse_1d_ctl'])))
    print('  xCtl 0x%08x yCtl 0x%08x; channel CH_CTL 0x%08x'
          % (v['pulse_1d_xctl'], v['pulse_1d_yctl'], v['pulse_ch_ctl']))
    print('  1D x17y1 changed after 0/1/2/17 pulses: %u/%u/%u/%u, during a 50 us pause: %d'
          % (v['pulse_1d_changed0'], v['pulse_1d_changed1'], v['pulse_1d_changed2'],
             v['pulse_1d_changed17'], signed(v['pulse_1d_pause'])))
    if v['pulse_1d_changed1'] == 1 and v['pulse_1d_changed2'] == 2 and v['pulse_1d_changed17'] == 17:
        print('  one pulse moves exactly one element, and the pause moves none: the')
        print('  per-element trigger semantics the frame chain assumes do hold here.')
    else:
        print('  one pulse does NOT move exactly one element. The chain premise that')
        print('  each PCLK edge delivers one byte is therefore not established, and no')
        print('  geometry may be derived from a capture until this is fixed.')
    print('  no pulse at all, route connected: %u changed with the counter stopped,'
          % v['pulse_route_idle_changed'])
    print('  %u changed with the PCLK counter started (both should be 0)'
          % v['pulse_counter_changed'])
    if v['pulse_route_idle_changed']:
        print('  connecting the route alone moves elements: the line is asserted, not')
        print('  pulsing, so the trigger is a level in that state.')
    if v['pulse_counter_changed'] and v['pulse_counter_changed'] >= v['pulse_route_idle_changed']:
        print('  starting the counter does not reduce it, so the counter is not what')
        print('  limits the line; the route/counter combination holds it asserted.')
    print('  negative control, count input tied to logic 0: %u elements moved'
          % v['neg_control_moved'])
    if v['neg_control_moved']:
        print('  the channel moved with a counter that cannot count: it is not driven')
        print('  by the counter count events, which would invalidate the frame chain.')
    if v['pulse_1d_pause']:
        print('  the destination changed with no pulse: the channel is running on its')
        print('  own, which is a configuration fault, not a rate.')

    print('rate bench (2048 elements, same PCLK trigger, DWT time base):')
    print('  ram : moved %u of capacity %u, complete %u, verified %u, guard %u, %u cycles'
          % (v['rate_ram_moved'], v['rate_ram_capacity'], v['rate_ram_complete'],
             v['rate_ram_verified'], v['rate_ram_guard_ok'], v['rate_ram_cycles']))
    print('  gpio: moved %u of capacity %u, complete %u, %u cycles'
          % (v['rate_gpio_moved'], v['rate_gpio_capacity'], v['rate_gpio_complete'],
             v['rate_gpio_cycles']))
    if v['rate_ram_capacity'] != 2048 or v['rate_gpio_capacity'] != 2048:
        print('  the chain did not cover the requested 2048 elements, so these')
        print('  numbers are not a rate for 2048 elements at all.')
    if not v['rate_ram_guard_ok'] or not v['rate_gpio_complete']:
        print('  a guard byte moved or a run has no terminal evidence: the transfer')
        print('  is not proven to have covered its payload.')
    if v['rate_ram_moved'] and v['rate_gpio_moved'] and core_hz:
        ram_ns = v['rate_ram_cycles'] * 1e9 / (core_hz * v['rate_ram_moved'])
        gpio_ns = v['rate_gpio_cycles'] * 1e9 / (core_hz * v['rate_gpio_moved'])
        print('  %.0f ns/element from RAM, %.0f ns/element from GPIO (ratio %.2f)'
              % (ram_ns, gpio_ns, gpio_ns / ram_ns if ram_ns else 0))
        print('  equal cost means the trigger path or the engine sets the ceiling;')
        print('  a slower GPIO run means the peripheral read is the cost.')
        print('  the frame chain needs %.0f ns/element to keep up with a %u Hz clock'
              % (1e9 / v['pclk_hz'] if v['pclk_hz'] else 0, v['pclk_hz']))
    elif v['rate_ram_moved'] == 0 or v['rate_gpio_moved'] == 0:
        print('  A run did not reach its sentinel inside 50 ms, so it reports moved=0:')
        print('  the cost is above 50 ms / 2048 elements and cannot be stated as a rate.')

    print('frames: seq=%u fv_edges=%u fv_period=%u cycles'
          % (v['seq'], v['fv_edges'], v['fv_period_cycles']))
    if v['fv_edges'] == 0:
        print('  No frame valid edge was seen at all.')
    print('        measured %u PCLK edges per frame, %+d ppm against the model'
          % (v['measured_frame_pclk'], signed(v['frame_period_ppm'])))
    print('        (diagnostic only: it cannot prove the DMA missed no trigger)')

    print('dma: descriptors=%u built, irq=%u cause=%s ptr=0x%08x ctl=0x%08x'
          % (v['descriptors_built'], v['dma_irq_count'],
             DMA_CAUSE.get(v['dma_cause'], '?'), v['dma_curr_ptr'], v['dma_ch_ctl']))
    print('     bytes_moved=%u dma_complete=%u capture=%u cycles'
          % (v['dma_bytes_moved'], v['dma_complete'], v['capture_cycles']))
    if v['descriptors_built'] not in (0, 241):
        print('  Expected 241 descriptors (lead + 120 rows + 119 blanks + sentinel).')
    if v['status'] == 4 and not v['dma_complete']:
        print('  RAW_UNVERIFIED without terminal-descriptor evidence: the byte')
        print('  count is not trustworthy either.')
    if v['dma_irq_count'] == 0 and v['dma_complete']:
        print('  The channel interrupt never arrived; completion is proven from the')
        print('  channel itself (disabled, descriptor pointer cleared).')

    print('regs: tcpwm_ctrl=0x%08x tcpwm_period=0x%08x trigmux=0x%02x'
          % (v['tcpwm_ctrl'], v['tcpwm_period'], v['trigmux_status']))
    print('      hsiom_prt6_sel1=0x%08x prt6_cfg=0x%08x prt18_cfg=0x%08x'
          % (v['hsiom_prt6_sel1'], v['gpio_prt6_cfg'], v['gpio_prt18_cfg']))
    if (v['trigmux_status'] & 0xFF) != 0:
        print('  The PCLK to P-DMA route did not connect, so no frame can complete.')
    if (v['hsiom_prt6_sel1'] & 0x1F00) != (10 << 8):
        print('  HSIOM PRT6 PORT_SEL1 IO5_SEL is not 10: P6.5 is not on tcpwm[0].tr_one_cnt_in[6].')
    if ((v['hsiom_prt6_sel1'] >> 16) & 0x1F) != 11:
        print('  HSIOM PRT6 PORT_SEL1 IO6_SEL is not 11: P6.6 is not on tcpwm[0].tr_one_cnt_in[7].')
    if v['gpio_prt18_cfg'] != 0x88888888:
        print('  PRT18 CFG is not all-HIGHZ (0x88888888); at least one data pin is')
        print('  not a digital input and the byte read will be wrong.')

    print('dma selftest: ok=%u moved=%u mismatch=%s expected=0x%02x observed=0x%02x'
          % (v['selftest_ok'], v['selftest_moved'],
             'none' if v['selftest_mismatch'] == 0xffffffff else str(v['selftest_mismatch']),
             v['selftest_expected'], v['selftest_observed']))
    if not v['selftest_ok']:
        print('  The RAM ramp did not arrive intact, so the transport itself is not')
        print('  faithful and no statement about the sensor data is possible.')
    elif v['selftest_ok']:
        print('  This proves element count and byte fidelity only. A RAM source is')
        print('  not the sensor: it cannot show that every PCLK edge produced exactly')
        print('  one transfer, only that the chain needed its 512 transfers. For the')
        print('  per-edge question read capture_rate_ppm and the shade row period.')

    print('pattern: written=0x%04x readback=0x%04x restored=%u (readback 0x%04x)'
          ' error=%s'
          % (v['pattern_written'], v['pattern_readback'], v['pattern_restored'],
             v['pattern_restore_readback'], CONTROL_ERROR.get(v['pattern_error'], '?')))
    print('  written/readback/error describe the FIXED step; restore wrote back the')
    print('  value R0x7F read as 0x%04x after the sensor reset, before any pattern'
          % v['pattern_pretest_readback'])
    print('  write (0 when the boot test pattern is compiled out).')
    if v['pattern_written'] and (v['pattern_written'] & 0x2000) != (v['pattern_readback'] & 0x2000):
        print('  Bit13 differs between what was written and what reads back, in both')
        print('  directions across this run: it is the ENABLE bit in the reference')
        print('  driver, and on this module it does not round-trip. Whether the sensor')
        print('  acts on it cannot be decided from the register alone.')
    if not v['pattern_restored']:
        print('  R0x7F did not read back the value it held before the run, so the')
        print('  sensor is not provably back in its pre-test state. With bit13 not')
        print('  round-tripping the restore cannot verify, only report.')
    if v['pattern_error'] == 4:
        print('  The FIXED write did not read back as written. That alone does not say')
        print('  the write was dropped: fixed_mismatches says whether 0x55 reached the')
        print('  pixels at all.')
    if v['pattern_pretest_readback']:
        print('  R0x7F was not zero before the run (0x%04x). Whatever that held, the')
        print('  pre-test and post-restore read-backs above are the record of it.'
              % v['pattern_pretest_readback'])
    print('  fixed: captured=%u mismatches=%u first_bad=%s observed=0x%02x gap=%u'
          % (v['fixed_captured'], v['fixed_mismatches'],
             'none' if v['fixed_first_bad'] == 0xffffffff else str(v['fixed_first_bad']),
             v['fixed_observed'], v['fixed_gap']))
    if v['fixed_captured']:
        if v['fixed_mismatches'] == 0:
            print('    every sample equals 0x55: the crop lands inside active pixels')
            print('    and the byte path carries the value the sensor was told to send.')
        else:
            print('    bytes differ from 0x55. gap is the smallest distance between two')
            print('    mismatch runs: if it is the row period, the chain is reaching')
            print('    blanking and the crop offset is wrong by that much.')
    print('  gray vertical:   captured=%u' % v['gray_v_captured'])
    print('  gray horizontal: captured=%u' % v['gray_h_captured'])
    print('  buffer now holds pattern %u (0 none, 1 fixed, 2 gray v, 3 gray h)'
          % v['pattern_last'])
    if v['pattern_last'] and args.pattern_pgm:
        dump_pattern(v, image_base, args.pattern_pgm, args.probe)
    elif v['pattern_last']:
        print('    pass --pattern-pgm to save it and the row-structure analysis.')

    print('completion rate: %u Hz over %u cycles (arm-to-terminal, DWT base), %+d'
          ' ppm against the counter rate'
          % (v['capture_pclk_hz'], v['capture_cycles'], signed(v['capture_rate_ppm'])))

    print('raw head: %08x %08x %08x %08x'
          % (v['raw_head0'], v['raw_head1'], v['raw_head2'], v['raw_head3']))

    if v['status'] == 4:
        print('\n=> RAW_UNVERIFIED: raw samples captured. This is never a valid')
        print('   image; the row origin is unproven by design.')
    elif v['status'] == 3:
        print('\n=> CAPTURE_TIMEOUT: the terminal descriptor never fired.')

    print('raw capture: %u of capacity %u, complete %u, %u cycles'
          % (v['raw_elements'], v['raw_capacity'], v['raw_complete'], v['raw_cycles']))
    print('edges (same capture, only the sampled edge differs): rising mean %u peak %u'
          % (v['raw_rise_mean'], v['raw_rise_peak']))
    print('  distinct %u; falling mean %u peak %u distinct %u'
          % (v['raw_rise_distinct'], v['raw_fall_mean'], v['raw_fall_peak'],
             v['raw_fall_distinct']))
    print('fixed pattern 0x2555 (byte 0x55): readback 0x%04x, dominant rising 0x%02x'
          % (v['pat_a_readback'], v['pat_a_value_rise']))
    print('  dominant falling 0x%02x' % v['pat_a_value_fall'])
    print('fixed pattern 0x26AA (byte 0xAA): readback 0x%04x, dominant rising 0x%02x'
          % (v['pat_b_readback'], v['pat_b_value_rise']))
    print('  dominant falling 0x%02x; R0x7F restored to 0x%04x'
          % (v['pat_b_value_fall'], v['pat_restore_readback']))
    if v['pat_a_readback'] == 0x2555 and v['pat_b_readback'] == 0x26AA:
        got = (v['pat_a_value_rise'], v['pat_b_value_rise'])
        got_fall = (v['pat_a_value_fall'], v['pat_b_value_fall'])
        if got == (0x55, 0xAA) or got_fall == (0x55, 0xAA):
            edge = 'rising' if got == (0x55, 0xAA) else 'falling'
            print('  both complementary values arrive intact on the %s edge, so the' % edge)
            print('  byte path carries the pattern and the other edge is the wrong phase.')
        else:
            print('  the complementary pair did not appear. With bit 13 not reading back,')
            print('  the enable state is unknown, so this says nothing about the byte path;')
            print('  it is reported as an observation only.')
    print('signal: exposure read %u, mean %u peak %u; at exposure %u (read back %u)'
          % (v['exposure_readback'], v['raw_mean_short'], v['raw_max_short'],
             v['exposure_long_readback'], v['exposure_long_readback']))
    print('        mean %u peak %u; exposure restored %u'
          % (v['raw_mean_long'], v['raw_max_long'], v['exposure_restored']))
    if v['raw_mean_long'] > v['raw_mean_short'] and v['raw_max_long'] > v['raw_max_short']:
        print('  a longer exposure brightens the verified stream, so the data lines do')
        print('  carry real pixels; the flat stream at exposure 400 is a light level,')
        print('  not a transport fault.')
    elif v['exposure_long_readback'] and v['raw_max_short'] <= 8:
        print('  a longer exposure changed nothing measurable: either the sensor is not')
        print('  exposing, or the scene is still dark enough to stay at the floor.')
    if args.raw_bin and v['raw_elements']:
        raw_base = raw_symbol()
        if raw_base is None:
            print('raw buffer symbol not found, cannot dump')
        else:
            body = read_bytes(raw_base, v['raw_elements'], args.probe)
            with open(args.raw_bin, 'wb') as handle:
                handle.write(body)
            print('wrote %s (%u raw samples, no cropping)' % (args.raw_bin, len(body)))
            report_period(body)
    elif args.raw_bin:
        print('raw buffer empty: the run did not finish, nothing to dump')

    if args.pgm:
        if image_base is None:
            print('image symbol not found, cannot dump')
            return 1
        if v['dma_bytes_moved'] != FRAME_BYTES or not v['dma_complete']:
            print('refusing to dump: bytes_moved=%u dma_complete=%u'
                  % (v['dma_bytes_moved'], v['dma_complete']))
            return 1
        body = read_bytes(image_base, FRAME_BYTES, args.probe)
        write_pgm(args.pgm, body, status_name)

    if v['status'] == 0:
        print('\nHAL_MT9V034_CAPTURE_ENABLED is 0 in this build.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
