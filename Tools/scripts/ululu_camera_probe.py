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

REPORT_VERSION = 4

# Report field order, one entry per 32-bit word. raw_head[4] expands to four.
FIELDS = [
    'version', 'status', 'control_error', 'control_failed_reg',
    'sccb_attempts', 'sccb_failures', 'chip_id', 'sensor_configured',
    'window_cols', 'window_rows', 'hblank', 'vblank', 'read_mode',
    'chip_control', 'readback_cols', 'readback_rows', 'readback_hblank',
    'readback_vblank', 'readback_read_mode',
    'output_cols', 'output_rows', 'row_pclk', 'lead_pclk', 'lead_uncertainty',
    'chain_pclk', 'frame_pclk',
    'pclk_hz', 'pclk_counts', 'count_sel', 'divider_index',
    'fv_edges', 'fv_period_cycles', 'measured_frame_pclk', 'frame_period_ppm',
    'seq', 'descriptors_built', 'dma_irq_count', 'dma_cause', 'dma_curr_ptr',
    'dma_ch_ctl', 'dma_bytes_moved', 'dma_complete', 'capture_cycles',
    'tcpwm_ctrl', 'tcpwm_period', 'trigmux_status', 'hsiom_prt6_sel1',
    'gpio_prt6_cfg', 'gpio_prt18_cfg',
    'selftest_ok', 'selftest_moved', 'selftest_mismatch',
    'selftest_expected', 'selftest_observed',
    'raw_head0', 'raw_head1', 'raw_head2', 'raw_head3',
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
    4: 'WRITE_FAILED',
    5: 'READBACK_MISMATCH',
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
    if report is None:
        raise SystemExit('report symbol not found in %s' % BINARY)
    return report, image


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
    args = parser.parse_args()

    base, image_base = symbols()
    print('report @ 0x%08x' % base)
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

    print('pclk: %u Hz (%u counts in 2 ms), count_sel=%u, divider=%u'
          % (v['pclk_hz'], v['pclk_counts'], v['count_sel'], v['divider_index']))
    if v['pclk_hz'] == 0:
        print('  No PCLK edges reached counter 6: either the sensor is not')
        print('  streaming or P6.5 select 10 does not feed the counter.')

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
        print('  HSIOM PRT6 PORT_SEL1 IO5_SEL is not 10: P6.5 is not on counter 6.')
    if ((v['hsiom_prt6_sel1'] >> 16) & 0x1F) != 11:
        print('  HSIOM PRT6 PORT_SEL1 IO6_SEL is not 11: P6.6 is not on counter 7.')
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

    print('raw head: %08x %08x %08x %08x'
          % (v['raw_head0'], v['raw_head1'], v['raw_head2'], v['raw_head3']))

    if v['status'] == 4:
        print('\n=> RAW_UNVERIFIED: raw samples captured. This is never a valid')
        print('   image; the row origin is unproven by design.')
    elif v['status'] == 3:
        print('\n=> CAPTURE_TIMEOUT: the terminal descriptor never fired.')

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
