#!/usr/bin/env python3
"""
Read back the MT9V034Capture report over SWD and optionally dump the buffer.

The report is filled by Infineon::MT9V034Capture::run_probe(), which the HAL
calls right after scheduler->init(), so the tick and the peripheral clocks are
already running when it measures. Field order follows the Report struct in
MT9V034Capture.h; Tools/scripts/ululu_camera_report_check.py enforces that the
two stay in step.

Only read-only SWD access is used (attach + read32), so a running firmware is
not perturbed beyond the debug event that any attach raises.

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

MAGIC = 0x4D543956
REPORT_VERSION = 2

# Report field order, one entry per 32-bit word. raw_head[4] expands to four.
FIELDS = [
    'version', 'status', 'capture_attempts', 'frames_completed', 'frames_valid',
    'timeouts',
    'sccb_addr_acked', 'sccb_chip_id', 'sccb_writes_attempted',
    'sccb_writes_failed', 'sccb_readback_mismatch', 'sensor_configured',
    'model_col_size', 'model_row_size', 'model_hblank', 'model_vblank',
    'model_read_mode', 'model_row_pclk', 'model_lead_pclk',
    'model_chain_pclk', 'model_frame_pclk',
    'pclk_hz', 'pclk_sample_count', 'count_sel', 'divider_index',
    'fv_edges', 'fv_period_cycles', 'measured_frame_pclk', 'frame_period_error_ppm',
    'descriptors_built', 'descriptors_completed', 'dma_bytes_moved', 'dma_cause',
    'chain_started_by_fv',
    'tcpwm_ctrl', 'tcpwm_period', 'dw0_ch_ctl', 'dw0_ch_status',
    'trigmux_status', 'hsiom_prt6_sel1', 'gpio_prt6_cfg', 'gpio_prt18_cfg',
    'raw_head0', 'raw_head1', 'raw_head2', 'raw_head3',
]

STATUS = {
    0: 'DISABLED',
    1: 'NO_CONTROL',
    2: 'NO_SYNC',
    3: 'CAPTURE_TIMEOUT',
    4: 'RAW_UNVERIFIED',
    5: 'READY',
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
        parts = line.split()
        if len(parts) != 3:
            continue
        name = parts[2]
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
              '# MT9V034Capture %s\n'
              '# %dx%d bytes as written by the DMA chain; row positions are\n'
              '# only trustworthy when the report status is READY\n'
              '%d %d\n255\n' % (status_name, FRAME_WIDTH, FRAME_HEIGHT,
                                FRAME_WIDTH, FRAME_HEIGHT))
    with open(path, 'wb') as handle:
        handle.write(header.encode('ascii'))
        handle.write(body)
    print('wrote %s (%u bytes, status %s)' % (path, len(body), status_name))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--probe', default=PROBE, help='pyocd probe uid')
    parser.add_argument('--pgm', default=None,
                        help='write the DMA buffer as a PGM (raw samples, see banner)')
    args = parser.parse_args()

    base, image_base = symbols()
    print('report @ 0x%08x' % base)
    words = read_words([base + 4 * i for i in range(len(FIELDS))], args.probe)
    if len(words) < len(FIELDS):
        print('short read: %s' % words)
        return 1

    values = dict(zip(FIELDS, words))
    for name, value in zip(FIELDS, words):
        extra = ''
        if name == 'status':
            extra = '  (%s)' % STATUS.get(value, '?')
        elif name == 'dma_cause':
            extra = '  (%s)' % DMA_CAUSE.get(value, '?')
        elif name == 'frame_period_error_ppm':
            extra = '  (%+d)' % signed(value)
        print('  %-22s 0x%08x %10u%s' % (name, value, value, extra))

    if values['version'] != REPORT_VERSION:
        print('\nreport version %u, expected %u: the ELF and the firmware disagree'
              % (values['version'], REPORT_VERSION))
        return 1

    status_name = STATUS.get(values['status'], '?')
    print('\nstatus: %s' % status_name)

    print('control: acked=%u chip_id=0x%04x writes=%u failed=%u mismatch=%u configured=%u'
          % (values['sccb_addr_acked'], values['sccb_chip_id'],
             values['sccb_writes_attempted'], values['sccb_writes_failed'],
             values['sccb_readback_mismatch'], values['sensor_configured']))
    if not values['sccb_addr_acked']:
        print('  Nothing acknowledged at 0x5c: check P17.1/P17.2, sensor power and')
        print('  that both SCCB lines idle high.')
    elif not values['sensor_configured']:
        print('  The sensor answered but did not take the window registers; the')
        print('  readback mismatch flag tells whether writes or reads failed.')

    print('model: %ux%u hblank=%u vblank=%u read_mode=0x%04x'
          % (values['model_col_size'], values['model_row_size'],
             values['model_hblank'], values['model_vblank'],
             values['model_read_mode']))
    print('       row=%u lead=%u chain=%u frame=%u PCLK edges'
          % (values['model_row_pclk'], values['model_lead_pclk'],
             values['model_chain_pclk'], values['model_frame_pclk']))

    print('measure: pclk=%u Hz (%u counts in 2 ms), count_sel=%u, divider=%u'
          % (values['pclk_hz'], values['pclk_sample_count'],
             values['count_sel'], values['divider_index']))
    if values['pclk_hz'] == 0:
        print('  No PCLK edges reached counter 6. Either the sensor is not')
        print('  streaming or P6.5 select 10 does not feed the counter.')
    else:
        print('  frame valid edges=%u, period=%u DWT cycles, measured=%u PCLK edges'
              % (values['fv_edges'], values['fv_period_cycles'],
                 values['measured_frame_pclk']))
        print('  model error=%+d ppm (accept within +/-20000)'
              % signed(values['frame_period_error_ppm']))
        if values['fv_edges'] < 2:
            print('  Fewer than two frame valid edges: no frame period to check.')

    print('dma: descriptors=%u completed=%u bytes=%u cause=%s started_by_fv=%u'
          % (values['descriptors_built'], values['descriptors_completed'],
             values['dma_bytes_moved'], DMA_CAUSE.get(values['dma_cause'], '?'),
             values['chain_started_by_fv']))
    if values['descriptors_built'] not in (0, 240):
        print('  Expected 240 descriptors (1 lead + 120 rows + 119 blanks).')

    print('regs: tcpwm_ctrl=0x%08x tcpwm_period=0x%08x dw0_ch_ctl=0x%08x'
          % (values['tcpwm_ctrl'], values['tcpwm_period'], values['dw0_ch_ctl']))
    print('      trigmux=%u hsiom_prt6_sel1=0x%08x prt6_cfg=0x%08x prt18_cfg=0x%08x'
          % (values['trigmux_status'], values['hsiom_prt6_sel1'],
             values['gpio_prt6_cfg'], values['gpio_prt18_cfg']))
    if values['trigmux_status'] != 0:
        print('  Cy_TrigMux_Connect() did not report success: the TCPWM to P-DMA')
        print('  route is not connected and no frame can complete.')
    if (values['hsiom_prt6_sel1'] & 0x1F00) != (10 << 8):
        print('  HSIOM PRT6 PORT_SEL1 IO5_SEL is not 10, so P6.5 is not wired to')
        print('  the counter input.')
    if values['gpio_prt18_cfg'] != 0x88888888:
        print('  PRT18 CFG is not all-HIGHZ (0x88888888); at least one data pin is')
        print('  not a digital input and the byte read will be wrong.')

    print('raw head: %08x %08x %08x %08x'
          % (values['raw_head0'], values['raw_head1'],
             values['raw_head2'], values['raw_head3']))

    if values['status'] == 5:
        print('\n=> READY: complete frame and the row model matched the measurement.')
    elif values['status'] == 4:
        print('\n=> RAW_UNVERIFIED: the chain finished but the frame period did not')
        print('   match the row model. The buffer holds raw samples, not an image.')
    elif values['status'] == 3:
        print('\n=> CAPTURE_TIMEOUT: the chain never started or never finished.')
    elif values['status'] == 2:
        print('\n=> NO_SYNC: the sensor did not produce frame valid edges.')
    elif values['status'] == 1:
        print('\n=> NO_CONTROL: the sensor was not configured.')

    if args.pgm:
        if image_base is None:
            print('image symbol not found, cannot dump')
            return 1
        if values['status'] not in (4, 5):
            print('no captured buffer to dump (status %s)' % status_name)
            return 1
        body = read_bytes(image_base, FRAME_BYTES, args.probe)
        write_pgm(args.pgm, body, status_name)

    if values['status'] == 0:
        print('\nHAL_MT9V034_CAPTURE_ENABLED is 0 in this build.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
