#!/usr/bin/env python3
"""
Read back the MT9V034Capture probe report over SWD.

The report is filled by Infineon::MT9V034Capture::run_probe(), which the HAL
calls right after scheduler->init(), so the tick and the peripheral clocks are
already running when it measures. Field order follows the Report struct in
MT9V034Capture.h; keep the two in sync.
"""

from __future__ import annotations

import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'
BINARY = 'build/UluluDriveDayun/bin/arducopter'

FIELDS = [
    'magic', 'status', 'pclk_count', 'dw0_trigger_seen', 'dma_moved',
    'port18_sample', 'vsy_level', 'tcpwm_ctrl', 'tcpwm_period',
    'dw0_ctrl', 'hsiom_prt6', 'gpio_prt18_cfg',
    'selftest_sw_count', 'selftest_init_status', 'selftest_ctrl',
    'selftest_count_long', 'control_count', 'control_ctrl',
    'control_init_status', 'control_count_late', 'vsy_levels_seen',
    'sccb_addr_acked', 'sccb_chip_version', 'sccb_row_start',
    'sccb_version_reread', 'sccb_col_start', 'sccb_row_size',
    'sccb_idle_scl', 'sccb_idle_sda',
    'count_sel_hits', 'count_sel_hit_mask', 'count_sel_first_hit',
    'sccb_scan_count', 'sccb_scan_addrs0', 'sccb_scan_addrs1',
    'sccb_scan_addrs2', 'sccb_scan_addrs3', 'sccb_scan_addrs4',
    'sccb_scan_addrs5', 'sccb_scan_addrs6', 'sccb_scan_addrs7',
    'sccb_scan_stuck_low', 'sccb_chip_id',
    'sccb_write_attempted', 'sccb_write_unlock', 'sccb_write_soft_reset',
    'sccb_write_row_start', 'sccb_write_col_start', 'sccb_write_row_size',
    'sccb_write_col_size', 'sccb_write_chip_ctrl',
    'sccb_readback_row_size', 'sccb_readback_col_size',
    'sccb_write_read_mode', 'sccb_readback_read_mode',
    'sccb_write_hblank', 'sccb_write_vblank', 'sccb_write_shutter',
    'sccb_write_exposure', 'sccb_readback_hblank', 'sccb_readback_shutter',
    'poll_samples', 'poll_distinct', 'poll_min', 'poll_max', 'poll_transitions',
    'poll_khz',
    'sccb_id_ok_after_reset', 'sccb_id_after_reset',
    'port18_distinct', 'pclk_at_vsy_low', 'pclk_at_vsy_high',
]

STATUS = {
    0: 'DISABLED',
    1: 'ROUTE_UNVERIFIED',
    2: 'CONTROL_UNVERIFIED',
    3: 'FRAME_UNVERIFIED',
    4: 'READY',
}

MAGIC = 0x4D543956


def nm():
    out = subprocess.run(['arm-none-eabi-nm', '-C', BINARY],
                         capture_output=True, text=True, timeout=180).stdout
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3 and parts[2] == 'Infineon::MT9V034Capture::_report':
            return int(parts[0], 16)
    raise SystemExit('report symbol not found')


def read_words(addrs):
    cmds = []
    for a in addrs:
        cmds += ['-c', 'read32 0x%08x' % a]
    argv = ['pyocd', 'commander', '--connect', 'attach',
            '-u', PROBE, '-t', TARGET, '-f', '8m'] + cmds
    out = subprocess.run(argv, capture_output=True, text=True, timeout=280).stdout
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def main() -> int:
    base = nm()
    print('report @ 0x%08x' % base)
    words = read_words([base + 4 * i for i in range(len(FIELDS))])
    if len(words) < len(FIELDS):
        print('short read: %r' % words)
        return 1
    for name, value in zip(FIELDS, words):
        extra = ''
        if name == 'status':
            extra = '  (%s)' % STATUS.get(value, '?')
        print('  %-18s 0x%08x %10u%s' % (name, value, value, extra))

    if words[0] != MAGIC:
        print('\nreport magic mismatch: run_probe() did not complete')
        return 1

    selftest = words[12]
    init_status = words[13]
    selftest_ctrl = words[14]
    selftest_long = words[15]
    control_count = words[16]
    control_ctrl = words[17]
    control_init = words[18]
    control_late = words[19]
    vsy_levels = words[20]
    sccb_ack = words[21]
    sccb_ver = words[22]
    sccb_row = words[23]
    sccb_ver2 = words[24]
    sccb_col = words[25]
    sccb_rowsz = words[26]
    sccb_scl = words[27]
    sccb_sda = words[28]
    sweep_hits = words[29]
    sweep_mask = words[30]
    sweep_first = words[31]
    scan_count = words[32]
    scan_addrs = words[33:41]
    scan_stuck = words[41]
    chip_id = words[42]
    wr_att = words[43]
    wr_unlock = words[44]
    wr_reset = words[45]
    wr_rs = words[46]
    wr_cs = words[47]
    wr_rsz = words[48]
    wr_csz = words[49]
    wr_ctrl = words[50]
    rb_rsz = words[51]
    rb_csz = words[52]
    wr_rm = words[53]
    rb_rm = words[54]
    wr_hb = words[55]
    wr_vb = words[56]
    wr_sht = words[57]
    wr_exp = words[58]
    rb_hb = words[59]
    rb_sht = words[60]
    poll_n = words[61]
    poll_dist = words[62]
    poll_min = words[63]
    poll_max = words[64]
    poll_trans = words[65]
    poll_khz = words[66]
    id_ok = words[67]
    id_after = words[68]
    pclk = words[2]
    distinct = words[70]

    print()
    print('selftest: init_status=%u ctrl=0x%08x count=%u count_long=%u'
          % (init_status, selftest_ctrl, selftest, selftest_long))
    print('control counter 40 (PWM mode): init=%u ctrl=0x%08x count=%u -> %u'
          % (control_init, control_ctrl, control_count, control_late))
    control_moved = control_late != control_count
    if control_moved:
        print('  PWM mode starts a counter that counter mode could not ->')
        print('  counter mode on this part is the problem, not P6.5.')
    elif control_count == 0 and selftest_long == 0:
        print('  BOTH frozen even in PWM mode -> nothing outside RCOutput')
        print('  starts a TCPWM counter here. Do not conclude anything about P6.5.')
    elif selftest_long:
        print('  Counter 6 counts.')
    if selftest_long == 0:
        print('COUNTER DEAD: no advance even with COUNT_SEL=1 (logic 1) after 5 ms.')
        if selftest_ctrl == 0:
            print('  CTRL reads 0, so Cy_TCPWM_Counter_Enable() did not stick.')
        else:
            print('  CTRL is set but the counter never moves: no clock reaches it.')
        return 1
    print('counter self-check OK: %u counts in a 200 us window' % selftest)

    print('SCCB: ack=%u ver=0x%02x ver2=0x%02x row=0x%02x col=0x%02x rowsz=0x%02x'
          % (sccb_ack, sccb_ver, sccb_ver2, sccb_row, sccb_col, sccb_rowsz))
    print('  idle bus: SCL=%u SDA=%u (both must be 1)' % (sccb_scl, sccb_sda))
    if not sccb_sda:
        print('  SDA idles LOW, so every read bit is 0 by construction and the')
        print('  all-zero registers prove nothing about the sensor.')
    if sccb_ver == sccb_ver2 == 0 and sccb_col == 0 and sccb_rowsz == 0:
        print('  Every register reads 0x00, including defaults that should be')
        print('  non-zero -> the read path returns nothing, not real data.')
    if sccb_ack:
        print('  The sensor pulled SDA low on the address byte: something is')
        print('  answering at 0x5C.')
    else:
        print('  No ACK at 0x5C. Check P17.1/P17.2 wiring, sensor power and')
        print('  that both lines idle high through their pull-ups.')
    # vsy_levels is a bitmask: bit0 = a low was seen, bit1 = a high was seen.
    # Only 3 means the line actually toggled; 1 or 2 means it sat still.
    print('VSY levels seen (bit0=low, bit1=high): %u' % vsy_levels)
    if vsy_levels == 3:
        print('  VSY toggled, so the sensor is producing frames.')
    elif vsy_levels == 2:
        print('  VSY sat HIGH the whole window: no frame boundary was seen.')
    elif vsy_levels == 1:
        print('  VSY sat LOW the whole window: no frame boundary was seen.')
    else:
        print('  VSY was never sampled.')
    print('SCCB chip ID (16-bit): 0x%04x %s'
          % (chip_id,
             'VALID MT9V034' if chip_id in (0x1324, 0x1311, 0x1313) else '(unexpected)'))
    if wr_att:
        print('SCCB writes: unlock=%u rowstart=%u colstart=%u rowsize=%u colsize=%u ctrl=%u'
              % (wr_unlock, wr_rs, wr_cs, wr_rsz, wr_csz, wr_ctrl))
        print('  read mode R0x0D: written=%u readback=0x%04x (want 0x000b)'
              % (wr_rm, rb_rm))
        print('  blanking/shutter: hblank=%u vblank=%u shutter=%u exposure=%u'
              % (wr_hb, wr_vb, wr_sht, wr_exp))
        print('  readback: hblank=%u shutter=%u' % (rb_hb, rb_sht))
        print('  ID after reset: ok=%u id=0x%04x' % (id_ok, id_after))
        print('  readback: row_size=0x%02x col_size=0x%02x' % (rb_rsz, rb_csz))
        if not id_ok:
            print('  The module never reported a datasheet chip ID after the')
            print('  soft reset, so the configuration block was skipped.')
    print('SCCB address scan: %u device(s) acknowledged, stuck_low=%u'
          % (scan_count, scan_stuck))
    if scan_count:
        print('  addrs: %s' % ', '.join('0x%02x' % a for a in scan_addrs[:scan_count]))
    else:
        print('  Nothing on the bus answers any 7-bit address.')
    print('COUNT_SEL sweep: hits=%u mask=0x%08x first=%s'
          % (sweep_hits, sweep_mask,
             'none' if sweep_first == 0xFFFFFFFF else str(sweep_first)))
    if sweep_first != 0xFFFFFFFF:
        print('  COUNT_SEL=%u is the encoding that makes counter 6 count PCLK.'
              % sweep_first)
    elif pclk == 0:
        print('  No COUNT_SEL encoding counts: either PCLK is absent at the')
        print('  pin, or counter 6 has no route from tr_one_cnt_in[6].')
    print('CPU polled P18: %u samples, %u kHz, distinct=%u min=0x%02x max=0x%02x transitions=%u'
          % (poll_n, poll_khz, poll_dist, poll_min, poll_max, poll_trans))
    if poll_khz and poll_khz < 6670:
        print('  The loop ran at %u kHz, slower than the 6670 kHz pixel clock,' % poll_khz)
        print('  so it aliased: the bytes are NOT consecutive pixels.')
    if poll_n == 0:
        print('  No samples were taken.')
    elif poll_trans < poll_n // 100:
        print('  Almost no transitions: the bus looks static or floating.')
    else:
        print('  The bus is changing on %u of %u sample pairs, so real data is'
              % (poll_trans, poll_n))
        print('  present. Without PCLK alignment the byte order is not known,')
        print('  so this proves activity, not a valid image.')
    print('PCLK edges counted over the 20 ms window: %u' % pclk)
    print('distinct byte values seen on P18: %u' % distinct)
    if pclk:
        print('=> P6.5 reaches TCPWM0 counter 6. The count-input route works.')
        if distinct > 1:
            print('   P18 is also toggling, so real pixel data is arriving.')
        else:
            print('   But P18 never changed, so the sensor is probably not streaming.')
    else:
        print('=> No PCLK edges. Either the camera is not streaming, or P6.5')
        print('   does not reach tr_one_cnt_in[6].')
        print('   Verify VSY toggles and that the camera is powered and configured.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
