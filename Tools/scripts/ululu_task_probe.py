#!/usr/bin/env python3
"""
Report where the running task is blocked, over SWD.

The Infineon HAL has no pyocd RTOS awareness, so the FreeRTOS TCB layout is
described here by hand (see modules/infineon/freertos/Source/tasks.c and
libraries/AP_HAL_Infineon/src/FreeRTOSConfig.h).

Why this exists: a boot marker that stops at
INFINEON_BOOT_MAIN_TASK_STARTED together with an advancing xTickCount means
the scheduler runs and the main task is blocked inside setup(). The saved
context on the task stack names the exact call site, which is far more useful
than a bare PC sampled from whichever task happened to be running.

Read only, the core keeps running.

AP_FLAKE8_CLEAN
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys

PROBE = '134244834153'
TARGET = 'cyt4bb7cee'

# FreeRTOSConfig.h for this board
CONFIG_MAX_TASK_NAME_LEN = 16
CONFIG_USE_TRACE_FACILITY = 1
CONFIG_USE_MUTEXES = 1
CONFIG_NUM_TLS_POINTERS = 5
CONFIG_USE_TASK_NOTIFICATIONS = 1
CONFIG_GENERATE_RUN_TIME_STATS = 1

FLASH_LO = 0x10000000
FLASH_HI = 0x10410000


def tcb_layout():
    """offsets into tskTCB for this configuration, in bytes"""
    fields = [('pxTopOfStack', 0x00)]
    off = 0x04
    # xStateListItem + xEventListItem: ListItem_t is 5 words each
    fields.append(('xStateListItem', off))
    off += 20
    fields.append(('xEventListItem', off))
    off += 20
    fields.append(('uxPriority', off))
    off += 4
    fields.append(('pxStack', off))
    off += 4
    fields.append(('pcTaskName', off))
    off += CONFIG_MAX_TASK_NAME_LEN
    # portSTACK_GROWTH is -1 and configRECORD_STACK_HIGH_ADDRESS is 0, so
    # there is no pxEndOfStack member
    if CONFIG_USE_TRACE_FACILITY:
        fields.append(('uxTCBNumber', off))
        off += 4
        fields.append(('uxTaskNumber', off))
        off += 4
    if CONFIG_USE_MUTEXES:
        fields.append(('uxBasePriority', off))
        off += 4
        fields.append(('uxMutexesHeld', off))
        off += 4
    if CONFIG_NUM_TLS_POINTERS > 0:
        fields.append(('pvThreadLocalStorage', off))
        off += 4 * CONFIG_NUM_TLS_POINTERS
    if CONFIG_USE_TASK_NOTIFICATIONS:
        fields.append(('ulNotifiedValue', off))
        off += 4
        fields.append(('ucNotifyState', off))
        off += 4
    return fields


def pyocd(cmds):
    return subprocess.run(
        ['pyocd', 'commander', '--connect', 'attach', '-u', PROBE,
         '-t', TARGET, '-f', '200k'] + cmds,
        capture_output=True, text=True, timeout=280).stdout


def read_words(addrs):
    cmds = []
    for a in addrs:
        cmds += ['-c', 'read32 0x%08x' % a]
    out = pyocd(cmds)
    return [int(x, 16) for x in
            re.findall(r'^[0-9a-f]{8}:\s+([0-9a-fA-F]{8})', out, re.M)]


def nm(binary, name=None):
    out = subprocess.run(['arm-none-eabi-nm', binary],
                         capture_output=True, text=True, timeout=180).stdout
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            syms[parts[2]] = int(parts[0], 16)
    return syms if name is None else syms[name]


def decode(binary, addrs):
    """addr2line for a list of addresses, in one call"""
    if not addrs:
        return []
    out = subprocess.run(
        ['arm-none-eabi-addr2line', '-f', '-C', '-e', binary] +
        ['0x%08x' % a for a in addrs],
        capture_output=True, text=True, timeout=180).stdout.splitlines()
    return [(out[i], out[i + 1]) for i in range(0, len(out) - 1, 2)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('binary', nargs='?',
                    default='build/UluluDriveDayun/bin/arducopter')
    ap.add_argument('--stack-words', type=int, default=64)
    args = ap.parse_args()

    syms = nm(args.binary)
    tick = read_words([syms['xTickCount']])[0]
    tcb = read_words([syms['pxCurrentTCB']])[0]
    print('xTickCount  = %u' % tick)
    print('pxCurrentTCB = 0x%08x' % tcb)

    layout = dict(tcb_layout())
    probe = [tcb + ofs for _, ofs in tcb_layout()
             if _ not in ('pcTaskName', 'pvThreadLocalStorage',
                          'ulNotifiedValue', 'ucNotifyState')]
    words = read_words(probe)

    name_addrs = [tcb + layout['pcTaskName'] + 4 * i for i in range(4)]
    name_raw = b''.join(w.to_bytes(4, 'little') for w in read_words(name_addrs))
    name = name_raw.split(b'\0')[0].decode('ascii', 'replace')

    print('\ncurrent TCB 0x%08x  name=%r' % (tcb, name))
    for (fname, _), v in zip([(f, o) for f, o in tcb_layout()
                              if f not in ('pcTaskName', 'pvThreadLocalStorage',
                                           'ulNotifiedValue', 'ucNotifyState')],
                             words):
        print('  %-20s 0x%08x' % (fname, v))

    top = read_words([tcb + layout['pxTopOfStack']])[0]

    # the saved context sits at pxTopOfStack: R0 R1 R2 R3 R12 LR PC xPSR
    frame = read_words([top + 4 * i for i in range(8)])
    print('\nsaved context at 0x%08x' % top)
    for i, label in enumerate(['R0', 'R1', 'R2', 'R3', 'R12', 'LR', 'PC', 'xPSR']):
        print('  %-5s 0x%08x' % (label, frame[i]))

    candidates = [v for v in frame[5:8] if FLASH_LO <= v < FLASH_HI]
    if candidates:
        print('\ndecoded:')
        for addr, (func, loc) in zip(candidates, decode(args.binary, candidates)):
            print('  0x%08x  %s  (%s)' % (addr, func, loc))

    # return addresses on the stack give the caller chain
    stack = read_words([top + 4 * i for i in range(args.stack_words)])
    rets = [v for v in stack if FLASH_LO <= v < FLASH_HI and v & 1]
    rets = [v & ~1 for v in dict.fromkeys(rets)]
    if rets:
        print('\nreturn addresses found on the stack (innermost first):')
        for addr, (func, loc) in zip(rets, decode(args.binary, rets)):
            print('  0x%08x  %s  (%s)' % (addr, func, loc))
    return 0


if __name__ == '__main__':
    sys.exit(main())
