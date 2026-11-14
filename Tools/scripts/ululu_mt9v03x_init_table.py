#!/usr/bin/env python3
"""Derive the SeekFree module's sensor init table by executing its own code.

`zf_device_config.a` in the reference tree ships `mt9v03x_sccb_set_config()`
as a closed object. Its arithmetic decides every register value for a given
frame configuration, so reading it out of a disassembly by hand would be a
re-derivation with room for error. This links that object against two stubs
(the only two SCCB primitives it imports), runs it under Unicorn with a
register-file model, and prints the register writes it performs, in order.

The module's protocol is visible in the object itself: a 16-bit register n is
written as its high byte at n followed by its low byte at 0xF0, and read as the
same pair. The stubs log every access, so the table below is the byte stream
the vendor code would put on SCCB, not an interpretation of it.

Usage (needs unicorn; any throwaway venv is fine):

    python3 -m venv /tmp/uni && /tmp/uni/bin/pip install unicorn
    /tmp/uni/bin/python Tools/scripts/ululu_mt9v03x_init_table.py \
        --object <reference>/libraries/zf_device/zf_device_config.a \
        --cols 188 --rows 120 --fps 50 --exposure 400 --gain 32
"""

from __future__ import annotations

import argparse
import os
import struct
import subprocess
import sys
import tempfile

TEXT_BASE = 0x20000000
STACK_TOP = 0x200F_F000
BUFFER = 0x200E_0000
SENTINEL = 0x2008_0000


def build_harness(archive, workdir):
    """Link the closed object with SCCB stubs; return the ELF path."""
    os.makedirs(workdir, exist_ok=True)
    stubs = os.path.join(workdir, 'stubs.c')
    with open(stubs, 'w', encoding='utf-8') as handle:
        handle.write(STUBS)
    linker = os.path.join(workdir, 'link.ld')
    with open(linker, 'w', encoding='utf-8') as handle:
        handle.write(LINKER)
    obj = os.path.join(workdir, 'zf_device_config_mt9v03x.o')
    subprocess.run(['arm-none-eabi-ar', 'x', archive, 'zf_device_config_mt9v03x.o'],
                   cwd=workdir, check=True)
    subprocess.run(['arm-none-eabi-gcc', '-mthumb', '-mcpu=cortex-m7', '-O1',
                    '-ffreestanding', '-nostdlib', '-c', stubs, '-o',
                    os.path.join(workdir, 'stubs.o')], check=True)
    elf = os.path.join(workdir, 'run.elf')
    subprocess.run(['arm-none-eabi-ld', '-T', linker,
                    os.path.join(workdir, 'stubs.o'), obj, '-o', elf],
                   check=True, capture_output=True, text=True)
    return elf


def symbols(elf):
    out = subprocess.run(['arm-none-eabi-nm', elf], capture_output=True,
                         text=True, check=True).stdout
    found = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 3:
            found[parts[2]] = int(parts[0], 16)
    return found


def segments(elf):
    image = open(elf, 'rb').read()
    phoff, = struct.unpack_from('<I', image, 0x1c)
    phentsize, phnum = struct.unpack_from('<HH', image, 0x2a)
    out = []
    for i in range(phnum):
        off = phoff + i * phentsize
        p_type, p_offset, _vaddr, p_paddr, p_filesz, _memsz, _flags, _align = \
            struct.unpack_from('<IIIIIIII', image, off)
        if p_type == 1 and p_filesz:
            out.append((p_paddr, image[p_offset:p_offset + p_filesz]))
    return out


def run(elf, config, chip_id=0x1324):
    try:
        import unicorn
    except ImportError:
        raise SystemExit('this script needs unicorn: python3 -m venv /tmp/uni && '
                         '/tmp/uni/bin/pip install unicorn, then run it with '
                         '/tmp/uni/bin/python')

    sym = symbols(elf)
    uc = unicorn.Uc(unicorn.UC_ARCH_ARM, unicorn.UC_MODE_THUMB)
    uc.mem_map(0x20000000, 0x100000)
    for addr, data in segments(elf):
        uc.mem_write(addr, data)
    uc.mem_write(BUFFER, struct.pack('<20h', *[v for pair in config for v in pair]))
    # The object reads the chip ID through the same protocol before it writes.
    uc.mem_write(sym['reg_hi'], bytes([chip_id >> 8]))
    uc.mem_write(sym['reg_lo'], bytes([chip_id & 0xFF]))
    uc.reg_write(unicorn.arm_const.UC_ARM_REG_SP, STACK_TOP)
    uc.reg_write(unicorn.arm_const.UC_ARM_REG_R0, BUFFER)
    uc.reg_write(unicorn.arm_const.UC_ARM_REG_LR, SENTINEL | 1)
    uc.emu_start(sym['mt9v03x_sccb_set_config'] | 1, SENTINEL, count=2000000)

    count, = struct.unpack('<I', uc.mem_read(sym['log_n'], 4))
    log = []
    for i in range(count):
        reg, = struct.unpack('<B', uc.mem_read(sym['log_reg'] + i, 1))
        val, = struct.unpack('<B', uc.mem_read(sym['log_val'] + i, 1))
        is_read, = struct.unpack('<B', uc.mem_read(sym['log_is_read'] + i, 1))
        log.append((reg, val, bool(is_read)))
    return log


def as_register_writes(log):
    """Fold the byte stream back into 16-bit register writes."""
    out = []
    pending = None
    for reg, val, is_read in log:
        if is_read:
            continue
        if reg == 0xF0 and pending is not None:
            out.append((pending, (pending_value << 8) | val))
            pending = None
            continue
        if pending is not None:
            out.append((pending, pending_value << 8))
        pending = reg
        pending_value = val
    if pending is not None:
        out.append((pending, pending_value << 8))
    return out


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--object', required=True,
                        help='path to zf_device_config.a from the reference tree')
    parser.add_argument('--cols', type=int, default=188)
    parser.add_argument('--rows', type=int, default=120)
    parser.add_argument('--fps', type=int, default=50)
    parser.add_argument('--exposure', type=int, default=400)
    parser.add_argument('--gain', type=int, default=32)
    parser.add_argument('--auto-exposure', type=int, default=0)
    parser.add_argument('--pclk-mode', type=int, default=0)
    parser.add_argument('--lr-offset', type=int, default=0)
    parser.add_argument('--ud-offset', type=int, default=0)
    parser.add_argument('--raw', action='store_true', help='print every SCCB byte access')
    parser.add_argument('--workdir', default=None, help='keep the harness here')
    args = parser.parse_args()

    # Command indices from zf_device_mt9v03x.h; INIT is 0 and carries no value.
    config = [
        (0, 0),
        (1, args.auto_exposure),
        (2, args.exposure),
        (3, args.fps),
        (4, args.cols),
        (5, args.rows),
        (6, args.lr_offset),
        (7, args.ud_offset),
        (8, args.gain),
        (9, args.pclk_mode),
    ]
    with tempfile.TemporaryDirectory() as workdir:
        elf = build_harness(args.object, workdir)
        if args.workdir:
            keep = args.workdir
            os.makedirs(keep, exist_ok=True)
            elf = build_harness(args.object, keep)
        log = run(elf, config)
    if args.raw:
        for reg, val, is_read in log:
            print('%s 0x%02X 0x%02X' % ('R' if is_read else 'W', reg, val))
    writes = as_register_writes(log)
    print('# %ux%u requested, fps %u, exposure %u, gain %u, auto-exposure %u, pclk mode %u'
          % (args.cols, args.rows, args.fps, args.exposure, args.gain,
             args.auto_exposure, args.pclk_mode))
    for index, (reg, value) in enumerate(writes):
        print('%2u  0x%02X  0x%04X' % (index, reg, value))
    return 0


STUBS = r'''
#include <stdint.h>

typedef struct { uint32_t opaque[8]; } soft_iic_info_struct;

#define LOGMAX 8192

uint32_t log_n;
uint8_t log_reg[LOGMAX];
uint8_t log_val[LOGMAX];
uint8_t log_is_read[LOGMAX];

/*
  The module's register file as the protocol actually behaves: a 16-bit
  register n is addressed by its high byte at n and its low byte at 0xF0, and
  0xF0 is an alias to whichever register was touched last, not a register of
  its own. Modelling 0xF0 as a plain byte makes the chip-ID read fail, which is
  how this model was corrected.
 */
uint8_t reg_hi[256];
uint8_t reg_lo[256];
uint8_t last_reg;

void soft_iic_sccb_write_register(soft_iic_info_struct *obj, const uint8_t reg, uint8_t data)
{
    (void)obj;
    uint32_t n = log_n;
    if (n < LOGMAX) {
        log_reg[n] = reg;
        log_val[n] = data;
        log_is_read[n] = 0;
        log_n = n + 1;
    }
    if (reg == 0xF0) {
        reg_lo[last_reg] = data;
    } else {
        last_reg = reg;
        reg_hi[reg] = data;
    }
}

uint8_t soft_iic_sccb_read_register(soft_iic_info_struct *obj, const uint8_t reg)
{
    (void)obj;
    uint32_t n = log_n;
    if (n < LOGMAX) {
        log_reg[n] = reg;
        log_val[n] = 0;
        log_is_read[n] = 1;
        log_n = n + 1;
    }
    uint8_t value;
    if (reg == 0xF0) {
        value = reg_lo[last_reg];
    } else {
        last_reg = reg;
        value = reg_hi[reg];
    }
    if (n < LOGMAX) {
        log_val[n] = value;
    }
    return value;
}
'''

LINKER = '''
MEMORY
{
  ram (rwx) : ORIGIN = 0x20000000, LENGTH = 0x000E0000
}
SECTIONS
{
  .text : { *(.text*) } > ram
  .rodata : { *(.rodata*) } > ram
  .data : { *(.data*) } > ram
  .bss : { *(.bss*) *(COMMON) } > ram
}
'''


if __name__ == '__main__':
    sys.exit(main())
