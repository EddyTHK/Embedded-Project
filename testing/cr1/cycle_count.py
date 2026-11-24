#!/usr/bin/env python3
"""CR1 timing evidence: run firmware functions instruction by instruction.

Loads the real RP2040 firmware ELF (or the CR1 harness ELF), calls one
function at a time in a Cortex-M0+ emulator (Unicorn), and reports:
  * instructions executed,
  * estimated Cortex-M0+ cycles (ARMv6-M timing: 1 cycle per instruction,
    loads/stores 2, LDM/STM/PUSH/POP 1+N, taken branches 2, BL 3,
    BX/BLX 2, POP {..,pc} 3+N; single-cycle multiplier on RP2040),
  * time at 125 MHz (the clock set in kernel/sysdepend/pico_rp2040/cpu_clock.c),
  * instructions executed with interrupts masked (PRIMASK = 1), i.e. the
    length of each critical section.
Flash wait states / XIP cache misses are NOT modelled: figures assume the
code is in the XIP cache, so they are lower bounds for a cold first call.

usage: cycle_count.py <elf> <case> [<case> ...]
cases are defined in CASES below.
"""
import struct
import sys

from capstone import Cs, CS_ARCH_ARM, CS_MODE_THUMB, CS_MODE_MCLASS
from elftools.elf.elffile import ELFFile
from unicorn import Uc, UC_ARCH_ARM, UC_MODE_THUMB, UC_MODE_MCLASS, UC_HOOK_CODE
from unicorn.arm_const import (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2,
                               UC_ARM_REG_R3, UC_ARM_REG_SP, UC_ARM_REG_LR,
                               UC_ARM_REG_PC, UC_ARM_REG_PRIMASK)

CLOCK_HZ = 125_000_000
FLASH, FLASH_SIZE = 0x10000000, 0x00400000
RAM, RAM_SIZE = 0x20000000, 0x00042000
SCRATCH = 0x20040000              # inputs/outputs for the call under test
STACK_TOP = 0x20041F00
RETURN = 0x0FFFFFF0               # LR target: stop when reached


def load(path):
    with open(path, 'rb') as f:
        elf = ELFFile(f)
        segs = [(s['p_vaddr'], s.data()) for s in elf.iter_segments()
                if s['p_type'] == 'PT_LOAD' and s['p_filesz'] > 0]
        syms = {}
        for sec in elf.iter_sections():
            if sec.name == '.symtab':
                for s in sec.iter_symbols():
                    if s['st_info']['type'] in ('STT_FUNC', 'STT_OBJECT'):
                        syms[s.name] = (s['st_value'] & ~1, s['st_size'])
    return segs, syms


def cycles(insn, taken):
    m = insn.mnemonic.split('.')[0]
    ops = insn.op_str
    if m in ('ldm', 'ldmia', 'stm', 'stmia', 'push'):
        return 1 + ops.count(',') + 1
    if m == 'pop':
        n = ops.count(',') + 1
        return (3 + n) if 'pc' in ops else (1 + n)
    if m.startswith('ldr') or m.startswith('str'):
        return 2
    if m == 'bl':
        return 3
    if m in ('bx', 'blx'):
        return 2
    if m.startswith('b') and m not in ('bic', 'bics'):
        return 2 if taken else 1
    if m in ('cpsid', 'cpsie', 'msr', 'mrs', 'dsb', 'dmb', 'isb'):
        return 1 if m.startswith('cps') else (4 if m in ('dsb', 'dmb', 'isb') else 3 if m == 'msr' else 3)
    return 1


def run(segs, syms, func, args, scratch=b''):
    uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
    uc.mem_map(FLASH, FLASH_SIZE)
    uc.mem_map(RAM, RAM_SIZE)
    uc.mem_map(RETURN & ~0xFFF, 0x1000)
    for addr, data in segs:
        uc.mem_write(addr, data)
    if scratch:
        uc.mem_write(SCRATCH, scratch)
    md = Cs(CS_ARCH_ARM, CS_MODE_THUMB | CS_MODE_MCLASS)
    md.detail = False
    st = {'n': 0, 'cyc': 0, 'masked_n': 0, 'masked_cyc': 0, 'max_masked': 0,
          'cur_masked': 0, 'prev': None}

    def account(prev, next_pc):
        insn, was_masked = prev
        taken = next_pc != insn.address + insn.size
        c = cycles(insn, taken)
        st['n'] += 1
        st['cyc'] += c
        if was_masked:
            st['masked_n'] += 1
            st['masked_cyc'] += c
            st['cur_masked'] += c
            st['max_masked'] = max(st['max_masked'], st['cur_masked'])
        else:
            st['cur_masked'] = 0

    def hook(uc_, address, size, _):
        if st['prev'] is not None:
            account(st['prev'], address)
        code = bytes(uc_.mem_read(address, size))
        insn = next(md.disasm(code, address), None)
        masked = uc_.reg_read(UC_ARM_REG_PRIMASK) & 1
        st['prev'] = (insn, masked)

    uc.hook_add(UC_HOOK_CODE, hook)
    regs = [UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3]
    for r, v in zip(regs, args):
        uc.reg_write(r, v)
    uc.reg_write(UC_ARM_REG_SP, STACK_TOP)
    uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
    uc.reg_write(UC_ARM_REG_PRIMASK, 0)
    addr = syms[func][0]
    uc.emu_start(addr | 1, RETURN, count=2_000_000)
    if st['prev'] is not None:
        account(st['prev'], RETURN)
    return st, uc.reg_read(UC_ARM_REG_R0), uc


# A telemetry sample is passed as raw bytes: all-0x00 is the best case for
# the bit loop (no bits set), all-0xFF the worst case (every bit set, every
# field saturated). Real frames lie in between.
SAMPLE_BYTES = 64
OUT = SCRATCH + 0x100


def case_telem(segs, syms, fill):
    st, r0, uc = run(segs, syms, 'telem_encode',
                     [SCRATCH, OUT, 32], bytes([fill]) * SAMPLE_BYTES)
    return st, 'returned %d bytes' % r0


def case_heartbeat(segs, syms, fill):
    st, r0, uc = run(segs, syms, 'heartbeat_encode',
                     [SCRATCH, OUT, 32], bytes([fill]) * SAMPLE_BYTES)
    return st, 'returned %d bytes' % r0


def case_command_decode(segs, syms, _):
    frame = bytes([0x23, 0x2A, 0x80])   # v1, type 3 (COMMAND), seq 42, cmd 4
    st, r0, uc = run(segs, syms, 'command_decode', [SCRATCH, 3, OUT], frame)
    return st, 'valid=%d' % (r0 & 0xFF)


def case_bridge_state(segs, syms, _):
    # car_net_bridge_state(comms, loss): car_atomic_write_field + clear + set
    st, _, uc = run(segs, syms, 'car_net_bridge_state', [3, 0x1800])
    return st, 'shared status word updated'


def case_map_apply(segs, syms, _):
    st, r0, uc = run(segs, syms, 'car_net_bridge_set_barcode_map', [SCRATCH],
                     b'QHMX')
    return st, 'applied=%d' % r0


def case_ring_push(segs, syms, _):
    st, _, uc = run(segs, syms, 'telem_ring_push', [0, SCRATCH, 21],
                    bytes(range(21)))
    return st, 'frame queued'


def case_obs_pack(segs, syms, _):
    # obs_result_t with every field at an extreme (forces saturation paths)
    st, _, uc = run(segs, syms, 'obs_result_pack', [SCRATCH, OUT],
                    bytes([0xFF]) * 32)
    return st, 'scan result packed (3 words)'


def case_obs_unpack(segs, syms, _):
    st, _, uc = run(segs, syms, 'obs_result_unpack', [SCRATCH, OUT],
                    bytes([0xFF]) * 12)
    return st, 'scan result unpacked'


def case_scan_read(segs, syms, _):
    # seqlock read with no writer active (sequence even): one pass
    st, _, uc = run(segs, syms, 'obstacle_scan_result', [OUT])
    return st, 'consistent copy read'


def case_legacy_json(segs, syms, _):
    st, r0, uc = run(segs, syms, 'legacy_telemetry_json', [OUT, 256])
    return st, 'returned %d bytes' % r0


CASES = {
    'telem_encode_best': (case_telem, 0x00),
    'telem_encode_worst': (case_telem, 0xFF),
    'heartbeat_encode_worst': (case_heartbeat, 0xFF),
    'command_decode': (case_command_decode, None),
    'atomic_status_update': (case_bridge_state, None),
    'barcode_map_apply': (case_map_apply, None),
    'telem_ring_push': (case_ring_push, None),
    'obs_result_pack': (case_obs_pack, None),
    'obs_result_unpack': (case_obs_unpack, None),
    'obstacle_scan_result': (case_scan_read, None),
    'legacy_json_encode': (case_legacy_json, None),
}


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        sys.exit(2)
    segs, syms = load(sys.argv[1])
    print('%-24s %8s %8s %9s %10s %12s  %s' % ('case', 'instr', 'cycles', 'us@125MHz',
                                            'masked_cyc', 'max_crit_us', 'result'))
    for name in sys.argv[2:]:
        fn, arg = CASES[name]
        st, note = fn(segs, syms, arg)
        print('%-24s %8d %8d %9.2f %10d %12.3f  %s' % (
            name, st['n'], st['cyc'], st['cyc'] * 1e6 / CLOCK_HZ,
            st['masked_cyc'], st['max_masked'] * 1e6 / CLOCK_HZ, note))


if __name__ == '__main__':
    main()
