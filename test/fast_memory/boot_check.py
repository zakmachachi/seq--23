# Fast memory (daisy-kick/kick_flash.lds): boots the real kick firmware image
# in an emulator the way the chip does. Only flash is loaded; the firmware's
# own start-up has to fill the RAMs. It runs from reset to main(), checks that
# the ITCM and DTCM then hold what flash holds, and calls the real
# AudioCallback (linked in the ITCM) for 12000 blocks with a kick.
#
# It does not model the chip's timing, its caches or its interrupts.
#
#   python3 -m venv /tmp/fm && /tmp/fm/bin/pip install unicorn pyelftools
#   make -C daisy-kick ...   (see daisy-kick/README.md)
#   /tmp/fm/bin/python test/fast_memory/boot_check.py daisy-kick/build/midi_oled_monitor.elf
#
# The emulator's Cortex-M models have no double-precision FPU, so the image
# runs on its ARMv8 AArch32 model in Thumb state: the same instructions.
import sys, struct
from unicorn import *
from unicorn.arm_const import *
from elftools.elf.elffile import ELFFile
path = sys.argv[1]
elf = ELFFile(open(path, 'rb'))
sym = {s.name: s['st_value'] for s in elf.get_section_by_name('.symtab').iter_symbols() if s.name}
uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB); uc.ctl_set_cpu_model(UC_CPU_ARM_MAX)
for base, size in [(0, 0x10000), (0x08000000, 0x20000), (0x20000000, 0x20000), (0x24000000, 0x80000),
                   (0x30000000, 0x48000), (0x38000000, 0x10000), (0x38800000, 0x1000),
                   (0x40000000, 0x20000000), (0xC0000000, 0x4000000), (0xE0000000, 0x100000), (0xF0000000, 0x1000)]:
    uc.mem_map(base, size)
flash = bytearray(b'\xff' * 0x20000)
for seg in elf.iter_segments():
    if seg['p_type'] == 'PT_LOAD' and seg['p_filesz']:
        off = seg['p_paddr'] - 0x08000000
        assert 0 <= off and off + seg['p_filesz'] <= 0x20000, hex(seg['p_paddr'])
        flash[off:off + seg['p_filesz']] = seg.data()
uc.mem_write(0x08000000, bytes(flash))
sp, pc = struct.unpack('<II', flash[:8])
uc.reg_write(UC_ARM_REG_C1_C0_2, uc.reg_read(UC_ARM_REG_C1_C0_2) | (0xF << 20))
uc.reg_write(UC_ARM_REG_FPEXC, 0x40000000)
uc.reg_write(UC_ARM_REG_SP, sp)
state = {'n': 0, 'fast': 0, 'cyc': 0}
def on_block(uc, addr, size, _):
    state['n'] += 1
    if addr < 0x10000: state['fast'] += 1
uc.hook_add(UC_HOOK_BLOCK, on_block)
def on_dwt(uc, access, addr, size, value, _):
    state['cyc'] += 500; uc.mem_write(0xE0001004, struct.pack('<I', state['cyc'] & 0xFFFFFFFF))
uc.hook_add(UC_HOOK_MEM_READ, on_dwt, begin=0xE0001004, end=0xE0001007)
main = sym['main'] & ~1
def run(start, until, limit=400_000_000):
    try: uc.emu_start(start | 1, until, count=limit)
    except UcError as e:
        print('FAIL  emulation stopped:', e, 'pc=%08x lr=%08x' % (uc.reg_read(UC_ARM_REG_PC), uc.reg_read(UC_ARM_REG_LR))); sys.exit(1)
    return uc.reg_read(UC_ARM_REG_PC)
# Before the start-up code has run, the ITCM is empty.
assert uc.mem_read(sym['_sfast_text'], 64) == bytes(64)
at = run(pc & ~1, main)
ok = at == main
print(('PASS' if ok else 'FAIL') + '  reset to main(): arrived at %08x (main is %08x), %d code blocks run, %d of them from the ITCM (the static constructors)' % (at, main, state['n'], state['fast']))
if not ok: sys.exit(1)
def same(run_start, run_end, load):
    n = sym[run_end] - sym[run_start]
    return n, uc.mem_read(sym[run_start], n) == bytes(flash[sym[load] - 0x08000000: sym[load] - 0x08000000 + n])
n, a = same('_sfast_text', '_efast_text', '_sifast_text'); m, b = same('_sfast_rodata', '_efast_rodata', '_sifast_rodata')
print(('PASS' if a and b else 'FAIL') + '  at main() the ITCM holds the %d bytes of code and the DTCM the %d bytes of tables, byte for byte as stored in flash' % (n, m))
if not (a and b): sys.exit(1)
# Call the real functions. Arguments in r0..r2, return to a parking address.
PARK = 0xF0000100
def call(name, *args):
    for r, v in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2), args): uc.reg_write(r, v)
    uc.reg_write(UC_ARM_REG_LR, PARK | 1); uc.reg_write(UC_ARM_REG_SP, sp - 0x400)
    return run(sym[name] & ~1, PARK)
call('_ZL18ResetAudioDspStatev')
BUF = 0x38000000   # scratch: in[2] pointers, out[2] pointers, 4 buffers of 2 floats
uc.mem_write(BUF, struct.pack('<8I', BUF + 0x40, BUF + 0x48, BUF + 0x50, BUF + 0x58, 0, 0, 0, 0))
peak = 0.0; bad = 0; n0 = state['n']; f0 = state['fast']
for block in range(12000):
    if block == 2000 and '_ZL20kick_trigger_pending' in sym: uc.mem_write(sym['_ZL20kick_trigger_pending'], b'\x01')
    uc.mem_write(BUF + 0x40, struct.pack('<4f', 0.1, -0.1, 0.05, -0.05))
    call('_ZL13AudioCallbackPKPKfPPfj', BUF, BUF + 8, 2)
    for v in struct.unpack('<4f', uc.mem_read(BUF + 0x50, 16)):
        if v != v or abs(v) > 1.0: bad += 1
        peak = max(peak, abs(v))
ok = bad == 0 and peak > 0.01
print(('PASS' if ok else 'FAIL') + '  the real audio callback, run from the ITCM for 12000 blocks with a kick: %d bad samples, peak %.3f; %d%% of the code blocks it ran were in the ITCM'
      % (bad, peak, 100 * (state['fast'] - f0) // max(1, state['n'] - n0)))
sys.exit(0 if ok else 1)
