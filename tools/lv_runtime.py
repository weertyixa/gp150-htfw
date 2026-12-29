#!/usr/bin/env python3
"""lv_runtime.py - the interface's memory as it is after boot, not as it is filed.

Reading the screen builders statically gets the geometry, because geometry is
immediates. It does not get the colours, the fonts or the words, and the reason
is one level down: the builders ask for them by number -

    movs r0,#2 ; bl get_colour ; ... bl set_style_bg_color
    movs r0,#5 ; bl get_font   ; ... bl set_style_text_font
    movs r0,#72; bl get_string ; ... bl label_set_text_fmt(obj, "%s", r0)

and the tables those getters index are not in the file as tables. They are
initialised data, and the SDRAM half of section b starts with ARM's own
`__scatterload`: a region table at 0x80000034 that copies, **decompresses** and
zeroes the RW regions before `main`. The palette, the per-language font table
and the per-language string table all come out of a compressed region.

So this runs that loader. Unicorn executes the firmware's own `__scatterload`
over the image - nothing is re-implemented, the decompressor included - and
afterwards the getters can simply be called: `call(get_colour, 2)` returns the
same RGB565 value the pedal gets. The region table is also read statically,
because it says where each block really lives at run time: the artwork past
0x8025C874 is copied to 0x82000000, and what is left behind is zeroed as .bss.

Unicorn is optional. Without it `Runtime.ok` is False and callers fall back to
what the static reading gives them.
"""

import struct

SD = 0x80000000

try:                                                     # pragma: no cover
    import unicorn as _uc
    from unicorn import arm_const as _A
except Exception:                                        # noqa: BLE001
    _uc = None


def regions(img):
    """The scatter-load table: [(load, exec, size, kind)].

    kind is 'copy', 'zero', 'unpack' or 'root' (the execute-in-place region
    that the table lists first). Handlers are told apart by what they do: the
    zero-filler starts with four `movs rN,#0`, the copier with a load-multiple;
    anything else that moves data is the decompressor.
    """
    try:
        rel0, rel1 = struct.unpack_from('<2I', img.read(SD + 0x34, 8))
    except Exception:                                     # noqa: BLE001
        return []
    base = SD + 0x34
    t0, t1 = base + rel0, base + rel1
    if not (t0 < t1 <= t0 + 16 * 64):
        return []
    out = []
    for a in range(t0, t1, 16):
        load, ex, size, h = struct.unpack('<4I', img.read(a, 16))
        h &= ~1
        head = img.read(h, 8) if SD <= h < SD + img.sd_len - 8 else b''
        if load == ex:
            kind = 'root' if load == SD else 'zero' if head[:8] == bytes.fromhex('0023002400250026') else 'root'
        elif head[:8] == bytes.fromhex('0023002400250026'):
            kind = 'zero'
        elif head[:2] == bytes.fromhex('103a'):          # subs r2,#16 - the copier
            kind = 'copy'
        else:
            kind = 'unpack'
        out.append((load, ex, size, kind))
    return out


def new_cpu():
    """A Cortex-M7, which is what the RT1064 is.

    The model matters: Unicorn's M-class mode is a Cortex-M33 whatever model
    is asked for, and the M33's FPU is single precision only. The interface
    formats a float with `vcvt.f64.f32` on the Looper and Global EQ screens,
    and on an M33 that is an invalid instruction. Asking for the M7 without the
    M-class flag gives the real core, double-precision FPU included."""
    try:
        mu = _uc.Uc(_uc.UC_ARCH_ARM, _uc.UC_MODE_THUMB)
        mu.ctl_set_cpu_model(_A.UC_CPU_ARM_CORTEX_M7)
        return mu
    except Exception:                                     # noqa: BLE001
        return _uc.Uc(_uc.UC_ARCH_ARM, _uc.UC_MODE_THUMB | _uc.UC_MODE_MCLASS)


def runtime_of(img, addr, regs=None):
    """Where an address in the SDRAM file image ends up after boot."""
    for load, ex, size, kind in (regs if regs is not None else regions(img)):
        if kind == 'copy' and load <= addr < load + size:
            return ex + (addr - load)
    return addr


class Runtime(object):
    """The interface after `__scatterload`, with its functions callable."""

    STOP = 0x0000FFF0                  # a return address nothing else uses

    def __init__(self, img):
        self.img = img
        self.regs = regions(img)
        self.ok = False
        self.error = None
        self._cache = {}
        if _uc is None:
            self.error = 'unicorn is not installed'
            return
        try:
            self._boot()
            self.ok = True
        except Exception as e:                            # noqa: BLE001
            self.error = str(e)

    def _boot(self):
        img = self.img
        mu = new_cpu()
        mu.mem_map(0x00000000, 0x80000)                   # ITCM
        mu.mem_write(0, bytes(img.body[img.itcm_off:img.itcm_off + img.itcm_len]))
        mu.mem_map(0x20000000, 0x80000)                   # DTCM
        mu.mem_map(0x20200000, 0x100000)                  # OCRAM
        mu.mem_map(SD, 0x4000000)                         # SDRAM, 64 MB
        mu.mem_write(SD, bytes(img.body[img.sd_off:img.sd_off + img.sd_len]))
        # the loop at 0x80000008 walks the region table and ends in a call to
        # the C library entry; stop there, before anything touches hardware
        entry = struct.unpack_from('<H', img.read(SD + 4, 2))[0]
        stop = self._bl_target(SD + 4)
        mu.reg_write(_A.UC_ARM_REG_SP, 0x20008000)
        mu.emu_start((SD + 8) | 1, stop, count=400000000)
        self.mu = mu
        del entry

    def _bl_target(self, at):
        w1, w2 = struct.unpack('<2H', self.img.read(at, 4))
        s = (w1 >> 10) & 1
        j1, j2 = (w2 >> 13) & 1, (w2 >> 11) & 1
        off = (s << 24) | ((1 - (j1 ^ s)) << 23) | ((1 - (j2 ^ s)) << 22) | \
              ((w1 & 0x3FF) << 12) | ((w2 & 0x7FF) << 1)
        if s:
            off -= 1 << 25
        return at + 4 + off

    def call(self, fn, *args):
        """Run one function with up to four integer arguments; r0 comes back.
        Getters are pure lookups, so a small instruction budget is plenty and
        anything that wanders off into a peripheral is stopped, not trusted."""
        key = (fn,) + tuple(args)
        if key in self._cache:
            return self._cache[key]
        if not self.ok:
            return None
        mu = self.mu
        regs = (_A.UC_ARM_REG_R0, _A.UC_ARM_REG_R1, _A.UC_ARM_REG_R2, _A.UC_ARM_REG_R3)
        for r, v in zip(regs, args):
            mu.reg_write(r, v & 0xFFFFFFFF)
        mu.reg_write(_A.UC_ARM_REG_SP, 0x20007000)
        mu.reg_write(_A.UC_ARM_REG_LR, self.STOP | 1)
        try:
            mu.emu_start(fn | 1, self.STOP, count=20000)
            pc = mu.reg_read(_A.UC_ARM_REG_PC)
            val = mu.reg_read(_A.UC_ARM_REG_R0) if (pc & ~1) == self.STOP else None
        except Exception:                                 # noqa: BLE001
            val = None
        self._cache[key] = val
        return val

    def read(self, addr, n):
        if not self.ok:
            return None
        try:
            return bytes(self.mu.mem_read(addr, n))
        except Exception:                                 # noqa: BLE001
            return None

    def u32(self, addr):
        b = self.read(addr, 4)
        return None if b is None else struct.unpack('<I', b)[0]

    def cstr(self, addr, limit=160):
        """A NUL-terminated UTF-8 string at a run-time address, or None."""
        b = self.read(addr, limit)
        if not b:
            return None
        e = b.find(b'\0')
        if e < 0:
            return None
        try:
            s = b[:e].decode('utf-8')
        except UnicodeDecodeError:
            return None
        if any(ord(c) < 32 and c not in '\n' for c in s):
            return None
        return s
