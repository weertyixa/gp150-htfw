#!/usr/bin/env python3
"""lv_emu.py - the pedal's screens, drawn by the pedal's own code.

`lv_screen.py` reads a screen out of the instructions that build it, and gets
the frame right and the paint mostly wrong: widgets made in loops, captions
assembled at run time, alternative views stacked in one place and colours set
by the application are all out of reach of a static reading. This does not
read the builders. It runs them.

`lv_runtime.py` already executes the firmware's own `__scatterload`. From there
the interface starts the way it starts on the pedal:

* **ui_init** runs as it is - `lv_init`, the display port, the screen manager
  and the fifteen registrations - up to the point where it would switch to the
  first screen. The LCD bring-up in the display port sits in a delay loop that
  waits for SysTick, so the handler from the vector table is called between
  slices of execution, which is what the timer interrupt would have done;
* **the screen switch** the application uses is then called with any screen
  id, and the screen's own handler builds its widgets;
* **LVGL's refresh timer** draws the frame, and the display driver's
  `flush_cb` - which on the pedal pushes pixels to the panel - is replaced by
  a hook that copies them out.

What comes back is the device's frame, byte for byte the RGB565 LVGL rendered,
in the device's fonts, with the device's layout engine, alignment and styles.
The core is a Cortex-M7: the M-class default in Unicorn is an M33, whose FPU
has no double precision, and two screens format floats through `vcvt.f64`.

**Layers.** Every widget also comes back as its own picture. The refresh is
run twice more; each time, on `LV_EVENT_DRAW_MAIN_BEGIN` the widget's area of
the draw buffer is filled with black (then white), and on `DRAW_MAIN_END` it is
read back. What the widget drew over black and over white gives its colour and
its alpha - the widget alone, without its children, which have not been drawn
yet. LVGL's cover check, which skips anything hidden behind an opaque child, is
switched off for those passes so that every widget draws.

**Which number moves what.** While a screen is built, every call that sets a
widget's x, y, width or height is caught with the object it is about and the
call chain it came through, read off the stack. `lv_trace.py` then follows that
chain statically, outermost first, so a coordinate passed into a helper is
followed back to the immediate its caller loaded - and it counts only if that
immediate holds exactly the value the call received. So every editable number
here is one the running firmware was seen to use for that widget.

Everything is found in the image rather than written down here: the screen
registrar and the switch (ITCM code that indexes the same table), SysTick from
the vector table, `lv_event_send` from the three consecutive DRAW_MAIN events it
is sent in `lv_obj_redraw`, the object constructor from the shape every
`lv_xxx_create` shares, and the display, its driver and its refresh timer from
LVGL's own structures in memory once ui_init has run.

    lv_emu.py list   <fw.bin>
    lv_emu.py shot   <fw.bin> --screen ID -o shot.png [--scale 2]
    lv_emu.py layers <fw.bin> --screen ID -o dir
"""

import bisect
import collections
import ctypes
import json
import os
import struct
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import lv_runtime                                         # noqa: E402
import lv_trace                                           # noqa: E402
import thumb_imm                                          # noqa: E402

try:                                                      # pragma: no cover
    import unicorn as _uc
    from unicorn import arm_const as _A
except Exception:                                         # noqa: BLE001
    _uc = None

try:                                                      # pragma: no cover
    import numpy as _np
except Exception:                                         # noqa: BLE001
    _np = None

SD = 0x80000000
CODE_LEN = 0x60000                 # the interface code; past it is data
W, H = 320, 240
STOP = 0x0000FFF0                  # a return address nothing else uses
STACK = 0x20070000

# LVGL v8.3 event codes, as lv_obj_redraw sends them
EV_COVER_CHECK = 18
EV_DRAW_MAIN_BEGIN, EV_DRAW_MAIN, EV_DRAW_MAIN_END = 20, 21, 22
EV_DRAW_POST_BEGIN, EV_DRAW_POST, EV_DRAW_POST_END = 23, 24, 25

# style properties that place a widget, by LVGL number
P_W, P_H, P_X, P_Y = 1, 4, 7, 8
GEO = {P_X: 'x', P_Y: 'y', P_W: 'w', P_H: 'h'}

# lv_obj_t, v8.3 with user data
O_CLASS, O_PARENT, O_SPEC, O_COORDS, O_FLAGS, O_EXT = 0x00, 0x04, 0x08, 0x14, 0x1C, 0x24
FLAG_HIDDEN = 1 << 0

LV_PCT_BASE, LV_SIZE_CONTENT = 0x2000, 0x2000 | 2001


class EmuError(Exception):
    pass


def _s16(v):
    v &= 0xFFFF
    return v - 0x10000 if v & 0x8000 else v


def _s32(v):
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & 0x80000000 else v


# --------------------------------------------------------------------------
# what the image names for itself
# --------------------------------------------------------------------------

class Symbols(object):
    """The addresses the emulation needs, found once per image.

    Immediate edits never move code, so one set serves every edited copy of
    the same firmware."""

    def __init__(self, img, L=None, ctx=None):
        import lv_layout
        self.img = img
        self.L = L if L is not None else lv_layout.Layout(img=img)
        L = self.L
        itcm = bytes(img.body[img.itcm_off:img.itcm_off + img.itcm_len])
        sd = bytes(img.body[img.sd_off:img.sd_off + CODE_LEN])
        self.icalls = thumb_imm.calls(itcm, 0)
        scalls = L.calls
        # function starts: every BL target, every push {..,lr}, the registry
        starts = set(L.funcs)
        strong = set()
        for c in self.icalls:
            if 0 <= c['target'] < len(itcm):
                strong.add(c['target'])
        for c in scalls:
            if SD <= c['target'] < SD + CODE_LEN:
                strong.add(c['target'])
        starts |= strong
        # a BL target is certainly a function start; a push is only probably
        # one, and a function that tests its argument before saving anything
        # has one in its middle
        self.strong = sorted(strong)
        for i in range(0, len(itcm) - 2, 2):
            w = struct.unpack_from('<H', itcm, i)[0]
            if (w & 0xFF00) == 0xB500 or w == 0xE92D:
                starts.add(i)
        self.starts = sorted(starts)
        self.itcm_len = len(itcm)

        self._screens(itcm)
        self._input(itcm)
        self.systick = struct.unpack_from('<I', itcm, 0x3C)[0] & ~1
        self.event_send, self.top_obj = self._events(scalls, sd)
        self.create_obj, self.init_obj, self.creators = self._creators(sd)
        self.pos, self.size = L.pos, L.size
        if ctx is None:
            import lv_screen
            styles, helper = lv_screen.style_setters(L.code)
            align = None
        else:
            styles, helper, align = ctx.styles, ctx.helper, ctx.align
        if align is None:
            align = self._align(scalls)
        self.align = align
        self.setters = {self.pos: [(P_X, 1), (P_Y, 2)],
                        self.size: [(P_W, 1), (P_H, 2)]}
        if align:
            self.setters[align] = [(P_X, 2), (P_Y, 3)]
        for stub, prop in styles.items():
            if prop in GEO:
                self.setters[stub] = [(prop, 1)]
        self.helper = helper

    # -- the screen manager ------------------------------------------------
    def _screens(self, itcm):
        """The registrar, ui_init around it, the table it fills, and the
        switch that reads that table - with the point in ui_init where the
        first screen is entered, which is where the emulation stops."""
        by = collections.defaultdict(list)
        for c in self.icalls:
            a = c['args']
            if 0 in a and a[0][0] <= 0x1F:
                by[c['target']].append(c)
        best = []
        for t, cs in by.items():
            if len(set(c['args'][0][0] for c in cs)) == len(cs) and len(cs) > len(best):
                best = cs
        if len(best) < 8:
            raise EmuError('the screen registrar was not found')
        self.registrar = best[0]['target']
        best.sort(key=lambda c: c['at'])
        self.ids = [c['args'][0][0] for c in best]
        self.ui_init = self.func_of(best[0]['at'])
        table = self._literals(itcm, self.registrar, self.strong_end(self.registrar))
        self.table = next((v for v in table if 0x20000000 <= v < 0x30000000), None)
        # the switch: called from ui_init after the registrations, and it
        # loads the same table
        last = best[-1]['at']
        self.switch = self.switch_site = None
        for c in sorted(self.icalls, key=lambda c: c['at']):
            if c['at'] <= last or self.func_of(c['at']) != self.ui_init:
                continue
            t = c['target']
            if t == self.registrar or not 0 <= t < len(itcm):
                continue
            if self.table in self._literals(itcm, t, min(t + 0x60, self.strong_end(t))):
                self.switch, self.switch_site = t, c['at']
                break
        if self.switch is None:
            raise EmuError('the screen switch was not found')

    # -- input -------------------------------------------------------------
    def _input(self, itcm):
        """How a button reaches the interface.

        The key scanner never touches LVGL. It posts an 8-byte message - class,
        key, action (a halfword), one word of data - into a queue, through one
        small function that packs its four arguments on the stack. The
        interface loop pops messages and hands each to whatever the current
        screen, or the global table, registered for exactly that code. So a
        press is `post(2, key, action, 0)` and one turn of that loop: the
        emulation presses buttons the way the pedal's own scanner does.

        The post function is the one place that stores r0 and r1 as the first
        two bytes of a stack message; its literals are the state block (whose
        byte 0 is the current screen) and the queue. The loop is the function
        that reads both the queue and the screen table and calls handlers
        through `blx r2`."""
        self.post = self.queue = self.state = self.loop = self.ctx = self.clock = None
        # the screen context: the word the switch loads into r0 last before
        # it jumps to the new screen's handler (`bx r2`)
        last = None
        for i in range(self.switch, min(self.strong_end(self.switch), len(itcm) - 2), 2):
            w = struct.unpack_from('<H', itcm, i)[0]
            if (w & 0xFF00) == 0x4800:                     # ldr r0, [pc, #imm]
                last = ((i + 4) & ~3) + (w & 0xFF) * 4
            elif w == 0x4710 and last is not None:         # bx r2
                self.ctx = struct.unpack_from('<I', itcm, last)[0]
                break
        pat = b'\x8d\xf8\x00\x00\x8d\xf8\x01\x10'   # strb.w r0,[sp] ; strb.w r1,[sp,#1]
        hits, i = [], itcm.find(pat)
        while i >= 0:
            hits.append(i)
            i = itcm.find(pat, i + 1)
        posts = set(self.func_of(h) for h in hits)
        if len(posts) != 1:
            return
        post = posts.pop()
        lits = [v for v in self._literals(itcm, post, self.strong_end(post))
                if 0x20000000 <= v < 0x30000000]
        if len(lits) < 2:
            return
        state, queue = lits[0], lits[1]
        for st in self.starts:
            end = self.strong_end(st)
            lt = self._literals(itcm, st, end)
            if st != post and queue in lt and self.table in lt and b'\x90\x47' in itcm[st:end]:
                self.post, self.queue, self.state, self.loop = post, queue, state, st
                # the loop's first call reads the millisecond clock
                calls = sorted((c for c in self.icalls if st <= c['at'] < end), key=lambda c: c['at'])
                self.clock = calls[0]['target'] if calls else None
                return

    @staticmethod
    def _literals(code, start, end):
        """Words a function loads from its literal pool, between its first
        instruction and `end`."""
        out = []
        for i in range(start, min(end, len(code) - 2), 2):
            w = struct.unpack_from('<H', code, i)[0]
            if (w & 0xF800) == 0x4800:
                at = ((i + 4) & ~3) + (w & 0xFF) * 4
                if at + 4 <= len(code):
                    out.append(struct.unpack_from('<I', code, at)[0])
            elif (w & 0xFF7F) == 0xF85F and i + 4 <= len(code):   # ldr.w rX,[pc,#]
                w2 = struct.unpack_from('<H', code, i + 2)[0]
                off = w2 & 0xFFF
                base = (i + 4) & ~3
                at = base + off if w & 0x80 else base - off
                if 0 <= at <= len(code) - 4:
                    out.append(struct.unpack_from('<I', code, at)[0])
        return out

    # -- LVGL internals ----------------------------------------------------
    def _events(self, scalls, sd):
        """lv_event_send: the one function sent DRAW_MAIN_BEGIN, DRAW_MAIN and
        DRAW_MAIN_END in three consecutive calls. lv_refr_get_top_obj: the
        function that sends COVER_CHECK through it and calls itself."""
        cs = sorted(scalls, key=lambda c: c['at'])
        send = collections.Counter()
        for i in range(len(cs) - 2):
            a, b, c = cs[i:i + 3]
            if a['target'] == b['target'] == c['target']:
                v = [x['args'].get(1, (None,))[0] for x in (a, b, c)]
                if v == [EV_DRAW_MAIN_BEGIN, EV_DRAW_MAIN, EV_DRAW_MAIN_END]:
                    send[a['target']] += 1
        if not send:
            raise EmuError('lv_event_send was not found')
        ev = send.most_common(1)[0][0]
        top = None
        for c in cs:
            if c['target'] == ev and c['args'].get(1, (None,))[0] == EV_COVER_CHECK:
                f = self.func_of(c['at'])
                if any(d['target'] == f and self.func_of(d['at']) == f for d in cs):
                    top = f
                    break
        return ev, top

    def _creators(self, sd):
        """lv_obj_class_create_obj and lv_obj_class_init_obj.

        Every `lv_xxx_create` is the same four lines - load the class, create,
        init, return - and compiles to the same shape:

            mov r1,r0 ; ldr r0,=class ; push {r4,lr} ; bl create_obj
            mov r4,r0 ; bl init_obj   ; mov r0,r4    ; pop {r4,pc}
        """
        pairs = collections.Counter()
        creators = {}
        n = len(sd)
        for i in range(0, n - 20, 2):
            if sd[i:i + 2] != b'\x01\x46':
                continue
            j = i + 2
            if (struct.unpack_from('<H', sd, j)[0] & 0xFF00) != 0x4800:
                continue
            k = j + 2
            if sd[k:k + 2] == b'\x10\xb5':
                k += 2
            a = thumb_imm._bl(sd, k)
            if a is None or sd[k + 4:k + 6] != b'\x04\x46':
                continue
            b = thumb_imm._bl(sd, k + 6)
            if b is None:
                continue
            ta, tb = SD + k + a, SD + k + 6 + b
            pairs[(ta, tb)] += 1
            w = struct.unpack_from('<H', sd, j)[0]
            lit = ((j + 4) & ~3) + (w & 0xFF) * 4
            creators[SD + i] = struct.unpack_from('<I', sd, lit)[0]
        if not pairs:
            raise EmuError('the object constructor was not found')
        (co, io), _n = pairs.most_common(1)[0]
        return co, io, creators

    def _align(self, scalls):
        n = collections.Counter()
        for c in scalls:
            a = c['args']
            if 1 in a and 2 in a and 3 in a and 1 <= a[1][0] <= 9:
                n[c['target']] += 1
        return n.most_common(1)[0][0] if n else None

    # -- addresses -------------------------------------------------------
    def func_of(self, addr):
        i = bisect.bisect_right(self.starts, addr)
        return self.starts[i - 1] if i else None

    def func_end(self, addr):
        i = bisect.bisect_right(self.starts, addr)
        return self.starts[i] if i < len(self.starts) else addr + 0x4000

    def strong_end(self, addr):
        i = bisect.bisect_right(self.strong, addr)
        return self.strong[i] if i < len(self.strong) else addr + 0x4000

    def in_code(self, addr):
        return 0 <= addr < self.itcm_len or SD <= addr < SD + CODE_LEN


def code_space(img, addr):
    """(bytes, base) of the code an address is in: the ITCM or SDRAM half."""
    if 0 <= addr < img.itcm_len:
        return bytes(img.body[img.itcm_off:img.itcm_off + img.itcm_len]), 0
    return bytes(img.body[img.sd_off:img.sd_off + CODE_LEN]), SD


def code_off(img, addr, n=4):
    """Payload offset of a code address in either half of section b."""
    if 0 <= addr and addr + n <= img.itcm_len:
        return img.itcm_off + addr
    return img.off(addr, n)


def apply_edits(img, edits):
    """A copy of the image with immediates rewritten: [(address, value)].
    Refuses an edit that does not fit its instruction rather than skip it."""
    import lv_font
    body = bytearray(img.body)
    for at, val in edits:
        o = code_off(img, at)
        new = thumb_imm.encode_imm(body, o, val)
        body[o:o + len(new)] = new
    return lv_font.Image(fw=img.fw, body=body)


# --------------------------------------------------------------------------
# one boot of the interface
# --------------------------------------------------------------------------

class Session(object):
    """The interface after ui_init, ready to open screens and draw them."""

    SLICE = 300000                 # instructions between two SysTick interrupts

    def __init__(self, img, sym):
        if _uc is None:
            raise EmuError('unicorn is not installed')
        self.img, self.sym = img, sym
        self.rt = lv_runtime.Runtime(img)
        if not self.rt.ok:
            raise EmuError('boot failed: %s' % self.rt.error)
        self.mu = mu = self.rt.mu
        self.errors = []
        self.unmapped = []
        self.ticks = 0
        self._map_rest()
        self.fb = bytearray(W * H * 2)
        self.mode = None           # None, or the RGB565 fill for a layer pass
        self.captures = {}
        self.layered = set()
        self.events = []           # geometry, while a screen is being built
        self.made = {}             # obj -> creation record
        self._pending = None
        self._geo_hooks = []
        self._code = {}
        mu.hook_add(_uc.UC_HOOK_MEM_UNMAPPED, self._on_unmapped)
        self._libinit()
        self._init()

    # -- memory ------------------------------------------------------------
    def _map_rest(self):
        """Peripherals, the system block and the flash window, as plain
        memory: writes to hardware land somewhere harmless, and code that
        reads a table straight out of flash finds it."""
        mu = self.mu
        for base, size in ((0x40000000, 0x800000), (0x42000000, 0x100000),
                           (0xE0000000, 0x100000), (0x60000000, 0x1000000)):
            try:
                mu.mem_map(base, size)
            except Exception:                             # noqa: BLE001
                pass
        fw, body = self.img.fw, self.img.body
        for s in fw.sections:
            if s.flash and s.flash + s.len <= 0x1000000:
                mu.mem_write(0x60000000 + s.flash, bytes(body[s.off:s.off + s.len]))

    def _on_unmapped(self, uc, access, addr, size, value, ud):
        self.unmapped.append((addr, uc.reg_read(_A.UC_ARM_REG_PC)))
        if len(self.unmapped) > 256:
            return False
        try:
            uc.mem_map(addr & ~0xFFFF, 0x10000)
        except Exception:                                 # noqa: BLE001
            return False
        return True

    def u32(self, a):
        return struct.unpack('<I', self.mu.mem_read(a, 4))[0]

    def area(self, a):
        return struct.unpack('<4h', self.mu.mem_read(a, 8))

    # -- running -----------------------------------------------------------
    def _tick(self):
        """One SysTick interrupt, run on the interrupted code's stack."""
        mu = self.mu
        regs = [getattr(_A, 'UC_ARM_REG_R%d' % i) for i in range(13)] + \
            [_A.UC_ARM_REG_SP, _A.UC_ARM_REG_LR, _A.UC_ARM_REG_PC]
        saved = [mu.reg_read(r) for r in regs]
        xpsr = mu.reg_read(_A.UC_ARM_REG_XPSR)
        mu.reg_write(_A.UC_ARM_REG_SP, (saved[13] - 0x200) & ~7)
        mu.reg_write(_A.UC_ARM_REG_LR, STOP | 1)
        try:
            mu.emu_start(self.sym.systick | 1, STOP, count=20000)
        except Exception as e:                            # noqa: BLE001
            self.errors.append('systick: %s' % e)
        for r, v in zip(regs, saved):
            mu.reg_write(r, v)
        mu.reg_write(_A.UC_ARM_REG_XPSR, xpsr)
        self.ticks += 1

    def run(self, fn, *args, **kw):
        """Call `fn` (or run from it to `until`), with SysTick between slices.
        Returns r0, or None if it did not finish."""
        mu = self.mu
        until = kw.get('until')
        budget = kw.get('budget', 200000000)
        for r, v in zip((_A.UC_ARM_REG_R0, _A.UC_ARM_REG_R1,
                         _A.UC_ARM_REG_R2, _A.UC_ARM_REG_R3), args):
            mu.reg_write(r, v & 0xFFFFFFFF)
        mu.reg_write(_A.UC_ARM_REG_SP, STACK)
        mu.reg_write(_A.UC_ARM_REG_LR, STOP | 1)
        stop = until if until is not None else STOP
        pc, done = fn, 0
        while True:
            try:
                mu.emu_start(pc | 1, stop, count=self.SLICE)
            except _uc.UcError as e:
                self.errors.append('%08X: %s at pc %08X' % (fn, e, mu.reg_read(_A.UC_ARM_REG_PC)))
                return None
            pc = mu.reg_read(_A.UC_ARM_REG_PC)
            if pc == stop:
                return mu.reg_read(_A.UC_ARM_REG_R0)
            done += self.SLICE
            if done > budget:
                self.errors.append('%08X: still running at %08X after %d instructions'
                                   % (fn, pc, done))
                return None
            self._tick()

    # -- the C library ---------------------------------------------------------
    def _libinit(self):
        """The C library's own start-up, as far as it gets without hardware.

        `__scatterload` ends in `__rt_entry`, which sets up the stack and the
        heap and then runs `__rt_lib_init` and `main`. lv_runtime stops before
        it, which leaves malloc's free list empty. Drawing a screen never
        allocates from it, but the application does: a footswitch press builds
        its message for the DSP in a malloc'd buffer, and with NULL back from
        malloc the memset that fills it lands on the code at address 0. The
        heap is set up within the first few thousand instructions; after that
        the library waits for the clock PLL to report lock, which nothing
        answers here, so the run is cut off after a fixed budget."""
        mu = self.mu
        entry = self._veneer(self.rt._bl_target(SD + 4))
        mu.reg_write(_A.UC_ARM_REG_LR, STOP | 1)
        try:
            mu.emu_start(entry | 1, STOP, count=2000000)
        except _uc.UcError as e:
            self.errors.append('library start-up: %s' % e)

    def _veneer(self, addr):
        """Where a `movw ip / movt ip / bx ip` veneer goes, or `addr` itself."""
        w = struct.unpack('<5H', self.img.read(addr, 10))
        if (w[0] & 0xFBF0) == 0xF240 and (w[2] & 0xFBF0) == 0xF2C0 and w[4] == 0x4760:
            half = lambda a, b: ((a & 0xF) << 12) | (((a >> 10) & 1) << 11) | (((b >> 12) & 7) << 8) | (b & 0xFF)
            return ((half(w[2], w[3]) << 16) | half(w[0], w[1])) & ~1
        return addr

    # -- ui_init -------------------------------------------------------------
    def _init(self):
        sym = self.sym
        r = self.run(sym.ui_init, until=sym.switch_site)
        if r is None:
            raise EmuError('ui_init did not reach the screen switch: %s'
                           % '; '.join(self.errors[-2:]))
        self._find_display()
        self._hook(self._on_flush, self.flush_cb)
        self._hook(self._on_event, sym.event_send)
        if sym.top_obj:
            self._hook(self._on_top, sym.top_obj)
        self.mu.ctl_flush_tb()

    def _hook(self, cb, addr):
        """A hook on one instruction. Unicorn decides at translation time
        which instructions call out, so code translated before the hook was
        added does not see it until the cache is flushed - which ui_init has
        long since done for every LVGL function worth hooking."""
        return self.mu.hook_add(_uc.UC_HOOK_CODE, cb, begin=addr, end=addr)

    def _find_display(self):
        """The display driver - 320 by 240 with a flush callback into the
        interface code - and the display registered with it, which points
        back at the driver and owns a refresh timer whose user data is itself."""
        mu = self.mu
        sig = struct.pack('<HH', W, H)
        drv = None
        for base, size in ((0x20200000, 0x100000), (0x20000000, 0x80000)):
            m = bytes(mu.mem_read(base, size))
            i = m.find(sig)
            while i >= 0 and drv is None:
                if i % 4 == 0 and i + 0x18 <= len(m):
                    fcb = struct.unpack_from('<I', m, i + 0x14)[0]
                    if fcb & 1 and self.sym.in_code(fcb & ~1):
                        drv, self.flush_cb = base + i, fcb & ~1
                i = m.find(sig, i + 1)
            if drv:
                break
        if drv is None:
            raise EmuError('the display driver was not found')
        self.drv = drv
        dbuf = self.u32(drv + 0xC)                     # lv_disp_draw_buf_t
        self.fbufs = set(x for x in struct.unpack('<2I', mu.mem_read(dbuf, 8)) if x)
        needle = struct.pack('<I', drv)
        for base, size in ((0x83000000, 0x400000), (0x20200000, 0x100000),
                           (0x20000000, 0x80000), (0x80000000, 0x4000000)):
            try:
                m = bytes(mu.mem_read(base, size))
            except Exception:                             # noqa: BLE001
                continue
            j = m.find(needle)
            while j >= 0:
                if j % 4 == 0:
                    tmr = struct.unpack_from('<I', m, j + 4)[0]
                    try:
                        t = struct.unpack('<4I', mu.mem_read(tmr, 16))
                    except Exception:                     # noqa: BLE001
                        t = None
                    if t and t[3] == base + j and t[2] & 1:
                        self.disp, self.refr = base + j, t[2] & ~1
                        return
                j = m.find(needle, j + 1)
        raise EmuError('the display was not found')

    # -- hooks -------------------------------------------------------------
    def _on_flush(self, uc, addr, size, ud):
        drv = uc.reg_read(_A.UC_ARM_REG_R0)
        x1, y1, x2, y2 = self.area(uc.reg_read(_A.UC_ARM_REG_R1))
        cp = uc.reg_read(_A.UC_ARM_REG_R2)
        w = x2 - x1 + 1
        if 0 < w and y2 >= y1:
            data = bytes(uc.mem_read(cp, w * (y2 - y1 + 1) * 2))
            for y in range(max(0, y1), min(H - 1, y2) + 1):
                a, b = max(0, x1), min(W - 1, x2)
                if a > b:
                    continue
                src = ((y - y1) * w + (a - x1)) * 2
                self.fb[(y * W + a) * 2:(y * W + b + 1) * 2] = data[src:src + (b - a + 1) * 2]
        # what lv_disp_flush_ready does: draw_buf->flushing and
        # flushing_last go back to 0, and the buffer is free again
        dbuf = struct.unpack('<I', uc.mem_read(drv + 0xC, 4))[0]
        uc.mem_write(dbuf + 0x10, b'\0' * 8)
        uc.reg_write(_A.UC_ARM_REG_PC, uc.reg_read(_A.UC_ARM_REG_LR))

    def _on_top(self, uc, addr, size, ud):
        if self.mode is not None:
            uc.reg_write(_A.UC_ARM_REG_R0, 0)
            uc.reg_write(_A.UC_ARM_REG_PC, uc.reg_read(_A.UC_ARM_REG_LR))

    def _on_event(self, uc, addr, size, ud):
        if self.mode is None:
            return
        code = uc.reg_read(_A.UC_ARM_REG_R1) & 0xFF
        if code in (EV_DRAW_MAIN_BEGIN, EV_DRAW_MAIN_END):
            part = 'main'
        elif code in (EV_DRAW_POST_BEGIN, EV_DRAW_POST_END):
            # what is drawn after the children - a scrollbar, a border set to
            # go on top. By now every child has been read back, so its area
            # can be cleared again without losing anything
            part = 'post'
        else:
            return
        obj = uc.reg_read(_A.UC_ARM_REG_R0)
        dc = uc.reg_read(_A.UC_ARM_REG_R2)
        buf, bap, clp = struct.unpack('<3I', uc.mem_read(dc, 12))
        bx1, by1, bx2, by2 = self.area(bap)
        cx1, cy1, cx2, cy2 = self.area(clp)
        x1, y1, x2, y2 = max(bx1, cx1), max(by1, cy1), min(bx2, cx2), min(by2, cy2)
        if x1 > x2 or y1 > y2:
            return
        if buf not in self.fbufs:
            # an intermediate layer (a widget with its own opacity): its
            # format is not the frame's, so leave it to the composite
            self.layered.add(obj)
            return
        stride = bx2 - bx1 + 1
        w = x2 - x1 + 1
        if code in (EV_DRAW_MAIN_BEGIN, EV_DRAW_POST_BEGIN):
            row = self.mode * w
            for y in range(y1, y2 + 1):
                uc.mem_write(buf + ((y - by1) * stride + (x1 - bx1)) * 2, row)
        else:
            first = buf + ((y1 - by1) * stride) * 2
            blk = bytes(uc.mem_read(first, (y2 - y1 + 1) * stride * 2))
            rows = [blk[(r * stride + x1 - bx1) * 2:(r * stride + x2 - bx1 + 1) * 2]
                    for r in range(y2 - y1 + 1)]
            self.captures.setdefault((obj, part), []).append(((x1, y1, x2, y2), b''.join(rows)))

    def _on_create(self, uc, addr, size, ud):
        self._pending = (uc.reg_read(_A.UC_ARM_REG_R0), uc.reg_read(_A.UC_ARM_REG_R1),
                         self._chain(uc, 4))

    def _on_init(self, uc, addr, size, ud):
        obj = uc.reg_read(_A.UC_ARM_REG_R0)
        if self._pending is not None:
            cls, parent, chain = self._pending
            self.made[obj] = {'cls': cls, 'parent': parent, 'chain': chain,
                              'order': len(self.made)}
            self._pending = None

    def _on_setter(self, uc, addr, size, ud):
        regs = [uc.reg_read(r) for r in (_A.UC_ARM_REG_R0, _A.UC_ARM_REG_R1,
                                         _A.UC_ARM_REG_R2, _A.UC_ARM_REG_R3)]
        spec = self.sym.setters.get(addr)
        if spec is None:
            return
        # a style stub also takes a selector; only the main part, default
        # state places the widget
        if len(spec) == 1 and regs[2] != 0:
            return
        self.events.append({'fn': addr, 'obj': regs[0], 'regs': regs,
                            'chain': self._chain(uc, 5), 'n': len(self.events)})

    def _chain(self, uc, depth):
        """The call sites that led here, innermost first: the BL right before
        the return address, then each caller found on the stack by looking for
        a return address whose BL targets the function the last site is in."""
        sym = self.sym
        lr = uc.reg_read(_A.UC_ARM_REG_LR) & ~1
        sp = uc.reg_read(_A.UC_ARM_REG_SP)
        site = lr - 4
        if self._bl(site) is None:
            return []
        out = [site]
        f = sym.func_of(site)
        try:
            stack = bytes(uc.mem_read(sp, max(0, min(0x800, STACK - sp))))
        except Exception:                                 # noqa: BLE001
            return out
        for k in range(0, len(stack) - 3, 4):
            if len(out) >= depth:
                break
            w = struct.unpack_from('<I', stack, k)[0]
            if not w & 1 or not sym.in_code((w & ~1) - 4):
                continue
            s = (w & ~1) - 4
            if self._bl(s) == f:
                out.append(s)
                f = sym.func_of(s)
        return out

    def _bl(self, at):
        code, base = self._space(at)
        i = at - base
        if not 0 <= i <= len(code) - 4:
            return None
        t = thumb_imm._bl(code, i)
        return None if t is None else at + t

    def _space(self, at):
        key = 0 if 0 <= at < self.sym.itcm_len else SD
        if key not in self._code:
            self._code[key] = code_space(self.img, at)
        return self._code[key]

    # -- screens -------------------------------------------------------------
    def open(self, screen_id, arg=0):
        """Enter a screen the way the application does, watching it build."""
        mu, sym = self.mu, self.sym
        hooks = [self._hook(self._on_create, sym.create_obj),
                 self._hook(self._on_init, sym.init_obj)]
        for a in sym.setters:
            hooks.append(self._hook(self._on_setter, a))
        mu.ctl_flush_tb()
        try:
            ok = self.run(sym.switch, screen_id, arg) is not None
        finally:
            for h in hooks:
                mu.hook_del(h)
            mu.ctl_flush_tb()
        return ok

    def snapshot(self):
        """CPU, memory and the frame we hold. The frame has to come along: LVGL
        redraws only what it invalidated, so after a restore a draw repaints
        just the changes over whatever `fb` last held."""
        mu = self.mu
        mu.ctl(_uc.UC_CTL_CONTEXT_MODE, _uc.UC_CTL_IO_WRITE,
               ctypes.c_int(_uc.UC_CTL_CONTEXT_CPU | _uc.UC_CTL_CONTEXT_MEMORY))
        return (mu.context_save(), bytes(self.fb))

    def restore(self, snap):
        ctx, fb = snap
        self.mu.context_restore(ctx)
        self.fb[:] = fb

    # -- buttons and time --------------------------------------------------
    def post(self, cls, key, action, param=0):
        """Queue one input message, as the pedal's key scanner does."""
        if self.sym.post is None:
            raise EmuError('the input queue was not found')
        return self.run(self.sym.post, cls, key, action, param, budget=2000000)

    def turn(self, n=1):
        """Turns of the interface loop: messages dispatched, and the screen's
        periodic handler run when its interval has passed."""
        for _ in range(n):
            self.run(self.sym.loop)

    def press(self, key, action=3, cls=2):
        """One button event - key id and action (1 down, 3 click, 4 long,
        5 held) - delivered and handled."""
        self.post(cls, key, action)
        self.turn()

    def now(self):
        """The application's millisecond clock."""
        return self.run(self.sym.clock)

    def advance(self, ms):
        """Let `ms` milliseconds go by on the application's clock, then turn
        the loop once, so timers and time-outs see the time pass.

        The clock is not a counter of interrupts: it joins the SysTick
        overflow count to the live SYST_CVR and divides the cycles by 600 000,
        and SysTick overflows every 2^24 cycles - about 28 ms at 600 MHz. So
        interrupts are raised until the clock itself has moved far enough,
        which puts time on a 28 ms grain."""
        t0 = self.now()
        while self.now() - t0 < ms:
            self._tick()
        self.turn()

    def screen(self):
        """The id of the screen the application has open now."""
        return self.mu.mem_read(self.sym.state, 1)[0]

    def handlers(self):
        """{message code: handler} the open screen registered. The loop keeps
        them in 8-byte pairs 0xC00 below the screen context, with their count
        in byte 4 of the state block."""
        n = self.mu.mem_read(self.sym.state + 4, 1)[0]
        base = self.sym.ctx - 0xC00
        out = {}
        for k in range(n):
            c, fn = struct.unpack('<II', bytes(self.mu.mem_read(base + 8 * k, 8)))
            out[c] = fn
        return out

    def draw(self, fill=None):
        """One refresh. With `fill`, a layer pass: every widget's own drawing
        is captured over that colour."""
        self.mode = None if fill is None else struct.pack('<H', fill)
        self.captures = {}
        try:
            self.run(self.refr, 0)
        finally:
            self.mode = None
        return bytes(self.fb)

    # -- the tree --------------------------------------------------------------
    def tree(self):
        """The widgets on the active screen and the layers above it, depth
        first in drawing order: [(obj, parent, depth, layer name)]."""
        out = []
        d = struct.unpack('<9I', self.mu.mem_read(self.disp, 36))
        for name, root in (('screen', d[4]), ('top', d[7]), ('sys', d[8])):
            if not root:
                continue
            stack = [(root, 0, 0)]
            while stack:
                o, parent, depth = stack.pop()
                out.append((o, parent, depth, name))
                for c in reversed(self.children(o)):
                    stack.append((c, o, depth + 1))
        return out

    def children(self, obj):
        spec = self.u32(obj + O_SPEC)
        if not spec:
            return []
        arr, n = struct.unpack('<2I', self.mu.mem_read(spec, 8))
        if not arr or not 0 < n < 512:
            return []
        return list(struct.unpack('<%dI' % n, self.mu.mem_read(arr, 4 * n)))

    def cstr(self, a, limit=200):
        try:
            b = bytes(self.mu.mem_read(a, limit))
        except Exception:                                 # noqa: BLE001
            return None
        e = b.find(b'\0')
        if e < 0:
            return None
        try:
            s = b[:e].decode('utf-8')
        except UnicodeDecodeError:
            return None
        if any(ord(c) < 32 and c != '\n' for c in s):
            return None
        return s


# --------------------------------------------------------------------------
# which immediate a widget's geometry came from
# --------------------------------------------------------------------------

class Resolver(object):
    """Follows a recorded call chain statically, outermost caller first."""

    def __init__(self, img, sym):
        self.img, self.sym = img, sym
        self._traces = {}
        self._spaces = {}

    def _space(self, at):
        key = 0 if 0 <= at < self.sym.itcm_len else SD
        if key not in self._spaces:
            self._spaces[key] = code_space(self.img, at)
        return self._spaces[key]

    def _trace(self, f, init):
        key = (f, tuple(sorted((r, v.kind, v.v, v.at) for r, v in (init or {}).items())))
        got = self._traces.get(key)
        if got is None:
            code, base = self._space(f)
            cs = lv_trace.trace(code, base, f, self.sym.func_end(f), init=init)
            got = {c['at']: c for c in cs}
            self._traces[key] = got
        return got

    def args(self, chain):
        """{register: Val} at the innermost site of `chain`."""
        init = None
        for s in reversed(chain):
            f = self.sym.func_of(s)
            if f is None:
                init = None
                continue
            c = self._trace(f, init).get(s)
            init = dict(c['args']) if c is not None else None
        return init or {}

    def imm(self, chain, reg, value, bits=16):
        """The address of the immediate that became `value` in `reg`, or
        None. The instruction there must still decode to that value."""
        v = self.args(chain).get(reg)
        if v is None or v.kind != 'imm' or v.at is None:
            return None
        mask = (1 << bits) - 1
        if (v.v & mask) != (value & mask):
            return None
        code, base = self._space(v.at)
        r = thumb_imm.read_imm(code, v.at - base)
        if r is None or (r[1] & mask) != (value & mask):
            return None
        return v.at


# --------------------------------------------------------------------------
# a screen, drawn
# --------------------------------------------------------------------------

def rgb565_to_rgb(buf):
    """RGB565 little-endian bytes -> an (h, w, 3) uint8 array or a PIL image."""
    if _np is not None:
        a = _np.frombuffer(buf, dtype='<u2')
        r = ((a >> 11) & 0x1F).astype(_np.uint16) * 255 // 31
        g = ((a >> 5) & 0x3F).astype(_np.uint16) * 255 // 63
        b = (a & 0x1F).astype(_np.uint16) * 255 // 31
        return _np.stack([r, g, b], axis=-1).astype(_np.uint8)
    out = bytearray()
    for i in range(0, len(buf), 2):
        v = buf[i] | buf[i + 1] << 8
        out += bytes(((v >> 11) * 255 // 31, ((v >> 5) & 63) * 255 // 63, (v & 31) * 255 // 31))
    return bytes(out)


def frame_image(fb):
    from PIL import Image
    px = rgb565_to_rgb(fb)
    if _np is not None:
        return Image.fromarray(px.reshape(H, W, 3), 'RGB')
    return Image.frombytes('RGB', (W, H), px)


def _layer(black, white, box):
    """RGBA of one widget from its drawing over black and over white."""
    from PIL import Image
    x1, y1, x2, y2 = box
    w, h = x2 - x1 + 1, y2 - y1 + 1
    if _np is None:
        return None
    b = rgb565_to_rgb(black).reshape(h, w, 3).astype(_np.int32)
    wh = rgb565_to_rgb(white).reshape(h, w, 3).astype(_np.int32)
    # over black a pixel is a*c; over white a*c + (1-a)*255
    a = 255 - (wh - b).max(axis=-1)
    a = _np.clip(a, 0, 255)
    c = _np.where(a[..., None] > 0, _np.clip(b * 255 // _np.maximum(a[..., None], 1), 0, 255), 0)
    rgba = _np.concatenate([c, a[..., None]], axis=-1).astype(_np.uint8)
    if not rgba[..., 3].any():
        return None
    return Image.fromarray(rgba, 'RGBA')


def _paste(captures):
    """A widget can be drawn in more than one piece when the refresh is
    split; join the pieces into one box."""
    if not captures:
        return None, b''
    x1 = min(c[0][0] for c in captures)
    y1 = min(c[0][1] for c in captures)
    x2 = max(c[0][2] for c in captures)
    y2 = max(c[0][3] for c in captures)
    w = x2 - x1 + 1
    out = bytearray((y2 - y1 + 1) * w * 2)
    for (a, b, c, d), data in captures:
        cw = c - a + 1
        for r in range(d - b + 1):
            o = ((b - y1 + r) * w + (a - x1)) * 2
            out[o:o + cw * 2] = data[r * cw * 2:(r + 1) * cw * 2]
    return (x1, y1, x2, y2), bytes(out)


class Shot(object):
    """One screen: the frame, every widget with its box and its own layer,
    and the immediates that place it."""

    def __init__(self, img, sym, screen_id, layers=True, arg=0):
        t0 = time.time()
        self.screen = screen_id
        s = Session(img, sym)
        self.timing = {'boot': round(time.time() - t0, 3)}
        t = time.time()
        opened = s.open(screen_id, arg)
        self.timing['open'] = round(time.time() - t, 3)
        t = time.time()
        snap = s.snapshot() if layers else None
        self.fb = s.draw()
        self.timing['draw'] = round(time.time() - t, 3)
        black = white = {}
        if layers and _np is not None:
            t = time.time()
            s.restore(snap)
            s.draw(fill=0x0000)
            black = s.captures
            s.restore(snap)
            s.draw(fill=0xFFFF)
            white = s.captures
            self.timing['layers'] = round(time.time() - t, 3)
        self.errors = list(s.errors)
        if not opened:
            self.errors.insert(0, 'the screen handler did not return')
        self.objs = self._objects(s, img, sym, black, white)
        self.timing['total'] = round(time.time() - t0, 3)

    def _objects(self, s, img, sym, black, white):
        res = Resolver(img, sym)
        # the last write of each coordinate wins, as it does in LVGL
        geo = collections.defaultdict(dict)
        for e in s.events:
            # set_size is itself built from set_width and set_height; the
            # call that matters is the outer one, whose arguments the caller
            # loaded
            if e['chain'] and sym.func_of(e['chain'][0]) in sym.setters:
                continue
            for prop, reg in sym.setters[e['fn']]:
                geo[e['obj']][prop] = (e, reg)
        index = {}
        out = []
        uses = collections.Counter()
        images = _image_index(img)
        for o, parent, depth, layer in s.tree():
            cls = s.u32(o + O_CLASS)
            x1, y1, x2, y2 = s.area(o + O_COORDS)
            flags = s.u32(o + O_FLAGS)
            ext = s.u32(o + O_EXT)
            rec = s.made.get(o, {})
            item = {'i': len(out), 'ptr': o,
                    'parent': index.get(parent), 'depth': depth, 'layer': layer,
                    'cls': cls, 'x1': x1, 'y1': y1, 'x2': x2, 'y2': y2,
                    'hidden': bool(flags & FLAG_HIDDEN),
                    'chain': rec.get('chain', []), 'order': rec.get('order'),
                    'text': None, 'img': None, 'geo': {}, 'png': None, 'box': None}
            if ext in images:
                item['img'] = ext
            elif 0x83000000 <= ext < 0x83400000 or SD <= ext < 0x84000000:
                t = s.cstr(ext)
                if t:
                    item['text'] = t
            for prop, (e, reg) in geo.get(o, {}).items():
                val = e['regs'][reg]
                at = res.imm(e['chain'], reg, val) if e['chain'] else None
                item['geo'][GEO[prop]] = {'v': _s16(val), 'at': at, 'site': e['chain'][0] if e['chain'] else None,
                                          'fn': e['fn']}
                if at is not None:
                    uses[at] += 1
            for part, bkey, pkey in (('main', 'box', 'png'), ('post', 'post_box', 'post_png')):
                item[bkey] = item[pkey] = None
                k = (o, part)
                if k in black and k in white:
                    bb, bd = _paste(black[k])
                    wb, wd = _paste(white[k])
                    if bb == wb and bb is not None:
                        im = _layer(bd, wd, bb)
                        if im is not None:
                            item[bkey], item[pkey] = bb, im
            item['layered'] = o in s.layered
            index[o] = item['i']
            out.append(item)
        for item in out:
            for g in item['geo'].values():
                g['shared'] = uses.get(g['at'], 0) if g['at'] is not None else 0
        self.classes = _class_names(out)
        for item in out:
            item['kind'] = self.classes.get(item['cls'], 'widget')
        return out

    def image(self, scale=1):
        from PIL import Image
        im = frame_image(self.fb)
        if scale > 1:
            im = im.resize((W * scale, H * scale), Image.NEAREST)
        return im

    def draw_order(self):
        """(item, part) in the order LVGL paints them: a widget's own drawing,
        then its children, then whatever it draws on top of them."""
        kids = collections.defaultdict(list)
        roots = []
        for o in self.objs:
            (roots if o['parent'] is None else kids[o['parent']]).append(o)
        out = []

        def walk(o):
            if o['hidden']:
                return
            out.append((o, 'main'))
            for c in kids[o['i']]:
                walk(c)
            out.append((o, 'post'))
        for r in roots:
            walk(r)
        return out

    def recomposite(self, moved=None):
        """The frame rebuilt from the layers alone - how well they add up.
        `moved` maps an item's index to a (dx, dy) applied to it and to
        everything inside it, which is what dragging a widget does."""
        from PIL import Image
        im = Image.new('RGBA', (W, H), (0, 0, 0, 255))
        shift = {}
        for o in self.objs:
            d = (moved or {}).get(o['i'])
            p = shift.get(o['parent'], (0, 0)) if o['parent'] is not None else (0, 0)
            shift[o['i']] = (p[0] + d[0], p[1] + d[1]) if d else p
        for o, part in self.draw_order():
            png = o['png'] if part == 'main' else o['post_png']
            box = o['box'] if part == 'main' else o['post_box']
            if png is None:
                continue
            dx, dy = shift[o['i']]
            x, y = box[0] + dx, box[1] + dy
            # alpha_composite will not take a negative offset; a layer
            # dragged partly off the screen is cropped to what is left
            cx, cy = max(0, -x), max(0, -y)
            if cx < png.width and cy < png.height:
                im.alpha_composite(png.crop((cx, cy, png.width, png.height)),
                                   (x + cx, y + cy))
        return im.convert('RGB')


_IMG_CACHE = {}


def _image_index(img):
    """Image descriptors at the addresses code hands to lv_img_set_src, in
    both the file position and the run-time one."""
    key = id(img.body)
    if key not in _IMG_CACHE:
        import lv_screen
        _IMG_CACHE.clear()
        _IMG_CACHE[key] = lv_screen.index_images(img)
    return _IMG_CACHE[key]


def _class_names(objs):
    """Name the classes by what their instances hold: a picture, words, or
    children only. The base object class is the one the screen root has."""
    by = collections.defaultdict(list)
    for o in objs:
        by[o['cls']].append(o)
    names = {}
    root = objs[0]['cls'] if objs else None
    for cls, items in by.items():
        if cls == root:
            names[cls] = 'obj'
        elif any(o['img'] for o in items):
            names[cls] = 'img'
        elif any(o['text'] is not None for o in items):
            names[cls] = 'label'
        elif any(o['parent'] is not None and any(p['parent'] == o['i'] for p in objs) for o in items):
            names[cls] = 'box'
        else:
            names[cls] = 'widget'
    return names


# --------------------------------------------------------------------------
# commands
# --------------------------------------------------------------------------

def open_image(path):
    import lv_font
    return lv_font.Image(path)


def cmd_list(path):
    img = open_image(path)
    sym = Symbols(img)
    print("registrar 0x%X, ui_init 0x%X, switch 0x%X (entered at 0x%X)"
          % (sym.registrar, sym.ui_init, sym.switch, sym.switch_site))
    print("lv_event_send 0x%X, top_obj 0x%s, create_obj 0x%X, init_obj 0x%X"
          % (sym.event_send, '%X' % sym.top_obj if sym.top_obj else '-',
             sym.create_obj, sym.init_obj))
    print()
    print("  %-6s %-8s %-8s %-8s %s" % ("id", "widgets", "layers", "numbers", "time"))
    for sid in sorted(sym.ids):
        sh = Shot(img, sym, sid)
        nums = sum(1 for o in sh.objs for g in o['geo'].values() if g['at'])
        print("  0x%02X   %-8d %-8d %-8d %.2fs %s"
              % (sid, len(sh.objs), sum(1 for o in sh.objs if o['png'] is not None),
                 nums, sh.timing['total'], '; '.join(sh.errors[:1])))


def cmd_shot(path, sid, out, scale=2):
    img = open_image(path)
    sym = Symbols(img)
    sh = Shot(img, sym, sid, layers=False)
    sh.image(scale).save(out)
    print("screen 0x%02X: %d widgets, %.2fs -> %s" % (sid, len(sh.objs), sh.timing['total'], out))
    for e in sh.errors:
        print("  ! " + e)


def cmd_layers(path, sid, outdir):
    img = open_image(path)
    sym = Symbols(img)
    sh = Shot(img, sym, sid)
    os.makedirs(outdir, exist_ok=True)
    sh.image(1).save(os.path.join(outdir, 'frame.png'))
    sh.recomposite().save(os.path.join(outdir, 'layers.png'))
    rows = []
    for o in sh.objs:
        row = {k: v for k, v in o.items() if k not in ('png', 'post_png')}
        for key, tag in (('png', ''), ('post_png', '_post')):
            row[key] = None
            if o[key] is not None:
                row[key] = 'w%03d%s.png' % (o['i'], tag)
                o[key].save(os.path.join(outdir, row[key]))
        rows.append(row)
    with open(os.path.join(outdir, 'widgets.json'), 'w', encoding='utf-8') as fh:
        json.dump({'screen': sid, 'timing': sh.timing, 'errors': sh.errors,
                   'widgets': rows}, fh, ensure_ascii=False, indent=1)
    print("screen 0x%02X: %d widgets, %d layers -> %s"
          % (sid, len(sh.objs), sum(1 for o in sh.objs if o['png'] is not None), outdir))


def main(argv):
    if not argv:
        print(__doc__.strip())
        return 1
    cmd, rest = argv[0], argv[1:]
    opt, args = {}, []
    i = 0
    while i < len(rest):
        if rest[i] in ('--screen', '-s'):
            opt['screen'] = int(rest[i + 1], 0); i += 2
        elif rest[i] in ('-o', '--out'):
            opt['out'] = rest[i + 1]; i += 2
        elif rest[i] == '--scale':
            opt['scale'] = int(rest[i + 1]); i += 2
        else:
            args.append(rest[i]); i += 1
    if cmd == 'list' and args:
        return cmd_list(args[0])
    if cmd == 'shot' and args:
        return cmd_shot(args[0], opt.get('screen', 2), opt.get('out', 'shot.png'),
                        opt.get('scale', 2))
    if cmd == 'layers' and args:
        return cmd_layers(args[0], opt.get('screen', 2), opt.get('out', 'layers'))
    print(__doc__.strip())
    return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]) or 0)
