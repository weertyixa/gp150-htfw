#!/usr/bin/env python3
"""lv_screen.py - draw the pedal's screen the way the pedal draws it.

`lv_layout.py` reads the numbers a screen is built from and shows them as
boxes. Boxes are enough to move something and not enough to recognise it. This
goes the rest of the way: it follows the builder with `lv_trace.py`, works out
which object is which, who its parent is, and what was put inside it - its
colours, its border, its font, its words and its picture.

Everything it needs identifies itself in the image rather than being written
down here:

* **create** is the call whose result is stored into a struct slot most often;
* **set_pos** and **set_size** are the two setters that pass LVGL style
  properties 7/8 and 1/4 to the common property helper;
* **every other style setter** is one of the ten-byte stubs in front of that
  helper - `mov r3,r2; mov r2,r1; movs r1,#PROP; b.w helper` - so the whole
  table (bg colour 32, bg opacity 33, border colour 48, border width 50, text
  colour 85, text font 87, text align 91, ...) is read off the code;
* **the picture setter** is the call handed a pointer that lands exactly on an
  image descriptor the graphics index already knows about;
* **a label's text** is set by a call handed a printable string, often "%s"
  with the real text as the next argument.

The colours, fonts and words themselves are asked for by number - a palette
getter, a font getter, a string getter - and those read tables the firmware
only builds at boot. `lv_runtime.py` runs the firmware's own start-up loader in
an emulator and then calls those getters, so what comes back is what the pedal
gets; without it the geometry is still exact and the paint is left out.

Coordinates in LVGL are relative to a widget's parent. With the tree in hand
they compose, and LVGL's special sizes resolve too: `LV_PCT(n)` is
`0x2000 | n` and `LV_SIZE_CONTENT` is `0x27D1`.

    lv_screen.py list   <fw.bin>
    lv_screen.py draw   <fw.bin> --screen N -o screen.png [--scale 2]
"""

import bisect
import collections
import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import gfx_index
import lv_font
import lv_layout
import lv_trace

SD = 0x80000000
SCREEN_W, SCREEN_H = 320, 240

# LVGL v8 style properties this reads, by number
P_W, P_H, P_X, P_Y, P_ALIGN = 1, 4, 7, 8, 9
P_PAD_T, P_PAD_B, P_PAD_L, P_PAD_R = 16, 17, 18, 19
P_BG, P_BG_OPA = 32, 33
P_BORDER, P_BORDER_OPA, P_BORDER_W = 48, 49, 50
P_OUTLINE_W, P_OUTLINE, P_OUTLINE_OPA = 53, 54, 55
P_TEXT, P_TEXT_OPA, P_FONT, P_LETTER, P_LINE, P_TALIGN = 85, 86, 87, 88, 89, 91
P_RADIUS, P_OPA = 96, 98
PROP_NAMES = {
    P_BG: 'bg', P_BG_OPA: 'bg_opa', P_BORDER: 'border', P_BORDER_OPA: 'border_opa',
    P_BORDER_W: 'border_w', P_OUTLINE: 'outline', P_OUTLINE_W: 'outline_w',
    P_OUTLINE_OPA: 'outline_opa', P_TEXT: 'text_color', P_TEXT_OPA: 'text_opa',
    P_FONT: 'font', P_LETTER: 'letter', P_LINE: 'line_space', P_TALIGN: 'text_align',
    P_RADIUS: 'radius', P_OPA: 'opa', P_PAD_T: 'pad_t', P_PAD_B: 'pad_b',
    P_PAD_L: 'pad_l', P_PAD_R: 'pad_r',
}
COLOR_PROPS = (P_BG, P_BORDER, P_OUTLINE, P_TEXT)

SPEC = 0x2000                      # LV_COORD_SET_SPEC
SIZE_CONTENT = SPEC | 2001


def signed(v):
    """An immediate as the coordinate it means: MVN makes negatives."""
    if v is None:
        return None
    v &= 0xFFFFFFFF
    return v - (1 << 32) if v & 0x80000000 else v


def rgb565(v):
    v &= 0xFFFF
    r, g, b = (v >> 11) & 0x1F, (v >> 5) & 0x3F, v & 0x1F
    return '#%02X%02X%02X' % (r * 255 // 31, g * 255 // 63, b * 255 // 31)


# --------------------------------------------------------------------------
# what the image names for itself
# --------------------------------------------------------------------------

def style_setters(code, base=SD):
    """{stub address: property} for every `lv_obj_set_style_*` in the image.

    Two shapes, both ending in a tail call to the one property helper:

        mov r3,r2 ; mov r2,r1 ; movs r1,#P ; b.w helper          scalars
        push {r0-r2} ; ... ; movs r1,#P ; ldr r2,[sp] ; ... ; b.w helper
                                                                 colours

    The helper is simply the target most of them share.
    """
    cand = collections.defaultdict(dict)
    n = len(code)
    for i in range(0, n - 4, 2):
        w = struct.unpack_from('<H', code, i)[0]
        if (w & 0xF800) != 0xF000:
            continue
        w2 = struct.unpack_from('<H', code, i + 2)[0]
        if (w2 & 0xD000) != 0x9000:                    # b.w, not bl
            continue
        sgn = (w >> 10) & 1
        j1, j2 = (w2 >> 13) & 1, (w2 >> 11) & 1
        off = (sgn << 24) | ((1 - (j1 ^ sgn)) << 23) | ((1 - (j2 ^ sgn)) << 22) |               ((w & 0x3FF) << 12) | ((w2 & 0x7FF) << 1)
        if sgn:
            off -= 1 << 25
        tgt = base + i + 4 + off
        prop = None
        for back in range(2, 12, 2):
            if i - back < 0:
                break
            h = struct.unpack_from('<H', code, i - back)[0]
            if (h & 0xFF00) == 0x2100:                  # movs r1,#imm8
                prop = h & 0xFF
                break
        if prop is None:
            continue
        start = None
        if i >= 6 and code[i - 6:i - 2] == b'\x13\x46\x0a\x46':
            start = i - 6
        else:
            for back in range(8, 26, 2):
                if i - back >= 0 and struct.unpack_from('<H', code, i - back)[0] == 0xB407:
                    start = i - back
                    break
        if start is not None:
            cand[tgt][base + start] = prop
    if not cand:
        return {}, None
    helper = max(cand, key=lambda t: len(cand[t]))
    return cand[helper], helper


class Context(object):
    """Everything worked out once per image and shared by all its screens."""

    def __init__(self, L, images=None, runtime=None):
        self.L = L
        self.img = L.img
        self.images = images if images is not None else index_images(L.img)
        self.create, self.set_img, self.align = discover(L, self.images)
        self.styles, self.helper = style_setters(L.code)
        self.rt = runtime
        self.texters = self._texters()
        self._fonts = {}
        self._eval = {}
        self.default_font = None

    def _texters(self):
        """Calls that are handed a printable string for a widget: the label
        text setters, whatever their address."""
        n = collections.Counter()
        for k in range(len(self.L.registry())):
            entry = self.L.entry(k)
            for c in lv_trace.trace(self.L.code, SD, entry, _end(self.L, entry)):
                a = c['args'].get(1)
                if a is not None and a.kind == 'lit' and text_at(self.img, a.v, rt=self.rt):
                    n[c['target']] += 1
        known = (self.create, self.L.pos, self.L.size, self.set_img, self.align)
        return set(t for t, k in n.items() if k >= 2 and t not in known
                   and t not in self.styles)

    def known(self):
        return set([self.create, self.L.pos, self.L.size, self.set_img,
                    self.align]) | set(self.styles) | self.texters

    # -- run-time values -------------------------------------------------
    def evaluate(self, calls, v):
        """What a register holds at a call, as a number, or None.

        A constant or a literal is itself; the result of an earlier call is
        worth asking the emulator for when that call was a getter - it was
        given only constants and it is not one of the functions that build
        widgets."""
        if v is None:
            return None
        if v.kind in ('imm', 'lit'):
            return v.v
        if v.kind != 'ret' or v.tag is not None or self.rt is None \
                or not self.rt.ok or not 0 <= v.v < len(calls):
            return None
        pc = calls[v.v]
        if pc['target'] in self.known():
            return None
        args = pc['args']
        vals = []
        for r in range(4):
            a = args.get(r)
            if a is None:
                break
            if a.kind not in ('imm', 'lit'):
                return None
            vals.append(a.v)
        if len(vals) != len(args):
            return None
        key = (pc['target'],) + tuple(vals)
        if key not in self._eval:
            self._eval[key] = self.rt.call(pc['target'], *vals)
        return self._eval[key]

    def string(self, addr):
        if addr is None:
            return None
        return text_at(self.img, addr, rt=self.rt)

    def font(self, ptr):
        """An lv_font_t at a run-time address, with its metrics and fallback:
        (Font, line_height, base_line, fallback) or None."""
        if not ptr:
            return None
        if ptr in self._fonts:
            return self._fonts[ptr]
        self._fonts[ptr] = None
        try:
            raw = self.img.read(ptr, 24)
        except ValueError:
            raw = self.rt.read(ptr, 24) if self.rt is not None else None
        if not raw or len(raw) < 24:
            return None
        lh, bl = struct.unpack_from('<hh', raw, 8)
        dsc, fb = struct.unpack_from('<II', raw, 16)
        try:
            f = lv_font.Font(self.img, dsc)
        except Exception:                                 # noqa: BLE001
            return None
        info = (f, lh, bl, None)
        self._fonts[ptr] = info
        if fb and fb != ptr:
            info = (f, lh, bl, self.font(fb))
            self._fonts[ptr] = info
        return info


def _end(L, entry):
    i = bisect.bisect_right(L.funcs, entry)
    return L.funcs[i] if i < len(L.funcs) else entry + 0x4000


# --------------------------------------------------------------------------
# a screen
# --------------------------------------------------------------------------

class Screen(object):
    """One screen, as a tree of widgets with their contents."""

    def __init__(self, L, which, images=None, depth=2, roles=None, ctx=None):
        self.L = L
        self.img = L.img
        self.which = which
        if ctx is None:
            ctx = Context(L, images)
            if roles:
                ctx.create, ctx.set_img, ctx.align = roles
        self.ctx = ctx
        self.images = ctx.images
        self.create, self.set_img, self.align = ctx.create, ctx.set_img, ctx.align
        self.entry = L.entry(which)
        self.end = self._end(self.entry)
        self.calls = lv_trace.trace(L.code, SD, self.entry, self.end)
        self.depth = depth
        self.objs = self._build()

    def _end(self, entry):
        return _end(self.L, entry)

    def _builds_widgets(self, target):
        """Does this function put widgets on the screen itself?

        A screen handler hands most of its work to helpers - a row, a tile, a
        meter - and those helpers are where the pictures and the captions are.
        A helper is recognised the only way that is safe: by whether its own
        body calls the constructor or the geometry setters.
        """
        if not (SD <= target < SD + len(self.L.code)):
            return None
        if target in self.ctx.known():
            return None
        cached = self._sub.get(target)
        if cached is not None:
            return cached
        cs = lv_trace.trace(self.L.code, SD, target, self._end(target))
        keep = [c for c in cs
                if c['target'] in (self.create, self.L.pos, self.L.size,
                                   self.set_img) or c['target'] in self.ctx.styles]
        self._sub[target] = bool(keep)
        return bool(keep)

    # -- the tree --------------------------------------------------------
    def _build(self):
        self._sub = {}
        objs = {}
        order = []

        def get(key):
            if key not in objs:
                objs[key] = {'key': key, 'parent': None, 'x': 0, 'y': 0,
                             'w': None, 'h': None, 'img': None, 'text': None,
                             'align': None, 'ax_off': 0, 'ay_off': 0,
                             'x_at': None, 'y_at': None, 'w_at': None,
                             'h_at': None, 'style': {}, 'kind': 'obj'}
                order.append(key)
            return objs[key]

        self._walk(self.calls, objs, order, get, tag=(), parent=None,
                   left=self.depth)
        return [objs[k] for k in order]

    def _walk(self, calls, objs, order, get, tag, parent, left):
        """Read one function's calls into the tree, following its helpers.

        Only the constructor, a factory whose result is later placed or sized,
        and the recognised setters bring a widget into being. `tag` keeps two
        invocations of the same helper apart, so the second row of a list does
        not land on top of the first.
        """
        ctx = self.ctx
        known = ctx.known()

        def name(v):
            k = v.key() if v is not None else None
            if k is None:
                return None
            return ((v.tag if v.tag is not None else tag) + k)

        made = set()
        for c in calls:
            if c['target'] in (self.L.pos, self.L.size, self.set_img) \
                    or c['target'] in ctx.styles or c['target'] in ctx.texters:
                who = c['args'].get(0)
                if who is not None and who.kind == 'ret':
                    made.add(who.v)

        ret_slot = {}
        for c in calls:
            if c['target'] != self.create and c['ret'].v not in made:
                continue
            key = (tag + ('slot',) + c['stored']) if c['stored'] \
                else (tag + ('ret', c['ret'].v))
            ret_slot[c['ret'].v] = key
            o = get(key)
            o['ctor'] = c['target']
            p = c['args'].get(0)
            who = name(p)
            if who is not None and who[len(tag)] == 'ret':
                who = ret_slot.get(p.v, who)
            o['parent'] = who if who in objs else parent

        for c in calls:
            who = c['args'].get(0)
            key = name(who)
            if key is not None and key[len(tag)] == 'ret':
                key = ret_slot.get(who.v, key)
            a = c['args'].get(1)
            b = c['args'].get(2)
            t = c['target']

            if t in known and t != self.create and key is not None:
                o = get(key)
                if o['parent'] is None and key != parent:
                    o['parent'] = parent
                if t == self.L.pos and a is not None and b is not None \
                        and a.kind == 'imm' and b.kind == 'imm':
                    o['x'], o['y'] = signed(a.v), signed(b.v)
                    o['x_at'], o['y_at'] = a.at, b.at
                elif t == self.L.size and a is not None and b is not None \
                        and a.kind == 'imm' and b.kind == 'imm':
                    o['w'], o['h'] = a.v, b.v
                    o['w_at'], o['h_at'] = a.at, b.at
                elif t == self.set_img:
                    p = ctx.evaluate(calls, a)
                    if p in self.images:
                        o['img'] = p
                        o['kind'] = 'img'
                elif t == self.align and a is not None and a.kind == 'imm' \
                        and a.v in ALIGN:
                    o['align'] = a.v
                    d = c['args'].get(3)
                    o['ax_off'] = signed(b.v) if b is not None and b.kind == 'imm' else 0
                    o['ay_off'] = signed(d.v) if d is not None and d.kind == 'imm' else 0
                elif t in ctx.styles:
                    # only the widget's own main part in its default state -
                    # a pressed colour or a scrollbar's is not what is on screen
                    if b is not None and not (b.kind == 'imm' and b.v == 0):
                        continue
                    prop = ctx.styles[t]
                    v = ctx.evaluate(calls, a)
                    if v is not None:
                        o['style'][prop] = v
                        if prop in (P_X, P_Y, P_W, P_H) and a.kind == 'imm':
                            at = {P_X: 'x', P_Y: 'y', P_W: 'w', P_H: 'h'}[prop]
                            o[at] = signed(v) if prop in (P_X, P_Y) else v
                            o[at + '_at'] = a.at
                elif t in ctx.texters:
                    s = self._text(calls, c)
                    if s is not None:
                        o['text'] = s
                        o['kind'] = 'label'
                continue

            if left > 0 and self._builds_widgets(t):
                init = dict((r, v.retag(v.tag if v.tag is not None else tag))
                            for r, v in c['args'].items())
                sub = lv_trace.trace(self.L.code, SD, t, self._end(t), init=init)
                self._walk(sub, objs, order, get,
                           tag + ('@%X' % c['at'],),
                           key if key in objs else parent, left - 1)

    def _text(self, calls, c):
        """The words a text setter was given, format strings filled in where
        their arguments can be read."""
        ctx = self.ctx
        fmt = ctx.string(ctx.evaluate(calls, c['args'].get(1)))
        if fmt is None:
            return None
        if '%' not in fmt:
            return fmt
        args = [c['args'].get(r) for r in (2, 3)]
        out, k, i = [], 0, 0
        while i < len(fmt):
            ch = fmt[i]
            if ch == '%' and i + 1 < len(fmt):
                j = i + 1
                while j < len(fmt) and fmt[j] in '0123456789.-+ l':
                    j += 1
                conv = fmt[j] if j < len(fmt) else ''
                if conv == '%':
                    out.append('%')
                else:
                    v = ctx.evaluate(calls, args[k]) if k < len(args) else None
                    k += 1
                    if conv == 's':
                        s = ctx.string(v)
                        out.append(s if s is not None else '…')
                    elif conv in 'dui':
                        out.append(str(signed(v)) if v is not None else '#')
                    elif conv in 'xX':
                        out.append(('%' + conv) % v if v is not None else '#')
                    elif conv == 'c':
                        out.append(chr(v) if v else '?')
                    else:
                        out.append('#')
                i = j + 1
                continue
            out.append(ch)
            i += 1
        return ''.join(out)

    # -- where everything lands --------------------------------------------
    def place(self):
        """Absolute boxes, by composing each widget onto its parent.

        Sizes may be LVGL's special values: a percentage of the parent, or
        "as big as the content" - a label's text, an image's picture. Styles
        that LVGL inherits (the text's font and colour) are carried down."""
        by = {o['key']: o for o in self.objs}
        ctx = self.ctx
        box = {}

        def inherited(key, prop, guard=0):
            while key in by and guard < 16:
                v = by[key]['style'].get(prop)
                if v is not None:
                    return v
                key = by[key]['parent']
                guard += 1
            return None

        def content(o):
            if o['img'] and o['img'] in self.images:
                pic = self.images[o['img']]
                return pic.w, pic.h
            if o['text'] is not None:
                fi = ctx.font(inherited(o['key'], P_FONT) or ctx.default_font)
                if fi:
                    w = max(text_width(fi, ln) for ln in o['text'].split('\n'))
                    return w, fi[1] * (o['text'].count('\n') + 1)
                return 6 * len(o['text']), 14
            return None

        def dim(v, parent_len, o, axis):
            if v is None:
                c = content(o)
                return c[axis] if c else 0
            if v == SIZE_CONTENT:
                c = content(o)
                return c[axis] if c else 0
            if SPEC <= v <= SPEC + 1000:
                return parent_len * (v - SPEC) // 100
            if v > 0x7FFF:
                return 0
            return v

        def solve(key, guard=0):
            if key in box:
                return box[key]
            o = by.get(key)
            if o is None or guard > 16:
                return (0, 0, SCREEN_W, SCREEN_H)
            px, py, pw, ph = (solve(o['parent'], guard + 1)
                              if o['parent'] in by else (0, 0, SCREEN_W, SCREEN_H))
            w = dim(o['w'], pw, o, 0)
            h = dim(o['h'], ph, o, 1)
            if o['align'] in ALIGN:
                hx, hy = ALIGN[o['align']]
                x = {'l': 0, 'c': (pw - w) // 2, 'r': pw - w}[hx] + o['ax_off']
                y = {'t': 0, 'c': (ph - h) // 2, 'b': ph - h}[hy] + o['ay_off']
            else:
                x, y = o['x'], o['y']
                if x is not None and SPEC <= (x & 0xFFFF) <= SPEC + 1000 and x > 0:
                    x = pw * (x - SPEC) // 100
                if y is not None and SPEC <= (y & 0xFFFF) <= SPEC + 1000 and y > 0:
                    y = ph * (y - SPEC) // 100
            box[key] = (px + (x or 0), py + (y or 0), w, h)
            return box[key]

        root = self.objs[0]['key'] if self.objs else None

        def rooted(key, guard=0):
            while key is not None and guard < 16:
                if key == root:
                    return True
                o = by.get(key)
                if o is None or o['parent'] is None:
                    return key == root
                key = o['parent']
                guard += 1
            return False

        out = []
        for o in self.objs:
            x, y, w, h = solve(o['key'])
            r = rooted(o['key'])
            if r and (not 0 < w <= 2 * SCREEN_W or not 0 < h <= 2 * SCREEN_H
                      or not -SCREEN_W <= x <= 2 * SCREEN_W
                      or not -SCREEN_H <= y <= 2 * SCREEN_H):
                r = False
            eff = dict(o['style'])
            for p in (P_FONT, P_TEXT, P_TALIGN):
                if p not in eff:
                    v = inherited(o['key'], p)
                    if v is not None:
                        eff[p] = v
            out.append(dict(o, ax=x, ay=y, rw=w, rh=h,
                            depth=self._depth(by, o['key']),
                            rooted=r, eff=eff))
        return out

    @staticmethod
    def _depth(by, key, guard=0):
        d = 0
        while key in by and by[key]['parent'] in by and guard < 16:
            key = by[key]['parent']
            d += 1
            guard += 1
        return d


# LVGL's alignments, in its own order. Only the nine inside a parent are used
# here; the OUT_* ones place a widget beside its parent and do not appear.
ALIGN = {1: ('l', 't'), 2: ('c', 't'), 3: ('r', 't'),
         4: ('l', 'b'), 5: ('c', 'b'), 6: ('r', 'b'),
         7: ('l', 'c'), 8: ('r', 'c'), 9: ('c', 'c')}


def discover(L, images):
    """The constructor, the picture setter and the align call, agreed across
    every screen - each found by what it is handed rather than by address."""
    made, imgs, alg = {}, {}, {}
    for k in range(len(L.registry())):
        entry = L.entry(k)
        for c in lv_trace.trace(L.code, SD, entry, _end(L, entry)):
            if c['stored']:
                made[c['target']] = made.get(c['target'], 0) + 1
            v = c['args'].get(1)
            if v is not None and v.kind == 'lit' and v.v in images:
                imgs[c['target']] = imgs.get(c['target'], 0) + 1
            a1, a2, a3 = (c['args'].get(1), c['args'].get(2),
                          c['args'].get(3))
            if (a1 is not None and a2 is not None and a3 is not None
                    and a1.kind == 'imm' and a2.kind == 'imm'
                    and a3.kind == 'imm' and a1.v in ALIGN):
                alg[c['target']] = alg.get(c['target'], 0) + 1
    return (max(made, key=made.get) if made else None,
            max(imgs, key=imgs.get) if imgs else None,
            max(alg, key=alg.get) if alg else None)


def index_images(img):
    """Image descriptors by the address the code points at them with.

    Two keys per picture: where the descriptor sits in the SDRAM image, and
    where it is at run time - the descriptor's own pixel pointer plus the
    pixel count, since it follows its pixels. They differ for artwork the boot
    loader moves to 0x82000000."""
    out = {}
    for b in gfx_index.scan(img.body):
        if img.sd_off <= b.hdr < img.sd_off + img.sd_len:
            out[SD + (b.hdr - img.sd_off)] = b
            out[(b.addr + b.size) & 0xFFFFFFFF] = b
    return out


def text_at(img, addr, limit=160, rt=None):
    """A NUL-terminated string at an address: UTF-8, no control characters
    other than a line break."""
    if addr is None:
        return None
    try:
        o = img.off(addr, 1)
        b = bytes(img.body[o:o + limit])
    except ValueError:
        if rt is None:
            return None
        return rt.cstr(addr, limit)
    e = b.find(b'\0')
    if e < 1:
        return None
    try:
        s = b[:e].decode('utf-8')
    except UnicodeDecodeError:
        return None
    if any(ord(c) < 32 and c != '\n' for c in s):
        return None
    return s


# --------------------------------------------------------------------------
# text in the pedal's own fonts
# --------------------------------------------------------------------------

def _glyph(fi, cp):
    """(Font, glyph id) for a code point, walking the fallback chain."""
    guard = 0
    while fi is not None and guard < 4:
        g = fi[0].gid_of(cp)
        if g:
            return fi[0], g
        fi = fi[3]
        guard += 1
    return None, 0


def text_width(fi, s, letter=0):
    w = 0
    for ch in s:
        f, g = _glyph(fi, ord(ch))
        if f is not None:
            w += (f.entry(g)['adv'] + 8) >> 4
        w += letter
    return max(0, w - letter) if s else 0


def draw_label(fi, text, w, h, colour=(255, 255, 255), align=1, opa=255,
               letter=0, line_space=0):
    """A label the way LVGL lays it out: lines wrapped to the box, each set on
    the font's baseline, aligned left, centre or right."""
    from PIL import Image as PILImage
    im = PILImage.new('RGBA', (max(1, w), max(1, h)), (0, 0, 0, 0))
    if fi is None:
        return im
    lh, base = fi[1], fi[2]
    lines = []
    for para in text.split('\n'):
        cur = ''
        for word in para.split(' '):
            cand = word if not cur else cur + ' ' + word
            if cur and w > 0 and text_width(fi, cand, letter) > w:
                lines.append(cur)
                cur = word
            else:
                cur = cand
        lines.append(cur)
    y = 0
    for ln in lines:
        tw = text_width(fi, ln, letter)
        x = {2: (w - tw) // 2, 3: w - tw}.get(align, 0)
        for ch in ln:
            f, g = _glyph(fi, ord(ch))
            if f is None:
                continue
            e = f.entry(g)
            gl = f.render(g)
            if gl is not None:
                a = gl if opa >= 255 else gl.point(lambda v: v * opa // 255)
                tint = PILImage.new('RGBA', gl.size, colour + (255,))
                gy = y + lh - base - e['h'] - e['oy']
                im.paste(tint, (x + e['ox'], gy), a)
            x += ((e['adv'] + 8) >> 4) + letter
        y += lh + line_space
    return im


# --------------------------------------------------------------------------
# rendering, for the command line and the backdrop
# --------------------------------------------------------------------------

def _rgb(v, default):
    if v is None:
        return default
    v &= 0xFFFF
    return ((v >> 11) & 0x1F) * 255 // 31, ((v >> 5) & 0x3F) * 255 // 63, (v & 0x1F) * 255 // 31


def render(sc, scale=2, font=None, only=None):
    """The screen, painted from the tree: fills, borders, pictures, words."""
    from PIL import Image as PILImage, ImageDraw
    W, H = SCREEN_W, SCREEN_H
    im = PILImage.new('RGBA', (W, H), (0, 0, 0, 255))
    boxes = sc.place()
    ctx = sc.ctx
    for o in boxes:
        if not o['rooted'] or (only is not None and o['key'] not in only):
            continue
        x, y, w, h = o['ax'], o['ay'], o['rw'], o['rh']
        st = o['style']
        layer = PILImage.new('RGBA', (W, H), (0, 0, 0, 0))
        dr = ImageDraw.Draw(layer)
        rad = min(st.get(P_RADIUS, 0) or 0, min(w, h) // 2)
        if P_BG in st and st.get(P_BG_OPA, 255):
            c = _rgb(st[P_BG], (0, 0, 0)) + (min(255, st.get(P_BG_OPA, 255)),)
            dr.rounded_rectangle([x, y, x + w - 1, y + h - 1], rad, fill=c)
        bw = st.get(P_BORDER_W, 0)
        if bw and P_BORDER in st:
            c = _rgb(st[P_BORDER], (255, 255, 255)) + (min(255, st.get(P_BORDER_OPA, 255)),)
            dr.rounded_rectangle([x, y, x + w - 1, y + h - 1], rad, outline=c, width=bw)
        if o['img'] and o['img'] in sc.images:
            b = sc.images[o['img']]
            try:
                pic = gfx_index.decode(sc.img.body, b.off, b.w, b.h).convert('RGBA')
                layer.paste(pic, (x, y), pic)
            except Exception:                                 # noqa: BLE001
                pass
        if o['text']:
            e = o['eff']
            fi = ctx.font(e.get(P_FONT) or ctx.default_font)
            lab = draw_label(fi, o['text'], w, h, _rgb(e.get(P_TEXT), (255, 255, 255)),
                             e.get(P_TALIGN, 1))
            layer.paste(lab, (x, y), lab)
        im = PILImage.alpha_composite(im, layer)
    if scale > 1:
        im = im.resize((W * scale, H * scale), PILImage.NEAREST)
    return im


def draw_text(im, f, s, x, y, colour=(235, 238, 245)):
    """One line in one of the pedal's fonts (kept for callers of the old API)."""
    from PIL import Image as PILImage
    cx = x
    for ch in s:
        i = f.gid_of(ord(ch)) or (f.gid + (ord(ch) - f.first))
        if not 1 <= i < f.count:
            continue
        g = f.entry(i)
        adv = max(1, g['adv'] // 16)
        gl = f.render(i)
        if gl is not None:
            tint = PILImage.new('RGB', gl.size, colour)
            im.paste(tint, (cx + g['ox'], y + (f.height() - g['h'] - g['oy'])), gl)
        cx += adv
    return cx - x


# --------------------------------------------------------------------------
# commands
# --------------------------------------------------------------------------

def open_image(path):
    img = lv_font.Image(path)
    return img, lv_layout.Layout(img=img)


def context(L, images=None):
    import lv_runtime
    rt = lv_runtime.Runtime(L.img)
    ctx = Context(L, images, rt if rt.ok else None)
    ctx.default_font = most_used_font(ctx)
    return ctx


def most_used_font(ctx):
    """LVGL's default font is whatever the theme was given; the closest thing
    to it the code says is the font its labels are set in most often."""
    n = collections.Counter()
    for k in range(len(ctx.L.registry())):
        for o in Screen(ctx.L, k, ctx=ctx).objs:
            f = o['style'].get(P_FONT)
            if f:
                n[f] += 1
    return n.most_common(1)[0][0] if n else None


def cmd_list(path):
    img, L = open_image(path)
    ctx = context(L)
    ids = L.ids()
    print("%-4s %-6s %-9s %-9s %-8s %-8s" % ("#", "id", "widgets", "pictures", "labels", "styled"))
    for k in range(len(L.registry())):
        sc = Screen(L, k, ctx=ctx)
        print("%-4d %-6s %-9d %-9d %-8d %-8d"
              % (k, ('0x%02X' % ids[k]) if k < len(ids) else '?', len(sc.objs),
                 sum(1 for o in sc.objs if o['img']),
                 sum(1 for o in sc.objs if o['text']),
                 sum(1 for o in sc.objs if o['style'])))


def cmd_draw(path, which, out, scale=2):
    img, L = open_image(path)
    ctx = context(L)
    sc = Screen(L, which, ctx=ctx)
    im = render(sc, scale)
    im.save(out)
    print("screen %d: %d widgets, %d pictures, %d labels -> %s"
          % (which, len(sc.objs), sum(1 for o in sc.objs if o['img']),
             sum(1 for o in sc.objs if o['text']), out))


def main(argv):
    if not argv:
        print(__doc__.strip())
        return 1
    cmd, rest = argv[0], argv[1:]
    opt = {}
    args = []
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
    if cmd == 'draw' and args:
        return cmd_draw(args[0], opt.get('screen', 0),
                        opt.get('out', 'screen.png'), opt.get('scale', 2))
    print(__doc__.strip())
    return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]) or 0)
