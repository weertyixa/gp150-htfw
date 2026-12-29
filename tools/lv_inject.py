#!/usr/bin/env python3
"""lv_inject.py - put a picture of your own into the firmware, two ways.

The interface is LVGL and every picture on it is an `lv_img_dsc_t` sitting in
the writable payload (FINDINGS §34/§38): a 12-byte record - a header packing the
colour format and the width and height, a byte count, and a pointer to the
pixels that lie right before it - with `gfx_index.py` already finding all 132 of
them. A screen's image widget draws whichever descriptor its `lv_img_set_src`
was handed.

**Replacing a slot** rewrites one of those descriptors in place: the user's
picture, encoded RGB565 + alpha, over the pixels of an image the screen already
shows, its header's width and height set to the new size. It fits inside the
block the old picture had, changes no code, and the geometry immediates that
place the widget still move it. This is the safe path.

**A new widget** is drawn by code that is not in the firmware, so it takes a
little that is: a picture (descriptor + pixels) placed in space nothing uses,
and a short Thumb stub - reached by pointing one screen's handler at it (§31) -
that runs the original handler and then creates an `lv_img` on the screen, sets
its source to our descriptor and positions it. The stub and the picture go in
caves this module finds and the whole thing is drawn in the emulator before it
is ever written, because it is executable code going into a device.

Nothing here writes a file: it edits a payload in memory and hands back the
bytes it changed, so `lv_emu.py` can render the result and Studio can show it
before committing.
"""

import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import gfx_index
import lv_emu
import thumb_imm

SD = 0x80000000
CF_TRUE_COLOR_ALPHA = 5          # RGB565 + one alpha byte, 3 bytes a pixel


def img_header(cf, w, h):
    """lv_img_header_t: cf[0:5] w[10:21] h[21:32] - which is bit for bit the
    word gfx_index reads as format / w*4 / h*2."""
    return (cf & 0x1F) | ((w & 0x7FF) << 10) | ((h & 0x7FF) << 21)


def encode(pil, w, h):
    """The user's picture as the pedal stores a picture: RGB565 then alpha, at
    exactly w by h."""
    return gfx_index.encode(pil, w, h)


# --------------------------------------------------------------------------
# slot replacement - data only
# --------------------------------------------------------------------------

def blob_at(img, dsc_addr):
    """The image block a descriptor address names, from the graphics index."""
    off = img.off(dsc_addr, 12)
    for b in gfx_index.scan(bytes(img.body)):
        if b.hdr == off:
            return b
    return None


def fit(bw, bh, budget):
    """The largest w,h with the picture's aspect that fits `budget` bytes at
    3 a pixel."""
    import math
    w, h = bw, bh
    if w * h * 3 > budget:
        k = math.sqrt(budget / float(w * h * 3))
        w = max(1, int(w * k))
        h = max(1, int(h * k))
        while w * h * 3 > budget and (w > 1 or h > 1):
            if w >= h:
                w -= 1
            else:
                h -= 1
    return w, h


def plan_slot(img, dsc_addr, pil, w=None, h=None):
    """Edits that make an existing image show the user's picture.

    Returns {'writes': [(offset, bytes)], 'w', 'h', 'budget', 'dsc'} or raises.
    The picture is scaled to `w`x`h` (default its own size), capped to what the
    block holds; the descriptor's pixel pointer never moves, so nothing else in
    the file shifts."""
    b = blob_at(img, dsc_addr)
    if b is None:
        raise ValueError('0x%08X is not an image descriptor' % dsc_addr)
    pw, ph = pil.size
    w = int(w or pw)
    h = int(h or ph)
    w, h = fit(w, h, b.size)
    pixels = encode(pil, w, h)                    # w*h*3 bytes
    n = len(pixels)
    if n > b.size:
        raise ValueError('%d bytes will not fit the %d this slot holds' % (n, b.size))
    dsc = struct.pack('<III', img_header(CF_TRUE_COLOR_ALPHA, w, h), n, b.addr)
    return {'writes': [(b.off, pixels), (b.hdr, dsc)],
            'w': w, 'h': h, 'budget': b.size, 'dsc': dsc_addr,
            'orig': (b.w, b.h)}


def apply(img, writes):
    """A copy of the image with byte ranges overwritten: [(offset, bytes)]."""
    import lv_font
    body = bytearray(img.body)
    for off, data in writes:
        body[off:off + len(data)] = data
    return lv_font.Image(fw=img.fw, body=body)


# --------------------------------------------------------------------------
# free space - for the code path
# --------------------------------------------------------------------------

ROOT_END = 0x8025BF58                  # the part of SDRAM the loader copies in


def _pointers(img):
    """Every SDRAM address the payload holds: each 2-aligned word, and each
    `movw rX` / `movt rX` pair, sorted. Anything the firmware can reach is
    reached through one of these."""
    body = bytes(img.body)
    out = []
    for off, n in ((img.itcm_off, img.itcm_len), (img.sd_off, img.sd_len)):
        seg = body[off:off + n]
        if len(seg) & 1:
            seg = seg[:-1]
        try:
            import numpy as np
            h = np.frombuffer(seg, dtype='<u2').astype(np.uint32)
            w = h[:-1] | (h[1:] << 16)
            out.extend(int(x) for x in w[(w >= SD) & (w < SD + 0x2000000)])
            # movw rd,#lo ; movt rd,#hi  - four halfwords
            h0, h1, h2, h3 = h[:-3], h[1:-2], h[2:-1], h[3:]
            m = ((h0 & 0xFBF0) == 0xF240) & ((h2 & 0xFBF0) == 0xF2C0) & (((h1 >> 8) & 0xF) == ((h3 >> 8) & 0xF))

            def imm(a, b):
                return ((a & 0xF) << 12) | (((a >> 10) & 1) << 11) | (((b >> 12) & 7) << 8) | (b & 0xFF)
            v = imm(h0[m], h1[m]) | (imm(h2[m], h3[m]) << 16)
            out.extend(int(x) for x in v[(v >= SD) & (v < SD + 0x2000000)])
        except ImportError:
            for i in range(0, len(seg) - 3, 2):
                x = struct.unpack_from('<I', seg, i)[0]
                if SD <= x < SD + 0x2000000:
                    out.append(x)
    return sorted(out)                 # duplicates kept: two pointers are not one


def _read_ranges(img, sym, ranges):
    """Which of `ranges` ([lo, hi) runtime addresses) any of the fifteen screens
    reads while it is built and drawn - so an image the firmware shows, however
    it reaches its descriptor (a literal, or an array it indexes in a loop), is
    caught even when no pointer to it is spelled out.

    Only the candidate ranges are hooked, one hook each: a hook over all of
    copied-in SDRAM calls back into Python for every pixel the screens fetch,
    which made this the slowest part of a build by far. Each range starts three
    bytes early, so a word read that begins just before it still counts.
    Returns the set of indices into `ranges` that were read; cached on the image."""
    key = tuple(ranges)
    cache = getattr(img, '_read_cache', None)
    if cache is None:
        cache = img._read_cache = {}
    if key in cache:
        return cache[key]
    touched = set()

    def on_read(uc, access, addr, size, value, idx):
        touched.add(idx)

    s = lv_emu.Session(img, sym)
    hooks = [s.mu.hook_add(lv_emu._uc.UC_HOOK_MEM_READ, on_read, k, begin=lo - 3, end=hi - 1)
             for k, (lo, hi) in enumerate(ranges)]
    s.mu.ctl_flush_tb()
    for sid in sym.ids:
        try:
            s.open(sid)
            s.draw()
        except Exception:                                 # noqa: BLE001
            pass
    for h in hooks:
        s.mu.hook_del(h)
    cache[key] = touched
    return touched


def free_blocks(img, sym=None):
    """Image blocks in the copied-in part of SDRAM that nothing reaches.

    A block is its pixels followed by its 12-byte descriptor. Two things have
    to be true for it to be free: no word or movw/movt pair anywhere in the
    payload points into it (so no code names it), and no screen reads a byte of
    it while it is drawn (so nothing shows it through an indexed array either).
    The second needs the emulator; without a `sym` only the first is applied,
    which is not enough to write executable code on - `caves` passes one.
    Returns [(payload offset, runtime address, bytes)] in address order."""
    import bisect
    ptrs = _pointers(img)
    body = bytes(img.body)
    out = []
    for b in gfx_index.scan(body):
        if not (img.sd_off <= b.off and b.hdr + 12 <= img.sd_off + img.sd_len):
            continue
        lo = SD + (b.off - img.sd_off)
        hi = SD + (b.hdr - img.sd_off) + 12
        if hi > ROOT_END:
            continue
        i = bisect.bisect_left(ptrs, lo)
        inside = []
        while i < len(ptrs) and ptrs[i] < hi:
            inside.append(ptrs[i])
            i += 1
        own = struct.unpack_from('<I', body, b.hdr + 8)[0]
        if not (all(p == own for p in inside) and inside.count(own) <= 1):
            continue
        out.append((b.off, lo, b.hdr + 12 - b.off))
    if sym is not None and out:
        read = _read_ranges(img, sym, [(lo, lo + n) for _off, lo, n in out])
        out = [c for k, c in enumerate(out) if k not in read]
    return out


def caves(img, want_code, want_data, sym=None):
    """Find room for a stub and for a picture.

    * **code** must run, so it goes in the padding after the last function in
      the ITCM half - executable, always copied in, and gone over by nothing.
    * **data** only has to be read, so it can take an image block the firmware
      allocated and never filled (`gfx_index.grade` == 'junk'): those persist
      in the root SDRAM region and nothing draws them.

    Returns {'code': (payload_off, itcm_addr, len), 'data': (payload_off,
    sdram_addr, len)} or raises if either will not fit.
    """
    body = bytes(img.body)
    # the executable cave: the run of zero bytes that ends the ITCM half
    itcm = body[img.itcm_off:img.itcm_off + img.itcm_len]
    best = None
    i = 0
    while i < len(itcm):
        if itcm[i] == 0:
            j = i
            while j < len(itcm) and itcm[j] == 0:
                j += 1
            if best is None or j - i > best[1] - best[0]:
                best = (i, j)
            i = j
        else:
            i += 1
    if best is None or best[1] - best[0] < want_code:
        raise ValueError('no ITCM cave for %d bytes of code' % want_code)
    # keep off the last word, and start 4-aligned
    c0 = (best[0] + 3) & ~3
    code = (img.itcm_off + c0, c0, best[1] - c0)

    # the data cave: the smallest image block no screen reaches (free_blocks
    # with a Symbols, so the render check runs). The run-time address comes from
    # the file offset through the root region's 1:1 map.
    data = block(img, want_data, sym)
    if data is None:
        raise ValueError('no unused image block for %d bytes of picture' % want_data)
    return {'code': code, 'data': data}


def block(img, want, sym=None):
    """(payload offset, 4-aligned runtime address, bytes available) of a free
    block that holds `want` bytes, or None. With `sym` the render check is
    applied - which is what makes a block safe for code. An all-zero block is
    preferred, so that removing the patch (zeroing it) leaves the payload byte
    for byte as it was; then the smallest that fits."""
    body = bytes(img.body)
    best = None
    for off, addr, size in free_blocks(img, sym):
        pad = (-addr) & 3
        if size - pad < want:
            continue
        zero = 0 if body[off + pad:off + pad + want] == b'\0' * want else 1
        key = (zero, size)
        if best is None or key < best[0]:
            best = (key, (off + pad, addr + pad, size - pad))
    return best[1] if best else None


# --------------------------------------------------------------------------
# a new widget - a picture, a stub, and a repointed handler
# --------------------------------------------------------------------------

def _movw(rd, v):
    v &= 0xFFFF
    imm4, i, imm3, imm8 = (v >> 12) & 0xF, (v >> 11) & 1, (v >> 8) & 7, v & 0xFF
    return struct.pack('<HH', 0xF240 | (i << 10) | imm4, (imm3 << 12) | (rd << 8) | imm8)


def _movt(rd, v):
    v = (v >> 16) & 0xFFFF
    imm4, i, imm3, imm8 = (v >> 12) & 0xF, (v >> 11) & 1, (v >> 8) & 7, v & 0xFF
    return struct.pack('<HH', 0xF2C0 | (i << 10) | imm4, (imm3 << 12) | (rd << 8) | imm8)


def _ld32(rd, v):
    """rd = a full 32-bit constant, movw then movt."""
    return _movw(rd, v) + _movt(rd, v)


STUB_ORIG_AT = 4                     # the original handler is loaded here, movw+movt


def build_stub(orig, lv_img_create, lv_img_set_src, lv_obj_set_pos, table_addr):
    """Thumb that runs the original screen handler and then puts a list of
    images on the screen it built.

    Entered exactly as a handler is (`bx` from the screen switch) with r0 = the
    screen-manager context and r1 = its argument. The context holds the main
    container the handler just made at +0x28, and that container's parent is the
    screen root; each new image goes on the root, so it is drawn after
    everything and lies on top.

    `table_addr` points at `count` then `count` records of
    (descriptor, x, y), each a word, in a cave. The loop walks it, creating one
    `lv_img` per record. Every call is `blx` to an odd (Thumb) address, and the
    original handler is loaded at a fixed spot so it can be read back when the
    stub is rebuilt."""
    b = bytearray()
    b += struct.pack('<H', 0xB5F0)               # push {r4,r5,r6,r7,lr}
    b += struct.pack('<H', 0x4607)               # mov  r7, r0        context
    assert len(b) == STUB_ORIG_AT
    b += _ld32(3, orig | 1)                      # r3 = original handler
    b += struct.pack('<H', 0x4798)               # blx  r3            orig(r0,r1)
    b += _ld32(6, table_addr)                    # r6 = table
    b += struct.pack('<H', 0x6835)               # ldr  r5, [r6]      count
    b += struct.pack('<H', 0x3604)               # adds r6, #4
    loop = len(b)
    b += struct.pack('<H', 0x6AB8)               # ldr  r0, [r7, #0x28]  container
    b += struct.pack('<H', 0x6840)               # ldr  r0, [r0, #4]     screen root
    b += _ld32(3, lv_img_create | 1)
    b += struct.pack('<H', 0x4798)               # blx  r3            r0 = new img
    b += struct.pack('<H', 0x4604)               # mov  r4, r0        save obj
    b += struct.pack('<H', 0x6831)               # ldr  r1, [r6]      descriptor
    b += _ld32(3, lv_img_set_src | 1)
    b += struct.pack('<H', 0x4798)               # blx  r3            set_src(obj, dsc)
    b += struct.pack('<H', 0x4620)               # mov  r0, r4        obj
    b += struct.pack('<H', 0x6871)               # ldr  r1, [r6, #4]  x
    b += struct.pack('<H', 0x68B2)               # ldr  r2, [r6, #8]  y
    b += _ld32(3, lv_obj_set_pos | 1)
    b += struct.pack('<H', 0x4798)               # blx  r3            set_pos(obj, x, y)
    b += struct.pack('<H', 0x360C)               # adds r6, #12
    b += struct.pack('<H', 0x3D01)               # subs r5, #1
    off = (loop - (len(b) + 4)) >> 1             # bne loop  (T1: 1101 0001 imm8)
    b += struct.pack('<H', 0xD100 | (off & 0xFF))
    b += struct.pack('<H', 0x2000)               # movs r0, #0
    b += struct.pack('<H', 0xBDF0)               # pop  {r4,r5,r6,r7,pc}
    return bytes(b)


def read_orig(img, stub_addr):
    """The original handler a stub wraps, decoded from its movw/movt pair, so a
    screen that already has injected images can be rebuilt without losing the
    real handler."""
    o = code_off(img, stub_addr + STUB_ORIG_AT)
    w1, w2, w3, w4 = struct.unpack_from('<4H', img.body, o)
    lo = ((w1 & 0xF) << 12) | (((w1 >> 10) & 1) << 11) | (((w2 >> 12) & 7) << 8) | (w2 & 0xFF)
    hi = ((w3 & 0xF) << 12) | (((w3 >> 10) & 1) << 11) | (((w4 >> 12) & 7) << 8) | (w4 & 0xFF)
    return ((hi << 16) | lo) & ~1


def code_off(img, addr):
    return lv_emu.code_off(img, addr, 4)


def handler_slot(img, sym, table_h0):
    """The payload offset of the first-handler pointer in the ITCM literal
    pool, given its value. It is loaded once, in ui_init, so its 4 bytes occur
    once in the ITCM half; refuse if that is not so, rather than patch the
    wrong word."""
    itcm = bytes(img.body[img.itcm_off:img.itcm_off + img.itcm_len])
    needle = struct.pack('<I', table_h0)
    hits = [i for i in range(0, len(itcm) - 3, 4) if itcm[i:i + 4] == needle]
    if len(hits) != 1:
        raise ValueError('the handler pointer 0x%08X occurs %d times, not once'
                         % (table_h0, len(hits)))
    return img.itcm_off + hits[0]


def plan_new(img, sym, screen_id, entries, img_create, set_src, set_pos, h0,
             link_ptr=None):
    """Everything to add new image widgets to a screen.

    `entries` is a list of (pil, x, y, w, h); `h0` is the screen's original
    first handler (read from the switch table, or from a stub already there).
    `link_ptr` is what the handler pointer holds now - the original handler on a
    clean image, or the previous stub on a re-inject - and is what locates the
    pointer to rewrite. Returns {'writes', 'stub_addr', 'table_addr', 'items'}.
    """
    if link_ptr is None:
        link_ptr = h0 | 1
    items = []
    for pil, x, y, w, h in entries:
        w = int(w or pil.size[0])
        h = int(h or pil.size[1])
        items.append({'pixels': encode(pil, w, h), 'x': int(x), 'y': int(y),
                      'w': w, 'h': h})
    n = len(items)
    table_len = 4 + n * 12
    desc_len = n * 12
    total = table_len + desc_len + sum(len(it['pixels']) for it in items)

    probe = build_stub(h0, img_create, set_src, set_pos, SD)
    cav = caves(img, len(probe), total, sym)
    data_off, data_addr, _ = cav['data']
    code_off, code_addr, _ = cav['code']

    # [count | (dsc,x,y) * n | descriptors | pixels], descriptors 4-aligned
    desc_addr = data_addr + table_len
    pix_addr = desc_addr + desc_len
    blob = bytearray()
    table = struct.pack('<I', n)
    descs = bytearray()
    pixels = bytearray()
    po = pix_addr
    for i, it in enumerate(items):
        da = desc_addr + i * 12
        it['dsc'] = da
        table += struct.pack('<Iii', da, it['x'], it['y'])
        descs += struct.pack('<III', img_header(CF_TRUE_COLOR_ALPHA, it['w'], it['h']),
                             len(it['pixels']), po)
        pixels += it['pixels']
        po += len(it['pixels'])
    blob = table + bytes(descs) + bytes(pixels)

    stub = build_stub(h0, img_create, set_src, set_pos, data_addr)
    writes = [(data_off, blob),
              (code_off, stub),
              (handler_slot(img, sym, link_ptr), struct.pack('<I', code_addr | 1))]
    return {'writes': writes, 'stub_addr': code_addr, 'table_addr': data_addr,
            'data_addr': data_addr, 'orig_h0': h0,
            'items': [{'dsc': it['dsc'], 'x': it['x'], 'y': it['y'],
                       'w': it['w'], 'h': it['h']} for it in items]}


def current_h0(img, sym, session, screen_id):
    """The screen's original first handler - straight from the switch table, or,
    if we have already pointed it at a stub in the ITCM cave, read back out of
    that stub."""
    h0 = session.u32(sym.table + screen_id * 0xC)
    a = h0 & ~1
    # a real handler lives in SDRAM (0x8000xxxx); an address inside ITCM is our
    # own stub, and the handler it wraps is written into it
    if a < sym.itcm_len:
        return read_orig(img, a)
    return h0


if __name__ == '__main__':
    print(__doc__.strip())
