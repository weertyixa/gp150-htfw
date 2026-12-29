#!/usr/bin/env python3
"""lv_bank.py - banks of presets on the footswitches, in the firmware.

Stock, the two footswitches step through all 200 presets one at a time: FS1
down, FS2 up, on the press. This puts banks on them instead:

* the presets are grouped into BANKS banks of SIZE (default 5 x 3: bank 1 is
  presets 1-3, bank 5 is 13-15);
* a **single** tap steps inside the bank - FS1 back, FS2 forward, wrapping at
  its ends;
* a **double** tap (the second press within WINDOW ms, default 350) changes
  the bank - FS1 up, FS2 down - and lands on the bank's first preset;
* a tap from outside the banks (preset 16 and up) goes to bank 1.

A single tap only counts once the window has passed without a second one, so
a double tap never plays the preset in between.

How it gets in (FINDINGS §39). The interface loop dispatches every button
message by its code - class 2, key 8 or 9, action 1 is a footswitch press - to
the handler the current screen registered for it, out of a constant table of
(code, handler) pairs in the payload. The performance and home screens each
register one press handler for both switches; those two pointers are pointed at
a small piece of code which, in Patch mode, handles the tap itself and
otherwise (Stomp mode, a dialog in the way) passes the message to the original
untouched. The same screens' periodic handlers - run every 40-50 ms from the
screen table - are wrapped, so a single tap fires when its window runs out.

The code goes into an image block the firmware allocated and never filled, in
the part of SDRAM the bootloader copies and the MPU leaves executable (region 7,
0x80000000-0x81FFFFFF, XN=0). It keeps no memory of its own: the tap it waits
on lives in the last eight bytes of the screen context, which nothing but the
screen switch writes - with zeros, so a pending tap never outlives the screen.
Everything it calls is the firmware's: the millisecond tick, the current-preset
getter, and the preset select the stock handler uses.

It is position-independent Thumb-2 with a literal pool after it, so CODE is the
whole program and only the pool is filled in per image. `build()` regenerates
CODE from ASM with keystone, for anyone changing the logic.

Nothing is written unless the patched image, run in `lv_emu`, does exactly what
is described above when its footswitches are pressed, on both screens.

    lv_bank.py plan    <fw.bin> [--banks 5 --size 3 --window 350]
    lv_bank.py install <fw.bin> <out.bin> [--banks 5 --size 3 --window 350]
    lv_bank.py remove  <fw.bin> <out.bin>
"""

import os
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import lv_emu                                             # noqa: E402
import lv_inject                                          # noqa: E402
import thumb_imm                                          # noqa: E402

SD = lv_emu.SD
MAGIC = b'GPXBANK1'
PEND, SCR, TIME = 0x7F8, 0x7F9, 0x7FC        # in the screen context
PRESS = {0x08: 0x10802, 0x09: 0x10902}       # class 2, key, action 1
SCREENS = (0x01, 0x02)                        # performance, home

ASM = r'''
down1:  ldr r3, od1
        b down_common
tick1:  ldr r3, ot1
        b tick_common
down2:  ldr r3, od2
        b down_common
tick2:  ldr r3, ot2
        b tick_common

@ a footswitch press: r0 = screen context, r1 = the message, r3 = the original
down_common:
        push {r4, r5, r6, r7, lr}
        mov r4, r0
        mov r7, r3
        ldrb r2, [r4, #0x1c]          @ 0 = Patch mode
        ldrb r3, [r4, #0x1e]          @ a dialog in the way
        orrs r2, r3
        bne d_orig
        ldrb r5, [r1, #1]             @ key: 8 = FS1, 9 = FS2
        subs r5, #8
        cmp r5, #1
        bhi d_orig
        ldr r0, f_tick
        blx r0
        mov r6, r0                    @ now, ms
        ldrb.w r0, [r4, #PEND]        @ a tap waiting: its key + 1
        cbz r0, d_arm
        ldr.w r1, [r4, #TIME]
        subs r1, r6, r1
        adds r2, r5, #1
        cmp r0, r2
        bne d_settle
        ldr r2, k_window
        cmp r1, r2
        bhs d_settle
        movs r0, #0                   @ the same switch, in time: a double tap
        strb.w r0, [r4, #PEND]
        mov r0, r5
        bl bank
        b d_done
d_settle:                             @ the waiting tap was a single one
        subs r0, #1
        bl step
d_arm:
        adds r0, r5, #1
        strb.w r0, [r4, #PEND]
        ldr r0, p_ui
        ldrb r0, [r0]
        strb.w r0, [r4, #SCR]
        str.w r6, [r4, #TIME]
d_done:
        movs r0, #0
        pop {r4, r5, r6, r7, pc}
d_orig:
        mov r0, r4
        mov r3, r7
        pop {r4, r5, r6, r7, lr}
        bx r3

@ the screen's periodic handler: r0 = context, r3 = the original
tick_common:
        push {r4, lr}
        mov r4, r0
        blx r3
        ldrb.w r0, [r4, #PEND]
        cbz r0, t_done
        ldr r1, p_ui
        ldrb r1, [r1]
        ldrb.w r2, [r4, #SCR]
        cmp r1, r2
        bne t_drop
        ldr r0, f_tick
        blx r0
        ldr.w r1, [r4, #TIME]
        subs r0, r0, r1
        ldr r1, k_window
        cmp r0, r1
        blo t_done
        ldrb.w r0, [r4, #PEND]
        subs r0, #1
        movs r1, #0
        strb.w r1, [r4, #PEND]
        bl step
        b t_done
t_drop:
        movs r0, #0
        strb.w r0, [r4, #PEND]
t_done:
        movs r0, #0
        pop {r4, pc}

@ step(key): inside the bank, FS1 back, FS2 forward
step:
        push {r4, r5, r6, lr}
        mov r6, r0
        ldr r0, p_cur
        ldrh r0, [r0]
        ldr r3, k_size
        udiv r4, r0, r3
        mls r5, r4, r3, r0
        ldr r2, k_banks
        cmp r4, r2
        bhs s_first
        cbz r6, s_prev
        adds r5, #1
        cmp r5, r3
        it hs
        movhs r5, #0
        b s_go
s_prev:
        cbnz r5, s_dec
        mov r5, r3
s_dec:
        subs r5, #1
        b s_go
s_first:
        movs r4, #0
        movs r5, #0
s_go:
        mla r0, r4, r3, r5
        ldr r1, f_select
        blx r1
        pop {r4, r5, r6, pc}

@ bank(key): FS1 up, FS2 down, to the bank's first preset
bank:
        push {r4, r5, r6, lr}
        mov r6, r0
        ldr r0, p_cur
        ldrh r0, [r0]
        ldr r3, k_size
        udiv r4, r0, r3
        ldr r2, k_banks
        cmp r4, r2
        bhs b_first
        cbnz r6, b_down
        adds r4, #1
        cmp r4, r2
        it hs
        movhs r4, #0
        b b_go
b_down:
        cbnz r4, b_dec
        mov r4, r2
b_dec:
        subs r4, #1
        b b_go
b_first:
        movs r4, #0
b_go:
        mul r0, r4, r3
        ldr r1, f_select
        blx r1
        pop {r4, r5, r6, pc}

        .align 2
f_tick:   .word 0
p_cur:    .word 0
f_select: .word 0
p_ui:     .word 0
k_window: .word 0
k_size:   .word 0
k_banks:  .word 0
od1:      .word 0
ot1:      .word 0
od2:      .word 0
ot2:      .word 0
'''

CODE = bytes.fromhex(
    '514b05e0514b37e0514b01e0514b33e0f0b504461f46227fa37f1a4327d14d78083d012d'
    '23d841488047064694f8f80790b1d4f8fc17711a6a1c904209d13f4a914206d2002084f8'
    'f807284600f053f80be0013800f032f8681c84f8f8073648007884f8f907c4f8fc670020'
    'f0bd20463b46bde8f040184710b50446984794f8f807c8b12c49097894f8f927914210d1'
    '26488047d4f8fc17401a284988420bd394f8f8070138002184f8f81700f006f802e00020'
    '84f8f807002010bd70b506461b4800881e4bb0fbf3f404fb13051d4a944209d226b10135'
    '9d4228bf002505e005b91d46013d01e00024002504fb03501049884770bd70b506460d48'
    '0088104bb0fbf3f40f4a944209d226b90134944228bf002404e004b91446013c00e00024'
    '04fb03f00349884770bd00bf')
LITS = ('f_tick', 'p_cur', 'f_select', 'p_ui', 'k_window', 'k_size', 'k_banks',
        'od1', 'ot1', 'od2', 'ot2')
ENTRY = {'down1': 0, 'tick1': 4, 'down2': 8, 'tick2': 12}
SIZE = len(MAGIC) + len(CODE) + 4 * len(LITS)


def build():
    """Assemble ASM with keystone and return the code (dev only); it must come
    out the same at two addresses, and equal CODE."""
    from keystone import Ks, KS_ARCH_ARM, KS_MODE_THUMB, KS_MODE_V8
    src = ASM.replace('#PEND', '#%d' % PEND).replace('#SCR', '#%d' % SCR) \
             .replace('#TIME', '#%d' % TIME)
    ks = Ks(KS_ARCH_ARM, KS_MODE_THUMB | KS_MODE_V8)
    a = bytes(ks.asm(src, 0x80100000)[0])
    b = bytes(ks.asm(src, 0x80200004)[0])
    assert a == b, 'not position independent'
    return a[:len(a) - 4 * len(LITS)]


# --------------------------------------------------------------------------
# what the image provides
# --------------------------------------------------------------------------

def find_select(img, down):
    """The preset select: the call right after the stock handler's
    `n = (n + 1) % 200`, whose last two instructions are
    `add.w r0, r0, r1, lsl #3 ; uxtb r0, r0`."""
    code, base = lv_emu.code_space(img, down)
    i = code.find(b'\x00\xeb\xc1\x00\xc0\xb2', down - base, down - base + 0x200)
    if i < 0:
        raise ValueError('the preset step was not found in 0x%X' % down)
    t = thumb_imm._bl(code, i + 6)
    if t is None:
        raise ValueError('no call after the preset step in 0x%X' % down)
    return base + i + 6 + t


def find_current(s, select):
    """The RAM halfword that holds the selected preset, found by watching:
    select 37, 5, 37 again, and keep the one halfword that followed all three.
    The select stores it at once, before it decides whether the DSP load is
    due (it skips loads less than 400 ms apart), so this is the preset the
    player last picked rather than the last one loaded."""
    base, size = 0x20200000, 0x100000
    seen = []
    for n in (37, 5, 37):
        s.run(select, n)
        seen.append((bytes(s.mu.mem_read(base, size)), n))
    try:
        import numpy as np
        ok = np.ones(size // 2, dtype=bool)
        for m, n in seen:
            ok &= np.frombuffer(m, dtype='<u2') == n
        hits = [base + 2 * int(i) for i in np.nonzero(ok)[0]]
    except ImportError:
        hits = [base + i for i in range(0, size - 1, 2)
                if all(m[i] == n and m[i + 1] == 0 for m, n in seen)]
    if not hits:
        raise ValueError('the selected preset was not seen in RAM')
    # the select keeps it once and the current patch record copies it; take
    # the one the select writes first
    # one 2-byte hook per candidate: a hook over the whole megabyte fires for
    # every write the select's DSP handshake makes - millions of them
    order = []
    hs = [s.mu.hook_add(lv_emu._uc.UC_HOOK_MEM_WRITE,
                        lambda uc, acc, a, sz, v, d: order.append(d) if d not in order else None,
                        h, begin=h, end=h + 1)
          for h in hits]
    s.mu.ctl_flush_tb()
    try:
        s.run(select, 9)
    finally:
        for x in hs:
            s.mu.hook_del(x)
        s.mu.ctl_flush_tb()
    if not order:
        raise ValueError('the select did not write the preset where it was seen')
    s.run(select, 0)                   # leave it on the first preset, a clean start
    return order[0]


def _unique(img, data):
    body = bytes(img.body)
    hits, i = [], body.find(data)
    while i >= 0:
        hits.append(i)
        i = body.find(data, i + 1)
    return hits


def anchors(img, sym, s=None):
    """Everything the patch calls or rewrites, for a stock image."""
    s = s or lv_emu.Session(img, sym)
    if sym.clock is None:
        raise ValueError('the millisecond clock was not found')
    out = {'tick': sym.clock, 'screens': []}
    for sid in SCREENS:
        s.open(sid)
        h = s.handlers()
        down = h.get(PRESS[0x08])
        if down is None or h.get(PRESS[0x09]) != down:
            raise ValueError('screen 0x%02X has no shared footswitch press handler' % sid)
        pairs = []
        for code in PRESS.values():
            hits = _unique(img, struct.pack('<II', code, down))
            if len(hits) != 1:
                raise ValueError('handler pair %X->%X found %d times' % (code, down, len(hits)))
            pairs.append(hits[0] + 4)                        # the pointer half
        h2 = s.u32(sym.table + sid * 0xC + 8)
        out['screens'].append({'id': sid, 'down': down, 'pairs': pairs, 'periodic': h2,
                               'slot': lv_inject.handler_slot(img, sym, h2),
                               'select': find_select(img, down & ~1)})
    sel = set(x['select'] for x in out['screens'])
    if len(sel) != 1:
        raise ValueError('the two screens select presets differently')
    out['select'] = sel.pop()
    out['current'] = find_current(s, out['select'])
    return out


# --------------------------------------------------------------------------
# where it goes
# --------------------------------------------------------------------------

def installed(img):
    """(payload offset, runtime address) of an installed patch, or None."""
    i = bytes(img.body).find(MAGIC, img.sd_off, img.sd_off + img.sd_len)
    if i < 0:
        return None
    return i, SD + (i - img.sd_off)


def current_var(img, sym, s):
    """The RAM halfword that holds the selected preset, whether or not banks
    are installed. Stock: find the select in the screen's own handler. Banked:
    the handler is our stub, so the select comes from the patch's pool. Either
    way the variable is found by watching which halfword the select writes."""
    if installed(img) is not None:
        select = pool(img)['f_select'] & ~1
    else:
        s.open(0x01)
        down = s.handlers().get(PRESS[0x08])
        if down is None:
            raise ValueError('the performance screen has no footswitch handler')
        select = find_select(img, down & ~1)
    return find_current(s, select)


def pool(img):
    """The literal pool of the installed patch, by name."""
    off, _addr = installed(img)
    vals = struct.unpack_from('<%dI' % len(LITS), img.body, off + len(MAGIC) + len(CODE))
    return dict(zip(LITS, vals))


def _block(img, sym):
    """The smallest image block no screen reaches (lv_inject.free_blocks with
    the render check) that holds the patch."""
    b = lv_inject.block(img, SIZE, sym)
    if b is None:
        raise ValueError('no unused block for %d bytes' % SIZE)
    return b[0], b[1]


def remove(img):
    """The writes that put the stock handlers back."""
    cur = installed(img)
    if cur is None:
        raise ValueError('banks are not installed')
    off, addr = cur
    old = pool(img)
    code = addr + len(MAGIC)
    writes = [(off, b'\0' * SIZE)]
    for n in (1, 2):
        for kind, entry in (('od', 'down'), ('ot', 'tick')):
            ptr = struct.pack('<I', (code + ENTRY['%s%d' % (entry, n)]) | 1)
            for i in _unique(img, ptr):
                if not off <= i < off + SIZE:
                    writes.append((i, struct.pack('<I', old['%s%d' % (kind, n)])))
    return writes


def plan(img, sym, banks=5, size=3, window=350):
    """The writes that install banks, and the emulator's verdict on them. On an
    image that has them already, the stock handlers are put back first and the
    same block is reused, so installing again only changes the settings."""
    if not (1 <= size <= 50 and 1 <= banks and banks * size <= 200 and 100 <= window <= 2000):
        raise ValueError('banks x size must fit the 200 presets, window 100-2000 ms')
    base, where = img, None
    if installed(img) is not None:
        where = installed(img)
        base = lv_inject.apply(img, remove(img))
    a = anchors(base, sym)
    off, addr = where or _block(base, sym)
    code = addr + len(MAGIC)
    s1, s2 = a['screens']
    lit = {'f_tick': a['tick'] | 1, 'p_cur': a['current'], 'f_select': a['select'] | 1,
           'p_ui': sym.state, 'k_window': int(window), 'k_size': int(size), 'k_banks': int(banks),
           'od1': s1['down'], 'ot1': s1['periodic'], 'od2': s2['down'], 'ot2': s2['periodic']}
    blob = MAGIC + CODE + b''.join(struct.pack('<I', lit[k] & 0xFFFFFFFF) for k in LITS)
    writes = [] if where is None else remove(img)
    writes.append((off, blob))
    for n, sc in enumerate(a['screens'], 1):
        for p in sc['pairs']:
            writes.append((p, struct.pack('<I', (code + ENTRY['down%d' % n]) | 1)))
        writes.append((sc['slot'], struct.pack('<I', (code + ENTRY['tick%d' % n]) | 1)))
    out = lv_inject.apply(img, writes)
    test = verify(out, a, banks, size, window) + same_screens(base, out)
    return {'writes': writes, 'addr': code, 'bytes': len(blob), 'banks': banks, 'size': size,
            'window': window, 'screens': list(SCREENS), 'test': test,
            'ok': all(t['ok'] for t in test)}


# --------------------------------------------------------------------------
# the proof
# --------------------------------------------------------------------------

def verify(img, a, banks=5, size=3, window=350):
    """Run the patched firmware and press its footswitches: a list of (what
    was done, the preset expected after it, the preset it is) on both
    screens, plus Stomp mode still reaching the stock handler."""
    sym = lv_emu.Symbols(img)
    last = size * banks - 1
    out = []
    for sid in SCREENS:
        s = lv_emu.Session(img, sym)
        s.open(sid)
        s.draw()
        s.run(a['select'], 0)
        s.advance(600)

        def cur():
            return struct.unpack('<H', s.mu.mem_read(a['current'], 2))[0]

        def tap(key):
            s.press(key, 1)
            s.press(key, 3)

        def single(key):
            tap(key)
            s.advance(window + 100)

        def double(key):
            tap(key)
            s.advance(window // 3)
            tap(key)
            s.advance(window + 100)

        # what each gesture should do, as a reference the test measures against
        def expect(p, gesture):
            bank, idx = p // size, p % size
            if bank >= banks:                        # from outside the banks
                return 0
            if gesture == 'FS2':
                return bank * size + (idx + 1) % size
            if gesture == 'FS1':
                return bank * size + (idx - 1) % size
            if gesture == '2xFS1':
                return ((bank + 1) % banks) * size
            return ((bank - 1) % banks) * size       # 2xFS2

        plan_steps = (['FS2'] * (size + 1) + ['FS1', '2xFS1', '2xFS1', '2xFS2',
                      '2xFS2', '2xFS2', 'FS1'] + ['2xFS1'] * banks)
        how = {'FS1': (single, 0x08), 'FS2': (single, 0x09),
               '2xFS1': (double, 0x08), '2xFS2': (double, 0x09)}
        p = 0
        for g in plan_steps:
            fn, key = how[g]
            p = expect(p, g)
            fn(key)
            got = cur()
            out.append({'screen': sid, 'do': g, 'want': p, 'got': got, 'ok': got == p})
            p = got                                  # follow the device, so one miss is one line
        # Stomp mode goes to the stock handler, which toggles an effect and
        # leaves the preset alone
        before = cur()
        s.mu.mem_write(sym.ctx + 0x1C, b'\x01')
        single(0x09)
        after = cur()
        out.append({'screen': sid, 'do': 'Stomp FS2', 'want': before, 'got': after, 'ok': after == before})
        out.append({'screen': sid, 'do': 'errors', 'want': 0, 'got': len(s.errors), 'ok': not s.errors})
    return out


def same_screens(before, after):
    """Every screen draws exactly as it did: the patch must change what the
    footswitches do and nothing anyone sees."""
    import hashlib

    def frames(img):
        # one boot; every screen then starts from the same clean post-boot
        # state (a snapshot), as a fresh session would, without the boot or
        # the geometry tracing a Shot does
        sym = lv_emu.Symbols(img)
        s = lv_emu.Session(img, sym)
        clean = s.snapshot()
        out = {}
        for sid in sorted(sym.ids):
            s.restore(clean)
            s.open(sid)
            out[sid] = hashlib.sha1(s.draw()).digest()
        return out

    fb, fa = frames(before), frames(after)
    bad = ['0x%02X' % sid for sid in fb if fb[sid] != fa.get(sid)]
    return [{'screen': 0, 'do': 'screens', 'want': 'same', 'got': ', '.join(bad) or 'same', 'ok': not bad}]


# --------------------------------------------------------------------------
# command line
# --------------------------------------------------------------------------

def _opts(argv):
    o, rest, i = {'banks': 5, 'size': 3, 'window': 350}, [], 0
    while i < len(argv):
        if argv[i] in ('--banks', '--size', '--window'):
            o[argv[i][2:]] = int(argv[i + 1])
            i += 2
        else:
            rest.append(argv[i])
            i += 1
    return o, rest


def report(p):
    lines = ['code at 0x%08X, %d bytes; screens %s; %d banks x %d, double tap within %d ms'
             % (p['addr'], p['bytes'], ', '.join('0x%02X' % x for x in p['screens']),
                p['banks'], p['size'], p['window'])]
    for t in p['test']:
        lines.append('  screen 0x%02X %-9s want %-4s got %-4s %s'
                     % (t['screen'], t['do'], t['want'], t['got'], 'ok' if t['ok'] else 'FAIL'))
    lines.append('verdict: %s' % ('works' if p['ok'] else 'NOT WRITTEN - the emulator disagrees'))
    return '\n'.join(lines)


def main(argv):
    if not argv:
        print(__doc__.strip())
        return 1
    import lv_font
    cmd, (opt, args) = argv[0], _opts(argv[1:])
    img = lv_font.Image(args[0])
    sym = lv_emu.Symbols(img)
    if cmd == 'plan':
        print(report(plan(img, sym, **opt)))
        return 0
    if cmd == 'install' and len(args) == 2:
        p = plan(img, sym, **opt)
        print(report(p))
        if not p['ok']:
            return 2
        lv_inject.apply(img, p['writes']).save(args[1])
        print('written %s' % args[1])
        return 0
    if cmd == 'remove' and len(args) == 2:
        lv_inject.apply(img, remove(img)).save(args[1])
        print('stock footswitches back, written %s' % args[1])
        return 0
    print(__doc__.strip())
    return 1


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
