#!/usr/bin/env python3
"""Behaviour tests for our E16 firmware's core (e16/core/ui.c) with the simulator's stand-in board
(host/e16_sim.py), in virtual time: scripted hands, what the E16's screen shows read back glyph by
glyph (the SDK's font), its rings read back LED by LED, and the stand-in's model checked.

  host/e16_test.py                    all tests
  host/e16_test.py -k assign          the tests whose name has "assign"
  host/e16_test.py --asan             the core under AddressSanitizer + UBSan: a memory error or
                                      undefined behaviour in the firmware's code aborts the run
  host/e16_test.py --steps 20000      a longer monkey test (random hands, invariants each step)
  host/e16_test.py --seed 5           another monkey / fuzz sequence
  host/e16_test.py --card DIR         with a copy of the SD card (real samples and tables)

A failure in the core (e16/core/ui.c) is a firmware bug; in host/e16_sim.py's Board, a bug of the
stand-in, which is the prototype of the board's E16 layer.
"""
import argparse
import math
import os
import random
import re
import subprocess
import sys
import time
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host"))
import e16_sim as E  # noqa: E402

P = E.P
INST = {"drums": 0, "melody 1": 1, "melody 2": 2, "harmony": 3, "synth osc": 4, "synth filter+env": 5, "synth mod": 6,
        "synth routes": 7, "cutter": 8, "reverb": 9}  # their encoders on Shift's page


# ---- reading the screen back ----

def load_font():
    src = open(os.path.join(ROOT, "deps", "E16-SDK", "examples", "common", "font.h")).read()
    rows = re.findall(r"\{\s*((?:0x[0-9A-Fa-f]{2}\s*,\s*){4}0x[0-9A-Fa-f]{2})\s*\}", src)
    assert len(rows) == 95, len(rows)
    glyphs = {}
    for i, r in enumerate(rows):
        glyphs.setdefault(tuple(int(x, 16) for x in r.split(",")), chr(32 + i))
    return glyphs


GLYPHS = load_font()


class Screen:
    """the 128x64 frame as text: lines by display page, at scale 1 or 2, inverted or not"""

    def __init__(self, fb):
        self.fb = fb

    def col(self, page, x, scale, inv):
        if scale == 1:
            c = self.fb[page * 128 + x]
        else:
            w = self.fb[page * 128 + x] | self.fb[(page + 1) * 128 + x] << 8
            c = sum(1 << k for k in range(8) if w >> (2 * k) & 1)
        return (~c if inv else c) & 0x7F

    def inverted(self, page, x0=0, x1=128):
        """more than half of the text rows' pixels lit: drawn inverted (text alone is sparse)"""
        lit = sum(bin(self.fb[page * 128 + x] & 0x7F).count("1") for x in range(x0, x1))
        return lit > 7 * (x1 - x0) // 2

    def text(self, page, x0=0, x1=128, scale=1, inv=None):
        if inv is None:
            inv = scale == 1 and self.inverted(page, x0, x1)
        cols = [self.col(page, x, scale, inv) for x in range(x0, x1)]
        best, best_score = "", -10 ** 9
        for phase in range(scale):
            cs = cols[phase::scale]
            for off in range(5):
                s = "".join(GLYPHS.get(tuple(cs[j:j + 5]), "\0") for j in range(off, len(cs) - 4, 5))
                score = sum(ch not in " \0" for ch in s) - 4 * s.count("\0")
                if score > best_score:
                    best, best_score = s, score
        return " ".join(best.replace("\0", "?").split()).strip("?").strip()

    # The upper half: a view with inverted tags over it (the title or caption at the top left, the
    # value at the top right, the ribbon or a status line at the foot); with no view at all, the
    # title, the description and the value large, as plain text.
    def glyph_at(self, page, x, inv=True):
        if x < 0 or x + 5 > 128:
            return None
        return GLYPHS.get(tuple(self.col(page, x + j, 1, inv) for j in range(5)))

    def left_tag(self, page=0):
        """an inverted tag drawn from column 1 (the title, a mode, a view's caption)"""
        out, x = "", 1
        while (g := self.glyph_at(page, x)) is not None:
            out, x = out + g, x + 5
        return " ".join(out.split())

    def right_tag(self, page=0):
        """an inverted tag ending at the right edge (the touched value)"""
        out, x = "", 123
        while (g := self.glyph_at(page, x)) is not None:
            out, x = g + out, x - 5
        return " ".join(out.split())

    def plain_top(self):
        """the upper half drawn without a view (row 0 the title, plain)"""
        return not self.inverted(0, 0, 40) and not self.inverted(3)

    def title(self):
        return self.left_tag() or self.text(0)

    def line(self):
        """the description: the ribbon at the view's foot, else (no view) the second line"""
        return self.text(3, inv=True) if self.inverted(3) else self.text(1)

    def value(self):
        return self.right_tag() or self.text(2, scale=2)

    def note(self):
        return self.text(3, inv=True) if self.inverted(3, 20, 108) else self.text(2)

    def cell(self, i):
        x0 = (i % 4) * 32
        return self.text(4 + i // 4, x0, x0 + 31)

    def labels(self):
        return [self.text(p) for p in range(4, 8)]

    def rows(self):
        """a list's rows (in the upper half)"""
        return [self.text(p, 0, 124) for p in range(0, 4)]


class Rings:
    def __init__(self, leds):
        self.l = leds

    def led(self, r, j):
        o = (r * 16 + j) * 3
        return tuple(self.l[o:o + 3])

    def lit(self, r, floor=8):
        return [j for j in range(16) if max(self.led(r, j)) >= floor]

    def white(self, r, floor=40):
        """LEDs that are white-ish and bright (a mark, a detent tip, a vernier dot)"""
        out = []
        for j in range(16):
            c = self.led(r, j)
            if min(c) >= floor:
                out.append(j)
        return out

    def level(self, r):
        return sum(sum(self.led(r, j)) for j in range(16))

    def max(self):
        return max(self.l)


# ---- a test bench ----

class Bench:
    """a fresh simulator in virtual time, hands, the board's messages recorded"""

    def __init__(self, card=None):
        self.sim = E.Sim(card or (ARGS.card if ARGS else None), virtual=True)
        self.b = self.sim.board
        self.h = E.Hands(self.sim)
        self.sent, self.notes = [], []
        orig = self.b.send

        def rec(m):
            self.sent.append(m)
            if m[4] == P.NOTE:
                self.notes.append((self.sim.vt, self.sim.vt + m[5] * 100, bytes(m[7:-1]).decode()))
            orig(m)

        self.b.send = rec
        self.from_e16 = []
        orig_send = self.sim._send

        def e16_out(p, n):
            self.from_e16.append(bytes(p[:n]))
            return orig_send(p, n)

        self.sim._send = e16_out
        self.sim.cb = type(self.sim.cb)(e16_out)
        self.sim.lib.ui_init(self.sim.cb)
        self.sim.lib.ui_usb(1, self.sim.ms())
        self.b.hello()
        self.h.wait(300)

    def look(self):
        st = self.sim.state()
        return Screen(bytes.fromhex(st["fb"])), Rings(bytes.fromhex(st["leds"]))

    def note_now(self):
        t = self.sim.vt
        return [n for a, b, n in self.notes if a <= t < b]

    def goto(self, inst, page=1):
        if page == 1:
            self.h.shift_pick(INST[inst])
        else:
            self.h.shift_pick(INST[inst], 11 + page)
        name = self.b.insts[self.b.inst][0]
        assert name == inst, f"on {name}, wanted {inst}"
        assert self.b.page == page - 1

    def enc(self, sname):
        for i, c in enumerate(self.b.shown()):
            if c.on and c.sname == sname:
                return i
        raise AssertionError(f"{sname} isn't on {self.b.insts[self.b.inst][0]} page {self.b.page + 1}: "
                             f"{[c.sname for c in self.b.shown() if c.on]}")

    def ctl(self, sname):
        return self.b.shown()[self.enc(sname)]

    def long(self, i):
        self.h.push(i, hold=700)

    def double(self, i):
        self.h.push(i, hold=60)
        self.h.wait(60)
        self.h.push(i, hold=60)

    def routes(self):
        L = self.b.X.L
        return [(L["src"][s.st], L["dst"][d.st], round(a.natural(), 3)) for n, s, d, a in self.b.routes()
                if s.st and d.st and abs(a.natural()) > 1e-4]


def eq(a, b, what=""):
    assert a == b, f"{what}: {a!r} != {b!r}"


def near(a, b, tol, what=""):
    assert abs(a - b) <= tol, f"{what}: {a!r} not within {tol} of {b!r}"


# ---- the tests ----

TESTS = []


def test(f):
    TESTS.append(f)
    return f


@test
def page_and_labels():
    t = Bench()
    scr, _ = t.look()
    eq(scr.title(), "drums 1/2", "title")
    for i, c in enumerate(t.b.shown()):
        if c.on:
            eq(scr.cell(i), E.grid_label(c.name), f"label {i}")


@test
def turn_shows_the_boards_text():
    t = Bench()
    i = t.enc("rate")
    t.h.turn(i, 1, 5, 60)
    scr, _ = t.look()
    eq(scr.value(), t.ctl("rate").text(), "value")
    # the sample view replaces the labels, so the name leads the description
    assert scr.line().startswith("rate: Playhead speed"), scr.line()


@test
def plain_and_fine_steps():
    t = Bench()
    t.goto("synth filter+env")
    c = t.ctl("cutoff")
    c.q = round(c.k_of(1000) * 65536)  # near 1 kHz, where a 16-bit step is ~0.1 Hz
    q0 = c.q
    t.h.turn(t.enc("cutoff"), -1, 3, 80)  # slow: no acceleration
    near(c.q, q0 - 3 * E.STEP, 3, "three plain steps")
    q1 = c.q
    t.h.fine(t.enc("cutoff"), -1, 5)
    near(c.q, q1 - 5 * E.FINE, 5, "five fine steps")
    scr, _ = t.look()
    eq(scr.value(), c.text(), "fine value")
    assert "." in c.text(), f"fine shows the board's digits: {c.text()}"


@test
def fine_turns_are_not_accelerated():
    t = Bench()
    t.goto("synth filter+env")
    c = t.ctl("cutoff")
    q0 = c.q
    t.h.fine(t.enc("cutoff"), -1, 10)  # 40 ms apart, but held: no acceleration either way
    near(c.q, q0 - 10 * E.FINE, 10, "ten fine steps")


@test
def vernier_while_held():
    t = Bench()
    t.goto("synth filter+env")
    i = t.enc("cutoff")
    seen = []
    t.h.fine(i, -1, 3, then=lambda: seen.append(t.look()[1].white(i)))
    assert len(seen[0]) == 1, f"one vernier dot while held: {seen[0]}"
    _, rings = t.look()
    eq(rings.white(i), [], "no dot after letting go")


@test
def detent_holds_and_catches():
    t = Bench()
    c, i = t.ctl("rate"), t.enc("rate")
    eq(c.text(), "1.00x", "starts on its detent")
    t.h.turn(i, 1, 2, 60)
    eq(c.text(), "1.00x", "two steps: held")
    t.h.turn(i, 1, 2, 60)
    assert c.text() != "1.00x", "the third step leaves"
    n0 = len([m for m in t.sent if m[4] == P.TICK])
    t.h.turn(i, -1, 3, 60)
    eq(c.text(), "1.00x", "back: caught by the detent")
    assert len([m for m in t.sent if m[4] == P.TICK]) > n0, "a TICK when reached"
    _, rings = t.look()
    assert rings.white(i), "a white tip on the detent"


@test
def end_of_range_ticks():
    t = Bench()
    t.goto("synth filter+env")
    i = t.enc("cutoff")
    t.h.turn(i, 1, 3, 60)  # already at the top (20 kHz)
    ticks = [m for m in t.sent if m[4] == P.TICK and m[7] == P.T_END]
    assert ticks, "hitting the end sends TICK end"


@test
def tap_switches_on_off():
    t = Bench()
    t.goto("synth osc")
    c, i = t.ctl("aOn"), t.enc("aOn")
    before = c.st
    t.h.push(i)
    t.h.wait(400)
    eq(c.st, 1 - before, "a tap switched it")
    t.h.turn(i, 1, 1, 60)
    t.h.push(i, hold=900)  # a long push isn't a tap
    eq(c.st, 1, "a long push doesn't switch")


@test
def double_tap_default():
    t = Bench()
    c, i = t.ctl("rate"), t.enc("rate")
    t.h.turn(i, 1, 10, 60)
    assert c.text() != "1.00x"
    t.double(i)
    t.h.wait(100)
    eq(c.text(), "1.00x", "back to the default")


@test
def long_push_pins_view_and_shift_alone_unpins():
    t = Bench()
    i = t.enc("bufNum")
    t.long(i)
    eq(t.b.pinned, E.V_SAMPLE, "pinned")
    t.goto("cutter")
    t.h.wait(2000)
    scr, _ = t.look()
    assert scr.left_tag() and not scr.left_tag().startswith("cutter"), f"the sample, pinned: {scr.left_tag()!r}"
    eq(scr.cell(0), E.grid_label(t.b.shown()[0].name), "the labels stay")
    t.h.shift_tap()
    eq(t.b.pinned, P.NO_VIEW, "unpinned")
    t.h.wait(2000)
    scr, _ = t.look()
    assert scr.left_tag().startswith("cutter"), f"the page's own view again: {scr.left_tag()!r}"


@test
def list_follows_the_value():
    t = Bench()
    t.goto("harmony")
    c, i = t.ctl("scale"), t.enc("scale")
    t.h.turn(i, 1, 3, 80)
    scr, _ = t.look()
    rows = scr.rows()
    sel = [r for p, r in enumerate(rows) if scr.inverted(p, 0, 124)]
    eq(len(sel), 1, f"one selected row in {rows}")
    eq(sel[0], c.text(), "the selected row is the value")
    assert scr.inverted(4 + i // 4, (i % 4) * 32, (i % 4) * 32 + 31), "its label below, touched"


@test
def shift_picks_instrument_and_page():
    t = Bench()
    t.goto("synth mod", 3)
    scr, _ = t.look()
    eq(scr.title(), "synth mod 3/4", "title")


@test
def views_follow_the_control():
    t = Bench()
    t.goto("synth filter+env", 2)
    t.h.wait(1600)  # the page's title gives way to the view's caption
    t.h.turn(t.enc("env2D"), -1, 2, 60)
    scr, _ = t.look()
    assert scr.left_tag().startswith("env 2"), scr.left_tag()
    assert scr.line().startswith("env2 d:") or scr.line().startswith("env2 D:"), scr.line()
    t.goto("synth filter+env")
    t.h.turn(t.enc("morphX"), 1, 2, 60)
    scr, _ = t.look()
    assert "LP" in scr.text(2) and "BP" in scr.text(2), [scr.text(p) for p in range(4)]



# -- screen layout v2: the view above, the labels below --

def views_sent(t, kind):
    """the board's VIEW messages of a kind: (id, caption, data)"""
    out = []
    for m in t.sent:
        if m[4] == P.VIEW and m[6] == kind:
            n = m[7]
            out.append((m[5], bytes(m[8:8 + n]).decode(), m[8 + n:-1]))
    return out


@test
def every_page_has_its_view_and_its_labels():
    """nothing touched: each page shows its own view above (title first, then the caption) and its
    labels below"""
    t = Bench()
    for inst, *_ in t.b.insts:
        for p in range(1, len(t.b.pages[[n for n, *_ in t.b.insts].index(inst)]) + 1):
            t.goto(inst, p)
            t.h.wait(200)
            scr, _ = t.look()
            title = f"{inst} {p}/"
            assert scr.title().startswith(title), f"{inst} {p}: the title first: {scr.title()!r}"
            for i, c in enumerate(t.b.shown()):
                if c.on:
                    eq(scr.cell(i), E.grid_label(c.name) if not isinstance(c, E.RouteSlot) else c.label(),
                       f"{inst} {p}: label {i}")
            t.h.wait(1500)
            scr, _ = t.look()
            assert not scr.title().startswith(f"{inst} {p}/"), \
                f"{inst} {p}: the title gave way to the caption: {scr.title()!r}"
            drawn = sum(bin(scr.fb[pg * 128 + x]).count("1") for pg in range(4) for x in range(128))
            assert drawn > 40, f"{inst} {p}: a view in the upper half ({drawn} pixels)"


@test
def value_tag_and_the_ribbon_once():
    t = Bench()
    t.h.wait(1600)
    i = t.enc("rate")
    t.h.turn(i, 1, 2, 60)
    scr, _ = t.look()
    eq(scr.value(), t.ctl("rate").text(), "the value, top right")
    assert scr.line().startswith("rate:"), scr.line()
    assert scr.inverted(4 + i // 4, (i % 4) * 32, (i % 4) * 32 + 31), "its label, touched"
    for _ in range(40):  # keep turning: the ribbon runs once, then goes
        t.h.turn(i, 1 if _ % 2 else -1, 1, 600)
    scr, _ = t.look()
    assert not scr.inverted(3), f"the ribbon has run: {scr.line()!r}"
    eq(scr.value(), t.ctl("rate").text(), "the value still")
    t.h.wait(2000)
    scr, _ = t.look()
    eq(scr.right_tag(), "", "let go: no value")
    t.h.turn(i, 1, 1, 60)
    scr, _ = t.look()
    assert scr.line().startswith("rate:"), f"a new touch: the ribbon again: {scr.line()!r}"


@test
def harmony_shows_the_voices():
    """SCORE: the last chords and the next, bass first; the upper voices move to the nearest chord
    tones (no voice leaps more than a fourth)"""
    t = Bench()
    t.goto("harmony")
    t.h.wait(9000)
    sc = [v for v in views_sent(t, P.K_SCORE) if v[0] == E.V_HARM]
    assert sc, "a SCORE view"
    vid, cap, d = sc[-1]
    n, m, fl = d[0], d[1], d[2]
    assert 3 <= n <= P.SCORE_CHORDS and 3 <= m <= P.SCORE_VOICES, (n, m)
    eq(fl & P.SC_NEXT, P.SC_NEXT, "the next chord, dotted")
    ch = [d[3 + c * m:3 + (c + 1) * m] for c in range(n)]
    for a, b in zip(ch, ch[1:]):
        assert all(x for x in a) and all(abs(x - y) <= 6 for x, y in zip(a[1:], b[1:])), f"voice leading {a} -> {b}"
        assert all(x < y for x, y in zip(a[:1], a[1:])), f"the bass below: {a}"
    assert " bass " in cap, cap
    scr, _ = t.look()
    assert scr.left_tag() == " ".join(cap.split())[:len(scr.left_tag())] and scr.left_tag(), (scr.left_tag(), cap)


def lanes_sent(t):
    """the last ROUTES view's lanes: (sel, part, [(flags, rest, src, amt, dst)])"""
    vid, cap, d = [v for v in views_sent(t, P.K_ROUTES) if v[0] == E.V_ROUTES][-1]
    n, sel, part, d = d[0], d[1], d[2], list(d[3:])
    lanes = []
    for _ in range(n):
        fl, rest, d = d[0], d[1], d[2:]
        txt = []
        for _ in range(3):
            txt.append(bytes(d[1:1 + d[0]]).decode())
            d = d[1 + d[0]:]
        lanes.append((fl, rest, *txt))
    return sel, part, lanes


@test
def short_choices_skip_nothing():
    """quick clicks (a brisk turn, a mouse wheel) on a short choice step a state each (the route's
    source: lfo1 lfo2 lfo3 lfo4); a long one (the system routes' 73 destinations) still accelerates"""
    t = Bench()
    L = t.b.X.L
    t.goto("synth routes")
    i = t.enc("mod1Src")
    s = t.b.routes()[0][1]
    seen = []
    for _ in range(6):
        t.h.turn(i, 1, 1, 8)
        t.h.wait(8)
        seen.append(s.st)
    eq([b - a for a, b in zip(seen, seen[1:])], [1] * 5, f"a state a click: {[L['src'][x] for x in seen]}")
    t.goto("synth routes", 4)
    d = t.b.ctl_of("S", "SR1DST")
    st0 = d.st
    t.h.turn(t.enc("sr1Dst"), 1, 6, 8)
    assert d.st - st0 > 6, f"a long list accelerates: {st0} -> {d.st}"


@test
def routes_as_lanes():
    """the routes' pages: a lane a route in its encoders' row, the source's block, the amount, the
    destination; the touched part inverted (no value tag over the lanes); the sources live (VLIVE)"""
    t = Bench()
    L = t.b.X.L
    t.goto("synth routes")
    t.h.wait(1600)
    sel, part, lanes = lanes_sent(t)
    eq(len(lanes), 4, "four lanes")
    eq(sel, 127, "idle: none touched")
    scr, _ = t.look()
    for k, (n, s, d, a) in enumerate(t.b.routes()[:4]):
        fl, rest, st, at, dt = lanes[k]
        eq(st, E.route_src_short(L["src"][s.st]), f"lane {k}: the source")
        eq(dt, E.route_dst_short(L["dst"][d.st]), f"lane {k}: the destination")
        eq(bool(fl & P.RL_OFF), round(a.natural() * 100) == 0, f"lane {k}: amount 0 or not")
        if st:
            eq(scr.text(k, 0, 21, inv=True), st, f"lane {k}: the block reads")
        assert scr.text(k, 80, 128).endswith(dt or "-"), (k, scr.text(k, 80, 128), dt)
    i = t.enc("mod1Amt")
    t.h.turn(i, 1, 10, 60)
    sel, part, lanes = lanes_sent(t)
    eq((sel, part), (0, P.RP_AMT), "route 1's amount touched")
    assert lanes[0][3].startswith("+") and not lanes[0][0] & P.RL_OFF, lanes[0]
    scr, _ = t.look()
    eq(scr.right_tag(), "", "no value tag: the lane shows it")
    assert lanes[0][3] in scr.text(0, 60, 100, inv=True), scr.text(0, 60, 100, inv=True)
    # live: an LFO's lane moves, VLIVE about 25 a second
    t.h.turn(t.enc("mod2Amt"), 1, 30, 30)
    n0 = len(t.sent)
    t.h.wait(2000)
    lv = [m for m in t.sent[n0:] if m[4] == P.VLIVE]
    assert 40 <= len(lv) <= 60, len(lv)
    assert all(m[5] == E.V_ROUTES and m[6] == 4 and len(m) == 16 for m in lv), lv[:2]
    src2 = L["src"][t.b.routes()[1][1].st]
    if src2.startswith("lfo"):
        assert len({(m[9], m[10]) for m in lv}) > 3, f"{src2}'s lane moves: {[m[9:11] for m in lv[:8]]}"
    # page 2: routes 5-8; page 3: the macros, what each moves
    t.goto("synth routes", 2)
    t.h.wait(300)
    sel, part, lanes = lanes_sent(t)
    eq([x[2] for x in lanes], [E.route_src_short(L["src"][s.st]) for n, s, d, a in t.b.routes()[4:]], "routes 5-8")
    t.goto("synth routes", 1)
    d = 11 - t.b.routes()[3][1].st  # route 4 from macro1
    if d:
        t.h.turn(t.enc("mod4Src"), 1 if d > 0 else -1, abs(d), 40)
    eq(L["src"][t.b.routes()[3][1].st], "macro1", "route 4 from macro1")
    t.goto("synth routes", 3)
    t.h.wait(300)
    sel, part, lanes = lanes_sent(t)
    eq([x[2] for x in lanes], ["mac1", "mac2", "mac3", "mac4"], "the macros' lanes")
    d4 = E.route_dst_short(L["dst"][t.b.routes()[3][2].st])
    assert lanes[0][4].startswith(d4[:5]) or not d4, (lanes[0], d4)
    # page 4: the system routes
    t.goto("synth routes", 4)
    t.h.turn(t.enc("sr1Src"), 1, 1, 60)
    t.h.turn(t.enc("sr1Dst"), 1, 47, 40)
    t.h.turn(t.enc("sr1Amt"), 1, 10, 60)
    sel, part, lanes = lanes_sent(t)
    pct = round(t.b.ctl_of("S", "SR1AMT").natural() * 100)
    assert pct > 0, pct
    eq(lanes[0][2:], ("lfo1", f"+{pct}", "rvDecay"), "lfo1 onto the reverb's decay")
    eq((sel, part), (0, P.RP_AMT), "its amount touched")
    eq(lanes[0][1], 63, "an LFO rests in the middle")
    # elsewhere (not pinned): nothing live
    t.goto("drums")
    t.h.wait(200)
    n0 = len(t.sent)
    t.h.wait(500)
    eq([m for m in t.sent[n0:] if m[4] == P.VLIVE], [], "no lanes live off the routes' pages")


@test
def the_plate_breathes_and_takes_hits():
    """PLATE: the rails' lengths from the board's own control (fw/reverb_ctl.c), about 10 times a
    second; notes with a send excite it; the pulses run (the view's pixels change)"""
    t = Bench()
    t.goto("reverb")
    t.h.turn(t.enc("wander"), 1, 60, 10)  # a lot of wander
    t.h.turn(12, 1, 60, 10)  # the drums' send up
    n0 = len(views_sent(t, P.K_PLATE))
    t.h.wait(3000)
    pl = [v for v in views_sent(t, P.K_PLATE)][n0:]
    assert 20 <= len(pl) <= 40, f"about 10 a second: {len(pl)} in 3 s"
    rails = lambda d: [(d[5 + 2 * r] << 7) | d[6 + 2 * r] for r in range(16)]
    first, last = rails(pl[0][2]), rails(pl[-1][2])
    assert all(x > 0 for x in first), first
    assert first != last, "the lengths wander"
    hits = [m for m in t.sent if m[4] == P.VHIT]
    assert hits and all(m[5] == E.V_PLATE and 1 <= m[6] <= 127 for m in hits), hits[:3]
    frames = set()
    for _ in range(6):
        t.h.wait(70)
        scr, _ = t.look()
        frames.add(bytes(scr.fb[128:4 * 128]))
    assert len(frames) > 2, "the pulses move"


# -- assign --

def assign_lfo1(t):
    """assign starts from a destination slot (a long push on the LFO's own controls pins its view)"""
    t.goto("synth mod")
    t.long(t.enc("lfo1Dst1"))
    eq(t.b.assign, "lfo1", "assign started")


@test
def assign_starts_and_says_so():
    t = Bench()
    assign_lfo1(t)
    scr, _ = t.look()
    assert scr.inverted(0), "the title is inverted"
    eq(scr.title(), "lfo1 > turn targets", "title")


@test
def assign_first_turn_moves():
    """a new route's amount moves from the first step (0 is a detent, but not for a new route)"""
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    t.h.turn(t.enc("cutoff"), 1, 1, 60)
    eq(t.routes(), [("lfo1", "cutoff", 0.01)], "one step: +1%")
    scr, _ = t.look()
    eq(scr.value(), "+1%", "the amount shows")


@test
def assign_targets_across_pages():
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    t.h.turn(t.enc("cutoff"), 1, 10, 60)
    t.h.turn(t.enc("morphX"), -1, 5, 60)
    t.goto("synth osc")
    t.h.turn(t.enc("aPos"), 1, 3, 60)
    got = sorted(t.routes())
    eq(got, sorted([("lfo1", "cutoff", 0.10), ("lfo1", "morphX", -0.05), ("lfo1", "aPos", 0.03)]), "routes")
    # every page shows the source's amounts on its targets
    t.goto("synth filter+env")
    scr, _ = t.look()
    assert scr.inverted(0), "still assigning"


@test
def assign_double_tap_removes():
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    i = t.enc("cutoff")
    t.h.turn(i, 1, 10, 60)
    t.double(i)
    t.h.wait(100)
    eq(t.routes(), [], "removed")
    t.h.turn(i, 1, 2, 60)
    eq(t.routes(), [("lfo1", "cutoff", 0.02)], "made again")


@test
def assign_leaves_with_shift_alone_and_shows_band():
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    i = t.enc("cutoff")
    t.h.turn(i, -1, 1, 60)
    t.h.turn(i, -1, 30, 60)  # -31 %
    t.h.shift_tap()
    eq(t.b.assign, None, "left")
    scr, rings = t.look()
    eq(scr.title(), "synth filter+env 1/3", "the page's own title, no mode")
    bands = [m for m in t.sent if m[4] == P.BAND and m[6] == i and m[7] == 1]
    assert bands, "the cutoff's ring shows the route's reach"
    # the modulated value moves
    marks = set()
    for _ in range(12):
        t.h.wait(90)
        marks.add(tuple(t.look()[1].white(i)))
    assert len(marks) > 1, f"the dot moves: {marks}"


@test
def assign_leaves_with_long_push():
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    t.long(t.enc("filtOn"))  # not a target (a long push on a target picks it)
    eq(t.b.assign, None, "left")


# -- an LFO's page: its controls and its destination slots --

@test
def lfo_pages_are_lfo_numbers():
    t = Bench()
    for n in range(1, 5):
        t.goto("synth mod", n)
        scr, _ = t.look()
        eq(scr.title(), f"synth mod {n}/4", "title")
        for i, part in enumerate(("Shape", "Rate", "Sync", "Mode", "Rise", "Delay", "Phase", "Bounce")):
            eq(t.b.shown()[i].sname, f"lfo{n}{part}", f"page {n}, encoder {i + 1}")
        for j in range(4):
            eq((t.b.shown()[8 + 2 * j].sname, t.b.shown()[9 + 2 * j].sname), (f"lfo{n}Dst{j + 1}", f"lfo{n}Amt{j + 1}"),
               "its slots")


@test
def long_push_on_an_lfo_pins_its_view():
    t = Bench()
    t.goto("synth mod", 2)
    t.long(t.enc("lfo2Rate"))
    eq(t.b.assign, None, "not assign")
    eq(t.b.pinned, E.V_LFO, "its view pinned")
    t.h.wait(2000)
    scr, _ = t.look()
    assert scr.left_tag().startswith("lfo 2"), scr.left_tag()


@test
def generator_lfo_view_draws_its_steps():
    """an LFO on a generator: its view names it and draws its last steps as they come (the ESP's
    esp/gen/gen.c, run by the PC's boards), no cycle and no bounce (that knob is its character);
    a classic shape's view reads its own LFO's bounce (LFO 2 here) -- on both boards"""
    syn = list(E.synth_table())
    for board in ("py", "c"):
        sim = E.Sim(None, virtual=True, board=board)
        h, got = E.Hands(sim), []
        orig = sim.board.send
        sim.board.send = lambda m: (got.append(list(m)), orig(m))
        h.wait(600)
        h.shift_pick(INST["synth mod"], 13)  # LFO 2's page: its own view the LFO's

        def knob(name, x):
            q = round((x - E.synth_table()[name][2]) / (E.synth_table()[name][3] - E.synth_table()[name][2]) * 65536)
            if board == "c":
                sim.board.c.synth_knob_set(syn.index(name), q)
            else:
                sim.board.ctl_of("S", name).q = q

        def lfo_views():
            return [m for m in got if m[4] == P.VIEW and m[6] == P.K_LFO]

        knob("LFO2BOUNCE", 0.5)
        knob("LFO2SHAPE", 1.0)
        h.push(1)  # Rate: touched, its view sent
        h.wait(100)
        m = lfo_views()[-1]
        d = m[8 + m[7]:-1]
        eq(bytes(m[8:8 + m[7]]).decode(), "lfo 2", f"{board}: a triangle's caption")
        eq(len(d), 8, f"{board}: a classic shape: no steps")
        assert abs((d[6] << 7 | d[7]) - 12287) <= 1, (board, "LFO 2's bounce", d[6] << 7 | d[7])
        knob("LFO2SHAPE", 7.0)
        got.clear()
        h.wait(1500)
        views = lfo_views()
        assert 3 <= len(views) <= 16, (board, "sent again as steps come, at most 10 a second", len(views))
        m = views[-1]
        d = m[8 + m[7]:-1]
        eq(bytes(m[8:8 + m[7]]).decode(), "lfo 2 walk", f"{board}: the generator by name")
        assert 4 <= d[8] <= P.GEN_TRACE and len(d) == 9 + d[8], (board, "its steps", d)
        assert all(0 <= v <= 126 for v in d[9:]) and len(set(d[9:])) > 1, (board, "they walk", d[9:])
        scr = Screen(bytes.fromhex(sim.state()["fb"]))
        eq(scr.left_tag(), "lfo 2 walk", f"{board}: the caption on the screen")
        knob("LFO2SHAPE", 0.0)
        knob("LFO2BOUNCE", 0.0)


@test
def outside_changes_reach_the_e16():
    """a value moved elsewhere (the Twister, MIDI): the page shows it within 0.1 s, and what depends
    on it too (fw/e16.c fp_check) -- on both boards"""
    syn = list(E.synth_table())
    for board in ("py", "c"):
        sim = E.Sim(None, virtual=True, board=board)
        h, got = E.Hands(sim), []
        orig = sim.board.send
        sim.board.send = lambda m: (got.append(list(m)), orig(m))
        h.wait(600)
        h.shift_pick(INST["synth mod"], 13)  # LFO 2's page: shape, rate, sync, mode ...
        h.wait(300)
        got.clear()
        q = round(7.0 / 11 * 65536)  # LFO 2 on the walk
        if board == "c":
            sim.board.c.synth_knob_set(syn.index("LFO2SHAPE"), q)
        else:
            sim.board.ctl_of("S", "LFO2SHAPE").q = q
        h.wait(120)
        vals = {m[6]: bytes(m[11:11 + m[10]]).decode() for m in got if m[4] == P.VALUE and m[5] == 0}
        ctrls = {m[6]: m[8] for m in got if m[4] == P.CTRL and m[5] == 0}
        eq(vals.get(0), "walk", f"{board}: the shape's value")
        eq((ctrls.get(3), vals.get(3)), (2, "1st order"), f"{board}: the mode follows: the walk's two")


@test
def slots_show_the_lfos_routes():
    """the synth's patch routes LFO 1 to pitch and LFO 2 to aPos (amount 0): their pages show them"""
    t = Bench()
    t.goto("synth mod", 1)
    scr, _ = t.look()
    eq((scr.cell(8), scr.cell(9)), ("pitch", "amt"), "LFO 1's first slot")
    eq(scr.cell(10), "+dest", "an empty slot")
    t.goto("synth mod", 2)
    scr, _ = t.look()
    eq(scr.cell(8), "pos", "LFO 2's first slot (aPos)")


@test
def slot_makes_a_route():
    t = Bench()
    t.goto("synth mod", 3)
    t.h.turn(t.enc("lfo3Dst1"), 1, 1, 80)
    eq(t.routes(), [], "a route, amount 0 still")
    r = t.ctl("lfo3Dst1").route()
    assert r is not None and t.b.X.L["src"][r[1].st] == "lfo3", "made from LFO 3"
    t.h.turn(t.enc("lfo3Dst1"), 1, 18, 80)  # on to cutoff (index 19)
    eq(t.ctl("lfo3Dst1").text(), "cutoff", "destination")
    t.h.turn(t.enc("lfo3Amt1"), 1, 5, 80)
    eq(t.routes(), [("lfo3", "cutoff", 0.05)], "the amount moves from the first step")
    scr, _ = t.look()
    eq(scr.value(), "+5%", "value")
    t.h.wait(2000)  # the labels again (a touched slot shows the LFO's view)
    scr, _ = t.look()
    eq(scr.cell(8), "cutoff", "the slot's label is its destination")


@test
def slot_amount_needs_a_destination():
    t = Bench()
    t.goto("synth mod", 4)
    t.h.turn(t.enc("lfo4Amt2"), 1, 2, 80)
    assert any("destination first" in n for n in t.note_now()), t.note_now()
    eq(t.routes(), [], "nothing made")


@test
def slot_double_tap_and_none_free_the_route():
    t = Bench()
    t.goto("synth mod", 3)
    t.h.turn(t.enc("lfo3Dst1"), 1, 3, 80)
    t.h.turn(t.enc("lfo3Amt1"), 1, 4, 80)
    eq(len(t.routes()), 1, "made")
    t.double(t.enc("lfo3Dst1"))
    t.h.wait(100)
    eq(t.routes(), [], "double tap removed it")
    eq(t.ctl("lfo3Dst1").route(), None, "the slot is empty")
    t.h.turn(t.enc("lfo3Dst1"), 1, 2, 80)
    t.h.turn(t.enc("lfo3Dst1"), -1, 6, 80)  # back past the first destination to none, and on
    eq(t.ctl("lfo3Dst1").route(), None, "turned to none: free again, and stays so")
    assert any(m[4] == P.TICK and m[7] == P.T_END for m in t.sent[-12:]), "an end tick"


@test
def slots_follow_new_routes():
    """a second destination of the same LFO goes into the next slot"""
    t = Bench()
    t.goto("synth mod", 3)
    t.h.turn(t.enc("lfo3Dst1"), 1, 1, 80)
    t.h.turn(t.enc("lfo3Dst2"), 1, 4, 80)
    t.h.wait(2000)  # the labels again (a touched slot shows its list)
    scr, _ = t.look()
    assert scr.cell(8) != "+dest" and scr.cell(10) != "+dest", (scr.cell(8), scr.cell(10))
    eq(scr.cell(12), "+dest", "the third still empty")


@test
def assign_moves_an_existing_route_at_zero():
    """the bug: the patch's own routes sit at amount 0 (a detent), the first turns did nothing"""
    t = Bench()
    assign_lfo1(t)
    t.goto("synth osc", 4)
    t.h.turn(t.enc("pitch"), 1, 1, 80)
    eq(t.routes(), [("lfo1", "pitch", 0.01)], "one step: +1% on the patch's lfo1 > pitch")


@test
def assign_after_a_non_target_shows_the_target():
    """the report: a non-target first, a target right after: the route is made and its amount
    shows at once (the note about the non-target gives way)"""
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    t.h.turn(t.enc("filtOn"), 1, 1, 80)
    assert any("not a target" in n for n in t.note_now()), t.note_now()
    t.h.turn(t.enc("cutoff"), 1, 3, 80)
    eq(t.routes(), [("lfo1", "cutoff", 0.03)], "made")
    scr, _ = t.look()
    eq(scr.value(), "+3%", "its amount shows right away")


@test
def assign_push_picks_a_target():
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    t.h.push(t.enc("res"))
    t.h.wait(400)
    r = [x for x in t.b.routes() if t.b.X.L["dst"][x[2].st] == "res" and t.b.X.L["src"][x[1].st] == "lfo1"]
    assert r, "a tap made the route"
    t.long(t.enc("drive"))
    eq(t.b.assign, "lfo1", "a long push on a target picks it, assign goes on")
    t.h.turn(t.enc("drive"), 1, 2, 80)
    assert ("lfo1", "drive", 0.02) in t.routes(), t.routes()
    t.long(t.enc("filtOn"))
    eq(t.b.assign, None, "a long push off the targets: done")


@test
def assign_from_a_route_row():
    t = Bench()
    t.goto("synth routes", 2)
    t.long(t.enc("mod6Dst"))  # route 6 has no source
    eq(t.b.assign, None, "no source: no assign")
    assert any("no source" in n for n in t.note_now()), t.note_now()
    t.goto("synth routes", 1)
    t.long(t.enc("mod1Amt"))  # route 1: env2 > cutoff
    eq(t.b.assign, "env2", "route 1's source")


@test
def assign_every_source():
    """every LFO from a slot on its own page; envelopes, macros, the wheel from a route's row"""
    t = Bench()
    for n in range(1, 5):
        t.goto("synth mod", n)
        t.long(t.enc(f"lfo{n}Dst{(n % 4) + 1}"))
        eq(t.b.assign, f"lfo{n}", f"long push on LFO {n}'s slot")
        t.h.shift_tap()
        eq(t.b.assign, None, "left")
    L = t.b.X.L["src"]
    for src in ("env1", "env2", "env3", "macro1", "macro4", "modwheel", "aftertouch"):
        t.goto("synth routes", 2)
        c = t.ctl("mod5Src")
        t.h.turn(t.enc("mod5Src"), 1 if L.index(src) > c.st else -1, abs(L.index(src) - c.st), 80)
        eq(L[c.st], src, "route 5's source")
        t.long(t.enc("mod5Dst"))
        eq(t.b.assign, src, f"long push on route 5 ({src})")
        t.h.shift_tap()


@test
def assign_all_routes_full():
    t = Bench()
    targets = [("synth filter+env", "cutoff"), ("synth filter+env", "res"), ("synth filter+env", "drive"),
               ("synth filter+env", "morphX"), ("synth filter+env", "morphY"), ("synth osc", "aLevel"),
               ("synth osc", "aPos"), ("synth osc", "aFine"), ("synth osc", "aWarpAmt")]
    assign_lfo1(t)
    for inst, sname in targets:
        if t.b.insts[t.b.inst][0] != inst:
            t.goto(inst)
        t.h.turn(t.enc(sname), 1, 2, 60)
    eq(len(t.routes()), 8, "eight routes")
    assert any("routes in use" in n for _, _, n in t.notes), "the ninth says so"


@test
def assign_non_target_says_so_and_shows_no_stale_list():
    t = Bench()
    t.goto("synth osc")
    t.h.turn(t.enc("aWarp"), 1, 2, 80)  # its list shows
    t.h.wait(2000)
    assign_lfo1(t)
    t.goto("synth osc")
    t.h.turn(t.enc("aWarp"), 1, 1, 80)
    scr, _ = t.look()
    assert any("not a target" in n for n in t.note_now()), t.note_now()
    eq(t.b.ctl_of("S", "A_WARP").st, 2, "the value didn't move")
    rows = scr.rows()
    items = t.b.ctl_of("S", "A_WARP").items()
    assert not any(r in items for r in rows), f"no list while assigning: {rows}"


@test
def assign_view_off_and_targets_coloured():
    t = Bench()
    assign_lfo1(t)
    t.goto("synth filter+env")
    i = t.enc("cutoff")
    t.h.turn(i, 1, 20, 60)
    scr, rings = t.look()
    eq(scr.cell(i), "cutoff", "the labels, not the XY view")
    lit = [rings.led(i, j) for j in rings.lit(i)]
    assert lit and all(c[0] > c[1] and c[2] > c[1] for c in lit), f"the source's colour: {lit}"


@test
def assign_page_without_targets():
    t = Bench()
    assign_lfo1(t)
    t.goto("drums")
    t.h.turn(t.enc("rate"), 1, 3, 60)
    eq(t.ctl("rate").text(), "1.00x", "unchanged")
    t.h.shift_tap()
    eq(t.b.assign, None, "left")


# -- stepped controls --

def all_controls(t):
    seen = {}
    for (name, *_), pages in zip(t.b.insts, t.b.pages):
        for pi, page in enumerate(pages):
            for c in page:
                if c.on and not isinstance(c, E.RouteSlot) and c.key not in seen:
                    seen[c.key] = (name, pi + 1, c)
    return list(seen.values())


@test
def stepped_controls_named_listed_distinct():
    """every choice by name shows its list, on/off is a switch, every state reads differently"""
    t = Bench()
    for name, page, c in all_controls(t):
        if not c.count:
            continue
        where = f"{name} p{page} {c.sname}"
        if c.fmt.startswith("{") or (c.fmt.startswith("@") and c.fmt != "@shape"):
            assert c.items(), f"{where}: no list"
        if c.fmt == "on/off":
            assert not c.items(), f"{where}: a switch, no list"
        texts = []
        for st in range(c.count):
            c.st, c.q = st, round(st * 65536 / max(1, c.count - 1))
            texts.append(c.text())
        c.set_default()
        dup = {x for x in texts if texts.count(x) > 1}
        assert not dup, f"{where}: states read the same: {sorted(dup)[:4]}"
    # what the E16 is told: lists and switches
    def flags_here():
        ctrl = [m for m in t.sent if m[4] == P.CTRL and m[5] == 0]
        return {m[6]: m[7] for m in ctrl[-16:]}
    t.goto("synth filter+env", 3)  # the filter slots
    flags = flags_here()
    eq(bool(flags[t.enc("slot1")] & P.F_LIST), True, "slot1 shows its list")
    eq(bool(flags[t.enc("slot1")] & P.F_SWITCH), False, "slot1 isn't a switch")
    t.goto("synth filter+env")
    eq(bool(flags_here()[t.enc("filtOn")] & P.F_SWITCH), True, "filtOn is a switch")


# the firmware's own meaning of each named choice (fw/slot.h, fw/slot.c, fw/esplink.c, fw/reverb_ctl.c,
# include/synth_params.h comments): state 0 first
FIRMWARE_CHOICES = {
    ("V", "ALGO"): ["grains", "phase voc"],           # slot.h: 0 grains, 1 phase vocoder
    ("V", "OUT"): ["left", "right", "both"],          # slot.c: 0 -> left bit, 1 -> right, 2 -> both
    ("V", "NOTEMODE"): ["grid", "transients", "snapped"],  # slot.h note_mode 0 / 1 / 2
    ("V", "CUTTER"): ["MIDI", "cutter"],              # esplink.c: g_cutter_on[s] ? "cutter" : "MIDI"
    ("R", "GLIDEMODE"): ["lag", "constant"],          # reverb_ctl.c: 1 = octaves per block (constant)
    ("V", "PAULSTRETCH"): ["off", "slow", "on"],      # slot.h paul: 0 off, 1 as the playhead slows, 2 on
    ("R", "SHIMINTERVAL"): ["octave", "oct+fifth", "up+down"],  # reverb.c shim_interval: 0 octave, 1 + fifth, 2 up + down
    ("S", "SLOT1"): ["SVF", "Moog", "TB-303", "LPG"],  # synth_params.h: 0 clean SVF, 1 Moog, 2 TB-303, 3 low-pass gate
    ("S", "SLOT1TYPE"): ["LP / both", "BP / VCA", "HP / lowpass", "notch / lowpass+"],  # SVF: 0 LP 1 BP 2 HP 3 notch;
                                                      # LPG (fw/synth_filt_ctl.c): 0 both 1 VCA 2 lowpass 3 + limiter
    ("S", "SUB_SHAPE"): ["sine", "triangle"],         # 0 sine, 1 triangle
    ("S", "HARMONY"): ["off", "play", "offset"],      # 0 off, 1 play, 2 offset
    ("S", "HARMTRIG"): ["beat", "notes"],             # 0 the beat, 1 the note-ons
    ("C", 28): ["voice page", "may switch"],           # esp cutter.c: v >= 64 may switch
}


@test
def choices_in_the_firmwares_order():
    t = Bench()
    for (kind, ident), want in FIRMWARE_CHOICES.items():
        voice = 0 if kind == "V" else None
        c = t.b.ctl_of(kind, ident, voice)
        assert c is not None, (kind, ident)
        eq(c.items(), want, f"{kind} {ident}")
    presets = re.findall(r'^\s*\{"(\w+)", \{', open(os.path.join(ROOT, "esp", "cutter", "cutter.c")).read(), re.M)
    eq(t.b.ctl_of("C", 30).items(), presets, "the cutter's presets, as esp/cutter/cutter.c has them")


@test
def lfo_mode_follows_the_shape():
    """an LFO's mode lists its shape's choices: per note / one cycle / free, or a generator's
    (fw/synth_ctl.c sy_lfo_mode_states); a classic shape reads a generator's mode as free"""
    t = Bench()
    sh, md = t.b.ctl_of("S", "LFO1SHAPE"), t.b.ctl_of("S", "LFO1MODE")
    sh.q = round(sh.k_of(1.0) * 65536)
    eq(md.count, 3, "a triangle: three modes")
    eq(md.items(), ["per note", "one cycle", "free"], "their names")
    for g, (n, first) in enumerate([(15, "2 states"), (2, "1st order"), (3, "logistic"), (3, "4 neurons"),
                                    (9, "4 octaves"), (5, "sm primes")]):
        sh.q = round(sh.k_of(6.0 + g) * 65536)
        eq(sh.text(), ["markov", "walk", "chaos", "net", "1/f", "sieve"][g], f"shape {6 + g}")
        eq((md.count, md.items()[0]), (n, first), f"shape {6 + g}'s modes")
    sh.q = round(sh.k_of(6.0) * 65536)
    md.st = 10
    eq(md.text(), "12 states", "markov mode 10")
    sh.q = round(sh.k_of(5.2) * 65536)
    eq((sh.text(), md.text()), ("S&H", "free"), "5.2: sample and hold, the mode reads free")
    sh.set_default()
    md.st = 0


@test
def system_routes_page():
    """the routes' page 4: the four system routes (include/sysroute_list.h), source and destination by
    name, the amount stopping at 0"""
    t = Bench()
    lay = E.tl.layouts(E.tl.read("fw/e16_layout.h"))["E_ROUTES"]
    eq([c[1] if c else None for c in lay[48:52]], ["SR1SRC", "SR1DST", "SR1AMT", None], "page 4's first row")
    eq([c[1] for c in lay[60:63]], ["SR4SRC", "SR4DST", "SR4AMT"], "its last row")
    src, dst, amt = (t.b.ctl_of("S", f"SR1{x}") for x in ("SRC", "DST", "AMT"))
    eq((src.count, src.items()[1], src.items()[5]), (9, "lfo1", "macro1"), "the sources")
    eq((dst.count, dst.items()[0], dst.items()[1], dst.items()[-1]), (74, "none", "drums rate", "cut agent"),
       "the destinations")
    eq([dst.items()[i] for i in dst.groups()], ["none", "drums rate", "mel1 rate", "mel2 rate", "reverb size",
                                                 "cut energy"], "push + turn: by voice, reverb, cutter")
    assert 32768 in amt.detents(), amt.detents()
    dst.st = 47
    eq(dst.text(), "reverb decay", "a destination's name")
    dst.st = 0


@test
def board_detents_current():
    """fw/param_rules.h (the board's detents, the Twister's now) is generated from the current
    include/param_info.txt"""
    r = subprocess.run([sys.executable, os.path.join(ROOT, "host", "param_rules_gen.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


@test
def board_info_current():
    """fw/e16_info.h (what the board's E16 layer shows of each control) is generated from what the
    stand-in shows now"""
    r = subprocess.run([sys.executable, os.path.join(ROOT, "host", "e16_info_gen.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


@test
def board_layer_matches_the_stand_in():
    """the board's E16 layer (fw/e16.c, built for the PC) shows every page and value as the stand-in
    does, through a tour and random hands (host/e16_cboard_test.py; longer: --steps 3000 --seed N)"""
    r = subprocess.run([sys.executable, os.path.join(ROOT, "host", "e16_cboard_test.py"), "--steps", "300"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]


@test
def board_counts_the_library():
    """the board's layer (fw/e16.c, built for the PC): a voice's bank and sample count what the
    library has (the board wraps past the last one; the E16 stops there with an end), a bank of two
    samples isn't a switch for a tap, and 128 while the card says none"""
    sim = E.Sim(None, virtual=True, board="c")
    h, vals, orig = E.Hands(sim), {}, sim.board.send

    def rec(m):
        m = list(m)
        if m[4] == P.VALUE and m[5] == 0:
            vals[m[6]] = (m[7] << 7 | m[8], bytes(m[11:11 + m[10]]).decode())
        orig(m)

    sim.board.send = rec
    h.wait(600)
    sim.board.c.pc_lib_counts(5, 2)
    h.shift_pick(INST["drums"])
    h.wait(100)
    h.turn(1, 1, 12, 60)  # bank: 0 .. 4, then the end
    h.wait(100)
    eq(vals[1], (16383, "4"), "the last of 5 banks, the ring full")
    h.turn(0, 1, 5, 60)  # the sample: 0, 1 of 2
    h.wait(100)
    eq(vals[0][0], 16383, "the second of 2 samples, the ring full")
    h.push(0, hold=60)
    h.wait(700)
    eq(vals[0][0], 16383, "a tap on a bank of 2 samples leaves the sample")
    sim.board.c.pc_lib_counts(0, 0)
    h.shift_pick(INST["drums"])
    h.wait(100)
    h.turn(1, 1, 3, 60)
    h.wait(100)
    eq(vals[1][1], "7", "128 banks while the card says none: past 4")


def made_up_card(n_tables=300, gap=150):
    """a card of wavetables only (0 .. n_tables - 1, the gap's number missing) in build/"""
    d = os.path.join(ROOT, "build", "e16_test_card")
    for sub in ("drums", "melody", "wavetables"):
        os.makedirs(os.path.join(d, sub), exist_ok=True)
    w = os.path.join(d, "wavetables")
    for f in os.listdir(w):
        os.unlink(os.path.join(w, f))
    for k in range(n_tables):
        if k != gap:
            open(os.path.join(w, f"{k:03d}_t{k}.wtl"), "wb").close()
    return d


@test
def lists_step_as_far_as_they_go():
    """fw/ctl.c ctl_steps on both boards: the scales and tunings as many steps as there are, the
    card's wavetable banks (300 tables: 3) and a bank's tables (the third: 44), the gap counted"""
    card = made_up_card()
    for board in ("py", "c"):
        sim = E.Sim(card, virtual=True, board=board)
        h, steps, vals, orig = E.Hands(sim), {}, {}, sim.board.send

        def rec(m):
            m = list(m)
            if m[4] == P.CTRL and m[5] == 0:
                steps[m[6]] = m[8]
            elif m[4] == P.VALUE and m[5] == 0:
                vals[m[6]] = (m[7] << 7 | m[8], bytes(m[11:11 + m[10]]).decode())
            orig(m)

        sim.board.send = rec
        h.wait(600)
        h.shift_pick(INST["harmony"])
        h.wait(100)
        eq((steps[12], steps[13]), (109, 35), f"{board}: scale and tuning steps")
        h.shift_pick(INST["synth osc"])
        h.wait(100)
        eq(steps[2], 3, f"{board}: 300 tables, 3 banks")
        h.turn(2, 1, 8, 60)
        h.wait(100)
        eq(vals[2], (16383, "2"), f"{board}: the bank stops at the third, the ring full")
        eq(steps[1], 44, f"{board}: the third bank's tables")
        h.turn(1, 1, 60, 60)
        h.wait(100)
        eq(vals[1][0], 16383, f"{board}: the table stops at the bank's last, the ring full")
        h.turn(2, -1, 1, 60)
        h.wait(100)
        eq(steps[1], 0, f"{board}: the bank before: 128 tables (more than the E16 steps)")


@test
def board_holds_extras_back():
    """the board's layer: with the USB queue short of room for a page's values, the extras (the
    playheads, flashes, beats, marks) wait and the values still go"""
    sim = E.Sim(None, virtual=True, board="c")
    h, got = E.Hands(sim), []
    orig = sim.board.send
    sim.board.send = lambda m: (got.append(list(m)[4]), orig(m))
    h.wait(600)
    h.shift_pick(INST["drums"])
    h.wait(1000)
    assert P.FLASH in got and P.VPLAY in got, "the extras while there's room"
    sim.board.c.pc_set_room(1500)
    got.clear()
    held = sim.board.state()["held"]
    h.wait(1000)
    h.turn(2, 1, 3, 60)
    h.wait(100)
    assert P.FLASH not in got and P.VPLAY not in got and P.BEAT not in got, "no extras while the room is short"
    assert P.VALUE in got, "the values still go"
    assert sim.board.state()["held"] > held, "held back, counted"
    sim.board.c.pc_set_room(4096)


@test
def board_routes_lanes_live():
    """the board's layer on the routes' pages: the lanes as the stand-in names them, a family's number
    in its description (env#, mod#: one string on the board), VLIVE about 25 a second"""
    sim = E.Sim(None, virtual=True, board="c")
    h, got = E.Hands(sim), []
    orig = sim.board.send
    sim.board.send = lambda m: (got.append(list(m)), orig(m))
    h.wait(600)
    h.shift_pick(INST["synth routes"])
    h.wait(300)
    h.turn(10, 1, 3, 60)  # route 3's amount
    h.wait(40)
    descs = [bytes(m[8:8 + m[7]]).decode() for m in got if m[4] == P.DESC and m[6] == 10]
    assert descs and descs[-1].startswith("Route 3's amount"), descs
    lanes = [m for m in got if m[4] == P.VIEW and m[6] == P.K_ROUTES]
    assert lanes, "a ROUTES view"
    d = lanes[-1][8 + lanes[-1][7]:-1]
    eq((d[0], d[1], d[2]), (4, 2, P.RP_AMT), "four lanes, the third's amount touched")
    got.clear()
    h.wait(1000)
    lv = [m for m in got if m[4] == P.VLIVE]
    assert 20 <= len(lv) <= 30, len(lv)
    assert all(len(m) == 16 and all(0 <= b <= 126 for b in m[7:15]) for m in lv), lv[:2]


@test
def cutter_cc_values_read_back():
    """each stepped cutter CC: the value the board sends is read by the ESP as the state meant"""
    t = Bench()
    for cc in (25, 26, 27, 28, 30, 31, 32, 33, 46, 48, 49, 62):
        c = t.b.ctl_of("C", cc)
        for st in range(c.count):
            c.st, c.q = st, round(st * 65536 / max(1, c.count - 1))
            v = c.cc_value()
            assert 0 <= v <= 127, (cc, st, v)
            want = c.natural() if cc in (25, 27) else st
            eq(E.esp_reads(cc, v), want, f"CC {cc} state {st} sent as {v}")
        c.set_default()
    eq(t.b.ctl_of("C", 30).cc_value() if False else E.esp_reads(30, 127), 6, "the last preset reachable")


@test
def cutter_time_page_at_rest():
    """the cutter's pages 2 and 3 (rhythm, time): their CCs at their defaults are the ESP's power-up
    values (esp/cutter/cutter.h CX_DEFAULT: the switches on, the knobs at rest: 0, the memory and
    the forecast 64), and the board's (fw/esplink.c); each switch the page's bottom right"""
    t = Bench()
    hdr = open(os.path.join(ROOT, "esp", "cutter", "cutter.h")).read()
    names = dict(re.findall(r"(CX_\w+) = (\d+)", hdr))
    esp_rest = {31 + int(names[n]): (127 if n in ("CX_RHYTHM_ON", "CX_TIME_ON") else
                                     64 if n in ("CX_HEARD", "CX_FORECAST") else 0)
                for n in names if int(names[n]) < 32}
    fw = open(os.path.join(ROOT, "fw", "esplink.c")).read()
    assert "cc == 49 || cc == 50 ? 64" in fw, "fw/esplink.c esplink_cutter_default: memory and forecast at 64"
    assert "cc == 46 || cc == 62 ? 127" in fw, "fw/esplink.c esplink_cutter_default: the switches on"
    eq(sorted(esp_rest), [31, 32, 33, 34, 46, 47, 48, 49, 50, 51, 52, 55, 56, 57, 58, 62],
       "the rhythm and time pages' CCs")
    lay = t.b.lays["E_CUT"]
    eq([lay[15][1], lay[31], lay[47]], ["CUTTER", ("C", 46), ("C", 62)],
       "each page's switch at its bottom right")
    for cc, want in esp_rest.items():
        c = t.b.ctl_of("C", cc)
        assert c is not None, f"CC {cc} on the cutter's pages"
        c.set_default()
        eq(E.esp_reads(cc, c.cc_value()), E.esp_reads(cc, want), f"CC {cc} at its default, as the ESP reads it")


@test
def cutter_switches_for_each_voice():
    """three cutters, one per voice (esp/mpy/cutter/modcutter.c): the drums' switch at page 1's
    bottom right, melody 1's and 2's in page 2's bottom row; each the voice's own control"""
    t = Bench()
    lay = t.b.lays["E_CUT"]
    eq([lay[15], lay[28], lay[29]], [("VS", "CUTTER", 0), ("VS", "CUTTER", 1), ("VS", "CUTTER", 2)],
       "the three switches on the cutter's pages")
    for v in range(3):
        c = t.b.ctl_of("V", "CUTTER", v)
        assert c is not None, f"voice {v}'s cutter switch"
        eq(c.items(), ["MIDI", "cutter"], f"voice {v}'s choices")


# -- the simulator's page --

@test
def page_input_batches_keep_their_order():
    """the page sends what piled up in one batch: a push and its release arrive in order"""
    t = Bench()
    t.goto("synth osc")
    c, i = t.ctl("aOn"), t.enc("aOn")
    before = c.st
    t.sim.input([{"t": "push", "i": i, "down": 1}, {"t": "push", "i": i, "down": 0}])
    t.h.wait(100)
    eq(c.st, 1 - before, "a tap")


@test
def page_reset_lets_go():
    """a page that went away with a button held: the next page's reset lets go of it"""
    t = Bench()
    t.goto("synth filter+env")
    c, i = t.ctl("res"), t.enc("res")
    t.sim.input({"t": "push", "i": i, "down": 1})  # never released
    t.h.wait(50)
    t.sim.input({"t": "reset"})
    t.h.wait(50)
    q0 = c.q
    t.h.turn(i, 1, 1, 80)
    near(c.q - q0, E.STEP, 1, "a plain step, not a fine one")


@test
def samples_load_in_the_background():
    import ctypes  # noqa: F401
    card = E.Card(None, Bench().sim.lib, background=True)
    eq(card.sample("drums", 3), None, "asked for, not there yet")
    t0 = time.monotonic()
    while card.sample("drums", 3) is None and time.monotonic() - t0 < 5:
        time.sleep(0.01)
    got = card.sample("drums", 3)
    assert got and len(got[3]) == 128, "loaded"


@test
def transients_switch():
    """the page's switch: the sample view's marks come from another detector"""
    t = Bench()
    marks = lambda: [m for m in t.sent if m[4] == P.VMARK and m[5] == E.V_SAMPLE]
    t.b.send_view(E.V_SAMPLE)
    before = marks()[-1]
    eq(t.b.X.card.detector, "flux", "the card's by default")
    for name in ("flux+kick", "flux"):
        n0 = len(marks())
        t.sim.input({"t": "onsets", "name": name})
        t.h.wait(50)
        eq(t.b.X.card.detector, name, "switched")
        assert len(marks()) > n0, f"{name}: the view's marks sent again"
    eq(marks()[-1], before, "back on flux: the same marks")
    t.sim.input({"t": "onsets", "name": "nonsense"})
    eq(t.b.X.card.detector, "flux", "an unknown name changes nothing")


# -- the link --

def tour(t):
    for inst in INST:
        pages = len(t.b.pages[[n for n, *_ in t.b.insts].index(inst)])
        for p in range(1, pages + 1):
            t.goto(inst, p)
            for i, c in enumerate(t.b.shown()):
                if c.on:
                    t.h.turn(i, 1, 2, 30)
            t.h.wait(200)


@test
def messages_fit_the_e16():
    t = Bench()
    tour(t)
    big = max(len(m) for m in t.sent)
    assert big <= 256, f"the E16 drops SysEx over 256: {big}"
    assert big <= 160, f"the protocol says under 160: {big}"
    for m in t.sent:
        assert m[0] == 0xF0 and m[-1] == 0xF7 and all(b < 128 for b in m[1:-1]), m[:8]


@test
def e16_sends_valid_midi():
    t = Bench()
    assign_lfo1(t)
    tour(t)
    for m in t.from_e16:
        if m[0] == 0xF0:
            eq(list(m), [0xF0, 0x7D, 0x43, 0x4C, P.HELLO_REPLY, P.PROTO_VERSION, 0, 2, 0xF7], "HELLO answer")
            continue
        eq(len(m), 3, "three bytes")
        assert m[0] in (0x80, 0x90, 0xB0, 0xB1), hex(m[0])
        assert m[1] < 128 and m[2] < 128, m


# -- random hands --

def check_invariants(t, why):
    for key, c in t.b.ctl.items():
        if isinstance(c, E.RouteSlot):
            continue
        assert 0 <= c.q <= 65536, f"{why}: {key} q {c.q}"
        if c.count:
            assert 0 <= c.st < c.count, f"{why}: {key} st {c.st} of {c.count}"
    L = t.b.X.L
    for n, s, d, a in t.b.routes():
        assert 0 <= s.st < len(L["src"]) and 0 <= d.st < len(L["dst"]), f"{why}: route {n}"
        assert -1.0001 <= a.natural() <= 1.0001, f"{why}: route {n} amount"
    _, rings = t.look()
    assert rings.max() <= 85, f"{why}: an LED over the supply's ceiling ({rings.max()})"


def monkey(seed, steps, card=None, log=None):
    t = Bench(card)
    rng = random.Random(seed)
    names = list(INST)
    history = []
    for k in range(steps):
        a, i = rng.random(), rng.randrange(16)
        if a < 0.40:
            d, n, gap = rng.choice([-2, -1, 1, 2]), rng.randint(1, 6), rng.choice([8, 25, 60])
            act = f"turn {i} {d:+d} x{n} /{gap}ms"
            t.h.turn(i, d, n, gap)
        elif a < 0.50:
            d, n = rng.choice([-1, 1]), rng.randint(1, 8)
            act = f"fine {i} {d:+d} x{n}"
            t.h.fine(i, d, n)
        elif a < 0.60:
            act = f"tap {i}"
            t.h.push(i)
        elif a < 0.65:
            act = f"double {i}"
            t.double(i)
        elif a < 0.71:
            act = f"long {i}"
            t.long(i)
        elif a < 0.85:
            inst = rng.choice(names)
            pages = len(t.b.pages[[n for n, *_ in t.b.insts].index(inst)])
            p = rng.randint(1, pages)
            act = f"goto {inst} {p}"
            t.goto(inst, p)
        elif a < 0.89:
            act = "shift alone"
            t.h.shift_tap()
        else:
            ms = rng.choice([20, 200, 900, 2500])
            act = f"wait {ms}"
            t.h.wait(ms)
        history.append(act)
        try:
            check_invariants(t, act)
            # a plain turn on a page (not Shift's, not assigning): the big value is the board's text
            if act.startswith("turn") and not t.b.assign and not t.note_now():
                c = t.b.shown()[i]
                if c.on:
                    scr, _ = t.look()
                    want = " ".join(c.text()[:12].split())
                    if c.items():  # a list: its selected row
                        got = [r for p, r in enumerate(scr.rows()) if scr.inverted(p, 0, 124)]
                        k = c.st if c.count else E.shape_mark(c.natural(), len(c.items()))  # a shape: continuous
                        sel = " ".join(c.items()[k][:P.ITEM_MAX].split())
                        assert got == [sel], f"the list shows {got!r} selected, the board says {sel!r}"
                    elif c.view == E.V_ROUTES and t.b.view_ctx[E.V_ROUTES][2] == P.RP_AMT:  # in its lane
                        got = scr.text(i // 4, 23, 128, inv=True)
                        x = float(want.rstrip("%"))
                        pct = int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)
                        assert (f"{pct:+d}" if pct else "0") in got, f"lane {i // 4} shows {got!r}, the board says {want!r}"
                    else:
                        got = scr.value()
                        assert got == want, f"value shows {got!r}, the board says {want!r}"
        except AssertionError as e:
            raise AssertionError(f"step {k} ({act}): {e}\n  the last moves: " + "; ".join(history[-12:]))
    return t


@test
def monkey_short():
    monkey(ARGS.seed, 400)


@test
def monkey_long():
    if ARGS.steps:
        monkey(ARGS.seed, ARGS.steps)


@test
def core_survives_bad_messages():
    """malformed, cut and random SysEx into the core, with hands and drawing in between: under
    --asan any read or write out of bounds aborts"""
    t = Bench()
    tour(t)
    good = [m for m in t.sent]
    rng = random.Random(ARGS.seed)
    lib, now = t.sim.lib, t.sim.vt
    import ctypes
    fb, leds = (ctypes.c_uint8 * 1024)(), (ctypes.c_uint8 * 768)()

    def feed(m):
        buf = (ctypes.c_uint8 * len(m))(*m)
        lib.ui_rx(buf, len(m), now)

    for k in range(6000):
        r = rng.random()
        if r < 0.3:  # a real one, cut short (still ended by F7)
            m = rng.choice(good)
            cut = rng.randint(5, len(m) - 1)
            feed(list(m[:cut]) + [0xF7])
        elif r < 0.6:  # a real one, some bytes changed
            m = list(rng.choice(good))
            for _ in range(rng.randint(1, 4)):
                j = rng.randint(4, len(m) - 2)
                m[j] = rng.randrange(128)
            feed(m)
        elif r < 0.85:  # our header, any command, random data
            m = [0xF0, 0x7D, 0x43, 0x4C, rng.randrange(0x20)] + [rng.randrange(128) for _ in range(rng.randint(0, 220))] + [0xF7]
            feed(m)
        else:  # anything
            m = [rng.randrange(256) for _ in range(rng.randint(0, 40))]
            feed(m)
        if k % 7 == 0:
            lib.ui_turn(rng.randrange(16), rng.choice([-3, -1, 1, 3]), now)
        if k % 11 == 0:
            lib.ui_push(rng.randrange(16), rng.randrange(2), now)
        if k % 13 == 0:
            lib.ui_shift(rng.randrange(2), now)
        now += rng.choice([1, 2, 20, 300])
        lib.ui_tick(now)
        if k % 3 == 0:
            lib.ui_screen(fb, now)
            lib.ui_leds(leds, now)
            assert max(leds) <= 85, "an LED over the ceiling"


# ---- running them ----

def main():
    global ARGS
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("-k", help="only the tests whose name has this")
    ap.add_argument("--asan", action="store_true", help="the core under AddressSanitizer + UBSan")
    ap.add_argument("--steps", type=int, default=0, help="a long monkey test of this many moves")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--card", help="a copy of the SD card: real sample and table names in the lists")
    ARGS = ap.parse_args()
    if ARGS.asan and os.environ.get("E16_SIM_ASAN") != "1":
        lib = subprocess.run(["gcc", "-print-file-name=libasan.so"], capture_output=True, text=True).stdout.strip()
        env = dict(os.environ, E16_SIM_ASAN="1", LD_PRELOAD=lib, ASAN_OPTIONS="detect_leaks=0:abort_on_error=1",
                   UBSAN_OPTIONS="print_stacktrace=1:halt_on_error=1")
        os.execve(sys.executable, [sys.executable] + sys.argv, env)
    tests = [f for f in TESTS if not ARGS.k or ARGS.k in f.__name__]
    failed = 0
    for f in tests:
        t0 = time.monotonic()
        try:
            f()
            print(f"ok    {f.__name__}  ({time.monotonic() - t0:.1f} s)", flush=True)
        except Exception as e:
            failed += 1
            where = traceback.extract_tb(e.__traceback__)[-1]
            print(f"FAIL  {f.__name__}: {e}\n      at {os.path.basename(where.filename)}:{where.lineno}", flush=True)
    print(f"{len(tests) - failed} passed, {failed} failed" + (" (under ASan + UBSan)" if os.environ.get("E16_SIM_ASAN") == "1" else ""))
    sys.exit(1 if failed else 0)


ARGS = None
if __name__ == "__main__":
    main()
