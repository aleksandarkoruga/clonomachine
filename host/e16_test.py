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

    def title(self):
        return self.text(0)

    def line(self):
        return self.text(1)

    def value(self):
        return self.text(2, scale=2)

    def note(self):
        return self.text(2)

    def cell(self, i):
        x0 = (i % 4) * 32
        return self.text(4 + i // 4, x0, x0 + 31)

    def rows(self):
        return [self.text(p) for p in range(4, 8)]

    def lower_blank(self):
        return not any(self.fb[p * 128 + x] for p in range(4, 8) for x in range(128))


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
    t.h.wait(2000)
    scr, _ = t.look()
    assert scr.cell(0) != E.grid_label("bufNum"), "the view, not the labels"
    t.h.shift_tap()
    eq(t.b.pinned, P.NO_VIEW, "unpinned")
    t.h.wait(2000)
    scr, _ = t.look()
    eq(scr.cell(0), E.grid_label("bufNum"), "the labels again")


@test
def list_follows_the_value():
    t = Bench()
    t.goto("harmony")
    c, i = t.ctl("scale"), t.enc("scale")
    t.h.turn(i, 1, 3, 80)
    scr, _ = t.look()
    rows = scr.rows()
    sel = [r for p, r in enumerate(rows) if scr.inverted(4 + p, 0, 125)]
    eq(len(sel), 1, f"one selected row in {rows}")
    eq(sel[0], c.text(), "the selected row is the value")
    eq(scr.value(), c.text()[:12], "value")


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
    t.h.turn(t.enc("env2D"), -1, 2, 60)
    scr, _ = t.look()
    assert scr.text(4, 0, 60).startswith("env 2"), scr.rows()
    assert scr.line().startswith("env2 d:") or scr.line().startswith("env2 D:"), scr.line()
    t.goto("synth filter+env")
    t.h.turn(t.enc("morphX"), 1, 2, 60)
    scr, _ = t.look()
    assert "LP" in scr.text(7) and "BP" in scr.text(7), scr.rows()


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
    assert not scr.inverted(0), "title normal"
    eq(scr.title(), "synth filter+env 1/3", "title")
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
    assert scr.text(4, 0, 40).startswith("lfo 2"), scr.rows()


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
    assert not any(scr.inverted(4 + p, 0, 125) for p in range(4)), f"no list while assigning: {rows}"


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
    ("V", "CUTTER"): ["MIDI", "cutter"],              # esplink.c: g_md_slot0_external ? "cutter" : "MIDI"
    ("R", "GLIDEMODE"): ["lag", "constant"],          # reverb_ctl.c: 1 = octaves per block (constant)
    ("V", "PAULSTRETCH"): ["off", "slow", "on"],      # slot.h paul: 0 off, 1 as the playhead slows, 2 on
    ("R", "SHIMINTERVAL"): ["octave", "oct+fifth", "up+down"],  # reverb.c shim_interval: 0 octave, 1 + fifth, 2 up + down
    ("S", "SLOT1"): ["SVF", "Moog", "TB-303", "LPG"],  # synth_params.h: 0 clean SVF, 1 Moog, 2 TB-303, 3 low-pass gate
    ("S", "SLOT1TYPE"): ["LP / both", "BP / VCA", "HP / lowpass", "notch / lowpass+"],  # SVF: 0 LP 1 BP 2 HP 3 notch;
                                                      # LPG (fw/synth_filt_ctl.c): 0 both 1 VCA 2 lowpass 3 + limiter
    ("S", "SUB_SHAPE"): ["sine", "triangle"],         # 0 sine, 1 triangle
    ("S", "HARMONY"): ["off", "play", "offset"],      # 0 off, 1 play, 2 offset
    ("S", "HARMTRIG"): ["beat", "notes"],             # 0 the beat, 1 the note-ons
    ("C", 28): ["drum page", "may switch"],           # esp cutter.c: v >= 64 may switch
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
def board_detents_current():
    """fw/param_rules.h (the board's detents, the Twister's now) is generated from the current
    include/param_info.txt"""
    r = subprocess.run([sys.executable, os.path.join(ROOT, "host", "param_rules_gen.py"), "--check"],
                       capture_output=True, text=True)
    assert r.returncode == 0, r.stdout + r.stderr


@test
def cutter_cc_values_read_back():
    """each stepped cutter CC: the value the board sends is read by the ESP as the state meant"""
    t = Bench()
    for cc in (25, 26, 27, 28, 30):
        c = t.b.ctl_of("C", cc)
        for st in range(c.count):
            c.st, c.q = st, round(st * 65536 / max(1, c.count - 1))
            v = c.cc_value()
            assert 0 <= v <= 127, (cc, st, v)
            want = c.natural() if cc in (25, 27) else st
            eq(E.esp_reads(cc, v), want, f"CC {cc} state {st} sent as {v}")
        c.set_default()
    eq(t.b.ctl_of("C", 30).cc_value() if False else E.esp_reads(30, 127), 6, "the last preset reachable")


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
                    want = c.text()[:12]
                    got = scr.value()
                    assert got == " ".join(want.split()), f"value shows {got!r}, the board says {want!r}"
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
