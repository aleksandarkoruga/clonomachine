#!/usr/bin/env python3
"""On the board: synth keep / undo and the morph's MIDI pickup (fw/synth.c).

Uses two free preset numbers as scratch (default 120 and 121; it stops if either has a file),
writes and deletes them on the card, then puts presets A / B, the morph and every parameter back
as they were (checked against a "synth dump" taken first). The bridge must not be running.

  host/test_synth_keep.py [--a 120] [--b 121] [--chan 9]
"""
import argparse
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ftdi_console import open_console


class Board:
    def __init__(self):
        self.f = open_console()
        self.read(0.3)

    def read(self, t):
        out, end = b"", time.time() + t
        while time.time() < end:
            d = self.f.read_data(4096)
            if d:
                out += d
            else:
                time.sleep(0.005)
        return out.decode(errors="replace").replace("\r", "")

    def cmd(self, line, wait=0.6):
        self.f.write_data(line.encode() + b"\r")
        return self.read(wait)

    def dump(self):
        out = self.cmd("synth dump", 2.0)
        return dict(re.findall(r"^P (\S+) (\S+)$", out, re.M))

    def presets(self):
        return set(int(n) for n in re.findall(r"^PRESET (\d+) ", self.cmd("synth presets", 1.5), re.M))

    def morph(self):
        m = re.search(r"morph ([-\d.]+)(.*)", self.cmd("synth"))
        return float(m.group(1)), m.group(2)


fails = 0


def check(cond, what, got=""):
    global fails
    print(("ok    " if cond else "FAIL  ") + what + (f"   ({got.strip()})" if got and not cond else ""))
    fails += not cond


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--a", type=int, default=120)
    ap.add_argument("--b", type=int, default=121)
    ap.add_argument("--chan", type=int, default=9, help="the synth's MIDI channel (1..16)")
    ap.add_argument("--morph-cc", type=int, default=21, help="the page's CC for presetMorph")
    a = ap.parse_args()
    bd = Board()
    have = bd.presets()
    if a.a in have or a.b in have:
        sys.exit(f"preset {a.a} or {a.b} has a file: pick free numbers (--a / --b)")
    before = bd.dump()
    cc = lambda v: bd.cmd("midiin %x %x %x" % (0xB0 | (a.chan - 1), a.morph_cc, v))
    try:
        bd.cmd(f"synth presetA {a.a}")
        bd.cmd(f"synth presetB {a.b}")
        out = bd.cmd(f"synth save {a.b} scratch b", 3.0)  # the first write after a boot can take a while
        check("SAVED" in out, f"scratch preset {a.b} saved", out)
        print("      " + " / ".join(l for l in out.strip().splitlines()[1:] if l.strip() != "smp>"))
        x0 = bd.dump()["cutoff"]
        check("UNDO nothing" in bd.cmd("synth undo"), "undo with nothing kept does nothing")

        # A side: morph 0.2 -> preset A (no file before), the morph to 0, waiting for the knob
        bd.cmd("synth presetMorph 0.2")
        out = bd.cmd("synth keep", 1.0)
        check(f"KEPT A {a.a}" in out, "keep at morph 0.2 writes preset A", out)
        check(a.a in bd.presets(), f"preset {a.a} on the card")
        m, rest = bd.morph()
        check(m == 0 and "waiting" in rest and "undo ready" in rest, "morph 0, waiting, undo ready", f"{m}{rest}")
        # pickup: 64 (no MIDI value before) and 5 (from 64, not across 0) are ignored, 0 picks it up
        cc(64)
        check(bd.morph()[0] == 0, "knob at 64: ignored")
        cc(5)
        check(bd.morph()[0] == 0, "knob at 5: ignored")
        cc(0)
        m, rest = bd.morph()
        check(m == 0 and "waiting" not in rest, "knob at 0: picked up", f"{m}{rest}")
        cc(10)
        check(abs(bd.morph()[0] - 10 / 127) < 1e-4, "then it follows (10)")
        out = bd.cmd("synth undo", 1.0)
        check(f"UNDONE {a.a}" in out and "removed" in out, "undo removes the new preset A", out)
        check(a.a not in bd.presets(), f"preset {a.a} gone")
        m, rest = bd.morph()
        check(abs(m - 0.2) < 1e-4 and "waiting" in rest and "undo ready" not in rest,
              "morph back at 0.2, waiting", f"{m}{rest}")
        cc(30)  # from 10 to 30: across 25 (0.2), picked up
        m, rest = bd.morph()
        check(abs(m - 30 / 127) < 1e-4 and "waiting" not in rest, "knob 10 -> 30 crosses 25: picked up", f"{m}{rest}")

        # the middle: nothing
        bd.cmd("synth presetMorph 0.496063")
        check("KEEP nothing" in bd.cmd("synth keep", 1.0), "keep at 63 of 127 does nothing")

        # B side through the Twister's right top button: overwrite with another cutoff, keep the name
        bd.cmd("synth presetMorph 0.503937")
        bd.cmd("synth cutoff 2345")
        x1 = bd.dump()["cutoff"]
        out = bd.cmd("twister in b3 0b 7f", 1.0)
        check(f"KEPT B {a.b} scratch_b" in out, "right top button at 64 of 127 keeps over preset B, same name", out)
        print("      " + " / ".join(l for l in out.strip().splitlines()[1:] if l.strip() != "smp>"))
        m, rest = bd.morph()
        check(m == 1 and "waiting" in rest, "morph 1, waiting", f"{m}{rest}")
        check(bd.dump()["cutoff"] == x1, "the sound stayed (cutoff)")
        out = bd.cmd("twister in b3 0d 7f", 1.0)
        check(f"UNDONE {a.b}" in out, "right bottom button undoes", out)
        print("      " + " / ".join(l for l in out.strip().splitlines()[1:] if l.strip() != "smp>"))
        check(abs(bd.morph()[0] - 0.503937) < 1e-4, "morph back at 64 of 127")
        bd.cmd("synth presetMorph 1")  # applies B: the old preset again
        check(bd.dump()["cutoff"] == x0, f"preset B has its old cutoff again ({x0}, kept {x1})")
        # keep without undo: the file holds the new patch
        bd.cmd("synth cutoff 2345")
        bd.cmd("synth keep", 1.0)
        bd.cmd("synth presetMorph 0")
        bd.cmd("synth presetMorph 1")
        check(bd.dump()["cutoff"] == x1, "a keep stays on the card (load gives the kept cutoff)")
    finally:
        bd.cmd("synth undo", 1.0)  # no undo left pointing at a scratch preset
        for n in (a.a, a.b):
            bd.cmd(f"synth delete {n}")
        bd.cmd(f"synth presetA {before['presetA']}")
        bd.cmd(f"synth presetB {before['presetB']}")
        bd.cmd(f"synth presetMorph {before['presetMorph']}", 1.0)
        cc(round(float(before["presetMorph"]) * 127))  # the pickup done (the knob's value, as close as MIDI gets)
        bd.cmd(f"synth presetMorph {before['presetMorph']}", 1.0)  # then the exact value
        now = bd.dump()
        for k, v in before.items():
            if now.get(k) != v:
                bd.cmd(f"synth {k} {v}")
        now = bd.dump()
        left = bd.presets() & {a.a, a.b}
        rest = bd.morph()[1]
        check(now == before and not left and "waiting" not in rest and "undo" not in rest,
              "the patch, presets and morph back as before; scratch presets deleted; no pickup or undo left",
              f"{[k for k in before if now.get(k) != before[k]]} {left} {rest}")
    print("all ok" if not fails else f"{fails} failed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
