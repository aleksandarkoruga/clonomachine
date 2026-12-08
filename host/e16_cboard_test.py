#!/usr/bin/env python3
"""The board's E16 layer (fw/e16.c, on the PC through host/e16_board_pc.c) against its prototype,
host/e16_sim.py's stand-in: the same hands on both, in virtual time, and after every move each
control's value as the E16 is told it (VALUE: its text, its ring) and the page's title the same.
Both run the E16's own core (e16/core/ui.c) as host/e16_sim.py does; each in a process of its own.
Also: no message over 160 bytes, none dropped, no byte out of 7 bits, on the C side.

  host/e16_cboard_test.py                 a tour of every page at rest, then 300 random moves
  host/e16_cboard_test.py --steps 2000 --seed 4
  host/e16_cboard_test.py --record c|py   (inner: one board's run as JSON on stdout)

The stand-in and the board differ on purpose in a few places (below, ALLOWED): a mismatch elsewhere
is a bug in one of them.
"""
import argparse
import json
import os
import random
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host"))

INST = {"drums": 0, "melody 1": 1, "melody 2": 2, "harmony": 3, "synth osc": 4, "synth filter+env": 5, "synth mod": 6,
        "synth routes": 7, "cutter": 8, "reverb": 9}  # their encoders on Shift's page


def hands(seed, steps):
    """the moves: a tour of every page, a turn of every encoder there and back, then random ones"""
    rng = random.Random(seed)
    out = []
    for inst in INST:
        for p in range(1, 5):
            out.append(("goto", inst, p))
            for i in range(16):
                out.append(("turn", i, 1, 4, 40))
                out.append(("turn", i, -1, 4, 40))
    for _ in range(steps):
        a, i = rng.random(), rng.randrange(16)
        if a < 0.45:
            out.append(("turn", i, rng.choice([-2, -1, 1, 2]), rng.randint(1, 6), rng.choice([25, 60])))
        elif a < 0.55:
            out.append(("fine", i, rng.choice([-1, 1]), rng.randint(1, 8)))
        elif a < 0.63:
            out.append(("tap", i))
        elif a < 0.68:
            out.append(("double", i))
        elif a < 0.73:
            out.append(("long", i))
        elif a < 0.90:
            out.append(("goto", rng.choice(list(INST)), rng.randint(1, 4)))
        elif a < 0.95:
            out.append(("shift",))
        else:
            out.append(("wait", rng.choice([200, 900])))
    return out


def record(board, seed, steps):
    import e16_sim as E
    P = E.P
    sim = E.Sim(None, virtual=True, board=board)
    h = E.Hands(sim)
    vals, title, big = {}, ["", ""], [0]
    orig = sim.board.send

    def rec(m):
        m = list(m)
        big[0] = max(big[0], len(m))
        if m[4] == P.VALUE and m[5] == 0:  # page i v14 vflags text
            vals[m[6]] = (m[7] << 7 | m[8], m[9], bytes(m[11:11 + m[10]]).decode())
        elif m[4] == P.TITLE and m[5] == 0:  # page tflags text: a mode's title
            title[0] = bytes(m[8:8 + m[7]]).decode() or title[1]
        elif m[4] == P.PAGE and m[5] == 0:  # page r g b title
            vals.clear()
            title[0] = title[1] = bytes(m[10:10 + m[9]]).decode()
        orig(m)

    sim.board.send = rec
    h.wait(600)
    snaps = []
    for mv in hands(seed, steps):
        k = mv[0]
        if k == "goto":
            h.shift_pick(INST[mv[1]], *([11 + mv[2]] if mv[2] > 1 else []))
        elif k == "turn":
            h.turn(mv[1], mv[2], mv[3], mv[4])
        elif k == "fine":
            h.fine(mv[1], mv[2], mv[3])
        elif k == "tap":
            h.push(mv[1])
        elif k == "double":
            h.push(mv[1], hold=60)
            h.wait(60)
            h.push(mv[1], hold=60)
        elif k == "long":
            h.push(mv[1], hold=700)
        elif k == "shift":
            h.shift_tap()
        else:
            h.wait(mv[1])
        h.wait(50)
        snaps.append({"move": mv, "title": title[0], "vals": {str(i): v for i, v in sorted(vals.items())}})
    extra = sim.board.debug() if board == "c" else {}
    return {"snaps": snaps, "big": big[0], "debug": extra}


NUM = re.compile(r"^[+-]?\d+(?:\.(\d+))?")


def last_digit_apart(ta, tb, steps=1):
    """two numbers in the same unit with the same digits, at most so many in the last digit apart"""
    ma, mb = NUM.match(ta), NUM.match(tb)
    if not (ma and mb) or ta[ma.end():] != tb[mb.end():] or len(ma.group(1) or "") != len(mb.group(1) or ""):
        return False
    return abs(float(ma.group(0)) - float(mb.group(0))) <= (steps + 0.5) * 10 ** -len(ma.group(1) or "")


# where the board and the stand-in differ on purpose -> why
def allowed(title, i, a, b):
    ta, tb = a[2], b[2]
    if abs(a[0] - b[0]) <= 2 and ta == tb:
        return "the ring a step of rounding apart"
    if abs(a[0] - b[0]) <= 2 and a[1] == b[1] and last_digit_apart(ta, tb, 1 + abs(a[0] - b[0])):
        return "the board keeps a voice's value in its own units (the harness as it): a last digit of rounding"
    return None


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--steps", type=int, default=300)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--record", choices=("c", "py"))
    ap.add_argument("--show", type=int, default=12, help="the mismatches to print")
    a = ap.parse_args()
    if a.record:
        json.dump(record(a.record, a.seed, a.steps), sys.stdout)
        return
    runs = {}
    for b in ("py", "c"):
        r = subprocess.run([sys.executable, __file__, "--record", b, "--seed", str(a.seed), "--steps", str(a.steps)],
                           capture_output=True, text=True)
        if r.returncode:
            print(r.stderr)
            sys.exit(f"the {b} run failed")
        runs[b] = json.loads(r.stdout)
    py, c = runs["py"]["snaps"], runs["c"]["snaps"]
    bad, first, kinds = 0, None, {}
    for k, (sp, sc) in enumerate(zip(py, c)):
        miss = []
        if sp["title"] != sc["title"]:
            miss.append(("title", f"{sp['title']!r} | {sc['title']!r}"))
        for i in sorted(set(sp["vals"]) | set(sc["vals"]), key=int):
            va, vb = sp["vals"].get(i), sc["vals"].get(i)
            if va == vb or (va and vb and allowed(sp["title"], i, va, vb)):
                continue
            miss.append((f"{sp['title']} enc {i}", f"stand-in {va} | board {vb}"))
        if miss:
            bad += 1
            first = first if first is not None else k
        for where, what in miss:  # each place's first mismatch, and how often
            kinds.setdefault(where, [0, k, sp["move"], what])[0] += 1
    for where, (n, k, mv, what) in list(kinds.items())[:a.show]:
        print(f"{where}: {n} moves, the first {k} {mv}:\n    {what}")
    if len(kinds) > a.show:
        print(f"... {len(kinds) - a.show} more places")
    d = runs["c"]["debug"]
    print(f"{len(py)} moves, {bad} with a difference" + (f" (the first at move {first})" if bad else "") +
          f"; the board's messages: {d.get('sent')} sent, {d.get('dropped')} dropped, {d.get('bad')} with bad bytes, "
          f"the longest {runs['c']['big']} bytes")
    ok = not bad and not d.get("dropped") and not d.get("bad") and runs["c"]["big"] <= 160
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
