#!/usr/bin/env python3
"""The controls' rules: what every control on every page has to do, in plain words (RULES), each
checked on every control, on the board's E16 layer (fw/e16.c on the PC) and on the stand-in
(host/e16_sim.py). A newly found inconsistency becomes a rule here, then every control is swept
for it, not only the one where it showed. The Twister shares the board's counts and pages
(fw/ctl.c, fw/e16_layout.h; host/test_twister.c), the board and the stand-in are compared under
random hands by host/e16_cboard_test.py.

  host/ctl_rules_test.py                     every rule, every instrument
  host/ctl_rules_test.py --inst "synth mod"  one instrument
  host/ctl_rules_test.py --rules             the rules only
"""
import argparse
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host"))
import e16_sim as E  # noqa: E402

P = E.P

RULES = [
    ("steps", "A discrete control steps one state a tick from its first to its last, never past it (turned "
              "slowly, no acceleration); pushed too when it's a short list (up to 16 without named groups); "
              "the E16 is told its count (up to 127)."),
    ("menu", "A control whose values have names shows a menu while it turns: the lists and choices, an LFO's "
             "modes and shapes, a bank's samples and tables. An on / off switch doesn't (a tap flips it)."),
    ("marked", "The menu marks the entry the value is (its name, as far as the value's 12 characters go)."),
    ("words", "Every control has a label, a name and a description, nothing left as '#'."),
    ("same", "The board's layer and the stand-in show the same values, steps, menus and words, turned "
             "plain and pushed."),
    ("current", "Whatever a control is turned to, every control on its page soon (0.1 s) shows what a fresh "
                "page would: its steps, menu flag, label, value, pulse, reach and the description its next "
                "touch brings. A control whose meaning depends on another (an LFO's mode, rate, phase and "
                "bounce on its shape, a bank's samples) follows it."),
]
INST = {"drums": 0, "melody 1": 1, "melody 2": 2, "harmony": 3, "synth osc": 4, "synth filter+env": 5, "synth mod": 6,
        "synth routes": 7, "cutter": 8, "reverb": 9}
GAP = 40  # ms between ticks: slower than the E16's acceleration (25 ms)
GROUPED = ("@src", "@dst", "@syssrc", "@sysdst")  # pushed: by their named groups (on purpose)


def controls(insts):
    """every control on the pages (the stand-in's model): (instrument, page 1..4, encoder, name, its
    states (0 continuous), grouped, named: its values have names, switch)"""
    b = E.Board(lambda m: None, None, None)
    out = []
    for k, (iname, *_r) in enumerate(b.insts):
        if iname not in insts:
            continue
        for p, page in enumerate(b.pages[k]):
            for i, c in enumerate(page):
                if not c.on or isinstance(c, E.RouteSlot):
                    continue
                switch = c.fmt == "on/off"
                named = not switch and (c.fmt.startswith(("{", "@")) or c.fmt == "@shape" or
                                        (c.kind == "V" and c.id == "BUFNUM") or
                                        (c.kind == "S" and c.id in ("A_TABLE", "B_TABLE")))
                out.append((iname, p + 1, i, c.sname, c.count, c.fmt in GROUPED, named, switch))
    return out


def strs(m, at, k):
    """k strings (length, bytes) from m[at]"""
    out = []
    for _ in range(k):
        n = m[at]
        out.append(bytes(m[at + 1:at + 1 + n]).decode())
        at += 1 + n
    return out, at


def run(board, ctls):
    """each control as the E16 is told it: its CTRL, DESC, and the walk (plain, then pushed): after
    each tick its VALUE and LIST"""
    sim = E.Sim(None, virtual=True, board=board)
    h, orig = E.Hands(sim), sim.board.send
    now = {"val": {}, "list": {}, "ctrl": {}, "desc": {}}

    def rec(m):
        m = list(m)
        if m[5] == 0 and len(m) > 7:
            if m[4] == P.VALUE:
                now["val"][m[6]] = (m[7] << 7 | m[8], bytes(m[11:11 + m[10]]).decode())
            elif m[4] == P.LIST:
                sel, n, first, k = m[7] << 7 | m[8], m[9] << 7 | m[10], m[11] << 7 | m[12], m[13]
                rows, _ = strs(m, 14, k)
                now["list"][m[6]] = (sel, n, first, rows)
            elif m[4] == P.CTRL:
                (label, name), _ = strs(m, 14, 2)
                now["ctrl"][m[6]] = (m[7], m[8], label, name)
            elif m[4] == P.DESC:
                now["desc"][m[6]] = strs(m, 7, 1)[0][0]
        orig(m)

    sim.board.send = rec
    h.wait(600)
    out = {}
    for key in ctls:
        inst, page, i, name, n, grouped, named, switch = key
        h.shift_pick(INST[inst], *([11 + page] if page > 1 else []))
        h.wait(100)
        now["desc"].pop(i, None)  # sent at the first touch
        r = {"ctrl": now["ctrl"].get(i), "desc": None, "runs": []}
        for pushed in (False, True):
            if pushed and not n:
                break
            h.turn(i, -1, (n or 30) + 4, GAP)
            h.wait(200)
            now["list"].pop(i, None)
            seq = []
            if pushed:
                sim.input({"t": "push", "i": i, "down": 1})
                h.wait(GAP)
            long = pushed and (n > 16 or grouped)  # pushed through a long or grouped list: a few, compared
            for _ in range(6 if long or not n else max(n, 2) + 2):
                h.turn(i, 1, 1, GAP)
                seq.append((now["val"].get(i), now["list"].get(i)))
            if pushed:
                sim.input({"t": "push", "i": i, "down": 0})
                h.wait(600)  # past a double tap's reach
            r["runs"].append(seq)
        r["desc"] = now["desc"].get(i)
        out[key] = r
    return out


def take(st, m):
    """a message into what the E16 holds of page 0's encoders: CTRL, VALUE (an empty text keeps the
    last), PULSE, BAND (off: none), DESC; PAGE clears them"""
    if m[4] == P.PAGE and m[5] == 0:
        for d in st.values():
            d.clear()
        return
    if len(m) < 8 or m[5] != 0 or m[6] >= 16:
        return
    i, data = m[6], tuple(m[7:-1])
    if m[4] == P.CTRL:
        st["ctrl"][i] = data
    elif m[4] == P.VALUE:
        n = m[10]
        text = bytes(m[11:11 + n]).decode() if n else (st["val"].get(i) or (0, 0, ""))[2]
        st["val"][i] = (m[7] << 7 | m[8], m[9], text)
    elif m[4] == P.PULSE:
        st["pulse"][i] = data
    elif m[4] == P.BAND:
        st["band"][i] = data if m[7] else None
    elif m[4] == P.DESC:
        st["desc"][i] = strs(m, 7, 1)[0][0]


def current(board, insts, ticks=8):
    """each control turned through its range in a few ticks; after each (0.1 s on) what the E16 holds
    of every encoder on the page against what a fresh page would tell it now: [(where, what)]"""
    sim = E.Sim(None, virtual=True, board=board)
    h, b, orig = E.Hands(sim), sim.board, sim.board.send
    held = {k: {} for k in ("ctrl", "val", "pulse", "band", "desc")}
    cap = [None]

    def rec(m):
        m = list(m)
        if cap[0] is not None:
            cap[0].append(m)
            return
        take(held, m)
        orig(m)

    b.send = rec
    h.wait(600)

    def fresh():
        """what a fresh page would tell the E16 now; the descriptions due at the next touch"""
        cap[0] = []
        if board == "c":
            b.c.pc_fresh()
            due = {i: None for i in range(16) if b.c.pc_desc_due() >> i & 1}  # sent at the touch: fresh
        else:
            saved, fp = dict(b.descs), dict(b.fp)
            for i, c in enumerate(b.shown()):
                if c.on:
                    b.ctl_msgs(i, c, fresh=True)
                    b.sx(P.DESC, [0, i] + b.s(b.descs.get(i, ""), P.DESC_MAX))
            b.descs, b.fp = saved, fp
            due = {i: saved[i] for i in saved}
        msgs, cap[0] = cap[0], None
        st = {k: {} for k in held}
        for m in msgs:
            take(st, m)
        return st, due

    errs = []
    pages = E.Board(lambda m: None, None, None).pages  # each instrument's pages (the board has the same)
    for inst in insts:
        k = INST[inst]
        for page in range(1, len(pages[k]) + 1):
            h.shift_pick(k, *([11 + page] if page > 1 else []))
            h.wait(200)
            for i in range(16):  # each touched once: its description sent
                h.turn(i, 1, 1, GAP)
                h.turn(i, -1, 1, GAP)
            h.wait(700)
            for i in range(16):
                st0, _ = fresh()
                if i not in st0["ctrl"]:
                    continue
                n = st0["ctrl"][i][1]  # its steps (0 continuous)
                h.turn(i, -40, 6 if not n else (n + 39) // 40 + 1, GAP)
                d = max(1, (n - 1) // ticks) if n else 200 // ticks + 1
                for t in range(ticks + 1):
                    h.wait(120)
                    st, due = fresh()
                    for j in range(16):
                        for kind in ("ctrl", "val", "pulse", "band"):
                            if held[kind].get(j) != st[kind].get(j):
                                errs.append((f"{inst} p{page} e{i} at {held['val'].get(i, (0, 0, '?'))[2]!r}",
                                             f"encoder {j}'s {kind}: the E16 {held[kind].get(j)} | now {st[kind].get(j)}"))
                        want = st["desc"].get(j)
                        has = due[j] if j in due else held["desc"].get(j)
                        if want and has is not None and has != want and not (board == "c" and j in due):
                            errs.append((f"{inst} p{page} e{i} at {held['val'].get(i, (0, 0, '?'))[2]!r}",
                                         f"encoder {j}'s description: the E16's next {has!r} | now {want!r}"))
                    if t < ticks:
                        h.turn(i, d, 1, GAP)
    return errs


def walk_errors(n, seq):
    vs = [s[0][0] for s in seq if s[0]]
    if len(vs) != len(seq):
        return "no value"
    # the first tick up from the first state: state 1 (seq[0] is after one tick)
    for k in range(1, n):
        want = (k * 16383 + (n - 1) // 2) // (n - 1)
        if abs(vs[k - 1] - want) > 1:
            return f"tick {k}: ring {vs[k - 1]}, state {k} of {n} is {want} ({seq[k - 1][0][1]!r})"
    if any(v != vs[n - 2] for v in vs[n - 1:]):
        return f"past the last: moved on ({vs[n - 1:]})"
    return None


def check(key, r):
    """this board's broken rules for one control: [(rule, what)]"""
    inst, page, i, name, n, grouped, named, switch = key
    errs = []
    ctrl = r["ctrl"]
    if not ctrl:
        return [("words", "no CTRL")]
    flags, steps, label, cname = ctrl
    if not label or not cname:
        errs.append(("words", f"label {label!r}, name {cname!r}"))
    if not r["desc"] or "#" in r["desc"]:
        errs.append(("words", f"description {r['desc']!r}"))
    if n:
        want = n if n <= 127 else 0
        if steps != want:
            errs.append(("steps", f"the E16 is told {steps} steps, the states {n}"))
        for k, seq in enumerate(r["runs"]):
            if k and (n > 16 or grouped):
                continue  # pushed through a long or grouped list: by its groups (compared under "same")
            e = walk_errors(n, seq)
            if e:
                errs.append(("steps", ("pushed: " if k else "") + e))
    if named and not flags & P.F_LIST:
        errs.append(("menu", "no menu (F_LIST not set)"))
    if switch and flags & P.F_LIST:
        errs.append(("menu", "a switch with a menu"))
    if named:
        seq = r["runs"][0] if r["runs"] else []
        lists = [s for s in seq if s[1]]
        if not lists:
            errs.append(("menu", "turned: no menu sent"))
        for val, ls in seq:
            if not (val and ls):
                continue
            sel, cnt, first, rows = ls
            if not first <= sel < first + len(rows):
                errs.append(("marked", f"the marked entry {sel} isn't among the rows sent ({first}..)"))
                break
            entry, text = rows[sel - first], val[1]
            m = min(len(text), P.TEXT_MAX)
            if entry[:m] != text[:m] and not (named and not n and ">" in text):  # a shape between two
                errs.append(("marked", f"marks {entry!r}, the value is {text!r}"))
                break
    return errs


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--inst", action="append", help="only these instruments")
    ap.add_argument("--rules", action="store_true", help="print the rules")
    a = ap.parse_args()
    if a.rules:
        for k, t in RULES:
            print(f"{k:7s} {t}")
        return
    ctls = controls(a.inst or list(INST))
    res = {b: run(b, ctls) for b in ("py", "c")}
    broken = {}
    for b in ("py", "c"):
        who = "board" if b == "c" else "stand-in"
        seen = set()
        for where, what in current(b, a.inst or list(INST)):
            if (where.split(" at ")[0], what.split(":")[0]) not in seen:  # one a control and encoder
                seen.add((where.split(" at ")[0], what.split(":")[0]))
                broken.setdefault("current", []).append(f"{where}: {who}: {what}")
    for key in ctls:
        errs = [(rule, f"board: {w}") for rule, w in check(key, res["c"][key])]
        errs += [(rule, f"stand-in: {w}") for rule, w in check(key, res["py"][key])]
        rp, rc = res["py"][key], res["c"][key]
        strip = lambda r: (r["ctrl"], r["desc"], [[(v and v[1], ls and ls[3]) for v, ls in s] for s in r["runs"]])
        if strip(rp) != strip(rc):
            a_, b_ = strip(rp), strip(rc)
            what = "CTRL" if a_[0] != b_[0] else "description" if a_[1] != b_[1] else "values or menus while turning"
            errs.append(("same", f"{what} differ: stand-in {str(a_)[:160]} | board {str(b_)[:160]}"))
        for rule, w in errs:
            broken.setdefault(rule, []).append(f"{key[0]} p{key[1]} e{key[2]} {key[3]}: {w}")
    for rule, text in RULES:
        bad = broken.get(rule, [])
        print(f"{'ok  ' if not bad else 'FAIL'} {rule:7s} {text}")
        for line in bad[:30]:
            print(f"       {line}")
        if len(bad) > 30:
            print(f"       ... {len(bad) - 30} more")
    print(f"{len(ctls)} controls, {len(RULES)} rules, {sum(map(len, broken.values()))} broken")
    sys.exit(1 if broken else 0)


if __name__ == "__main__":
    main()
