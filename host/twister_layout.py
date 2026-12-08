#!/usr/bin/env python3
"""A printable sheet of the Midi Fighter Twister's layout: every instrument's banks as the
Twister's 4 x 4 encoders (its user guide's naming: 1..16 from the top left, side buttons left
and right), the parameter on each, the instrument's colour, the detents. Read from fw/twister.c
(the instruments), fw/e16_layout.h (their pages, the E16's), include/synth_params.h and
fw/midimap.c (the names), so it follows the firmware.

  python3 host/twister_layout.py [out.pdf]       (default build/twister_layout.pdf; Brave prints it)
"""
import colorsys
import html
import os
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
CUTTER = {16: "energy", 17: "density", 18: "syncopation", 19: "anchor", 20: "build", 21: "character",
          22: "release", 23: "memory", 24: "surprise", 25: "phrase bars", 26: "phrases / section",
          27: "silences", 28: "samples", 29: "arrangement", 30: "preset",
          31: "complexity", 32: "principles", 33: "cycle", 34: "mirror", 46: "rhythm on",
          47: "haunt", 48: "haunt distance", 49: "memory (heard)", 50: "forecast", 51: "ghosts", 52: "pre-echo",
          55: "eerie presence", 56: "eerie absence", 57: "weird", 58: "departed agent", 62: "time on"}
VOICES = ["drums", "melody 1", "melody 2"]


def read(rel):
    with open(os.path.join(ROOT, rel)) as f:
        return f.read()


def synth_params():
    """ID -> (name, kind, lo, hi)"""
    out = {}
    for m in re.finditer(r"SY\(\s*(\w+)\s*,\s*(\w+)\s*,\s*(SK_\w+)\s*,\s*([-\d.e]+)\s*,\s*([-\d.e]+)",
                         read("include/synth_params.h")):
        out[m.group(1)] = (m.group(2), m.group(3), float(m.group(4)), float(m.group(5)))
    return out


def names(var):
    """a C array of strings in fw/midimap.c -> {UPPER: name}"""
    m = re.search(var + r"\[[^\]]*\]\s*=\s*\{(.*?)\};", read("fw/midimap.c"), re.S)
    return {n.upper(): n for n in re.findall(r'"(\w+)"', m.group(1))}


def expand_macros(src, names):
    """one-parameter #define macros whose names match the regex names (twister.c's LFO(n) and
    ROUTE(n), e16_layout.h's E_*), expanded in the tables"""
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    defs = {}
    pat = r"#define (" + names + r")\((\w+)\)((?:[^\n]*\\\n)*[^\n]*)"
    for m in re.finditer(pat, src):
        defs[m.group(1)] = (m.group(2), m.group(3).replace("\\\n", " "))
    src = re.sub(r"#define (?:" + names + r")\(\w+\)(?:[^\n]*\\\n)*[^\n]*", "", src)

    def one(m):
        param, body = defs[m.group(1)]
        arg = m.group(2).strip()
        body = re.sub(r"##\s*" + param + r"\s*##", arg, body)
        body = re.sub(r"##\s*" + param + r"\b|\b" + param + r"\s*##", arg, body)
        return re.sub(r"\b" + param + r"\b", arg, body)

    alt = "|".join(map(re.escape, defs)) or "(?!)"
    return re.sub(r"\b(" + alt + r")\(([^()]*)\)", one, src)


def layouts(src):
    """fw/e16_layout.h's pages -> {E_*: 64 controls}"""
    src = expand_macros(src, r"E_\w+")
    out = {}
    for m in re.finditer(r"static const struct ctl (E_\w+)\[E16_NCTL\]\s*=\s*\{(.*?)\};", src, re.S):
        body, items = m.group(2), []
        for t in re.finditer(r"LFO\((\d)\)|ROUTE\((\d)\)|VS\((\w+),\s*(\d+)\)|S\((\w+)\)|V\((\w+)\)|R\((\w+)\)|C\((\d+)\)|"
                             r"M([DA])\((\d+),\s*(\d+)\)|__", body):
            if t.group(1):
                n = t.group(1)
                items += [("S", f"LFO{n}{x}") for x in ("SHAPE", "RATE", "SYNC", "MODE", "RISE", "DELAY", "PHASE")]
                items.append(None)
            elif t.group(2):
                n = t.group(2)
                items += [("S", f"MOD{n}{x}") for x in ("SRC", "DST", "AMT")] + [None]
            elif t.group(3):
                items.append(("VS", t.group(3), int(t.group(4))))
            elif t.group(5):
                items.append(("S", t.group(5)))
            elif t.group(6):
                items.append(("V", t.group(6)))
            elif t.group(7):
                items.append(("R", t.group(7)))
            elif t.group(8):
                items.append(("C", int(t.group(8))))
            elif t.group(9):  # an LFO's destination slot (fw/e16_layout.h): ("MD" | "MA", lfo, slot)
                items.append(("M" + t.group(9), int(t.group(10)), int(t.group(11))))
            else:
                items.append(None)
        out[m.group(1)] = (items + [None] * 64)[:64]
    return out


def instruments(src):
    m = re.search(r"g_inst\[\]\s*=\s*\{(.*?)\};", src, re.S)
    return [(n, int(h), int(v), l) for n, h, v, l in
            re.findall(r'\{"([^"]+)",\s*(\d+),\s*(\d+),\s*(E_\w+)\}', m.group(1))]


def types(src):
    """the firmware's parameter types: {(kind, id): VOLUME | PITCH | TIME}"""
    out = {}
    for ty, kind, body in re.findall(r"TYPE_(VOLUME|PITCH|TIME)_(SYN|VOICE|REV|CUT)\[\]\s*=\s*\{(.*?)\};", src, re.S):
        k = {"SYN": "S", "VOICE": "V", "REV": "R", "CUT": "C"}[kind]
        for item in re.findall(r"(?:SP_|MT_|RK_)?(\w+)", body):
            out[(k, int(item) if item.isdigit() else item)] = ty
    return out


def hue_rgb(v):
    """the Twister's colour wheel 1..126: blue, cyan, green, yellow, orange, red, magenta, blue"""
    deg = (240 - (v - 1) / 125 * 360) % 360
    r, g, b = colorsys.hsv_to_rgb(deg / 360, 0.85, 0.95)
    return f"#{int(r * 255):02x}{int(g * 255):02x}{int(b * 255):02x}"


def detent_rules():
    """fw/param_rules.h: {(kind S | V | R, ID): note} for the controls with detents"""
    out = {}
    for kind, ident, rule, vals in re.findall(r"\{PR_(SYN|VOICE|REV), (?:SP_|MT_|RK_)(\w+), PR_(\w+), \d+, \{([^}]*)\}\}",
                                              read("fw/param_rules.h")):
        k = {"SYN": "S", "VOICE": "V", "REV": "R"}[kind]
        if rule == "TEMPO":
            out[(k, ident)] = "detents: notes at the tempo"
        elif rule == "POSITIONS":
            out[(k, ident)] = "detent"
        else:
            xs = [int(v) / 65536 for v in vals.split(",") if v.strip()]
            whole = len(xs) > 6 and all(b - a == 1 for a, b in zip(xs, xs[1:]))  # every whole one: a range
            out[(k, ident)] = f"detents {xs[0]:g} .. {xs[-1]:g}" if whole else \
                "detents " + " ".join(f"{x:g}" for x in xs) if len(xs) > 1 else f"detent {xs[0]:g}"
    return out


DETENTS = None
CUT_STEPS = {25: "1..127 bars", 26: "8 steps", 27: "0..127", 28: "switch", 30: "7 presets",
             31: "0..6 · 0 off", 32: "9 choices", 33: "free, prime, 5..47", 46: "switch", 62: "switch"}


def label(c, voice, sp, mt, rk):
    """(name, note) of a control for the instrument's voice; None: dark"""
    global DETENTS
    if DETENTS is None:
        DETENTS = detent_rules()
    if c is None:
        return None
    k = c[0]
    if k in ("MD", "MA"):  # an LFO's destination slot (fw/twister.c, fw/e16_layout.h)
        return ("dest" if k == "MD" else "amount") + f" {c[2] + 1}", "slot" if k == "MD" else "detent 0"
    if k == "S":
        name, kind, lo, hi = sp[c[1]]
        if c[1] == "FXSEND" and voice == "reverb":
            return "synth send", ""
        if kind == "SK_INT":
            if re.fullmatch(r"LFO\dMODE", c[1]):
                return name, "steps by shape"
            return name, "switch" if hi - lo == 1 else "steps"
        return name, DETENTS.get(("S", c[1]), "")
    if k in ("V", "VS"):
        t = c[1]
        v = c[2] if k == "VS" else voice
        if t == "CUTTER":  # each voice's cutter (on the cutter's pages, VS)
            return (f"cutter on {VOICES[v]}", "switch") if isinstance(v, int) and 0 <= v < 3 else None
        if t == "FXSEND" and k == "VS":
            return f"{VOICES[v]} send", ""
        note = DETENTS.get(("V", t), "")
        if t in ("TEMPOLOCK", "BGADVANCE", "ENVHOLD", "PVTRANSIENT", "ALGO"):
            note = "switch"
        elif t in ("BUFNUM", "BANK", "REPEATS", "MAXGRAINS", "NOTEMODE", "OUT", "PAULSTRETCH"):
            note = "steps"
        return mt.get(t, t.lower()), note
    if k == "R":
        return rk.get(c[1], c[1].lower()), ("switch" if c[1] == "GLIDEMODE" else "steps" if c[1] == "SHIMINTERVAL"
                                            else DETENTS.get(("R", c[1]), ""))
    if k == "C":
        return CUTTER.get(c[1], f"CC {c[1]}"), CUT_STEPS.get(c[1], f"CC {c[1]}")
    return None


CSS = """
@page { size: A4 landscape; margin: 9mm; }
body { font-family: 'DejaVu Sans', Arial, sans-serif; color: #1b1b1b; margin: 0; }
.page { page-break-after: always; }
.page:last-child { page-break-after: auto; }
h1 { font-size: 17pt; margin: 0 0 2mm; display: flex; align-items: center; gap: 3mm; }
h1 .sw { width: 9mm; height: 5mm; border-radius: 2.5mm; display: inline-block; }
.legend { font-size: 8.5pt; color: #555; margin-bottom: 3mm; }
.banks { display: grid; grid-template-columns: 1fr 1fr; gap: 4mm 8mm; }
.banks.tight { row-gap: 1mm; }
.banks.tight .box { grid-auto-rows: 20mm; }
table.cut { border-collapse: collapse; font-size: 7pt; line-height: 1.2; width: 100%; }
table.cut th { text-align: left; font-size: 7pt; color: #555; border-bottom: 1.2px solid #222; padding: 0.6mm 1.5mm; }
table.cut td { border-bottom: 0.5px solid #ccc; padding: 0.55mm 1.5mm; vertical-align: top; }
table.cut td.pos { white-space: nowrap; color: #555; }
table.cut td.val { width: 30%; }
.cc { color: #999; font-size: 7pt; }
.fig { display: flex; flex-direction: column; align-items: center; }
.fig h2 { font-size: 11pt; margin: 0 0 1.5mm; }
.dev { display: flex; align-items: center; gap: 2mm; }
.side { width: 19mm; font-size: 7pt; color: #444; display: flex; flex-direction: column; gap: 6mm;
        padding-top: 4mm; }
.side.left { text-align: right; }
.side b { color: #000; }
.box { border: 1.4px solid #222; border-radius: 6mm; padding: 2.5mm; display: grid;
       grid-template-columns: repeat(4, 27mm); grid-auto-rows: 21mm; gap: 1.2mm 1.5mm; }
.enc { display: flex; flex-direction: column; align-items: center; }
.knob { width: 11mm; height: 11mm; border-radius: 50%; border: 1.6px dotted #555; position: relative;
        display: flex; align-items: center; justify-content: center; font-size: 7pt; color: #666; }
.knob::after { content: ''; position: absolute; bottom: -1.9mm; left: 2.6mm; width: 5.8mm; height: 1.5mm;
        border-radius: 0.8mm; background: var(--c); }
.name { font-size: 7.4pt; font-weight: bold; margin-top: 2.6mm; text-align: center; line-height: 1.05; }
.note { font-size: 6.2pt; color: #666; text-align: center; }
.note.det { color: #b00; font-weight: bold; }
.off .knob { border-color: #ccc; color: #ccc; }
.off .knob::after { background: #ddd; }
.off .name { color: #bbb; font-weight: normal; }
.empty { font-size: 9pt; color: #999; padding: 20mm 0; }
"""


def figure(title, cells, color, colors):
    rows = []
    for i, cell in enumerate(cells):
        if cell is None:
            rows.append(f'<div class="enc off"><div class="knob">{i + 1}</div><div class="name">-</div></div>')
            continue
        name, note = cell
        cls = "note det" if note.startswith("detent") else "note"
        ty = colors[i]
        if ty == "VOLUME":   # blinks: half bright, then at the least
            strip = f"repeating-linear-gradient(90deg, {color} 0 1.4mm, #f2f2f2 1.4mm 2.1mm)"
            note = (note + " · " if note else "") + "blinks"
        elif ty == "TIME":   # breathes
            strip = f"linear-gradient(90deg, #f2f2f2, {color}, #f2f2f2)"
            note = (note + " · " if note else "") + "breathes"
        elif ty == "PITCH":  # dim
            strip = f"color-mix(in srgb, {color} 25%, white)"
            note = (note + " · " if note else "") + "dim"
        else:
            strip = color
        cls = "note det" if note.startswith("detent") else "note"
        rows.append(f'<div class="enc"><div class="knob" style="--c:{strip}">{i + 1}</div>'
                    f'<div class="name">{html.escape(name)}</div><div class="{cls}">{html.escape(note)}</div></div>')
    return (f'<div class="fig"><h2>{html.escape(title)}</h2><div class="dev">'
            '<div class="side left"><div><b>instrument +</b><br>left 1</div><div>bank -<br>left 2</div>'
            '<div><b>instrument -</b><br>left 3</div></div>'
            f'<div class="box">{"".join(rows)}</div>'
            '<div class="side right"><div><b>keep synth</b><br>right 1</div><div>bank +<br>right 2</div>'
            '<div><b>undo keep</b><br>right 3</div></div>'
            '</div></div>')


INFO_RE = re.compile(r"^([SVRC])\s+(\S+)\s+(\{[^}]*\}~?|\w+\([^)]*\)~?|\S+)\s*(\[[^\]]*\])?\s*(<[^>]*>)?\s*(.*)$")


def info(kind):
    """include/param_info.txt's lines of a kind: name -> (format, range, description)"""
    out = {}
    for line in read("include/param_info.txt").splitlines():
        m = INFO_RE.match(line)
        if m and m.group(1) == kind:
            out[m.group(2)] = (m.group(3).rstrip("~"), m.group(4) or "", m.group(6))
    return out


def cut_reads(cc, v):
    """the state the ESP reads from the CC value v (fw/twister.c cut_reads, esp/cutter/cutter.c)"""
    return {25: max(v, 1) - 1, 26: v * 7 // 127, 28: int(v >= 64), 30: v * 7 // 128, 31: (v * 6 + 63) // 127,
            32: v * 9 // 128, 33: v * 15 // 128, 46: int(v >= 64), 48: v * 15 // 127, 49: v * 15 // 127,
            62: int(v >= 64)}.get(cc, v)


def first_cc(cc, st):
    return next((v for v in range(128) if cut_reads(cc, v) == st), 127)


CUT_NOTES = {25: "the CC value is the bars (0 reads 1)", 27: "the CC value is the count"}


def cut_values(cc, f, rng):
    """a cutter CC's values in words, the CC values where stepped ones start in grey"""
    cc_at = lambda st: f'<span class="cc">{first_cc(cc, st)}</span>'  # noqa: E731
    if f.startswith("{"):
        return ", ".join(f"{html.escape(it)} {cc_at(i)}" for i, it in enumerate(f.strip("{}").split(",")))
    if f == "on/off":
        return f"off {cc_at(0)}, on {cc_at(1)} (a tap; on at start-up)"
    nums = [float(x) for x in rng.strip("[]").split() if x not in ("..", "lin", "exp", "cube")]
    lo, hi = (nums[0], nums[-1]) if nums else (0, 1)
    g = lambda x: f"{x:+g}" if lo < 0 else f"{x:g}"  # noqa: E731
    m = re.fullmatch(r"n\((\d+):([^)]*)\)", f)
    if f == "%":
        out = "0 .. 100 %"
    elif f == "+-%":
        out = "-100 .. +100 % (the centre, CC 64: 0)"
    elif m:
        k, lab = int(m.group(1)), m.group(2)
        out = f"{k}: {lab}, {g(lo + 1)} .. {g(hi)}" if k == lo else f"{g(lo)} .. {g(hi - 1)}, {k}: {lab}"
    else:
        out = f"{g(lo)} .. {g(hi)}" + {"n": "", "bars": " bars"}.get(f, " " + f)
    states = int(hi - lo) + 1 if f.startswith("n") else 0
    if cc not in CUT_NOTES and 1 < states <= 8:  # a few steps: where each starts
        out += " &nbsp;CC " + ", ".join(cc_at(i) for i in range(states))
    return out + (f' <span class="cc">({CUT_NOTES[cc]})</span>' if cc in CUT_NOTES else "")


def cutter_page(cells, color):
    """a page after the cutter's banks: every knob, its CC, values and what it does"""
    ci, vi = info("C"), info("V")
    rows = []
    for i, c in enumerate(cells):
        if not c:
            continue
        pos = f"{i // 16 + 1} · {i % 16 + 1}"
        if c[0] == "C":
            f, rng, desc = ci.get(str(c[1]), ("", "", ""))
            rows.append((pos, str(c[1]), CUTTER.get(c[1], ""), cut_values(c[1], f, rng), html.escape(desc)))
        elif c[0] == "VS" and c[1] == "CUTTER":
            f, rng, desc = vi.get("cutter", ("", "", ""))
            items = f.strip("{}").split(",")
            rows.append((pos, "", f"cutter on {VOICES[c[2]]}", f"{items[0]} / {items[1]} (a tap)", html.escape(desc)))
    body = "".join(f"<tr><td class=pos>{p}</td><td class=pos>{cc}</td><td><b>{html.escape(n)}</b></td>"
                   f"<td class=val>{v}</td><td>{d}</td></tr>" for p, cc, n, v, d in rows)
    return (f'<div class="page"><h1><span class="sw" style="background:{color}"></span>cutter: the knobs'
            ' <span style="font-size:10pt;color:#777;font-weight:normal">include/param_info.txt</span></h1>'
            '<div class="legend">Three cutters play from these knobs, one per voice, each with its own dice, its '
            'voice\'s sample and its own history; each voice has its switch (drums: bank 1\'s bottom right, melody 1 '
            'and 2: bank 2\'s bottom row). '
            'Every cutter knob is a CC on the cutter\'s MIDI channel: the Twister sends it, the '
            'Machinedrum\'s MIDI machine can send the same numbers, and the ESP32 reads them. A knob moves one CC value '
            'a tick (8 pressed); the choices one step per 4 ticks. <span class="cc">Grey</span>: the CC value where a '
            'choice starts. Page 1\'s knobs act from the next 16th unless said; page 2 (rhythm) at rest &mdash; '
            'complexity 0 and mirror 0 &mdash; and page 3 (time) at rest &mdash; all 0, the memory 8 phrases, the '
            'forecast at the centre &mdash; leave the cutter playing exactly as page 1 alone (a double tap sets each '
            'there). Each page\'s bottom right knob is its switch (page 1\'s the cutter\'s own): a page switched off '
            'is at rest and its knobs stay where they are. Page 3 hears what the cutter played (a take: a phrase as played) and acts on it, every event on '
            'the 16th grid: nothing on it changes a hit\'s timing or speed.</div>'
            '<table class="cut"><tr><th>bank · knob</th><th>CC</th><th>name</th><th>values</th><th>what it does</th>'
            f'</tr>{body}</table></div>')


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build", "twister_layout.pdf")
    src = read("fw/twister.c")
    sp, mt, rk = synth_params(), names("mm_target_names"), names("rk_names")
    lays, insts = layouts(read("fw/e16_layout.h")), instruments(src)
    tys = types(read("fw/ctl.c"))
    pages = []
    for name, hue, voice, lay in insts:
        color = hue_rgb(hue)
        v = voice if lay == "E_VOICE" else name
        cells = [label(c, v, sp, mt, rk) for c in lays[lay]]
        colors = []
        for c, cell in zip(lays[lay], cells):
            ty = tys.get(("V" if c[0] == "VS" else c[0], c[1])) if (c and cell) else None
            colors.append(ty)
        figs = []
        for b in range(4):
            bank = cells[16 * b:16 * b + 16]
            if any(bank):
                figs.append(figure(f"{name}, bank {b + 1}", bank, color, colors[16 * b:16 * b + 16]))
        extra = ('<br><b>LFOs</b>: shape 0..5 sine, tri, saw down, saw up, square, S&amp;H; 6..11 generators (markov, '
                 'walk, chaos, net, 1/f, sieve), a new value a cycle, synced on the clock\'s 32nds. Mode: per note, one '
                 'cycle, free; on a generator its variant. Phase: a generator\'s seed. Bounce: its character.'
                 if any(cl and re.fullmatch(r"lfo\dShape", cl[0]) for cl in cells) else '')
        if any(cl and re.fullmatch(r"sr\dSrc", cl[0]) for cl in cells):
            extra += ('<br><b>System routes</b> (bank 4): an LFO (its own copy: no note restarts it; synced on the '
                      'clock\'s 32nds) or a macro onto a voice\'s, the reverb\'s or the cutter\'s control '
                      '(drums / mel1 / mel2: rate .. release; reverb size .. shimmer; cut energy .. mirror). The knob '
                      'stays where it is set, the route moves its sound; never in a synth preset.')
        pages.append(f'<div class="page"><h1><span class="sw" style="background:{color}"></span>{html.escape(name)}'
                     f' <span style="font-size:10pt;color:#777;font-weight:normal">colour {hue}</span></h1>'
                     '<div class="legend">Encoders relative; turning = 1/512 of the range a tick, pressed and turned '
                     '= coarse (1/64). <span style="color:#b00;font-weight:bold">detent</span>: the value stops there '
                     'for 12 ticks (3 pressed), caught from 6 ticks away. steps: one value per 4 ticks (2 for long '
                     'lists). <b>Tap</b> (push and let go, not turned): flips a switch; <b>double tap</b>: the default '
                     '(an LFO\'s dest slot: the route removed). Dest slots: turning an empty one up makes a route from '
                     'this LFO, down to none frees it. After a bank or instrument change the '
                     'encoder with the bank\'s number blinks. Every encoder in the instrument\'s colour; '
                     '<b>volume</b> blinks (250 ms half bright, 125 ms at the least), <b>time</b> breathes slowly, '
                     '<b>pitch</b> is dim. A selector\'s ring shows its steps (two: half or full).'
                     f'{extra}</div><div class="banks{' tight' if extra else ''}">{"".join(figs)}</div></div>')
        if any(c and c[0] == "C" for c in lays[lay]):
            pages.append(cutter_page(lays[lay], color))
    page = f'<!doctype html><html><head><meta charset="utf-8"><style>{CSS}</style></head><body>{"".join(pages)}</body></html>'
    os.makedirs(os.path.dirname(out), exist_ok=True)
    tmp = os.path.splitext(out)[0] + ".html"
    with open(tmp, "w") as f:
        f.write(page)
    # headless Brave prints with a temporary profile of its own (/tmp/.org.chromium.Chromium.*): the user's
    # Brave and its profile stay untouched
    subprocess.run(["brave", "--headless=new", "--disable-gpu", "--no-pdf-header-footer", f"--print-to-pdf={out}",
                    "file://" + os.path.abspath(tmp)], check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                   timeout=60)
    print(out, f"({len(pages)} instruments; {tmp})")


if __name__ == "__main__":
    main()
