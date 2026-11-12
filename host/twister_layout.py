#!/usr/bin/env python3
"""A printable sheet of the Midi Fighter Twister's layout: every instrument's banks as the
Twister's 4 x 4 encoders (its user guide's naming: 1..16 from the top left, side buttons left
and right), the parameter on each, the instrument's colour, the detents. Read from fw/twister.c
(the layouts and instruments), include/synth_params.h and fw/midimap.c (the names), so it follows
the firmware.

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
          27: "silences", 28: "samples", 29: "arrangement", 30: "preset"}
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


def layouts(src):
    src = re.sub(r"/\*.*?\*/", "", src, flags=re.S)
    out = {}
    for m in re.finditer(r"static const struct ctl (L_\w+)\[NENC\]\s*=\s*\{(.*?)\};", src, re.S):
        body, items = m.group(2), []
        for t in re.finditer(r"LFO\((\d)\)|ROUTE\((\d)\)|VS\((\w+),\s*(\d+)\)|S\((\w+)\)|V\((\w+)\)|R\((\w+)\)|C\((\d+)\)|__",
                             body):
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
            else:
                items.append(None)
        out[m.group(1)] = (items + [None] * 64)[:64]
    return out


def instruments(src):
    m = re.search(r"g_inst\[\]\s*=\s*\{(.*?)\};", src, re.S)
    return [(n, int(h), int(v), l) for n, h, v, l in
            re.findall(r'\{"([^"]+)",\s*(\d+),\s*(\d+),\s*(L_\w+)\}', m.group(1))]


def types(src):
    """the firmware's parameter types: ({(kind, id): type}, {type: (hue, variant)})"""
    out = {}
    for ty, kind, body in re.findall(r"TYPE_(VOLUME|PITCH|TIME)_(SYN|VOICE|REV|CUT)\[\]\s*=\s*\{(.*?)\};", src, re.S):
        k = {"SYN": "S", "VOICE": "V", "REV": "R", "CUT": "C"}[kind]
        for item in re.findall(r"(?:SP_|MT_|RK_)?(\w+)", body):
            out[(k, int(item) if item.isdigit() else item)] = ty
    m = re.search(r"g_ty_hue\[TY_NUM\]\s*=\s*\{0, (\d+), (\d+), (\d+)\}", src)
    h = [int(x) for x in m.groups()]
    return out, {"VOLUME": h[0], "PITCH": h[1], "TIME": h[2]}


def type_look(ty, inst_hue, hues):
    """as fw/twister.c enc_type: ('alt', hue) alternating with the instrument's, ('blink', None) too near it"""
    d = abs(hues[ty] - inst_hue)
    return ("blink", None) if min(d, 126 - d) <= 12 else ("alt", hues[ty])


def hue_rgb(v):
    """the Twister's colour wheel 1..126: blue, cyan, green, yellow, orange, red, magenta, blue"""
    deg = (240 - (v - 1) / 125 * 360) % 360
    r, g, b = colorsys.hsv_to_rgb(deg / 360, 0.85, 0.95)
    return f"#{int(r * 255):02x}{int(g * 255):02x}{int(b * 255):02x}"


def label(c, voice, sp, mt, rk):
    """(name, note) of a control for the instrument's voice; None: dark"""
    if c is None:
        return None
    k = c[0]
    if k == "S":
        name, kind, lo, hi = sp[c[1]]
        if c[1] == "FXSEND" and voice == "reverb":
            return "synth send", ""
        if c[1] == "LIVEMOD":
            return name, "detent 1"
        if kind != "SK_INT" and lo < 0 < hi:
            return name, "detent 0"
        return name, "steps" if kind == "SK_INT" else ""
    if k in ("V", "VS"):
        t = c[1]
        v = c[2] if k == "VS" else voice
        if t == "CUTTER":
            return ("cutter on drums", "switch") if v in (0, "drums") else None
        if t == "FXSEND" and k == "VS":
            return f"{VOICES[v]} send", ""
        note = {"RATE": "detent 1", "PITCH": "detent 1", "AMP": "detent 1", "VOLUME": "detent 1",
                "RANDOMPITCH": "detent 0"}.get(t, "")
        if t in ("BUFNUM", "BANK", "REPEATS", "MAXGRAINS", "NOTEMODE", "OUT", "TEMPOLOCK", "BGADVANCE",
                 "ENVHOLD", "PVTRANSIENT", "ALGO"):
            note = "steps"
        return mt.get(t, t.lower()), note
    if k == "R":
        return rk.get(c[1], c[1].lower()), "128 steps"
    if k == "C":
        return CUTTER.get(c[1], f"CC {c[1]}"), f"CC {c[1]}"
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
        look = colors[i]
        if look and look[0] == "alt":  # half the instrument's colour, half the type's: they alternate
            strip = f"linear-gradient(90deg, {color} 50%, {look[1]} 50%)"
            note = (note + " · " if note else "") + "alternates"
        elif look:                     # the instrument's colour, blinking
            strip = f"repeating-linear-gradient(90deg, {color} 0 1.2mm, #e8e8e8 1.2mm 2.2mm)"
            note = (note + " · " if note else "") + "blinks"
        else:
            strip = color
        cls = "note det" if note.startswith("detent") else "note"
        rows.append(f'<div class="enc"><div class="knob" style="--c:{strip}">{i + 1}</div>'
                    f'<div class="name">{html.escape(name)}</div><div class="{cls}">{html.escape(note)}</div></div>')
    return (f'<div class="fig"><h2>{html.escape(title)}</h2><div class="dev">'
            '<div class="side left"><div><b>instrument +</b><br>left 1</div><div>bank -<br>left 2</div>'
            '<div><b>instrument -</b><br>left 3</div></div>'
            f'<div class="box">{"".join(rows)}</div>'
            '<div class="side right"><div>-<br>right 1</div><div>bank +<br>right 2</div><div>-<br>right 3</div></div>'
            '</div></div>')


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "build", "twister_layout.pdf")
    src = read("fw/twister.c")
    sp, mt, rk = synth_params(), names("mm_target_names"), names("rk_names")
    lays, insts = layouts(src), instruments(src)
    tys, ty_hues = types(src)
    pages = []
    for name, hue, voice, lay in insts:
        color = hue_rgb(hue)
        v = voice if lay == "L_VOICE" else name
        cells = [label(c, v, sp, mt, rk) for c in lays[lay]]
        colors = []
        for c, cell in zip(lays[lay], cells):
            ty = tys.get(("V" if c[0] == "VS" else c[0], c[1])) if (c and cell) else None
            if ty:
                kind, h = type_look(ty, hue, ty_hues)
                colors.append((kind, hue_rgb(h) if h else None))
            else:
                colors.append(None)
        figs = []
        for b in range(4):
            bank = cells[16 * b:16 * b + 16]
            if any(bank):
                figs.append(figure(f"{name}, bank {b + 1}", bank, color, colors[16 * b:16 * b + 16]))
        pages.append(f'<div class="page"><h1><span class="sw" style="background:{color}"></span>{html.escape(name)}'
                     f' <span style="font-size:10pt;color:#777;font-weight:normal">colour {hue}</span></h1>'
                     '<div class="legend">Encoders relative; turning = 1/512 of the range a tick, pressed and turned '
                     '= coarse (1/64). <span style="color:#b00;font-weight:bold">detent</span>: holds at the centre '
                     'for 4 ticks, lit brighter. steps: one value at a time. After a bank or instrument change the '
                     'encoder with the bank\'s number blinks. Colours: the instrument\'s, but '
                     + ", ".join(f'<span style="color:{hue_rgb(ty_hues[t])};font-weight:bold">'
                                 f'{t.lower()}</span>' for t in ("VOLUME", "PITCH", "TIME"))
                     + ' parameters alternate between the instrument\'s colour and their own (125 ms each); where'
                     ' theirs is too near the instrument\'s they blink instead.</div>'
                     f'<div class="banks">{"".join(figs)}</div></div>')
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
