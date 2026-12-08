#!/usr/bin/env python3
"""The E16 on the PC: our firmware's core (e16/core/ui.c), built for the PC, draws its screen and
rings in a browser page, and a stand-in for the board feeds it the E16 pages of fw/e16_layout.h
with the real names, ranges and formats (include/synth_params.h, include/param_info.txt), but
values, notes and a clock of its own. Nothing goes to the board.

  host/e16_sim.py [--card DIR] [port]    default 8716, then open http://127.0.0.1:8716/ in Brave
  host/e16_sim.py [--card DIR] --png DIR scripted scenes, each saved as a picture, and a sheet
  host/e16_sim.py --board c [...]        the board's own E16 layer (fw/e16.c, built for the PC with
                                         host/e16_board_pc.c around it) in place of the stand-in

--card: a copy of the SD card (its drums/, melody/, wavetables/ folders): the voices' views show
those samples, with transients found by the board's own detector (fw/transients.c), and the
oscillators' views those tables. Without it, made-up ones.
--onsets NAME: whose transients the sample view shows: flux (default: what host/prepare_sd.cpp
writes to the card) or flux+kick (a candidate, host/onset_lab.py); the page has a switch for it.

In the page: the mouse wheel (a trackpad's two-finger scroll) over an encoder turns it, and so does
dragging it up or down (with Ctrl held only turns, never a push); a click
pushes it (a tap); two quick clicks are a double tap (back to the default); holding still is a long
push; holding still a moment (or Alt) and then dragging turns it while pushed (the fine steps). The Shift key (or the round button) is Shift: the
instruments, keep / undo and the pages are there, pick one with a click while it's held; Shift on
its own is the way back (out of assign, a pinned view unpinned).

What the stand-in board does is what the board's E16 layer is meant to do (e16/README.md): the
gestures, detents, lists, pulses, assign, the modulation's band and dot, the views.
"""
import argparse
import ctypes
import http.server
import json
import math
import os
import random
import re
import shutil
import struct
import subprocess
import sys
import threading
import time
import traceback

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host"))
import twister_layout as tl  # noqa: E402

BUILD = os.path.join(ROOT, "build", "e16_sim")
SX = [0xF0, 0x7D, 0x43, 0x4C]


# ---- the protocol's numbers, from e16/proto.h ----

class _P:
    pass


def proto():
    """E16_* names of e16/proto.h: commands, flags, enums -> P.NAME (without E16_)"""
    src = re.sub(r"/\*.*?\*/", "", tl.read("e16/proto.h"), flags=re.S)
    P = _P()
    for name, val in re.findall(r"#define E16_(\w+)\s+(0x[0-9A-Fa-f]+|\d+)\b", src):
        setattr(P, name, int(val, 0))
    for body in re.findall(r"enum\s*\{(.*?)\}", src, re.S):
        n = 0
        for item in body.split(","):
            item = item.strip()
            if not item:
                continue
            m = re.match(r"E16_(\w+)(?:\s*=\s*(0x[0-9A-Fa-f]+|\d+))?", item)
            if m.group(2):
                n = int(m.group(2), 0)
            setattr(P, m.group(1), n)
            n += 1
    return P


P = proto()

TR_WRAP = r"""
#include <stdlib.h>
#include "transients.h"
#include "reverb_ctl.h"
#include "gen.h"
/* the ESP's generators (esp/gen/gen.c) for the stand-in's LFOs, by handle */
void* pcgen_new(void) { return calloc(1, sizeof(struct gen)); }
void pcgen_init(void* g, int type, int mode, float ch, uint32_t seed) { gen_init((struct gen*)g, type, mode, ch, seed); }
void pcgen_character(void* g, float ch) { gen_set_character((struct gen*)g, ch); }
float pcgen_step(void* g) { return gen_step((struct gen*)g); }
static const int16_t* g_x;
static int16_t get(void* c, uint32_t i) { (void)c; return g_x[i]; }
int tr_array(const int16_t* x, uint32_t n, uint32_t* pos) { g_x = x; return tr_analyse(get, 0, n, TR_BINS, pos, 0); }
/* the board's plate control (fw/reverb_ctl.c): its rails' lengths, as the board would send them */
static struct rv_ctl g_rvc;
static struct rv_regs g_rvo;
static int g_rv_on;
void rvw_params(int32_t time, int32_t decay, int32_t hf, int32_t rand1, int32_t wander, int32_t glide,
                int32_t rand2, int glide_mode) {
    const struct rv_params p = {.decay = decay, .time = time, .glide = glide, .hf_decay = hf, .rand1 = rand1,
                                .rand2 = rand2, .wander = wander, .glide_mode = glide_mode};
    if (!g_rv_on)
        rv_init(&g_rvc, 48000, 12345, &p), g_rv_on = 1;
    else
        rv_set(&g_rvc, &p);
}
void rvw_blocks(int n, uint32_t* len) {
    while (n-- > 0)
        rv_block(&g_rvc, &g_rvo);
    for (int r = 0; r < RV_RAILS; ++r)
        len[r] = g_rvo.target[r];
}
"""


def build_core():
    """the E16's core and the board's transient detector, built for the PC; with E16_SIM_ASAN=1
    under AddressSanitizer and UndefinedBehaviorSanitizer (host/e16_test.py --asan)"""
    os.makedirs(BUILD, exist_ok=True)
    asan = os.environ.get("E16_SIM_ASAN") == "1"
    so = os.path.join(BUILD, "libui_asan.so" if asan else "libui.so")
    wrap = os.path.join(BUILD, "tr_wrap.c")
    if not os.path.exists(wrap) or open(wrap).read() != TR_WRAP:
        with open(wrap, "w") as f:
            f.write(TR_WRAP)
    srcs = [os.path.join(ROOT, "e16", "core", "ui.c"), os.path.join(ROOT, "fw", "transients.c"),
            os.path.join(ROOT, "fw", "reverb_ctl.c"), os.path.join(ROOT, "esp", "gen", "gen.c"), wrap]
    deps = srcs + [os.path.join(ROOT, p) for p in ("e16/core/ui.h", "e16/proto.h", "fw/transients.h",
                                                   "fw/reverb_ctl.h", "fw/dmath.h", "esp/gen/gen.h")]
    if not os.path.exists(so) or any(os.path.getmtime(d) > os.path.getmtime(so) for d in deps):
        san = ["-g", "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if asan else []
        subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter", "-shared", "-fPIC"] + san +
                       ["-I", os.path.join(ROOT, "deps", "E16-SDK", "examples", "common"),
                        "-I", os.path.join(ROOT, "fw"), "-I", os.path.join(ROOT, "esp", "gen"), "-o", so] + srcs + ["-lm"],
                       check=True)
    lib = ctypes.CDLL(so)
    u32, i = ctypes.c_uint32, ctypes.c_int
    lib.ui_usb.argtypes = [i, u32]
    lib.ui_rx.argtypes = [ctypes.POINTER(ctypes.c_uint8), i, u32]
    lib.ui_turn.argtypes = [i, i, u32]
    lib.ui_push.argtypes = [i, i, u32]
    lib.ui_shift.argtypes = [i, u32]
    lib.ui_tick.argtypes = [u32]
    lib.ui_screen.argtypes = [ctypes.c_uint8 * 1024, u32]
    lib.ui_leds.argtypes = [ctypes.c_uint8 * 768, u32]
    lib.ui_haptic.argtypes = [u32]
    lib.ui_haptic.restype = i
    lib.tr_array.argtypes = [ctypes.c_void_p, u32, ctypes.POINTER(u32)]
    lib.tr_array.restype = i
    lib.rvw_params.argtypes = [ctypes.c_int32] * 7 + [i]
    lib.pcgen_new.restype = ctypes.c_void_p
    lib.pcgen_init.argtypes = [ctypes.c_void_p, i, i, ctypes.c_float, u32]
    lib.pcgen_character.argtypes = [ctypes.c_void_p, ctypes.c_float]
    lib.pcgen_step.argtypes = [ctypes.c_void_p]
    lib.pcgen_step.restype = ctypes.c_float
    lib.rvw_blocks.argtypes = [i, ctypes.POINTER(u32)]
    return lib


# ---- the E16 pages and the parameters' facts, from the firmware's tables ----

def expand_macros(src):
    """the header's one-parameter E_* macros (E_LFO_PAGE(n), E_ROUTE(n)) expanded in its tables"""
    return tl.expand_macros(src, r"E_\w+")


def e16_layouts():
    """({E_*: 64 controls}, [(name, r, g, b, voice, E_*)]): the pages, also the Twister's banks"""
    src = tl.read("fw/e16_layout.h")
    lays = tl.layouts(src)
    m = re.search(r"g_e16_inst\[\]\s*=\s*\{(.*?)\};", expand_macros(src), re.S)
    insts = [(n, int(r), int(g), int(b), int(v), "E_" + l) for n, r, g, b, v, l in
             re.findall(r'\{"([^"]+)",\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*E_(\w+)\}', m.group(1))]
    return lays, insts


def synth_table():
    """ID -> (name, kind, lo, hi, default, mod)"""
    out = {}
    for m in re.finditer(r"SY\(\s*(\w+)\s*,\s*(\w+)\s*,\s*(SK_\w+)\s*,\s*([-\d.e]+)\s*,\s*([-\d.e]+)\s*,\s*([-\d.e]+)\s*,\s*(\d)",
                         tl.read("include/synth_params.h")):
        out[m.group(1)] = (m.group(2), m.group(3), float(m.group(4)), float(m.group(5)), float(m.group(6)),
                           int(m.group(7)))
    return out


NOTES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]
SHAPES = ["sine", "tri", "saw dn", "saw up", "square", "S&H"]
GENS = ["markov", "walk", "chaos", "net", "1/f", "sieve"]  # shapes 6..11: esp/gen/gen.h GEN_*
LFO_MODES = ["per note", "one cycle", "free"]


def gen_modes(g):
    """generator g's modes by name (esp/gen/gen.h; fw/synth_ctl.c sy_lfo_mode_states counts them)"""
    return [[f"{n} states" for n in range(2, 17)], ["1st order", "2nd order"], ["logistic", "sine", "tent"],
            ["4 neurons", "8 neurons", "16 neurons"], [f"{n} octaves" for n in range(4, 13)],
            ["sm primes", "metric", "odd", "lg primes", "fibonacci"]][g]


def shape_gen(x):
    """the generator an LFO's shape (natural) plays, or None (a classic shape, fw/synth_ctl.c gen_config)"""
    return min(5, int(x + 0.5) - 6) if x >= 5.5 else None


def shape_mark(x, n):
    """the shape an LFO's shape value names first (value_text's @shape: a crossfade "A>B" is A until
    0.95 of the way; from 5.5 on the generator), as the menu's mark (fw/e16.c send_list)"""
    k = int(x + 0.5) if x >= 5.5 else min(5, int(max(0.0, x) + 0.05))
    return max(0, min(n - 1, k))


def lists():
    """the firmware's names for @warp @src @dst @scale @tuning @note, and the scales' steps"""
    w = re.search(r'static const char\* n\[\] = \{(.*?)\};', tl.read("model/synth_warp.h"), re.S).group(1)
    sh = tl.read("include/synth_params.h")
    src = re.findall(r"S\(\w+, (\w+)\)", re.search(r"#define SYNTH_SOURCES\(S\)(.*?)\n#define", sh, re.S).group(1))
    dst = ["none"] + re.findall(r"\d+ (\w+)", re.search(r"mod destinations.*?order:(.*?)\*/", sh, re.S).group(1))
    sc = tl.read("fw/scales.c")
    body = lambda var: re.search(var + r"\[\]\s*=\s*\{(.*?)\n\};", sc, re.S).group(1)
    tab = lambda var: re.findall(r'^\s*\{"([^"]+)"', body(var), re.M)
    steps = {n: [int(x) for x in st.split(",")] for n, edo, st in
             re.findall(r'\{"([^"]+)",\s*(\d+),\s*\d+,\s*\{([^}]*)\}', body("g_scales")) if edo == "12"}
    sr = tl.read("include/sysroute_list.h")
    syssrc = re.findall(r"S\((\w+)\)", re.search(r"#define SR_SOURCES\(S\)(.*)", sr).group(1))
    sysdst = ["none"] + re.findall(r'SRD\(\w, \d+, \w+, "([^"]+)"\)', sr)
    return {"warp": re.findall(r'"([^"]*)"', w), "src": src, "dst": dst, "scale": tab("g_scales"),
            "tuning": tab("g_tunings"), "note": NOTES, "scale_steps": steps, "syssrc": syssrc, "sysdst": sysdst}


def param_info():
    """include/param_info.txt: [(kind, name regex, format, pulse, sim range, detents, description)]"""
    out = []
    for line in tl.read("include/param_info.txt").splitlines():
        m = re.match(r"^([SVRC])\s+(\S+)\s+(\{[^}]*\}~?|\w+\([^)]*\)~?|\S+)\s*(\[[^\]]*\])?\s*(<[^>]*>)?\s*(.*)$", line)
        if not m:
            continue
        k, name, f, rng, det, desc = m.groups()
        pulse = f.endswith("~")
        f = f.rstrip("~")
        rx = "^" + re.escape(name).replace("\\?", "[ab]").replace("\\#", r"(\d)") + "$"
        sim = None
        if rng and rng.strip("[] "):
            parts = rng.strip("[]").split()
            nums = [float(x) for x in parts if x not in ("..", "lin", "exp", "cube")]
            sim = (nums, parts[-1] if parts[-1] in ("lin", "exp", "cube") else "lin")
        if det:
            d = det.strip("<>").split()
            det = d[0] if d and d[0] in ("tempo", "none", "pow2") else [float(x) for x in d]
        out.append((k, re.compile(rx), f, pulse, sim, det, desc))
    return out


GEN_PARTS = ("Rate", "Sync", "Mode", "Phase", "Bounce")  # an LFO's controls whose words change on a generator


def gen_descs():
    """include/param_info.txt's G lines: {(an LFO control's part, generator or None for all): its
    description while the LFO's shape is a generator}"""
    out = {}
    for line in tl.read("include/param_info.txt").splitlines():
        m = re.match(r"^G\s+lfo#(\w+)\s+(\S+)\s+(.*)$", line)
        if m:
            assert m.group(1) in GEN_PARTS, line
            out[(m.group(1), None if m.group(2) == "*" else GENS.index(m.group(2)))] = m.group(3)
    return out


def gen_desc(gd, part, g):
    """an LFO control's description on generator g (gen_descs): its own, else all generators', else None"""
    return gd.get((part, g)) or gd.get((part, None))


# ---- names on the E16 ----

FP_KINDS = {P.CTRL: P.CTRL, P.VALUE: P.VALUE, P.PULSE: P.PULSE, P.BAND: P.BAND, P.DESC: P.DESC}  # fingerprinted

def short(name, n=6):
    """a label of up to n characters: the name, else its words with the inner vowels left out, cut evenly"""
    if len(name) <= n:
        return name
    words = re.findall(r"[A-Z]?[a-z]+|[A-Z]+(?![a-z])|\d+|\S", name)
    words = [w for w in words if w.strip()]
    sq = [w[0] + re.sub(r"[aeiou]", "", w[1:]) if w.isalpha() and len(w) > 2 else w for w in words]
    s = "".join(sq)
    if len(s) <= n:
        return s
    sq = list(sq)
    while sum(map(len, sq)) > n:  # cut the longest word until it fits, digits stay
        k = max((j for j in range(len(sq)) if not sq[j].isdigit()), key=lambda j: len(sq[j]), default=0)
        if len(sq[k]) <= 1:
            break
        sq[k] = sq[k][:-1]
    return "".join(sq)[:n]


def grid_label(name):
    """the grid's label: the prefix the page already says (harm, lfo1, mod1, oscillator a / b) left out"""
    n = re.sub(r"^(harm|lfo\d|mod\d|[ab])(?=[A-Z])", "", name)
    return short(n[:1].lower() + n[1:])


def route_src_short(name):
    """a route's source in a ROUTES lane's block (4 characters): macro1 -> mac1"""
    return {"none": "", "modwheel": "whl", "aftertouch": "aft"}.get(name, re.sub(r"^macro", "mac", name))[:4]


SYS_TARGET = {"drums": "dr", "mel1": "m1", "mel2": "m2", "reverb": "rv", "cut": "ct"}


def route_dst_short(name):
    """a route's destination in a ROUTES lane (8 characters): a system one its target's two letters
    and the control's grid label (drums randomPitch -> drRndPtc), a long synth one its oscillator's
    letter and its grid label (aWarp2Amt -> aWr2Amt)"""
    if name == "none":
        return ""
    if " " in name:
        t, p = name.split(" ", 1)
        g = grid_label(p)
        return (SYS_TARGET.get(t, t[:2]) + g[:1].upper() + g[1:])[:8]
    if len(name) <= 8:
        return name
    g = grid_label(name)
    return (name[0] + g[:1].upper() + g[1:] if re.match(r"^[ab][A-Z]", name) else g)[:8]


def display_name(name):
    """the name in words, without the category the page already says (harm, oscillator a / b):
    harmTrig -> trig, lfo2Rate -> lfo2 rate, aWarpAmt -> warp amt"""
    if " " in name:
        return name[:20]
    n = re.sub(r"^(harm|[ab])(?=[A-Z])", "", name)
    words = re.findall(r"[A-Z]?[a-z]+\d*|[A-Z]+\d*(?![a-z])|\d+", n) or [n]
    return " ".join(w if len(w) == 1 else w.lower() for w in words)[:20]


# ---- values as the one rule says (include/param_info.txt) ----

# the stand-in's starting values where the range's low end would be odd (the board has its own)
def reverb_defaults():
    """RK name -> the board's default knob (0..127, fw/reverb.c k_default)"""
    body = re.search(r"k_default\[RK_NUM\]\s*=\s*\{(.*?)\};", tl.read("fw/reverb.c"), re.S).group(1)
    return {k: int(v) for k, v in re.findall(r"\[RK_(\w+)\]\s*=\s*(\d+)", body)}


REVERB_DEFAULTS = reverb_defaults()
STANDIN_DEFAULTS = {"gate": 1.0, "overlap": 4.0, "grainDur": 0.08, "prob": 1.0, "interval": 0.125,
                    "size": 0.02, "decay": 2.4, "damp": 0.3, "diffusion": 0.6, "return": 1.0, "glide": 0.3,
                    "spread": 1.0}
TEMPO_NOTES = (1 / 64, 1 / 48, 1 / 32, 1 / 24, 1 / 16, 1 / 12, 1 / 8, 1 / 4)  # "tempo" detents, of a bar
STEP = 65536 / P.COARSE_STEPS  # a plain step of a continuous control, Q16
FINE = STEP / 10                # push + turn
HOLD = 3                        # plain steps that a detent holds


def decimals(res, cap=3):
    """the digits that show a change of res"""
    if res <= 0 or res >= 1:
        return 0
    return max(0, min(cap, math.ceil(-math.log10(res) - 1e-9)))


def signed(v, d):
    return f"{v:+.{d}f}" if round(v, d) != 0 else f"{0:.{d}f}"


def value_text(f, x, res, L, neg=True):
    """a natural value x as format f says, with the digits a step of res shows (none at 0);
    neg: the value can be negative (a sign shows), else it reads without one"""
    if x == 0:
        res = 1
    m = re.match(r"^n\((.*)\)$", f)
    if m:  # a count with named values: n(127:no limit)
        names = dict(kv.split(":", 1) for kv in m.group(1).split(","))
        return names.get(str(int(round(x))), str(int(round(x))))
    if f.startswith("{"):
        ch = f.strip("{}").split(",")
        return ch[max(0, min(len(ch) - 1, int(round(x))))]
    if f.startswith("@"):
        if f == "@shape":
            if shape_gen(x) is not None:
                return GENS[shape_gen(x)]
            k = max(0.0, min(5.0, x))
            lo = int(k)
            if k - lo < 0.05 or lo == 5:
                return SHAPES[lo]
            return f"{SHAPES[lo]}>{SHAPES[lo + 1]}" if k - lo < 0.95 else SHAPES[lo + 1]
        names = L[f[1:]]
        return names[max(0, min(len(names) - 1, int(round(x))))]
    if f == "on/off":
        return "on" if x >= 0.5 else "off"
    if f == "%":
        return f"{x * 100:.{decimals(res * 100, 2)}f}%"
    if f == "+-%":
        return signed(x * 100, decimals(res * 100, 2)) + "%"
    if f == "n":
        return signed(x, 0) if neg else str(int(round(x)))
    if f == "beats":
        return f"{int(round(x))} beat" + ("s" if round(x) != 1 else "")
    if f == "Hz":
        return f"{x:.{decimals(res)}f} Hz"
    if f == "s":
        if x < 1:
            return f"{x * 1000:.{decimals(res * 1000, 2)}f} ms"
        return f"{x:.{decimals(res, 3)}f} s"
    if f in ("st", "ct", "oct"):
        d = decimals(res, 2)
        return (signed(x, d) if neg else f"{x:.{d}f}") + " " + f
    if f == "x":
        return f"{x:.{max(2, decimals(res))}f}x"
    if f == "dB":
        if x <= -39.95:
            return "-inf dB"
        return signed(x, decimals(res, 2)) + " dB"  # a gain: above and below 0 dB
    if f == "q":
        return f"Q {x:.{max(2, decimals(res))}f}"
    if f == "bars":
        return f"{x:.{decimals(res, 3)}f} bar" + ("s" if x >= 1.0005 else "")
    return f"{x:.{decimals(res)}f}"


def frac_name(v, unit=""):
    """a power of two (or a third of one) as a fraction: 0.125 -> 1/8"""
    for den in (1, 2, 3, 4, 6, 8, 12, 16, 24, 32, 48, 64):
        num = v * den
        if abs(num - round(num)) < 2e-3 * max(1.0, num) and round(num) >= 1:  # 16-bit values: near enough
            n = int(round(num))
            if den == 1:
                return f"{n}{unit}"
            t = "t" if den % 3 == 0 else ""
            return f"{n}/{den // 3 * 2 if t else den}{t}{unit}"
    return f"{v:g}{unit}"


# ---- the card (a copy on the PC), or made-up samples and tables ----

def read_wav(path, max_s=60.0):
    """a WAV file as mono int16 and its rate: PCM 8/16/24/32, float 32/64, up to max_s seconds"""
    import numpy as np
    with open(path, "rb") as f:
        if f.read(4) != b"RIFF":
            return None
        f.read(4)
        if f.read(4) != b"WAVE":
            return None
        fmt = None
        while True:
            h = f.read(8)
            if len(h) < 8:
                return None
            cid, size = h[:4], struct.unpack("<I", h[4:])[0]
            if cid == b"fmt ":
                d = f.read(size)
                tag, ch, rate, _, _, bits = struct.unpack("<HHIIHH", d[:16])
                if tag == 0xFFFE and len(d) >= 26:
                    tag = struct.unpack("<H", d[24:26])[0]
                fmt = (tag, ch, rate, bits)
                if size & 1:
                    f.read(1)
            elif cid == b"data" and fmt:
                tag, ch, rate, bits = fmt
                bpf = ch * bits // 8
                n = min(size // bpf, int(max_s * rate))
                raw = f.read(n * bpf)
                break
            else:
                f.seek(size + (size & 1), 1)
    n = len(raw) // bpf
    raw = raw[:n * bpf]
    if tag == 3:
        x = np.frombuffer(raw, dtype="<f4" if bits == 32 else "<f8").astype(np.float32)
    elif bits == 8:
        x = (np.frombuffer(raw, dtype=np.uint8).astype(np.float32) - 128) / 128
    elif bits == 16:
        if ch == 1:  # as it is: what the board and host/prepare_sd.cpp read
            return np.frombuffer(raw, dtype="<i2").copy(), rate
        x = np.frombuffer(raw, dtype="<i2").astype(np.float32) / 32768
    elif bits == 24:
        b = np.frombuffer(raw, dtype=np.uint8).reshape(-1, 3).astype(np.int32)
        v = b[:, 0] | (b[:, 1] << 8) | (b[:, 2] << 16)
        x = (np.where(v >= 1 << 23, v - (1 << 24), v)).astype(np.float32) / (1 << 23)
    elif bits == 32:
        x = np.frombuffer(raw, dtype="<i4").astype(np.float32) / 2 ** 31
    else:
        return None
    x = x.reshape(-1, ch).mean(axis=1)
    return (np.clip(x, -1, 1) * 32767).astype(np.int16), rate


def made_up_loop(seed, rate=44100):
    """a stand-in loop: 2 s, hits on eighths with their own levels and noise"""
    import numpy as np
    rng = np.random.default_rng(seed)
    n = rate * 2
    x = np.zeros(n, np.float32)
    t = np.arange(n) / rate
    for k in range(16):
        if seed and rng.random() < 0.3:
            continue
        s = int(k * n / 16)
        e = min(n, s + rate // 3)
        tt = t[: e - s]
        level = 1.0 if k % 4 == 0 else 0.6 if k % 2 == 0 else 0.35
        body = np.sin(2 * np.pi * (55 + 90 * np.exp(-tt * 30)) * tt) * np.exp(-tt * (9 if k % 4 == 0 else 16))
        noise = rng.standard_normal(e - s) * np.exp(-tt * 40) * 0.5
        x[s:e] += level * (body + (noise if k % 4 else 0.2 * noise))
    x /= max(1e-6, float(np.abs(x).max()))
    return (x * 30000).astype(np.int16), rate


class Card:
    """samples and tables from a copy of the card (read only), or made up. In the background mode
    (the live simulator) samples load in a thread of their own: a big file doesn't stall the page"""

    def __init__(self, path, lib, background=False):
        self.path, self.lib, self.background = path, lib, background
        self.files, self.tables, self.cache, self.tcache = {}, [], {}, {}
        self.lock, self.want, self.wake = threading.Lock(), [], threading.Event()
        self.detector = "flux"  # whose transients: host/onset_lab.py's DETECTORS (flux: the card's)
        if background:
            threading.Thread(target=self.worker, daemon=True).start()
        if path:
            for folder in ("drums", "melody"):
                d = os.path.join(path, folder)
                self.files[folder] = sorted(f for f in os.listdir(d) if f.lower().endswith(".wav")) if os.path.isdir(d) else []
            d = os.path.join(path, "wavetables")
            if os.path.isdir(d):
                # at its number, as the board's catalogue (fw/synth.c scan_tables): bank * 128 + table,
                # None a gap in the numbers
                tabs = {}
                for f in sorted(os.listdir(d)):
                    m = re.match(r"(\d+)_?.*\.wtl$", f, re.I)
                    if m and int(m.group(1)) < 2048:
                        tabs.setdefault(int(m.group(1)), f)
                self.tables = [tabs.get(i) for i in range(max(tabs) + 1)] if tabs else []

    def count(self, folder):
        return len(self.files.get(folder, []))

    def sample_name(self, folder, idx):
        fs = self.files.get(folder, [])
        return fs[idx] if 0 <= idx < len(fs) else None

    def sample(self, folder, idx):
        """(name, int16 mono, rate, peaks 0..63 x128, transients 0..16383); in the background mode
        None until it's loaded (it's asked for meanwhile, the newest first)"""
        key = (folder, idx, self.detector)
        with self.lock:
            if key in self.cache:
                return self.cache[key]
            if self.background:
                if key in self.want:
                    self.want.remove(key)
                self.want = (self.want + [key])[-4:]
                self.wake.set()
                return None
        got = self.load(folder, idx, self.detector)
        with self.lock:
            self.cache[key] = got
        return got

    def worker(self):
        while True:
            self.wake.wait()
            with self.lock:
                if not self.want:
                    self.wake.clear()
                    continue
                key = self.want.pop()
            try:
                got = self.load(*key)
            except Exception:
                traceback.print_exc()
                got = self.load(key[0], -1 - key[1], "board")  # a made-up one in its place
            with self.lock:
                self.cache[key] = got

    def load(self, folder, idx, detector="board"):
        import numpy as np
        name = self.sample_name(folder, idx)
        got = read_wav(os.path.join(self.path, folder, name)) if name else None
        if not got or len(got[0]) < 1024:
            name = f"{folder} (made up {abs(idx)})"
            got = made_up_loop(abs(idx) + (0 if folder == "drums" else 100))
        x, rate = got
        n = len(x)
        # each column's RMS level (its peak would make a loud, compressed loop one flat block):
        # the shape of the hits shows
        cols = np.array_split(x.astype(np.float32), 128)
        pk = np.array([np.sqrt(np.mean(c * c)) if len(c) else 0 for c in cols], np.float32)
        pk = (pk / max(1e-9, float(pk.max())) * 63).astype(int).tolist()
        import onset_lab  # the board's detector (fw/transients.c) or a candidate
        tr = [min(16383, int(p * 16384 // n)) for p in onset_lab.detect(detector, x, rate, self.lib)]
        return name, x, rate, pk, tr

    def table(self, idx):
        """(name, frames as 1024-sample arrays): the table's first mip level; made up without one"""
        import numpy as np
        if idx in self.tcache:
            return self.tcache[idx]
        out = None
        if 0 <= idx < len(self.tables) and self.tables[idx]:
            with open(os.path.join(self.path, "wavetables", self.tables[idx]), "rb") as f:
                h = f.read(48)
                if len(h) == 48 and h[:4] == b"SYWT":
                    frames = struct.unpack("<I", h[8:12])[0]
                    lvl1 = np.frombuffer(f.read(frames * 1024 * 2), dtype="<i2").reshape(frames, 1024)
                    out = (h[16:48].split(b"\0")[0].decode("ascii", "replace"), lvl1)
        if out is None:
            ph = np.arange(1024) / 1024
            fr = [(1 - m) * (1 - 2 * ph) + m * np.where(ph < 0.5, 1.0, -1.0) for m in np.linspace(0, 1, 32)]
            out = (f"made up {idx}", (np.array(fr) * 30000).astype(np.int16))
        self.tcache[idx] = out
        return out


def esp_reads(cc, v):
    """the cutter's reading of CC cc at value v (esp/cutter/cutter.c, EV_CC): a state or a number"""
    if cc == 25:
        return max(1, v)              # phrase bars
    if cc == 26:
        return 1 + v * 7 // 127 - 1   # phrases per section 1..8, as the state 0..7
    if cc == 27:
        return v                      # silences per phrase, 127 no limit
    if cc in (28, 46, 62):
        return int(v >= 64)           # samples: the drum page's, or may switch; the pages' switches
    if cc == 30:
        return v * 7 // 128           # the preset
    if cc == 31:
        return (v * 6 + 63) // 127    # complexity: lrintf(v * 6 / 127)
    if cc == 32:
        return v * 9 // 128           # the principles
    if cc == 33:
        return v * 15 // 128          # the cycle: free, next prime, the primes 5 .. 47
    if cc in (48, 49):
        return v * 15 // 127          # haunt distance, memory: 1 + v * 15 / 127 phrases, as the state
    return v                          # 16..24, 29, 34, 47, 50 .. 58: v / 127 (50: (v - 64) / 63)


# ---- one control as the stand-in keeps it ----

class Control:
    """a parameter: its value in Q16 (q, 0..65536) or its state (st) when it has a few, its
    natural value by the firmware's curve, its text by the rule, detents, its list"""

    @property
    def count(self):
        """stepped: the states (0 continuous); an LFO's mode: its shape's (fw/twister.c states); a
        list no further than there is something to pick (fw/ctl.c ctl_steps)"""
        items = self.lfo_modes()
        if items:
            return len(items)
        k = self.lib_count() if self._count else 0
        return k if 0 < k < self._count else self._count

    def lib_count(self):
        """as fw/ctl.c ctl_steps: the card's wavetable banks and a bank's tables, a voice's samples
        (the folder's here); 0 none known"""
        X = self.X
        card = getattr(X, "card", None)
        if self.kind == "S" and self.id in ("A_BANK", "B_BANK", "A_TABLE", "B_TABLE") and card and card.tables:
            n = len(card.tables)
            nb = (n + 127) // 128
            if self.id.endswith("BANK"):
                return nb
            bc = X.board.ctl_of("S", self.id[0] + "_BANK") if getattr(X, "board", None) else None
            b = max(0, min(nb - 1, bc.st if bc else 0))
            return min(128, n - b * 128)
        if self.kind == "V" and self.id == "BUFNUM" and card and card.path:
            return card.count("drums" if self.voice == 0 else "melody")
        return 0

    @count.setter
    def count(self, n):
        self._count = n

    def desc_now(self):
        """its description now: an LFO's rate, sync, mode, phase and bounce say what they do while
        its shape is a generator (include/param_info.txt's G lines; fw/e16.c desc_of)"""
        m = re.match(r"lfo(\d)(" + "|".join(GEN_PARTS) + r")$", self.sname or "")
        if m and self.kind == "S" and getattr(self.X, "board", None):
            g = shape_gen(self.X.board.ctl_of("S", f"LFO{m.group(1)}SHAPE").natural())
            d = gen_desc(self.X.gdesc, m.group(2), g) if g is not None else None
            if d:
                return d.replace("#", m.group(1))
        return self.desc

    def lfo_modes(self):
        """an LFO's mode: the names of its shape's modes now, else None"""
        if self.fmt != "@lfomode" or not getattr(self.X, "board", None):
            return None
        sh = self.X.board.ctl_of("S", "LFO" + self.sname[3] + "SHAPE")
        g = shape_gen(sh.natural()) if sh else None
        return LFO_MODES if g is None else gen_modes(g)

    def __init__(self, c, voice, X):
        self.c, self.X = c, X
        self._count, self.fmt = 0, ""
        lab = tl.label(c, voice, X.sp4, X.mt, X.rk)
        self.on = lab is not None
        self.name = lab[0] if lab else ""
        self.key = self.kind = self.sname = self.src = None
        self.view = P.NO_VIEW
        if not self.on:
            return
        k = c[0]
        self.kind = "V" if k in ("V", "VS") else k
        self.id = c[1]
        self.voice = (c[2] if k == "VS" else voice) if self.kind == "V" else None
        self.key = (self.kind, self.id, self.voice)
        look = X.syn[self.id][0] if k == "S" else X.mt.get(self.id, str(self.id).lower()) if self.kind == "V" else \
            X.rk.get(self.id, str(self.id).lower()) if k == "R" else str(self.id)
        self.sname = look
        self.fmt, self.pulse, self.sim, self.det, self.desc = "%", False, None, None, ""
        self.desc_raw = ""  # a family's (env#, mod#) with the # (fw/e16_info.h: the board fills it in)
        for ik, rx, f, pulse, sim, det, desc in X.info:
            if ik == self.kind and (m := rx.match(look)):
                self.desc_raw = desc
                if m.groups():  # its number in the description
                    desc = desc.replace("#", m.group(1))
                self.fmt, self.pulse, self.sim, self.det, self.desc = f, pulse, sim, det, desc
                break
        self.skind = None
        self.bipolar, self.count, self.mod = False, 0, 0
        if k == "S":
            name, skind, lo, hi, dflt, mod = X.syn[self.id]
            self.skind, self.lo, self.hi, self.mod = skind, lo, hi, mod
            if skind == "SK_INT":
                self.count = int(hi - lo) + 1
            self.bipolar = skind != "SK_INT" and lo < 0 < hi
        else:
            if self.fmt.startswith("{"):
                self.count = len(self.fmt.strip("{}").split(","))
            elif self.fmt == "on/off":
                self.count = 2
            elif self.sim and (self.fmt in ("n", "bars", "beats") or self.fmt.startswith("n(")) and self.sim[1] == "lin":
                self.count = int(self.sim[0][-1] - self.sim[0][0]) + 1
            self.bipolar = bool(self.sim and len(self.sim[0]) == 3 and self.sim[0][0] < 0)
        if self.fmt.startswith("@") and self.fmt[1:] in X.L and self.count:
            self.count = min(self.count, len(X.L[self.fmt[1:]]))
        m = re.match(r"^(lfo|env|macro)(\d)", look) if k == "S" else None
        self.src = m.group(1) + m.group(2) if m else None
        self.q, self.st, self.res = 0, 0, STEP
        self.at_detent, self.push_back = None, 0
        self.turned_q, self.route_fresh = None, False  # fw/e16.c's g_enc (have, rd) and g_route_fresh
        self.set_default()

    # the curve
    def natural(self):
        k = self.q / 65536
        if self.count:
            if self.skind:
                return self.lo + self.st
            if self.sim:
                return self.sim[0][0] + self.st
            return self.st
        return self.nat_at(k)

    def nat_at(self, k):
        k = min(max(k, 0.0), 1.0)
        if self.skind:
            lo, hi = self.lo, self.hi
            if self.skind == "SK_EXP" and lo > 0:
                return lo * (hi / lo) ** k
            if self.skind == "SK_CUBE":
                return lo + (hi - lo) * k ** 3
            return lo + k * (hi - lo)
        if not self.sim:
            return k
        nums, curve = self.sim
        if len(nums) == 3:
            lo, mid, hi = nums
            m = self.tri_mid()
            return lo + (mid - lo) * k / m if k < m else mid + (hi - mid) * (k - m) / (1 - m)
        lo, hi = nums
        if curve == "exp" and lo > 0:
            return lo * (hi / lo) ** k
        if curve == "cube":
            return lo + (hi - lo) * k ** 3
        return lo + k * (hi - lo)

    def tri_mid(self):
        """where a lo .. mid .. hi range has its middle: half way, a cutter CC's at 64 (the ESP's
        centre: the forecast's "nothing"; fw/e16.c CUT_Q64)"""
        return (64 * 65536 + 63) // 127 / 65536 if self.kind == "C" else 0.5

    def k_of(self, x):
        """the knob position (0..1) of a natural value"""
        if self.skind:
            lo, hi, kind = self.lo, self.hi, self.skind
        elif self.sim:
            nums, kind = self.sim
            if len(nums) == 3:
                lo, mid, hi = nums
                m = self.tri_mid()
                return m * (x - lo) / (mid - lo) if x < mid else m + (1 - m) * (x - mid) / (hi - mid)
            lo, hi = nums
            kind = {"exp": "SK_EXP", "cube": "SK_CUBE"}.get(kind, "SK_LIN")
        else:
            return min(max(x, 0.0), 1.0)
        if kind == "SK_EXP" and lo > 0 and x > 0:
            return math.log(x / lo) / math.log(hi / lo)
        r = (x - lo) / (hi - lo) if hi != lo else 0.0
        if kind == "SK_CUBE":
            return max(r, 0.0) ** (1 / 3)
        return min(max(r, 0.0), 1.0)

    def set_default(self):
        if self.kind == "S":
            d = self.X.syn[self.id][4]
            if self.count:
                self.st = int(round(d - self.lo))
            else:
                self.q = int(round(self.k_of(d) * 65536))
        elif self.kind == "R" and self.id in REVERB_DEFAULTS:  # the board's (fw/reverb.c k_default, 7 bits)
            self.q = (REVERB_DEFAULTS[self.id] * 65536 + 63) // 127
            if self.count:
                self.st = (self.q * (self.count - 1) + 32768) >> 16
        elif self.kind in ("V", "R") and self.sname in STANDIN_DEFAULTS:
            self.q = int(round(self.k_of(STANDIN_DEFAULTS[self.sname]) * 65536))
        elif self.kind == "C" and self.id in (25, 26, 49, 46, 62):  # the ESP's cutter: 4 bars, 4
            self.st = {25: 3, 26: 3, 49: 7, 46: 1, 62: 1}[self.id]   # phrases; memory 8 phrases (CC 64)
            # and the rhythm and time pages on (fw/esplink.c esplink_cutter_default)
        elif self.count:
            self.st = 0
        elif self.kind == "C" and (self.id == 34 or self.id >= 47 and self.id != 50):  # the rhythm and
            self.q = 0                                    # time pages at rest, as the ESP's
        elif self.kind == "C":
            self.q = (64 * 65536 + 63) // 127  # the centre as the board reads CC 64 (fw/e16.c reading)
        elif self.sim and len(self.sim[0]) == 3:
            self.q = int(round(self.k_of(self.sim[0][1]) * 65536))
        else:
            self.q = 0
        if self.count:
            self.st = max(0, min(self.count - 1, self.st))
            self.q = round(self.st * 65536 / max(1, self.count - 1))
        self.res, self.at_detent = STEP, None
        if self.q in self.detents():
            self.at_detent = self.q
        self.turned_q, self.route_fresh = None, False  # the next turn fresh, as after a double tap

    # what it reads
    def items(self):
        """the list's names, or None"""
        X = self.X
        if self.lfo_modes():
            return self.lfo_modes()
        if self.fmt == "@shape":  # the shapes, then the generators (continuous: the menu marks the nearest)
            return SHAPES + GENS
        if self.fmt.startswith("@") and self.fmt[1:] in X.L and self.fmt != "@shape":
            return X.L[self.fmt[1:]][: self.count]
        if self.fmt.startswith("{") and self.count >= 2:  # every choice by name (on/off is a switch)
            return self.fmt.strip("{}").split(",")
        if self.kind == "V" and self.id == "BUFNUM":  # by name; without one (no card) its number, as the board's
            folder = "drums" if self.voice == 0 else "melody"
            bank = X.board.ctl_of("V", "BANK", self.voice).st if X.board else 0
            name = lambda j: X.card.sample_name(folder, bank * 128 + j) if X.card.path else None
            return [os.path.splitext(name(j))[0] if name(j) else str(j) for j in range(self.count)]
        if self.kind == "S" and self.id in ("A_TABLE", "B_TABLE") and not X.card.tables:
            return [str(j) for j in range(self.count)]
        if self.kind == "S" and self.id in ("A_TABLE", "B_TABLE") and X.card.tables:
            bank = X.board.ctl_of("S", self.id[0] + "_BANK").st if X.board else 0
            out = []
            for j in range(self.count):
                i = bank * 128 + j
                t = X.card.tables[i] if i < len(X.card.tables) else None
                out.append(re.sub(r"^\d+_?|\.wtl$", "", t, flags=re.I) if t else str(j))  # a gap: its number
            return out
        return None

    def groups(self):
        """where push + turn jumps in the list"""
        if self.fmt == "@dst":
            names = self.items()
            return [i for i, n in enumerate(names) if n in ("volume", "aLevel", "bLevel", "subLevel", "cutoff")] or [0]
        if self.fmt == "@src":
            names = self.items()
            return [i for i, n in enumerate(names) if n in ("none", "env1", "lfo1", "vel", "macro1", "modwheel")] or [0]
        if self.fmt == "@syssrc":
            names = self.items()
            return [i for i, n in enumerate(names) if n in ("none", "lfo1", "macro1")] or [0]
        if self.fmt == "@sysdst":  # each voice, the reverb, the cutter
            names = self.items()
            return [i for i, n in enumerate(names) if n == "none" or n.endswith(" rate") or n in
                    ("reverb size", "cut energy")] or [0]
        if self.count <= 16:  # a short list without groups: one by one, pushed or not (fw/e16.c group_next)
            return list(range(self.count))
        return list(range(0, self.count, 8))

    def detents(self):
        """the detents as Q16 positions (continuous controls)"""
        return sorted({q for q in (int(round(self.k_of(x) * 65536)) for x in self.detent_points())
                       if 0 < q < 65536})  # none at the ends, as the board's (fw/ctl.c ctl_detents): they stop anyway

    def detent_points(self):
        """the detents in natural units within the range (continuous controls; also the board's,
        host/param_rules_gen.py)"""
        if self.count:
            return []
        f, spec = self.fmt, self.det
        if spec == "none":
            return []
        pts = []
        if spec == "tempo":
            beat = 60.0 / self.X.bpm
            pts = [4 * beat * d for d in TEMPO_NOTES]
        elif spec == "pow2" or (spec is None and f == "bars"):
            pts = [2.0 ** e for e in range(-6, 6)]
        elif isinstance(spec, list):
            pts = spec
        elif f in ("+-%", "ct"):
            pts = [0.0]
        elif f == "st":
            pts = [0.0, -12.0, 12.0, -24.0, 24.0]
        elif f == "oct":
            pts = [float(o) for o in range(-8, 9)]
        elif f == "x":
            pts = [1.0]
        elif f == "dB":
            pts = [1.0] if self.kind == "S" else [0.0]  # the synth's volume is a gain
        lo, hi = sorted((self.nat_at(0), self.nat_at(1)))
        return sorted({x for x in pts if lo - 1e-9 <= x <= hi + 1e-9})

    def detent_name(self):
        """the name of the detent it sits on (within 16, as the board's), when the detent has one
        (tempo, bars)"""
        if self.on_detent() is None:
            return None
        x = self.natural()
        if self.det == "tempo":
            whole = 4 * 60.0 / self.X.bpm
            return frac_name(x / whole)
        if self.fmt == "bars":
            return frac_name(x, " bar" if x < 1.5 else " bars")
        return None

    def can_neg(self):
        """the natural range reaches below 0 (its values read with a sign)"""
        if self.skind:
            return self.lo < 0
        return bool(self.sim and self.sim[0][0] < 0)

    def text(self):
        if self.lfo_modes():  # a classic shape reads 3.. as free (fw/synth_ctl.c classic_mode)
            items = self.lfo_modes()
            return items[max(0, min(len(items) - 1, self.st))][:P.TEXT_MAX]
        if self.count:
            items = self.items() if self.fmt == "n" else None  # a sample, a table: by name
            if items and self.st < len(items):
                return items[self.st][:P.TEXT_MAX]
            return value_text(self.fmt, self.natural(), 1, self.X.L, self.can_neg())
        p = self.on_detent()  # on a detent: its value exactly (as fw/e16.c's)
        q = self.q if p is None else p
        x = self.nat_at(q / 65536)
        name = self.detent_name()
        if name:
            if self.det == "tempo":
                return f"{name} {x * 1000:.0f}ms"
            return name
        # turning: the digits one plain step shows; fine: the value as precisely as the board
        # holds it (one 16-bit step); a cutter CC: one CC, all the ESP gets. The step up, or at
        # the top the step down (whole 16-bit steps, as the board's)
        r = 65536 // 127 if self.kind == "C" else int(STEP + 0.5) if self.res == STEP else 1
        res = abs(self.nat_at((q + r) / 65536) - x) if q + r <= 65536 else 0
        res = res or abs(x - self.nat_at(max(0, q - r) / 65536))
        if self.fmt == "dB" and self.kind == "S":  # a gain shown in dB
            g = max(x, 1e-6)
            return value_text("dB", 20 * math.log10(g) if g > 0.01 else -99, abs(20 * math.log10((g + res) / g)), self.X.L)
        return value_text(self.fmt, x, res, self.X.L, self.can_neg())

    def cc_value(self):
        """the cutter's CC (kind C): the value the board sends for the state or position, the
        smallest the ESP reads as it (esp/cutter/cutter.c, ESP_READS below)"""
        if self.count:
            want = self.natural() if self.id in (25, 27) else self.st
            return next(v for v in range(128) if esp_reads(self.id, v) == want)
        return int(round(self.q * 127 / 65536))

    def v14(self):
        if self.count:  # a state: its place among the states now (an LFO's mode: its shape's)
            return (self.st * 16383 + (self.count - 1) // 2) // (self.count - 1) if self.count > 1 else 0
        return int(round(self.q * 16383 / 65536))

    def on_detent(self):
        """the detent the value sits on (within 16 of it, as the board's), else None"""
        return next((p for p in self.detents() if abs(self.q - p) <= 16), None) if not self.count else None

    def vflags(self):
        return P.V_DETENT if self.on_detent() is not None else 0

    # the hands
    def turn(self, d, fine, hold_fresh=True):
        """d steps (accelerated); fine: push + turn. Returns the ticks: 'detent', 'end'.
        A fresh turn (the first since the page came, a double tap, or the value moved otherwise) as
        fw/e16.c's: on a detent if it sits on one (within 16), which then holds; not a route's amount
        made here (it leaves 0 at once), nor with hold_fresh False (assigning)."""
        if not self.count and (self.turned_q is None or self.q != self.turned_q):
            p = self.on_detent() if hold_fresh and not self.route_fresh else None
            self.at_detent, self.push_back = p, 0
            if p is not None:
                self.q = p
        q0 = self.q
        ev = self.step(d, fine)
        if self.q != q0:
            self.route_fresh = False
        self.turned_q = None if self.count else self.q
        return ev

    def step(self, d, fine):
        ev = []
        if self.count:
            n = self.count
            library = (self.kind == "V" and self.id == "BUFNUM") or (self.kind == "S" and self.id in ("A_TABLE", "B_TABLE"))
            if fine and self.items() and not library:  # a list by its groups (samples, tables: one by one, fw/e16.c)
                g = self.groups()
                nxt = [x for x in g if x > self.st] if d > 0 else [x for x in g if x < self.st]
                to = (nxt[0] if d > 0 else nxt[-1]) if nxt else (n - 1 if d > 0 else 0)
            else:
                to = self.st + d
            if to < 0 or to > n - 1:
                ev.append("end")
            self.st = max(0, min(n - 1, to))
            self.q = round(self.st * 65536 / max(1, n - 1))
            return ev
        if self.at_detent is not None and self.q == self.at_detent:
            self.push_back += d
            if abs(self.push_back) < (1 if fine else HOLD):
                return ev  # the detent holds
            self.at_detent, self.push_back = None, 0
        self.res = FINE if fine else STEP
        dq = d * self.res
        target = int(round(min(max(self.q + dq, 0), 65536)))  # whole 16-bit steps, as the board's
        for p in (self.detents() if dq > 0 else reversed(self.detents())):
            if (dq > 0 and self.q < p <= target) or (dq < 0 and target <= p < self.q):
                target, self.at_detent, self.push_back = p, p, 0
                ev.append("detent")
                break
        if (target == 0 or target == 65536) and (self.q + dq < 0 or self.q + dq > 65536):
            ev.append("end")
        self.q = int(round(target))
        return ev


class RouteSlot:
    """a destination slot on an LFO's page (fw/e16_layout.h MD / MA): the destination or the amount
    of the j-th route whose source is that LFO (of the synth's eight, in their order), or an empty
    slot that makes a route when a destination is picked"""

    def __init__(self, c, X):
        self.c, self.X = c, X
        self.part = "dst" if c[0] == "MD" else "amt"
        self.n, self.j = c[1], c[2]
        self.srcname = f"lfo{self.n}"
        self.on, self.kind, self.id, self.voice = True, "SLOT", tuple(c), None
        self.key = ("SLOT",) + tuple(c)
        self.sname = f"lfo{self.n}{'Dst' if self.part == 'dst' else 'Amt'}{self.j + 1}"
        self.name = f"{'dest' if self.part == 'dst' else 'amount'} {self.j + 1}"
        self.view, self.src, self.mod, self.pulse = P.NO_VIEW, None, 0, False
        self.fmt = "@dst" if self.part == "dst" else "+-%"
        self.bipolar = self.part == "amt"
        self.count = len(X.L["dst"]) if self.part == "dst" else 0
        self.sim = self.det = None
        self.enc_reset()

    def enc_reset(self):
        """the encoder's own turn state (fw/e16.c g_enc: its digits, fresh, a detent's hold), lent
        to whichever route's amount the slot shows: a route that moves to another slot keeps its
        value, not the digits or the hold of the encoder it left"""
        self.res, self.turned_q, self.at_detent, self.push_back = STEP, None, None, 0

    TURN_STATE = ("res", "turned_q", "at_detent", "push_back")

    def lend(self, a, f):
        """f() with the slot's turn state in the amount a, then back to the slot"""
        own = [getattr(a, k) for k in self.TURN_STATE]
        for k in self.TURN_STATE:
            setattr(a, k, getattr(self, k))
        try:
            return f()
        finally:
            for k, v in zip(self.TURN_STATE, own):
                setattr(self, k, getattr(a, k))
                setattr(a, k, v)

    def route(self):
        si = self.X.L["src"].index(self.srcname)
        mine = [r for r in self.X.board.routes() if r[1].st == si and r[2].st != 0]
        return mine[self.j] if self.j < len(mine) else None

    def target(self):
        r = self.route()
        return None if r is None else (r[2] if self.part == "dst" else r[3])

    @property
    def st(self):
        t = self.target()
        return t.st if t is not None and self.part == "dst" else 0

    @property
    def desc(self):
        t, k = self.route(), self.j + 1
        if self.part == "dst":
            if t is None:
                return f"LFO {self.n}'s destination {k}: turn to pick one; long push: turn the targets themselves"
            return f"LFO {self.n} moves {t[2].text()}: turn for another, double tap to remove; long push: assign by turning targets"
        if t is None:
            return f"the amount of LFO {self.n}'s destination {k}: pick the destination first"
        return f"how much LFO {self.n} moves {t[2].text()}, either way"

    def label(self):
        t = self.target()
        if self.part == "dst":
            return grid_label(t.text()) if t is not None else "+dest"
        return "amt" if t is not None else ""

    def items(self):
        return self.X.L["dst"] if self.part == "dst" else None

    def groups(self):
        names = self.X.L["dst"]
        return [i for i, nm in enumerate(names) if nm in ("volume", "aLevel", "bLevel", "subLevel", "cutoff")] or [0]

    def text(self):
        t = self.target()
        if t is None:
            return "--"
        return self.lend(t, t.text) if self.part == "amt" else t.text()

    def v14(self):
        t = self.target()
        return t.v14() if t is not None else (0 if self.part == "dst" else 8192)

    def vflags(self):
        t = self.target()
        return t.vflags() if t is not None else 0

    def turn(self, d, fine):
        return self.X.board.slot_turn(self, d, fine)

    def set_default(self):
        self.X.board.slot_default(self)


# ---- the stand-in board ----

V_SAMPLE, V_ENV, V_XY, V_TABLE, V_LFO, V_HARM, V_CUT, V_PLATE, V_ROUTES = range(9)
RB_ROUTES1, RB_ROUTES5, RB_MACROS, RB_SYS = range(4)  # the routes view's lanes (fw/e16.c RB_*)
N_VIEWS = 9
QUALITY = {(4, 7): "", (3, 7): "m", (3, 6): "dim", (4, 8): "+"}


class Ctx:
    """what every control looks up"""


class Board:
    """the stand-in: pages, Shift's page, values, gestures, views, a clock and made-up notes"""

    def __init__(self, send, card_path, lib, background=False):
        self.send = send
        X = self.X = Ctx()
        X.board = None
        X.syn = synth_table()
        X.sp4 = {k: v[:4] for k, v in X.syn.items()}
        X.mt, X.rk = tl.names("mm_target_names"), tl.names("rk_names")
        X.info, X.L, X.gdesc = param_info(), lists(), gen_descs()
        X.card = Card(card_path, lib, background)
        self.lib = lib
        X.bpm = 120.0
        self.lays, self.insts = e16_layouts()
        self.tys = tl.types(tl.read("fw/ctl.c"))
        self.ctl = {}    # key -> Control, one per parameter
        self.pages = []  # per instrument: pages of 16
        for name, r, g, b, voice, lay in self.insts:
            v = voice if lay == "E_VOICE" else name
            cs = []
            for c in self.lays[lay]:
                ctl = RouteSlot(c, X) if c and c[0] in ("MD", "MA") else Control(c, v, X)
                if ctl.on:
                    ctl = self.ctl.setdefault(ctl.key, ctl)
                    ctl.view = self.view_of(lay, ctl)
                cs.append(ctl)
            pages = [cs[16 * p:16 * p + 16] for p in range(4)]
            self.pages.append([p for p in pages if any(c.on for c in p)])
        X.board = self
        if X.card.path:  # the sample count is the folder's (bank 0 here)
            for v in range(3):
                c = self.ctl_of("V", "BUFNUM", v)
                c.count = max(1, min(128, X.card.count("drums" if v == 0 else "melody")))
        names = [n for n, *_ in self.insts]
        self.SHIFT = {enc: names.index(n) for enc, n in self.SHIFT_NAMES.items() if n in names}
        self.inst, self.page, self.pressed, self.shift = 0, 0, set(), False
        self.assign, self.pinned, self.touched, self.descs, self.shift_for = None, P.NO_VIEW, None, {}, None
        self.view_ctx = {V_SAMPLE: 0, V_ENV: (1, P.NO_VIEW), V_TABLE: "a", V_LFO: 1, V_ROUTES: (0, None, 0)}
        self.ms, self.next_step, self.step, self.next_mark, self.bar = 0, 0, 0, 0, 0
        self.live, self.next_live = None, 0  # the routes' lanes live: [(lo, hi)] since the last VLIVE
        self.sample_pending = None  # a sample view waiting for its file
        self.cells, self.chord = [0] * 16, ("", "")
        self.harm_step, self.synth_note = 0, -10 ** 9
        self.score, self.score_next = [], None  # the harmony's last chords as notes (bass first), the next
        self.rails, self.rv_ms, self.rv_frac, self.rv_dirty, self.next_plate = [960 << 20] * 16, 0, 0.0, True, 0
        self.plate_t60 = (4.0, 1.0)
        self.rng = random.Random(7)
        # the generator LFOs: (type, mode, seed), the handle, character, last steps, their version, next step
        self.gens = [{"conf": (None, 0, 0), "g": None, "ch": 0.0, "trace": [], "ver": 0, "ph": 0.0} for _ in range(4)]
        self.gen_sent, self.next_gen, self.gen_at = -1, 0, 0
        self.own, self.tview, self.tview_at = P.NO_VIEW, P.NO_VIEW, 0
        self.fp, self.dry, self.fp_j, self.next_fp = {}, None, 0, 0  # what the E16 holds (sx, fp_check)

    def ctl_of(self, kind, ident, voice=None):
        return self.ctl.get((kind, ident, voice))

    @staticmethod
    def view_of(lay, c):
        n = c.sname
        if lay == "E_VOICE":
            return V_SAMPLE
        if lay == "E_OSC":
            return V_TABLE if re.match(r"^[ab][A-Z]", n) else P.NO_VIEW
        if lay == "E_FILTER":
            if n.startswith("env"):
                return V_ENV
            return P.NO_VIEW if n.startswith("macro") else V_XY
        if lay == "E_MOD":  # an LFO's page: its controls and its destination slots
            return V_LFO
        if lay == "E_HARM":
            return V_HARM
        if lay == "E_CUT":
            return V_CUT
        if lay == "E_REV":  # the knobs and the sends: the plate
            return V_PLATE
        if lay == "E_ROUTES":  # the routes and the macros: the matrix
            return V_ROUTES
        return P.NO_VIEW

    # ---- sending ----
    def sx(self, cmd, data):
        bad = [b for b in data if not 0 <= b <= 127]
        if bad:
            raise ValueError(f"SysEx {cmd:02X}: data bytes must be 7-bit: {bad[:4]}")
        m = SX + [cmd] + list(data) + [0xF7]
        # what the E16 holds of each encoder (fw/e16.c g_fp): the last CTRL, VALUE, PULSE, BAND, DESC
        k = FP_KINDS.get(cmd) if len(data) > 2 and data[0] == 0 and data[1] < 16 else None
        fp = None if k is None or (cmd == P.BAND and data[2] == 0) else tuple(m)  # a BAND off: none
        if self.dry is not None:  # a dry run (fp_check): what would be sent now
            if k is not None:
                self.dry[(data[1], k)] = fp
            return
        if k is not None:
            self.fp[(data[1], k)] = fp
        self.send(m)

    def fp_check(self, j):
        """encoder j as the E16 holds it against what it would be told now: what differs goes
        again, whatever moved it (fw/e16.c fp_check)"""
        shown = self.shown()
        if j >= len(shown) or not shown[j].on:
            return
        c, due, saved = shown[j], j in self.descs, dict(self.descs)
        self.dry = {}
        self.ctl_msgs(j, c)
        desc = self.descs.get(j, "")
        if not due:
            self.sx(P.DESC, [0, j] + self.s(desc, P.DESC_MAX))
        dry, self.dry, self.descs = self.dry, None, saved
        differs = lambda k: self.fp.get((j, k)) != dry.get((j, k))
        if differs(P.CTRL):  # all of it, its description at the next touch
            self.ctl_msgs(j, c)
            return
        if differs(P.VALUE):
            self.send_value(j, c)
        if differs(P.PULSE):
            self.send_pulse(j, c)
        if differs(P.BAND):
            self.send_band(j, c)
        if not due and differs(P.DESC):
            self.sx(P.DESC, [0, j] + self.s(desc, P.DESC_MAX))

    @staticmethod
    def s(text, n):
        b = str(text).encode("ascii", "replace")[:n]
        return [len(b)] + list(b)

    @staticmethod
    def b14(v):
        v = max(0, min(16383, int(v)))
        return [v >> 7, v & 127]

    @staticmethod
    def b21(v):
        v = max(0, min((1 << 21) - 1, int(v)))
        return [v >> 14, (v >> 7) & 127, v & 127]

    def hello(self):
        self.sx(P.HELLO, [P.PROTO_VERSION])

    def shown(self):
        return self.pages[self.inst][self.page]

    def where(self, c):
        """encoder of a control on the page shown, or None"""
        for i, x in enumerate(self.shown()):
            if x is c:
                return i
        return None

    def colour(self):
        return self.insts[self.inst][1:4]

    def ctl_msgs(self, i, c, fresh=False):
        """a control's messages; fresh: right after PAGE (the E16 cleared the control)"""
        if not c.on:
            return
        r, g, b = self.colour()
        flags, style, v14, text = P.F_ON, self.tys_style(c), c.v14(), c.text()
        desc = c.desc_now() if isinstance(c, Control) else c.desc
        if c.bipolar:
            flags |= P.F_BIPOLAR
        if c.items():
            flags |= P.F_LIST
        if getattr(c, "fmt", "") == "on/off":
            flags |= P.F_SWITCH
        steps = c.count if 2 <= c.count <= 127 else 0
        vflags = c.vflags()
        if self.assign:  # what the source reaches: its amounts, in the source's colour
            src = self.assign
            if self.is_dst(c):
                amt = self.route_amt(src, c)
                flags = P.F_ON | P.F_BIPOLAR
                steps, style, vflags = 0, 0, 0
                r, g, b = 107, 18, 121
                v14 = 8192 if amt is None else amt.v14()
                text = "--" if amt is None else amt.text()
                desc = f"{src} > {display_name(c.name)}: turn sets the amount, double tap removes it"
            else:
                style = P.S_DIM
                desc = f"not a modulation target of {src}"
        view = P.NO_VIEW if self.assign else c.view  # assigning: the labels show what's a target
        label = c.label() if isinstance(c, RouteSlot) else grid_label(c.name)
        self.sx(P.CTRL, [0, i, flags, steps, style, r, g, b, view] + self.s(label, P.LABEL_MAX) +
                self.s(display_name(c.name), P.NAME_MAX))
        self.sx(P.VALUE, [0, i] + self.b14(v14) + [vflags] + self.s(text, P.TEXT_MAX))
        self.descs[i] = desc  # sent when it's first touched: a page switch stays small
        self.send_pulse(i, c)
        self.send_band(i, c, fresh)

    def tys_style(self, c):
        ty = self.tys.get(("V" if c.c[0] == "VS" else c.c[0], c.c[1]))
        return {"PITCH": P.S_DIM, "VOLUME": P.S_BLINK, "TIME": P.S_BREATHE}.get(ty, P.S_PLAIN)

    def send_value(self, i, c):
        if self.assign and self.is_dst(c):
            amt = self.route_amt(self.assign, c)
            self.sx(P.VALUE, [0, i] + self.b14(8192 if amt is None else amt.v14()) + [0] +
                    self.s("--" if amt is None else amt.text(), P.TEXT_MAX))
            return
        self.sx(P.VALUE, [0, i] + self.b14(c.v14()) + [c.vflags()] + self.s(c.text(), P.TEXT_MAX))

    def send_desc(self, i):
        if self.descs.get(i):
            self.sx(P.DESC, [0, i] + self.s(self.descs.pop(i), P.DESC_MAX))

    def own_view(self):
        """the page's own view: its first control's that has one, in that control's context (a page
        without: the instrument's first page's)"""
        for page in (self.shown(), self.pages[self.inst][0]):
            for c in page:
                if c.on and c.view != P.NO_VIEW:
                    self.view_ctx_for(c, own=True)
                    return c.view
        return P.NO_VIEW

    def send_page(self):
        self.descs = {}
        for c in self.ctl.values():  # a page shown afresh, as fw/e16.c's encoders: a detent's pushes
            if isinstance(c, Control):  # start again, plain digits, the cutter's amounts where its CC is
                c.push_back, c.res, c.turned_q = 0, STEP, None
                if c.kind == "C" and not c.count:
                    c.q = (c.cc_value() * 65536 + 63) // 127
        for c in self.shown():  # the slots' encoders too
            if isinstance(c, RouteSlot):
                c.enc_reset()
        name, r, g, b = self.insts[self.inst][:4]
        pages = self.pages[self.inst]
        own = self.own_view()
        self.own = own
        self.fp = {}  # PAGE clears the E16's controls
        self.sx(P.PAGE, [0, r, g, b] + self.s(f"{name}  {self.page + 1}/{len(pages)}", P.TITLE_MAX) + [own])
        if self.assign:
            self.send_title()
        for i, c in enumerate(self.shown()):
            self.ctl_msgs(i, c, fresh=True)
        if own != P.NO_VIEW:
            self.send_view(own)
        self.send_shift_page(full=self.shift_for != self.inst)

    def send_title(self):
        if self.assign:
            self.sx(P.TITLE, [0, P.TT_INVERT] + self.s(f"{self.assign} > turn targets", P.TITLE_MAX))
        else:
            self.sx(P.TITLE, [0, 0, 0])

    # Shift's page: what plays notes in the first row, the synth in the second, then the rest
    SHIFT_NAMES = {0: "drums", 1: "melody 1", 2: "melody 2", 3: "harmony", 4: "synth osc", 5: "synth filter+env",
                   6: "synth mod", 7: "synth routes", 8: "cutter", 9: "reverb"}

    def send_shift_page(self, full=True):
        """Shift's page: whole when the instrument changed (its pages), else the values only"""
        if not full:
            for enc, k in self.SHIFT.items():
                cur = 16383 if k == self.inst else 0
                self.sx(P.VALUE, [1, enc] + self.b14(cur) + [0] + self.s("playing" if cur else "", 12))
            for p in range(len(self.pages[self.inst])):
                cur = 16383 if p == self.page else 0
                self.sx(P.VALUE, [1, 12 + p] + self.b14(cur) + [0] + self.s("showing" if cur else "", 12))
            return
        self.shift_for = self.inst
        self.sx(P.PAGE, [1, 90, 90, 90] + self.s(f"{self.X.bpm:.1f} bpm | instruments", P.TITLE_MAX))
        for enc, k in self.SHIFT.items():
            name, r, g, b = self.insts[k][:4]
            cur = 16383 if k == self.inst else 0
            self.sx(P.CTRL, [1, enc, P.F_ON | P.F_SWITCH, 2, 0, r, g, b, P.NO_VIEW] + self.s(short(name.replace("synth ", "")), 6) +
                    self.s(name, 20))
            self.sx(P.VALUE, [1, enc] + self.b14(cur) + [0] + self.s("playing" if cur else "", 12))
        for enc, lab in ((10, "keep"), (11, "undo")):
            self.sx(P.CTRL, [1, enc, P.F_ON | P.F_SWITCH, 2, 0, 127, 127, 127, P.NO_VIEW] + self.s(lab, 6) + self.s(f"synth {lab}", 20))
            self.sx(P.VALUE, [1, enc, 0, 0, 0] + self.s("push", 12))
            self.sx(P.DESC, [1, enc] + self.s("keep: the synth's patch as it is now; undo: back to the last keep"
                                              if lab == "keep" else "the synth's patch back to the last keep", P.DESC_MAX))
        name, r, g, b = self.insts[self.inst][:4]
        for p in range(len(self.pages[self.inst])):
            cur = 16383 if p == self.page else 0
            self.sx(P.CTRL, [1, 12 + p, P.F_ON | P.F_SWITCH, 2, 0, r, g, b, P.NO_VIEW] + self.s(f"page {p + 1}", 6) +
                    self.s(f"{name} page {p + 1}", 20))
            self.sx(P.VALUE, [1, 12 + p] + self.b14(cur) + [0] + self.s("showing" if cur else "", 12))

    def send_all(self):
        self.shift_for = None
        self.sx(P.CONFIG, [80, 2, 15, 1])
        self.send_page()
        for v in range(N_VIEWS):
            self.send_view(v)
        self.sx(P.SHOW, [self.pinned])

    # ---- pulses: the rings breathe with rates and periods ----
    def lfo_period(self, n):
        """(unit, period) of LFO n: a synced one in 1/96 beats, a free one in ms"""
        rate = self.ctl_of("S", f"LFO{n}RATE").natural()
        if self.ctl_of("S", f"LFO{n}SYNC").natural() >= 0.5:
            e = int(math.log2(rate) + (0.5 if rate >= 1 else -0.5))
            return P.PU_BEAT, max(1, round(P.PU_BEAT_DIV / 2.0 ** e))
        return P.PU_MS, max(1, round(1000 / rate))

    def pulse_of(self, c):
        """(shape, unit, period) for a control that pulses"""
        if not c.pulse:
            return P.W_PULSE, P.PU_OFF, 0
        x = c.natural()
        m = re.match(r"lfo(\d)Rate", c.sname)
        if m:
            n = int(m.group(1))
            shape = int(round(self.ctl_of("S", f"LFO{n}SHAPE").natural()))
            return (P.W_SINE + shape,) + self.lfo_period(n)
        if c.fmt == "s":
            return P.W_PULSE, (P.PU_MS if x > 0 else P.PU_OFF), round(x * 1000)
        if c.fmt == "bars":
            return P.W_PULSE, P.PU_BEAT, round(x * 4 * P.PU_BEAT_DIV)
        if c.fmt == "beats":
            return P.W_PULSE, P.PU_BEAT, round(x * P.PU_BEAT_DIV)
        return P.W_PULSE, P.PU_OFF, 0

    def send_pulse(self, i, c):
        if c.pulse:
            sh, unit, per = self.pulse_of(c)
            self.sx(P.PULSE, [0, i, sh, unit] + self.b21(per))

    # ---- the synth's mod routes ----
    def is_dst(self, c):
        return c.kind == "S" and c.mod and c.sname in self.X.L["dst"]

    def routes(self):
        out = []
        for n in range(1, 9):
            s, d, a = (self.ctl_of("S", f"MOD{n}{x}") for x in ("SRC", "DST", "AMT"))
            out.append((n, s, d, a))
        return out

    def route_amt(self, src, c):
        si, di = self.X.L["src"].index(src), self.X.L["dst"].index(c.sname)
        for n, s, d, a in self.routes():
            if s.st == si and d.st == di:
                return a
        return None

    def routes_into(self, c):
        if not self.is_dst(c):
            return []
        di = self.X.L["dst"].index(c.sname)
        return [(self.X.L["src"][s.st], a.natural()) for n, s, d, a in self.routes() if d.st == di and s.st and abs(a.natural()) > 1e-4]

    def send_band(self, i, c, fresh=False):
        rs = self.routes_into(c) if not self.assign else []
        if not rs and fresh:
            return  # PAGE cleared it
        if not rs:
            self.sx(P.BAND, [0, i, 0, 0, 0, 0, 0])
            self.sx(P.MARK, [0, i, 0, 0, 0])
            return
        reach = sum(abs(a) for _, a in rs) * 16383
        v = c.v14()
        self.sx(P.BAND, [0, i, 1] + self.b14(v - reach) + self.b14(v + reach))

    def src_value(self, src, now):
        """a mod source now, as the stand-in plays: LFOs from their rate and shape, envelopes on
        the made-up synth notes, macros as set"""
        if src.startswith("lfo"):
            n = int(src[3])
            unit, per = self.lfo_period(n)
            period = per * (60000 / self.X.bpm) / P.PU_BEAT_DIV if unit == P.PU_BEAT else per
            ph = (now % period) / period
            sh = self.ctl_of("S", f"LFO{n}SHAPE").natural()
            k, f = int(min(4, sh)), sh - int(min(4, sh))
            return (1 - f) * self.shape(k, ph) + f * self.shape(min(5, k + 1), ph)
        if src.startswith("env"):
            n = int(src[3])
            t = (now - self.synth_note) / 1000
            a, h, d, s, r = (self.ctl_of("S", f"ENV{n}{x}").natural() for x in "AHDSR")
            gate = 60 / self.X.bpm
            if t < 0:
                return 0.0
            if t < a:
                return t / max(a, 1e-6)
            if t < a + h:
                return 1.0
            if t < gate:
                return s + (1 - s) * math.exp(-(t - a - h) / max(d / 5, 1e-6))
            return s * math.exp(-(t - gate) / max(r / 5, 1e-6))
        if src.startswith("macro"):
            return self.ctl_of("S", f"MACRO{src[5]}").natural()
        return {"vel": 0.8, "note": 0.5}.get(src, 0.0)

    def shape(self, k, ph):
        if k == 0:
            return math.sin(2 * math.pi * ph)
        if k == 1:
            return 1 - 4 * abs(ph - 0.5)
        if k == 2:
            return 1 - 2 * ph
        if k == 3:
            return 2 * ph - 1
        if k == 4:
            return 1.0 if ph < 0.5 else -1.0
        return math.sin(int(self.ms / 250) * 12.9898) % 1 * 2 - 1

    def send_marks(self):
        if self.assign:
            return
        for i, c in enumerate(self.shown()):
            if not c.on:
                continue
            rs = self.routes_into(c)
            if rs:
                m = c.v14() + sum(a * self.src_value(s, self.ms) for s, a in rs) * 16383
                self.sx(P.MARK, [0, i, 1] + self.b14(m))

    # ---- views ----
    def send_view(self, v):
        X = self.X
        if v == V_SAMPLE:
            voice = self.view_ctx[V_SAMPLE]
            got = self.sample_of(voice)
            if got is None:  # still loading: an empty view saying so, the real one when it's there
                self.sample_pending = voice
                self.sx(P.VIEW, [v, P.K_WAVE] + self.s("loading ...", P.CAPTION_MAX) + self.b14(128) + [0] * 128)
                self.sx(P.VMARK, [v, 0])
                return
            self.sample_pending = None
            name, x, rate, pk, tr = got
            cap = f"{os.path.splitext(name)[0][:13]} {len(x) / rate:.1f}s"
            self.sx(P.VIEW, [v, P.K_WAVE] + self.s(cap, P.CAPTION_MAX) + self.b14(len(pk)) + pk)
            self.sx(P.VMARK, [v, len(tr)] + sum((self.b14(t) for t in tr), []))
        elif v == V_ENV:
            n, seg = self.view_ctx[V_ENV]
            a, h, d, s, r = (self.ctl_of("S", f"ENV{n}{x}").natural() for x in "AHDSR")
            ms = lambda t: self.b14(round(t * 1000))
            self.sx(P.VIEW, [v, P.K_ENV] + self.s(f"env {n}" + (" (amp)" if n == 1 else ""), P.CAPTION_MAX) +
                    ms(a) + ms(h) + ms(d) + [round(s * 127)] + ms(r) + [seg])
        elif v == V_XY:
            labs = []
            for t in range(1, 5):
                model = self.ctl_of("S", f"SLOT{t}").st
                labs.append(["LP", "BP", "HP", "notch"][self.ctl_of("S", f"SLOT{t}TYPE").st] if model == 0 else
                            ["", "Moog", "TB-303", "LPG"][min(model, 3)])
            x, y = self.ctl_of("S", "MORPHX").v14(), self.ctl_of("S", "MORPHY").v14()
            self.sx(P.VIEW, [v, P.K_XY, 0] + self.b14(x) + self.b14(y) + sum((self.s(l, 8) for l in labs), []))
        elif v == V_TABLE:
            o = self.view_ctx[V_TABLE]
            O = o.upper()
            idx = self.ctl_of("S", f"{O}_BANK").st * 128 + self.ctl_of("S", f"{O}_TABLE").st
            name, frames = X.card.table(idx)
            pos = self.ctl_of("S", f"{O}_POS").natural()
            fi = int(round(pos * (len(frames) - 1)))
            fr = frames[fi][::8].astype(float)
            pk = max(1.0, float(abs(fr).max()))
            data = [int(round(63 + 63 * s / pk)) for s in fr]
            self.sx(P.VIEW, [v, P.K_TABLE] + self.s(f"{o} {name[:12]} {fi + 1}/{len(frames)}", P.CAPTION_MAX) + self.b14(len(data)) + data)
        elif v == V_LFO:
            n = self.view_ctx[V_LFO]
            sh = self.ctl_of("S", f"LFO{n}SHAPE")
            bc = self.ctl_of("S", f"LFO{n}BOUNCE")  # a generator's character
            g = shape_gen(sh.natural())
            unit, per = self.lfo_period(n)
            data = self.b14(sh.v14()) + [unit] + self.b21(per) + self.b14(bc.v14())
            if g is not None:  # a generator: its last steps
                tr = self.gens[n - 1]["trace"][-P.GEN_TRACE:]
                data += [len(tr)] + tr
                self.gen_sent = self.gens[n - 1]["ver"]
            cap = f"lfo {n} {GENS[g]}" if g is not None else f"lfo {n}"
            self.sx(P.VIEW, [v, P.K_LFO] + self.s(cap, P.CAPTION_MAX) + data)
        elif v == V_HARM:  # the voices: the last chords and the next one, bass first
            chords = self.score[-(P.SCORE_CHORDS - 1):] + ([self.score_next] if self.score_next else [])
            m = min(P.SCORE_VOICES, max((len(c) for c in chords), default=0))
            notes = sum(([max(0, min(127, x)) for x in c[:m]] + [0] * (m - len(c[:m])) for c in chords), [])
            self.sx(P.VIEW, [v, P.K_SCORE] + self.s(self.chord[0], P.CAPTION_MAX) +
                    [len(chords), m, P.SC_NEXT if self.score_next else 0] + notes)
        elif v == V_CUT:
            ph = self.ctl_of("C", 25).natural()
            self.sx(P.VIEW, [v, P.K_STEPS] + self.s(f"cutter  bar {self.bar % int(ph) + 1}/{int(ph)}", P.CAPTION_MAX) +
                    [16, 4] + self.cells)
        elif v == V_PLATE:
            if self.rv_dirty:
                self.plate_params()
            lo, hi = self.plate_t60
            t = lambda s: f"{s:.1f}s" if s >= 1 else f"{s * 1000:.0f}ms"
            mean = sum(self.rails) / len(self.rails) / (1 << 20) / 48.0
            shim = round(self.ctl_of("R", "SHIMMER").q * 127 / 65536)
            self.sx(P.VIEW, [v, P.K_PLATE] + self.s(f"T60 {t(lo)}/{t(hi)} {mean:.0f}ms", P.CAPTION_MAX) +
                    self.b14(lo * 250) + self.b14(hi * 250) + [shim] +
                    sum((self.b14(max(1, r >> 22)) for r in self.rails), []))
        elif v == V_ROUTES:
            self.sx(P.VIEW, [v, P.K_ROUTES] + self.lanes())

    def set_detector(self, name):
        """the simulator page's choice of transients (not the board's: a comparison)"""
        import onset_lab
        if name in onset_lab.DETECTORS and name != self.X.card.detector:
            self.X.card.detector = name
            self.send_view(V_SAMPLE)
            self.sx(P.NOTE, [12] + self.s(f"transients: {name}", P.NOTE_MAX))

    def sample_of(self, voice):
        folder = "drums" if voice == 0 else "melody"
        bank, buf = self.ctl_of("V", "BANK", voice).st, self.ctl_of("V", "BUFNUM", voice).st
        return self.X.card.sample(folder, bank * 128 + buf)

    def view_ctx_for(self, c, own=False):
        """the view's content follows the control touched (own: the page's own view, from its
        first control: an envelope's view without a touched segment)"""
        v = c.view
        if v == V_SAMPLE:
            self.view_ctx[V_SAMPLE] = c.voice
        elif v == V_ENV:
            m = re.match(r"env(\d)([AHDSR])", c.sname)
            self.view_ctx[V_ENV] = (int(m.group(1)), 0x7F if own else "AHDSR".index(m.group(2)))
        elif v == V_TABLE:
            self.view_ctx[V_TABLE] = c.sname[0]
        elif v == V_LFO:
            self.view_ctx[V_LFO] = int(c.sname[3])
        elif v == V_ROUTES:  # the lanes: routes 1-4, 5-8, the macros, the system routes (RB_*)
            m = re.match(r"(mod|sr|macro)(\d)(Src|Dst|Amt)?$", c.sname or "")
            if m:
                n, part = int(m.group(2)), ["Src", "Dst", "Amt"].index(m.group(3)) if m.group(3) else P.RP_SRC
                bank = RB_SYS if m.group(1) == "sr" else RB_MACROS if m.group(1) == "macro" else (n - 1) // 4
                self.view_ctx[V_ROUTES] = (bank, None if own else (n - 1) % 4, part)

    def view_for(self, c):
        self.view_ctx_for(c)
        self.tview, self.tview_at = c.view, self.ms
        if c.view != P.NO_VIEW:
            self.send_view(c.view)

    # ---- the routes as lanes, the plate's rails ----
    def lane(self, bank, k):
        """lane k of a bank (fw/e16.c lane_of): (source, its block's text, destination's text, the
        amount, the source to read) -- a macro's lane what it moves: its first route's destination
        (+ how many more) and amount"""
        L = self.X.L
        if bank == RB_SYS:
            s, d, a = (self.ctl_of("S", f"SR{k + 1}{x}") for x in ("SRC", "DST", "AMT"))
            src = L["syssrc"][s.st]
            return src, route_src_short(src), route_dst_short(L["sysdst"][d.st]), a.natural(), d.st
        if bank != RB_MACROS:
            n, s, d, a = self.routes()[4 * bank + k]
            src = L["src"][s.st]
            return src, route_src_short(src), route_dst_short(L["dst"][d.st]), a.natural(), d.st
        src = f"macro{k + 1}"
        hits = [(L["dst"][d.st], a.natural()) for n, s, d, a in self.routes() if L["src"][s.st] == src and d.st]
        hits += [(L["sysdst"][d.st], a.natural()) for s, d, a in
                 ((self.ctl_of("S", f"SR{j}{x}") for x in ("SRC", "DST", "AMT")) for j in range(1, 5))
                 if L["syssrc"][s.st] == src and d.st]
        if not hits:
            return src, route_src_short(src), "", 0.0, 0
        dt = route_dst_short(hits[0][0])
        if len(hits) > 1:
            more = f"+{len(hits) - 1}"
            dt = dt[:P.RL_DST_MAX - len(more)] + more
        return src, route_src_short(src), dt, hits[0][1], 1

    @staticmethod
    def lane_pct(a):
        return int(math.floor(abs(a) * 100 + 0.5)) * (1 if a >= 0 else -1)

    def lanes(self):
        """ROUTES's data (caption first): the bank's four lanes, the touched one"""
        bank, sel, part = self.view_ctx[V_ROUTES]
        out = self.s("", P.CAPTION_MAX) + [P.ROUTE_LANES, 127 if sel is None else sel, part]
        for k in range(P.ROUTE_LANES):
            src, st, dt, a, dst = self.lane(bank, k)
            pct = self.lane_pct(a)
            uni = not src.startswith("lfo")
            rest = (126 if pct < 0 else 0) if uni else 63
            fl = (P.RL_SRC if src != "none" else 0) | (P.RL_DST if dst else 0) | (0 if pct else P.RL_OFF)
            out += [fl, rest] + self.s(st, P.RL_SRC_MAX) + self.s(f"{pct:+d}" if pct else "0", P.RL_AMT_MAX) + \
                self.s(dt, P.RL_DST_MAX)
        return out

    def lane_pos(self, k):
        """lane k's source now, 0..126 up the lane (upside down when its amount is negative)"""
        bank = self.view_ctx[V_ROUTES][0]
        src, _, _, a, _ = self.lane(bank, k)
        if src == "none":
            return 63
        v = self.src_value(src, self.ms)
        y = round(126 * v) if not src.startswith("lfo") else 63 + round(63 * v)
        y = max(0, min(126, y))
        return 126 - y if self.lane_pct(a) < 0 else y

    def routes_shown(self):
        return self.insts[self.inst][0] == "synth routes" or self.pinned == V_ROUTES

    def live_tick(self, now):
        """the lanes live (fw/e16.c live_read): a reading every 5 ms, the spans every 40"""
        if not self.routes_shown():
            return
        if self.live is None or now - self.live_at >= 5:
            ys = [self.lane_pos(k) for k in range(P.ROUTE_LANES)]
            self.live = [(y, y) for y in ys] if self.live is None else \
                [(min(lo, y), max(hi, y)) for (lo, hi), y in zip(self.live, ys)]
            self.live_at = now
        if now >= self.next_live:
            self.next_live = now + 40
            self.sx(P.VLIVE, [V_ROUTES, P.ROUTE_LANES] + sum((list(x) for x in self.live), []))
            self.live = None

    def plate_params(self):
        """the reverb's knobs into the board's own plate control (fw/reverb.c params_from_knobs)"""
        k = lambda rid: self.ctl_of("R", rid).q / 65536
        decay = 0.1 * 300.0 ** k("DECAY")
        hf = decay * 2.0 ** (-10.0 * k("DAMP"))
        q = lambda x: int(x * 65536 + 0.5)
        self.lib.rvw_params(q(1 - k("SIZE")), q(decay), q(hf), q(k("DIFFUSION")), q(0.1 * k("WANDER") ** 2),
                            q(0.001 * 10000.0 ** k("GLIDE")), q(2 * k("SPREAD")), 1 if self.ctl_of("R", "GLIDEMODE").st else 0)
        self.plate_t60 = (decay, min(hf, decay))
        self.rv_dirty = False

    # ---- the generators (fw/synth_ctl.c steps them, the ESP computes them: esp/gen/gen.c here) ----
    def gen_tick(self, now):
        """a step a cycle of each generator LFO's rate on a phase at the rate now (a new rate takes the
        rest of the cycle at once, fw/synth_ctl.c), its last steps kept (host/e16_board_pc.c gens); the
        LFO view sent again as steps come, at most 10 times a second, while it may show"""
        dt, self.gen_at = now - self.gen_at, now
        for n in range(1, 5):
            G = self.gens[n - 1]
            t = shape_gen(self.ctl_of("S", f"LFO{n}SHAPE").natural())
            mode = int(round(self.ctl_of("S", f"LFO{n}MODE").natural())) if t is not None else 0
            mode = max(0, min(len(gen_modes(t)) - 1, mode)) if t is not None else 0
            seed = self.ctl_of("S", f"LFO{n}PHASE").q + 1
            ch = self.ctl_of("S", f"LFO{n}BOUNCE").natural()
            if (t, mode, seed) != G["conf"] and (t is not None or G["conf"][0] is not None):
                G.update(conf=(t, mode, seed), ch=ch, trace=[], ph=1.0)  # its first step now
                G["ver"] += 1
                if t is not None:
                    G["g"] = G["g"] or self.lib.pcgen_new()
                    self.lib.pcgen_init(G["g"], t, mode, ch, seed)
            if t is None:
                continue
            if ch != G["ch"]:
                G["ch"] = ch
                self.lib.pcgen_character(G["g"], ch)
            unit, per = self.lfo_period(n)
            p = max(5.0, per * 60000 / self.X.bpm / P.PU_BEAT_DIV if unit == P.PU_BEAT else per)
            G["ph"] += dt / p
            for _ in range(P.GEN_TRACE):
                if G["ph"] < 1:
                    break
                x = self.lib.pcgen_step(G["g"])
                G["trace"] = (G["trace"] + [int(round(max(0.0, min(1.0, x)) * 126))])[-P.GEN_TRACE:]
                G["ver"] += 1
                G["ph"] -= 1
            if G["ph"] >= 1:  # far behind (the clock jumped): from now
                G["ph"] = 0.0
        n = self.view_ctx[V_LFO]
        if now >= self.next_gen and self.lfo_may_show(now) and self.gens[n - 1]["conf"][0] is not None and \
                self.gens[n - 1]["ver"] != self.gen_sent:
            self.next_gen = now + 100
            self.send_view(V_LFO)

    def lfo_may_show(self, now):
        """the LFO view may be on the screen: pinned, the page's own, or a control's touched lately"""
        return self.pinned == V_LFO or self.own == V_LFO or \
            (self.tview == V_LFO and (self.pressed or now - self.tview_at < 2000))

    def plate_shown(self):
        return self.insts[self.inst][0] == "reverb" or self.pinned == V_PLATE

    def plate_tick(self, now):
        """the plate breathes: the board's control runs its blocks, the lengths go out ~10 times a second"""
        if self.rv_dirty:
            self.plate_params()
        blocks = (now - self.rv_ms) * 48.0 / 256 + self.rv_frac if self.rv_ms else 1
        self.rv_ms = now
        n = int(blocks)
        self.rv_frac = blocks - n
        arr = (ctypes.c_uint32 * 16)()
        self.lib.rvw_blocks(min(n, 400), arr)
        self.rails = list(arr)
        self.send_view(V_PLATE)

    def plate_hit(self, send, level):
        lv = round(127 * send * level)
        if lv >= 1 and self.plate_shown():
            self.sx(P.VHIT, [V_PLATE, min(127, lv)])

    # ---- the hands ----
    def from_e16(self, m):
        if m[:4] == SX and len(m) > 5 and m[4] == P.HELLO_REPLY:
            self.send_all()
            return
        if len(m) != 3:
            return
        st, d1, d2 = m
        if st == 0xB0 and d1 < 16 and not self.shift:
            self.send_desc(d1)
            self.on_turn(d1, d2 - 64)
        elif st in (0x90, 0x80):
            down = st == 0x90 and d2 > 0
            if d1 == P.SHIFT_NOTE:
                self.shift = down
            elif down:
                self.pressed.add(d1)
                if self.shift:
                    self.pick(d1)
                else:
                    self.send_desc(d1)
                    c = self.shown()[d1]
                    if c.on:
                        self.view_for(c)
            else:
                self.pressed.discard(d1)
        elif st == 0xB1:
            self.on_gesture(d1, d2)

    def tick_ev(self, i, ev):
        for e in ev:
            self.sx(P.TICK, [0, i, P.T_DETENT if e == "detent" else P.T_END])

    def on_turn(self, i, d):
        c = self.shown()[i]
        if not c.on:
            return
        fine = i in self.pressed
        if self.assign:
            return self.assign_turn(i, c, d, fine)
        ev = c.turn(d, fine)
        self.after_change(c)
        self.tick_ev(i, ev)
        if c.items():
            self.send_list(i, c)

    def after_change(self, c):
        """a value moved: its own messages, then whatever shows it or depends on it"""
        i = self.where(c)
        if i is not None:
            self.send_value(i, c)
            self.send_pulse(i, c)
            self.send_band(i, c)
        name = c.sname or ""
        if c.view != P.NO_VIEW:
            self.view_for(c)
        if re.match(r"lfo\dShape|lfo\dSync", name):  # the rate's pulse follows its shape and sync
            n = name[3]
            r = self.ctl_of("S", f"LFO{n}RATE")
            j = self.where(r)
            if j is not None:
                self.send_pulse(j, r)
        if re.match(r"mod\d(Src|Dst|Amt)", name) or c.kind == "S":
            for j, x in enumerate(self.shown()):  # the routes' reach on the page
                if x.on and x is not c and self.is_dst(x):
                    self.send_band(j, x)
        if isinstance(c, RouteSlot) or re.match(r"mod\d(Src|Dst|Amt)", name):
            self.refresh_slots(c)
        if c.kind == "V" and c.id in ("BANK", "BUFNUM"):
            self.view_ctx[V_SAMPLE] = c.voice
            self.send_view(V_SAMPLE)
            t = self.ctl_of("V", "BUFNUM", c.voice) if c.id == "BANK" else None
            j = self.where(t) if t else None
            if j is not None:  # the bank's samples: as many steps as it has (fw/e16.c after_change)
                self.ctl_msgs(j, t)
        if c.kind == "R":
            self.rv_dirty = True
        if isinstance(c, RouteSlot) or re.match(r"(mod|sr)\d(Src|Dst|Amt)$", name):
            self.send_view(V_ROUTES)
        if c.kind == "S" and c.id in ("A_BANK", "B_BANK"):
            t = self.ctl_of("S", c.id[0] + "_TABLE")
            j = self.where(t)
            if j is not None:
                self.ctl_msgs(j, t)

    def send_list(self, i, c):
        items = c.items()
        n, sel = len(items), c.st
        if not c.count:  # an LFO's shape (continuous): the one its text names first (between two: the lower)
            sel = shape_mark(c.natural(), n)
        first = max(0, min(sel - 1, n - P.LIST_ROWS))
        rows = items[first:first + P.LIST_ROWS]
        self.sx(P.LIST, [0, i] + self.b14(sel) + self.b14(n) + self.b14(first) + [len(rows)] +
                sum((self.s(r, P.ITEM_MAX) for r in rows), []))

    def on_gesture(self, i, g):
        if i == P.SHIFT_NOTE:  # Shift alone: the way back
            if g == P.G_TAP:
                if self.assign:
                    self.leave_assign()
                elif self.pinned != P.NO_VIEW:
                    self.pinned = P.NO_VIEW
                    self.sx(P.SHOW, [self.pinned])
                    self.sx(P.NOTE, [10] + self.s("view unpinned", P.NOTE_MAX))
            return
        if self.shift or i >= 16:
            return
        c = self.shown()[i]
        if not c.on:
            return
        if self.assign and self.is_dst(c) and g in (P.G_TAP, P.G_LONG):
            self.assign_pick(i, c)  # a push picks a target too: its route, then turn for the amount
            return
        if g == P.G_LONG:
            src = self.slot_source(c)
            if self.assign:  # a long push off the targets: done
                self.leave_assign()
            elif src:  # a destination slot or a route: assign by turning the targets themselves
                self.enter_assign(src)
            elif src == "":
                self.sx(P.NOTE, [12] + self.s("the route has no source", P.NOTE_MAX))
            elif c.view != P.NO_VIEW:
                self.pinned = P.NO_VIEW if self.pinned == c.view else c.view
                self.view_for(c)
                self.sx(P.SHOW, [self.pinned])
                self.sx(P.NOTE, [15] + self.s("view pinned; Shift alone: off" if self.pinned != P.NO_VIEW
                                              else "view unpinned", P.NOTE_MAX))
            return
        if self.assign:
            if g == P.G_DOUBLE and self.is_dst(c):
                si, di = self.X.L["src"].index(self.assign), self.X.L["dst"].index(c.sname)
                for n, s, d, a in self.routes():
                    if s.st == si and d.st == di:
                        s.st = d.st = s.q = d.q = 0
                        a.set_default()
                self.ctl_msgs(i, c)
                self.sx(P.NOTE, [10] + self.s(f"{self.assign} > {display_name(c.name)}: removed", P.NOTE_MAX))
            return
        if g == P.G_TAP and c.count == 2:
            c.st = 1 - c.st
            c.q = c.st * 65536
            self.after_change(c)
        elif g == P.G_DOUBLE:
            c.set_default()
            self.after_change(c)
            self.sx(P.TICK, [0, i, P.T_DETENT])

    def slot_source(self, c):
        """the source a long push assigns from: a destination slot's LFO, a route's source (""
        when it has none); None for any other control"""
        if isinstance(c, RouteSlot):
            return c.srcname
        m = re.match(r"mod(\d)(Src|Dst|Amt)$", c.sname or "")
        if m and c.kind == "S":
            st = self.ctl_of("S", f"MOD{m.group(1)}SRC").st
            return self.X.L["src"][st] if st else ""
        return None

    def free_route(self, prefer_empty_only=False):
        """an empty route, else (unless prefer_empty_only) one doing nothing (amount 0)"""
        rs = self.routes()
        free = [r for r in rs if r[1].st == 0 or r[2].st == 0]
        if not prefer_empty_only:
            free += [r for r in rs if abs(r[3].natural()) < 1e-4]
        return free[0] if free else None

    def set_route(self, r, src, dst):
        n, s, d, a = r
        s.st, d.st = self.X.L["src"].index(src), dst
        s.q = round(s.st * 65536 / (s.count - 1))
        d.q = round(d.st * 65536 / (d.count - 1))
        a.set_default()
        a.at_detent, a.route_fresh = None, True  # a new route: its amount moves from the first step
        self.send_view(V_ROUTES)

    def clear_route(self, r):
        n, s, d, a = r
        s.st = d.st = s.q = d.q = 0
        a.set_default()
        self.send_view(V_ROUTES)

    def slot_turn(self, slot, d, fine):
        r = slot.route()
        if slot.part == "amt":
            if r is None:
                self.sx(P.NOTE, [10] + self.s("pick a destination first", P.NOTE_MAX))
                return []
            return slot.lend(r[3], lambda: r[3].turn(d, fine))
        if r is None:  # an empty slot ("none", the list's start): turned up, a new route from this LFO
            if d < 0:
                return ["end"]
            r = self.free_route()
            if r is None:
                self.sx(P.NOTE, [15] + self.s("all 8 routes in use", P.NOTE_MAX))
                return []
            self.set_route(r, slot.srcname, max(1, min(len(self.X.L["dst"]) - 1, d)))
            return []
        ev = r[2].turn(d, fine)
        if r[2].st == 0:  # turned to none: the route is free again
            self.clear_route(r)
        return ev

    def slot_default(self, slot):
        r = slot.route()
        if r is None:
            return
        if slot.part == "dst":
            self.clear_route(r)
        else:
            r[3].set_default()
        slot.enc_reset()  # as fw/e16.c's double tap: the encoder fresh, plain digits

    def refresh_slots(self, changed=None):
        """the slots on the page shown (a route came, went or moved: their routes shift)"""
        for j, x in enumerate(self.shown()):
            if isinstance(x, RouteSlot):
                self.ctl_msgs(j, x)
                if x is changed and x.part == "dst" and x.route() is not None:
                    self.send_desc(j)

    def enter_assign(self, src):
        self.assign = src
        self.send_page()
        self.sx(P.NOTE, [20] + self.s("Shift alone: done", P.NOTE_MAX))

    def assign_pick(self, i, c):
        """a target pushed while assigning: its route from the source (made at 0 if there's none)"""
        if self.route_amt(self.assign, c) is None:
            r = self.free_route()
            if r is None:
                self.sx(P.NOTE, [15] + self.s("all 8 routes in use", P.NOTE_MAX))
                return
            self.set_route(r, self.assign, self.X.L["dst"].index(c.sname))
        self.send_value(i, c)

    def leave_assign(self):
        self.assign = None
        self.send_page()

    def assign_turn(self, i, c, d, fine):
        if not self.is_dst(c):
            self.sx(P.NOTE, [10] + self.s("not a target; Shift: done", P.NOTE_MAX))
            return
        a = self.route_amt(self.assign, c)
        if a is None:
            r = self.free_route()
            if r is None:
                self.sx(P.NOTE, [15] + self.s("all 8 routes in use", P.NOTE_MAX))
                return
            self.set_route(r, self.assign, self.X.L["dst"].index(c.sname))
            a = r[3]
        self.tick_ev(i, a.turn(d, fine, hold_fresh=False))  # an existing route at 0 (the synth's
        # patch has some) moves at once too
        self.send_value(i, c)
        self.send_view(V_ROUTES)

    def pick(self, enc):
        if enc in self.SHIFT:
            self.inst, self.page = self.SHIFT[enc], 0
            self.send_page()
        elif enc in (10, 11):
            self.sx(P.NOTE, [15] + self.s("kept (stand-in)" if enc == 10 else "undone (stand-in)", P.NOTE_MAX))
        elif 12 <= enc < 12 + len(self.pages[self.inst]):
            self.page = enc - 12
            self.send_page()

    # ---- the clock and the made-up notes ----
    def tick(self, now):
        self.ms = now
        if self.sample_pending is not None and self.sample_pending == self.view_ctx[V_SAMPLE] and \
                self.sample_of(self.sample_pending) is not None:
            self.send_view(V_SAMPLE)
        if now >= self.next_mark:
            self.next_mark = now + 40
            self.send_marks()
        if now >= self.next_plate:
            self.next_plate = now + 100
            if self.plate_shown():
                self.plate_tick(now)
        self.live_tick(now)
        if now >= self.next_fp:  # an encoder every 5 ms: the page every 80 (fw/e16.c e16_poll)
            self.next_fp = now + 5
            self.fp_check(self.fp_j)
            self.fp_j = (self.fp_j + 1) % 16
        self.gen_tick(now)
        if now < self.next_step:
            return
        step_ms = 60000 / self.X.bpm / 4
        self.next_step = (self.next_step or now) + step_ms
        k = self.step % 16
        self.bar = self.step // 16
        if k % 4 == 0:
            self.sx(P.BEAT, [k // 4])
        if k == 0:
            self.new_bar()
        if self.cells[k]:
            self.note(0, k)
        if k in (0, 8) and self.rng.random() < 0.8:
            self.note(1, k)
        if k in (6, 14) and self.rng.random() < 0.5:
            self.note(2, k)
        beats = self.ctl_of("S", "HARMBEATS").natural()
        if k % 4 == 0 and (self.step // 4) % max(1, int(beats)) == 0:
            self.new_chord()
        self.step += 1

    def note(self, voice, k):
        got = self.sample_of(voice)
        if got is None:  # loading
            self.sx(P.FLASH, [1, voice, 50])
            return
        name, x, rate, pk, tr = got
        if voice == 0:
            pos = k * 16384 // 16
            if self.cells[k] == 3 and tr:  # a cut: somewhere else in the loop
                pos = self.rng.choice(tr)
        else:
            pos = self.rng.choice(tr) if tr else 0
        rate_x = self.ctl_of("V", "RATE", voice).natural()
        period = len(x) / rate * 1000 / max(0.05, abs(rate_x))
        flags = P.P_NOTE | (P.P_BACK if rate_x < 0 else 0)
        if self.view_ctx[V_SAMPLE] == voice:
            self.sx(P.VPLAY, [V_SAMPLE] + self.b14(pos) + self.b21(period if abs(rate_x) > 0.02 else 0) + [flags])
        self.sx(P.FLASH, [1, voice, 90 if voice == 0 and self.cells[k] == 2 else 50])
        if voice == 0:
            self.sx(P.FLASH, [1, 8, 40])
        self.plate_hit(self.ctl_of("V", "FXSEND", voice).q / 65536, 0.9 if voice == 0 and self.cells[k] == 2 else 0.6)

    def new_bar(self):
        """the cutter's bar: hits by density, off the beat by syncopation, cuts by energy"""
        C = lambda cc: self.ctl_of("C", cc).natural()
        density, sync, energy, memory = C(17), C(18), C(16), C(23)
        seed = self.bar % max(1, int(C(25))) if memory > 0.5 else self.rng.random()
        r = random.Random(seed)
        hits = 3 + round(13 * density)
        weight = [(1.0 if j % 4 == 0 else 0.6 if j % 2 == 0 else 0.3) for j in range(16)]
        weight = [w ** (1 - 2 * sync) if sync < 0.5 else (1.3 - w) ** (2 * sync - 0.8) for w in weight]
        order = sorted(range(16), key=lambda j: -weight[j] * (0.5 + r.random()))
        cells = [0] * 16
        for j in order[:hits]:
            cells[j] = 2 if j % 4 == 0 else 3 if r.random() < energy * 0.6 else 1
        self.cells = cells
        self.send_view(V_CUT)

    PROG = [0, 5, 3, 4, 0, 3, 1, 4]

    def chord_at(self, step, prev):
        """(name, bass + upper voices as MIDI notes) of the progression's chord at step, the upper
        voices led from prev's: each moves to the nearest chord tone not taken yet"""
        L = self.X.L
        scale = L["scale"][self.ctl_of("S", "SCALE").st] if self.ctl_of("S", "SCALE").st < len(L["scale"]) else "major"
        steps = L["scale_steps"].get(scale) or L["scale_steps"]["major"]
        if len(steps) < 7:
            steps = L["scale_steps"]["major"]
        root = self.ctl_of("S", "ROOT").st
        voices = max(2, min(P.SCORE_VOICES - 1, int(self.ctl_of("S", "HARMVOICES").natural())))
        deg = self.PROG[step % len(self.PROG)]
        pc = [(steps[(deg + 2 * j) % 7] + 12 * ((deg + 2 * j) // 7)) for j in range(4)]
        q = QUALITY.get((pc[1] - pc[0], pc[2] - pc[0]), "")
        seventh = "maj7" if pc[3] - pc[0] == 11 and q == "" else "7" if pc[3] - pc[0] == 10 else ""
        name = NOTES[(root + pc[0]) % 12] + q + (seventh if voices >= 4 else "")
        octave = int(self.ctl_of("S", "HARMOCTAVE").natural()) + 2
        bass = 12 * (octave + 1) + (root + pc[0]) % 12
        tones = [(root + x) % 12 for x in pc[:min(4, voices)]]
        if prev is None or len(prev) - 1 != voices:  # close position from middle C up
            up, n = [], 59
            for j in range(voices):
                t = tones[j % len(tones)]
                n += 1
                while n % 12 != t:
                    n += 1
                up.append(n)
        else:
            left, up = list(tones), []
            for v in prev[1:]:
                pool = left or tones
                best = min((v + d for d in range(-6, 7) if (v + d) % 12 in pool), key=lambda x: (abs(x - v), x))
                up.append(best)
                if best % 12 in left:
                    left.remove(best % 12)
        return name, [bass] + up

    def new_chord(self):
        phrase = max(1, int(self.ctl_of("S", "HARMPHRASE").natural()))
        prev = self.score[-1] if self.score else None
        name, notes = self.chord_at(self.harm_step, prev)
        self.score = (self.score + [notes])[-(P.SCORE_CHORDS - 1):]
        self.score_next = self.chord_at(self.harm_step + 1, notes)[1]
        octave = int(self.ctl_of("S", "HARMOCTAVE").natural()) + 2
        self.chord = (f"{name} bass {NOTES[notes[0] % 12]}{octave} {self.harm_step % phrase + 1}/{phrase}", "")
        self.harm_step += 1
        self.synth_note = self.ms
        self.send_view(V_HARM)
        for enc in (3, 4, 5, 6, 7):  # harmony and the synth's
            self.sx(P.FLASH, [1, enc, 45])
        self.plate_hit(self.ctl_of("S", "FXSEND").natural(), 0.5)


# ---- the board's own E16 layer (fw/e16.c) on the PC ----

BOARD_SRCS = ["host/e16_board_pc.c", "fw/ctl.c", "fw/synth_ctl.c", "fw/synth_filt_ctl.c", "fw/scales.c", "fw/reverb_ctl.c",
              "esp/gen/gen.c"]


_BOARD_LOADS = [0]  # boards built in this process


def build_board():
    """fw/e16.c with the PC's stand-ins for the rest of the board around it (host/e16_board_pc.c)"""
    os.makedirs(BUILD, exist_ok=True)
    asan = os.environ.get("E16_SIM_ASAN") == "1"
    so = os.path.join(BUILD, "libe16board_asan.so" if asan else "libe16board.so")
    srcs = [os.path.join(ROOT, p) for p in BOARD_SRCS]
    deps = srcs + [os.path.join(ROOT, "fw", f) for f in os.listdir(os.path.join(ROOT, "fw")) if f.endswith(".h")] + \
        [os.path.join(ROOT, p) for p in ("fw/e16.c", "e16/proto.h", "include/synth_params.h", "include/sampler_regs.h",
                                          "esp/gen/gen.h")]
    if not os.path.exists(so) or any(os.path.getmtime(d) > os.path.getmtime(so) for d in deps):
        san = ["-g", "-fno-omit-frame-pointer", "-fsanitize=address,undefined", "-fno-sanitize-recover=all"] if asan else []
        subprocess.run(["gcc", "-std=gnu17", "-O2", "-Wall", "-Wextra", "-Wno-unused-parameter", "-Wno-unused-function",
                        "-DSAMPLER_N_SLOTS=3", "-shared", "-fPIC"] + san +
                       ["-I", os.path.join(ROOT, "host", "test_stub"), "-I", os.path.join(ROOT, "include"),
                        "-I", os.path.join(ROOT, "fw"), "-o", so] + srcs + ["-lm"], check=True)
    path = so
    if _BOARD_LOADS[0]:  # another board in this process: a copy of its own (fw/e16.c's statics, its clock)
        path = os.path.join(BUILD, f"{os.path.basename(so)[:-3]}.{os.getpid()}.{_BOARD_LOADS[0]}.so")
        shutil.copyfile(so, path)
    _BOARD_LOADS[0] += 1
    lib = ctypes.CDLL(path)
    if path != so:
        os.unlink(path)  # loaded: the file isn't needed
    u32, i, i32 = ctypes.c_uint32, ctypes.c_int, ctypes.c_int32
    u8p = ctypes.POINTER(ctypes.c_uint8)
    lib.SEND = ctypes.CFUNCTYPE(i, u8p, i)
    lib.SAMPLE = ctypes.CFUNCTYPE(i, i, i, ctypes.c_void_p, i, ctypes.POINTER(u32), u8p, ctypes.POINTER(ctypes.c_uint16), i)
    lib.COUNT = ctypes.CFUNCTYPE(i, i)
    lib.NAME = ctypes.CFUNCTYPE(i, i, i, ctypes.c_void_p, i)
    lib.TNAME = ctypes.CFUNCTYPE(i, i, ctypes.c_void_p, i)
    lib.TABLE = ctypes.CFUNCTYPE(i, i, ctypes.c_double, ctypes.c_void_p, i, ctypes.POINTER(i), ctypes.POINTER(i),
                                 ctypes.POINTER(ctypes.c_int16))
    lib.pc_callbacks.argtypes = [lib.SEND, lib.SAMPLE, lib.COUNT, lib.NAME, lib.TNAME, lib.TABLE]
    lib.pc_tick.argtypes = [u32]
    lib.pc_world.argtypes = [i, i]
    lib.pc_set_bpm.argtypes = [u32]
    lib.pc_voice.argtypes = [i, i, i32]
    lib.pc_lib_counts.argtypes = [i, i]
    lib.pc_tables.argtypes = [i]
    lib.pc_set_room.argtypes = [i]
    lib.pc_state.argtypes = [ctypes.POINTER(i32)]
    lib.pc_inst_name.restype = ctypes.c_char_p
    lib.pc_knob.restype = lib.pc_rev.restype = lib.pc_vs.restype = i32
    lib.pc_vs.argtypes = [i, i]
    for f in ("pc_sent", "pc_bytes", "pc_maxlen", "pc_cut_sent"):
        getattr(lib, f).restype = u32
    lib.e16_attach.argtypes = [i]
    lib.reverb_knob_q16.argtypes = [i, i32]
    lib.esplink_forward_midi.argtypes = [ctypes.c_uint8] * 3
    lib.e16_midi.argtypes = [ctypes.c_uint8] * 3
    lib.e16_sysex.argtypes = [u8p, i]
    return lib


def enum_index(prefix):
    """MT_ / RK_ names -> their numbers (fw/midimap.h)"""
    body = re.search(r"enum\s*\{\s*(" + prefix + r"_NONE.*?)\}", tl.read("fw/midimap.h"), re.S).group(1)
    return {n: k for k, n in enumerate(re.findall(prefix + r"_(\w+)", body))}


def mt_index():
    return enum_index("MT")


def cstr(buf, n, text):
    b = text.encode("ascii", "replace")[:max(0, n - 1)] + b"\0"
    ctypes.memmove(buf, b, len(b))


class CBoard:
    """the board's own E16 layer, fw/e16.c, built for the PC: the same messages to the E16 and the
    same hands from it as on the board; around it host/e16_board_pc.c's stand-ins (the real synth
    control, the voices' and reverb's knobs, the cutter's CCs, a clock with notes) and the Card's
    samples and tables"""

    def __init__(self, send, card_path, lib, background=False):
        self.send = send
        self.X = Ctx()
        self.X.board = None
        self.X.card = Card(card_path, lib, background)
        self.c = c = build_board()
        self.cbs = [c.SEND(self._send), c.SAMPLE(self._sample), c.COUNT(self._count), c.NAME(self._name),
                    c.TNAME(self._tname), c.TABLE(self._table)]
        c.pc_callbacks(*self.cbs)
        c.pc_init()
        c.pc_tables(len(self.X.card.tables))  # the catalogue's length (fw/ctl.c ctl_steps)
        # the voices, the reverb and the cutter start where the stand-in's do (the synth: its own
        # defaults, fw/synth_ctl.c's)
        sb = Board(lambda m: None, None, lib)
        mt, rk = mt_index(), enum_index("RK")
        for ctl in sb.ctl.values():
            if ctl.kind == "V" and ctl.id in mt:
                c.pc_voice(ctl.voice, mt[ctl.id], ctl.st if ctl.count else int(ctl.q))
            elif ctl.kind == "R" and ctl.id in rk:
                c.reverb_knob_q16(rk[ctl.id], int(ctl.st * 65536 // (ctl.count - 1)) if ctl.count else int(ctl.q))
            elif ctl.kind == "C":
                c.esplink_forward_midi(0xB0 | 15, int(ctl.id), ctl.cc_value())
        self.names = []
        while c.pc_inst_name(len(self.names)):
            self.names.append(c.pc_inst_name(len(self.names)).decode())
        self.insts = [(n,) for n in self.names]  # what the scenes look up

    # the callbacks
    def _send(self, p, n):
        self.send(bytes(p[:n]))
        return 1

    @staticmethod
    def folder(voice):
        return "drums" if voice == 0 else "melody"

    def _sample(self, voice, idx, name, nname, ms, cols, tr, mx):
        got = self.X.card.sample(self.folder(voice), idx)
        if got is None:
            return -1
        nm, x, rate, pk, trs = got
        cstr(name, nname, os.path.splitext(os.path.basename(nm))[0])
        ms[0] = int(len(x) * 1000 / rate) if rate else 0
        if not mx:
            return 0
        for k in range(128):
            cols[k] = max(0, min(63, int(pk[k]) if k < len(pk) else 0))
        n = min(mx, len(trs))
        for k in range(n):
            tr[k] = int(trs[k])
        return n

    def _count(self, voice):
        return self.X.card.count(self.folder(voice))

    def _name(self, voice, idx, buf, n):
        nm = self.X.card.sample_name(self.folder(voice), idx) if self.X.card.path else None
        if nm is None:  # no card: the stand-in's numbers
            return 0
        cstr(buf, n, nm)
        return 1

    def _tname(self, idx, buf, n):
        if not self.X.card.path or not 0 <= idx < len(self.X.card.tables) or not self.X.card.tables[idx]:
            # no card (or a gap): the number
            return 0
        cstr(buf, n, self.X.card.table(idx)[0])
        return 1

    def _table(self, idx, pos, name, nname, frame, frames, x128):
        nm, fr = self.X.card.table(idx)
        fi = max(0, min(len(fr) - 1, int(round(pos * (len(fr) - 1)))))
        cstr(name, nname, nm)
        frame[0], frames[0] = fi, len(fr)
        for k in range(128):
            x128[k] = int(fr[fi][k * 8])
        return 1

    # what host/e16_sim.py's Sim asks of a board
    def hello(self):
        self.c.e16_attach(1)

    def tick(self, now):
        self.c.pc_tick(now)

    def from_e16(self, m):
        if m and m[0] == 0xF0:
            buf = (ctypes.c_uint8 * len(m))(*m)
            self.c.e16_sysex(buf, len(m))
        elif len(m) == 3:
            self.c.e16_midi(*m)

    def set_detector(self, name):
        import onset_lab
        if name in onset_lab.DETECTORS:
            self.X.card.detector = name

    def state(self):
        o = (ctypes.c_int32 * 13)()
        self.c.pc_state(o)
        keys = ("inst", "page", "shift", "assign", "pinned", "pressed", "sent", "dropped", "errors", "hello",
                "pages", "rx", "held")
        return dict(zip(keys, list(o)))

    def debug(self):
        st = self.state()
        return {"inst": self.names[st["inst"]], "page": st["page"] + 1, "assign": st["assign"] or None,
                "pinned": st["pinned"], "shift": bool(st["shift"]),
                "pressed": [i for i in range(16) if st["pressed"] >> i & 1], "board": "c",
                "sent": st["sent"], "dropped": st["dropped"], "bad": st["errors"], "maxlen": self.c.pc_maxlen()}


class Sim:
    def __init__(self, card=None, virtual=False, board="py"):
        self.lib = build_core()
        self.lock = threading.RLock()
        self.out = []
        self.virtual, self.vt = virtual, 0
        self.t0 = time.monotonic()
        self.cb = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.c_int)(self._send)
        self.lib.ui_init(self.cb)
        self.board = (CBoard if board == "c" else Board)(self.to_e16, card, self.lib, background=not virtual)
        self.log, self.buzzed, self.moves = [], False, []
        self.lib.ui_usb(1, self.ms())
        self.board.hello()

    def ms(self):
        if self.virtual:
            return self.vt
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF

    def _send(self, p, n):  # the E16 sends: kept until ui_tick is done
        self.out.append(bytes(p[:n]))
        return 1

    def to_e16(self, msg):
        buf = (ctypes.c_uint8 * len(msg))(*msg)
        self.lib.ui_rx(buf, len(msg), self.ms())

    def tick(self):
        with self.lock:
            now = self.ms()
            self.board.tick(now)
            self.lib.ui_tick(now)
            self.buzzed |= bool(self.lib.ui_haptic(now))  # pulses are shorter than a page's poll
            out, self.out = self.out, []
            for m in out:
                self.log = (self.log + [" ".join(f"{b:02X}" for b in m)])[-8:]
                self.board.from_e16(list(m))

    def run(self, ms):
        """virtual time: ms of ticks every 2 ms"""
        for _ in range(max(1, ms // 2)):
            self.vt += 2
            self.tick()

    def state(self):
        with self.lock:
            fb, leds = (ctypes.c_uint8 * 1024)(), (ctypes.c_uint8 * 768)()
            now = self.ms()
            self.lib.ui_screen(fb, now)
            self.lib.ui_leds(leds, now)
            buzzed, self.buzzed = self.buzzed, False
            return {"fb": bytes(fb).hex(), "leds": bytes(leds).hex(), "log": self.log, "haptic": int(buzzed),
                    "onsets": self.board.X.card.detector}

    def input(self, evs):
        """the page's hands: one event or a list of them, in order"""
        with self.lock:
            for ev in evs if isinstance(evs, list) else [evs]:
                self.moves = (self.moves + [(time.strftime("%H:%M:%S"), ev)])[-20:]
                self.input1(ev)

    def debug(self):
        """the stand-in's state, for host/e16_page_test.py"""
        with self.lock:
            b = self.board
            if isinstance(b, CBoard):
                return dict(b.debug(), log=self.log, onsets=b.X.card.detector)
            return {"inst": b.insts[b.inst][0], "page": b.page + 1, "assign": b.assign, "pinned": b.pinned,
                    "shift": b.shift, "pressed": sorted(b.pressed), "log": self.log, "onsets": b.X.card.detector}

    def input1(self, ev):
        with self.lock:
            t, ms = ev.get("t"), self.ms()
            if t == "onsets":  # the page's comparison switch
                self.board.set_detector(str(ev.get("name", "board")))
            elif t == "reset":  # a new page: nothing is held
                for i in range(16):
                    self.lib.ui_push(i, 0, ms)
                self.lib.ui_shift(0, ms)
            elif t == "turn":
                self.lib.ui_turn(int(ev["i"]), int(ev["d"]), ms)
            elif t == "push":
                self.lib.ui_push(int(ev["i"]), int(ev["down"]), ms)
            elif t == "shift":
                self.lib.ui_shift(int(ev["down"]), ms)


def png(sim, path, scale=3, caption=None):
    """the screen over the 16 rings as an image (magick turns the PPM into the PNG)"""
    st = sim.state()
    fb, leds = bytes.fromhex(st["fb"]), bytes.fromhex(st["leds"])
    W, cell = 128 * scale + 40, 96
    H = 64 * scale + 40 + 4 * cell
    img = bytearray([18, 19, 22] * W * H)

    def dot(x, y, r, c):
        for yy in range(max(0, y - r), min(H, y + r + 1)):
            for xx in range(max(0, x - r), min(W, x + r + 1)):
                if (xx - x) ** 2 + (yy - y) ** 2 <= r * r:
                    img[(yy * W + xx) * 3:(yy * W + xx) * 3 + 3] = bytes(c)

    for y in range(64):
        for x in range(128):
            if fb[(y // 8) * 128 + x] >> (y % 8) & 1:
                for dy in range(scale - 1):
                    for dx in range(scale - 1):
                        o = (((20 + y * scale + dy) * W) + 20 + x * scale + dx) * 3
                        img[o:o + 3] = b"\xe4\xec\xff"
    for r in range(16):
        cx, cy = (W - 4 * cell) // 2 + (r % 4) * cell + cell // 2, 64 * scale + 40 + (r // 4) * cell + cell // 2
        dot(cx, cy, 20, (50, 54, 62))
        for j in range(16):
            a = math.radians(90 + (j + 0.5) * 22.5)
            c = leds[(r * 16 + j) * 3:(r * 16 + j) * 3 + 3]
            col = tuple(min(255, v * 3) for v in c) if any(c) else (36, 38, 43)
            dot(int(cx + 36 * math.cos(a)), int(cy + 36 * math.sin(a)), 4, col)
    ppm = path + ".ppm"
    with open(ppm, "wb") as f:
        f.write(b"P6 %d %d 255\n" % (W, H) + bytes(img))
    cmd = ["magick", ppm]
    if caption:
        cmd += ["-gravity", "south", "-background", "#121316", "-fill", "#c9ced6",
                "-pointsize", "15", "-splice", "0x30", "-annotate", "+0+6", caption]
    subprocess.run(cmd + [path], check=True)
    os.remove(ppm)


class Hands:
    """scripted hands for the scenes (virtual time)"""

    def __init__(self, sim):
        self.sim = sim

    def wait(self, ms):
        self.sim.run(ms)

    def turn(self, i, d, n=1, gap=60):
        for _ in range(n):
            self.sim.input({"t": "turn", "i": i, "d": d})
            self.wait(gap)

    def push(self, i, hold=80):
        self.sim.input({"t": "push", "i": i, "down": 1})
        self.wait(hold)
        self.sim.input({"t": "push", "i": i, "down": 0})
        self.wait(40)

    def fine(self, i, d, n, then=None):
        self.sim.input({"t": "push", "i": i, "down": 1})
        self.wait(30)
        self.turn(i, d, n, 40)
        if then:
            then()  # while still held
        self.sim.input({"t": "push", "i": i, "down": 0})

    def shift_pick(self, *encs):
        self.sim.input({"t": "shift", "down": 1})
        self.wait(60)
        for e in encs:
            self.push(e)
        self.sim.input({"t": "shift", "down": 0})
        self.wait(60)

    def shift_tap(self):
        self.sim.input({"t": "shift", "down": 1})
        self.wait(80)
        self.sim.input({"t": "shift", "down": 0})
        self.wait(60)


def scenes(out_dir, card, board="py"):
    """a few hands' moves, each scene a picture, and a sheet of them all"""
    os.makedirs(out_dir, exist_ok=True)
    sim = Sim(card, virtual=True, board=board)
    h = Hands(sim)
    shots = []

    def shot(name, caption):
        p = os.path.join(out_dir, f"{len(shots) + 1:02d}_{name}.png")
        png(sim, p, caption=caption)
        shots.append(p)

    h.wait(600)
    # drums: the page's own view (the sample), a control touched: its value and description
    h.shift_pick(0)
    h.wait(2200)
    shot("drums", "drums: the page's own view, the sample (transients, playhead); the labels below")
    h.turn(2, 1, 5, 40)
    h.turn(2, -1, 3, 40)
    h.wait(30)
    shot("rate_detent", "rate touched: its value tagged top right, its description at the foot (once)")
    h.fine(2, 1, 5, then=lambda: shot("fine", "push + turn: fine steps, more digits, the vernier dot"))
    h.wait(1600)
    h.turn(0, 1, 3, 90)
    shot("sample_list", "turning the sample: its list over the view, the labels stay")
    h.wait(1600)
    h.push(0, hold=700)  # long push on bufNum: the sample view stays
    h.wait(1700)
    shot("pinned", "long push: the view pinned (Shift alone: off)")
    h.shift_tap()
    h.wait(1600)
    # synth filter+env: XY and envelope
    h.shift_pick(5)
    h.turn(0, -1, 45, 25)
    h.turn(4, 1, 30, 25)
    h.turn(5, 1, 18, 25)
    shot("filter_xy", "synth filter+env: the morph's XY with the four slots")
    h.shift_pick(5, 13)
    h.turn(5, -1, 25, 25)
    shot("envelope", "synth filter+env page 2: envelope 2's decay, shaded")
    h.wait(1600)
    # assign: long push on LFO 1's first slot, then the cutoff on the filter page
    h.shift_pick(6)
    h.push(8, hold=700)
    h.wait(100)
    shot("assign_start", "long push on an LFO 1 slot: assign")
    h.shift_pick(5)
    h.turn(0, 1, 18, 40)
    h.turn(4, -1, 10, 40)
    h.wait(60)
    shot("assign_cutoff", "assign: turning cutoff and morph X sets LFO 1's amounts")
    h.shift_tap()
    h.wait(1700)
    shot("mod_band", "back: the reach of the modulation (pale) and its dot")
    # the LFO view and the pulse
    h.shift_pick(6)
    h.turn(0, 1, 40, 25)
    h.turn(1, -1, 25, 30)
    h.wait(300)
    shot("lfo", "synth mod: LFO 1's shape, its phase; the rate ring pulses with it")
    # harmony: the voices
    h.shift_pick(3)
    h.wait(9000)
    shot("harmony", "harmony: the voices chord by chord (the next one dotted), the bass below")
    h.turn(12, 1, 3, 90)
    shot("scale_list", "harmony: the scale, a list")
    h.wait(1700)
    # routes: the matrix
    h.shift_pick(7)
    h.wait(1600)
    shot("routes", "synth routes: a lane a route (its knobs' row): the source, its signal live, the amount, the destination")
    h.turn(2, 1, 12, 40)
    h.wait(60)
    shot("route_touched", "a route's amount touched: inverted in its lane")
    h.turn(6, 1, 30, 30)
    h.turn(10, -1, 40, 30)
    h.wait(4000)
    shot("routes_live", "routes live: env2 on each chord, lfo1 onto pitch, lfo2 upside down onto aPos")
    h.shift_pick(7, 15)
    h.turn(0, 1, 1, 40)
    h.turn(1, 1, 47, 40)
    h.turn(2, 1, 14, 30)
    h.wait(1600)
    shot("system_routes", "system routes (page 4): lfo1 onto the reverb's decay (rvDecay)")
    # cutter
    h.shift_pick(8)
    h.turn(1, 1, 6, 60)
    h.wait(1900)
    shot("cutter", "cutter: the bar's hits (accents tall, cuts short), the step")
    # reverb: the plate
    h.shift_pick(9)
    h.turn(12, 1, 40, 20)
    h.turn(1, 1, 30, 30)
    h.wait(2400)
    shot("plate", "reverb: the plate's junctions where the rails' lengths put them; hits running, fading")
    h.turn(9, 1, 50, 20)
    h.wait(2400)
    shot("plate_shimmer", "the shimmer up: climbers from the pickups")
    # oscillator A's table
    h.shift_pick(4)
    h.turn(7, 1, 40, 25)
    shot("table", "synth osc A: the frame at the table position")
    # Shift's page: notes flash
    sim.input({"t": "shift", "down": 1})
    h.wait(1000)
    shot("shift_page", "Shift held: instruments, their rings flash with the notes")
    sim.input({"t": "shift", "down": 0})
    h.wait(100)

    sheet = os.path.join(out_dir, "sheet.png")
    subprocess.run(["magick", "montage"] + shots + ["-tile", "4x", "-geometry", "+6+6", "-background", "#0b0c0e", sheet],
                   check=True)
    print(sheet)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("port", nargs="?", type=int, default=8716)
    ap.add_argument("--card", help="a copy of the SD card: its samples and tables in the views")
    ap.add_argument("--png", metavar="DIR", help="scripted scenes as pictures, and a sheet")
    ap.add_argument("--board", choices=("py", "c"), default="py",
                    help="py: the stand-in (this file's Board); c: the board's own E16 layer, fw/e16.c, built for "
                         "the PC (host/e16_board_pc.c around it)")
    ap.add_argument("--onsets", default="flux",
                    help="whose transients the sample view shows: flux (what host/prepare_sd.cpp writes to "
                         "the card) or flux+kick (a candidate, host/onset_lab.py); the page can switch")
    a = ap.parse_args()
    if a.png:
        return scenes(a.png, a.card, a.board)
    sim = Sim(a.card, board=a.board)
    if a.onsets != "board":
        with sim.lock:
            sim.board.set_detector(a.onsets)
    page = os.path.join(ROOT, "host", "e16_sim.html")

    polled = {"at": None, "quiet": False}  # when a page last asked for the state

    def loop():
        while True:
            try:
                sim.tick()
            except Exception:  # a stand-in bug: say so, keep the E16 running
                traceback.print_exc()
                time.sleep(0.5)
            at = polled["at"]
            if at and not polled["quiet"] and time.monotonic() - at > 3:
                polled["quiet"] = True  # the page went away: say when, and what came before
                print(f"{time.strftime('%H:%M:%S')} the page stopped asking for the state "
                      f"(last at {time.strftime('%H:%M:%S', time.localtime(time.time() - (time.monotonic() - at)))}); "
                      f"its last moves: {[f'{t} {json.dumps(e)}' for t, e in sim.moves[-8:]]}; "
                      f"the E16's last messages: {sim.log[-6:]}", flush=True)
            time.sleep(0.002)

    threading.Thread(target=loop, daemon=True).start()

    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, body, ctype):
            try:
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass  # the page went (reloaded, closed) while its request was answered

        def do_GET(self):
            if self.path.startswith("/state"):
                if polled["quiet"]:
                    print(f"{time.strftime('%H:%M:%S')} a page is asking again", flush=True)
                polled["at"], polled["quiet"] = time.monotonic(), False
                self.reply(json.dumps(sim.state()).encode(), "application/json")
            elif self.path.startswith("/debug"):
                self.reply(json.dumps(sim.debug()).encode(), "application/json")
            else:
                with open(page, "rb") as f:
                    self.reply(f.read(), "text/html; charset=utf-8")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            body = json.loads(self.rfile.read(n) or b"{}")
            if self.path.startswith("/log"):  # the page's own errors
                print(f"{time.strftime('%H:%M:%S')} page: {body.get('msg')} {body.get('where', '')}", flush=True)
            else:
                sim.input(body)
            self.reply(b"{}", "application/json")

    srv = http.server.ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"E16 simulator: http://127.0.0.1:{a.port}/  (ctrl-c to stop)", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
