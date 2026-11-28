#!/usr/bin/env python3
"""The E16 on the PC: our firmware's core (e16/core/ui.c), built for the PC, draws its screen and
rings in a browser page, and a stand-in for the board feeds it the E16 pages of fw/e16_layout.h
with the real names, but values of its own (nothing goes to the board).

  host/e16_sim.py [port]          default 8716, then open http://127.0.0.1:8716/ in Brave
  host/e16_sim.py --png out.png   a few scripted moves, then the screen and rings as a picture

In the page: the mouse wheel over an encoder turns it, a click pushes it (hold and drag up or down:
turned while pushed, the coarse steps), the Shift key (or the round button) is Shift: the
instruments, keep / undo and the pages are there, pick one with a click while it's held.
"""
import ctypes
import http.server
import json
import math
import os
import re
import subprocess
import sys
import threading
import time

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "host"))
import twister_layout as tl  # noqa: E402

BUILD = os.path.join(ROOT, "build", "e16_sim")
SX = [0xF0, 0x7D, 0x43, 0x4C]
HELLO, PAGE, CTRL, VALUE, DESC, NOTE, CONFIG, BEAT = 1, 2, 3, 4, 5, 6, 7, 8
F_ON, F_BIPOLAR = 1, 2
STYLE = {"PITCH": 1, "VOLUME": 2, "TIME": 3}  # dim, blink, breathe (as on the Twister)


def build_core():
    os.makedirs(BUILD, exist_ok=True)
    so = os.path.join(BUILD, "libui.so")
    src = os.path.join(ROOT, "e16", "core", "ui.c")
    deps = [src, os.path.join(ROOT, "e16", "core", "ui.h"), os.path.join(ROOT, "e16", "proto.h")]
    if not os.path.exists(so) or any(os.path.getmtime(d) > os.path.getmtime(so) for d in deps):
        subprocess.run(["gcc", "-O1", "-Wall", "-Wextra", "-Wno-unused-parameter", "-shared", "-fPIC",
                        "-I", os.path.join(ROOT, "deps", "E16-SDK", "examples", "common"), "-o", so, src], check=True)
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
    return lib


# ---- the E16 pages, from the firmware's table ----

def e16_layouts():
    src = tl.read("fw/e16_layout.h")
    src = re.sub(r"\bE_(LFO|ROUTE)\(", r"\1(", src)
    src = re.sub(r"static const struct ctl E_(\w+)\[E16_NCTL\]", r"static const struct ctl L_\1[NENC]", src)
    lays = tl.layouts(src)
    m = re.search(r"g_e16_inst\[\]\s*=\s*\{(.*?)\};", src, re.S)
    insts = [(n, int(r), int(g), int(b), int(v), "L_" + l) for n, r, g, b, v, l in
             re.findall(r'\{"([^"]+)",\s*(\d+),\s*(\d+),\s*(\d+),\s*(\d+),\s*E_(\w+)\}', m.group(1))]
    return lays, insts


def synth_defaults():
    out = {}
    for m in re.finditer(r"SY\(\s*(\w+)\s*,\s*(\w+)\s*,\s*(SK_\w+)\s*,\s*([-\d.e]+)\s*,\s*([-\d.e]+)\s*,\s*([-\d.e]+)",
                         tl.read("include/synth_params.h")):
        out[m.group(1)] = float(m.group(6))
    return out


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
    # cut the longest word until it fits, digits stay
    sq = list(sq)
    while sum(map(len, sq)) > n:
        k = max((j for j in range(len(sq)) if not sq[j].isdigit()), key=lambda j: len(sq[j]), default=0)
        if len(sq[k]) <= 1:
            break
        sq[k] = sq[k][:-1]
    return "".join(sq)[:n]


def grid_label(name):
    """the grid's label: the prefix the page already says (harm, lfo1, mod1, oscillator a / b) left out"""
    n = re.sub(r"^(harm|lfo\d|mod\d|[ab])(?=[A-Z])", "", name)
    return short(n[:1].lower() + n[1:])


def display_name(name):
    """the big line's name: the category the page already says left out (harm, oscillator a / b),
    words apart: harmTrig -> trig, lfo2Rate -> lfo2 rate, aWarpAmt -> warp amt"""
    if " " in name:
        return name[:20]
    n = re.sub(r"^(harm|[ab])(?=[A-Z])", "", name)
    words = re.findall(r"[A-Z]?[a-z]+\d*|[A-Z]+\d*(?![a-z])|\d+", n) or [n]
    return " ".join(w if len(w) == 1 else w.lower() for w in words)[:20]


def fmt(x):
    a = abs(x)
    if a >= 100 or x == int(x):
        return str(int(round(x)))
    if a >= 10:
        return f"{x:.1f}"
    return f"{x:.2f}"


NOTES = ["C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"]
SHAPES = ["sine", "tri", "saw dn", "saw up", "square", "S&H"]


def lists():
    """the firmware's names for @warp @src @dst @scale @tuning"""
    w = re.search(r'static const char\* n\[\] = \{(.*?)\};', tl.read("model/synth_warp.h"), re.S).group(1)
    sh = tl.read("include/synth_params.h")
    src = re.findall(r"S\(\w+, (\w+)\)", re.search(r"#define SYNTH_SOURCES\(S\)(.*?)\n#define", sh, re.S).group(1))
    dst = ["none"] + re.findall(r"\d+ (\w+)", re.search(r"mod destinations.*?order:(.*?)\*/", sh, re.S).group(1))
    sc = tl.read("fw/scales.c")
    tab = lambda var: re.findall(r'^\s*\{"([^"]+)"', re.search(var + r"\[\]\s*=\s*\{(.*?)\n\};", sc, re.S).group(1), re.M)
    return {"warp": re.findall(r'"([^"]*)"', w), "src": src, "dst": dst, "scale": tab("g_scales"),
            "tuning": tab("g_tunings"), "note": NOTES}


def param_info():
    """include/param_info.txt: [(kind, name regex, format, sim range, description)]"""
    out = []
    for line in tl.read("include/param_info.txt").splitlines():
        m = re.match(r"^([SVRC])\s+(\S+)\s+(\{[^}]*\}|\S+)\s*(\[[^\]]*\])?\s*(.*)$", line)
        if not m:
            continue
        k, name, f, rng, desc = m.groups()
        rx = "^" + re.escape(name).replace("\\?", "[ab]").replace("\\#", r"\d") + "$"
        sim = None
        if rng and rng.strip("[] "):
            parts = rng.strip("[]").split()
            nums = [float(x) for x in parts if x not in ("..", "lin", "exp", "cube")]
            sim = (nums, parts[-1] if parts[-1] in ("lin", "exp", "cube") else "lin")
        out.append((k, re.compile(rx), f, sim, desc))
    return out


def unit_text(f, x, L):
    """a natural value as the format says: the same rule for every parameter"""
    if f.startswith("{"):
        ch = f.strip("{}").split(",")
        return ch[max(0, min(len(ch) - 1, int(round(x))))]
    if f.startswith("@"):
        if f == "@shape":
            k = max(0.0, min(5.0, x))
            lo = int(k)
            return SHAPES[lo] if k - lo < 0.05 or lo == 5 else f"{SHAPES[lo]}>{SHAPES[lo + 1]}" if k - lo < 0.95 else SHAPES[lo + 1]
        names = L[f[1:]]
        return names[max(0, min(len(names) - 1, int(round(x))))]
    sg = lambda v, d=0: (f"{v:+.{d}f}" if abs(v) > 1e-9 else f"{0:.{d}f}")
    if f == "on/off":
        return "on" if x >= 0.5 else "off"
    if f == "%":
        return f"{x * 100:.0f}"
    if f == "+-%":
        return sg(x * 100)
    if f == "n":
        return str(int(round(x)))
    if f == "Hz":
        return f"{x / 1000:.2f}k Hz" if x >= 1000 else f"{x:.0f} Hz" if x >= 100 else f"{x:.1f} Hz" if x >= 10 else f"{x:.2f} Hz"
    if f == "s":
        return f"{x:.2f} s" if x >= 1 else f"{x * 1000:.0f} ms" if x >= 0.01 else f"{x * 1000:.1f} ms"
    if f == "st":
        return sg(x, 0 if abs(x - round(x)) < 0.05 else 1) + " st"
    if f == "ct":
        return sg(x) + " ct"
    if f == "oct":
        return sg(x, 0 if abs(x - round(x)) < 0.05 else 1) + " oct"
    if f == "x":
        return f"{x:.2f}x"
    if f == "dB":
        if x <= -40:
            return "-inf dB"
        return sg(x, 1) + " dB"
    if f == "q":
        return f"Q {x:.2f}"
    if f == "bars":
        return f"{x:.0f} bars" if x >= 2 else f"{x:.2f} bar" if x != 1 else "1 bar"
    return fmt(x)


class Control:
    """one control as the stand-in keeps it: the natural value, its text by include/param_info.txt"""

    def __init__(self, c, voice, sp, sd, mt, rk, tys, info, L):
        self.c, self.L = c, L
        lab = tl.label(c, voice, sp, mt, rk)
        self.on = lab is not None
        self.name, note = lab if lab else ("", "")
        self.steps, self.bipolar, self.kind, self.sim = 0, False, None, None
        k = c[0] if c else None
        self.key = (k, c[1], c[2] if k == "VS" else voice if k == "V" else None) if c else None
        ty = tys.get(("V" if k == "VS" else k, c[1])) if c else None
        self.style = STYLE.get(ty, 0)
        self.pos, self.fmt, self.desc = 0.0, "%", ""
        if not self.on:
            return
        kind = {"S": "S", "V": "V", "VS": "V", "R": "R", "C": "C"}[k]
        look = sp[c[1]][0] if k == "S" else mt.get(c[1], c[1].lower()) if kind == "V" else \
            rk.get(c[1], c[1].lower()) if k == "R" else str(c[1])
        for ik, rx, f, sim, desc in info:
            if ik == kind and rx.match(look):
                self.fmt, self.sim, self.desc = f, sim, desc
                break
        if k == "S":
            name, skind, lo, hi = sp[c[1]]
            self.kind, self.lo, self.hi = skind, lo, hi
            if skind == "SK_INT":
                self.steps = int(hi - lo) + 1
            self.bipolar = skind != "SK_INT" and lo < 0 < hi
            if self.fmt == "dB":  # the synth's volume is a gain: 0 dB at 1
                self.bipolar = False
            self.pos = self.unnatural(sd.get(c[1], lo))
        else:
            nchoice = len(self.fmt.strip("{}").split(",")) if self.fmt.startswith("{") else 2 if self.fmt == "on/off" else 0
            if nchoice:
                self.steps = nchoice
            elif self.sim and self.fmt in ("n", "bars") and self.sim[1] == "lin":
                self.steps = int(self.sim[0][-1] - self.sim[0][0]) + 1
            if self.sim and len(self.sim[0]) == 3:
                self.bipolar, self.pos = True, 0.5
        if k == "S" and self.fmt.startswith("@") and self.fmt[1:] in L:  # the list's own length
            self.steps = min(self.steps, len(L[self.fmt[1:]])) if self.steps else 0
        self.count = self.steps  # whole values: a detent each (the ring shows sections up to 16)
        if self.steps > 127:
            self.steps = 0

    def natural(self, k):
        if self.count and not self.kind and not self.sim:
            return round(k * (self.count - 1))
        if self.kind:
            lo, hi = self.lo, self.hi
            if self.kind == "SK_EXP" and lo > 0:
                return lo * (hi / lo) ** k
            if self.kind == "SK_CUBE":
                return lo + (hi - lo) * k ** 3
            if self.kind == "SK_INT":
                n = self.count if getattr(self, "count", 0) else int(hi - lo) + 1
                return lo + round(k * (n - 1))
            return lo + k * (hi - lo)
        if self.steps and not self.sim:
            return round(k * (self.steps - 1))
        if not self.sim:
            return k
        nums, curve = self.sim
        if len(nums) == 3:
            lo, mid, hi = nums
            return lo + (mid - lo) * k * 2 if k < 0.5 else mid + (hi - mid) * (k - 0.5) * 2
        lo, hi = nums
        if curve == "exp" and lo > 0:
            return lo * (hi / lo) ** k
        if curve == "cube":
            return lo + (hi - lo) * k ** 3
        return round(lo + k * (hi - lo)) if self.steps else lo + k * (hi - lo)

    def unnatural(self, x):
        lo, hi = self.lo, self.hi
        if hi == lo:
            return 0.0
        if self.kind == "SK_EXP" and lo > 0 and x > 0:
            return math.log(x / lo) / math.log(hi / lo)
        k = (x - lo) / (hi - lo)
        if self.kind == "SK_CUBE":
            return max(k, 0) ** (1 / 3)
        return min(max(k, 0.0), 1.0)

    def turn(self, d, coarse):
        if self.count:
            n = self.count
            st = round(self.pos * (n - 1)) + (d * 4 if coarse else d)
            self.pos = min(max(st, 0), n - 1) / (n - 1)
        else:
            self.pos = min(max(self.pos + d / (64 if coarse else 512), 0.0), 1.0)

    def v14(self):
        return int(round(self.pos * 16383))

    def text(self):
        x = self.natural(self.pos)
        if self.fmt == "dB" and self.kind:  # a gain
            x = 20 * math.log10(x) if x > 0.01 else -99
        return unit_text(self.fmt, x, self.L)[:12]


class Board:
    """the stand-in: pages, Shift's page, values"""

    def __init__(self, send):
        self.send = send
        self.lays, self.insts = e16_layouts()
        sp, sd = tl.synth_params(), synth_defaults()
        mt, rk = tl.names("mm_target_names"), tl.names("rk_names")
        tys = tl.types(tl.read("fw/twister.c"))
        info, L = param_info(), lists()
        self.ctl = {}  # key -> Control, shared where a parameter is shared
        self.pages = []  # per instrument: list of pages, each 16 Controls
        for name, r, g, b, voice, lay in self.insts:
            v = voice if lay == "L_VOICE" else name
            cs = []
            for c in self.lays[lay]:
                ctl = Control(c, v, sp, sd, mt, rk, tys, info, L)
                if ctl.on:
                    ctl = self.ctl.setdefault(ctl.key, ctl)
                cs.append(ctl)
            pages = [cs[16 * p:16 * p + 16] for p in range(4)]
            self.pages.append([p for p in pages if any(c.on for c in p)])
        self.inst, self.page, self.pressed, self.shift = 0, 0, set(), False

    def sx(self, cmd, data):
        self.send(SX + [cmd] + data + [0xF7])

    @staticmethod
    def s(text, n):
        b = text.encode("ascii", "replace")[:n]
        return [len(b)] + list(b)

    def hello(self):
        self.sx(HELLO, [1])

    def ctl_msgs(self, pg, i, c, rgb, label=None, name=None):
        if not c.on:
            return
        flags = F_ON | (F_BIPOLAR if c.bipolar else 0)
        self.sx(CTRL, [pg, i, flags, c.steps, c.style] + list(rgb) + self.s(label or grid_label(c.name), 6) +
                self.s(name or display_name(c.name), 20))
        self.sx(VALUE, [pg, i, c.v14() >> 7, c.v14() & 127] + self.s(c.text(), 12))
        if c.desc:
            self.sx(DESC, [pg, i] + self.s(c.desc, 120))

    def send_page(self):
        name, r, g, b = self.insts[self.inst][:4]
        pages = self.pages[self.inst]
        self.sx(PAGE, [0, r, g, b] + self.s(f"{name}  {self.page + 1}/{len(pages)}", 25))
        for i, c in enumerate(pages[self.page]):
            self.ctl_msgs(0, i, c, (r, g, b))
        self.send_shift_page()

    SHIFT = {0: 0, 1: 1, 2: 2, 4: 3, 5: 4, 6: 5, 7: 6, 8: 7, 9: 8}  # encoder -> instrument

    def send_shift_page(self):
        self.sx(PAGE, [1, 90, 90, 90] + self.s("instrument  keep/undo  page", 25))
        for enc, k in self.SHIFT.items():
            name, r, g, b = self.insts[k][:4]
            cur = 16383 if k == self.inst else 0
            self.sx(CTRL, [1, enc, F_ON, 2, 0, r, g, b] + self.s(short(name.replace("synth ", "")), 6) + self.s(name, 20))
            self.sx(VALUE, [1, enc, cur >> 7, cur & 127] + self.s("playing" if cur else "", 12))
        for enc, lab in ((10, "keep"), (11, "undo")):
            self.sx(CTRL, [1, enc, F_ON, 2, 0, 127, 127, 127] + self.s(lab, 6) + self.s(f"synth patch: {lab}", 20))
            self.sx(VALUE, [1, enc, 0, 0] + self.s("push", 12))
        name, r, g, b = self.insts[self.inst][:4]
        for p in range(len(self.pages[self.inst])):
            cur = 16383 if p == self.page else 0
            self.sx(CTRL, [1, 12 + p, F_ON, 2, 0, r, g, b] + self.s(f"page {p + 1}", 6) + self.s(f"{name} page {p + 1}", 20))
            self.sx(VALUE, [1, 12 + p, cur >> 7, cur & 127] + self.s("showing" if cur else "", 12))

    def send_all(self):
        self.sx(CONFIG, [80, 2, 15])
        self.send_page()

    def from_e16(self, m):
        if m[:4] == SX and len(m) > 5 and m[4] == 0x41:
            self.send_all()
            return
        if len(m) != 3:
            return
        st, d1, d2 = m
        if st == 0xB0 and d1 < 16 and not self.shift:
            c = self.pages[self.inst][self.page][d1]
            if c.on:
                c.turn(d2 - 64, d1 in self.pressed)
                self.sx(VALUE, [0, d1, c.v14() >> 7, c.v14() & 127] + self.s(c.text(), 12))
        elif st in (0x90, 0x80):
            down = st == 0x90 and d2 > 0
            if d1 == 16:
                self.shift = down
            elif down:
                self.pressed.add(d1)
                if self.shift:
                    self.pick(d1)
            else:
                self.pressed.discard(d1)

    def pick(self, enc):
        if enc in self.SHIFT:
            self.inst, self.page = self.SHIFT[enc], 0
            self.send_page()
        elif enc in (10, 11):
            self.sx(NOTE, [15] + self.s("kept over preset A (stand-in)" if enc == 10 else "undone (stand-in)", 25))
        elif 12 <= enc < 12 + len(self.pages[self.inst]):
            self.page = enc - 12
            self.send_page()


class Sim:
    def __init__(self):
        self.lib = build_core()
        self.lock = threading.Lock()
        self.out = []
        self.t0 = time.monotonic()
        self.cb = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.POINTER(ctypes.c_uint8), ctypes.c_int)(self._send)
        self.lib.ui_init(self.cb)
        self.board = Board(self.to_e16)
        self.log = []
        self.lib.ui_usb(1, self.ms())
        self.board.hello()

    def ms(self):
        return int((time.monotonic() - self.t0) * 1000) & 0xFFFFFFFF

    def _send(self, p, n):  # the E16 sends: kept until ui_tick is done
        self.out.append(bytes(p[:n]))
        return 1

    def to_e16(self, msg):
        buf = (ctypes.c_uint8 * len(msg))(*msg)
        self.lib.ui_rx(buf, len(msg), self.ms())

    def tick(self):
        with self.lock:
            self.lib.ui_tick(self.ms())
            out, self.out = self.out, []
            for m in out:
                self.log = (self.log + [" ".join(f"{b:02X}" for b in m)])[-8:]
                self.board.from_e16(list(m))

    def beat(self):
        with self.lock:
            self.board.sx(BEAT, [])

    def state(self):
        with self.lock:
            fb, leds = (ctypes.c_uint8 * 1024)(), (ctypes.c_uint8 * 768)()
            self.lib.ui_screen(fb, self.ms())
            self.lib.ui_leds(leds, self.ms())
            return {"fb": bytes(fb).hex(), "leds": bytes(leds).hex(), "log": self.log}

    def input(self, ev):
        with self.lock:
            t, ms = ev.get("t"), self.ms()
            if t == "turn":
                self.lib.ui_turn(int(ev["i"]), int(ev["d"]), ms)
            elif t == "push":
                self.lib.ui_push(int(ev["i"]), int(ev["down"]), ms)
            elif t == "shift":
                self.lib.ui_shift(int(ev["down"]), ms)


def png(sim, path, scale=3):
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
    subprocess.run(["magick", ppm, path], check=True)
    os.remove(ppm)


def demo(path):
    """a few hands' moves without the browser, then the picture: host/e16_sim.py --png out.png"""
    sim = Sim()
    run = lambda n=20: [sim.tick() or time.sleep(0.002) for _ in range(n)]
    run(50)
    sim.input({"t": "shift", "down": 1}); run()
    sim.input({"t": "push", "i": 7, "down": 1}); run()   # harmony
    sim.input({"t": "push", "i": 7, "down": 0}); run()
    sim.input({"t": "shift", "down": 0}); run()
    for _ in range(3):
        sim.input({"t": "turn", "i": 1, "d": 1}); run(60)  # trig
    for _ in range(5):
        sim.input({"t": "turn", "i": 12, "d": 1}); run(60)  # scale
    for _ in range(9):
        sim.input({"t": "turn", "i": 5, "d": 1}); run(60)  # voices
    run(900)  # its line has started to scroll
    png(sim, path)
    print(path)


def main():
    if len(sys.argv) > 2 and sys.argv[1] == "--png":
        return demo(sys.argv[2])
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8716
    sim = Sim()
    page = os.path.join(ROOT, "host", "e16_sim.html")

    def loop():
        n = 0
        while True:
            sim.tick()
            n += 1
            if n % 250 == 0:  # 120 bpm
                sim.beat()
            time.sleep(0.002)

    threading.Thread(target=loop, daemon=True).start()

    class H(http.server.BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def reply(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.startswith("/state"):
                self.reply(json.dumps(sim.state()).encode(), "application/json")
            else:
                with open(page, "rb") as f:
                    self.reply(f.read(), "text/html; charset=utf-8")

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0))
            sim.input(json.loads(self.rfile.read(n) or b"{}"))
            self.reply(b"{}", "application/json")

    srv = http.server.ThreadingHTTPServer(("127.0.0.1", port), H)
    print(f"E16 simulator: http://127.0.0.1:{port}/  (ctrl-c to stop)", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
