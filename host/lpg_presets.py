#!/usr/bin/env python3
"""Synth presets 101..127 built around the low-pass gate (filter model 3, its four modes) and
the LFOs' bounce. Every preset: volume 1.5 (3/4 of the knob), a scale picked at random from the
12-tone scales with scale map on (the harmony generator's settings are not in presets, so loading
one leaves the harmony page as it is).

  host/lpg_presets.py make              the files into build/lpg_presets/ (the board's format)
  host/lpg_presets.py lab [101,105]     render each in the simulator (sim/obj_sfw, built-in tables
                                        stand in for the card's): level, clipping, the decay
  host/lpg_presets.py upload [--dry-run]
      onto the card through the board's console: autosave off, the patch dumped, each preset set
      parameter by parameter and saved ("synth save", the board's safe save), the patch set back
      and compared with the dump, autosave on; it stops at the first failed save. The bridge must
      not be running. (The console takes values in Q16 natural units: the patch goes back to the nearest
      step, which for tiny times like a 0.5 ms attack is a few microseconds off.)

On the PC instead (the way they got there: board saves failed after five): the card mounted,
build/lpg_presets/*.json copied into its /presets and compared, its filesystem checked.

Parameters a preset leaves out are their defaults (include/synth_params.h): the board writes
every preset parameter, so the upload sets them all.
"""
import argparse
import json
import math
import os
import random
import re
import subprocess
import sys
import time
import wave
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "build", "lpg_presets")
SIM = os.path.join(ROOT, "sim", "obj_sfw", "Vsynth_top")

# ---- the parameter list ------------------------------------------------------------------------


def load_params():
    txt = open(os.path.join(ROOT, "include", "synth_params.h"), encoding="utf-8").read()
    num = r"\s*(-?[\d.]+)\s*"
    p = {}
    for m in re.finditer(r"SY\(\s*(\w+)\s*,\s*(\w+)\s*,\s*(SK_\w+)\s*," + num + "," + num + "," + num + r",\s*([01])\s*\)", txt):
        _, name, kind, lo, hi, d, mod = m.groups()
        p[name] = dict(kind=kind, lo=float(lo), hi=float(hi), d=float(d), mod=mod == "1")
    dst = [n for n, v in p.items() if v["mod"]]
    src = re.search(r"#define SYNTH_SOURCES\(S\)(.*?)\n\s*#define", txt, re.S).group(1)
    srcs = [n for _, n in re.findall(r"S\((\w+),\s*(\w+)\)", src)]
    return p, dst, srcs


P, DST, SRC = load_params()


def saved(n):  # fw/synth_preset.c spr_saved()
    return n not in ("modwheel", "aftertouch", "aTable", "bTable", "aBank", "bBank") \
        and not n.startswith(("harm", "live", "preset"))


SAVED = [n for n in P if saved(n)]

# ---- the presets -------------------------------------------------------------------------------
# Natural units. Mod routes: ("source", "destination", amount); sources env1..3 lfo1..4 vel note
# rand macro1..4 modwheel aftertouch, destinations the mod parameters (cutoff, pitch, aPos ...).
# The LFOs: shape 0 sine 1 tri 2 saw down 3 saw up 4 square 5 S&H; mode 0 restart per note,
# 1 one cycle, 2 free; synced rates are cycles per beat. Bounce + = a dropped ball (bounces
# shorter and lower), - the same reversed; a bounce's height scales the shape, so a ball ends at
# the LFO's bottom (-1): routed to the cutoff of a low-pass gate, each bounce is a strike.
# LPG modes (slotNType): 0 both, 1 VCA, 2 lowpass, 3 lowpass + limiter.

# a plucked low-pass gate: the gate shuts itself (the vactrol), the amplitude envelope stays open
PLUCK = dict(env1A=0.001, env1D=1, env1S=1, env1R=0.3,
             env2A=0, env2H=0, env2D=0.04, env2S=0, env2R=0.05,
             cutoff=50, res=0.707, drive=0.1, filtKey=0.4, slot1=3, slot1Type=0, subFilt=1, noiseFilt=1)


def lfo(n, shape, rate, bounce, mode=1, sync=0, **kw):
    d = {f"lfo{n}Shape": shape, f"lfo{n}Rate": rate, f"lfo{n}Bounce": bounce, f"lfo{n}Mode": mode, f"lfo{n}Sync": sync}
    d.update({f"lfo{n}{k[0].upper()}{k[1:]}": v for k, v in kw.items()})
    return d


PRESETS = [
    # num, name, (A table, stand-in), (B table or None, stand-in), test notes, settings, mod routes
    (101, "lpg bongo", ("sine", "sine"), None, [48],
     dict(PLUCK, res=4, filtKey=0.5, cutoff=150, aLevel=0.9, env1R=0.6, fxSend=0.15, **lfo(1, 2, 1.6, 0.8)),
     [("lfo1", "cutoff", 0.45), ("vel", "cutoff", 0.08)]),
    (102, "bouncing ball", ("harmonics", "basic"), None, [60],
     dict(PLUCK, aPos=0.3, aLevel=0.85, cutoff=400, res=2, env1R=1.5, **lfo(1, 2, 0.6, 0.95)),
     [("lfo1", "cutoff", 0.5), ("vel", "cutoff", 0.06)]),
    (103, "tin rain", ("fold", "fold"), None, [64],
     dict(PLUCK, cutoff=350, res=3, slot2=3, slot2Type=1, fxSend=0.25, aLevel=0.85, env1R=1.5,
          **lfo(1, 2, 0.5, 0.9, mode=0), **lfo(2, 5, 0.5, 0.9, mode=0)),
     [("lfo1", "cutoff", 0.5), ("lfo2", "aPos", 0.5), ("lfo2", "morphX", 0.5)]),
    (104, "vactrol bass", ("saw", "saw"), None, [36],
     dict(PLUCK, mono=1, slot1Type=3, res=3, drive=0.15, cutoff=70, env2D=0.12, filtKey=0.3,
          env1D=0.6, env1S=0.3, env1R=0.15,
          subOn=1, subLevel=0.3, subOct=-1, aLevel=0.3, **lfo(3, 2, 0.25, 0.7, mode=2, sync=1)),
     [("env2", "cutoff", 0.5), ("lfo3", "drive", 0.25), ("lfo3", "cutoff", 0.15), ("vel", "cutoff", 0.06)]),
    (105, "rubber reese", ("saw", "saw"), ("big_reese", "saw"), [36],
     dict(mono=1, aUnison=4, aDetune=0.35, aBlend=0.6, aRand=1, aLevel=0.2, bOn=1, bLevel=0.15, bFine=7, bRand=1,
          slot1=3, slot1Type=2, slot2=1, slot2Type=0, cutoff=600, res=1.5, drive=0.03, morphX=0.5,
          env1A=0.004, env1R=0.2, **lfo(1, 1, 0.25, 0.8, mode=2, sync=1)),
     [("lfo1", "morphX", 0.5), ("lfo1", "cutoff", 0.15)]),
    (106, "drip", ("sine", "sine"), None, [72],
     dict(PLUCK, aOct=1, res=6, cutoff=250, aLevel=1, env1R=1.5, fxSend=0.35, **lfo(1, 2, 1, 0.9)),
     [("lfo1", "cutoff", 0.45), ("lfo1", "pitch", 0.02)]),
    (107, "bounce stab", ("saw", "saw"), ("square", "square"), [60, 63, 67],
     dict(slot1=3, slot1Type=1, cutoff=500, res=1, aLevel=0.35, bOn=1, bLevel=0.28, bFine=-8,
          env1A=0.002, env1D=0.6, env1S=0.4, env1R=0.3, fxSend=0.2, **lfo(1, 4, 0.5, 0.9, mode=0, sync=1)),
     [("lfo1", "cutoff", 0.5)]),
    (108, "bounce wobble", ("basic", "basic"), ("saw", "saw"), [36],
     dict(mono=1, aPos=0.6, aLevel=0.25, bOn=1, bOct=-1, bLevel=0.17, subOn=1, subLevel=0.25, subFilt=0,
          slot1=3, slot1Type=3, res=5, drive=0.25, cutoff=500, env1A=0.003, env1R=0.15,
          **lfo(1, 0, 1, 0.75, mode=0, sync=1)),
     [("lfo1", "cutoff", 0.35)]),
    (109, "tabla bounce", ("sine", "sine"), None, [50],
     dict(PLUCK, aWarp=11, aWarpAmt=0.3, aLevel=0.9, res=3, cutoff=120, env1R=1.2, **lfo(1, 2, 1.5, 0.85)),
     [("lfo1", "cutoff", 0.45), ("lfo1", "pitch", 0.04), ("vel", "cutoff", 0.06)]),
    (110, "formant pluck", ("formant", "basic"), None, [55],
     dict(PLUCK, slot1Type=2, res=2.5, env2D=0.15, cutoff=80, aPos=0.2, env1D=0.5, env1S=0, env1R=0.3,
          **lfo(2, 1, 0.4, 0.6)),
     [("env2", "cutoff", 0.55), ("env2", "aPos", 0.3), ("lfo2", "aPos", 0.3), ("vel", "cutoff", 0.08)]),
    (111, "kalimba", ("sine", "sine"), ("sine", "sine"), [67],
     dict(PLUCK, bOn=1, bOct=2, bSemi=7, bLevel=0, res=2, cutoff=60, env2D=0.15, filtKey=0.5, aLevel=0.9,
          env3A=0, env3D=0.08, env3S=0, env3R=0.05, fxSend=0.2, **lfo(1, 2, 3, 0.5)),
     [("env2", "cutoff", 0.55), ("env3", "bLevel", 0.4), ("lfo1", "cutoff", 0.12), ("vel", "cutoff", 0.08)]),
    (112, "ball bass", ("square", "square"), None, [36],
     dict(PLUCK, mono=1, legato=1, cutoff=300, res=2, aLevel=0.35, subOn=1, subLevel=0.4, subOct=-1,
          **lfo(1, 2, 0.5, 0.85, mode=0, sync=1)),
     [("lfo1", "cutoff", 0.4)]),
    (113, "limiter scream", ("saw", "saw"), None, [48],
     dict(mono=1, porta=0.05, slot1=3, slot1Type=3, res=7, drive=0.3, cutoff=800, aLevel=0.3,
          env1A=0.003, env1R=0.2, env2D=0.3, env2S=0.2, **lfo(1, 1, 0.5, -0.8, mode=0)),
     [("env2", "cutoff", 0.3), ("lfo1", "cutoff", 0.3)]),
    (114, "woodblock", ("sine", "sine"), None, [72],
     dict(PLUCK, aOct=1, aLevel=1, noiseOn=1, noiseLevel=0.4, res=7, cutoff=40, env2D=0.025, filtKey=0.8,
          **lfo(1, 4, 1.2, 0.7)),
     [("env2", "cutoff", 0.65), ("lfo1", "cutoff", 0.35)]),
    (115, "glass bounce", ("harmonics", "basic"), ("sine", "sine"), [72],
     dict(PLUCK, slot1Type=2, aPos=0.8, bOn=1, bOct=1, bSemi=7, bLevel=0.3, res=3, cutoff=500, fxSend=0.3,
          env1R=1.5, **lfo(1, 2, 0.35, 0.9), **lfo(2, 5, 0.35, 0.9)),
     [("lfo1", "cutoff", 0.4), ("lfo2", "aPos", 0.3)]),
    (116, "dub chord", ("saw", "saw"), ("square", "square"), [55, 58, 62],
     dict(PLUCK, slot1Type=2, aUnison=2, aLevel=0.24, bOn=1, bLevel=0.17, bUnison=2, res=5, cutoff=150,
          env2D=0.25, env1D=1.2, env1S=0.2, env1R=0.8, fxSend=0.45, **lfo(1, 0, 0.125, -0.6, mode=2, sync=1)),
     [("env2", "cutoff", 0.4), ("lfo1", "cutoff", 0.12)]),
    (117, "morph ladder", ("saw", "saw"), None, [41],
     dict(mono=1, aUnison=2, aDetune=0.2, aLevel=0.32, slot1=3, slot1Type=0, slot2=1, slot2Type=0, slot3=2,
          slot3Type=0, slot4=3, slot4Type=3, morphX=0.5, morphY=0.5, cutoff=900, res=3, env2D=0.2,
          env1A=0.003, env1R=0.2, **lfo(1, 1, 0.25, 0.8, mode=2, sync=1), **lfo(2, 0, 0.125, -0.7, mode=2, sync=1)),
     [("lfo1", "morphX", 0.5), ("lfo2", "morphY", 0.5), ("env2", "cutoff", 0.25)]),
    (118, "acid gate", ("saw", "saw"), None, [41],
     dict(mono=1, legato=1, porta=0.06, slot1=2, slot1Type=0, slot2=3, slot2Type=0, morphX=0.5, res=6,
          cutoff=400, aLevel=0.7, env1A=0.002, env1R=0.15, env2D=0.18, **lfo(1, 4, 0.5, 0.85, mode=0, sync=1)),
     [("lfo1", "morphX", 0.5), ("env2", "cutoff", 0.45)]),
    (119, "pinball", ("pwm", "pwm"), None, [64],
     dict(PLUCK, cutoff=300, res=2.5, aLevel=1, drive=0.25, env1R=1.5, slot2=3, slot2Type=2,
          **lfo(1, 2, 0.7, 0.85), **lfo(2, 5, 0.7, 0.85)),
     [("lfo1", "cutoff", 0.45), ("lfo2", "aPos", 0.6), ("lfo2", "morphX", 0.6)]),
    (120, "hoover gate", ("saw", "saw"), ("pwm", "pwm"), [48],
     dict(mono=1, legato=1, porta=0.08, aUnison=4, aDetune=0.5, aBlend=0.5, aRand=1, aLevel=0.45, bOn=1,
          bLevel=0.35, bPos=0.5, slot1=3, slot1Type=1, cutoff=900, env1A=0.004, env1R=0.25,
          env3A=0, env3D=0.15, env3S=0, **lfo(1, 4, 0.25, 0.8, mode=0, sync=1)),
     [("lfo1", "cutoff", 0.4), ("env3", "pitch", -0.05)]),
    (121, "slow bloom", ("Vox__Chorale", "basic"), ("saw", "saw"), [48, 55, 63],
     dict(aUnison=3, aLevel=1, bOn=1, bLevel=0.6, slot1=3, slot1Type=2, cutoff=1500, res=1.2,
          env1A=0.6, env1R=1.5, fxSend=0.5, **lfo(1, 1, 0.15, -0.9, mode=0)),
     [("lfo1", "cutoff", 0.2)]),
    (122, "rubber band", ("square", "square"), None, [48],
     dict(PLUCK, aWarp=5, aWarpAmt=0.4, aLevel=0.85, cutoff=250, res=2, env1R=1.2, **lfo(1, 2, 1, 0.8)),
     [("lfo1", "pitch", 0.15), ("lfo1", "cutoff", 0.35)]),
    (123, "seed rattle", ("sine", "sine"), None, [60],
     dict(PLUCK, aLevel=0.2, noiseOn=1, noiseLevel=0.5, slot1Type=1, cutoff=2000, res=1, filtKey=0, env1R=1.2,
          **lfo(1, 4, 0.8, 0.95)),
     [("lfo1", "cutoff", 0.5)]),
    (124, "vactrol lead", ("Core__Uberlead_Saw", "saw"), ("saw", "saw"), [67],
     dict(mono=1, porta=0.07, aUnison=2, aLevel=0.27, bOn=1, bLevel=0.17, bFine=7, slot1=3, slot1Type=3, res=4,
          drive=0.15, cutoff=1200, env1A=0.003, env1R=0.25, env2D=0.3, env2S=0.3,
          **lfo(1, 0, 5.5, 0, mode=0, delay=0.3), **lfo(2, 2, 0.9, 0.7)),
     [("env2", "cutoff", 0.3), ("lfo1", "pitch", 0.01), ("lfo2", "cutoff", 0.25)]),
    (125, "tumble bass", ("basic", "basic"), None, [36],
     dict(mono=1, aPos=0.35, aLevel=0.22, subOn=1, subLevel=0.22, subFilt=1, slot1=3, slot1Type=0, slot2=1,
          slot2Type=0, morphX=0.3, cutoff=350, res=2, env1A=0.003, env1R=0.2, **lfo(1, 2, 0.25, -0.9, mode=2, sync=1)),
     [("lfo1", "cutoff", 0.45)]),
    (126, "log drum", ("sine", "sine"), None, [45],
     dict(PLUCK, res=1.5, cutoff=30, aLevel=0.9, env2D=0.08, env3A=0, env3D=0.04, env3S=0, env3R=0.05, **lfo(1, 4, 3, 0.6)),
     [("env2", "cutoff", 0.65), ("env3", "pitch", 0.1), ("lfo1", "cutoff", 0.15), ("vel", "cutoff", 0.08)]),
    (127, "spring pluck", ("fold", "fold"), None, [55],
     dict(PLUCK, slot1Type=3, aPos=0.5, aLevel=1, drive=0.3, res=7.5, env2D=0.1, env1D=1.5, env1S=0, env1R=0.3,
          **lfo(1, 0, 1.2, 0.85)),
     [("env2", "cutoff", 0.55), ("lfo1", "cutoff", 0.2), ("lfo1", "pitch", 0.03)]),
]

SCALES_12 = 60  # fw/scales.c: 0..59 are 12-tone scales (60 is chromatic, then other divisions)
SEED = 20261202  # the scales' draw
REPLACE = set()  # preset numbers the upload may write over (host/gen_presets.py: 90..100)
LAB_N = 72000    # samples a lab render holds its notes
STANDIN = {"basic": 0, "saw": 1, "square": 2, "pwm": 3, "sine": 4, "fold": 5}  # the simulator's built-ins


def clean_name(s, n=33):  # spr_clean_name
    out = "".join(c if c.isalnum() or c in "_-" else "_" for c in s.lower())
    return out[: n - 1]


def build():
    rng = random.Random(SEED)
    scales = rng.sample(range(SCALES_12), len(PRESETS))
    out = []
    for (num, name, a, b, notes, settings, routes), scale in zip(PRESETS, scales):
        v = {n: P[n]["d"] for n in SAVED}
        # the modulation and the extras start empty (the defaults route env2 / lfo1 / lfo2 / modwheel)
        for i in range(1, 9):
            v[f"mod{i}Src"], v[f"mod{i}Dst"], v[f"mod{i}Amt"] = 0, 0, 0
        v.update(volume=1.5, scale=scale, tuning=0, root=0, scaleMap=1, fxSend=0.1, aPhase=0, aRand=0)
        if b:
            v["bOn"] = 1
        v.update(settings)
        if len(routes) > 8:
            raise SystemExit(f"{num}: more than 8 mod routes")
        for i, (s, d, amt) in enumerate(routes, 1):
            v[f"mod{i}Src"], v[f"mod{i}Dst"], v[f"mod{i}Amt"] = SRC.index(s), DST.index(d) + 1, amt
        for n, x in v.items():
            if n not in P:
                raise SystemExit(f"{num} {name}: no parameter {n}")
            q = P[n]
            if not q["lo"] - 1e-9 <= x <= q["hi"] + 1e-9:
                raise SystemExit(f"{num} {name}: {n} = {x} out of {q['lo']}..{q['hi']}")
        out.append(dict(num=num, name=name, a=a, b=b or ("sine", "sine"), notes=notes, params=v, scale=scale))
    return out


def fmt(x):  # spr_fmt_num: up to 6 decimals, no trailing zeros
    s = f"{x:.6f}".rstrip("0").rstrip(".")
    return "0" if s in ("-0", "") else s


def preset_json(p):
    body = ",\n".join(f'    "{n}": {fmt(p["params"][n])}' for n in SAVED)
    return ('{\n  "preset": %d,\n  "name": "%s",\n  "a_table": "%s",\n  "b_table": "%s",\n  "params": {\n%s\n  }\n}\n'
            % (p["num"], clean_name(p["name"]), p["a"][0], p["b"][0], body))


def file_of(p):
    return os.path.join(OUT, f"{p['num']:03d}_{clean_name(p['name'])}.json")


def check_tables(ps):
    lst = os.path.join(ROOT, "build", "board_tables.txt")  # console "synth tables" output, if saved
    if not os.path.exists(lst):
        return
    names = {l.split()[1] for l in open(lst, errors="replace") if re.match(r"\s+\d+ \S", l)}
    for p in ps:
        for t in (p["a"][0], p["b"][0]):
            if t not in names:
                raise SystemExit(f"{p['num']}: no table {t} on the card")


def cmd_make(a):
    ps = build()
    check_tables(ps)
    os.makedirs(OUT, exist_ok=True)
    for p in ps:
        open(file_of(p), "w").write(preset_json(p))
    print(f"{len(ps)} presets in {OUT}")
    for p in ps:
        print(f"  {p['num']} {p['name']:<16} scale {p['scale']:>2}  A {p['a'][0]}  B {p['b'][0] if p['b'] else '-'}")


# ---- the simulator -----------------------------------------------------------------------------


def lab_one(p):
    wav_dir = os.path.join(OUT, "lab")
    os.makedirs(wav_dir, exist_ok=True)
    env = dict(os.environ, LAB_PRESET=file_of(p), LAB_N=str(LAB_N),
               LAB_SET=f"aTable={STANDIN[p['a'][1]]},bTable={STANDIN[p['b'][1]]}",
               LAB_CHORD=",".join(str(n) for n in p["notes"]))
    # every run writes ../build/synth/fw_lab.wav and reads its ROMs from ../rtl: one directory per run
    run_dir = os.path.join(wav_dir, f"run{p['num']}")
    os.makedirs(os.path.join(run_dir, "sim"), exist_ok=True)
    if not os.path.exists(os.path.join(run_dir, "rtl")):
        os.symlink(os.path.join(ROOT, "rtl"), os.path.join(run_dir, "rtl"))
    r = subprocess.run([SIM, "lab"], cwd=os.path.join(run_dir, "sim"), env=env, capture_output=True, text=True)
    wav_path = os.path.join(run_dir, "build", "synth", "fw_lab.wav")
    if r.returncode or not os.path.exists(wav_path):
        return p, None, r.stdout[-400:] + r.stderr[-400:]
    w = wave.open(wav_path)
    raw = w.readframes(w.getnframes())
    x = [int.from_bytes(raw[i:i + 2], "little", signed=True) / 32768 for i in range(0, len(raw), 2)]
    os.replace(wav_path, os.path.join(wav_dir, f"{p['num']}.wav"))
    return p, x, ""


def cmd_lab(a):
    ps = build()
    only = {int(s) for s in a.only.split(",") if s.strip()} if a.only else None
    ps = [p for p in ps if not only or p["num"] in only]
    with ThreadPoolExecutor(max_workers=8) as ex:
        res = list(ex.map(lab_one, ps))
    win = 2400  # 50 ms
    for p, x, err in res:
        if x is None:
            print(f"{p['num']} {p['name']}: FAILED {err}")
            continue
        peak = max(abs(s) for s in x)
        clip = sum(abs(s) > 0.999 for s in x)
        rms = [math.sqrt(sum(s * s for s in x[i:i + win]) / win) for i in range(0, len(x) - win, win)]
        top = max(rms)
        db = ["%4.0f" % (20 * math.log10(r / top)) if r > top * 1e-4 else " -80" for r in rms[:30]]
        print(f"{p['num']} {p['name']:<16} peak {peak:.2f} clip {clip:5d} rms max {top:.3f} | dB per 50 ms: {' '.join(db)}")


# ---- the board ---------------------------------------------------------------------------------


class Console:
    def __init__(self):
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from ftdi_console import open_console
        self.f = open_console()
        self.read(0.3)

    def read(self, t):
        out, end = b"", time.time() + t
        while time.time() < end:
            d = self.f.read_data(4096)
            if d:
                out += d
            else:
                time.sleep(0.002)
        return out.decode(errors="replace")

    def cmd(self, line, until="smp> ", timeout=3.0):
        self.f.write_data(line.encode() + b"\r")
        out, end = "", time.time() + timeout
        while time.time() < end:
            d = self.f.read_data(4096)
            if d:
                out += d.decode(errors="replace")
                if until in out:
                    return out.replace("\r", "")
            else:
                time.sleep(0.002)
        raise SystemExit(f"no answer to {line!r}: {out!r}")

    def dump(self):
        t = self.cmd("synth dump", until="DUMP END", timeout=5)
        self.read(0.1)
        return {m.group(1): m.group(2) for m in re.finditer(r"^P (\w+) (\S+)$", t, re.M)}


def exact(s):
    """A dumped value (6 decimals) for the console, whose parser truncates to Q16: half a step
    added away from zero, so the value lands on the step it was dumped from."""
    x = float(s)
    return f"{x + math.copysign(0.5 / 65536, x):.8f}" if x else "0"


def cmd_upload(a):
    ps = build()
    c = Console()
    have = c.cmd("synth presets", until="smp> ", timeout=5)
    taken = {int(m.group(1)): m.group(2) for m in re.finditer(r"^PRESET (\d+) (\S+)", have, re.M)}
    ours = {p["num"]: clean_name(p["name"]) for p in ps}
    clash = {n: taken[n] for n in ours if n in taken and taken[n] != ours[n] and n not in REPLACE}
    if clash:
        raise SystemExit(f"these numbers hold other presets, nothing written: {clash}")
    print(f"card: {len(taken)} presets, {sum(n in taken for n in ours)} of ours already there (rewritten)")
    if a.dry_run:
        return
    st = c.cmd("state")
    if "autosave on" not in st and "autosave off" not in st:
        raise SystemExit(f"state? {st}")
    c.cmd("state off")
    before = c.dump()
    os.makedirs(OUT, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    with open(os.path.join(OUT, f"patch_before_{stamp}.txt"), "w") as fh:
        fh.writelines(f"{k} {v}\n" for k, v in before.items())
    ok = 0
    try:
        for p in ps:
            t0 = time.time()
            for o, (tname, _) in (("a", p["a"]), ("b", p["b"])):
                r = c.cmd(f"synth table {o} {tname}")
                if "TABLE ERROR" in r:
                    raise SystemExit(r)
            for n in SAVED:
                c.cmd(f"synth {n} {fmt(p['params'][n])}")
            r = c.cmd(f"synth save {p['num']} {p['name']}", until="smp> ", timeout=10)
            if f"SAVED {p['num']}" not in r:
                raise SystemExit(f"save {p['num']}: {r}")
            ok += 1
            print(f"  saved {p['num']} {p['name']} ({time.time() - t0:.1f} s)")
    finally:
        # the patch back: the preset parameters, then the tables by bank and number
        for n in SAVED:
            if n in before:
                c.cmd(f"synth {n} {exact(before[n])}")
        for n in ("aBank", "aTable", "bBank", "bTable"):
            c.cmd(f"synth {n} {before[n]}")
        after = c.dump()
        diff = {k: (before[k], after.get(k)) for k in before if after.get(k) != before[k]}
        print(f"{ok} saved; the patch set back: {len(before) - len(diff)} of {len(before)} parameters as before")
        for k, (b, x) in diff.items():
            print(f"  {k}: {b} -> {x}")
        c.cmd("state on")
        print(c.cmd("state").strip())


def main(doc=__doc__):
    ap = argparse.ArgumentParser(description=doc, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("make")
    lab = sub.add_parser("lab")
    lab.add_argument("only", nargs="?", default="")
    up = sub.add_parser("upload")
    up.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    {"make": cmd_make, "lab": cmd_lab, "upload": cmd_upload}[a.cmd](a)


if __name__ == "__main__":
    main()
