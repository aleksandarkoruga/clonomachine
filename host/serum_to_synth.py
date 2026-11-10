#!/usr/bin/env python3
"""Serum 2 presets (.SerumPreset) -> presets for this repo's wavetable synth.

  .venv/bin/python -I host/serum_to_synth.py <pack dir> <out dir> [--params FILE] [--bpm 174] [--level-law 2]

Reads every .SerumPreset under <pack dir> (the container: host/serum_preset.py) and writes
  <out>/presets/NNN_name.json   one per preset, sorted by name: the format of fw/synth_preset.h,
                                natural units, a missing parameter is its default
  <out>/tables/<name>.wav       the wavetables those presets use (embedded ones, identical ones
                                once; 2048-sample frames, 'clm ' chunk: a bank of their own on the
                                card, build/host/prepare_wt --out <card>/wavetables --first 1792 <out>/tables)
  <out>/report.md               the mapping, what each preset lost, what the pack uses
The presets and everything made from them are their authors': keep <out> out of the repository.

The synth (include/synth_params.h, parsed at run time): 3 voices, oscillators A / B (wavetable,
unison <= 4, two warps), sub, noise, one 4-slot morph filter, 3 envelopes (env 1 = amplitude),
4 LFOs, 8 mod routes, a reverb send. Serum 2 has three oscillators of five kinds, two filters,
4 envelopes, 10 LFOs, 64 routes and an effects rack: what doesn't fit is approximated or dropped
and listed in the report.

Serum 2's stored values ("plainParams", a default value is not stored) are partly display units
(seconds, cents, percent, frames 1..256) and partly the knob position (filter cutoff, levels);
the ranges and defaults below are inferred from the pack (what is stored explicitly can't be the
default) and from Serum 1 conventions. Where a curve isn't known the choice is marked "assumed".
"""
import argparse
import collections
import hashlib
import json
import math
import os
import re
import struct
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import serum_preset as sp  # noqa: E402  (read_preset, params, write_table_wav)

HERE = os.path.dirname(os.path.abspath(__file__))
BUILTINS = ("basic", "saw", "square", "pwm", "sine", "formant", "fold")
TNAME_MAX = 27   # fw/synth_preset.h SPR_TNAME - 1 (the catalogue truncates longer names)
PNAME_MAX = 39   # SPR_NAME - 1


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def clean(s, n):
    s = re.sub(r"[^a-z0-9]+", "_", s.lower()).strip("_")
    return s[:n].rstrip("_")


# ---- our synth's parameters --------------------------------------------------------------------
class Synth:
    """The SY() list of include/synth_params.h: names, knob curves, defaults, mod destinations."""

    def __init__(self, path):
        txt = open(path, encoding="utf-8").read()
        num = r"\s*(-?[\d.]+)\s*"
        self.p = collections.OrderedDict()
        for m in re.finditer(r"SY\(\s*(\w+)\s*,\s*(\w+)\s*,\s*(SK_\w+)\s*," + num + "," + num + "," + num + r",\s*([01])\s*\)", txt):
            _, name, kind, lo, hi, d, mod = m.groups()
            self.p[name] = dict(kind=kind, lo=float(lo), hi=float(hi), d=float(d), mod=mod == "1")
        self.dst = [n for n, v in self.p.items() if v["mod"]]          # mod destination i + 1
        src = re.search(r"#define SYNTH_SOURCES\(S\)(.*?)\n\s*#define", txt, re.S).group(1)
        self.src = [n for _, n in re.findall(r"S\((\w+),\s*(\w+)\)", src)]  # index = SYS_*
        for need in ("aLevel", "cutoff", "mod8Amt", "env3R", "lfo4Phase"):
            if need not in self.p:
                raise SystemExit(f"{path}: no parameter {need}")

    def knob(self, n, x):
        q = self.p[n]
        lo, hi = q["lo"], q["hi"]
        if q["kind"] == "SK_EXP":
            k = 0 if x <= lo else math.log(x / lo) / math.log(hi / lo)
        elif q["kind"] == "SK_CUBE":
            y = (x - lo) / (hi - lo)
            k = 0 if y <= 0 else y ** (1 / 3)
        else:
            k = (x - lo) / (hi - lo)
        return clamp(k, 0.0, 1.0)

    def nat(self, n, k):
        q = self.p[n]
        lo, hi, k = q["lo"], q["hi"], clamp(k, 0.0, 1.0)
        if q["kind"] == "SK_EXP":
            return lo * (hi / lo) ** k
        if q["kind"] == "SK_CUBE":
            return lo + (hi - lo) * k ** 3
        if q["kind"] == "SK_INT":
            return float(round(lo + k * (hi - lo)))
        return lo + (hi - lo) * k

    def clip(self, n, x):
        q = self.p[n]
        x = clamp(x, q["lo"], q["hi"])
        return float(round(x)) if q["kind"] == "SK_INT" else x

    def saved(self, n):
        return n in self.p and n not in ("modwheel", "aftertouch", "aTable", "bTable", "aBank", "bBank") \
            and not n.startswith(("harm", "live", "preset"))

    def dst_index(self, n):
        return self.dst.index(n) + 1

    def src_index(self, n):
        return self.src.index(n)


# ---- Serum 2: defaults and ranges ---------------------------------------------------------------
OSC_DEF = dict(kParamVolume=0.75, kParamOctave=0.0, kParamPitch=0.0, kParamFine=0.0, kParamCoarsePit=0.0,
               kParamUnison=1.0, kParamDetune=0.25, kParamDetuneWid=75.0, kParamType="kOsc_WT",
               kParamKeyZoneMin=0.0, kParamKeyZoneMax=127.0)
WT_DEF = dict(kParamTablePos=1.0, kParamRandomPhase=100.0, kParamInitialPhase=180.0, kParamWarp=0.0,
              kParamWarp2=0.0, kParamWarpMenu="", kParamWarpMenu2="")
FILT_DEF = dict(kParamEnable=0.0, kParamType="MgL12", kParamFreq=0.5, kParamReso=10.0, kParamDrive=0.0,
                kParamVar=0.0, kParamWet=100.0, kParamKeyTrack=0.0)
ENV_DEF = dict(kParamAttack=0.0005, kParamHold=0.0, kParamDecay=1.0, kParamSustain=1.0, kParamRelease=0.015)
LFO_DEF = dict(kParamBeatSync=1.0, kParamMode="Trig", kParamTriplets=0.0, kParamDotted=0.0, kParamType="",
               kParamDelay=0.0, kParamRise=0.0, kParamSmooth=0.0)
GLOBAL_DEF = dict(kParamMonoToggle=0.0, kParamLegato=0.0, kParamPortaAlways=0.0, kParamPortamentoTime=0.0,
                  kParamBendRangeUp=2.0, kParamTranspose=0.0, kParamModWheel=0.0, kParamPolyCount=8.0)
OSC_NAMES = ("A", "B", "C", "noise", "sub")

# mod destinations we understand: (module type, param) -> (kind, the knob's whole range in that
# kind's unit): a Serum amount (a fraction of the knob) times it is the change. Units: 0..1 of the
# knob, except cents and semitones.
DEST = {
    ("Oscillator", "kParamVolume"): ("level", 1.0),
    ("Oscillator", "kParamOctave"): ("semis", 96.0),        # -4..4 octaves
    ("Oscillator", "kParamPitch"): ("semis", 24.0),         # -12..12 semitones (assumed)
    ("Oscillator", "kParamCoarsePit"): ("semis", 128.0),    # -64..64 semitones (a base of -64 occurs)
    ("Oscillator", "kParamFine"): ("cents", 200.0),
    ("Oscillator", "kParamDetune"): ("detune", 1.0),
    ("Oscillator", "kParamDetuneWid"): ("blend", 1.0),
    ("WTOsc", "kParamTablePos"): ("pos", 1.0),
    ("WTOsc", "kParamWarp"): ("warp1", 1.0),
    ("WTOsc", "kParamWarp2"): ("warp2", 1.0),
    ("VoiceFilter", "kParamFreq"): ("cutoff", 1.0),
    ("VoiceFilter", "kParamReso"): ("res", 1.0),
    ("VoiceFilter", "kParamDrive"): ("drive", 1.0),
    ("VoiceFilter", "kParamVar"): ("var", 1.0),
    ("Global", "kParamMasterTuning"): ("master", 64.0),     # -32..32 st (assumed: 1.5625 % = 1 st recurs;
                                                            #  a render's sweep fits it)
}


def src_kind(s):
    """Serum 2 mod source id -> (kind, index). Inferred from the pack: 2-5 the envelopes (the
    routes from 3 to pitch go with short decays of Env 2), 6-15 the LFOs (LFO 1 in envelope mode
    on pitch, LFO 3 as the source of a route whose rate a macro moves), 25-32 the 8 macros; 1 (the
    mod wheel), 16 (velocity) and 17 (note) are assumed."""
    if s == 1:
        return "modwheel", 0
    if 2 <= s <= 5:
        return "env", s - 2
    if 6 <= s <= 15:
        return "lfo", s - 6
    if s == 16:
        return "vel", 0
    if s == 17:
        return "note", 0
    if 25 <= s <= 32:
        return "macro", s - 25
    return "unknown", s


SERUM_FC_LO, SERUM_FC_HI = 8.176, 22050.0   # cutoff knob: exponential, MIDI note 0 .. Nyquist (50 % = 425 Hz)


def serum_cutoff_hz(x):
    return SERUM_FC_LO * (SERUM_FC_HI / SERUM_FC_LO) ** clamp(x, 0.0, 1.0)


# Serum 2 filter types -> (model, SVF type, second slot's SVF type for the morphing "multi" ones, note)
#   model 0 clean SVF, 1 Moog ladder, 2 TB-303; SVF type 0 LP 1 BP 2 HP 3 notch
FILTERS = {
    "MgL6": (1, 0, None, "MG low 6 dB -> Moog ladder 24 dB"), "MgL12": (1, 0, None, "MG low 12 dB -> Moog ladder 24 dB"),
    "MgL18": (1, 0, None, "MG low 18 dB -> Moog ladder 24 dB"), "MgL24": (1, 0, None, ""),
    "DirtyMg": (1, 0, None, "dirty MG -> Moog ladder"), "LadderAcid": (2, 0, None, ""),
    "L6": (0, 0, None, "low 6 dB -> SVF low-pass 12 dB"), "L12": (0, 0, None, ""), "LP12": (0, 0, None, ""),
    "L18": (1, 0, None, "low 18 dB -> Moog ladder 24 dB"), "L24": (1, 0, None, "low 24 dB -> Moog ladder"),
    "H6": (0, 2, None, "high 6 dB -> SVF 12 dB"), "H12": (0, 2, None, ""), "HP12": (0, 2, None, ""),
    "H18": (0, 2, None, "high 18 dB -> SVF high-pass 12 dB"), "H24": (0, 2, None, "high 24 dB -> SVF high-pass 12 dB"),
    "B12": (0, 1, None, ""), "BP12": (0, 1, None, ""), "B24": (0, 1, None, "band 24 dB -> SVF band-pass 12 dB"),
    "N12": (0, 3, None, ""), "N24": (0, 3, None, "notch 24 -> 12 dB"), "BandReject": (0, 3, None, "band reject -> SVF notch"),
    "LH12": (0, 0, 2, ""), "LB12": (0, 0, 1, ""), "LN12": (0, 0, 3, ""), "HN12": (0, 2, 3, ""),
    "BN12": (0, 1, 3, ""), "NN12": (0, 3, 3, "notch-notch -> one notch"),
    "Scream3BP": (0, 1, None, "scream band-pass -> SVF band-pass (+ drive)"),
    "FormantONE": (0, 1, None, "formant filter -> SVF band-pass"), "FormantTWB": (0, 1, None, "formant filter -> SVF band-pass"),
    "Exp": (0, 0, None, "Exp filter -> SVF low-pass (assumed)"), "ADD_BASS": (0, 0, None, "add-bass -> SVF low-pass"),
}
NOT_A_FILTER = ("Diffuser", "Phase24N", "Phase24P", "Phase36N", "Phase36P", "Reverb1", "RM", "RMT", "SNH1")

# Serum 2 warp menu -> (our warp index, needs another oscillator: 0 no / 1 the 1st other / 2 the 2nd)
# (model/synth_warp.h: 1 sync 3 bend+ 4 bend- 5 bend+- 6 pwm 7 asym+ 8 asym- 9 asym+- 10 flip
#  11 mirror 12 quantize 13 odd/even 14 fm(other) 15 fm sub 16 fm noise 17 am 18 rm 19 thru-zero fm)
WARPS = {
    "kSync": (1, 0), "kSyncWin": (2, 0), "kBendPos": (3, 0), "kBendNeg": (4, 0), "kBendPosNeg": (5, 0),
    "kPWM": (6, 0), "kASYMPos": (7, 0), "kASYMNeg": (8, 0), "kASYMPosNeg": (9, 0), "kFlip": (10, 0),
    "kMirror": (11, 0), "kQuantize": (12, 0), "kEvenOdd": (13, 0),
    "kFM_OSC": (14, 1), "kFM_OSC2": (14, 2), "kPD_OSC": (14, 1), "kPD_OSC2": (14, 2),   # PD = our FM (phase mod)
    "kFMX_OSC": (19, 1), "kFMX_OSC2": (19, 2),                                           # assumed thru-zero
    "kFM_SUB": (15, 0), "kFM_NOISE": (16, 0), "kPD_NOISE": (16, 0),
    "kAM_OSC": (17, 1), "kAM_OSC2": (17, 2), "kRM_OSC": (18, 1), "kRM_OSC2": (18, 2),
    "kSelfPD": (3, 0),                                                                   # self PD -> bend+ (assumed)
}


# ---- the wavetable library --------------------------------------------------------------------
def path_key(p):
    return (p or "None").replace("\\", "/").lstrip("/").lower()


def table_hash(d):
    return hashlib.sha1(struct.pack(f"<{len(d)}f", *d)).hexdigest()


def fallback_table(path_or_type):
    """A built-in for a table that isn't in the pack (a factory table) or a non-wavetable oscillator:
    (name, keep the position?)."""
    n = path_key(path_or_type)
    if n in ("kosc_sample", "kosc_multisample"):
        return "basic", False   # the triangle frame (pos 1/3): a soft tone in place of a sample
    if n in ("kosc_spectral", "kosc_granular"):
        return "formant", False
    base = n.rsplit("/", 1)[-1]
    if "pwm" in base or "pulse" in base:
        return "pwm", True
    if "sqr" in base or "square" in base:
        return "square", False
    if "saw" in base:
        return "saw", False
    if "sine" in base or "sin" in base or "sub" in base:
        return "sine", False
    if any(k in base for k in ("formant", "vox", "vowel", "choir", "ooh", "addifunk", "fft", "harmonic", "spectral")) \
            or n.startswith(("spectral/", "vowel/")):
        return "formant", True
    if "fm" in base or "fold" in base:
        return "fold", True
    return "basic", True


class Tables:
    """Embedded tables of all presets, by data hash; a path seen embedded anywhere stands for that
    table in presets that only name it (Serum stores factory tables by path)."""

    def __init__(self):
        self.by_hash = {}      # hash -> dict(name, data, frames, users)
        self.by_path = {}      # path key -> hash
        self.names = set(BUILTINS)

    def add(self, so, owner):
        d = so.get("embeddedWTData") if isinstance(so, dict) else None
        if not d or len(d) < 2048:
            return None
        d = d[:len(d) // 2048 * 2048]
        h = table_hash(d)
        key = path_key(so.get("relativePathToWT"))
        if key != "none":
            self.by_path.setdefault(key, h)
        if h not in self.by_hash:
            self.by_hash[h] = dict(name=None, data=d, frames=len(d) // 2048, paths=set(), owner=owner, users=set())
        if key != "none":
            self.by_hash[h]["paths"].add(so.get("tableDisplayName") or key.rsplit("/", 1)[-1].rsplit(".", 1)[0])
        return h

    def lookup(self, so):
        d = so.get("embeddedWTData") if isinstance(so, dict) else None
        if d and len(d) >= 2048:
            return table_hash(d[:len(d) // 2048 * 2048])
        return self.by_path.get(path_key(so.get("relativePathToWT"))) if isinstance(so, dict) else None

    def name_of(self, h):
        t = self.by_hash[h]
        if t["name"] is None:
            base = clean(sorted(t["paths"])[0], TNAME_MAX) if t["paths"] else single_frame_name(t["data"]) \
                or clean(t["owner"], TNAME_MAX)
            base = re.sub(r"^[0-9_]+", "", base) or base or "table"   # the card's file names start with the number
            name, i = base, 2
            while name in self.names:
                sfx = f"_{i}"
                name, i = base[:TNAME_MAX - len(sfx)] + sfx, i + 1
            self.names.add(name)
            t["name"] = name
        return t["name"]

    def write(self, out):
        os.makedirs(out, exist_ok=True)
        n = 0
        for h, t in sorted(self.by_hash.items(), key=lambda kv: kv[1]["name"] or ""):
            if t["name"] is None or not t["users"]:
                continue
            sp.write_table_wav(os.path.join(out, t["name"] + ".wav"), t["data"])
            n += 1
        return n


def single_frame_name(d):
    """a one-frame table that is a plain shape: its name (else None)"""
    if len(d) != 2048:
        return None
    n = len(d)
    amp = []
    for h in range(1, 9):
        re_ = sum(d[i] * math.cos(2 * math.pi * h * i / n) for i in range(0, n, 4))
        im = sum(d[i] * math.sin(2 * math.pi * h * i / n) for i in range(0, n, 4))
        amp.append(math.hypot(re_, im))
    if amp[0] < 1e-6:
        return None
    r = [a / amp[0] for a in amp]

    def like(ref):
        return all(abs(x - y) < 0.04 for x, y in zip(r, ref))
    if like([1, 1 / 2, 1 / 3, 1 / 4, 1 / 5, 1 / 6, 1 / 7, 1 / 8]):
        return "single_saw"
    if like([1, 0, 1 / 3, 0, 1 / 5, 0, 1 / 7, 0]):
        return "single_square"
    if like([1, 0, 1 / 9, 0, 1 / 25, 0, 1 / 49, 0]):
        return "single_triangle"
    if like([1, 0, 0, 0, 0, 0, 0, 0]):
        return "single_sine"
    return None


# ---- LFO shapes ----------------------------------------------------------------------------------
def lfo_samples(lfo, n=128):
    """One cycle of a drawn Serum LFO, 0..1 (the stored y runs downwards: value = 1 - y)."""
    cd = lfo.get("curveData") if isinstance(lfo, dict) else None
    if not isinstance(cd, dict) or not cd.get("xVals"):
        xs, ys, cs = [0.0, 0.5, 1.0], [1.0, 0.0, 1.0], [0.5, 0.5, 0.5]   # Serum's default: a triangle from 0
    else:
        xs, ys, cs = list(cd["xVals"]), list(cd["yVals"]), list(cd.get("curveVals") or [])
    vs = [1.0 - y for y in ys]
    out = []
    for i in range(n):
        t = i / n
        j = 0
        while j + 1 < len(xs) - 1 and xs[j + 1] <= t:
            j += 1
        x0, x1 = xs[j], xs[min(j + 1, len(xs) - 1)]
        v0, v1 = vs[j], vs[min(j + 1, len(vs) - 1)]
        u = 0.0 if x1 <= x0 else clamp((t - x0) / (x1 - x0), 0.0, 1.0)
        c = cs[j] if j < len(cs) else 0.5
        u = u ** (2.0 ** ((c - 0.5) * 6.0))   # the bend: below 0.5 the change comes early (assumed)
        out.append(v0 + (v1 - v0) * u)
    return out


def our_shape(s, ph):
    ph -= math.floor(ph)
    if s == 0:
        return 0.5 - 0.5 * math.cos(2 * math.pi * ph)
    if s == 1:
        return 1.0 - abs(2 * ph - 1)
    if s == 2:
        return 1.0 - ph
    if s == 3:
        return ph
    return 1.0 if ph < 0.5 else 0.0


def fit_lfo(v, one_shot=False):
    """v (one cycle, 0..1) ~ a + b u_s(t + phase): our shape, phase, a, b and the fit's rms error.
    one_shot: from phase 0, and the end value exact (ours holds the shape's end after the cycle)."""
    n = len(v)
    best = None
    for s in range(5):
        for k in range(1 if one_shot else 8):
            ph = k / 8
            u = [our_shape(s, i / n + ph) for i in range(n)]
            if one_shot:
                ue = our_shape(s, 0.999999)
                du = [x - ue for x in u]
                suu = sum(x * x for x in du)
                b = sum(x * (y - v[-1]) for x, y in zip(du, v)) / suu if suu > 1e-9 else 0.0
                a = v[-1] - b * ue
            else:
                mu, mv = sum(u) / n, sum(v) / n
                suu = sum((x - mu) ** 2 for x in u)
                b = sum((x - mu) * (y - mv) for x, y in zip(u, v)) / suu if suu > 1e-9 else 0.0
                a = mv - b * mu
            err = math.sqrt(sum((a + b * x - y) ** 2 for x, y in zip(u, v)) / n)
            key = (round(err, 3), k != 0, s)
            if best is None or key < best[0]:
                best = (key, s, ph, a, b, err)
    _, s, ph, a, b, err = best
    return s, ph, a, b, err


# ---- one preset -----------------------------------------------------------------------------------
class Conv:
    def __init__(self, sy, tables, path, name, bpm, law):
        self.sy, self.tables, self.bpm, self.law = sy, tables, bpm, law
        _, _, self.p = sp.read_preset(path)
        self.name = name
        self.notes = []          # what was approximated / dropped (report)
        self.feat = collections.Counter()   # pack summary: features this preset has (0 / 1)
        self.cnt = collections.Counter()    # ... and how many of them (filter types, warps, effects)
        self.out = {}            # our params, natural units
        self.atab = self.btab = None
        self.lfo_map = {}        # Serum LFO index -> our LFO number
        self.lfo_info = {}       # Serum LFO index -> its fit

    # -- Serum access --
    def mod(self, key):
        v = self.p.get(key, {})
        return v if isinstance(v, dict) else {}

    def par(self, key, defaults, sub=None):
        o = self.mod(key)
        if sub:
            o = o.get(sub, {}) if isinstance(o.get(sub), dict) else {}
        d = dict(defaults)
        d.update(sp.params(o))
        return d

    def note(self, msg, feat=None):
        if msg not in self.notes:
            self.notes.append(msg)
        if feat:
            self.feat[feat] = 1

    def set(self, n, x):
        if n in self.sy.p:
            self.out[n] = self.sy.clip(n, x)

    # -- the steps --
    def run(self):
        self.read_routes()
        self.read_oscs()
        self.pick_oscs()
        self.filter()
        self.plan_routes()
        self.voice()
        self.oscillators()
        self.sub_noise()
        self.filter_params()
        self.envelopes()
        self.mod_slots()
        self.apply_offsets()
        self.levels()
        self.fx()
        self.misc_notes()
        return self.result()

    def read_routes(self):
        macros = [self.par(f"Macro{i}", dict(kParamValue=0.0)) for i in range(8)]
        self.macro_val = [clamp(m["kParamValue"] / 100.0, 0.0, 1.0) for m in macros]
        self.macro_name = [self.mod(f"Macro{i}").get("name") or f"macro {i + 1}" for i in range(8)]
        self.routes = []
        self.static = collections.defaultdict(float)   # (kind, idx) -> baked macro offset, kind units
        self.reverb_macro = 0.0
        g = self.par("Global0", GLOBAL_DEF)
        self.modwheel = clamp(g["kParamModWheel"] / 100.0, 0.0, 1.0)
        for k, v in self.p.items():
            if not (k.startswith("ModSlot") and isinstance(v, dict) and "source" in v):
                continue
            q = sp.params(v)
            amt = q.get("kParamAmount", 0.0) / 100.0
            if q.get("kParamBypass", 0.0) >= 0.5 or abs(amt) < 1e-4:
                continue
            src, aux = (list(v["source"]) + [0, 0])[:2]
            kind, idx = src_kind(src)
            if aux:
                ak, ai = src_kind(aux)
                if ak == "macro":
                    av = self.macro_val[ai]
                    amt *= (1.0 - av) if q.get("kParamAuxInverted", 0.0) >= 0.5 else av
                else:
                    self.note(f"a route's amount scaling by {ak} {ai + 1} ignored", "aux source ignored")
            mt, mid, pn = v.get("destModuleTypeString", "?"), v.get("destModuleID", 0), v.get("destModuleParamName", "?")
            r = dict(kind=kind, idx=idx, amt=amt, bip=q.get("kParamBipolar", 0.0) >= 0.5, mt=mt, mid=mid, pn=pn,
                     dest=DEST.get((mt, pn)))
            if not r["dest"] and not mt.startswith("FX") and (kind != "macro" or self.macro_val[idx] > 0):
                self.feat[f"no dest {mt}.{pn}"] = 1
            if kind == "macro":
                mv = self.macro_val[idx]
                if r["bip"]:     # "-/+" macros sit at 50 % with bipolar routes: centred (+-amount / 2)
                    mv -= 0.5
                if mt in ("FXReverb", "FXConv") and pn == "kParamWet":
                    self.reverb_macro += amt * mv * 100.0
                elif not r["dest"] and not mt.startswith("FX") and self.macro_val[idx] > 0:
                    self.note(f"macro {idx + 1} ({self.macro_name[idx]}) -> {mt}.{pn} at {self.macro_val[idx] * 100:.0f} % ignored", "macro on a parameter we lack")
                elif r["dest"]:
                    dk, span = r["dest"]
                    self.static[(dk, mid)] += amt * mv * span
                    r["baked"] = amt * mv * span
                    self.routes.append(r)
                continue
            if kind == "unknown":
                self.note(f"mod source {idx} (unknown) -> {mt}.{pn} dropped", "unknown mod source")
                continue
            self.routes.append(r)

    # Serum values with the macros baked in, kind units
    def sval(self, kind, idx, plain):
        return plain + self.static.get((kind, idx), 0.0)

    def read_oscs(self):
        self.osc = []
        for i in range(5):
            o = self.par(f"Oscillator{i}", OSC_DEF)
            on = sp.params(self.mod(f"Oscillator{i}")).get("kParamEnable", 1.0 if i == 0 else 0.0) >= 0.5
            w = self.par(f"Oscillator{i}", WT_DEF, f"WTOsc{i}") if i < 3 else {}
            so = self.mod(f"Oscillator{i}").get(f"WTOsc{i}", {}) if i < 3 else {}
            typ = o["kParamType"] if i < 3 else ("noise" if i == 3 else "sub")
            if typ == "WT":
                typ = "kOsc_WT"
            b = clamp(self.sval("level", i, o["kParamVolume"]), 0.0, 1.0)
            lr = [r for r in self.routes if r["dest"] and r["dest"][0] == "level" and r["mid"] == i and r["kind"] != "macro"]
            peak = clamp(b + sum(max(0.0, r["amt"]) for r in lr), 0.0, 1.0)
            zmin, zmax = o["kParamKeyZoneMin"], o["kParamKeyZoneMax"]
            zone = max(0.0, min(zmax, 84) - max(zmin, 36)) / 48.0 if (zmin > 0 or zmax < 127) else 1.0
            self.osc.append(dict(i=i, on=on, o=o, w=w, so=so, typ=typ, b=b, lr=lr, peak=peak, zone=zone,
                                 audible=on and peak * peak > 1e-4))
            if i == 3 and on:   # white-ish samples -> our white noise; tonal / textured ones can't be
                nm = str(self.mod("Oscillator3").get("NoiseOsc3", {}).get("relativePathToNoiseSample") or "").replace("\\", "/")
                base = nm.rsplit("/", 1)[-1]
                if nm and nm != "None" and not (re.search(r"white|noise|nz", base, re.I) or path_key(nm).startswith("analog/")):
                    self.osc[-1].update(audible=False, lr=[], tonal=base)
            if on and (zmin > 0 or zmax < 127):
                self.note(f"osc {OSC_NAMES[i]} plays keys {zmin:.0f}..{zmax:.0f} only (key zones dropped)", "key zones")

    def warp_src(self, i, menu):
        """the Serum oscillator a cross-mod warp of osc i takes, or None"""
        w = WARPS.get(menu)
        if not w or not w[1]:
            return None
        others = [j for j in range(3) if j != i]
        return others[w[1] - 1]

    def pick_oscs(self):
        cand = [o for o in self.osc[:3] if o["on"]]
        for o in cand:
            o["score"] = o["peak"] ** 2 * max(o["zone"], 0.05) * (1.0 if o["typ"] == "kOsc_WT" else 0.5)
        aud = sorted([o for o in cand if o["audible"]], key=lambda o: -o["score"])
        picked = []
        if aud:
            m = aud[0]
            picked.append(m)
            need = []
            for slot, (mk, ak) in enumerate((("kParamWarpMenu", "kParamWarp"), ("kParamWarpMenu2", "kParamWarp2")), 1):
                j = self.warp_src(m["i"], m["w"].get(mk, ""))
                if j is None or not self.osc[j]["on"]:
                    continue
                kind = "warp%d" % slot
                depth = m["w"].get(ak, 0.0) + self.static.get((kind, m["i"]), 0.0) + sum(
                    max(0.0, r["amt"]) for r in self.routes if r["dest"] and r["dest"][0] == kind and r["mid"] == m["i"]
                    and r["kind"] != "macro")
                need.append((depth, j))
            need.sort(reverse=True)
            other = [o for o in aud[1:] if o["i"] not in [j for _, j in need]]
            if need and (need[0][0] >= 0.3 or not other or other[0]["score"] < 0.25 * m["score"]):
                picked.append(self.osc[need[0][1]])
            elif len(aud) > 1:
                picked.append(aud[1])
                for d, j in need:
                    if j != aud[1]["i"]:
                        self.note(f"osc {OSC_NAMES[m['i']]}'s cross-mod from osc {OSC_NAMES[j]} (depth {d:.2f}) dropped: "
                                  f"osc {OSC_NAMES[aud[1]['i']]} sounds instead", None)
        picked.sort(key=lambda o: o["i"])
        self.map = {}          # Serum osc index -> "a" / "b"
        for o, ab in zip(picked, ("a", "b")):
            self.map[o["i"]] = ab
        for o in cand:
            if o["i"] not in self.map:
                lvl = 20 * math.log10(max(o["peak"] ** 2, 1e-6))
                self.note(f"osc {OSC_NAMES[o['i']]} dropped ({self.otype(o)}, " + (f"peak level {lvl:.0f} dB)" if o["audible"] else "silent)"),
                          "3rd oscillator dropped" if o["audible"] else None)
        for o in cand:
            if o["typ"] != "kOsc_WT":
                self.feat[f"osc kind {o['typ'][5:]}"] = 1
            else:
                for mk in ("kParamWarpMenu", "kParamWarpMenu2"):
                    if o["w"].get(mk):
                        self.cnt[f"warp {o['w'][mk]}"] += 1
        self.feat["oscillators on: %d" % len(cand)] = 1

    @staticmethod
    def otype(o):
        return "wavetable" if o["typ"] == "kOsc_WT" else o["typ"][5:].lower() + " oscillator"

    # -- filters --
    def filter(self):
        f = [self.par(f"VoiceFilter{k}", FILT_DEF) for k in range(2)]
        self.f = f
        route = [self.par(f"RoutingSlot{i}", dict(kParamRoutingDest="", kParamFilterBalance=0.0)) for i in range(7)]
        on = [x["kParamEnable"] >= 0.5 for x in f]
        # each source's filters: dest Filter (balance < 50: filter 1, else 2); filter 1's output into 2
        # when its slot (5) says Filter. Defaults: osc A into the filter, the others around it.
        f1_to_f2 = route[5]["kParamRoutingDest"] == "kRoutingDestFilter"
        self.path = {}
        for i in range(5):
            d = route[i]["kParamRoutingDest"] or ("kRoutingDestFilter" if i == 0 else "kRoutingDestMaster")
            if d != "kRoutingDestFilter":
                self.path[i] = []
                continue
            first = 1 if route[i]["kParamFilterBalance"] >= 50 else 0
            p = [first] + ([1] if first == 0 and f1_to_f2 else [])
            self.path[i] = [k for k in p if on[k]]
        # the filter to emulate: the one most of the (mapped) sound goes through, a mappable type
        weight = [0.0, 0.0]
        for o in self.osc:
            if not o["audible"]:
                continue
            w = o["peak"] ** 2 * (2.0 if o["i"] in self.map or o["i"] >= 3 else 0.3)
            for k in self.path[o["i"]]:
                weight[k] += w
        usable = [k for k in (0, 1) if on[k] and weight[k] > 0 and f[k]["kParamType"] not in NOT_A_FILTER
                  and f[k]["kParamWet"] >= 25]
        self.fmain = max(usable, key=lambda k: (weight[k], -k)) if usable else None
        for k in (0, 1):
            if not on[k]:
                continue
            t = f[k]["kParamType"]
            self.cnt[f"filter type {t}"] += 1
            if k == self.fmain:
                continue
            why = "not a filter we have" if t in NOT_A_FILTER else "mix %.0f %%" % f[k]["kParamWet"] if f[k]["kParamWet"] < 25 \
                else "not in the main signal path" if weight[k] == 0 else "one filter only"
            self.note(f"filter {k + 1} ({t}, {serum_cutoff_hz(f[k]['kParamFreq']):.0f} Hz) dropped: {why}",
                      "2nd filter dropped" if self.fmain is not None else "filter unusable")
        if self.fmain is None and any(on):
            self.feat["no usable filter"] = 1

    # -- the routes: which of Serum's modulations we keep, as what --
    def dest_param(self, r):
        """our mod destination for a route: (param name, kind, idx) or (None, reason)"""
        kind = r["dest"][0]
        mid = r["mid"]
        if kind == "level":
            if mid in self.map:
                return self.map[mid] + "Level", kind, mid
            if mid == 3:
                return ("noiseLevel", kind, mid) if not self.osc[3].get("tonal") else (None, "the noise oscillator was dropped")
            if mid == 4:
                return "subLevel", kind, mid
            return None, "its oscillator was dropped"
        if kind in ("pos", "warp1", "warp2", "detune", "blend", "cents"):
            if mid not in self.map:
                return None, "its oscillator was dropped"
            ab = self.map[mid]
            if kind in ("warp1", "warp2"):
                w = self.warp_of(mid, 1 if kind == "warp1" else 2)
                if not w:
                    return None, "its warp has no equivalent"
                return ab + ("WarpAmt" if kind == "warp1" else "Warp2Amt"), kind, mid
            return ab + {"pos": "Pos", "detune": "Detune", "blend": "Blend", "cents": "Fine"}[kind], kind, mid
        if kind in ("semis", "master"):
            return "pitch", kind, mid
        if kind in ("cutoff", "res", "drive", "var"):
            if self.fmain is None or mid != self.fmain:
                return None, "its filter isn't the one kept"
            if kind == "var":
                if self.multi is None:
                    return None, "var of a filter type without a morph"
                return "morphX", kind, mid
            return {"cutoff": "cutoff", "res": "res", "drive": "drive"}[kind], kind, mid
        return None, "no destination"

    def warp_of(self, i, slot):
        menu = self.osc[i]["w"].get("kParamWarpMenu" if slot == 1 else "kParamWarpMenu2", "")
        if not menu or menu not in WARPS:
            return None
        src = self.warp_src(i, menu)
        if src is not None and (src not in self.map or self.map[src] == self.map.get(i)):
            return None
        return WARPS[menu][0]

    def plan_routes(self):
        """Every dynamic route with a destination becomes a candidate (priority by destination);
        the amp structure first: an envelope that drives the levels of all the sound becomes env 1."""
        f = self.f[self.fmain] if self.fmain is not None else None
        self.multi = FILTERS.get(f["kParamType"], (0, 0, None, ""))[2] if f else None
        # the amp structure: what drives the levels of (nearly) all the audible, kept sources (their
        # knob at 0): an envelope or an envelope-mode LFO becomes env 1 (with Serum's Env 1); a
        # repeating LFO one route on `volume`
        srcs = [o for o in self.osc if o["audible"] and (o["i"] in self.map or o["i"] >= 3)]
        total = sum(o["peak"] ** 2 for o in srcs) or 1.0
        by_drv = collections.defaultdict(float)
        for o in srcs:
            if o["b"] < 0.25 * o["peak"]:
                rs = [r for r in o["lr"] if r["kind"] in ("env", "lfo") and r["amt"] > 0]
                if rs:
                    r = max(rs, key=lambda r: r["amt"])
                    by_drv[(r["kind"], r["idx"])] += o["peak"] ** 2
        self.amp_env = self.amp_lfo_env = self.vol_lfo = None
        if by_drv:
            (k, e), w = max(by_drv.items(), key=lambda kv: kv[1])
            if w >= 0.85 * total:
                if k == "env":
                    self.amp_env = e
                elif self.lfo_fit(e)["mode"] == "Envelope" and self.lfo_fit(e)["shape"] != 5:
                    self.amp_lfo_env = e
                else:
                    self.vol_lfo = e
                for o in srcs:
                    for r in o["lr"]:
                        if (r["kind"], r["idx"]) == (k, e) and o["b"] < 0.25 * o["peak"] and r["amt"] > 0:
                            r["folded"] = True
                rest = [OSC_NAMES[o["i"]] for o in srcs if not any(r.get("folded") for r in o["lr"])]
                if rest:
                    self.note(f"{', '.join(rest)} (not driven by {'Env' if k == 'env' else 'LFO'} {e + 1} in Serum) follow it too", None)
        self.cands = []
        for r in self.routes:
            if not r["dest"]:
                if r["mt"].startswith("FX"):
                    self.feat["routes to effects dropped"] = 1
                elif r["kind"] != "macro" and r["mt"] not in ("LFO", "Env", "LFOPointModBus", "Macro"):
                    self.note(f"{self.srcname(r)} -> {r['mt']}.{r['pn']} dropped (no destination)", "routes without destination")
                elif r["mt"] == "Macro":
                    self.note(f"{self.srcname(r)} -> macro {r['mid'] + 1} dropped", "routes without destination")
                continue
            if r["kind"] == "macro":
                continue
            dp = self.dest_param(r)
            if dp[0] is None:
                self.note(f"{self.srcname(r)} -> {r['mt']}{r['mid']}.{r['pn']} dropped: {dp[1]}", "routes without destination")
                continue
            if r["dest"][0] == "level":
                if r.get("folded"):
                    continue
                if r["kind"] == "vel":
                    self.note("velocity -> level dropped (the amp always follows velocity here)", "velocity on level")
                    continue
            pri = {"level": 100, "cutoff": 80, "semis": 70, "master": 70, "pos": 60, "warp1": 50, "warp2": 45,
                   "res": 40, "drive": 35, "var": 35, "detune": 30, "blend": 20, "cents": 25}[r["dest"][0]]
            if r["kind"] in ("vel", "note", "modwheel"):
                pri -= 15
            self.cands.append(dict(r=r, param=dp[0], kind=dp[1], idx=dp[2], pri=pri + min(abs(r["amt"]), 1.0) * 10))
        # pitch routes on one oscillator: global pitch if it is the main one, else fine (small) or none
        main = max((o for o in self.osc[:3] if o["i"] in self.map), key=lambda o: o["score"], default=None)
        keep = []
        for c in self.cands:
            r = c["r"]
            if c["kind"] == "semis":
                semis = abs(r["amt"]) * r["dest"][1]
                if main is not None and r["mid"] == main["i"]:
                    if len(self.map) > 1:
                        self.note(f"{self.srcname(r)} -> osc {OSC_NAMES[r['mid']]} pitch moves all oscillators here", "osc pitch mod -> global pitch")
                elif r["mid"] in self.map and semis <= 1.0:
                    c["param"], c["kind"] = self.map[r["mid"]] + "Fine", "semis_fine"
                else:
                    self.note(f"{self.srcname(r)} -> osc {OSC_NAMES[r['mid']]} pitch ({semis:.1f} st) dropped", "routes without destination")
                    continue
            keep.append(c)
        self.cands = sorted(keep, key=lambda c: -c["pri"])

    def srcname(self, r):
        k, i = r["kind"], r["idx"]
        if k in ("env", "lfo"):
            return f"{k.upper() if k == 'lfo' else 'Env'} {i + 1}"
        if k == "macro":
            return f"macro {i + 1} ({self.macro_name[i]})"
        return {"vel": "velocity", "note": "note", "modwheel": "mod wheel"}.get(k, k)

    # -- static parameters --
    def voice(self):
        g = self.par("Global0", GLOBAL_DEF)
        mono = g["kParamMonoToggle"] >= 0.5
        self.set("mono", 1 if mono else 0)
        self.set("legato", 1 if g["kParamLegato"] >= 0.5 else 0)
        self.set("portaAlways", 1 if g["kParamPortaAlways"] >= 0.5 else 0)
        self.set("porta", g["kParamPortamentoTime"])
        self.set("bendRange", g["kParamBendRangeUp"])
        self.transpose = g["kParamTranspose"]
        self.feat["mono" if mono else "poly"] = 1
        if g["kParamPortamentoTime"] > 0:
            self.feat["portamento"] = 1

    def oscillators(self):
        self.pitch_base = clamp(self.transpose, -12, 12)
        if self.transpose:
            self.note(f"transpose {self.transpose:+.0f} -> pitch", None)
        for i, ab in sorted(self.map.items()):
            o = self.osc[i]
            q, w = o["o"], o["w"]
            self.set(ab + "On", 1)
            # pitch: octave, semitones, coarse (continuous), fine -> our octave / semitone / cents
            tot = 12 * q["kParamOctave"] + self.sval("semis", i, q["kParamPitch"] + q["kParamCoarsePit"]) + \
                self.sval("cents", i, q["kParamFine"]) / 100.0
            semi_i = round(tot)
            cents = (tot - semi_i) * 100
            octv = round(q["kParamOctave"])
            semi = semi_i - 12 * octv
            while semi > 12:
                octv, semi = octv + 1, semi - 12
            while semi < -12:
                octv, semi = octv - 1, semi + 12
            if octv > 4 or octv < -4:
                semi += 12 * (octv - clamp(octv, -4, 4))
                octv = clamp(octv, -4, 4)
                self.note(f"osc {OSC_NAMES[i]} pitch {tot:+.2f} st out of range", None)
            self.set(ab + "Oct", octv)
            self.set(ab + "Semi", clamp(semi, -12, 12))
            self.set(ab + "Fine", cents)
            # table and position
            if o["typ"] != "kOsc_WT":
                t, keep = fallback_table(o["typ"])
                pos = 1 / 3 if t == "basic" else 0.5
                self.note(f"osc {OSC_NAMES[i]}: {self.otype(o)} -> built-in table '{t}'", "non-wavetable osc substituted")
            else:
                h = self.tables.lookup(o["so"])
                pos = clamp(self.sval("pos", i, (w["kParamTablePos"] - 1) / 255.0), 0.0, 1.0)
                if h:
                    t = self.tables.name_of(h)
                    self.tables.by_hash[h]["users"].add(self.name)
                else:
                    t, keep = fallback_table(o["so"].get("relativePathToWT"))
                    self.note(f"osc {OSC_NAMES[i]}: factory table '{o['so'].get('relativePathToWT')}' not in the pack -> built-in '{t}'",
                              "factory table substituted")
                    if not keep:
                        pos = 0.0
            if ab == "a":
                self.atab = t
            else:
                self.btab = t
            self.set(ab + "Pos", pos)
            self.set(ab + "Smooth", 1)
            # unison
            n = int(q["kParamUnison"])
            if n > 4:
                self.note(f"osc {OSC_NAMES[i]} unison {n} -> 4", "unison > 4")
            if n > 1:
                self.feat["unison > 1"] = 1
            self.set(ab + "Unison", clamp(n, 1, 4))
            if n > 1:
                self.set(ab + "Detune", clamp(self.sval("detune", i, q["kParamDetune"]), 0, 1))
                self.set(ab + "Blend", clamp(self.sval("blend", i, q["kParamDetuneWid"] / 100.0), 0, 1))
                st = sp.params(self.mod(f"Oscillator{i}"))
                if "kParamUnisonStack" in st:
                    self.note(f"osc {OSC_NAMES[i]} unison stack {st['kParamUnisonStack']} dropped", "unison stack")
                if st.get("kParamDetuneMode"):
                    self.note(f"osc {OSC_NAMES[i]} unison detune mode {st['kParamDetuneMode']} -> ours", None)
            # phase
            rph = clamp(w["kParamRandomPhase"] / 100.0, 0.0, 1.0)
            self.set(ab + "Rand", rph)
            self.set(ab + "Phase", (w["kParamInitialPhase"] % 360.0) / 360.0)
            # warps
            for slot, (mk, ak) in enumerate((("kParamWarpMenu", "kParamWarp"), ("kParamWarpMenu2", "kParamWarp2")), 1):
                menu = w.get(mk, "")
                if not menu:
                    continue
                wi = self.warp_of(i, slot)
                pn = ab + ("Warp" if slot == 1 else "Warp2")
                if wi is None:
                    why = "no equivalent" if menu not in WARPS else "its source oscillator was dropped"
                    self.note(f"osc {OSC_NAMES[i]} warp {slot} {menu} dropped ({why})", "warps dropped")
                    continue
                self.set(pn, wi)
                self.set(pn + "Amt", clamp(self.sval("warp%d" % slot, i, w.get(ak, 0.0)), 0, 1))
                if menu in ("kSelfPD", "kFMX_OSC", "kFMX_OSC2"):
                    self.note(f"osc {OSC_NAMES[i]} warp {menu} -> {['', 'sync', 'sync window', 'bend+'][wi] if wi < 4 else 'thru-zero fm'} (assumed)", None)
        if "b" not in self.map.values():
            self.set("bOn", 0)
        if "a" not in self.map.values():
            self.set("aOn", 0)

    def sub_noise(self):
        sub, nz = self.osc[4], self.osc[3]
        if sub["on"] and (sub["audible"] or any(r for r in sub["lr"])):
            self.set("subOn", 1)
            oc = round(sub["o"]["kParamOctave"])
            self.set("subOct", clamp(oc, -3, 0))
            if oc < -3 or oc > 0:
                self.note(f"sub octave {oc:+d} -> {clamp(oc, -3, 0):+d}", None)
            if abs(sub["o"]["kParamCoarsePit"]) >= 0.5:
                self.note(f"sub coarse pitch {sub['o']['kParamCoarsePit']:+.1f} st dropped", "sub pitch offset")
            shape = self.par("Oscillator4", dict(kParamShape="kSine"), "SubOsc4")["kParamShape"]
            self.set("subShape", 0 if shape == "kSine" else 1)
            if shape not in ("kSine", "kTriangle"):
                self.note(f"sub shape {shape[1:]} -> triangle", "sub shape not sine/triangle")
            self.set("subFilt", 1 if self.fmain is not None and self.fmain in self.path[4] else 0)
            self.feat["sub on"] = 1
        if nz.get("tonal"):
            self.note(f"noise oscillator dropped: its sample '{nz['tonal']}' isn't noise (ours is white)", "noise sample not white")
        elif nz["on"] and (nz["audible"] or nz["lr"]):
            self.set("noiseOn", 1)
            self.set("noiseFilt", 1 if self.fmain is not None and self.fmain in self.path[3] else 0)
            if sp.params(self.mod("Oscillator3").get("NoiseOsc3", {})).get("kParamOneShot", 0) >= 0.5:
                self.note("one-shot noise sample -> continuous noise", None)
            self.feat["noise on"] = 1

    def filter_params(self):
        if self.fmain is None:
            self.set("filtOn", 0)
            return
        f = self.f[self.fmain]
        k = self.fmain
        t = f["kParamType"]
        model, typ, typ2, why = FILTERS[t]
        if why:
            self.note(f"filter {t}: {why}", None)
        self.fmodel = model
        self.set("filtOn", 1)
        self.set("slot1", model)
        self.set("slot1Type", typ)
        self.set("slot1Oct", 0)
        if typ2 is not None:   # Serum's multi filters morph between two types: slots 1 and 2, morphX
            self.set("slot2", 0)
            self.set("slot2Type", typ2)
            self.set("slot2Oct", 0)
            self.set("morphX", clamp(self.sval("var", k, f["kParamVar"] / 100.0), 0, 1))
        else:
            self.set("morphX", 0)
        self.set("morphY", 0)
        x = clamp(self.sval("cutoff", k, f["kParamFreq"]), 0, 1)
        self.set("cutoff", self.sy.nat("cutoff", self.knob_of("cutoff", k, x)))
        self.set("res", self.sy.nat("res", self.knob_of("res", k, self.sval("res", k, f["kParamReso"] / 100.0))))
        drv = self.sval("drive", k, f["kParamDrive"] / 100.0)
        if t == "Scream3BP":
            drv = max(drv, 0.3)
        self.set("drive", self.sy.nat("drive", self.knob_of("drive", k, drv)))
        self.set("filtKey", 1.0 if f["kParamKeyTrack"] >= 0.5 else 0.0)
        if f["kParamWet"] < 95:
            self.note(f"filter mix {f['kParamWet']:.0f} % -> 100 %", "filter mix < 100 %")
        for i, ab in self.map.items():
            self.set(ab + "Filt", 1 if k in self.path[i] else 0)

    def knob_of(self, kind, idx, x):
        """our knob for Serum value x of a destination kind (the units of DEST, macros baked)"""
        sy = self.sy
        if kind == "level":
            return clamp(self.level_scale * clamp(x, 0, 1) ** self.law, 0, 1)
        if kind == "cutoff":
            return sy.knob("cutoff", serum_cutoff_hz(x))
        if kind == "res":
            r = clamp(x, 0.0, 1.0)
            # ours: the SVF's Q; the ladders: k = 4.5 (res - 0.1) / 9.9, self-oscillating near res 8.9
            q = 0.1 + 8.4 * r if getattr(self, "fmodel", 0) else 0.5 / (1.0 - 0.95 * r)
            return sy.knob("res", clamp(q, 0.1, 10))
        if kind == "drive":
            return sy.knob("drive", 0.7 * clamp(x, 0, 1))
        if kind in ("pos", "warp1", "warp2", "detune", "blend", "var"):
            return clamp(x, 0.0, 1.0)
        if kind == "cents":
            return sy.knob("aFine", clamp(x, -100, 100))
        if kind == "semis_fine":
            return sy.knob("aFine", clamp(x * 100.0, -100, 100))
        if kind in ("semis", "master"):
            return sy.knob("pitch", clamp(x + self.pitch_base, -12, 12))
        raise ValueError(kind)

    def envelopes(self):
        e = [self.par(f"Env{i}", ENV_DEF) for i in range(4)]
        self.env_map = {0: 1}   # Serum env index -> our env number
        amp = dict(A=e[0]["kParamAttack"], H=e[0]["kParamHold"], D=e[0]["kParamDecay"], S=e[0]["kParamSustain"],
                   R=e[0]["kParamRelease"])
        x = None
        if self.amp_env is not None and self.amp_env != 0:
            x = e[self.amp_env]
            what = f"Env {self.amp_env + 1}"
        elif self.amp_lfo_env is not None:
            x = self.lfo_as_env(self.amp_lfo_env)
            self.env_map[("lfoenv", self.amp_lfo_env)] = 1
            what = f"LFO {self.amp_lfo_env + 1} (envelope mode)"
        if x is not None:
            s2 = clamp(x["kParamSustain"], 0, 1) ** self.law     # the level knob's law on the envelope
            if s2 < 0.999 and amp["S"] < 0.999:
                d = min(amp["D"], x["kParamDecay"])
            elif s2 < 0.999:
                d = x["kParamDecay"]
            else:
                d = amp["D"]
            amp = dict(A=max(amp["A"], x["kParamAttack"]), H=max(amp["H"], x["kParamHold"]), D=d,
                       S=amp["S"] * s2, R=min(amp["R"], x["kParamRelease"]) if x["kParamSustain"] > 0.01 else amp["R"])
            if self.amp_env is not None:
                self.env_map[self.amp_env] = 1
            self.note(f"{what} drives the oscillator levels: folded into env 1 (amp)", "amp shape via level mod")
        elif self.vol_lfo is not None:
            self.note(f"LFO {self.vol_lfo + 1} drives the oscillator levels: one route on volume", "amp shape via level mod")
        for n, v in zip("AHDSR", (amp["A"], amp["H"], amp["D"], amp["S"], amp["R"])):
            self.set(f"env1{n}", clamp(v, 0, 10) if n != "S" else clamp(v, 0, 1))
        self.serum_env = e

    def alloc_env(self, i):
        """our envelope for Serum's Env i, or ("lfoenv", j): LFO j in envelope mode"""
        if i in self.env_map:
            return self.env_map[i]
        used = set(self.env_map.values())
        for n in (2, 3):
            if n not in used:
                self.env_map[i] = n
                x = self.serum_env[i] if isinstance(i, int) else self.lfo_as_env(i[1])
                for k, v in zip("AHDSR", ("kParamAttack", "kParamHold", "kParamDecay", "kParamSustain", "kParamRelease")):
                    self.set(f"env{n}{k}", clamp(x[v], 0, 10) if k != "S" else clamp(x[v], 0, 1))
                return n
        return None

    def lfo_fit(self, i):
        if i in self.lfo_info:
            return self.lfo_info[i]
        L = self.mod(f"LFO{i}")
        q = dict(LFO_DEF)
        q.update(sp.params(L))
        typ = q.get("kParamType", "")
        mode = q.get("kParamMode", "Trig")
        synced = q["kParamBeatSync"] >= 0.5
        rate = q.get("kParamRate")
        if rate is None:
            rate = self.bpm / 60.0 if synced else 1.0   # the default: a beat (assumed)
        if q["kParamTriplets"] >= 0.5:
            rate *= 1.5
        if q["kParamDotted"] >= 0.5:
            rate /= 1.5
        info = dict(rate=rate, synced=synced, mode=mode, typ=typ, delay=q["kParamDelay"], rise=q["kParamRise"])
        if typ in ("RandomSH", "Lorenz", "Rossler"):
            info.update(shape=5, ph=0.0, a=0.0, b=1.0, err=0.0, mean=0.5, span=(0.0, 1.0))
            if typ != "RandomSH":
                self.note(f"LFO {i + 1} chaos ({typ}) -> sample & hold", "chaos LFO")
        else:
            v = lfo_samples(L)
            if mode == "Envelope":   # one shot: fit the part that moves, the rest holds its end
                last = v[-1]
                end = len(v)
                while end > 1 and abs(v[end - 1] - last) < 1e-3:
                    end -= 1
                frac = clamp((end + 1) / len(v), 0.05, 1.0)
                if frac < 0.95:
                    v = lfo_samples_window(L, frac)
                    info["rate"] = rate / frac
                info["frac"] = frac
            s, ph, a, b, err = fit_lfo(v, one_shot=mode == "Envelope")
            info.update(shape=s, ph=ph, a=a, b=b, err=err, mean=sum(v) / len(v), span=(min(v), max(v)))
            cd = L.get("curveData") if isinstance(L, dict) else None
            if isinstance(cd, dict) and cd.get("numPoints", 2) > 3:
                self.feat["drawn LFO shape (> 3 points)"] = 1
        self.lfo_info[i] = info
        return info

    def lfo_as_env(self, i):
        """an envelope-mode LFO's cycle as an envelope (Serum's names): attack to the peak, hold,
        a decay with the area of the drawn fall (ours is exponential: -60 dB in the decay time),
        sustain = the end value; it ignores note-off (a long release). Also its peak value."""
        info = self.lfo_fit(i)
        v = lfo_samples(self.mod(f"LFO{i}"), 512)
        period = 1.0 / max(info["rate"] * info.get("frac", 1.0), 1e-3)   # info's rate is for the moving part
        n = len(v)
        pk = max(range(n), key=lambda j: v[j])
        top = v[pk] if v[pk] > 1e-6 else 1.0
        h = pk
        while h + 1 < n and v[h + 1] >= 0.98 * top:
            h += 1
        sus = clamp(v[-1] / top, 0, 1)
        fall = [(x / top - sus) / max(1.0 - sus, 1e-6) for x in v[h:]]
        area = sum(clamp(x, 0, 1) for x in fall) / n * period
        return dict(kParamAttack=pk / n * period if v[0] < 0.9 * top else 0.0, kParamHold=(h - pk) / n * period,
                    kParamDecay=clamp(6.9 * area, 0.001, 10), kParamSustain=sus, kParamRelease=10.0, peak=top)

    def env_like(self, i):
        """an envelope-mode LFO that rises (or jumps) to one peak, then only falls or holds"""
        q = sp.params(self.mod(f"LFO{i}"))
        if q.get("kParamMode") != "Envelope" or q.get("kParamType") in ("RandomSH", "Lorenz", "Rossler"):
            return False
        v = lfo_samples(self.mod(f"LFO{i}"), 256)
        pk = max(range(len(v)), key=lambda j: v[j])
        up = all(v[j + 1] >= v[j] - 0.03 for j in range(pk))
        down = all(v[j + 1] <= v[j] + 0.03 for j in range(pk, len(v) - 1))
        return up and down and v[pk] > 0.05

    def alloc_lfo(self, i):
        if i in self.lfo_map:
            return self.lfo_map[i]
        if len(self.lfo_map) >= 4:
            return None
        n = len(self.lfo_map) + 1
        info = self.lfo_fit(i)
        if info["err"] > 0.15:
            self.note(f"LFO {i + 1}'s drawn shape fits our {['sine', 'triangle', 'saw down', 'saw up', 'square', 'S&H'][info['shape']]} "
                      f"poorly (rms {info['err']:.2f})", "drawn LFO shape approximated")
        self.lfo_map[i] = n
        p = f"lfo{n}"
        self.set(p + "Shape", info["shape"])
        if info["mode"] == "Envelope":
            self.set(p + "Mode", 1)
            self.set(p + "Sync", 0)
            self.set(p + "Rate", clamp(info["rate"], 0.01, 100))   # Hz (synced: the stored value read as Hz)
        else:
            self.set(p + "Mode", 2 if info["mode"] == "Free" else 0)
            if info["synced"]:
                cpb = info["rate"] * 60.0 / self.bpm      # the stored rate read as Hz at the pack's tempo (assumed)
                e = round(math.log2(clamp(cpb, 1 / 64, 64)))
                self.set(p + "Sync", 1)
                self.set(p + "Rate", 2.0 ** e)
            else:
                self.set(p + "Sync", 0)
                self.set(p + "Rate", clamp(info["rate"], 0.01, 100))
        self.set(p + "Phase", info["ph"])
        self.set(p + "Delay", clamp(info["delay"], 0, 10))
        self.set(p + "Rise", clamp(info["rise"], 0, 10))
        return n

    def mod_slots(self):
        """Allocate sources and the 8 slots in priority order; a route that doesn't fit leaves its
        average effect in the destination's base value."""
        self.slots = collections.OrderedDict()   # (src index, dst index) -> amount
        self.offsets = collections.defaultdict(float)   # (kind, idx) -> Serum-unit offset of the base
        self.kept = []
        plans = []
        if self.vol_lfo is not None:
            n = self.alloc_lfo(self.vol_lfo)
            self.slots[(f"lfo{n}", "volume")] = 0.0
        for c in self.cands:
            r = c["r"]
            src = None
            full = len(self.slots) >= 8
            if r["kind"] == "env":
                n = self.env_map.get(r["idx"]) or (None if full else self.alloc_env(r["idx"]))
                src = f"env{n}" if n else None
            elif r["kind"] == "lfo" and self.env_like(r["idx"]) and (
                    ("lfoenv", r["idx"]) in self.env_map or len(set(self.env_map.values())) < 3):
                n = self.env_map.get(("lfoenv", r["idx"])) or (None if full else self.alloc_env(("lfoenv", r["idx"])))
                src = f"env{n}" if n else None
                c["lfoenv"] = True
            elif r["kind"] == "lfo":
                n = self.lfo_map.get(r["idx"]) or (None if full else self.alloc_lfo(r["idx"]))
                src = f"lfo{n}" if n else None
            elif r["kind"] in ("vel", "note", "modwheel"):
                src = r["kind"]
            span = r["dest"][1]
            if src is None or (len(self.slots) >= 8 and (src, c["param"]) not in self.slots):
                why = "no free mod slot" if full else "no free envelope" if r["kind"] == "env" else "no free LFO"
                self.note(f"{self.srcname(r)} -> {c['param']} ({r['amt'] * 100:+.0f} %) dropped: {why}", "mod routes over our limits")
                # its average effect stays
                if r["kind"] == "lfo":
                    info = self.lfo_fit(r["idx"])
                    m = info["mean"] - (0.5 if r["bip"] else 0.0)
                    self.offsets[(c["kind"], c["idx"])] += r["amt"] * m * span
                elif r["kind"] == "env":
                    self.offsets[(c["kind"], c["idx"])] += r["amt"] * self.serum_env[r["idx"]]["kParamSustain"] * span
                elif r["kind"] == "modwheel":
                    self.offsets[(c["kind"], c["idx"])] += r["amt"] * self.modwheel * span
                continue
            self.slots.setdefault((src, c["param"]), 0.0)
            plans.append((c, src, span))
        # the bipolar LFOs: our LFO swings -1..1; Serum's unipolar 0..1 (or bipolar with the flag)
        for c, src, span in plans:
            r = c["r"]
            if c.get("lfoenv"):          # an envelope-mode LFO on one of our envelopes (0..1 = 0..its peak)
                pk = self.lfo_as_env(r["idx"])["peak"]
                A = r["amt"] * span
                if r["bip"]:
                    self.offsets[(c["kind"], c["idx"])] -= A / 2
                c["h"] = A * pk
            elif r["kind"] == "lfo":
                info = self.lfo_fit(r["idx"])
                a, b = info["a"], info["b"]
                A = r["amt"] * span
                # Serum: A v (unipolar) or A (v - 1/2) (bipolar: the amount spans both sides);
                # v ~ a + b u, ours y = 2 u - 1
                off, h = A * (a + b / 2 - (0.5 if r["bip"] else 0.0)), A * b / 2
                c["h"] = h
                self.offsets[(c["kind"], c["idx"])] += off
            elif r["bip"] and r["kind"] in ("vel", "note", "modwheel"):
                self.offsets[(c["kind"], c["idx"])] -= r["amt"] * span / 2
                c["h"] = r["amt"] * span
            else:
                c["h"] = r["amt"] * span      # envelopes: the bipolar flag doesn't centre them
        self.plans = plans

    def route_amounts(self):
        self.mid_set = {}
        for c, src, span in self.plans:
            r = c["r"]
            kind, idx = c["kind"], c["idx"]
            base = self.base_value(kind, idx)
            if kind in ("semis", "master", "semis_fine", "cents"):
                amt = c["h"] / {"semis": 24.0, "master": 24.0, "semis_fine": 2.0, "cents": 200.0}[kind]
            elif r["kind"] == "lfo" and not c.get("lfoenv"):
                hi, lo = self.knob_of(kind, idx, base + c["h"]), self.knob_of(kind, idx, base - c["h"])
                amt = (hi - lo) / 2
                pn = c["param"]
                if abs(amt) > self.mid_set.get(pn, (0.0,))[0]:   # the biggest swing sets the base knob
                    self.mid_set[pn] = (abs(amt), (hi + lo) / 2)
            else:
                amt = self.knob_of(kind, idx, base + c["h"]) - self.knob_of(kind, idx, base)
            self.slots[(src, c["param"])] += amt
            if abs(amt) >= 0.002:
                self.kept.append(f"{self.srcname(r)}{' (as ' + src + ')' if c.get('lfoenv') else ''} -> {c['param']} {amt:+.3f}")
        for pn, (_, k) in self.mid_set.items():
            self.set(pn, self.sy.nat(pn, k))
        if self.vol_lfo is not None:   # the volume between the LFO's quietest and loudest gain
            info = self.lfo_fit(self.vol_lfo)
            a, b = info["a"], info["b"]
            ends = (a, a + b)
            vhi, vlo = max(ends), max(min(ends), 0.0)
            lo = (vlo / vhi) ** 2 if vhi > 1e-6 else 0.0
            V = self.out["volume"]
            n = self.lfo_map[self.vol_lfo]
            self.set("volume", V * (1 + lo) / 2)
            m = V * (1 - lo) / 2 * (1 if b >= 0 else -1)
            self.slots[(f"lfo{n}", "volume")] = m
            self.kept.insert(0, f"LFO {self.vol_lfo + 1} -> volume {m:+.3f}")

    def base_value(self, kind, idx):
        """the Serum value (kind units) a destination sits at, with macros and offsets"""
        if kind == "level":
            return clamp(self.osc[idx]["b"] + self.offsets[(kind, idx)], 0, 1)
        o = self.osc[idx] if kind in ("pos", "warp1", "warp2", "detune", "blend", "cents") else None
        f = self.f[idx] if kind in ("cutoff", "res", "drive", "var") else None
        plain = {
            "pos": lambda: (o["w"]["kParamTablePos"] - 1) / 255.0,
            "warp1": lambda: o["w"].get("kParamWarp", 0.0),
            "warp2": lambda: o["w"].get("kParamWarp2", 0.0),
            "detune": lambda: o["o"]["kParamDetune"],
            "blend": lambda: o["o"]["kParamDetuneWid"] / 100.0,
            "cents": lambda: o["o"]["kParamFine"],
            "cutoff": lambda: f["kParamFreq"],
            "res": lambda: f["kParamReso"] / 100.0,
            "drive": lambda: f["kParamDrive"] / 100.0,
            "var": lambda: f["kParamVar"] / 100.0,
            "semis": lambda: 0.0, "master": lambda: 0.0, "semis_fine": lambda: 0.0,
        }[kind]()
        return plain + self.static.get((kind, idx), 0.0) + self.offsets[(kind, idx)]

    def levels(self):
        """Levels by the level law (assumed: Serum's knob), the loudest source at 0.8; the volume
        from the sum; then the routes' amounts (they depend on the scale); the pitch knob."""
        srcs = {}
        for i, ab in self.map.items():
            srcs[ab + "Level"] = i
        if self.out.get("subOn"):
            srcs["subLevel"] = 4
        if self.out.get("noiseOn"):
            srcs["noiseLevel"] = 3
        info = {}
        for pn, i in srcs.items():
            o = self.osc[i]
            b = clamp(o["b"] + self.offsets[("level", i)], 0, 1)
            fold = sum(max(0.0, r["amt"]) for r in o["lr"] if r.get("folded"))
            dyn = sum(max(0.0, r["amt"]) for r in o["lr"] if not r.get("folded") and r["kind"] != "vel")
            info[pn] = (i, b, clamp(b + fold, 0, 1), clamp(b + fold + dyn, 0, 1))
        top = max((x[3] ** self.law for x in info.values()), default=0.0)
        self.level_scale = 0.8 / top if top > 1e-6 else 1.0
        tot = 0.0
        for pn, (i, b, base, pk) in info.items():
            self.offsets[("level", i)] += base - b   # folded: the base level is the envelope's peak
            self.set(pn, self.level_scale * base ** self.law)
            tot += self.level_scale * pk ** self.law * (0.6 if pn == "noiseLevel" else 1.0)
        for i, ab in self.map.items():
            if not self.osc[i]["audible"]:
                self.set(ab + "Level", 0.0)
                self.note(f"osc {OSC_NAMES[i]} is silent (kept as the other's modulator)", None)
        self.set("volume", clamp(0.5 / max(tot, 0.3), 0.15, 0.9))
        self.route_amounts()
        self.pitch_headroom()
        for (k, i), v in list(self.offsets.items()):
            if k in ("cents", "semis_fine") and v and i in self.map:
                pn = self.map[i] + "Fine"
                self.set(pn, self.out.get(pn, 0.0) + (v if k == "cents" else 100 * v))

    def pitch_headroom(self):
        """the pitch knob: transpose, macros, the LFO routes' offsets; pitch modulation reaching past
        +-12 st moves the oscillators (and the sub) an octave or two and the knob the other way"""
        P = self.pitch_base + self.static.get(("master", 0), 0.0) + \
            sum(v for (k, _), v in self.offsets.items() if k in ("semis", "master"))
        lo = hi = 0.0
        for (src, pn), a in self.slots.items():
            if pn == "pitch":
                if src.startswith("lfo"):   # (envelope-mode LFOs on an envelope count as envelopes)
                    lo, hi = lo - abs(a) * 24, hi + abs(a) * 24
                else:
                    lo, hi = lo + min(0.0, a * 24), hi + max(0.0, a * 24)
        octs = [self.out.get(ab + "Oct", 0) for ab in self.map.values()]
        sub = self.out.get("subOn") and "subOct" in self.out
        so = self.out.get("subOct", -1)

        def cost(k):
            b = P - 12 * k
            if any(o + k > 4 or o + k < -4 for o in octs) or (sub and (so + k > 0 or so + k < -3)):
                return None
            return (10 * max(0.0, abs(b) - 12) + max(0.0, b + hi - 12) + max(0.0, -12 - (b + lo)), abs(k))
        ks = [(cost(k), k) for k in (0, 1, -1, 2, -2) if cost(k) is not None]
        c, k = min(ks) if ks else ((0, 0), 0)
        if k:
            for ab in self.map.values():
                self.set(ab + "Oct", self.out.get(ab + "Oct", 0) + k)
            if sub:
                self.set("subOct", so + k)
            self.note(f"oscillators {12 * k:+d} st, pitch {-12 * k:+d} st: room for the pitch modulation", None)
        if c[0] > 0.5:
            self.note(f"pitch modulation clipped at +-12 st (wants {P + lo:+.0f} .. {P + hi:+.0f} st)", "pitch mod beyond our range")
        self.set("pitch", clamp(P - 12 * k, -12, 12))

    def apply_offsets(self):
        """the base values the kept LFO routes (bipolar here) and the dropped routes (their mean) move"""
        for (kind, idx), v in list(self.offsets.items()):
            if not v or kind in ("level", "semis", "master", "semis_fine", "cents"):
                continue
            if kind in ("cutoff", "res", "drive", "var"):
                if idx != self.fmain:
                    continue
                pn = {"cutoff": "cutoff", "res": "res", "drive": "drive", "var": "morphX"}[kind]
            elif idx in self.map:
                pn = self.map[idx] + {"pos": "Pos", "warp1": "WarpAmt", "warp2": "Warp2Amt", "detune": "Detune",
                                      "blend": "Blend"}[kind]
            else:
                continue
            self.set(pn, self.sy.nat(pn, self.knob_of(kind, idx, self.base_value(kind, idx))))

    def fx(self):
        wet = 0.0
        names = collections.Counter()
        for r in ("FXRack0", "FXRack1", "FXRack2"):
            rack = self.mod(r)
            for fx in rack.get("FX", []) if isinstance(rack.get("FX"), list) else []:
                t = next((k for k in fx if k.startswith("FX")), None)
                if not t:
                    continue
                names[t[2:]] += 1
                if t in ("FXReverb", "FXConv") and r == "FXRack0":
                    wet = max(wet, sp.params(fx[t]).get("kParamWet", 100.0 if t == "FXConv" else 0.0))
        wet = clamp(wet + self.reverb_macro, 0, 100)
        if wet > 0.5:
            self.set("fxSend", clamp(wet / 100.0, 0, 1))
            self.note(f"reverb mix {wet:.0f} % -> fxSend {wet / 100:.2f}", None)
        dropped = sorted(n for n in names if n not in ("Reverb",))
        if dropped:
            self.note("effects dropped: " + ", ".join(f"{n}" + (f" x{names[n]}" if names[n] > 1 else "") for n in dropped), None)
        for n, k in names.items():
            self.cnt[f"fx {n}"] = 1

    def misc_notes(self):
        if sp.params(self.mod("Arp0")).get("kParamEnabled", 0) >= 0.5:
            self.note("arpeggiator dropped", "arpeggiator")
        if sp.params(self.mod("ClipPlayer0")).get("kParamEnabled", 0) >= 0.5:
            self.note("clip player (MIDI clip sequencing) dropped", "clip player")
        n_lfo = len({r["idx"] for r in self.routes if r["kind"] == "lfo" and r["dest"]})
        n_env = len({r["idx"] for r in self.routes if r["kind"] == "env" and r["dest"]})
        if n_lfo:
            self.feat["LFOs used: %d" % n_lfo] = 1
        if n_lfo > 4:
            self.feat["more than 4 LFOs"] = 1
        if n_env > 3:
            self.feat["4 envelopes"] = 1
        if any(r["mt"] == "LFO" for r in self.routes):
            self.note("modulation of LFO rates dropped", "LFO rate modulation")
        if any(r["mt"] == "LFOPointModBus" for r in self.routes):
            self.feat["LFO point modulation"] = 1
        if any(r["mt"] == "Env" for r in self.routes):
            self.note("modulation of envelope times dropped", "envelope time modulation")
        for i in sorted(self.lfo_map):
            if self.lfo_info[i]["synced"] and self.lfo_info[i]["mode"] != "Envelope":
                q = sp.params(self.mod(f"LFO{i}"))
                if q.get("kParamTriplets", 0) >= 0.5 or q.get("kParamDotted", 0) >= 0.5:
                    self.note(f"LFO {i + 1} triplet / dotted sync -> straight", "LFO triplet/dotted")

    def result(self):
        mods = [(s, d, a) for (s, d), a in self.slots.items() if abs(a) >= 0.002]
        for n, (s, d, a) in enumerate(mods[:8], 1):
            self.set(f"mod{n}Src", self.sy.src_index(s))
            self.set(f"mod{n}Dst", self.sy.dst_index(d))
            self.set(f"mod{n}Amt", clamp(a, -1, 1))
            if abs(a) > 1.0:
                self.note(f"route {s} -> {d} amount {a:+.2f} clipped to +-1", None)
        for n in range(len(mods[:8]) + 1, 9):   # free slots: nothing (the defaults name sources)
            self.set(f"mod{n}Src", 0)
            self.set(f"mod{n}Dst", 0)
            self.set(f"mod{n}Amt", 0)
        used = {s for (s, d, a) in mods[:8]}
        for k in ("env2", "env3", "lfo1", "lfo2", "lfo3", "lfo4"):
            if k not in used:
                for n in [n for n in self.out if n.startswith(k)]:
                    del self.out[n]
        params = collections.OrderedDict()
        for n in self.sy.p:
            if n in self.out and self.sy.saved(n):
                v = self.out[n]
                if abs(v - self.sy.p[n]["d"]) > 1e-6 * max(1.0, abs(v)) or re.match(r"mod\d", n):
                    params[n] = int(v) if self.sy.p[n]["kind"] == "SK_INT" else v
        return params


def lfo_samples_window(L, frac, n=128):
    full = lfo_samples(L, 1024)
    m = max(2, int(round(frac * 1024)))
    return [full[min(int(i * m / n), m - 1)] for i in range(n)]


# ---- the pack -------------------------------------------------------------------------------------
def num_str(v):
    """a JSON number like the firmware writes them: up to 6 decimals, no exponent"""
    if isinstance(v, int):
        return str(v)
    t = f"{v:.6f}".rstrip("0").rstrip(".")
    return "0" if t in ("", "-0") else t


def common_prefix(names):
    if len(names) < 2:
        return ""
    p = os.path.commonprefix(names)
    return p[:p.rfind("_") + 1] if "_" in p else ""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("pack", help="folder with .SerumPreset files (searched recursively)")
    ap.add_argument("out", help="output folder (presets/, tables/, report.md)")
    ap.add_argument("--params", default=os.path.join(HERE, "..", "include", "synth_params.h"))
    ap.add_argument("--bpm", type=float, default=174.0,
                    help="the tempo the pack was made at: synced LFO rates are read as Hz at it (default 174)")
    ap.add_argument("--level-law", type=float, default=2.0,
                    help="Serum's oscillator level knob -> gain = knob^this (default 2, assumed; 1 = linear)")
    a = ap.parse_args()
    sy = Synth(a.params)
    files = []
    for root, _, fs in os.walk(a.pack):
        files += [os.path.join(root, f) for f in fs if f.lower().endswith(".serumpreset")]
    if not files:
        raise SystemExit(f"no .SerumPreset files under {a.pack}")
    stems = [os.path.basename(f).rsplit(".", 1)[0] for f in files]
    pre = common_prefix(stems)
    items = sorted(((clean(s[len(pre):], PNAME_MAX) or clean(s, PNAME_MAX), f) for s, f in zip(stems, files)))
    # the wavetable library first: a factory table embedded in one preset serves the others
    tables = Tables()
    for name, f in items:
        try:
            _, _, p = sp.read_preset(f)
        except Exception as e:  # noqa: BLE001
            print(f"skip {f}: {e}", file=sys.stderr)
            continue
        for i in range(3):
            o = p.get(f"Oscillator{i}", {})
            if isinstance(o, dict):
                tables.add(o.get(f"WTOsc{i}", {}), f"{name}_{'abc'[i]}")
    pdir = os.path.join(a.out, "presets")
    os.makedirs(pdir, exist_ok=True)
    for old in os.listdir(pdir):
        if old.endswith(".json"):
            os.remove(os.path.join(pdir, old))
    results = []
    feats = collections.Counter()
    seen = set()
    for num, (name, f) in enumerate(items):
        while name in seen:
            name += "_"
        seen.add(name)
        try:
            c = Conv(sy, tables, f, name, a.bpm, a.level_law)
            params = c.run()
        except Exception as e:  # noqa: BLE001 - report and go on
            import traceback
            traceback.print_exc()
            results.append((num, name, os.path.basename(f), None, [f"conversion failed: {e}"], []))
            continue
        head = [("preset", str(num)), ("name", json.dumps(name.replace("_", " ")[:PNAME_MAX]))]
        if c.out.get("aOn", 1) and c.atab:
            head.append(("a_table", json.dumps(c.atab)))
        if c.out.get("bOn") and c.btab:
            head.append(("b_table", json.dumps(c.btab)))
        body = ",\n".join(f'    "{k}": {num_str(v)}' for k, v in params.items())
        with open(os.path.join(pdir, f"{num:03d}_{name}.json"), "w", encoding="utf-8") as fh:
            fh.write("{\n" + "".join(f'  "{k}": {v},\n' for k, v in head) + '  "params": {\n' + body + "\n  }\n}\n")
        feats.update({k: 1 for k, v in c.feat.items() if v})
        feats.update(c.cnt)
        results.append((num, name, os.path.basename(f), c, c.notes, c.kept))
    nt = tables.write(os.path.join(a.out, "tables"))
    write_report(a, results, feats, tables, nt)
    ok = sum(1 for r in results if r[3] is not None)
    print(f"{ok} presets -> {pdir}, {nt} tables -> {os.path.join(a.out, 'tables')}, report: {os.path.join(a.out, 'report.md')}")
    return 0 if ok == len(results) else 1


MAPPING = """\
## Mapping

Serum 2 stores a value only when it differs from the default; units and defaults below are read off
the pack (a value stored explicitly can't be the default) and Serum 1 conventions. *Assumed* marks
a guess; `--level-law` and `--bpm` change the two that matter most.

| Serum 2 | ours | how |
|---|---|---|
| oscillators A / B / C (wavetable; sample, multisample, spectral, granular) | A, B | the two loudest (peak level incl. modulation x key-zone coverage; non-wavetable kinds count half); a silent oscillator the loudest one cross-modulates (FM / PD / AM / RM) takes B when that depth is >= 0.3 or nothing else sounds. Non-wavetable kinds -> built-in `basic` (triangle) or `formant` |
| osc level (knob 0..1, default 0.75) | aLevel / bLevel / subLevel / noiseLevel | gain = knob^2 (*assumed*, `--level-law`), the loudest source at 0.8; `volume` = 0.5 / (sum of the levels) |
| a level driven by modulation (knob ~0, Env / LFO -> level): the pack's usual amp shaping | env 1 or `volume` | when one source drives >= 85 % of the sound: an envelope or an envelope-mode LFO is folded into env 1 with Serum's Env 1 (attack max, sustain product, release min); a repeating LFO (gates, pumps) becomes one route LFO -> `volume`; otherwise routes on the levels |
| octave / semi / coarse (+-64 st) / fine | aOct / aSemi / aFine | summed and split; global transpose -> `pitch` |
| wavetable (embedded, or named by a path some other preset embeds) | a_table / b_table | exported to tables/ (identical data once, unnamed single frames by their shape); factory tables nowhere in the pack -> a built-in by name (saw, pwm, sine, square, formant, fold, basic) |
| table position 1..256 | aPos | (pos - 1) / 255; `aSmooth` 1 (Serum crossfades frames) |
| unison 1..16, detune (default 0.25), blend (`kParamDetuneWid`, default 75, *assumed*) | aUnison <= 4, aDetune, aBlend | detune as is (ours: outer pair +-k^2 x 2 st, Serum's default range); width, stack, detune mode dropped |
| random phase % (default 100), start phase (default 180 deg, *assumed*) | aRand, aPhase | / 100, / 360 |
| warps | aWarp / aWarp2 + amount | sync, bend +/-/+-, PWM, asym +/-/+-, flip, mirror, quantize, odd/even as is; FM / PD from an oscillator -> FM (ours is phase modulation) from the other one when it is kept; FM / PD noise -> FM noise; FM sub; AM / RM; self-PD -> bend+, FMX -> thru-zero FM (*assumed*); distortion warps (soft sat, tube, clips, diode), RM / AM noise, filter warps dropped |
| sub (sine / triangle / round rect / saw; octave) | subOn, subShape, subOct (-3..0) | other shapes -> triangle; its coarse pitch dropped |
| noise (a sample) | noiseOn, noiseLevel | white-ish samples (white, Analog/...) -> our white noise; tonal ones (hum, vox, textures) -> the noise oscillator is dropped |
| filter 1 / 2 and the routing per source | one filter: slot 1 (+ slot 2 for the morphing types) | the filter most of the kept sound goes through (defaults: osc A into the filter, the others around it; "Direct" / "Master" = around; filter 1 into 2 when its output slot says so); MG low 6..24 / dirty -> Moog ladder; low 18 / 24 -> Moog; low 6 / 12 -> SVF LP; acid ladder -> TB-303; high / band / notch -> SVF (12 dB); multi types (low-high, low-band, low-notch, high-notch, band-notch) -> slots 1 + 2, `morphX` = var; formant / scream -> SVF band-pass; diffuser, phasers, ring-mod, S&H and reverb filters can't be (the other filter or none) |
| cutoff (knob 0..1, default 0.5) | cutoff | 8.18 Hz x 2697^k (MIDI note 0 .. 22.05 kHz, 425 Hz at 50 %: *assumed*) |
| resonance % (default 10) | res | SVF: Q = 0.5 / (1 - 0.95 r); Moog / 303: 0.1 + 8.4 r (self-oscillation near 100 %) |
| drive % / key track (on) / mix | drive x 0.7 / filtKey 1 / - | the mix is taken as 100 % (below 25 % the filter counts as off) |
| Env 1..4 (attack, hold, decay, sustain, release; seconds) | env 1 = Env 1, env 2 / 3 as the routes need them | curves dropped (ours: linear attack, exponential decay / release) |
| LFO 1..10 in envelope mode with one rise and fall | env 2 / 3 | attack to the peak, hold, a decay with the area of the drawn fall, sustain = the end, no release |
| other LFOs (drawn shapes; trig / free / envelope mode; rate, sync, delay, rise) | lfo 1..4 | the cycle fitted to our sine / triangle / saw down / saw up / square + start phase (least squares; envelope mode: one cycle from phase 0, end value exact, only the moving part); synced rates read as Hz at `--bpm` (174, *assumed*) and snapped to powers of two per beat (triplet / dotted lost); chaos (Lorenz / Rossler) and S&H -> S&H. Segment curves: below 0.5 the change comes early (*assumed*) |
| mod matrix (64 slots; amount % of the destination knob) | 8 routes, amounts in our knob space | through both parameter curves; Serum's LFOs are unipolar unless flagged: ours swing -1..1, so half the amount and the base moved; the bipolar flag (the amount spread over both sides) centres LFOs, macros, velocity, note and the mod wheel, not envelopes (a render with a bipolar envelope on the tuning stays in tune); a macro is baked in at its saved value; a route that doesn't fit leaves its mean in the base. Priority: levels, cutoff, pitch, table position, warps, resonance, drive, detune |
| mod sources | | 2-5 Env 1-4, 6-15 LFO 1-10, 25-32 macros (from the pack: what they drive and how); 1 mod wheel, 16 velocity, 17 note (*assumed*); others dropped |
| pitch destinations: master tuning (+-32 st), coarse (+-64), octave, semi (ranges *assumed*) | `pitch` (+-12 st) | an oscillator's pitch route -> `pitch` when it is the main oscillator (else its fine if <= 1 st, else dropped); for more than +-12 st the oscillators move an octave or two and `pitch` the other way |
| velocity -> level | - | our amplitude always follows velocity |
| mono / legato / portamento time / always / bend up | mono, legato, porta, portaAlways, bendRange | poly voices -> 3 |
| reverb (main FX rack) mix and its macro | fxSend | mix % / 100 (a convolution reverb too); every other effect dropped |
| arpeggiator, clip player, key zones, pan, width, LFO-rate / envelope-time / LFO-point modulation | - | dropped |
"""


def write_report(a, results, feats, tables, nt):
    n = sum(1 for r in results if r[3] is not None)
    L = ["# Serum 2 pack -> synth presets", "",
         f"Converted by `host/serum_to_synth.py` from `{os.path.basename(os.path.abspath(a.pack))}`: "
         f"{n} presets, {nt} wavetables. Rerun: `.venv/bin/python -I host/serum_to_synth.py <pack> <out>`.",
         "Not listened to: every curve marked *assumed* is a guess from the stored values. "
         "The pack's content (and this output) stays out of the repository.", ""]
    L.append("## What our synth lacks, by how many presets use it\n")

    def nd(*pre):   # presets with a route to a destination we lack, by its prefix
        return sum(1 for r in results if r[3] is not None and any(
            k.startswith("no dest " + p_) for k in r[3].feat for p_ in pre))
    lacks = [
        ("effects: distortion", feats["fx Distortion"]), ("effects: chorus / dimension (HyperD)", max(feats["fx Chorus"], feats["fx HyperD"])),
        ("effects: delay", feats["fx Delay"]), ("effects: compressor / OTT", feats["fx Comp"]), ("effects: EQ", feats["fx EQ"]),
        ("effects: filter", feats["fx Filter"]), ("effects: phaser", feats["fx Phaser"]),
        ("a third oscillator (audible one dropped)", feats["3rd oscillator dropped"]),
        ("a second filter (serial / parallel)", feats["2nd filter dropped"]),
        ("unison over 4 voices", feats["unison > 4"]),
        ("drawn LFO shapes (more than 3 points)", feats["drawn LFO shape (> 3 points)"]),
        ("arpeggiator / clip player", max(feats["arpeggiator"], feats["clip player"])),
        ("modulation (often by a macro) of LFO rates / smoothing", nd("LFO.")),
        ("modulation of LFO points (drawn shapes)", nd("LFOPointModBus.")),
        ("modulation of envelope times", nd("Env.")),
        ("modulation of the filter mix", nd("VoiceFilter.kParamWet")),
        ("stereo: pan / unison width (and its modulation)", nd("Oscillator.kParamPan", "Oscillator.kParamUnisonStereo")),
        ("modulation of FX bus sends / routing balance", nd("RoutingSlot.")),
        ("modulation of the arpeggiator / other macros", nd("Arp", "Macro.")),
        ("sample / multisample / spectral oscillators", feats["non-wavetable osc substituted"]),
        ("factory wavetables (not in the pack)", feats["factory table substituted"]),
        ("key zones (keyboard splits)", feats["key zones"]),
        ("noise samples (hum, textures)", feats["noise sample not white"]),
        ("distortion warps (soft sat, tube, clip, diode)", sum(v for k, v in feats.items() if k.startswith("warp kDist"))),
        ("pitch modulation beyond +-12 st (after the octave shift)", feats["pitch mod beyond our range"]),
        ("filter types we don't have (diffuser, phasers, ring mod, S&H, reverb)", feats["filter unusable"] + feats["no usable filter"]),
        ("sub shapes other than sine / triangle", feats["sub shape not sine/triangle"]),
        ("more mod routes / envelopes / LFOs than ours", feats["mod routes over our limits"]),
        ("unison stacking (octaves)", feats["unison stack"]),
    ]
    for k, v in sorted(lacks, key=lambda kv: -kv[1]):
        if v:
            L.append(f"- {v:3d}  {k}")
    L.append("")
    L.append("## The pack: what it uses (presets)\n")
    groups = collections.OrderedDict([
        ("voice", ["mono", "poly", "portamento", "oscillators on: 1", "oscillators on: 2", "oscillators on: 3",
                   "3rd oscillator dropped", "unison > 1", "unison > 4", "unison stack", "key zones",
                   "osc kind Sample", "osc kind MultiSample", "osc kind Spectral", "osc kind Granular",
                   "non-wavetable osc substituted", "factory table substituted", "sub on", "sub shape not sine/triangle",
                   "sub pitch offset", "noise on", "noise sample not white"]),
        ("modulation", ["amp shape via level mod", "macro on a parameter we lack", "mod routes over our limits", "routes without destination",
                        "routes to effects dropped", "LFO rate modulation", "LFO point modulation", "envelope time modulation",
                        "drawn LFO shape (> 3 points)", "drawn LFO shape approximated", "chaos LFO", "LFO triplet/dotted",
                        "more than 4 LFOs", "4 envelopes", "aux source ignored", "unknown mod source",
                        "osc pitch mod -> global pitch", "pitch mod beyond our range", "velocity on level",
                        "arpeggiator", "clip player"]),
        ("filter", ["2nd filter dropped", "filter unusable", "no usable filter", "filter mix < 100 %"]),
    ])
    shown = set()
    for g, keys in groups.items():
        L.append(f"**{g}**: " + ", ".join(f"{k} {feats[k]}" for k in keys if feats[k]) + "\n")
        shown.update(keys)
    lfo_use = sorted((k, v) for k, v in feats.items() if k.startswith("LFOs used"))
    L.append("**LFOs per preset (used by routes)**: " + ", ".join(f"{k[11:]}: {v}" for k, v in lfo_use) + "\n")
    for title, pre in (("filter types (enabled filters)", "filter type "), ("warps (enabled wavetable oscillators)", "warp "),
                       ("effects (presets with it)", "fx ")):
        items = sorted(((v, k[len(pre):]) for k, v in feats.items() if k.startswith(pre)), reverse=True)
        L.append(f"**{title}**: " + ", ".join(f"{k} {v}" for v, k in items) + "\n")
    L.append(MAPPING)
    L.append("## Wavetables\n")
    for h, t in sorted(tables.by_hash.items(), key=lambda kv: kv[1]["name"] or "~"):
        if t["name"] and t["users"]:
            L.append(f"- `{t['name']}`: {t['frames']} frames, {len(t['users'])} preset(s)")
    L.append("")
    L.append("## Per preset\n")
    for num, name, fn, c, notes, kept in results:
        L.append(f"### {num:03d} {name}\n")
        if c is None:
            L.append("- " + notes[0] + "\n")
            continue
        tabs = ", ".join(x for x in (f"A {c.atab}" if c.out.get("aOn", 1) and c.atab else "", f"B {c.btab}" if c.out.get("bOn") and c.btab else "") if x)
        osc = ", ".join(f"Serum {OSC_NAMES[i]} -> our {ab.upper()}" for i, ab in sorted(c.map.items()))
        L.append(f"`{fn}`: {osc or 'no oscillator'}; tables {tabs or '-'}; routes: " + ("; ".join(kept) if kept else "none") + "\n")
        for m in notes:
            L.append(f"- {m}")
        L.append("")
    with open(os.path.join(a.out, "report.md"), "w", encoding="utf-8") as fh:
        fh.write("\n".join(L) + "\n")


if __name__ == "__main__":
    sys.exit(main())
