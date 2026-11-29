#!/usr/bin/env python3
"""Onset detectors side by side, for the sampler's transients (where notes start, where the cutter
jumps): the board's (fw/transients.c) and spectral ones after FluCoMa's OnsetSlice (flucoma-core,
BSD-3: an FFT frame by frame, a spectral change measure, minus the median of its last values, an
upward crossing of a threshold, a minimum gap), then placed on the attack's first sample and
thinned to the strongest per 1/64 of the sample as the board keeps them.

  host/onset_lab.py CARD_DIR [folder] [--only NAME ...]     scores every detector on the folder
  host/onset_lab.py CARD_DIR [folder] --file F              one file: each detector's onsets, a picture
  host/onset_lab.py CARD_DIR [folder] --sweep               measures x median lengths x thresholds (SWEEP)
  host/onset_lab.py CARD_DIR [folder] --check-board         fw/onsets.c (the board's and the prep tool's,
                                                            integer) against "flux", the float reference
  host/onset_lab.py --check-synthetic                       the same on made-up edge cases
  --source DIR                                              the originals, for tempos in their folder names

Scores (no ground truth here, so three angles):
  hits    the share of strong level jumps (host/transient_check.py's) with an onset within 20 ms,
          not counting the ones the one-per-1/64 rule leaves out; and of the low ones (kicks)
  grid    for loops whose tempo the names / folders confirm (within 0.5 %, host/bpm_name_check.py
          --source), the share of onsets on the 16th grid at that tempo (chance ~24 %)
  quiet   onsets where nothing reaches -24 dB within 20 ms
Reads only; writes pictures under build/onset_lab/.
"""
import os
import struct
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TR_MAX, BINS = 64, 64  # fw/transients.h


# ---- the spectral detectors ----

def stft_mag(x, win, hop):
    """magnitudes of Hann-windowed frames: frame k covers x[k hop : k hop + win] (zero padded)"""
    n = len(x)
    frames = 1 + max(0, (n - 1) // hop)
    pad = np.concatenate([x, np.zeros(win + hop)])
    idx = np.arange(win)[None, :] + hop * np.arange(frames)[:, None]
    w = np.hanning(win + 2)[1:-1]
    return np.abs(np.fft.rfft(pad[idx] * w, axis=1))


EPS = 1e-6


def odf(mag, metric):
    """a spectral change per frame (FluCoMa's OnsetDetectionFuncs, on magnitudes)"""
    prev = np.vstack([mag[:1], mag[:-1]])
    m1, m2 = np.maximum(mag, EPS), np.maximum(prev, EPS)
    if metric == "energy":
        return (mag ** 2).mean(axis=1)
    if metric == "hfc":
        return ((mag ** 2) * np.arange(mag.shape[1])).mean(axis=1)
    if metric == "flux":
        return np.maximum(mag - prev, 0).mean(axis=1)
    if metric == "mkl":
        return np.log(np.maximum(m1 / m2, EPS)).mean(axis=1)
    if metric == "logflux":  # flux of log magnitudes, rises only: level-independent like MKL, but no falls
        return np.maximum(np.log(m1) - np.log(m2), 0).mean(axis=1)
    raise ValueError(metric)


def detrend(f, size):
    """the value minus the median of its last `size` values (FluCoMa's filterSize, causal)"""
    pad = np.concatenate([np.full(size - 1, f[0]), f])
    return f - np.median(np.lib.stride_tricks.sliding_window_view(pad, size), axis=1)


def attack_start(x, around, span, csum=None):
    """the attack's first sample near `around`: the 1 ms block with the largest rise of level
    within `span` samples, then (as fw/transients.c's refine) the first sample reaching a quarter
    of that block's peak, back to a zero crossing"""
    n, b = len(x), 44
    if csum is None:
        csum = np.concatenate([[0.0], np.cumsum(x.astype(float) ** 2)])
    lo, hi = max(b * 3, around - span), min(n - b, around + span)
    if hi <= lo:
        return max(0, min(n - 1, around))
    starts = np.arange(lo, hi, b // 2)
    e = csum[starts + b] - csum[starts] + 1.0
    before = np.maximum((csum[starts] - csum[starts - 3 * b]) / 3, 1.0)
    s0 = int(starts[np.argmax(np.log(e / before))])
    pk = np.max(np.abs(x[s0:s0 + 2 * b])) or 1
    i = max(0, s0 - b)
    while i < min(n - 1, s0 + 2 * b) and abs(x[i]) < pk / 4:
        i += 1
    for _ in range(2 * 64):
        if i <= 0 or x[i] == 0 or (x[i] < 0) != (x[i - 1] < 0):
            break
        i -= 1
    return i


BANDS = ((20, 200), (200, 2000), (2000, 22050))


def curve(mag, sr, win, metric, filter_size):
    """the detection function, detrended: FluCoMa's measures (level-dependent ones scaled to the
    file), or 'bands': each band's level in dB (low, mid, high) minus the median of its last
    values, where the band is within 30 dB of its loudest; the largest rise of the three"""
    if metric == "bands":
        freqs = np.fft.rfftfreq(win, 1 / sr)
        g = None
        for lo, hi in BANDS:
            sel = (freqs >= lo) & (freqs < hi)
            e = (mag[:, sel] ** 2).sum(axis=1)
            lv = 10 * np.log10(e + e.max() * 1e-6 + 1e-20)
            d = detrend(lv, filter_size) * (lv > lv.max() - 30)
            g = d if g is None else np.maximum(g, d)
        return g
    if metric.startswith("lfflux"):
        # log-filtered spectral flux: the spectrum summed into log-spaced bands (a kick's band
        # counts as much as a hat's), log-compressed against the file's loudest, the rises
        # averaged over the bands
        per_oct = 4
        freqs = np.fft.rfftfreq(win, 1 / sr)
        edges = 30.0 * 2 ** (np.arange(0, 9.2 * per_oct + 1) / per_oct)
        cols = [np.nonzero((freqs >= edges[k]) & (freqs < edges[k + 1]))[0] for k in range(len(edges) - 1)]
        cols = [c for c in cols if len(c)]
        B = np.stack([mag[:, c].sum(axis=1) for c in cols], axis=1)
        lam = 1000.0 if metric == "lfflux" else float(metric[6:] or 1000)
        L = np.log10(1 + lam * B / (B.max() or 1))
        prev = np.vstack([L[:1], L[:-1]])
        f = np.maximum(L - prev, 0).mean(axis=1)
        f = f / (np.max(f) or 1)
        return detrend(f, filter_size) if filter_size >= 3 else np.diff(f, prepend=f[0])
    if metric == "low":  # the energy below 150 Hz, scaled to the file: kicks
        freqs = np.fft.rfftfreq(win, 1 / sr)
        f = (mag[:, (freqs >= 20) & (freqs < 150)] ** 2).sum(axis=1)
        f = f / (np.max(f) or 1)
        return detrend(f, filter_size)
    f = odf(mag, metric)
    if metric in ("energy", "hfc", "flux"):  # level-dependent measures: scaled to the file
        f = f / (np.max(f) or 1)
    return detrend(f, filter_size) if filter_size >= 3 else np.diff(f, prepend=f[0])


def pick(g, x, sr, win, hop, threshold, min_gap_ms=35, csum=None):
    """upward crossings of the threshold, a minimum gap apart, each placed on its attack"""
    gap = max(1, int(min_gap_ms / 1000 * sr / hop))
    out, last = [], -10 ** 9
    up = np.nonzero((g[1:] > threshold) & (g[:-1] <= threshold))[0] + 1
    for k in up:
        if k - last >= gap:
            pos = attack_start(x, k * hop + win // 2, hop + win // 4, csum)  # entered near the window's middle
            out.append((pos, float(g[k:k + 3].max())))
            last = k
    return out


def merge(a, b, sr, gap_ms=35):
    """two detectors' onsets together: one within gap_ms of an earlier kept one is the same hit"""
    out = []
    for p, st in sorted(a + b):
        if out and p - out[-1][0] < gap_ms / 1000 * sr:
            out[-1] = (out[-1][0], max(out[-1][1], st))
            continue
        out.append((p, st))
    return out


def spectral(x, sr, metric="bands", threshold=6.0, win=1024, hop=256, filter_size=9, min_gap_ms=35):
    """onsets (sample positions, strengths): FluCoMa-style detection, then each placed on its attack"""
    xf = x.astype(float)
    mag = stft_mag(xf / 32768, win, hop)
    return pick(curve(mag, sr, win, metric, filter_size), xf, sr, win, hop, threshold, min_gap_ms)


def board(x, sr, lib):
    """fw/transients.c as the board runs it (bins 64)"""
    import ctypes
    xs = np.ascontiguousarray(x)
    pos = (ctypes.c_uint32 * 64)()
    n = lib.tr_array(xs.ctypes.data, len(x), pos)
    return [pos[k] for k in range(n)]


def thin(onsets, n):
    """as the board keeps them: the start when the file starts loud, then the strongest per
    1/64 of the sample, at most 64, ascending"""
    onsets = sorted(onsets)
    best = {}
    for p, s in onsets:
        k = p * BINS // max(1, n)
        if k not in best or s > best[k][1]:
            best[k] = (p, s)
    out = sorted(p for p, _ in best.values())
    return out[:TR_MAX]


def with_start(onsets, x):
    """the start counts when the file begins loud (fw/transients.c does the same)"""
    blk = 64
    e = np.array([np.sum(x[i:i + blk].astype(float) ** 2) for i in range(0, min(len(x), 64 * blk), blk)])
    allmax = np.max(np.abs(x.astype(float)))
    if e.size and np.sqrt(e[0] / blk) > allmax / 64 and not any(p < 0.03 * 44100 for p, _ in onsets):
        return [(0, 1e9)] + onsets
    return onsets


DETECTORS = {  # the candidates, tuned on the drums folder (--sweep)
    "board": None,
    "flux": dict(metric="flux", threshold=0.12, filter_size=9),      # FluCoMa's spectral flux
    "flux+kick": (dict(metric="flux", threshold=0.12, filter_size=9),
                  dict(metric="low", threshold=0.2, filter_size=9)),   # and the energy below 150 Hz
}


def detect(name, x, sr, lib):
    """a detector's transients for a sample, as the board would keep them"""
    if name == "board":
        return board(x, sr, lib)
    cfg = DETECTORS[name]
    if isinstance(cfg, tuple):
        on = merge(*[spectral(x, sr, **c) for c in cfg], sr)
    else:
        on = spectral(x, sr, **cfg)
    return thin(with_start(on, x), len(x))


def grid_share(pos, sr, bpm):
    """the share of onsets within 12 % of a 16th of the best-phased 16th grid (prepare_sd's grid_fit)"""
    if len(pos) < 2:
        return 0.0
    d = sr * 60.0 / bpm / 4
    ph = np.array([(p / d) % 1 for p in pos])
    phi = (np.arctan2(np.sin(2 * np.pi * ph).sum(), np.cos(2 * np.pi * ph).sum()) / (2 * np.pi)) % 1
    e = np.abs(ph - phi)
    return float(np.mean(np.minimum(e, 1 - e) < 0.12))


SWEEP_ALL = ([("bands", f, t) for f in (9, 15) for t in (4, 6, 8, 10, 12)] +
         [("hfc", f, t) for f in (5, 9) for t in (0.02, 0.03, 0.05, 0.08)] +
         [("energy", f, t) for f in (5, 9) for t in (0.05, 0.08, 0.12, 0.18)] +
         [("flux", f, t) for f in (5, 9) for t in (0.05, 0.08, 0.12)] +
         [("logflux", f, t) for f in (5, 9) for t in (0.1, 0.15, 0.2, 0.25)] +
         [("mkl", f, t) for f in (5, 9) for t in (0.1, 0.2, 0.3)])
SWEEP = ([("flux", 9, t) for t in (0.1, 0.12, 0.15)] +
         [("flux+low", 9, (tf, tl)) for tf in (0.12, 0.15) for tl in (0.1, 0.2, 0.3)] +
         [("low", 9, t) for t in (0.1, 0.2, 0.3)])


def score(pos, x, hs, low, blk, db, bpm, sr, t):
    """adds one file's counts for a detector's onsets to t"""
    binned = {p * BINS // len(x) for p in pos}
    trb = [p // blk for p in pos]
    near = lambda h: any(abs(h - q) <= 4 for q in trb)
    counted = [h for h in hs if near(h) or h * blk * BINS // len(x) not in binned]
    found = [h for h in counted if near(h)]
    t["hits"] += len(counted)
    t["found"] += len(found)
    t["low"] += sum(1 for h in counted if h in low)
    t["lowfound"] += sum(1 for h in found if h in low)
    t["quiet"] += sum(1 for q in trb if q < len(db) and db[q:q + 4].max() < -24)
    t["n"] += len(pos)
    if bpm:
        t["grid"].append(grid_share(pos, sr, bpm))


def table(rows):
    print(f"{'detector':22} {'onsets':>7} {'hits found':>11} {'kicks found':>12} {'on the grid':>12} {'quiet':>6}")
    for d, t in rows:
        g = np.mean(t["grid"]) * 100 if t["grid"] else 0
        print(f"{d:22} {t['n']:7d} {100 * t['found'] / max(1, t['hits']):10.1f} % {100 * t['lowfound'] / max(1, t['low']):11.1f} %"
              f" {g:11.1f} % {t['quiet']:6d}", flush=True)


def sweep(card, folder, confirmed, lib):
    import transient_check as T
    from e16_sim import read_wav
    new = lambda: dict(hits=0, found=0, low=0, lowfound=0, grid=[], quiet=0, n=0)
    tot = {"board": new()}
    for c in SWEEP:
        tot[f"{c[0]} f{c[1]} t{c[2]}"] = new()
    win, hop = 1024, 256
    for name, fsize, sr, frames in T.files(card, folder):
        if not sr or frames / sr > T.SPLIT_S:
            continue
        got = read_wav(os.path.join(card, folder, name))
        if not got:
            continue
        x, sr = got
        xf = x.astype(float)
        csum = np.concatenate([[0.0], np.cumsum(xf ** 2)])
        blk, db, hs = T.hits(xf, sr)
        low = {h for h in hs if T.low_share(xf[h * blk:h * blk + 4 * blk], sr) > 0.6}
        bpm = confirmed.get(name)
        score(board(x, sr, lib), x, hs, low, blk, db, bpm, sr, tot["board"])
        mag = stft_mag(xf / 32768, win, hop)
        curves = {}
        for metric, fs, th in SWEEP:
            if "+" in metric:  # flux and a kick detector together: th = (flux threshold, low threshold)
                m1, m2 = metric.split("+")
                for m in (m1, m2):
                    if (m, fs) not in curves:
                        curves[(m, fs)] = curve(mag, sr, win, m, fs)
                on = merge(pick(curves[(m1, fs)], xf, sr, win, hop, th[0], csum=csum),
                           pick(curves[(m2, fs)], xf, sr, win, hop, th[1], csum=csum), sr)
                score(thin(with_start(on, x), len(x)), x, hs, low, blk, db, bpm, sr, tot[f"{metric} f{fs} t{th}"])
                continue
            if (metric, fs) not in curves:
                curves[(metric, fs)] = curve(mag, sr, win, metric, fs)
            on = pick(curves[(metric, fs)], xf, sr, win, hop, th, csum=csum)
            score(thin(with_start(on, x), len(x)), x, hs, low, blk, db, bpm, sr, tot[f"{metric} f{fs} t{th}"])
    table(sorted(tot.items(), key=lambda kv: kv[0]))


BOARD_WRAP = r"""
#include <stdlib.h>
#include "onsets.h"
static const int16_t* g_x;
static int16_t get(void* c, uint32_t i) { (void)c; return g_x[i]; }
int on_flux_arr(const int16_t* x, uint32_t n, uint32_t sr, uint32_t* pos) {
    uint32_t* scratch = malloc(on_scratch_words(n) * sizeof(uint32_t));
    g_x = x;
    const int k = on_flux(get, 0, n, sr, TR_BINS, pos, scratch, 0);
    free(scratch);
    return k;
}
"""


def board_flux_lib():
    """fw/onsets.c (the board's integer flux), built for the PC"""
    import ctypes
    out = os.path.join(ROOT, "build", "onset_lab")
    os.makedirs(out, exist_ok=True)
    wrap, so = os.path.join(out, "board_wrap.c"), os.path.join(out, "libboardflux.so")
    with open(wrap, "w") as f:
        f.write(BOARD_WRAP)
    srcs = [os.path.join(ROOT, "fw", "onsets.c"), os.path.join(ROOT, "fw", "onsets.h")]
    if not os.path.exists(so) or any(os.path.getmtime(x) > os.path.getmtime(so) for x in srcs):
        subprocess.run(["gcc", "-O2", "-Wall", "-Wextra", "-shared", "-fPIC", "-I", os.path.join(ROOT, "fw"), "-o", so,
                        srcs[0], wrap], check=True)
    lib = ctypes.CDLL(so)
    lib.on_flux_arr.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint32)]
    return lib


def board_flux(blib, x, sr):
    import ctypes
    xs = np.ascontiguousarray(x)
    pos = (ctypes.c_uint32 * TR_MAX)()
    k = blib.on_flux_arr(xs.ctypes.data, len(x), sr, pos)
    return [pos[j] for j in range(k)]


def check_board(card, folder, lib):
    """fw/onsets.c (integer, the board's) against "flux" (the float reference), every file"""
    import transient_check as T
    from e16_sim import read_wav
    blib = board_flux_lib()
    same = near = differ = 0
    shifts, extra, missing = [], 0, 0
    for name, fsize, sr, frames in T.files(card, folder):
        got = read_wav(os.path.join(card, folder, name), max_s=T.SPLIT_S)
        if not got:
            continue
        x, sr = got
        a, b = board_flux(blib, x, sr), detect("flux", x, sr, lib)
        if a == b:
            same += 1
            continue
        sa, sb = set(a), set(b)
        if len(a) == len(b) and max(abs(p - q) for p, q in zip(a, b)) <= 4:
            near += 1
            continue
        differ += 1
        only_a = [p for p in a if not any(abs(p - q) <= 4 for q in b)]
        only_b = [q for q in b if not any(abs(p - q) <= 4 for p in a)]
        extra += len(only_a)
        missing += len(only_b)
        print(f"  {name}: board {len(a)}, reference {len(b)}; only on the board {only_a[:5]}, only in the reference {only_b[:5]}")
    tot = same + near + differ
    print(f"{folder}: {same} of {tot} files the same, {near} within 4 samples, {differ} differ "
          f"({extra} onsets only on the board, {missing} only in the reference)")


def check_synthetic(lib, seed=3):
    """fw/onsets.c against "flux" on made-up edge cases: silence, a sample or two, full scale,
    tones, clicks, very quiet material, random hits at many levels, other sample rates"""
    blib = board_flux_lib()
    rng = np.random.default_rng(seed)
    sr = 44100
    cases = [("silence", np.zeros(sr, np.int16), sr), ("one sample", np.array([1000], np.int16), sr),
             ("two samples", np.array([1000, -1000], np.int16), sr),
             ("300 samples", (rng.standard_normal(300) * 8000).astype(np.int16), sr),
             ("full-scale square", np.where((np.arange(sr * 2) // 100) % 2, 32767, -32768).astype(np.int16), sr),
             ("full-scale noise", rng.integers(-32768, 32767, sr * 3).astype(np.int16), sr),
             ("sine", (np.sin(2 * np.pi * 440 * np.arange(sr * 2) / sr) * 20000).astype(np.int16), sr)]
    clicks = np.zeros(sr * 3, np.int16)
    clicks[::sr // 8] = 32767
    cases.append(("clicks", clicks, sr))
    for amp in (3, 10, 40, 200):
        q = (rng.standard_normal(sr * 2) * amp).astype(np.int16)
        q[sr::sr // 4] = 13 * amp
        cases.append((f"very quiet {amp}", q, sr))
    for k in range(60):
        n = int(rng.integers(2000, sr * 8))
        x = np.zeros(n)
        for h in rng.integers(0, n, int(rng.integers(1, 60))):
            e = min(n, h + int(rng.integers(200, 8000)))
            x[h:e] += rng.standard_normal(e - h) * np.exp(-np.arange(e - h) / rng.uniform(100, 3000)) * rng.uniform(100, 30000)
        cases.append((f"random hits {k}", np.clip(x * rng.choice([1, 0.1, 0.01, 0.001]), -32768, 32767).astype(np.int16), sr))
    for sr2 in (11025, 22050, 48000, 96000):
        n = sr2 * 3
        x = np.zeros(n)
        x[::sr2 // 6] = 30000
        x = np.convolve(x, np.exp(-np.arange(2000) / 300) * rng.standard_normal(2000))[:n]
        cases.append((f"sr {sr2}", np.clip(x, -32768, 32767).astype(np.int16), sr2))
    bad = 0
    for name, x, s in cases:
        a = board_flux(blib, x, s)
        b = detect("flux", x, s, lib) if len(x) >= 2 else []
        if a != b:
            bad += 1
            print(f"  {name}: board {a[:6]}, reference {b[:6]}")
    print(f"{len(cases)} made-up cases, {bad} differ")


def main():
    import transient_check as T
    import bpm_name_check as B
    from e16_sim import read_wav, build_core
    args = sys.argv[1:]
    one, only = None, []
    if "--file" in args:
        k = args.index("--file")
        one = args[k + 1]
        del args[k:k + 2]
    while "--only" in args:
        k = args.index("--only")
        only.append(args[k + 1])
        del args[k:k + 2]
    source = None
    if "--source" in args:
        k = args.index("--source")
        source = args[k + 1]
        del args[k:k + 2]
    do_sweep, do_board = "--sweep" in args, "--check-board" in args
    if "--check-synthetic" in args:
        from e16_sim import build_core
        return check_synthetic(build_core())
    args = [a for a in args if a not in ("--sweep", "--check-board")]
    if not args:
        sys.exit(__doc__)
    card, folder = args[0], (args[1] if len(args) > 1 else "drums")
    lib = build_core()
    if do_board:
        return check_board(card, folder, lib)
    names = only or list(DETECTORS)
    # tempos the names / folders confirm (for the grid score)
    confirmed = {}
    originals = B.find_originals(source) if source else {}
    for r in B.read_index(os.path.join(card, folder, ".smpidx")):
        base = os.path.basename(r["name"])
        nb = B.name_bpm(base) or B.loose_bpm(base)
        if not nb and originals:
            nb = B.folder_bpm(originals.get(base.lower(), []), r["frames"])[0]
        if nb and r["sr"]:
            bb = r["bpm_x100"] / 100 if r["bpm_x100"] else B.length_bpm(r["frames"], r["sr"])
            if abs(bb / B.fold(nb) - 1) < 0.005:
                confirmed[r["name"]] = bb
    if do_sweep:
        return sweep(card, folder, confirmed, lib)
    tot = {d: dict(hits=0, found=0, low=0, lowfound=0, grid=[], quiet=0, n=0) for d in names}
    for name, fsize, sr, frames in T.files(card, folder):
        if one and name != one:
            continue
        if not sr or frames / sr > T.SPLIT_S:
            continue
        got = read_wav(os.path.join(card, folder, name))
        if not got:
            continue
        x, sr = got
        xf = x.astype(float)
        blk, db, hs = T.hits(xf, sr)
        low = {h for h in hs if T.low_share(xf[h * blk:h * blk + 4 * blk], sr) > 0.6}
        res = {}
        for d in names:
            pos = detect(d, x, sr, lib)
            res[d] = pos
            binned = {p * BINS // len(x) for p in pos}
            trb = [p // blk for p in pos]
            counted = [h for h in hs if any(abs(h - q) <= 4 for q in trb) or h * blk * BINS // len(x) not in binned]
            found = [h for h in counted if any(abs(h - q) <= 4 for q in trb)]
            t = tot[d]
            t["hits"] += len(counted)
            t["found"] += len(found)
            t["low"] += len([h for h in counted if h in low])
            t["lowfound"] += len([h for h in found if h in low])
            t["quiet"] += len([q for q in trb if q < len(db) and db[q:q + 4].max() < -24])
            t["n"] += len(pos)
            if name in confirmed:
                t["grid"].append(grid_share(pos, sr, confirmed[name]))
        if one:
            print(f"{name}: {len(x) / sr:.2f} s" + (f", tempo {confirmed[name]:.2f}" if name in confirmed else ""))
            print(f"  hits: {' '.join(f'{h * blk / sr:.3f}' + ('L' if h in low else '') for h in hs)}")
            for d in names:
                print(f"  {d:8} {' '.join(f'{p / sr:.3f}' for p in res[d])}")
            picture(x, sr, res, hs, blk, os.path.join(ROOT, "build", "onset_lab", os.path.splitext(name)[0] + ".png"))
    if one:
        return
    print(f"{folder}: {len(confirmed)} loops with a confirmed tempo for the grid score")
    print(f"{'detector':9} {'onsets':>7} {'hits found':>11} {'kicks found':>12} {'on the grid':>12} {'quiet':>6}")
    for d in names:
        t = tot[d]
        g = np.mean(t["grid"]) * 100 if t["grid"] else 0
        print(f"{d:9} {t['n']:7d} {100 * t['found'] / max(1, t['hits']):10.0f} % {100 * t['lowfound'] / max(1, t['low']):11.0f} %"
              f" {g:11.0f} % {t['quiet']:6d}")


def picture(x, sr, res, hs, blk, path):
    """the waveform with each detector's onsets in its own row of marks"""
    W, rowh = 1400, 16
    names = list(res)
    H = 300 + rowh * len(names)
    img = np.full((H, W, 3), 16, np.uint8)
    n, mid = len(x), 150
    xs = x / 32768
    for c, seg in enumerate(np.array_split(xs, W)):
        img[int(mid - seg.max() * 130):int(mid - seg.min() * 130) + 1, c] = (200, 205, 215)
    for h in hs:
        cx = int(h * blk / n * W)
        img[0:10, max(0, cx - 2):cx + 2] = (60, 220, 90)
    colours = [(235, 60, 60), (255, 170, 40), (80, 200, 255), (200, 120, 255), (120, 230, 140), (240, 240, 120)]
    for r, d in enumerate(names):
        y0 = 290 + r * rowh
        for p in res[d]:
            cx = int(p / n * W)
            img[y0:y0 + rowh - 3, max(0, cx - 1):cx + 1] = colours[r % len(colours)]
            img[20:280:4, cx] = colours[r % len(colours)] if r == 0 else img[20:280:4, cx]
    os.makedirs(os.path.dirname(path), exist_ok=True)
    ppm = path + ".ppm"
    with open(ppm, "wb") as f:
        f.write(b"P6 %d %d 255\n" % (W, H) + img.tobytes())
    label = "  ".join(f"row {k + 1}: {d}" for k, d in enumerate(names))
    subprocess.run(["magick", ppm, "-gravity", "south", "-background", "#101010", "-fill", "#c9ced6", "-pointsize", "14",
                    "-splice", "0x22", "-annotate", "+0+4", label, path], check=True)
    os.remove(ppm)
    print(f"  picture: {path}")


if __name__ == "__main__":
    main()
