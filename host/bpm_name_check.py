#!/usr/bin/env python3
"""The loop tempos the board uses, against the tempo a file's name declares: a benchmark for the
tempo detection. Reads a card (or a copy of it) without writing anything.

  host/bpm_name_check.py CARD_DIR [folder ...]     default folders: drums melody
  host/bpm_name_check.py --loose CARD_DIR          also a lone 60..200 number ("loop_172", "beat(110)",
                                                   "170break"; not "80s"): likely a tempo, less sure
  host/bpm_name_check.py --source DIR CARD_DIR     the files' originals (found by name under DIR):
                                                   a tempo in their folders' names ("160BPM/") too
  --fit                                            for the ones that differ: how well each tempo's 16th
                                                   grid fits the file's transients (the board's detector,
                                                   fw/transients.c; the PC tool's grid score; chance ~24 %)
  -v                                               every file, not only the ones off by 0.5 % or more

The board's tempo of a file: the PC tool's (host/prepare_sd.cpp: bpm_x100 in the folder's .smpidx,
for loops that aren't 2^k beats), else SC's rule from the length (2^k beats, folded into 100..200
bpm; fw/samples.c samples_track_bpm_q16). The name's tempo: the same rule as wav_name_bpm_milli in
fw/wavutil.c ("<n>bpm", "<n> bpm", "<n>_bpm", "bpm<n>", "bpm_<n>", 40..300). The board folds every
tempo into 100..200, so the declared one is compared folded too (an octave apart is the same).
Note: the PC tool already gives the name's tempo a small say in close calls, so where it set the
tempo the name isn't entirely independent.
"""
import math
import os
import re
import struct
import sys

REC = struct.Struct("<80sIHHIIIIBBhBBH")  # struct idx_rec (fw/samples.c), 112 bytes
SPLIT_S = 60                               # WAV_SPLIT_SECONDS (fw/wavutil.h)


def name_bpm(name):
    """wav_name_bpm_milli's rule, in bpm (0: none)"""
    sep = " _-"
    low = name.lower()
    for p in range(len(low) - 2):
        if low[p:p + 3] != "bpm":
            continue
        e = p
        if e > 0 and name[e - 1] in sep:
            e -= 1
        q = e
        while q > 0 and name[q - 1].isdigit() and e - q < 3:
            q -= 1
        if q < e and 40 <= int(name[q:e]) <= 300:
            return int(name[q:e])
        r = p + 3
        if r < len(name) and name[r] in sep:
            r += 1
        d = ""
        while r < len(name) and name[r].isdigit() and len(d) < 3:
            d += name[r]
            r += 1
        if d and 40 <= int(d) <= 300:
            return int(d)
    return 0


def loose_bpm(name):
    """a lone 2-3 digit number 60..200 that isn't a decade ("80s") or a decimal: likely a tempo"""
    stem = os.path.splitext(name)[0]
    nums = [int(m) for m in re.findall(r"(?<![\d.])(\d{2,3})(?![\d.]|s\b|s )", stem) if 60 <= int(m) <= 200]
    return nums[0] if len(nums) == 1 else 0


def find_originals(src):
    """{file name, lower case: [paths under src]}"""
    out = {}
    for root, _, files in os.walk(src):
        for f in files:
            if f.lower().endswith(".wav"):
                out.setdefault(f.lower(), []).append(os.path.join(root, f))
    for k in out:
        out[k] = [(p, os.path.relpath(os.path.dirname(p), src)) for p in out[k]]
    return out


def wav_frames(path):
    """a WAV file's frame count from its header (0 if it can't tell)"""
    try:
        with open(path, "rb") as f:
            if f.read(4) != b"RIFF" or (f.read(4) and f.read(4) != b"WAVE"):
                return 0
            bpf = 0
            while True:
                h = f.read(8)
                if len(h) < 8:
                    return 0
                cid, size = h[:4], struct.unpack("<I", h[4:])[0]
                if cid == b"fmt ":
                    d = f.read(size + (size & 1))
                    ch, bits = struct.unpack("<H", d[2:4])[0], struct.unpack("<H", d[14:16])[0]
                    bpf = ch * bits // 8
                elif cid == b"data":
                    return size // bpf if bpf else 0
                else:
                    f.seek(size + (size & 1), 1)
    except OSError:
        return 0


def folder_bpm(cands, frames):
    """a tempo in the original's folder names (the nearest folder first): (bpm, folder) or (0, "").
    Several originals of that name: the one as long as the card's copy, if one is."""
    if len(cands) > 1:
        same = [c for c in cands if wav_frames(c[0]) == frames]
        cands = same or cands
        tempos = {name_bpm(os.path.basename(d)) for _, rel in cands for d in [rel]}
        if len(cands) > 1 and len(tempos) > 1:
            return 0, ""  # the copies' folders disagree
    for _, rel in cands[:1]:
        parts = rel.split(os.sep)
        for part in reversed(parts):
            b = name_bpm(part)
            if b:
                return b, part + "/"
    return 0, ""


TR_WRAP = r"""
#include "transients.h"
static const int16_t* g_x;
static int16_t get(void* c, uint32_t i) { (void)c; return g_x[i]; }
int tr_all(const int16_t* x, uint32_t n, uint32_t* pos) { g_x = x; return tr_analyse(get, 0, n, 0, pos, 0); }
"""


def transients_lib():
    """the board's transient detector (fw/transients.c), built for the PC"""
    import ctypes
    import subprocess
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    out = os.path.join(root, "build", "bpm_check")
    os.makedirs(out, exist_ok=True)
    wrap, so = os.path.join(out, "tr_all.c"), os.path.join(out, "libtr.so")
    with open(wrap, "w") as f:
        f.write(TR_WRAP)
    src = os.path.join(root, "fw", "transients.c")
    if not os.path.exists(so) or os.path.getmtime(src) > os.path.getmtime(so):
        subprocess.run(["gcc", "-O2", "-shared", "-fPIC", "-I", os.path.join(root, "fw"), "-o", so, src, wrap], check=True)
    lib = ctypes.CDLL(so)
    lib.tr_all.argtypes = [ctypes.c_void_p, ctypes.c_uint32, ctypes.POINTER(ctypes.c_uint32)]
    return lib


def onsets(lib, path):
    """the strongest transients anywhere (as the PC tool's tempo fit takes them), in samples"""
    import ctypes
    import numpy as np
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from e16_sim import read_wav
    got = read_wav(path, max_s=SPLIT_S)
    if not got:
        return [], 1
    x, sr = got
    x = np.ascontiguousarray(x)
    pos = (ctypes.c_uint32 * 64)()
    n = lib.tr_all(x.ctypes.data, len(x), pos)
    return [pos[k] for k in range(n)], sr


def grid_fit(pos, sr, bpm):
    """host/prepare_sd.cpp's grid_fit: the share of transients within 12 % of a 16th of the
    best-phased 16th grid at bpm"""
    d = sr * 60.0 / bpm / 4
    c = sum(math.cos(2 * math.pi * ((p / d) % 1)) for p in pos)
    s = sum(math.sin(2 * math.pi * ((p / d) % 1)) for p in pos)
    phi = (math.atan2(s, c) / (2 * math.pi)) % 1
    hits = sum(1 for p in pos if min(abs((p / d) % 1 - phi), 1 - abs((p / d) % 1 - phi)) < 0.12)
    return hits / len(pos)


def fold(bpm):
    while bpm < 100:
        bpm *= 2
    while bpm > 200:
        bpm /= 2
    return bpm


def length_bpm(frames, sr):
    """samples_track_bpm_q16: 60 sr 2^k / frames, folded into 100..200"""
    return fold(60.0 * sr / frames)


def read_index(path):
    with open(path, "rb") as f:
        d = f.read()
    magic, version, count, size = struct.unpack("<4I", d[:16])
    assert magic == 0x58444953 and size == REC.size, f"{path}: not an index this reads ({version}, {size})"
    out = []
    for k in range(count):
        r = REC.unpack_from(d, 16 + k * size)
        name = r[0].split(b"\0")[0].decode("utf-8", "replace")
        out.append({"name": name, "sr": r[6], "frames": r[7], "bpm_x100": r[13]})
    return out


def main():
    args = sys.argv[1:]
    loose, verbose, fit = "--loose" in args, "-v" in args, "--fit" in args
    source = None
    if "--source" in args:
        k = args.index("--source")
        source = args[k + 1]
        del args[k:k + 2]
    args = [a for a in args if a not in ("--loose", "-v", "--fit")]
    lib = transients_lib() if fit else None
    originals = find_originals(source) if source else {}
    if not args:
        sys.exit(__doc__)
    card, folders = args[0], args[1:] or ["drums", "melody"]
    rows = []
    for folder in folders:
        idx = os.path.join(card, folder, ".smpidx")
        if not os.path.exists(idx):
            print(f"{folder}: no .smpidx")
            continue
        for r in read_index(idx):
            base = os.path.basename(r["name"])
            nb, why = name_bpm(base), "name"
            if not nb and loose:
                nb, why = loose_bpm(base), "name?"
            fb, where = folder_bpm(originals.get(base.lower(), []), r["frames"]) if originals else (0, "")
            if fb and nb and abs(fold(fb) / fold(nb) - 1) > 0.005:
                print(f"  {base}: the name says {nb}, its folder {where} {fb}")
            if not nb and fb:
                nb, why = fb, "folder"
            if not nb or not r["frames"] or not r["sr"]:
                continue
            secs = r["frames"] / r["sr"]
            how = "PC fit" if r["bpm_x100"] else "length"
            board = r["bpm_x100"] / 100 if r["bpm_x100"] else length_bpm(r["frames"], r["sr"])
            want = fold(nb)
            err = (board / want - 1) * 100
            rows.append((folder, r["name"], nb, want, board, err, how, secs, why,
                         os.path.join(card, folder, r["name"])))
    if not rows:
        print("no file names with a tempo")
        return
    rows.sort(key=lambda x: -abs(x[5]))
    print(f"{'folder':7} {'file':40} {'says':>5} {'by':6} {'folded':>7} {'board':>7} {'off %':>7}  {'from':6}  "
          f"{'length':>8}  beats at the declared tempo")
    for folder, name, nb, want, board, err, how, secs, why, path in rows:
        if abs(err) < 0.5 and not verbose:
            continue
        beats = secs * want / 60
        extra = (secs - round(beats) * 60 / want) * 1000
        split = f"  (split: >{SPLIT_S} s)" if secs > SPLIT_S else ""
        fits = ""
        if lib and abs(err) >= 0.5:
            pos, sr = onsets(lib, path)
            if len(pos) >= 4:
                fd, fbd = grid_fit(pos, sr, want), grid_fit(pos, sr, board)
                fits = f"  fit: declared {fd * 100:3.0f} %, board {fbd * 100:3.0f} % ({len(pos)} hits)"
            else:
                fits = f"  fit: {len(pos)} hits, too few"
        print(f"{folder:7} {name[:40]:40} {nb:5d} {why:6} {want:7.2f} {board:7.2f} {err:+7.2f}  {how:6}  {secs:6.2f} s"
              f"  {beats:6.2f} = {round(beats)} {extra:+6.0f} ms{split}{fits}")
    n = len(rows)
    for tol in (0.5, 2, 5):
        ok = sum(1 for r in rows if abs(r[5]) <= tol)
        print(f"within {tol:>3} %: {ok} of {n} ({100 * ok / n:.0f} %)")
    for how in ("length", "PC fit"):
        sel = [r for r in rows if r[6] == how]
        if sel:
            ok = sum(1 for r in sel if abs(r[5]) <= 2)
            print(f"  the board's tempo from {how:6}: {ok} of {len(sel)} within 2 %")
    for why in ("name", "name?", "folder"):
        sel = [r for r in rows if r[8] == why]
        if sel:
            ok = sum(1 for r in sel if abs(r[5]) <= 0.5)
            print(f"  declared by the {why:6}: {ok} of {len(sel)} within 0.5 %")


if __name__ == "__main__":
    main()
