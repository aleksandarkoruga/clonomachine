#!/usr/bin/env python3
"""The transients the board uses, against the hits a plain level meter hears: a benchmark for the
transient detection (fw/transients.c). Reads a card (or a copy of it) without writing anything.

  host/transient_check.py CARD_DIR [folder]            the folder's summary (default: drums)
  host/transient_check.py CARD_DIR [folder] --file F   one file: its transients, its hits, and a
                                                       picture (build/transient_check/F.png)

The board's transients: the folder's .smptr (the cache the board reads; files split into parts
are left out). A hit: the level in 5 ms blocks jumping 10 dB over the 15 ms before, to -14 dB of
the file's loudest or more, at most one per 40 ms. A hit counts as missed when no transient is
within 20 ms and its 1/64 of the sample has none either (the detector keeps the strongest per
1/64 on purpose). Missed hits are split into low (most of their first 20 ms below ~200 Hz:
kicks) and bright. The hits are a rough reference, not the truth: a picture says more.
"""
import os
import struct
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bpm_name_check as B  # noqa: E402
from e16_sim import read_wav  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
BINS = 64       # TR_BINS (fw/transients.h)
SPLIT_S = 60    # WAV_SPLIT_SECONDS (fw/wavutil.h)


def fnv(h, b):
    for c in b:
        h = ((h ^ c) * 16777619) & 0xFFFFFFFF
    return h


def board_transients(card, folder):
    """{(name hash, file size): positions} from the folder's .smptr (fw/samples.c trf_*)"""
    with open(os.path.join(card, folder, ".smptr"), "rb") as f:
        t = f.read()
    magic, ver, n, size = struct.unpack("<4I", t[:16])
    assert magic == 0x4E525453 and size == 16, "not a transient cache this reads"
    out, o = {}, 16
    for _ in range(n):
        fs, _, _, h, nn, _, _ = struct.unpack("<IHHIBBh", t[o:o + 16])
        o += 16
        out[(h, fs)] = struct.unpack(f"<{nn}I", t[o:o + 4 * nn])
        o += 4 * nn
    return out, ver


def files(card, folder):
    with open(os.path.join(card, folder, ".smpidx"), "rb") as f:
        d = f.read()
    for k in range(struct.unpack("<4I", d[:16])[2]):
        r = B.REC.unpack_from(d, 16 + k * B.REC.size)
        yield r[0].split(b"\0")[0].decode("utf-8", "replace"), r[1], r[6], r[7]


def hits(x, sr):
    """(5 ms block, level in dB per block, hit blocks)"""
    blk = sr // 200
    m = len(x) // blk
    e = np.sqrt(np.mean(x[:m * blk].reshape(m, blk) ** 2, axis=1)) + 1e-3
    db = 20 * np.log10(e / e.max())
    hs = [i for i in range(3, m) if db[i] > -14 and db[i] - db[i - 3:i].min() > 10]
    hs = [h for j, h in enumerate(hs) if j == 0 or h - hs[j - 1] > 8]
    return blk, db, hs


def low_share(seg, sr):
    a = 1 - np.exp(-2 * np.pi * 200 / sr)
    lp, acc = np.zeros_like(seg), 0.0
    for i, v in enumerate(seg):
        acc += a * (v - acc)
        lp[i] = acc
    return float((lp ** 2).sum() / max(1e-9, (seg ** 2).sum()))


def check(x, sr, tr):
    blk, db, hs = hits(x, sr)
    m = len(db)
    trb = [p // blk for p in tr]
    binned = {p * BINS // len(x) for p in tr}
    missed = [h for h in hs if not any(abs(h - q) <= 4 for q in trb) and h * blk * BINS // len(x) not in binned]
    quiet = [q for q in trb if q < m and db[q:q + 4].max() < -24]
    low = [h for h in missed if low_share(x[h * blk:h * blk + 4 * blk], sr) > 0.6]
    return hs, missed, low, quiet, blk


def picture(x, sr, tr, hs, missed, blk, path):
    W, H = 1400, 360
    img = np.full((H, W, 3), 16, np.uint8)
    n, mid = len(x), H // 2 - 20
    xs = x / 32768
    for c, seg in enumerate(np.array_split(xs, W)):
        img[int(mid - seg.max() * 140):int(mid - seg.min() * 140) + 1, c] = (200, 205, 215)
    d = np.abs(np.diff(xs, prepend=xs[0]))  # what the detector listens to: the sample-to-sample change
    hf = np.array([s.sum() for s in np.array_split(d, W)])
    hf /= max(hf.max(), 1e-9)
    for c in range(W):
        img[H - 1 - int(hf[c] * 60):H, c] = (90, 140, 230)
    for p in tr:  # the board's transients: red lines
        cx = int(p / n * W)
        img[0:H - 70, max(0, cx - 1):cx + 1] = (235, 60, 60)
    for h in hs:  # hits: green marks on top, yellow if missed
        cx = int(h * blk / n * W)
        img[0:18, max(0, cx - 2):cx + 2] = (240, 200, 40) if h in missed else (60, 220, 90)
    for s in range(int(n / sr * 10) + 1):  # 100 ms ticks
        cx = int(s * sr / 10 / n * W)
        if cx < W:
            img[H - 72:H - 66 if s % 5 else H - 60, cx] = (120, 120, 120)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    ppm = path + ".ppm"
    with open(ppm, "wb") as f:
        f.write(b"P6 %d %d 255\n" % (W, H) + img.tobytes())
    subprocess.run(["magick", ppm, path], check=True)
    os.remove(ppm)


def main():
    args = sys.argv[1:]
    one = None
    if "--file" in args:
        k = args.index("--file")
        one = args[k + 1]
        del args[k:k + 2]
    if not args:
        sys.exit(__doc__)
    card, folder = args[0], (args[1] if len(args) > 1 else "drums")
    cache, ver = board_transients(card, folder)
    rows = []
    for name, fsize, sr, frames in files(card, folder):
        if one and name != one:
            continue
        if not sr or frames / sr > SPLIT_S:
            continue
        tr = cache.get((fnv(2166136261, name.encode()), fsize))
        got = read_wav(os.path.join(card, folder, name)) if tr is not None else None
        if not got:
            continue
        x, sr = got
        x = x.astype(float)
        hs, missed, low, quiet, blk = check(x, sr, tr)
        rows.append((name, len(tr), len(hs), len(missed), len(low), len(quiet)))
        if one:
            ms = lambda b: f"{b * blk / sr:.3f}"
            print(f"{name}: {len(x) / sr:.2f} s")
            print("  the board's transients (s):", " ".join(f"{p / sr:.3f}" for p in tr))
            print("  hits (s):                  ", " ".join(ms(h) for h in hs))
            print("  missed:                    ", " ".join(ms(h) + (" low" if h in low else "") for h in missed))
            print("  in a quiet place:          ", " ".join(ms(q) for q in quiet))
            path = os.path.join(ROOT, "build", "transient_check", os.path.splitext(name)[0] + ".png")
            picture(x, sr, tr, hs, missed, blk, path)
            print(f"  picture: {path}  (red: the board's transients; on top green: hits, yellow: missed;"
                  f" blue at the foot: what the detector listens to)")
    if one or not rows:
        return
    S = np.array([r[1:] for r in rows])
    print(f"{folder}: {len(rows)} files (not split), cache version {ver}")
    print(f"  the board's transients: {S[:, 0].sum()}, hits: {S[:, 1].sum()}")
    print(f"  hits missed: {S[:, 2].sum()} ({100 * S[:, 2].sum() / max(1, S[:, 1].sum()):.0f} %), "
          f"low ones (kicks): {S[:, 3].sum()} ({100 * S[:, 3].sum() / max(1, S[:, 2].sum()):.0f} % of the missed)")
    print(f"  transients in a quiet place: {S[:, 4].sum()} ({100 * S[:, 4].sum() / max(1, S[:, 0].sum()):.0f} %)")
    print(f"  files missing a third of their hits or more: {sum(1 for r in rows if r[2] and r[3] / r[2] >= 1 / 3)}")
    rows.sort(key=lambda r: -(r[3] / max(1, r[2])))
    print("  the most missed (transients, hits, missed, low, quiet):")
    for r in rows[:10]:
        print(f"    {r[0][:44]:44} {r[1]:3d} {r[2]:3d} {r[3]:3d} {r[4]:3d} {r[5]:3d}")


if __name__ == "__main__":
    main()
