#!/usr/bin/env python3
"""Level over time and envelope modulation of WAV renders (the phase vocoder's lab renders):
RMS per window in dB, and how strongly the envelope moves at a given rate (e.g. the PV's grain
rate: a Paulstretch that flutters shows a peak there).

  host/wav_stats.py a.wav [b.wav ...] [--win 0.5] [--mod HZ]
"""
import argparse
import math
import struct
import wave


def read(path):
    w = wave.open(path)
    n, ch, sw, rate = w.getnframes(), w.getnchannels(), w.getsampwidth(), w.getframerate()
    raw = w.readframes(n)
    if sw == 2:
        x = struct.unpack(f"<{n * ch}h", raw)
        x = [v / 32768 for v in x[::ch]]
    elif sw == 4:
        x = struct.unpack(f"<{n * ch}f", raw)[::ch]
    else:
        raise SystemExit(f"{path}: {sw}-byte samples")
    return x, rate


def modulation(x, rate, hz):
    """the envelope's component at hz relative to its mean (0: none, 1: fully modulated)"""
    # envelope: |x| smoothed over a quarter period of hz
    k = max(1, int(rate / hz / 4))
    env, acc = [], 0.0
    a = [abs(v) for v in x]
    for i, v in enumerate(a):
        acc += v
        if i >= k:
            acc -= a[i - k]
        env.append(acc / k)
    mean = sum(env) / len(env) or 1e-12
    re = sum(e * math.cos(2 * math.pi * hz * i / rate) for i, e in enumerate(env))
    im = sum(e * math.sin(2 * math.pi * hz * i / rate) for i, e in enumerate(env))
    return 2 * math.hypot(re, im) / len(env) / mean


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("wavs", nargs="+")
    ap.add_argument("--win", type=float, default=1.0, help="seconds per level value")
    ap.add_argument("--mod", type=float, default=0, help="report the envelope's modulation at this rate")
    a = ap.parse_args()
    for p in a.wavs:
        x, rate = read(p)
        n = int(a.win * rate)
        levels = []
        for i in range(0, len(x) - n + 1, n):
            s = sum(v * v for v in x[i:i + n]) / n
            levels.append(10 * math.log10(s) if s > 1e-12 else -120)
        line = f"{p.split('/')[-1]:<34} " + " ".join(f"{l:6.1f}" for l in levels)
        if a.mod:
            line += f"  | mod@{a.mod:g}Hz {modulation(x, rate, a.mod):.3f}"
        print(line)


if __name__ == "__main__":
    main()
