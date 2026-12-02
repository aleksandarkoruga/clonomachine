#!/usr/bin/env python3
"""The low-pass gate (Parker & D'Angelo, "A digital model of the Buchla lowpass-gate", DAFx-13) in
floating point, twice: in the paper's physical units (its topology-preserving model, eqs. 14-26:
trapezoidal integrators and differentiator, the delay-free loop solved, the tanh limiter in the
resonance path linearised around the last output) and in the normalised form the filter engine
runs (scripts/synth_asm.py "lpg" / "lpgnl": every coefficient times f = 1 / (2 fs), the
differentiator's state times f, so all of it fits Q8.24). Checks that the two agree, sweeps the
modes for gain and stability, and prints the normalised ranges.

  python3 host/lpg_ref.py
"""
import math
import random
import sys

FS2 = 96000.0                     # the filter engine's rate (2x the sample rate)
C1, C2, C3_LP = 1e-9, 220e-12, 4.7e-9
R_MIN = 1450.0                    # the vactrol fully lit
MODES = {                         # name: (R_alpha, C3)
    "both": (5e6, 0.0),
    "vca": (5e3, 0.0),
    "lowpass": (5e6, C3_LP),
}


def a_max(r_alpha, rf, c3):
    """the feedback gain at which the lowpass mode starts to oscillate (eq. 11)"""
    return (2 * C1 * r_alpha + (C2 + c3) * (r_alpha + rf)) / (c3 * r_alpha)


class Physical:
    """the paper's model, its own units"""

    def __init__(self):
        self.sx = self.so = self.sd = self.xo = 0.0

    def step(self, x, rf, r_alpha, c3, a, nonlin):
        f = 0.5 / FS2
        a1 = 1 / (C1 * rf)
        a2 = -(1 / rf + 1 / r_alpha) / C1
        b1 = 1 / (rf * C2)
        b2 = -2 / (rf * C2)
        b3 = 1 / (rf * C2)
        b4 = c3 / C2
        d1, d2 = a, -1.0
        dx = 1 / (1 - b2 * f)
        do = 1 / (1 - a2 * f)
        if nonlin:
            th = math.tanh(self.xo)
            dth = 1 - th * th
            e = th - self.xo * dth          # the tangent's offset (eq. 24)
        else:
            dth, e = 1.0, 0.0
        dmas = 1 / (1 - dx * (f * f * b3 * do * a1 + b4 * f * d1 * dth * do * a1 + b4 * d2))
        yx = (self.sx + f * b1 * x + f * b3 * do * self.so + f * b4 * (self.sd + d1 * e / f)
              + b4 * d1 * dth * do * self.so) * dx * dmas
        yo = (self.so + f * a1 * yx) * do
        yd = self.sd + d1 * e / f + (d1 * dth * yo + d2 * yx) / f
        self.sx += 2 * f * (b1 * x + b2 * yx + b3 * yo + b4 * yd)
        self.so += 2 * f * (a1 * yx + a2 * yo)
        self.sd = -(self.sd + 2 * d1 * e / f) - 2 * (d1 * dth * yo + d2 * yx) / f
        self.xo = yo
        return yo


class Normalised:
    """the engine's form: A1 = f / (C1 Rf) (the vactrol), Aal = f / (C1 R_alpha), c12 = C1 / C2,
    b4 = C3 / C2, ka = the feedback gain, SD = f sd"""

    def __init__(self):
        self.sx = self.so = self.sd = self.yo = 0.0

    def step(self, x, A1, Aal, b4, ka, nonlin):
        B1 = A1 * (C1 / C2)
        dx = 1 / (1 + 2 * B1)
        do = 1 / (1 + A1 + Aal)
        if nonlin:
            th = math.tanh(self.yo)
            dth = 1 - th * th
            ad = ka * dth
            ae = ka * (th - self.yo * dth)
        else:
            ad, ae = ka, 0.0
        dm = 1 / (1 + dx * (b4 - do * A1 * (B1 + b4 * ad)))
        ds = do * self.so
        yx = (self.sx + B1 * x + B1 * ds + b4 * (self.sd + ae) + b4 * ad * ds) * dx * dm
        yo = (self.so + A1 * yx) * do
        yd = self.sd + ae + ad * yo - yx
        self.sx += 2 * B1 * (x - 2 * yx + yo) + 2 * b4 * yd
        self.so += 2 * (A1 * (yx - yo) - Aal * yo)
        self.sd = 2 * yx - self.sd - 2 * ae - 2 * ad * yo
        self.yo = yo
        return yo


def norm_coefs(rf, r_alpha, c3, a):
    f = 0.5 / FS2
    return f / (C1 * rf), f / (C1 * r_alpha), c3 / C2, a


def agree():
    rnd = random.Random(1)
    worst = 0.0
    for mode, (ra, c3) in MODES.items():
        for nonlin in (False, True) if c3 else (False,):
            p, n = Physical(), Normalised()
            for i in range(20000):
                # the vactrol sweeping over its range, the feedback near its limit
                rf = 2e3 * 10 ** (2.5 * (0.5 + 0.5 * math.sin(i / 3000.0)))
                a = 0.9 * a_max(ra, rf, c3) if c3 else 0.0
                x = 0.8 * math.sin(2 * math.pi * 110 * i / FS2) + 0.2 * (rnd.random() - 0.5)
                y0 = p.step(x, rf, ra, c3, a, nonlin)
                y1 = n.step(x, *norm_coefs(rf, ra, c3, a), nonlin)
                worst = max(worst, abs(y0 - y1))
            print(f"  {mode:8s}{' (limiter)' if nonlin else '':10s} physical vs normalised: max diff {worst:.2e}")
    return worst < 1e-6


def gain_and_ranges():
    """DC gain over the vactrol's range, the normalised coefficients' extremes"""
    print("  DC gain (eq. 12: R_alpha / (R_alpha + 2 Rf)) and the normalised A1 / B1:")
    for mode, (ra, c3) in MODES.items():
        row = []
        for rf in (R_MIN, 10e3, 100e3, 1e6, 10e6):
            n = Normalised()
            A1, Aal, b4, _ = norm_coefs(rf, ra, c3, 0.0)
            for _ in range(200000 if rf > 1e6 else 20000):
                y = n.step(1.0, A1, Aal, b4, 0.0, False)
            row.append(f"Rf {rf:8.0f}: {y:6.3f}")
        print(f"    {mode:8s} " + "  ".join(row))
    f = 0.5 / FS2
    print(f"    A1 at Rf min {f / (C1 * R_MIN):.4f}, B1 {f / (C2 * R_MIN):.3f}; "
          f"Aal both {f / (C1 * 5e6):.2e}, vca {f / (C1 * 5e3):.3f}; b4 lowpass {C3_LP / C2:.3f}; "
          f"a_max (Rf -> 0) {a_max(5e6, 0, C3_LP):.4f}")


def stable():
    """the lowpass modes near a_max hold a bounded output; the limiter lets it go past"""
    ok = True
    for nonlin, an in ((False, 0.98), (True, 1.1)):
        for rf in (2e3, 20e3, 200e3, 2e6):
            n = Normalised()
            A1, Aal, b4, _ = norm_coefs(rf, 5e6, C3_LP, 0.0)
            ka = an * a_max(5e6, 0, C3_LP)
            peak = 0.0
            for i in range(96000):
                x = 1.0 if i < 10 else 0.0
                y = n.step(x, A1, Aal, b4, ka, nonlin)
                if i > 48000:
                    peak = max(peak, abs(y))
            bounded = peak < 20
            ok &= bounded
            print(f"    lowpass{' limiter' if nonlin else ''} a = {an:.2f} a_max, Rf {rf:8.0f}: "
                  f"peak after 0.5 s {peak:.3g} {'ok' if bounded else 'UNBOUNDED'}")
    return ok


if __name__ == "__main__":
    print("the two forms")
    ok = agree()
    print("gain and ranges")
    gain_and_ranges()
    print("stability")
    ok &= stable()
    print("all ok" if ok else "FAILED")
    sys.exit(0 if ok else 1)
