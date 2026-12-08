#!/usr/bin/env python3
"""Synth presets 90..100 built around the generator LFOs (an LFO's shape 6..11: markov, walk,
chaos, net, 1/f, sieve; its mode the generator's variant, its phase the seed, its bounce the
character; fw/synth_ctl.h struct sy_gen, esp/gen/gen.h). On the LFO's page the bounce knob turns
each one from tame to wild while it plays (the chaos map through its period doublings, the net
from a fixed row to a changing one, the sieve from one residue class to six ...). They replace
the presets that were in 90..100 (the card backups keep those). As host/lpg_presets.py's: volume
1.5, a 12-tone scale drawn at random, scale map on.

  host/gen_presets.py make              the files into build/gen_presets/ (the board's format)
  host/gen_presets.py lab [90,95]       render each in the simulator (sim/obj_sfw, which stands in
                                        for the ESP's side of the generators): level, clipping
  host/gen_presets.py upload [--dry-run]
      onto the card through the board's console (host/lpg_presets.py upload: the patch kept and
      set back), writing over 90..100.

On the PC instead: the card mounted, build/gen_presets/*.json copied into its /presets (the
older 090_..100_ files removed first: the board takes a preset's number from its file name).
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import lpg_presets as lp  # noqa: E402

MARKOV, WALK, CHAOS, NET, PINK, SIEVE = range(6, 12)  # lfoNShape
lfo = lp.lfo  # lfo(n, shape, rate, bounce, mode, sync, phase=.., rise=.., delay=..)

# pitch routes: +-12 semitones over the knob, so a route's amount moves 24 x amount semitones
# from the LFO's -1 to +1; a markov of 3 states (mode 1) steps -1, 0, +1
OCTAVE, FIFTH = 0.5, 7 / 24

PRESETS = [
    # num, name, (A table, stand-in), (B table or None, stand-in), test notes, settings, mod routes
    (90, "markov octaves", ("big_reese", "saw"), ("saw", "saw"), [48],
     dict(mono=1, legato=1, porta=0.03, aUnison=2, aDetune=0.25, aLevel=0.2, bLevel=0.14, bFine=-8,
          subOn=1, subLevel=0.22, subOct=-1, slot1=1, cutoff=900, res=1.5, drive=0.1, env1A=0.003, env1R=0.15,
          env2D=0.25, env2S=0.2, **lfo(1, MARKOV, 4, -0.5, mode=1, sync=1, phase=0.3),
          **lfo(2, 0, 0.25, 0, mode=2, sync=1)),
     [("lfo1", "pitch", OCTAVE), ("lfo2", "cutoff", 0.15), ("env2", "cutoff", 0.25)]),
    (91, "markov fifths", ("Core__Harmonic_Saws_1", "saw"), None, [60],
     dict(aLevel=0.9, aUnison=2, aDetune=0.15, cutoff=1800, res=1, env1A=0.002, env1D=0.4, env1S=0.25,
          env1R=0.3, env2D=0.2, env2S=0, fxSend=0.3, **lfo(1, MARKOV, 4, 0.4, mode=1, sync=1, phase=0.55)),
     [("lfo1", "pitch", FIFTH), ("env2", "cutoff", 0.3), ("vel", "cutoff", 0.08)]),
    (92, "bifurcation bass", ("saw", "saw"), None, [36],
     dict(mono=1, legato=1, porta=0.02, aLevel=0.12, subOn=1, subLevel=0.1, subOct=-1, slot1=1, cutoff=400,
          res=2.5, drive=0.1, env1A=0.003, env1R=0.15, **lfo(1, CHAOS, 4, 0.15, mode=0, sync=1, phase=0.4),
          **lfo(2, 0, 0.125, 0, mode=2, sync=1)),
     [("lfo1", "cutoff", 0.35), ("lfo1", "drive", 0.2), ("lfo2", "aPos", 0.3)]),
    (93, "chaos grit", ("saw", "saw"), None, [55],
     dict(mono=1, porta=0.04, aWarp=1, aWarpAmt=0.3, aLevel=0.4, cutoff=2500, res=1.2, drive=0.15,
          env1A=0.003, env1R=0.2, **lfo(1, CHAOS, 8, 0.6, mode=1, sync=1, phase=0.2)),
     [("lfo1", "aWarpAmt", 0.5), ("lfo1", "cutoff", 0.2)]),
    (94, "neural pluck", ("Vox__Robot_Formants", "basic"), None, [60],
     dict(lp.PLUCK, aLevel=0.9, cutoff=150, res=3, env1R=0.8, fxSend=0.25,
          **lfo(1, NET, 4, -0.7, mode=1, sync=1, phase=0.6)),
     [("lfo1", "cutoff", 0.3), ("lfo1", "aPos", 0.5), ("env2", "cutoff", 0.3), ("vel", "cutoff", 0.06)]),
    (95, "neural bassline", ("saw", "saw"), None, [36],
     dict(mono=1, legato=1, porta=0.03, aLevel=1, subOn=1, subLevel=0.6, subOct=-1, slot1=1, slot2=2,
          morphX=0.5, cutoff=600, res=3, drive=0.3, env1A=0.003, env1R=0.15, env2D=0.2, env2S=0.1,
          **lfo(1, NET, 4, -1, mode=2, sync=1, phase=0.35)),
     [("lfo1", "morphX", 0.6), ("lfo1", "cutoff", 0.25), ("env2", "cutoff", 0.3)]),
    (96, "pink drift pad", ("Vox__Chorale", "basic"), ("Vox__Whispy", "sine"), [48, 55, 63],
     dict(aUnison=3, aDetune=0.2, aLevel=0.35, bLevel=0.28, cutoff=3000, res=0.9, env1A=0.8, env1R=2,
          fxSend=0.5, **lfo(1, PINK, 30, 0, mode=8, phase=0.15), **lfo(2, PINK, 20, 0.3, mode=6, phase=0.7)),
     [("lfo1", "aPos", 0.35), ("lfo1", "cutoff", 0.15), ("lfo2", "bPos", 0.35), ("lfo2", "bFine", 0.08)]),
    (97, "brown wind", ("sine", "sine"), None, [60],
     dict(aLevel=0, noiseOn=1, noiseLevel=1, slot1Type=1, cutoff=900, res=1.8, drive=0.45, filtKey=0.3, env1A=0.6,
          env1R=2.5, fxSend=0.6, **lfo(1, PINK, 40, 1, mode=8, phase=0.25), **lfo(2, PINK, 15, 0.5, mode=6, phase=0.9)),
     [("lfo1", "cutoff", 0.45), ("lfo2", "res", 0.2), ("lfo2", "noiseLevel", 0.15)]),
    (98, "gendy drone", ("Sweepers__Harmonic_Mean", "fold"), None, [36, 43, 48],
     dict(aLevel=0.35, aUnison=2, aDetune=0.1, slot1=0, slot2=1, morphX=0.4, cutoff=1500, res=1.5, env1A=1.2,
          env1R=2.5, fxSend=0.45, **lfo(1, WALK, 40, 0.45, mode=1, phase=0.1),
          **lfo(2, WALK, 12, -0.6, mode=0, phase=0.45)),
     [("lfo1", "pitch", 0.02), ("lfo1", "aPos", 0.6), ("lfo2", "morphX", 0.5), ("lfo2", "cutoff", 0.2)]),
    (99, "sieve gate", ("saw", "saw"), ("square", "square"), [55, 58, 62],
     dict(aUnison=2, aDetune=0.2, aLevel=0.5, bLevel=0.35, slot1=3, slot1Type=0, cutoff=600, res=1.5,
          env1A=0.01, env1D=1, env1S=1, env1R=0.4, fxSend=0.35, **lfo(1, SIEVE, 4, -0.2, mode=1, sync=1, phase=0.4)),
     [("lfo1", "cutoff", 0.5)]),
    (100, "prime gate", ("pwm", "pwm"), None, [48],
     dict(aLevel=1, slot1=3, slot1Type=0, cutoff=250, res=2.5, drive=0.3, pitch=6, env1A=0.003, env1D=1, env1S=1,
          env1R=0.3, fxSend=0.3, **lfo(1, SIEVE, 8, -1, mode=3, sync=1, phase=0.2),
          **lfo(2, SIEVE, 8, -1, mode=0, sync=1, phase=0.8)),
     [("lfo1", "cutoff", 0.7), ("lfo2", "pitch", 0.25)]),
]

lp.PRESETS = PRESETS
lp.OUT = os.path.join(lp.ROOT, "build", "gen_presets")
lp.SEED = 20261207
lp.REPLACE = set(range(90, 101))
lp.LAB_N = 192000  # 4 s: the generators' patterns

if __name__ == "__main__":
    lp.main(__doc__)
