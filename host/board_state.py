#!/usr/bin/env python3
"""Save the board's playing state to a JSON file and put it back (e.g. around a firmware flash).

  host/board_state.py save build/state.json
  host/board_state.py restore build/state.json

Saved: every synth parameter ("synth dump"; presets A / B and the morph first, then each one that
differs), the reverb's knobs and sends, the Twister's instrument, and each sampler voice's bank,
buffer, rate and pitch ("status"). Not saved: what only the Machinedrum's knobs hold for the
voices otherwise, a keep's undo. The bridge must not be running.
"""
import json
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ftdi_console import open_console

REV_KNOBS = ("size", "decay", "damp", "diffusion", "wander", "return", "glide", "spread", "glideMode", "shimmer",
             "shimInterval")


class Board:
    def __init__(self):
        self.f = open_console()
        self.read(0.3)

    def read(self, t):
        out, end = b"", time.time() + t
        while time.time() < end:
            d = self.f.read_data(4096)
            if d:
                out += d
            else:
                time.sleep(0.005)
        return out.decode(errors="replace").replace("\r", "")

    def cmd(self, line, wait=0.5):
        self.f.write_data(line.encode() + b"\r")
        return self.read(wait)

    def dump(self):
        return dict(re.findall(r"^P (\S+) (\S+)$", self.cmd("synth dump", 2.0), re.M))


def save(bd, path):
    st = {"synth": bd.dump()}
    rev = bd.cmd("rev", 1.0)
    m = re.search(r"rev: (.*?)  sends ([\d ]+)", rev)
    if m:
        st["rev"] = dict(re.findall(r"(\w+) (-?\d+)", m.group(1)))
        st["sends"] = [int(x) for x in m.group(2).split()]
    m = re.search(r"instrument (\d+)", bd.cmd("twister", 1.0))
    if m:
        st["twister"] = int(m.group(1))
    st["slots"] = [dict(slot=int(s), bank=int(b), buf=int(f), rate=r, pitch=p) for s, b, f, r, p in
                   re.findall(r"^slot (\d+): lib \d+ bank (\d+) buf (\d+) .*? rate ([\d.]+)  pitch ([\d.]+)",
                              bd.cmd("status", 1.5), re.M)]
    with open(path, "w") as f:
        json.dump(st, f, indent=1)
    print(f"saved: {len(st['synth'])} synth parameters, reverb {'rev' in st}, twister {st.get('twister')}, "
          f"{len(st['slots'])} voices -> {path}")


def restore(bd, path):
    st = json.load(open(path))
    syn = st.get("synth", {})
    for k in ("presetA", "presetB"):
        if k in syn:
            bd.cmd(f"synth {k} {syn[k]}")
    if "presetMorph" in syn:
        bd.cmd(f"synth presetMorph {syn['presetMorph']}", 1.0)
    now = bd.dump()
    for k, v in syn.items():  # not the presets or the morph again: that would apply the morph over the rest
        if now.get(k) != v and k not in ("presetA", "presetB", "presetMorph"):
            bd.cmd(f"synth {k} {v}", 0.3)
    left = [k for k, v in bd.dump().items() if syn.get(k, v) != v and abs(float(syn[k]) - float(v)) > 1e-4]
    for k, v in st.get("rev", {}).items():
        if k in REV_KNOBS:
            bd.cmd(f"rev {k} {v}", 0.3)
    for i, v in enumerate(st.get("sends", [])):
        bd.cmd(f"rev send{i} {v}", 0.3)
    if "twister" in st:
        bd.cmd(f"twister inst {st['twister']}", 0.3)
    for s in st.get("slots", []):
        bd.cmd(f"bank {s['slot']} {s['bank']}", 1.0)
        bd.cmd(f"buf {s['slot']} {s['buf']}", 0.5)
        bd.cmd(f"set {s['slot']} rate {s['rate']}", 0.3)
        bd.cmd(f"set {s['slot']} pitch {s['pitch']}", 0.3)
    print("restored" + (f"; synth parameters still different: {left}" if left else "; synth identical"))


def main():
    if len(sys.argv) != 3 or sys.argv[1] not in ("save", "restore"):
        sys.exit(__doc__)
    bd = Board()
    (save if sys.argv[1] == "save" else restore)(bd, sys.argv[2])


if __name__ == "__main__":
    main()
