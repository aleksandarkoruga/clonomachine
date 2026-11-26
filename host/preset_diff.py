#!/usr/bin/env python3
"""Which of the card's presets differ from a folder of preset files (e.g. the set first copied
to the card): each preset is loaded on the board ("synth load"), its parameters read back
("synth dump") and compared with the file of the same number. Only reads the card; the synth's
presets A / B and patch change while it runs (host/board_state.py puts them back).

  host/preset_diff.py <folder with NNN_name.json> [--tol 0.002] [--only 1,17,40]

The bridge must not be running.
"""
import argparse
import glob
import json
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ftdi_console import open_console


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("--tol", type=float, default=0.002, help="relative difference that counts")
    ap.add_argument("--only", default="", help="preset numbers, comma separated")
    a = ap.parse_args()
    files = {}
    for p in glob.glob(os.path.join(a.folder, "*.json")):
        m = re.match(r"(\d+)_", os.path.basename(p))
        if m:
            files[int(m.group(1))] = p
    only = {int(x) for x in a.only.split(",") if x.strip()}
    f = open_console()

    def read(t):
        out, end = b"", time.time() + t
        while time.time() < end:
            d = f.read_data(4096)
            if d:
                out += d
            else:
                time.sleep(0.005)
        return out.decode(errors="replace").replace("\r", "")

    def cmd(line, wait):
        f.write_data(line.encode() + b"\r")
        return read(wait)

    read(0.3)
    changed, same, missing = [], [], []
    for n in sorted(files):
        if only and n not in only:
            continue
        ref = json.load(open(files[n]))
        out = cmd(f"synth load {n}", 0.6)
        if f"LOADED {n} " not in out or "(no such preset)" in out:
            missing.append(n)
            continue
        name = re.search(rf"LOADED {n} (.*)", out).group(1).strip()
        dump = dict(re.findall(r"^P (\S+) (\S+)$", cmd("synth dump", 1.6), re.M))
        diffs = []
        for k, v in ref.get("params", {}).items():
            if k not in dump:
                continue
            x, y = float(v), float(dump[k])
            if abs(x - y) > a.tol * max(1.0, abs(x)):
                diffs.append(f"{k} {x:g} -> {y:g}")
        if name != ref.get("name", name):
            diffs.insert(0, f"name '{ref.get('name')}' -> '{name}'")
        (changed if diffs else same).append((n, name, diffs))
        print(f"{n:3d} {name:28s} {'CHANGED: ' + '; '.join(diffs[:6]) + (' ...' if len(diffs) > 6 else '') if diffs else 'as the file'}",
              flush=True)
    print(f"\n{len(changed)} differ from the folder, {len(same)} the same, {len(missing)} not loadable {missing}")
    f.close()


if __name__ == "__main__":
    main()
