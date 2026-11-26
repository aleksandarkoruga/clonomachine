#!/usr/bin/env python3
"""Set the synth's volume in every preset file (/presets/NNN_name.json on the card, mounted on
the PC): only the "volume" number changes, the rest of each file stays byte for byte. Each file
is checked as JSON before and after; a new file replaces the old one only when it reads back.

  host/preset_volume.py /run/media/$USER/FPGA/presets 1.5 [--dry-run] [--only 1,17]

The volume is the synth's natural value (0..2, 1 = the old full; 1.5 = three quarters of a
knob's range). Back the card up first (host/sd_backup.sh).
"""
import argparse
import glob
import json
import os
import re
import sys

VOL = re.compile(r'("volume"\s*:\s*)(-?[0-9.eE+-]+)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folder")
    ap.add_argument("volume", type=float)
    ap.add_argument("--dry-run", action="store_true")
    ap.add_argument("--only", default="", help="preset numbers, comma separated")
    a = ap.parse_args()
    if not 0 <= a.volume <= 2:
        sys.exit("volume out of 0..2")
    only = {int(x) for x in a.only.split(",") if x.strip()}
    files = sorted(p for p in glob.glob(os.path.join(a.folder, "*.json")) if re.match(r"\d+_", os.path.basename(p)))
    if not files:
        sys.exit(f"no NNN_name.json in {a.folder}")
    new_v = f"{a.volume:g}"
    done = skipped = 0
    for p in files:
        n = int(os.path.basename(p).split("_")[0])
        if only and n not in only:
            continue
        txt = open(p, encoding="utf-8").read()
        old = json.loads(txt)
        params = old.get("params", {})
        if "volume" in params:
            out, k = VOL.subn(lambda m: m.group(1) + new_v, txt, count=1)
        else:  # no volume yet: the first entry of "params"
            out, k = re.subn(r'("params"\s*:\s*\{)(\s*)', lambda m: m.group(1) + m.group(2) + f'"volume": {new_v},' + m.group(2), txt, count=1)
        chk = json.loads(out)
        chk_params = dict(chk["params"])
        if k != 1 or abs(chk_params.pop("volume") - a.volume) > 1e-9 or \
                {kk: vv for kk, vv in params.items() if kk != "volume"} != chk_params or \
                {kk: vv for kk, vv in old.items() if kk != "params"} != {kk: vv for kk, vv in chk.items() if kk != "params"}:
            print(f"{os.path.basename(p)}: unexpected layout, left as it is")
            skipped += 1
            continue
        print(f"{os.path.basename(p):40s} volume {params.get('volume', '-')} -> {new_v}")
        if a.dry_run:
            continue
        tmp = p + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            f.write(out)
            f.flush()
            os.fsync(f.fileno())
        if open(tmp, encoding="utf-8").read() != out:
            os.remove(tmp)
            sys.exit(f"{tmp} didn't read back: stopped, {p} unchanged")
        os.replace(tmp, p)
        done += 1
    print(f"\n{done} files written, {skipped} skipped{' (dry run: nothing written)' if a.dry_run else ''}")


if __name__ == "__main__":
    main()
