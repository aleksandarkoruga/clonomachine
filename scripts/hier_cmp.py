#!/usr/bin/env python3
"""Per-module cell counts from two yosys `stat` outputs (scripts/hier_stat.sh): old vs new.
   scripts/hier_cmp.py old/stat.txt new/stat.txt"""
import re, sys
CELLS = ('LUT4', 'CCU2C', 'PFUMX', 'L6MUX21', 'TRELLIS_DPR16X4', 'MULT18X18D', 'DP16KD', 'TRELLIS_FF')
def load(path):
    mods, cur = {}, None
    for line in open(path):
        m = re.match(r"=== (\S+) ===", line)
        if m:
            name = re.sub(r"^\$paramod\$[0-9a-f]+\\", "", m.group(1))
            cur = mods.setdefault(name, {}); local = True; continue
        if 'Count including submodules' in line: cur = None
        m = re.match(r"\s+(\d+)\s+(\S+)$", line)
        if m and cur is not None and m.group(2) in CELLS: cur[m.group(2)] = int(m.group(1))
    return mods
def comb(c):  # LUT4 equivalents: carry cells are 2 LUTs, distributed RAM 4 (2 RAM + 2 RAMW... approx)
    return c.get('LUT4', 0) + 2 * c.get('CCU2C', 0) + 4 * c.get('TRELLIS_DPR16X4', 0)
a, b = load(sys.argv[1]), load(sys.argv[2])
rows = sorted(set(a) | set(b), key=lambda n: -comb(b.get(n, {})))
print("%-40s %8s %8s %7s   %s" % ("module", "old", "new", "diff", "new: LUT4 / CCU2C / DPR / FF / MULT"))
for n in rows:
    x, y = comb(a.get(n, {})), comb(b.get(n, {}))
    if max(x, y) < 200: continue
    c = b.get(n, {})
    print("%-40s %8d %8d %+7d   %d / %d / %d / %d / %d" % (n[:40], x, y, y - x, c.get('LUT4', 0), c.get('CCU2C', 0),
          c.get('TRELLIS_DPR16X4', 0), c.get('TRELLIS_FF', 0), c.get('MULT18X18D', 0)))
print("%-40s %8d %8d %+7d" % ("total", sum(comb(v) for v in a.values()), sum(comb(v) for v in b.values()),
      sum(comb(v) for v in b.values()) - sum(comb(v) for v in a.values())))
