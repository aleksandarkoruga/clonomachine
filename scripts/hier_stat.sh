#!/usr/bin/env bash
# Per-module cell counts of the whole SoC: the LiteX yosys script with -noflatten (no place and
# route), to see where the LUTs go.   scripts/hier_stat.sh [gateware dir]   -> <dir>/../hier/stat.txt
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
GW=$(realpath "${1:-$ROOT/build/ulx3s_sampler/gateware}")
. "$ROOT/env.sh" >/dev/null
OUT=$GW/../hier; mkdir -p "$OUT"
cp "$GW"/*.init "$OUT"/ 2>/dev/null || true
cp "$ROOT"/rtl/*.hex "$OUT"/ 2>/dev/null || true
sed -e 's/^synth_ecp5 .*/synth_ecp5 -noflatten -top radiona_ulx3s/' -e '/^write_json/d' "$GW/radiona_ulx3s.ys" > "$OUT/hier.ys"
echo 'tee -o stat.txt stat' >> "$OUT/hier.ys"
cd "$OUT" && yosys -q -l hier.log hier.ys >/dev/null
python3 - stat.txt <<'PY'
import re, sys
mod = None; rows = []
for line in open(sys.argv[1]):
    m = re.match(r"=== (\S+) ===", line)
    if m: mod = m.group(1); cur = {}; rows.append((mod, cur)); continue
    m = re.match(r"\s+(\d+)\s+(LUT4|CCU2C|PFUMX|L6MUX21|TRELLIS_DPR16X4|MULT18X18D|DP16KD|TRELLIS_FF)$", line)
    if m and mod: cur[m.group(2)] = int(m.group(1))
for mod, c in sorted(rows, key=lambda r: -(r[1].get('LUT4', 0) + 2 * r[1].get('CCU2C', 0))):
    print("%-50s LUT4 %6d  CCU2C %5d  DPR %4d  MULT %3d  EBR %3d  FF %6d" % (mod[:50], c.get('LUT4', 0), c.get('CCU2C', 0),
          c.get('TRELLIS_DPR16X4', 0), c.get('MULT18X18D', 0), c.get('DP16KD', 0), c.get('TRELLIS_FF', 0)))
PY
