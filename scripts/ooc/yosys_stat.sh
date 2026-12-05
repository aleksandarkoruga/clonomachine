#!/usr/bin/env bash
# Synthesis only (no place and route): cell counts of one unit, for quick resource comparisons.
#   scripts/ooc/yosys_stat.sh <wrapper.v> <tag> <rtl files...>   -> build/ooc/<tag>/stat.txt
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
. "$ROOT/env.sh" >/dev/null
WRAP=$(realpath "$1"); TAG=$2; shift 2
OUT="$ROOT/build/ooc/$TAG"; mkdir -p "$OUT"
FILES=""; for f in "$@"; do FILES="$FILES $(realpath "$f")"; done
cd "$OUT"
yosys -q -l synth.log -p "read_verilog -sv $FILES $WRAP; synth_ecp5 -top ooc_top; tee -o stat.txt stat" >/dev/null
echo "$TAG: $(grep -E '^ +[0-9]+ +(LUT4|CCU2C|PFUMX|L6MUX21|TRELLIS_DPR16X4|MULT18X18D)$' stat.txt | awk '{printf "%s %s  ", $2, $1}')"
