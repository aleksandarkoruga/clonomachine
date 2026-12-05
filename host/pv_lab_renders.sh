#!/usr/bin/env bash
# Listening set for the phase vocoder's extensions (Paulstretch, the grain parameters on the PV),
# rendered by the bit-exact model (model/pv_lab.cpp).
#
#   host/pv_lab_renders.sh <out dir> name=loop.wav[@freeze_sec] ...
#
# The first three loops given also get the grain-parameter renders (the more the better: a voice,
# a drum loop, something tonal). @freeze_sec: a loud spot for the frozen / crawling renders.
# Writes <out>/INDEX.txt: what each file is.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT=${1:?usage: $0 <out dir> name=loop.wav[@freeze_sec] ...}
shift
mkdir -p "$OUT"
LAB=$ROOT/build/pv_lab/pv_lab
mkdir -p "$(dirname "$LAB")"
g++ -O2 -std=c++20 -fwrapv -DPV_RTL_DIR=\"$ROOT/rtl\" -o "$LAB" "$ROOT/model/pv_lab.cpp" "$ROOT/model/pv_model.cpp"

declare -A LOOP FREEZE
KEYS=()
for a in "$@"; do
    k=${a%%=*}
    v=${a#*=}
    FREEZE[$k]=0
    if [[ $v == *@* ]]; then
        FREEZE[$k]=${v##*@}
        v=${v%@*}
    fi
    LOOP[$k]=$v
    KEYS+=("$k")
done
INDEX=$OUT/INDEX.txt
: > "$INDEX"
r() {  # name, loop key, description, lab options...
    local name=$1 key=$2 desc=$3
    shift 3
    "$LAB" "${LOOP[$key]}" "$OUT/$name.wav" "$@" | sed 's|^.*/||'
    printf '%-34s %s\n' "$name.wav" "$desc" >> "$INDEX"
}

for k in "${KEYS[@]}"; do
    r "${k}_1_pv_slowdown" $k "PV (algo 1), speed 1 -> 0 over 10 s, then frozen" --algo 1 --ramp 1 0 10 --dur 16
    r "${k}_2_pv_to_paulstretch" $k "algo 2: the same slowdown, Paulstretch takes over below 0.25x" --algo 2 --ramp 1 0 10 --dur 16
    r "${k}_3_paulstretch_quarter" $k "Paulstretch (algo 3) at 0.25x" --algo 3 --speed 0.25 --dur 16
    r "${k}_4_paulstretch_crawl" $k "Paulstretch at 0.03x (nearly frozen)" --algo 3 --speed 0.03 --start ${FREEZE[$k]} --dur 16
done
for k in "${KEYS[@]:0:3}"; do
    r "${k}_0_pv_half_speed" $k "PV at 0.5x, every knob at its default (the reference)" --speed 0.5 --dur 12
    r "${k}_5_pv_prob50" $k "PV at 0.5x, prob 0.5 (half the grains dropped)" --speed 0.5 --prob 0.5 --dur 12
    r "${k}_6_pv_separation" $k "PV at 0.5x, separation 0.9 (grain times jittered)" --speed 0.5 --sep 0.9 --dur 12
    r "${k}_7_pv_randpos" $k "PV at 0.5x, randPos 0.25 (grains read from random spots)" --speed 0.5 --randpos 0.25 --dur 12
    r "${k}_8_pv_randpitch" $k "PV at 0.5x, randomPitch 0.25 (+-half an octave per grain)" --speed 0.5 --randpitch 0.25 --dur 12
    r "${k}_9_pv_overlap8" $k "PV at 0.5x, overlap 8 (hop 256: denser)" --speed 0.5 --overlap 8 --dur 12
    r "${k}_10_pv_overlap1" $k "PV at 0.5x, overlap 1 (hop 2048: grains with gaps)" --speed 0.5 --overlap 1 --dur 12
    r "${k}_10b_pv_overlap3" $k "PV at 0.5x, overlap 3 (hop 683)" --speed 0.5 --overlap 3 --dur 12
    r "${k}_10c_pv_overlap2.5" $k "PV at 0.5x, overlap 2.5 (hop 819)" --speed 0.5 --overlap 2.5 --dur 12
    r "${k}_10d_pv_overlap2" $k "PV at 0.5x, overlap 2 (hop 1024)" --speed 0.5 --overlap 2 --dur 12
    r "${k}_10e_pv_overlap1.5" $k "PV at 0.5x, overlap 1.5 (hop 1365)" --speed 0.5 --overlap 1.5 --dur 12
    r "${k}_11_pv_graindur10ms" $k "PV at 0.5x, grainDur 10 ms (analysis window 21 ms instead of 85)" --speed 0.5 --graindur 0.01 --dur 12
    r "${k}_12_paulstretch_mess" $k "Paulstretch at 0.3x with prob 0.7, separation 0.8, randPos 0.2, randomPitch 0.15" \
        --algo 3 --speed 0.3 --prob 0.7 --sep 0.8 --randpos 0.2 --randpitch 0.15 --dur 12
    r "${k}_13_freeze_shimmer" $k "Paulstretch frozen (speed 0) with randomPitch 0.08" --algo 3 --speed 0 --randpitch 0.08 \
        --start ${FREEZE[$k]} --dur 12
done
echo "renders and INDEX.txt in $OUT"
