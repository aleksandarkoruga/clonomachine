#!/usr/bin/env bash
# Shimmer listening set: lab renders (host/pv_lab_renders.sh) through the plate reverb's model
# with a pitch shifter in its feedback loop (host/shimmer_lab.cpp).
#
#   host/shimmer_renders.sh <pv_lab renders dir> [out dir]     (default out: build/pv_lab/shimmer)
#   SHIMMER_OPTS=--hw host/shimmer_renders.sh ...: through the hardware's shimmer (bit-exact model)
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
IN=${1:?usage: $0 <pv_lab renders dir> [out dir]}
OUT=${2:-$ROOT/build/pv_lab/shimmer}
mkdir -p "$OUT" "$ROOT/build/host"
gcc -O2 -c -I"$ROOT/fw" "$ROOT/fw/reverb_ctl.c" -o "$ROOT/build/host/reverb_ctl.o"
LAB=$ROOT/build/host/shimmer_lab
g++ -O2 -std=c++17 -I"$ROOT/fw" -o "$LAB" "$ROOT/host/shimmer_lab.cpp" "$ROOT/model/reverb_model.cpp" "$ROOT/build/host/reverb_ctl.o"
INDEX=$OUT/INDEX.txt
: > "$INDEX"
r() {  # input name, suffix, description, options...
    local in=$1 suf=$2 desc=$3
    shift 3
    "$LAB" "$IN/$in.wav" "$OUT/${in}__$suf.wav" "$@" ${SHIMMER_OPTS:-} | sed 's|^.*/||'
    printf '%-58s %s\n' "${in}__$suf.wav" "$desc" >> "$INDEX"
}
if [[ ${SHIMMER_OPTS:-} == *--hw* ]]; then
    # the hardware's shimmer: feedback 0..3 (the knob x 3; up + down x 0.4: a drone from ~0.35)
    FB=(1 2 1.5 0.3 1.5)
else
    FB=(0.4 0.6 0.5 0.35 0.5)   # the float prototype (50 ms window, sin^2 crossfades, tanh)
fi
for k in vocal_4_paulstretch_crawl pad_4_paulstretch_crawl rhodes_3_paulstretch_quarter; do
    r $k a_plate "the plate alone (feedback 0), 6 s decay" --fb 0
    r $k b_octave "shimmer: an octave up in the loop, feedback ${FB[0]}" --fb ${FB[0]}
    r $k c_octave_more "shimmer: an octave up, feedback ${FB[1]} (builds up)" --fb ${FB[1]}
    r $k d_octave_fifth "shimmer: an octave and a fifth up (+12 and +7), feedback ${FB[2]}" --fb ${FB[2]} --shift 12 --shift2 7
    r $k e_up_down "shimmer: an octave up and an octave down (dual), feedback ${FB[3]}" --fb ${FB[3]} --shift 12 --shift2 -12
done
r amen_0_pv_half_speed f_octave "drums (PV at 0.5x) into an octave shimmer, feedback ${FB[4]}" --fb ${FB[4]}
echo "renders and INDEX.txt in $OUT"
