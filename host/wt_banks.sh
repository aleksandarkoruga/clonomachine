#!/usr/bin/env bash
# mattetti's wavetable collection on GitHub (a clone: Meta Wavetables, WaveTables By Instrument, ...,
# Frames) as banks of tables
# after the card's first 128 (bank 0 stays as it is): each group starts on a bank of its own, so
# aBank / bBank pick a kind of sound and aTable / bTable a table in it.
#
#   bank  1- 2  Meta Wavetables / Digital Wavetables
#   bank  3     Meta Wavetables / Analog Timbres + EDM Wavetables
#   bank  4- 5  Meta Wavetables / Classic Waveforms
#   bank  6- 9  WaveTables By Instrument (by maker)
#   bank 10     WaveTables By Manufacturer Unified
#   bank 11-13  Frames: each folder of single cycles is one table (its cycles the frames)
#
#   host/wt_banks.sh <clone of the collection> <out dir, e.g. the card's /wavetables or a staging folder>
# Writes NNNN_name.wtl (numbers 128 ..) and appends to index.txt; leaves the files numbered below 128.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BIN="$ROOT/build/host/prepare_wt"
mkdir -p "$ROOT/build/host"
if [[ ! -x "$BIN" ]] || [[ -n "$(find "$ROOT/host/prepare_wt.cpp" "$ROOT/model/wt_tables.cpp" "$ROOT/model/wt_tables.h" \
        "$ROOT/model/wav.h" -newer "$BIN")" ]]; then
    g++ -O2 -std=c++17 "$ROOT/host/prepare_wt.cpp" "$ROOT/model/wt_tables.cpp" -o "$BIN"
fi
SRC="${1:?usage: $0 <clone of the collection> <out dir>}"
OUT="${2:?usage: $0 <clone of the collection> <out dir>}"
META="$SRC/Meta Wavetables"
mkdir -p "$OUT"
subdirs() { find "$1" -mindepth 1 -maxdepth 1 -type d | LC_ALL=C sort; }

mapfile -t D < <(subdirs "$META/Digital Wavetables")
"$BIN" --out "$OUT" --first 128 "${D[@]}"
mapfile -t A < <(subdirs "$META/Analog Timbres"; subdirs "$META/EDM Wavetables")
"$BIN" --out "$OUT" --first 384 "${A[@]}"
mapfile -t C < <(subdirs "$META/Classic Waveforms")
"$BIN" --out "$OUT" --first 512 "${C[@]}"
mapfile -t INST < <(subdirs "$SRC/WaveTables By Instrument")
"$BIN" --out "$OUT" --first 768 "${INST[@]}"
"$BIN" --out "$OUT" --first 1280 "$SRC/WaveTables By Manufacturer Unified"
mapfile -t FR < <(subdirs "$SRC/Frames")
"$BIN" --out "$OUT" --first 1408 --table-per-folder "${FR[@]}"
