#!/usr/bin/env bash
# A full copy of the board's SD card on the PC: every file (samples, caches, wavetables, presets,
# midimap.json) to ~/Music/fpga_sd_full_<date>, then compared byte by byte with the card.
# Unlike prepare_sd.sh's backup (the sample folders it converts, the older ones trashed), this one
# can rebuild the whole card: a FAT32 card labelled FPGA with these files copied back.
#
#   host/sd_backup.sh                          # the card mounted at /run/media/$USER/FPGA
#   host/sd_backup.sh <mount point>
#
# It only reads the card. These copies are never deleted by the tools here.
set -euo pipefail
SRC=${1:-/run/media/$USER/FPGA}
[[ -d "$SRC" ]] || { echo "sd_backup: no card at $SRC (insert it; the desktop mounts it there)" >&2; exit 1; }
DEST=~/Music/fpga_sd_full_$(date +%F_%H%M)
[[ -e "$DEST" ]] && { echo "sd_backup: $DEST exists" >&2; exit 1; }
need=$(du -sk "$SRC" | cut -f1)
free=$(df -k --output=avail ~/Music | tail -1)
(( free > need + 1048576 )) || { echo "sd_backup: $((need / 1024)) MB needed, $((free / 1024)) MB free" >&2; exit 1; }
echo "copying $SRC ($((need / 1024)) MB) to $DEST ..."
mkdir -p "$DEST"
cp -a "$SRC"/. "$DEST"/
echo "verifying ..."
if diff -rq "$SRC" "$DEST"; then
    echo "sd_backup: $(find "$DEST" -type f | wc -l) files, $(du -sh "$DEST" | cut -f1), identical to the card: $DEST"
else
    echo "sd_backup: the copy differs from the card (above)" >&2
    exit 1
fi
