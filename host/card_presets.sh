#!/usr/bin/env bash
# Synth presets onto the SD card on the PC (the board only reads the card): each NNN_name.json of
# a folder (host/gen_presets.py, host/lpg_presets.py make) replaces the card's /presets/NNN_*.json
# of the same number (the board takes a preset's number from its file name, so an older file of
# that number has to go). The card's /presets is copied first to ~/Music/fpga_sd_presets_<time>;
# every new file is compared after the copy; the card is unmounted and its FAT checked read-only.
#   host/card_presets.sh [folder] [--dry-run]       (default build/gen_presets)
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$ROOT/build/gen_presets"
DRY=0
for a in "$@"; do
    case "$a" in
    --dry-run) DRY=1 ;;
    *) SRC="$a" ;;
    esac
done
shopt -s nullglob
NEW=("$SRC"/[0-9][0-9][0-9]_*.json)
((${#NEW[@]})) || { echo "no NNN_*.json in $SRC"; exit 1; }

# the card: a FAT partition with /presets and /wavetables (mounted here if it isn't)
DEV="" MNT=""
while read -r name fstype rm hp mnt; do
    [[ "$fstype" == vfat && ( "$rm" == 1 || "$hp" == 1 ) ]] || continue # removable only (not the EFI partition)
    m="$mnt"
    if [[ -z "$m" ]]; then
        udisksctl mount -b "/dev/$name" >/dev/null
        m=$(lsblk -no MOUNTPOINT "/dev/$name" | head -1)
    fi
    if [[ -d "$m/presets" && -d "$m/wavetables" ]]; then
        DEV="/dev/$name" MNT="$m"
        break
    fi
done < <(lsblk -rno NAME,FSTYPE,RM,HOTPLUG,MOUNTPOINT)
[[ -n "$DEV" ]] || { echo "no card with /presets and /wavetables"; exit 1; }
echo "card $DEV at $MNT: $(ls "$MNT/presets" | wc -l) files in /presets"

BK="$HOME/Music/fpga_sd_presets_$(date +%Y-%m-%d_%H%M)"
for f in "${NEW[@]}"; do
    b=$(basename "$f")
    old=("$MNT/presets/${b:0:3}"_*.json)
    for o in "${old[@]}"; do
        [[ "$(basename "$o")" == "$b" ]] || echo "  ${b:0:3}: $(basename "$o") -> $b"
    done
    ((${#old[@]})) || echo "  ${b:0:3}: (none) -> $b"
done
((DRY)) && { echo "dry run: nothing written"; exit 0; }

cp -a "$MNT/presets" "$BK"
echo "the card's /presets kept in $BK"
for f in "${NEW[@]}"; do
    b=$(basename "$f")
    rm -f "$MNT/presets/${b:0:3}"_*.json
    cp "$f" "$MNT/presets/$b"
done
sync
bad=0
for f in "${NEW[@]}"; do
    cmp -s "$f" "$MNT/presets/$(basename "$f")" || { echo "  DIFFERS: $(basename "$f")"; bad=1; }
done
echo "${#NEW[@]} presets written, $([[ $bad == 0 ]] && echo "all the same as their files" || echo "SOME DIFFER")"
udisksctl unmount -b "$DEV" >/dev/null && echo "unmounted"
if command -v fsck.fat >/dev/null; then
    fsck.fat -n "$DEV" 2>&1 | tail -3 || true
fi
exit $bad
