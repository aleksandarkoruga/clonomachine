#!/usr/bin/env bash
# Build our MicroPython for the on-board ESP32: board esp/boards/ULX3S_CUTTER, C module
# esp/mpy (the break cutter + its FPGA link), frozen app esp/py. Output in build/esp32/.
#   host/esp32/build.sh [clean]
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
source "$ROOT/host/esp32/env.sh"
make -C "$MPY_DIR/ports/esp32" BOARD_DIR="$ROOT/esp/boards/ULX3S_CUTTER" BUILD="$ROOT/build/esp32" \
    USER_C_MODULES="$ROOT/esp/mpy/micropython.cmake" -j"$(nproc)" "$@"
# every build's ELF kept by its SHA-256 (the first 16 hex digits, as the ESP's crash records name
# it), so host/esp32/crash_decode.py finds the build that crashed
if [[ -f "$ROOT/build/esp32/micropython.elf" ]]; then
    mkdir -p "$ROOT/build/esp32_elfs"
    sha=$(sha256sum "$ROOT/build/esp32/micropython.elf" | cut -c1-16)
    cp -n "$ROOT/build/esp32/micropython.elf" "$ROOT/build/esp32_elfs/$sha.elf"
fi
