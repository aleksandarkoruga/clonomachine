#!/usr/bin/env bash
# Build our E16 firmware (e16/) with OXI's SDK (deps/E16-SDK) and the Arm compiler in tools/.
#   host/e16_build.sh            -> build/e16/clono_e16.bin, .syx (the update file), .hex
#   host/e16_build.sh upload     the same, then send it to an E16 in bootloader mode
#                                (off; hold encoders 15 and 16; press Shift: "OXI E16 FW Update")
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export ARM_TOOLCHAIN_DIR="$(ls -d "$ROOT"/tools/xpack-arm-none-eabi-gcc-* | tail -1)"
PY="$ROOT/.venv/bin/python3"
cmake -S "$ROOT/e16" -B "$ROOT/build/e16" -DCMAKE_BUILD_TYPE=MinSizeRel -DE16_PYTHON="$PY" \
      -DE16_HAPTIC="${E16_HAPTIC:-OFF}" >/dev/null
cmake --build "$ROOT/build/e16" --parallel 2>&1 | grep -v -E '^\[|^-- ' || true
ls -la "$ROOT/build/e16/clono_e16.bin" "$ROOT/build/e16/clono_e16.syx"
if [[ "${1:-}" == upload ]]; then
    "$PY" "$ROOT/deps/E16-SDK/tools/e16_upload.py" upload "$ROOT/build/e16/clono_e16.bin"
fi
