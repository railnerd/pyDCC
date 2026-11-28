#!/usr/bin/env bash
set -euo pipefail

# Compile pyDCC modules to MicroPython .mpy (v6.3, RP2350 ARM Thumb-2)
# Usage:
#   ./scripts/build_mpy.sh
#   ./scripts/build_mpy.sh --deploy /dev/cu.usbmodem1101

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
ROOT_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
BUILD_DIR="$ROOT_DIR/build"

MPY_CROSS="${MPY_CROSS:-$(command -v mpy-cross || echo /Users/dave/Library/Python/3.9/bin/mpy-cross)}"
MPREMOTE="${MPREMOTE:-$(command -v mpremote || echo /Users/dave/Library/Python/3.9/bin/mpremote)}"

if [ ! -x "$MPY_CROSS" ]; then
    echo "error: mpy-cross not found at $MPY_CROSS" >&2
    exit 1
fi

mkdir -p "$BUILD_DIR"

MODULES=("dcc_protocol.py" "dcc_pio.py" "dcc_decoder.py")

echo "Compiling .mpy modules with: $MPY_CROSS -march=armv7emsp -O2"
for mod in "${MODULES[@]}"; do
    out="$BUILD_DIR/${mod%.py}.mpy"
    "$MPY_CROSS" -march=armv7emsp -O2 -o "$out" "$ROOT_DIR/$mod"
    py_sz=$(wc -c < "$ROOT_DIR/$mod" | tr -d ' ')
    mpy_sz=$(wc -c < "$out" | tr -d ' ')
    printf "  %-18s %6s B (.py) -> %6s B (.mpy)\n" "$mod" "$py_sz" "$mpy_sz"
done

if [ "${1:-}" = "--deploy" ]; then
    PORT="${2:-/dev/cu.usbmodem1101}"
    echo "Deploying .mpy modules + main.py to $PORT..."
    # Remove any older .py copies so MicroPython loads the .mpy modules cleanly.
    "$MPREMOTE" connect "$PORT" rm :dcc_protocol.py :dcc_pio.py :dcc_decoder.py >/dev/null 2>&1 || true
    "$MPREMOTE" connect "$PORT" \
        cp "$BUILD_DIR/dcc_protocol.mpy" "$BUILD_DIR/dcc_pio.mpy" "$BUILD_DIR/dcc_decoder.mpy" "$ROOT_DIR/main.py" : \
        + ls + reset
fi
