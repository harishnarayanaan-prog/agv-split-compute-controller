#!/usr/bin/env bash
set -euo pipefail

# Run vision and HUD compute benchmark directly on the Raspberry Pi 4 and print a Markdown row.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
cd "$REPO_ROOT"

echo "Running Pi 4 benchmark on sample fixture..."
BENCH_OUT="$(python3 tests/benchmark.py --iterations 500 --fixture tests/fixtures/sample_track.png)"
printf '%s\n' "$BENCH_OUT"

VISION_MEAN="$(printf '%s\n' "$BENCH_OUT" | awk -F'mean=' '/VISION_ROI_MS:/ {print $2}' | awk '{print $1}')"
HUD_MEAN="$(printf '%s\n' "$BENCH_OUT" | awk -F'mean=' '/HUD_JPEG_MS:/ {print $2}' | awk '{print $1}')"
BUDGET_SHARE="$(printf '%s\n' "$BENCH_OUT" | awk -F': ' '/BUDGET_SHARE_AT_30FPS:/ {print $2}' | awk '{print $1}')"
HOST_ARCH="$(uname -m)"
PY_VER="$(python3 -c 'import platform; print(platform.python_version())')"

printf '\nPaste into docs/BENCHMARKS.md -> Raspberry Pi 4 Results Table:\n'
printf '| %s (Python %s) | %s ms | %s ms | %s | Logitech C270 @ 30 FPS (add track gain notes) |\n' \
  "$HOST_ARCH" "$PY_VER" "$VISION_MEAN" "$HUD_MEAN" "$BUDGET_SHARE"
