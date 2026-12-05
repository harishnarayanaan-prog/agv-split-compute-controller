#!/usr/bin/env bash
set -euo pipefail

# Regenerate SHA256-pinned pi/requirements.txt directly on target Raspberry Pi ARM hardware.
# Wheels built for aarch64/armv7l (PyPI or piwheels) differ in filename and SHA256 digest
# from x86_64/Windows wheels; run this script ON the Raspberry Pi rather than reusing host hashes.

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
OUT_FILE="$REPO_ROOT/pi/requirements.txt"
TMP_DIR="$(mktemp -d)"

cleanup() {
  rm -rf "$TMP_DIR"
}
trap cleanup EXIT

PACKAGES=(
  "opencv-python==5.1.0.95"
  "numpy==2.4.6"
  "pyserial==3.5"
)

echo "Downloading target-architecture wheels into $TMP_DIR ..."
python3 -m pip download --only-binary=:all: --dest "$TMP_DIR" "${PACKAGES[@]}"

{
  printf '# SHA256 hash-pinned runtime dependencies generated on %s (%s)\n' "$(uname -m)" "$(python3 -V)"
  printf '# Install strictly with: pip install --require-hashes -r pi/requirements.txt\n'
  for pkg in "${PACKAGES[@]}"; do
    name="${pkg%%==*}"
    version="${pkg#*==}"
    pkg_prefix="${name//-/_}-${version}"
    shopt -s nullglob
    matches=("$TMP_DIR"/"${pkg_prefix}"-*.whl "$TMP_DIR"/"${name}"-"${version}"-*.whl)
    shopt -u nullglob
    if [ "${#matches[@]}" -eq 0 ]; then
      echo "ERROR: No wheel downloaded for $pkg" >&2
      exit 1
    fi
    printf '%s \\\n' "$pkg"
    for idx in "${!matches[@]}"; do
      digest="$(sha256sum "${matches[$idx]}" | awk '{print $1}')"
      if [ "$idx" -lt "$((${#matches[@]} - 1))" ]; then
        printf '    --hash=sha256:%s \\\n' "$digest"
      else
        printf '    --hash=sha256:%s\n' "$digest"
      fi
    done
  done
} > "$OUT_FILE"

echo "Wrote hash-pinned requirements to $OUT_FILE"
echo "Verifying dry-run install with --require-hashes..."
python3 -m pip install --dry-run --require-hashes -r "$OUT_FILE"
