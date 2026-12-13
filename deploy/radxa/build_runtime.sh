#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"

cd "$ROOT"

OUT="${1:-$ROOT/build/runtime_cache}"
MAVLINK_ROOT="${MAVLINK_ROOT:-$ROOT/third_party/mavlink}"

if [[ ! -f "$MAVLINK_ROOT/ardupilotmega/mavlink.h" ]]; then
    echo "MAVLink headers missing"
    exit 1
fi

mkdir -p "$OUT"

TMP="$(mktemp -d "$OUT/.runtime-build.XXXXXX")"
trap 'rm -rf -- "$TMP"' EXIT

echo "=== BUILD STANDARD RUNTIME ==="

g++ -std=c++17 -O2 -DNDEBUG -pthread \
    -Wno-address-of-packed-member \
    $(pkg-config --cflags opencv4) \
    -I"$MAVLINK_ROOT" \
    -I"$ROOT/src" \
    src/optical_flow_mavlink.cpp \
    -o "$TMP/monkeysstab_optical_flow" \
    $(pkg-config --libs opencv4) \
    -lpthread

echo "=== BUILD VA SHADOW RUNTIME ==="

g++ -std=c++17 -O2 -DNDEBUG -pthread \
    -Wno-address-of-packed-member \
    $(pkg-config --cflags opencv4) \
    -I"$MAVLINK_ROOT" \
    -I"$ROOT/src" \
    deploy/radxa/va_shadow/optical_flow_mavlink.cpp \
    -o "$TMP/monkeysstab_optical_flow_va_v01" \
    $(pkg-config --libs opencv4) \
    -lpthread

mv "$TMP/monkeysstab_optical_flow" "$OUT/"
mv "$TMP/monkeysstab_optical_flow_va_v01" "$OUT/"

echo "=== BUILD COMPLETE ==="

ls -lh \
    "$OUT/monkeysstab_optical_flow" \
    "$OUT/monkeysstab_optical_flow_va_v01"

sha256sum \
    "$OUT/monkeysstab_optical_flow" \
    "$OUT/monkeysstab_optical_flow_va_v01"
