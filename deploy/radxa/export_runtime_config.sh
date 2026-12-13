#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="$ROOT/deploy/radxa/runtime_snapshot"

mkdir -p "$OUT/rootfs" "$OUT/inventory"

capture() {
    local src="$1"

    if [[ -f "$src" ]]; then
        local dst="$OUT/rootfs$src"
        mkdir -p "$(dirname "$dst")"
        cat "$src" > "$dst"
        echo "EXPORTED: $src"
    fi
}

# Systemd services and overrides
for name in $(systemctl list-unit-files --type=service \
    --no-legend | awk '{print $1}' |
    grep -Ei 'monkeys|jtzero|mavlink|smartaudio|vtx' || true); do

    capture "/etc/systemd/system/$name"

    systemctl cat "$name" \
        > "$OUT/inventory/$name.txt" || true

    for f in /etc/systemd/system/"$name".d/*.conf; do
        capture "$f"
    done
done

# Hardware and boot configuration
for f in \
    /boot/armbianEnv.txt \
    /boot/uEnv.txt \
    /boot/extlinux/extlinux.conf \
    /etc/modules \
    /etc/rc.local; do
    capture "$f"
done

# Project-specific system configuration
for f in \
    /etc/udev/rules.d/*monkeys* \
    /etc/udev/rules.d/*jtzero* \
    /etc/udev/rules.d/*radxa* \
    /etc/sudoers.d/*monkeys* \
    /etc/sudoers.d/*jtzero* \
    /etc/sudoers.d/*smartaudio* \
    /etc/sudoers.d/*vtx* \
    /etc/modules-load.d/*monkeys* \
    /etc/modprobe.d/*monkeys*; do
    capture "$f"
done

# Project-specific external Python scripts
for f in \
    /home/vio/jtzero_*.py \
    /home/vio/startFlightRuntime.sh; do
    capture "$f"
done

# Inventory of external helpers (not their binary contents)
find /usr/local/bin /usr/local/sbin \
    -maxdepth 1 -type f \
    \( -iname '*monkeys*' \
    -o -iname '*jtzero*' \
    -o -iname '*smartaudio*' \
    -o -iname '*vtx*' \) \
    -exec sha256sum {} \; \
    > "$OUT/inventory/external_helpers.txt"

# Hardware inventory
uname -a > "$OUT/inventory/kernel.txt"
cat /etc/os-release > "$OUT/inventory/os-release.txt"

ls -l /dev/ttyS* \
    > "$OUT/inventory/uart.txt" 2>&1 || true

ls -l /dev/v4l/by-id/ \
    > "$OUT/inventory/cameras.txt" 2>&1 || true

dpkg-query -W -f='${Package}\t${Version}\n' \
    > "$OUT/inventory/packages.txt"

# Repository state
git -C "$ROOT" rev-parse HEAD \
    > "$OUT/inventory/git-head.txt"

git -C "$ROOT" status --short \
    > "$OUT/inventory/git-status.txt"

# Checksums
(
    cd "$OUT/rootfs"
    find . -type f -print0 |
        sort -z |
        xargs -0 -r sha256sum
) > "$OUT/inventory/SHA256SUMS"

echo
echo "=== EXPORT COMPLETE ==="
echo "$OUT"
du -sh "$OUT"

find "$OUT" -type f | sort
