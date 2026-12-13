#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
DEPLOY="$ROOT/deploy/radxa"

if [[ "$EUID" -ne 0 ]]; then
    echo "Run with sudo"
    exit 1
fi

if [[ "$ROOT" != "/home/vio/monkeysStab_radxa" ]]; then
    echo "Expected /home/vio/monkeysStab_radxa"
    exit 1
fi

if [[ "$(uname -m)" != "aarch64" ]]; then
    echo "ARM64 platform required"
    exit 1
fi

if ! id vio >/dev/null 2>&1; then
    echo "User vio must exist"
    exit 1
fi

cd "$ROOT"

VARIANT="$(cat config/runtime_variant.txt 2>/dev/null || echo standard)"

case "$VARIANT" in
    standard|va_shadow)
        echo "Selected runtime: $VARIANT"
        ;;
    *)
        echo "Unsupported runtime variant: $VARIANT"
        exit 1
        ;;
esac

echo "=== INSTALL DEPENDENCIES ==="

apt-get update

apt-get install -y \
    build-essential \
    g++ \
    pkg-config \
    libopencv-dev \
    git \
    curl \
    ca-certificates \
    sudo \
    util-linux \
    python3 \
    python3-venv \
    python3-serial \
    python3-opencv \
    python3-numpy \
    python3-tk \
    v4l-utils \
    gpiod \
    device-tree-compiler

usermod -aG dialout,video vio

echo "=== BUILD DIRECTORIES ==="

install -d -o vio -g vio -m 0755 \
    "$ROOT/build" \
    "$ROOT/build/radxa" \
    "$ROOT/build/runtime_cache" \
    /home/vio/monkeysStab_runs

echo "=== MAVLINK HEADERS ==="

sudo -u vio -H bash scripts/bootstrap_dependencies.sh

MAVLINK_ROOT="$ROOT/third_party/mavlink"

echo "=== BUILD FLIGHT RUNTIME ==="

sudo -u vio -H bash "$DEPLOY/build_runtime.sh"

echo "=== BUILD FC CONTROL ==="

sudo -u vio -H g++ \
    -std=c++17 -O2 -DNDEBUG \
    -Wno-address-of-packed-member \
    -I"$MAVLINK_ROOT" \
    "$ROOT/src/fc_control.cpp" \
    -o "$ROOT/build/fc_control"

echo "=== BUILD SMARTAUDIO ==="

sudo -u vio -H g++ \
    -O2 -std=c++17 -Wall -Wextra \
    "$DEPLOY/smartaudio_rock5c_power_v21.cpp" \
    -o "$ROOT/build/radxa/smartaudio_rock5c"

echo "=== INSTALL HELPERS ==="

install -d -o root -g root -m 0755 \
    /usr/local/libexec/monkeysstab

install -o root -g root -m 0755 \
    "$ROOT/build/fc_control" \
    /usr/local/libexec/monkeysstab/fc_control

install -o root -g root -m 0755 \
    "$ROOT/build/radxa/smartaudio_rock5c" \
    /usr/local/sbin/monkeysstab-smartaudio-gpiomem

for helper in smartaudio_privileged_set.py \
              smartaudio_privileged_power.py
do
    install -o root -g root -m 0755 \
        "$DEPLOY/$helper" \
        "/usr/local/libexec/monkeysstab/$helper"
done

echo "=== INSTALL SUDOERS ==="

visudo -cf "$DEPLOY/monkeysstab-vtx-radxa"

install -o root -g root -m 0440 \
    "$DEPLOY/monkeysstab-vtx-radxa" \
    /etc/sudoers.d/monkeysstab-vtx-radxa

visudo -c

echo "=== INSTALL OSD ==="

sudo -u vio -H python3 -m venv \
    /home/vio/mavlink-test-venv

sudo -u vio -H \
    /home/vio/mavlink-test-venv/bin/python \
    -m pip install \
    pymavlink==2.4.50 \
    lxml==6.2.1 \
    fastcrc==0.5.0

install -o vio -g vio -m 0755 \
    "$DEPLOY/jtzero_osd_sender_v2.py" \
    /home/vio/jtzero_osd_sender_v2.py

echo "=== INSTALL TRANSACTION LOCK ==="

install -o root -g root -m 0644 \
    "$DEPLOY/monkeysstab-vtx-tmpfiles.conf" \
    /etc/tmpfiles.d/monkeysstab-vtx.conf

systemd-tmpfiles --create \
    /etc/tmpfiles.d/monkeysstab-vtx.conf

echo "=== INSTALL SYSTEMD SERVICE ==="

install -o root -g root -m 0644 \
    "$DEPLOY/monkeysstab.service" \
    /etc/systemd/system/monkeysstab.service

echo "=== INSTALL HARDWARE PROFILE ==="

install -d -o root -g root -m 0755 \
    /etc/systemd/system/monkeysstab.service.d

install -o root -g root -m 0644 \
    "$DEPLOY/hardware.conf" \
    /etc/systemd/system/monkeysstab.service.d/50-hardware.conf

systemctl daemon-reload
systemctl enable monkeysstab.service

echo "=== INSTALL COMPLETE ==="
echo "Required UART overlays:"
cat "$DEPLOY/required_overlays.txt"
echo "Configure missing overlays using rsetup before reboot."
echo "Start manually: sudo systemctl enable --now monkeysstab.service"
