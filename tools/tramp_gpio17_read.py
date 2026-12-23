#!/usr/bin/env python3
"""Read-only IRC Tramp adapter using the verified GPIO17 backend."""

import fcntl
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BINARY = ROOT / "build/tramp_gpio17_v"
LOCKFILE = "/tmp/monkeysstab_tramp_transaction.lock"


def parse_output(output):
    frame = None

    for line in output.splitlines():
        match = re.search(
            r"(?<![0-9A-Fa-f])"
            r"((?:[0-9A-Fa-f]{2}\s+){15}[0-9A-Fa-f]{2})"
            r"(?![0-9A-Fa-f])",
            line,
        )
        if match:
            frame = bytes.fromhex(match.group(1))
            break

    if frame is None or len(frame) != 16:
        raise ValueError("Tramp response frame not found")

    if frame[0] != 0x0F or frame[1] != ord("v") or frame[15] != 0:
        raise ValueError("Invalid Tramp response header")

    if (sum(frame[1:14]) & 0xFF) != frame[14]:
        raise ValueError("Tramp checksum mismatch")

    frequency = int.from_bytes(frame[2:4], "little")
    power = int.from_bytes(frame[4:6], "little")

    if not 3000 <= frequency <= 4000:
        raise ValueError(f"Unexpected 3.3 GHz frequency: {frequency}")

    return {
        "ok": True,
        "protocol": "IRC_TRAMP",
        "transport": "GPIO17_ONEWIRE",
        "command": "v",
        "frequency_mhz": frequency,
        "power_setting_raw": power,
        "raw_hex": frame.hex(" ").upper(),
    }


def read_state():
    if not BINARY.is_file():
        raise RuntimeError(f"GPIO17 backend not found: {BINARY}")

    with open(LOCKFILE, "a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)

        result = subprocess.run(
            ["sudo", "-n", str(BINARY)],
            capture_output=True,
            text=True,
            timeout=3,
            check=False,
        )

    if result.returncode:
        raise RuntimeError(
            f"GPIO17 backend exit={result.returncode}: "
            f"{result.stderr.strip()} {result.stdout.strip()}"
        )

    return parse_output(result.stdout)


def main():
    try:
        print(json.dumps(read_state(), ensure_ascii=False))
        return 0
    except Exception as exc:
        print(json.dumps({
            "ok": False,
            "protocol": "IRC_TRAMP",
            "transport": "GPIO17_ONEWIRE",
            "error": str(exc),
        }, ensure_ascii=False))
        return 1


if __name__ == "__main__":
    sys.exit(main())
