#!/usr/bin/env python3
"""Confirmed GPIO17 IRC Tramp power write."""

import argparse
import fcntl
import json
import re
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
BINARY = ROOT / "build/tramp_gpio17_power"
LOCKFILE = "/tmp/monkeysstab_tramp_transaction.lock"
ALLOWED = {25, 200, 1600, 5000}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--power", type=int, required=True)
    args = parser.parse_args()

    if args.power not in ALLOWED:
        raise ValueError("Power is not in RC11 whitelist")

    if not BINARY.is_file():
        raise RuntimeError("GPIO17 power binary is missing")

    with open(LOCKFILE, "a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        result = subprocess.run(
            ["sudo", "-n", str(BINARY), "--power", str(args.power)],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )

    if result.returncode:
        raise RuntimeError(
            f"Tramp power write failed ({result.returncode}): "
            f"{result.stderr.strip()} {result.stdout.strip()}"
        )

    match = re.search(r"CONFIRMED power: (\d+) mW", result.stdout)
    if not match or int(match.group(1)) != args.power:
        raise RuntimeError("Tramp power readback did not match target")

    print(json.dumps({
        "ok": True,
        "protocol": "IRC_TRAMP",
        "transport": "GPIO17_ONEWIRE",
        "power_setting_raw": args.power,
        "confirmed": True,
    }))
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print(json.dumps({"ok": False, "error": str(exc)}))
        sys.exit(1)
