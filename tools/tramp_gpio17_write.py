#!/usr/bin/env python3
"""Whitelist-restricted, frequency-only GPIO17 IRC Tramp writer."""

import fcntl
import json
import re
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from rc10_channels import FREQUENCIES

ROOT = Path(__file__).resolve().parent.parent
BINARY = ROOT / "build/tramp_gpio17_set"
LOCKFILE = "/tmp/monkeysstab_tramp_transaction.lock"


def write_frequency(frequency):
    if type(frequency) is not int or frequency not in FREQUENCIES:
        raise ValueError(f"Frequency is not in RC10 whitelist: {frequency}")

    if not BINARY.is_file():
        raise RuntimeError(f"GPIO17 writer not found: {BINARY}")

    with open(LOCKFILE, "a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)

        result = subprocess.run(
            ["sudo", "-n", str(BINARY), "--freq", str(frequency)],
            capture_output=True,
            text=True,
            timeout=5,
            check=False,
        )

    output = result.stdout + "\n" + result.stderr

    if result.returncode:
        raise RuntimeError(
            f"GPIO17 Tramp write failed ({result.returncode}): "
            + output[-1200:]
        )

    match = re.search(
        r"CONFIRMED frequency:\s*(\d+)\s*MHz",
        output,
    )
    if not match or int(match.group(1)) != frequency:
        raise RuntimeError("GPIO17 writer did not confirm target frequency")

    return {
        "ok": True,
        "protocol": "IRC_TRAMP",
        "transport": "GPIO17_ONEWIRE",
        "frequency_mhz": frequency,
        "confirmed": True,
        "output": output[-1200:],
    }


def main():
    try:
        if len(sys.argv) != 3 or sys.argv[1] != "--freq":
            raise ValueError("Usage: tramp_gpio17_write.py --freq MHz")

        result = write_frequency(int(sys.argv[2]))
        print(json.dumps(result, ensure_ascii=False))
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
