#!/usr/bin/python3

import json
import subprocess
import sys

BINARY = "/usr/local/sbin/monkeysstab-smartaudio-gpiomem"
FC_BINARY = "/usr/local/libexec/monkeysstab/fc_control"
FC_ENDPOINT = "tcp://127.0.0.1:5760"

POWER_LEVELS = (14, 27, 30, 34)
ENV = {"PATH": "/usr/bin:/bin"}


def main():
    if len(sys.argv) != 2:
        raise RuntimeError("Expected one power index")

    if sys.argv[1] not in ("0", "1", "2", "3"):
        raise RuntimeError("Invalid power index")

    index = int(sys.argv[1])

    fc = subprocess.run(
        [FC_BINARY, FC_ENDPOINT, "status"],
        capture_output=True,
        text=True,
        timeout=6,
        check=True,
        env=ENV,
    )

    status = json.loads(fc.stdout.strip().splitlines()[-1])

    if (
        status.get("ok") is not True
        or status.get("armed") is not False
        or status.get("sysid") != 1
        or status.get("compid") != 1
    ):
        raise RuntimeError("FC DISARMED not confirmed")

    result = subprocess.run(
        [BINARY, "--set-power-index", str(index)],
        capture_output=True,
        text=True,
        timeout=4,
        env=ENV,
    )

    print(json.dumps({
        "ok": result.returncode == 0,
        "power_index": index,
        "power_dbm": POWER_LEVELS[index],
        "readback_required": True,
        "returncode": result.returncode,
        "stdout": result.stdout[-2000:],
        "stderr": result.stderr[-1000:],
    }))

    return result.returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except Exception as exc:
        print("ERROR:", exc, file=sys.stderr)
        sys.exit(1)
