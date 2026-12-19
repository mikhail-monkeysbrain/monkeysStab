#!/usr/bin/env python3
"""IRC Tramp bridge for Radxa ROCK 5C production runtime."""

import json
import os
import re
import subprocess
import time
from pathlib import Path

BENCH = Path("/home/radxa/IRC_Tramp_ROCK5C_bench")
WRITER = Path("/usr/local/libexec/monkeysstab/tramp_write_live")
READER = Path("/usr/local/libexec/monkeysstab/tramp_read_live")

STATE_FILE = Path("/home/radxa/jtzero_vtx_state.json")

ALLOWED_FREQUENCIES = {
    3083, 3114, 3145, 3207, 3238, 3269,
    3255, 3275, 3295, 3315, 3335, 3170,
    3345, 3420, 3495, 3380, 3405, 3455,
    3480, 3350,
}
ALLOWED_POWER = {25, 200, 1600, 5000}


def _run(command, timeout=30):
    argv = ["sudo", "-n", *map(str, command)]
    is_reader = bool(command) and str(command[0]) == str(READER)

    attempts = 12 if is_reader else 1

    for attempt in range(attempts):
        p = subprocess.run(
            argv,
            capture_output=True,
            text=True,
            timeout=timeout,
            check=False,
        )

        if p.returncode == 0:
            return p.stdout

        error = (p.stderr or p.stdout)[-1200:]

        if (
            is_reader
            and "Existing transaction lock unavailable or busy" in error
            and attempt + 1 < attempts
        ):
            time.sleep(0.25)
            continue

        raise RuntimeError(
            f"Tramp command failed ({p.returncode}): {error}"
        )

    raise RuntimeError("Tramp reader: lock remained busy after retries")


def _save_state(frequency, power):
    data = {
        "ok": True,
        "source": "IRC_TRAMP_CONFIRMED",
        "protocol": "IRC_TRAMP",
        "frequency_mhz": int(frequency),
        "power_setting_raw": int(power),
        "power_raw": int(power),
        "confirmed_at": time.time(),
    }
    tmp = STATE_FILE.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False) + "\n")
    os.replace(tmp, STATE_FILE)
    return data


def _parse_frame(output):
    match = re.search(r"^RX_v:\s*((?:[0-9A-Fa-f]{2}\s*){16})$",
                      output, re.MULTILINE)
    if not match:
        raise RuntimeError("Tramp reader: validated RX_v frame not found")

    frame = bytes.fromhex(match.group(1))
    if len(frame) != 16 or frame[0] != 0x0F or frame[1] != ord("v"):
        raise RuntimeError("Tramp reader: invalid VTX frame")

    if frame[15] != 0:
        raise RuntimeError("Tramp reader: invalid frame terminator")

    frequency = frame[2] | (frame[3] << 8)
    power = frame[4] | (frame[5] << 8)

    if frequency <= 0 or power <= 0:
        raise RuntimeError("Tramp reader: invalid frequency or power")

    return frequency, power


def _parse_after(output):
    match = re.search(
        r"AFTER\s+frequency=(\d+)\s+MHz\s+power=(\d+)\s+mW",
        output,
    )
    if not match or "READBACK MATCH" not in output:
        raise RuntimeError("Tramp writer did not confirm final readback")
    return int(match.group(1)), int(match.group(2))


def _protocol():
    return "TRAMP"


def state():
    output = _run([READER], timeout=15)
    frequency, power = _parse_frame(output)
    return _save_state(frequency, power)


def _write(*args):
    output = _run([WRITER, *args], timeout=35)
    frequency, power = _parse_after(output)
    data = _save_state(frequency, power)
    return {
        "ok": True,
        "source": "IRC_TRAMP_CONFIRMED",
        "output": output,
        "after": {
            "frequency_mhz": frequency,
            "power_raw": power,
            "power_setting_raw": power,
        },
        "state": data,
    }


def set_frequency(freq):
    if type(freq) is not int or freq not in ALLOWED_FREQUENCIES:
        raise ValueError(f"Unsupported RC10 frequency: {freq}")
    result = _write("--set-frequency", freq)
    if result["after"]["frequency_mhz"] != freq:
        raise RuntimeError("RC10 frequency readback mismatch")
    return result


def set_power(power):
    if type(power) is not int or power not in ALLOWED_POWER:
        raise ValueError(f"Unsupported RC11 power: {power}")
    result = _write("--set-power", power)
    if result["after"]["power_raw"] != power:
        raise RuntimeError("RC11 power readback mismatch")
    return result
