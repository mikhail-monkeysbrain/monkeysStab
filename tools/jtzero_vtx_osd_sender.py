#!/usr/bin/env python3
"""JTVTX DATA96 sender for confirmed 3.3 GHz IRC Tramp state."""

import os
os.environ["MAVLINK20"] = "1"

import argparse
import json
import struct
import subprocess
import sys
import time
from pathlib import Path

from pymavlink import mavutil
from rc10_channels import position_for_frequency

POWER_MW_ALLOWED = {25, 200, 1600, 5000}
DEFAULT_STATE = Path("/tmp/jtzero_vtx_state.json")


def read_state(path):
    if not path.is_file():
        reader = Path(__file__).with_name("tramp_gpio17_read.py")
        result = subprocess.run(
            [sys.executable, str(reader)],
            capture_output=True, text=True, timeout=5
        )
        if result.returncode:
            raise RuntimeError("Initial Tramp read failed: " + result.stderr.strip())

        raw = json.loads(result.stdout)
        if raw.get("ok") is not True:
            raise RuntimeError("Initial Tramp read not confirmed: " + str(raw))

        state = {
            "ok": True,
            "source": "IRC_TRAMP_CONFIRMED",
            "protocol": raw.get("protocol", "IRC_TRAMP"),
            "transport": raw.get("transport", "GPIO17_ONEWIRE"),
            "frequency_mhz": raw["frequency_mhz"],
            "power_setting_raw": raw["power_setting_raw"],
        }
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps(state))
        os.replace(tmp, path)

    state = json.loads(path.read_text())

    if state.get("ok") is not True:
        raise ValueError("VTX state is not confirmed")

    if state.get("source") != "IRC_TRAMP_CONFIRMED":
        raise ValueError("Unsupported VTX state source")

    if state.get("protocol") not in (None, "IRC_TRAMP"):
        raise ValueError("Unexpected VTX protocol")

    if state.get("transport") not in (None, "GPIO17_ONEWIRE"):
        raise ValueError("Unexpected VTX transport")

    frequency = state.get("frequency_mhz")
    power = state.get("power_setting_raw")

    if type(frequency) is not int:
        raise ValueError("Invalid VTX frequency")

    if type(power) is not int or power not in POWER_MW_ALLOWED:
        raise ValueError("Unsupported Tramp power value: " + repr(power))

    band, channel = position_for_frequency(frequency)

    band_num = ord(band) - ord("A") + 1

    payload = (
        b"JV"
        + bytes((1, band_num, channel))
        + struct.pack("<H", power)
    )

    return band, channel, frequency, power, payload


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--endpoint", default="tcp:127.0.0.1:5760")
    parser.add_argument("--vtx-state-file", type=Path, default=DEFAULT_STATE)
    parser.add_argument("--comp-ready", default="0")
    parser.add_argument("--flow", default="0")
    parser.add_argument("--repeat", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    link = None
    previous = None
    previous_error = None

    try:
        while True:
            try:
                band, channel, frequency, power, payload = read_state(
                    args.vtx_state_file
                )

                current = (band, channel, frequency, power)

                if args.dry_run:
                    print(
                        f"DRY-RUN: {band}{channel} {frequency} MHz; "
                        f"power={power} mW; DATA96={payload.hex(' ')}",
                        flush=True,
                    )
                else:
                    if link is None:
                        link = mavutil.mavlink_connection(
                            args.endpoint,
                            source_system=42,
                            source_component=191,
                            dialect="ardupilotmega",
                        )

                    link.mav.data96_send(
                        78, len(payload), list(payload.ljust(96, b"\x00"))
                    )

                    if current != previous:
                        print(
                            f"JTVTX: band={band} channel={channel} "
                            f"freq={frequency} MHz power={power} mW",
                            flush=True,
                        )

                previous = current
                previous_error = None

            except Exception as exc:
                error = str(exc)
                if error != previous_error:
                    print("JTVTX ERROR:", error, flush=True)
                    previous_error = error

                if link is not None:
                    link.close()
                    link = None

            if not args.repeat:
                break

            time.sleep(0.5)

    finally:
        if link is not None:
            link.close()


if __name__ == "__main__":
    main()
