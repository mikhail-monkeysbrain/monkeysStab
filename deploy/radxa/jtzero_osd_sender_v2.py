#!/usr/bin/python3

import os
import time
import json
import struct
import argparse
from pathlib import Path

os.environ["MAVLINK20"] = "1"

from pymavlink import mavutil

BANDS = (
    (5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725),
    (5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866),
    (5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945),
    (5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880),
    (5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917),
)

POWER_MW = {
    14: 25,
    27: 500,
    30: 1000,
    34: 2500,
}


def read_state(path):
    state = json.loads(path.read_text())

    if state.get("ok") is not True:
        raise ValueError("VTX state not confirmed")

    if state.get("source") != "SMARTAUDIO_V21_CONFIRMED":
        raise ValueError("Unsupported VTX state source")

    freq = int(state["frequency_mhz"])
    dbm = int(state["current_power_dbm"])

    power = POWER_MW[dbm]

    for band, channels in enumerate(BANDS, 1):
        for channel, frequency in enumerate(channels, 1):
            if frequency == freq:
                return band, channel, power, freq

    raise ValueError("Unknown frequency: " + str(freq))


def main():
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "--endpoint",
        default="tcp:127.0.0.1:5760",
    )
    parser.add_argument(
        "--vtx-state-file",
        default="/home/vio/jtzero_vtx_state.json",
    )
    parser.add_argument("--comp-ready", default="0")
    parser.add_argument("--flow", default="0")
    parser.add_argument("--repeat", action="store_true")

    args = parser.parse_args()
    path = Path(args.vtx_state_file)

    link = None
    previous = None
    previous_error = None

    while True:
        try:
            band, channel, power, freq = read_state(path)

            if link is None:
                link = mavutil.mavlink_connection(
                    args.endpoint,
                    source_system=42,
                    source_component=191,
                    dialect="ardupilotmega",
                )

            payload = (
                b"JV"
                + bytes((1, band, channel))
                + struct.pack("<H", power)
            )

            data = list(payload.ljust(96, b"\x00"))

            link.mav.data96_send(78, len(payload), data)

            current = (band, channel, power, freq)

            if current != previous:
                print(
                    f"JTVTX: band={band} channel={channel} "
                    f"freq={freq} MHz power={power} mW",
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

    if link is not None:
        link.close()


if __name__ == "__main__":
    main()
