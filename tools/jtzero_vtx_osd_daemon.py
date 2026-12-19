#!/usr/bin/python3
import argparse
import json
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

BENCH = Path("/home/radxa/IRC_Tramp_ROCK5C_bench")
PROJECT = Path("/home/radxa/monkeysStab_mb160")
sys.path.insert(0, str(PROJECT / "tools"))

import rock5c_tramp_driver as tramp

HELPER = BENCH / "tramp_rock5c_production_read"
HOST = "127.0.0.1"
PORT = 5760

SYSID = 42
COMPID = 191
MSG_ID = 172
CRC_EXTRA = 22

# GEPRC bands A-F -> JV v1 bands 1-6.
BAND_NUM = {"A": 1, "B": 2, "C": 3, "D": 4, "E": 5, "F": 6}

_positions = {}
for band, number in BAND_NUM.items():
    for channel, freq in enumerate(tramp.BANDS[band], 1):
        _positions.setdefault(freq, []).append((number, channel))


def position_for_frequency(freq):
    matches = _positions.get(freq, [])
    if len(matches) != 1:
        raise ValueError(
            f"Frequency {freq} MHz has no unique JV v1 position: {matches}"
        )
    return matches[0]


STATE_FILE = Path("/home/radxa/jtzero_vtx_state.json")


def read_state():
    # Use the state confirmed by the existing IRC Tramp bridge.
    # No independent UART reader is started here.
    data = json.loads(STATE_FILE.read_text())

    if data.get("ok") is not True:
        raise ValueError("Shared VTX state is not confirmed")
    if data.get("source") != "IRC_TRAMP_CONFIRMED":
        raise ValueError("Unexpected VTX state source")
    if data.get("protocol") != "IRC_TRAMP":
        raise ValueError("Unexpected VTX protocol")

    freq = data.get("frequency_mhz")
    power = data.get("power_setting_raw")

    if type(freq) is not int:
        raise ValueError(f"Invalid VTX frequency: {freq!r}")
    if type(power) is not int or power not in (25, 200, 1600, 5000):
        raise ValueError(f"Invalid VTX power: {power!r}")

    band, channel = position_for_frequency(freq)
    payload = b"JV" + bytes((1, band, channel)) + struct.pack("<H", power)
    return freq, power, payload


def crc_accumulate(byte, crc):
    tmp = byte ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    return (
        (crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)
    ) & 0xFFFF

def make_data96(seq, data_type, data):
    if len(data) != 7:
        raise ValueError("JV v1 payload must be exactly 7 bytes")

    full_payload = bytes((data_type, len(data))) + data + bytes(96 - len(data))
    payload = full_payload.rstrip(bytes((0,)))

    # MAVLink 2 header, message ID 172.
    header = (
        bytes((len(payload), 0, 0, seq, SYSID, COMPID))
        + MSG_ID.to_bytes(3, "little")
    )

    crc = 0xFFFF
    for byte in header + payload + bytes((CRC_EXTRA,)):
        crc = crc_accumulate(byte, crc)

    return bytes((0xFD,)) + header + payload + struct.pack("<H", crc)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--once", action="store_true",
                    help="Read Tramp and print packet; do not connect to MAVLink")
    args = ap.parse_args()

    if args.once:
        freq, power, payload = read_state()
        packet = make_data96(0, 78, payload)
        print(f"Frequency: {freq} MHz")
        print(f"Power: {power} mW")
        print(f"JV payload: {payload.hex(' ').upper()}")
        print(f"MAVLink DATA96 packet: {packet.hex(' ').upper()}")
        return

    seq = 0
    sock = None
    last_state = None
    last_good = 0.0
    next_poll = 0.0

    print("JTZero VTX OSD sender started", flush=True)

    while True:
        now = time.monotonic()

        if now >= next_poll:
            next_poll = now + 1.0
            try:
                freq, power, payload = read_state()
                last_state = payload
                last_good = time.monotonic()
                print(
                    f"TRAMP {freq} MHz / {power} mW; "
                    f"JV={payload.hex(' ').upper()}",
                    flush=True,
                )
            except Exception as exc:
                print(f"TRAMP READ ERROR: {exc}", flush=True)

        if last_state is not None and time.monotonic() - last_good <= 15:
            try:
                if sock is None:
                    sock = socket.create_connection((HOST, PORT), timeout=3)
                    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                    print("MAVLink router connected", flush=True)

                # Drain inbound MAVLink traffic on this existing connection.
                # OSD sender does not consume router data, but must read it
                # to prevent the TCP receive queue from filling.
                # Bounded drain: never let continuous MAVLink input
                # starve the outgoing VTX DATA96 message.
                for _ in range(4):
                    try:
                        incoming = sock.recv(65536, socket.MSG_DONTWAIT)
                        if not incoming:
                            raise ConnectionError("MAVLink router closed connection")
                    except BlockingIOError:
                        break

                sock.sendall(make_data96(seq, 78, last_state))
                seq = (seq + 1) & 0xFF
            except Exception as exc:
                print(f"MAVLink send error: {exc}", flush=True)
                if sock is not None:
                    sock.close()
                sock = None

        time.sleep(0.5)

if __name__ == "__main__":
    main()
