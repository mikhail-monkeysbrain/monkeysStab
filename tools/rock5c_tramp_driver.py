#!/usr/bin/env python3
"""
GEPRC MATEN 3.3G 5W VTX PRO — ROCK 5C IRC Tramp driver.

Initial stage: offline contract and validation only.
No GPIO access, no subprocesses, no hardware writes.
"""

BANDS = {
    "A": (3083, 3114, 3145, 3176, 3207, 3238, 3269, 3300),
    "B": (3215, 3235, 3255, 3275, 3295, 3315, 3335, 3355),
    "C": (3170, 3190, 3210, 3230, 3250, 3270, 3290, 3310),
    "D": (3320, 3345, 3370, 3395, 3420, 3445, 3470, 3495),
    "E": (3310, 3330, 3355, 3380, 3405, 3430, 3455, 3480),
    "F": (3330, 3350, 3370, 3390, 3410, 3430, 3450, 3470),
}

ALLOWED_POWER_MW = (25, 200, 1600, 5000)

ALLOWED_FREQUENCIES = frozenset(
    frequency
    for channels in BANDS.values()
    for frequency in channels
)

TRANSPORT = "ROCK5C_GPIO_PIN22_ONEWIRE"
PROTOCOL = "IRC_TRAMP"


class TrampValidationError(ValueError):
    pass


def validate_frequency(frequency_mhz, band=None, channel=None):
    if type(frequency_mhz) is not int:
        raise TrampValidationError("Frequency must be an integer")

    if frequency_mhz not in ALLOWED_FREQUENCIES:
        raise TrampValidationError(
            f"Unsupported GEPRC frequency: {frequency_mhz} MHz"
        )

    if (band is None) != (channel is None):
        raise TrampValidationError(
            "Band and channel must be supplied together"
        )

    if band is not None:
        if not isinstance(band, str) or band not in BANDS:
            raise TrampValidationError("Unknown band")

        if type(channel) is not int or not 1 <= channel <= 8:
            raise TrampValidationError("Channel must be 1..8")

        expected = BANDS[band][channel - 1]
        if frequency_mhz != expected:
            raise TrampValidationError(
                f"{band}{channel} is {expected} MHz, "
                f"not {frequency_mhz} MHz"
            )

    return frequency_mhz


def frequency_for_position(band, channel):
    if not isinstance(band, str) or band not in BANDS:
        raise TrampValidationError("Unknown band")

    if type(channel) is not int or not 1 <= channel <= 8:
        raise TrampValidationError("Channel must be 1..8")

    return BANDS[band][channel - 1]


def validate_power(power_mw):
    if type(power_mw) is not int:
        raise TrampValidationError("Power must be an integer")

    if power_mw not in ALLOWED_POWER_MW:
        raise TrampValidationError(
            f"Unsupported GEPRC power: {power_mw} mW"
        )

    return power_mw


def parse_snapshot_output(output):
    """Parse RX_r, RX_v and RX_s lines from the C++ helper."""
    import re

    if not isinstance(output, str):
        raise TrampValidationError("Snapshot output must be text")

    frames = {}

    for line in output.splitlines():
        match = re.fullmatch(r"RX_([rvs]):\s*((?:[0-9A-Fa-f]{2}\s*){16})", line.strip())

        if not match:
            continue

        command = match.group(1)

        if command in frames:
            raise TrampValidationError(
                f"Duplicate response for command {command}"
            )

        frame = bytes.fromhex(match.group(2))

        if len(frame) != 16:
            raise TrampValidationError("Invalid frame length")

        if frame[0] != 0x0F or frame[1] != ord(command):
            raise TrampValidationError(
                f"Invalid header or command for {command}"
            )

        if frame[15] != 0:
            raise TrampValidationError("Invalid frame end")

        if (sum(frame[1:14]) & 0xFF) != frame[14]:
            raise TrampValidationError(
                f"Checksum mismatch for {command}"
            )

        def u16(offset):
            return int.from_bytes(frame[offset:offset + 2], "little")

        if command == "r":
            if u16(2) <= 0 or u16(4) < u16(2):
                raise TrampValidationError("Invalid frequency range")

        elif command == "v":
            if u16(2) not in ALLOWED_FREQUENCIES:
                raise TrampValidationError(
                    "VTX frequency is outside GEPRC table"
                )

        elif not any(frame[2:14]):
            raise TrampValidationError("Empty status response")

        frames[command] = frame

    if set(frames) != {"r", "v", "s"}:
        raise TrampValidationError(
            "Snapshot must contain exactly r, v and s responses"
        )

    return frames



def decode_snapshot(frames):
    """Validate and decode a complete r/v/s snapshot."""
    if not isinstance(frames, dict) or set(frames) != {"r", "v", "s"}:
        raise TrampValidationError("Incomplete snapshot frames")

    for command in ("r", "v", "s"):
        frame = frames[command]

        if not isinstance(frame, (bytes, bytearray)) or len(frame) != 16:
            raise TrampValidationError(
                f"Invalid frame type or length for {command}"
            )

        if frame[0] != 0x0F or frame[1] != ord(command):
            raise TrampValidationError(
                f"Invalid header or command for {command}"
            )

        if frame[15] != 0:
            raise TrampValidationError(f"Invalid frame end for {command}")

        if (sum(frame[1:14]) & 0xFF) != frame[14]:
            raise TrampValidationError(
                f"Checksum mismatch for {command}"
            )

    def u16(frame, offset):
        return int.from_bytes(frame[offset:offset + 2], "little")

    r = frames["r"]
    v = frames["v"]
    s = frames["s"]

    if u16(r, 2) <= 0 or u16(r, 4) < u16(r, 2):
        raise TrampValidationError("Invalid frequency range")

    frequency = u16(v, 2)
    if frequency not in ALLOWED_FREQUENCIES:
        raise TrampValidationError("VTX frequency is outside GEPRC table")

    if not any(s[2:14]):
        raise TrampValidationError("Empty status response")

    power_raw = u16(v, 4)

    return {
        "ok": True,
        "protocol": PROTOCOL,
        "transport": TRANSPORT,
        "frequency_mhz": frequency,
        "power_setting_raw": power_raw,
        "power_mw": power_raw if power_raw in ALLOWED_POWER_MW else None,
        "band": None,
        "channel": None,
        "frequency_min_mhz": u16(r, 2),
        "frequency_max_mhz": u16(r, 4),
        "power_limit_raw": u16(r, 6),
        "status_raw": list(s[2:14]),
        "status_field_6_raw": u16(s, 6),
    }
