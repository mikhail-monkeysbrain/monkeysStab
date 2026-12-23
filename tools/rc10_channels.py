"""RC10 whitelist for the 20 approved 3.3 GHz VTX channels."""

from types import MappingProxyType

RC10_CHANNELS = (
    ("A", 1, 3083),
    ("A", 2, 3114),
    ("A", 3, 3145),
    ("A", 5, 3207),
    ("A", 6, 3238),
    ("A", 7, 3269),
    ("B", 3, 3255),
    ("B", 4, 3275),
    ("B", 5, 3295),
    ("B", 6, 3315),
    ("B", 7, 3335),
    ("C", 1, 3170),
    ("D", 2, 3345),
    ("D", 5, 3420),
    ("D", 8, 3495),
    ("E", 4, 3380),
    ("E", 5, 3405),
    ("E", 7, 3455),
    ("E", 8, 3480),
    ("F", 2, 3350),
)

BAND_NUM = MappingProxyType({
    "A": 1, "B": 2, "C": 3,
    "D": 4, "E": 5, "F": 6,
})

FREQUENCIES = frozenset(entry[2] for entry in RC10_CHANNELS)

if len(FREQUENCIES) != 20:
    raise RuntimeError("RC10 frequency whitelist contains duplicates")

_BY_FREQUENCY = {freq: (band, channel) for band, channel, freq in RC10_CHANNELS}
_BY_POSITION = {(band, channel): freq for band, channel, freq in RC10_CHANNELS}


def position_for_frequency(frequency):
    """Return (band, channel); reject frequencies outside the whitelist."""
    if type(frequency) is not int or frequency not in _BY_FREQUENCY:
        raise ValueError(f"Frequency is not in RC10 whitelist: {frequency}")
    return _BY_FREQUENCY[frequency]


def frequency_for_position(band, channel):
    """Return approved frequency for an exact RC10 position."""
    try:
        return _BY_POSITION[(band, channel)]
    except (KeyError, TypeError):
        raise ValueError(f"Position is not in RC10 whitelist: {band}{channel}")


def next_channel(frequency):
    """Return the next approved (band, channel, frequency), cyclically."""
    position = next(
        (i for i, item in enumerate(RC10_CHANNELS) if item[2] == frequency),
        None,
    )
    if position is None:
        raise ValueError(f"Frequency is not in RC10 whitelist: {frequency}")
    return RC10_CHANNELS[(position + 1) % len(RC10_CHANNELS)]
