#!/usr/bin/env python3
"""VTX bridge: serialize all web requests with existing transaction lock."""
import fcntl
import json
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
LOCK = '/tmp/monkeysstab_tramp_transaction.lock'

def _call(script, *args):
    p = subprocess.run([sys.executable, str(HERE / script), *map(str, args)],
                       capture_output=True, text=True, timeout=18, check=False)
    try:
        result = json.loads(p.stdout)
    except (ValueError, TypeError):
        raise RuntimeError('VTX helper failed: ' + (p.stderr or p.stdout)[-600:])
    if p.returncode or not result.get('ok'):
        raise RuntimeError('VTX: ' + json.dumps(result, ensure_ascii=False)[-900:])
    return result


STATE_FILE = Path('/tmp/jtzero_vtx_state.json')

def _save_state(frequency, power):
    import os
    import time
    if not isinstance(frequency, int) or not 3000 <= frequency <= 6000:
        return
    if not isinstance(power, int) or not 0 <= power <= 65535:
        return
    data = {
        'ok': True,
        'source': 'IRC_TRAMP_CONFIRMED',
        'frequency_mhz': frequency,
        'power_setting_raw': power,
        'confirmed_at': time.time()
    }
    temp = STATE_FILE.with_suffix('.tmp')
    temp.write_text(json.dumps(data))
    os.replace(temp, STATE_FILE)

def state():
    # Snapshot uses read()'s UART lock; transaction lock keeps web writes exclusive.
    with open(LOCK, 'w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        result = _call('tramp_snapshot.py')
        _save_state(result['frequency_mhz'], result['power_setting_raw'])
        return result

def set_frequency(freq):
    if type(freq) is not int or not 5100 <= freq <= 6000:
        raise ValueError('Frequency must be integer 5100..6000 MHz')
    # Existing setter holds the transaction lock itself; do not acquire it here.
    result = _call('tramp_set_confirmed.py', '--freq', freq)
    # The setter confirms frequency only. Read a fresh full snapshot after it
    # releases its transaction lock; never reuse cached power.
    STATE_FILE.unlink(missing_ok=True)
    state()
    return result

def set_power(power):
    if type(power) is not int or power not in (25, 100, 200, 400, 600):
        raise ValueError('Allowed VTX raw power settings: 25, 100, 200, 400, 600')
    result = _call('tramp_power_confirmed.py', '--power', power)
    after = result.get('after')
    if isinstance(after, dict):
        _save_state(after.get('frequency_mhz'), after.get('power_raw'))
    return result

# ===== SMARTAUDIO V2.1 BACKEND =====
# Explicit selection; legacy Tramp functions above remain untouched.
import os as _vtx_os
_tramp_state = state
_tramp_set_frequency = set_frequency
_tramp_set_power = set_power

def _gpio17_state():
    from rc10_channels import FREQUENCIES

    result = _call("tramp_gpio17_read.py")
    frequency = result.get("frequency_mhz")
    power = result.get("power_setting_raw")

    if type(frequency) is not int or frequency not in FREQUENCIES:
        raise RuntimeError("GPIO17 read returned frequency outside RC10 whitelist")
    if type(power) is not int:
        raise RuntimeError("GPIO17 read returned invalid power value")

    result.update({
        "ok": True,
        "source": "IRC_TRAMP_CONFIRMED",
        "protocol": "IRC_TRAMP",
        "transport": "GPIO17_ONEWIRE",
        "power_control_available": True,
        "frequency_control_available": True,
    })
    _save_state(frequency, power)
    return result


def _protocol():
    value = _vtx_os.environ.get("MONKEYS_VTX_PROTOCOL", "GPIO17_TRAMP").upper()
    if value not in ("SMARTAUDIO", "TRAMP", "GPIO17_TRAMP"):
        raise ValueError("MONKEYS_VTX_PROTOCOL must be SMARTAUDIO, TRAMP or GPIO17_TRAMP")
    return value

def _smart_state():
    from smartaudio_web_adapter import state as read_state
    result = read_state()
    data = {
        "ok": True, "source": result["source"],
        "frequency_mhz": result["frequency_mhz"],
        "power_raw": result["power_raw"],
        "current_power_dbm": result["current_power_dbm"],
        "power_levels_dbm": result["power_levels_dbm"],
        "power_level_count": result["power_level_count"],
        "protocol": "SMARTAUDIO_V21",
        "confirmed_at": result["confirmed_at"],
    }
    temp = STATE_FILE.with_suffix(".tmp")
    temp.write_text(json.dumps(data))
    _vtx_os.replace(temp, STATE_FILE)
    return result

def state():
    protocol = _protocol()
    if protocol == "GPIO17_TRAMP":
        return _gpio17_state()
    if protocol == "TRAMP":
        return _tramp_state()
    return _smart_state()

def set_frequency(freq, *, rc10=False):
    protocol = _protocol()

    if protocol == "GPIO17_TRAMP":
        from rc10_channels import FREQUENCIES
        from vtx_fc_safety import require_disarmed

        if type(freq) is not int or freq not in FREQUENCIES:
            raise ValueError("Frequency is not in RC10 whitelist")

        # RC10 is a ground-station switch and works in both ARM states.
        # Manual Web API frequency changes retain the DISARMED interlock.
        if not rc10:
            require_disarmed()

        result = _call("tramp_gpio17_write.py", "--freq", freq)
        confirmed = _gpio17_state()

        if confirmed.get("frequency_mhz") != freq:
            raise RuntimeError("GPIO17 frequency readback does not match target")

        result["readback"] = confirmed
        return result

    if protocol == "TRAMP":
        from vtx_fc_safety import require_disarmed
        require_disarmed()
        return _tramp_set_frequency(freq)

    from smartaudio_set_confirmed import set_frequency as smart_set
    result = smart_set(freq)
    _smart_state()
    return result

def set_power(power):
    protocol = _protocol()

    if protocol == "GPIO17_TRAMP":
        if type(power) is not int or power not in (25, 200, 1600, 5000):
            raise ValueError("Allowed GPIO17 Tramp power values: 25, 200, 1600, 5000")

        result = _call("tramp_gpio17_power.py", "--power", power)
        if not isinstance(result, dict) or result.get("ok") is not True:
            raise RuntimeError("GPIO17 Tramp power command was not confirmed")

        # The GPIO17 power helper already writes P and verifies the
        # subsequent Tramp v response. Do not perform a second hardware read.
        if result.get("power_setting_raw") != power or result.get("confirmed") is not True:
            raise RuntimeError("GPIO17 Tramp power confirmation mismatch")

        cached = {}
        try:
            cached = json.loads(STATE_FILE.read_text())
        except (OSError, ValueError):
            pass

        frequency = cached.get("frequency_mhz")
        if type(frequency) is not int:
            snapshot = _gpio17_state()
            frequency = snapshot.get("frequency_mhz")

        _save_state(frequency, power)

        return {
            "ok": True,
            "after": {
                "frequency_mhz": frequency,
                "power_raw": power,
                "power_setting_raw": power,
            },
            "protocol": "IRC_TRAMP",
            "transport": "GPIO17_ONEWIRE",
        }

    if protocol == "TRAMP":
        from vtx_fc_safety import require_disarmed
        require_disarmed()
        return _tramp_set_power(power)

    from smartaudio_set_confirmed import set_power as smart_set_power
    result = smart_set_power(power)
    _smart_state()
    return result
