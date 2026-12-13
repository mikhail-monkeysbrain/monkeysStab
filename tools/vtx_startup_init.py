#!/usr/bin/env python3
import json
from vtx_web_bridge import state

try:
    result = state()
    print("VTX STARTUP:", json.dumps(result), flush=True)
except Exception as exc:
    print("VTX STARTUP WARNING:", exc, flush=True)
