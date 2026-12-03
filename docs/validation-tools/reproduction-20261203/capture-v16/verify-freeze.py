#!/usr/bin/env python3
"""Verify frozen static and already-CLOSED evidence pins only."""
from pathlib import Path
import json,hashlib
b=Path(__file__).resolve().parent;m=json.loads((b/'manifest.json').read_text())
for row in m['files']+m['external_static_and_CLOSED_pins']:
 p=Path(row['path']);assert p.is_file() and p.stat().st_size==row['bytes'] and hashlib.sha256(p.read_bytes()).hexdigest()==row['sha256'],str(p)
assert m['all16_FULL_manual_flags_false'] is True and m['runtime_ready'] is False and m['retry_runtime_results_read'] is False
print(json.dumps({'files':len(m['files']),'external_pins':len(m['external_static_and_CLOSED_pins']),'runtime_ready':False,'retry_runtime_read':False}))
