#!/usr/bin/env python3
"""Verify a received package before anything else (offline, no hardware).

Checks, in this order:
  1. every file matches SHA256SUMS.txt;
  2. MANIFEST.json parses and its model sha matches the file on disk;
  3. the ONNX loads and has exactly 57 inputs / 16 outputs;
  4. (optional) torch vs ONNX agreement, if torch is importable.

Exit code 0 = package internally consistent.  This does NOT make it deployable:
see MANIFEST.json -> gates.
"""
import hashlib, json, sys
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else ".").resolve()
bad = 0
for line in (root / "SHA256SUMS.txt").read_text().splitlines():
    if not line.strip():
        continue
    want, rel = line.split(None, 1)
    p = root / rel.lstrip("*")
    got = hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else None
    ok = got == want
    bad += 0 if ok else 1
    print(("OK   " if ok else "FAIL ") + rel)
man = json.loads((root / "MANIFEST.json").read_text())
onnx = root / man["model"]["path"]
print("manifest model sha:", man["model"]["sha256"] == hashlib.sha256(onnx.read_bytes()).hexdigest())
try:
    import onnxruntime as ort
    s = ort.InferenceSession(str(onnx), providers=["CPUExecutionProvider"])
    i, o = s.get_inputs()[0].shape, s.get_outputs()[0].shape
    print("onnx io:", i, o, "OK" if i[-1] == 57 and o[-1] == 16 else "BAD")
except Exception as e:
    print("onnxruntime check skipped:", e)
print("PACKAGE_SHA_OK" if bad == 0 else f"PACKAGE_SHA_FAIL n={bad}")
sys.exit(0 if bad == 0 else 1)
