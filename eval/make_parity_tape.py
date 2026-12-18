#!/usr/bin/env python3
"""Re-target an existing C++ parity tape to a new ONNX weight.

The tape format (fsall16_kd1_replay.cpp) is

    scen, q16, dq16, g3, quat4, cmd3, ref_obs57, ref_action16, clean_action16

``ref_obs`` are the policy observations recorded from the sensor tape; feeding them to
a *different* ONNX gives that weight's reference action, which is exactly what the
deployment implementation must reproduce.  Only ``clean_action`` (and ``ref_action``,
which the tool prints as informational) are rewritten; every raw sensor column and
every obs column is kept byte-identical so the obs-assembly check is unaffected.

usage: python make_parity_tape.py <src_tape.csv> <policy.onnx> <out_tape.csv>
"""
import csv, sys
import numpy as np
import onnxruntime as ort

src, onnx, out = sys.argv[1], sys.argv[2], sys.argv[3]
rows = list(csv.reader(open(src)))
hdr, body = rows[0], rows[1:]
obs_col = hdr.index("ref_obs0")
act_col = hdr.index("ref_action0")
clean_col = hdr.index("clean_action0")
assert act_col - obs_col == 57 and clean_col - act_col == 16, "unexpected tape layout"

sess = ort.InferenceSession(onnx, providers=["CPUExecutionProvider"])
inp = sess.get_inputs()[0].name
max_dev = 0.0
n = 0
for r in body:
    if not r:
        continue
    obs = np.asarray([float(x) for x in r[obs_col:obs_col + 57]], dtype=np.float32)[None]
    a = sess.run(None, {inp: obs})[0][0].astype(float)
    old = np.asarray([float(x) for x in r[clean_col:clean_col + 16]])
    max_dev = max(max_dev, float(np.max(np.abs(a - old))))
    for i in range(16):
        r[act_col + i] = repr(float(a[i]))
        r[clean_col + i] = repr(float(a[i]))
    n += 1

with open(out, "w", newline="") as fh:
    w = csv.writer(fh)
    w.writerow(hdr)
    w.writerows(body)
print(f"frames={n} max|new_clean - old_clean|={max_dev:.4e} -> {out}")
