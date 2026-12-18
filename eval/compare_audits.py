#!/usr/bin/env python3
"""Compare several quiet_audit reports into one markdown table + a delta table.

usage: python compare_audits.py <baseline.json> <cand1.json> [<cand2.json> ...]
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

KEYS = [
    ("lift_p95_mm", "抬腿 p95 (mm)", 1),
    ("lift_max_mm", "抬腿 max (mm)", 1),
    ("td_vz_p95", "落地 vz p95 (m/s)", 3),
    ("td_force_p95", "落地力 p95 (N)", 1),
    ("contact_force_p95", "接触力 p95 (N)", 1),
    ("air_frac", "空中占比", 3),
    ("landings", "落地次数", 0),
    ("slip_rms", "滑移 RMS (m/s)", 3),
    ("action_step_rms", "动作步长 RMS", 4),
    ("mean_vx", "mean vx", 3),
    ("mean_vy", "mean vy", 3),
    ("mean_wz", "mean wz", 3),
    ("tilt_p95_deg", "tilt p95 (deg)", 2),
]


def load(path):
    d = json.loads(Path(path).read_text())
    return d


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    reps = [load(p) for p in sys.argv[1:]]
    base, cands = reps[0], reps[1:]
    scens = list(base["scenarios"].keys())

    lines = []
    lines.append("| 场景 | 指标 | " + " | ".join(r["tag"] for r in reps) + " |")
    lines.append("|---|---|" + "---|" * len(reps))
    for s in scens:
        for k, label, nd in KEYS:
            vals = []
            for r in reps:
                v = r["scenarios"][s].get(k)
                vals.append("—" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v)))
            lines.append(f"| {s} | {label} | " + " | ".join(vals) + " |")
        falls = ["FALL" if r["scenarios"][s]["fall_any"] else "ok" for r in reps]
        lines.append(f"| {s} | 跌倒 | " + " | ".join(falls) + " |")

    print("\n".join(lines))

    if cands:
        print("\n### 相对基线变化（负 = 更安静）\n")
        print("| 场景 | 指标 | " + " | ".join(r["tag"] for r in cands) + " |")
        print("|---|---|" + "---|" * len(cands))
        for s in scens:
            for k, label, nd in KEYS:
                if k in ("mean_vx", "mean_vy", "mean_wz", "tilt_p95_deg"):
                    continue
                b = base["scenarios"][s].get(k)
                if not isinstance(b, (int, float)) or b == 0:
                    continue
                cells = []
                for r in cands:
                    v = r["scenarios"][s].get(k)
                    if not isinstance(v, (int, float)):
                        cells.append("—")
                    else:
                        cells.append(f"{(v - b) / b * 100:+.1f}%")
                print(f"| {s} | {label} | " + " | ".join(cells) + " |")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
