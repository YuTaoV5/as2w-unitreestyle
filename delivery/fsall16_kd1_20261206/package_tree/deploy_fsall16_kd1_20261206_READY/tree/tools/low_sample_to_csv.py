#!/usr/bin/env python3
"""Convert archived `as2w_sdk2 low-capture` LOW_SAMPLE logs into CSV.

The field captures (e.g. the four-scale load test's per-round 5 s files) are
stored as the SDK2 line format:

  LOW_SAMPLE,elapsed_ms,packet_count,age_ms,tick,mode_pr,mode_machine,
              quat_w,quat_x,quat_y,quat_z,gyro_x,gyro_y,gyro_z,
              m0_q,m0_dq,m0_ddq,m0_tau,m0_mode,m0_temp, m1_... (35 slots)

This tool writes one header row plus one row per sample so the data opens in
any spreadsheet, and can append a per-file steady summary (median per motor
over the capture) to a shared summary CSV.

Usage:
  python low_sample_to_csv.py ROUND.log [--out OUT.csv] [--motors 16]
                               [--summary-csv ROUNDS_SUMMARY.csv]
Output defaults to the input path with the suffix replaced by .csv.
"""

from __future__ import annotations

import argparse
import csv
import statistics
import sys
from pathlib import Path


def median(values):
    return statistics.median(values) if values else float("nan")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("logs", nargs="+", type=Path)
    ap.add_argument("--out", type=Path, default=None,
                    help="output CSV (single input only; default = input with .csv suffix)")
    ap.add_argument("--motors", type=int, default=16,
                    help="how many motor slots to export (default 16; raw logs keep all 35)")
    ap.add_argument("--summary-csv", type=Path, default=None,
                    help="append one median row per input file to this CSV")
    args = ap.parse_args()

    if args.out is not None and len(args.logs) > 1:
        print("FATAL: --out only applies to a single input file", file=sys.stderr)
        return 2

    motors = args.motors
    summary_rows = []

    for path in args.logs:
        out = args.out or path.with_suffix(".csv")
        out.parent.mkdir(parents=True, exist_ok=True)

        header = ["elapsed_ms", "packet_count", "age_ms", "tick", "mode_pr",
                  "mode_machine", "quat_w", "quat_x", "quat_y", "quat_z",
                  "gyro_x", "gyro_y", "gyro_z"]
        for i in range(motors):
            header += [f"m{i}_q", f"m{i}_dq", f"m{i}_ddq", f"m{i}_tau_est",
                       f"m{i}_mode", f"m{i}_temp"]

        n = 0
        cols = {key: [] for key in header}
        with path.open("r", encoding="utf-8", errors="replace") as fh, \
                out.open("w", encoding="utf-8", newline="") as oh:
            w = csv.writer(oh)
            w.writerow(header)
            for line in fh:
                if not line.startswith("LOW_SAMPLE,"):
                    continue
                parts = line.rstrip("\n").split(",")
                if len(parts) < 14 + motors * 6:
                    continue
                row = parts[1:14]
                for i in range(motors):
                    o = 14 + i * 6
                    row += parts[o:o + 6]
                w.writerow(row)
                for key, val in zip(header, row):
                    try:
                        cols[key].append(float(val))
                    except ValueError:
                        pass
                n += 1

        if n == 0:
            print(f"FATAL: no LOW_SAMPLE rows in {path}", file=sys.stderr)
            return 2
        print(f"written: {out}  rows={n}")

        if args.summary_csv is not None:
            rows = {}
            for key, vals in cols.items():
                rows[key] = median(vals)
            summary_rows.append((path.name, n, rows))

    if args.summary_csv is not None and summary_rows:
        args.summary_csv.parent.mkdir(parents=True, exist_ok=True)
        exists = args.summary_csv.exists()
        with args.summary_csv.open("a", encoding="utf-8", newline="") as sh:
            w = csv.writer(sh)
            keys = list(summary_rows[0][2].keys())
            if not exists:
                w.writerow(["file", "rows"] + [f"median_{k}" for k in keys])
            for name, n, rows in summary_rows:
                w.writerow([name, n] + [f"{rows[k]:.6f}" for k in keys])
        print(f"appended: {args.summary_csv}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
