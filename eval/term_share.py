#!/usr/bin/env python3
"""Per-term reward share from an Isaac Lab / rsl_rl training log.

Isaac Lab prints ``Episode_Reward/<term>: <value>`` once per iteration.  The lane
discipline is "no term may dominate silently", so this turns the last iteration
block into a share table: ``share = |value| / Σ|value|``.

usage: python term_share.py <train.log> [--iteration N] [--top 40]
"""

from __future__ import annotations

import argparse
import re


def parse(path: str, iteration: int | None):
    it = None
    blocks: dict[int, dict[str, float]] = {}
    for line in open(path, errors="ignore"):
        m = re.search(r"Learning iteration (\d+)/", line)
        if m:
            it = int(m.group(1))
            blocks.setdefault(it, {})
            continue
        m = re.search(r"Episode_Reward/([A-Za-z0-9_]+):\s*(-?[\d.]+)", line)
        if m and it is not None:
            blocks[it][m.group(1)] = float(m.group(2))
    if not blocks:
        raise SystemExit(f"no Episode_Reward lines found in {path}")
    if iteration is None:
        iteration = max(blocks)
    if iteration not in blocks:
        raise SystemExit(f"iteration {iteration} not in log (have {min(blocks)}..{max(blocks)})")
    return iteration, blocks[iteration]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("log")
    ap.add_argument("--iteration", type=int, default=None)
    ap.add_argument("--top", type=int, default=40)
    args = ap.parse_args()

    it, terms = parse(args.log, args.iteration)
    total = sum(abs(v) for v in terms.values())
    rows = sorted(terms.items(), key=lambda kv: -abs(kv[1]))
    print(f"# iteration {it}   Σ|term| = {total:.4f}\n")
    print("| term | value | share |")
    print("|---|---|---|")
    for name, v in rows[: args.top]:
        print(f"| `{name}` | {v:+.4f} | {abs(v) / total * 100:5.2f} % |")
    quiet = {k: v for k, v in terms.items() if k in (
        "wheel_lift_ceiling", "wheel_impact_speed", "wheel_impact_force",
        "wheel_scrub", "airborne")}
    if quiet:
        print(f"\nquiet-family share: {sum(abs(v) for v in quiet.values()) / total * 100:.2f} %")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
