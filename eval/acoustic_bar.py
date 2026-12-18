#!/usr/bin/env python3
"""Bar chart of the model-estimated acoustic power (dB re baseline) per scenario.

Reads ``acoustic_eval.json`` and draws one group per scenario, one bar per policy.
This is the acceptance figure for the acoustic lane; the numbers are relative
(``10*log10(P_ac/P_ac(baseline))``), never absolute SPL.

usage: python acoustic_bar.py <acoustic_eval.json> <out.png>
"""

from __future__ import annotations

import json
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def main() -> int:
    src, out = sys.argv[1], sys.argv[2]
    d = json.load(open(src))
    ref = d["reference"]
    pols = list(d["policies"])
    scens = [r["scenario"] for r in d["policies"][ref]]
    x = np.arange(len(scens))
    w = 0.8 / max(1, len(pols) - 1)

    fig, ax = plt.subplots(figsize=(10, 4.4))
    for i, tag in enumerate(pols):
        if tag == ref:
            continue
        vals = [r[f"db_re_{ref}"] for r in d["policies"][tag]]
        bars = ax.bar(x + (i - 1) * w, vals, w, label=tag)
        for b, v in zip(bars, vals):
            ax.text(b.get_x() + b.get_width() / 2, v + (0.08 if v >= 0 else -0.08),
                    f"{v:+.1f}", ha="center", va="bottom" if v >= 0 else "top", fontsize=7)
    ax.axhline(0, color="black", lw=0.8)
    ax.set_xticks(x, scens, rotation=20)
    ax.set_ylabel(f"model estimate, dB re {ref}\n(- = quieter)")
    ax.set_title("Three-channel acoustic model (motor + wheel impact + self-collision)")
    ax.grid(axis="y", alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=140)
    print("WROTE", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
