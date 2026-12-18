#!/usr/bin/env python3
"""Map the closed-loop capability + quiet envelope of a flat policy in MuJoCo.

For each command it records the same quantities as ``quiet_audit.py`` (wheels down,
lift height, landing force/impulse, tilt) plus the achieved velocity, so the answer
to "what can this policy do, and how fast" is measured rather than assumed.

Three one-axis sweeps (vx / wz / vy) + a 2-D grid at a typical driving speed, run
for one or more policies.  Prints JSON + two figures:

  <out>/<tag>_envelope.png    one-axis sweeps: air fraction and impact impulse
  <out>/<tag>_map.png         air fraction over (wz, vy) at vx = 0.3

usage: MUJOCO_GL=egl python envelope_sweep.py --onnx tag=path [--onnx ...] --out dir
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

import numpy as np

EVAL7 = "/home/robot/as2w-flatstep-kd1-orig-20261209/eval/evalmj57"
sys.path.insert(0, EVAL7)
os.chdir(EVAL7)

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import quiet_audit as QA  # noqa: E402

VX = [0.0, 0.15, 0.3, 0.45, 0.6, 0.8]
WZ = [-0.8, -0.5, -0.25, 0.25, 0.5, 0.8]
VY = [-0.45, -0.3, 0.15, 0.3, 0.45]
GRID_WZ = [-0.5, 0.0, 0.5]
GRID_VY = [-0.3, 0.0, 0.3]
GRID_VX = 0.3
SECONDS = 6.0
SEEDS = [(0.0, 0.0), (0.04, 0.15)]


def point(onnx, cmd, seeds=SEEDS, duration=SECONDS, tmpdir="/tmp/envsw"):
    rows = []
    for i, (y0, jit) in enumerate(seeds):
        run = QA.rollout(onnx, cmd, duration, y0, jit, seed=7000 + i, mu=0.55, tmpdir=tmpdir)
        T = len(run["t"])
        warm = int(1.0 / QA.POLICY_DT)
        contact = run["contact"].astype(bool)
        fz = run["fz"]
        lift = run["lift"]
        vx, vy, wz = run["vx_base"], run["vy_base"], run["yaw"]
        yaw = np.unwrap(wz)
        half = np.arange(T) >= max(warm, T // 2)
        dt_half = float(run["t"][half][-1] - run["t"][half][0])
        mean_wz = float((yaw[half][-1] - yaw[half][0]) / dt_half) if dt_half > 0 else 0.0

        # landing impulse (same definition as quiet_audit)
        imp = 0.0
        for w in range(4):
            c = contact[:, w]
            for t in range(warm + 2, T):
                if c[t] and not contact[t - 2, w] and not contact[t - 1, w]:
                    seg = fz[t:t + QA.TD_IMPULSE_STEPS, w]
                    imp += float(np.sum(np.maximum(seg - QA.STATIC_N, 0.0)) * QA.POLICY_DT)
        rows.append(dict(
            mean_vx=float(vx[half].mean()), mean_vy=float(vy[half].mean()), mean_wz=mean_wz,
            air_frac=float(1.0 - contact[warm:].mean()),
            lift_p95_mm=float(np.percentile(lift[warm:], 95) * 1e3),
            tilt_p95=float(np.percentile(run["tilt"][warm:], 95)),
            fall=bool(run["fall"]), impulse=imp, duration=duration,
        ))
    out = dict(cmd=list(cmd))
    for k in ("mean_vx", "mean_vy", "mean_wz", "air_frac", "lift_p95_mm", "tilt_p95", "impulse"):
        out[k] = float(np.mean([r[k] for r in rows]))
    out["fall"] = bool(any(r["fall"] for r in rows))
    out["impulse_rate"] = out["impulse"] / duration
    return out


def sweep(onnx, tag, out):
    tmp = str(out / "_scenes")
    (out / "_scenes").mkdir(parents=True, exist_ok=True)
    data = {"tag": tag, "vx": [], "wz": [], "vy": [], "grid": []}

    for v in VX:
        r = point(onnx, (v, 0.0, 0.0), tmpdir=tmp)
        data["vx"].append(r)
        print(f"  vx={v:+.2f}  got {r['mean_vx']:+.2f}  air={r['air_frac']:.1%} "
              f"lift95={r['lift_p95_mm']:.1f}mm imp/s={r['impulse_rate']:.2f}", flush=True)
    for w in WZ:
        r = point(onnx, (0.0, 0.0, w), tmpdir=tmp)
        data["wz"].append(r)
        print(f"  wz={w:+.2f}  got {r['mean_wz']:+.2f}  air={r['air_frac']:.1%} "
              f"lift95={r['lift_p95_mm']:.1f}mm imp/s={r['impulse_rate']:.2f}", flush=True)
    for v in VY:
        r = point(onnx, (0.0, v, 0.0), tmpdir=tmp)
        data["vy"].append(r)
        print(f"  vy={v:+.2f}  got {r['mean_vy']:+.2f}  air={r['air_frac']:.1%} "
              f"lift95={r['lift_p95_mm']:.1f}mm imp/s={r['impulse_rate']:.2f}", flush=True)
    for w in GRID_WZ:
        for v in GRID_VY:
            r = point(onnx, (GRID_VX, v, w), tmpdir=tmp)
            r["wz_cmd"], r["vy_cmd"] = w, v
            data["grid"].append(r)
            print(f"  grid vx={GRID_VX} vy={v:+.2f} wz={w:+.2f}  got "
                  f"({r['mean_vx']:+.2f},{r['mean_vy']:+.2f},{r['mean_wz']:+.2f}) "
                  f"air={r['air_frac']:.1%} imp/s={r['impulse_rate']:.2f}", flush=True)
    return data


def figure(axs, data, color, label):
    for ax, key, cmds in ((axs[0], "vx", VX), (axs[1], "wz", WZ), (axs[2], "vy", VY)):
        rows = data[key]
        x = [r["cmd"][{"vx": 0, "wz": 2, "vy": 1}[key]] for r in rows]
        ax.plot(x, [r["air_frac"] * 100 for r in rows], "o-", color=color, label=label)
        ax.set_xlabel({"vx": "vx command [m/s]", "wz": "wz command [rad/s]",
                       "vy": "vy command [m/s]"}[key])
        ax.grid(alpha=0.3)


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--onnx", action="append", required=True, help="tag=path")
    ap.add_argument("--out", required=True)
    args = ap.parse_args()
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)

    pols = []
    for spec in args.onnx:
        tag, path = spec.split("=", 1)
        pols.append((tag, str(Path(path).resolve())))

    all_data = {}
    for tag, onnx in pols:
        print(f"== {tag}", flush=True)
        all_data[tag] = sweep(onnx, tag, out)

    (out / "envelope_sweep.json").write_text(json.dumps(all_data, indent=2))

    colors = ["#1f77b4", "#d62728", "#2ca02c"]
    fig, axs = plt.subplots(1, 3, figsize=(15, 4.2), sharey=True)
    for i, (tag, _) in enumerate(pols):
        figure(axs, all_data[tag], colors[i % 3], tag)
    axs[0].set_ylabel("wheel-airborne fraction [%]")
    axs[0].legend()
    fig.suptitle("Wheels off the ground vs command (0 % = no impact possible)")
    fig.tight_layout()
    fig.savefig(out / "envelope.png", dpi=130)
    print(f"WROTE {out / 'envelope.png'}")

    n = len(pols)
    fig2, axs2 = plt.subplots(1, n, figsize=(4.6 * n, 4.2), squeeze=False)
    for i, (tag, _) in enumerate(pols):
        ax = axs2[0][i]
        m = np.zeros((len(GRID_VY), len(GRID_WZ)))
        for r in all_data[tag]["grid"]:
            m[GRID_VY.index(r["vy_cmd"]), GRID_WZ.index(r["wz_cmd"])] = r["air_frac"] * 100
        im = ax.imshow(m, origin="lower", cmap="magma_r", vmin=0, vmax=60, aspect="auto")
        ax.set_xticks(range(len(GRID_WZ)), [f"{v:+.1f}" for v in GRID_WZ])
        ax.set_yticks(range(len(GRID_VY)), [f"{v:+.1f}" for v in GRID_VY])
        ax.set_xlabel("wz command [rad/s]")
        if i == 0:
            ax.set_ylabel("vy command [m/s]")
        ax.set_title(f"{tag} @ vx={GRID_VX}\nwheel-airborne [%]")
        for yi in range(len(GRID_VY)):
            for xi in range(len(GRID_WZ)):
                ax.text(xi, yi, f"{m[yi, xi]:.0f}", ha="center", va="center",
                        color="white" if m[yi, xi] > 30 else "black", fontsize=9)
    fig2.colorbar(im, ax=axs2[0].tolist(), shrink=0.85)
    fig2.savefig(out / "map.png", dpi=130, bbox_inches="tight")
    print(f"WROTE {out / 'map.png'}")

    # console summary table
    for tag, _ in pols:
        d = all_data[tag]
        print(f"\n### {tag}")
        for key, name in (("vx", "vx"), ("wz", "wz"), ("vy", "vy")):
            for r in d[key]:
                print(f"  {name}={r['cmd'][{'vx':0,'wz':2,'vy':1}[key]]:+.2f} -> "
                      f"got({r['mean_vx']:+.2f},{r['mean_vy']:+.2f},{r['mean_wz']:+.2f}) "
                      f"air={r['air_frac']:.1%} lift95={r['lift_p95_mm']:.1f}mm "
                      f"imp/s={r['impulse_rate']:.2f} tilt={r['tilt_p95']:.1f} fall={r['fall']}")
    print("ENVELOPE_DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
