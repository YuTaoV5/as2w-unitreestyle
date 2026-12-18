#!/usr/bin/env python3
"""Export an rsl_rl ``MLPModel`` actor checkpoint to a 57->16 ONNX policy.

The checkpoint stores ``actor_state_dict`` with ``mlp.{0,2,4,6}`` Linear layers and
ELU activations between them (rsl_rl 5.x ``MLPModel``), plus a
``distribution.std_param`` that is not part of the deterministic action.

The exporter rebuilds exactly that chain as a plain ``nn.Module`` so no rsl_rl /
Isaac Lab import is needed, then optionally proves itself against a reference ONNX:
``--parity <policy.onnx>`` compares both networks on N random frames and fails if
``max|delta|`` is not ~0.

usage:
    python export_actor_onnx.py <model.pt> <out.onnx> [--parity <ref.onnx>] [--frames 256]
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn


class Actor(nn.Module):
    """rsl_rl MLPModel mean-action head: Linear-ELU x3, Linear."""

    def __init__(self, in_dim: int, hidden: list[int], out_dim: int):
        super().__init__()
        layers: list[nn.Module] = []
        prev = in_dim
        for h in hidden:
            layers += [nn.Linear(prev, h), nn.ELU()]
            prev = h
        layers.append(nn.Linear(prev, out_dim))
        self.net = nn.Sequential(*layers)

    def forward(self, x: torch.Tensor) -> torch.Tensor:
        return self.net(x)


def build_from_state_dict(sd: dict[str, torch.Tensor]) -> Actor:
    lin = sorted((k for k in sd if k.startswith("mlp.") and k.endswith(".weight")), key=lambda k: int(k.split(".")[1]))
    dims = [sd[k].shape[1] for k in lin] + [sd[lin[-1]].shape[0]]
    hidden = dims[1:-1]
    actor = Actor(dims[0], hidden, dims[-1])
    for k, v in sd.items():
        if k.startswith("mlp."):
            actor.net[int(k.split(".")[1])].__setattr__(
                "weight" if k.endswith(".weight") else "bias", nn.Parameter(v.clone())
            )
    actor.eval()
    return actor


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("ckpt")
    ap.add_argument("out")
    ap.add_argument("--parity", default=None, help="reference ONNX to compare against")
    ap.add_argument("--frames", type=int, default=256)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    ckpt = torch.load(args.ckpt, map_location="cpu", weights_only=False)
    sd = ckpt["actor_state_dict"]
    actor = build_from_state_dict(sd)
    obs_dim = next(v for k, v in sd.items() if k == "mlp.0.weight").shape[1]

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    dummy = torch.zeros(1, obs_dim)
    torch.onnx.export(
        actor,
        dummy,
        str(out),
        input_names=["obs"],
        output_names=["action"],
        opset_version=17,
        dynamic_axes={"obs": {0: "batch"}, "action": {0: "batch"}},
        do_constant_folding=True,
        dynamo=False,
    )

    report = {
        "ckpt": str(Path(args.ckpt).resolve()),
        "ckpt_iter": int(ckpt.get("iter", -1)),
        "onnx": str(out.resolve()),
        "onnx_bytes": out.stat().st_size,
        "obs_dim": int(obs_dim),
        "action_dim": int(actor.net[-1].out_features),
        "opset": 17,
    }

    # always: torch forward vs the exported ONNX on the same random frames
    import onnxruntime as ort

    rng = np.random.default_rng(args.seed)
    x_chk = rng.uniform(-3.0, 3.0, size=(args.frames, obs_dim)).astype(np.float32)
    s_chk = ort.InferenceSession(str(out), providers=["CPUExecutionProvider"])
    y_onnx = s_chk.run(None, {s_chk.get_inputs()[0].name: x_chk})[0]
    with torch.no_grad():
        y_torch = actor(torch.from_numpy(x_chk)).numpy()
    err_self = np.abs(y_onnx - y_torch)
    report["self_check"] = {"frames": args.frames, "max_abs": float(err_self.max()),
                            "pass": bool(err_self.max() < 1e-4)}  # float32 accumulation order

    if args.parity:
        rng = np.random.default_rng(args.seed)
        x = rng.uniform(-3.0, 3.0, size=(args.frames, obs_dim)).astype(np.float32)
        s_new = ort.InferenceSession(str(out), providers=["CPUExecutionProvider"])
        s_ref = ort.InferenceSession(str(args.parity), providers=["CPUExecutionProvider"])
        y_new = s_new.run(None, {s_new.get_inputs()[0].name: x})[0]
        y_ref = s_ref.run(None, {s_ref.get_inputs()[0].name: x})[0]
        err = np.abs(y_new - y_ref)
        report["parity"] = {
            "reference": str(Path(args.parity).resolve()),
            "frames": args.frames,
            "max_abs": float(err.max()),
            "mean_abs": float(err.mean()),
            "pass": bool(err.max() < 1e-5),
        }

    print(json.dumps(report, indent=2))
    Path(str(out) + ".export.json").write_text(json.dumps(report, indent=2))
    return 0 if report.get("parity", {}).get("pass", True) else 1


if __name__ == "__main__":
    raise SystemExit(main())
