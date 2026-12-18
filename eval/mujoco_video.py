#!/usr/bin/env python3
"""Record MuJoCo videos of the AS2-W flat policies (capability reels + comparisons).

Runs the same strict MuJoCo stack as ``quiet_audit.py`` (legs kp55/kd2, wheels
kp0/kd1, servo, 50 Hz policy / 200 Hz physics) but with the offscreen renderer, so
what you see is the closed loop that produced every number in the report.

Two modes:

  reel      one policy, a sequence of capability segments (stand/fwd/turn/lateral),
            one continuous take, caption changes per segment
  compare   2-3 policies side by side on the same command, same seeds, lockstep
            simulation, so differences are attributable

A visual 0.5 m grid is injected into the scene (collision-free geoms) so motion and
rotation are readable; the overlay shows the live command and the quantities the
quietness claim is based on (lift height, contact count, lateral speed).

usage:
  python mujoco_video.py reel    --onnx tag=path [--onnx ...] --out dir
  python mujoco_video.py compare --onnx tag=path --onnx tag=path --cmd 0,0,0.5 --out dir
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

EVAL7 = "/home/robot/as2w-flatstep-kd1-orig-20261209/eval/evalmj57"
sys.path.insert(0, EVAL7)

import cv2  # noqa: E402
import imageio.v2 as imageio  # noqa: E402
import mujoco as mj  # noqa: E402

import multicap_eval_mj as M  # noqa: E402
from mj_strict import ACTION_ORDER, StrictMujoco, WHEELS  # noqa: E402

POLICY_DT = 0.02
DECIM = 4
EMA_TAU = 3.0
LEGS = ["FL", "FR", "RL", "RR"]
THIGH = CALF = 0.212
Y_HIP = 0.1054
FPS = 25
RECORD_EVERY = 2  # one frame per 2 policy steps = 25 fps


# --------------------------------------------------------------------- scene
def build_scene(mu: float, path: str) -> str:
    """Flat scene + a collision-free 0.5 m visual grid."""
    M.build_flat(mu, path)
    tree = ET.parse(path)
    root = tree.getroot()
    world = root.find("worldbody")
    assert world is not None
    g = dict(type="box", contype="0", conaffinity="0", rgba="0.52 0.55 0.60 1")
    for i in range(-4, 17):
        ET.SubElement(world, "geom", size="0.004 3.2 0.0015", pos=f"{i * 0.5} 0 0.0015", **g)
    for j in range(-7, 8):
        ET.SubElement(world, "geom", size="3.2 0.004 0.0015", pos=f"0 {j * 0.5} 0.0015", **g)
    tree.write(path, encoding="unicode")
    return path


def annotate(img: np.ndarray, lines, accent=(255, 235, 120)) -> np.ndarray:
    """Top banner with text (image is RGB)."""
    out = img.copy()
    h = 20 * len(lines) + 8
    out[:h] = (out[:h].astype(np.float32) * 0.30).astype(np.uint8)
    for i, text in enumerate(lines):
        cv2.putText(out, text, (7, 16 + 20 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.46,
                    accent if i == 0 else (235, 235, 235), 1, cv2.LINE_AA)
    return out


# --------------------------------------------------------------------- runner
def wheel_z_body(q16: np.ndarray) -> np.ndarray:
    q = {n: q16[i] for i, n in enumerate(ACTION_ORDER)}
    out = []
    for leg in LEGS:
        hip, thigh, calf = q[f"{leg}_hip"], q[f"{leg}_thigh"], q[f"{leg}_calf"]
        s1, c1 = math.sin(calf), math.cos(calf)
        x_c = -CALF * s1
        z_c = -CALF - CALF * c1
        z_h = -x_c * math.sin(thigh) + z_c * math.cos(thigh)
        y_h = Y_HIP if leg in ("FL", "RL") else -Y_HIP
        out.append(y_h * math.sin(hip) + z_h * math.cos(hip))
    return np.array(out)


class Panel:
    """One policy + scene + renderer, driven in lockstep with the others."""

    def __init__(self, tag, onnx, mu, width, height, scene_path, seed=0):
        self.tag = tag
        self.sim = StrictMujoco(scene_path, onnx, order=ACTION_ORDER, servo=True)
        self.sim._place_default()
        rng = np.random.default_rng(seed)
        self.sim.data.qvel[:] = 0.0
        self.sim.data.qvel[6:] = rng.uniform(-0.15, 0.15, self.sim.model.nv - 6)
        mj.mj_forward(self.sim.model, self.sim.data)
        self.sim.reset_history()
        self.sim.last_action[:] = 0.0
        self.renderer = mj.Renderer(self.sim.model, height=height, width=width)
        self.cam = mj.MjvCamera()
        self.cam.type = mj.mjtCamera.mjCAMERA_FREE
        self.cam.distance = 2.15
        self.cam.azimuth = 128
        self.cam.elevation = -20
        self.z_ema = wheel_z_body(self.sim.get_q())
        self.wheel_bid = [mj.mj_name2id(self.sim.model, mj.mjtObj.mjOBJ_BODY, w) for w in WHEELS]

    def step(self, cmd):
        obs = self.sim.build_obs(cmd)
        a, _, _ = self.sim.act(obs, cmd)
        self.sim.apply(a)
        self.sim.step(DECIM)
        z = wheel_z_body(self.sim.get_q())
        self.z_ema += (z - self.z_ema) * min(1.0, POLICY_DT / EMA_TAU)
        return z - self.z_ema

    def live(self, cmd, lift):
        s = self.sim
        fz = np.zeros(4)
        for i in range(s.data.ncon):
            con = s.data.contact[i]
            n1 = mj.mj_id2name(s.model, mj.mjtObj.mjOBJ_GEOM, con.geom1) or ""
            n2 = mj.mj_id2name(s.model, mj.mjtObj.mjOBJ_GEOM, con.geom2) or ""
            nm = n2 if n1 == "floor" else (n1 if n2 == "floor" else "")
            for k, leg in enumerate(LEGS):
                if nm.startswith(f"{leg}_foot"):
                    res = np.zeros(6)
                    mj.mj_contactForce(s.model, s.data, i, res)
                    fz[k] += abs(res[0])
        down = int((fz > 1.0).sum())
        v = s.data.qvel
        yaw = M.yaw_of(s.data.qpos)
        return dict(vx=math.cos(yaw) * v[0] + math.sin(yaw) * v[1],
                    vy=-math.sin(yaw) * v[0] + math.cos(yaw) * v[1],
                    wz=v[5] if s.model.nv > 5 else 0.0,
                    lift_mm=float(np.max(lift)) * 1e3, down=down, fz=fz)

    def frame(self, cmd, lift, title, sub):
        x, y = self.sim.data.qpos[0], self.sim.data.qpos[1]
        self.cam.lookat[:] = [x, y, 0.26]
        self.renderer.update_scene(self.sim.data, camera=self.cam)
        img = self.renderer.render()
        d = self.live(cmd, lift)
        return annotate(img, [
            title,
            f"cmd vx={cmd[0]:+.2f}  vy={cmd[1]:+.2f}  wz={cmd[2]:+.2f}",
            f"out vx={d['vx']:+.2f}  vy={d['vy']:+.2f}  wz={d['wz']:+.2f}",
            f"wheels down {d['down']}/4   max lift {d['lift_mm']:4.1f} mm   {sub}",
        ])


def writer(path: Path):
    path.parent.mkdir(parents=True, exist_ok=True)
    return imageio.get_writer(str(path), fps=FPS, codec="libx264", quality=8,
                              macro_block_size=1, ffmpeg_log_level="error")


def heading_hold(cmd, yaw):
    c = list(cmd)
    if c[2] == 0.0:
        c[2] = float(np.clip(-1.0 * yaw, -0.6, 0.6))
    return tuple(c)


# ---------------------------------------------------------------------- modes
def run_reel(policies, segments, out: Path, width, height, mu=0.55):
    """One video per policy: continuous take through the capability segments."""
    scene = build_scene(mu, f"/tmp/reel_{os.getpid()}.xml")
    for tag, onnx in policies:
        p = Panel(tag, onnx, mu, width, height, scene)
        w = writer(out / f"reel_{tag}.mp4")
        for label, cmd, secs in segments:
            n = int(round(secs / POLICY_DT))
            for k in range(n):
                yaw = M.yaw_of(p.sim.data.qpos)
                c = heading_hold(cmd, yaw)
                lift = p.step(c)
                if k % RECORD_EVERY == 0:
                    w.append_data(p.frame(c, lift, f"{tag}  |  {label}", f"t={k*POLICY_DT:4.1f}s"))
        w.close()
        p.renderer.close()
        print(f"WROTE {out / f'reel_{tag}.mp4'}", flush=True)


def run_compare(policies, cmd, out: Path, seconds, width, height, title, mu=0.55):
    """Side-by-side: same command, same seed, lockstep."""
    scene = build_scene(mu, f"/tmp/cmp_{os.getpid()}.xml")
    panels = [Panel(tag, onnx, mu, width, height, scene) for tag, onnx in policies]
    w = writer(out / f"{title}.mp4")
    n = int(round(seconds / POLICY_DT))
    for k in range(n):
        frames = []
        for p in panels:
            yaw = M.yaw_of(p.sim.data.qpos)
            c = heading_hold(cmd, yaw)
            lift = p.step(c)
            if k % RECORD_EVERY == 0:
                frames.append(p.frame(c, lift, p.tag, f"t={k*POLICY_DT:4.1f}s"))
        if frames:
            w.append_data(np.hstack(frames))
    w.close()
    for p in panels:
        p.renderer.close()
    print(f"WROTE {out / f'{title}.mp4'}", flush=True)


SEG_FAST = [
    ("stand", (0.0, 0.0, 0.0), 2.0),
    ("forward 0.5 m/s", (0.5, 0.0, 0.0), 3.0),
    ("turn 0.5 rad/s", (0.0, 0.0, 0.5), 3.0),
    ("lateral 0.4 m/s", (0.0, 0.4, 0.0), 3.0),
]
SEG_SLOW = [
    ("stand", (0.0, 0.0, 0.0), 2.0),
    ("slow forward 0.15 m/s", (0.15, 0.0, 0.0), 3.0),
    ("slow turn 0.12 rad/s", (0.0, 0.0, 0.12), 3.0),
    ("slow lateral 0.06 m/s", (0.0, 0.06, 0.0), 3.0),
]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("reel", "compare"))
    ap.add_argument("--onnx", action="append", required=True, help="tag=path")
    ap.add_argument("--out", required=True)
    ap.add_argument("--cmd", default="0,0,0.5")
    ap.add_argument("--seconds", type=float, default=6.0)
    ap.add_argument("--title", default="compare")
    ap.add_argument("--segments", default="fast", choices=("fast", "slow"))
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=360)
    ap.add_argument("--mu", type=float, default=0.55)
    args = ap.parse_args()

    policies = []
    for spec in args.onnx:
        tag, path = spec.split("=", 1)
        policies.append((tag, str(Path(path).resolve())))
    out = Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    os.chdir(EVAL7)  # assets are cwd-relative

    if args.mode == "reel":
        segs = SEG_FAST if args.segments == "fast" else SEG_SLOW
        run_reel(policies, segs, out, args.width, args.height, args.mu)
    else:
        cmd = tuple(float(x) for x in args.cmd.split(","))
        run_compare(policies, cmd, out, args.seconds, args.width, args.height, args.title, args.mu)
    print("VIDEO_DONE")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
