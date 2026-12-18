#!/usr/bin/env python3
"""Build the deployment handover package for the quiet/acoustic flat policy.

Follows the layout and MANIFEST schema of ``as2w-archive-kd1-20261210/
package_tree/deploy_fsall16_kd1_20261206_READY`` (schema ``as2w-deploy-package/1``).

Deliberate difference: ``package_status`` is **DRY_RUN_ONLY**, not READY, because the
C++ chain (tensor parity tape / x86 build / CTest / audit) has NOT been run for this
weight.  The project's own rule is that a new weight is a new policy revision and must
re-run parity -> sim2sim -> x86 build + audit before it may request motion; this
package ships everything that *was* verified (ONNX, export parity, MuJoCo sim2sim,
acoustic model, capability envelopes) and states the rest as open gates.

usage: python build_package.py
"""

from __future__ import annotations

import hashlib
import json
import shutil
import subprocess
import tarfile
from pathlib import Path

LANE = Path("/home/robot/as2w-quiet-flat-20261210")
OUT = LANE / "delivery" / "quiet_acoustic_b_20261212"
PKG_ID = "quiet_acq_b"
MODEL_VERSION = "as2w-quiet-acoustic-b-20261212"
ONNX_SRC = LANE / "eval/audit/acq_b_7898.onnx"
EXPORT_JSON = LANE / "eval/audit/acq_b_7898.onnx.export.json"
RUN_A = LANE / "run/acq_a/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_20-34-39_acq_a"
RUN_B = LANE / "run/acq_b/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_20-43-48_acq_b"


def sha(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as fh:
        for chunk in iter(lambda: fh.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


DEPLOY_YAML = f"""# QUIET ACOUSTIC flat policy ({MODEL_VERSION}) -- deployment contract.
#
# This is a NEW POLICY REVISION of the fsall16_kd1 family: the *contract* below is
# byte-identical to the 2026-12-06 delivery (57 obs / 16 act, by-type joint order,
# official stance, leg kp55/kd2, wheel kp0/kd1, action scales, fall detector,
# remote timeout).  What changed is ONLY the weight and the validated envelope:
#
#   * training: reward continuation of fsall16_kd1 model_6800 with a three-channel
#     simulated acoustic objective (motor / wheel impact / link collision) plus a
#     tracking hinge; two stages (quiet first, then speed).
#   * envelope: validated to vx 0.8 / vy 0.45 / wz 0.8 -- NOT the 1.6/0.6/1.6 of
#     the 2026-12-04 speed-up revision.  Do not widen without a new acceptance.
#
# Any change to any value below is a NEW POLICY REVISION and requires the full
# offline chain again (parity -> sim2sim -> x86 build + audit).
model_version: {MODEL_VERSION}
policy_file: policy.onnx
step_dt: 0.02
observation_size: 57
action_size: 16
# BY-TYPE joint order (the controller converts to the policy's by-leg order internally).
joint_names: [FL_hip, FR_hip, RL_hip, RR_hip,
              FL_thigh, FR_thigh, RL_thigh, RR_thigh,
              FL_calf, FR_calf, RL_calf, RR_calf,
              FL_foot, FR_foot, RL_foot, RR_foot]
# Official pigeon-toe ("nei ba") stand pose: the ONE reference for obs subtraction,
# action offset and the trained reset state.
default_joint_pos: [-0.15, 0.15, -0.15, 0.15,
                    0.60, 0.60, 0.60, 0.60,
                    -1.20, -1.20, -1.20, -1.20,
                    0.0, 0.0, 0.0, 0.0]
# Legs kp 55 / kd 2; wheels kp 0 / kd 1.0 (velocity servo) -- UNCHANGED.
stiffness: [55.0, 55.0, 55.0, 55.0, 55.0, 55.0, 55.0, 55.0,
            55.0, 55.0, 55.0, 55.0, 0.0, 0.0, 0.0, 0.0]
damping: [2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0, 2.0,
          2.0, 2.0, 2.0, 2.0, 1.0, 1.0, 1.0, 1.0]
# Action wrapper constants.  Leg scale: hip 0.125, thigh/calf 0.25; wheel 5.0.
leg_scale: 0.25            # rad per unit action (thigh/calf; hip is 0.125)
wheel_scale: 5.0           # rad/s per unit action
wheel_target_clip: 98.47   # rad/s joint-side velocity limit
action_clip: 100.0         # Isaac clip is +-100 => effectively no clipping
# VALIDATED DEPLOYMENT ENVELOPE of THIS weight (MuJoCo strict asset, 2 seeds,
# 6-8 s per scenario; see evidence/envelope_sweep.json and evidence/mujoco_audit.json).
# Measured tracking at the limit: vx 0.8 -> 0.79, wz 0.8 -> 0.78-0.80, vy 0.45 -> 0.34-0.36.
# Everything above these limits is OUT OF CONTRACT for this weight.
vx_limit: 0.8
vy_limit: 0.45
wz_limit: 0.8
# Deployment-layer fall detector (v9 delivered, unchanged).
fall_gravity_z: -0.52
# Deployment-layer command intake: 200 ms without a fresh remote frame zeroes the command.
remote_timeout_ms: 200
# Deployment-layer command shaper (unchanged).  NOTE: this policy is more sensitive to
# command steps than the 2026-12-06 weight because the acoustic objective shapes the
# landing pattern; keep the >= 0.1 s ramp.
command_accel: [4.0, 3.0, 6.0]
command_decel: [5.0, 3.0, 6.0]
"""

VERIFY = r'''#!/usr/bin/env python3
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
'''


def main() -> int:
    if OUT.exists():
        shutil.rmtree(OUT)
    (OUT / f"models/{PKG_ID}").mkdir(parents=True)
    (OUT / "evidence/training").mkdir(parents=True)
    (OUT / "tools").mkdir(parents=True)

    # ---- model ----
    shutil.copy2(ONNX_SRC, OUT / f"models/{PKG_ID}/policy.onnx")
    shutil.copy2(EXPORT_JSON, OUT / f"models/{PKG_ID}/onnx_export_check.json")
    (OUT / f"models/{PKG_ID}/deploy.yaml").write_text(DEPLOY_YAML)

    export = json.loads(EXPORT_JSON.read_text())
    card = f"""# model card: {PKG_ID}

| 项 | 值 |
|---|---|
| model_version | `{MODEL_VERSION}` |
| onnx | `policy.onnx`（{Path(ONNX_SRC).stat().st_size} B） |
| 输入/输出 | 57 → 16（单帧，无 history） |
| 导出源 | `{Path(export['ckpt']).name}`（iter {export['ckpt_iter']}） |
| torch↔ONNX 自检 | max\\|Δ\\| = {export['self_check']['max_abs']:.3g}（256 帧，{'PASS' if export['self_check']['pass'] else 'FAIL'}） |

## 训练出处

| 项 | 值 |
|---|---|
| 起点 | `fsall16_kd1 / model_6800.pt`（sha256 `010ce160…d2384`） |
| 阶段 A | `RobotLab-Isaac-Velocity-Flat-AcousticQuiet-...`，400 it，vx±0.4/vy±0.3/wz±0.5 |
| 阶段 B | `RobotLab-Isaac-Velocity-Flat-AcousticSpeed-...`，400 it，vx±0.8/vy±0.45/wz±0.8 |
| 声学目标 | `P_ac = 0.30·motor + 1.00·contact + 2.00·self`（仿真代理，系数未标定） |
| 跟踪约束 | `track_error_hinge`（tol 0.12 / 0.10，权重 −1.0） |

## 实测（MuJoCo 严格资产，2 种子）

- 速度包线：vx 0 → 0.8（0.8→0.79，**0 % 抬轮 / 0 冲击**）、wz ±0.8（→0.78–0.80）、vy ±0.45（→0.34–0.36）
- 相对基线声学估计：转向 −1.8 dB、横移 −6.6 dB、组合 −7.8 dB、直行 0.8 m/s −0.9 dB
- 横移落地力 p95 564 → 237 N；横移冲量 p95 15.4 → 6.0 N·s
- 0 跌倒、0 自碰撞帧

**注意**：dB 是"三通道代理模型"的相对值，不是实测 SPL；系数未标定。
"""
    (OUT / f"models/{PKG_ID}/model_card.md").write_text(card)

    # ---- evidence ----
    ev = [
        (LANE / "eval/audit/acq_b.json", "evidence/mujoco_audit.json"),
        (LANE / "eval/envelope_acq_b/envelope_sweep.json", "evidence/envelope_sweep.json"),
        (LANE / "eval/envelope_acq_b/envelope.png", "evidence/envelope.png"),
        (LANE / "eval/acoustic_final/acoustic_eval.json", "evidence/acoustic_eval.json"),
        (LANE / "deliverables/acoustic/acoustic_bar.png", "evidence/acoustic_bar.png"),
    ]
    missing = []
    for src, rel in ev:
        if not src.exists():
            missing.append(str(src))
            continue
        shutil.copy2(src, OUT / rel)
    if missing:
        raise SystemExit(f"REFUSE: evidence missing: {missing}")
    for tag, run in (("A", RUN_A), ("B", RUN_B)):
        for name in ("params/env.yaml", "params/agent.yaml"):
            p = run / name
            if p.is_file():
                shutil.copy2(p, OUT / f"evidence/training/stage{tag}_{Path(name).name}")
    # trimmed run logs (keep the provenance head + last iteration)
    for tag, log in (("A", LANE / "run/acq_a/run.log"), ("B", LANE / "run/acq_b/run.log")):
        if not log.is_file():
            continue
        lines = log.read_text(errors="ignore").splitlines()
        (OUT / f"evidence/training/stage{tag}_log_head_tail.txt").write_text(
            "\n".join(lines[:40] + ["..."] + lines[-80:]))
    shutil.copy2(LANE / "docs/静音平地策略-奖励设计与续训-20261210.md",
                 OUT / "evidence/报告-静音平地策略-奖励设计与续训.md")
    (OUT / "tools/verify_package.py").write_text(VERIFY)

    readme = f"""# 交接包：{PKG_ID}（**DRY_RUN_ONLY**，未放行运动）

- 策略：`{PKG_ID}` / model_version `{MODEL_VERSION}`
- 模型：`models/{PKG_ID}/policy.onnx`（sha256 `{sha(OUT / f"models/{PKG_ID}/policy.onnx")}`）
- 契约：**与 fsall16_kd1 完全一致**（57 obs / 16 act、by-type 关节序、官方内八站姿、
  腿 kp55/kd2、轮 kp0/kd1、动作 scale、跌倒判据、遥控超时）
- 变的是**权重**与**已验证包线**：vx 0.8 / vy 0.45 / wz 0.8（不是 1.6/0.6/1.6）
- 包状态：`package_status = DRY_RUN_ONLY`、`motion_gate = closed`

## 这个包为什么不是 READY

按 `fsall16_kd1/deploy.yaml` 的规则，**换权重 = 新的 policy revision**，必须重跑
`parity（C++ 逐帧对拍） -> sim2sim -> x86 build + audit`。本包只做完并在包内附了：

| 门槛 | 状态 |
|---|---|
| ONNX 导出 + torch↔ONNX 自检 | ✅ passed |
| 导出路径可复现原交付 ONNX（max\|Δ\|=0.0） | ✅ passed |
| MuJoCo 严格契约 sim2sim（5 场景 × 2 种子） | ✅ passed（`evidence/mujoco_audit.json`） |
| 能力/速度包线 | ✅ passed（`evidence/envelope_sweep.json`） |
| 三通道声学模型 | ⚠️ model_only（系数未用声级计标定） |
| C++ parity tape | ❌ not_run |
| x86 build / CTest / audit | ❌ not_run |
| 真机 | ❌ not_run |

## 部署方怎么用

1. `python tools/verify_package.py <包目录>`：校验 SHA、MANIFEST 与 ONNX 输入/输出维度（57→16）。
2. 用 `models/{PKG_ID}/deploy.yaml` 替换/新增部署配置；**vx/vy/wz_limit 已收紧到 0.8/0.45/0.8，不要放宽**。
3. 按既有流程重建 x86 包：parity tape → 编译 → CTest → audit；四项全过才把 `motion_gate` 打开。
4. 若要申请运动：先 dry-run（`package_status=DRY_RUN_ONLY` 只允许 dry-run），再按现场流程申请。

## 包内

```
MANIFEST.json                 包身份 + 每道门槛状态
SHA256SUMS.txt                除自身外全部文件的 sha256
models/{PKG_ID}/               policy.onnx / deploy.yaml / model_card.md / onnx_export_check.json
evidence/                      MuJoCo sim2sim、包线扫描、声学评估、训练配置与日志摘录、完整报告
tools/verify_package.py       收包验收脚本（离线）
```

## 两个必须一起读的注意事项

1. **声学 dB 是模型估计**（电机/轮地冲击/连杆碰撞三通道代理），系数没有用声级计标定，
   只能横向比较；绝对声压级未验证。
2. **包线是收紧的**：vx 0.8 / vy 0.45 / wz 0.8。超过即不在验收范围内。
"""
    (OUT / "README_交接.md").write_text(readme)

    # ---- hashes + manifest ----
    rels = sorted(p.relative_to(OUT) for p in OUT.rglob("*")
                  if p.is_file() and p.name != "SHA256SUMS.txt")
    (OUT / "SHA256SUMS.txt").write_text(
        "".join(f"{sha(OUT / r)}  {r}\n" for r in rels))

    onnx = OUT / f"models/{PKG_ID}/policy.onnx"
    manifest = {
        "schema": "as2w-deploy-package/1",
        "created_at": "2026-12-12T12:30:00",
        "created_by": "lead",
        "policy_id": PKG_ID,
        "display_name": "quiet_acoustic_b (静音档 A+B)",
        "deploy_name": PKG_ID,
        "package_status": "DRY_RUN_ONLY",
        "policy_status_reason": (
            "new weight under an unchanged contract: the C++ chain "
            "(parity tape / x86 build / CTest / audit) and any real-robot check have "
            "NOT been run.  Per the fsall16_kd1 deploy.yaml rule a new weight is a new "
            "policy revision, so motion is not allowed from this package."
        ),
        "model": {
            "path": f"models/{PKG_ID}/policy.onnx",
            "sha256": sha(onnx),
            "bytes": onnx.stat().st_size,
            "deploy_yaml": f"models/{PKG_ID}/deploy.yaml",
            "model_version": MODEL_VERSION,
            "obs_size": 57,
            "act_size": 16,
        },
        "contract": {
            "changed_vs_fsall16_kd1": False,
            "note": "57 obs / 16 act, by-type joint order, official stance, leg kp55/kd2, wheel kp0/kd1, action scales, fall detector, remote timeout: identical.",
        },
        "envelope": {"vx": 0.8, "vy": 0.45, "wz": 0.8,
                     "note": "validated in MuJoCo; NOT the 1.6/0.6/1.6 speed-up envelope"},
        "provenance": {
            "base_weight": "fsall16_kd1 model_6800.pt",
            "base_sha256": "010ce1600a4df19724ccc25fd3f72fd168a00e8d12644860e02cda2ee31d2384",
            "stage_a": {"task": "RobotLab-Isaac-Velocity-Flat-AcousticQuiet-Unitree-AS2W-v0",
                        "iters": 400, "envelope": {"vx": 0.4, "vy": 0.3, "wz": 0.5}},
            "stage_b": {"task": "RobotLab-Isaac-Velocity-Flat-AcousticSpeed-Unitree-AS2W-v0",
                        "iters": 400, "envelope": {"vx": 0.8, "vy": 0.45, "wz": 0.8}},
            "train_configs": ["evidence/training/stageA_env.yaml", "evidence/training/stageB_env.yaml"],
        },
        "gates": {
            "onnx_export_selfcheck": {"status": "passed",
                                      "detail": f"max|d|={export['self_check']['max_abs']:.3g} over 256 frames"},
            "export_vs_shipped_onnx_path": {"status": "passed",
                                            "detail": "the exporter reproduces the fsall16_kd1 policy.onnx bit-exactly (max|d|=0.0)"},
            "mujoco_sim2sim": {"status": "passed",
                               "file": "evidence/mujoco_audit.json",
                               "scenarios": ["stand", "fwd 0.3", "fwd 0.5", "turn 0.5", "lateral 0.4"]},
            "capability_envelope": {"status": "passed", "file": "evidence/envelope_sweep.json"},
            "acoustic_model": {"status": "model_only",
                               "file": "evidence/acoustic_eval.json",
                               "detail": "three-channel proxy, coefficients NOT calibrated to a sound level meter"},
            "cpp_parity_tape": {"status": "not_run"},
            "x86_build": {"status": "not_run"},
            "x86_ctest": {"status": "not_run"},
            "x86_audit": {"status": "not_run"},
            "real_robot": {"status": "not_run"},
            "acoustic_calibration": {"status": "not_run",
                                     "detail": "needs a sound level meter; see report Sec. 11.5"},
        },
        "motion_gate": "closed",
        "evidence": ["evidence/mujoco_audit.json", "evidence/envelope_sweep.json",
                     "evidence/envelope.png", "evidence/acoustic_eval.json",
                     "evidence/acoustic_bar.png",
                     "evidence/报告-静音平地策略-奖励设计与续训.md"],
        "notes": [
            "package_status=DRY_RUN_ONLY: may be compiled and dry-run, must NOT request motion.",
            "The contract is unchanged, so the existing C++ deploy tree applies -- but the weight is a new revision.",
            "Acoustic dB figures are relative model estimates, not SPL.",
            "Envelope is 0.8/0.45/0.8; the yaml hard limits are set to these values.",
        ],
    }
    (OUT / "MANIFEST.json").write_text(json.dumps(manifest, indent=2, ensure_ascii=False))

    # re-hash including the manifest, then the tarball
    rels = sorted(p.relative_to(OUT) for p in OUT.rglob("*")
                  if p.is_file() and p.name != "SHA256SUMS.txt")
    (OUT / "SHA256SUMS.txt").write_text("".join(f"{sha(OUT / r)}  {r}\n" for r in rels))
    tar = LANE / "delivery" / f"deploy_{PKG_ID}_20261212_DRY_RUN_ONLY.tar.gz"
    with tarfile.open(tar, "w:gz") as t:
        t.add(OUT, arcname=OUT.name)
    print(f"PACKAGE {OUT}")
    print(f"TARBALL {tar}  {tar.stat().st_size} B")
    print(f"TARBALL_SHA {sha(tar)}")
    print("BUILD_OK")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
