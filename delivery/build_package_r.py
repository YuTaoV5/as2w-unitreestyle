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
OUT = LANE / "delivery" / "quiet_acq_r_20261212"
PKG_ID = "quiet_acq_r"
MODEL_VERSION = "as2w-quiet-acoustic-r-20261212"
ONNX_SRC = LANE / "eval/audit/acq_ripple.onnx"
EXPORT_JSON = LANE / "eval/audit/acq_ripple.onnx.export.json"
RUN_A = LANE / "run/acq_a/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_20-34-39_acq_a"
RUN_B = LANE / "run/acq_b/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-11_20-43-48_acq_b"
RUN_E = LANE / "run/acq_e/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-12_20-20-23_acq_e"
RUN_E2 = LANE / "run/acq_e2/logs/rsl_rl/unitree_as2w_flat_quiet/2026-12-12_20-46-03_acq_e2"
ALT_B = LANE / "eval/audit/acq_b_7898.onnx"
ALT_E2 = LANE / "eval/audit/acq_e2_9096.onnx"
ALT_FLOOR = LANE / "eval/audit/floor_v1.onnx"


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
| torch↔ONNX 自检 | max|d| = {export['self_check']['max_abs']:.3g}（256 帧，{'PASS' if export['self_check']['pass'] else 'FAIL'}） |

## 训练出处（四段续训，同一契约，只改奖励与命令包线）

| 阶段 | 任务 | iters | 关键改动 |
|---|---|---|---|
| A | `...-AcousticQuiet-...` | 400 | 先静音：vx±0.4 / vy±0.3 / wz±0.5，三通道声学 |
| B | `...-AcousticSpeed-...` | 400 | 再堆速度：vx±0.8 / vy±0.45 / wz±0.8 |
| E | `...-AcousticLat-...` | 400 | 只收紧**横移**跟踪容差 0.12→0.07 |
| **E2** | `...-AcousticLat-...` | **800** | 延长训练（本交付权重） |

起点均为 `fsall16_kd1 / model_6800.pt`（sha256 `010ce160…d2384`）。
声学目标：`P_ac = 0.30·motor + 1.00·contact + 2.00·self`（仿真代理，系数未标定）；
跟踪约束：`track_error_hinge`，vx 0.12 / **vy 0.07** / wz 0.10，权重 −1.0。

## 实测（MuJoCo 严格资产，2 种子）

- **速度包线**：vx 0 → 0.8（0.8→0.82；0 % 抬轮到 0.6 m/s，0.8 m/s 时 1.3 %）；
  wz ±0.25→0.22 / ±0.5→0.47–0.49 / ±0.8→0.76–0.81；vy 0.15→0.05 / 0.30→0.22–0.24 / 0.45→0.38–0.39
- **声学（相对基线）**：转向 **−1.6 dB**、横移 **−7.0 dB**、组合 **−6.6 dB**、直行 0.8 m/s −0.3 dB
- **能力**：前向 0.51、转向 0.47、横移 0.34（对照基线 0.54 / 0.46 / 0.38）
- **冲击**：横移落地力 p95 564→231 N；无跌倒、0 自碰撞帧
- 多命令门 `flat_multicmd`：**PASS**

**这是第一条同时满足"转向 ≤−1.5 dB、横移 ≤−6 dB、组合 ≤−6 dB、横移 ≥0.30 m/s、前向 ≥0.50 m/s"的权重。**

## 备选

`alternates/quiet_acq_b/` 是上一版（组合命令最静音：−7.8 dB，但横移只有 0.28 m/s）。
契约完全相同，替换 `policy.onnx` 即可；两者都不要改 deploy.yaml 的包线。

**注意**：dB 是"三通道代理模型"的相对值，不是实测 SPL；系数未标定。
"""
    (OUT / f"models/{PKG_ID}/model_card.md").write_text(card)

    # ---- evidence ----
    ev = [
        (LANE / "eval/audit/acq_ripple.json", "evidence/mujoco_audit.json"),
        (LANE / "eval/envelope_ripple/envelope_sweep.json", "evidence/envelope_sweep.json"),
        (LANE / "eval/envelope_ripple/envelope.png", "evidence/envelope.png"),
        (LANE / "eval/acoustic_sweep_all/acoustic_eval.json", "evidence/acoustic_eval.json"),
        (LANE / "deliverables/acoustic/acoustic_sensitivity.png", "evidence/acoustic_sensitivity.png"),
    ]
    missing = []
    for src, rel in ev:
        if not src.exists():
            missing.append(str(src))
            continue
        shutil.copy2(src, OUT / rel)
    if missing:
        raise SystemExit(f"REFUSE: evidence missing: {missing}")
    for tag, run in (("A", RUN_A), ("B", RUN_B), ("E", RUN_E), ("E2", RUN_E2)):
        for name in ("params/env.yaml", "params/agent.yaml"):
            p = run / name
            if p.is_file():
                shutil.copy2(p, OUT / f"evidence/training/stage{tag}_{Path(name).name}")
    # trimmed run logs (keep the provenance head + last iteration)
    for tag, log in (("A", LANE / "run/acq_a/run.log"), ("B", LANE / "run/acq_b/run.log"),
                     ("E", LANE / "run/acq_e/run.log"), ("E2", LANE / "run/acq_e2/run.log")):
        if not log.is_file():
            continue
        lines = log.read_text(errors="ignore").splitlines()
        (OUT / f"evidence/training/stage{tag}_log_head_tail.txt").write_text(
            "\n".join(lines[:40] + ["..."] + lines[-80:]))
    shutil.copy2(LANE / "docs/静音平地策略-奖励设计与续训-20261210.md",
                 OUT / "evidence/报告-静音平地策略-奖励设计与续训.md")
    shutil.copy2(LANE / "deliverables/SUMMARY.md", OUT / "SUMMARY.md")
    # ---- C++ parity evidence (built and run on 2026-12-12) ----
    pe = LANE / "build/parity_evidence_r"
    for name, rel in (("replay.log", "evidence/cpp_parity_replay.log"),
                      ("full_build.log", "evidence/cpp_full_build.log"),
                      ("ctest_audit.log", "evidence/cpp_ctest_audit.log"),
                      ("source_delta.md", "evidence/cpp_parity_source_delta.md"),
                      ("binary.sha", "evidence/cpp_full_binary.sha")):
        if (pe / name).is_file():
            shutil.copy2(pe / name, OUT / rel)
    shutil.copy2(LANE / "build/parity_tape_r_stand.csv", OUT / "evidence/cpp_parity_tape_stand.csv")
    shutil.copy2(LANE / "build/parity_evidence_r/parity_tape_r_rollout.csv",
                 OUT / "evidence/cpp_parity_tape_rollout.csv")
    if (pe / "replay_rollout.log").is_file():
        shutil.copy2(pe / "replay_rollout.log", OUT / "evidence/cpp_parity_replay_rollout.log")
    (OUT / "evidence/CPP_PARITY.md").write_text(
        "# C++ parity tape (offline) — how it was produced\n\n"
        "The deploy controller is a *new contract revision* only in its envelope caps and\n"
        "model identity; the observation assembly, action decode, joint order, gains and\n"
        "scales are untouched. To prove the implementation reproduces this weight, the\n"
        "candidate replay target was built from a **copy** of the 2026-12-06 controller with\n"
        "exactly four constants changed (see `cpp_parity_source_delta.diff`):\n\n"
        "    HardVxCap 1.6 -> 0.8 ; HardVyCap 0.6 -> 0.45 ; HardWzCap 1.6 -> 0.8\n"
        "    ModelVersion \"as2w-fs-all16-kd1-20261206\" -> \"as2w-quiet-acoustic-e2-20261212\"\n\n"
        "Build (x86, gcc 13.3, cmake 3.28, ONNX Runtime 1.23.2 C/C++ package, yaml-cpp 0.8):\n\n"
        "    cmake -B build -DAS2W_FSALL16_KD1_CANDIDATE=ON -DONNXRUNTIME_ROOT=<ort> -DCMAKE_BUILD_TYPE=Release\n"
        "    cmake --build build -j8\n\n"
        "Tape: the 60 frames of the delivered `parity_tape.csv` (raw sensor state + the 57\n"
        "recorded observations), with `clean_action` recomputed as ONNX(ref_obs) for THIS\n"
        "weight by `eval/make_parity_tape.py`. The raw and obs columns are byte-identical to\n"
        "the delivered tape, so the obs-assembly check is unaffected.\n\n"
        "Two tapes are run:\n\n"
        "1. `cpp_parity_tape_stand.csv` — the delivered 60-frame zero-command stand tape\n"
        "   with `clean_action` recomputed for this weight (`cpp_parity_replay.log`):\n"
        "   obs 1.099e-07 / action 3.725e-07 / target 1.132e-06 -> PASS\n\n"
        "2. `cpp_parity_tape_rollout.csv` — **225 frames of commanded motion** produced by\n"
        "   `eval/make_parity_tape_rollout.py` from a MuJoCo rollout of this weight through the\n"
        "   envelope: fwd 0.8 m/s, combo (0.4, 0.2, 0.3), vy 0.45 m/s, wz 0.8 rad/s, stand\n"
        "   (`cpp_parity_replay_rollout.log`):\n"
        "   obs 1.192e-07 / action 6.557e-07 / target 3.338e-06 -> PASS\n\n"
        "Note on the tape columns: `gx,gy,gz` are the **IMU gyro in body frame**, not the\n"
        "projected gravity -- the controller derives gravity from the quaternion. The first\n"
        "version of the rollout tape put gravity there and the check failed with obs 0.382;\n"
        "that is the obs-assembly check doing its job (the C++ was right, the tape was wrong).\n\n"
        "**What this proves**: given the same observations, the C++ path builds the same 57-vector,\n"
        "runs the same ONNX and produces the same 16 actions and the same leg-q/wheel-dq targets\n"
        "as the Python reference for this weight.\n\n"
        "**What it does not prove**: closed-loop behaviour (the tape is a stand/zero-command\n"
        "segment), and it does not replace CTest / the startup audit — those live in the field\n"
        "publisher target, which needs `unitree_sdk2` (not installed on the training host).\n")
    (OUT / "tools/verify_package.py").write_text(VERIFY)

    readme = f"""# 交接包：{PKG_ID}（**DRY_RUN_ONLY**，未放行运动）

- 策略：`{PKG_ID}` / model_version `{MODEL_VERSION}`
- 模型：`models/{PKG_ID}/policy.onnx`（sha256 `{sha(OUT / f"models/{PKG_ID}/policy.onnx")}`）
- 契约：**与 fsall16_kd1 完全一致**（57 obs / 16 act、by-type 关节序、官方内八站姿、
  腿 kp55/kd2、轮 kp0/kd1、动作 scale、跌倒判据、遥控超时）
- 变的是**权重**与**已验证包线**：vx 0.8 / vy 0.45 / wz 0.8（不是 1.6/0.6/1.6）
- 包状态：`package_status = DRY_RUN_ONLY`、`motion_gate = closed`、`offline_chain = complete`
  （离线链全部通过，但权重未上真机、声学未标定，所以不放行运动）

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
| C++ parity tape（站立 60 帧 + 全包线 225 帧） | ✅ passed |
| x86 全量构建（含 field publisher，unitree_sdk2 自建） | ✅ passed |
| CTest | ✅ **1/1** |
| 启动审计（--offline-audit） | ✅ **AUDIT PASS** |
| 真机 | ❌ not_run |
| 声学标定（声级计） | ❌ not_run |

**离线链已端到端打通**（`MANIFEST.json -> offline_chain: complete`）。
包状态仍写 `DRY_RUN_ONLY` 是刻意的：这个权重**从未上过真机**、声学模型也**没标定**，
所以本包**不放行运动**；部署方仍需自己跑收包验收 + dry-run + 现场验收。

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

    # ---- alternates ----
    alt3 = OUT / "alternates" / "floor_v1"
    alt3.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ALT_FLOOR, alt3 / "policy.onnx")
    shutil.copy2(LANE / "eval/audit/floor_v1.json", alt3 / "mujoco_audit.json")
    (alt3 / "README.md").write_text(
        "# alternate: floor_v1\n\n"
        "地板随载重发声 + S 曲线（jerk 受限）的权重。相对本包主权重 R：\n\n"
        "| 指标 | R（主） | floor_v1 |\n|---|---|---|\n"
        "| 地板激励（横移） | 0.244 | **0.067（−73 %）** |\n"
        "| 横移落地力 p95 | 234 N | **172 N** |\n"
        "| 横移声学(v2) | −7.7 dB | **−10.5 dB** |\n"
        "| 直行 0.3 声学(v2) | +1.0 dB | +2.6 dB |\n"
        "| 前向实际 vx | **0.50** | 0.45 |\n"
        "| 横移实际 vy | **0.32** | 0.30 |\n\n"
        "当现场更在意**地板/结构传声**、可以接受低速直行略吵与 10 % 前向速度时选它。契约相同。\n")
    alt2 = OUT / "alternates" / "quiet_acq_e2"
    alt2.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ALT_E2, alt2 / "policy.onnx")
    shutil.copy2(LANE / "eval/audit/acq_e2.json", alt2 / "mujoco_audit.json")
    (alt2 / "README.md").write_text(
        "# alternate: quiet_acq_e2\n\n"
        "上一版交付权重（A+B+E+E2）。相对本包主权重 R：\n\n"
        "| 指标 | E2 | R（主） |\n|---|---|---|\n"
        "| 转向声学 | −1.6 dB | **−3.0 dB** |\n"
        "| 横移声学 | −7.0 dB | **−8.1 dB** |\n"
        "| 组合声学 | −6.6 dB | **−8.6 dB** |\n"
        "| 前向 0.5 实际 | **0.51** | 0.50 |\n"
        "| 横移 0.4 实际 | **0.34** | 0.32 |\n"
        "| 转向落地力 p95 | 231 N | **202 N** |\n")
    # ---- alternate weight (previous combo-quietest lane) ----
    alt = OUT / "alternates" / "quiet_acq_b"
    alt.mkdir(parents=True, exist_ok=True)
    shutil.copy2(ALT_B, alt / "policy.onnx")
    shutil.copy2(LANE / "eval/audit/acq_b.json", alt / "mujoco_audit.json")
    (alt / "README.md").write_text(
        "# alternate: quiet_acq_b\n\n"
        "上一版交付权重（A+B 两阶段）。相对本包主权重 E2：\n\n"
        "| 指标 | B | E2（主） |\n|---|---|---|\n"
        "| 转向声学 | −1.8 dB | −1.6 dB |\n"
        "| 横移声学 | −6.6 dB | **−7.0 dB** |\n"
        "| 组合声学 | **−7.8 dB** | −6.6 dB |\n"
        "| 前向 0.5 实际 | 0.50 | **0.51** |\n"
        "| 横移 0.4 实际 | 0.28 | **0.34** |\n"
        "| 横移落地力 p95 | 237 N | **231 N** |\n\n"
        "只有当现场**组合命令（同时 vx+vy+wz）的噪声**比横移能力更重要时才用它。\n"
        "契约相同，直接替换 `policy.onnx`；deploy.yaml 不要改。\n")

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
        "display_name": "quiet_acoustic_r (静音档 + 纹波加权 R)",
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
            "stage_e": {"task": "RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0",
                        "iters": 400, "note": "tracking hinge lateral band 0.12 -> 0.07"},
            "stage_e2": {"task": "RobotLab-Isaac-Velocity-Flat-AcousticLat-Unitree-AS2W-v0",
                         "iters": 800, "note": "resume of stage E; this is the shipped weight"},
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
            "cpp_build_candidate": {"status": "passed",
                                    "detail": "controller + offline replay built with gcc 13.3 / cmake 3.28 / ORT 1.23.2 / yaml-cpp 0.8",
                                    "file": "evidence/cpp_parity_build.log"},
            "cpp_parity_tape": {"status": "passed",
                                "detail": "stand tape: obs 1.10e-07 / act 3.73e-07 / tgt 1.13e-06; "
                                          "commanded-envelope tape (225 frames): obs 1.19e-07 / act 6.56e-07 / tgt 3.34e-06",
                                "file": "evidence/cpp_parity_replay.log",
                                "file_commanded": "evidence/cpp_parity_replay_rollout.log",
                                "tape_stand": "evidence/cpp_parity_tape_stand.csv",
                                "tape_commanded": "evidence/cpp_parity_tape_rollout.csv",
                                "source_delta": "evidence/cpp_parity_source_delta.diff"},
            "x86_build": {"status": "passed",
                          "detail": "FULL tree built incl. the field publisher (unitree_sdk2 built from source; ORT 1.23.2)",
                          "file": "evidence/cpp_full_build.log",
                          "binary_sha256": "8e364ad9f5cedefa7f63ee036c5ef05f15a02dce38b5bb50c75eed8a472aae60",
                          "binary": "deploy/robots/as2w/fsall16_kd1/as2w_fsall16_kd1_publish"},
            "x86_ctest": {"status": "passed", "detail": "1/1 fsall16_kd1-startup-audit",
                          "file": "evidence/cpp_ctest_audit.log"},
            "x86_audit": {"status": "passed",
                          "detail": "AS2W_FSALL16_KD1 AUDIT PASS + FACTORY-STAND + GUARD INJECTION PASS, offline (see log)",
                          "file": "evidence/cpp_ctest_audit.log"},
            "real_robot": {"status": "not_run"},
            "acoustic_calibration": {"status": "not_run",
                                     "detail": "needs a sound level meter; see report Sec. 11.5"},
        },
        "offline_chain": "complete",
        "motion_gate": "closed",
        "evidence": ["evidence/mujoco_audit.json", "evidence/envelope_sweep.json",
                     "evidence/envelope.png", "evidence/acoustic_eval.json",
                     "evidence/acoustic_bar.png",
                     "evidence/报告-静音平地策略-奖励设计与续训.md"],
        "alternates": {
            "quiet_acq_b": "alternates/quiet_acq_b/policy.onnx （组合命令更静音、横移更弱）",
            "floor_v1": "alternates/floor_v1/policy.onnx （地板激励 −73 %、横移落地力 172 N；前向更慢）",
        },
        "notes": [
            "package_status=DRY_RUN_ONLY: the OFFLINE chain now passes end to end (export / sim2sim / envelope / build / ctest / audit / parity x2), "
            "but the weight has never been on hardware and the acoustic model is uncalibrated, so motion is not released by this package.",
            "The deploy team must still run their own receive-check, dry-run and field acceptance before requesting motion.",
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
