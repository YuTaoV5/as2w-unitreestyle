# AS2-W · 静音步态（quiet gait）

在 [`fsall16_kd1`](../../tree/main)（57 obs / 16 act，平地全包线策略）基础上做的**纯奖励续训**：
观测、动作映射、PD 契约、命令域、地形、终止条件全部不动，只改奖励/惩罚，目标是降低平地噪声，
尤其是抬腿落地冲击、轮地载荷转移与连杆/地板结构传声。

本分支 `quiet-gait` 保存静音步态线的**训练代码、评测代码、交付包、ONNX、报告、视频与 CPRO 部署资产**。
`main` 分支只保留 `fsall16_kd1` 主交付。

## 主交付：`quiet_acq_r`

| 项 | 值 |
|---|---|
| policy id | **`quiet_acq_r`** |
| model_version | `as2w-quiet-acoustic-r-20261212` |
| 交付包 | `delivery/deploy_quiet_acq_r_20261212_DRY_RUN_ONLY.tar.gz`（3,384,584 B） |
| tarball sha256 | `8bbd904180fdfbcba07e9b8c65ce0680d9688e678b7b25840adb7a3a9b320f0d` |
| ONNX | `models/quiet_acq_r/policy.onnx` sha256 `87feb34e9dde6fbaea4f299c21abe0bfe1160ee210b82e43d5654bb93c3ac7b4`，57→16 |
| 契约 | 与 `fsall16_kd1` 一致：57 obs / 16 act，by-type 关节序，内八站姿，腿 kp55/kd2.0，轮 kp0/**kd1.0**，动作 scale 0.125/0.25/5.0，shaper 4/3/6，跌倒 −0.52，遥控超时 200 ms |
| 包线 | **vx 0.8 / vy 0.45 / wz 0.8**（不要放宽） |
| 包状态 | `DRY_RUN_ONLY`、`motion_gate=closed`、`offline_chain=complete`（离线链全过，但未上过真机） |

同包备选（契约相同，换 ONNX 即换 policy revision，仍需重走验收）：

| 权重 | 特点 |
|---|---|
| `quiet_acq_e2` | 横移略强（0.34）、转向略吵（−1.6 dB） |
| `quiet_acq_b` | 组合最静（−7.8 dB）、横移最弱（0.28） |
| `floor_v1` | 地板/结构传声优先：地板激励降 94 %、横移落地力 172 N、横移声学 −10.5 dB；代价是前向更慢、低速直行 +2.6 dB |

交付包也保留了更早的 `deploy_quiet_acq_e2_...` / `deploy_quiet_acq_b_...` 与构建脚本。

## 结果摘要（MuJoCo 严格资产，2 种子，相对 `fsall16_kd1` 基线）

| 场景 | 基线实际 | R 实际 | R 声学 |
|---|---|---|---|
| 直行 0.3 / 0.5 / 0.8 m/s | 0.32 / 0.54 / 0.88 | 0.31 / 0.50 / 0.75 | +1.0 / — / −0.8 dB |
| 转向 0.5 rad/s | 0.46 | 0.45 | **−4.3 dB** |
| 横移 0.4 m/s | 0.38 | 0.32 | **−7.7 dB** |
| 组合 (0.4, 0.2, 0.3) | — | — | **−9.1 dB** |
| 横移落地力 p95 | 564 N | **234 N** | — |
| 跌倒 / 自碰撞 | 0 / 0 | **0 / 0** | — |

**声学口径修正（2026-12-14）**：早期 MuJoCo 评估实际跑在 MJCF 原生轮 `kv=2.0` 上，并非部署契约
`kd=1.0`；`eval/acoustic_eval.py` 已显式改执行器增益并按 kd=1.0 重算（基线同步重算）。
kd 扫描结论：不建议改契约（1.0→0.5 只再降 0.2~0.9 dB，但横移实际速度 0.31→0.27）。

**边界**：表中 dB 是三通道声学模型估计（电机 / 轮地冲击 / 连杆碰撞），系数未用声级计标定，
只可横向比较，不是 SPL；仿真通过 ≠ 实机通过。

## 目录

| 路径 | 内容 |
|---|---|
| `docs/静音平地策略-奖励设计与续训-20261210.md` | 设计、基线、对照、结果、kd 口径纠正（§24）、地板通道与 S 曲线（§25） |
| `deliverables/` | ONNX、评测 JSON、能力/包线/声学图、15 段 MuJoCo 视频与 `SUMMARY.md` |
| `delivery/` | 3 个交付 tar.gz + 解包树（`quiet_acq_r` / `quiet_acq_e2` / `quiet_acoustic_b`）+ `build_package*.py` |
| `patch/` | 训练代码：`quiet.py`（奖励项）、`acoustic.py`、各静音/声学档 env cfg、`quiet_floor_env_cfg.py`、`apply_patch.py` |
| `eval/` | 导出、`quiet_audit.py`、`acoustic_eval.py`、包线、地板、kd 契约、视频、parity tape 生成脚本；`eval/audit/` 量测证据 |
| `run/` | 各次续训的 `run.sh` 与小配置/摘要（**不含 .pt checkpoint、events、大日志**） |
| `smoke/` | 冒烟脚本与日志（不含 `smoke/logs/` 下的权重） |
| `deployment/` | CPRO 部署树、一键启动器、证据与 skill，见下 |

### deployment/

| 路径 | 内容 |
|---|---|
| `deployment/quiet_acq_r/` | 独立部署树（`deploy-tree-quiet_acq_r`）、Windows launcher、CPRO 构建/CTest/审计/parity 证据与部署记录 |
| `deployment/quiet_acq_b/` | 上一版 quiet_acq_b 的部署树、launcher、2026-12-12 证据与搬运记录 |
| `deployment/skill/as2w-cpro-policy-deploy/` | 从本线实战整理的 CPRO 部署 skill（收包验收 → 独立构建 → 审计/parity → 一键启动 → 现场流程） |
| `deployment/quiet_acq_r/README.md` | 交付包验真、包内不一致记录、CPRO 验证结果（`AS2W_QUIET_ACQ_R AUDIT PASS`，二进制哈希） |

部署事实（2026-12-14，CPRO）：`ctest -R quiet_acq_r` 1/1、离线审计 PASS、交付包两条 parity tape 在
自建 C++ 树上 PASS；**没有发过运动命令**。启动器：双击=只读预检，`-go`=运动会话（需现场当次同意与物理急停）。
launcher 目录未包含 hdc 二进制（`hdc.exe` / `libusb_shared.dll`），请从交付 kit 或本机
`04-部署/交付包/.../kit/hdc/` 复制；CPRO 上使用 Ubuntu 内 `/root/quiet_acq_r_20261214` 与
`build-quiet_acq_r`，网口 eth0/eth1 自动检测。

## 复现

```bash
python3 patch/apply_patch.py                                   # 安装 lane（幂等，写 PATCH_MANIFEST.json）
bash run/quiet_v1/run.sh                                       # 500 it / 1024 env / seed 123（从 model_6800）
python3 eval/export_actor_onnx.py <model.pt> <out.onnx>        # 导出（自带 torch↔ONNX 自检）
MUJOCO_GL=egl python3 eval/quiet_audit.py --onnx <out.onnx> --out eval/audit --tag <tag>
MUJOCO_GL=egl python3 eval/acoustic_eval.py ...                # kd=1.0 契约声学评估
MUJOCO_GL=egl python3 eval/nolift_feasibility.py               # 不抬腿机动的物理可行性（开环）
python3 eval/compare_audits.py eval/audit/baseline.json eval/audit/<tag>.json
```

训练输出（`run/*/logs/.../*.pt`、`events`、大日志与 `smoke/logs`）未入库，以避免仓库过大；
如需原始 checkpoint/训练日志，请在训练机 `p3` 的 `/home/robot/as2w-quiet-flat-20261210/` 获取。

## 纪律

- 起点权重 `fsall16_kd1 model_6800.pt`（sha256 `010ce160...`）校验失败即拒绝起跑。
- 所有结论以 MuJoCo 严格资产 + 逐项指标为准；训练 score 不作验收。
- 部署前必须核对 map 髋符号（`+1`）、包内 `deploy.yaml` 与编译期包线/增益一致，并重跑 CTest/审计/parity。
- `DRY_RUN_ONLY` 不放行运动；任何真机动作都需现场当次明确同意，急停只认原厂遥控器 X / 物理急停，
  且退出后不要自动 `SelectMode("ai")`（会让狗从趴下直接起立）。
