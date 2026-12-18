# AS2-W · fsall16_kd1（平地全包线策略主交付）

本仓库 `main` 分支只保留 **AS2-W `fsall16_kd1`** 这一条主交付的完整归档：
交付包原件、交付包解包树、完整训练资产、导出与仿真验证证据。

> 静音步态线（`quiet_acq_r` / `quiet_acq_b` / `quiet_acq_e2` / `floor_v1`）在
> [`quiet-gait`](../../tree/quiet-gait) 分支，不在本分支。

## 身份

| 项 | 值 |
|---|---|
| policy id | **`fsall16_kd1`** |
| model_version | `as2w-fs-all16-kd1-20261206` |
| 交付 tarball | `delivery/fsall16_kd1_20261206/package/deploy_fsall16_kd1_20261206_READY.tar.gz` |
| tarball sha256 | `fd1d09b3fe41e9a991ee50f451607937ac8a62ad9a29cd08567ebac7400e8936` |
| ONNX sha256 | `0a2af185a821c1523adfeb3f7f6b82e51788afcb5f6c2a7b621a260b373ab1bb`（785,078 B） |
| 源 checkpoint | `model_6800.pt` sha256 `010ce1600a4df19724ccc25fd3f72fd168a00e8d12644860e02cda2ee31d2384` |
| 包状态 | `READY`：x86 编译 + CTest 1/1 + 启动审计 + C++ parity tape 通过 |
| 契约 | 57 obs / 16 act，by-type 关节序，官方内八站姿，腿 kp55/kd2.0，轮 kp0/**kd1.0** |
| 包线 | vx ±1.6 / vy ±0.6 / wz ±1.6 |
| 动作 | 16 维：12 腿位置 + 4 轮速度 |

## 目录

```
delivery/fsall16_kd1_20261206/
├── package/                 交付 tarball + .sha256（原件，勿改）
├── package_tree/            交付包完整解包树
│   └── deploy_fsall16_kd1_20261206_READY/
│       ├── MANIFEST.json        包身份 / build / ctest / audit / model sha
│       ├── README_交接.md
│       ├── SHA256SUMS.txt
│       ├── tree/                部署源码树 + models/fsall16_kd1 + config + tools
│       ├── kit/                 启动工程
│       └── evidence/            build / ctest / audit / parity / sim2sim 日志
├── training/                完整训练资产（model_6800.pt、policy.onnx、env.yaml、
│                            agent.yaml、run.json、train_vy06.sh、warmstart_kd1、eval）
├── verify/                  deploy.yaml / parity.json / onnx_export_check.json / sim2sim.json
├── README_ARCHIVE.md        归档说明与风险提示
└── SHA256SUMS.txt           本归档全部文件的 sha256
```

## 校验

```bash
cd delivery/fsall16_kd1_20261206
sha256sum -c SHA256SUMS.txt

cd package_tree/deploy_fsall16_kd1_20261206_READY
sha256sum -c SHA256SUMS.txt
```

## 部署与复现

- **部署合同**：`delivery/fsall16_kd1_20261206/package_tree/deploy_fsall16_kd1_20261206_READY/tree/models/fsall16_kd1/deploy.yaml`
- **交付方启动工程**：同目录 `kit/`（`deploy.txt` 第 1 行 = `fsall16_kd1`）
- **离线验收**：`sha256sum` 校验 → 解包树 `--offline-audit` 启动审计 → `ctest` →
  `evidence/` 里的 build/ctest/audit/parity/sim2sim 日志
- **训练资产**：`training/as2w-flatstep-kd1-orig-20261209/`（`train_vy06.sh`、`env.yaml`、
  `agent.yaml`、`run.json`、`model_6800.pt`、`policy.onnx`、`warmstart_kd1/`、`eval/`）
- 训练环境为 Isaac Lab / rsl_rl；warm start 权重不随该归档提供，需另行获取。

## ⚠️ 历史风险提示（必读）

1. **该权重在实机上打过腿。** 2026-12-07 实机会话 `20261207-120356_v66glideland-fsall16`
   使用该权重：calf–calf 最小间距 **89.1 mm**、**13.83%** 时间低于 161 mm 阈值，
   最差样本出现在 `wz=0`（并非转向工况）。
2. 以“实机站姿”口径（站姿偏置 −0.315 rad）重测，该权重在仿真 59 格 SC=1 接触门中
   **11/11 格触发**、2 格跌倒。
3. 因此本归档是**历史交付记录**（可追溯、可复现），**不是当前推荐上机权重**；
   不能把归档/仿真通过当作实机验收通过。
4. 完整风险说明见 [`delivery/fsall16_kd1_20261206/README_ARCHIVE.md`](delivery/fsall16_kd1_20261206/README_ARCHIVE.md)。

## 分支

| 分支 | 内容 |
|---|---|
| `main` | 仅 `fsall16_kd1` 主交付 |
| `quiet-gait` | 静音步态线（训练/评测代码、交付包、ONNX/视频/报告、CPRO 部署树与一键启动器） |
