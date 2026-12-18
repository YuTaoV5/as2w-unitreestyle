# AS2-W `fsall16_kd1` 归档（2026-12-10）

本目录是 **`fsall16_kd1` 这一条线**在 ThinkStation P3 上的完整归档：交付包、交付包解包树、
训练资产、验证证据。由 lead 会话在 2026-12-10 整理。

## 身份

| 项 | 值 |
|---|---|
| policy id | **`fsall16_kd1`** |
| model_version | `as2w-fs-all16-kd1-20261206` |
| 交付 tarball | `deploy_fsall16_kd1_20261206_READY.tar.gz`（28,284,803 B） |
| **tarball sha256** | **`fd1d09b3fe41e9a991ee50f451607937ac8a62ad9a29cd08567ebac7400e8936`** |
| ONNX sha256 | `0a2af185a821c1523adfeb3f7f6b82e51788afcb5f6c2a7b621a260b373ab1bb`（785,078 B） |
| 源 checkpoint | `model_6800.pt` sha256 `010ce1600a4df19724ccc25fd3f72fd168a00e8d12644860e02cda2ee31d2384` |
| 包状态 | `package_status: READY`（x86 编译 + CTest 1/1 + audit + parity 通过） |
| 契约 | 57 obs / 16 act，腿 kp55/kd2.0，轮 kp0/**kd1.0** |
| 包线 | vx ±1.6 / vy ±0.6 / wz ±1.6 |

## 目录结构

```
as2w-archive-kd1-20261210/
├── package/                 # 交付物原件（勿改）
│   ├── deploy_fsall16_kd1_20261206_READY.tar.gz
│   └── deploy_fsall16_kd1_20261206_READY.tar.gz.sha256
├── package_tree/            # 交付包解包树
│   └── deploy_fsall16_kd1_20261206_READY/
│       ├── MANIFEST.json          # 包身份 / build / ctest / audit / model sha
│       ├── SHA256SUMS.txt
│       ├── README_交接.md
│       ├── tree/                  # 部署源码树 + models/fsall16_kd1（deploy.yaml, policy.onnx,
│       │                          #   parity_tape.csv, sim2sim-traces/）
│       ├── kit/
│       └── evidence/
├── training/                # 完整训练资产（可复现）
│   └── as2w-flatstep-kd1-orig-20261209/
│       ├── model_6800.pt          # 源权重
│       ├── policy.onnx            # 导出的 ONNX
│       ├── env.yaml               # 训练环境完整配置（62 KB, Isaac Lab manager_based, Newton mjwarp）
│       ├── agent.yaml             # rsl_rl 配置（seed 123, 400 iter, hidden 512-256-128）
│       ├── run.json
│       ├── train_vy06.sh          # 训练脚本（唯一改动：lin_vel_y −0.9→−0.6）
│       ├── apply_vy06_change.py
│       ├── robogauge_flat_vy06.py # 对应评测器
│       ├── warmstart_kd1/         # warm start 资产 + 契约对比（kd1 vs HIM）
│       └── eval/                  # 评测脚本 + evidence/
├── verify/                  # 导出/对拍/仿真验证证据
└── SHA256SUMS.txt           # 本归档全部文件的 sha256
```

## 复现要点

- 训练：见 `training/as2w-flatstep-kd1-orig-20261209/train_vy06.sh`；warm start 来自
  `as2w-stepfreq-20261204/.../model_6499.pt`（不在本归档内，需另行获取）。
- 环境：`env.yaml` 是当时完整 env 配置，`agent.yaml` 是 rsl_rl 配置；两者合并即可重建训练设置。
- 包完整性：`cd package_tree/deploy_fsall16_kd1_20261206_READY && sha256sum -c SHA256SUMS.txt`。
- 归档完整性：`cd as2w-archive-kd1-20261210 && sha256sum -c SHA256SUMS.txt`。

## 重要提醒

1. **这个权重在实机上打过腿。** 2026-12-07 实机会话（`20261207-120356_v66glideland-fsall16`）用它跑，
   实测 calf–calf 最小间距 **89.1 mm**、**13.83%** 时间低于 161 mm 阈值；最差样本出现在 wz=0。
   详见 `06-分析与根因/实机打腿日志分析-20261207.md`。
2. 在"实机站姿"口径（站姿偏置 −0.315）下，本权重在仿真 59 格 SC=1 接触门中 **11/11 格触发**、2 格跌倒。
3. 因此本归档是**历史交付记录**，不是当前推荐上机权重。归档目的 = 可追溯 + 可复现，不是"可用"。
4. 与此相关的 m8400 线已被用户要求弃用，相关产物在 `/home/robot/_discard-m8400-20261210/`（可删）。
