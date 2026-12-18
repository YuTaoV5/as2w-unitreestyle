# 交接包：quiet_acq_e2（**DRY_RUN_ONLY**，未放行运动）

- 策略：`quiet_acq_e2` / model_version `as2w-quiet-acoustic-e2-20261212`
- 模型：`models/quiet_acq_e2/policy.onnx`（sha256 `9aba0f54a612eef16b2759a5abb458ea8c2c738a2688b1e90755847f731c2c85`）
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
2. 用 `models/quiet_acq_e2/deploy.yaml` 替换/新增部署配置；**vx/vy/wz_limit 已收紧到 0.8/0.45/0.8，不要放宽**。
3. 按既有流程重建 x86 包：parity tape → 编译 → CTest → audit；四项全过才把 `motion_gate` 打开。
4. 若要申请运动：先 dry-run（`package_status=DRY_RUN_ONLY` 只允许 dry-run），再按现场流程申请。

## 包内

```
MANIFEST.json                 包身份 + 每道门槛状态
SHA256SUMS.txt                除自身外全部文件的 sha256
models/quiet_acq_e2/               policy.onnx / deploy.yaml / model_card.md / onnx_export_check.json
evidence/                      MuJoCo sim2sim、包线扫描、声学评估、训练配置与日志摘录、完整报告
tools/verify_package.py       收包验收脚本（离线）
```

## 两个必须一起读的注意事项

1. **声学 dB 是模型估计**（电机/轮地冲击/连杆碰撞三通道代理），系数没有用声级计标定，
   只能横向比较；绝对声压级未验证。
2. **包线是收紧的**：vx 0.8 / vy 0.45 / wz 0.8。超过即不在验收范围内。
