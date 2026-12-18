# model card: quiet_acq_b

| 项 | 值 |
|---|---|
| model_version | `as2w-quiet-acoustic-b-20261212` |
| onnx | `policy.onnx`（785078 B） |
| 输入/输出 | 57 → 16（单帧，无 history） |
| 导出源 | `model_7898.pt`（iter 7898） |
| torch↔ONNX 自检 | max\|Δ\| = 9.54e-06（256 帧，PASS） |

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
