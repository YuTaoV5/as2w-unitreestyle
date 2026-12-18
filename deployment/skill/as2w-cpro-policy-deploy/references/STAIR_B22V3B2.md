# 楼梯实机部署参考：B22v3-B2 m500（342/16，climb-only）

> 2026-12-12 实战。**只验证直线 4 级 17/15/15/13 登顶**；不是 full READY、不是实机可用结论。
> 本文件是 `as2w-cpro-policy-deploy` 的补充参考；主流程见 SKILL.md §8bis。

## 1. 包与基线

| 项 | 值 |
|---|---|
| 交付包 | `04-部署/交付包/AS2W_B22V3B2_M500_REALCOURSE_CLIMBONLY_20261212` |
| ONNX | `model/policy_b22v3b2_m500.onnx` SHA `4cbca032120f008772ec8d7c8cb1e7488755c0a23b0658b8455bbd5ee8b63762` |
| ckpt | `model_500.pt` SHA `d6440b2685a2edcbfd1c7a79773d0d81552fdff5d5832e31380ce197ad0171d1` |
| 合同 | 342 obs = 57×6 history；16 act；alpha 0.6；wheel cap 0.7558；腿 55/2、轮 0/2 |
| 独立树 | `/root/b22v3b2_deploy_20261212`（原 `/root/as2w_deploy` 未改） |
| 独立 build | `build-b22v3b2` |
| 二进制 | `as2w_b22v3b2_publish` SHA `f2943569dd65163cc96dd62971ea2940b3b085ce7015c1d0a46cf146faee6899` |
| policy_id | `as2w-b22v3b2-m500-realcourse-climbonly-20261212` |

## 2. 源码/构建坑

- 当前 `/root/as2w_deploy/deploy/robots/as2w/common/as2w_publish.cpp` **没有 `AS2W_POLICY_STAIR20` 分支**；
  必须用旧快照 `/root/as2w_deploy/tmp_hs6100_xfer/src` 的 342/16 publisher，再注入新控制器。
- 新控制器 `b22v3b2` 需同步：
  - namespace `as2w_b22v3b2_deploy`（**收尾 `}` 也要改**）；
  - `kModelVersion = "as2w-b22v3b2-m500-realcourse-climbonly-20261212"`；
  - 旧 `vx_limit`/`command_vx` 校验 0.45–0.55 → **0.20–0.30**（取 0.30）；
  - `vy_limit=0`、`wz_limit=0`、`command_vx=0.30`、`fall_gravity_z=-0.5`、`wheel_field_cap=8.0`。
- CMake：`-DAS2W_B22V3B2=ON`；宏 `AS2W_POLICY_STAIR20=1 AS2W_STAIR20_CANDIDATE=1 AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1`。
- `models/b22v3b2/deploy.yaml` 必须存在；不能套 57/16 的 yaml。

## 3. 验收

```bash
BIN=build-b22v3b2/deploy/robots/as2w/b22v3b2/as2w_b22v3b2_publish
$BIN models/b22v3b2/deploy.yaml config/r152_measured.map \
  --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 --offline-audit
```

通过时应含：

```
HIP FRAME: map hip sign=1 ...
FACTORY-STAND AUDIT PASS ...
STAIR20 AUDIT PASS ... vx<=0.30 ... LATCHES fixed vx=0.3 ...
AUDIT PASS ...
```

## 4. 控制链（不是 §8 的摇杆速度映射）

| 操作 | 行为 |
|---|---|
| `A` | 工厂站姿起身（200/4） |
| `B` | 同帧直接接管 PolicyWalk |
| 推 LY >0.2 一次 | **锁存固定 vx=0.30**；松杆不停 |
| 行走中 `A` | Brake → FixedStand |
| `Y` | FixSquat |
| `X` | 急停（遥控器 X / 物理急停） |

- 实际 **8 s walk cap** 自动 Brake；日志里 “bounded stairs 40s cap” 是旧文案。
- **到平台人工 A/Y**；8 s 不是平台检测。
- ONNX 为 **command-blind**（`masked_channels=18`）；不要期待 `vx/vy/wz` 跟踪。

## 5. 2026-12-12 现场记录

| 会话 | 结果 | publisher |
|---|---|---|
| `20261212-192752_b22v3b2` | 约 8 s 触发刹车；未爬楼成功 | `STARTUP FAULT: FOC acknowledgement timeout/loss; 10479 frames sent` |
| `20261212-193314_b22v3b2` | 约 6.4 s 按 X；未爬楼成功 | `STARTUP FAULT: FOC acknowledgement timeout/loss; 8621 frames sent` |

- 两次都 **rc=1 故障退出**，不是正常结束；`FOC acknowledgement timeout/loss` 要保存四类日志并检查 FOC/供电/总线，**不要盲重试**。
- 预检：`ai_damping`、`LowState ~1 kHz`、`16-axis modes={0}`。
- 退出后控制权保持释放；恢复原厂 `motion-select <NIC> ai` 会起立，另行确认。
- 日志归档：P3 `evidence/field_20261212/b22v3b2_m500/`；本机
  `04-部署/as2w-b22v3b2-m500-20261212/launcher/logs/field_sessions/`。

## 6. 膝/关节

- calf 模型范围 **[-2.7677, -0.8133] rad**；rollout 的 `min_calf` 到 **-2.87 ~ -2.88**（如 FLREC 250 `-2.874`）。
- 不要用 `knee_x≤hip_x`：爬楼时 `knee_x≈hip_x+L_thigh·sin(q_thigh)`，官方 thigh +0.6~1.4，膝盖本来在 hip 前方。
- 应限 `q_calf ≥ -2.70` 左右、knee–thigh 最小距离；左右对称；作为新 policy_id 重验。

## 7. 一键启动器

- `04-部署/as2w-b22v3b2-m500-20261212/launcher/start_b22v3b2.cmd`（ASCII + CRLF；双击=预检，`-go`=运动）。
- 中文名 `一键启动-B22v3B2.cmd` 曾因内容中文路径变 `????` 报 `'nvenience'`；已改为调用 ASCII 入口。
- 远端 `tools/run_b22v3b2_field_session.sh`；默认预检，`-go` 才 ReleaseMode。
- 回拉 `session.log / publisher.log / low_capture_fast.log / low_protection.log`。
