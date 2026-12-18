# quiet_acq_r 一键启动（本机 Windows → CPRO USB）

> **这是运动会话入口。** 包仍是 `DRY_RUN_ONLY`，权重未上过实机；
> 本次是操作员明确要求的手动首测。**急停只认原厂遥控器 X / 物理急停，Ctrl+C 不是。**

## 两种用法

| 操作 | 行为 |
|---|---|
| 双击 `一键启动-quiet_acq_r.cmd` | **只预检**：离线审计 + DDS/状态只读检查。不 ReleaseMode、不发 LowCmd。 |
| `一键启动-quiet_acq_r.cmd -go` | **运动会话**：ReleaseMode → publisher → 你用原厂遥控器控制。会要求输入 `GO` 确认。 |

命令行等价：

```powershell
# 预检（安全）
.\launch_quiet_acq_r.ps1

# 运动会话（必须显式 -ConfirmMotion；-Yes 可跳过输入 GO，不建议）
.\launch_quiet_acq_r.ps1 -Go -ConfirmMotion
```

## 前置条件（缺一不可）

1. CPRO 上电、USB 已连（HDC 目标 `0123456789ABCDEF`，`Connected`）。
2. CPRO 的 `eth0` 到机器人主控链路正常。启动器每次都会幂等执行
   `cpro_host_net.sh apply`（只改 CPRO 的 `eth0` 地址 `192.168.123.100/24` 和策略路由，
   不碰机器人）；预检会打印 ping 结果。若 100% 丢包：确认网线插在 **eth0**、机器人已上电。
3. 机器人**已经趴下**（`ai_damping`）——运动会话 step3 会等，不会替你发起身命令。
4. 场地清空：前后 ≥2 m、两侧 ≥1 m；手始终放在物理急停上。
5. 原厂遥控器在手，且能正常控制机器人（先验证原厂遥控本身可用）。

## 运动会话的按键链

| 键 | 动作 |
|---|---|
| `A` | 工厂站姿起身（实测 `ai_stand_up` 磁带，腿 200/4 保持） |
| `B` | 同帧直接接管 → PolicyWalk（腿 55/2、轮 0/1，无过渡混合） |
| `LY` / `LX` / `RX` | 前后 / 侧移 / 转向，包线 **0.8 / 0.45 / 0.8** |
| `A`（行走中） | 刹车 → 回固定站 |
| `Y` | 直接趴下（FixSquat） |
| `X` | 急停（Passive）——**唯一的运动急停** |

兜底：起身后 120 s 没按 B 会自动趴下；**行走已无 60 s / 180 s 上限**（2026-12-12 按要求去掉），只剩 30 min 绝对兜底；单场只允许一次 B 接管。

**首测建议**：先 `A → Y` 只验证起身/趴下；再 `A → B`，杆量只给 10–20%，
在 1–2 m 内前后走；确认无异响/无塌陷再逐步加。侧移首测不要给。

## 结束后：控制权保持释放

publisher 退出后**不会自动恢复原厂运控**，原厂遥控器的高层控制此时不可用。
要恢复需要手动执行：

```
as2w_sdk2 motion-select eth0 ai
```

⚠️ 这台固件上该命令会让狗**从趴下直接起立**（2026-11-09 实测）。
必须清空场地、人在旁边、并单独确认后才做。

## 它做了什么（独立部署）

| 项 | 位置 |
|---|---|
| CPRO 部署树 | `/root/quiet_acq_r_20261214`（**独立目录**） |
| CPRO 构建目录 | `/root/quiet_acq_r_20261214/build-quiet_acq_r`（**独立 CMake 构建**） |
| 会话脚本 | `/root/quiet_acq_r_20261214/tools/run_quiet_acq_r_field_session.sh` |
| 二进制 | `.../build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_publish` |
| fsall16_kd1 | `/root/as2w_deploy` 及 `build-*` **一行未改** |

会话脚本只**只读**复用共享诊断工具 `/root/as2w_deploy/build-sdk2/as2w_sdk2`
（LowState 探测、CheckMode、ReleaseMode），不写它的任何文件。

## 日志

每场会话在 CPRO `/root/field_sessions/<时间>_quiet_acq_r[-dry-run]/`，
结束后自动回拉到本目录 `logs\field_sessions\`：

- `session.log`：step1–7 全过程
- `publisher.log`：publisher 的 AUDIT / 状态跳转 / FATAL
- `low_capture_fast.log`：500 Hz 低层采样
- `low_protection.log`：保护流
- `debug_policy.csv` / `debug_lowcmd.csv`

## 预检通过长什么样

```
step1 hip frame: HIP FRAME: map hip sign=1 ...
step1 audit tail: AUDIT PASS: ...
step2 probe: low ... packets=...
step4 packets=... 16-axis modes={0}
dry-run: PASS (no ReleaseMode, no LowCmd, no motion)
```

## 常见失败

| 现象 | 原因 |
|---|---|
| step2 `LowState not flowing` | 机器人没上电；或 CPRO eth0 / 机器人主控链路没通 |
| step3 `robot not prone` 等待超时 | 先用原厂遥控器把狗趴下（脚本不发起身） |
| step3 `service still active after release` | ReleaseMode 没生效，重跑或重启 CPRO |
| step4 `16-axis mode={1}` | 还有别的 LowCmd 写入端在跑，先关掉 |
| 运动中出现 `FATAL` | 按原厂遥控器 X / 物理急停，把 `publisher.log` 发回 |

## 版本

- 策略 `quiet_acq_r` / `as2w-quiet-acoustic-r-20261212`
- ONNX SHA256 `87feb34e9dde6fbaea4f299c21abe0bfe1160ee210b82e43d5654bb93c3ac7b4`
- 二进制 SHA256 `8a0846001c72483d9b696bd6ed21f54c52cb41abc688d501800f9212d62e3483`
- 包线 0.8 / 0.45 / 0.8；包状态 `DRY_RUN_ONLY`（本次为操作员明确要求的手动首测）
