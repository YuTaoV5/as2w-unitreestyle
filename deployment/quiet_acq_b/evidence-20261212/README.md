# quiet_acq_b 在 CPRO 的试部署记录（仅构建 + 离线审计，无运动）

- 日期：2026-12-12
- 设备：CPRO（HDC 目标 `0123456789ABCDEF`，USB `Connected`，`hdc` 3.2.0d）
- 结论：**源码级部署、ARM64 构建、CTest、离线启动审计全部通过**；
  **全程未连接 DDS、未写入任何 LowCmd、未让机器人动作**。
- 包状态：`package_status = DRY_RUN_ONLY`、`motion_gate = closed`（不得申请运动）。

## 1. 为什么用 fsall16_kd1 的树做基座

本包只有 `policy.onnx` + `deploy.yaml`，不含 C++ 树。它与 `fsall16_kd1`
（2026-12-06，57 obs / 16 act）**契约完全一致**，只差权重与包线：

| 项 | fsall16_kd1 | quiet_acq_b |
|---|---|---|
| 观测 / 动作 | 57 / 16 | 57 / 16 |
| 关节序 / 站姿 / 增益 | by-type；内八；腿 55/2、轮 0/1 | 同 |
| 动作 scale / shaper / 跌倒判据 | 0.125/0.25/5.0；4/3/6；−0.52 | 同 |
| 包线 vx/vy/wz | 1.6 / 0.6 / 1.6 | **0.8 / 0.45 / 0.8** |
| model_version | `as2w-fs-all16-kd1-20261206` | `as2w-quiet-acoustic-b-20261212` |

因此以 `fsall16_kd1` 的冻结树（`_workbench-临时/flat-kd1-migrate/deploy_fsall16_kd1_20261206_READY/tree`）
为基座，新增一个 **peer** 策略目录，**不改动任何既有策略分支**：

```
deploy/robots/as2w/quiet_acq_b/          controller / replay / CMakeLists（由 fsall16_kd1 克隆改名）
models/quiet_acq_b/deploy.yaml|policy.onnx   来自交付包（SHA 62293efe…）
CMakeLists.txt                            新增 AS2W_QUIET_ACQ_B 选项
deploy/robots/as2w/common/as2w_publish.cpp  新增 AS2W_POLICY_QUIET_ACQ_B 分支 + 包线断言 + AUDIT 行
config/unitree58_measured.map             基线地图（f33fcae4…）
config/r152_measured.map                  审计用地图（与基线 name→slot/符号完全一致）
```

生成脚本与结果树已归档：`../deploy-tree-quiet_acq_b/`（含 `make_tree.py`）。

## 2. 执行与结果

| 步 | 命令/动作 | 结果 |
|---|---|---|
| 1 | `hdc file send quiet_tree.tar.gz` → `/data/ubuntu_in_hm/ubuntu_rootfs/root/` | 886,086 B，两端 SHA256 一致 `4d0da278…` |
| 2 | `cpro_ubuntu.sh` 进入 Ubuntu 解包到 `/root/quiet_flat_20261212` | 成功 |
| 3 | `cmake -S . -B build-quiet_acq_b -DAS2W_QUIET_ACQ_B=ON -DONNXRUNTIME_ROOT=/root/ort122 -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install` | Configure 通过 |
| 4 | `cmake --build build-quiet_acq_b --parallel $(nproc)` | **100%**，无错误 |
| 5 | `ctest -R quiet_acq_b` | **1/1 Passed**（0.09 s） |
| 6 | `as2w_quiet_acq_b_publish … --offline-audit` | **rc=0**，85 行日志，全部审计 PASS |

环境：Ubuntu 22.04.5 aarch64（chroot），CMake 3.22.1，g++ 11.4.0，
ONNX Runtime 1.22（`/root/ort122`），unitree_sdk2（`/root/unitree_sdk2_install`）。

## 3. 审计输出（关键行）

```
HIP FRAME: map hip sign=1 stored_pose_constants=negated
FACTORY-STAND AUDIT PASS: rise 200/4, factory pose, wheel kd=.5, end kp/kd 200/4
  (held, no 55/2 blend; B direct takeover), DDS target frame-invariant
FACTORY-STAND DIRECT AUDIT PASS: A 200/4 held (no 55/2 blend), B direct takeover
  policy kp/kd/qtarget wheels 0/0.5 (no handoff blend)
AS2W_QUIET_ACQ_B AUDIT PASS: obs 57 = ang*0.25|gravity|cmd|q-default(wheel slots
  zeroed)|dq*0.05|prev-raw; act 16 = legs 55/2 at 0.125/0.25 + wheels 0/1 at 5.0;
  envelope 0.8/0.45/0.8 (validated quiet envelope); command shaper 4.0/3.0/6.0
  accel, 5.0/3.0/6.0 decel; model_version as2w-quiet-acoustic-b-20261212
AUDIT PASS: synthetic HG frames and wake timing; command slew and field safety
  guards; offline fault injection (warn/hard/motorstate/remote-timeout/slew);
  firmware acceptance unknown
```

## 4. 哈希

| 对象 | SHA256 |
|---|---|
| 传输树 `quiet_tree.tar.gz` | `4d0da27896618ad723aa792515fef96b41ddf2edfb94367ae79b6b84b1c3aaa8` |
| `models/quiet_acq_b/policy.onnx` | `62293efe355c9d2db0ea0d0ff6c538d29eade003bd7a71e3e61b73999f4310f5`（与交付包一致） |
| `config/unitree58_measured.map` | `f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c`（AGENTS §2.2 基线） |
| `config/r152_measured.map` | `80a4865923bf23c5ae5e9e1587ffe00e7227caf7920efcf55d292df9c8143f78` |
| 构建产物 `as2w_quiet_acq_b_publish` | `0a0d85e5e2b1727294cc9000c23ef064655246278c5f8ee707b63817818ca303`（2026-12-12 去限时重编后） |

**地图说明**：审计传入的是 `r152_measured.map`（fsall16_kd1 的 MANIFEST 指定）；
它与基线 `unitree58_measured.map` **name→slot 完全一致、16 轴全 `+1`**，
仅行序/空白不同导致 SHA 不同，不是符号或槽位差异。

## 5. 明确未做的事

- 未创建 DDS participant，未订阅/发布任何 topic；
- 未写 `LowCmd`、未切 ReleaseMode、未调用原厂高层动作；
- 未让机器人上电动作；publisher 只在 `--offline-audit` 分支运行，
  该分支在创建 DDS 之前 `return 0`（`as2w_publish.cpp` L2883/L2941）。
- 未跑全量 CTest：其余 6 项是 recovery/stairs 模型夹具，最小树未携带；本次只跑 `-R quiet_acq_b`。

## 6. 复跑

```bash
# 本机：重新生成树（可选）
python deploy-tree-quiet_acq_b/make_tree.py
# CPRO：已解包在 /root/quiet_flat_20261212
cd /root/quiet_flat_20261212
cmake -S . -B build-quiet_acq_b -DCMAKE_BUILD_TYPE=Release -DAS2W_QUIET_ACQ_B=ON \
  -DONNXRUNTIME_ROOT=/root/ort122 -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install
cmake --build build-quiet_acq_b --parallel $(nproc)
ctest --test-dir build-quiet_acq_b -R quiet_acq_b --output-on-failure
./build-quiet_acq_b/deploy/robots/as2w/quiet_acq_b/as2w_quiet_acq_b_publish \
  models/quiet_acq_b/deploy.yaml config/r152_measured.map \
  --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 --offline-audit
```

## 7. 仍未通过 / 上机前必做

| 项 | 状态 |
|---|---|
| C++ parity tape（torch↔C++ 逐帧） | 未做（包内无 quiet 的 parity tape，未伪造） |
| x86 构建 / CTest / audit | 未做（本次直接做 ARM64 目标机审计） |
| 实机 | **未做**，且 `DRY_RUN_ONLY` 不允许申请运动 |
| 上机前三步核查 | 未做（机器人侧 map/AUDIT 输出需现场确认） |
| 声学 dB | 模型估计，未用声级计标定 |

**判据提醒**：离线审计通过 ≠ 可上狗。要申请运动，必须先把 `package_status`
升级（重跑完整链条并留证），再按 `上机前三步核查单` 逐项打勾并取得现场当次同意。

## 8. 已知小差异（不影响本次）

冻结树里 `fsall16_kd1` 分支的审计断言写的是旧版本号
`as2w-fs-all16-20261204`，与其自身头文件 `as2w-fs-all16-kd1-20261206` 不一致；
该分支本次未编译。新增的 `quiet_acq_b` 分支断言与本包 `deploy.yaml` 一致
（`as2w-quiet-acoustic-b-20261212`），已通过。

## 9. 一键启动（2026-12-12 追加）

本机入口：`../launcher/一键启动-quiet_acq_b.cmd`

| 用法 | 行为 |
|---|---|
| 双击 | 只预检（离线审计 + DDS/状态只读检查），不 ReleaseMode、不发 LowCmd |
| `一键启动-quiet_acq_b.cmd -go` | 运动会话；需现场输入 `GO` 确认 |

运动会话的按键链：`A` 工厂站姿起身 → `B` 同帧接管 PolicyWalk →
`LY/LX/RX` 三轴（0.8/0.45/0.8）→ `A` 刹车回站、`Y` 趴下、`X` 急停。
stand-hold 120 s；行走无 60 s / 180 s 上限，仅 30 min 兜底（2026-12-12 按要求）；单场一次 B 接管。

CPRO 侧独立目录与构建：

```
/root/quiet_flat_20261212                        (2026-12-12 16:48)
/root/quiet_flat_20261212/build-quiet_acq_b      (2026-12-12 16:36)
/root/quiet_flat_20261212/tools/run_quiet_acq_b_field_session.sh
```

fsall16_kd1 未被改动（mtime 证据）：
`/root/as2w_deploy/build-v66glideland-fsall16-1211` = 2026-12-11 11:57，
`/root/as2w_deploy/models/fsall16_kd1/policy.onnx` = 2026-12-08 16:17。
会话脚本只**只读**复用 `/root/as2w_deploy/build-sdk2/as2w_sdk2` 做 LowState 探测、
CheckMode、ReleaseMode。**退出后控制权保持释放，不自动 SelectMode**；恢复原厂需现场手动 `motion-select ai`（会让狗从趴下起立，须单独同意）。

预检已实测：本机 PowerShell 5.1 跑通到 step1（离线审计 PASS），
step2 因机器人未上电（`LowState` 0 包）按预期 FATAL 退出 5。

> 运动会话是操作员明确要求的手动首测；权重为 `DRY_RUN_ONLY`、未上过实机。
> 急停只认原厂遥控器 X / 物理急停。


## 10. 2026-12-12 修订：去掉 60 s / 180 s 行走限时

操作员要求去掉 60 s 限时。检查后发现同一 `zero_b_trial` 路径还有两道限时：

1. `ZERO-B TRIAL: absolute 60s policy-cycle cap` → 到点 `start_squat`；
2. FLATSTEP 的 `kFlatstepWalkCapSeconds = 180 s` → `time_cap` → 刹车回站。

两处都只为 `AS2W_POLICY_QUIET_ACQ_B` 增加分支：

- `walk_cap = 1800 s`（原 180 s）
- 绝对兜底 = 1800 s（原 60 s）

其余策略分支、`kFlatstepWalkCapSeconds` 常量与审计断言均未改，`fsall16_kd1` 不受影响。

重编结果：

- 构建 100%，`ctest -R quiet_acq_b` 1/1 Passed，离线审计 PASS
- 新二进制 SHA256 `0a0d85e5e2b1727294cc9000c23ef064655246278c5f8ee707b63817818ca303`
- 二进制内已无 `ZERO-B TRIAL: absolute 60s` 字符串，`QUIET_ACQ_B: absolute 30 min backstop` 存在

这是**部署层限时**的修改，不改变策略契约（57/16、增益、站姿、动作 scale、包线均不变），
但二进制已变化，此前的二进制哈希作废。
