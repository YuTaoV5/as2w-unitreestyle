---
name: as2w-cpro-policy-deploy
description: 把新的 AS2-W 策略包独立部署到 CPRO：57/16 平地（fsall16_kd1 家族 peer 分支）、dr199 后空翻控制器补丁（landing hold / 电机曲线排查）、以及 342/16 爬楼（B22v3-B2 m500 climb-only）；收包验收、独立 CMake 构建、CTest/离线审计、C++ parity tape 复验、做本机一键启动器与会话脚本、按现场同意后用原厂遥控器控制。Use when 用户要求部署/上线某份 ONNX 策略包到 CPRO、做一键启动、或排查 CPRO/USB/eth 网口/LowState/发布端问题。
whenToUse: 用户说“部署这个包”“准备部署”“一键启动脚本”“CPRO 连上了”“遥控手柄控制”“发布端 Aborted / LowState 0 包 / 网口变了”，或在 FSALL16_KD1 家族上新增一个 policy revision；也用于 dr199 后空翻 / landing hold / 后髋卡滞 / 小腿冲击 / 一键启动与现场首测；以及 342/16 爬楼包的独立部署与 climb-only 实机首测。不用于纯 MuJoCo 评估，也不用于修改训练。
---

# AS2-W 策略包 → CPRO 独立部署

## 0. 硬红线（先读，任何一步都不能绕）

- **任何可能让机器人动作的命令**（ReleaseMode、publisher、SelectMode、高层 StandUp）必须先说明具体动作，并取得现场人员**当次**明确同意。预告 ≠ 同意；`开发吧/继续` 不算。
- **`Ctrl+C` 不是运动急停**。急停只认原厂遥控器 `X` / 物理急停。
- **`package_status=READY` 才允许申请运动**；`DRY_RUN_ONLY` 只能 dry-run。现场若明确要求手动首测，也要在记录里写明包状态与未验证项。
- **342/16 爬楼包（B22v3-B2 m500）只允许 climb-only 直线 4 级首测**：平台后运动、侧移、转向、倒车、3 m 下坡、官方高姿态都未过；“climb_up 视频 PASS”不是 full READY，不得扩场景或当成实机可用。该包是 `sim2sim_climb_only_candidate`，首测只是边界验证，不是 full deployment。
- **运行时开关 / 动作包装 / 增益必须与部署 yaml 一致**；换权重 = 新 policy revision，必须新分支、新构建、重跑审计与 parity，不得复用旧结论。
- **不要自动 `SelectMode("ai")`**：这台固件上它会让狗从趴下**直接起立**（2026-11-09 实测）。退出后控制权保持释放，恢复原厂必须单独授权、在场、清空场地。
- **髋符号全链路 +1**；map 基线 SHA `f33fcae4d72e353efdb3d9b727b131fa72965890b9c5f97be14b1d58c3de598c`；`HIP FRAME: map hip sign=1` 必须出现。
- 任何联网/磁盘/路径都以实测为准（IP、eth0/eth1、rootfs 位置都可能变）。
- 完整规则见仓库 `AGENTS.md` 与 `04-部署/README.md`。

## 1. 本次实战的基准布局（照此新建，不覆盖旧策略）

| 角色 | 路径 |
|---|---|
| 本机 CPRO 入口 | `X:\Items\as2w-ultra\04-部署\交付包\deploy_glide310000_20261208_FIELD_CANDIDATE\kit\hdc\hdc.exe` |
| HDC 目标 | `0123456789ABCDEF`（USB，`Connected`） |
| Ubuntu 入口（鸿蒙宿主） | `/data/local/tmp/as2w_field/cpro_ubuntu.sh /bin/bash -lc '...'` |
| Ubuntu rootfs 宿主路径 | `/data/ubuntu_in_hm/ubuntu_rootfs/root/...` |
| ONNX Runtime | `/root/ort122` |
| unitree_sdk2 安装前缀 | `/root/unitree_sdk2_install` |
| 共享诊断工具 | `/root/as2w_deploy/build-sdk2/as2w_sdk2`（**只读**） |
| 独立部署树 | `/root/<policy>_<date>/`（本次：`/root/quiet_acq_r_20261214`） |
| 独立构建目录 | `/root/<policy>_<date>/build-<policy>/`（本次：`build-quiet_acq_r`） |
| 现场会话 | `/root/<policy>_<date>/tools/run_<policy>_field_session.sh` |

原则：**新 policy = 新目录 + 新 policy 子目录 + 新 CMake target + 新 build 目录**；
不碰 `/root/as2w_deploy` 及其 `build-*`（fsall16_kd1），也不覆盖旧策略的树/构建。

## 2. 收包验收（fail-closed）

```powershell
# 1) 包 SHA 与交付说明一致（从 p3/交付方拉回后本机再算）
(Get-FileHash <tar> -Algorithm SHA256).Hash.ToLower()

# 2) 解包后用包内脚本（Windows 上必须 -X utf8，否则路径/中文会 GBK 解码失败）
python -X utf8 <pkg>\tools\verify_package.py <pkg>
```

必须看到 `PACKAGE_SHA_OK`、`manifest model sha: True`、`onnx io: ['batch', 57] ['batch', 16] OK`。
再核对 `models/<policy>/deploy.yaml`：

- `model_version` 与 MANIFEST/controller 常量一致
- `observation_size 57`、`action_size 16`
- 站姿 / 增益 / scale / shaper / 跌倒 / 超时（本次：内八、腿 55/2、轮 0/1、0.125/0.25/5.0、4/3/6、−0.52、200 ms）
- 包线（本次 0.8 / 0.45 / 0.8，**不要放宽**）

**额外审计（交付方常犯）**：MANIFEST 引用的证据文件是否存在；`binary_sha256` 与
`evidence/*.sha` 是否互相矛盾；C++ parity 的 `model_version` 是否与本包一致；
x86 审计是否借用 fsall16_kd1 身份/横幅。发现不一致 → 写进部署记录，**不要直接采信其 C++ 证据**，
自己重跑 CTest/审计/parity。

## 3. 新增 peer 策略（以 quiet_acq_b → quiet_acq_r 为例）

1. 复制已有同家族独立树为工作树（不要直接改 CPRO 上正在用的 B 树）。
2. 克隆策略目录 `quiet_acq_b/` → `quiet_acq_r/`，文件/命名空间/宏/CMake target 全部改名：
   - `quiet_acq_b_controller.{hpp,cpp}`、`quiet_acq_b_replay.cpp`
   - `as2w_quiet_acq_b_deploy`、`AS2W_QUIET_ACQ_R`、`AS2W_POLICY_QUIET_ACQ_R`
   - `ModelVersion = "as2w-quiet-acoustic-r-20261212"`
3. 根 `CMakeLists.txt` 追加 `option(AS2W_QUIET_ACQ_R ...)` + `add_subdirectory`。
4. `deploy/robots/as2w/common/as2w_publish.cpp` 新增 R 分支（B 分支不动）：
   - include/namespace
   - 包线 expect（0.8/0.45/0.8）与 ModelVersion expect
   - 审计横幅 `AS2W_QUIET_ACQ_R AUDIT PASS ... wheels 0/1 ... envelope 0.8/0.45/0.8`
   - 限时分支（见 §6）
5. `models/quiet_acq_r/` 放入包内 `deploy.yaml` + `policy.onnx`（原文件不改）。
6. 确认克隆目录无 `quiet_acq_b/QUIET_ACQ_B` 残留，且 `CMakeLists` 编译宏是
   `AS2W_POLICY_QUIET_ACQ_R=1 AS2W_POLICY_FLATSTEP=1 AS2W_FS_FAMILY=1 AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1`。

参考实现：`04-部署/as2w-quiet-r-20261214/deploy-tree-quiet_acq_r/`（含 `make_tree_r.py`）。

## 4. 传到 CPRO 并独立构建

```powershell
# hdc 必须从带 libusb_shared.dll 的目录运行；单 exe 会 0xC0000135
$Hdc = 'X:\Items\as2w-ultra\04-部署\交付包\deploy_glide310000_20261208_FIELD_CANDIDATE\kit\hdc\hdc.exe'
& $Hdc list targets -v           # 期望 0123456789ABCDEF USB Connected
& $Hdc file send <local tar.gz> /data/ubuntu_in_hm/ubuntu_rootfs/root/<name>.tar.gz
```

```bash
# Ubuntu 内（经 cpro_ubuntu.sh）
rm -rf /root/quiet_acq_r_20261214 && mkdir -p /root/quiet_acq_r_20261214
tar -xzf /root/quiet_r_tree.tar.gz -C /root/quiet_acq_r_20261214
cd /root/quiet_acq_r_20261214
cmake -S . -B build-quiet_acq_r -DCMAKE_BUILD_TYPE=Release \
  -DAS2W_QUIET_ACQ_R=ON -DONNXRUNTIME_ROOT=/root/ort122 \
  -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install
cmake --build build-quiet_acq_r --parallel $(nproc)
```

- 设备时钟可能比本机慢（tar 报 “time stamp is in the future”/Clock skew）→ 不影响，忽略。
- CPRO 上 `ldconfig` 可能不存在；用 `ls /usr/lib/aarch64-linux-gnu/libyaml-cpp*` 判断依赖。

## 5. 验收（必须全过，且身份正确）

```bash
# CTest
ctest --test-dir build-quiet_acq_r -R quiet_acq_r --output-on-failure

# 离线启动审计（不创建 DDS，早于发布端初始化 return 0）
BIN=build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_publish
$BIN models/quiet_acq_r/deploy.yaml config/r152_measured.map \
  --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 --offline-audit

# C++ parity（交付包 evidence 的 tape；路径顺序固定）
REPLAY=build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_replay
$REPLAY models/quiet_acq_r/deploy.yaml config/r152_measured.map parity/stand.csv
$REPLAY models/quiet_acq_r/deploy.yaml config/r152_measured.map parity/rollout.csv
```

判据：

- 审计含 `HIP FRAME: map hip sign=1`、`FACTORY-STAND AUDIT PASS`、
  **`AS2W_QUIET_ACQ_R AUDIT PASS`**（不能是 FSALL16_KD1 横幅）、`AUDIT PASS`
- replay 打印 `QUIET_ACQ_R_TAPE_PARITY PASS`，obs/act/tgt max|d| 阈值 1e-5
  （本次 60 帧站立 / 225 帧全包线均 PASS）
- 记录二进制 / ONNX / yaml / map 的 SHA256 到 evidence

## 6. 限时与安全收尾（原厂要求的修订）

- `zero_b_trial` 的绝对周期上限默认 60 s（到点 `FixSquat`）；FLATSTEP 还有 180 s `walk_cap`。
- 本次为 quiet 家族增加分支：`walk_cap = 1800 s`、绝对兜底 `1800 s`（`QUIET_ACQ_B/R` 共用），
  `kFlatstepWalkCapSeconds` 常量与审计断言保持 180 不动。
- 其它安全值保留：起身后 120 s 不按 B 自动趴下、单场一次 B 接管、remote timeout 200 ms。
- 退出后**不自动 SelectMode**；恢复原厂是手动、需同意的动作（会让狗起立）。

## 7. 一键启动器（本机 Windows → CPRO）

复制 `launcher/` 模板（`launch_*.ps1` + `一键启动-*.cmd` + `hdc/` + `remote/`），替换策略名/路径。
关键设计：

- **双击 = 预检**（离线审计 + DDS/状态只读检查）；`-go` = 运动会话，需同时 `-ConfirmMotion` 并输入 `GO`。
- 预检/运动前都自动做网络与 NIC 选择：
  ```powershell
  $nic = 'eth0'
  foreach ($cand in @('eth0','eth1')) {
      $c = ((& $Hdc shell "cat /sys/class/net/$cand/carrier 2>/dev/null" 2>&1) -join '').Trim()
      if ($c -eq '1') { $nic = $cand; break }
  }
  & $Hdc shell "AS2W_ROBOT_NIC=$nic sh /data/local/tmp/as2w_field/cpro_host_net.sh apply"
  ```
- 会话脚本自动选有载波 NIC 并把**同一 NIC**传给 SDK 与 publisher：
  `NIC=eth1` 时 `low-state`、`motion-mode`、`low-capture`、`ReleaseMode`、publisher 全用 eth1。
- **两层确认**：launcher 输入 `GO` → 传 `--confirm-motion`；会话脚本把 `GO\n` 喂给 publisher 的
  stdin 确认（`--i-confirm-lowcmd-publish` 之后还有 `Type 'GO'`）。不加 `--confirm-motion` 的
  运动会话在**任何动作前** exit 2。
- hdc 不透传远端退出码：远端命令尾部 `; echo QUIET_RC=$?`，本机解析。
- 编码：`.ps1` 用 **UTF-8 BOM**（PowerShell 5.1）；`.cmd` 用 **ASCII + CRLF**；
  CPRO 上的 `.sh` 必须 **无 BOM、LF**（BOM 让 shebang 报 `﻿#!/usr/bin/env`）。
- 日志：会话结束回拉 `session.log / publisher.log / low_capture_fast.log / low_protection.log / debug_*.csv`。

参考：`04-部署/as2w-quiet-r-20261214/launcher/`、`04-部署/as2w-quiet-flat-20261210/launcher/`。

## 8. 现场会话流程（只有拿到当次同意才运行 `-go`）

1. 机器人上电、趴下（`fsm=ai_damping`），场地前后 ≥2 m，手握物理急停。
2. 预检：双击 cmd → 期望 `LowState ~1 kHz`、`mode_machine=2`、`name=ai`、`fsm=ai_damping`、
   `dry-run: PASS`。
3. `-go` + 输入 `GO`：
   `ReleaseMode rc=0` → `CheckMode name=` 空 → `16-axis modes={0}` → publisher
   `HIP FRAME sign=1` / `AUDIT PASS` / `Passive ready`。
4. 原厂遥控器：
   - `A` 工厂站姿起身（200/4 磁带）
   - `B` 同帧接管 PolicyWalk（腿 55/2、轮 0/1）
   - `LY/LX/RX` = 前后/侧移/转向（0.8/0.45/0.8）
   - 行走中 `A` 刹车回站、`Y` 趴下、`X` 急停
5. 结束：按 `Y` 趴稳（publisher 自动退出）；**控制权保持释放**。
   恢复原厂需手动 `motion-select <NIC> ai`，会让狗起立——单独确认。

首测节奏：`A → Y` 只验证起身/趴下；再 `A → B` 小杆量前后；侧移先不给。

## 8bis. 楼梯策略实机补编（342/16，climb-only，2026-12-12）

> 这是独立于 quiet/FSALL16 57/16 的第二条部署线。**不要把 §8 的 `LY/LX/RX` 摇杆速度映射套过来**：
> 爬楼发布端是“推杆一次锁存固定速度”，而且导出的 ONNX 是 command-blind（18 个 command 通道被 mask）。
> 包：`04-部署/交付包/AS2W_B22V3B2_M500_REALCOURSE_CLIMBONLY_20261212`；
> ONNX SHA `4cbca032120f008772ec8d7c8cb1e7488755c0a23b0658b8455bbd5ee8b63762`；
> ckpt `model_500.pt` SHA `d6440b2685a2edcbfd1c7a79773d0d81552fdff5d5832e31380ce197ad0171d1`。

### 8bis.1 独立树与特有坑

| 项 | 值 / 教训 |
|---|---|
| CPRO 独立树 | `/root/b22v3b2_deploy_20261212` |
| CPRO 独立 build | `build-b22v3b2` |
| 二进制 | `.../deploy/robots/as2w/b22v3b2/as2w_b22v3b2_publish`，SHA `f2943569dd65163cc96dd62971ea2940b3b085ce7015c1d0a46cf146faee6899` |
| 原 `/root/as2w_deploy` | **未改**；只读共享 `as2w_sdk2` 诊断工具 |
| 策略合同 | 342 obs = 57×6 历史；16 act；alpha 0.6；wheel cap 0.7558；腿 55/2、轮 0/2 |
| CMake option / 宏 | `-DAS2W_B22V3B2=ON`；`AS2W_POLICY_STAIR20=1 AS2W_STAIR20_CANDIDATE=1 AS2W_ENABLE_POLICY_ZERO_B_TRIAL=1 AS2W_FACTORY_STAND_CONTRACT=1` |

**最大源码坑**：现在 `/root/as2w_deploy/deploy/robots/as2w/common/as2w_publish.cpp`
**已经没有 `AS2W_POLICY_STAIR20` 分支**。不要拿当前主树编译 342/16 包；要用旧快照
`/root/as2w_deploy/tmp_hs6100_xfer/src`（含 342/16 stair20 branch），再注入新策略控制器。
本次复制 `stair20` 控制器为 `b22v3b2`，必须同步改：

- 头文件/namespace：`as2w_b22v3b2_deploy`（**namespace 的收尾 `}` 也要改**，漏了会编译失败）；
- `kModelVersion = "as2w-b22v3b2-m500-realcourse-climbonly-20261212"`；
- `vx_limit`/`command_vx` 旧校验 0.45–0.55 → **0.20–0.30**（本次取 0.30）；
- `vy_limit=0`、`wz_limit=0`、`command_vx=0.30`、`fall_gravity_z=-0.5`、`wheel_field_cap=8.0`。

`models/b22v3b2/deploy.yaml` 必须存在，且 `policy_b22v3b2_m500.onnx` 路径正确；不要用 57/16 的
`deploy.yaml` 直接套。

### 8bis.2 控制链（与 §8 不同）

| 键 / 操作 | 动作 |
|---|---|
| `A` | 工厂站姿起身（200/4 磁带） |
| `B` | 同帧直接接管 → PolicyWalk（腿 55/2、轮 0/2） |
| **推 LY 向前一次（>0.2）** | **锁存固定 vx=0.30 m/s**，松杆**不会停** |
| 行走中 `A` | 刹车 → FixedStand |
| `Y` | FixSquat（趴下） |
| `X` | 急停（Passive）；遥控器 X / 物理急停才是运动急停 |

- **没有摇杆调速**：`stair20` 分支不是速度映射，`LY` 只用于第一次触发锁存；`vy/wz` 被锁定为 0。
- 发布端 B 周期默认设计为 40 s，本脚本改为 **8 s walk cap**（爬升约 3.6–3.8 s，8 s 后自动 Brake）。
  日志里可能仍打印 “bounded stairs 40s cap”，那是**旧文案**；以代码/实际行为 8 s 为准，别误以为有 40 s。
- 到平台必须**人工按 A 刹车或 Y 趴下**；8 s 只是兜底，不是自动平台检测。
- 该 ONNX 是 **command-blind**：`masked_channels=18`，不要把它当 `vx/vy/wz` 跟踪策略，也不要用它验证平地转向。

### 8bis.3 实机首测记录（2026-12-12）

两次都是独立树、预检通过、现场遥控器控制；**两次 publisher 都以 rc=1 故障退出，未记录到爬楼成功**：

| 会话 | 现场结果 | publisher 关键日志 |
|---|---|---|
| `20261212-192752_b22v3b2` | 约 8 s 触发刹车兜底；`STARTUP FAULT: FOC acknowledgement timeout/loss; 10479 frames sent` | `Publisher fault; stop.` |
| `20261212-193314_b22v3b2` | 约 6.4 s 按 `X` -> `EmergencyDamping`；`STARTUP FAULT: FOC acknowledgement timeout/loss; 8621 frames sent` | `Publisher fault; stop.` |

- **教训**：`FOC acknowledgement timeout/loss` 是故障，不是“正常结束”；出现后不要当成测试通过，
  不要无脑重试；保留 `session.log / publisher.log / low_capture_fast.log / low_protection.log`，
  先查 FOC/供电/总线/固件状态。首测前把“首次 FOC ack 可能失败”写进现场风险。
- 预检显示 `LowState ~1031 pkts/s`、`16-axis modes={0}`、`fsm=ai_damping`；运动后控制权仍保持释放；
  恢复原厂必须手动 `motion-select <NIC> ai`（会让狗起立，另行确认）。
- 日志归档：P3 `/home/robot/as2w-work-20261209/curriculum-official/evidence/field_20261212/b22v3b2_m500/`；
  本机 `04-部署/as2w-b22v3b2-m500-20261212/launcher/logs/field_sessions/`。

### 8bis.4 膝/关节限位（必须单独看）

- B22 爬楼模型 calf 关节范围 **[-2.7677, -0.8133] rad**；多次 rollout 的 `min_calf` 到
  **-2.87 ~ -2.88 rad**（如 FLREC 250: `-2.874`），已超过下限约 0.11 rad → 膝过度折叠/自碰风险。
- **不要**用 `knee_x ≤ hip_x` 当部署约束：爬楼时 `knee_x ≈ hip_x + L_thigh·sin(q_thigh)`，官方
  `q_thigh≈+0.6~1.4`，膝盖本来就在 hip 前方；硬限 `knee_x≤hip_x` 等于禁止抬膝。
- 要限的是 **calf 下限**（如 `q_calf ≥ -2.70`，留余量）和 **knee–thigh 最小距离**；左右对称限，
  不能只限 FL。
- 这是运行时合同变更：按 §1.2 必须新 policy_id、重跑 MuJoCo/验收；不能把 clamp 直接套在旧 ckpt 上
  然后复用旧结论。部署端只能限目标，不能阻止已发生的物理碰撞；急停/物理限位仍是最后防线。

### 8bis.5 楼梯一键启动器

- 本机目录：`04-部署/as2w-b22v3b2-m500-20261212/launcher/`；
  推荐入口 **`start_b22v3b2.cmd`**（ASCII 名称、ASCII 内容、CRLF）。
- `start_b22v3b2.cmd` 双击 = 预检；`start_b22v3b2.cmd -go` = 运动会话（需 `-ConfirmMotion` + 输入 `GO`）。
- 旧中文名 `一键启动-B22v3B2.cmd` 曾因 **内容里的中文路径被写坏成 `????` + LF**，报
  `'nvenience' 不是内部或外部命令 / 系统找不到指定路径`；已改成只调用 ASCII
  `launcher\start_b22v3b2.cmd`。今后 `.cmd` **内容不要写中文路径**，文件名可以中文。
- 远端脚本：`tools/run_b22v3b2_field_session.sh`；默认只预检，`-go` 才 ReleaseMode。
- 日志回拉：`session.log / publisher.log / low_capture_fast.log / low_protection.log`。

## 9. 故障速查（本次真实踩过的坑）

| 现象 | 根因 / 处理 |
|---|---|
| `hdc.exe` 退出 `-1073741515` | 缺 `libusb_shared.dll`，用 `kit\hdc\` 完整目录 |
| `hdc list targets` 空但设备管理器有 HDC Device | hdc 服务没起/旧服务问题；`hdc kill`/`start`，必要时从 kit 目录启动；`tconn 192.168.10.180:8710` 试 WiFi |
| hdc shell 报 `.hdc.cache.log operation not permitted` | 换 kit 的 hdc 可绕过；不要把 hdc 复制到别的目录单独跑 |
| 设备 `/root/...` 说找不到 | 那是鸿蒙宿主；Ubuntu 文件在 `/data/ubuntu_in_hm/ubuntu_rootfs/root/...`，用 `cpro_ubuntu.sh` 进 |
| `LowState not flowing (0 pkts/s)` | 机器人没上电 / 网线没插对 / 子网地址丢了；查 `ip -4 -br a`、`ping 192.168.123.161` |
| 网口变了（eth0↔eth1） | 用 `cat /sys/class/net/<if>/carrier` 选有载波的；`AS2W_ROBOT_NIC=<if> cpro_host_net.sh apply`；DDS NIC 同改 |
| `eth0 DOWN` 但有 IP | 无载波：网线插到另一口或机器人端没接；`eth1` 有 `LOWER_UP` 就用 eth1 |
| 预检过、`-go` 后 `Aborted: confirmation not given` | publisher 的 stdin `GO` 没喂；会话脚本用 `printf 'GO\n' | $BIN ...`，launcher 先传 `--confirm-motion` |
| 会话退出码 1 但没 FATAL | hdc 不透传退出码/内层 Abort；看 `publisher.log` 最后一行确认是哪道门 |
| `SelectMode("ai") rc=7002` | 未生效；**不要自动重试**；这是恢复动作，先确认机器人状态与现场同意 |
| shell 命令长时间不返回（ctest/audit 后） | 结果可能已写入日志；用文件重定向 + `timeout`，另开 hdc 或 `file recv` 取日志，别盲等 |
| tar 报 “time stamp in the future” | 设备时钟与 PC 不一致，忽略；Clock skew 警告不影响构建 |
| 脚本 BOM 导致 `#!/usr/bin/env: No such file` | 去掉 BOM、改 LF（Python `open(...,encoding='utf-8')` 重写） |
| 342/16 包编译找不到 `AS2W_POLICY_STAIR20` 分支 | 当前 `/root/as2w_deploy` 主树已无该分支；从旧快照 `tmp_hs6100_xfer/src` 取 publisher，再注入新控制器 |
| 新旧 `stair20` 控制器校验失败 | model version / vx 校验仍是 0.45–0.55；改成新 policy 版本与 0.20–0.30 |
| `STARTUP FAULT: FOC acknowledgement timeout/loss` | 真实故障，**不是正常结束**；保存四类日志，查 FOC/供电/总线，不要盲重试 |
| 推 LY 后松杆还在走 | `stair20` 是固定命令锁存，不是摇杆调速；到平台按 `A` 刹车 / `Y` 趴下 / `X` 急停 |
| 日志写 “bounded stairs 40s cap” | 旧文案；本部署实际 8 s walk cap（代码/行为为准） |
| `一键启动` 报 `'nvenience'` / 找不到路径 | `.cmd` 内容里的中文路径被编码成 `????`；改用 ASCII `start_b22v3b2.cmd`，`.cmd` 用 ASCII+CRLF |
| 膝盖折叠/`min_calf` 超限 | calf 下限 -2.7677，rollout 到 -2.87~-2.88；不要用 `knee_x≤hip_x`，应限 calf 下限/knee–thigh 距离，且作为新 policy revision |
| `masked_channels=18` | 342/16 导出为 command-blind；`vx/vy/wz` 不跟踪，不能用它做平地速度验证 |
| dr199 `ctest` 报 `No tests were found` | 根 CMake 用 `-DAS2W_DR199=ON`，不是只传 `AS2W_DR199_PUBLISH=ON` |
| dr199 审计没有 `DR199 AUDIT PASS` | 用了 canonical common（无 dr199 分支）；换 vendor `as2w_publish.cpp` `482e7821…` 重编 |
| 后髋 28 Nm“叫”/不转 | 落地接触死点：目标 ±0.15、实际 q≈0；kd 项只占 0.1%，不要加大 kd；候选是目标 q0 / 后髋单独降 kp |
| 2.5 s 前按 A 后姿态/力矩异常 | landing hold 的 DOWN 在 ~2.5 s 完成；2.5 s 前按 A 会截断 55/2 斜坡 |

## 10. 后空翻 dr199 特殊路径（2026-12-12 实战）

> 完整细节见 `references/BACKFLIP_DR199.md`；这里只列与平地 peer 分支不同的地方。

- 独立根 `/root/as2w_dr199_landing_20261212`；二进制 `ec15b66d…`；**canonical `/root/as2w_deploy` 不动**（曾临时安装，随后已恢复原二进制 `13d04824…`/原源码/原 yaml/原脚本）。
- **CMake 两个 option**：根 `CMakeLists.txt` 用 `-DAS2W_DR199=ON` 才会 `add_subdirectory(dr199)`；只传 `-DAS2W_DR199_PUBLISH=ON` 会只编根目标，CTest 报 `No tests were found`。正确：`-DAS2W_DR199=ON -DBUILD_TESTING=ON`。
- **Publisher provenance**：dr199 分支只在 vendor 树 `deploy/robots/as2w/common/as2w_publish.cpp`（`482e7821…`）；canonical `/root/as2w_deploy` 的 common（`61d6129b…`）**没有 dr199 字符串**，不要用它重编，否则 `DR199 AUDIT PASS` 会消失。独立根里要保留 `482e7821…` 的 publisher。
- **补丁行为**：frame 60（1.2 s）landing hold，RAMP 0.8 / HOLD 1.2 / DOWN 0.5；腿 200/4→55/2，轮 0/0.5；`upright>0.97` 进入、`<0.90` 中止；**DOWN 约 2.5 s，2.5 s 前不要按 A**。`dr199_replay.cpp` 关闭 landing hold 保留旧 120 帧 tape parity；landing 由 `dr199_landing_test.cpp` 单独测。
- **验收**：`ctest -R dr199` 的 `dr199-startup-audit`/`dr199-replay-parity` 2/2；`dr199_landing_test`；offline audit 的 `HIP FRAME sign=1`/`FACTORY-STAND`/`DR199 AUDIT PASS`/`AUDIT PASS`；dry-run steps 1–4（机器人 prone、mode_machine=2、已 released、16 轴 mode=0）。
- **现场结果**：`20261212-175412_dr199` 后空翻成功；upright 最低 0.988、落地后 0.994–0.996；无 motorstate/warning 故障；7.2 s Y→Brake→FixSquat→Passive。
- **电机分析（重点）**：后髋落地后卡 q≈0（目标 ±0.15、tau +26/−28 Nm、tau 标准差 0.15/0.37 Nm）；同一目标在 A 站能到 ±0.13、tau 3–4 Nm ⇒ **接触/机械死点，不是 hip sign/kp/kd**。slot11 小腿 1.04 s **97.6 Nm / −17.44 rad/s**，landing hold 1.2 s 才接管（晚 0.16 s）。**不是 kp/kd 极限环，不要全局加大 kd；降 kd 对 28 Nm 静态卡滞只占 0.1%，还会减少小腿阻尼**。要更软：降 kp / 后髋目标 q0 / 触地前 ~0.95–1.0 s 预阻尼；8 ms 延迟用悬空阶跃实测。
- **编码坑**：launcher `.ps1` 必须 **UTF-8 BOM**；CPRO 的 `.sh` 必须 **无 BOM、LF**（本次 Python 写回变 CRLF 导致 `$'\r': command not found`）。一键启动器直接复用 `04-部署/as2w-dr199-landing-20261212/launcher/` 模板。
- **文档**：`04-部署/后空翻落地转站姿-20261207/CPRO_BUILD_20261212.md`（构建/安装/dry-run）、`.../后空翻成功-电机曲线分析-20261212.md`（电机曲线/根因）、`04-部署/dr199/README_PATCH.md`（补丁）、`04-部署/as2w-dr199-landing-20261212/launcher/README-操作.md`（一键启动）。

## 11. 参考（仓库内权威文件）

- 本 skill 检查单：`references/CHECKLIST.md`
- **后空翻 dr199 专用参考**：`references/BACKFLIP_DR199.md`
- **楼梯 climb-only 专用参考**：`references/STAIR_B22V3B2.md`
- `AGENTS.md`（红线/髋符号/验收层级）、`04-部署/README.md`（上机红线）
- `04-部署/上机前三步核查单-f35s44-A1A2-20261203.md`
- `04-部署/硬件合同与映射/hardware_contract.md`
- 本次记录：`04-部署/as2w-quiet-r-20261214/README.md`、
  `04-部署/as2w-quiet-r-20261214/evidence/`
- 上一版：`04-部署/as2w-quiet-flat-20261210/deployment-evidence-20261212/README.md`
- 模板：`04-部署/as2w-quiet-r-20261214/launcher/`、`.../deploy-tree-quiet_acq_r/`
- **楼梯 climb-only 部署**：`04-部署/as2w-b22v3b2-m500-20261212/README-部署说明.md`
- **楼梯 launcher**：`04-部署/as2w-b22v3b2-m500-20261212/launcher/README-操作.md`、
  `.../launcher/start_b22v3b2.cmd`
- **楼梯交付包**：`04-部署/交付包/AS2W_B22V3B2_M500_REALCOURSE_CLIMBONLY_20261212/README_FIRST.md`
- **楼梯现场日志**：`04-部署/as2w-b22v3b2-m500-20261212/launcher/logs/field_sessions/20261212-192752_b22v3b2/`
  与 `.../20261212-193314_b22v3b2/`
