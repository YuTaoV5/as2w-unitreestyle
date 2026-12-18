# 后空翻 dr199 实机部署经验（2026-12-12）

> 适用：AS2-W dr199 后空翻（57 obs / 16 act，50 Hz）的**控制器补丁**部署，
> 不是 fsall16 平地策略的 peer 分支。硬红线、收包、独立构建、一键启动器通用规则仍走 SKILL.md §0–§9。

## 1. 部署形态

| 项 | 值 |
|---|---|
| 独立根 | `/root/as2w_dr199_landing_20261212` |
| 二进制 | `build-dr199/deploy/robots/as2w/dr199/as2w_dr199_publish`，SHA `ec15b66de77227d303979f0d28d8dee909e4ecf6b7a99e57478adef5ad4fde20` |
| 本机 launcher | `04-部署/as2w-dr199-landing-20261212/launcher/` |
| 现场记录 | `04-部署/后空翻落地转站姿-20261207/CPRO_BUILD_20261212.md` |
| 电机分析 | `04-部署/后空翻落地转站姿-20261207/后空翻成功-电机曲线分析-20261212.md` |
| 成功会话 | `launcher/logs/field_sessions/20261212-175412_dr199/` |

**不要覆盖** `/root/as2w_deploy`（fsall16/旧 dr199 的 canonical 构建/运行）。
本次曾临时安装到 canonical，随后**已恢复**原二进制 `13d04824…`、原源码 `144c6248…/0a62cd8c…`、
原 yaml `20832f19…`、原 session 脚本 `7ff0af5f…`；最终只保留独立根。

## 2. CMake 的两个坑

根 `CMakeLists.txt` 用的是：

```cmake
option(AS2W_DR199 "Build the DR199 backflip residual candidate controller" OFF)
if(AS2W_DR199)
  add_subdirectory(deploy/robots/as2w/dr199)
endif()
```

而 `dr199/CMakeLists.txt` 内部用 `AS2W_DR199_PUBLISH`（默认 ON）。
**只传 `-DAS2W_DR199_PUBLISH=ON` 不会加 dr199 子目录**，会只编出根目录的
policy/deploy/bench/controller_test，CTest 报 `No tests were found`。

正确：

```bash
cd /root/as2w_dr199_landing_20261212
cmake -S . -B build-dr199 \
  -DAS2W_DR199=ON -DBUILD_TESTING=ON \
  -DONNXRUNTIME_ROOT=/root/ort122 \
  -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install
cmake --build build-dr199 --parallel 2
```

## 3. Publisher 分支的 provenance（最容易踩）

dr199 分支在 **vendor 树的** `deploy/robots/as2w/common/as2w_publish.cpp`
（SHA `482e7821…`，含 `AS2W_POLICY_DR199`、DR199 FSM 分支）。

canonical `/root/as2w_deploy/deploy/robots/as2w/common/as2w_publish.cpp` 在某次 12-11
更新后是 `61d6129b…`，**里面没有 dr199 字符串**。**不要用 canonical common 重编 dr199**，
否则会丢 DR199 分支（audit 的 `DR199 AUDIT PASS` 也不会出现）。
独立根里必须保留 `482e7821…` 的 publisher；CMake 的 `AS2W_POLICY_DR199=1`
来自 `dr199/CMakeLists.txt`，不是 canonical common。

publisher 的 `debug_policy.csv` 的 `sensor_q_16` / 目标数组是 **by-type**
（hips x4, thighs x4, calves x4, wheels x4），不是 controller 的 by-leg 顺序；
做曲线分析时要按 by-type 对齐，否则会出现“后髋误差 0.7 rad”的假象。

## 4. 控制器补丁做了什么

- 文件：`dr199_controller.cpp/.hpp`、`dr199_landing_hold.hpp`、`dr199_replay.cpp`；
- 在 frame **60（1.2 s）**、`upright > 0.97` 时停 tape，进入 landing hold：
  - RAMP 0.8 s：q0 → 官方站姿，腿 **200/4**，轮 **0/0.5**；
  - HOLD 1.2 s：站姿，200/4；
  - DOWN 0.5 s：200/4 → **55/2**，然后冻结站姿；
- `upright < 0.90` 中止到 damping；逐关节目标速率 ≤8 rad/s；
- **DOWN 完成约 2.5 s**（1.2+0.8+1.2+0.5），比原 tape 2.4 s 晚 0.1 s，
  **现场 2.5 s 前不要按 A**；
- `dr199_replay.cpp` 里 `config.landing_hold = false`，保留旧 120 帧 tape parity；
  新增 `dr199_landing_test.cpp` 单独测状态机（入口/200-4/55-2/倾倒/速率）。

## 5. 构建/验收命令

```bash
# 构建后
ctest --test-dir build-dr199 -R dr199 --output-on-failure
# 期望：dr199-startup-audit / dr199-replay-parity 2/2 pass

# landing 状态机单测（不依赖 ORT/yaml）
g++ -std=c++17 -O2 -Wall -Wextra -o landing_test \
  deploy/robots/as2w/dr199/dr199_landing_test.cpp && ./landing_test
# 期望：dr199_landing_hold: all checks passed

# 离线审计
./build-dr199/deploy/robots/as2w/dr199/as2w_dr199_publish \
  models/dr199/deploy.yaml config/r152_measured.map \
  --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 --offline-audit
# 期望：HIP FRAME: map hip sign=1 / FACTORY-STAND AUDIT PASS / DR199 AUDIT PASS / AUDIT PASS
```

审计通过不等于真机通过；`motion_gate` 仍需现场首测后才谈放开。

## 6. 一键启动器

`04-部署/as2w-dr199-landing-20261212/launcher/`：

- `一键启动-dr199-landing.cmd`：**双击 = dry-run**（不同步 ReleaseMode、不启动 publisher）；
- `一键启动-运动会话.cmd`：**双击 = 运动**，会要求输入 `GO`；
- `launch_dr199_landing.ps1`：同步 remote 脚本、检查二进制、跑会话、回拉日志；
- `remote/run_dr199_landing_field_session.sh`、`run_dr199_landing_trial.sh`。

编码/路径坑：

- `.ps1` 必须 **UTF-8 BOM**（Windows PowerShell 5.1 否则中文会让 `&&` 之类被误解析）；
- `.cmd` 用 ASCII + CRLF；
- CPRO 上的 `.sh` 必须 **无 BOM、LF**；本次 0.3 s 编辑后用 Python 写回变成 CRLF，
  `bash` 报 `$'\r': command not found`，用 `write_bytes(s.replace('\r\n','\n').encode())` 修；
- `hdc` 必须带 `libusb_shared.dll`；启动器目录里直接放 `hdc/hdc.exe` + dll。

## 7. 现场结果（2026-12-12 17:54，`20261212-175412_dr199`）

- 后空翻成功；upright 最低 0.988（1.04 s 冲击），落地后 0.994–0.996；
- publisher rc=0，7.2 s 操作员 Y → Brake → FixSquat → Passive；
- 全程 `motorstate_or=0x0`、`warning_or=0x0`；
- **但有两个问题**（详见电机分析报告）：
  1. 后髋在落地后卡在 q≈0：目标 ±0.15、实际 +0.014/−0.001，200/4 持续
     +26/−28 Nm；tau 标准差 0.15/0.37 Nm（无高频振荡）。同一目标在 A 站能到 ±0.13、
     tau 3–4 Nm ⇒ 落地接触/机械死点，不是 hip sign/kp/kd。
  2. slot11 小腿 1.04 s 冲击 **97.6 Nm / −17.44 rad/s**，超额定 90 和 W 门 16.67；
     landing hold 1.2 s 才接管，晚了 0.16 s。

## 8. kp/kd 结论（现场最常问）

- **不是 kp/kd 振荡**：稳态 tau 与实际 PD 估算一致；后髋静态 28 Nm 是 `kp×0.14`，
  dq≈0 时 kd 项只有 0.04–0.08 Nm（0.1–0.3%），降 kd 不会解决卡滞。
- **不要全局加大 kd**：8 ms 延迟下相位裕度更小；小腿冲击时 kd 是刹车，降 kd 反而
  会少 17–35 Nm 阻尼、增加运动。
- FSM 旁证：0.6 s 混合下 kd4 已经和 kd≤2 一样进入接触饱和（pitch 0.423 / z 0.368 /
  upright 0.958），kd6 才恢复（0.155 / 0.408 / 0.995）；kd4/0.3 好是因为目标早 0.3 s 到。
- 想要“更大时间常数/更软”：**降 kp（或 kp+kd 一起）**，不是只降 kd；
  后髋候选：目标 = 实测 q0（≈0）/ kp120/kd4；小腿冲击候选：触地前 ~0.95–1.0 s 预阻尼。
- 8 ms 延迟要用**悬空 0.02 rad 阶跃**实测；必要时目标低通，不靠降 kd 硬换。

## 9. 安全与后续

- 先查后髋/后腿机械、后腿/轮子接触、线束、限位；查小腿电机温度/异响/过流；
- 97.6 Nm / −17.44 rad/s 之后不要连续复飞高冲击落地；
- 任何控制器候选（后髋 q0、单独降 kp、触地前预阻尼）都是**新 revision**：
  独立 build + CTest/audit + 悬空 + 软垫，不能直接改已成功但未验收的二进制；
- 结束保持 released；恢复原厂 `motion-select <NIC> ai` 会让狗起立，需单独确认。
