# quiet_acq_r 部署准备（2026-12-14）

> 状态：**CPRO 构建/CTest/离线审计/两条 parity tape 复验全部通过；运动未放行（DRY_RUN_ONLY）。**
> 包仍是 `DRY_RUN_ONLY`、`motion_gate=closed`；本次只做部署准备，不发运动命令。

## 1. 收包验收

| 项 | 结果 |
|---|---|
| 包 | `delivery/deploy_quiet_acq_r_20261212_DRY_RUN_ONLY.tar.gz` |
| tar SHA256 | `8bbd904180fdfbcba07e9b8c65ce0680d9688e678b7b25840adb7a3a9b320f0d`（与交付说明一致） |
| 大小 | 3,384,584 B（3.38 MB） |
| `tools/verify_package.py` | **`PACKAGE_SHA_OK`**（44 文件全部 OK） |
| ONNX | `87feb34e9dde6fbaea4f299c21abe0bfe1160ee210b82e43d5654bb93c3ac7b4`，57→16 |
| model_version | `as2w-quiet-acoustic-r-20261212` |
| 契约 | 与 `quiet_acq_b` / `fsall16_kd1` 一致：57 obs / 16 act、by-type 关节序、内八站姿、腿 55/2、轮 0/1、scale 0.125/0.25/5.0、shaper 4/3/6、跌倒 −0.52、遥控超时 200 ms |
| 包线 | **0.8 / 0.45 / 0.8**（未放宽） |
| 包状态 | `DRY_RUN_ONLY`，`motion_gate=closed`，离线链 `offline_chain=complete` |

## 2. 部署集成（独立，不影响 B / fsall16）

- 以 `quiet_acq_b` 的独立树为基座，**新增 peer 策略 `quiet_acq_r`**：
  - `deploy/robots/as2w/quiet_acq_r/`（controller / replay / CMake，由 quiet_acq_b 克隆改名）
  - `models/quiet_acq_r/{deploy.yaml, policy.onnx}`（包内原文件）
  - 根 CMake 新增 `AS2W_QUIET_ACQ_R`；publisher 新增 `AS2W_POLICY_QUIET_ACQ_R` 分支 + 包线断言 + AUDIT 行
  - `quiet_acq_b` 分支一字未改；fsall16_kd1 不在本树内
- 继承 2026-12-12 的限时修订：**60 s / 180 s 上限已去掉，仅 30 min 兜底**（`QUIET_ACQ_B/R` 共用分支）。
- CPRO 侧将使用**全新目录**：
  - 部署树 `/root/quiet_acq_r_20261214`
  - 构建目录 `/root/quiet_acq_r_20261214/build-quiet_acq_r`
  - 不碰 `/root/quiet_flat_20261212`（quiet_acq_b）与 `/root/as2w_deploy`（fsall16）

本机入口：`launcher/一键启动-quiet_acq_r.cmd`（双击=预检，`-go`=运动会话）。

## 3. 包内发现的不一致（已记录，部署方自行重验）

1. `MANIFEST.json` 引用的 4 个证据文件**不存在**：
   `evidence/cpp_parity_build.log`、`cpp_parity_replay.log`、`cpp_parity_source_delta.diff`、`acoustic_bar.png`；
   实际文件名为 `CPP_PARITY.md`、`cpp_full_build.log`、`cpp_parity_source_delta.md` 等。
2. `MANIFEST.x86_build.binary_sha256 = 8e364ad9…` 与 `evidence/cpp_full_binary.sha` 的
   `f9873f94…` **不一致**（同一路径两个二进制哈希）。
3. `evidence/CPP_PARITY.md` 写模型身份为 `as2w-quiet-acoustic-e2-20261212`，
   而 `cpp_parity_source_delta.md` 与 `cpp_ctest_audit.log` 是 `...-r-20261212`。
4. 交付方 x86 构建用的是 `fsall16_kd1` 目录/身份（`AS2W_FSALL16_KD1 AUDIT PASS`），
   且审计横幅仍写 `wheels 0/2`（契约是轮 kd=1.0）。因此其 C++ 证据不能直接作为
   `quiet_acq_r` 身份的验收。
5. 包内 `SHA256SUMS.txt` 自身一致（`PACKAGE_SHA_OK`），上述问题不影响权重文件。

## 4. CPRO 验证结果（2026-12-14 已完成）

```bash
# 在 CPRO Ubuntu（cpro_ubuntu.sh）内
cd /root/quiet_acq_r_20261214
cmake -S . -B build-quiet_acq_r -DCMAKE_BUILD_TYPE=Release -DAS2W_QUIET_ACQ_R=ON \
  -DONNXRUNTIME_ROOT=/root/ort122 -DCMAKE_PREFIX_PATH=/root/unitree_sdk2_install
cmake --build build-quiet_acq_r --parallel $(nproc)
ctest --test-dir build-quiet_acq_r -R quiet_acq_r --output-on-failure
# 离线启动审计（身份必须是 AS2W_QUIET_ACQ_R）
./build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_publish \
  models/quiet_acq_r/deploy.yaml config/r152_measured.map \
  --stand t2 --zero-b-trial \
  --stand-trajectory models/factorystand/stand_trajectory_official.csv \
  --stand-gain-transition-seconds 0 --stand-gain-transition-delay 0 --offline-audit
# C++ parity 复验（用交付包的 60 帧站立 + 225 帧运动 tape）
./build-quiet_acq_r/deploy/robots/as2w/quiet_acq_r/as2w_quiet_acq_r_replay \
  models/quiet_acq_r/deploy.yaml config/r152_measured.map <tape.csv>
```

实际结果：构建 100%，`ctest -R quiet_acq_r` 1/1 Passed，离线审计 rc=0，两条 replay 均 PASS；二进制 SHA256 `8a0846001c72483d9b696bd6ed21f54c52cb41abc688d501800f9212d62e3483`（日志见 `evidence/`）。`quiet_acq_b` 与 fsall16 路径未动。

预期：

```
HIP FRAME: map hip sign=1 stored_pose_constants=negated
AS2W_QUIET_ACQ_R AUDIT PASS: ... envelope 0.8/0.45/0.8 ... model_version as2w-quiet-acoustic-r-20261212
AUDIT PASS: ...
```

## 5. 本地归档

| 路径 | 内容 |
|---|---|
| `deploy-tree-quiet_acq_r/tree/` | 冻结部署树（含 quiet_acq_r + quiet_acq_b） |
| `deploy-tree-quiet_acq_r/quiet_r_tree.tar.gz` | 传到 CPRO 的 1.63 MB 树包 |
| `deploy-tree-quiet_acq_r/make_tree_r.py` | 生成脚本 |
| `deploy-tree-quiet_acq_r/tools/run_quiet_acq_r_field_session.sh` | CPRO 会话脚本 |
| `launcher/` | 本机一键启动器（hdc + ps1 + cmd + remote tar/script） |
| `../as2w-quiet-flat-20261210/delivery/deploy_quiet_acq_r_20261212_DRY_RUN_ONLY.tar.gz` | 原交付包 |
| `../as2w-quiet-flat-20261210/delivery/quiet_acq_r_20261212/` | 解包内容 |
