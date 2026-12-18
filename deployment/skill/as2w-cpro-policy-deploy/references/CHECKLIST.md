# 部署/首测检查单（as2w-cpro-policy-deploy）

## A. 收包（每次新包）

- [ ] tar SHA256 与交付说明一致
- [ ] `python -X utf8 tools/verify_package.py <pkg>` → `PACKAGE_SHA_OK`
- [ ] ONNX 维度 57→16、`model_version` 与 MANIFEST/controller 一致
- [ ] `deploy.yaml` 契约：站姿/增益/scale/shaper/跌倒/超时/包线 逐项与基线一致
- [ ] 检查 MANIFEST 引用的证据文件是否存在、`binary_sha256` 与 `*.sha` 是否一致
- [ ] C++ parity 的身份是否真是本 policy（不是 fsall16_kd1 / 旧 revision）
- [ ] 不一致项写入部署记录；**不直接采信交付方 C++ 证据**

## B. 独立部署（不改旧策略）

- [ ] 新 policy 子目录 + 新根 CMake option + 新 target
- [ ] `as2w_publish.cpp` 新增本 policy 分支（include/namespace/包线 expect/AUDIT 行/限时）
- [ ] 旧策略分支、`fsall16_kd1`、`/root/as2w_deploy` 未改
- [ ] CPRO 新树 `/root/<policy>_<date>`、新 build `build-<policy>`
- [ ] 不带 `__pycache__`、不带旧二进制

## C. CPRO 验证

- [ ] `hdc list targets -v` → `0123456789ABCDEF USB Connected`
- [ ] 网口：`cat /sys/class/net/eth0|eth1/carrier` 选有载波的；apply 子网并 ping 通
- [ ] configure/build 100%
- [ ] `ctest -R <policy>` 1/1 Passed
- [ ] `--offline-audit`：`HIP FRAME sign=1`、`FACTORY-STAND PASS`、`AS2W_<POLICY> AUDIT PASS`、`AUDIT PASS`
- [ ] replay 两条 tape：obs/act/tgt max|d| < 1e-5，`TAPE_PARITY PASS`
- [ ] 记录二进制/ONNX/yaml/map SHA256 到 evidence

## D. 预检（双击，不 `-go`）

- [ ] 网络预检选中正确 NIC，ping 3/3
- [ ] `LowState ~1 kHz`、`mode_machine=2`
- [ ] `CheckMode rc=0 name=ai`
- [ ] `fsm=ai_damping`（趴下）
- [ ] dry-run：`PASS (no ReleaseMode, no LowCmd, no motion)`
- [ ] 机器人实况：已趴下、场地清空、物理急停在手

## E. 运动会话（需当次明确同意）

- [ ] 已说明将执行：ReleaseMode → 唤醒 → 等 A 起身
- [ ] 现场人员当次同意
- [ ] 输入 `GO`；看到 `ReleaseMode rc=0`、`name=` 空、`modes={0}`、`Passive ready`
- [ ] 首场只做 `A → Y`
- [ ] 第二场 `A → B` 小杆量；`Y` 正常趴下；`X` 急停可用
- [ ] 结束后控制权保持释放；若要恢复原厂，另行确认 `motion-select <NIC> ai`（会让狗起立）

## F. 归档

- [ ] `launcher/logs/field_sessions/<时间>_<policy>/` 日志回拉
- [ ] 记录：包 SHA、ONNX SHA、二进制 SHA、map SHA、审计行、replay 结果、现场行为、异常
- [ ] 结论写进 `04-部署/<project>/.../README.md` 或 evidence

## G. 后空翻 dr199 专用（2026-12-12 实战）

- [ ] 独立根 `/root/as2w_dr199_landing_20261212`；canonical `/root/as2w_deploy` 未改（二进制 `13d04824…`/原源码）
- [ ] publisher 是 vendor `482e7821…`（含 dr199 分支），不是 canonical `61d6129b…`
- [ ] CMake 用 `-DAS2W_DR199=ON -DBUILD_TESTING=ON`；`ctest -R dr199` 2/2 pass
- [ ] `dr199_landing_test` all checks passed；audit `DR199 AUDIT PASS`
- [ ] 一键启动器集成在 `04-部署/as2w-dr199-landing-20261212/launcher/`；双击预检、`-go` 需 `GO`
- [ ] 现场：A 起身确认 → B 后空翻；**2.5 s 前不按 A**（landing hold DOWN 约 2.5 s）
- [ ] 记录 upright、后髋 q/tau、小腿 slot11 tau/dq、wheel dq/tau
- [ ] 后髋落地后 q≈0、tau 26–29 Nm：先查接触/机械，不要加大 kd；候选目标 q0/后髋单独降 kp
- [ ] 小腿 1.04 s 97.6 Nm/−17.44 rad/s：查电机，后续考虑 0.95–1.0 s 预阻尼
- [ ] 8 ms 延迟用悬空 0.02 rad 阶跃实测；不要用降 kd 硬换时间常数

## H. 342/16 楼梯包（climb-only，额外检查）

- [ ] 包是 **B22v3-B2 m500 climb-only**，不是 full READY；边界=直线 4 级 17/15/15/13，平台后/侧移/转向/倒车/下坡/官方姿态均未过
- [ ] 收包后确认 ONNX 342 obs（57×6）、16 act；ONNX SHA `4cbca032…`；ckpt SHA `d6440b26…`（如为同包）
- [ ] 没有用当前 `/root/as2w_deploy` 的 publisher 硬编 342/16；是从含 `AS2W_POLICY_STAIR20` 的旧快照构建
- [ ] 新控制器 model version 改为本 policy；`vx_limit/command_vx` 0.20–0.30（本次 0.30）；`vy=wz=0`；namespace 收尾已改
- [ ] `models/b22v3b2/deploy.yaml` 存在；`--offline-audit` 含 `HIP FRAME sign=1`、`FACTORY-STAND AUDIT PASS`、`STAIR20 AUDIT PASS`、`AUDIT PASS`
- [ ] 独立树 `/root/b22v3b2_deploy_20261212` + `build-b22v3b2`；原 `/root/as2w_deploy` 未改
- [ ] 明确：B 周期实际 **8 s**（日志旧文案可能写 40 s）；无平台自动检测，到平台人工 A/Y
- [ ] `.cmd` 内容为 ASCII+CRLF；用 `start_b22v3b2.cmd`（中文文件名/内容曾导致 `????`/路径错误）
- [ ] 预检：`ai_damping`、`LowState ~1 kHz`、`modes={0}`；通过后才可申请运动会话
- [ ] 现场明确：publisher 可能 `FOC acknowledgement timeout/loss`；这是故障不是通过；失败保存日志、不盲重试
- [ ] 膝安全：calf 下限 -2.7677，rollout 的 `min_calf` 可能到 -2.87~-2.88；不要用 `knee_x≤hip_x`；限制方案必须新 policy_id + 重验
- [ ] 运动后控制权保持释放；恢复原厂 `motion-select <NIC> ai`（会起立）另行确认
