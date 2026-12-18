# warmstart_kd1 — kd1 平地策略 → HIM warm-start ckpt（2026-12-09）

`model_0.pt` = HIM actor-critic warm start built from the **original** kd1 flat policy
`/home/robot/as2w-flatstep-kd1-orig-20261209/model_6800.pt`
(fsall16_kd1, iter 6800, sha256 `010ce1600a4df19724ccc25fd3f72fd168a00e8d12644860e02cda2ee31d2384`).

| item | value |
|---|---|
| ckpt | `model_0.pt`, 2,311,689 B, sha256 **`db55e2c1027dd96022cbc5f707206f49b57957bc4830d1965f75c7ce081f98b2`** |
| structure | HIM actor 76→512→256→128→16 ELU + std(16); critic 262→512→256→128→1; HIM estimator 342→128→64→19 (fresh random, seed 0) |
| actor | flat 57 columns copied **bit-for-bit**; the 19 new (vel 3 + latent 16) columns are exactly 0 → actor forward is identical on the same 57 frame |
| std | bit-identical transfer (`max|Δ|=0.0`) |
| critic | flat 60-dim critic remapped onto 262 (ang_vel ×4 / dof_vel ×20 / lin_vel ×0.5 to cancel the critic scale differences); disturbance/heights/contact zeroed |
| checks | `warmstart_check.json`: C1 copied columns 0.0, 19 new cols nonzero 0, C2 std 0.0, V2 vel/latent invariance 0.0, V3 critic 5.96e-06 |
| export | `export_iter0/policy.onnx` (342 in → 16 out), sha256 `199206a81d560a6254a290ef56dcf79892f7de35b78b9a24cb3ea9f7eb211984` |
| G3 | `export_iter0/g3_contract_gate.json`: iter0 342 ONNX vs shipped kd1 57 ONNX on 50 random frames = **max|Δ| 0.0** (PASS) |
| contract | `contract_compare_kd1.json`: kd1 env.yaml vs HIM strict frame contract = 12/12 |
| obs table | `obs57_columns_kd1.json`: exact 57-column table |

## NOT a bit-equivalent continuation

estimator is freshly initialised, the 19 actor input columns are new, the HIM observation is
a 6-frame history while robot_lab used a single frame, and the critic layout changed.
Iteration counter restarts at 0. **Do not describe this as continuation of the robot_lab run.**

## Rebuild

```bash
cd /home/robot/as2w-flatstep-kd1-orig-20261209
HIM_RSL_PATH=/home/robot/as2w-l40-migrate-20261209/himloco-go2w/rsl_rl \
 /home/robot/IsaacLab/.venv/bin/python eval/make_warmstart_kd1.py
# --contract-only : re-extract obs57 columns / contract compare only (does not touch the ckpt)
```

Full report: `02-训练/方案与评审/平地kd1基座-迁移与验证-20261209/02-HIM-warmstart与平地验证-kd1.md`.
