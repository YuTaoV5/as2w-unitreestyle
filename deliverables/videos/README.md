# MuJoCo 运控能力视频（静音平地 lane）

全部由 `eval/mujoco_video.py` 生成，跑的是与报告里所有数字**同一套** MuJoCo 严格资产
（腿 kp55/kd2、轮 kp0/kd1、servo、策略 50 Hz / 物理 200 Hz、平地 μ=0.55）。
左上角四行是**在线实测**：命令 / 实际输出 / 着地轮数 / 最大抬腿高度。

| 文件 | 内容 | 时长 |
|---|---|---|
| `reel_baseline.mp4` | 基线 `model_6800`：站立 → 前进 0.5 → 转向 0.5 → 横移 0.4 | 11 s |
| `reel_quiet_v2_it7100.mp4` | 静音档：同样四段 | 11 s |
| `reel_slow_v3_it7599.mp4` | 低速不抬腿档：站立 → 0.15 前进 → 0.12 转向 → 0.06 横移 | 11 s |
| `compare_forward.mp4` | 前进 0.5 m/s：基线 vs 静音档 | 5 s |
| `compare_turn.mp4` | 转向 0.5 rad/s：基线 vs 静音档 | 5 s |
| `compare_turn_3way.mp4` | 转向 0.5 rad/s：基线 vs 静音档 vs 对照(奖励不变再训) | 5 s |
| `compare_lateral.mp4` | 横向 0.4 m/s：基线 vs 静音档（抬腿/砸地差别最明显） | 5 s |
| `compare_slow_forward.mp4` | 0.15 m/s：基线 vs 低速档（两者都是 0 抬腿） | 5 s |
| `compare_slow_turn.mp4` | 0.12 rad/s：基线 vs 低速档（**两者都不转**，见报告 §12） | 6 s |
| `reel_acoustic_acq_b.mp4` | **声学档（A+B）**：站立 → 前进 → 转向 → 横移 | 11 s |
| `compare_acoustic_lateral.mp4` | 横向 0.4：基线 vs 声学档（抬轮 48 %→37 %、落地力 564→237 N） | 5 s |
| `compare_acoustic_turn.mp4` | 转向 0.5：基线 vs 声学档（抬轮 26 %→18 %） | 5 s |
| `reel_quiet_acq_r.mp4` | **当前交付权重 R**（纹波加权）：站立 → 前进 → 转向 → 横移 | 11 s |
| `compare_r_lateral.mp4` | 横向 0.4：基线 vs R | 5 s |
| `compare_r_vs_e2_turn.mp4` | 转向 0.5：E2 vs R（R 的扭矩纹波更低 → 更静） | 5 s |

看视频的建议顺序：先 `compare_lateral`（静音档的抬腿与落地明显更小），
再 `compare_turn_3way`（对照那一格转向时抬腿/落地更凶），最后 `reel_slow`（低速直行完全贴地）。

重新生成：`bash eval/make_videos.sh`（约 60 s）。
