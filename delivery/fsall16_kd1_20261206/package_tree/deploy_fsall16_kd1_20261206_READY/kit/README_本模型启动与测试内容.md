# fsall16_kd1 启动与测试内容（交付方填写）

- 部署名（deploy.txt 第 1 行）：`fsall16_kd1`
- 二进制 SHA256：`5bf5f8497ada203bb65aa4af7d20aecc00908b991945071ea8563b7ff6b36e51`
- 策略源码：`tree/deploy/robots/as2w/fsall16_kd1/`
- 模型：`tree/models/fsall16_kd1/`

## 按键链（必须按实际 FSM 填）

| 键 | 动作 | 门限/超时 |
|---|---|---|
| A | factorystand 起身 200/4 | — |
| B | 门控通过后同帧直切策略 | pose/轮速/upright |
| Y | FixSquat 趴下 | — |
| X | 急停/Passive | — |

## 本模型风险

- 实机 0 次；首场必须按阶梯 dry-run → zero-B → 有界。
- （填：首帧目标阶跃/轮速峰值/已知弱项/未测能力）

## 回滚

把上一个验收二进制/模型放回 CPRO，`ctest -R fsall16_kd1` 后重跑启动工程。
