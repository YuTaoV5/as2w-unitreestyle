# 交接包：fsall16_kd1（READY）

- 策略：`fsall16_kd1` / `fsall16_kd1`
- 模型：`policy.onnx`（SHA256 `0a2af185a821c152…`）
- 源码树指纹：`154e017af023e76b…`
- 构建：passed / CTest 1/1 / audit passed
- parity：passed；sim2sim：passed
- 启动工程：`kit/`（deploy.txt 第 1 行 = `fsall16_kd1`）

## 部署方怎么用

1. `python 工具/收包验收.py --pkg <解压目录>`（或先解压再验）；
2. `powershell -File 工具/CPRO部署交接包.ps1 -Plan -Package <本 tar>`；
3. 确认后 `-Apply`；再跑 `kit/启动_USB.cmd` 做 dry-run；
4. 只有 `package_status=READY` 才允许申请运动；`DRY_RUN_ONLY` 只能 dry-run。

## 包内

- `tree/` 完整冻结源码（含本策略）
- `kit/` 启动工程
- `evidence/` 构建/测试/audit/parity/sim2sim 证据
- `MANIFEST.json` / `SHA256SUMS.txt`
