# Task 1：YOLO11m-Seg 分割 + 抗遮挡 6D 视觉方案使用说明

本方案专为 **Task 1 单腕部 USB RGB 相机**设计，用「`YOLO11m-Seg` 实例分割 + 在线未知杂物遮挡掩膜 + 大基线双视角 6D 轮廓渲染对齐」替代脆弱的 HSV 阈值与对称角点三角测量。

## 1. 环境现状（已完成）

统一使用项目主环境 `.venv-arm`（已升级为 RTX 5060 CUDA 12.8 推理与训练一体环境）：
- `torch==2.10.0+cu128`、`torchvision==0.25.0+cu128`（`torch.cuda.is_available() == True`）
- `ultralytics-opencv-headless==8.4.227`
- `lerobot==0.4.4`、`mujoco==3.3.7`、`scipy`、`opencv-python-headless`

如需在另一台机器复现，按以下顺序安装：
```bash
.venv-arm/bin/python -m pip install -r requirements-arm.txt
.venv-arm/bin/python -m pip install --force-reinstall torch==2.10.0 torchvision==0.25.0 --index-url https://download.pytorch.org/whl/cu128
.venv-arm/bin/python -m pip install -r requirements-seg.txt --no-deps
```

## 2. 零训练立即可用（新版抗遮挡 6D 几何 + 大基线视角）

即使暂未标注和训练 `YOLO11m-Seg`，新版视觉后端（Z-buffer 粉框互遮挡 + 在线未知杂物 Don't-Care 掩膜 + 自由边界距离场 + 内部棱线梯度 + 20°–32° 大基线第二视角）**已直接生效**：

```bash
# 1) 自由 6D 模式（支持平放、垫高、一边搭在粉框上斜放、绿色等异色杂物局部遮挡）
./scripts/task1-so101-save measure          # 先只测位不动爪，检查高度与倾角
./scripts/task1-so101-save                  # 完整闭环抓放

# 2) 平放桌面极速模式（跳过第二视角，直接单帧定高 + 悬停近景精修）
./scripts/task1-so101-save run --single-view
```

## 3. 标注与训练 `YOLO11m-Seg`（进一步抗光照、反光与复杂遮挡）

### 第 1 步：整理标注目录与补拍样本
```bash
PYTHONPATH=src .venv-arm/bin/python src/run_seg.py prepare
```
命令会自动从 `outputs/task1-so101-runs/` 导入原图到 `outputs/yolo-seg/dataset/images/`，并打印 Windows 路径。

如需补拍**蓝块搭粉框斜放**或**绿色杂物局部遮挡**样本，把机械臂停在观察位后执行（可多换摆放与遮挡位置）：
```bash
PYTHONPATH=src .venv-arm/bin/python src/run_seg.py capture --group tilted-01
PYTHONPATH=src .venv-arm/bin/python src/run_seg.py capture --group occlude-green-01
```

### 第 2 步：在 Windows X-AnyLabeling 中标注（推荐开内置 SAM）
1. 按 `Ctrl+U` 打开 `prepare` 打印的 `\\wsl.localhost\...\outputs\yolo-seg\dataset\images` 目录。
2. 用 **Polygon（或内置 SAM 点选生成多边形）** 标注 3 个类别，保存同名 `.json` 到原图旁边：
   - `blue_cube`：蓝色目标方块（**不要标蓝色夹爪**）
   - `pink_frame`：粉色抓取框
   - `orange_frame`：橙色目标框
   - 绿色等任意杂物不需要标注（后端通过在线桌面背景差自动屏蔽）。
3. **无任何角点编号与 `group_id` 要求**；被绿块或框壁挡住的部分只标可见区域即可。

### 第 3 步：RTX 5060 GPU 训练 `YOLO11m-Seg`
```bash
PYTHONPATH=src .venv-arm/bin/python src/run_seg.py train \
  --model yolo11m-seg.pt \
  --epochs 100 \
  --imgsz 1280 \
  --batch 4 \
  --synth-occlude 2 \
  --test-group run-20261206-141003-QOcMAA
```
- `--synth-occlude 2` 会自动为每张训练图额外合成 2 张带**随机异色（绿/黄/红/白/黑）杂物遮挡 12%–36%** 的增强样本并同步裁切多边形标注。
- 训练完成后会打印最佳权重路径（默认 `outputs/yolo-seg/training/task1-seg/weights/best.pt`）。

### 第 4 步：离线回放验收 & 接入实机
```bash
# 离线回放历史失败日志对比效果
PYTHONPATH=src .venv-arm/bin/python src/run_seg.py replay \
  outputs/task1-so101-runs/run-20261206-141003-QOcMAA \
  --seg-weights outputs/yolo-seg/training/task1-seg/weights/best.pt \
  --expected-height-mm 40

# 实机测位与闭环抓放启用分割权重（也可直接写入 config/local.json 的 vision.seg_weights）
./scripts/task1-so101-save measure --seg-weights outputs/yolo-seg/training/task1-seg/weights/best.pt
./scripts/task1-so101-save --seg-weights outputs/yolo-seg/training/task1-seg/weights/best.pt
```
