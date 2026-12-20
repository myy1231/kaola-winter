# KAOLA 冬学期考核项目（SO-ARM101 Pro）

> **当前分支**：`task2` — Task 2 实机与 P0 双流派视觉伺服与 RGB-D 深度感知（独立模块位于 [task2_visual_servoing/](task2_visual_servoing/README.md)）。

本项目围绕 Seeed Studio **SO-ARM101 Pro** 主从臂套件，在 **Windows + WSL2 Ubuntu** 环境下分三阶段推进桌面机械臂抓取、视觉伺服叠放与双视角模仿学习。

## 硬件与运行环境

- **机械臂**：SO-ARM101 Pro 蓝色从臂（全阶段）与灰色主臂（仅 Task 3 遥操作示教）
- **视觉传感器**：
  - 刚性固定于从臂第 5 轴（`wrist_roll`）夹爪主体的腕部 USB 相机（开合夹爪时相机不动，Windows DirectShow 取流）
  - 外置 **Orbbec Gemini 305** RGB-D 深度相机（`usbipd-win` 挂载至 WSL2）
- **Python 环境**：
  - `.venv-arm`：实机控制、视觉感知、PyTorch / YOLO-Seg / LeRobot 0.4.4 / `pyorbbecsdk` 主环境
  - `.venv-mujoco`：可选 MuJoCo 3.3.7 离线运动学与碰撞可视化环境（实机控制不依赖 MuJoCo）

## 分支与 Worktree 分工

各阶段任务按独立分支与独立目录推进，**Task 2 与 Task 3 严禁修改 Task 1 基线代码（`src/`）与配置（`config/local.json`）**。

| 分支 | 推荐工作树 | 任务定位 | 核心入口 / 权威文档 |
| --- | --- | --- | --- |
| `main` | — | **Task 1**：单臂几何抓取（粉框蓝块 → 橙框桌面，已闭环） | `src/run_pick_place.py`、`scripts/task1-so101-save`、[项目设备与当前方案](docs/项目设备与当前方案.md) |
| `task2`（当前） | `~/projects/kaola-winter` | **Task 2 实机与 P0**：M2.1 腕部 IBVS 追抓 + M2.2 外置 RGB-D PBVS 叠放 | [task2_visual_servoing/README.md](task2_visual_servoing/README.md)、[Task2 规划](docs/Task2视觉伺服与深度感知规划.md)、[实机手册](docs/Task2实机调试与协作学习手册.md)、[腕部时序对照](docs/Task2腕部时序与缓降对照.md) |
| `codex/task2-sim` | `~/projects/kaola-winter-task2-sim` | **Task 2 仿真平台**：独立 MuJoCo 对齐、双块双相机场景与离线物理验证 | `git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md` |
| `task3` | `~/projects/kaola-winter-task3` | **Task 3**：双视角主从臂模仿学习（ACT + ResNet50 / DINOv2 对照） | `git show task3:task3/README.md`、`git show task3:task3/实机验收.md` |

## 当前分支（`task2`）快速上手

```bash
# 激活主环境
source .venv-arm/bin/activate

# 运行 Task 2 离线单元测试（不连接硬件）
python -m unittest discover -s task2_visual_servoing/tests -v

# 实机常用只读自检（自动保存日志与启动平面采样）
scripts/task2-so101-save check --plane-only
scripts/task2-so101-save observe 180
```

详细模块结构、仿真/回放命令及实机联调步骤见 [task2_visual_servoing/README.md](task2_visual_servoing/README.md) 与 [Task2 实机调试与协作学习手册](docs/Task2实机调试与协作学习手册.md)。

## 关键目录与共性参考

- [task2_visual_servoing/](task2_visual_servoing/README.md)：Task 2 独立视觉伺服与 RGB-D 叠放代码、配置与单测
- [models/so101/](models/so101/README.md) 与 [models/so101/mujoco/](models/so101/mujoco/README.md)：SO-101 URDF 与 Task 1 只读 MuJoCo 基线模型
- [docs/Gemini305标定基线与工程铁律.md](docs/Gemini305标定基线与工程铁律.md)：2026-12-11 重固机位封板参数、分档视差校正与 AE/AWB 规范
- [stage2_imitation/](stage2_imitation/README.md)：早期单视角模仿学习原型（已归档仅供复用参考，正式 Task 3 见 `task3` 分支）
- [AGENTS.md](AGENTS.md)：AI 协作规范、新会话记忆恢复表与 Gemini 305 硬约束速查
