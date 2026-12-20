# KAOLA 冬学期考核项目（SO-ARM101 Pro）

> **当前分支 `codex/task2-sim`** · Task 2 MuJoCo 离线仿真与物理验证平台

本树用 SO-ARM101 Pro 从臂模型、腕部 USB 相机和外置 Gemini 305 的标定数据，复现蓝块追抓与向绿块叠放的过程。P1 检查坐标、双相机视野和轨迹碰撞，P2 对照历史实拍，检查夹持、转运和释放。

- **接续实验**　先读[仿真记录文首摘要](docs/Task2离线仿真方案与验证记录.md)，再看[现场待办与验收](docs/Task2离线仿真方案与验证记录.md#sim-handoff)。软件测试通过不能证明实机叠放达标。
- **查脚本与数据**　见[仿真模块指南](task2_visual_servoing/README.md)，包括校核命令、报告字段、回放素材与退出码。

## 从仿真工作树开始

以下命令在 WSL2 Ubuntu 中运行，无需连接相机或串口。只读复用相邻工作树的 Python 3.12 环境，从当前目录加载代码。若目录布局不同，将 `PY` 指向装有 [requirements-arm.txt](requirements-arm.txt) 依赖的解释器（含 OpenCV、NumPy、SciPy 和 MuJoCo 3.3.7）。

```bash
cd ~/projects/kaola-winter-task2-sim
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PY=../kaola-winter/.venv-arm/bin/python
"$PY" -B -E -m unittest \
  task2_visual_servoing.tests.test_mujoco_geometry \
  task2_visual_servoing.tests.test_low_view \
  task2_visual_servoing.tests.test_mujoco_timing \
  task2_visual_servoing.tests.test_servo_response
```

这四组测试覆盖几何对齐、低位遮挡、双流时序和五轴响应。先看末尾的 `OK`、失败数和跳过数。缺少 MuJoCo、本地空爪采集或 P0 历史提交时，部分用例会跳过，详见[复现条件](task2_visual_servoing/README.md#sim-inputs)。

## 分支与文档归属

| 分支 | 职责 | 从本树查阅 |
| --- | --- | --- |
| `main` | Task 1 单臂抓放 | `git show main:docs/项目设备与当前方案.md` |
| `task2` | Task 2 实机、P0 控制与时序 | `git show task2:docs/Task2视觉伺服与深度感知规划.md` |
| **`codex/task2-sim`** | Task 2 离线建模、回放与验证 | [仿真记录](docs/Task2离线仿真方案与验证记录.md) |
| `task3` | Task 3 主从臂双视角模仿学习 | `git show task3:task3/README.md`、`git show task3:task3/实机验收.md` |

本树中的实机规划、手册、腕部时序记录仅保留历史快照。核对实机进度时先取 `task2` 的最新提交摘要，再按目录查阅对应章节。

```bash
git show task2:docs/Task2视觉伺服与深度感知规划.md | sed -n '1,/^---$/p'
git show task2:docs/Task2实机调试与协作学习手册.md | head -60
git show task2:docs/Task2腕部时序与缓降对照.md | head -60
```

历史文档中的部分 `outputs/` 链接依赖原机采集。若本树缺少文件，可在 `~/projects/kaola-winter/` 下按相同相对路径只读查找。新报告写入独立目录，避免覆盖原始素材。

## 基线与协作

- Task 1 的 `src/`、`config/` 及 [SO-101 模型](models/so101/README.md)只读复用。[MuJoCo 原场景](models/so101/mujoco/README.md)供查看基线，Task 2 的双块双相机场景由 [sim/scene.py](task2_visual_servoing/sim/scene.py) 构建。
- [Gemini 305 标定基线与工程铁律](docs/Gemini305标定基线与工程铁律.md)记录分辨率、视差校正和标定约束。[AGENTS.md](AGENTS.md)说明工作树分工、项目记忆与提交规范。
- [stage2_imitation](stage2_imitation/README.md) 是早期单视角示教原型，已归档。
