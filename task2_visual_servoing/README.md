# Task 2 · 双流派视觉伺服与 RGB-D 深度感知（`task2_visual_servoing`）

本目录是 Task 2 的独立实现模块（所在分支：`task2`），基于 **SO-ARM101 Pro 从臂 + 腕部 USB 相机 + 外置 Orbbec Gemini 305 深度相机**（不启用主臂），采用两段闭环架构：

- **M2.1（Eye-in-Hand IBVS 追抓）**　Gemini 305 启动时用 D2C 测桌高。蓝块平放，中心高度由桌高与半边长确定，悬停时可平移和转向。腕部 RGB 执行 5 任务加权阻尼最小二乘 IBVS，跟踪与缓降目标俯角为 `25°`。默认悬停通过后蓝块保持静止，仍做腕部对中与相机在线检查。需推块保护时启用 `state_machine.check_plunge_shift`。下探优先 `0°–5°`，远端按可达性回退，见[实机手册](../docs/Task2实机调试与协作学习手册.md#static-descent)。
- **M2.2（Eye-to-Hand Look-at-Both PBVS 叠放）**：面向橙框内静止 `40×40×40 mm` 铅笔涂痕绿块（顶面约 `37.6 mm`），采用 Model-Based RGB-D 轮廓联合拟合 + FK 蓝色夹爪遮挡剔除 + 30 Hz PBVS + 7 态受保护状态机 + 3 态深度人手/空洞守卫，放稳抽离后自动回 `home_deg` 做同帧验收。

> **独立基线约定**：本模块使用独立配置 `config/task2.json` 与 `config/gemini305_calibration.json`，严禁修改仓库 Task 1 基线代码（`src/`）与 `config/local.json`。

## 目录结构

| 子目录 | 职责 |
| --- | --- |
| `config/` | Task 2 控制/感知配置（`task2.json`）、2026-12-11 封板外参副本（`gemini305_calibration.json`）、腕部内参（`wrist_camera.json`）、桌面净空包络与加载器 `loader.py` |
| `core/` | 运动学与柔度模型 `kinematics.py`、带串口互斥与同步巡检的舵机总线 `servo_bus.py`、腕部取流 `wrist_stream.py` |
| `perception/` | Gemini 305 RGB-D 与裸桌自检 `gemini305_rgbd.py`、绿块轮廓联合拟合 `cube_model_rgbd.py`、腕部蓝块追踪 `wrist_tracker.py`、相机-编码器时差标定 `wrist_latency.py` |
| `control/` | M2.1 IBVS 控制器与状态机（`ibvs_controller.py`、`m21_state_machine.py`、`descent_speed.py`）、M2.2 PBVS 控制器与状态机（`pbvs_controller.py`、`m22_state_machine.py`） |
| `scripts/` | 实机主入口、只读台架诊断、离线回放与轻量仿真脚本（见下表） |
| `tests/` | 覆盖 IBVS/PBVS、裸桌自检、腕部时差、同步录帧、串口互斥与恢复逻辑的单元测试 |

## 常用命令

以下均在仓库根目录激活 `.venv-arm` 后执行（`source .venv-arm/bin/activate`）。

### 1. 离线测试、回放与轻量仿真（不连接硬件）

```bash
# 运行全部 Task 2 单元测试
python -m unittest discover -s task2_visual_servoing/tests -t . -v

# 轻量离线仿真回归（IBVS / PBVS）
python -m task2_visual_servoing.scripts.test_ibvs_sim_offline
python -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline

# 离线重放裸桌启动自检 NPZ 或历史 gemini/ 帧目录
python -m task2_visual_servoing.scripts.replay_bare_table <startup_plane.npz 或目录>

# 只读重跑已录制缓降的腕部 YOLO 和首次抓取决策，需本地权重和原图
python -B -m task2_visual_servoing.scripts.replay_wrist_descent --cpu <run_dir>

# 从首次悬停到位后跑实际夹取控制，使用相邻仿真树的五轴响应
python -B -m task2_visual_servoing.scripts.replay_static_pick <run_dir> --sim-root ../kaola-winter-task2-sim --sweep

# 离线校验双路同步录帧与日志配对
python -m task2_visual_servoing.scripts.check_pick_recording <run_dir>
```

用 `--near-grid` 代替运行目录可检查 [48 个近中区合成摆位](../docs/Task2视觉伺服与深度感知规划.md#wrist-corner)，接触仿真时绿块远离抓取区。合成回放可加 `--response-sweep` 比较十组五轴响应，与 `--sweep` 同用时每个起点运行 60 组。可加 `--close-s 0.80 0.85` 做独立的 MuJoCo 持物检查，也可加 `--linked --green-pose 239 -85 37.6 12` 检查指定绿块的转运规划。报告字段和局限见[回放口径](../docs/Task2视觉伺服与深度感知规划.md#static-replay)。

### 2. 实机只读诊断与受控运行（推荐通过 `scripts/task2-so101-save` 自动存日志）

`scripts/task2-so101-save` 将新一轮的终端日志、启动裸桌采样、运动日志、叠加图、JSON 报告及按需录制的双相机原帧保存到 E 盘 `E:\kaola-winter\task2-so101-runs`，WSL 路径为 `/mnt/e/kaola-winter/task2-so101-runs/`。脚本启动时会打印本轮独立目录。E 盘未挂载时，脚本会在运行前报错。

旧日志继续从仓库的 `outputs/task2-so101-runs/` 读取。回放新日志时，将终端打印的本轮目录传给回放脚本。

```bash
# 配置与流水线离线干跑检查
scripts/task2-so101-save dry-run

# 只读检查：先裸桌自检，再摆绿块做 RGB-D 定位诊断
scripts/task2-so101-save check --plane-only
scripts/task2-so101-save check

# 静臂只读观测（验证 30 Hz 周期与双路录帧配对，不驱动机械臂）
scripts/task2-so101-save observe 180
scripts/task2-so101-save observe 360 --compare-frames

# 实机运动（执行前确认桌面净空与串口独占，人员现场监护）
# pick 和全流程须空爪，先回第一观察位再启动 Gemini 自检。stack 持物启动，跳过归位。
scripts/task2-so101-save pick --track-only   # 仅腕部跟踪不抓
scripts/task2-so101-save pick                # 仅 M2.1 追抓（--pick-only）
scripts/task2-so101-save stack               # 仅 M2.2 叠放
scripts/task2-so101-save                     # 完整 M2.1 + M2.2 抓放叠放
```

> 注：旧版独立脚本 `scripts/run_m21_ibvs_pick.py` 已冻结归档；实机单跑 M2.1 统一通过 `run_task2_pick_stack.py --pick-only`（即 `task2-so101-save pick`）。

## 权威文档索引

- 规划、当前进度摘要与接口契约：[docs/Task2视觉伺服与深度感知规划.md](../docs/Task2视觉伺服与深度感知规划.md)
- 实机操作步骤、四步渐进开跑与排障手册：[docs/Task2实机调试与协作学习手册.md](../docs/Task2实机调试与协作学习手册.md)
- 腕部时差、30 Hz 性能与同步录帧对照：[docs/Task2腕部时序与缓降对照.md](../docs/Task2腕部时序与缓降对照.md)
- Gemini 305 标定封板与工程铁律：[docs/Gemini305标定基线与工程铁律.md](../docs/Gemini305标定基线与工程铁律.md)
- MuJoCo 离线仿真平台进度与验证记录（独立维护于 `codex/task2-sim` 分支）：
  ```bash
  git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md | sed -n '1,/^---$/p'
  ```
