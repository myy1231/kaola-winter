# Task 2 离线仿真与回放

`codex/task2-sim` 用同一套抓放任务检验两类问题。P1 让蓝块跟随规定轨迹，检查相机能否看到目标、机械臂是否碰到障碍。P2 让夹指和物块由 MuJoCo 接触求解决定运动，检查夹持、滑移和落稳。两类结果都要与[历史实拍及现场待办](../docs/Task2离线仿真方案与验证记录.md#sim-handoff)对照。

**运行边界**　以下命令全部从仓库根目录执行，不连接串口或相机。实机 IBVS/PBVS 不依赖 MuJoCo，仿真真值仅用于生成观测和评分，禁止传入正常闭环。实机操作、P0 代码与新日志字段按 [`task2` 分支文档](../README.md#分支与文档归属)核对。

## 选择验证入口

| 问题 | 仿真实现（`sim/`） | 脚本（`scripts/`）与实验记录 |
| --- | --- | --- |
| 基座、TCP、双相机和桌面是否对齐 | `geometry.py`、`scene.py`、`sensors.py` | [坐标](../docs/Task2离线仿真方案与验证记录.md#sim-alignment) `check_mujoco_alignment.py`、[场景](../docs/Task2离线仿真方案与验证记录.md#sim-scene) `check_mujoco_scene.py`、[腕部电路板](../docs/Task2离线仿真方案与验证记录.md#sim-housing) `check_wrist_housing.py` |
| 转运中哪里发生碰撞或遮挡 | `trajectory.py`、`contacts.py`、`visibility.py` | [规定轨迹](../docs/Task2离线仿真方案与验证记录.md#sim-path) `check_mujoco_trajectory.py`、[下探](../docs/Task2离线仿真方案与验证记录.md#sim-plunge) `check_plunge_visibility.py` |
| 夹指与蓝块同色时能否拒绝异常观测 | `foreground.py`、`low_view.py` | [实录](../docs/Task2离线仿真方案与验证记录.md#sim-solid) `replay_preclose.py`、[故障对照](../docs/Task2离线仿真方案与验证记录.md#sim-bounded) `compare_plunge_guards.py` |
| 双路成像与反馈时差会否改变控制决策 | `timing.py` | [固定 P0 版本对照](../docs/Task2离线仿真方案与验证记录.md#sim-timing) `compare_mujoco_timing.py` |
| 五轴和夹爪能否跟上指令 | `response.py`、`jaw_drive.py` | [五轴](../docs/Task2离线仿真方案与验证记录.md#sim-response) `fit_mujoco_response.py`、[夹爪开度](../docs/Task2离线仿真方案与验证记录.md#sim-jaw-fit) `fit_mujoco_jaw.py`、[F6 响应](../docs/Task2离线仿真方案与验证记录.md#sim-drive) `fit_jaw_response.py` |
| 误差来自夹持、转运还是释放 | `dynamics.py`、`transport.py`、`contacts.py` | [带载几何](../docs/Task2离线仿真方案与验证记录.md#sim-loaded-jaw) `check_loaded_jaw.py`、[接触参数](../docs/Task2离线仿真方案与验证记录.md#sim-contact) `fit_mujoco_contact.py`、[自由块叠放](../docs/Task2离线仿真方案与验证记录.md#sim-stack) `replay_mujoco_stack.py` |
| 模拟与历史录像能否对上 | `recorded_rgbd.py`、`transport.py` | [配对与落点](../docs/Task2离线仿真方案与验证记录.md#sim-real-load) `align_recorded_rgbd.py`、`replay_recorded_transport.py`、[带载投影](../docs/Task2离线仿真方案与验证记录.md#sim-handoff) `check_held_projection.py` |

<a id="sim-inputs"></a>

## 复现条件与数据来源

- **环境**　按[根目录快速上手](../README.md#从仿真工作树开始)准备解释器。`-B -E` 禁止写入 Python 字节码并忽略外部 `PYTHONPATH`。查看原模型用的 `.venv-mujoco` 可能缺少 OpenCV。
- **控制与感知**　`core/` 提供运动学与硬件接口，`perception/` 处理腕部蓝块和外置 RGB-D，`control/` 实现 M2.1 IBVS 追抓和 M2.2 PBVS 叠放。离线复用本树 [task2.json](config/task2.json)、[外置相机标定](config/gemini305_calibration.json)及 [Task 1 模型](../models/so101/mujoco/README.md)，保持根目录 `src/`、`config/` 和原模型不变。
- **随仓库保存的仿真数据**　[sim/data/](sim/data/) 中 `wrist_board_20261218.csv` 为腕部电路板角点与关节角，`empty_jaw_20261220.json` 为开度拟合，`encoder_response_20261220.json` 和 `jaw_drive_20261220.json` 分别描述五轴与夹爪响应。`grip_trials_20261218.json` 是历史夹持样本，`contact_20261220.json` 保存接触拟合结果。它们用于离线对照，不能据此覆盖实机标定或保护参数。
- **本地输入**　`tests/test_mujoco_geometry.py` 的回程用例读取 `outputs/task2-sim-jaw/session-20261220-0300/`，缺目录会跳过。保留原始采集，报告另存。双流对照需本地 Git 含 `task2@d23297f`，可用 `git cat-file -e d23297f^{commit}` 核对。缺该提交时两项时序测试跳过。回放历史 RGB-D 时按对应章节指定原始目录，两个工作树的 `outputs/` 保持独立。

## 跑一次离线对照

在同一个 Bash 终端依次执行。先建临时目录，检查双档相机对齐、默认场景和一次自由块叠放。

```bash
PY=../kaola-winter/.venv-arm/bin/python
OUT=$(mktemp -d)
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_alignment > "$OUT/alignment.json"
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_scene --profile 848x530 > "$OUT/scene.json"
"$PY" -B -E -m task2_visual_servoing.scripts.replay_mujoco_stack --output "$OUT/stack.json"
echo "$OUT"
```

查看 `alignment.json` 各档和 `scene.json` 的 `passed`。叠放看 `stack.json` 中的 `passed/total` 与每组 `simulation_pass`。默认脚本生成报告即可正常退出，即使物理检查是 `0/1`。需要让未通过的场景返回退出码 `2` 时加 `--require-pass`。

低位压力测试用已保存的开度拟合，每隔 13 个路点采样并注入故障。先看 `summary`，再按 `rows` 中的 `index` 和 `fault` 定位异常。完整对照还需另一档分辨率及反馈错位实验。

```bash
"$PY" -B -E -m task2_visual_servoing.scripts.compare_plunge_guards \
  --fit task2_visual_servoing/sim/data/empty_jaw_20261220.json \
  --profile 848x530 --faults --every 13 > "$OUT/guards.json"
```

单独检查垫高 20 mm 的规定轨迹。当前基线会返回 **退出码 `2`**，在启用 `set -e` 的脚本中请单独处理。

```bash
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_trajectory \
  --profile 1280x800 --riser-mm 20 > "$OUT/path.json"
```

| 退出码 | 如何读 `path.json` |
| --- | --- |
| `0` | 两项检查在采样点均通过，仍需 P2 判断持物稳定性 |
| `1` | 查看 `first_forbidden` 中的首次禁止碰撞 |
| `2` | 无禁止碰撞，查看 `first_missing_bilateral` 中首次缺少双指接触的阶段与关节角 |

## 补跑 P2 测试

在[根目录四组测试](../README.md#从仿真工作树开始)之外，以下用例检查夹爪响应、接触、自由块叠放和历史 RGB-D 处理。

```bash
"$PY" -B -E -m unittest \
  task2_visual_servoing.tests.test_jaw_drive \
  task2_visual_servoing.tests.test_mujoco_contact \
  task2_visual_servoing.tests.test_mujoco_stack \
  task2_visual_servoing.tests.test_recorded_rgbd
```

轻量 IBVS/PBVS 回归另见[分叉基线复现命令](../docs/Task2离线仿真方案与验证记录.md#sim-worktree)。显式指定临时 `--output`，避免覆盖 `tests/` 下已跟踪的摘要。
