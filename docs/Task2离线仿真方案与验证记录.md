# Task 2 离线仿真方案与验证记录

## 共享进度 · 仿真平台（2026-12-20）

- **离线进度**　基线 `e58b0c3`。[403 组坐标对齐](#sim-alignment) `d88cae4`、[双块双相机场景](#sim-scene) `55e0920`、[P1 轨迹与遮挡回放](#sim-path)已实现。两条规定轨迹 1,187 / 1,174 点均无禁止碰撞，**双指夹持检查未通过**。名义活动指穿入蓝块，固定指悬空。历史图估算绿块与框壁重叠 0.63 mm，待复测。
- **对实机分支**　默认场景下探末端，848 档蓝块 963 个可见像素中有 846 个被张爪 FK 遮罩覆盖。建议对照同步原图、关节反馈及遮罩复核，尚不能解释历史中断。未改实机控制、标定或共享接口。`task2@452a3df` 已默认启用联合测速、暂停确认和冻结防护，与本树 `aa877e2` [隔离兼容检查](#sim-p0-compat) 8/8 通过，未合并。
- **实机采集**　用户现场监护下完成[空爪开度往返](#sim-jaw-data)，12 个稳态样本、224 帧带反馈的彩色视频，已恢复原张开目标。[空爪映射复核](#sim-jaw-fit)回程平均轮廓 IoU 从 0.417 提高至 0.807。未抓物。
- **下一步**　复核固定指接触面和带载偏差，P1 第四步对接同种子、同时序的轻量与 MuJoCo 对照。舵机、滑移及自由释放辨识留在 P2。本次仅实采空爪，未完成实机闭环验收。

---

**2026-12-20 决策**　保留轻量仿真，开发调试时按需使用 MuJoCo。实机 IBVS、PBVS 直接读取真实传感器并控制从臂，启动和运行均不依赖 MuJoCo。已完成现状核查、日志复算、运动学对照和性能抽测。分叉时的计划保留在下文，实施结果见文首进度。

[任务进度与缓降问题](Task2视觉伺服与深度感知规划.md#m21-wrist-speed) · [实机手册](Task2实机调试与协作学习手册.md) · [现有模型说明](../models/so101/mujoco/README.md)

<a id="sim-worktree"></a>

## 2026-12-20 仿真工作树与交接

- **本树基线**　`~/projects/kaola-winter-task2-sim` 位于原仓库旁，分支 `codex/task2-sim` 从本地 `task2@e58b0c3` 创建。已核对 [AGENTS.md](../AGENTS.md) 和四份 Task 2 文档在分叉时一致。继承了 56 ms 腕部补偿、同步诊断接口和已有仿真。原树未提交的代码、本地未跟踪的采集记录和虚拟环境没有复制过来。
- **原树进度**　`task2` 随后提交了 `26fae9f`。该版本已完成 P0 两帧、三帧与暂停复核的离线对照，联合策略仍为离线候选。画面冻结但时间戳更新时仍可能写入，慢移响应待实机核查。此提交未引入本树。衔接时先用 `git show 26fae9f:docs/Task2腕部时序与缓降对照.md` 查看证据，再对照该版本的 `scripts/compare_ibvs_timing.py`、`control/descent_speed.py` 和 `tests/test_ibvs_timing.py`（均相对 `task2_visual_servoing/`）。下文 P0 章节保留为分叉时的需求，避免重复开发。
- **本树下一步**　P1 先复核工具系、张闭爪 TCP 和相机投影，再建立含绿块和外置相机的独立场景，检查轨迹碰撞与可见性。定量记录位姿差、重投影残差和禁止接触，区分标定误差与模型差异。P2 舵机辨识和夹取接触留到几何对齐后。工作树初始化未改控制逻辑或场景。

**本树离线检查**　WSL2、MuJoCo 3.3.7。确认 Python 从仿真树加载 Task 2，`follower.xml` 和 `scene.xml` 均可加载并步进 5 ms。现有模型轨迹测试 4/4、IBVS 4/4、PBVS 9/9 通过，13 个闭环场景均未报告安全违规。用下文命令复算棋盘格记录得到 PASS，原始报告未变。上述结果仅覆盖分叉基线，未运行实机或验收新增场景。

### 在新工作树复现基线

从仿真树根目录只读复用相邻项目的 Python 解释器。用 `-E` 忽略外部 `PYTHONPATH`，`-B` 避免写入字节码。下方命令使用本树代码和配置，显式指定临时报告路径，避免覆盖两份已跟踪的仿真摘要。回放旧日志时显式指定原树的输入路径和独立输出目录。不要把两个工作树的 `outputs/` 链接在一起。

```bash
cd ~/projects/kaola-winter-task2-sim
PY=../kaola-winter/.venv-arm/bin/python
OUT=$(mktemp -d)
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
"$PY" -B -E -m unittest discover -s models/so101/mujoco -p test_trajectory.py
"$PY" -B -E -m task2_visual_servoing.scripts.test_ibvs_sim_offline --output "$OUT/ibvs.json"
"$PY" -B -E -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline --output "$OUT/pbvs.json"
```

## 三种环境如何分工

| 环境 | 优先回答的问题 | 现有基础与边界 |
| --- | --- | --- |
| 轻量离线仿真 | 静止块为何触发测速保护？真实推块能否及时停止下降？ | 保留 [IBVS 4 场景](../task2_visual_servoing/scripts/test_ibvs_sim_offline.py) 和 [PBVS 9 场景](../task2_visual_servoing/scripts/test_task2_pbvs_sim_offline.py) 作回归基线。用实测时序、可组合扰动和固定随机种子比较算法。 |
| MuJoCo 离线验证 | 轨迹是否扫碰、目标何时被遮挡、夹取和释放是否使方块移位？ | 只读复用 [scene.xml](../models/so101/mujoco/scene.xml)、[follower.xml](../models/so101/mujoco/follower.xml) 与网格。在 `task2_visual_servoing/` 内扩展场景，先检查几何，再验证动力学和接触。 |
| 受监护实机 | 延迟、静摩擦、夹爪形变和最终叠放精度实际如何？ | 使用 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py)，按手册逐步验证。用实测日志修订模型和回归用例。仿真通过不能替代实机验收。 |

尽量共用生产感知、控制器、状态机、执行器与写前保护。只替换时钟、相机、关节总线、夹爪及环境响应。可参考现有 PBVS 的 `run_production_scenario()` 和 [gauntlet 扰动封装](https://github.com/eust-w/open-robotics-plugin/blob/64bcd9fbef88ff1136dba822cb0c8dc0ba98c04e/skills/sim2real-gauntlet/src/robosim_gauntlet/wrappers.py)。具体文件布局、扰动分布、时间窗和成功率目标留待实验定案。

## P0　先复现缓降误报，再比较控制策略

1. **补齐实机路径。** 当前 `run_scenario()` 用同一组延迟关节角生成和解析腕部图像，默认不走 YOLO，外置观测简化为目标坐标。保留此基线，新增对照时核对实机 `_pick_machine()`、`_run_pick()`，包括 YOLO 门控、Gemini 补检、写前时效与最终抓取俯角选择。实机 `--pick-only` 也走加固入口。
2. **分离真值和估计。** 统一虚拟时钟，分别调度物理更新、曝光、图像送达、编码器采样、推理结束、控制和指令生效。用曝光时的真值渲染，控制侧只用已送达的最新帧、接收时间减配置补偿和 `_sample_q()` 历史插值。保留实机以接收时间戳计算测速间隔的行为。模拟真实延迟与配置补偿可独立变化。真值只用于生成观测和评分，单设真值对照组时明确标注。
3. **区分两类回放。** 固定历史观测可复算测速和决策，无法预测新指令下的后续位置。闭环实验保留实测长短间隔顺序，按新轨迹重新生成观测。新日志按[腕部时序与缓降对照](Task2腕部时序与缓降对照.md)关联帧号、可选原图、接收及采样时间、实测角、指令、决策和写入时间。区分存图队列丢图与相机断帧，避免对已包含的抖动重复加噪。
4. **逐项注入扰动。** 先单独测试轮廓抖动、漏检、时间错位、短时及连续断帧、画面冻结且时间戳停滞或继续更新，再组合编码器量化和偏置、控制超时保持旧指令、写入延迟与限幅。确定性测试按虚拟时间推进，另用实录帧测实际计算耗时。
5. **同条件比较。** 对照原两帧差分、多帧趋势、瞬时拦截后暂停复核。覆盖静止、缓慢移动、突然推块、断帧恢复和远伸缓降。保留 25 mm/s、7.5 mm 推移、5 mm 对准和原时效等保护。分别统计误暂停、误回退、恢复时间、进入 `FINAL_GRASP` 的比例、最大横漂、推块至停止下行和至回退的时间、实际额外下降距离。不能只比较误报数。

### 2026-12-20 实机数据与离线复算

- **抓取日志**　取 `outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/motion.jsonl`，按状态切换分开 6 次缓降。126 条 `descent` 中 125 个非空 `wrist_dt_s` 为 20.9–165.9 ms。对 124 条有效测速按 1/30 s 分组，短间隔组 28 条中 5 条超速，较长组 96 条中 0 条超速。段内 120 个相邻日志时间差中位数 62.60 ms，P95 为 78.85 ms。两种间隔都不能直接当作曝光到接收的延迟，单凭该记录无法判定尖峰根因。
- **棋盘格时差**　`outputs/wrist-latency-calib/session-20261220-021457` 为 1280×720、8×5 棋盘格、`combo` 三轮实采。用下方命令复算得到 PASS，速度互相关建议 57.77 ms。采集时配置 25 ms，细扫后采用 56 ms。用两版配置分别复算，静物伪速度 P95 中位数从 28.6 降至 21.2 mm/s，超 25 mm/s 共 47 帧降至 20 帧。运行值以当次加载的 [task2.json](../task2_visual_servoing/config/task2.json) 为准，详见[标定及测速记录](Task2视觉伺服与深度感知规划.md#m21-wrist-speed)。建议值、运行配置和蓝块闭环结果要分开记录。棋盘格补偿后仍有伪超速，待用静止蓝块及真实移动复测。

在仿真树根目录执行以下离线复算。工具读取本树当前配置作为对照值，原树的采集数据仅作输入。

```bash
../kaola-winter/.venv-arm/bin/python -B -E -m task2_visual_servoing.scripts.calibrate_wrist_latency \
  --replay ../kaola-winter/outputs/wrist-latency-calib/session-20261220-021457 --out-dir "$(mktemp -d)"
```

## P1　先对齐模型，再检查轨迹与遮挡

- **运动学与碰撞。** 对照 [SO101Kinematics](../task2_visual_servoing/core/kinematics.py) 的电机方向、零位、重力柔度、底座变换和张闭爪 TCP。按实测摆位补齐绿块、框、垫块和夹指开度映射。用密集轨迹采样和 `mj_forward()` 复核悬停、缓降、俯角切换、带载转运、开爪撤离及回 Home。区分夹持、叠放所需接触与禁止碰撞，保留现有净空和工作区保护。
- **感知。** 使用[腕部标定](../task2_visual_servoing/config/wrist_camera.json)及 [Gemini 封板外参](../task2_visual_servoing/config/gemini305_calibration.json)建立虚拟相机，统一米与毫米、光轴、主点和畸变。默认可用物理姿态驱动现有快速投影和 `GeminiRenderer`。只对关键姿态做完整网格渲染，复核同色夹指误锁、支架遮挡、FK 剔除与绿块可见性。
- **Gemini 基线。** 采用手册第 3 章已复测的纹理、曝光、对齐和分档校正条件。原始读数模拟需按分辨率生成并走一次生产校正。几何真值或已校正深度直接进入相应下游接口。无纹理、欠曝、局部塌陷、空洞、边缘飞点和配准扰动仅作独立压力场景。保留实录对照，MuJoCo 的几何深度无法直接复现被动双目匹配。

### 2026-12-20 本机离线核查

**几何**　读取上述抓取日志 403 条 `stream.actual` 前五轴。直接把电机角转弧度写入模型时，工具位置差中位数 48.31 mm。改用 `effective_model_deg()` 转弧度，执行 `mj_forward()`，将 `gripper_frame_link` 位姿转为毫米并左乘 `T_world_base`，与 `forward_tool()` 的差降到数值舍入量级。此项只验证两套模型的一致性。将相机轴右乘 `diag(1,-1,-1,1)` 后比较工具系外参，现有 [wrist_cam](../models/so101/mujoco/wrist_camera.xml) 与实测仍差 19.21 mm、2.32°，垂直视场 60.59°，按实测焦距折算约 52.40°。修正前不用于毫米级视觉验收。

**性能**　WSL2、`.venv-arm`、MuJoCo 3.3.7、D3D12 / RTX 5060 Laptop。加载现有 `scene.xml`，恢复 `observe` 后推进 200 步。每项预热 10 次，按单调高精度时钟计时。物理组用 `mj_step(nstep=7)`，渲染组含 `update_scene` 与图像读回，RGB-D 同一场景依次渲染彩色与深度。

| 操作 | 样本数 | 中位数 | P95 |
| --- | ---: | ---: | ---: |
| 连续 7 个 5 ms 物理步 | 2500 | 0.122 ms | 0.173 ms |
| 腕部 RGB 1280×720 | 60 | 28.99 ms | 33.38 ms |
| 外置视角 RGB-D 848×530 | 60 | 38.67 ms | 40.53 ms |

外置视角用 `overview` 代理。未覆盖复杂接触、真实相机传输和完整控制链路。30 Hz 标称周期为 33.33 ms。200 Hz 物理时钟应按累计时间调度，每周期交替安排 6 或 7 步，避免固定 7 步造成漂移。渲染耗时单独统计。

## P2　辨识动力学并验证实际接触

现有 PBVS 的 `held_cube()` 预设偏移与扭转，释放结果由程序构造。保留这些可重复用例，另用自由物块检查侧推、滑移、单角触地、开爪带偏和撤离碰倒。

- 从实测指令与反馈辨识延迟、死区、静摩擦、重力下垂和持物响应，用独立轨迹验证。区分编码器角和连杆角，避免重复模拟柔度。当前模型的舵机增益、夹指摩擦及蓝块 20 g 质量均为参考值，刚性夹指无法直接验证实物非对称扭转。
- 分别记录开爪前、开爪后和撤臂稳定后的蓝绿块相对中心、90° 对称偏航、层高、滑脱和异常接触。最终目标沿用中心偏差 ≤3 mm（争取 ≤2 mm）、偏航 ≤2°。保留绿块移位、人手侵入、深度未知及写前过期保护测试。实机最终验收仍用撤臂后同帧配对观测。

<a id="sim-alignment"></a>

## 2026-12-20 P1 第一步 · 坐标与双相机对齐

[几何适配](../task2_visual_servoing/sim/geometry.py)在内存中读取原 MJCF。工作系 ← 基座只在 `base_link` 应用一次，五轴反馈用 `effective_model_deg` 处理方向、零位及 F2/F3 柔度后转弧度。回放不加舵机指令前馈。工具系下张爪和闭爪 TCP 分别为 `[-25.01,0,-1.5]` 和 `[-21.26,0,-1.5]` mm。腕部模块按手眼外参和镜头前端定位，支架保留 CAD 名义形状。Gemini 直接使用工作系外参。MuJoCo 光轴转换用 `diag(1,-1,-1)`，垂直视场按 fy 计算，腕部为 52.40°。`Lens.project` 使用原 K 和畸变，直接用查看器画面不能还原主点和畸变。

从本树根目录运行[核对程序](../task2_visual_servoing/scripts/check_mujoco_alignment.py)，无日志时省略 `--motion-log` 可跑内置四姿。只读输入如下。

```bash
PY=../kaola-winter/.venv-arm/bin/python
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_alignment \
  --motion-log ../kaola-winter/outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/motion.jsonl
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_mujoco_geometry
```

- MuJoCo 3.3.7，403 组 `stream.actual` 前五轴，固定张爪 45.45%。工具、两 TCP、两相机与生产 FK/外参最大差 < 4×10⁻¹⁰ mm、< 10⁻¹⁰°。Z=0/40 mm 工作区格点仅取前方有效视域，腕部 76,712 点次、Gemini 两档各 222,456 点次，最大重投影差分别 2.23×10⁻⁹ px 以内和 4.59×10⁻¹³ px 以内。此处两条链使用同一套标定，检验坐标换算和软件一致性，未与实拍角点比较。
- 反例复核：直接写电机角且未调平时工具位置差中位 48.31 mm，仅调平仍差 32.92 mm。原腕部名义外参差 19.21 mm、2.32°，即使套用实测内参，格点投影偏差中位仍有 33.41 px。
- 以 0.1 mm/单位模拟原始 Z，按各档 c 逆算并量化，调用一次 `apply_disparity_shift_mm`，250/300/370/420/490 mm 往返最大误差 848 档 0.0433 mm、1280 档 0.0373 mm，无效 0 保留。几何真值深度直接作为已校正 Z 使用。该检查未模拟被动双目误差。

<a id="sim-scene"></a>

## 2026-12-20 P1 第二步 · 独立双块桌面

[场景生成](../task2_visual_servoing/sim/scene.py)复用原 620×500 mm 桌面，桌高 −2.4 mm，两框外宽 120、内宽 100、高 10 mm。双块均为 40 mm 自由刚体，20 g 与摩擦沿用参考值。可加 50 mm 见方、最高 30 mm 的蓝块垫。夹爪开度按原模型 −10° 到 100° 线性换算，张爪 45.45% 约 40°，不据此推算实机接触力。两档导出后重新加载 `home` 关键帧并步进 5 ms 通过，几何单测累计 5/5。

- 默认回归摆位为人为设定。粉框和蓝块中心 (225,85) mm，橙框和绿块中心 (239,−85) mm，框偏航 0°，蓝绿偏航 8°、12°。两档 Home 无初始穿透，腕部和 Gemini 各看到两块的 8/8 角点投影落入画幅。1280 档 20 mm 垫高亦通过。视域检查未计算遮挡。
- 历史近似场景取原树 `outputs/task2-so101-runs/run-20261219-213423-KwurJj`。绿块 (318.45,−31.65,60.77°) 来自 `run.log`。在 `green_check.png` 的 848 档图上取橙框外缘 (237,318)、(350,309)、(346,421)、(213,431)，蓝色线框顶面 (407,346)、(432,317)、(466,338)、(441,370)，去畸变后分别与 Z=7.6/37.6 mm 平面求交，以均值和第一条边估算橙框 (339,−19.6,15.1°)、蓝块 (305,123,62.4°)。图中未见粉框，历史场景省略。绿块与橙框负 X 壁重叠 0.631 mm，命令按预期返回 1。人工读图、线框拟合和假定高度的不确定性足以影响此结果，不能判定实物碰撞。需复测框内沿和两块实际摆位，确认无初始穿透后再作实机路径对照。

```bash
PY=../kaola-winter/.venv-arm/bin/python
OUT=$(mktemp -d)
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_scene --export "$OUT/task2.xml"
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_scene --profile 1280x800 --riser-mm 20
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_scene --historical
```

导出文件仅供本机离线查看，引用本树网格绝对路径。用 MuJoCo 查看器打开后载入 `home` 关键帧。仅写新文件。

<a id="sim-path"></a>

## 2026-12-20 P1 第三步 · 轨迹、碰撞与遮挡

[规划采样](../task2_visual_servoing/sim/trajectory.py)使用默认布局，调用联动入口的 M2.1 竖直下探与抬升、M2.2 转运与释放撤离规划器。跟踪和缓降段以预设目标和 IK 构造几何路点。逐段使用 `minimum_jerk_samples`（五轴 ≤0.55°，夹爪 ≤0.5 个百分点），逐点执行生产 `check_step_safety` 与 MuJoCo 3.3.7 `mj_forward`。这两条是几何预检轨迹，未运行实时控制或舵机动力学。闭爪时蓝块中心插值到名义持物位置，持物按闭爪 TCP 与抓取姿态刚性随动，开爪时将最低角移至绿块顶面并固定。无法据此评估实际侧推、跌落或稳定性。

```bash
PY=../kaola-winter/.venv-arm/bin/python
OUT=$(mktemp -d)
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_trajectory > "$OUT/base.json"
"$PY" -B -E -m task2_visual_servoing.scripts.check_mujoco_trajectory --profile 1280x800 --riser-mm 20 > "$OUT/raised.json"
```

[回放程序](../task2_visual_servoing/scripts/check_mujoco_trajectory.py)记录首次禁止接触、各类峰值、首次缺少双指接触的姿态与 13 个阶段末端的关节角及可见性。区分支承、闭爪至开爪的指块接触、开爪后蓝绿叠放与其余禁止接触。退出码 1 表示发现禁止碰撞，2 表示未发现禁止碰撞但持物段缺少双指接触，0 仅表示这两项检查通过。两条命令当前均返回 2。检查仅覆盖采样点与原模型启用的碰撞对。

| 检查 | 848×530 裸桌 | 1280×800 垫高 20 mm |
| --- | ---: | ---: |
| 路径点数 / 禁止接触 | 1,187 / 0 | 1,174 / 0 |
| 首次缺少双指接触（从 0 编号） | 375，开始抬升 | 372，开始抬升 |
| 活动指与蓝块最大接触穿透 | 6.220 mm | 6.221 mm |
| 蓝块与支承面最大穿透 | 0.062 mm | 0.061 mm |
| 下探末端 Gemini 蓝块可见比例 | 49.6% | 55.5% |
| 叠放悬停腕部 / Gemini 绿块可见比例 | 26.8% / 100% | 26.9% / 100% |
| 触地前 Gemini 蓝块 / 绿块可见比例 | 85.6% / 57.6% | 85.5% / 56.7% |

**夹指模型未通过。** 两条轨迹的规定持物段均无双指同时接触。裸桌第一次抬升反馈设定为 `[-35.231,4.094,25.007,67.944,-108.942]°`。冻结闭爪末端与名义块位置，将开度取配置夹持区间两端和中点 22.63%、23.485%、24.34%，用 `mj_geomDistance` 求碰撞体最小有符号间距，固定指均 +0.55 mm，活动指分别 −7.54、−6.51、−5.53 mm。该距离与表中逐帧 `contact.dist` 来自不同查询。仅调活动指开度无法消除固定指间隙。需对照不同 tick 下的指内面位置、真实夹持中心与碰撞网格，再决定开度映射和夹指模型。不可反向修改手眼、Gemini 外参或实机 TCP 来消除模型冲突。

**可见性与 FK 遮罩。** [射线检查](../task2_visual_servoing/sim/visibility.py)按标定去畸变，从光心对外观网格和桌面场景调用 `mj_multiRay`，排除碰撞代理和腕部镜头自身。比例分母为在画幅内与该块单独相交的采样射线，分子为第一交点落在该块的射线。表格每 4 px 取样，未统计阶段内部的短时遮挡。Gemini 在工作区 ROI 内对比同姿态生产遮罩，M2.1 张爪膨胀按 848 档 4 px 缩放，M2.2 按 `_StackVision.observe` 使用闭爪包络和 3 px。未叠加时间错位、曝光或运动模糊。

裸桌下探末端（样本 291，张爪 45.45%，`[-35.231,4.098,25.013,67.935,-108.942]°`）腕部蓝块约 99.8% 可见，Gemini 采样 117 条蓝块射线中 58 条可见，54 条又落入 FK 遮罩。单独用 `View(..., stride=1)` 逐像素复核该姿态（整条命令可加 `--stride 1`），蓝块 1,877 → 963 → 117 像素。ROI 内可见机械臂 8,436 像素，漏遮 186，多遮 4,215，其中蓝块 846。后续用同姿态实拍叠图检查真实遮挡、遮罩与检测结果，不能从这组模拟数据推断 12 月 20 日测速尖峰或写前移位的根因。

**回归范围**　按文首基线命令复跑，原模型轨迹 4/4、IBVS 4/4、PBVS 9/9 通过。用同一解释器运行 `-m unittest discover -s task2_visual_servoing/tests`，当时 220 项中 218 通过，2 项因本树缺少实拍素材跳过。单独把这两个测试的素材根目录指到原树，只读复跑 `test_hsv_real_capture` 和 `test_recorded_wrist_images_with_yolo_misses` 均通过。随后补充初始框壁碰撞回归，最终 `-m unittest task2_visual_servoing.tests.test_mujoco_geometry` 8/8 通过，包含对已知夹指不一致和禁止接触能被报告的检查。未改控制器、共享接口、原模型或标定。

<a id="sim-p0-compat"></a>

## 2026-12-20 原树 P0 接口兼容检查

提交 `aa877e2` 后复核发现原树 `task2@452a3df` 已在 `26fae9f` 的候选基础上默认启用联合测速、暂停确认和取流/跟踪双层冻结防护。原树报告已离线验证，尚待实机复测。第四步对接需保留 `state_machine.descent_speed_review`、`wrist_duplicates`、`speed_trend_mm_s` 和 `speed_review`，区分上游过滤重复帧与跟踪器拒绝冻结帧。

用 `git archive 452a3df task2_visual_servoing models/so101/so101_new_calib.urdf` 解至专用临时目录。以该目录为 Python 第一搜索路径，再将本树包目录分别追加到 `task2_visual_servoing`、其 `scripts`、`tests` 的 `__path__`。确认实机入口与配置来自归档且复核开关开启，仿真与几何测试来自本树。运行 `unittest` 模块 `task2_visual_servoing.tests.test_mujoco_geometry` 8/8 通过。只覆盖新版本与几何规划、投影、场景及回放接口的兼容性，未在 MuJoCo 中跑新版时序闭环。原树提交未引入本树。

<a id="sim-jaw-data"></a>

## 2026-12-20 实机 · 空爪开度往返采集

用户授权并在旁监护。本树本机数据目录 `outputs/task2-sim-jaw/session-20261220-0300/`，含现场图像、采集脚本的文本存档和设备日志，不提交。只使用从臂第六轴，未写前五轴、标定、EEPROM 或力矩设置。原机位 Gemini 305、Default、SW_TD1、AE/AWB，按档位做一次视差校正。采集结束已释放相机及串口，保留舵机力矩。该实验不涉及 P0 闭环。

- 桌上有棋盘格与尺子时，848 档自检法向误差 1.66°、1.72°，1280 档偏移 −3.44 mm，均拒绝启动，未运动。自检前留存的 `pre1/pre2` 末帧均检出 8×5 个内角。以 24.86 mm 方格、`findChessboardCornersSB`、`solvePnP` 和封板外参复算，两档重投影 RMSE 0.122/0.139 px，板中心工作系 Z 0.58/0.68 mm。用户移走棋盘和尺子后 1280 档自检 0.35°、−0.49 mm 通过。未改外参或阈值。
- 实际起点前五轴 `[-6.725,-53.495,31.385,85.758,-90.505]°`，张爪 2146 tick，目标 2150。确认空爪、EEPROM 匹配、位置模式、已有六轴力矩开启、夹爪限力 220、加速度 25，逐步校验画面、关节反馈、漂移、负载与目标。F6 每步 ≤8 tick，间隔至少 55 ms。首轮 `sweep1` 首档因帧过期停在张开状态。改为每步等新帧再读反馈，保留写前时效检查。
- `sweep2` 1280×800@30，记录 2150、2050、1950 三档，后续出现 SDK 时间戳异常、JPEG/深度包长度异常，等待新帧超时停止。只读重查 `check3` 实测 1890、目标 1886，姿态不变，自检通过。重新启动 `sweep3` 1280×800@15，自检 0.23°、−0.27 mm，从目标 1886 继续到 1870、1830、1805，再经 1830、1870、1950、2050 返回 2150。末次实测 2146，六轴反馈及目标均与开始一致。
- 数据检查：两段 `sweep.avi` 均可完整解码，67 + 157 帧。视频固定 15 fps 封装，不用于测速。每段按 `samples.jsonl` 的零基 index 配对，`frame_s` 是相机接收时刻，`tq` 是位置读取中点，均为单调秒，两者相差 23–76 ms。前五轴记录无变化，夹爪最大负载幅值 64。每个稳态保留 6 组反馈、6 帧已校正深度裁剪（左上角 300,45，310×285）和最后一张完整 RGB，共 12 组、72 帧深度，均已检查尺寸与有限值。仅用于静态几何，未验证持物变形。

<a id="sim-jaw-fit"></a>

## 2026-12-20 离线 · 从空爪轮廓复核开度映射

[分析程序](../task2_visual_servoing/scripts/fit_mujoco_jaw.py)只读取上节数据。在 1280×800 原图按 `[340,494) × [170,290)` 截取活动指，HSV H=90–130、S≥100、V≥45 仅用于蓝色打印件诊断。用每档最后一帧实测五轴姿态、封板外参、SDK 内参和去畸变射线单独投射活动指可见网格。以原模型角为中心，先按 2° 搜索，再按 0.2° 细扫，取轮廓 IoU 最大处为该帧等效角。该角受机位、网格、分割和五轴 FK 误差共同影响。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
"$PY" -B -E -m task2_visual_servoing.scripts.fit_mujoco_jaw outputs/task2-sim-jaw/session-20261220-0300
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_mujoco_geometry
```

- 用收拢方向 7 档的反馈拟合，空爪候选角（deg）为 `20.82142 + 0.08796279 × (实际 tick − 1800)`，有效样本区间 1811–2146 tick。单独在张开方向 5 档上，用反馈预测得到平均轮廓 IoU 0.8074，原百分比插值为 0.4167。相对各帧轮廓最优角平均绝对差 0.134°，同机位同一次往返，不能据此确认物理转角的绝对精度。
- 冻结上节默认裸桌规划闭爪末端与名义蓝块，比较位于配置夹持区间内的两组实测空爪反馈。用相同的 `mj_geomDistance` 查询活动指，1811 tick 时 −6.99 → −0.51 mm，1826 tick 时 −5.82 → +0.80 mm。负值表示穿透，正值表示间隙。固定指两组均为 +0.55 mm。开度换算解释了大部分活动指误差，仍无法证实双指夹持。仅分析程序使用候选，保留原仿真基线和实机参数。
- 下一步优先用 12 月 18 日带载实录交叉核对固定指轮廓、夹持中心及受力形变。若需要增采，再按实际姿态决定机位和监护条件。原树 `task2@7711a4d` 的 P0 下探边界问题未在本轮运行或修改。

几何专项回归 10/10 通过，含本机实录回程与间距对照。缺少本地采集目录时仅跳过实录项。
