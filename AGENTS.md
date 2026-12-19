# KAOLA 冬学期考核项目协作约定

## 公共协作规范（Codex 与 Antigravity）

### 新会话恢复项目记忆

1. 新会话首次处理项目任务时，以及切换分支或工作树后，先运行 `git rev-parse --show-toplevel`、`git status --short --branch` 和 `git log -5 --oneline`，确认当前目录、分支、未提交改动和近期进展。跨工作树操作时，先读取目标工作树的 `AGENTS.md`。
2. 根据用户当前目标选择任务，开始分析或修改前主动读取下表对应文档。涉及多个任务时分别读取。分支名仅作线索。

| 任务 | 必读文档 |
| --- | --- |
| Task 1 单臂夹取 | `docs/项目设备与当前方案.md` |
| Task 2 视觉伺服与深度感知 | `docs/Task2视觉伺服与深度感知规划.md`、`docs/Task2实机调试与协作学习手册.md` |
| Task 3 主从臂模仿学习 | `task3/README.md`、`task3/实机验收.md` |

3. 核对技术方案、已完成工作、实验结果、待验证项、已知问题和下一步。文档缺失时用 `git worktree list`、`git branch -a` 定位对应版本，必要时用 `git show <分支>:<路径>` 只读查阅并注明来源。避免把其他分支的实现当作当前工作树的状态。
4. 文档、代码或用户最新说明有冲突时，先核查并告知用户，明确尚未确认的部分。仅在缺失信息影响决策时询问用户。

### 维护项目记忆

- 完成功能、实验或重要技术决策后，在对应任务文档中更新进度、决策及原因、已知问题和下一步。保留用户要求跟进的问题，确认后补记结论。
- 实验记录注明日期、关键配置、复现方法和结果，区分离线验证、实机验证与待验证项。受设备限制时写明待测条件、操作步骤和验收标准。
- 公共流程集中维护在本节。同步时只更新本节，保留各分支的任务记录与硬件约束。不同工作树的文件由 Git 分别管理，公共规则变更后核对目标工作树是否一致。

### 阶段性自动提交

- 除非用户另有要求，每完成一个独立功能、修复、重构或文档更新，主动执行本地 Git 提交，无需再次确认。相关代码和项目记忆一起提交。纯讨论或无文件变化时跳过提交。
- 提交前运行相关测试和检查，排查失败原因，说明无法完成的验证。检查 `git status`、`git diff` 和 `git diff --cached`，逐项确认变更归属，执行 `git diff --check` 检查格式。
- 只暂存并提交本次任务的文件或改动块，复核实际提交内容。保留用户和其他 Agent 的未提交及已暂存改动。若无法可靠分离，保留现场并说明阻碍。
- 提交信息遵循 Conventional Commits，使用中文概述，例如 `feat(task3): 实现双视角 ACT 训练`。未经用户明确授权，不执行推送、合并分支、删除分支或重写历史。
- 提交后检查工作区状态和提交范围，在最终回复中列出分支、短提交 ID、变更摘要、验证结果及遗留事项。

## 代码学习与讲解

结合当前实验，优先讲清实现目标功能的关键函数，包括用途、必要参数、输入输出，以及如何用实验观察效果。对关联较弱的辅助代码、重复代码和细节，用一两句话说明用途，并指出哪些内容可以先跳过。

例如，讲解 OpenCV 阈值处理时，重点放在颜色空间转换、阈值处理、掩膜和结果显示。`argparse` 和 `pathlib` 通常只需讲到它们如何让程序找到并读取图片。辅助细节直接影响运行或排错时，讲清解决问题所需的部分。用户要求详解时再按要求展开。

## 项目角色与实施方向

- 用户是组长兼算法负责人。
- 已购设备为 Seeed Studio 旗舰店的 SO-ARM101 Pro 主从臂套件和单独购入的 RGB USB 摄像头。已确认相机支架刚性固定在从臂第 5 轴（`wrist_roll`）输出侧的夹爪主体，单独开合夹爪时相机不动。安装角度和偏移由手眼标定确定。
- 使用用户本人的 Windows 电脑作为上位机。第一阶段只用从臂完成单臂夹取，之后再考虑主从臂升级。
- 第一阶段任务为：运用程序识别粉色框中的蓝色物块，用从臂夹起物块，再将其转移到橙色框内（橙色框内侧围出的桌面上）。
- 单臂夹取的最终运行环境为该电脑上的 **WSL2 + Ubuntu**。环境配置、实机联调和验收以此为目标。
- 设备细节、历史检查结果和待验证项见 [项目设备与当前方案.md](docs/项目设备与当前方案.md)。用户后续明确更新时，以最新说明为准。
- **Task 2 规划（2026-12-08 确认，2026-12-15 完成需求定版与全栈实现）**：基于现有从臂 + 腕部 USB 相机 + 外置 Orbbec Gemini 305 深度相机（不启用主臂），围绕「视觉伺服原理与代码实现」与「深度相机工程使用」两大知识块，采用**双流派视觉伺服 + RGB-D 感知两段闭环方案**（详见 [Task2视觉伺服与深度感知规划.md](docs/Task2视觉伺服与深度感知规划.md) 与 [Task2实机调试与协作学习手册.md](docs/Task2实机调试与协作学习手册.md)）：
  - **M2.1（上半场：未知高度/动态蓝块追抓）**：外置 Gemini 305 负责 D2C 对齐、3D 点云反投影、RANSAC 桌面平面拟合与未知高度测距；空爪无遮挡的腕部 RGB 相机执行 **Eye-in-Hand IBVS**（2D 像素与朝向误差 + 交互矩阵 $L_s$ + 5 任务加权 DLS 速度控制，跟踪与缓降保持 `25°` 俯角）。在联动叠放模式下，`FINAL_GRASP` 下压阶段平滑将腕部竖直到 `0°–5°` 以适配 5-DoF 水平叠放；独立历史入口 `task2_visual_servoing/scripts/run_m21_ibvs_pick.py` 冻结保留作旧基线归档（`grasp_tilt_deg: null` 保持 `25°`），实机单跑 M2.1 统一使用已加固的 `task2_visual_servoing/scripts/run_task2_pick_stack.py --pick-only`。
  - **M2.2（下半场：40×40 绿块四边旋转对齐叠放与自动回 Home）**：橙色框内目标定版为**表面有铅笔涂痕、完全静止且直接平放于桌面的 `40×40×40 mm` 绿色物块**（顶面约 `37.6 mm`，无其他干扰色块），对齐验收目标为**中心偏差 `≤ 2–3 mm`、四边 90° 对称偏航 `≤ 2°`**。经评估不采用 RGB-D 神经网络，改用基于封板标定（`0.284 px` / `0.73–0.94 mm`）的 **Model-Based RGB + 深度联合 3D 立方体轮廓拟合**（HSV 色相严格隔离：`green H[50,91], S>=110` vs `blue H[94,125], S>=165`）+ **FK 蓝色夹爪遮挡剔除** + **30 Hz Eye-to-Hand Look-at-Both PBVS**（悬停 `15°–20°`、触地竖直 `0°–5°` 最小化实测方块法向倾角）。配套 7 态受保护状态机（`LOCK_GREEN_TARGET → TRACK_HOVER → GUARDED_DESCENT → RELEASE_AND_RETREAT → RETREAT_HOVER / DONE / ABORTED`）、全分辨率 3 态深度人手/空洞守卫（`clear / intrusion / unknown`）、写前观测时效检查、确认开爪越窗边界、空爪垂直抽离后**自动回到 `home_deg`**，以及撤臂后同帧配对叠放验收（含遮挡绿块独立高度核验）。实机主入口为 `task2_visual_servoing/scripts/run_task2_pick_stack.py`，只读桌面诊断工具为 `task2_visual_servoing/scripts/check_green_cube_rgbd.py`。
  - **Task 2 独立基线约定**：Task 2 相关代码**新开独立基线**（在独立目录 `task2_visual_servoing/` 编写，正式启动编码时基于 `main` 新建独立 git 分支如 `task2`），**严禁在原 Task 1 基线代码（`src/kaola_arm/`、`src/kaola_vision/`、`src/run_pick_place.py` 等）中直接修改开发**；原 Task 1 中成熟的底层能力（串口控制、运动学、标定配置、腕部 `dshow` 取流等）可按需显式迁移或只读复用，保证 Task 1 基线随时可独立复现。
- 任务阶段调整（2026-12-08）：当前暂不使用主臂开展模仿学习；此前规划的主臂示教与模仿学习相关任务统一命名为 **Task 3**（对应 [第二阶段模仿学习规划.md](docs/第二阶段模仿学习规划.md) 与 `stage2_imitation/`，暂缓实施）。

## Task 2 按需读代码与同步记忆

读完上表两份 Task 2 必读文档后，按本次目标选读下表对应的实际调用路径、配置和测试。涉及多个环节就沿数据流追到决策和执行处。下表路径相对 `task2_visual_servoing/`，模型和文档另标。先核对当前分支的实现与最近相关日志，再判断进度和原因。

| 本次问题 | 优先核对 |
| --- | --- |
| M2.1 腕部追踪、测速、暂停与回抬 | `scripts/run_task2_pick_stack.py` 的 `_pick_machine`、`_run_pick`、`_sample_q`，`core/wrist_stream.py`，`perception/wrist_tracker.py`，`control/ibvs_controller.py`、`control/m21_state_machine.py` |
| 相机与编码器时差、原图与日志配对 | 先读[腕部时序与缓降对照](docs/Task2腕部时序与缓降对照.md)，再查实机入口的 `_WristFrames` 和 `_run_pick`、`scripts/calibrate_wrist_latency.py`、`perception/wrist_latency.py`、`tests/test_wrist_latency.py`，对照采集报告、`config/task2.json` 与实机入口的历史插值 |
| Gemini 测高、遮挡、M2.2 叠放 | `perception/gemini305_rgbd.py`、`perception/cube_model_rgbd.py`，实机入口的 `_StackVision`、`_run_stack`、`_execute_stack_move`，`control/pbvs_controller.py`、`control/m22_state_machine.py` |
| 离线仿真、回放、模型与实机差异 | 先读[离线仿真方案与验证记录](docs/Task2离线仿真方案与验证记录.md)，时序与缓降对照读 `scripts/compare_ibvs_timing.py`、`control/descent_speed.py`、`tests/test_ibvs_timing.py`，再对照 `scripts/test_ibvs_sim_offline.py`、`scripts/test_task2_pbvs_sim_offline.py` 和对应实机路径。涉及运动或接触再读 `core/kinematics.py`、`core/servo_bus.py` 与仓库根目录下的 `models/so101/mujoco/README.md`、相关 XML |

- **同步规则**　完成决策、实现、实验或排错后，在[规划](docs/Task2视觉伺服与深度感知规划.md)更新当前状态、证据与下一步。操作或排障口径变化同步[实机手册](docs/Task2实机调试与协作学习手册.md)，腕部时差或日志字段变化同步[时序记录](docs/Task2腕部时序与缓降对照.md)，仿真分工、场景、测量和验收变化同步[仿真记录](docs/Task2离线仿真方案与验证记录.md)。入口或长期约定变化再更新本节。提交前检查文档间的链接、状态和配置值是否一致。
- **区分验证范围**　分开记录已讨论、已实现、离线通过、实机采集和实机闭环验收。注明数据日期、机位、配置和适用条件。复测改善后保留历史故障及复现条件，更新当前结论，避免把压力测试参数当作实测常态，或把标定建议当作生效配置。
- **运行边界**　保留轻量仿真，MuJoCo 仅用于可选离线验证。实机 IBVS/PBVS 不依赖 MuJoCo，禁止向正常闭环提供仿真真值。Task 2 的场景扩展放在独立目录，原 Task 1 模型和资产只读复用。

## Gemini 305 标定基线与 Task 2 编程铁律（2026-12-11 重固机位封板）

- **当前生效封板入口（2026-12-11）**：2026-12-11 排查发现蓝色从臂底座相对 12 月 8 日右移约 `80 mm` 后已重新左移固紧（距灰臂留足余量），并完成全新 6 姿联合 BA + 卡尺实测 `8×5` 棋盘格（`24.86 mm` 格宽 / `2.65 mm` 底板厚）重标封板。终版文件为 [final_gemini305_calibration.json](outputs/gemini305-eval/session-20261211-190139/06_highprec_calib/final_gemini305_calibration.json)（报告见 [highprec_calib_report.md](outputs/gemini305-eval/session-20261211-190139/06_highprec_calib/highprec_calib_report.md)）：逐姿外参平移 std `1.60 mm`、旋转 RMS `0.200°`，联合 BA 重投影 RMSE 腕部 `0.665 px` / Gemini `1280×800` `0.284 px`，6 姿共 240 角点未叠桌高前纯 RGB 3D 一致度逐姿均值 `0.35–0.70 mm`（最大 `1.20 mm`）；相对 12 月 8 日机位 `T_base_ext` 平移差 `[+0.47, +19.97, -1.85] mm`。进入 `task2` 分支时需拷贝本文件至 `task2_visual_servoing/config/`，严禁修改 Task 1 `config/`。
  - **旧机位历史归档（2026-12-09，已停用）**：[session-20261208-233300/final_gemini305_calibration.json](outputs/gemini305-eval/session-20261208-233300/07_tcp_anchor/final_gemini305_calibration.json)（平移 std `1.39 mm`、旋转 RMS `0.179°`，独立 `tcp_01`/`tcp_02` 纯 RGB 一致度 `1.29–1.68 mm`，见 [tcp_anchor_report.md](outputs/gemini305-eval/session-20261208-233300/07_tcp_anchor/tcp_anchor_report.md)）因底座重装不再对应当前外参，仅保留作历史对照。
- **Git 与实现入口**：[标定脚本](scripts/gemini305_highprec_calib.py) 的 `_fit_disparity_shift` 固定倒数深度斜率为 1，仅拟合截距 $c$，用毫米深度残差做稳健最小二乘；`_apply_disparity_shift_raw` 按帧 `depth_scale_mm` 换算校正并保持无效值 0；2026-12-11 新增 `--out-dir`、`--export-final` 及平移不变的 3D 相对旋转角点排序（支持底座换位后独立目录重标，不覆盖旧归档）。终版 JSON 中的 `linear_a`、`linear_b_mm` 和 `constant_bias_mm` 仅作旧模型对照。
- **外参与测高记录的口径**：当前 6 姿（4 平 + 2 斜）联合标定后，按棋盘底板厚度给基座系 Z 平移补偿 `+4.13 mm`（平放板面均值 `-3.88 mm` 锚至 `+0.25 mm`；旧机位为 `+2.78 mm`），封板矩阵 `T_base_ext == T_base_ext_stage1`，`tcp_anchor.applied=false`。历史回放 [gemini305_tcp_anchor.py](scripts/gemini305_tcp_anchor.py)（旧机位 `tcp_01`/`tcp_02` RGB-D vs 腕部 `3.30–4.56 mm`）与 [旧五点测高](scripts/gemini305_remount_check.py)（原深度相对裸桌远端 `33.45/33.43 mm`）均对应旧机位；引用历史测量时须注明是否应用封板校正及所属机位。
- **后续写程序仍必须遵守的 7 条硬约束**：
  1. **必须按分辨率套用 1 参数视差零点深度校正与预设规范**：所有绝对 3D 反投影先按对应档位套用 $z_{\text{true}} = \frac{1}{1/z_{\text{meas}} + c}$，从 `disparity_shift_c_inv_mm` 读取 $c$（`1280×800` 与 `848×530` 参数不可混用）。当前新封板两档 $c$ 分别为 `4.893967540972266e-05 mm⁻¹`（等效 `0.549 px`，6 姿 LOOCV `0.733 mm`，覆盖 `369.4–491.6 mm`）与 `5.3088636869254325e-05 mm⁻¹`（等效 `0.394 px`，6 姿 LOOCV `0.944 mm`，覆盖 `369.4–491.3 mm`）；在 `250 / 300 mm` 高空悬停外推时均单调缩短读数（`246.98 / 295.66 mm` 与 `246.73 / 295.30 mm`）。统一用 `Default` 预设 + `SW_TD1` 对齐，禁用 `Close Range Default`；开流后必须预热并丢弃整图有效深度占比 `< 75%` 的起始脏帧；Task 2 取流管线建议串联 Orbbec SDK v2 的 `Threshold` + `Noise Removal` + 轻度 `Spatial` 滤波（动态伺服避免强 `Temporal` 拖影，谨慎使用 `Hole Filling`）。**深度校正参数 $c$ 仅允许使用高纹理、深度测量正常的刚性参照面（黑白棋盘格内区）拟合，严禁将存在空洞/塌陷风险的纯色无纹理物块纳入拟合；蓝块数据仅作独立验收测试。**
  2. **防备被动双目纯色无纹理深度塌陷**：`848×530` 下无纹理纯蓝顶面可复现 `-3~-7 mm` 深度负向塌陷；表面加铅笔纹理并在正常曝光下实测已稳定达标（2026-12-11 独立裸桌复测：铅笔涂痕蓝块 `1280×800` 测高 `39.97 mm` / 误差 `-0.33 mm` / RGB-D vs 腕部 3D 差 `0.52 mm`、`848×530` 测高 `39.36 mm` / 误差 `-0.94 mm` / 30 帧 `100.0%` 零空洞 / RGB-D vs 腕部 3D 差 `1.87 mm`）；用户后续采用的物块均会在表面做铅笔涂痕（或更换带纹理粗糙度的新蓝块，若更换需同步复核 HSV 阈值、实测边长与 `848×530` 深度稳定性），软件侧顶面测高仍须先向内腐蚀 `2–3 px` 再取中值/高分位数，关键测高或疑似塌陷时切/采 `1280×800`。
  3. **严禁纯深度对 `40×40 mm` 小方块自由拟合平面求倾角**：平放蓝块都会被算出 `21°–30°` 假倾角；倾角与朝向必须依赖 RGB 几何特征或腕部相机，深度仅用于测高与消歧。
  4. **规避 45° 斜拍顶面简易阈值质心偏移**：单纯靠亮度/粗高度阈值切顶面取 2D 均值易混入朝向镜头侧（`+X`）立面上棱边，产生 `+2~+4 mm` 系统 `+X` 偏移；Task 2 感知应采用严谨的 3D 顶面切片/标定 3D 立方体轮廓几何拟合，并充分利用 M2.1 腕部 IBVS 与 M2.2 Look-at-Both（$\mathbf{p}_{\text{green}} - \mathbf{p}_{\text{blue}}$ 作差抵消同向残差）。
  5. **冷光灯色偏与 AE/AWB 全程开启（方案 A）**。冷光灯下深色/黑色背景易泛蓝（HSV 饱和度可达 `160`），蓝块掩膜需提高饱和度下限（如 `S >= 165`）。每次开流前同时开启 `OB_PROP_COLOR_AUTO_EXPOSURE_BOOL`、`OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL` 和 `OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL`，按 `ae_warmup_s` 预热（默认 `1.5 s`），取有效帧做裸桌自检，整个取流期间保持三项开启，退出时由 `close()` 在停流前再次启用。2026-12-18 实机确认，手动曝光、增益和白平衡寄存器始终读出上电默认值，帧元数据也未提供自动收敛值。关闭 AE 会立即切回默认手动曝光，亮光下灰度从 `141.5` 降至 `126.9`。2026-12-11 的手动 `exp=156/gain=16` 欠曝记录中，蓝块灰度为 `53`、深度塌陷 `-6~-7.5 mm`，`bare_table_blue_exp156` 自检失败（内点率 `0.187`）。开启 AE 后，`bare_table_blue_ae` 自检通过（内点率 `0.498`），灰度回升至 `136`，`1280×800` / `848×530` 测高误差分别为 `-0.33/-0.94 mm`。
  6. **严格裁剪工作区 ROI 与开机机位自检（注意裸桌自检盲区）**：Gemini 305 视野右侧存在灰色主臂与鼠标手，目标分割与 M2.2 人手侵入检测必须裁剪至 `workspace_xy_mm` 投影 ROI 内（忽略桌面未精测的 4 处草标贴点，其偏差达 `10–24 mm`）；程序启动时需用裸桌点云对比 `bare_table_plane_rgb_cam` 做防呆自检（法向 `> 1°` 或高度 `> 3 mm` 报警）。**特别注意**：裸桌自检对沿桌面的水平平移和面内偏航不敏感（2026-12-11 从臂底座右移约 `80 mm` 时裸桌自检仍以 `0.50° / -2.61 mm` 通过），因此需配合桌面物理定位标记，并在重新夹紧底座/支架后做棋盘格水平复检或重标。
  7. **区分视觉外参误差与机械夹爪形变 / 腕部评估口径**：单侧活动指闭爪会侧推方块 `14–16 mm` 并产生 `3.2–5.5 mm` 非对称柔度扭转，绝不可用夹持瞬时编码器 TCP 反向修正 `T_base_ext`；腕部相机 3D 真值评估禁止用 4 角手点 `IPPE_SQUARE`（内缩 1–2 px 会导致 Z 偏 4–6 mm），应使用已知平面高度的 3D 轮廓 IoU 拟合。

## 任务规划原则

- 进行任务与技术规划时，不必局限于当前已有的任务场景。
- 若算法或模型能够实现更强大的功能，可主动向用户推荐新的任务方向，由用户评估是否搭建对应的任务场景。
- 推荐新任务须以现有主体硬件不变为前提（如 SO-ARM101 Pro 主从臂、腕部 USB 相机与外置 Orbbec Gemini 305 深度相机）。
