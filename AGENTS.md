# KAOLA 冬学期考核项目协作约定

## 公共协作规范（Codex 与 Antigravity）

### 新会话恢复项目记忆

1. 新会话首次处理项目任务时，以及切换分支或工作树后，先运行 `git rev-parse --show-toplevel`、`git status --short --branch` 和 `git log -5 --oneline`，确认当前目录、分支、未提交改动和近期进展。跨工作树操作时，先读取目标工作树的 `AGENTS.md`。
2. 根据用户当前目标选择任务，开始分析或修改前按 **“先读摘要与目录，正文按需查”** 原则读取下表对应文档（涉及多个任务时分别读取；分支名仅作线索）：

| 任务（权威分支） | 启动先读（摘要 / 目录） | 专题与正文（按需局部读取） |
| --- | --- | --- |
| Task 1 单臂夹取（`main`） | `docs/项目设备与当前方案.md` 文首至首个 `---`（Task 2 的 12-18/19 柔度与 TCP 精校见 `task2` 同名文档） | 同文档中对应标定、控制与历史检查章节 |
| Task 2 实机与 P0（`task2`） | `docs/Task2视觉伺服与深度感知规划.md` 文首至首个 `---` 及紧随的章节导航（非 `task2` 分支用 `git show task2:<路径>`）；同时只读 `git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md \| sed -n '1,/^---$/p'` | `docs/Task2实机调试与协作学习手册.md`（先看文首目录再按章/锚点读）、`docs/Task2腕部时序与缓降对照.md`（先看文首导航再按锚点读）；非 `task2` 分支统一用 `git show task2:<路径>` 只读查看 |
| Task 2 仿真（`codex/task2-sim`） | `git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md \| sed -n '1,/^---$/p'`（仿真树内直接读本树同路径）及紧随的章节导航；同时只读 `git show task2:docs/Task2视觉伺服与深度感知规划.md \| sed -n '1,/^---$/p'` | `codex/task2-sim` 同文档各 `#sim-*` 锚点章节；对照实机实现时用 `git show task2:<路径>` 只读核对 |
| Task 3 主从臂模仿学习（`task3`） | `task3/README.md` 与 `task3/实机验收.md` 文首至首个 `---`（非 `task3` 分支用 `git show task3:<路径>` 只读查看） | 两文档中的对应命令、操作清单或日期实验记录章节 |
| Gemini 305 标定 / 深度 / 曝光（全活跃分支共用） | 本文件文末 7 条硬约束速查 | `docs/Gemini305标定基线与工程铁律.md`（完整标定指标、脚本口径与实测证据） |

3. **上下文控制原则**：禁止新会话整文件通读大文档（`> 20 KB` 的规划、手册、验收单或长日志）。一律先读文首摘要/目录（通常前 40–80 行），再用关键词搜索或按行号区间局部读取所需段落；跨多文件排查或翻检长日志优先委派只读子代理或脚本过滤，仅带回精炼结论。
4. 核对技术方案、已完成工作、实验结果、待验证项、已知问题和下一步。文档缺失时用 `git worktree list`、`git branch -a` 定位对应版本，必要时用 `git show <分支>:<路径>` 只读查阅并注明来源。避免把其他分支的实现当作当前工作树的状态。
5. 文档、代码或用户最新说明有冲突时，先核查并告知用户，明确尚未确认的部分。仅在缺失信息影响决策时询问用户。
6. **上下文压缩提醒**：完成大阶段调研、排错或长文档核对，准备切换至编码或下一子任务，且本轮已读入大量文件或日志时，主动提醒用户可输入 `/compact`（或 `/compact <下一步指令>`）清理上下文。

### 维护项目记忆

- 完成功能、实验或重要技术决策后，在对应任务文档中更新进度、决策及原因、已知问题和下一步。保留用户要求跟进的问题，确认后补记结论。
- 任务较长时主动分阶段同步，不等整项结束。完成一个独立子任务、跑通一组可复现实验、确认或推翻关键假设、发现影响其他任务的阻塞，或改变共用接口、配置、验收口径时，立即更新相应记录。暂停、交接或结束会话前如有尚未记录的实质进展，补记已做工作、未验证部分和下一步。无需为重复试跑逐帧记流水账。
- 实验记录注明日期、关键配置、复现方法和结果，区分离线验证、实机验证与待验证项。受设备限制时写明待测条件、操作步骤和验收标准。
- **同步维护“文首摘要 + 章节导航 + 后续正文/历史记录”分层结构**：每次发生新的更改需要更新项目记忆时，必须同时维护文首摘要（首个 `---` 之前）、章节导航与后续正文三部分——① 在文首摘要同步刷新最新基线、关键结论、当前阻塞与下一步，保持精炼；② 新增、调整或拆分子章节/锚点时同步更新导航表与链接；③ 将详细实现、实验数据、复现步骤与历史故障归档写入后续正文或专题文档，确保摘要与正文口径一致。严禁只改正文漏改摘要，也禁止把长细节堆进文首摘要或 `AGENTS.md` 导致膨胀逼近 `24 KB` 自动截断上限。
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

- 用户是组长兼算法负责人。已购设备为 Seeed Studio SO-ARM101 Pro 主从臂套件、刚性固定在从臂第 5 轴（`wrist_roll`）夹爪主体的腕部 USB 相机（开合夹爪时相机不动）及外置 Orbbec Gemini 305 深度相机；上位机为 Windows 电脑，正式运行环境为 **WSL2 + Ubuntu**。
- **Task 1（单臂夹取，已闭环）**：识别粉色框内蓝色物块并移至橙色框内桌面；设备细节、历史检查结果与待验证项见 [项目设备与当前方案.md](docs/项目设备与当前方案.md)。
- **Task 2**　从臂配合腕部 USB 相机和 Gemini 305，主臂停用。M2.1 用腕部 IBVS 追抓，M2.2 用外置 RGB-D PBVS 叠放。实机状态机、门限和操作步骤查 `task2` 的规划与手册。本树只做[离线验证](task2_visual_servoing/README.md)。
  - **独立基线约定**：Task 2 代码位于独立目录 `task2_visual_servoing/`，**严禁直接修改 Task 1 基线代码（`src/kaola_arm/`、`src/kaola_vision/`、`src/run_pick_place.py` 等）与 `config/local.json`**；底层能力仅显式迁移或只读复用。
- **Task 3（主从臂模仿学习）**：在独立 `task3` 分支推进（`git show task3:task3/README.md`）；旧 [第二阶段模仿学习规划.md](docs/第二阶段模仿学习规划.md) 与 `stage2_imitation/` 仅作参考。

## Task 2 仿真平台分工与共有项目记忆

**负责人**　仿真平台由创建 `codex/task2-sim` 的 Codex 仿真专责会话独立维护，工作树为 `~/projects/kaola-winter-task2-sim`。除非用户明确交接，其他会话只读查阅、运行已有离线验证或在自己的进度摘要中提出需求，不另起平台实现，不修改平台代码、场景和专属测试。

**并行边界**　`task2` 继续负责 P0 感知与控制、时序回放、缓降策略对照、同步诊断和实机验收，可独立维护相应脚本和测试。仿真专责会话负责通用仿真接口、扰动与评估工具、MuJoCo 场景和物理验证，复用已提交的 P0 成果。共用接口有变动时，维护方写明输入输出、单位、时间戳语义、兼容性及受影响的测试，另一方核对后再适配。

P1 几何与 P2 动力学的进度见[仿真记录](docs/Task2离线仿真方案与验证记录.md)，现场待办及验收条件见[当前交接](docs/Task2离线仿真方案与验证记录.md#sim-handoff)。

### Task 2 Agent 调用仿真

处理视野、碰撞、下探失锁、夹持或释放问题时，主动按[离线验证选型与回报](docs/Task2离线仿真方案与验证记录.md#sim-agent)选择能复现该问题的最小实验。其他工作树的 Agent 可在本树只读运行已有脚本，报告写入独立临时目录。无需组长操作设备。涉及当前 P0 控制改动，先在 `task2` 验证实际版本，再按需做仿真对照。

回报时写清实际加载的版本、场景、关键指标、首个失败点和报告路径。区分脚本执行、仿真判据与实机验收。默认场景未覆盖目标摆位或代码版本时，说明缺口，不把结果外推到实机。

### 两个工作树如何同步

两份摘要共同构成 Task 2 的最新进度。每次开始 Task 2、切换阶段或准备改共用接口时，先核对本树未提交改动，再从任一工作树只读查看两份已提交摘要。

```bash
git show task2:docs/Task2视觉伺服与深度感知规划.md | sed -n '1,/^---$/p'
git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md | sed -n '1,/^---$/p'
```

- 任务完成或达到上文的阶段性同步条件时，`task2` 维护实机规划，`codex/task2-sim` 维护仿真记录。摘要放在文首第一条分隔线之前，写明日期、基线或证据、已验证范围、阻塞、对另一方的影响与下一步。详细过程放对应专题文档，保留历史结论和复现条件。
- 同步时只提交本方负责的内容。提交后用上述命令核对可见性。对方要使用新结果时记录来源分支与提交，区分“已知进展”和“本树已集成”。分支缺失时按公共规范定位并注明缺口。共享记忆不要求切换对方工作树、复制未提交文件或合并分支。

## Task 2 仿真工作树协作约定

仅适用于 `codex/task2-sim`。从 `task2` 的 `e58b0c3` 建立，位置为 `~/projects/kaola-winter-task2-sim`，使用普通 Git worktree。与 `~/projects/kaola-winter` 共用 Git 仓库，各有工作目录和暂存区。

1. **先确认操作目录。** 处理仿真任务时在仿真树根目录执行公共检查，核对分支。若会话仍在原目录，显式指定仿真工作目录。编辑、测试输出、暂存和提交均留在仿真树或其专用临时目录。不要切换、清理、暂存或提交原树的文件。
2. **按任务分工。** 先查[仿真分工与基线](docs/Task2离线仿真方案与验证记录.md#sim-worktree)，再按下表定位实现。P0 联合测速、缓降复核、轻量时序实验和实机调试由 `task2` 负责。
3. **减少重叠改动。** 新仿真代码、场景和测试优先放在 `task2_visual_servoing/` 下独立模块中。默认只读复用控制、感知、配置、实机入口及现有 P0 仿真脚本。需要改共用接口时先查 `task2` 的最新提交和在做的改动，协调接口归属。离线运行不连接串口或相机，不改共享 Python 环境，不向原树回写日志或报告。
4. **同步有据可查。** 需要 P0 结果时先用 `git log --oneline HEAD..task2` 查看已提交进展，按需用 `git show task2:<路径>` 只读核对。记录实际采用的提交、配置与验证范围，未引入的改动只记为外部分支进展。不可直接复制原树未提交代码、整份覆盖项目记忆或自动合并。里程碑写入仿真记录文首，由 `task2` 按需只读核对。

## Task 2 按需读代码与同步记忆

下表路径相对 `task2_visual_servoing/`。先按[模块索引](task2_visual_servoing/README.md)核对本树实现、配置和日志，涉及实机行为再用 `git show task2:task2_visual_servoing/<路径>` 核对该分支。沿数据流追到决策与执行处。

| 本次问题 | 优先核对 |
| --- | --- |
| P1 坐标、双块场景与轨迹 | `sim/geometry.py`、`sim/scene.py`、`sim/trajectory.py`、`sim/sensors.py`，`scripts/check_mujoco_alignment.py`、`scripts/check_mujoco_scene.py`、`scripts/check_mujoco_trajectory.py`、`scripts/check_wrist_housing.py`、`scripts/check_loaded_jaw.py`，`tests/test_mujoco_geometry.py` |
| 低位遮挡、双流时序与故障 | `sim/foreground.py`、`sim/low_view.py`、`sim/visibility.py`、`sim/timing.py`，`scripts/check_plunge_visibility.py`、`scripts/compare_plunge_guards.py`、`scripts/replay_preclose.py`、`scripts/compare_mujoco_timing.py`，`tests/test_low_view.py`、`tests/test_mujoco_timing.py` |
| P2 舵机响应与夹持 | `sim/response.py`、`sim/jaw_drive.py`、`sim/dynamics.py`、`sim/contacts.py`，`scripts/fit_mujoco_response.py`、`scripts/fit_mujoco_jaw.py`、`scripts/fit_jaw_response.py`、`scripts/fit_mujoco_contact.py`，`tests/test_servo_response.py`、`tests/test_jaw_drive.py`、`tests/test_mujoco_contact.py` |
| 转运、释放与实拍对照 | `sim/transport.py`、`sim/recorded_rgbd.py`，`scripts/replay_mujoco_stack.py`、`scripts/align_recorded_rgbd.py`、`scripts/replay_recorded_transport.py`、`scripts/check_held_projection.py`，`tests/test_mujoco_stack.py`、`tests/test_recorded_rgbd.py` |
| M2.1 腕部追踪、测速、暂停与回抬 | `scripts/run_task2_pick_stack.py` 的 `_pick_machine`、`_run_pick`、`_sample_q`，`core/wrist_stream.py`，`perception/wrist_tracker.py`，`control/ibvs_controller.py`、`control/m21_state_machine.py` |
| 相机与编码器时差、原图与日志配对 | 先用 `git show task2:docs/Task2腕部时序与缓降对照.md` 按导航查阅，再查实机入口的 `_WristFrames` 和 `_run_pick`、`scripts/calibrate_wrist_latency.py`、`perception/wrist_latency.py`、`tests/test_wrist_latency.py`，对照采集报告、`config/task2.json` 与实机入口的历史插值 |
| Gemini 测高、遮挡、M2.2 叠放 | `perception/gemini305_rgbd.py`、`perception/cube_model_rgbd.py`，实机入口的 `_StackVision`、`_run_stack`、`_execute_stack_move`，`control/pbvs_controller.py`、`control/m22_state_machine.py` |
| 轻量仿真与模型差异 | `scripts/test_ibvs_sim_offline.py`、`scripts/test_task2_pbvs_sim_offline.py`、`core/kinematics.py`、`core/servo_bus.py` 与[原模型说明](models/so101/mujoco/README.md) |

- **同步规则**　本树的 Task 2 项目记忆只更新[仿真记录](docs/Task2离线仿真方案与验证记录.md)的摘要、导航与正文。跨树结论、接口变化和实机需求写入摘要。实机规划、手册和腕部时序记录由 `task2` 维护，本树三份副本仅作历史快照，不在此更新。入口或长期约定变化再更新本节。
- **区分验证范围**　分开记录已讨论、已实现、离线通过、实机采集和实机闭环验收。注明数据日期、机位、配置和适用条件。复测改善后保留历史故障及复现条件，更新当前结论，避免把压力测试参数当作实测常态，或把标定建议当作生效配置。
- **运行边界**　保留轻量仿真，MuJoCo 仅用于可选离线验证。实机 IBVS/PBVS 不依赖 MuJoCo，禁止向正常闭环提供仿真真值。Task 2 的场景扩展放在独立目录，原 Task 1 模型和资产只读复用。

## Gemini 305 标定基线与硬约束速查（2026-12-11 重固机位封板）

- **生效封板**：[final_gemini305_calibration.json](outputs/gemini305-eval/session-20261211-190139/06_highprec_calib/final_gemini305_calibration.json)（Task 2 副本位于 `task2_visual_servoing/config/gemini305_calibration.json`，严禁修改 Task 1 `config/`；2026-12-09 旧机位已停用）。完整标定参数、脚本实现、Z 补偿口径与历史实测证据见 [Gemini305标定基线与工程铁律.md](docs/Gemini305标定基线与工程铁律.md)。
- **7 条编程与实机硬约束（必须遵守）**：
  1. **分档视差校正与预设**：所有绝对 3D 反投影按分辨率套用 $z_{\text{true}} = \frac{1}{1/z_{\text{meas}} + c}$（读取 `disparity_shift_c_inv_mm`，`1280×800` 与 `848×530` 严禁混用；仅用高纹理黑白棋盘格拟合 $c$，严禁纳入纯色物块）；统一 `Default` + `SW_TD1`，禁用 `Close Range Default`，预热并丢弃有效深度 `< 75%` 起始脏帧。
  2. **无纹理塌陷防护**：物块表面须带铅笔涂痕（更换新块需复核 HSV、边长与 `848×530` 稳定性）；顶面测高先内腐蚀 `2–3 px` 再取中值/高分位数，关键测高或疑似塌陷切 `1280×800`。
  3. **禁纯深度求小块倾角**：`40×40 mm` 小方块禁止纯深度自由拟合平面求倾角（会出 `21°–30°` 假倾角），倾角与朝向依赖 RGB 或腕部相机。
  4. **规避 45° 斜拍质心偏移**：禁用亮度/粗高度阈值均值切顶面（易混入 `+X` 立面棱边偏 `+2~+4 mm`），采用标定 3D 立方体轮廓/顶面几何拟合，并结合 M2.1 IBVS 与 M2.2 Look-at-Both 相对作差。
  5. **冷光灯色偏与 AE/AWB 全程开启（方案 A，2026-12-18 定版）**：蓝块掩膜提高饱和度下限（`S >= 165`）；开流前同时开启彩/深 AE 与彩 AWB，按 `ae_warmup_s`（默认 `1.5 s`）预热，取流全程保持开启、`close()` 停流前再次启用；**禁止读手动寄存器锁曝光**（实测恒为上电默认值，关 AE 会欠曝塌陷）。
  6. **ROI 裁剪与开机自检盲区**：分割与人手检测严格裁剪至 `workspace_xy_mm` 投影 ROI（屏蔽右侧灰臂与鼠标手，忽略草标贴点）；裸桌自检门限法向 `≤ 1°`、高度 `≤ 3 mm`、内点 `≥ 40%`，但**对水平平移与面内偏航不敏感**，重夹底座/支架后须靠桌面定位标记并做棋盘格复检或重标。
  7. **区分外参误差与机械形变 / 评估口径**：单侧活动指闭爪会侧推 `14–16 mm` 并产生非对称柔度扭转，严禁用夹持瞬时编码器 TCP 反向修正 `T_base_ext`；腕部 3D 真值评估禁用 4 角手点 `IPPE_SQUARE`，改用已知平面高度的 3D 轮廓 IoU 拟合。

## 任务规划原则

- 进行任务与技术规划时，不必局限于当前已有的任务场景。
- 若算法或模型能够实现更强大的功能，可主动向用户推荐新的任务方向，由用户评估是否搭建对应的任务场景。
- 推荐新任务须以现有主体硬件不变为前提（如 SO-ARM101 Pro 主从臂、腕部 USB 相机与外置 Orbbec Gemini 305 深度相机）。
