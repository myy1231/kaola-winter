# `codex/task2-sim` 工作树文档优化建议

> - **生成日期**：2026-12-20
> - **适用目标**：`~/projects/kaola-winter-task2-sim`（分支 `codex/task2-sim`，当前审查基线 `abbbcd4`）
> - **说明**：遵循用户指示，本次审查对话未修改 `codex/task2-sim` 工作树中的任何文件（该工作树有仿真专责会话并行开发中）。本文列出该工作树后续可按需落地的 `AGENTS.md` 与 `README.md` 优化清单，供你或仿真专责会话独立执行。

---

## 1. `AGENTS.md` 优化建议（当前 19,989 B / 123 L，占 24 KB 截断上限 83%）

按本次已在 `main`、`task2`、`task3` 落地的同一口径，建议做以下 4 项调整（**不压缩文末 7 条 Gemini 305 硬约束**；调整后预计可由 `19,989 B` 降至约 `18.8 KB`，同时消除跨分支误读旧文档的风险）：

### 1.1 同步“新会话恢复项目记忆”表的权威分支标注（对应 A1）

- 将 `### 新会话恢复项目记忆` 的 5 行速查表与 `task2` / `main` / `task3` 保持逐字一致，明确各任务文档归属分支（`main` / `task2` / `codex/task2-sim` / `task3`），并在非归属分支注明改用 `git show <分支>:<路径>` 只读查看。

### 1.2 修复“按需读代码与同步记忆”中指向本树过期副本的链接（对应 A1，高优）

- **现状问题**：`codex/task2-sim` 工作树内保留的 3 份 `task2` 侧文档均为旧副本：
  - `docs/Task2腕部时序与缓降对照.md`（本树 **2 KB** vs `task2` 最新 **32 KB**）
  - `docs/Task2视觉伺服与深度感知规划.md`（本树 **59 KB** vs `task2` 最新 **71 KB**）
  - `docs/Task2实机调试与协作学习手册.md`（本树 **70 KB** vs `task2` 最新 **77 KB**）
- **建议改法**：
  1. 在 `## Task 2 按需读代码与同步记忆` 表格的“相机与编码器时差、原图与日志配对”行中，把 `` `[腕部时序与缓降对照](docs/Task2腕部时序与缓降对照.md)` `` 改为显式只读指引：`git show task2:docs/Task2腕部时序与缓降对照.md`（注明本树副本仅作历史快照，不作权威）。
  2. 在 `- **同步规则**` 中明确：`codex/task2-sim` 只更新本树权威文档 `docs/Task2离线仿真方案与验证记录.md`，**不在本树修改 `Task2视觉伺服与深度感知规划.md`、`Task2实机调试与协作学习手册.md`、`Task2腕部时序与缓降对照.md` 的旧副本**；需要跨树同步的结论与接口需求写在仿真记录文首摘要即可。

### 1.3 移除过时的“仿真平台接下来的工作”大表 + 补齐仿真专责代码入口（对应 A2）

- **现状问题**：
  - `### 仿真平台接下来的工作`（1,144 B）仍把 P1 第一～四步列为待办，但 `codex/task2-sim` 截至 12-20 已落地坐标对齐、双块双相机场景、轨迹回放、低位同色前景与双流回放/压力测试，下一步已转入“复核异议拦截、深度边缘空洞与姿态偏差 → P2 动力学接触”。
  - `## Task 2 按需读代码与同步记忆` 表格缺少 `codex/task2-sim` 独有的 `sim/` 模块与仿真校核脚本入口。
- **建议改法**：
  1. 删除 `AGENTS.md` 中的 `### 仿真平台接下来的工作` 表格，在 `**并行边界**` 末尾补一句指向本树 `docs/Task2离线仿真方案与验证记录.md` 维护最新 P1/P2 路线（若该表中有尚未写入仿真记录的 P2 验收条目，先确认已在仿真记录保留）。
  2. 在 `## Task 2 按需读代码与同步记忆` 表格中新增或扩充两行仿真专责入口（路径相对 `task2_visual_servoing/`）：
     - **MuJoCo 坐标对齐、双块场景与轨迹碰撞**：`sim/geometry.py`、`sim/scene.py`、`sim/trajectory.py`、`sim/sensors.py`、`scripts/check_mujoco_alignment.py`、`scripts/check_mujoco_scene.py`、`scripts/check_mujoco_trajectory.py`、`scripts/check_wrist_housing.py`、`scripts/check_loaded_jaw.py`、`tests/test_mujoco_geometry.py`
     - **低位同色前景、双流时序与压力测试 / P2 响应**：`sim/foreground.py`、`sim/low_view.py`、`sim/visibility.py`、`sim/timing.py`、`sim/response.py`、`scripts/check_plunge_visibility.py`、`scripts/compare_plunge_guards.py`、`scripts/replay_preclose.py`、`scripts/compare_mujoco_timing.py`、`scripts/fit_mujoco_jaw.py`、`scripts/fit_mujoco_response.py`、`tests/test_low_view.py`、`tests/test_mujoco_timing.py`、`tests/test_servo_response.py`

### 1.4 保留项说明

- `## Gemini 305 标定基线与硬约束速查` 维持原样不压缩（与 `main`/`task2`/`task3` 一致）。
- `## Task 2 仿真工作树协作约定` 整体清晰有效，仅顺手核对其第 4 条末尾“里程碑同步本树规划”是否同步改为“里程碑写在仿真记录文首摘要，由 `task2` 侧按需只读同步”，与 1.2 口径保持一致。

---

## 2. `README.md` 优化建议（与 `main`/`task2`/`task3` 对齐）

| 目标文件 | 建议操作 | 内容要点 |
| --- | --- | --- |
| 根目录 `README.md`（新建） | 参考 `git show task2:README.md` 同步基础框架 | 顶部横幅标注 `当前分支：codex/task2-sim — Task 2 MuJoCo 离线仿真与物理验证平台`；快速上手命令指向 `test_mujoco_geometry.py`、`test_low_view.py`、`test_mujoco_timing.py`、`test_servo_response.py` 与 `docs/Task2离线仿真方案与验证记录.md` |
| `task2_visual_servoing/README.md`（新建） | 参考 `git show task2:task2_visual_servoing/README.md` | 增补 `sim/` 目录说明、`sim/data/` 标定数据说明、常用 MuJoCo 校核与压测脚本入口，以及“离线运行不连接串口或相机、实机不依赖 MuJoCo”的边界说明 |
| `stage2_imitation/README.md`（微调） | 与 `task2` 完全一致 | 文首增加归档提示横幅，指明正式 Task 3 在 `task3` 分支 |
| `models/so101/mujoco/README.md`（微调） | 与 `task2` 完全一致 | 增补“本目录为 Task 1 只读基线，Task 2 场景扩展独立在 `codex/task2-sim` 的 `task2_visual_servoing/sim/`”提示，并将示例命令中的硬编码路径改为相对路径 |

---

## 3. 执行与提交注意事项

1. 动笔前先运行 `git status --short --branch` 核对当前并行会话的未提交源码，将代码改动与文档改动分两条 commit 提交，避免混入同一提交。
2. 文档修改完成后，建议运行 `git diff --check`、检查所有 Markdown 链接有效性与 `AGENTS.md` 字节数（确认远离 `24 KB` 截断上限），且不改动 `outputs/task2-sim-jaw/session-20261220-0300`（`test_mujoco_geometry.py` 单测依赖）。
