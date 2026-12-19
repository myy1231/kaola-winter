# Task 2 腕部时序与缓降对照

## 2026-12-20 棋盘格与同步诊断

- 实机采集已由现有会话 `outputs/wrist-latency-calib/session-20261220-021457` 完成。三轮 8×5 棋盘格、24.86 mm、腕部 1280×720、combo 轨迹。用下方命令在独立目录复算，避免覆盖采集报告。
- 本轮离线复核通过。速度相关建议值 57.77 ms。采集时 25 ms、复算时工作树配置 56 ms、建议值三组对应的静物 XY 标准差中位数为 1.21 / 0.66 / 0.72 mm，伪速度 P95 中位数为 28.6 / 21.2 / 21.4 mm/s，超过 25 mm/s 共 47 / 20 / 21 帧。每轮建议值按工具各轮估计计算。报告和终端按当前配置标注对照组。棋盘格结果不能代替蓝块闭环验收。
- 实机入口带 `--motion-log` 时记录控制线程消费的观测。按 `sample_id` 关联 `pick_sample` 或 `descent`、`pick_decision` 及流式动作的 `pick_stream`。后者记录写入返回或拦截时刻，实际下发角见相邻 `stream.sent`。平滑运动中额外的腕部复核记为 `pick_guard`。各 `*_s` 时间点使用同一单调时钟，外层 `t` 为日志启动后的相对秒数。
- 从 `frame_seq`、`receive_s`、`exposure_est_s`、`joint_s`、`joint_deg`、`history_start_s`、`q_image_deg` 核对曝光估计与关节历史。无新帧时接收信息为空，`obs_s` 可仍指向上一帧。曝光估计早于历史起点时插值会夹到端点。
- 受监护按[手册](Task2实机调试与协作学习手册.md)先做只读检查与悬停验证。需要原图时在主入口参数中同时提供 `--motion-log <本轮目录>/motion.jsonl --wrist-frames <本轮目录>/wrist`，图像目录须尚不存在。后台最多排队 8 帧。核对 `raw_png` 文件存在、`queue_full` 和退出时 `wrist_frames_closed.failed`，缺图不能当作相机断帧。原图默认关闭，需预留磁盘空间并对照有无存图的控制周期。待实机检查日志配对、耗时、静止块误报和移动保护。

```bash
.venv-arm/bin/python -m task2_visual_servoing.scripts.calibrate_wrist_latency \
  --replay outputs/wrist-latency-calib/session-20261220-021457 --out-dir "$(mktemp -d)"
```

<a id="speed-counts"></a>

### 2026-12-20 超速次数与缓降中断次数

取上述三轮固定棋盘格数据，按 [标定脚本](../task2_visual_servoing/scripts/calibrate_wrist_latency.py) 的 `_run_replay` 读取各轮数据，调用 `analyze_trial` 时分别设 `current_latency_s=0.025` 和 `0.056`。统计 `analyze_trial` 返回的 `stability.current`，对运动评估段的 `t_vis` 做相邻差分，只取 `0 < dt ≤ 150 ms` 与 `speed_mm_s` 配对。三轮共 676 次有效测速，超过 25 mm/s 的次数从 47 降至 20。56 ms 下三轮分别有 8、5、7 次。按接收间隔分组，短于 30 ms 的有 19/170 次超限，其余为 1/506。30 ms 仅用于描述分布。固定补偿能改善图像与关节姿态的配对，但不会改变相邻帧接收间隔。

另查 `outputs/task2-so101-runs/` 下 12 月 20 日的 `motion.jsonl`。筛选 `event=descent` 且 `speed_mm_s` 非空的记录，按 `state.reason` 核对中断。00:31:19 的 154 次有效测速无超限，5 次中断均因无法测速。01:22:26 的 124 次有效测速中有 5 次超限，旧策略每次立即退出缓降，3 次回抬、2 次近悬停保持。两轮第 6 次均人工停止。后续用同版本蓝块实测分别统计有效测速超限、暂停后恢复、回抬和整轮抓取结果，避免把同一轮内的多次重试当作独立抓取。

## 2026-12-20 三种缓降策略的离线对照（`26fae9f` 历史基线）

[时序入口](../task2_visual_servoing/scripts/compare_ibvs_timing.py)从已对准的 `IBVS_DESCENT` 开始，到首次中断、超时或授权 `FINAL_GRASP` 为止。三组共用主入口 `_pick_machine()` 和 `_sample_q()`、腕部跟踪器、实机标定和同一扰动序列。`instant` / `trend` 对照组显式关闭 `speed_review` 保持纯净对比。

- `instant` 沿用相邻两帧的基座 XY 位移除以接收间隔。
- `trend` 在有三个连续样本时用 XY 对时间的最小二乘斜率模长代替两帧速度，窗口不足时用瞬时速度。
- `review` 由 [SpeedReview](../task2_visual_servoing/control/descent_speed.py) 处理。任一速度超过 25 mm/s 立即保持。瞬时和趋势共用最新样本，同帧同时超限也要等下一张独立图像。复核时趋势仍超过 25 mm/s 且瞬时超过 10 mm/s 则中断，两者均不超过 10 mm/s 才恢复，其余情况保持，达到 250 ms 中断。重复时间戳不提供新证据。暂停清除控制参考与稳定计时，恢复从实测高度推进，保留位移锚点。遮挡、失效、7.5 mm 移位、5 mm 对准、偏航与边界保护仍优先。

### 复现

在仓库根目录运行。输出文件必须是新文件。不传 `--log` 使用固定 30 Hz 和 2 ms 帧龄。

```bash
out=$(mktemp -d)
log=outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/motion.jsonl
.venv-arm/bin/python -m task2_visual_servoing.scripts.compare_ibvs_timing --output "$out/fixed.json"
.venv-arm/bin/python -m task2_visual_servoing.scripts.compare_ibvs_timing --log "$log" --output "$out/measured.json"
.venv-arm/bin/python -m task2_visual_servoing.scripts.compare_ibvs_timing --log "$log" \
  --quantize --jitter-px 1 --compensation-ms 25 --scenario static --scenario slow --scenario push \
  --output "$out/stress.json"
.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_ibvs_timing
```

原日志单独复算 110 个三帧窗口，最高 21.11 mm/s。5 个历史超速点均得到 `hold`。每段在中断后缺少连续观测，无法据此推断能否恢复。闭环另取 125 个有效接收间隔及帧龄，按先后拼接、循环复用。各策略从相同状态重新运动并按曝光真值重画，不能将结果当作历史实机轨迹。

一阶关节响应时间常数 38 ms。接收时间减 `--latency-ms` 确定渲染时刻，减配置值或 `--compensation-ms` 回查最近 14 组编码器读数。两者默认均为 56 ms。本轮以 5 ms 计算、3 ms 写入、种子 7 做确定性对照。可用 `--compute-ms`、`--write-ms`、`--bias-deg` 改变耗时及肩轴读数偏置。超时保留旧指令，单槽缓存合并旧帧。检查写前时效、外置位移、相对上次指令的步长以及相对反馈的跟随误差。记录写前拦截及写入生效时已过期的数量。合成图用 HSV，Gemini 为 30 Hz 理想几何观测，未覆盖真实 YOLO、总线、夹爪接触和回抬执行耗时。

### 结果与决策

固定和实测两种时序各 10 场景 × 3 策略，另加 9 组压力对照。下表为实测时序，扰动从虚拟时间 0.65 s 开始。响应按首次保持或中断命令的模拟生效时刻计算。额外下降是从推移开始到退出缓降期间各指令生效时采样的最大下移量。回退列指状态机退出缓降的指令时刻，不代表已经完成回抬。

| 情况 | 两帧瞬时 | 三帧趋势 | 暂停复核 |
| --- | --- | --- | --- |
| 静止、远伸静止 | 均授权下探 | 同左 | 同左，最大 XY 误差分别 0.222、0.120 mm |
| 单帧横向偏移 11 px | 45.57 mm/s 触发中断 | 继续下探 | 保持 118.7 ms 后恢复并授权下探 |
| 单帧漏检、60 ms 断帧 | 均保持后恢复 | 同左 | 均保持 116.9 ms 后恢复 |
| 120 ms 断帧、360 ms 时间戳冻结 | 均中断 | 同左 | 同左 |
| 30 mm/s 慢移，停下行 / 回退 / 额外下降 | 174.0 / 174.0 ms / 1.724 mm | 238.6 / 238.6 ms / 2.123 mm | 174.0 / 238.6 ms / 1.724 mm |
| 350 mm/s 快推，最多 35 mm | Gemini 写前拦截，57.1 / 119.9 ms / 0.339 mm | 同左 | 同左 |
| 画面冻结 360 ms 但时间戳持续更新 | 冻结期间仍写 6 次 | 同左 | 同左 |

固定 30 Hz 下，11 px 偏移使两帧和三帧同时超限，单独使用任一方案都会中断。联合方案等待独立新帧，100 ms 后恢复。慢移首次停止分别为 93.33 / 126.67 / 93.33 ms。压力组模拟 4096 tick 编码器、1 px 抖动与旧 25 ms 补偿，联合方案慢移首次停止延至 238.6 ms，299.4 ms 因 Gemini 移位回退，额外下降 2.22 mm。各项均为单次可复现对照，不代表成功率。

**保留联合方案作离线候选（历史阶段）。** 实测时序下慢移至首次停止已达 174 ms，确认回退时真实水平误差可达 6.998 mm，观测对应过去的姿态。冻结重打时间戳仍可绕过时效判定，固定 30 Hz 时冻结期间甚至写了 11 次。

## 2026-12-20 冻结双层防护、联合测速暂停确认正式启用与真实耗时评估

针对上述两项上线阻塞，完成以下加固并正式在默认配置 `task2_visual_servoing/config/task2.json` 中启用 `state_machine.descent_speed_review`（离线已全量验证，待受监护实机复测）：

1. **双层画面冻结（`restamp`）防护**：
   - **取流层（`core/wrist_stream.py`）**：`WristCameraStream` 默认 `drop_duplicate_frames=True`，对接收到的连续帧先做稀疏快速比对再做全帧 `np.array_equal` 精确校验；逐像素完全相同的驱动/ffmpeg 补帧不刷新 `timestamp_s` 与 `seq`，仅累加只读计数 `duplicate_frames`（记入 `motion.jsonl` 的 `wrist_duplicates` 及超时诊断）。偶发 1 帧补帧被跳过不产生错位尖峰，持续冻结自然在 `wrist_max_age_s = 0.13 s` 内拦截。
   - **跟踪器层（`perception/wrist_tracker.py`）**：`WristBlueTracker.observe()` 对完整图像计算上下半帧 64-bit `zlib.crc32` 摘要（~0.6 ms、无下采样盲区）。若整帧像素零变化且相机 3D 光心位移 `>= 1.5 mm` 或旋转 `>= 0.5°`，立即判为冻结重打时间戳（`velocity_status="frozen_frame"`）并返回 `None`，且锁定冻结标记直到图像内容真正更新（不会因超过 `lost_s` 触发 `reset()` 而漏放一帧）；静态无噪声合成画面下 `q` 不变时零误报。
2. **联合测速与缓降暂停确认升级启用（`control/descent_speed.py`、`control/m21_state_machine.py`）**：
   - 配置显式化为 `state_machine.descent_speed_review`（`enabled=true`, `window_frames=3`, `confirm_timeout_s=0.25`, `resume_speed_mm_s=10.0`, `confirm_instant_mm_s=10.0`, `max_sample_span_s=0.35`），`config/loader.py` 补充边界校验与旧 JSON 缺省回退。
   - `M21StateMachine` 默认按配置启用 `speed_review`；切入 `IBVS_DESCENT` 时调用 `seed()` 写入锚点消除前两帧无趋势空窗；复核期除多帧趋势 `> 25 mm/s` 且瞬时 `> 10 mm/s` 外，新增**连续两帧同向超速**（位移夹角余弦 `> 0.3`）即时确认回退（不误伤单帧反向回弹尖峰）；样本跨度超 `0.35 s` 自动修剪；进入盲区 `final_ready` 同步要求趋势速度 `<= 10 mm/s`。
   - `motion.jsonl` 的 `pick_decision` 新增 `speed_trend_mm_s`、`speed_review`（`idle/pending/confirmed/expired`），与 `sample_id` 一一对应。
3. **更新后的四组离线对照结果（含真实 YOLO + 串口耗时 `--compute-ms 25 --write-ms 8`）**：
   - 复现命令在前述三条基础上追加：`--log "$log" --compute-ms 25 --write-ms 8`。

| 工况组 | `restamp` 盲写次数 / 结果 | `spike`（`review` vs `instant`） | `slow` 30 mm/s（停下行 / 回退 / 额外下降） | `push` 350 mm/s（停下行 / 回退 / 额外下降） |
| --- | --- | --- | --- | --- |
| 固定 30 Hz（5+3 ms） | **`1`**（原 `11`）→ 拦截中断 | `review` 保持 100.0 ms 恢复授权；`instant`/`trend` 误中断 | `93.33 / 126.67 ms / 2.181 mm`（停下行与额外下降同 `instant`） | `60.0 / 60.0 ms / 1.382 mm` |
| 实测间隔（5+3 ms） | **`0`**（原 `6`）→ 拦截中断 | `review` 保持 118.7 ms 恢复授权；`instant` 误中断 | `174.0 / 238.6 ms / 1.724 mm`（停下行与额外下降同 `instant`） | `57.1 / 119.9 ms / 0.339 mm` |
| **实测间隔 + 真实耗时（25+8 ms）** | **`0`** → 拦截中断 | `review` 保持 118.7 ms 恢复授权；`instant` 误中断 | **`199.0 / 263.6 ms / 2.059 mm`**（停下行与额外下降与 `instant` 逐位一致，`stale_at_apply=0`） | **`82.1 / 144.9 ms / 0.735 mm`** |
| 压力组（量化+1px抖动+旧25ms） | **`1`** → 拦截中断 | — | `238.6 / 299.4 ms / 2.220 mm`（Gemini 8.50 mm 移位硬拦截） | `57.1 / 119.9 ms / 0.497 mm` |

- **结论与待实机验证**：在真实 YOLO+串口耗时（25+8 ms）与实测帧间隔下，联合暂停确认方案对 30 mm/s 慢移的**首次停下行时刻（199.0 ms）与额外下降量（2.059 mm）与纯瞬时中断完全一致，无额外下压风险**；单帧尖峰误中断清零；冻结重打时间戳盲写由 6–11 次压至 0–1 次（真机叠加上游取流去重后为 0 次）。以上均为离线验证结果，**尚未完成实机闭环验收**，下一步在用户监护下用真实蓝块完成静止缓降与缓慢推块实机复测，并核对同步原图、`wrist_duplicates`、`speed_trend_mm_s` 与 `speed_review` 日志。
