# Task 2 腕部时序与缓降对照

## 当前摘要与记录导航

- **12 月 23 日 [闭爪成功口径](#assumed-grasp-log)**　正式入口默认按夹取成功抬升。读 `pick_grip.holding_mode` 区分默认假定与反馈核验。

- **12 月 22 日 [抬升复核记录](#post-lift-check)**　新增持物读数与逐帧索引，双路保存时校验抬升 RGB-D。历史记录无触发读数或复核原图，待近中区实测。

- **12 月 22 日 [初始悬停对照](#hover-prealign)**　新增 `pick_decision.hover_prealign` 与配对回放。8 个起点六档对照均更早进入缓降，闭爪前 XY 误差有增加，待同摆位实测。

- **12 月 22 日 [下探微调](#plunge-trim)**　`M2.1 plunge` 的 `smooth_done.trim_plateau` 记录是否提前停调。已见实机触发，待同摆位对照闭爪和抬升。

- **12 月 22 日 [双机缓降回放](#dual-replay)**　新增离线 `--dual-camera`，5 段 453 帧均生成计划。记录原图与 Gemini 同周期估计，实机日志格式不变。待同中心分角度实机复测。

- **12 月 22 日 [Gemini 遮挡定位](#partial-edges)**　新增仅供观察的坐标与边缘误差，19:30 实录按原图去重共 1 张常规、26 张遮挡。离线通过，待实机核对显示与停等。

- **12 月 22 日两段预调角、F6 停稳与抬升视觉复核日志**　[新增事件与字段](#pre-tilt-plunge-v2)。`pick_plunge` 新增 `plunge_mode` 与 `pre_tilt_z_mm`；新增 `pick_pre_tilt_done`、`pick_pre_tilt_recheck` 与 `pick_post_lift_verify` 事件；`grip_sample` 新增 `tick_delta`、`settled`、`post_goal_s`（旧日志可缺省）。`T_tool_cam` 重标暂缓为重点待修对象，保持暂停实抓。
- **12 月 21 日晚双相机诊断与 3D 拟合**　[3D 拟合耗时与双机一致性日志](#wrist-calib-3dfit)。`WristBlueTracker` 开启 `fit_3d_cube=true`，6 份实录流式耗时中位 `1.27 ms`（P95 `2.11 ms`）；`pick_decision` 与 `pick_plunge` 新增 `dual_camera_xy_diff_mm`、`dual_camera_delta_xy_mm`、`dual_camera_tool_delta_xy_mm`，超 `2.5 mm` 拒绝进入下探。
- **19:12 接触停机**　[只读、悬停、俯角与下探实录](#field-1221)。固定指碰块，疑似顶棱。实机采用预抓下限 20°，指定 18° 后仅作离线验证。下探越界新增停止事件与冻结回读标志。[静止入爪日志](#static-entry)区分计划让位和实测跟随误差。
- **12 月 21 日腕部原图**　[CPU 重跑检测和决策](#raw-descent)覆盖 938 帧，另查 35 帧贴近夹指的跟踪图。预抓允许略高接入后 8 段完整缓降均生成计划，其中 2 段触发更早，另有 1 段人工中断。后续反馈来自旧日志，实机待测。
- **静止缓降**　[悬停趋势与卡点字段](#static-descent)加入 `pick_decision`。默认平放从缓降起免推块测速和移位检查，仍须腕部对中与相机在线。待实机验收。
- **12 月 21 日静止块**　[末段在线时效](#plunge-feedback)看 `gemini_capture_s`，不再依赖检测结果。可用[闭爪前后五轴、逐拍负载和分轴预紧](#static-lift)区分夹持和离桌故障。仅离线验证，待受监护复测。
- **单抓临时对照**　[悬停对中选项与日志](#hover-xy-trial)仅放宽进入缓降的 XY 容差，单次生效。22:42 已进入下探，[第 12 步偏高冻结](#plunge-feedback)。途中高度暂停线改为 3.5 mm，开启移位检查时自遮挡窗口改为 4 s，闭爪前仍 <3 mm。新控制仅离线通过。
- **12 月 20 日 22:22**　[首个跟踪样本写前超时](#hover-expiry)仅 1 次，下一拍恢复。后续掉高回抬与持续失配见[悬停记录](Task2视觉伺服与深度感知规划.md#hover-pitch-limit)。F4 约束重解仅离线验证，未改时效和日志接口。
- **12 月 20 日 22:15**　排查实机 `213912-VW8njt`（`IBVS_DESCENT 129/129` 零缺测、`pick_plunge_guard 94/94 ok=True`，第 `43/99` 步报 `Plunge feedback failed to recover within 1 s`），修复 [肩轴零上抬余量、饱和代偿死锁、分方向原始 tick 包络与任务空间到位微调](#plunge-feedback)，补齐 14 项下探回归测试并离线全通，待受监护实机复测。
- **12 月 20 日 21:35**　排查 `205521-rCYrLX` 末段前外置观测消失与反复回抬，接入 [Orbbec FIFO 积压排空、流式 3.96° 重力预紧承接、遮罩边缘漏色几何过滤与正向 FK 自遮挡盲区守卫](#plunge-feedback)。`213912-VW8njt` 实机已验证 `pick_plunge_guard 94/94 ok=True`（零误取消）。
- **12 月 20 日 20:51**　[从臂 USB/IP 断线与恢复](#serial-exclusion)已完成只读核验。启动最多恢复一次，运动中不重连。
- **生效基线（2026-12-20）**：默认启用 `56 ms` 腕部延迟补偿、三帧联合测速 + 暂停复核（`descent_speed_review`）、逐像素去重与全帧 64-bit CRC32 双层冻结防护、Linux 串口设备互斥锁及 YOLO CUDA Graph 加速（静臂实测 `19.46 → 28.93 Hz`，组合同步巡检与后台叠加待实机复测）。
- **12 月 20 日晚**　[静止蓝块缓降](#gemini-pick)两轮到预抓位。19:33 横偏 5.055 mm 未闭爪。[末段反馈](#plunge-feedback)与低位起身已离线回归，未实机复测。
- **12 月 20 日双 RGB 已接入**　[单彩色取流和移位保护](#rgb-guard)通过离线测试。两轮共 217 帧静止块均在窗内，四摆位 8 mm 合成移位原始漏过 83 组，加余量后 0 组。双向切流、实物位移与周期待现场验证。
- **验证边界**：边界修复与全量单测、离线回放、只读静臂同步对照均已通过；**新版闭环实机验收仍待开展**（先核对机位与设备独占，再执行 `observe 180` 与 `check → pick --track-only → pick`）。

| 锚点 / 章节 | 涵盖内容 |
| --- | --- |
| [抬升复核记录](#post-lift-check) | F6、复核原图、关节角与深度检查 |
| [初始悬停对照](#hover-prealign) | 选角状态、采样口径与两版复现 |
| [下探微调](#plunge-trim) | 停调标志、微调次数和停稳耗时 |
| [Gemini 遮挡定位](#partial-edges) | 原图时间、常规与遮挡坐标、移动目标回放 |
| [两段预调角、F6 停稳与抬升复核日志](#pre-tilt-plunge-v2) | `pick_pre_tilt_done`、`grip_sample` 停稳字段与 `pick_post_lift_verify` 报告字段 |
| [闭爪成功口径](#assumed-grasp-log) | `holding_mode`、`holding_verification` 与原日志兼容 |
| [3D 拟合与双机一致日志](#wrist-calib-3dfit) | 腕部 3D 轮廓拟合耗时、H1 回归与 `dual_camera_*` 新增日志字段 |
| [静止入爪日志](#static-entry) | 估算指尖余量、实测俯角、横移与持物起升对照 |
| [现场实录](#field-1221) | 12 月 21 日双路采样、预抓俯角、固定指碰块、回抬时序与停止事件 |
| [原图复核](#raw-descent) | 腕部 YOLO、曝光位姿、夹指遮角、预抓高度与首次计划样本 |
| [远伸与持物](#static-lift) | 选角、回收距离、闭爪前后五轴和起升分轴前馈 |
| [悬停趋势与卡点](#static-descent) | 静止模式、稳定计时、写前取消、动态恢复 |
| [临时对中选项](#hover-xy-trial) | 单抓对照的两档门限与日志兼容 |
| [悬停首拍与写前复核](#hover-expiry) | 区分采样帧龄、决策帧龄与写前否决 |
| [末段反馈日志](#plunge-feedback) | 采集与检测时间、等帧、测速恢复、锁定线、22:42 肩肘反向、暂停与闭爪门限、移位开关和自遮挡时限 |
| [双 RGB 与移位保护](#rgb-guard) | 单彩色时间戳、切流、日志兼容和四摆位已知平移 |
| [外置彩色图与 RGB-D 对照](#pick-rgb-replay) | 217 帧复算、单帧计算时间、合成平移与验证边界 |
| [本轮桌高和容差](#pick-table) | `pick_table`、腕部偏航与独立测深 |
| [静止蓝块与 Gemini 轮廓](#gemini-pick) | 第一观察位、外置偏航、下探角度与 18:49、19:21 对照 |
| [裸桌自检日志补充](#2026-12-20-裸桌自检日志补充) | `PlaneCheck` 新增字段与 `startup_plane.npz` 存档格式 |
| [`#serial-exclusion`](#serial-exclusion) | 20:51 USB/IP 断线、启动恢复及 03:33 串口并发排查 |
| [`#pick-performance`](#pick-performance) | 静臂 180 周期耗时分解、YOLO CUDA Graph 与六轴同步巡检 |
| [`#pick-recording`](#pick-recording) | 双路原图与日志配对检查、`observe 360 --compare-frames` 与新增日志字段 |
| [`#speed-counts`](#speed-counts) | 棋盘格与旧日志按接收间隔分组的超速/中断统计 |
| [三种缓降策略离线对照](#2026-12-20-三种缓降策略的离线对照26fae9f-历史基线) | `26fae9f` 两帧、三帧与暂停复核的离线对比与决策 |
| [`#p0-review`](#p0-review) / [`#p0-fixes`](#p0-fixes) | `452a3df` 默认启用复核、冻结双层防护与三项边界修复回归 |

---

<a id="post-lift-check"></a>

## 2026-12-22 持物交接和抬升复核日志

- `holding_sample.stage` 为 `restore_rgbd` 或 `post_lift_verify`，记录恢复前、恢复期间及复核采集和计算时的巡检。其他阶段仅在持物检查失败时记，阶段可为空。`tick` 是 F6 位置，`raw_load` 是总线返回值，`load` 是解码幅值，`position_ok/load_ok` 为判据。日志 t 为相对启动时间，位置与负载顺序读取。
- `pick_post_lift_frame.gemini_frame_s` 为 Gemini 单调帧时刻，`joint_deg` 是采完这组图后共同用于拟合的五轴快照，单位度。启用 `--save-frames` 或 `--sync-frames` 后，`gemini_npz` 指向包含 BGR、已校正 `depth_mm`、FK 遮罩和时间戳的文件。不可再次校正深度。未启用时路径为空，队满看 `gemini_queue_full`，异步写失败看 `gemini_frames_closed.failed`。
- `check_pick_recording` 单独按 RGB-D 校验抬升帧，即使追抓头记录为 rgb。帧数见 `stats.post_lift_frames`，不并入腕部周期。复核汇总仍看 `pick_post_lift_verify`，旧日志无新增事件仍兼容。参见[实机排查](Task2实机调试与协作学习手册.md#post-lift-check)。

<a id="hover-prealign"></a>

## 2026-12-22 初始悬停日志与预对准回放

仅 `reason="Initial hover"` 的 `pick_decision` 新增可选字符串 `hover_prealign`。历史缺省。启用为 `applied`，未开启或无可见性接口为 `off`。回退原因包括 `no_yaw`、`small_or_ambiguous`、`pitch_margin`、`roll_or_span`、`unsafe_ik`、`wrist_view` 和 `clearance_or_view`。对应 `pick_sample.gemini_yaw_deg` 为基座系偏航，F5 实际目标见 `smooth_start.target[4]`。原始耗时从本次成功移动的 `pick_decision.t` 到首个 `IBVS_DESCENT` 决策或 `M2.1 plunge` 的 `smooth_done.t`，单位秒。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
compare_hover() {
  .venv-arm/bin/python -B -m task2_visual_servoing.scripts.compare_hover_prealign \
    --sim-root ../kaola-winter-task2-sim --jobs 10 "$@"
}
compare_hover outputs/task2-so101-runs/run-2026122[012]-*/motion.jsonl
compare_hover --sweep outputs/task2-so101-runs/run-20261222-{175539,184122,192911,210303,212636,212845,212953,213116}-*
```

`baseline` 与 `prealign` 使用相同的初始实录关节角、Gemini 坐标与偏航。实录接管首个腕部定位作为合成静止块的 XY 和朝向参考，Z 取当轮外置高度。外置固定在线，腕部仅渲染顶面，关闭立面拟合。旧相机估计有偏，不能充当独立真值。使用本树配置和控制器，六档为 `replay_static_pick.PROFILES`（Hz、ms、像素标准差）。`handoff / descent / pregrasp` 按虚拟时钟下的响应模型位姿评分，`preclose` 取闭合前编码器读位，时间截至下探停稳。偏航按腕部投影最近边，`xy_mm` 相对块心，`target_error_mm` 相对含让位的计划点，`gap_mm` 取开爪 CAD 两指中较小净空。先统计失败与跳过，再对共同到达该阶段的样本作差。见[对照结论](Task2视觉伺服与深度感知规划.md#hover-prealign)。

<a id="plunge-trim"></a>

## 2026-12-22 下探微调次数与停稳时间

在同一轮下探内筛选 `label="M2.1 plunge"`。带反馈的 `smooth_done` 新增布尔字段 `trim_plateau`，为真表示连续三次微调后五轴编码器读数没有变化，较严的到位条件也已通过。为假时沿用原有停稳路径，实际微调次数仍看 `trim_steps`。旧日志、开环动作可缺该字段。

停稳耗时（秒）取 `smooth_done.t` 减首条 `smooth_settling.t`。同一次微调后会多次读位，用 `trim_steps` 区分写入。按[现场复测](Task2实机调试与协作学习手册.md#plunge-trim)联合核对持物结果。

<a id="dual-replay"></a>

## 2026-12-22 双机缓降门限回放

在仓库根目录执行，使用 20:56 至 21:03 的 5 段缓降。21:00:19 在求解悬停时退出，没有缓降段。

```bash
.venv-arm/bin/python -m task2_visual_servoing.scripts.replay_wrist_descent --cpu --dual-camera \
  outputs/task2-so101-runs/run-20261222-{205644,210120,210214,210303,210345}-*
```

- 默认沿用原腕部单流回放。`--dual-camera` 读取 `tracking_top_z_mm` 全精度定高，`gemini_mm` 的 Z 仅用于核对三位小数舍入。使用同周期 `gemini_s`、`confidence`、`gemini_yaw_deg`、`gemini_shift_margin_mm`，复用生产时效过滤、腕部重获和静止缓降悬停锚点。未使用遮挡诊断坐标，也未重新解算整段外置图。腕图按 `q_image_deg` 重跑，机械臂反馈仍为实录。
- `recorded` / `planned` 只数原本下探的段落。新增 `dual_checked` / `dual_planned` 包括原先被拒的段落。任一输入没有缓降（`no_descent`）、任何段没有双机读数或没生成计划时，双机回放返回非零。各段 `first` 给出首次非流式、非保持决策，`dual_camera_xy_diff_mm` 是实际锁点门限读数（mm），`pan_correction_deg` 是腕图曝光姿态的等效 J1 模型角修正（度）。原 `max_xy_difference_mm` 只比较新旧腕部坐标。
- [5 段结果](Task2视觉伺服与深度感知规划.md#local-pan)。21:03:03 的 11 帧依靠 Gemini RGB 重获，遗漏这一输入会在第 104 拍回抬。补齐后第 151 拍双机差 1.71 mm。仅复算第一次计划，后续执行、接触及抬升须现场验证。

<a id="partial-edges"></a>

## 2026-12-22 Gemini 遮挡定位与原图去重

`pick_sample`、`descent` 和 `pick_guard` 的 `gemini_partial_mm` 表示同拍遮挡定位的基座系顶面 XYZ（mm），`gemini_partial_rmse_px` 是可见边缘拟合误差（px）。时间沿用 `gemini_frame_s`（单调时钟秒），不存图也可记录。没有遮挡定位时两字段为空，旧日志可缺省。只有遮挡定位时 `gemini_mm`、`gemini_s` 为空，不得将其补成常规观测或续期。缺帧时不保留遮挡位置。

用 `python -m task2_visual_servoing.scripts.replay_pick_rgb <运行目录> --observations` 对保存原图的 `pick_sample`、`descent` 去重，比较日志常规定位与当前常规、遮挡及缺失数。无静止移位验收，不能和深度或移位扫描选项同用。[19:30 实录与限制](Task2视觉伺服与深度感知规划.md#partial-edges)。

<a id="hover-xy-trial"></a>

## 2026-12-20 单抓临时对中日志

启用 `--relax-hover-xy` 且进入抓取控制循环时，终端显示本次悬停和预抓门限。开启运动日志时记录一次 `pick_hover_tolerance`，其中 `hover_settle_xy_mm` 为进入缓降的 XY 容差，`settle_xy_mm` 为预抓对中容差，单位均为 mm。默认运行和旧版无需该事件。核对同一 `sample_id` 的 `pick_sample` 与 `pick_decision`，用 `tcp_mm` 和 `wrist_mm` 前两维的欧氏距离判断对中。此选项不改变时间戳、原图配对、两路移位守卫或末段可达性。

<a id="hover-expiry"></a>

## 2026-12-20 22:22 初次悬停后的写前超时

运行 `.venv-arm/bin/python -m task2_visual_servoing.scripts.check_pick_recording outputs/task2-so101-runs/run-20261220-222217-7gx5Qm`。共 1,066 个采样，1,062 次成功流式写入，1 次否决。因结尾 `KeyboardInterrupt`，核验结果为 `paired=false`，唯一问题 `run_error=1`。没有记录存图失败。

按 `sample_id=3` 关联 `pick_sample`、`pick_decision`、`pick_stream`。腕部 682 号帧采样读完时仅 26.1 ms，YOLO 耗时 92.328 ms（整轮中位 13.981 ms）。决策完成时 `decision_s - receive_s` 为 127.953 ms。量化后写前再次检查，超过 130 ms 触发冻结。冻结返回时帧龄约 149.862 ms，不能当成检查瞬间的精确帧龄。第 4 拍恢复发送，第 5 拍测速有效。保留时效保护和重建测速，未据此认定存图或 GPU 是延迟根因。

<a id="pre-tilt-plunge-v2"></a>

### 2026-12-22 两段预调角、F6 停稳防空抓与抬升视觉复核日志

对应[规划记录](Task2视觉伺服与深度感知规划.md#pre-tilt-plunge-v2)与[手册说明](Task2实机调试与协作学习手册.md#pre-tilt-plunge-v2)，以下新增日志事件与字段均向后兼容旧日志解析：

- **`pick_plunge`**：新增 `plunge_mode`（`legacy | pre_tilt_open_loop | pre_tilt_guarded`）与 `pre_tilt_z_mm`（阶段 A 高空目标 Z，两段模式下为非空 mm）。
- **`pick_pre_tilt_done`**：阶段 A（`M2.1 pre_tilt`）停稳后记录一次，含 `actual`、`tcp_mm`、`xy_error_mm`、`z_error_mm`、`tilt_deg`、`jaw_gap_mm`。若显式开启 `pre_tilt_wrist_recheck=true`（默认关闭），另记录 `pick_pre_tilt_recheck`（`status`、`delta_mm`）。
- **`grip_sample`**：在原 `command_tick / tick / load / loaded_frames / elapsed_s` 基础上新增 `tick_delta`（相邻帧 `|Δtick|`）、`settled`（是否已达 `goal_tick` 且 `|Δtick| ≤ holding_max_tick_delta`）与 `post_goal_s`（抵达 `goal_tick` 后的稳态驻留秒数）。空抓途中未停稳样本 `settled=false`、`loaded_frames=0`。
- **`pick_post_lift_verify`**：`M2.1 lift` 结束并恢复同步 RGB-D 后记录 `PostLiftVerifyReport` 全字段（`passed / reason / captured_frames / held_valid_frames / table_blue_frames / median_offset_mm / median_lift_height_mm / median_tilt_diff_deg / median_yaw_diff_deg / median_confidence`），用于离线区分空抓、残留桌面、严重偏咬与倾倒。

<a id="wrist-calib-3dfit"></a>

### 2026-12-21 腕部 3D 立方体拟合与双相机一致性日志

[双相机 5 mm 修复](Task2视觉伺服与深度感知规划.md#wrist-calib-3dfit)离线覆盖 `run-20261221-{185859,190042,190153,191214}-*` 与 `run-20261220-{193347,231131}-*` 六份历史实录原图。

- `WristBlueTracker` 默认启用 `wrist_tracker.fit_3d_cube=true`，流式连续跟踪 360 帧拟合中位耗时 `1.27 ms`（P95 `2.11 ms`），冷启动 401 帧中位 `1.82 ms`（P95 `2.60 ms`），实时耗时通过 `last_fit_3d_ms` 暴露。
- `pick_decision` 与 `pick_plunge` 新增 3 个可选字段（旧日志可缺省）：`dual_camera_xy_diff_mm`（基座 XY 模长，mm）、`dual_camera_delta_xy_mm`（`wrist - gemini` 基座 XY，mm）、`dual_camera_tool_delta_xy_mm`（同向量转至工具系 XY，mm，便于区分固定指侧与切向偏差）。进入 `FINAL_GRASP` 前超过 `state_machine.max_dual_camera_xy_diff_mm`（默认 `2.5 mm`）直接中止并记录原因。

<a id="static-entry"></a>

### 2026-12-21 静止块入爪与离桌日志

[静止入爪复现](Task2视觉伺服与深度感知规划.md#static-entry)的单抓离线回归覆盖实测预抓 90 组、合成悬停 54 组及近中区 48 组。本轮没有新实机日志。按 `sample_id` 配对最后一帧 `descent` 和 `pick_plunge`，再看同段 `smooth_moving`、`pick_plunge_guard`、`pick_grip` 与 `M2.1 lift`。

- 用 `tilt_and_jacobian(joint_deg)[0]` 从预抓实测关节反算俯角（rad 转 deg），与 `pick_plunge.tilt_deg` 名义夹取俯角（deg）比较。`fixed_normal_xy` 是基座平面指向固定指一侧的单位向量，`jaw_offset_mm` 沿此方向为正。`target_xy_mm` 为让位后的 TCP 目标。无静止几何时法向为空，旧日志缺字段表示未采集。
- `pick_plunge_guard.jaw_gap_mm` 为按当前编码器和锁定的腕部方块估计计算的两指分离下界（mm），不能替代接触传感器。实测估算 ≤1.25 mm 时记录 `pick_plunge_stop` 并结束。`plunge_xy_error_mm` 仍相对最终目标，首拍包含有意横移。`plunge_follow_xy_path` 仅改变有让位时的跟随修正与暂停判据，绝对 5 mm 上限不变。
- `replay_static_pick` 的 `results` 新增 `jaw_offset_mm` 和 `target_xy_mm`。`--from-plunge` 沿用预抓实测残差。`--sweep` 从悬停起点合成图像，无法逐帧替代现场。`--near-grid` 隔离近端和中部摆位。五轴响应和 P2 接触分开判读。对比首段肩肘反馈尚未上行时，F4 目标是否仍被预紧约束。

<a id="field-1221"></a>

### 2026-12-21 两次现场单抓与停机

- 18:56 腕部 DShow 在设备已转至 WSL 时失败，恢复至 Windows 后正常。首次从臂 F2、F3 超限，拒绝运动。组长调整姿态后，`185859-8nBhAq` 的 `observe 90 --sync-frames` 配对通过。腕部 90/90、外置估计 87/90。周期 27.83 Hz，帧龄 P95 分别 68.91、121.05 ms。腕部和外置的中心中位分别 (310.98, 135.59)、(317.50, 147.43) mm。悬停 `190042-hskClr` 一次写前过期后 415 次写入成功，主动中断。上述不同姿态的传感器偏差不可直接套作静态外参补偿。
- 19:01 用 `scripts/task2-so101-save pick --sync-frames --show`。两段缓降分别为 128–687、815–1378。第一次从第 306 帧起具备 20° 下限所需的稳定条件，原图重跑同样在第 306 帧生成 15° 计划。第二段实录按已有观测复算可在 1094 触发，但 12 帧预热的独立原图重放在 859 已触发回抬，不能当作两段原图均通过。详见[现场记录](Task2视觉伺服与深度感知规划.md#field-1221)。
- 19:12 同一命令，下限 20°。第 338 帧 TCP (323.949, 148.397, 63.925)，腕部顶面 (322.354, 148.325, 38.892) mm、偏航 70.505°。外置 (317.634, 147.093, 38.892) mm。下探 73 次 `smooth_moving` 含 43 次暂停，第 30 步实际高度约 29.5 mm，下一条守卫已到 19.12 mm。49.089 s、49.414 s 记录两次 `freeze`，中间又有 `Below hover floor`。夹爪始终张开，没有 `pick_grip`。需核对固定指越过顶棱时的间隙、肩轴下行积累和取消后重复写入。现场已停机。

- 12 月 21 日停机后的[离线修正](Task2视觉伺服与深度感知规划.md#plunge-stop)新增 `pick_plunge_stop`，按 `sample_id` 配对下探，`reason` 记录终止原因。舵机内部 `freeze.confirmed` 表示冻结目标写入且回读核验通过，失败为 `false`，旧记录缺字段表示未知。若故障来自移动过程，内部冻结可先于入口停止事件。入口退出保持不产生 `freeze`，不能单靠该事件计数推断总线写入次数。

<a id="raw-descent"></a>

## 2026-12-21 腕部原图与实际决策复算

首轮采用 `task2@39314f2`，本表按[静止预抓高度调整](Task2视觉伺服与深度感知规划.md#static-height)后的控制代码重跑。从 12 月 20 日同步录制的 `wrist/*.bmp` 回放。沿用 Task 2 配置指向的本地 `best.pt`，CPU、640 像素、原有 YOLO-Seg 与腕部跟踪器。每段用最多 12 帧前序观测预热，取进入缓降前的腕部顶高作为定高。用原始 `receive_s`、`q_image_deg`、`dq_image_rad_s` 复算腕部定位，不重复扣除相机时差，不用 Gemini 补检。决策时用对应的 `read_end_s` 和 `joint_s` 间隔计算五轴速度。比较原有反馈轨迹上的首次 `EXECUTE_GRASP`，随后只做视觉复算。复现命令如下，需原图和权重。

```bash
OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 .venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_wrist_descent --cpu \
  outputs/task2-so101-runs/run-20261220-{193347,205521,213912,222217,224245,231131,231319}-*
```

| 运行时间与轮次 | 缓降帧 | 原抓取样本 | 本次首个计划样本 | 相同反馈下提前量（s） |
| --- | ---: | ---: | ---: | ---: |
| 19:33:47 | 93 | 207 | 206 | 0.047 |
| 20:55:21 第 1 次 | 119 | 220 | 198 | 0.938 |
| 20:55:21 第 2 次 | 106 | 419 | 396 | 0.976 |
| 20:55:21 第 3 次 | 19 | 人工中断 | 未触发 | — |
| 21:39:12 | 129 | 228 | 228 | 0 |
| 22:42:45 | 73 | 176 | 176 | 0 |
| 23:11:31 | 143 | 290 | 230 | 2.532 |
| 23:13:19 第 1 次 | 123 | 257 | 250 | 0.312 |
| 23:13:19 第 2 次 | 133 | 477 | 475 | 0.100 |

回放退出 0，报告 `/tmp/kaola21/raw_upper2.json`。首轮报告 `raw_final.json` 的 20:55 第 2 次和 23:13 第 1 次分别在 417 和 257 首次计划，其余相同。938 帧均由 YOLO 门控定位，8 段完整缓降共 919 帧，原图与日志中心 XY 差最大约 0.064 mm。该差值衡量复算一致性，没有实物位置真值。22:22 原日志从未进入缓降，另看[悬停合成对照](Task2视觉伺服与深度感知规划.md#static-replay)。20:55 最后 19 帧在按键中断前均为 `STREAM_JOINTS`。23:11 样本 229 到 230 的中心仅变约 0.50 mm，原瞬时速度为 25.62 mm/s。样本 230 的 TCP 对中误差 0.71 mm，离顶面 24.45 mm。静止模式未因该速度暂停。提前量按记录时刻相减，不能推断新控制在实机上会节约相同时长。

**12 月 21 日夹指遮角复查**　上述 938 帧的 `wrist_touches_gripper` 均为假。另取 12 月 20 日所有 `pick_sample` 中该字段为真且有配对原图的 35 帧，以 CPU YOLO 逐帧独立处理，不使用补检与历史。28 帧取得完整检测，7 帧未取得完整检测。用[两边跨度检查](Task2视觉伺服与深度感知规划.md#wrist-corner)后，21:39 样本 3、23:13 样本 3 的位置变化分别为 0.343、0.260 mm，其他完整帧不变。这是算法间变化量，实录没有独立真值。

<a id="assumed-grasp-log"></a>

## 2026-12-23 闭爪成功口径

`pick_grip.holding_mode` 为 `assumed` 时，`holding=true` 表示定时闭爪完成后按成功处理，`tick`、`load` 仍是实测值。`verified` 表示启用了反馈核验。旧日志可缺该字段。`grip_sample.holding_verification=false` 时，`loaded_frames` 始终为 0，`post_goal_s` 从末条闭爪目标发出后开始计时，确认条件是至少 0.40 s 且目标寄存器回读一致。结合 `M2.1 lift` 和 `holding_sample.stage=restore_rgbd` 区分已抬升和联动交接通过。见[配置与离线对照](Task2视觉伺服与深度感知规划.md#m21-assume-grasp)。

<a id="static-lift"></a>

## 2026-12-21 远伸和持物日志

`grip_sample` 每个闭爪控制周期一行。按同轮 `pick_plunge` 至 `pick_grip` 的顺序找，`elapsed_s` 为闭爪核验循环开始到该拍开始的单调时间差，单位 s。目标 `command_tick` 与反馈 `tick` 分列，`load` 为幅值，`loaded_frames` 为满足位置和负载的连续拍数。它不等于相机帧数。默认 4 拍。实机闭爪时长应依据实录，不套用仿真 0.8 s。

`smooth_start` 在持物抬升提前预紧时额外记 `lift_preload`。肩、肘、肩肘同时提前补偿分别记为 `shoulder`、`elbow`、`shoulder_elbow`，未提前预紧及旧日志可无此字段。按[首段方向](Task2视觉伺服与深度感知规划.md#lift-response)选中的轴，其 `smooth_moving.intended` 已包含预紧，不能再叠加一次 `ff`。其余轴仍渐增补偿，量化后看 `sent`。终点 `target` 始终为物理到位目标。

`pick_grip.pre_close_deg` 是闭爪前最后通过观测检查的五轴反馈，`post_close_deg` 是按所选模式确认闭爪后重新读取的五轴反馈，`holding=false` 时为 null。两者都是 F1–F5 顺序，单位 °，旧日志可缺。它们与五轴发送值分开。若 `holding=true` 后立即停止，先查[闭爪后读位](Task2视觉伺服与深度感知规划.md#grip-pose)，再查 `smooth_start.actual` 和第一拍。

按 `sample_id` 对齐 `pick_plunge` 和 `pick_grip`。前者的 `tilt_deg` 是下探规划终点俯角，`lift_inset_mm` 是闭爪后计划朝肩轴回收的距离，单位 mm。后者只在闭爪函数返回后写入，`tick` 为夹爪最后一次位置读数，`load` 为负载幅值，`holding` 按[闭爪成功口径](#assumed-grasp-log)解释。提前取消时不会生成成功记录。再看 `label=M2.1 lift` 的 `smooth_start`、`smooth_moving` 和 `smooth_done` 区分已计划、已起升和已到位。旧日志缺字段时不能当作 0。仿真中的负载占位值不能用作实物证据。[路径与接触对照](Task2视觉伺服与深度感知规划.md#static-lift)。

<a id="static-descent"></a>

## 2026-12-21 静止缓降与决策字段

`pick_decision.static_descent` 表示本轮是否启用悬停后静止假设。`hover_trend_mm_s` 为悬停趋势，单位 mm/s。仅有效新帧更新三帧拟合，重复时间不增加样本。悬停不允许无效速度进入缓降。静止模式缓降不使用推块速度，`speed_review*` 和 `speed_trend_mm_s` 可为空，原始 `speed_mm_s` 仍可查。旧日志缺新字段，按旧配置解释。

`settle_blocker` 记录首个未通过项。悬停检查跟踪模式、遮挡、偏航可信度、目标速度、外置估计、XY、Z、偏航和工作区。预抓看 `pregrasp_z`（静止时距顶面 24.2–27.0 mm，动态时 24.2–25.8 mm）、`pregrasp_xy`、动态模式的 `target_speed`、`arm_speed`、`tilt`。`dwell` 表示条件已通过、稳定时长未满。未执行稳定检查或已通过时为空，结合 `action`、`reason` 和 `pick_stream.veto` 看。写前否决重置稳定时间，不能跨冻结累计。[实录与合成对照](Task2视觉伺服与深度感知规划.md#static-descent)。

<a id="plunge-feedback"></a>

## 2026-12-20 末段与低位起身日志

**12 月 21 日**　新增 `Gemini305Stream.get_capture_timestamp_s()`。返回最近合格采集的单调秒或 `None`，异常沿用采集错误。单彩色模式沿用设备时差扣除排队时间、解码和去重。静止末段 `pick_plunge_frame_wait` 和写入检查都看采集，起步 ≤170 ms，运动 ≤250 ms。同步记录的 `pick_plunge_guard.gemini_capture_s` 与检测用 `gemini_frame_s` 可能不同，禁止补配。后者可空，旧日志缺采集戳时不能反推断流。开启移位检查仍按检测帧判定。

**12 月 20 日 23:13 后的排查（历史）**　按 `sample_id` 关联 `pick_plunge` 和静止块模式新增的 `pick_plunge_frame_wait`。后者的 `wait_s` 为规划后刷新位姿结束至等帧结束的单调时钟耗时（秒，含轮询），`ok` 表示在 180 ms 窗口内读到剩余有效期 ≥80 ms 的检测帧。超时取消，本次不会有下探 `smooth_start`。等帧通过仍须检查每步和写前时效。旧日志及开启移位检查的模式无该事件。缓降中 `pick_decision.speed_review_reason=resumed` 与同周期 `pick_stream.sent=true` 同时满足时打印 `Wrist speed resumed`，无需开启日志也能看到。

**2026-12-20 末段静止对照**　主入口 `pick_plunge` 和同步保存时的 `pick_plunge_guard` 新增布尔字段 `check_plunge_shift`。旧日志缺项按当时版本解释。当前默认 `false` 时，`ok=true` 仅说明通道和帧时效等检查通过，不代表目标仍在原位。允许 `gemini_s=null`，用 `gemini_frame_s` 核对实际检测帧，时间为单调秒，仍需 ≤250 ms。此时 `self_occluded=false` 也可能是未执行遮挡判别。仅 `true` 模式使用下述 4 s 窗口。[对照范围](Task2视觉伺服与深度感知规划.md#plunge-shift)。

**22:42 后的判读**　`224245-1MMeSR` 第 12 步重复记录是旧 3 mm 暂停线触发的反馈纠偏。比较 `actual`、`intended` 与 `sent` 的 F2/F3，区分上行预紧不足和下行卸载太慢。新版本途中 `abs(plunge_z_error_mm) >= 3.5` 暂停，终点和闭爪前仍须 <3 mm。按同轮 `smooth_start.steps` 判断进度，新旧路径细分数不同。自遮挡只按末次有效可见观测的单调时钟计算，最多 4 s，不能用新到的遮挡帧刷新该时间。相机帧时效仍为 250 ms。[复现和实机边界](Task2视觉伺服与深度感知规划.md#plunge-release)。

主入口的 `EXECUTE_GRASP.target_xy_mm` 为锁定的基座 XY，`move_smooth_to` 新增可选 `plunge_xy_mm`（mm）、`max_step_deg`（仅收紧）和 `shoulder_lift_start`（首写前核验）。旧调用不传时不启用这些行为。仿真树未改。

查看 `label="M2.1 plunge"` 的 `smooth_start` 和 `smooth_moving`。前者的 `origin` 取实测，后者新增 `plunge_xy_error_mm`（距锁定线）、`plunge_z_error_mm`（实测减上一个物理参考点，负值表示偏低）与 `plunge_paused`。暂停时 `step` 可为 0 或重复，仍会发送受限纠偏，勿按步号去重。流式切入下探时仅对肩/肘轴（F2/F3）向上方向按起始预紧加 `+0.85°` 静摩擦余量（硬上限 `5.0°`），其余轴及全部下压方向严守 `3.5°`；每拍下探与到位微调均由量化器按分方向包络过滤解码 tick，分轴分方向交接边界延续至闭爪保持与紧随抬升后恢复 `3.5°`。肩轴饱和（带 `0.25°` 退出迟滞）时暂停与到位判定改用任务空间 `(XY, Z, tilt)` 与 `J1/J5`，不再因代偿肘/腕角度偏移触发 `2°` 死锁。`pick_plunge_guard` 新增 `ok`、`self_occluded` 与 `reason` 字段；连续 `3` 次下探守卫取消将终止本轮抓取并输出具体原因。低位 `M2.1 Shoulder lift` 只应改变 F2 目标。旧日志缺少新字段，复现实录所需样本和独立回归见[规划](Task2视觉伺服与深度感知规划.md#plunge-sat-deadlock)与[`#plunge-bobbing-fix`](Task2视觉伺服与深度感知规划.md#plunge-bobbing-fix)。

<a id="rgb-guard"></a>

## 2026-12-20 双 RGB 取流、移位与时效

- **接口**　主入口按 `state_machine.blue_on_table` 选择启动自检后的彩色管线。旧配置缺项和直接调用 `start()` 均保留同步 RGB-D。`pick_rgb=True` 禁止跳过裸桌自检。纯彩色时 `get_latest_frame()` 不提供深度帧对，`get_latest_detection()` 仍同锁返回估计和检测帧。此时 `DetectionFrame.depth_mm`、`ExternalCubeEstimate.valid_depth_ratio` 为 `None`。新增 `shift_margin_mm`（旧估计默认 0）。仿真树未集成，旧构造调用可继续使用。
- **时间戳**　彩色帧用主机单调秒，取接收时刻和设备微秒时间加本次流最小观测时差的较早者，扣除相对排队延迟。无法确定首帧固定传输延迟。重复图像、倒序或非有限设备时钟、读帧失败、超龄及断档不续用检测。恢复 RGB-D 重置时钟和缓存，沿用同步对的接收时刻。假管线覆盖过期、丢持物、首轮平面失败和无深度取彩色。
- **存档**　`pick_recording.gemini_mode` 为 `rgb` 或 `rgbd`，缺省按旧 RGB-D 检查。双 RGB 的 `pick_table` 记本轮桌高、中心、顶面及净空，省去 `height_tol_mm`。同步存图的外置 NPZ 只有 `bgr`、`robot_mask` 和 `timestamp_s`。末段 `pick_plunge_guard` 复用决策编号，记录每次检测帧、对应五轴角和队列状态。补检新增 `rgb_recovery`、`wrist_gate=gemini_rgb`，周期含 `gemini_shift_margin_mm`。联动切回记录 `stack_rgbd_ready.frame_s`。
- **移位判据**　同一相机的原始位移另加 `√2 / σ_min` mm。σ_min 为物块中心高度处 XY 到像素投影局部雅可比的最小奇异值（px/mm）。按锚点与当前各横纵半像素估算，19:33 约加 1.44 mm，原始定位保持不变。余量仅覆盖局部量化估计，不能担保标定、遮挡、离桌或误分割误差。可见轮廓 IoU ≥0.76、边缘 RMSE ≤2 px、可见比例 ≥0.4，另核对实色顶面覆盖 ≥40%、未遮挡投影覆盖 ≥76%。遍历全部 `>=64 px` 候选，贴靠机器人遮罩的非立方体漏条不触发歧义否决，多个合法立方体或远离遮罩的 `>=50%` 面积未知蓝块即拒绝。后台取流在帧龄超过 1.5 个帧周期时主动排空 Orbbec FIFO 队列并跳过准过期尾帧。
- **复现**　在仓库根目录运行以下命令。两轮各 96 / 121 帧全部检出，相对各轮第一帧加余量的位移最大 2.297 / 2.409 mm，抖动 P95 与[原始对照](#pick-rgb-replay)一致。仍沿用同机位 848×530 档和实录 FK 遮罩，未重新校正历史深度。

```bash
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_pick_rgb \
  outputs/task2-so101-runs/run-20261220-192113-* --compare-depth
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_pick_rgb \
  outputs/task2-so101-runs/run-20261220-193347-* --compare-depth \
  --mask-indices 0 30 60 92 101 110 120 --xy 318 140.5 --xy 320 130 --xy 312 146 --xy 235 -100
```

| 合成水平位移 | 总数 | 成功定位 | 原始距离 ≤7.5 mm | 加余量后 ≤7.5 mm | 缺测拒绝 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 0 mm | 168 | 168 | 168 | 168 | 0 |
| 8 mm | 1,344 | 1,339 | 83 | 0 | 5 |
| 12 mm | 1,344 | 1,332 | 0 | 0 | 12 |

每个摆位用 6 个朝向、7 个遮罩，移动时另扫 8 个方向。17 次缺测均在 [312, 146] mm。另试 [220, 120] mm，首遮罩下无法建立静止锚点，脚本报错，未计入上表。合成图不含真实移位真值采集、动态自遮挡和闭环响应。

**周期核对**　`check_pick_recording` 分列决策或只读周期结束时的帧龄 `wrist_age_ms`、`gemini_age_ms`，周期 `cycle_ms` 和成功流式写入返回间隔 `stream_interval_ms`（保留 HOLD 与被否决写入造成的间隙，平滑动作分段）。后者不代表舵机执行时刻。19:21 / 19:33 历史 RGB-D 写入间隔中位 47.21 / 47.44 ms，P95 为 58.52 / 54.56 ms。两轮都有人为中断，审计均报 `run_error`，19:21 还缺一个决策结束事件。19:33 末段规划使决策结束时帧龄最大超过 4 s，运动写前另取新观测。新取流周期和写入频率仍待实测。

<a id="pick-rgb-replay"></a>

## 2026-12-20 启动测桌高后仅用外置彩色图定位的离线对照

**验证范围**　使用 `task2@45d4022` 的标定、配置与轮廓拟合函数，在内存中对照两种外置定位方法。两轮均为同一摆位的静止蓝块。只重算感知，未接入控制循环、未改变日志字段。完整方案见[规划](Task2视觉伺服与深度感知规划.md#pick-rgb)。

| 录制目录后缀 | 缓降＋末段独立帧 | 本轮桌高 mm | RGB-D 水平抖动 P95 mm | 彩色轮廓水平抖动 P95 mm |
| --- | ---: | ---: | ---: | ---: |
| `192113-capture-kh8080fp` | 96＋0 | −1.168 | 1.284 | 0.599 |
| `193347-once-yf96zhff` | 93＋28 | −1.036 | 1.263 | 0.687 |

**复算方法**　日志根目录为 `outputs/task2-so101-runs/run-20261220-*`。先在仓库根目录重放观察位 1 的 9 个启动窗口，每个窗口为 848×530、30 Hz、15 帧。9/9 通过，桌高范围 −1.294 至 −0.883 mm。同一机位下的极差只反映重复性。

```bash
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_bare_table \
  outputs/task2-so101-runs/run-20261220-{191835,191909,191914,191919,191924,191949,192113,193303,193347}-*/startup_plane.npz
```

1. 取表中两轮 `motion.jsonl` 的 `descent`，按 `gemini_npz` 路径去重。第二轮再按临时 `guards.jsonl` 的 `stamp` 去重，取 `gemini/{round(stamp*1e9)}.npz`。每轮桌高由该轮自检结果计算，按配置边长加 40 mm 得顶面。
2. RGB-D 对照调用 `detect_blue_cube_from_rgbd(fit_contour=True)`，使用 `bgr`、同帧 `robot_mask` 和已校正的 `depth_mm`，不重复校正。彩色候选只用前两项。工作区内取蓝色 HSV 掩膜（S ≥165），3×3 闭运算后排除张爪 FK 遮罩，取面积至少 64 px² 的最大外轮廓。
3. 用包围框中心射线与本轮蓝块中心高度平面相交得到初始 XY。沿用 `fit_pick_patch` 的裁剪方式，以本轮顶面高度调用 `cube_model_rgbd._fit_patch`，传空测深点集，固定 Z、`pick_mode=True`、不传历史位置。按 IoU ≥0.76、边缘 RMSE ≤2 px、可见比例 ≥0.4 统计。候选没有逐帧深度一致性检查，不能直接据此授权下探。
4. 两种方法均返回 217/217 个位置。每轮每种算法分别求 XY 分量中位数，再统计到该点的水平距离 P95。没有蓝块位置真值，不能由抖动推算绝对定位精度。此处与[按固定名义高度继续做深度一致性检查](Task2视觉伺服与深度感知规划.md#pick-table)的旧试验条件不同。

**桌高来源**　另取 19:19:49、19:21:13、19:33:47 各轮观察位 1 首对有记录的腕部和外置彩色帧。用当帧腕部位姿、外置标定、绿块 HSV 掩膜（S ≥110）与 40 mm 立方体投影联合拟合 XY、桌高及偏航。三次推算的桌高比启动测深低约 4.3–4.9 mm。这是两种估计的差值，无法证明哪一方绝对更准。当前方案保留启动测深，不用绿块或橙框代替桌高基准。

**计算时间**　OpenCV、OpenBLAS、OMP 各用单线程，数据已在内存，复用同帧机器人遮罩。两次离线测量的单帧中位数约为 RGB-D 10.2 ms、彩色候选 5.8 ms。每轮从第 0 帧起每隔 10 帧另取一帧并补末帧，合计 24 帧。Task 1 的 `fit_cube_pose_3d` 无先验网格搜索中位数约 115–118 ms。以上均不代表端到端周期。19:33 实录开启同步存图，93 帧缓降的 `cycle_s` 间隔中位数 49.3 ms，P95 为 55.7 ms。新路径的实时性仍待测。

**移位保护待验证**　取第二轮按时间排序的第 0、30、60、92、101、110、120 帧遮罩，索引从 0 起。以 [318, 140.5] mm 为初始 XY，顶面取本轮桌高加 40 mm。投影理想蓝块轮廓，偏航从 0° 到 75° 每隔 15° 一档。各朝向以首个遮罩的静止检测为锚点，在每个遮罩下沿 8 个等分方向水平平移。42 组静止均定位。平移 12 mm 的 336 组均越过 7.5 mm，平移 8 mm 时有 20/336 组量成 ≤7.5 mm，最小约 7.24 mm。该对照仅检查单帧 XY 判据，未模拟真实光照、时间变化或整套写前保护。下一步保留临界漏检样例，复核多摆位、已知移位、遮挡与时效。

<a id="pick-table"></a>

## 2026-12-20 本轮桌面和蓝块测高容差（历史 RGB-D 基线）

`pick_table` 记录本轮 `table_z_mm`、`center_z_mm`、`top_z_mm`、`height_tol_mm`、`clearance_z_mm`。周期记录新增 `tracking_top_z_mm` 和 `wrist_yaw_deg`，后者为 90° 对称的基座面偏航。原 `gemini_mm` 仍是外置独立估计的顶面中心，保留移位和超差诊断。旧日志可缺省新增字段。

取 19:19:49、19:21:13、19:33:47 的 `pick_sample`、`descent`，各轮各段按 `gemini_s` 去重，丢弃无估计项。另加最后一轮临时 `guards.jsonl` 按 `stamp` 去重的 28 帧。由每轮 `startup_plane.npz` 得到本轮桌面，加 40 mm 后对比逐帧顶高。520 条样本的绝对偏差 P95 / P99 / 最大为 3.59 / 4.41 / 5.64 mm，±5 mm 会拒绝 2 帧，±6 mm 全部在窗内。选 ±6 mm 作初值，仅验证本机位的静止块噪声。实际位移仍由其他保护独立判断。

<a id="gemini-pick"></a>

## 2026-12-20 静止蓝块与 Gemini 轮廓

`184914-Ml7vf2` 第 277 和 339 号缺少外置估计，写前拦截后速度也可能为空。新版本 `pick_sample` 和 `descent` 增加 `gemini_yaw_deg`（度，90° 对称，未定位可为空），`pick_plunge.tilt_deg` 记录规划选择的俯角（度），仅说明准备执行。旧日志可缺省。单独夹取启用规划可见性筛选，仍需通过写前实际位置、时效和移位检查。详见[18:49 复盘与 19:09 只读对照](Task2视觉伺服与深度感知规划.md#pick-contour)。

空爪实机 `motion.jsonl` 在 Gemini 采样前新增 `observation_1`，含 `actual_deg`（五轴到位反馈，度）和 `moved`（本轮是否执行归位移动）。已在位为 false。该事件不代表自检通过。只读、持物和旧日志可以没有此项。

对 `192113-capture-kh8080fp` 的 96 条 `descent` 逐条取 `gemini_npz`，时间戳各不相同。保留 `bgr`、校正后的 `depth_mm` 和同帧 `robot_mask`，用 848 档内参与工作区调用 `detect_blue_cube_from_rgbd`，分别传 `fit_contour=False/True`。旧法 225、235、238、244、251、271、278 号接触遮罩且上层短边跨度 21.3–24.3 mm，低于 24.48 mm，拒绝定位。新法全部通过。各自相对三维位置中位数的距离 P95 从 8.37 降至 3.04 mm。18:49 原始故障没有保存对应图像，无法逐帧确认同一原因。

## 2026-12-20 裸桌自检日志补充

[重放 03:16:53 和 03:20:23 两批同步数据](Task2视觉伺服与深度感知规划.md#table-replay)后，`run.log` 的 `PlaneCheck` 或 `bare_table_check` 增加精修前的 `initial_normal_error_deg`、`initial_offset_error_mm`、`initial_inlier_ratio`，以及最终权重的等效点数 `effective_points` 和失败项 `failed_checks`。角度单位为度，高度单位为 mm，比例为 0–1。旧日志可缺省，未启用多帧精修时初值和等效点数为空。未改运动时间戳、配对方式或 `motion.jsonl`。

[启动采样存档](Task2实机调试与协作学习手册.md#table-only) `startup_plane.npz` 位于本轮目录顶层。仅保留融合后有效网格点的相机系 `points_cam_mm`（点 × 3）、`depth_mm`（帧 × 点，校正光轴毫米）、`texture_std`（首帧局部灰度标准差），以及 `profile`、`c_inv_mm`、`z_span_mm`、`ref_normal`、`ref_offset_mm`。窗口按采集顺序排列，不含控制时戳，不能参与腕部帧对时。历史 `gemini/*.npz` 仍按独立接收时戳（单调秒）保存同步原图与已校正深度，目录与格式不变。

<a id="serial-exclusion"></a>

## 2026-12-20 从臂断线与串口并发排查

**20:51 USB/IP 断线**　`run-20261220-205052-eb9vGS` 在握手时报告串口空读，无运动记录。`dmesg -T` 同秒出现 `vhci_hcd: connection reset by peer` 及 USB disconnect。WSL 的 by-id 节点已消失。Windows `usbipd state` 显示 CH343 从臂 `5B90100526` 仍在线且已共享，当次 BUSID 为 `3-1`。20:51:54 重新挂载为 `ttyACM0`，只读连接后 EEPROM 匹配、六轴完整，夹爪 2146 tick，包络最低 132.85 mm，随即断开串口，保留挂载。未更改力矩、位置或校准。无法确认连接重置的上游原因。

**启动恢复回归**　`SO101ServoBus.connect()` 保持签名。WSL 上节点缺失时由 `core/wsl_serial.py` 核对 Windows 在线设备实例，仅挂载已共享的唯一匹配项。若初次握手抛出连接异常且节点消失，先释放旧连接和锁，恢复后重新加锁、握手和校验。整个启动最多恢复一次，等待原 by-id 字符设备最多 4 s。手动恢复与正常读取已实测，自动恢复仅用替身覆盖。运行 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_{wsl_serial,serial_exclusion,pick_recording,observation_start} task2_visual_servoing.tests.test_m21_ibvs.M21Test.test_bus_quantization_disconnect_and_current_hold`，26 项通过。

**03:33 历史并发风险**

03:32:52 启动的另一轮 `outputs/task2-so101-runs/run-20261220-033252-MN0953/motion.jsonl` 在初始悬停第 60 步后，约 03:33:09 报 `Present_Position` 无状态包，日志含 `freeze` 和 `ConnectionError`。本会话同时段的只读串口对照曾在握手读固件版本时空读。采样前检查端口空闲不能排除相机预热后另一进程才打开端口。两者可能相互干扰，缺少并发打开的精确记录，无法确认因果，也未核实实际停臂状态。该轮不参与测速。

`SO101ServoBus.connect()` 在 Linux 上按解析后的串口设备名，对同一用户的 `~/.cache/kaola-winter/<设备名>.lock` 非阻塞加锁，通过后才连接总线。断开或初始化失败释放，锁文件保留。仅覆盖使用此实现的程序。2026-12-20 离线运行 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.{test_serial_exclusion,test_pick_recording,test_pick_performance,test_servo_gravity_trim}` 49/49 通过。另用临时文件及符号链接、模拟总线和两个独立 Python 进程确认第二进程被拒绝，第一进程断开后可重连。未在真实串口上复现争用。下一次运行前先核查设备和姿态，确认其他采集或控制程序均已退出。

<a id="pick-performance"></a>

## 2026-12-20 M2.1 只读控制周期分解

以 `c58226d` 为基线，增加阶段计时后在本机运行 `scripts/task2-so101-save observe 180`。各轮均不发运动指令，保留裸桌自检、30 Hz 限频、异步叠加图与 56 ms 补偿，关闭双路存图。腕部 1280×720、Gemini 848×530、YOLO-Seg `best.pt`、CUDA FP32、640、置信度 0.45。报告在 `outputs/task2-so101-runs/` 各轮目录。下文频率按全部连续周期的总时长计算。

- `run-20261220-033047-C9sWeP` 基线 180 帧，19.46 Hz，周期 P50/P95 为 50.25/68.39 ms。YOLO 门控中位 36.13 ms，跟踪其余部分 5.57 ms，关节读取 1.80 ms，叠加图 1.09 ms。逐项中位数不可相加作为周期。相同配置离线重放 03:20:23 存图段前 100 帧，门控中位 19.77 ms，说明单独跑视觉不能代替双相机与串口并行测量。
- `run-20261220-033211-vLkd7P` 开启 CUDA Graph 并缩小形态学膨胀计算区域，28.93 Hz，周期 P50/P95 为 33.44/39.38 ms，门控中位 15.76 ms。巡检最长 45.90 ms，进一步对照逐轴读和六轴同步读。
- 独立只读串口测试先误要求顺序采样间温度完全相同，另有一次连接握手空读，未确认原因。随后重连并连续 30 组交替调用旧 `check_servo_health`、三个寄存器的 `sync_read(normalize=False)` 与逐轴 `read`。单读和同步读中位 18.05/4.37 ms，状态、温度、负载相邻读数最大差 0、1°C、0。暂未做运动或带载验收。

### 实现与验证范围

- 同机两轮分别启动。基线跨过 97 个腕部序号，优化后跨过 8 个，另有一个周期没等到新帧。179 个周期中超过 50 ms 的从 91 个降到 4 个，两个日志都通过配对核验。真实巡检在 `poll` 内，`wait` 是腕部等待，`joints` 是关节读回，`yolo` 包含模型前后处理及掩膜转换，`tracker_other` 为同次跟踪其余工作，`record` 为入队及采样字段准备，`overlay` 为前台叠加或后台提交耗时。各项均为主线程墙钟毫秒，可能含线程等待，不涵盖后台全部计算。报告的 `cycle_hz` 用有效周期间隔数除以其总秒数，未计入控制分支的阻塞运动。
- `wrist_tracker.yolo_gate.cuda_graph` 默认 true，设 false 可关闭该加速。只在 CUDA 预热时捕获固定尺寸模型前向，逐帧仍输入本帧图像，沿用原预处理、NMS、分割及追踪。首帧比对分数与掩膜，捕获失败或不一致则警告并回退普通推理；运行中异常上抛，不复用预测。旧日志没有 `wrist_yolo.cuda_graph` 时报告 null。对照 `outputs/task2-yolo-seg-eval/session-20261219-190436/images` 的 25 张图和 03:20:23 的 180 张 BMP，以同一预热图分别加载开关两套 `YoloBlueGate`，逐张比较数量、分数和掩膜，205/205 完全相同。按下节流程用新路径重放两个存图段，各自从首帧建立跟踪，360/360 个腕部中心逐轴最大差小于 0.0005 mm。
- 后续把巡检改为可选 `sync_health`，从 M2.1 启动的主入口启用。只保存叠加图时由原单槽后台线程绘制。旧的 `--show`、CPU 与无 YOLO 入口保留。两项后续改动和最终掩膜合并实现已离线验证，**未做组合实测**。用户要求设备暂不占用。后续确认设备独占、机位和自检后，用同样 `observe 180` 核查整轮频率、分段分位数、跳号和帧龄。保留每周期至少 1/30 s 的节奏，不追赶超期周期。只读对照尚未覆盖实际运动决策与写入。

- 离线回归 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests -t .` 242/242 通过，`scripts/task2-so101 dry-run` 和追加 `--pick-only` 均通过。两轮实测可用 `.venv-arm/bin/python -m task2_visual_servoing.scripts.check_pick_recording outputs/task2-so101-runs/run-20261220-033{047,211}-*` 重新出分阶段报告，原日志目录中另存 `performance.json`。

<a id="pick-recording"></a>

## 2026-12-20 同步诊断与静臂只读周期

- 本树 `d23297f` 上的新增只读入口，机位按 12 月 11 日封板配置。03:14:45 `check` 裸桌法向差 0.917°，绿块未定位，见 `run-20261220-031445-UTvhab/green_check.png`。随后 5 次只读启动中，03:16:12、03:17:20、03:17:26 法向差分别 1.135°、1.004°、1.047°，均按原 1° 限制拒绝。另两次为 0.971°、0.992°。未调整机位、标定或门限，未确认偏差来源。实机运动前需复核支架、底座标记及棋盘格，重新通过桌面检查。
- 目录均在 `outputs/task2-so101-runs/`。首版 `run-20261220-031624-42bVGJ` 及 `run-20261220-031653-CV1hZW` 分别关闭和开启腕部 PNG + Gemini NPZ。实机静臂、YOLO CUDA、56 ms、1280×720 / 848×530、目标 30 Hz，均带异步叠加图。两轮各 180 个样本均有关节反馈和双路目标，首两帧曝光估计早于历史起点。后者两路各 180 份文件核验通过，无队满或写入失败。179 个相邻周期 P50/P95 分别 48.556/68.496 与 59.987/82.469 ms。分开启动的单组差异不能全部归因于存图。取实拍腕部图在本机输出目录各写 20 次，默认 PNG 和 BMP 单张耗时中位数约 21.64 和 1.03 ms，双路模式因此改用无损 BMP。

### 同一次开流对照与复现

```bash
scripts/task2-so101-save observe 360 --compare-frames
.venv-arm/bin/python -m task2_visual_servoing.scripts.check_pick_recording \
  outputs/task2-so101-runs/run-20261220-032023-I3cQlM
```

第一条只读运行并自动生成 `pairing.json`，第二条可单独复查已有目录。03:20:23 裸桌法向差 0.955°，03:21:20 重复实验因 1.211° 超限被拦截。连同首版合计 7 次采样启动中 3 次完成、4 次自检拦截。前面的独立 `check` 另计。

同一次开流按关、开、开、关各 90 个周期，四段中位数依次为 48.850、52.212、52.957、45.023 ms。用相邻 `cycle_s` 之差剔除 3 个跨段间隔。帧龄取 `observe_end.completed_s` 减各路接收时刻，腕部不另加 56 ms。

| 双路存图 | 周期间隔数 | 周期 P50 / P95 / 最大（ms） | 腕部帧龄 P95（ms） | Gemini 目标帧龄 P95（ms） |
|---|---:|---:|---:|---:|
| 关 | 178 | 46.740 / 70.869 / 87.537 | 83.961 | 110.577 |
| 开 | 178 | 52.877 / 67.355 / 113.588 | 88.345 | 111.535 |

- 中位周期增加 6.137 ms（约 13.1%），P95 未增加，峰值上升。只完成一次同流对照，尚不足以确定开销分布。两组均未达到 33.33 ms 目标。只读观测结束时有效帧均在 130 / 250 ms 内，未执行状态机决策、写前复核或串口运动写入，不能据此判断运动时是否满足时效。
- 360 次腕部采样全部可复算插值，首 2 次夹到历史起点。第 1 个周期没有新鲜 Gemini 帧，其余 359 个周期均有双路目标。腕部帧号跨过 194 帧，单槽取最新帧时未消费这些帧。存图阶段腕部和 Gemini 各 180 份，约 1.15 GB，零队满、零写入失败。配对只保证控制线程消费的帧可追溯，不等同于硬件同步曝光或相机全帧录像。
- 两个存图段（03:16:53 PNG、03:20:23 BMP）各 180 对原图离线重算。按 `offline_camera_models["848x530"]`、封板外参、工作区 ROI 和 NPZ 中的校正深度与实际遮罩调用 `detect_blue_cube_from_rgbd`，用重算顶高及 `_external` 筛选的外置结果、腕部原图、`receive_s`、`q_image_deg`、`dq_image_rad_s` 按序调用 `WristBlueTracker.observe`（YOLO 启用，每段重新建锁）。两路各 360/360 个中心与日志逐轴最大差均小于 0.0005 mm，即日志舍入范围。该结果验证回放一致性，未测物理定位精度。

### 入口与字段

- `observe N` 通过主入口 `--pick-only --observe-samples N` 采集，不配置舵机、不进入运动或异常冻结写入。对照参数 `--compare-frames` 只用于该模式，N 为不小于 8 的 4 的倍数。使用默认日志路径时，保存脚本退出设备后自动核验。原图默认关闭，短时排查可给 `observe` 或 M2.1 入口加 `--sync-frames`；旧参数 `--wrist-frames NEW_DIR` 单独保存 PNG。诊断输出使用新目录和新日志。
- [主入口](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 写 `pick_recording` 配置头。单调秒 `cycle_s` 为主循环开始，`joint_s` 为读反馈中点。有新腕部帧即记录估计曝光与插值，即使无有效顶高也可核对时序，是否实际定位看 `obs_s` 和 `wrist_mm`。只读用 `observe_end` 代替决策，正常闭环保留 `pick_decision` / `pick_stream`。平滑移动守卫 `pick_guard` 不要求独立决策。
- 双路模式 `raw_bmp` 和 `gemini_npz` 分别指向无损腕部图和同次外置检测的 `bgr`、`depth_mm`（float32，已校正，禁止重复补偿）、`robot_mask`、`timestamp_s`。外置检测结果和帧由 `get_latest_detection()` 同锁返回，时间为接收时刻 `gemini_frame_s`。蓝块未检出时仍可保留遮罩，`gemini_s` 为空。相同外置帧复用文件。两路各自最多排队 8 帧。
- [核验器](../task2_visual_servoing/scripts/check_pick_recording.py) 核对 `sample_id`、历史插值、文件解码、帧号和时间戳、队满与关闭统计、流式动作写入结果。缺文件、缺决策、队满、写入失败或运行报错会非零退出。旧日志缺少配置头时拒绝判定。配对检查与周期达标分开评估。下一步先复核机位、自检与未存图时的视觉耗时，再受监护对照悬停及缓降时的决策、实际写入和写前时效。

**回归**　在仓库根目录执行 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests -t .`，238/238 通过，含 [8 项同步记录测试](../task2_visual_servoing/tests/test_pick_recording.py)。两种 `scripts/task2-so101 dry-run`（含与不含 `--pick-only`）和两个启动脚本的 `bash -n` 均通过。用上述 03:20:23 日志替代采集端复查保存脚本，自动生成的报告除本轮目录名外与独立核验结果一致。

## 2026-12-20 棋盘格与同步诊断

- 实机采集已由现有会话 `outputs/wrist-latency-calib/session-20261220-021457` 完成。三轮 8×5 棋盘格、24.86 mm、腕部 1280×720、combo 轨迹。用下方命令在独立目录复算，避免覆盖采集报告。
- 本轮离线复核通过。速度相关建议值 57.77 ms。采集时 25 ms、复算时工作树配置 56 ms、建议值三组对应的静物 XY 标准差中位数为 1.21 / 0.66 / 0.72 mm，伪速度 P95 中位数为 28.6 / 21.2 / 21.4 mm/s，超过 25 mm/s 共 47 / 20 / 21 帧。每轮建议值按工具各轮估计计算。报告和终端按当前配置标注对照组。棋盘格结果不能代替蓝块闭环验收。
- 实机入口带 `--motion-log` 时记录控制线程消费的观测。按 `sample_id` 关联 `pick_sample` 或 `descent`、`pick_decision` 及流式动作的 `pick_stream`。后者记录写入返回或拦截时刻，实际下发角见相邻 `stream.sent`。平滑运动中额外的腕部复核记为 `pick_guard`。各 `*_s` 时间点使用同一单调时钟，外层 `t` 为日志启动后的相对秒数。
- 从 `frame_seq`、`receive_s`、`exposure_est_s`、`joint_s`、`joint_deg`、`history_start_s`、`q_image_deg` 核对曝光估计与关节历史。无新帧时接收信息为空，`obs_s` 可仍指向上一帧。曝光估计早于历史起点时插值会夹到端点。
- 受监护按[手册](Task2实机调试与协作学习手册.md)先做只读检查与悬停验证。需要原图时在主入口参数中同时提供 `--motion-log <本轮目录>/motion.jsonl --wrist-frames <本轮目录>/wrist`，图像目录须尚不存在。后台最多排队 8 帧。核对 `raw_png` 文件存在、`queue_full` 和退出时 `wrist_frames_closed.failed`，缺图不能当作相机断帧。原图默认关闭，需预留磁盘空间并对照有无存图的控制周期。静臂配对及耗时见上文，运动闭环的静止块误报和移动保护待测。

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

## 2026-12-20 冻结双层防护、联合测速暂停确认正式启用与耗时模拟（`452a3df`）

针对上述两项上线阻塞，完成以下加固并正式在默认配置 `task2_visual_servoing/config/task2.json` 中启用 `state_machine.descent_speed_review`（离线已全量验证，待受监护实机复测）：

1. **双层画面冻结（`restamp`）防护**：
   - **取流层（`core/wrist_stream.py`）**：`WristCameraStream` 默认 `drop_duplicate_frames=True`，对接收到的连续帧先做稀疏快速比对再做全帧 `np.array_equal` 精确校验；逐像素完全相同的驱动/ffmpeg 补帧不刷新 `timestamp_s` 与 `seq`，仅累加只读计数 `duplicate_frames`（记入 `motion.jsonl` 的 `wrist_duplicates` 及超时诊断）。偶发 1 帧补帧被跳过不产生错位尖峰，持续冻结自然在 `wrist_max_age_s = 0.13 s` 内拦截。
   - **跟踪器层（`perception/wrist_tracker.py`）**：`WristBlueTracker.observe()` 对完整图像计算上下半帧 64-bit `zlib.crc32` 摘要（~0.6 ms、无下采样盲区）。若整帧像素零变化且相机 3D 光心位移 `>= 1.5 mm` 或旋转 `>= 0.5°`，立即判为冻结重打时间戳（`velocity_status="frozen_frame"`）并返回 `None`，且锁定冻结标记直到图像内容真正更新（不会因超过 `lost_s` 触发 `reset()` 而漏放一帧）；静态无噪声合成画面下 `q` 不变时零误报。
2. **联合测速与缓降暂停确认升级启用（`control/descent_speed.py`、`control/m21_state_machine.py`）**：
   - 配置显式化为 `state_machine.descent_speed_review`（`enabled=true`, `window_frames=3`, `confirm_timeout_s=0.25`, `resume_speed_mm_s=10.0`, `confirm_instant_mm_s=10.0`, `max_sample_span_s=0.35`），`config/loader.py` 补充边界校验与旧 JSON 缺省回退。
   - `M21StateMachine` 默认按配置启用 `speed_review`；切入 `IBVS_DESCENT` 时调用 `seed()` 写入第一个位置样本；复核期除多帧趋势 `> 25 mm/s` 且瞬时 `> 10 mm/s` 外，新增与触发步同向的再次超速（位移夹角余弦 `> 0.3`）确认回退；样本跨度超 `0.35 s` 自动修剪；`final_ready` 在趋势可用时要求其 `<= 10 mm/s`，缺失时的行为见下文。
   - `motion.jsonl` 的 `pick_decision` 新增 `speed_trend_mm_s`、`speed_review`（`idle/pending/confirmed/expired`），与 `sample_id` 一一对应。
3. **更新后的四组离线对照结果（含固定模拟耗时 `--compute-ms 25 --write-ms 8`）**：
   - 复现命令在前述三条基础上追加：`--log "$log" --compute-ms 25 --write-ms 8`。

| 工况组 | `restamp` 盲写次数 / 结果 | `spike`（`review` vs `instant`） | `slow` 30 mm/s（停下行 / 回退 / 额外下降） | `push` 350 mm/s（停下行 / 回退 / 额外下降） |
| --- | --- | --- | --- | --- |
| 固定 30 Hz（5+3 ms） | **`1`**（原 `11`）→ 拦截中断 | `review` 保持 100.0 ms 恢复授权；`instant`/`trend` 误中断 | `93.33 / 126.67 ms / 2.181 mm`（停下行与额外下降同 `instant`） | `60.0 / 60.0 ms / 1.382 mm` |
| 实测间隔（5+3 ms） | **`0`**（原 `6`）→ 拦截中断 | `review` 保持 118.7 ms 恢复授权；`instant` 误中断 | `174.0 / 238.6 ms / 1.724 mm`（停下行与额外下降同 `instant`） | `57.1 / 119.9 ms / 0.339 mm` |
| **实测间隔 + 模拟耗时（25+8 ms）** | **`0`** → 拦截中断 | `review` 保持 118.7 ms 恢复授权；`instant` 误中断 | **`199.0 / 263.6 ms / 2.059 mm`**（停下行与额外下降与 `instant` 逐位一致，`stale_at_apply=0`） | **`82.1 / 144.9 ms / 0.735 mm`** |
| 压力组（量化+1px抖动+旧25ms） | **`1`** → 拦截中断 | — | `238.6 / 299.4 ms / 2.220 mm`（Gemini 8.50 mm 移位硬拦截） | `57.1 / 119.9 ms / 0.497 mm` |

上述表格中的 `25+8 ms` 是固定计算和写入耗时参数。脚本使用合成图、关闭 YOLO、模拟执行器及 Gemini。停止时刻表示模拟命令生效，尚无实机停止距离或冻结期间写入次数的验收结果。

<a id="p0-review"></a>

## 2026-12-20 默认 P0 路径复核（`452a3df`）

**离线对照**　按上方命令用 `012226` 时序和 `--compute-ms 25 --write-ms 8` 重跑 10 场景 × 3 策略。历史 5 个超速点均先保持，缺少各次中断后的连续观测，不能认定全部可恢复。合成 11 px 单帧偏移时，联合策略保持 118.7 ms 后恢复至下探授权。30 mm/s 慢移时瞬时策略和联合策略都在 199.0 ms 首次停止下行，额外下降 2.059 mm。联合策略在 263.6 ms 退出缓降，较瞬时策略晚 64.6 ms。此例只说明首次停止未推迟。

**固定棋盘格独立复算**　沿用 `session-20261220-021457` 三轮和 56 ms 补偿。用 `analyze_trial` 的 `static_board_pose.T_base_board` 和原始 `valid_mask` 调用 `evaluate_static_stability`，这次包含静止段，以免运动筛选在复核中截断序列。得到 847 个有编码器插值支持的位置，轮内共 844 次测速。每轮用第一个位置初始化 [SpeedReview](../task2_visual_servoing/control/descent_speed.py)，按相邻基座 XY 位移除以接收间隔计算瞬时速度，`now=stamp=t_vis`，遇 `retreat` 用当帧重新初始化。21 次暂停中 20 次恢复，1 次误判持续移动。第 1 轮相邻两步分别间隔 20.84 和 29.79 ms，第二步瞬时 23.31 mm/s、趋势 27.96 mm/s，满足 `confirmed_motion`。此处只回放测速决策，机械臂按原采集轨迹运动，不随暂停改变。上文 676 次仅统计运动段。两者均不能推算蓝块抓取成功率。

**旧版本离线复现（[修复见下文](#p0-fixes)）**　使用默认 `_pick_machine` 和 [状态机](../task2_visual_servoing/control/m21_state_machine.py) 的 `step()`，按 `tests/test_ibvs_timing.py` 构造已对中缓降，俯角 25°、目标顶高 37.6 mm、外置目标持续有效、关节速度为零。

1. **缺少趋势仍授权下探。** TCP 设为 `[227, -17, 62.6] mm`，上次有效测速在 0.97 s。用 `render_top` 合成静止目标并依次在 1.00、1.06、1.20 s 提供新图，首张重建测速，1.10、1.14、1.18 s 沿用 1.06 s 观测。首张无速度导致复核窗口重置，后两张间隔 140 ms，满足 150 ms 差分上限且超过 130 ms 稳定期。`trend_ok` 放行 `None`，1.20 s 返回 `EXECUTE_GRASP`。应验证启用复核时，在趋势有效且稳定前不能授权。
2. **非连续超速仍可触发回抬。** TCP Z 改为 90 mm，从锚点起每 30 ms 依次给腕部 X 偏移 `0 → 0.90 → 0.45 → 1.35 mm`，保持其他观测有效。瞬时速度大小为 `30 → 15 → 30 mm/s`，中间反向。末帧趋势仅 7.5 mm/s，程序仍从 `HOLD` 转为 `Descent retreat`。复核期的方向比较对象一直是首次超限步。需核对连续性并保留真实推移的快速拦截。
3. **终态日志丢失。** 上例以及首次超限后一直以 15 mm/s 同向移动至复核超时的用例中，`_transition()` 先清空复核器，实机入口随后读取到 `idle` 和空趋势。排查时优先看 `state.reason`，后续应保留换态前的判据。

当时仅做复核，未改控制代码。原单测分组复跑通过（时序、标定和 M2.1 共 96 项，其余 130 项），以上边界用例另行离线复现。

<a id="p0-fixes"></a>

## 2026-12-20 三项边界修复与离线回归

基于 `7711a4d` 的复现记录，沿用 56 ms 补偿与原门限。用 [时序测试](../task2_visual_servoing/tests/test_ibvs_timing.py) 和 [M2.1 测试](../task2_visual_servoing/tests/test_m21_ibvs.py) 复现旧行为后验证修复。

1. 启用复核时，预抓处的趋势必须为有限值且不超过 `settle_speed_mm_s`，缺失则清零稳定计时。上例 1.20 s 只有两个样本，仍对中。1.24 s 趋势重建才开始计时，1.36 s 仍不下探，1.38 s 才授权。显式关闭复核的离线对照保持原行为。
2. 每次新帧只记住当前瞬时超速位移。未超速即打断连续性，重复时间戳不推进，反向超速用新方向重新比较。上例 `30 → 15 → 30 mm/s` 保持，接着两帧静止后恢复。另用四帧窗口隔离方向判据，反向后连续两步向左超速仍会确认。趋势与瞬时联合确认、250 ms 超时和位置保护独立生效。
3. `M21StateMachine.last_speed_review` 保存当次 `step()` 的不可变结果。实机入口 `pick_decision` 保留 `speed_review` 和 `speed_trend_mm_s`，新增 `speed_review_verdict`（`pass/hold/retreat`）与 `speed_review_reason`。本周期未复核则新增字段为 `null`。超时先于拟合判定，故 `expired` 的趋势取自超时前最后一个窗口。用模拟设备调用 `_run_pick`，确认运动和超时换态当帧分别记录 `confirmed`（30 mm/s）与 `expired`（15 mm/s），下一周期均回到 `idle`、空趋势。复核结论 `retreat` 表示中断缓降，实际保持还是回抬取决于高度。

**方向判据补充检查**　离线临时设窗口为 7 帧，用 4 步序列隔离方向判据。起点为零，每步 30 ms，从 `(±30,0)、(0,±30)、(20,20)、(±15,0)、(25,0)、(0,0)` 共 9 个 XY 速度（mm/s）任选一个。未退出时额外插入一次同时间戳的缓存观测。6,561 组结果与相邻两步都大于 25 mm/s 且夹角余弦大于 0.3 的条件一致，1,807 组确认、4,498 组保持、256 组通过。默认仍为三帧。

**验证范围**　按上面的 `012226` 命令加 `--compute-ms 25 --write-ms 8` 重跑 10 场景 × 3 策略，结果与修复前保存的 JSON 一致。这批场景的输出指标未反映上述差异，新旧行为由单独的边界回归测试区分。5 个历史超速点均先暂停。单帧偏移保持 118.7 ms 后恢复，慢移与快推分别在 199.0 和 82.1 ms 首次停止下行。

按上一节全程棋盘格方法重算，844 次测速中 21 次暂停，20 次恢复。第 1 轮仍有 1 次 `confirmed_motion` 误判，走的是独立的趋势与瞬时联合判据。未放宽保护阈值。实机仍需核对静止蓝块、慢移保护与同步日志。

**回归命令**　在仓库根目录用 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests -t .` 通过 230/230 项。用同一解释器运行 `-m task2_visual_servoing.scripts.test_ibvs_sim_offline`（4/4）和 `-m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline --scenario full_m21_to_m22_vertical_grasp`（完成叠放并回 Home），各自用 `--output` 写入独立临时文件。`-m task2_visual_servoing.scripts.run_task2_pick_stack --dry-run` 和追加 `--pick-only` 的预检均通过。未操作实机。
