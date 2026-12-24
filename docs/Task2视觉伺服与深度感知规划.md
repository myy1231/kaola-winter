# Task 2：双流派视觉伺服与 RGB-D 深度感知规划

## 共享进度 · 实机与 P0（2026-12-24）

- **12 月 24 日 [M2.2 持物回抬 2 mm 或持续纠偏](#m22-retreat-alignment)**　按组长要求放宽基础半径至 2 mm，通道外允许向锁定绿块纠偏，额外离轴上限暂取 6 mm。20:28 第 74 拍的拒绝候选仍会越过最近点，分段第三步离线可改选偏轴约 1.98 mm 的指令。三组通道外合成起姿均能返回悬停复核，待带原帧实测负载响应和偏航跳变。

- **12 月 24 日 20:28 [缓降偏航超限与分段回抬停机](#m22-retreat-202854)**　M2.1 抓取交接与 M2.2 转运完成。缓降第 74 拍偏航 −7.989° 触发回抬。首条流式回抬量化被拒，分段回抬等稳后首段写入 3 步，停稳复核时触发 1 mm 通道保护并保夹冻结。离线复算分段末步肩肘与腕部先后响应可越界。下一步需用同步原帧区分偏航拟合波动与块体转动，并补分段逐步反馈回归。

- **12 月 24 日 02:55 [Gemini 10 Gbps 标称口出流实测](#gemini-usb-stream)**　相机已挂载，Windows 根集线器与 WSL 均确认当前连接为 5 Gbps。两档同步 RGB-D 都通过裸桌自检。各取约 15 s，`848×530` 发布 30.0 Hz，`1280×800` 发布 12.5 Hz 且出现长间隔。高分辨率可用于静态采图，闭环继续使用默认档。仅开外置相机，待查高档同步帧波动。

- **12 月 24 日 [M2.2 缓降暂停与续降](#m22-descent-pause)**　暂停收回超前参考并保留承重前馈，底心稳定且连续对中后按实测净空续降。Task 2 单测 454/454，含 02:13 关节反馈和带载回归。PBVS 6/9，与改动前一致。未连实机，待带原帧复测两项 P0，偏航跳变仍待确认。

- **12 月 24 日 [M2.2 回抬反馈同步](#m22-retreat-feedback)**　首次成功写入后重计停滞，确认反馈稳定并复查分段起点。02:13 第 51 拍在当时 1 mm 通道下离线两组关节先后到位的最大横偏估计从 2.62 降至 0.66 mm。

- **12 月 24 日 02:13 [缓降偏航超限与回抬起点漂移](#m22-retreat-021359)**　偏航误差 −6.932° 触发回抬。分段规划后 F4 又动 0.527°，估计起点距回抬轴线 1.69 mm，超过 1 mm。离线只把 F4 换回规划值，首段即通过。优先复核回抬切换时的反馈和缓降暂停，偏航跳变来源待 RGB-D 复核。未改控制与仿真。

- **12 月 24 日 [回退 M2.2 悬停后执行保护增量](#m22-post-hover-rollback)**　将 `110c243` 对悬停、缓降、回抬及柔顺放置的底角净空采样恢复到父提交口径，柔顺放置的手部判定、力矩恢复及异常处理也恢复原流程。转运保留精确中点及硬底线检查，放置法向上限仍为 12°。待受监护复测悬停和落座。

- **12 月 24 日 01:35 [M2.2 悬停制动与小步停滞](#m22-hover-roll-brake-013552)**　实机完成转运后停在 `TRACK_HOVER`。324 拍的横偏最小 4.358 mm，从未达到 2.5 mm 门限。末段 F5 实测 −31.341°，距上限 −25° 仅 6.341°，持续修正方向进入 10° 制动区。制动时五轴以实测角重新发小步，反馈连续 319 拍不动。固定反馈离线复现参考指令不累积，待验证腕滚分支或制动下参考保留。日志未记录退出原因。

- **12 月 24 日 01:30 [M2.2 缓降横偏与回抬通道拒绝](#m22-retreat-013020)**　12° 门限下，预测放置法向 10.036°，实机完成转运并进入缓降。横偏升至 6.722 mm 后触发回抬。流式量化未找到符合 1 mm 垂直通道的指令，分段回抬也在起步前被同一检查拒绝。停机时未进柔顺放置。日志复算确认下降目标冻结后仍在追赶高度，待核对缓降轴跟随与回抬起点衔接。

- **12 月 24 日 [M2.2 放置法向放宽至 12°](#m22-placement-tilt-011030)**　01:09、01:10 两轮均在静止校准完成后、转运前因预测触地法向超过原 8° 上限中止。现将候选筛选、触地规划及非柔顺模式的开爪实测复核共用的上限提高至 12°。01:10 摆位的三组近似姿态均可规划完整路径，选中倾角 9.63°–10.62°。待受监护复测松爪、撤离和落稳验收。

- **12 月 23 日晚 [双视角偏差根治（方案 A 零 FK 固定指自检 + 5.0 mm 粗异常门卫 + 方案 B 去局部高斯补丁重标运动学）与 22:13:48 M2.2 转运起升死锁修复（离线与两轮 Codex QA 全闭环，待受监护复测）](#dual-cam-zero-fk-221348)**　排查 `/mnt/e/kaola-winter/task2-so101-runs/` 三份晚间实录（`220450-8NSZxB`、`221109-2DFCe8` 双视角 `3.04 / 3.08 mm > 2.5 mm` 中止；`221348-qLcd4E` M2.2 转运起升净空死锁）：① **方案 A（不含额外非对称 `jaw_offset_mm`）**：在 `wrist_tracker.py` 与 `run_task2_pick_stack.py` 落地**零 FK 固定指像素自检**（`wrist_tracker.fixed_jaw_check`，50 组历史启动帧中位参考，门限 `≤ 4.0 px`，完全免疫 F1–F5 运动学与外置漂移；启动期校验、粘连可延至悬停复核、预抓前严核且校验帧龄与序列推进，禁止未验证即下探；加载器严审 `exclude_polygons` 非退化有效面积），同时将 `state_machine.max_dual_camera_xy_diff_mm` 放宽为 `5.0 mm` 粗异常护栏；② **方案 B**：从 `task2.json` 移除仅在 `F5≈-80°` 有效的局部高斯补丁 `geometry.local_pan_correction`（保留代码向后兼容），以 45 姿棋盘 + 20 姿 P1-1 + 25 组跨 `F5` 蓝块（含 10 组近中区全腕角实录，`p1_weight=6.5, cube_weight=24.0`）联合重标并原子写回 `task2.json`（备份留存 `outputs/kinematics-multisource-20261223/`），官方 4 门验收全过（P1-1 `3.18 px`、14 组端到端中位 `1.26 mm` / 最大帧 `2.23 mm`、盲测留出 `2.12 / 0.88 mm`、12-22 5 组回归全过；扩展 25 组中仅凌晨漂移组 `002159` 为 `2.75 mm`，仍远低于 `5.0 mm` 运行门限），晚间 11 组全盲实录末帧射线重投影由无补丁中位 `3.93 mm`（最大 `4.14 mm`）降至 **`1.69 mm`（最大 `2.82 mm`）**；③ **`221348` M2.2 转运起升死锁三联修复**：`M2.1 lift` 启用 `upward_preload_headroom=True` 保存 `-3.87°` F2 预紧边界，`LOCK_GREEN_TARGET` 初始 `HOLD` 改用 `SO101ServoBus.hold_settled_or_current_pose`（先核验 5 轴 `Torque_Enable==1`，保留预紧不覆写下垂实测位）；`M2.2 Carried cube transit` 首段纯起升启用 `blend_preload=True, upward_preload_headroom=True` 并对冷启动前置线性建 F2/F3 向上前馈；`_carried_guard` 增加受硬物理底线约束的向上微越界恢复（`soft_recovery_margin_mm=3.0`）并在 `_carried_guard` 与 `kinematics.check_carried_cube_clearance` 统一保证偶数细分覆盖精确中点；顺带加固 `_execute_stack_move` 非 `clear` 手部帧即时拦截及 `restore_gripper_torque_limit` 回读与失败强制中止上报。经 2 轮 Codex（`gpt-6.3-astra / high`）独立对抗审查关闭全部 10 项安全/边界缺陷后，本地独立验证全量单测 **446/446**、两种 `--dry-run`、IBVS `4/4` 与官方 `verify` 全过。未触碰 Task 1 与锁定相机标定；未连真机，待受监护实测。

- **12 月 23 日 21:15 [WSL 串口与 Gemini 挂载恢复](#wsl-serial)**　Windows 显示两台设备均为 `Shared`，WSL 未枚举 USB 总线。加载 USB/IP 驱动并挂载后，从臂六轴连续 5 次位置回读成功，Gemini 15 帧 RGB-D 通过裸桌自检。本轮仅验证挂载与通信，仿真树无需改动。

- **12 月 23 日 [M2.1 默认按夹取成功抬升](#m21-assume-grasp)**　正式入口闭爪完成后按成功继续，F6 负载、位置窗口和速度停稳仅供闭爪诊断。保留照常轮询、闭爪目标回读、抬升路径保护及 M2.2 交接后的持物检查。待受监护复测。

- **12 月 23 日 [转运前静止校准](#stack-static-calibration)**　保持五轴和夹持后，同窗收集 8 帧绿块并要求至少 5 帧一致的蓝块 6-DoF。01:59 实录 5/8 入选，仍能规划转运；两组首窗对照暂保留 3 mm / 5°。**21:18 实录复现 `Waiting for fresh green observation` ↔ `Collecting...` 往复**：开启 6-DoF 拟合后单步 `0.19~0.38 s` 反复超过 `0.3 s` 帧龄上限，且单帧缺绿即清窗。已改为仅初始静止锁定阶段跳过帧龄截断、不因缺绿清窗并将滑窗放宽至 `5 s`（运动闭环阶段保留 `0.3 s` 检查）。119/119 单测通过，待受监护实测。

- **12 月 23 日 [完整路径择优](#stack-complete-path)**　保留 F5 安全范围和蓝块 8° 上限，按完整可行路径回溯。01:59 起姿离线规划 93→95/108，原通过组均保留。带响应回放中实录与第一反例回家，第二反例仍在柔顺下探时量化拒绝。待查低位反馈与实机耗时，未动仿真平台。

- **12 月 23 日 [柔顺放置后直接抬升](#soft-direct-lift)**　确认全开后水平让位 4 mm，再上抬 12 mm 回 Home。全开确认后即取消叠块包络检查。**21:30 实录（`r6GhzF`）验证初始 8 帧锁定一次通过**，对准 `dxy=0.262 mm`、`dyaw=0.575°`、`dz=0.03 mm`，但 `M2.2 soft_plunge` 第 24/28 步报错：因 `z_dir=None` 无抗重力前馈且 `F3` 反向静差约 `2.5°~3.5°`，`F3` 卡在 `3.87°` 而 `F2` 顺重力独自下压使底角微破 `floor=top+0.5 mm`，连原地 tick 也被拒。已启用 `z_dir="auto", blend_preload=True, sync_elbow_lag_deg=1.0`，增 `soft_guard` 微越界（`≤1.5 mm`）原地保持/上抬防死锁，并明确 `_quantized_goal()` 拒因。157/157 单测与 `--dry-run` 通过，待受监护实测。

- **12 月 23 日 [联动中断排查](#m22-stop-review)**　01:59 实录在悬停截断，无法确认最终停因。`a62ab2a` 离线近中区 48 组单抓控制完成，42 组转运可规划。加入五轴响应后暴露释放净空和悬停停滞，保留门限的候选修正仅部分有效。先补离线验证，未改实机与仿真。

- **12 月 23 日 [M2.2 +8 mm 漏斗 PBVS 精修、写死绿块与两步柔顺 SOFT_PLACE（离线与 QA 全过，待受监护复测）](#m22-pbvs-soft-place)**　按组长定版落地整套 M2.2 精修与柔顺放块方案：① **FK 遮罩补全**：`core/kinematics.py` 修复浅抓固定指 `Z∈[-22.1,-9.6]` 中段遮罩缺口并给腕部 PCB 视觉遮罩增加 `+1.5 mm` 余量（桌面物理净空包络 `_envelope_tool_mm` 不变）；② **初始 8 帧静态 6-DoF 一次校准 + 绿块彻底写死**：`LOCK_GREEN_TARGET` 8 帧锁定绿块后全程跳过绿块分割/拟合（撤臂回 Home 后仍保留独立验收），同步用静止 8 帧 6-DoF 校准持物 `R_tool_cube`/吃深/偏航（3D 一致投影 `_nominal_cube_yaw`），后续全程跑快速 4-DoF 蓝块追踪；③ **+8 mm 漏斗 PBVS 与抗振荡**：`_plan_transit` 择优背离相机的 F5 90° 分支并直落 `+32 mm` 悬停入口，`GUARDED_DESCENT` 按漏斗暂缓降 Z（`funnel_pause_xy/yaw=3.0`）、短丢蓝 `0.25 s` 缓冲、`≤12 mm` 锁偏航（先锁后 `observe_blue`）、深度残差 `≤2.2 mm` 门控并修复静摩擦下 F4 顶限 `90°` 的限位抖动，终修停稳 `+8 mm`；④ **两步柔顺 `SOFT_PLACE` 与固定指让位撤离**：到位后先降力矩（`Torque_Limit=95`）并卸除 `8 tick` 预紧垂直下探至 `+1.5 mm`（豁免持物负载锁但保留外置流在线、臂轴健康与异常/中断全路径自动恢复 `close_torque_limit=220`），到位后增 `+15 tick` 形成窄槽导向驻留 `0.18 s`（校验未卡死）再恢复满力矩张开至 `2150`；空爪撤离先锁偏航沿 `+X_tool` 让位 `4 mm` / 上升 `6 mm` 再垂直抽离回 `home_deg`。经 1 轮 Codex（`gpt-6.2-sol xhigh`）独立只读对抗审查并修复全部 5 项安全/边界缺陷（异常全路径恢复夹爪力矩、写前帧龄二次校验、默认 `SOFT_PLACE` 流在线检查与导向卡死保护、首帧低位锁偏航时序、`loader.py` 参数上界与未知键校验）。离线验证：`015927` 实录 `TRACK_HOVER` 帧回放 `rmse_med 3.31→0.73 px`、`iou_med 0.851→0.958`、单帧视觉耗时 `95.1→29.9 ms`（>30 Hz）；单测 `test_m22_pbvs`（93/93含 7 项 `SOFT_PLACE` 故障注入）+ `test_task2_hardening`（8/8）+ `test_pick_stack_handoff`（9/9）全过；两种 `--dry-run` 全过；8 组静止绿块离线 PBVS 仿真场景 `8/8` 全过（`dXY 0.04–0.15 mm`、`dYaw 0.01–0.47°`、零安全违规）。未连接真机，下一步受监护实机跑 `scripts/task2-so101-save stack --show --save-frames`（或 `full --save-frames`）验收。

- **12 月 23 日 [运行日志改存 E 盘](#task2-run-log-path)**　`task2-so101-save` 将新日志和双路录帧写入 `/mnt/e/kaola-winter/task2-so101-runs/`，旧日志沿原路径读取。

- **12 月 23 日 [M2.2 固定绿块](#m22-fixed-green)**　01:48 实机已连续搬运完成，悬停因绿块偏航与 XY 抖动重锁 24 次。按组长要求改为首次 8 帧融合后固定目标，删除绿块自身 XY/偏航漂移检查。原日志离线重放重锁 24→0，仍有 7 次缺测。待静止双块实机验证对齐、开爪和回家。仿真树无需改动。

- **12 月 23 日 [M2.2 连续搬运](#m22-transit-0134)**　01:34 实机在第八段停稳超时，未开爪。起升与横移分开，同净空横移连续执行，转运按四帧整窗停稳。实录目标离线重放两组进入悬停跟踪，9 个离线场景全部回家，8 个通过全部判据。零滑移偏航 0.607° 超过仿真 0.5°。现场守卫配置未变，待监护复测。仿真树无需改动。

- **12 月 23 日 [裸桌自检与薄框边缘](#table-edges)**　扩大边缘降权到 848 档约 16–28 px，凌晨最近三次法向超限实录重放 3/3 通过。无框的 ±1.01° 与带 3 mm 薄框的 ±1.05°、±1.10° 合成斜面均拦截。带框 −1.022° 的临界用例从拦截变为漏过。保留 1°、3 mm、40% 和标定。待空桌及换摆位实机复核，仿真树无需改动。

- **12 月 22 日 [浅抓参数试验](#shallow-grasp-trial)**　本地抓取深度 10 mm，闭爪目标从 1796 调到 1800 tick，待单抓试验。上一档 1796 tick 的单抓与联动离线预检通过。

- **12 月 22 日 23:33 [WSL 从臂串口恢复](#wsl-serial)**　Windows 显示已挂载，Ubuntu 未枚举 USB 总线。加载 USB/IP 驱动并重新挂载从臂与 Gemini 后，裸桌自检、8 周期实机只读采样与双路原图保存均通过。抓取留待现场监护复测。

- **12 月 22 日 [抬升后持物与倾角复核](#post-lift-check)**　22:06 缺触发读数，22:08 缺复核原图。已补日志并改进倾角拟合，15° 限值不变。离线随机组正常 42/42，超限拦截 30→42/42，另有压力样本漏判。待近中区实测，仿真树无需改动。

- **12 月 22 日 [初始悬停偏航预对准](#hover-prealign)**　22 时四次单抓锁点均通过，正式入口默认启用，支持 `--no-hover-prealign`。27 组实录起点中启用 8 组，到缓降平均省 1.62 s。扰动回放两版均 41/48 到闭爪前，但有一增一减，最小净空下降。待同摆位实测。仿真树无需改动。

- **12 月 22 日 [闭爪前自适应微调](#plunge-trim)**　22:01 实录暴露肘轴未停稳即闭爪，补充冷却和整窗检查，四组起点 40/40 离线通过。两档接触检查与 `f5b88d8` 逐例一致，0.85 s 档仍有一例起升接触失败。21:29 实录触发后持物视觉复核 0/3，原因待查。需同摆位实机复测。

- **12 月 22 日 21 时 [斜放双机偏差与局部肩回转补偿](#local-pan)**　基于 `c6b2c86` 后 6 组实录。5 段 453 帧双机回放均生成单抓计划，3 次原拦截 2.82 / 3.84 / 2.61 → 0.92 / 1.69 / 1.71 mm。经验修正已配置，仅离线验证。2.5 mm 门限、两路外参不变。远伸 IK 和抬升倾角仍有独立失败。

- **12 月 22 日 [单抓周期对照](#pick-cycle-cost)**　四份末段实录均微调 12 次。近中区离线接触通过数为最小俯角 48/48、最近俯角 27/48，后者另暴露抬升量化异常。提速优先验证到位微调及高空轨迹，实机收益待测。

- **12 月 22 日晚 [跨工作区 3–5.7 mm 双机系统差根因定位、可选关节轴倾角建模与多源联合运动学精修落地（离线全过，待受监护多点复测）](#kinematics-multisource-tilt)**　离线排查 12 月 20–22 日全部 15 组实录、3 组棋盘格（45 姿）与 P1-1 ArUco（20 姿），排除感知偏差（双机 3D 轮廓 IoU `0.90–0.97`）与随机回差（`214839/215350` 同姿重复性 `0.09–0.42 mm`），定位两项叠加运动学根因：① 12-18 P1-1 未标定 `F5` 零位（偏约 `+1.69°`）且 `base_mount_transform` 吸收了过大的 `-3.61°` 俯仰角，引起 `~2–3 mm` 跨区偏移与 `-1.3~-2.5 mm` Z 偏；② 3D 打印肘/腕关节轴存在 `0.28°–0.90°`（`9–29σ` 统计显著）面外非正交倾角，在 `F3` 大幅摆动时诱发 `~2–3 mm` 纯切向偏差。按组长确认落地**方案 A**：① 在 `core/kinematics.py` 与 `config/loader.py` 新增向后兼容的可选字段 `geometry.joint_axis_tilt_deg`（`(5, 2)` deg，静态右乘 `chain[:5]` 副本不污染 `lru_cache`，FK/重力力矩/全部解析雅可比与 IK 自动继承且有限差分一致）；② 新增可复现脚本 `scripts/calibrate_kinematics_multisource.py`（`solve / verify / apply`，锁定 `wrist_camera.json` 与 `gemini305_calibration.json`，严禁触碰 Task 1 路径），联合 45 姿棋盘格 + 20 姿 P1-1 + 15 组静止蓝块精修 `base_mount_transform`、`model_zero_deg`、`gravity_compliance_deg_per_nm` 与肘腕 4 个非冗余倾角（`J3_rx=+0.28°`, `J3_ry=-0.70°`, `J4_rx=+0.90°`, `J4_ry=+0.62°`），4 重硬验收全通（P1-1 `3.25 px`、`low338` `0.49 mm / dz=-0.95 mm`、14 组跨工作区 `WristBlueTracker` 端到端中位 **`1.14 mm`** / 最大组中位 **`1.90 mm`** / 最大单帧 **`2.29 mm`**、官方手眼 Gate 2/3 全通、`12-22` 四组时间全盲留出最大组中位 **`2.35 mm`**、左区 `Y<100` 全盲留出 **`0.76 mm`**）并原子写回 `task2.json`（旧配置已备份至 `outputs/kinematics-multisource-20261222/`，未改 `2.5 mm` 门卫与 Task 1 文件）；③ 同步在 `perception/cube_model_rgbd.py` 补齐持物竖直窄带（`7–8 px`）退至 `2 px`（`5×5`）内腐蚀回退，解决 `[265, 50]` / `[285, 50]` 持物下降漏检。离线回归：全量单测 **394/394**、两种 `--dry-run`、手眼 `capture --dry-run` 与官方 `verify`、IBVS `4/4` 及 PBVS `far_workspace_tilt_fallback`（`0` 回抬、`0.115 mm`）全过。未连接真机，下一步由组长现场监护用 `pick --track-only` 在左/中/右多点实测复核 `dual_camera_xy_diff_mm`。
- **12 月 22 日 [初始悬停连续缺测计时](#hover-hand-193056)与[遮挡定位](#partial-edges)**　19:30 实录可定位 2/27 → 27/27 张，其中 26 张仅供观察。初始悬停缺少常规定位时停等，连续 7 s 中止，重获清零，整轮 75 s。已离线复测，待受监护验证。凹口检测无法保证识别人手。
- **12 月 22 日晚 [腕部 YOLO-Seg LetterBox 掩膜裁边根因修复与 18:21 近中区双机差排查（离线全过，待受监护复测）](#yolo-letterbox-fix)**　排查近中区蓝块 `(285, +48)` 实机中止 `run-20261222-182140-eHDA54`（双机差 `4.09 mm > 2.5 mm`）：确认 Gemini 机位（静态背景 `< 0.6 px`）与腕部支架（零 FK 固定指 `p95_out=0.00 px`）均未松动，定位两项叠加根因：① **软件根因（`+1.57 mm` 假偏差）**：经 1 轮 Codex `gpt-6.3-astra (high)` 独立对抗审查指出，`YoloBlueGate.predict_masks` 对 `retina_masks=False` 输出的 `384×640` LetterBox 掩膜直接 `cv2.resize` 到 `1280×720` 未扣除上下各 `12 px` 居中填充，导致图像上下部蓝块边缘被向中心纵横压缩 `13–16 px`（实测帧 1001 切掉底边 `8 px`、向 `+X` 拽偏 `+1.57 mm`）；已在 `wrist_tracker.py` 落地 `_unpad_and_resize_mask`（与 `ultralytics.utils.ops.letterbox_span` 逐像素等价）并保持原有严格逐像素 HSV 交集（零干扰外泄、零延迟增量），5 组实录 `139/139` 帧（CUDA Graph）与原生 HSV 中心差全部降至 **`0.0000 mm`**（`obs_med 16.5–17.5 ms`，帧 1001 双机差 `4.09 → 3.00 mm`，IoU `0.934 → 0.966`）；② **遗留系统差（`~3.0 mm`）**：新 `T_tool_cam` 写回后未同步重对齐 12-18 绑旧外参标定的 `T_base_ext`/P1-1，导致近中区 `(285, +48)` 仍留 `~3.0 mm` 空间残差（保持 `2.5 mm` 门卫不放宽），下一步先离线重对齐 `T_base_ext` 排查。
- **12 月 22 日晚 [无限制观察位 1 初始化全入口落地 + 新外参首次受监护单抓通过]**　① 新多源外参首次实机单抓 `run-20261222-175539-gVWZyi`（`pick`，无回抬、一次闭环成功）：裸桌自检 `0.24° / -0.48 mm / 78.4%`，两段下探 `pre_tilt_guarded` 实测固定指净空 `6.80 mm`（对 Gemini）/ `6.22 mm`（对腕部），F6 停稳 `tick=1816, load=108`，抬升视觉复核 `3/3` 通过（离桌 `84.7 mm`、偏心 `3.54 mm`、偏航 `1.52°`）；记录两个待多角度复测的边际点：极端腕角 `F5=-68.5°` 末段双机差 `2.482 mm / 2.500 mm`（法向仅 `+0.64 mm`、切向 `2.40 mm`）及抬升倾角差 `12.77° / 15.0°`（`q4=89.8°` 工具自带 `16.73°` 倾角）。② 按组长要求在全部 Task 2 真机代码统一接入无业务限制初始化（`SO101ServoBus.open_gripper_smoothly` + `move_joints_unrestricted` + `observation_start.initialize_observation_start`）：所有非持物流程（`pick`、完整流程、`calibrate_wrist_handeye.py capture`、`calibrate_wrist_latency.py`、`run_m21_ibvs_pick.py`）启动时自动先原地平滑张开夹爪至 `open_tick=2150`，再平滑回观察位 1 `home_deg`，不再报 `Observation 1 requires an empty open gripper` 或低位/工作区拦截，仅保留舵机健康、校准/软限位单调收敛、慢速平滑与堵转冻结保护；同步新增独立 `scripts/task2-so101 init`、`scripts/task2-so101-save init`、`--init-only` 与 `calibrate_wrist_handeye.py init`，以及 `--save-frames`（等价 `--sync-frames`）；持物 `stack`（`--m22-only`）与只读 `check`/`observe`/`dry-run` 保持跳过。
- **12 月 22 日 [多源联合手眼重标、任务导向验收与原子写回（离线全过，待受监护实测）](#handeye-multisource-apply)**　按组长决策落地三源自由联合求解（`calibrate_wrist_handeye.py solve-multisource`：16:46 零 FK 双指原始 STL 网格留出 1 档 + 12 月 21 日两轮高位 30 姿 + 12 月 22 日低位 `low338` 15 姿，权重 `jaw=2.0 / high=0.6 / low=1.0`，不强制 PCB X）及任务导向 `verify`（`task_oriented_v2`：Gate 1 校验零 FK 活动指留出 `≤ 3.0 px` 与多姿棋盘格证据完备性；Gate 2 仅以固定指落入 `exclude_polygons[0]` `p95 ≤ 3.0 px` 为硬门限，PCB X 与旧凸包照片降为诊断；Gate 3 扩展至 8 组跨 `F5` `74.8°` 实录，强制组中位 `< 2.2 mm`、单帧 `< 2.5 mm`、固定指外法向 `∈ [-2.1, +2.0] mm` 且 `≥ 2` 组/`≥ 45°` 跨度）。正式求解产出 `t = [-10.530, 70.016, -95.992] mm`（相对旧配置 `dt = (+3.52, +5.48, +1.29) mm`、`drot = (-0.92, +0.01, +0.27)°`，零 FK 活动指留出 `1.72 px`、低位棋盘 XY `1.05 mm`、8 组跨 `F5` 蓝块最大中位 `1.99 mm` / 最大单帧 `2.13 mm` / 固定指法向 `[-1.79, +0.38] mm`、诊断 PCB X `-10.91 mm`），已通过三门验收并原子写回 Task 2 `wrist_camera.json`（旧配置已备份至 `outputs/wrist-handeye-calib/multisource-20261222/`，Task 1 `config/`、`src/` 及 `task2.json` 安全门限未改）。完成 1 轮 Codex（`gpt-6.3-astra high`）独立只读对抗审查并全部修复其指出的 5 项验收/写回边界缺陷（缺棋盘证据、单帧 `0°` F5 绕过、`apply` 未查 Gate 2/3 `skipped` 与 `rtol=0`、Task 1 `--out` 防护、`low338`-only `diagnostic_only` 保留）。离线回归：全量单测 **378/378**、两种 `--dry-run`、IBVS `4/4`、`capture --dry-run`、`codex/task2-sim@0a271f7` 近中区 `--near-grid` **48/48**（`0.85s/0.95s` 零碰块）及 6 组实录预抓点对抗 P2 回放 **6/6**（双机门卫全通、零碰块、最大双机差 `2.12 mm`、最大滑移 `1.12 mm`）。未连接真机，保持 `pre_tilt_wrist_recheck=false` 与 `2.5 mm` 双机门卫，下一步进入受监护渐进实测。
- **12 月 22 日 [两段式预调角直插（变体 2）、F6 停稳防空抓与抬升视觉复核合入（仅离线通过）](#pre-tilt-plunge-v2)**　按组长确认直接合入三项精度与防误判加固：① `task2.json` 默认启用 `plunge_mode="pre_tilt_guarded"`（`pre_tilt_clearance_mm=25.0`、`pre_tilt_tilt_policy="min"`、`preferred_fixed_gap_mm=5.5`、`pre_tilt_wrist_recheck=false`），阶段 A 在高空安全区完成最小可行俯角切换与固定指让位并停稳，阶段 B 恒定俯角垂直直插并保留 `_PlungeFeedback` 轻守卫；② 加固 `servo_bus.close_gripper_and_verify`（`holding_max_tick_delta=1`、`holding_settle_s=0.15`），要求指令抵达闭合目标且指爪速度停稳后连续确认并驻留 `0.15 s`，彻底消除空抓闭合途中 PWM 假阳性与小角度起升接触微抖；③ 新增 `verify_post_lift_grasp_rgbd`（`state_machine.post_lift_verify`，默认开启，3 帧同步 RGB-D 至少 2 帧确认离桌 `≥ 20 mm`、偏心 `≤ 15 mm`、倾角/偏航差 `≤ 15°` 且桌面无残留蓝块），全流程与 `--pick-only` 均在抬升后切回 RGB-D 复核，未通过则保夹爪目标原地冻结中止。离线验证（`codex/task2-sim@0a271f7` 只读）：全量单测 **375/375**、两种 `--dry-run`、IBVS `4/4`、实录预抓 `--from-plunge` **100/100**（`0.85s/0.95s` 零碰块，最大滑移 `1.97/1.81 mm`）、近中区 `--near-grid` **48/48**（`0.85s/0.95s` 零碰块，最大滑移 `1.49 mm`、最大写步 `151` 远优于原 `651`），`preferred_fixed_gap_mm=5.5` 下 `+1/+2 mm` 固定指正向偏置零提前碰块。未连接真机，未修改 Task 1 或仿真树。
- **12 月 22 日 [组长决策 · 手眼验收](#handeye-task-criteria)**　后续按独立实录的定位精度和碰块风险评价外参。PCB 中心 X、固定指投影吻合率只作诊断，不单独否决候选。现行脚本仍执行原三门，未写回。保留实际夹指余量、遮挡检查和 2.5 mm 双机门卫。
- **12 月 22 日 [固定指网格与分档空爪实测](#jaw-opening)**　仅 F6 实测四档往返，已回全开 2146 tick。原凸包截取会丢轮廓。双指网格自由解在独立低位棋盘上的 XY 差中位 0.80 mm，但 PCB 与跨腕角实录超限。[支架孔组中心](#mount-center) −10.40 mm 仅在模型中确认，实物光轴偏心待测。未改外参或验收，暂停实抓。
- **12 月 22 日 [low338 独立复核](#low338-review)**　[当天 12＋3 姿](#low338-combined)完整，默认净空 43.6 mm 已复核。删除第 13 姿仍拒绝。旧两参数修正使棋盘 XY 差中位数从 3.64 降到 1.02 mm，但固定指实拍 0/15 达标。保留外参与 2.5 mm 双机门卫，暂停实抓，先分离机械重复性和安装位姿误差。
- **12 月 22 日 [19:12 碰块归因复核](#contact-338)**　旧腕部外参偏差很可能显著侵蚀固定指余量，立面偏心主要影响该帧切向。无法证明 FK 与 Gemini 在接触时各自无误或修外参即可消除碰撞。两参数仅作离线对照。
- **12 月 21 日晚 [手眼重标工具、3D 拟合与双机门卫](#wrist-calib-3dfit)**　现已离线落地：① `calibrate_wrist_handeye.py` 多姿态重标（`capture --dry-run` 15 姿 `F5 ∈ {-50,-90,-130}°` / `F4 ≤ 86°`、`solve` 6DoF LM+LOO、`verify` 三重硬门限、`apply` 原子写回 Task 2，暂未改 `wrist_camera.json` 数值）；② `WristBlueTracker` 8 顶点 3D 立方体轮廓精修（`fit_3d_cube=true`，流式中位 `1.27 ms`，消 H1 `3.3–10.3 mm`）；③ `FINAL_GRASP` 前双相机 XY 一致性硬门卫（`max_dual_camera_xy_diff_mm=2.5`）及日志字段，清理过时 `T_ext_wrist`。全量单测 365/365、IBVS 4/4 及两种 `--dry-run` 通过；[21:48 实采 15 姿](#handeye-214839)三项验收均失败，未写回。先查跨姿态运动学与安装重复性，暂停抓取。
- **12 月 21 日 19:12 实机暂停**　[现场与离线边界](#field-1221)。实机预抓下限 20° 已进入末段，固定指碰到蓝块，疑似顶棱。下探后横偏超限，回抬失败，未闭爪，现场已安全停机。按组长要求改为静止预抓 18°–28.5°，尚未上机。[越界不再自动回抬](#plunge-stop)，仅离线验证。[预抓实录起步](#plunge-replay)复现固定指提前接触。[肩轴下行细分](#plunge-lead)已降低仿真横偏。
- **当前离线单抓**　[实测俯角优先与固定指让位](#static-entry)。`codex/task2-sim@0a271f7` 只读。预抓起步 90/90、悬停 54/54、近中区 48/48 均通过控制与独立接触检查。338 号让位 3.06 mm、改用 15°。两机 XY 差 4.88 mm，外置位置假设仍有提前碰块风险，须在高位核对后再评估上机。
- **早期腕部夹指遮角**　[已知边长校正与近中区复现](#wrist-corner)仅离线。48 个合成摆位均抬起，独立严格接触 44 → 47，余 1 组固定指提前接触。交叉扰动的 4 个首拍净空失败由[闭爪后重新读位](#grip-pose)修复，[静止预抓允许略高接入](#static-height)后两组超时样例通过。真机带载响应待验。
- **单抓与联动**　[悬停起点回放](#static-replay)只读复用仿真树。[分轴预紧](#lift-response)后单抓与联动各通过 42 组相机和 70 组五轴响应对照。用昨晚 22:11 绿块位姿另查转运规划，24/42 可行，余下受放置倾角限制。同中心 60° 偏航的几何对照 42/42 可行。后续仍需受监护验静止单抓及持物。
- **静止缓降**　[悬停后按静止目标对中](#static-descent)。新增 `state_machine.static_after_hover=true`，仅平放且 `check_plunge_shift=false` 生效。[938 帧原图复算](Task2腕部时序与缓降对照.md#raw-descent)中 8 段完整缓降均生成抓取计划。[远伸起升](#static-lift)补齐最远端 6 组，7 个摆位 × 6 组时序均跑通单抓控制流程。模型预测接触对闭爪时长敏感，待实机复核负载、抬升与净空。
- **静止单抓**　[末段取流、选角与 8 次预抓对照](#static-plunge)。已将采集时刻与 FK 检测分开，历史单抓在 0°、5° 不可达时先试 15°，当前顺序见[静止入爪](#static-entry)。仿真树 `0a271f7` 只读，新增可选采集时间日志。仅离线通过，待受监护验证下探、持物负载及抬升。

- **23:11–23:14 下探起步缺帧**　[三次取消与限时等帧修复](#plunge-frame-start)。静止块模式规划后最多等 180 ms，不要求检出蓝块。测速复核通过且写入成功才提示恢复，门限不变。仅离线通过，待受监护复测首步与闭爪。新增可选日志事件，未改仿真平台。
- **22:42 肩肘反向下探**　[第 12 步偏高冻结与双向反馈](#plunge-release)。实机 `224245-1MMeSR` 以 2.5 mm 对中进入缓降，15° 下探时 F2 未卸完预紧，F3 也未跟随。已加入按方向卸载和轨迹细分，途中高度暂停改为 ±3.5 mm，闭爪前仍 <3 mm，启用移位检查时自遮挡从最后可见帧起最多 4 s。仅离线验证，待受监护复测两个方向及盲区时长。接口与仿真树未改。
- **单抓临时对照**　[悬停对中放宽 0.5 mm](#hover-xy-trial)仅显式指定 `pick --relax-hover-xy` 生效，默认 2.0 mm，临时 2.5 mm。预抓仍为 2.0 mm。22:42 已实机进入下探，未闭爪。
- **22:22 远伸悬停受限**　[腕俯仰顶限与肩轴预紧](#hover-pitch-limit)。实机 `222217-7gx5Qm` 首次流式写入超时一次，恢复后掉高回抬，始终未进缓降。F4 触顶前约束求解已接入，4 组离线静止对照均进入缓降，只有 2 组规划出下探与抬升路径。22:23 另一次低位启动被拦截。保持实机暂停，先核对起姿与净空，再受监护验跟踪。未改仿真平台、共用签名和保护门限。
- **21:39 末段下探第 43 步暂停超时修复（仅离线通过）**　受监护实机 `213912-VW8njt` 验证 `7272644` 的 FIFO 排空、外置彩色跟踪与下探守卫已全通（`IBVS_DESCENT 129/129` 零缺测、`pick_plunge_guard 94/94 ok=True`），但下探至第 `43/99` 步（`Z=47.3 mm`）因[肩轴零上抬余量与饱和代偿死锁](#plunge-sat-deadlock)冻结。已在 `servo_bus.py` 完成修复并经一轮 Codex 独立只读对抗审查补齐 5 项原始 tick 边界：① 仅对肩/肘轴（F2/F3）向上预紧在初始静差基础上预留 `+0.85°` 静摩擦突破余量（硬上限 `5.0°`），其余轴及全部下压方向严守 `3.5°`；② `_PlungeFeedback` 改为活动集肩轴饱和判定 + `0.25°` 退出迟滞，饱和时暂停判据改查任务空间 `(XY, Z, tilt)` 与 `J1/J5`，代偿轴按相对 `actual` 物理预紧限幅并加肘轴双饱和防风偏；③ 下探/微调每拍将分方向预紧包络传入量化器过滤每个解码 tick，并将分轴分方向交接边界带入 `_hold_settled_preload` 与抬升起点；④ 末段 `smooth_settling` 在肩轴持续饱和时改为任务空间微调与到位判定。待受监护实机复测 `pick`。
- **20:55 下探取消死循环修复（21:39 实机已验证通过）**　排查 `205521-rCYrLX` 与 `193347` 下探记录，完成[四重耦合修复](#plunge-bobbing-fix)。`213912-VW8njt` 实机已确认 FIFO 排空、规划快筛与 `pick_plunge_guard`（`94/94 ok=True`）生效，未再出现下探前外置消失与上下浮动死循环。
- **20:51 从臂 USB/IP 断线**　[串口已恢复](#wsl-serial)。重新挂载后只读握手、六轴 EEPROM 与位置读回通过，已释放串口。新增启动时按序列号恢复一次，断线分支仅离线验证。未发运动指令。
- **显示修复**　[WSLg 窗口预检](#wslg-show)通过，未连接机械臂或相机。
- **已接入，实机暂停**　[M2.1 启动测桌高、运动双 RGB](#pick-rgb)。9 个启动窗口、217 帧静止块重放通过。四摆位合成 8 / 12 mm 移位各 1,344 组均拒绝，含 17 次缺测。单彩色开流与持物恢复同步 RGB-D 仅用假设备回归，M2.2 仍依赖深度。
- **适用范围**　沿用 [逐轮定高](#pick-table)，蓝块直接平放，可平移和转向。运动期没有独立测高，无法可靠识别离桌。外置移位计入像素余量，实机误停率待测。[日志、接口和复现](Task2腕部时序与缓降对照.md#rgb-guard)。
- **运动修复仅离线通过**　[19:33 横偏与低位起身](#pick-feedback)已接入反馈限幅、纠偏和有条件单肩抬升。固定肩轴、其余轴延迟两拍的 25° 回归最大横偏 0.689 mm。旧实录 5.055 mm 仍被拦截。全量单测 290/290，IBVS 4/4、PBVS 9/9、两种预检通过。最后实机为 19:41 受监护归位，未验证新代码闭爪。
- **远伸静止抓取**　[18:49–18:58 实录与悬停修复](#static-pick)确认两次 Gemini 缺测回抬，另复现肩部预紧饱和后掉高。[同帧轮廓与单抓可见路径](#pick-contour)保留门限，仿真树 `4be57a3` 记录另一摆位旧路径仍有移位漏检，未合并。
- **独立复测与回放（基于 `5ceedf8`）**　新增 [`check --plane-only` 与启动窗口重放](Task2实机调试与协作学习手册.md#table-only)。`task2-so101-save` 采满后保存 `startup_plane.npz`，包括未通过的窗口。新增 `Gemini305Stream.start(save_plane=...)` 为可选关键字，旧调用无需修改。离线复核两批记录与拦截前留样通过，未连接设备。下一步先空桌、再摆块独立开流，分别检查平面与绿块。
- **裸桌自检（基于 `5f2931f`）**　[录像、日志和同步深度对照](#table-replay)发现低可靠度桌面点会拉偏法向。启用时域波动与 RGB 局部纹理加权，保留 1°、3 mm、40% 及分档封板。两次实录的 24 个非重叠窗口离线通过 9 → 24。原录像无深度，仅能核对旧结果 13/30。新增可选 `point_quality` 与报告字段，旧单点云调用兼容，未改仿真或运动控制。相机未连接，待独立开流与棋盘格复核。
- **串口并发风险（基于 `d86fe99`）**　03:33:09 另一轮 `033252-MN0953` 悬停移动时位置回包超时并记录冻结，同一时段本会话只读测试出现握手空读。疑似争用，未证实原因。[串口排查](Task2腕部时序与缓降对照.md#serial-exclusion)已加同一用户、同一 WSL/Linux 主机上新版 `SO101ServoBus` 连接互斥，离线跨进程验证通过。旧分支及其他串口程序需单独协调。当时未做实机复测。20:51 独立断线另见上文。
- **30 Hz 周期（基于 `c58226d`）**　[实机静臂各 180 周期](Task2腕部时序与缓降对照.md#pick-performance)，默认 CUDA Graph 预热校验与局部膨胀，门控中位 36.13 → 15.76 ms，整轮 19.46 → 28.93 Hz，超 50 ms 的间隔 91 → 4。分开启动对照，未达稳定 30 Hz。另完成同寄存器六轴同步巡检和只保存叠加图时后台绘制，最终组合待实机复测。未动仿真平台。`SO101ServoBus` 新增可选 `sync_health=False`，主入口从 M2.1 启动时开启；原调用默认不变。旧日志可缺省 `stage_ms` 和 `wrist_yolo`。
- **同步诊断（基于 `d23297f`）**　[静臂只读对照](Task2腕部时序与缓降对照.md#pick-recording)通过配对检查。03:20:23 同一开流 360 个周期，双路存图段各 180 份，零队满、零保存失败。关闭 → 开启存图的周期中位数 46.74 → 52.88 ms，均超过 30 Hz 预算。默认不落原图，只在短时排障开启。无运动写入，尚未验收新版闭环。
- **历史阻塞与接口**　修复前 7 次只读采样启动中 4 次裸桌法向差超过 1°，最初独立 `check` 亦未定位绿块。先复核机位、桌面和物块摆放，再复测最终只读周期和运动时效。`get_latest_cube()` 保持签名，新增 `get_latest_detection()` 同锁返回蓝块估计及实际检测帧。新增 `pick_recording`、`cycle_s`、可选双路文件及只读 `observe_end`，单位和兼容性见时序记录。未改仿真平台或保护门限。
- **已验证**　`452a3df` 已默认启用 56 ms 补偿、三帧联合测速、暂停复核和双层冻结防护。[原版复核](Task2腕部时序与缓降对照.md#p0-review)中，历史 5 个超速点均先暂停。固定棋盘格全程离线复算 21 次暂停，20 次恢复、1 次误判持续移动。**尚未完成新版实机闭环验收。**
- **早期测速修复**　基于 `7711a4d` 的[三项复现](Task2腕部时序与缓降对照.md#p0-review)，启用复核时，趋势有效且达标才累计下探稳定期。连续同向确认只比较相邻两个超速步。换态前保留当次测速结论。[边界回归](Task2腕部时序与缓降对照.md#p0-fixes)及全量单测 230/230、IBVS 4/4、抓取到叠放全链路和两种离线预检通过。30 组时序对照结果不变，棋盘格仍有 1 次联合判据误报。
- **测速复核**　[按接收间隔分组](Task2腕部时序与缓降对照.md#speed-counts)后，固定棋盘格在 56 ms 补偿下仍有 20/676 次伪超速，19 次间隔短于 30 ms。旧版蓝块日志中 5/124 次有效测速超限，打断 5 次缓降。两组均不能估计新版抓取失败率。
- **仿真树同步提示**　2026-12-23 晚已从 `task2.json` 移除 `geometry.local_pan_correction`（`kinematics.py` / `loader.py` 仍保留可选兼容）并更新多源运动学参数；新增 `wrist_tracker.fixed_jaw_check`（加载器要求开启时 `exclude_polygons[0]` 具备非退化图内面积 `≥ 400 px²`）、`state_machine.max_dual_camera_xy_diff_mm=5.0`、`SO101Kinematics.check_carried_cube_clearance` 精确中点偶数细分、`SO101ServoBus.hold_settled_or_current_pose`、`restore_gripper_torque_limit` 回读校验，以及 `motion.jsonl` 事件 `pick_fixed_jaw_check` / `stack_initial_hold` / `stack_torque_restore_error`。未修改 `codex/task2-sim`。
- **共用接口变更（供 `codex/task2-sim` 同步）**　① `task2.json` 新增可选 `geometry.joint_axis_tilt_deg`（`(5, 2)` 单位 deg，默认全零；`SO101Kinematics.__init__` 静态右乘至 `self.chain[:5]` 副本的 `origin[:3, :3]`，仿真树若直接加载新版 `task2.json` 需同步合入 `kinematics.py` / `loader.py` 的该字段读取逻辑，否则旧仿真树 `SO101Kinematics` 会忽略该字段导致约 `1–2 mm` 跨区差异），以及此前新增的 `state_machine.descent_speed_review`、`plunge_mode`（默认 `pre_tilt_guarded`）、`pre_tilt_clearance_mm`、`pre_tilt_tilt_policy`、`pre_tilt_z_dir`、`plunge_open_loop_z_dir`、`pre_tilt_wrist_recheck`（默认 `false`）、`preferred_fixed_gap_mm`（默认 `5.5`）、`post_lift_verify` 与 `gripper_ticks.holding_max_tick_delta` / `holding_settle_s`（旧 JSON 缺省均自动回退默认值）；② `StateAction` 新增可选 `pre_tilt_* / grasp_tilt_deg / grasp_yaw_deg / plunge_final_z_mm / cube_xy_mm` 字段，`move_smooth_to` 新增可选 `upward_preload_headroom / blend_preload / check_settle_z_tol_mm` 关键字参数；③ `SO101ServoBus` 新增 `configure_servo_mode(..., check_cartesian_safety=True)`、`open_gripper_smoothly`、`move_joints_unrestricted`，`observation_start.py` 新增 `initialize_observation_start` / `unrestricted_observation_segments`，主入口新增 `--init-only`、`--save-frames`（`--sync-frames` 别名）与外壳 `init` 子命令；④ `cube_model_rgbd.py` 新增 `PostLiftVerifyReport`、`verify_post_lift_grasp_rgbd` 及持物窄带 `2 px` 内腐蚀回退；⑤ `motion.jsonl` 新增 `init_gripper_start / init_gripper_done / pick_pre_tilt_done / pick_pre_tilt_recheck / pick_post_lift_verify` 事件及 `grip_sample` 停稳字段（`tick_delta / settled / post_goal_s`），既有签名与 25 mm/s、7.5 mm、5 mm 硬门限向后兼容。
- **下一步**　[受监护同中心多角度复测](Task2实机调试与协作学习手册.md#local-pan-check)。先空桌 `check`，再 `pick --track-only`，对比近中区和右区 0°、30°、45°、90°。跟踪稳定后再单抓，复核预抓差、指尖净空和抬升倾角。

---

## 章节导航（按需局部读取）

> 新会话先读上方 `共享进度`（第一条 `---` 之前）与本导航表，正文及历史排查记录按关键词或章节按需局部读取，无需整文件通读。

| 章节 / 锚点 | 内容概要 |
| --- | --- |
| [持物回抬 2 mm 或持续纠偏](#m22-retreat-alignment) | 现行条件、逐步下发与实测反馈、20:28 离线复算和通道外回归 |
| [回抬时允许向绿块纠偏的评估](#m22-retreat-alignment-review) | 早期 1.5 mm 或对中改善的候选规则、越过最近点及关节先后响应 |
| [20:28 缓降偏航超限与分段回抬停机](#m22-retreat-202854) | 暂停后反馈、流式首步量化拒绝、分段首段写入后的通道复核 |
| [Gemini 10 Gbps 标称口出流实测](#gemini-usb-stream) | Windows 与 WSL 速率复核、两档 RGB-D 发布频率、复测口径 |
| [缓降暂停与续降](#m22-descent-pause) | 高度保持、参考制动、恢复门限及两项 P0 回归 |
| [回抬反馈同步](#m22-retreat-feedback) | 计时、稳定窗口、腕部先行检查及写前复核 |
| [02:13 缓降偏航超限与回抬起点漂移](#m22-retreat-021359) | 第 46–52 拍、首步量化拒绝、F4 单变量离线对照和修复建议 |
| [M2.2 悬停后执行保护回退](#m22-post-hover-rollback) | 回退边界、转运硬底线保留、柔顺放置恢复口径及验证 |
| [01:35 悬停制动与小步停滞](#m22-hover-roll-brake-013552) | 324 拍悬停误差、F5 制动方向、固定编码器反馈对照及退出记录边界 |
| [01:30 缓降横偏与回抬通道拒绝](#m22-retreat-013020) | 12° 放置法向首轮实录、6 mm 横偏触发、1 mm 回抬通道与关节反馈复算 |
| [M2.2 放置法向超限评估与 12° 门限](#m22-placement-tilt-011030) | 01:09 / 01:10 中止、三处检查及新上限、离线阈值和摆位对照 |
| [双视角零 FK 自检、去高斯重标与 22:13:48 M2.2 转运修复](#dual-cam-zero-fk-221348) | 12 月 23 日晚三份实录拆因、方案 A 零 FK 固定指自检 + 5 mm 门卫、方案 B 去 `local_pan_correction` 联合重标（14 组官方 vs 25 组求解口径）、22:13:48 M2.2 转运预紧与硬底线修复、两轮 Codex QA 闭环与待测清单 |
| [单凹口遮挡定位](#partial-edges) | 独立观察结果、运动边界、五组实录与合成已知位置对照 |
| [19:30 悬停中止复盘](#hover-hand-193056) | Gemini 原图、蓝块轮廓拒绝、累计计时故障与连续缺测复测 |
| [一、任务定位与学习目标](#一任务定位与学习目标) | Task 2 双流派学习目标与离线验证分工说明 |
| [二、硬件基线与轻量新增道具](#二硬件基线与轻量新增道具) | 现有硬件、`40×40×40 mm` 绿块与桌面蓝块的现行摆放要求 |
| [三、本机物理与运动学实算结论](#三本机物理与运动学实算结论为何采用上-ibvs--下-pbvs) | 为什么采用“上 IBVS + 下 Model-Based PBVS（无神经网络）” |
| [四、两阶段里程碑与模块设计](#四两阶段里程碑与模块设计) | M2.1 追抓与 M2.2 叠放流水线、7 态状态机、3 态深度人手守卫与实机入口 |
| [五、独立代码基线与 Task 1 迁移规范](#五独立代码基线与-task-1-迁移规范) | `task2_visual_servoing/` 隔离边界与只读复用资产 |
| [Task 2 运行日志路径](#task2-run-log-path) | E 盘写入、原路径回放与离线验证 |
| [六、前置依赖与已封板标定基线](#六前置依赖与已封板标定基线) | 2026-12-11 封板指标、2026-12-19 实机事故排查（掉高/误锁/自检/自臂遮挡） |
| [M2.1 默认按夹取成功抬升](#m21-assume-grasp) | 闭爪驻留、抬升判据、M2.2 交接及恢复核验配置 |
| [转运前静止校准](#stack-static-calibration) | 五轴与夹爪保持、同帧采样、蓝块一致性、实录缺帧与容差对照 |
| [完整路径择优](#stack-complete-path) | 偏航分支回溯、关节余量、撤离预检及两组反例的执行边界 |
| [柔顺放置后直接抬升](#soft-direct-lift) | 全开后的检查边界、水平让位、直接抬升与响应回放 |
| [联动中断排查](#m22-stop-review) | 01:59 残尾、MuJoCo 浅抓、转运拒绝、悬停超时及柔顺释放对照 |
| [M2.2 +8 mm 漏斗 PBVS 与两步 SOFT_PLACE](#m22-pbvs-soft-place) | 遮罩补全、8 帧静态 6-DoF 校准与写死绿块、+8 mm 漏斗精修、两步柔顺放块与 Codex QA 修复 |
| [M2.2 固定绿块](#m22-fixed-green) | 01:48 悬停 24 次重锁、295 帧深度对照、静止假设与回归 |
| [M2.2 连续搬运与停稳](#m22-transit-0134) | 01:34 末段误停、转运和回抬前馈、量化重放及偏航遗留 |
| [裸桌自检与薄框边缘](#table-edges) | 12 月 23 日最新三次超限重放、16–28 px 降权、近门限斜面及历史现场对照 |
| [`#table-replay`](#table-replay) | 2026-12-20 裸桌自检实录复查、质量加权精修与跨日期重放 |
| [`#contact-338`](#contact-338) | 19:12 碰块的外参、投影与轨迹余量复核 |
| [抬升后持物与倾角复核](#post-lift-check) | 22:06 和 22:08 排查、倾角拟合与合成对照 |
| [初始悬停偏航预对准](#hover-prealign) | 正式默认、四次单抓、F5 选边回退与误差对照 |
| [浅抓参数试验](#shallow-grasp-trial) | 10 mm 抓深、闭爪目标与离线预检 |
| [闭爪前自适应微调](#plunge-trim) | 22:01 闭爪前停稳、提前停调、48 摆位与响应扰动对照 |
| [单抓周期对照](#pick-cycle-cost) | 末段微调耗时、选角与接触的权衡、抬升异常复现 |
| [`#pre-tilt-plunge-v2`](#pre-tilt-plunge-v2) | 2026-12-22 两段式高空预调角直插（变体 2）、F6 停稳防空抓与抬升视觉复核合入与离线验证 |
| [`#low338`](#low338) | 低位专项 15 姿、[交接](Task2低位手眼补采交接.md)与[小棋盘](low338-10mm-A4.pdf) |
| [`#low338-field`](#low338-field) | 2026-12-22 板位预检、起姿拦截、现场调整后上力矩与复采条件 |
| [`#low338-capture`](#low338-capture) | 2026-12-22 第 13 姿转腕量化拒绝、12 姿原图复核及停止后状态 |
| [`#low338-resume`](#low338-resume) | 2026-12-22 净空拒绝复现、跨段校核、35 mm 预检及现场抬高后上力矩 |
| [`#low338-combined`](#low338-combined) | 2026-12-22 高位转腕补齐三姿、合并数据、分组留一与三门验收 |
| [斜放双机偏差](#local-pan) | 20:56–21:03 实录、局部回转模型、双机回放、历史回归与复测边界 |
| [`#kinematics-multisource-tilt`](#kinematics-multisource-tilt) | 2026-12-22 跨工作区 3–5.7 mm 双机差根因排查、肘腕非正交关节轴倾角建模（`joint_axis_tilt_deg`）与多源联合精修落地 |
| [`#yolo-letterbox-fix`](#yolo-letterbox-fix) | 2026-12-22 腕部 YOLO-Seg LetterBox 掩膜裁边根因修复、Codex 6.3-astra 对抗审查与 18:21 近中区双机差拆因 |
| [`#handeye-multisource-apply`](#handeye-multisource-apply) | 2026-12-22 多源联合手眼求解（`solve-multisource`）、任务导向验收（`task_oriented_v2`）、原子写回、P2 对抗回放与 Codex 6.3-astra 审查修复 |
| [`#handeye-task-criteria`](#handeye-task-criteria) | 组长关于两项 CAD 指标的决策、同组实录对照、现行程序与待验证事项 |
| [`#low338-review`](#low338-review) | 2026-12-22 低位数据独立复核、第 13 姿影响、两参数假设与跨日对照 |
| [`#jaw-opening`](#jaw-opening) | 2026-12-22 原始指爪网格、四档空爪往返、Gemini 静止对照与独立验证 |
| [`#mount-center`](#mount-center) | 支架四孔中心、PCB 与光轴关系及轴向距离敏感性 |
| [`#jaw-photo`](#jaw-photo) | Gate 2 实拍几何验收、旧两轮回归 |
| [`#handeye-215350`](#handeye-215350) | 两轮实采配对、留一法对照与固定指投影复核（重点待修阻塞） |
| [`#handeye-214839`](#handeye-214839) | 12 月 21 日 15 姿实采、验收拒绝及离线对照 |
| [`#wrist-calib-3dfit`](#wrist-calib-3dfit) | 12 月 21 日双相机 5 mm 定位差初查、P0 多姿手眼标定脚本、P1 腕部 3D 轮廓拟合与 P2 双机 2.5 mm 门卫 |
| [`#field-1221`](#field-1221) | 12 月 21 日离线边界、现场悬停、预抓俯角、固定指碰块与停机 |
| [`#static-entry`](#static-entry) | 固定指避让、保持预抓俯角与离桌跟随，9 组近端复测 |
| [`#plunge-lead`](#plunge-lead) | 19:12 肘轴中途换向、肩轴预紧释放与下压限幅 |
| [`#plunge-stop`](#plunge-stop) | 下探实测越界与缺帧分流，已确认的冻结不重复写入 |
| [`#static-height`](#static-height) | 12 月 21 日静止目标预抓高度、超时复现、动态模式边界 |
| [`#grip-pose`](#grip-pose) | 12 月 21 日闭爪前后五轴读回和起升首拍净空 |
| [`#wrist-corner`](#wrist-corner) | 12 月 21 日夹指遮角、近中区 48 组与相机和五轴响应交叉扰动 |
| [`#lift-response`](#lift-response) | 12 月 21 日首段分轴预紧、远伸角度余量与五轴响应对照 |
| [`#linked-lift`](#linked-lift) | 12 月 21 日联动肩轴起升、自由块对照与转运条件 |
| [`#plunge-replay`](#plunge-replay) | 实测预抓对中残差、前一拍肩轴预紧与独立接触复现 |
| [`#static-replay`](#static-replay) | 单抓、联动、自由块接触和转运规划的复现与判读 |
| [`#static-lift`](#static-lift) | 12 月 21 日远伸抬升、肩肘预紧与闭爪接触对照 |
| [`#static-descent`](#static-descent) | 12 月 21 日悬停测速、缓降移位开关、[原图复核](Task2腕部时序与缓降对照.md#raw-descent) |
| [`#static-plunge`](#static-plunge) | 12 月 21 日静止块下探、采集与检测分离、路径和接触对照 |
| [`#plunge-frame-start`](#plunge-frame-start) | 23:11、23:13 腕部测速回放、恢复提示、起步等帧与离线验证 |
| [`#plunge-shift`](#plunge-shift) | 末段静止假设、关闭范围、恢复配置、对照与盲区风险 |
| [`#plunge-release`](#plunge-release) | 22:42 下探偏高、肩肘反向预紧、途中与终点门限、自遮挡时限和复测 |
| [`#hover-xy-trial`](#hover-xy-trial) | 单次悬停对中放宽范围、实录对照及复测条件 |
| [`#hover-pitch-limit`](#hover-pitch-limit) | 22:22 首拍过期、F4 触顶掉高与回抬后不收敛，22:23 启动拒绝 |
| [`#plunge-sat-deadlock`](#plunge-sat-deadlock) | 21:39 远伸下探第 43 步暂停超时：肩轴零上抬余量、饱和代偿死锁与原始 tick 包络加固 |
| [`#plunge-bobbing-fix`](#plunge-bobbing-fix) | 20:55 实机下探取消与上下浮动死循环四重根因及离线回归 |
| [`#wsl-serial`](#wsl-serial) | 从臂启动断线、Windows `Shared` 或 `Attached` 时 WSL 未枚举的排查与复测 |
| [`#wslg-show`](#wslg-show) | WSLg 窗口与无设备预检 |
| [`#pick-feedback`](#pick-feedback) | 末段跟随与双向高度保护、低位起身条件及离线回归 |
| [`#pick-rgb`](#pick-rgb) | 2026-12-20 M2.1 双 RGB 接入、量化余量、切流与历史横偏 |
| [`#pick-table`](#pick-table) | 每轮实测桌面、平放蓝块、容差选取与 19:33 单抓 |
| [`#observation-1`](#observation-1) | 空爪启动顺序、第一观察位自检与 19:21 实机缓降 |
| [`#pick-contour`](#pick-contour) | 同帧轮廓与移位回归、张爪 FK 可见性和只读复测 |
| [`#static-pick`](#static-pick) | 2026-12-20 远伸静止蓝块、Gemini 缺测与悬停掉高排查 |
| [`#m21-wrist-speed`](#m21-wrist-speed) | 2026-12-20 腕部测速尖峰、位置/测速/前馈拆分、Gemini 补检与 P0 状态表 |
| [Task 2 感知与伺服实现避坑要点](#task-2-感知与伺服实现避坑要点) | 7 条感知与伺服工程红线（完整 Gemini 305 标定铁律另见 [Gemini305标定基线与工程铁律.md](Gemini305标定基线与工程铁律.md)） |

- **日期**：2026-12-08（2026-12-09 首轮封板；2026-12-11 重固底座联合重标封板；2026-12-15 完成 M2.2 需求定版与 Task 2 全栈代码落地；2026-12-18–19 完成 P1-1 Option A 柔度运动学、P1-2 TCP/张爪净空联合标定、运动防抖柔刹加固与快捷入口配置）
- **状态**：M2.1 + M2.2 全栈代码、离线闭环仿真（12 月 19 日 `185/185` 单测、`--dry-run` / `--dry-run --pick-only` 预检、IBVS `4/4` 场景、PBVS `9/9` 场景及 `rec-20261219-014300` 两档实录回放全过）与多轮对抗审查已在独立分支 `task2` 的 `task2_visual_servoing/` 目录下完成；2026-12-19 排查首批实机日志（`run-20261219-020322-HW0aCf`、`run-20261219-020339-kTG50y`）完成 Task 1 → Task 2 全量控制防抖同步后，又针对 `run-20261219-180337-tLvVON` 实机掉高与腕部误锁活动指/底座事故完成两项闭环修复：① 流式 `z_dir="hold"` 力矩比例重力保持前馈 + IBVS 累积命令参考（`_cmd_ref_q` / `2.2°` 防风偏）+ `IBVS_TRACK` 悬停高度下限保护；② 腕部实拍 25 视角验证 Task 1 `YOLO-Seg`（`best.pt`）后落地四层防误锁跟踪器（`YoloBlueGate` `imgsz=640, conf=0.45` 门控 + 紧包围盒原生 HSV 精修与右下张开活动指屏蔽 + 3D 反投影工作区硬过滤与建锁门限 + 2 帧局部圆窗漏检续跟）；随后排查 `run-20261219-192319-6tfN4D` / `run-20261219-192356-j1MbzW` 开机裸桌自检假阴性误报，加固 `Gemini305Stream` 启动平面自检（`15` 帧时域中值深度 + 400 次 MSAC 与 Tukey 双权重 IRLS + 桌面 ROI 质心高度差解耦光心杠杆臂），实机只读连测 `5/5` 通过（带双块双框 `norm=0.57°–0.81°`、`off=-0.80~-0.61 mm`），21:26 再现法向超限，随后按各档 `z_span_mm` 限定拟合点并保留全 ROI 评分，独立重启只读体检再测 `5/5` 通过；晚间完成全链路离线仿真与代码审计加固（M2.2 流式重力保持与连续下降参考、M2.1 抬升滑脱恢复与写前健康巡检避让、持物固定指 FK 包络补全与竖直缓降高遮挡可见性、释放后开爪恢复与异常链保留）；22:36 排查 `run-20261219-223610-5oCxgy` 实机 `Initial hover` 反复取消并报 `cv2.drawMarker` 溢出崩溃，为 M2.1 外置 Gemini 305 补齐张爪 FK 自臂遮挡剔除、3D 顶高/足迹/歧义遮挡守卫、位姿断档防缓存复活、写前实时缓存复核与叠加图越界保护（详见第六节）。12 月 20 日修复远伸静止蓝块缓降时的横漂与中断后持续掉高，离线结果见第六节。仍待受监护实机复测 `check → pick --track-only → pick → stack`。
- **阶段定位**：**Task 2**（仅使用 SO-ARM101 Pro 从臂 + 腕部 USB 相机 + 外置 Orbbec Gemini 305 深度相机，暂不启用主臂；原模仿学习方案已调整为 **Task 3** 暂缓实施，见 [第二阶段模仿学习规划.md](第二阶段模仿学习规划.md)）。

---

## 一、任务定位与学习目标

**2026-12-20 离线验证分工**　详见[Task 2 离线仿真方案与验证记录](Task2离线仿真方案与验证记录.md)。开发调试时共用生产感知、控制与保护逻辑。轻量仿真用于算法和时序对照，MuJoCo 按需复核几何与物理交互。实机直接使用真实相机与编码器。已做模型和性能核查，仿真改造待实施。

Task 2 旨在将系统从 Task 1 的 **“静态开环规划 + 悬停精修（Look-then-Move）”** 升级为 **“实时闭环视觉伺服（Closed-Loop Visual Servoing）”**，重点吃透两大核心知识块并完成实机代码落地：

1. **视觉伺服原理与工程实现**：在同一闭环任务中分别实践并对比两大经典范式——**Eye-in-Hand IBVS（基于图像的视觉伺服）** 与 **Eye-to-Hand Look-at-Both PBVS（基于位置的末端闭环视觉伺服）**。
2. **深度相机（Orbbec Gemini 305）核心工程栈**：掌握双流时间戳同步、D2C 对齐、无损 16-bit 深度换算、被动双目空洞/飞点滤波、内参反投影 3D 点云、外参 $T_{\text{base},\text{ext}}$ 坐标变换、RANSAC 桌面平面拟合、基于高度 Z 的 3D 实例分割，以及基于深度突变的人手侵入检测。

---

## 二、硬件基线与轻量新增道具

- **主体硬件不变**：
  - SO-ARM101 Pro 从臂；
  - 已精标腕部 USB RGB 相机（1280×720，见 [wrist-camera.json](../config/wrist-camera.json)）；
  - 外置 Orbbec Gemini 305 深度相机（推荐机位：**前上方斜俯视 40°–50°**，镜头距工作区中心斜距 `42–48 cm`，处于 `7–50 cm` 推荐区间内）。
- **轻量新增道具**（沿用 Task 1 蓝块和场地）：
  1. **`40×40×40 mm` 铅笔涂痕绿色方块（2026-12-15 定版）**：**完全静止、直接平放在橙色框内桌面上**（顶面高度约 `table_z(-2.4) + 40.0 = 37.6 mm`，无其他干扰色块）。相比原规划的橙色方块，绿色方块与橙框天然色相分离，并与蓝块保持清晰色相隔离（`green H∈[50,91], S≥110` vs `blue H∈[94,125], S≥165`）；表面铅笔涂痕保证被动双目在 `848×530` 下零深度塌陷；40 mm 高度既降低倾倒风险，也在近中工作区保留低倾角（`0°–5°`）下第 5 轴 `F5 (wrist_roll)` 的四边旋转对齐能力。
  2. **桌面蓝块**　自 2026-12-20 晚起取消垫块。蓝块可在桌面上平移与转向，姿态保持平放。

---

## 三、本机物理与运动学实算结论（为何采用“上 IBVS + 下 PBVS”）

基于本机 [local.json](../config/local.json) 与 [wrist-camera.json](../config/wrist-camera.json) 的运动学与相机投影核验，上下半场采用不同伺服范式是物理约束与工程优势共同决定的：

1. **腕部遮挡实算（决定下半场必须由外置相机主导）**：
   - 当夹爪持 40 mm 蓝块悬停在目标正上方 40 mm、以 `tilt = 25°` 接近时，被夹蓝块中心投影在腕部画面 `uv ≈ (717, 480)`（距镜头约 `117 mm`，占约 `250×250 px`），直接覆盖位于其正下方的目标顶面（投影 `uv ≈ (700, 444)`，距镜头约 `177 mm`，约 `165×165 px`）。
   - 因此，**下半场叠放阶段腕部相机被持有物严重遮挡，必须由前上方斜俯视的外置 Gemini 305 主导伺服**；而**上半场抓取阶段爪为空载、零遮挡**，天然适合腕部相机做近景高频 IBVS。
2. **5-DoF 可达性与 `F5` 平面旋转约束**：
   - SO-ARM101 为 5 自由度机械臂，仅在接近垂直俯视（`tilt ≈ 0°–8°`）时 `F5 (wrist_roll)` 才接近纯水平面旋转。
   - 基于 `topdown_pose` 实算：80 mm 目标高度下 `tilt = 0°` 全工作区 0% 可达，且悬停层工作区大幅收缩；将目标高度定为 **`40 mm`** 并在近中工作区（如 `X ∈ [180, 260] mm`）保持低倾角作业，既保证高处悬停全区可达与防倾倒稳度，也保留了 `F5` 朝向对齐的能力。
3. **IBVS 与 PBVS 的互补工程分工**：
   - **上半场 Eye-in-Hand IBVS**：直接在 2D 图像空间消除像素与朝向误差，天然免疫手眼外参小残差与舵机重力静差，计算轻量（20–30 Hz），且目标始终被拉向视野中心不易脱靶；仅需外置深度提供稳健的近似距离尺度 $Z$。
   - **下半场 Eye-to-Hand Look-at-Both PBVS（无神经网络，标定模型联合几何拟合）**：外置 45° 斜俯视下 2D 像素重合不等价于 3D 对齐，在 3D 空间内才能干净解耦「水平跟随 / 悬停高度锁定 / 缓降 / 俯角竖直 / 手部侵入退避」等约束。因为本项目目标几何尺寸（`40×40×40 mm` 刚性立方体）与相机标定（`0.284 px` RGB + `0.73–0.94 mm` 视差校正深度）均已高度确定，经评估**不采用 RGB-D 神经网络（如 FoundationPose / YOLO-Seg）**，而采用 **Model-Based RGB 轮廓 SDF + 深度表面残差联合 3D 拟合 + FK 蓝色夹爪遮挡剔除**：既避免了神经网络域偏移、训练成本与高延迟，又能稳定在 CPU 上以 ~17–26 ms/帧同时观测爪内蓝块底面与桌面绿块顶面，最小化 3D 相对差值 $\Delta \mathbf{p} = \mathbf{p}_{\text{green\_top}} - \mathbf{p}_{\text{blue\_bottom}}$ 与四边 90° 对称偏航差 $\Delta \theta$，直接抵消外参平移残差和闭爪柔度偏移。
4. **5-DoF 抓取与叠放俯角衔接策略（2026-12-15 定版）**：
   - 若 M2.1 以 `25°` 俯角闭爪夹起蓝块，5-DoF 机械臂在下半场旋转 `F5` 做任意 `±45°` 四边对齐时，蓝块在桌面法向上的几何倾斜最高可达 `17.4°`，导致落块歪斜或棱角先撞。
   - 因此定版策略为：**M2.1 `IBVS_TRACK` 与 `IBVS_DESCENT` 保持原有 `25°` 俯角完全不变**；仅在 `FINAL_GRASP` 下压阶段按可达性选角（优先 `0°–5°`，回退条件见[末段回归](#pick-feedback)），M2.2 悬停跟踪采用 `15°–20°`，下降触地阶段再平滑竖直到 `0°–5°`（最小化实测持物法向倾角，远工作区自动回退到 `5°`）。

---

## 四、两阶段里程碑与模块设计

### 1. M2.1（上半场：桌面动态蓝块追抓）

- **场景与交互**　蓝块平放在桌面上。腕部跟踪位置与偏航，待目标静止后下探。实机通电时人员保持在工作区外。
- **核心流水线**：
  - **外置 Gemini 305**　第一观察位启动测量桌面，按方块边长计算本轮顶面 Z。之后保留 D2C 对齐、内参反投影、同帧轮廓与深度守卫。
  - **腕部 USB 相机（Eye-in-Hand IBVS）**：提取蓝块 2D 掩膜质心与主朝向误差 $\mathbf{e} = [u - u^*, v - v^*, \Delta\theta]^T$，结合实时深度 $Z$ 构造 2D 交互矩阵 $L_s(u, v, Z)$，计算期望相机速度 $\mathbf{v}_c = -\lambda L_s^+ \mathbf{e}$，经 5 任务加权阻尼最小二乘（DLS）雅可比 $\Delta\mathbf{q} = J^T(JJ^T + \mu^2 I)^{-1}\mathbf{v}_e$ 结合速度限幅、死区与低通滤波输出平滑关节增量，静止确认后下探闭爪抓取。
  - **俯角策略与单跑入口**：跟踪与缓降阶段保持 `25°` 俯角；`FINAL_GRASP` 从实测俯角平滑过渡，联动叠放优先 `0°–5°`，远端可能回退到更大俯角。实机单跑 M2.1 统一使用已加固的 `task2_visual_servoing/scripts/run_task2_pick_stack.py --pick-only`；独立历史入口 `task2_visual_servoing/scripts/run_m21_ibvs_pick.py`（`grasp_tilt_deg: null` 保持 `25°`）冻结保留仅作旧基线归档。

### 2. M2.2（下半场：40×40 绿块四边旋转对齐叠放与自动回 Home）

- **场景、精度与交互（2026-12-15 定版）**：抓起蓝块后，移动至橙框内**静止平放于桌面**的 `40×40×40 mm` 铅笔涂痕绿块上方，通过 30 Hz Look-at-Both PBVS 动态校准并四边旋转对齐叠放，放稳垂直撤离后**自动回到 `home_deg`**，最后用 Gemini 305 做同帧配对叠放验收。验收硬指标：**中心偏差 `≤ 2–3 mm`**、**四边 90° 对称偏航偏差 `≤ 2°`**。虽然目标绿块默认静止，仍完整保留人手侵入与意外碰移目标时的保护回抬能力。
- **核心流水线与代码模块（位于 `task2_visual_servoing/`）**：
  - **Model-Based RGB-D 联合几何感知（`perception/cube_model_rgbd.py`）**：
    - `fit_cube_pose_rgbd`：先用视差校正深度反投影做 ROI 裁剪与顶面/侧面初始化，再用标定 3D 立方体投影凸包双向 SDF 边缘距离 + 深度表面残差联合优化求解 `(x, y, yaw)`（触地阶段开启 6-DoF `estimate_tilt=True` 实测持物法向倾角，采用法向叉积跨象限不变种子与单调有界 Geman-McClure 先验）；
    - `project_fk_exclusion_mask` + `detect_held_blue_cube_rgbd`：按当前关节角 FK 投影剔除同色蓝色夹爪掌部与连杆，精准分离爪内蓝块；
    - `detect_hand_intrusion_rgbd`：全分辨率无效深度连通域 + 工作区上方深度突变，输出 **3 态 `HandStatus`（`clear / intrusion / unknown`）**；
    - `verify_stacked_cubes_rgbd`：撤臂回 `home_deg` 后采集独立时间戳帧，同时核验两块同帧相对 XY/偏航/层高，以及遮挡绿块独立拟合高度与锁定绿块的绝对一致性（杜绝同向共同偏移或自比漏判）。
  - **5 任务加权 DLS Look-at-Both PBVS 控制器（`control/pbvs_controller.py`）**：在 3D 空间同步解耦蓝块底心 XY、相对高度 Z、有符号俯角 `signed_tilt` 与 90° 对称偏航，内置工具系闭爪柔度偏置低通滤波估计、子 tick 累积参考与双侧限速投影（同时约束相对反馈与上一参考的速度边界）、工作区边缘平滑制动和持物底角净空保护。
  - **7 态受保护叠放状态机（`control/m22_state_machine.py`）**：
    1. `LOCK_GREEN_TARGET`：首次融合 8 帧锁定静止绿块并规划先抬后移的安全持物转运轨迹；
    2. `TRACK_HOVER`：保持悬停净空（`+42 mm`），实时跟踪持物蓝块，确认相对固定目标的偏差收敛后进入缓降；
    3. `GUARDED_DESCENT`：受保护缓降同时平滑竖直俯角至 `0°–5°`，全程监测掉块、观测时效、高度和相对对齐。3 态深度人手守卫当前关闭；
    4. `RELEASE_AND_RETREAT`：分段下探至触地前净空，每步连续复核实测持物位姿与倾角；开爪后必须同时确认“发出了开爪写入”且“反馈 tick 越过 `holding_tick_range[1]`”，随后以空爪垂直抽离通道抬过 80 mm 叠放顶面再安全返回 `home_deg`；
    5. `RETREAT_HOVER`：若下降或触地被扰动打断，冻结等待清场并在严格垂直通道内上抬恢复（量化停滞时自动切分段垂直爬升）再以原目标复核持物姿态；
    6. `DONE` / `ABORTED`：完成后触发 Gemini 305 叠放验收，异常则保力矩安全停机。
  - **实机主入口与工具**：
    - 全流程 / 分段安全入口：`task2_visual_servoing/scripts/run_task2_pick_stack.py`（支持 `--dry-run`、`--pick-only`、`--m22-only`、`--track-only`、`--show`、`--save-overlay`、`--report-json`），并已配置全局快捷命令 [task2-so101](../scripts/task2-so101) 与自动落盘日志/叠加图/报告的 [task2-so101-save](../scripts/task2-so101-save)（软链至 `~/.local/bin/`，支持 `dry-run` / `check` / `pick` / `stack` 子命令）；历史单跑脚本 `task2_visual_servoing/scripts/run_m21_ibvs_pick.py` 冻结保留仅作旧 M2.1 归档基线（不用于实机联调）；
    - 只读绿块/蓝块桌面诊断 CLI：`task2_visual_servoing/scripts/check_green_cube_rgbd.py`（支持 `--save` 输出叠加图）；
    - 离线 30 Hz 闭环仿真与单测：`test_task2_pbvs_sim_offline.py`（9 场景含 STS3215 4096-tick 量化与生产执行器全相位故障注入）与 `tests/test_m21_ibvs.py`、`tests/test_m22_pbvs.py`。

---

## 五、独立代码基线与 Task 1 迁移规范

1. **目录与分支严格隔离**：
   - 新建独立代码目录 `task2_visual_servoing/`，正式开始编写 Task 2 代码时基于 `main` 创建独立 git 分支（如 `task2`）。
   - **严禁直接修改 Task 1 核心基线代码**（`src/kaola_arm/`、`src/kaola_vision/`、`src/run_pick_place.py` 等）以及 `config/local.json` 中已实机验证通过的 Task 1 参数，确保 Task 1 随时可独立运行复现。
2. **可从 Task 1 迁移或只读复用的资产清单**：
   - **标定与模型资产（只读引用或复制独立副本）**：[intrinsics.json](../config/intrinsics.json)、[wrist-camera.json](../config/wrist-camera.json)、[local.json](../config/local.json) 中的 URDF 零位/关节限位/重力前馈参数，以及 [so101_new_calib.urdf](../models/so101/so101_new_calib.urdf)。
   - **成熟底层模块（按需显式拷贝迁移至 `task2_visual_servoing/` 内演进，避免反向耦合 Task 1）**：腕部相机 `dshow` 取流管道、Feetech 从臂串口通讯与安全护栏、正运动学及雅可比计算工具。

<a id="task2-run-log-path"></a>

### 2026-12-23 Task 2 运行日志路径

`scripts/task2-so101-save` 从 `/mnt/e/kaola-winter/task2-so101-runs/` 分配本轮目录，保存自动记录的终端输出、遥测、启动裸桌样本、叠加图、JSON 报告与可选双路原帧。WSL 未挂载 `/mnt/e` 时在启动入口前退出。调用方仍可显式指定单项输出文件路径。

仓库 `outputs/task2-so101-runs/` 内的历史日志留在原位，历史回放继续使用原路径。回放新记录时使用终端打印的本轮目录。

离线验证通过。`task2-so101-save dry-run` 的 `run.log` 已写入并读回，`findmnt` 确认落在 `E:`。模拟未挂载时在入口前报错。旧记录 `run-20261223-014839-jceYrD` 的 `startup_plane.npz` 按原路径回放通过。未连接设备。

---

## 六、前置依赖与已封板标定基线

2026-12-09 首轮通过 Orbbec Gemini 305 装机门禁与高精度标定闭环；2026-12-11 重新左移固紧蓝色从臂底座后，基于 `wsl2_usbipd` USB 3.2 链路、6 姿（4 平 + 2 斜）联合 BA 及卡尺实测 `8×5` 棋盘格（`24.86 mm` 格宽 / `2.65 mm` 底板厚）完成当前生效封板：

- **当前生效封板产物与实测精度（2026-12-11）**：[final_gemini305_calibration.json](../outputs/gemini305-eval/session-20261211-190139/06_highprec_calib/final_gemini305_calibration.json)（详细报告见 [highprec_calib_report.md](../outputs/gemini305-eval/session-20261211-190139/06_highprec_calib/highprec_calib_report.md)）。
  - 6 姿一致性：平移 std **`1.60 mm`**、旋转 RMS **`0.200°`**；联合 BA RMSE 腕部 **`0.665 px`**、Gemini `1280×800` **`0.284 px`**；
  - 6 姿 240 角点未叠桌高前纯 RGB 3D 一致度（vs 腕部链）：逐姿均值 **`0.35–0.70 mm`**、最大 **`1.20 mm`**；平放桌高补偿 `+4.13 mm`（`T_base_ext == T_base_ext_stage1`，`tcp_anchor.applied=false`）；
  - 双档位 1 参数视差零点深度校正覆盖 `369.4–491.6 mm`，在 `250–300 mm` 悬停外推中均单调缩短读数（旧机位归档见 [session-20261208-233300/tcp_anchor_report.md](../outputs/gemini305-eval/session-20261208-233300/07_tcp_anchor/tcp_anchor_report.md)，其中已论证单侧夹爪闭爪造成 `3.21–5.46 mm` 非对称形变，不可用于污染 `T_base_ext`）。
- **2026-12-18–19 运动学、夹爪 TCP 与控制防抖同步升级**：
  - **P1-1 方案 A（桌面调平 + F2/F3 重力柔度）**：[kinematics.py](../task2_visual_servoing/core/kinematics.py)、[task2.json](../task2_visual_servoing/config/task2.json)、[wrist_camera.json](../task2_visual_servoing/config/wrist_camera.json) 与 [gemini305_calibration.json](../task2_visual_servoing/config/gemini305_calibration.json) 接入 `base_mount_transform`（调平 `~3.6°` 底座倾角）与 `gravity_compliance_deg_per_nm = [0, 2.7015, 0.9614, 0, 0]`（独立 3D RMSE `1.36 mm`）；[pbvs_controller.py](../task2_visual_servoing/control/pbvs_controller.py) 补全柔度与倾斜底座的 `signed_tilt_and_jacobian` 解析项；[cube_model_rgbd.py](../task2_visual_servoing/perception/cube_model_rgbd.py) 对 `independent_z` 深度残差加 C1 Huber 线性尾消除 `2.5 mm` 外零梯度盲区。
  - **P1-2 多姿态 TCP/张爪净空 + FK 遮挡包络参数化**：统一更新 `tcp_offset_mm = [-21.26, 0.0, -1.50]`、`open_tcp_offset_delta_mm = [-3.75, 0.0, 0.0]`；修复 [kinematics.py](../task2_visual_servoing/core/kinematics.py) `_fk_tool_groups` 旧硬编码坐标吞噬爪内蓝块的隐患，改为随 `tcp_offset_mm`、`cube_edge_mm` 与 `grasp_depth_mm` 动态锚定。
  - **防抖、柔刹、预紧续接、冷静期与毛刺复读**：[task2.json](../task2_visual_servoing/config/task2.json) 收紧 `fast_step_deg = 0.75`、`acceleration = 25`；[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 对 `FINAL_GRASP` 抬升与 M2.2 带载转运/爬升启用 `fine=True`；[servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 落地 `_last_settled_goal` 跨步与闭爪预紧续接、`_freeze_after_error` `Acceleration = 12` 柔刹与恢复、`settling` `100 ms` 静摩擦冷静期 + 2 帧停稳 + `trim_gain = 0.45 / 0.40°`，以及 `check_servo_health` 单帧串口毛刺即时复读 1 次确认。
  - **2026-12-19 首批实机日志排查与启动/跟踪/跨模式连续性加固（`run-20261219-020322-HW0aCf`、`run-20261219-020339-kTG50y`）**：① 将 [servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 与 [pbvs_controller.py](../task2_visual_servoing/control/pbvs_controller.py) 跟踪护栏拆分为 `SMOOTH_TRACKING_LIMIT_DEG = 8.0`、`SMOOTH_RELATIVE_LIMIT_DEG = 9.0`、`PRELOAD_GOAL_TOL_DEG = 3.5` 与 `STREAM_FEEDBACK_LIMIT_DEG = 4.5`，修复平滑插值与流式下降在真机滞后/重力静差下误报停机或区间不交崩溃的问题；补齐 `STREAM ↔ SMOOTH_MOVE` 双向连续限步衔接、平滑前馈 S 曲线渐入、`z_dir="auto"` 力矩比例前馈（限 `M2.1 SMOOTH_MOVE` 与 `M2.2 return_home`）及 `next_tick += dt` 节拍锚定；② [wrist_stream.py](../task2_visual_servoing/core/wrist_stream.py) 与 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 首帧预热超时放宽至 `5.0 s`（后续 `2.0 s`）、补充有界 `ffmpeg` `stderr` 诊断、精确满帧读取并在 M2.2 前关闭腕部取流；外置守卫跳过冗余腕部解码、叠加图改单槽异步写盘；③ 全链路增加关节级报错、去重 `HOLD` 日志及 `--motion-log`（[task2-so101-save](../scripts/task2-so101-save) 自动保存 `motion.jsonl`）。离线验收：`148/148` 单测、`--dry-run`、IBVS 4 场景及 3 个量化生产 PBVS 仿真全部通过（注：`test_task2_pbvs_sim_offline.py` 中 `far_workspace_tilt_fallback`、`nudged_green_retreat` 与 `full_m21_to_m22_vertical_grasp` 3 个旧几何基准场景自 P1-1/P1-2 标定后即存在既定基线偏移，本次未改动仿真器判定门槛），待实机按 `check → pick --track-only → pick → stack` 顺序受监护复测。
  - **2026-12-19 Task 1 → Task 2 全量代码审计补齐（`154/154` 单测、`--dry-run`、IBVS 4 场景及 PBVS 3 量化生产仿真全过）**：将 `motion.gravity_feedforward_limit_deg`（[task2.json](../task2_visual_servoing/config/task2.json) / [loader.py](../task2_visual_servoing/config/loader.py)）由 `2.0°`（上限 `3.0°`）对齐至 `3.5°`（匹配 Task 1 `up=[1,35,28,-2,-3]` 完整前馈与 `trim_total_limit_deg=3.5°`）；[servo_bus.py](../task2_visual_servoing/core/servo_bus.py) `minimum_jerk_samples` 计入前馈步数防中段截断、`move_smooth_to` 补齐原地开爪预紧锁持与非活跃轴保护及 `<= 0.20°` 静稳门限、`configure_servo_mode` 对未上力矩轴同步初始化 `Return_Delay_Time=0` / `Maximum_Acceleration` / PID（`16/0/32`）/ 夹爪保护寄存器；[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) `_LiveArm.cleanup()` 退出前统一先执行 `soft_brake()`（`Acceleration=12`）再冻结。
  - **2026-12-19 实机 `IBVS_TRACK` 掉高事故修复（`run-20261219-180337-tLvVON`）**：排查发现 `Initial hover` 切入 `IBVS_TRACK` 时缺少流式重力前馈，且 IBVS 每帧从实测角度出发被 `0.85°` 封顶导致 `F2` 顶死静摩擦纹丝不动而 `F3` 顺重力滚落 `+22.7°`（TCP 高度由 `103.5 mm` 跌至 `25.3 mm`，甩丢蓝块后腕部误锁未屏蔽的右下活动指撞穿工作区 `X < 160 mm`）。已完成第一项控制层修复：① [servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 新增 `z_dir="hold"` 连续力矩比例静态重力补偿（`0.5*(up+down)*clip(tau/tau_ref,0,1)`，流式限幅放开至 `gravity_feedforward_limit_deg`）并在 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) M2.1 流式写入启用；② [ibvs_controller.py](../task2_visual_servoing/control/ibvs_controller.py) 接入带 `IBVS_REF_LEAD_LIMIT_DEG = 2.2°` 防风偏上限的累积命令参考 `_cmd_ref_q` 与分段静摩擦高度下限保护；③ [m21_state_machine.py](../task2_visual_servoing/control/m21_state_machine.py) 为 `IBVS_TRACK` 增加 `_hover_floor_z()` 下限保护及平滑运动后控制器复位。离线验收：`156/156` 单测（含重力+静摩擦闭环回归）、`--dry-run` 与 IBVS 4 场景全过。
  - **2026-12-19 腕部 YOLO-Seg 实拍验证与四层防误锁跟踪器落地**：在真机采集 25 视角铅笔涂痕蓝块与负样本腕部数据集（见 [session-20261219-190436/REPORT.md](../outputs/task2-yolo-seg-eval/session-20261219-190436/REPORT.md)），实测 Task 1 权重 `best.pt`（`imgsz=640, retina_masks=False, conf=0.25`）在 RTX 5060 上完整蓝块召回 `22/22`（置信度 `0.946–0.966`）、边缘半截蓝块检出（`0.920`）、含固定/张开活动指负样本 `0/2` 误检（`conf=0.10` 会放进 `0.147–0.187` 误检，故生产阈值定为 `conf=0.45`）。随即在 [wrist_tracker.py](../task2_visual_servoing/perception/wrist_tracker.py)、[task2.json](../task2_visual_servoing/config/task2.json)、[loader.py](../task2_visual_servoing/config/loader.py) 与 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 落地四层组合方案：① `YoloBlueGate`（`imgsz=640, retina_masks=False, conf=0.45, dilate_px=5`，仅在连接机械臂前预热并在 M2.1 结束后释放，保留 `--no-yolo-gate` 排查开关）；② 紧包围盒原生 `1280×720` HSV 精修 + 补齐实测右下张开活动指屏蔽多边形；③ 候选级 3D 反投影工作区硬过滤（无锁建锁严格要求在 `workspace_xy_mm` 内并拒绝贴边残影/尺度异常轮廓；已锁跟踪保留 `-35 mm` 越界制动余量）；④ 偶发 YOLO 漏检仅在已有稳定锁时允许最多 2 帧上帧重投影局部圆窗续跟（无锁绝不回退纯 HSV）。离线与实拍回放验收：今日翻车帧 `overlay.png`（含活动指与底座）在 YOLO+HSV 与 HSV+新护栏下均稳定返回 `None`；25 帧实拍回放 `22/22` 命中、负样本与半截边缘帧 `0` 误建锁、`observe()` 总耗时中位 `25.0 ms` / P95 `27.9 ms`（稳居 30 Hz 预算内）；待受监护实机复测 `pick --track-only → pick → stack`。
  - **2026-12-19 开机裸桌自检假阴性排查与稳健加固（`run-20261219-192319-6tfN4D`、`run-20261219-192356-j1MbzW`）**：实机只读诊断确认相机零位移（与 18:00 画面 ORB 位移 `0.00 px`），但旧版单帧 + 160 次 `3.0 mm` 窄带 RANSAC 在低纹理木桌 `±5 mm` 双目波纹及双块/双框抬升晕边下存在 `33%`（`5/15` 帧）随机失败，且旧 `offset_error = (-n·mean) - d_ref` 在相机原点处有 `225.8 mm` 切向杠杆臂，会把法向拟合微抖按 `3.94 mm/°` 放大击穿 `3.0 mm` 门限。已在 [gemini305_rgbd.py](../task2_visual_servoing/perception/gemini305_rgbd.py)、[task2.json](../task2_visual_servoing/config/task2.json) 与 [loader.py](../task2_visual_servoing/config/loader.py) 落地三项加固（保持 `<= 1.0°`、`<= 3.0 mm`、`>= 40%` 判定门限不变）：① `Gemini305Stream.start()` 启动自检前采集 `startup_plane_frames = 15` 帧经 `temporal_median_depth()` 融合（无警告像素级中值，要求至少半数帧有效，`skip_plane_check=True` 仍仅采 1 帧）；② `check_bare_table_plane()` 改用 400 次 MSAC（`4.0 mm` 截断平方误差）+ 5 轮 Tukey 双权重 IRLS 加权 PCA（`5.0 mm` 截断，离群方块/框体权重严格为 0，仍以 `3.0 mm` 带宽汇报 `inlier_ratio` 与 `rmse_mm`）；③ `offset_error_mm` 改为在拟合桌面 ROI 质心处评估 `(-ref_normal · mean) - ref_d`，消除绕质心法向噪声的杠杆臂放大并完整保留对桌面抬降与相机绕支架真歪斜的灵敏度。验收：`161/161` Task 2 单测 + `26/26` P1 标定单测 + `--dry-run --pick-only` 全过；实机只读带双块双框连测 `5/5` 通过（启动约 `4.0–4.2 s`，`norm_err = 0.572°–0.806°`、`off_err = -0.803 ~ -0.610 mm`、`inlier = 58.9%–60.6%`；附注：即使 2026-12-11 封板当日 `bare_table_blue_ae` 实测双目木桌法向也固有偏移 `0.614°`，若后续桌面堆放更多遮挡物时请优先保持启动空旷）。

  - **2026-12-19 21:26 裸桌自检复查与分辨率标定范围修正**
    - `run-20261219-212611-3GhEPK` 在 `1cd06c7` 后因法向差 `1.043°` 停止，高度差 `-0.517 mm`、内点率 `58.85%` 合格。日志没有原始深度，无法确认当次偏差的唯一原因。复查发现，校正后超出棋盘格实测光轴 Z 范围的远端点仍参与平面拟合，斜视下边缘的局部深度偏差会拉偏法向。
    - [gemini305_rgbd.py](../task2_visual_servoing/perception/gemini305_rgbd.py) 从同一档标定读取 `disparity_shift_c_inv_mm` 和 `z_span_mm`。仅在标定范围内做 MSAC 和加权精修，保留全 ROI 有效采样点计算内点率及残差。未调整封板、动态测高或 `1° / 3 mm / 40%` 门限。
    - **离线回放**。同一批新采的 `848×530`、15 帧中值深度共 64 组（含连续窗口），新旧均通过，法向差中位数 `0.479° → 0.313°`、最大值 `0.880° → 0.588°`，高度差中位数 `-1.10 → -1.25 mm`。另测 `1280×800` 6 组均通过。复核 12-11 的 `07_independent_verify/bare_table_blue_{ae,exp156}` 各取前 15 帧，按元数据比例尺、各档视差校正和时域中值重放，两档 AE 均通过、欠曝均拒绝。运行 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests` 可复现合成回归，远端下沉 2 mm 时两档均恢复 `0.6°`，仍拦截 `1.1°` 倾斜、`3.1 mm` 高差及大面积遮挡。
    - **验证记录**。Task 2 单测 163/163、P1 标定单测 33/33、全流程和 `--pick-only` 离线预检通过。诊断采样时曾遇到 SDK 同步帧超时，重新开流后两档均恢复，此类取流超时与平面判定分开排查。
    - **实机只读**。默认 `848×530@30`、AE/AWB、预热 1.5 s、15 帧中值，连续独立运行 `task2-so101-save check` 5 次（`run-20261219-213352-WkBGUf` 至 `run-20261219-213423-KwurJj`），裸桌和绿块体检均通过，法向差 `0.170°–0.493°`、高度差 `-2.22 至 -1.62 mm`、内点率 `52.2%–54.6%`。未驱动机械臂。清除线材等杂物、核对定位标记后再受监护运行 `task2-so101-save pick --track-only`，确认自检通过和稳定悬停。

  - **2026-12-19 晚间离线仿真与全链路异常恢复加固（纯离线验证，待实机复测）**：
    - **M2.2 流式重力保持与回退通道防崩溃（P1-1）**：[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) `_run_stack` 在 `TRACK_HOVER` / `GUARDED_DESCENT` 启用 `z_dir="hold"`（`RETREAT_HOVER` 保持 `z_dir=None` 避免偏离 `1.0 mm` 垂直通道），并在 `RETREAT_HOVER` 遇到真机重力滞后导致的通道量化 `ValueError` 时冻结重置参考以触发垂直爬升而非直接崩退；[m22_state_machine.py](../task2_visual_servoing/control/m22_state_machine.py) 在 `TRACK_HOVER → GUARDED_DESCENT` 连续流式切换时保留 `controller._cmd_ref_q`，消除切换瞬间重力预紧回落或零静差上跳（带载静差 `F2 2.2°/F3 1.8° + 0.9°` 静摩擦仿真下 `transit → TRACK_HOVER` 掉高由 `-10.8 mm` 压至 `-0.63 mm`）。
    - **M2.1 抓起抬升滑脱恢复与写前巡检避让（P1-2）**：[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 将 `M2.1 lift` 纳入 `try/except MotionCanceled` 并在滑脱时清空 `last_grasp_q_deg` 后回报 `machine.complete_action(..., interrupted=False)` 走 `LOST_RECOVERY` 重试；`_LiveArm` 新增 `refresh_health_before_window()`，在 `cancel_plunge()` 与 M2.2 触地开爪 `sample()` 锁定时效窗之前提前完成临期 `0.75 s` 舵机健康巡检，避免 18 次串行读挤爆 `0.25–0.30 s` 观测时效。
    - **M2.2 持物固定指 FK 遮挡补全与竖直缓降可见性（P1-3）**：[kinematics.py](../task2_visual_servoing/core/kinematics.py) 将 `_fk_tool_groups` 固定指 `tip` 下限由旧 `max(3.5, cube_x_max + 2.0)` 修正为 `cube_x_max + 1.0`（`-0.26 mm`），完整覆盖 P1-2 重标后实测 CAD `fixed_jaw_mm` 位于 `x ∈ [0.07, 3.47] mm` 的 170 个蓝指点；[cube_model_rgbd.py](../task2_visual_servoing/perception/cube_model_rgbd.py) 对 FK 遮挡的持物拟合采用 `visible_ref = 0.45` 置信度归一化，并在 `0.22 <= visible_edge_fraction < 0.30` 时仅放行高质拟合（`iou >= 0.75` 且 `edge_rmse_px <= 2.0`）；同步更新 [test_task2_pbvs_sim_offline.py](../task2_visual_servoing/scripts/test_task2_pbvs_sim_offline.py) 合成夹爪尺寸至当前 `tcp_offset_mm` 并更新 `far_workspace_tilt_fallback` 坐标至 P1-1/P1-2 后的 `5°` 回退边界 `[285, 50]`。
    - **释放后开爪中断恢复与异常链保留（P2）**：[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 在 `M2.2 open_gripper` 确认释放后若再被中断，`post_release_move` 改为读取最新释放后实测姿态原地续开并切换空爪 `extraction_guard`；新增 `_format_exception_chain()` 同时应用于 `main()` 与 `_MotionLog.__exit__`，防止 `live.cleanup()` 冻结二次通信异常掩盖原始根因。
    - **离线验证结果**：新增 [test_task2_hardening.py](../task2_visual_servoing/tests/test_task2_hardening.py) 7 项回归单测，当前工作区 Task 2 全量单测 `178/178`、P1 标定单测 `26/26`、三模式 `--dry-run`、IBVS `4/4` 与 PBVS `9/9` 离线闭环仿真全部通过（PBVS 全 9 场景中心偏差 `0.065–0.175 mm`、偏航 `0.04°–0.32°`、0 安全违规、0 误退回）。实机场地提醒：21:34 实拍绿块位于 `X = 318.5 mm`，超出 `8°` 放置法向倾角可达区，受监护实机叠放前请挪至 `X ∈ [220, 260] mm`。

  - **2026-12-19 22:36 实机 `Initial hover` 反复取消与 `drawMarker` 崩溃排查及 M2.1 外置自臂遮挡剔除落地（`run-20261219-223610-5oCxgy`，离线+实录回放已验证，待实机复测）**：
    - **根因诊断**：`task2-so101-save pick --track-only` 进入 `Initial hover` 后（第 199/231 步起），同为蓝色的 SO-ARM101 夹爪与腕部进入 Gemini 305 工作区 ROI 上方；旧版 M2.1 `detect_blue_cube_from_rgbd` 缺少类似 M2.2 的 FK 自臂排除及顶高/足迹上限，导致检测在真蓝块（`Z ≈ 37.4 mm`）与蓝色腕爪（`Z ≈ 110–190 mm`）之间来回跳变，反复触发 `> 7.5 mm` 推移取消并致重力缓降回落；随后 `M21StateMachine.z_top_mm` EMA 被拉高至 `~185 mm` 逼近腕部相机高度（`183.3 mm`），`desired_wrist_feature` 畸变投影溢出至 `~10^10 px` 触发 OpenCV `cv2.drawMarker` `int32` 类型异常崩溃。另经在 `rec-20261219-014300` 实录上实测，Task 1 腕部 `best.pt` 在外置斜视下探阶段漏检降至 0 且额外增加 `~22.7 ms` GPU 延迟（挤占 30 Hz 预算），故外置侧采用确定性 `0.95 ms` CPU FK 遮挡剔除而非第二路 YOLO。
    - **已落地修复**：
      1. **张爪 CAD 包络与双模式 FK 遮挡**：[build_clearance_envelope.py](../task2_visual_servoing/scripts/build_clearance_envelope.py) 重建 [table_clearance_envelope.npz](../task2_visual_servoing/config/table_clearance_envelope.npz) 新增 `moving_jaw_open_mm`（2,651 顶点，沿实测张爪角 `38°–54°` 扫掠，保留两指间蓝块视野；原 3 数组字节一致）；[kinematics.py](../task2_visual_servoing/core/kinematics.py) `arm_gripper_points_base_mm(..., open_gripper=True)` 使用张爪分组与扩大连杆半径 `(32, 32, 28, 30, 26) mm`（`open_gripper=False` 与 M2.2 逐位一致）；[cube_model_rgbd.py](../task2_visual_servoing/perception/cube_model_rgbd.py) `project_fk_exclusion_mask` 统一委派 [gemini305_rgbd.py](../task2_visual_servoing/perception/gemini305_rgbd.py) `project_robot_exclusion_mask`。
      2. **线程安全位姿反馈、防缓存复活与 3D/遮挡守卫**：[servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 新增 `set_pose_listener` 在每次 `motor_snapshot()` 上报读写中点时刻与 5 轴实测角；[task2.json](../task2_visual_servoing/config/task2.json) / [loader.py](../task2_visual_servoing/config/loader.py) 新增 `gemini305.{max_cube_top_z_mm=115.0, max_cube_footprint_mm=85.0, robot_mask_dilate_px=4, robot_pose_max_age_s=0.5}`；[gemini305_rgbd.py](../task2_visual_servoing/perception/gemini305_rgbd.py) 实现 `enable_robot_exclusion` / `disable_robot_exclusion` / `update_robot_pose`、以 `q_now` 为基并在 `max|q_now - q_lat| > 0.8°` 时并集 `q_lat` 的按分辨率缩放遮罩、位姿过期/断档时清空 `_latest` 并推进 `_exclusion_generation` 与 `_pose_epoch_s`（采集前采样代数并拦截旧纪元帧回写）；`detect_blue_cube_from_rgbd` 增加 `ignore_mask`、`max_top_z_mm`、实测 XY `ptp` `max_footprint_mm`、周长比例单侧遮挡边锚定，以及对四周包围、双侧夹逼、旋转/斜向遮挡（含 `minAreaRect` 旋转不变短边校验）与遮挡边界缺深度的模糊候选拒绝。
      3. **状态机 Z 边界、写前实时缓存复核与叠加图防溢出**：[m21_state_machine.py](../task2_visual_servoing/control/m21_state_machine.py) `_external()` 过滤非有限值与越界顶高；[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) `_run_live()` 用独立 `ExitStack` 挂接/清理 M2.1 位姿监听与张爪自臂遮挡（切入 M2.2 或异常时立即解除），并在 `_run_pick` 的 `STREAM_JOINTS (IBVS_DESCENT)`、`SMOOTH_MOVE (external，含 3D XYZ 锚点)`、`EXECUTE_GRASP` 下探与首次闭爪 `before_write_cancel` 中加入零串口 I/O 的实时 `gemini.get_latest_cube()` 复核；[run_m21_ibvs_pick.py](../task2_visual_servoing/scripts/run_m21_ibvs_pick.py) `_draw_marker_safe()` 拦截非有限值及越界畸变投影并显式转 Python `int`。
    - **离线与真实录像回放验证**：Task 2 全量单测 `185/185`（覆盖张爪包络、位姿断档采集/检测竞态、四侧/旋转斜切/缺深度对抗遮挡、4 阶段含 Z 偏移写前缓存复核与 `drawMarker` 溢出）、`--dry-run`、`--dry-run --pick-only` 与 IBVS 4 场景仿真全过；配对真实录像 `rec-20261219-014300` + `run-20261219-014443-X7TMnQ/motion.jsonl` 生产链路回放结果：`1280×800` 与 `848×530` 在 `f=1100..1310` 均为 **`211/211`** 连续命中、`0` 机械臂误锁、下探段 `f=1296..1310` 最大漂移 **`5.309 mm`（`vsRef 4.755 mm`）/ `5.429 mm`（`vsRef 4.519 mm`）`< 7.5 mm`**，腕部相机物理遮埋蓝块顶面的 `f=1315..1330` 均安全拒绝 **`0/16`**。**待验证项**：受监护实机依次复测 `task2-so101-save check` → `task2-so101-save pick --track-only --show`（确认 `Initial hover` 一次到位切入 `IBVS_TRACK` 且无反复取消/崩溃）→ `task2-so101-save pick` → 全流程叠放。

<a id="dual-cam-zero-fk-221348"></a>

### 2026-12-23 晚：双视角偏差根治（方案 A + 方案 B）与 `221348` M2.2 转运起升死锁修复

- **实录排查与根因定位**（均位于 `/mnt/e/kaola-winter/task2-so101-runs/`）：
  1. **`run-20261223-220450-8NSZxB`（`3.04 mm`）与 `run-20261223-221109-2DFCe8`（`3.08 mm`）双视角偏差中止**：
     - 晚间全部 4 次中止（`211645`、`220450`、`221109`、`221454`）均落在 `F5 ∈ [-131.1°, -118.4°]`，此时 12 月 22 日添加的局部高斯补丁 `geometry.local_pan_correction`（中心 `F5=-80°`, `σ=25°`）权重由 `0.93` 衰减至 `0.12–0.26`，直接暴露出底层全局运动学在近中区 `3.6–4.1 mm` 系统差；
     - 无补丁复算 `c6b2c86` 后 51 组跨日实录，`51/51` 存在单向负 `tool_dxy[0]`（12-22 晚/12-23 凌晨 `-2.47 mm`，12-23 晚 `-3.75 mm`），因旧标定 12/14 为远伸样本，且 12-23 凌晨至晚间即使静姿 `home_deg`（`w_lpc=0`）也出现 `1.3 → 3.8–5.2 mm` 跨日漂移（同期腕部固定指像素漂移 `< 1 px`、Gemini 静态背景 `< 0.5 px`），说明 7 连杆开链全局绝对精度天然存在 `2–4 mm` 跨日/跨姿残差，不适合继续用 `2.5 mm` 跨机硬门限拦截。
  2. **`run-20261223-221348-qLcd4E` M2.2 转运起升净空死锁（`No adjacent tick goal satisfies pose and step limits: Carried cube bottom corner violates clearance`）**：
     - `M2.1 lift` 结束时携带 `F2 = -3.87°` 抗重力预紧（`actual=17.01°`, `sent=13.14°`），但因未启用 `upward_preload_headroom=True` 仅按 `3.5°` 容差保存；
     - 切入 M2.2 `LOCK_GREEN_TARGET` 首个 `HOLD` 调用 `hold_current_pose`，将 `Goal_Position` 覆写为下垂实测位 `17.01°` 并清空 `_last_settled_goal`，导致机械臂继续下垂至 `17.54°`（`tcp_z 101.87 → 98.89 mm`，先触发 `Arm moved across the initial calibration window`）；
     - 随后 `M2.2 Carried cube transit` 无初始预紧冷启动且 S 曲线前馈起 ramp 过慢（第 7 拍仅 `2.1%`），`F2` 沉降至 `18.07°` 使块底最低角跌落 `-3.09 mm`（`62.26 → 59.17 mm`），微压软底线 `lift_floor=59.26 mm` 仅 `-0.09 mm`（此时仍高于绿块顶面 `39.65 mm` 达 `19.5 mm`），因 `_carried_guard` 无向上恢复余量连原地/上抬候选均被拒，瞬间死锁。

- **已落地修复（按组长确认范围：方案 A 跳过额外非对称 `jaw_offset_mm` + 方案 B + `221348` 三项修复）**：
  1. **方案 A — 零 FK 固定指像素自检 + `5.0 mm` 粗异常门卫**：
     - `task2.json` 新增 `wrist_tracker.fixed_jaw_check`（`enabled=true`, `max_shift_px=4.0`, 基于 50 组实机启动帧中位的 `reference_top_v_px=481.0` 与 10 条左缘扫描行 `reference_left_u=[521..339]`，`startup_frames=5`），将 `state_machine.max_dual_camera_xy_diff_mm` 从 `2.5` 调整为 `5.0 mm`；
     - `perception/wrist_tracker.py` 实现 `FixedJawCheckResult` 与 `WristBlueTracker.check_fixed_jaw_mount(bgr)`：仅用腕部原图 HSV 连通域提取固定指顶边与斜率解耦左缘位移（零 FK、零 Gemini 依赖），并经 `outer_ring` 检测蓝块粘连（`merged_or_clipped`）；`config/loader.py` 严审参数与 `exclude_polygons` 图内有效面积（`≥ 400 px²`），直接实例化若配置缺失则显式 fail-closed 返回 `misconfigured`；
     - `scripts/run_task2_pick_stack.py` 在 M2.1 启动期（仅允许 `merged_or_clipped` 或读超时重试，任何 `shift_exceeded / jaw_not_found / invalid_frame / stale_frame / misconfigured` 立即中止）、`IBVS_TRACK` 悬停期（仅在启动粘连延后且本拍获新鲜帧时补检）及 `EXECUTE_GRASP` 预抓前强制执行自检并记录 `pick_fixed_jaw_check`；所有阶段均绑定 `(bgr, timestamp_s, seq)` 并在消费前/重试后复核 `wrist_max_age_s`；52 组历史实机启动帧复算 `50/52` 直接通过（中位 `1.42 px`、最大 `2.24 px ≤ 4.0 px`、`0` 误报），2 组粘连延后，38 组近距预抓非粘连帧 `0` 误报、左缘最大偏差 `1.00 px`（本轮启动/悬停已通过 2D 自检时，预抓 `Z+25 mm` 近距蓝块粘连 `merged_or_clipped` 放行并记 `deferred_to_verified_startup=true`，但真实偏移/缺失/过时或未曾通过仍硬中止）。
  2. **方案 B — 移除局部高斯补丁并重标全局多源运动学**：
     - 移除 `task2.json` 中的 `geometry.local_pan_correction`（保留 `kinematics.py` / `loader.py` 可选兼容支持），在 `calibrate_kinematics_multisource.py` 新增 `--p1-weight` 参数以便复现；
     - 联合 3 场棋盘（45 姿）+ P1-1 ArUco（20 姿）+ 25 组蓝块实录（原 15 组 + 10 组 12-22/23 近中区全 `F5` 平衡样本，`tilt_mode=elbow_wrist`, `p1_weight=6.5`, `cube_weight=24.0`）求解并通过官方 4 门验收后原子写回 `task2.json`（求解与备份存档 `outputs/kinematics-multisource-20261223/`，Task 1 与两份相机标定文件未动）：
       - **官方 4 门硬验收（14 组工作区代表集，口径与 `c6b2c86` 一致）**：Gate 1 `PASS`（P1-1 `3.18 px ≤ 3.5`、`low338` `0.60 mm / dz=-0.82 mm`、`max_tilt=1.19°`）；Gate 2 `PASS`（14 组端到端中位 `1.26 mm`、最大组中位 `1.77 mm`、最大单帧 `2.23 mm`、`fn=[-2.11, +1.77] mm`，手眼 Gate 2/3 全通）；Gate 3 `PASS`（盲测 `temporal_holdout_1222=2.12 mm`、`lozo_holdout_y_lt_100=0.88 mm`）；Gate 4 `PASS`（4/4 净空探针）；`test_recorded_diagonal_and_aligned_cubes`（12-22 5 组斜放/正放）**5/5 通过**（`210214` 最大帧 `2.25 mm`、`fn=-2.10 mm`）。
       - **扩展 25 组与晚间 11 组盲测说明（区分标定验收口径与运行护栏口径）**：若将 Gate 2 强行扩展至全部 25 组求解样本，其中 1 组 12-23 凌晨漂移样本 `run-20261223-002159-P24dhH`（`F5=-69°`）为 `med=2.75 mm / max=2.80 mm / fn=-2.69 mm`（反映跨日机械零位漂移，仍在 `5.0 mm` 运行粗异常门限内）；晚间 11 组全盲 E 盘实录末帧射线重投影由无补丁中位 `3.93 mm`（最大 `4.14 mm`）降至 **`1.69 mm`（最大 `2.82 mm`：`220450=2.82`, `221109=2.80`, `221348=1.27`, `211645=2.43`, `221454=2.59 mm`）**。
  3. **`221348` M2.2 转运起升预紧与硬底线加固**：
     - `run_task2_pick_stack.py` 对 `M2.1 lift` 传入 `upward_preload_headroom=True`；`core/servo_bus.py` 新增 `SO101ServoBus.hold_settled_or_current_pose(bounds, preserve_gripper_goal=...)`，先逐轴核验 5 个臂轴 `Torque_Enable == 1`（失力矩或通信异常直接抛 `RuntimeError`），再核验预紧目标与夹爪预载，保留原 `Goal_Position` 与 `_last_settled_goal` 不写下垂位，失配时安全回退 `hold_current_pose`；M2.2 `LOCK_GREEN_TARGET` 初始 `HOLD` 调用该接口并记 `stack_initial_hold`；
     - `servo_bus.py` 允许单段 `carried_transit` 启用 `blend_preload=True` 与 `upward_preload_headroom=True`，并在缺少初始上行预紧时前几拍线性前置建立 F2/F3 向上前馈；
     - `_carried_guard` 在转运段启用 `soft_recovery_margin_mm=3.0` 与硬底线 `seg_hard_floor`（`floor >= physical_floor` 取 `max(kin.clearance_z_mm, green_top+0.5)`，低起升段取 `kin.clearance_z_mm`），所有分支无条件强制 `hard_floor_z_mm`，且 `_carried_guard` 与 `kinematics.check_carried_cube_clearance` 统一改用偶数细分步长（`≤ 0.25°`）确保任意非零短段均覆盖精确中点 `0.5`；
     - `_execute_stack_move` 的 `guard()` / `soft_plunge_guard()` 对开启 `hand_guard` 时的非 `clear` 帧立即拦截（消除同时间戳去重窗口），并加固 `restore_gripper_torque_limit()` 回读核验与异常退出时先置 `ABORTED` 再记录 `stack_torque_restore_error` 并链式抛出 `RuntimeError`（杜绝静默吞错残留 `Torque_Limit=95`）。

  12 月 24 日按组长要求，[悬停及后续执行恢复到原保护口径](#m22-post-hover-rollback)。以上记录描述 `110c243` 当时的实现。

- **两轮 Codex 对抗审查（`gpt-6.3-astra / high`）与离线验证**：
  - Round 1（`f3f88bd2`）定位并修复 6 项实质缺陷（`_carried_guard` 当 `soft_floor < hard_floor` 绕过硬底线、启动检查 `invalid_frame/jaw_not_found` 被后续帧覆盖、`hold_settled_or_current_pose` 漏查 5 轴 `Torque_Enable`、`restore_gripper_torque_limit` 异常被吞、`exclude_polygons` 为空静默失效、`last_wrist_bgr` 未绑定帧龄）；
  - Round 2（`1d9968a6`）进一步揪出并由 Antigravity 本地收口修复 4 项边角反例（5-tick 极短段中点弓形微破硬底线、首次恢复失败/日志报错时未先 `_abort`、消费前/重试后帧龄二次核验与严格递增 `seq`、退化/图外多边形校验），并全部补入自动化对抗单测；
  - **本地最终离线验收**：全量单测 **446/446** 通过、两种 `--dry-run` 通过、`test_ibvs_sim_offline` **4/4** 通过（`static 0.533 mm / moving 0.671 mm / push 0.659 mm / boundary PASS`，0 安全违规）、官方 `calibrate_kinematics_multisource verify` 4 门全过、`git diff --check` 无告警。
  - **待受监护实机验证**：未连接机械臂与相机；下一步在工作区清场、急停就绪且人工监护下执行 `scripts/task2-so101-save check` → `scripts/task2-so101-save pick --save-frames`（核对启动/预抓零 FK 固定指自检 `shift_px` 与 `dual_camera_xy_diff_mm` 在 `F5≈-120°` 表现）→ `scripts/task2-so101-save full --save-frames`（核对 `stack_initial_hold.preload_preserved=true` 及 `M2.2 Carried cube transit` 无掉高死锁）。

<a id="m21-assume-grasp"></a>

### 2026-12-23 M2.1 默认按夹取成功抬升

按组长要求，正式 `run_task2_pick_stack.py` 的单抓和完整入口默认使用 `gripper_ticks.verify_m21_holding=false`。闭爪目标、力矩和逐步闭合保持原值。末条闭爪目标发出后等待 0.40 s 并回读目标，随后按夹取成功继续 M2.1 抬升。实录末条目标在闭爪开始约 0.55 s 发出，取 0.40 s 对应上一轮 P2 验证中的约 0.95 s 合成闭爪档。真实行程和时间以反馈及日志为准。

默认 M2.1 不依据 F6 负载、持物位置窗口和速度停稳决定闭爪成功或取消抬升。保留用户中断、舵机健康、校准位置范围、闭爪后五轴位置复核和路径净空。日志 `pick_grip.holding_mode` 为 `assumed` 时，`holding=true` 表示执行分支按成功处理。M2.2 恢复同步 RGB-D 和叠放仍核验持物，可选的单抓抬升视觉复核也沿用原逻辑。设 `verify_m21_holding=true` 可恢复原判据，旧配置缺键时兼容原行为。舵机接口新增可选关键字 `verify_holding`，缺省仍核验，冻结的旧入口无需修改。未改变仿真树和接口单位。

**离线复现**　从仓库根目录运行 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick --sim-root ../kaola-winter-task2-sim --near-grid --linked --jobs 10 --close-s 0.95`。48 组控制均完成抬升，独立 MuJoCo 3.3.7 的 0.95 s 固定闭爪接触评分也通过 48/48，仿真平台版本 `0a271f7`。固定时间接触评分独立于实机驻留。空夹爪零负载回归验证实际闭爪函数完成后抬升，切回核验时负载检查仍能取消抬升。两种预检通过，待受监护实机复测。

全量 441 项中有 11 项失败和 1 项报错，均在修改前的 `cf904f7` 归档对照中复现。归档缺少部分本地录帧，另有 1 项手眼验收失败与 3 项跳过。闭爪相关 4 项定向回归通过。

<a id="stack-static-calibration"></a>

### 2026-12-23 转运前静止校准

M2.1 抬升或持物单跑进入 M2.2 后，先在原位保持五轴并保留夹爪闭合目标。只接收保持写入确认后收到的同步 RGB-D，使用流的主机接收时间。同一帧绿块和持物蓝块通过相同时间戳配对，重复帧和蓝块缓存不计入校准。实时编码器仍有小幅回弹或漂移。窗口内关节角跨度超过 0.5° 或五轴速度范数达到 0.12 rad/s 时清窗重采。

默认用最近 5 s（原 2 s）内 8 帧有效绿块观测融合目标。蓝块使用同窗合格的 6-DoF 样本，底心偏移与旋转都转换到夹爪坐标系。选取相对初始中值底心偏差不超过 3 mm、旋转偏差不超过 5° 的样本，至少 5 帧且末帧有效并一致才写入校准。其余情况保持采样，10 s 到期明确返回校准超时及最后等待原因。固定绿块恢复分支沿用首次校准。放置法向上限保持 8°。

**21:18 实录修复（静止锁定跳过 `0.3 s` 计算帧龄截断）。** `/mnt/e/kaola-winter/task2-so101-runs/run-20261223-211734-K3Tdi7/` 在 M2.2 初始锁定阶段记录 30 帧（`t=42.479 → 50.187 s` 后手动中断），出现 `Waiting for fresh green observation` 与 `Collecting initial green and blue observations` 反复交替。M2.1 阶段 Gemini 稳定 30 Hz（`gemini_age_s` 中位 `38.4 ms`、最大 `62.9 ms`）；用 `015927` 真实保存帧逐段实测确认，开启 6-DoF（`estimate_tilt=True`）后蓝块拟合耗时由 `9.8~32.2 ms` 增至 `97.5~143.8 ms`（悬停姿 `133~173 ms`），叠加绿块、人手检测与取帧帧龄后单步 `0.19~0.38 s` 反复越过 `external_max_age_s=0.3 s`，导致 `observe()` 在 10 帧（`2, 7, 8, 11, 13, 18, 19, 23, 24, 27`）算完后返回 `None`、`id=15` 在 `step()` 校验时临界过期，且原 `_initial_lock` 一遇缺绿即 `frames.clear()` 清零重采。修复仅限 `LOCK_GREEN_TARGET` 且 `locked_green is None` 静止校准分支：① `_StackVision.observe()` 取帧口仍调 `get_latest_frame(max_age_s=external_max_age_s)` 确保拿活帧，但算完后与缓存复核不按 `0.3 s` 丢帧；② `M22StateMachine._fresh()`/`fresh_green()` 新增可选 `check_age: bool = True`，初始锁定对绿/蓝观测仅保留置信度、工作区、高度容差、同帧配对与时间戳单调校验（`update_hand` 保留帧龄检查）；③ `_initial_lock()` 缺绿/坏帧只跳过当前帧不再 `frames.clear()`（仍保留手臂移动与工作区不安全清窗）；④ `INITIAL_LOCK_WINDOW_S` 由 `2.0 s` 放宽至 `5.0 s`。运动闭环阶段（`TRACK_HOVER`、`GUARDED_DESCENT`、`RELEASE_AND_RETREAT` 等）完整保留 `0.3 s` 帧龄保护。新增回归 `test_initial_lock_ignores_compute_age_and_preserves_window_on_dropped_green`；验证 `test_m22_pbvs`、`test_pick_stack_handoff`、`test_task2_hardening` 共 `119/119` 通过（`106.8 s`）。尚未实机复测，下一步受监护运行 M2.2 复核锁定耗时与 `stack_blue_calibration`。

复用 `run-20261223-015927-PYWO45` 的前 8 张初始 RGB-D、日志关节角和交接偏航，按 `_StackVision` 与状态机重放。肩轴反馈跨度约 0.35°。满窗得到 5/8 蓝块样本，底心与旋转相对初始中值的最大偏差为 1.61 mm / 4.72°，估计吃深 14.98 mm、相对倾角 5.93°，生成转运计划。分别只保留末 1 / 2 / 3 / 5 帧蓝块均继续等待，真实吃深仍需独立测量。历史回放用于复核校准判据。另重放 `run-20261223-014839-jceYrD` 初始 8 帧，新版保持并等待一致拟合。实录随后开始转运，缺少补采所需的后续静止帧。保持确认前的旧帧排除由入口单测复核。下次受监护复测关注 `stack_blue_calibration` 中入选帧数及离散程度。

相关 7 项回归通过。两种 `--dry-run` 和静止目标 PBVS 8/8 通过。移绿块负例在基线与修改后均未通过几何验收。全量用例以发现测试加包路径补跑汇总，11 个失败和 1 个错误均与 `dbdf180` 基线一致，涉及 M2.1 抓取。未做实机复测。

**容差复核。** 基于 `task2@66b9076`，分别将 01:59 和 01:48 的初始 8 张已校正 RGB-D、日志关节角和交接姿态交给当前 `_StackVision`，复用 `calibrate_held_pose`，仅在临时离线进程内替换一致性容差。3 mm / 5° 时两组入选 5 / 4 帧，01:48 末帧旋转偏差 7.26°。收紧到 3 mm / 4° 后只有 4 / 2 帧。2 或 2.5 mm / 5° 均仍为 5 / 4 帧。放宽到 3 mm / 6° 或 7° 后为 6 / 4 帧，仍无法让 01:48 首窗通过。当前 5° 约束的是对齐方块 90° 对称分支之后的整体旋转离散度。放置 8° 上限约束蓝块法向与桌面法向的夹角。建议维持 3 mm / 5°，在多位置、不同腕角的实机关节保持期连续采样后复核。两组历史首窗只说明重复性及容差敏感性，不能估计相机或夹持几何的系统误差。运行参数未变。

<a id="m22-placement-tilt-011030"></a>

### 2026-12-24 M2.2 放置法向超限评估与 12° 门限

按组长要求，`PLACE_TILT_MAX_DEG` 从 8° 调至 12°，供转运候选筛选、触地预演及实机下探前重算、非柔顺模式开爪前的实测复核共用。5° 放置预警、最低底角净空、F5 安全范围及撤臂后的叠放验收门限继续生效。默认柔顺放置沿用触地规划的持物几何。下方 8° 结果为修改前的对照。

E 盘 `task2-so101-runs` 下的 `010920-VCNlbS`、`011030-k90VKG` 均完成 M2.1 抬升、持物核验与 RGB-D 恢复，分别在 `t=46.349 s`、`52.923 s` 从 `LOCK_GREEN_TARGET` 进入 `ABORTED`，没有发出转运指令。`221602-jy5aDO` 也记录同一报错，目标摆位不同。01:09 和 01:10 持物静止窗分别有 6/8、5/8 个蓝块内点，摘要里的 2.60°、11.94° 是相对于抓取时标称持物法向的偏差。8° 比较的是 IK 候选触地姿态下，蓝块法向相对基座 +Z 的夹角。

`_plan_transit` 在首轮候选筛选时拒绝超限姿态，完整路径预演和下降到 +8 mm 停稳后又各调用 `_plan_release` 复核触地姿态。只取消首筛时，预演仍会淘汰相同的超限姿态，运行可能改报 `No safe complete stack path`。若同时取消两处规划拒绝，默认 `soft_place.enabled=true` 的 +1.5 mm 下探、导向和松爪没有实测 6-DoF 法向复核。持物阶段仍检查关节范围和最低底角，确认全开后的直接撤离仍依赖预设让位及桌面净空。回 Home 后验收检查中心 ≤3 mm、偏航 ≤2°、层高和稳定性，可能报失败，此时已经松爪。40 mm 蓝块在约 10° 时底面最高角和最低角的高差按倾斜方向约为 7–10 mm，先落一角或一棱会改变落座和让位条件。

离线以 `task2@110c243` 和本机有效关节界限复算。用末 8 个绿块观测按正式融合方法重建目标，取 `pick_grip.post_close_deg`、`stack_start.grasp_yaw_deg` 和末次 `stack_sample.joint_deg` 建立 IK 起点，按 `stack_blue_calibration` 还原底心偏移、法向偏差幅值和当前偏航。日志无完整持物旋转及原帧，枚举法向偏差方向，用蓝块顶心对可能内点组合的中值残差选近似方向，再检测最近方向及两侧各 15°。01:10 目标约 `(278.92, −49.77, 39.16) mm`、`52.90°`。该轮三个近似持物姿态均复现超限。把规划上限临时设为 10°，完整路径 1/3；设为 12° 或移除上限，完整路径 3/3，选中倾角 9.63°–10.62°。只跳首筛时这三组所有可达候选仍被 8° 触地预演拒绝。01:09 的近似重建没有复现首筛报错，不能据此估计当轮实际最小触地倾角。

同一组三姿态使用旧 8° 上限，绿块 `X−10 mm` 单独调整有 2/3 组通过完整规划，结合 `yaw−15°`（俯视顺时针）后有 3/3 组通过，蓝块倾角 6.41°–6.76°。此对照只验证名义路径，未模拟舵机响应、松爪接触和落稳。

12° 代码落地后，01:10 的三组近似姿态均生成转运动作。Task 2 单测通过 446/446，含 11.9° 放行、12.1° 拒绝。全流程与单抓 `--dry-run` 通过。PBVS 离线仿真通过 6/9。`nudged_green_retreat` 在锁定后移动绿块，未触发回抬且相对对齐超限。`quantized_sts3215_zero_slip` 偏航 0.730°、`quantized_sts3215_tool_x_slip` 偏心 1.081 mm，分别超过各自仿真判据。仅将上限复原为 8° 重跑三组，终态、对齐结果及判定相同。尚未连接真机，待复测落座和撤臂后验收。

<a id="m22-retreat-202854"></a>

### 2026-12-24 20:28 缓降偏航超限与分段回抬停机

E 盘实录目录为 `/mnt/e/kaola-winter/task2-so101-runs/run-20261224-202854-LzaJws/`，对照 `task2@6652f76`。裸桌自检和固定指自检均通过。M2.1 抬起后完成交接，M2.2 静止持物校准有 6/8 帧入选，随后完成转运和悬停对准。拍号取 `motion.jsonl` 的 `stack_sample.sample_id`。

- **缓降**　第 45 拍横偏 3.108 mm 触发暂停，第 55 拍续降。第 65 拍偏航 −3.972° 再次暂停，F2/F3 仍跟随已有指令。按固定持物偏移复算，第 65–67 拍底心续沉约 2.72 mm。第 73–74 拍五轴反馈相同，Gemini 蓝块观测偏航由 28.352° 降至 24.228°，融合偏航误差由 −5.031° 变为 −7.989°，超过 6° 回抬线。触发拍横偏为 4.033 mm，低于 6 mm。绿块已锁定，本轮仅有末帧叠图和开机平面数据。偏航变化仍需同步 RGB-D 原帧判别。
- **流式回抬**　第 74 拍起尝试量化，上一条缓降指令的 F3 为 8.79°，实测 11.253°。相邻指令最多变 0.85°，量化候选同时受垂直通道限制。日志中的拒绝候选 F3 为 9.58°，用固定持物偏移复算横移约 5.03 mm。首条回抬指令没有写入，随后保夹保持并等待反馈停稳。
- **分段回抬**　第 81 拍发出分段动作，起点检查通过。第一段已写入 3 个量化点，进入停稳复核时报 `Retreat would leave the vertical clearance channel`。第 3 步写入前 F3 已由 11.60° 漂到 11.78°，F4 仍是 84.35°，最后写入的 F3/F4 目标为 10.99°/84.97°。停稳循环先对新反馈调用通道检查，再记停稳日志，所以最终触发帧的关节值缺失。日志确认保夹冻结，尚未到柔顺放置或开爪。

离线以 `pick_grip.post_close_deg`、`stack_start.grasp_yaw_deg` 和静止校准偏移复算底心。分段通道轴线近似取第 78 拍反馈的底心 XY。段内第 3 步的反馈和写入目标分别约距轴线 0.87 mm 和 0.08 mm，连线通过原通道检查。相对该拍实测，若 F4–5 先到目标，横偏约 2.85 mm，若 F1–3 先到目标，约 1.98 mm。分段执行目前查同一步的联动插值，流式回抬才额外查两组关节先行。该对照表明分段预检可以通过而不同步响应仍可越界，实际哪组先到与超出的距离待核实。已有回抬与缓降专项 7/7 通过，本轮未修改控制。

后续回归应覆盖缓降转回抬时上一流式参考与实测已分离、分段末步关节先后响应两种情况，并记录回抬轴线和首次拒绝时的实测底心。偏航复核需随整轮保存同步原帧，结合蓝块可见边、深度残差和曝光时刻关节角检查。

<a id="m22-retreat-alignment"></a>

### 2026-12-24 M2.2 持物回抬 2 mm 或持续纠偏

仅在持物 `RETREAT_HOVER` 应用。以回抬轴线为圆心，蓝块底心偏轴 ≤2 mm 时通过横向检查。2–6 mm 范围内要求比定轴时更接近锁定绿块顶心，且每段持续靠近或保持 XY。用线段终点处的偏差向量与该段位移做点积，正值表示已经开始远离，拒绝越过最近点的动作。无有效绿块时只允许 2 mm 内移动。6 mm 是本次选取的最大离轴半径，和缓降相对绿块的 6 mm 回抬触发线独立。首次写入前仍支持原有高位下垂重定轴，进入执行后固定轴线。保留名义底心单调上升、最低底角净空及原有指令限步。

流式 PBVS 与分段规划共用 `check_retreat_channel`，按最大轴跨度每 0.35° 细分。两种执行路径每次下发前按本拍实测角与候选刻度检查 F1–3 或 F4–5 先到位的横偏、纠偏方向和底角净空。分段起步的 0.10° / 0.30 mm 稳定性复核独立生效。通道外的流式控制以绿块为纠偏目标，缩步时可保持腕部。分段回退在通道外固定 F4/F5，由前三轴求底心 XY 和最低底角 Z，沿绿块方向分配剩余横移余量。超过上限、偏差反增或无可行解时仍可停机。

**接口**　`StateAction.retreat_green_xy_mm` 和 `check_retreat_channel` 的可选 `green_xy_mm` 均为 base 系二维毫米坐标，缺省只用基础半径。`move_smooth_to` 新增可选 `path_guard(a,b)` 检查整段路径和 `feedback_guard(actual)` 检查实测，参数均为五轴角度（°）。省略时沿用原 `step_guard` 路径检查。回抬量化及停稳仍逐步检查，只有实测可推进纠偏历史。接口不增加时间戳。仿真树如需复用可按默认参数调用。

**20:28 离线对照**　沿用[实录](#m22-retreat-202854)的固定持物偏移和[纠偏评估](#m22-retreat-alignment-review)的绿块中值。按 360/4095° 每格，F1、F2、F4、F5 用半格、F3 用整格。第 74 拍起到被拒候选的 60% 位置偏轴约 3.04 mm，沿途更接近绿块，几何检查通过。完整候选偏轴 5.03 mm 且末段远离，上一条流式指令限步下首拍仍无解。输入第 75–81 拍的反馈再切分段，第一段第三步原指令因腕部先行被拒。用该步实测、前一步写入值、原目标及 0.55° 限步重算相邻刻度，可选 F4 保持 84.35° 的替代指令，估计偏轴 1.98 mm。该数值为指令端点估计。

**通道外续升**　将第 74 拍与被拒候选按 40%、50%、60% 插值并量化，构造 2.14、2.65、2.92 mm 偏轴起姿。原先只改判据时分段微调在腕部停滞，改用固定腕部求解后，三组均经离线编码器执行返回 `LOCK_GREEN_TARGET`。此对照未复现夹内滑动、载荷下的逐轴滞后或实际触发时的融合偏移。[受监护复测](Task2实机调试与协作学习手册.md#m22-retreat-feedback)仍待完成。

**离线验证**　`unittest` 发现后按 ID 分 10 组运行，Task 2 单测 457/457，全流程和单抓 `--dry-run` 均通过。逐场景运行 `test_task2_pbvs_sim_offline` 通过 6/9，9 组均到 DONE，净空和下降步速违规均为 0。人手入侵回抬和量化执行器回抬均通过。未达标的三组与之前一致，锁定后移动绿块偏心 8.525 mm、无滑移量化偏航 0.730°、工具 X 滑移量化偏心 1.081 mm。

<a id="m22-retreat-alignment-review"></a>

### 2026-12-24 回抬时允许向绿块纠偏的评估

评估“距回抬轴线 ≤1.5 mm 或蓝块底心更接近锁定绿块中心”。复用 [20:28 实录](#m22-retreat-202854) 的固定持物偏移，取锁定前末 8 个有效绿块顶心 XY 中值 (274.615, 2.780) mm。用 `forward_tcp` 对第 74 拍反馈到日志拒绝候选的关节角做 101 点等距插值。距绿块的水平距离起点约 4.38 mm，路径约 67% 处最小 2.78 mm，末端 3.23 mm，距回抬轴线 5.03 mm。终点比起点近，末段却已偏远。该对照使用固定偏移，实机融合起点为 4.033 mm，缺少当拍融合位置向量，无法据此确定实机放行结果。

分段第 3 步按相同偏移复算，肩肘组先到目标时偏轴 1.98 mm，距绿块由 5.91 降到 3.60 mm。腕部组先到目标时偏轴 2.85 mm，距绿块增至 7.71 mm，底心下降约 0.46 mm。由此可见，允许纠偏可容纳一部分超过 1.5 mm 的有利运动，仍需检查反向响应。建议将 1.5 mm 作为候选基础半径，通道外仅在目标可靠且沿途持续靠近时允许有界纠偏，净空和上升约束独立生效。仅作离线评估，待记录融合底心和逐步反馈核验。

<a id="m22-descent-pause"></a>

### 2026-12-24 M2.2 缓降暂停与续降

[02:13 实录](#m22-retreat-021359)在第 46 拍暂停后仍追赶低目标。现在横偏超过 3 mm 或偏航超过 3° 时，记录当拍持物偏移和底心高度，后续用同一偏移计算反馈高度变化，避免将视觉偏置的更新当成升降。暂停时保留实时视觉 XY、偏航修正及总线 `z_dir="hold"`，不追赶旧俯角和低高度。PBVS 的可选参数 `pause_descent=True` 清除下降前馈、负高度误差及上拍速度影响。超前多步时以底心雅可比估算各轴升降贡献，先收回下压量，保留必要的上抬分量。进入暂停跟随范围后，下压方向和非承重轴参考领先量限制为 0.85°。F2/F3 负向最多保留 1.70° 承重余量，各轴每拍步长上限仍为 0.85°。总线独立限制相邻指令与反馈差，保留底角净空检查。该制动受相邻步长和实际负载限制，不能保证瞬时停住。

恢复需 XY 和偏航同时回到 3 mm、3° 内，五轴角速度范数低于 0.12 rad/s，反馈与未加前馈参考差在上述分方向范围内。至少 3 个不同曝光的样本覆盖 0.12 s，间隔不超过 0.15 s，固定偏移复算的底心高度跨度 ≤0.40 mm。重复图像不计入，丢蓝或深度保护等待清窗。恢复时从当前最低底角净空接续，按原 18 mm/s 更新。6 mm 或 6° 超限仍立即回抬。上述稳定窗口为离线初值。

**离线复算**　沿用下节的持物偏移、格点和第 45 拍末次目标及下发角。固定输入第 46–49 拍反馈，将日志横偏沿 +X 构造并保留各拍相对偏航，目标净空初值 16.34 mm。新控制器第 46 拍名义底心相对反馈的 Z 差约 0 mm，后续三拍为正。含承重前馈的 F3 下发角与同拍反馈差依次约 −2.99°、−2.02°、−1.67°、−1.14°。旧记录同期为 −3.87°、−4.48°、−4.49°、−4.49°。该对照未重建完整视觉和舵机响应，不能据此推断真实位移。

**负载回归**　初版对称收紧参考让 F3 无法克服 10 tick 静摩擦，在肩肘下垂 25/20 tick 的原回归中横偏升至 6.05 mm 触发回抬。改为只给 F2/F3 承重方向多留一步，原 `test_m22_stream_hold_preload_and_continuous_descent_reference_under_sag` 可进入放置，未改该用例。

**验证**　`test_m22_pbvs` 中的 `test_funnel_*`、`test_retreat_021359_*` 等两项 P0 及负载专项共 13/13。用 unittest 发现 Task 2 全部用例，按用例 ID 分 10 组运行，454/454 通过。两种 `--dry-run` 通过。运行 `python -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline --output /tmp/pbvs.json`，与 `task2@eef8149` 加载旧实现逐场景比较，9 组终态、对齐值和判定一致，净空及下降步速违规均为 0。仍有 3 组未通过，锁定后移绿块偏心 8.525 mm、无滑移量化偏航 0.730°、工具 X 滑移量化偏心 1.081 mm。未改仿真平台及偏航滤波。[实机复测](Task2实机调试与协作学习手册.md#m22-descent-pause)待完成。

<a id="m22-retreat-feedback"></a>

### 2026-12-24 M2.2 回抬反馈同步

针对 [02:13 实录](#m22-retreat-021359)，实机入口在回抬流式写成功后调用 `retreat_stream_written(now)`，参数为与状态机同源的单调时钟秒数。首条成功指令获得完整 0.5 s 响应窗，后续重复写入不续期，底心每上升 1 mm 仍重计。持续写入失败也可走分段回退。总超时不变。首次成功写入后固定回抬轴线，越出 1 mm 中止。流式 PBVS 与实际量化均额外核验肩肘组和腕部组分别先到位时的底心横偏。

分段前要求至少 3 个反馈覆盖 0.10 s，采样间隔不超过 0.15 s，关节跨度 ≤0.10°、底心三维包围盒对角线 ≤0.30 mm。停滞且未稳则保持。动作携带起始五轴角，`move_smooth_to` 新增可选 `start_pose_valid`，只在分段回抬首段启用，初读及首步守卫后均按实测角复核。通道内漂移冻结后交还状态机，越界冻结中止。原步长、底角与逐步通道检查保留。离线调用方不回报写入时沿用首拍计时。

复用下节持物偏移与编码器格点，取第 50 拍定轴，模拟流式拒绝后重置控制器，第 51 拍使用 15° 悬停候选及固定绿块近似值。旧指令的两组先行最大横偏 2.62 mm，新量化指令 0.66 mm，估计底心上升 0.67 mm。专项回归 8/8，含 `test_retreat_021359_*`、首次写入计时、首步前 6 tick 漂移、丢帧与原重力下垂案例。只验证两组不同步的端点和控制分支，未覆盖任意逐轴响应或实机负载。[复测流程](Task2实机调试与协作学习手册.md#m22-retreat-feedback)。

<a id="m22-retreat-021359"></a>

### 2026-12-24 02:13 缓降偏航超限与回抬起点漂移

实录 `/mnt/e/kaola-winter/task2-so101-runs/run-20261224-021359-1J7EO8/`，对照 `task2@a9d8481`。裸桌自检通过，M2.1 交接后 5/8 组完成持物校准，转运完成。以下编号均为 `motion.jsonl` 中的 `stack_sample.sample_id`。

- **缓降**　第 30 拍进入缓降。第 46 拍横偏 3.059 mm 超过漏斗暂停线。状态机停减目标净空并撤掉下降前馈，但仍计算高度反馈并累积关节参考。第 46–49 拍 F3 下发角与同拍反馈之差由 −3.87° 增至 −4.49°（含前馈），F4 从 84.176° 变到 85.143°。按固定持物偏移复算，第 46–50 拍底心仍下降约 2.81 mm。
- **触发回抬**　第 49–51 拍蓝块观测偏航 26.125° → 21.120° → 26.196°。第 49–50 拍 F5 均为 −50.505°，控制偏航误差 −3.954° → −6.932°，超过 6°，此时横偏 5.128 mm 仍小于 6 mm。按相邻拍时间差裁剪后积分，暂停时目标净空约 16.34 mm，尚未进入 12 mm 偏航锁定区。无逐帧 RGB-D 和独立真值，无法区分拟合波动与夹内转动。
- **回抬失败**　第 50 拍流式拒绝记录中的一个候选会使底心横移约 8.02 mm。第 51 拍在 `t=65.571 s` 成功发出一条回抬指令，约 0.20 s 后已切分段，0.5 s 停滞计时从第 50 拍开始，包含首次拒绝耗时。第 52 拍规划时 F4 为 86.286°，执行前已到 86.813°。按第 50 拍底心定轴，起点径向偏差从约 0.055 mm 增至 1.69 mm。按实时持物偏移上限 18 mm 乘两姿态旋转矩阵之差的谱范数，后一估计最多变化约 0.45 mm。`check_retreat_channel` 连起点一起检查，首步候选即使终点在通道内也会被拒。最终 `freeze` 已确认并保留夹爪目标，未执行放置。

**离线对照**　以 `pick_grip.post_close_deg` 和 `stack_start.grasp_yaw_deg` 建立 PBVS 控制器，将 `stack_blue_calibration.offset_delta_mm` 加到名义持物偏移，用 `forward_tcp` 复算。以离线 `EncoderBus` 的 360/4095° 为一格，按实录 F1、F2、F4、F5 半格及 F3 整格还原反馈。取末次 `smooth_start` 的 `origin[:5]` 作上一流式指令，`actual[:5]` 作反馈，`target[:5]` 作目标，调用 `move_smooth_to(fine=True, z_dir="auto")` 并挂原 1 mm 通道检查。复现 `no quantized bridge ... elbow_flex` 和相同首个拒绝候选。只将 F4 反馈换回第 52 拍的值，F3 仍为 18.90°、上条指令 18.11°，0.55° 限步下首段通过。该对照只验证首段量化和通道，未复现带载动力学或全部底角检查。相关偏航、漏斗、回抬和衔接测试 6/6 通过。

**当时建议**　回抬时区分未写入与已发出但反馈未稳，保留总超时，切分段前重新采样并用最新实测、上条指令和原通道预检首步。起点漂移时停止并复核，禁止无条件移动通道轴线。缓降暂停时限制参考领先量，保留承重前馈，以实测底心速度、关节跟随和对齐恢复作为续降条件。补记原始及融合偏航、图像时刻关节角、底心与通道偏差，先回放第 46–52 拍，再受监护带原帧复测。保留 6°、6 mm、1 mm 和步长约束。

<a id="m22-post-hover-rollback"></a>

### 2026-12-24 M2.2 悬停后执行保护回退

只回退 `110c243` 对 M2.2 悬停及后续步骤的执行保护增量。悬停和缓降流式指令、触地与回抬的名义预检及执行器持物检查，均恢复为按最大轴角跨度每 0.5° 细分的口径。柔顺下探的 1.5 mm 恢复通道沿用 `a23dd3e` 的最低底角判据。使能手部守卫时，柔顺下探和夹爪导向恢复通过 `_clear()` 的去重及驻留判定。柔顺放置的力矩恢复回到写入 `close_torque_limit`，不附加回读。异常退出仍尝试恢复力矩，清理阶段的恢复异常按父提交处理。

初始 `HOLD` 保预紧、转运起升抗重力前馈、转运的 3 mm 恢复范围及硬底线仍按 `110c243`，转运和 M2.1 继续采用含精确中点的细分。沿用多源运动学、固定指自检及 `45b1bae` 的 12° 门限。1 mm 回抬通道和 F5 制动逻辑属于现行状态机基线。

`test_m22_pbvs`、`test_pick_stack_handoff`、`test_task2_hardening`、`test_m21_plunge_feedback` 共 151 项通过，含转运短段中点对照。全流程与单抓 `--dry-run` 均通过。PBVS 仿真通过 6/9，与回退前的 9 组对照相比，各组终态、净空违规数、验收结果和最终对齐数值一致。未连接实机，待核验悬停、落座和退出。

<a id="m22-hover-roll-brake-013552"></a>

### 2026-12-24 01:35 M2.2 悬停制动与小步停滞

E 盘 `run-20261224-013552-tMiFs9` 中 M2.1 以 `0°` 入爪并完成抬升，M2.2 静止校准蓝块 5/8 帧入选，估计相对标称法向偏差 0.57°。`t=63.385 s` 转运完成，后续有 324 拍 `TRACK_HOVER` 流式目标。横偏范围 4.358–7.392 mm，中位数 6.440 mm，全部超过 2.5 mm 悬停门限。末帧横偏 6.438 mm、偏航误差 −3.827°、Z 误差 +4.584 mm。最初 `Waiting at hover for fresh vision and clear workspace` 后已持续收到蓝块观测并发送流式指令。直至 `t=82.924 s` 日志末尾均未进入缓降、回抬或松爪。最后一拍仍有流式写入，无 `error`、`ABORTED` 或验收条目，不能判定进程如何结束。

末段连续 319 拍的实测关节角相同，F5 为 −31.341°，距 −25° 线缆上限 6.341°。这 319 拍的 F5 规划目标均比实测更正向，符合 `roll_brake_deg=10` 的制动条件。五轴同倍率限速后，`pbvs_controller.solve` 在 `braked=true` 时从实测角积分该拍小步，随后覆盖参考角。固定反馈下，小步不能跨帧累加。日志中 F1 发出角相对实测差的中位数约 +0.09°，F5 约 +0.61°，均未产生持续反馈位移。持物反馈始终有效，末帧蓝块置信度 0.827。日志不足以单独量出舵机静摩擦或死区。

离线用 `task2@6a2e821` 的配置和编码器末帧构建固定反馈对照。绿块由末 8 个初始锁定样本融合，蓝块由末帧 `dxy_mm`、`dyaw_deg`、`dz_mm` 和原拟合 XY 方向近似重建，设步长 0.06 s、悬停俯角 15°。按正式 10° 制动区调用 `solve` 12 次，每拍均制动，F5 目标相对实测仅从 +0.600° 到 +0.634°。把制动区仅在诊断进程内设为 0.1°，同样固定编码器时参考可逐帧累积，第 12 拍 F5 目标差到 +4.50° 跟随上限。这里只隔离制动和参考重置机制，未验证舵机响应，也未改变实机设置。后续可对照 F5 余量更大的等价分支或在制动下保留受限参考。

<a id="m22-retreat-013020"></a>

### 2026-12-24 01:30 M2.2 缓降横偏与回抬通道拒绝

E 盘 `run-20261224-013020-rdlBYs` 对应本树 `task2@45b1bae` 的 12° 基线。M2.1 抬升和持物交接完成，蓝块静止校准 6/8 帧入选。预测放置法向 10.036° 发出 5° 预警后继续，三段转运完成。`t=67.373 s` 悬停停稳进入 `GUARDED_DESCENT`（横偏 0.245 mm）。样本 62（`68.879 s`）横偏升至 3.630 mm，超过 3 mm 漏斗暂停阈值，代码停止降低净空目标并将下降前馈置零。此时蓝块仍比目标高 10.468 mm，Z 反馈继续追赶原目标。样本 62 至 70 的实测关节角，按静止校准的底心偏移做 FK，底心下降约 9.21 mm。日志在样本 70 报横偏 6.722 mm，超过 6 mm 硬门限，偏航 1.98° 仍在 6° 范围内。绿块在窗后沿用锁定位置，本轮没有保存 RGB-D 原帧，无法单凭现有日志拆分蓝块刚体偏移、视觉估计偏差和实际关节跟随的贡献。

`t=69.440 s` 切到 `RETREAT_HOVER`，流式量化尝试无法通过底心单调上升且留在半径 1 mm 通道内的约束。以 `pick_grip.post_close_deg`、交接偏航和 `stack_blue_calibration.offset_delta_mm` 重建底心偏移，取样本 70 的实测角和拒绝记录里的 `decoded` 候选做 `forward_tcp` 差分。该候选会使底心上升约 7.58 mm，同时横移约 7.33 mm。即使计入未记录的实时持物偏移，按 18 mm 配置上限估算，候选位移的 XY 差异也只在 0.80 mm 内。流式停滞后 `t=70.912 s` 已生成分段爬升计划，此时相对样本 70 的实测角对应底心又下沉约 1.10 mm。`t=71.181 s` 在下一条 `smooth_start` 之前再次因 `Retreat would leave the vertical clearance channel` 停止。日志无分段目标和执行前最新反馈，无法分辨这次预检先撞到横移约束还是单调上升约束。

两次回抬尝试时 F6 均为 1812 tick，`holding=true`。本轮未进入 `RELEASE_AND_RETREAT`，无松爪或叠放验收。继续排查时可用该段实录回放核对漏斗暂停的高度反馈及上一条缓降指令到回抬的衔接，补记回抬预检的起点、目标和拒绝分量。实机控制未改。

<a id="stack-complete-path"></a>

### 2026-12-23 M2.2 完整路径择优

**决策与实现。** 基于 `task2@8c3e473`。原规划在检查悬停前先截取最小蓝块倾角 +0.5° 以内的候选，首个悬停可达分支转运失败也会中止。现在按配置枚举放置俯角和四个对称偏航，保留 F5 −150° 至 −25° 与蓝块法向 8° 硬上限。用同一持物变换检查触地、撤离及回家，柔顺分支按全开后的水平让位和上抬 12 mm 预演，现场仍从实际位置逐段重算。对候选检查悬停、缓降平滑俯角曲线的 1/4、1/2、3/4 和端点、相邻段净空及起升横移路径。任一环节不可行就换候选，选定后才写入执行状态。回抬恢复时只允许当前偏航附近的分支，避免低位切换 90°。联动预检沿用选定分支。

**排序。** 沿悬停至触地各规划点计算 F4/F5 最小双向余量。优先 F5 余量 ≥0.1° 的完整路径，同组内只在最佳可行蓝块倾角 +0.5° 内比较 F4 是否贴限（同为 0.1°）、腕部 PCB 朝向、F5 制动区余量和转运五轴累计绝对角位移。0.1° 沿用控制器贴限判断，仅作排序。PCB 朝向是遮挡代理量。初版按连续 F4 余量排序，01:59 摆位为多约 0.07° 余量选中 20° 悬停，带响应转运报 1.694° 超出 0.55°。改用贴限判断后选回 15°，未放宽步长。

**离线复现。** 沿用[中断排查](#m22-stop-review)的两种持物模型与 108 个目标组合，本机诊断目录 `outputs/task2-so101-runs/review-015927-a62ab2a/complete-path/`。在原诊断临时目录中放入该目录的 `grid.py`、`dyn.py` 和上一轮 `sweep.jsonl`，按上轮 README 生成本轮校准窗缓存后，从仓库根目录用同一 Python 环境运行。仿真树 `0a271f7` 仅复用五轴响应。与上轮记录比较，标称 51→53/54、实录估计 42→42/54，其余 13 组仍触发倾角上限。三组带响应对照采用理想视觉与空臂响应外推，不含自由块接触、真实落稳和回家后验收。

| 绿块 XY（mm）、偏航 | 选定偏航 | 预计蓝块倾角 | 带响应回放 |
| --- | --- | --- | --- |
| 01:59 实录估计 (257.036, −20.589)、33.743° | 33.743° | 6.09° | 完成回家 |
| 标称 (257, −21)、60° | −30° | 7.37° | 原悬停拒绝，现完成回家 |
| 标称 (280, 35)、75° | −15° | 7.13° | 原悬停拒绝，现至 `M2.2 soft_plunge` 仍报 `No adjacent tick goal satisfies pose and step limits` |

**回归。** `test_m22_pbvs`、`test_pick_stack_handoff`、`test_task2_hardening` 共 114 项通过，两种 `--dry-run` 和原 8 组静止目标 PBVS 仿真通过。下一步分解第二反例的量化拒因，验证低位预紧与净空，受监护复测规划时延和实际释放。未连接硬件。

<a id="soft-direct-lift"></a>

### 2026-12-23 柔顺放置后直接抬升

按组长要求替代下方历史同步上升方案。默认 SOFT_PLACE 的 `_plan_release` 只规划到触地，`StateAction.retreat_deg` 为空。执行器确认 F6 在 `open_tick ±15` tick 内（沿用初始化开度容差）后才让位。`soft_open_goal` 用实测五轴角（度）求下一条指令，按空爪 TCP 沿工具 +X 的水平投影等高让位 4 mm，停稳后再从实测点竖直抬高 12 mm，随后直接回 Home。固定 F5，允许 F4 随动。位置目标误差上限 0.5 mm 仅用于 IK。开爪至全开确认期间检查叠块包络，水平让位、上抬和回家不检查叠块，仍检查桌面、关节限位、外置流和设备状态。非柔顺旧模式保留原规划及旧配置项 `retreat_offset_lift_mm`。仿真树未改动。

离线以 `5f94c24` 为修改前基线。用 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.run_task2_pick_stack --dry-run`，单抓追加 `--pick-only`。本树 `test_task2_pbvs_sim_offline` 的 8 个静止目标场景通过。按下节本地诊断先运行 `diagnose.py` 再运行 `center.py`，仿真树 `0a271f7` 空臂响应外推，01:59 精确摆位在 11.63 s 的 `jaw_offset` 仍报无合法 tick，未到上抬。仅调整水平步长或延续预紧也未解决。此为 `ebbc63c` 历史结果。

**12 月 23 日全开后取消水平让位的叠块检查。** 保留全开反馈门限和非柔顺分支。上述 `center.py` 首组使用默认控制，在同一位置完成回家。模拟反馈让位 XY 4.34 mm、Z −0.83 mm，随后抬升 11.67 mm。MuJoCo 3.3.7 独立几何复核取 `jaw_offset / lift_12mm / return_home` 三段 243 次五轴反馈，用 `set_arm` 和配置开度，假设两块同心同向，蓝绿中心高度为锁定顶高 ±20 mm。双指至蓝块最小距离分别 4.64 / 7.66 / 12.25 mm。只验证采样姿态，未模拟实际落稳偏移或连续接触。相关单测 111/111，静止场景 8/8，完整离线预检通过。下一步按[实机手册](Task2实机调试与协作学习手册.md#soft-direct-lift)监护验证。

**21:30 实录修复（`M2.2 soft_plunge` 抗重力前馈、`F3` 滞后同步与微越界防死锁）。** `/mnt/e/kaola-winter/task2-so101-runs/run-20261223-213038-r6GhzF/` 中 `c869f9d` 的初始 8 帧锁定一次通过（`n=5/8`, `depth=9.3 mm`, `tilt=8.69°`, `spread=1.9 mm / 4.65°`），`GUARDED_DESCENT` 到位 `dxy=0.262 mm`、`dyaw=0.575°`、`dz=0.03 mm`。随后 `M2.2 soft_plunge`（`steps=28`, `z_dir=None`, `ff=0`）在第 24/28 步报 `No adjacent tick goal satisfies pose and step limits` 未进入开爪/撤爪：从实测雅可比与全程误差看，`F3` 减小为抗重力抬升（稳态起动门限约 `2.5°~3.5°`），而 `soft_plunge` 目标仅要求 `F3: 3.87° → 2.27°`（`-1.60°`）且刚从顺重力换向、无前馈，导致 `F3` 全程停在 `3.87°`；与此同时 `F2` 从 `-2.68°` 预紧释放后顺重力下压至 `3.03°`（每步 `+0.35~0.44°`），实测 TCP 已低于目标 `0.79 mm`，再推进 2 tick 即跌破 `floor=top+0.5 mm`，而 `check_carried_cube_clearance` 将起点 `actual_q` 纳入检查，导致原地 `actual_tick` 也被全部拒掉。修复：① `M2.2 soft_plunge` 改为 `z_dir="auto", blend_preload=True, sync_elbow_lag_deg=1.0`（复算本次姿态 `nominal_ff=[0, -0.44, -2.25, 0, 0]°`，从实测起步平滑过渡预紧，并在 `F3` 抗重力滞后 `>1.0°` 时暂缓 `F2` 下压且持续拉升 `F3` 前馈，上限 `1.0 s`）；② `_carried_guard(..., soft_recovery_margin_mm=1.5)` 仅用于 `M2.2 soft_plunge`，当实测微压底线 `≤1.5 mm` 时允许原地保持或向上回抬（严格保留 `check_step_safety` 与禁进一步下压），常规运动与 `open_gripper` 的 `extraction_guard` 保持不变；③ `_quantized_goal()` 报错保留原前缀并打印空候选轴参数或首个 `step_guard` 拒因。新增回归 `test_soft_plunge_auto_ff_sync_and_micro_dip_recovery`；`test_m22_pbvs`、`test_pick_stack_handoff`、`test_task2_hardening`、`test_servo_gravity_trim` 共 `157/157` 通过（含定向复测 `sync_write` 粘滞用例），`--dry-run` 通过。*(本轮 Codex `accept_report` 3 分钟超时，由 Antigravity 依据完整 `git diff` 完成自审并修复注释措辞。)* 待受监护实机复测确认完整放块、开爪与撤离回 Home。

<a id="m22-stop-review"></a>

### 2026-12-23 联动中断排查与方案对照

**实录边界。** `run-20261223-015927-PYWO45` 开始于 `b01d444` 提交之后、`a62ab2a` 之前，运行时是否另有未提交差异未知。E 盘 `104824` 只有离线预检。01:59 这轮闭爪 1813 tick、负载 96，双机差 2.228 mm，已持物转运。末条完整记录在 61.017 s 的 `stack_sample 86`，78 条悬停均为流式指令，尾随 2,920 个 NUL，未见中止、释放或验收事件。547 份 Gemini 文件中 278 份为空，悬停仅前 31 份有数据。不能判定断电、人工停止或软件异常。建议每次换态和异常时刷新日志，识别并报告残尾及空帧，保留原件。按相邻采样时间近似关节速度，用旧版 XY / 偏航 / Z / 速度判据复算，最长连续 0.195 s，未满 0.7 s。新版目标高度和控制已变，不能把旧轨迹直接当新版结果。

**当前入口重放。** 用 `pick_grip.post_close_deg`、交接偏航 65.642°、已校正 NPZ、对应 `joint_deg` 近似曝光姿态，按 `_StackVision` 和 `step` 重放锁定 8 帧。绿块 (257.036, −20.589, 37.948) mm、33.743°，蓝块估计吃深 15.60 mm、相对倾角 7.09°，后续 31 帧蓝块均可用。下节 11.68 mm 来自悬停前 8 帧，取窗不同。两者均无独立吃深真值。仅保留锁定窗最后 1 / 2 / 3 / 8 帧蓝块，绿块保持 8 帧，得到转运 / 倾角超限 / 倾角超限 / 转运。蓝块校准可只用 1 帧，且绿块缺测清窗时未同步清蓝窗。建议只累计同窗独立有效帧，样本不足或倾角离散时先保持高位补采，有限重试后明确报错。保留 8° 硬上限。

**M2.1 与转运。** `task2@a62ab2a` 只读加载 `codex/task2-sim@0a271f7` 的五轴响应和 MuJoCo 3.3.7 P2，未使用仿真树有改动的两份遮挡脚本。根目录用 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick --sim-root ../kaola-winter-task2-sim --near-grid --linked --green-pose 257 -21 37.95 33 --jobs 8 --close-s 0.85 0.9 0.925 0.95`，本次两批各跑两档。48 组控制均完成。独立自由块严格接触分别通过 18 / 34 / 41 / 48 组。0.85 s 有 30 组超模型标定范围，28 组起升双指接触不连续，最长间断 3 ms，6 组越出持物 tick 窗，原因重叠。各档不等同实机失败率。实录闭爪末拍 0.906 s，四拍确认跨度约 75 ms。将清除尾部 NUL 的日志副本替换 `--near-grid`，加 `--from-plunge --response-sweep`，10 组控制和转运几何均通过，0.85 / 0.95 s 接触为 4 / 10 与 10 / 10。建议比较稳定负载连续驻留与当前从目标发出计时的区别。P2 仅回放到起升，F6 控制反馈为桩值，网格接触绿块另置远处。

- 48 组只对指定绿块查转运几何，通过 42 组。X=190、Y=−40 / 20 mm、偏航 0 / 38 / 78° 均在原地抬高的 IK 失败。仅为转运补 30°、35° 选项可恢复 3+2 组，(190,20,38°) 仍拒绝。建议独立配置抬升候选并在抓前预检，保持放置倾角和净空不变，另验持物滑移与完整路径。
- 固定第 8 帧起姿，绿块 X=220 / 257 / 280、Y=−70 / −21 / 35 mm，偏航 0 / 15 / 33.74 / 45 / 60 / 75°，分别用交接标称和初始 8 帧估计。转运及名义 +8 mm 起步释放规划通过 51/54、42/54。共 13 组触发 8° 上限。另 2 组标称姿态报 `No reachable hover tilt`，(257,−21,60°) 和 (280,35,75°) 放宽候选搜索至全部合规解，采用 5° 工具俯角、−30° / −15° 分支，放置倾角 7.37° / 7.13° 均可规划。建议将最优 +0.5° 分组作为排序，失败回溯其他合规完整路径。

**M2.2 执行器压力对照。** 本地诊断调用 `_run_stack`，从第 8 帧关节角与起升末指令出发，沿用上述两种刚性夹持，X 三档、Y=−21 / −70、偏航 0 / 33.74 / 60°。理想 30 Hz 位姿、整数 tick、模拟持物，检查至 DONE 回家，跳过回家后验收。即时反馈完成 19/36。用仿真树空臂 `EncoderPlant` 标称响应外推带载，完成 8/36，7 组规划拒绝、1 组转运量化失败、3 组悬停超时、17 组在释放与撤离阶段被拦（11 组无合法 tick、6 组持物底角净空）。该组不含自由块接触，不代表真机成功率。

1. 另按实录精确绿块坐标与 8 帧夹持模型，12.62 s 撤爪时 `check_empty_retreat_step` 算得起点 56.408 mm，低于规划底线 56.413 mm。检查包含起点，全部候选被拒，外层只报 `No adjacent tick goal satisfies pose and step limits`。差值小于模型可确证的物理精度。建议先记录阶段、首个拒因、实测和计划净空。在 +8 mm 仍持紧时预演量化、下垂和撤离余量，不足则高位重规划。已越界时保持冻结。仅给 `M2.2 soft_plunge` 试用 `blend_preload=True, z_dir="keep"` 平滑保留五轴预紧，精确摆位 21.29 s 回家，36 组完成 8→13，原通过组无退化，仍有 12 组释放与撤离量化拒绝。不可据此直接上机。
2. 三组悬停超时位于 (257,−70,33.74°)、(220,−70,33.74°) 的实录夹持模型和 (280,−21,60°) 标称模型。末帧 XY 2.887 / 2.741 / 3.079 mm，超过 2.5 mm，F5 进入距上限 10° 制动区，前 320 拍中末 100 拍五轴反馈不动。仅在工作区余量充分、腕轴制动时保留 F1–F4 累积参考，F5 仍按反馈限速，三组分别 29 / 27 / 79 拍悬停后进入缓降，320 拍内均未完成。建议优先选择 F5 余量更大的分支，增加停滞诊断和有限次高位重规划，暂不改稳定窗和总超时。

**独立回归与后续。** `test_m22_pbvs`、`test_pick_stack_handoff`、`test_task2_hardening` 共 110 项通过。当前树 `test_task2_pbvs_sim_offline` 静止目标 8/8，移绿块负例回家但偏心 8.56 mm、偏航 7.06°，整套退出 1。绿块固定假设须在现场保证。仿真树单独运行 `replay_mujoco_stack --suite --jobs 5 --output <临时路径>` 退出 0，旧路径 0/36 全项通过，35 组几何不合格，默认触地至落稳偏心 1.91→5.76 mm。此项没有运行新两步柔顺释放。当前抬升视觉复核和人手守卫配置均关闭。下一步先验证同窗校准、候选回溯、释放前净空和停滞恢复，再做受监护的分段实机验证，采集松爪、底块移动和回家后独立验收。未修改控制、配置或仿真树。本机对照数据保存在 `outputs/task2-so101-runs/review-015927-a62ab2a/`，不纳入 Git。

<a id="m22-pbvs-soft-place"></a>

### 2026-12-23 M2.2 +8 mm 漏斗 PBVS 精修、写死绿块与两步柔顺 SOFT_PLACE

**背景与诊断（基于 `run-20261223-015927-PYWO45` 与 MuJoCo 全工作区可见性扫参）**
- 实录 `015927` `TRACK_HOVER` 暴露 4 项根因：① 浅抓后 `core/kinematics.py` 固定指遮罩在 `Z∈[-22.1, -9.6]` 出现 `12.5 mm` 缺口，导致蓝指漏入蓝块轮廓诱发 `F5 ±10°` 振荡；② 腕部相机 PCB 外角轻微漏出导致 `rmse` 尖峰误拒；③ `_StackVision.observe` 锁定绿块后仍每帧跑绿块 3D 拟合，把整循环拉慢至 `95.1 ms`（~10.5 Hz）；④ 实抓吃深 `11.7–14.9 mm` 且自带 `5.6°–11.8°` 倾角，未校准 4-DoF 引入 `1.5–3.1 mm` 系统 XY 偏差。
- 全工作区 7 摆位 × 6 偏航 × 全合法 `F5` 分支 × 7 高度（`+20 → +2 mm`）MuJoCo 网格遮挡扫参确认：**`+8 mm`** 是浅抓下可稳定维持高可见度（`PASS 98.2%`、`XY p95 0.93 mm`、`Z p95 0.66 mm`）且开环下探关节行程极小（中位 `|Δq| = 2.38°`）的最优 PBVS 终修停稳高度，而 `+2 mm` 存在 PCB 遮挡悬崖。

**定版实现**
1. **FK 视觉遮罩补全（`core/kinematics.py`）**：固定指 `tip` 纳入全 Z 范围且 `X > cube_x_max + 1.0` 的全部点消除中段缺口；新增 `+1.5 mm` 视觉余量 `fk_housing` 统一用于开/闭爪视觉遮罩（物理桌面碰撞包络 `_envelope_tool_mm` 保持原始 CAD 尺寸不变）。
2. **8 帧静态 6-DoF 一次校准 + 绿块彻底写死（`control/pbvs_controller.py`、`control/m22_state_machine.py`、`scripts/run_task2_pick_stack.py`）**：
   - `LOCK_GREEN_TARGET` 收集 8 帧融合锁定 `locked_green` 后，`_StackVision.observe`（含同时间戳缓存分支）全程不再执行任何绿块分割与 3D 拟合，状态机也不再依赖实时绿块观测（撤臂回 `home_deg` 后的 10 帧叠放验收仍由 `verify_stacked_cubes_rgbd` 独立执行）。
   - 锁定 8 帧期间自动开启 `estimate_tilt=True` 收集蓝块样本，调用 `controller.calibrate_held_pose()` 一次性锁定工具系真实倾角 `nominal_rotation_tool`、实际吃深 `nominal_bottom_offset_tool_mm` 与偏航，随后全程切回快速 4-DoF 跟踪；控制与 IK 统一改用 3D 一致偏航投影 `_nominal_cube_yaw` / `tool_yaw_for_cube_yaw`。
3. **+8 mm 漏斗 PBVS 与抗振荡（`control/pbvs_controller.py`、`control/m22_state_machine.py`、`config/task2.json`）**：
   - `_plan_transit` 在最优放置倾角 `0.5°` 内优先选取让腕部 PCB（`+Y_tool`）背离 Gemini 305 的 `F5` 90° 分支，并开环直落至 `+32 mm` 悬停入口（`hover_clearance_mm=32.0`）。
   - `GUARDED_DESCENT` 引入漏斗暂缓降 Z（`funnel_pause_xy_mm=3.0`、`funnel_pause_yaw_deg=3.0`）、短丢蓝 `descent_lost_grace_s=0.25 s`、`≤12 mm` 锁偏航（在 `step()` 调用 `observe_blue` 之前生效）、深度残差 `max_surface_residual_mm=2.2 mm` 与遮挡 `>15°` 偏航跳变门控，并修复 `pbvs_controller.solve()` 静摩擦下 `F4` 顶限 `90°` 的限位反复抖动。
4. **两步柔顺 `SOFT_PLACE` 与固定指让位撤离（`core/servo_bus.py`、`scripts/run_task2_pick_stack.py`、`control/m22_state_machine.py`、`config/loader.py`）**：
   - 新增 `m22_stack.soft_place`（默认 `enabled=true`、`preload_offset_ticks=8`、`torque_limit=95`、`guide_delta_ticks=15`、`guide_dwell_s=0.18`、`retreat_fixed_jaw_offset_mm=4.0`、`retreat_offset_lift_mm=6.0`），并在 `loader.py` 严格校验参数上界（`torque_limit ≤ close_torque_limit`）与未知键。
   - 步骤 1（`prepare_soft_place_gripper` + `M2.2 soft_plunge`）：卸除多余弹性预紧并降力矩后沿锁定 XY 垂直下探至 `+1.5 mm`，豁免持物负载锁与低位蓝块视觉否决，保留臂轴健康、外置 RGB-D 流在线核验与写前帧龄检查；若下探前/途中中断，原地冻结中止（不带松弛夹持上抬）并**在全路径 `except`/`finally` 自动恢复 `close_torque_limit=220`**。
   - 步骤 2（`soft_guide_release_gripper` + `restore_gripper_torque_limit` + `open_gripper`）：到位后增 `+15 tick` 形成约 `1.5–2 mm` 导向窄槽驻留 `0.18 s`（校验实测 tick 未卡死），再恢复满力矩平滑张开至 `open_tick=2150`（确认离开 `holding_tick_range`）。
   - 空爪撤离（`_plan_release`）：锁定 `tool_yaw`（`fixed_yaw=True`），先沿 `+X_tool`（背离固定指侧）水平让位 `4.0 mm` 同时上升 `6.0 mm`，再垂直抽离并回 `home_deg`。

**独立对抗审查与离线验证**
- **Codex 独立只读审查（`gpt-6.2-sol xhigh`，1 轮）**：识别出 5 项高风险/边界缺陷并已全部在本地修复并补入 7 项故障注入单测（`test_soft_place_fault_injection_restores_torque_and_enforces_freshness`）：① 预载失败或下探中断时未恢复 `Torque_Limit`；② 降力矩写入后缺二次帧龄核验与导向卡死校验；③ 默认 `SOFT_PLACE` 跳过流在线检查；④ 越过 `12 mm` 首帧在锁偏航前已执行 `observe_blue`；⑤ 同帧缓存返回锁定前 `green` 及 `loader.py` 未按 `close_torque_limit` 校验上界/未知键。
- **离线结果（无真机运动）**：
  - `015927` 实录 `TRACK_HOVER` 原图回放：前 8 帧 6-DoF 校准出 `depth=11.68 mm, tilt=8.05°, yaw_off=-4.01°`；后续 23 帧 4-DoF 追踪 `rmse_med = 0.73 px`（原 `3.31 px`）、`iou_med = 0.958`（原 `0.851`）、单帧视觉中位耗时 `29.9 ms`（原 `95.1 ms`）。
  - 单测：`test_m22_pbvs` **93/93**、`test_task2_hardening` **8/8**、`test_pick_stack_handoff` **9/9** 全过；`--dry-run` 与 `--dry-run --pick-only` 全过。
  - 离线 PBVS 仿真（`test_task2_pbvs_sim_offline.py` 8 组静止绿块场景，移除 `SOFT_PLACE` 写监控豁免）：`static_aligned`（`0.13 mm / 0.09°`）、`full_m21_to_m22_vertical_grasp`（`0.06 mm / 0.33°`）、`hand_intrusion_retreat`（`0.04 mm / 0.01°`）、`realistic_grasp_flexure`（`0.09 mm / 0.22°`）、`far_workspace_tilt_fallback`（`0.05 mm / 0.17°`）、`quantized_sts3215_zero_slip`（`0.08 mm / 0.47°`）、`quantized_sts3215_tool_x_slip`（`0.15 mm / 0.04°`）、`production_executor_quantized`（`0.14 mm / 0.01°`）**8/8 全过，零安全/写时效违规**。
- **共用接口变更（供 `codex/task2-sim` 同步参考）**：`task2.json` 新增 `m22_stack.pbvs.{yaw_lock_clearance_mm,max_surface_residual_mm}`、`m22_stack.state_machine.{hover_align_xy_mm,hover_align_yaw_deg,funnel_pause_xy_mm,funnel_pause_yaw_deg,descent_lost_grace_s}` 与 `m22_stack.soft_place.*`（旧配置缺省均自动回退默认值）；`SO101ServoBus` 新增 `prepare_soft_place_gripper`、`soft_guide_release_gripper`、`restore_gripper_torque_limit`；`SO101Kinematics.topdown_ik` 新增可选 `fixed_yaw=False`；`motion.jsonl` 新增 `stack_blue_calibration`、`stack_soft_place_unload`、`stack_soft_place_guide` 事件。未修改 `codex/task2-sim` 或 Task 1 文件。

<a id="m22-fixed-green"></a>

### 2026-12-23 M2.2 固定绿块与悬停重锁排查

**实录**　`run-20261223-014839-jceYrD` 在 `c60d6cb` 后起升、横移各一次，均无微调，63.46 s 完成搬运。310 个 `stack_sample` 中持物均正常。原状态机先融合 8 帧，再用 1.5 mm / 1.5° 单帧漂移判据反复清空历史，产生 24 次重锁和 175 个等待周期。按每次锁定前 8 帧 XY 中值及四倍角圆均值复算，22 次偏航差 1.51°–2.10°，2 次 XY 差约 1.50 / 1.51 mm。79 个流式周期中最小 XY 误差 3.33 mm，未进入缓降，最后人工中断。

**原图对照**　取 9–310 号采样中 295 张有效 `gemini_npz`，在 `[246:333,272:351]` 取绿块最大连通域。24 次重锁触发帧与前帧的掩膜 IoU 最低 98.4%，质心变化最大 0.175 px。对已校正深度直接调用 `fit_cube_pose_rgbd`，使用 848×530 离线内参、桌高 −2.86 mm、固定顶高 38.094 mm、统一初值 (256.957, −20.72, 33.28°)。实录偏航标准差 1.044°，离线重算 1.050°，深度固定为第 9 帧降至 0.577°，仅固定彩色和遮罩仍为 0.976°。说明深度参与拟合时贡献了明显波动，未据此更改标定。

**静止假设**　去掉 `target_shift_abort_mm`、`target_yaw_abort_deg` 及绿块自身的细漂移判据。首次融合固定绿块，保护回抬后仍沿用同一目标。搬运、悬停、缓降均不拿单帧绿块 XY/偏航对比历史，也不额外拿单帧绿块重复判定悬停或缓降是否收敛。保留绿块可见性、独立顶高（默认 4.5 mm）、新鲜度及持物复核。1.5 mm / 1.5° 用于蓝块相对固定目标的对齐，触地与开爪仍检查实时两块的相对姿态，撤臂后独立验收。绿块真的移动时不会跟随新位置，须停止并重新摆放。

**回归**　用 `track_only` 按日志顺序输入绿块、关节角和缺测，按持物可见性合成蓝块，跳过运动执行及求解。旧版 24 次重锁、79 个跟踪周期，新版 0 次重锁、295 个跟踪周期。另有 7 次两块同时缺测，仍暂停。日志未保存独立实测顶高，该对照只说明状态切换。单测 `test_static_green_xy_yaw_noise_cannot_reset_lock_or_block_descent` 注入交替 ±6 mm、±7° 偏差并验证固定目标、缓降和回抬恢复。相关单测 132/132、全流程预检通过。按下节命令用 `--scenario` 选测 5 组，完整联动、工具 X 滑移、执行器故障注入通过。零滑移偏航仍为 0.607°，超过仿真 0.5°。另以 `nudged_green_retreat` 故意破坏静止假设，绿块平移 (−8, +3) mm 并转 7° 后，触地复核中断，35 s 内回抬 7 次且未释放。详见[现场复测](Task2实机调试与协作学习手册.md#m22-fixed-green)。

<a id="m22-transit-0134"></a>

### 2026-12-23 M2.2 连续搬运与末段停稳

**实录**　`run-20261223-013402-XEkeIP` 的 `motion.jsonl` 记录了完整流程交接，`stack_start.from_m21=true`，抬升视觉复核未执行。48.327 s 开始搬运，78.932 s 保持夹爪目标冻结。共 8 次起停、267 个运动周期（中位 66.97 ms）、191 帧停稳反馈，后者五轴误差均在 1.2° 内。第八段肘轴实测 12.40°、目标 13.02°，微调 11 次后耗尽 2.5 s。未到跟踪、触地、开爪或回家，无原始双机帧，无法判定实际滑移。此前 01:25 的首段量化失败和 01:09 的回抬规划失败需分别看待。

**改动**　`_execute_stack_move` 保留起升确认，再把同底线的横移路点交给一次 `move_smooth_to`。仅起升和横移启用 `carried_transit=True`。物理角和带前馈的指令角按同一条最小加加速度时间曲线插值，肩肘按每段方向和力矩计算补偿。逐步保留 0.55° 限步、持物、净空、绿块位移和写前时效检查。转运按 1.2° 决定是否微调，微调后冷却，连续 4 帧都到位且各轴峰峰值 ≤0.20° 才交接。超时、冻结和触地精调不变。分段回抬仍逐段确认，改用 `auto` 在过补会要求向下回正时取消该前馈。旧固定上行补偿在无下垂编码器上曾造成肩轴过冲 3.06°，反向纠偏被垂直通道拒绝。

**离线复现**　工作树抓深 8 mm，含本地运动学修正。仓库根运行以下命令。

```bash
.venv-arm/bin/python -m unittest task2_visual_servoing.tests.{test_m22_pbvs,test_pick_stack_handoff,test_servo_gravity_trim}
.venv-arm/bin/python -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline --output /tmp/task2-m22.json
.venv-arm/bin/python -m task2_visual_servoing.scripts.run_task2_pick_stack --dry-run
```

- `test_transit_013402_waypoints_and_encoder_residuals` 固定实录八个目标、67 ms 视觉周期及近似夹持几何。理想反馈和按肩回转插值原各段首帧停稳偏差两组均分两次运动进入 `TRACK_HOVER`，最大指令步长约 0.527°。插值组只用 8 帧停稳、无微调。另测稳定残差通过，窗内持续摆动、窗外卡死均冻结。测试中入侵用例显式开启守卫，合成持物检测与生成共用抓深，历史纵向下探对照固定 18 mm。未修改实机配置。
- 相关单测 131/131 通过，预检通过。9 个场景均到 `DONE`、回家并通过图像验收，严格判据 8/9。无滑移量化场景释放偏心 0.240 mm、偏航 0.607°，超过脚本要求 0.5°，脚本返回 1。同配置仅换回 `93eebab` 的执行器和舵机代码测得 0.695°。保留判据，后续核对释放前视觉偏航与实际编码器角。上述均为离线结果，实机待按[复测清单](Task2实机调试与协作学习手册.md#m22-transit-0134)验证。

<a id="table-edges"></a>

### 2026-12-23 裸桌自检与薄框边缘

**后续扩距与重放（12 月 23 日）**　在 `77681e7` 基线把归一化像面降权区从 `0.03–0.05` 扩大到 `0.04–0.07`。848 档约 16 px 内仍乘 `0.01`，随后线性恢复，约 28 px 恢复到原权重。对最近三次失败 `010407-1K8LUo`、`014812-6WSjwZ`、`015856-oYuTl9`，将 `outputs/task2-so101-runs/run-20261223-*/startup_plane.npz` 中对应的三个 15 帧存档依次传给 `python -m task2_visual_servoing.scripts.replay_bare_table`。法向差分别从 1.025°、1.062°、1.036° 降至 0.929°、0.943°、0.939°，高度误差 +0.69 至 +0.71 mm，全 ROI 内点率 58.9%–62.4%，3/3 通过。通过门限保持 1°、3 mm、40%。

**近门限斜面验证**　运行 `python -m unittest task2_visual_servoing.tests.test_bare_table`。用封板相机模型生成已知斜面与成像光线的交点，两档的纯桌面 ±1.01°、±1.10° 均仅由 `normal` 拦截。对下文 3 mm 薄框点云，±1.05° 和 ±1.10° 均拦截。另用 `test_thin_border_on_flat_and_over_limit_planes` 的同一模型扫临界角度：−1.01° 的旧、新估计分别为 0.989° 和 0.986°，均通过。−1.022° 的估计从 1.0007° 变为 0.9983°，由拦截变为漏过。边缘残差可抵消一部分实际坡度，1° 门限约束的是拟合法向。以上为离线验证，待同机位空桌、摆块及换摆位复核，仿真树无需改动。

**测试回归**　裸桌专项测试 12/12 通过。全量 441 项中，改前与改后都出现相同的 11 个失败和 1 个错误，涉及 M2.1 下探、抬升反馈及静止抓取。

#### 首版边缘降权与现场对照

**复现**　`outputs/task2-so101-runs/` 中 12 月 22 日 `230147-jsJCgl`、`230234-Nuvihb` 和 23 日 `000123-uTVIY6` 均只报 `normal`。三次初始法向差 0.813°、0.682°、0.865°，原精修后升至 1.301°、1.208°、1.002°。前两次内点率还从 64.8%、62.5% 降至 56.1%、53.4%。现场 Gemini 单独开流，工作区有蓝绿块和橙框。两次旧版法向差 1.618°、1.379°，相同采样改用新版为 0.683°、0.802°。旧版对薄框等高反差区域赋予较大权重，边缘邻点即使深度稳定也可能高于桌面。不能凭此证明支架或底座未动。

**处理**　沿用[12 月 20 日的采样与初拟合](#table-replay)。至少三帧时，在 `BareTableSamples.quality()` 中把首帧局部灰度标准差大于 10 的采样点视为高反差边缘候选，用相机系 `(X/Z, Y/Z)` 上到最近候选的距离降低精修权重。距离 ≤ 0.03 乘 0.01，0.03–0.05 线性恢复至 1（848 档约 12–20 px）。只降单个高反差点仍有超限，因此覆盖邻近的低反差点。合成 3 mm 薄框叠加 −1.1° 斜面时，保留 5% 权重会低估为 0.989°，改为 1% 后正负方向均拒绝。参数属于当前机位经验值。未按参考面选点，不做失败重试。精修前后仍按全 ROI 有效点计算内点率，保留有效点数、倾角与高度门限。单帧、双帧、标定、存档格式与外部接口不变。

**离线核对**　基于 `5b71306`，按[实机手册](Task2实机调试与协作学习手册.md#table-only)用 `replay_bare_table` 重放，已校正深度不再校正。

- 截至 00:22 的 85 份启动文件中，`230556-tDlgMG` 为零字节，无法重放。其余 84 份通过 80 → 84，最大法向差 1.301° → 0.893°，新版最大绝对高度差 0.943 mm，最低内点率 51.1%。上述三份新结果为 0.893°、0.888°、0.853°。另存本次两份实采失败窗口至 `outputs/task2-so101-runs/bare-table-20261223/before*.npz`，不计入历史批次。
- 同下节两批控制周期采样 `--stride 1` 共 332/332 窗通过，最大 0.830°。按下节跨日期方法，12 月 11 日 AE 3/3、手动欠曝 0/3，12 月 12–19 日 1280 档 50/50，最大 0.745°。专项单测 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_bare_table` 12/12，涵盖跨深度台阶、薄框与真实倾斜、±3.1 mm 高差、遮挡和权重过度集中。

**回归边界**　以 `5b71306` 的 Task 2 目录加本次代码和测试单独运行 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests -t .`，418/418 通过。保留工作区既有运动学和抓深试验改动时，改前 416 项和改后 418 项均有相同的 18 个失败和 2 个错误，涉及抓取、叠放与运动保护，未在此修复中改动。工作区单抓与联动 `dry-run` 通过。

**现场只读**　00:44:51–00:45:10，`scripts/task2-so101-save check --plane-only`，848×530@30、15 帧、AE/AWB，5 次独立开流均通过。法向差 0.704°–0.903°，高度差 +0.374 至 +0.576 mm，内点率 60.5%–62.2%。存档重放与日志一致，将同窗交给旧版精修全部拒绝（1.285°–1.831°）。已释放相机。未确认清空后的表现、其他摆位、水平定位或运动闭环。下一步按手册空桌和换摆位复查，重夹过须做棋盘格复检。

<a id="table-replay"></a>

### 2026-12-20 裸桌自检实录复查

- **日志**　`outputs/task2-so101-runs/` 内 03:16:12 到 03:21:20 共 7 次只读启动，4 次法向超限，最高 1.211°。03:30:47、03:32:11、03:32:52 分别为 0.934°、0.615°、0.671°。此前 00:06:53 的内点率 35.62% 属另一项拦截。03:14:45 是裸桌通过、绿块未检出。
- **录像证据**　`outputs/gemini305-bare-table-video/rec-20261220-032612/`，848×530@30，两部 MP4 各 452 帧。青框内有蓝块，左侧绿块、橙框和右侧鼠标手在框外。对照 `bare_table_metrics.jsonl` 与 `summary.json`，整图有效率 85.34%–87.13%，ROI 灰度 190.7–190.9。30 个不重叠 15 帧窗口原判通过 13 个，法向差 0.852°–1.167°，中位 1.013°，高度差 +0.018 至 +0.347 mm，内点率 65.77%–70.13%。法向分量同向偏斜。录像无无损深度，不能从伪彩色热图精确重放。
- **独立于录像的离线重放**　`031653-CV1hZW`、`032023-I3cQlM` 各有 180 份 `gemini/*.npz`，按单调时间排序，每 15 份取像素中值。已校正的 `depth_mm` 不再套用视差校正。原算法分别通过 2/12、7/12，其余均仅法向超限。保存的是控制周期采样，不能当作 24 次独立开流或录像的原始帧。

**定位与决策**　取录像 RGB 首帧为模板，在末帧及两组同步记录首帧做 `TM_CCOEFF_NORMED` 整像素匹配。蓝臂底座、桌面白色标记和蓝块的峰值位置均为 (0, 0) px，相似度均超过 0.93。与 12-11 `bare_table_blue_ae` 比较，底座约 (0, 1) px。未见足以解释短时跳变的明显移位，无法排除亚像素变化、底座滑动或真实倾斜。24 个窗口内，仅为分析选取标定范围内、距参考面不足 12 mm 的点。按下述质量权重分组，最低、最高四分位组的绝对残差中位数分别为 2.98、1.76 mm（先逐窗统计再取中位数）。单纯增加迭代或扩大蓝块周围的剔除区仍有超限。可复现的问题是时域中值消除了部分随机波动，但后续拟合没有区分局部观测可靠度。未证实具体反光源或支架偏移量。

**实现**　`sample_bare_table` 只融合原桌面投影内缩区、每 4 像素的采样网格，保留至少半数帧有效的列。先按原版 400 次 MSAC + 5 轮 Tukey IRLS 求主平面。至少 3 帧时再固定做 12 轮精修，逐点乘以 `有效帧比例 × clip(局部灰度标准差, 1, 5) / 5 / (1 + (MAD / 1 mm)²)`。MAD 是同一像素有效校正深度相对中值的绝对偏差中位数，首帧灰度邻域按 848 / 1280 档分别取 11 / 17 像素见方。纹理权重封顶，避免锐利边缘占优。权重不读取参考面残差，不根据初判选择法向，不修正外参、视差参数或动态测高。单帧、两帧和未传权重的点云仍走原算法。

- 精修法向差必须 ≤ 1°，初值与精修的质心高度差均须在 ±3 mm 内，3 mm 内点率均须 ≥ 40%，分母始终为全 ROI 有效采样点。新增权重集中保护，最终有效点数 `(Σw)²/Σ(w²)` 至少为 30 且达到有效 ROI 点的 10%。这是一项保守的工程下限。实录两批滑窗最小占比 30.08%，历史欠曝样本不足 8%。仍保留点集退化拒绝。
- **离线复测**　24 窗法向差中位 1.017° → 0.662°，最大 1.283° → 0.777°，新版高度差 −0.628 至 −0.194 mm，内点率 64.60%–68.15%。同两批各自每次平移一帧，重叠 332 窗通过 132 → 332，最大 1.361° → 0.819°，不与前述 24 窗相加。录像统计、两个 NPZ 目录和实机重启分别计数。
- **跨日期核对**　12-11 `07_independent_verify/bare_table_blue_ae` 两档的 3 个完整窗口全部通过，`bare_table_blue_exp156` 的 3 窗全部拒绝。12-12 至 12-19 `outputs/gemini305-grasp-diag/rec-*` 五组 1280×800 实录，每组在第 0 至总帧数减 15 间用 `np.linspace(..., 10, dtype=int)` 取起点，15 帧一窗，50/50 新旧均通过，部分法向差增大，新版最大 0.863°。以上原始深度均按元数据比例尺和本档参数校正一次，未模拟再次开流。两档合成回归验证摇摆噪声、±1.1° 真实平面倾斜、±3.1 mm 抬降、遮挡和权重集中，运行 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_bare_table`。
- **复现与验收范围**　[重放工具](../task2_visual_servoing/scripts/replay_bare_table.py) 已对两批 `gemini/` 目录跑通默认步长和 `--stride 1`，结果与上面一致。合成失败窗口中，自检失败仍保留稀疏输入，重放角度与拦截原因一致，未打开腕部相机或从臂串口。另从 `git show 5f2931f:task2_visual_servoing/perception/gemini305_rgbd.py` 只读加载原函数，332 窗的初始法向差、高差和内点率均与原函数一致（差 < 1e-8）。
- **回归与耗时**　`.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests -t .` 252/252，通过 `-t .` 加载使用包内相对导入的测试。P1 标定 33/33，两种离线预检、IBVS 4/4 和 PBVS 9/9 均通过。在 03:16:53 首个窗口上，OpenBLAS / OpenCV 单线程，各重复 10 次，原版全图中值和拟合、新版稀疏融合和拟合、新版含写入 `/tmp` 的耗时中位数为 82.6 / 32.6 / 47.3 ms。该窗口 NPZ 为 165,687 字节，重放角度相同。未计相机开流、预热和采集，实际磁盘性能待测。
- **待实机**　用户确认当前离线处理。按[实机手册 3.1](Task2实机调试与协作学习手册.md#table-only)独立重启复核，不能从本次结果推断运动安全或实机通过率。仿真分支已知进度 `37b2af6`，未集成，仿真侧无新增依赖。

### 2026-12-20 静止蓝块上方反复中断缓降

- **实机记录**　`task2-so101-save pick` 生成 `run-20261220-000752-Jjb4Kj`。用户确认蓝块未动。裸桌自检通过，外置引导取消一次后由腕部完成悬停。按 `motion.jsonl` 的 `actual` 和 `forward_tcp` 反算，从进入缓降到回退的首条反馈，四次张爪 TCP 水平位移为 `5.39 / 0.00 / 1.11 / 5.46 mm`。第四次回退后仍在跟踪，TCP Z 从 `87.64 mm` 跌至末条反馈 `31.66 mm`。记录以人工中止结束。TCP 位移与相对蓝块的对准误差是两个量，旧日志缺少逐帧目标观测，无法断定每次命中的门限。
- **控制修复**　[状态机](../task2_visual_servoing/control/m21_state_machine.py) 保留悬停切入缓降时的累积参考。按实测高度限制下降进度，每周期最多下降一个标称步长，XY 误差达到 `3 mm` 暂停推进并撤掉下行前馈。[IBVS 控制器](../task2_visual_servoing/control/ibvs_controller.py) 在 F2 上抬预紧达到 `2.2°` 限制时，按该轴剩余行程重新求解其余四轴，俯角在容差内时将其任务权重乘 `0.25` 以优先对中，仍以 `25°` 为目标，进入盲区前复核俯角。保留 `5 mm` 对准、`7.5 mm` 推移、`25 mm/s` 速度及遮挡、时效保护。低位中断或实测跌破悬停下限时，以当前 XY 为目标平滑回抬，回抬后仍低于下限则终止。
- **观测连续性**　远伸姿态下探与抬升规划在本机离线耗时约 `1.5 s`，超过 FK 遮罩的 `0.5 s` 位姿有效期。[实机入口](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 在规划轮询点按有效期的三分之一间隔读取关节反馈，保留写前最新观测复核。终端分类显示中断和写前取消原因，`motion.jsonl` 追加 `descent` 记录。
- **离线对比**　运行 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_m21_ibvs.M21Test.test_far_static_descent_with_shoulder_preload_and_slow_feedback`。用四组切换前的实测角、目标角和发送角初始化，按 `15 Hz`、`4096 tick` 量化、F2 重力偏置 `2.2°` 和静摩擦 `1.8°` 仿真。目标固定在各自起始 TCP 正下方，设顶高 `36.5 mm`，腕部图像和 Gemini 观测均为合成。旧控制器四组均因横漂回退，最大水平偏差 `5.20–5.42 mm`。修复后四组均进入 `FINAL_GRASP`，最大水平偏差 `1.14–1.77 mm`。另将四组目标统一固定在 `[273, 191, 36.5] mm`、偏航 `16°`，四组均进入 `FINAL_GRASP`，最大水平偏差 `1.54 mm`。Task 2 单测 189/189、IBVS 离线闭环 4/4 通过，推块后约 `67 ms` 触发回退。全流程与 `--pick-only` 离线预检通过。
- **待实机验证**　清场、核对定位并在监护下按手册 2.3 节复测。静止蓝块应连续进入预抓、下探与夹取，回退时不得持续掉高。初始外置引导取消的具体原因以及真实下探遮挡仍待确认。

### 2026-12-20 缓降中腕部测速反复丢失

- **实机记录**　`task2-so101-save pick` 的 `run-20261220-003119-BdT7yU` 裸桌自检通过。共进入缓降 6 次，前 5 次均报 `wrist velocity unavailable`，4 次回抬、1 次近悬停保持，第 6 次手动中止。前 5 次逐帧 TCP 与腕部目标最大 XY 误差分别为 `2.44 / 1.67 / 2.62 / 1.98 / 1.49 mm`。中断帧的腕部帧龄仅 `2.8–32.6 ms`，速度均为 `null`。第 4 次在 `41.882 s` 先因写前 Gemini 移位超限冻结并清空跟踪历史。旧日志未记录准确帧间隔和写前偏移量，无法逐次区分前帧过期和实际断帧，也无法确认该次 Gemini 偏移来源。
- **修复**　[实机入口](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 收到新鲜腕部帧时保留上一帧供差分，按两帧间隔 `≤150 ms` 判断测速连续性，控制与写前仍要求当前帧龄 `≤130 ms`。新增前帧龄、帧间隔及写前 Gemini 超限毫米数。[状态机](../task2_visual_servoing/control/m21_state_machine.py) 在上一有效测速距今 `≤250 ms` 且其他检查均通过时，对无速度的新帧只保持一个周期，重置控制器和预抓稳定计时。下一周期测速仍不可用、目标移位或其他保护触发时中断。未改重力补偿与各项门限。
- **离线验证**　运行 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests`，191/191 通过。新增测试覆盖前帧龄 `145 ms` / 帧间隔 `115 ms`、间隔 `175 ms` 重新测速、Gemini 写前瞬时偏移 `8 mm` 及连续无速度、失去外置目标、遮挡、横漂等回退。IBVS 仿真 4/4 通过，推块后约 `67 ms` 触发回退，单抓及全流程离线预检通过。补充仿真沿用上节的 `15 Hz` 量化、重力与摩擦模型，取各次进入缓降前最后一条 `stream` 初始化，以首条 `descent.wrist_mm` 为静止目标，分别在第 `8 / 6 / 28 / 55 / 25` 步清空腕部跟踪器。合成图像及稳定外置观测下 5/5 进入 `FINAL_GRASP`，最大水平误差 `2.24 mm`。
- **待实机验证**　按手册 2.3 节受监护复测。单次测速中断应保持并恢复，静止蓝块应能进入下探并夹起。若 Gemini 持续移位超限，保留新日志核查低位遮挡。上一轮 `run-20261220-003104-X5VqQ1` 裸桌法向误差 `1.209°` 超限，本轮为 `0.690°`，启动波动另行跟进。

### 2026-12-20 分开管理腕部位置、测速和前馈

- **实现**　[腕部跟踪器](../task2_visual_servoing/perception/wrist_tracker.py) 最多保留 8 条、250 ms 内的完整定位。短暂遮挡、漏检、断帧和写前冻结时仅打断差分，第二张连续合格图像才能恢复测速。内部前馈以 85 ms 为时间常数指数衰减，恢复时只继承与新测速同向且不超过新测速的分量。失效时输出前馈为零，删除旧参数 `occluded_ff_scale`。位置过期、时钟异常和整段运动切换仍清空历史。未改关节重力前馈。
- **夹指遮挡**　用 `run-20261220-003119-BdT7yU` 第四次缓降姿态合成同色夹指、蓝块和 YOLO 掩膜。测试 `test_blue_finger_contact_partial_occlusion_and_fallback_loss` 中，贴边顶面面积比 95.7% 通过，89.6% 触发局部遮挡。YOLO 漏检时圆窗贴夹指的候选被拒绝。新日志字段与判读见手册 3.4 节。原实机日志无法区分这些情况。
- **离线记录**　Task 2 单测 196/196 通过。运行 `.venv-arm/bin/python -m task2_visual_servoing.scripts.test_ibvs_sim_offline --output /tmp/ibvs.json`。将局部遮挡一律视作丢失导致移动场景外置重定位 2 次、平均跟踪滞后 18.31 mm。保留悬停位置增益比例 0.35 后，重定位 0 次、滞后 5.84 mm（改动前 5.76 mm），推块约 67 ms 回退，4/4 场景通过。上节 5 组起点改为仅中断测速，5/5 进入预抓后下探状态，最大水平误差 2.24 mm。单抓及全流程离线预检、`test_task2_pbvs_sim_offline --scenario full_m21_to_m22_vertical_grasp` 通过。待受监护实机复核静止目标、遮挡和推移保护。

### 2026-12-20 Gemini 引导腕部补检，恢复蓝色夹指遮挡下的定位

- **分工**　按用户要求优先保留腕部已通过的定位。仅在腕部漏检或局部遮挡时，[跟踪器](../task2_visual_servoing/perception/wrist_tracker.py) 才用 Gemini 已校正的 RGB-D 位置确定局部搜索区。用当前腕部可见轮廓拟合 40 mm 正方形，投回图像并扣除夹指屏蔽区。中心与偏航来自腕部本帧，补检成功后仍须满足原有测速、对准和推移检查。只有 Gemini 能定位时缓降最多暂停 250 ms，外置新帧不能延长等待。详见手册 3.4 节。
- **门限依据**　`run-20261220-003119-BdT7yU` 的 159 条两路位置齐备的缓降记录中，XY 差中位数 5.05 mm、P95 7.41 mm、最大 9.24 mm。另用 12 月 19 日的腕部实拍图和采集前单次 Gemini 参考位置回放，21 张近中景拟合中心与参考相差 14.82–18.97 mm。试用 14 mm 时这些帧均无法补回，故将关联范围定为半个块宽 20 mm。两组数据条件不同，旧图的偏差来源未确认，未用于修订外参。两路帧时间差限 120 ms，顶高差限 8 mm。夹指接触时顶面面积比最低 0.55，其他情况 0.91，要求可见 IoU ≥ 0.86。原推移 7.5 mm、目标速度 25 mm/s、TCP 对准 5 mm 门限不变。
- **实拍图离线回放**　用 [25 张腕部图](../outputs/task2-yolo-seg-eval/session-20261219-190436/REPORT.md) 的实测关节角、采集前 Gemini 固定位置和合成时间戳、置信度逐帧独立建锁。`best.pt`、`imgsz=640`、`conf=0.45` 下，原有 20 帧完整定位全部保留，补回 08 和 21 两帧夹指遮挡，可完整定位 22/22。强制 YOLO 全漏检时补回 21/22，远处 Home 广角帧未恢复。两种模式均未误锁 2 张负样本和 1 张边缘残块。此回放没有同步双路视频，不能推断真机动态召回率。
- **合成验证**　运行 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_wrist_rgbd_recovery` 可复现夹指遮挡扫描和实拍图强制漏检回放。以 003119 第四次缓降姿态合成 6×6 个偏移、6 个朝向和同色夹指。216 例中直接保留 28 例，补回 188 例，补回帧最大中心误差 0.08 mm。另测同组姿态下仅有夹指、直尺横挡两组各 216 例，均未补为有效目标。增加 2 px 夹指边界偏差、边缘缺口、外置 XY 各 ±6 mm、顶面高度 ±2 mm、两路帧时间差 75 ms 后，216 例补回，中心误差 P95 0.48 mm。
- **闭环验证**　沿用上一节 5 组实测起点、15 Hz 重力与摩擦仿真和测速中断时刻，强制每帧 YOLO 漏检。使用合成腕部图与稳定的外置定位，5/5 进入 `FINAL_GRASP`，最大水平误差 2.24 mm。运行 `.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests`，204/204 通过。`test_ibvs_sim_offline` 四个场景通过，移动平均滞后 5.85 mm，推块约 67 ms 回退。单抓、全流程离线预检以及 `test_task2_pbvs_sim_offline --scenario full_m21_to_m22_vertical_grasp` 通过，仿真完成叠放并回 Home。
- **待实机验证**　按手册 2.3 节清场并在监护下依次运行 `task2-so101-save check`、`task2-so101-save pick --track-only`、`task2-so101-save pick`。检查静止蓝块是否稳定对中、进入下探并夹起，对照 `motion.jsonl` 的 `rgbd_recovery` 和 `descent` 检查补回时是否产生速度尖峰或误锁夹指。旧日志没有逐帧原图，尚不能把历史中断归因于夹指遮挡。

<a id="static-pick"></a>

### 2026-12-20 远伸静止蓝块实录与悬停掉高

- **原始故障**　`run-20261220-184914-Ml7vf2` 有 89 条缓降采样。277、339 号的 Gemini 均为空，TCP 高 74.946、81.376 mm。277 号腕部速度 1.83 mm/s，339 号在写前取消后没有有效速度。另有两次写前丢失拦截。没有同步原图，不能仅凭该日志判明缺测原因。
- **受监护实测**　848×530、30 Hz，`185511-ZnO9VM` 双块体检通过，`185522-dguNw3` 的 `observe 60 --sync-frames` 为 29.09 Hz，配对通过。随后用主入口 `--pick-only --sync-frames` 加临时停止条件（限时、回抬完成或下探前退出，不闭爪）。`185600-capture-ia2uvm7i` 未进入缓降，605 份观测，两路存图失败均为 0。`185705-capture-2wj27bt7` 启动同步帧超时，SDK 记录等待超时和 JPEG 边界异常，未连接从臂。独立 `185741-3ddbUH` 体检通过。`185808-capture-cwduckrb` 悬停后 F2 实测约 30.73°、下发约 26.77°，肘腕继续调整，TCP 跌到 87.486 mm 后触发下限保护并完成回抬。以上均未夹取。
- **控制修复**　悬停原来只裁剪 F2，现与缓降一样在肩部上行参考用尽 2.2° 余量后，按可行 F2 速度重新求解其他四轴。原高度下限、误差、测速、舵机步长和重力前馈均保留。用 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_m21_ibvs` 回归。新增 `test_hover_resolves_elbow_wrist_when_shoulder_preload_saturates` 用 18:58:08 实测起点与合成重力、静摩擦，40 ms 周期下最低 97.72 mm，收敛至 103.40 mm（目标 102.70 mm），与原有 76 项分别通过。待受监护复测。
- **下一步**　先用已采集的校正深度与同帧遮罩核查轮廓，覆盖静止与超限移位。仿真树 `fdc76f0` 记录的是另一摆位（蓝块约 −19.78°），其下探反例可作对照，未集成该树代码。

<a id="pick-contour"></a>

### 2026-12-20 Gemini 同帧轮廓和末段可见性

- **原因与改动**　旧法在遮罩贴近方块时检查内缩后上层点 5%–95% 跨度，轻微深度缺损也会使可见宽度低于 24.48 mm。M2.1 启用张爪排除时改为在同帧 HSV 和工作区内用内缩 3 px 的校正深度取 75% 高分位测高，再用带畸变的 40 mm 立方体投影按可见边有符号距离优化 XY 和偏航。排除遮罩和 ROI 外边缘，IoU ≥0.76、双向边缘 RMSE ≤2 px、轮廓可见比例 ≥0.4、内缩点到立方体表面残差中位 ≤3 mm。保留原有效深度、顶高、足迹、工作区与写前检查。失败清缓存，无历史位置代替测量。`detect_blue_cube_from_rgbd` 新增可选 `fit_contour=False`，原直接调用兼容，`ExternalCubeEstimate.yaw_deg` 缺省为空。
- **下探路径**　按 `[316,136,62.6]` mm、偏航 2° 复算，旧 5° 方案最后一段 F5 换向约 89.5°。新规划在下探和抬升分段拒绝 ≥45° 的换向。仅实机 `--pick-only` 增设 `plunge_visible(q_deg, top_xyz_mm, yaw_deg)` 候选否决，任一路点的投影轮廓或顶面预计可见不足 40% 就尝试下一档。此摆位 10°、15° 末点顶面均被遮，25° 末点约半面可见。预测不授权运动，不替代实测守卫。联动叠放未启用该可见性选档。
- **同摆位离线对照**　取 `185600-capture-ia2uvm7i` 最后 250 个不同的 Gemini 文件，用 `bgr`、已校正 `depth_mm` 和 `robot_mask` 重测。原始悬停遮罩下两法均 250/250。固定使用 `184914-Ml7vf2` 第 277、339 号 `joint_deg` 对应的张爪 FK 遮罩（848 档，膨胀 4 px）分别重算。旧法各 242/250，新轮廓候选各 250/250。相对各自中位位置的 XYZ 离散距离 P95 分别从 3.69、3.54 降至 2.46、2.49 mm。替换遮罩只检验几何裁剪，不含真实低位光照、遮挡或深度变化，不是历史帧逐帧重放。
- **启动与只读**　`190716-8Kfmhl` 通过。随后 `190727-3tgsY6` 启动法向差 1.008° 被拦截，未连接从臂，保存的启动窗口复现同值。`185600-capture-ia2uvm7i/gemini` 用 `replay_bare_table` 分 40 个非重叠窗口，30 个通过，法向差 0.680°–1.192°。组长确认机位未动。独立 `190900-kbMHYZ` 复核 0.962°。`190909-SCqi3q` 使用轮廓候选执行 `observe 90 --sync-frames`，法向差 0.814°，90 周期配对通过，首周期外置未就绪，后 89 周期有估计，帧龄最大 144 ms，68 份不同的 Gemini 文件。周期 23.94 Hz，未达 30 Hz。未改自检、封板或时效门限。
- **回归**　运行 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_pick_contour`，两例通过。另从同一渲染器以 2°、[317.5,140.2,37.6] mm 为起点，277、339、预抓与 8 个下探路点各测静止、沿 8 个方位平移或竖直抬高 8/12 mm，分别关闭和开启渲染器深度噪声。22 次静止通过，396 次超限位移均被检测缺失、低置信或 7.5 mm 守卫拦截。仅为选定摆位的合成单帧检验。原 253 项单测、上述新增 2 项、轻量 IBVS 4/4 与两种 dry-run 通过。实机仍待验收。

<a id="wrist-calib-3dfit"></a>

### 2026-12-21 双相机 5 mm 定位差根因、多姿手眼重标工具、腕部 3D 拟合与双机门卫

**历史初判（`task2@93aa6e9`，归因限制见[后续复核](#contact-338)）**　核对 `run-20261221-{185859,190042,190153,191214}-*` 与 `run-20261220-{193347,231131}-*` 双路原图叠加、CAD 固定指投影与 6 日 Gemini 端 FK 眼检，当时推断 FK（含 `base_mount_transform` 与柔度）与 Gemini `T_base_ext` 均在 `~1 mm` 级准确（Gemini 纯 RGB vs RGB-D 差 `0.26 mm`，`191214 s338` 原图 `IoU = 0.951`），5 mm 系统差由两个独立根因叠加：

1. **`wrist_camera.json:tool_from_camera` 工具系过冲（`dtx ≈ +4.0 mm, dty ≈ +1.5~2.2 mm`）**：2026-12-18 `03635e8f` 上线 P1-1 后仅做单姿态 `home_deg` 代数补偿导致过冲。当时的零 FK 对照为 CAD 固定指按现配置投到腕图左偏 `25–30 px`、推算 PCB 中心 `X = -14.43 mm`（CAD 支架 `-10.40 mm`，偏 `-4.03 mm`）；跨 `F5`（`-114°/-124°` vs `-50°`）残差随 `F5` 同步旋转。在 `191214 s338` 沿固定指外法向分解 `-4.04 mm` 几乎 100% 来自该过冲（`-4.11 mm`），致使入爪前固定指相对真实蓝块的实际横向余量已为 `-3.27 mm`，过顶面时以 `-2.99 mm` 正中顶棱。
2. **`WristBlueTracker` 立面透视质心偏心（H1）**：原 `_primary_shape` 将含 40 mm 竖直侧面的完整外轮廓全部反投影到 `z = z_top` 求质心，在高位 `185859`（视倾 `39.2°`）造成 `10.86 mm` 偏移，在 `191214 s338`（`F5=-49.5°`、视倾 `20.0°`）造成 `4.17 mm` 切向偏移并撑爆 `minAreaRect` 边长。

**本次离线落地（不修改 Task 1 基线、暂不修改 `wrist_camera.json` 数值）**

- **P0 多姿态手眼重标工具**：新增 `task2_visual_servoing/scripts/calibrate_wrist_handeye.py`（`capture` 含 `--dry-run` / `solve` / `verify` / `apply`）与 `tests/test_wrist_handeye_calib.py`（8/8 通过）。默认适配现场精测 `8×5` 内角点（`24.86 mm` 格宽、`2.65 mm` 板厚）棋盘格（兼支持 `7×5 / 18.7 mm` ChArUco）。`capture` 复用 `observation_start` 安全归位，默认 Gemini 锚定跳过裸桌自检（可选 `--check-bare-table`），规划 15 姿覆盖 `F5 ∈ {-50°, -90°, -130°}`、`z_cam ∈ [190.3, 275.3] mm`、`F4 ≤ 86°`、角点边距 `≥ 33 px`、零夹指遮挡且全部转移安全；`verify` 强制执行棋盘格 `RMSE < 2.0 / LOO < 2.5 px`、零 FK 固定指/PCB 核验、跨 `F5` 历史蓝块 `< 1.5 mm` 三重硬门限（负例自检准确拦截现配置 `4.03 mm / 5.49 mm` 偏差）。解除 `test_m21_ibvs.py` 与 Task 1 `config/wrist-camera.json` 的逐字节绑定。
- **P1 腕部 3D 立方体轮廓拟合**：`wrist_tracker.py` 新增 `wrist_tracker.fit_3d_cube=true`（旧配置缺省兼容），对已知定高 `z_top`、边长 `40 mm` 的平放立方体用 8 顶点 3D 投影凸包做 `(cx, cy, yaw)` 解析雅可比 IRLS 精修（避开夹指边界点与图像边缘，输出 IoU / `vis_frac` / `rmse_px` / `last_fit_3d_ms`）。6 份历史实录流式连续跟踪中位耗时 **`1.27 ms`（P95 `2.11 ms`）**，消除 H1 后在 `185859` 高位减少 `10.27 mm`、`191214 s338` 减少 `3.33 mm`；离线叠加 `B2(+4.002, +2.231)` 对照下，6 份跨日跨 `F5` 实录悬停/缓降/预抓中位差收敛至 **`0.81–1.46 mm`**。
- **P2 双相机 XY 一致性硬门卫与清理**：`task2.json` 新增 `state_machine.max_dual_camera_xy_diff_mm=2.5`；`m21_state_machine.py` 在 `IBVS_DESCENT → FINAL_GRASP` 锁点前硬校验 `‖wrist - ext‖ ≤ 2.5 mm`（静止模式若预抓瞬间外置缺测亦保留悬停锚点对照），超限直接 `ABORT` 拒绝下探；`run_task2_pick_stack.py` 在 `pick_decision` 和 `pick_plunge` 写入 `dual_camera_xy_diff_mm`、`dual_camera_delta_xy_mm`、`dual_camera_tool_delta_xy_mm`（详见[时序日志](Task2腕部时序与缓降对照.md#wrist-calib-3dfit)）。实录 `191214 s338` 端到端测试中未重标配置（`4.32 mm`）100% 拦截、修正配置（`1.20 mm`）正常放行。清理 `gemini305_calibration.json` 过时字段 `T_ext_wrist`。
- **离线验证与下一步**：全量单测 **365/365**、IBVS 离线仿真 4/4、`run_task2_pick_stack --dry-run` 与 `--pick-only --dry-run` 及 `calibrate_wrist_handeye.py capture --dry-run` 全通。首轮实采结果如下。

<a id="handeye-214839"></a>

### 2026-12-21 21:48 腕部手眼实采与离线验收

- `task2@69be839`，按[手册](Task2实机调试与协作学习手册.md#wrist-calib-3dfit)对本机 `outputs/wrist-handeye-calib/session-20261221-214839` 执行 `solve` 和 `verify --solution`。空爪起始 1540 tick 被拦截，确认空爪净空并受监护单独张开后反馈 2146，五轴目标不变。腕部 Windows DirectShow 1280×720，Gemini 1280×800 锚定 RMSE 0.128 px。三档 F5 各 5 姿，15 张各 40 角点，采样前后编码器最大差 0°。
- 自由解 REJECT。联合重投影 4.406 px、留一 5.782 px，限值分别 <2、<2.5 px。PCB X −8.95 mm 超出 −10.40±1 mm，固定指顶端偏 +11 px。三组历史实录各抽 3 帧，中位差 1.62、1.09、2.67 mm，要求各 <1.5 mm。Gemini 锚定解在 solution.json 中 RMSE 9.918 px，历史最大中位差 3.72 mm。当前 `--use-gemini-anchored` 的第一项仍显示自由解指标，不能据此验收锚定解。
- 原图重检复现自由解。单帧独立 PnP 0.415–1.203 px。仅对照剔除边距低于规划 30 px 的 12、13 后联合/留一仍为 4.403/6.202 px。用同批 15 图 OpenCV 重估内参后联合仍 4.284 px，仅作诊断。均未写回。下一步核查 FK、柔度补偿和支架稳定性，必要时受监护重复同姿并对比不同接近方向。根因未定，暂停实抓。

<a id="post-lift-check"></a>

### 2026-12-22 抬升后的夹爪保护与视觉复核

- **22:06:17**　`run-20261222-220617-OYwOtZ` 最后一次闭爪读数为目标 1792、实测 1817 tick、负载 112。抬升 109 个运动和 36 个停稳样本均为开度 23.48%，到达 `smooth_done`。抬升保留 F6 目标，仅微调五轴。恢复 Gemini 时的报错由 `holding_ok` 触发，视觉复核尚未执行。单纯遮挡画面无法直接触发这个分支。组长确认有误操作，历史数据缺触发样本，不能排除滑移、外力或负载瞬降。抬升中的开度不能代替报错时的负载。
- **22:08:26**　`run-20261222-220826-C8meQc` 闭爪 1816 tick、负载 108。抬升复核有效 3/3，离桌 87.139 mm、偏移 8.626 mm、偏航差 5.682°、倾角差 15.103°，仅最后一项超限。这里比较视觉顶面法向和由闭爪后实测姿态推算的持物法向。F4 实测 89.63° 不等同于该角差。缺原图，不能区分真实斜夹、滑移和拟合误差。22:07:18 同项 9.071° 通过。
- **实现**　恢复前及恢复中记录 F6，采集与逐帧拟合前后检查持物，异常立即中止。仅 M2.1 抬升复核的六参数拟合把倾角修正分量搜索界从 ±15° 扩至 ±25°，避免在验收线附近截断。用 FK 中心沿闭合轴 0、±5 mm，偏航 0、±6°，法向偏转 9°、18° 各八方向筛出两个额外初值，联合比较 RGB 轮廓和带 Huber 损失的立方体表面残差。仍按实测法向夹角 ≤15° 验收。保留偏航、偏移、离桌、持物保护和 M2.2 拟合路径，未改抬升轨迹。
- **离线对照**　以 `c373def` 已提交配置、12 月 22 日 20:56:44、21:03:45、21:29:53、21:31:16、22:06:17、22:07:18、22:08:26 的闭爪与抬升实测关节角合成图像。每姿 12 组，NumPy `default_rng(HHMMSS*100+i)`，i 从 0 起，依次均匀抽水平旋转轴方位、绕块心倾角（偶数 0–12°，奇数 17–23°）、工具 X 位移 ±4 mm、偏航 ±8°。沿用 `held_cube` 和 `GeminiRenderer`，同一随机源连续渲染三帧带噪声和夹爪遮挡的 RGB-D。正常组两版均通过 42/42，超限拦截 30/42 → 42/42。相对合成真值的法向角差绝对误差 P50/P95，正常组 0.31/1.92° → 0.28/2.05°，超限组 3.91/12.31° → 0.30/1.87°。每姿前两例三帧复核 CPU 时间中位 0.46 → 1.03 s，不含取图和总线。另两组固定 X/Y 轴 ±21° 和斜轴 ±18° 压力测试各漏 1/28，均在 22:08 姿态，不能据随机组推断实机无漏判。
- **复现与验收**　隔离并行标定改动后 Task 2 离线测试 412/412，工作区 408/412，保留并行标定下原有的 3 项下探反馈和 1 项固定指偏移失败。单抓和联动离线预检通过。运行 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_pre_tilt_plunge task2_visual_servoing.tests.test_pick_recording`，包括 22:08 关节姿态的正常和 ±19° 合成回归。按[手册](Task2实机调试与协作学习手册.md#post-lift-check)仅在近中区复测。另见[日志字段](Task2腕部时序与缓降对照.md#post-lift-check)。

<a id="hover-prealign"></a>

### 2026-12-22 初始悬停偏航预对准

**22 时实机更新。** 组长确认启用。主入口单抓、跟踪和联动的 M2.1 默认尝试，`--no-hover-prealign` 可关，旧显式开启参数继续兼容。只读、初始化、单独叠放和离线预检不启用。12 月 22 日 22:01:39、22:06:17、22:07:18、22:08:26 四次真实单抓，锁点双机差依次 1.108、2.348、1.276、1.641 mm。第三次回原路径，其余三次实际采用预对准。仅第三次完整通过。第一次闭爪后 Z +3.25 mm 拦截，第二次恢复 RGB-D 时报持物丢失（组长确认有操作干扰，触发时的 F6 读数缺失，见[排查](#post-lift-check)），第四次抬升复核倾角差 15.103° 超限。锁点结果不能证明各次失败与预对准无关。仅推进常用区域，边缘仍用既有保护。

**策略。** 启用时，初次悬停先求原保持 F5 的解，在该姿态按腕部控制器的投影计算方块最近边误差。只在 12°–40° 尝试带 Gemini 偏航的单分支五轴 IK，保持 TCP 目标和 25° 俯角。F5 有偏心，直接改一个关节会带偏 TCP。实际开关、复测见[实机手册](Task2实机调试与协作学习手册.md#hover-prealign)，字段及复现见[时序记录](Task2腕部时序与缓降对照.md#hover-prealign)。

候选 F5 转量须与最近边预测相差 ≤3°，保留双向制动余量。最大关节行程增量 ≤误差的 1/4 且 ≤9°。原解和候选 F4 上限余量均须 ≥10°。沿关节路径检查工作区、限位、桌面净空，另采 9 姿查外置可见性和夹爪相机包络高于块顶 ≥10 mm，接管时腕部顶面投影距图边 ≥8 px。以上是规划筛查，无法保证实物全程无遮挡。失败回原解，保留写前时效和移位检查，完成后仍进 IBVS_TRACK。丢失恢复、回抬、缓降、双机 2.5 mm 门限及末段策略不变。

**修订依据。** 初版在并行标定工作区使两组 6°–7° 的起点到缓降慢约 0.2–0.3 s。放宽行程后，远伸 12 月 20 日 22:42:45 的 F4 候选约 90°，模拟跟踪超时，另有远伸闭爪前净空降到约 3.91 mm。加入小角度与 F4 余量回退。以下历史起点也用于选择门限，不能视为独立验收集。

**冻结对照。** `task2@083b7a6` 配置和运动学加本次代码，仅读取 `codex/task2-sim@0a271f7` 空爪响应。12 月 20–22 日 27 份可配对历史日志，30 Hz、56 ms、无像素扰动。小角度或换边附近 10 份、F4 余量不足 7 份、候选不可达 2 份回原路径。两版均 27/27 到缓降，12/27 到闭爪前，其余 14 份双机差超限、1 份预调角路径不可行。27 份到缓降均值 7.89 → 7.41 s。实际启用的 8 份旧日志到缓降均值 6.63 s，腕部首帧按冻结 FK 复算偏航差 26.16°。同起点模拟结果如下。

| 配对阶段 | 原路径 | 预对准 |
| --- | ---: | ---: |
| 8 组腕部接管偏航绝对误差均值 | 26.22° | 1.75° |
| 8 组从初始决策到缓降均值 | 6.50 s | 4.88 s |
| 8 组进入缓降时水平差 / 偏航差均值 | 0.85 mm / 0.50° | 0.91 mm / 0.63° |
| 7 组到下探停稳均值 | 17.24 s | 16.30 s |
| 7 组闭爪前相对计划 XY 误差 / 偏航差均值 | 0.39 mm / 0.11° | 0.46 mm / 0.15° |

18:41 两版均双机差超限。其余 7 组中 6 组更快，21:28:45 慢 1.48 s。上述模拟时间不含实际规划开销，同机工作区 8 组各 3 次离线决策新增耗时中位约 47 ms。

**扰动复核。** 8 个起点 × 6 种相机条件。到缓降 48/48 更快。两版均 41/48 到闭爪前，共同通过 40 组。17:55:39 在 25 Hz、56 ms、0.3 px 时新增一次 2.53 mm 双机差拦截，在 25 Hz、65 ms、0.55 px 时反向变化。共同通过组到下探停稳均值 18.01 → 16.44 s，37 快、1 平、2 慢。闭爪前相对计划 XY 误差均值 0.392 → 0.458 mm，最大 0.893 → 1.105 mm，单对最多增 0.771 mm。相对块心 XY 均值 0.813 → 0.863 mm（含主动让位），偏航绝对误差 0.124 → 0.143°，高度绝对误差 0.611 → 0.548 mm。最小指尖侧面/顶面几何净空 4.68 → 4.40 mm。当时保留显式试验开关，当前默认见本节开头。

**并行标定对照。** 另用本机未提交的 `tool_x_xy_mm=1.85` 等运动学改动同时跑两组，27 份仍有 8 份启用，启用组到缓降平均省 1.70 s。扰动回放到闭爪前 41 → 42/48，共同通过组计划 XY 均值 0.421 → 0.473 mm。该标定不属于本次提交。静止目标、合成腕部顶面及编码器模型无法验证真实碰撞、移块时的可见性或成功率。下一步先受监护跟踪对照，再验证下探净空与抬升复核。

**验证。** 冻结基线加本次改动按模块运行单测 408/408 通过，默认轻量 IBVS 4/4、单抓与联动离线预检通过。含并行标定改动的工作区 404/408，通过剔除本次改动复测 399/403，失败项相同（下探反馈 3 项、固定指余量 1 项）。未修改标定或调整断言。未连接设备。

<a id="shallow-grasp-trial"></a>

### 2026-12-22 浅抓参数试验

本地 `task2.json` 试设 `state_machine.grasp_depth_mm=10.0` 和 `gripper_ticks.close_goal_tick=1800`。闭爪目标比上一档 1796 tick 再少合 4 tick，闭爪扭矩上限和持物窗口沿用原配置。对 40 mm 蓝块，规划闭爪 TCP 在实测桌面上方 30 mm，预抓后标称下探 35 mm。联动入口共用这两个参数。

上一档 1796 tick 的主入口 `--dry-run --pick-only` 与 `--dry-run` 均通过。预调角与末段反馈的 42 项测试通过 35 项。仅在测试进程恢复原参数后通过 39 项，另 4 项分别依赖原闭爪目标和历史抓深对应的抬升轨迹。1800 tick 档待单抓试验，本次按组长要求跳过验证。原值 18 mm 和 1792 tick 可用于同摆位对照。

<a id="plunge-trim"></a>

### 2026-12-22 闭爪前自适应微调

**22:01:39 更新。** `run-20261222-220139-t4W3Un` 的 `trim_plateau=false`，第 10 次微调后最后四帧 F3 为 6.86、6.68、6.51、6.51°。程序把在到位容差内的运动也计入停稳，闭爪前高度约 +1.1 mm，闭爪后 F3 又到 5.71°，XY 3.81 mm、Z +3.25 mm，被 3 mm 高度门限拦截，尚未起升。无法仅凭日志分离余动与闭爪接触力。现在精细受守卫下探只在微调冷却结束后确认，连续 4 帧每轴极差不超过 1 格，写入后重计。保持超时、闭爪前后安全复核与微调上限。

用 22 时四份实录的预抓起点，在含并行标定的工作区与去掉本次停稳改动的副本分别运行 `replay_static_pick --sim-root ../kaola-winter-task2-sim --from-plunge --response-sweep --jobs 8 --close-s 0.85 0.95 -- outputs/task2-so101-runs/run-20261222-22{0139,0617,0718,0826}-*`，仿真树 `0a271f7` 只读。两版控制和两档接触均 40/40，模拟入爪至抬升平均用时 12.656 → 12.674 s。新增慢漂单测通过。模拟不复现当晚实物反力，需同摆位实测复核。

**回归。** `.venv-arm/bin/python -B -m unittest discover -s task2_visual_servoing/tests -t .` 403/403 通过。新增 5 项覆盖连续无响应、迟发响应、XY 和高度余量、确认期间回读变化。主入口单抓和联动 `--dry-run` 均通过。

**执行条件。** [分段耗时](#pick-cycle-cost)显示，部分末段连续补偿后五轴反馈仍完全相同。`move_smooth_to` 对带下探反馈的精细运动逐拍记录上次五轴读数变化时的实际微调次数。仅在原有到位、开爪、预紧、冷却及稳定检查通过且肩轴未进入饱和补偿时，才评估提前结束。要求最大关节误差 ≤0.50°、锁点 XY 偏差 ≤1.5 mm、目标高度偏差 ≤2.25 mm，连续 3 次实际微调后五轴读数都未变。随后继续确认 4 帧；读数变化即重计，保留原 12 次上限和闭爪前复核。日志见 [`trim_plateau`](Task2腕部时序与缓降对照.md#plunge-trim)。

**离线对照。** 实机树基线 `f5b88d8`，只读仿真树 `0a271f7`。根目录运行 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick --sim-root ../kaola-winter-task2-sim --near-grid --jobs 10 --close-s 0.85 0.95`，按摆位配对 `grasp_duration_s`（模拟 `pick_plunge` 到抬升完成）。两版均完成 48/48。40 组缩短，8 组相同，均值 12.975 → 12.252 s，配对节省中位 0.975 s。最大下探横偏均 4.091 mm，接触检查两版均 47/48、48/48；0.85 s 的 (300,85,78°) 起升中双指未持续同时接触。两档均无禁止接触。

- 将 `--near-grid` 换成 `--from-plunge --response-sweep outputs/task2-so101-runs/run-20261222-{175539,192911,205644,210345,212636,212953}-*`。在离线进程将 `servo_bus.PLUNGE_NO_RESPONSE_TRIMS` 临时设为 13 作禁用对照。50 对均完成且两档接触检查全过，31 对缩短，均省 0.526 s。19:29 的 10 对均因当前运动学下原预抓起点未到位被拒，改用当时配置 `outputs/kinematics-multisource-20261222/task2.bak-20261222-203316.json` 复核，两版两档均 10/10。
- 单独复核 17:55、19:29 的停稳判据：用当时配置、日志 `smooth_start.target` 建立 `PickEncoder` 原地精细下探，按 40 Hz 向每拍 `check_cancel` 注入同轮 `smooth_settling.actual` 对应五轴 tick。微调分别从 12 降至 6、保持 12。此项固定历史读数，未模拟指令变化后的响应。

**共享实机记录。** 另一个会话使用同一工作树。21:29:53 第 9 次后提前停调，停稳约 1.47 s，F6 持物确认通过，抬升后视觉复核 0/3，桌面检出 0/3。该起点两版各 10 组模拟响应均通过两档接触检查，仿真未覆盖持物视觉。21:31:16 无需微调，复核 3/3。两轮摆位不同，待[同摆位配对](Task2实机调试与协作学习手册.md#plunge-trim)确认节时和持物可靠性。

<a id="pick-cycle-cost"></a>

### 2026-12-22 单抓周期与预调角策略对照

**实录耗时。** 按 `outputs/task2-so101-runs/run-20261222-*/motion.jsonl` 的 `t`，从首次 `state=ACQUIRE_HOVER` 计至 `pick_post_lift_verify`。预调角及直插各取对应 `smooth_start → smooth_done`，直插停稳取首个 `smooth_settling → smooth_done`，已包含在直插内。四轮跨标定版本，仅用于定位耗时。

| 时分秒 | 全程 s | 预调角 s | 直插 s | 其中停稳 s | 抬升后复核 |
| --- | ---: | ---: | ---: | ---: | --- |
| 175539 | 27.94 | 5.24 | 3.19 | 1.80 | 通过 |
| 192911 | 27.06 | 4.60 | 3.68 | 1.78 | 通过 |
| 205644 | 25.56 | 4.68 | 3.67 | 1.77 | 通过 |
| 210345 | 24.40 | 4.69 | 3.71 | 1.78 | 持物倾角差 15.8° 超限 |

四轮直插 `trim_steps=12`。按各轮运动学和日志取整的五轴角复算 TCP 相对下探目标的误差，17:55 第 3→12 次微调首次读回 XY 约 1.03 mm、Z 约 −2.08 mm，19:29 第 9→12 次读回 Z 从 +1.49 降至 −0.33 mm。建议仅在到位、连续稳定、预紧及指尖净空合格时验证按残差收敛提前结束微调；另测高空调姿的速度曲线。实机节时和稳定性待同摆位配对验证。

**只读离线对照。** 基于 `task2@c6b2c86` 与 `codex/task2-sim@0a271f7`，从仓库根目录运行 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick --sim-root ../kaola-winter-task2-sim --near-grid --jobs 6 --pre-tilt-policy min --close-s 0.85`。将 `min` 换成 `nearest` 复现异常。逐例统计用同脚本 `near_grid()`、`PROFILES[0]`（30 Hz、56 ms、无抖动）、`RESPONSE_SCALES[0]`、`trial(..., linked=False, close_times=[0.85], green_pose=None, sm_overrides={"pre_tilt_tilt_policy": "nearest"})`，单列异常并继续其余样本。合成顶面、标称响应、独立接触评分，计时取模拟 `pick_plunge` 到抬升完成的 `grasp_duration_s`，不含 RGB-D 复核。

- 默认 `min` 控制与接触均通过 48/48，最大滑移 1.90 mm。`nearest` 控制完成 47/48，接触全部判据通过 27/48，完成组最大滑移 19.39 mm。47 对均完成控制的摆位平均用时 12.93 → 11.27 s。保留默认选角，近角策略暂缓。
- `nearest` 的 `synthetic/225_-40_78` 在 `servo_bus.py::move_smooth_to` 起升时触发 `UnboundLocalError`。当 `lift_clear_z` 生效且唯一候选量化失败，异常分支可能跳过该候选后继续使用 `ticks`。待验证失败时中止写入及冻结行为，再评估起升提速。

<a id="pre-tilt-plunge-v2"></a>

### 2026-12-22 两段式预调角直插（变体 2）、F6 停稳防空抓与抬升视觉复核

**背景与决策依据**　基于 `task2@93aa6e9` / `1f95c7d` 与 `codex/task2-sim@0a271f7` 只读 P2 自由块接触仿真，对“缓降结束后先在高空预调角再垂直直插”开展了两种变体对照（变体 1 纯开环 `pre_tilt_open_loop` vs 变体 2 定角直插 + `_PlungeFeedback` 轻守卫 `pre_tilt_guarded`）及 592 组对抗扰动与 F6 真实闭爪动力学误判审计：

1. **变体 2 严格优于变体 1**：在 `z_pre = z_top + 25 mm` 按 `policy="min"` 先调至最小可行俯角（常见 `0°–15°`），已将 `near-grid` 最长拉锯从 `651` 拍压至 `≤ 151` 拍、最大滑移从 `4.62 mm` 降至 `1.49 mm`，并把 M2.2 联动转运可行率从 `77.8% / 0%`（绿块 `60° / 2.88°`）跃升至 `100% / 55.6%`。纯开环（变体 1）在近中区存在 `2/48` 提前微触且抗正向视觉偏差明显更弱，故主分支默认采用 **`pre_tilt_guarded`（变体 2）**（保留 `legacy` 与 `pre_tilt_open_loop` 供配置或 `TASK2_PLUNGE_MODE` 切换）。
2. **修补固定指正向误差容忍度（`preferred_fixed_gap_mm: 4.0 → 5.5 mm`）**：`policy="min"` 在 `0°/5°` 竖直抓时原 `4.0 mm` 目标几乎不触发让位，对抗压测暴露 `+2.0 mm` 固定指侧误差下碰块多于 `93aa6e9`。利用活动指侧富裕的 `15–22 mm` 空间将目标固定指间隙提至 `5.5 mm`（上限仍严守 `4.0 mm` 且保留活动指 `≥ 2.0 mm` 净空），实测 `+1/+2 mm` 正向误差零提前碰块，同时 `-4/-5 mm` 反向误差与 `+2/+4 mm` 高度误差保持 `100%` 通过。
3. **加固 F6 持物判定防空抓 PWM 假阳性（`core/servo_bus.py`）**：F6 真实闭爪审计发现原 `close_gripper_and_verify` 在未抵达 `goal_tick` 且未检查指爪速度停稳前即累计 `loaded_frames`，在 STS3215 PWM 占空比负载语义下连纯空抓（`rise=0`）都能瞬间误判 `holding=True`（全量对抗 `fp_lifted = 67.8%–91.0%`）。新增 `holding_max_tick_delta=1` 与 `holding_settle_s=0.15`，要求抵达 `close_goal_tick=1792` 且相邻帧 `|Δtick| ≤ 1` 后才累计确认并驻留 `0.15 s`，彻底消灭空抓 PWM 误判，同时为 `0°/5°` 竖直抓补齐压紧时间消除 `0.85 s` 起升接触微抖。
4. **新增抬升后同步 RGB-D 视觉复核（`perception/cube_model_rgbd.py` + `scripts/run_task2_pick_stack.py`）**：因单自由度 F6 编码器在物理上无法区分正常夹持与撞翻（`97.6°`）/斜咬（`±15–20°`）/浅捏（`+10–14 mm`）（纯力矩下仍有 `30.6%–50.0%` 误判），新增 `verify_post_lift_grasp_rgbd` 与配置段 `state_machine.post_lift_verify`（默认 `enabled=true`，3 帧至少 2 帧有效、桌面无残留蓝块、底面离桌 `≥ 20 mm`、相对 FK 偏移 `≤ 15 mm`、倾角/偏航差 `≤ 15°`）。全流程与 `--pick-only`（非 `--track-only`）在 `M2.1 lift` 结束后统一切回 Gemini 同步 RGB-D 执行复核，未通过则抛异常中止并由 `live.cleanup()` 保夹爪目标冻结原地（不松爪）。

**本次离线验证结果（2026-12-22，未连接真机、未改 Task 1 或仿真树）**

- **单元测试**：`.venv-arm/bin/python -m unittest discover -s task2_visual_servoing/tests -t .` **375/375 PASS**（含新增 `test_pre_tilt_plunge.py` 10 项单测，覆盖两段规划、开环/守卫安全停机、F6 空抓 PWM/慢滑脱拒判、5 类合成 RGB-D 抬升视觉复核及 `--pick-only` 失败保力矩冻结）。
- **入口预检与轻量仿真**：`run_task2_pick_stack --dry-run`、`--pick-only --dry-run`、IBVS 离线仿真 `4/4` 通过（PBVS 控制层未改动，M2.2 回归已含于上述 `375/375` 全量单测）。
- **`task2-sim` P2 自由块接触验证（`preferred_fixed_gap_mm=5.5`）**：
  - 实录预抓 `--from-plunge --response-sweep --max-dual-camera-xy-diff-mm 10.0`（8 份历史实录 × 10 响应 = 100 组）：**100/100** 完成，`0.85 s` 与 `0.95 s` 均 **100/100** 通过 P2 严格接触、**0 提前碰块**，最大滑移 `1.97 mm / 1.81 mm`。
  - 近中区 `--near-grid`（48 组，同时修复 `replay_static_pick.py` 2D 薄片渲染 `render_top` 误开 `fit_3d_cube=true` 导致的 5 例合成超时）：**48/48** 完成，`0.85 s` 与 `0.95 s` 均 **48/48** 通过 P2 严格接触、**0 提前碰块**，最大滑移 **`1.49 mm`**、最大下探横偏 `3.805 mm`、最大下探写步 `151`。
  - 对抗扰动 `S0/S1/S3` 抽验：未重标历史实录被双相机 `2.5 mm` 门卫 100% 拦截；放行的合成摆位在 `dn=+1/+2 mm` 均 **0 提前碰块**，`S0_zero_pick` 在 `0.95 s` 达到 **100%**（`5/5`）。

**此前暂缓记录（后续已恢复专项排查）**　按组长要求，下方 [`#handeye-215350`](#handeye-215350) 暴露的 `T_tool_cam` 多姿手眼重标跨姿态偏差与固定指轮廓问题目前较大，**本轮不予修改，明确登记为高优先级重点待修对象，留待后续专项排查修复**；修复完成前保持 `pre_tilt_wrist_recheck=false`、`wrist_camera.json` 不变与暂停实机抓取。

<a id="low338"></a>

### 2026-12-22 低位专项补采设计（尚未上机）

- 原两轮肩轴最高约 −6.5°，未覆盖碰块前 +24.04°。原 24.86 mm 棋盘在目标下难以完整入画，改用 [10 mm 小格纸](low338-10mm-A4.pdf)，放置和复现见[可复制交接](Task2低位手眼补采交接.md)。本次只做空爪观察，不重放下探或闭爪。新对话仅采集与计算，原对话汇合高低位、历史实录及夹指净空后最终判断。
- `capture --low338` 固定顺序。01/15 为同一过渡姿态，02/03/04 分离 F2，04/09/10 分离 F3，05→06 和 07→08 分别从 F1 两侧回到 04，11 改 F4，12/13 改 F5，14 为肩肘组合。姿态选择围绕第 338 帧，局部覆盖有限。求解同时保留重复观测，留一按 12 组相同关节目标划分。解标为 `diagnostic_only`，禁止 apply。实际接近方向仍要结合编码器回读与残差判断，不能直接等同回差。
- `--board-only` 只连接 Gemini。实采要求空爪全开且已在 home，重新锚定后检查整圈棋盘外沿、夹指遮挡、五轴限位、工作区及去回路径。沿用 observation_start 的 43.6 mm 包络高度下限，运动时也传入 step_guard。板位偏差、锚定 RMSE 等筛选值为本轮工程选择。实际机位、读回、供电和周边障碍必须现场核对，不把离线预览等同实机放行。
- 基于 `d3710a2` 的离线验证，标称 (341,180) mm、−24°、板厚 0.1 mm，按本地舵机校准限位核对 15 姿及 16 段，最小内角点边距 121.4 px，外沿 72.8 px，间隔 ≤0.5° 采样路径最小包络 Z=48.91 mm。使用前次 Gemini 内参和外参、现腕部模型合成投影，外置及 15 张腕图均检出 40 点。全量单测 377/377 通过，模拟设备跑通采集、分组留一及拒绝写回；实际小格打印、机位识别、舵机响应和结果均待测。

<a id="low338-field"></a>

### 2026-12-22 low338 板位预检、起姿拦截及上力矩

- 组长测得图案 90×60 mm（9×6 格），小棋盘纸直接贴桌，格宽 10.00 mm，普通 A4 纸厚按 0.10 mm。固定后以 `capture --low338 --board-only --square-mm 10.00 --board-thickness-mm 0.10` 复测，记录在 `outputs/wrist-handeye-calib/check-low338-20261222-154542`。Gemini 板心 (335.01, 184.48, −0.50) mm，偏航差 −2.40°，40/40 角点，PnP RMSE 0.081 px，15 姿视野与转移检查通过，最小预计内角点边距 104.7 px。
- 组长在场监护并授权 Codex 启动单次采集，`low338-20261222-154819` 在起姿 `check_step_safety` 处报 `Joint angle exceeds effective bounds`，触发异常保持分支，未进入拍摄轨迹或记录腕图。随后只读得到 F2 −104.044°（下限 −95°）、F3 +93.451°（上限 +87°）、夹爪 1537 tick（全开 2150±10 tick），模型开爪包络最低 11.25 mm。两轴超限且净空低于起身检查门限。保留失败目录。由现场按恢复流程回第一观察位并确认空爪全开，再只读复核角度、夹爪与净空，条件满足后用新目录采集。
- 组长调整位姿后要求上电。上力矩前六轴均关闭且仍存旧目标，实测限位与净空通过。沿用 `SO101ServoBus.configure_servo_mode`，以实测位置设置保持目标，回读后逐轴使能。结束时六轴力矩均为 1，保持目标与实测 tick 全部一致，上力矩操作前后五轴最大读回变化 0.000°，夹爪变化 0 tick。已释放串口并保留力矩。F4 实测 72.923°（第一观察位 85.840°），夹爪 1877 tick，待归位和确认全开，本次未启动采集。

<a id="low338-capture"></a>

### 2026-12-22 15:54 low338 受监护采集（12/15 姿）

- 从抬高位走 `observation_path` 恢复第一观察位，停稳后原位全开。启动前最大角误差 0.226°、开爪 2144 tick。使用 `capture --low338 --square-mm 10.00 --board-thickness-mm 0.10 --settle-s 0.8`，记录在 `outputs/wrist-handeye-calib/low338-20261222-155428`。Gemini 板心 (335.06, 184.50, −0.48) mm，偏航差 −2.41°，PnP RMSE 0.078 px。12 张腕部原图均可解码且各记录 40 个角点，实拍最小边距 127.52 px，采样窗口最大关节漂移 0.000°。
- 第 12 姿到第 13 姿为 F5 目标约 −64.5°→−34.5°，进入第 13 姿时 `move_smooth_to` 报 `No adjacent tick goal satisfies pose and step limits`。第 12 姿拍摄反馈的最低开爪包络 46.83 mm。停止后角度约为 [−35.824, 25.802, −16.527, 69.143, −64.659]°，开爪 2146 tick，最低包络 39.28 mm，三次读回稳定，肩/肘实测各高于目标 7/4 tick。六轴力矩维持，已释放串口。包络低于 43.6 mm，现有空爪归位路径拒绝。现有记录不足以定位拒绝前最后一个候选或确定肩肘偏移发生时刻。
- 离线按 ≤0.5° 间隔对照第 12→13 段，标称路径最低包络 48.91 mm，从第 12 姿拍摄反馈到目标最低 46.83 mm，固定该反馈的 F1–F4 仅扫 F5 最低 45.48 mm，均通过几何守卫。从停止后读回角起步最低 39.28 mm 被拦截。该对照覆盖几何检查，拒绝时的实际目标、反馈和量化候选仍缺记录。
- 04/06/08 原始同角点 RMS 差分别为 04→06 2.465 px、04→08 1.343 px、06→08 3.210 px。06→08 的编码器差为 [−0.176, 0, 0, 0, 0]°。会话未生成 `meta.json`，缺 13–15 姿和 01/15 往返配对。保留原始记录，未进行手眼求解、三门验收或配置写回。现场恢复至第一观察位后，先离线定位 12→13 段拒绝条件，再安排完整新一轮。

<a id="low338-resume"></a>

### 2026-12-22 第 13 姿量化拒绝复现及分段补采评估

- 使用原会话第 12 姿的 `ticks_after` 解码角，以及实际停机读回对应的 F2 +14、F3 +7、F5 +1 tick（相对第 12 姿采样）分别调用 `SO101ServoBus._quantized_goal`。只读取本地校准，保留真实量化和 observation 净空检查，给出 F5 单 tick 邻步。第 12 姿样本可发一步；停机角下 48 个候选均触发净空检查，并抛出与现场相同的量化错误。第 12 姿采样最低包络 46.83 mm，单独代入停机 F2 降至 41.22 mm，单独代入停机 F3 为 44.86 mm，同时代入为 39.29 mm。肩轴偏移足以复现拒绝，腕轴目标跨度与标称几何均可行。缺少报错拍的实测与前次指令，无法定位触发前最后一个状态或判定偏移起因。
- 原 12 姿由 `_load_session_samples(..., redetect=True)` 重检，每姿 40 点，角点 ID 与缓存一致，坐标差 0 px，全部目标角及角色符合路线。16:10 只开 Gemini 的复测 `outputs/wrist-handeye-calib/check-low338-resume-20261222-161052` 仍为 40 点，PnP RMSE 0.078 px。与原锚定中心差 0.036 mm，姿态差 0.048°，同编号角点 RMS 差 0.065 px。直接保留原 12 姿及其锚定，正式补采前再次核对机位和板位，另存 13–15 姿及第二锚定。完整后新建带两段来源的合并目录，不回填或覆盖原会话。按 12 目标组求解与验收，01/15 标注为跨恢复前后配对。若机位或板位改变，须另评原数据能否合用。
- 探索路线从第一观察位走 01/15 共用高位过渡，保持 F1–F4，先在高位将 F5 转到第 13 姿目标，再进入原 13→14→15→home。标称高位转腕最低 93.85 mm，进入第 13 姿最低 48.91 mm。用停机时的 F2/F3 代入第 13 姿约为 37.99 mm，故保留实时净空守卫，需受监护实测。复查从臂仍停在约 [−35.824, 25.890, −16.527, 69.143, −64.659]°，开爪 2146 tick，最低包络 38.89 mm，六轴保力矩。现有自动归位入口仍拦截。待现场恢复第一观察位后才能开始补采，未重启实机运动。
- 组长指定仅本次补采使用 35 mm 包络门限。以进程内临时守卫调用 `resume_open_pose` 做只读预检，现姿 38.888 mm 通过该门限，F2 与原保持目标差 0.703°，仍报 `Joint step 0.703° exceeds 0.550°`。高位转腕的三姿路线离线最低 48.913 mm，叠加目前读回相对低位目标的固定 F2/F3 偏差时最低 37.602 mm。固定偏差用于压力对照，实际进入和停稳仍需逐步核对。未改通用配置和代码，预检退出后验证默认守卫仍为 43.6 mm 口径。待现场恢复到第一观察位、空爪全开后，用本轮临时门限尝试补采，结束时退出对应进程。
- 组长确认托稳后卸下六轴力矩，读回六轴均为 0。现场抬高并确认完成后，以默认净空门限核对新位姿，通过后以六轴实测 tick 写入保持目标再恢复力矩。上力矩前后读回五轴变化 0.000°、夹爪变化 0 tick，六轴力矩回读均为 1。结束位姿约 [−13.758, −58.154, 36.132, 69.231, −91.121]°，开爪 2030 tick，最低包络 161.528 mm。串口已释放。以该读回离线核对抬升及转向第一观察位两段均可行，本阶段尚未发归位或采集指令。

<a id="low338-combined"></a>

### 2026-12-22 16:25 low338 补齐三姿与离线诊断

- 补采保留原会话 `outputs/wrist-handeye-calib/low338-20261222-155428` 的 1–12 姿与 Gemini 锚定。准备阶段回第一观察位并张爪，即时反馈为 2139 tick，低于全开容差下沿 1 tick，停在 Home。停稳只读复查为 2146 tick，最大角误差 0.266°，保留 `low338-supplement-20261222-162507` 的准备日志。正式补采目录 `low338-supplement-20261222-162551`，棋盘格宽 10.00 mm、厚 0.10 mm、每姿额外静置 0.8 s。Gemini 锚定 RMSE 0.075 px，和原会话中心差 0.054 mm、角点 RMS 差 0.088 px。
- 实机空爪在 Home 起步，先到 01/15 的高位过渡，再于高位转 F5 至第 13 姿角度，随后走原 13→14→15→Home。补采进程内用 35 mm 守卫，本次运行脚本快照 `capture_supplement.py` 随实采数据保留。运动日志按记录角复算最低约 46.45 mm，零净空拒绝。第 13/14/15 姿采样时最低包络分别为 49.16/65.59/95.04 mm。结束 Home 最大误差 0.225°，夹爪 2146 tick，保持力矩并释放串口。补采进程退出后以独立进程复核默认守卫为 43.6 mm。
- 合并 `outputs/wrist-handeye-calib/low338-combined-20261222-162551` 保留两段来源及两次 Gemini 锚定。逐文件验证腕图和关节记录与来源一致，`solve --redetect` 重检 15/15 姿各 40 点，最小边距 109.60 px，采样窗口最大漂移 0.000°。结果标记 `diagnostic_only`，按 12 个目标组留一。自由解/分组留一/Gemini 锚定解 RMSE 为 1.868/2.764/2.659 px。06→08 的 F1 差 −0.176°，角点差 3.210 px，扣除模型预测的编码器变化后为 1.606 px。01→15 为跨时段配对，原始/扣除后分别为 2.434/4.709 px。
- `verify --solution` 三门均拒绝。Gate 1 分组留一 2.764 px 超过 2.5 px。Gate 2 PCB X −6.00 mm（CAD −10.40±1.00 mm），固定指覆盖 p95 16.09 px，实拍 15/15 可测、0/15 达标。Gate 3 的 3 份跨 F5 实录中位差分别 4.31/3.32/3.29 mm，均超过 1.5 mm。保留 `solution.json`、`verify_report.json`、`gate2_jaw_tips_zoom.png` 和运动记录，未写回外参。原对话可结合高位实录作最终判断。

<a id="hover-hand-193056"></a>

### 2026-12-22 19:30 初始悬停移块遮挡与超时

- 实录 `outputs/task2-so101-runs/run-20261222-193056-aa2J8H`，M2.1 静止抓取，裸桌自检通过，运动期 Gemini 848×530 单 RGB，桌面 Z −2.200 mm。两次初始悬停分别在停稳阶段和第 101/115 步后取消，均确认冻结。未进入腕部跟踪。运动内没有保存触发取消的逐拍判据，无法区分瞬时缺测、目标位移或超龄。
- 用 `task2@5a69ea0` 离线复算。按 `motion.jsonl` 的 `sample_id` 配对 `pick_sample` 和 `pick_decision`，用 `decision_s - gemini_frame_s` 计算决策时帧龄。沿用 `scripts/replay_pick_rgb.py` 的相机模型与工作区，取本轮 `pick_table.table_z_mm`，将各 `gemini_npz` 的 `bgr` 和 `robot_mask` 送入 `detect_blue_cube_from_rgb`，在 `fit_pick_patch` 返回前检查拟合指标。首拍无图，余下 28 次采样共 27 张不同图，帧龄 32.6–120.2 ms，检测有无与实录 28/28 一致。
- 样本 2、28 定位成功，两次中心相距 32.8 mm。原图可见手指移动蓝块，样本 3–27 和 29 的边缘 RMSE 为 2.59–6.02 px，均超过 2 px，另有 10 次 IoU 低于 0.76。样本 28 误差降至 1.65 px 后重新规划，样本 29 手指再次遮角，帧龄 57.3 ms、IoU 0.865、可见边比例 0.896、误差 3.05 px，故无估计。检测失败时采集线程清空旧坐标。
- 旧版 `control/m21_state_machine.py` 的 `complete_action` 在初始悬停中断后保留 `ACQUIRE_HOVER` 和 `_entered`。末次决策距首次 8.91 s，距上次有效决策仅 2.61 s。`_advance` 在缺测且状态累计超过 `recovery_timeout_s=7` 时报告 `No fresh Gemini cube estimate for acquisition`，不能据此推断连续断流 7 s。保留 `external_max_age_s=0.25` 与轮廓门限。建议后续分别记录运动取消分支、最近有效检测时刻和状态耗时。未改实机逻辑，未现场复测。

**12 月 22 日连续缺测修复（离线）**　实机定高初始悬停从首个没有合格 Gemini 定位的决策开始计时，重获后清零。保留运动取消、过滤门限、总时限和独立的 `LOST_RECOVERY` 限时。仅计时修复版本 `2a88ea8` 按上述实录逐拍输入关节角、`read_end_s` 和原图复算的带时间戳检测，按两条 `freeze` 回报动作中断，前 28 拍动作一致，第 29 拍由 ABORT 变 HOLD。续接空观测 +6.99 s 仍 HOLD、+7.01 s ABORT。回归见 `tests/test_m21_ibvs.py` 的 `test_initial_hover_*`。未连接实机。

<a id="partial-edges"></a>

### 2026-12-22 Gemini 单凹口遮挡定位与连续缺测联合复测

- 运动期单 RGB。立方体投影应为凸形，`_occluded_edge` 用凸包找单个未被机器人或工作区遮罩解释的凹口。深度至少 3 px 且达到短边 5%，面积至少为轮廓 1.5%，以剔除锯齿及 18:41 暗面细缝。只将凹口及外侧缺色区标为未知，保留所有实测蓝色，按同帧剩余边重新拟合。仍要求边缘 RMSE ≤2 px、顶面支持 ≥40%，另要求已知区 IoU ≥0.85、可见边 ≥55%、完整轮廓内蓝色 ≥65%。多候选不做遮挡补检。
- `detect_blue_cube_from_rgb` 默认拒绝该凹口，显式 `report_partial=True` 可返回独立的 `PartialCubeObservation`。采集端只将其写入 `DetectionFrame.partial_cube`，时间戳随原帧，清除旧的常规估计。详见[字段与回放](Task2腕部时序与缓降对照.md#partial-edges)。不交给运动、腕部补检、移位守卫或超时清零。仅凭凹口无法判断人手，静止缓降与末段原本只检查外置取流的路径未增加人手保护。
- 用 `.venv-arm/bin/python -m task2_visual_servoing.scripts.replay_pick_rgb outputs/task2-so101-runs/run-20261222-193056-aa2J8H --observations` 复测，按原图去重。原先 2/27 张常规定位，新版 1 张常规、26 张遮挡、0 张缺失，恢复原先漏掉的全部 25 张。遮挡边缘误差 0.53–1.11 px。样本 20–29 的 XY 相对其中位数最大差 0.19 mm，仅反映此段波动，无位置真值。联合回放沿用原日志时刻、关节角和第一次取消，样本 28 仍遮挡，故 28、29 均为 HOLD；29 距首个缺测决策 3.68 s。模拟再等 1 s 后补入刷新时间戳的首个常规观测，可重新规划。首次分歧后未模拟新的机械臂轨迹。
- 同日对照（`pick_sample` 与 `descent`）。18:21、18:41、19:29 共 456 张，常规定位仍为 455 张，1 张缺失。19:37 共 354 张，原先 349 张有定位，新版 348 张常规、3 张遮挡、3 张缺失。样本 162 转为遮挡，163、363 新增遮挡定位。
- `tests/test_pick_rgb_guard.py` 的 `test_partial_edge_observations_are_not_motion_estimates` 用三处 XY、六种偏航、每幅图八个边缘位置去掉半径 12 px 的圆，合成 144 张已知真值。用 `2a88ea8` 检测器对照，原先定位 6 张。新版 143 张遮挡、1 张浅凹口仍为常规，遮挡 XY 误差中位 0.29、P95 0.54、最大 0.82 mm。覆盖率提升不能等同于可运动帧增加。全量单测 388/388、IBVS 离线仿真 4/4、两种 `--dry-run` 通过，未连接真机。下一步按[受监护复测](Task2实机调试与协作学习手册.md#acquire-wait)做独立遮片对照。

<a id="local-pan"></a>

### 2026-12-22 斜放双机差与局部肩回转补偿

**现场与回放范围**　`outputs/task2-so101-runs/run-20261222-*`，多源运动学 `c6b2c86` 生效后共 6 组。表内为最后锁点周期，差值为腕部减 Gemini 的 XY 范数。Gemini 偏航以正方形 90° 对称计，角度取末段约值。位置和朝向同时变化，无法从这些样本单独归因到物块转过 90°。

| 时间 | XY 约值 mm | 偏航 | 实录 mm | 双机回放 mm | 等效 J1 | 实录结果 |
| --- | --- | --- | --- | --- | --- | --- |
| 20:56:44 | 266, 39 | 2° | 1.04 | 0.77 | −0.076° | 完成单抓 |
| 21:00:19 | 344, 144 | 2° | — | — | — | 25° 悬停 IK 无安全解，未进入缓降 |
| 21:01:20 | 281, 127 | 31° | 2.82 | 0.92 | −0.506° | 双机中止 |
| 21:02:14 | 254, 147 | 49° | 3.84 | 1.69 | −0.547° | 双机中止 |
| 21:03:03 | 254, 79 | 43° | 2.61 | 1.71 | −0.283° | 双机中止 |
| 21:03:45 | 247, 80 | 10° | 1.84 | 1.02 | −0.229° | 抬升后倾角差 15.8° 超过 15° |

**证据与选择**　三个被拒周期基座系差均指向 +X、−Y，工具系 X 分量 −2.76 / −3.81 / −2.56 mm。21:02:14 编码器停稳，去掉 YOLO 仅重跑 HSV 与立体轮廓仍约 3.8 mm。对照 Gemini 末 4 张照片中固定指 STL 尖端可见边至蓝色掩膜边界的截断距离（上限 5 px），三组均值约 1.30 → 1.15、1.38 → 1.11、1.05 → 1.01 px。仅能支持修正方向，不能证明 J1 有机械故障。扩大关节倾角联合拟合的试算会恶化 P1-1 或低位棋盘格，保留原刚体标定。

**实现**　将残差沿 J1 转动切向投影，三组末段估计需要约 −0.59°、−0.89°、−0.65°。按这批偏差集中的姿态选取单个高斯函数，峰值保守取 −0.60°，按历史棋盘格和实录回放筛选带宽。输入 `u = model_sign * q_motor_deg`，中心 `[-40,-10,25,60,-80]`，标准差 `[12,30,40,30,25]`，均为度。在 `effective_model_deg` 的 J1 上加 `peak_deg * exp(-0.5 * sum(((u-center_deg)/sigma_deg)^2))`。峰值校验 ±0.65°，带宽各 10°–45°。无配置时回到原模型。无新增时钟、历史状态或实时 Gemini 反馈。相机用曝光插值角，TCP 和规划用各自的关节角。FK、IK、避障投影、IBVS/PBVS 微分几何与多源求解统一口径。多源验收报告记录该配置，常规 apply 拒绝不匹配的旧报告。

**离线验收**　[双机回放命令与字段](Task2腕部时序与缓降对照.md#dual-replay)。CPU YOLO 442 帧，Gemini 辅助重获 11 帧，5 段均有门限读数并生成计划。独立用末帧腕图关闭 YOLO 复算两段路径，每相邻路点间均分 9 段，按腕部和外置两种物块假设核对张爪 CAD，五组最小间隙分别 5.48 和 3.74 mm。无真实接触、回差或负载证据。

- 复跑 `.venv-arm/bin/python -m task2_visual_servoing.scripts.calibrate_kinematics_multisource verify --solution outputs/kinematics-multisource-20261222/solution.json --out /tmp/task2-pan-verify.json`，原四门通过。P1-1 3.25 px，low338 XY 0.62 mm、dz −0.96 mm。历史 14 组最大组中位 1.86 mm、最大单帧 2.12 mm，固定指法向 [−2.07,+1.48] mm。18:21 中位从 0.72 增至 1.15 mm。原 4 组时间留出重拟最大组中位 2.395 mm、最大单帧 2.794 mm，左区留出最大组中位 1.008 mm。留出门按组中位检查，实机仍逐次按 2.5 mm 拦截。局部参数参考了当日晚间数据，上述留出仅评价固定补偿下的刚体重拟，不能当作新补偿的独立盲测。
- 官方手眼 `verify` 8 组最大组中位 1.56 mm、单帧 2.22 mm。手眼 `capture --dry-run`、两种主入口预检、398 项单测（按模块）、IBVS 4 项通过。更新旧实录的 IK、净空及冻结横偏期望，时延合成固定原激励起点以保留相同 tick 量化相位。新增 4 mm 异常仍拒绝的回归。
- 新增两组回归。实录测试按五组各抽三帧关闭 YOLO 重跑，最大组中位 2.023 mm、最大单帧 2.247 mm，满足原定位及固定指法向验收。合成对照 `test_same_center_yaw_sweep_at_three_recorded_arm_poses` 固定三个被拒周期的 XY 和关节角，按 0°–90° 每 15° 渲染一次，两路均正常定位，最大差约 0.16 mm。该对照共用同一 FK，只检查理想轮廓的角度敏感性。
- 本树 P0 联动用例原蓝绿块中心 (221,−65) 与 (239,−27) 实体相交，原粗深度检测偏心，开关补偿均触发 3.37 mm 拦截。将蓝块 Y 改为 −90 mm，M2.1 用定高双 RGB、腕部完整轮廓。单独复跑联动通过，最终 0.130 mm、0.235°，其余 8 项 PBVS 已分别通过。仅是合成回归，不证明实机标定精度。

**未验收**　样本参与经验选参，未采集新实机数据。新机位、不同方向靠近、极端转腕和持物形变均可能改变残差。21:00 远伸逆解及 21:03 抬升倾角另查，暂按[同中心复测步骤](Task2实机调试与协作学习手册.md#local-pan-check)验证。

<a id="kinematics-multisource-tilt"></a>

### 2026-12-22 跨工作区双机系统差根因定位、关节轴倾角建模与多源运动学精修

- **问题与排除项**　修复 YOLO-Seg LetterBox 后，近中/远区多点实录仍呈稳定跨工作区双机系统差：`run-20261222-184122-gW5jx2`（`Y=-42 mm`）达 `5.74 mm`、`182140-eHDA54`（`Y=+48 mm`）`3.46 mm`、`193706-9SVuye`（`Y=+199 mm`）`3.73 mm`，而 `192911-FKkOc4`（`Y=+173 mm`）仅 `1.68 mm`。离线取证排除了两项常见怀疑：① **双机视觉感知正常**：所有极端样本的 Gemini 3D 轮廓 IoU 为 `0.90–0.95`、腕部 3D 拟合 IoU 为 `0.95–0.97`；② **机械重复性良好（非随机回差）**：`214839` 与 `215350` 两次独立采集同姿重复性仅 `0.09–0.42 mm`，却呈现完全一致的 `4.15 mm` 零 Gemini 板内散度；③ **单修 `T_base_ext` 不可行**：会破坏 P1-1 ArUco（`2.69 → 7.97 px`）且无法消除零 Gemini 板内散度。
- **两层叠加运动学根因**：
  1. **P1-1 零位/底座残差（`~2–3 mm`）**：12-18 P1-1（20 姿 ArUco）未标定 `F5` 零位（`model_zero_deg[4]` 冻结在 `0.46°`，实差约 `+1.69°`），且 `base_mount_transform` 吸收了过大的 `-3.61°` 俯仰角，导致 3 组棋盘格 Z 均偏低 `-1.33~-2.51 mm` 且跨 `F1/F5` 产生 `2–3 mm` 偏移。仅重拟 `Twb(5DoF)+dq+kf` 可把所有 13 组实录的径向误差压至 `±0.4 mm`，暴露出纯切向线性残差。
  2. **3D 打印肘/腕关节轴面外非正交倾角（`~2–3 mm` 纯切向）**：零 Gemini 板内散度与 `F3`（`elbow_flex`）相关性最强（`r = -0.767`）；在 `base_link` 零位检查各轴共线性（剔除与 `dq1/dq4` 共线的 `J2_rx`、`J5_rx` 及近似为零的 `J2_ry`、`J5_ry`），保留肘/腕 4 个严格非冗余面外倾角 `J3_rx, J3_ry, J4_rx, J4_ry` 即可完全闭合全工作区，且 4 个参数在全部交叉验证折上保持 `9–29σ` 稳定。
- **代码与配置落地（方案 A，未改 Task 1 `config/`、`src/`、`wrist_camera.json`、`gemini305_calibration.json` 与 `2.5 mm` 门卫）**：
  1. **可选静态关节轴倾角建模**：在 [kinematics.py](../task2_visual_servoing/core/kinematics.py) 与 [loader.py](../task2_visual_servoing/config/loader.py) 新增向后兼容的可选配置项 `geometry.joint_axis_tilt_deg`（`(5, 2)` 单位 deg，范围 `[-10, 10]°`，缺省全零），在 `SO101Kinematics.__init__` 中复制 `_load_chain` 结果并将 `Rotation.from_rotvec([rx, ry, 0])` 静态右乘到 `chain[:5]` 的 `origin[:3, :3]`（零运行开销，FK、重力力矩、解析雅可比 `Jc/Jtcp/Jtilt/Jyaw`、IK 与净空包络自动一致）。
  2. **可复现多源精修与四重硬验收工具**：新增 [calibrate_kinematics_multisource.py](../task2_visual_servoing/scripts/calibrate_kinematics_multisource.py)（`solve / verify / apply`）与单测 [test_kinematics_multisource.py](../task2_visual_servoing/tests/test_kinematics_multisource.py)。锁定 `T_tool_cam` 与 `T_base_ext`，联合 3 组棋盘格（45 姿）+ P1-1 ArUco（20 姿）+ 15 组跨区静止蓝块实录精修得到 `dq = [-0.53, -0.76, +0.12, -0.62, +1.69]°`、`kf = [2.01, 1.73] deg/(N·m)`、`J3_rx = +0.281±0.030°`、`J3_ry = -0.702±0.024°`、`J4_rx = +0.900±0.051°`、`J4_ry = +0.621±0.051°`（条件数 `3137`）。四重硬验收全过并原子写回 [task2.json](../task2_visual_servoing/config/task2.json)（旧配置备份于 `outputs/kinematics-multisource-20261222/`）：
     - **Gate 1（棋盘格 3D + P1-1）**：P1-1 RMSE **`3.25 px`**（`≤ 3.5`），`214839/215350` XY 中位 `1.86 / 1.66 mm`（`dz = -0.28 / -0.05 mm`），`low338` **`0.49 mm`**（`dz = -0.95 mm`）。
     - **Gate 2（全工作区 14 组 `WristBlueTracker` 端到端 + 官方手眼 Gate 2/3）**：14 组跨区中位 **`1.14 mm`**、最大组中位 **`1.90 mm`**（`< 2.2`）、最大单帧 **`2.29 mm`**（`< 2.5`）、固定指法向 **`[-2.22, +1.03] mm`**；关键新实录 `184122 (Y=-42): 5.74 → 0.46 mm`、`182140 (Y=+48): 3.46 → 0.72 mm`、`192911 (Y=+173): 1.68 → 1.86 mm`、`193706 (Y=+199): 3.73 → 1.88 mm`；官方手眼 Gate 2（`p95=0.00 px`）与 Gate 3（8 组跨 `F5` `74.8°` 最大中位 **`1.50 mm`**、最大单帧 `2.31 mm`、法向 `[-2.05, +0.07] mm`）双通。
     - **Gate 3（严格留出泛化）**：时间留出（仅用 `<= 12-21` 数据训练，12-22 全部 4 组完全盲测）最大组中位 **`2.35 mm < 2.5 mm`**；左区 `Y < 100 mm` 全盲留出最大组中位 **`0.76 mm`**。
     - **Gate 4（抓取净空）**：全工作区 4 个代表摆位 `15°` 抓取 IK 全部可达且物理包络净空 `> 10 mm`。
  3. **持物竖直窄带内腐蚀回退**：在 [cube_model_rgbd.py](../task2_visual_servoing/perception/cube_model_rgbd.py) 中，仅当持物模式（`expected_tilt_R` 与 `ignore_mask` 均非空）且 `erode_px > 2` 导致 `7–8 px` 窄可见带被 `7×7` 腐蚀抽空（`< 22 px`）时，安全退至 `2 px`（`5×5`）内腐蚀，修复远伸竖直/5° 落放末端漏检（`far_workspace_tilt_fallback` 由 5 次回抬失败转为 `0` 回抬 `0.115 mm` 通过）。
- **离线验证（未连接真机）**　全量单测 **394/394** 通过（同步更新 7 个历史测试中绑定旧 FK 坐标/Z 偏的数值期望，未放宽任何生产安全门限）、两种 `--dry-run`、手眼 `capture --dry-run` 与官方 `verify`、IBVS `4/4` 与 PBVS `far_workspace_tilt_fallback` 全部通过。下一步由组长现场监护用 `pick --track-only` 在左/中/右多摆位实测复核。

<a id="yolo-letterbox-fix"></a>

### 2026-12-22 腕部 YOLO-Seg LetterBox 掩膜裁边修复与 18:21 双机差排查

- **现象与复盘**　新多源手眼外参移块至近中区 `(285.1, 48.0) mm` 试跑 `run-20261222-182140-eHDA54` 时，预抓前双机门卫报 `Dual-camera XY mismatch 4.09 mm > 2.5 mm`（`base dxy=[+2.89, +2.90] mm`）中止；对照上一轮远伸区 `(306.4, 116.0) mm` 成功单抓 `175539`（缓降中位 `3.10 mm`，仅末帧压线 `2.482 mm` 过关），核对同步帧确认 Gemini 机位未移（跨日背景 `< 0.6 px`、裸桌 `0.29° / -0.56 mm / 80.6%`）、腕部支架未松（零 FK 固定指 `p95_out = 0.00 px`）、中止帧静止（`dq = 0`）。
- **两项根因拆解**：
  1. **软件缺陷（`+1.57 mm`）**：`YoloBlueGate.predict_masks`（`retina_masks=False`）对 `384×640` 推理画布（内含 `1280×720` 等比缩放的 `360×640` 图像及上下各 `12 px` LetterBox 灰边）直接调用 `cv2.resize(..., (1280, 720))`，导致掩膜向图像中心 `y=360` 纵向压缩 `6.25%`：目标在图像下部（如帧 1001 `y ∈ [396, 612]`）底边被裁掉 `~13 px`（膨胀 `5 px` 后仍缺 `8 px`、`1,824 px`），把 3D 拟合拉偏 `+1.57 mm`、IoU 从 `0.966` 降至 `0.934`；目标在图像上部（如 `ACQUIRE_HOVER`）则反向拉偏 `-1.32 mm`。
  2. **跨工作区系统差（`~3.0 mm`，待下一步离线排查）**：关闭 YOLO 门控后帧 1001 仍有 `[+1.29, +2.70] mm`（`2.99 mm`），与 `low338`（`Y=+185`，`0.89 mm`）、Gate 3 远伸 8 组（`Y=140–166`，`0.29–1.99 mm`）及 `214839/215350` 高位棋盘（`Y=-23`，`4.38–4.50 mm`）呈连续空间梯度，源起今天单独更新 `T_tool_cam`（`dt = 6.64 mm`）而 `T_base_ext`/P1-1 仍停留在 12 月 18 日配旧 `T_tool_cam` 的标定解。
- **对抗审查与最终修复**　初版曾尝试在 `_hsv_blue_mask` 用连通域恢复被裁边缘，经 1 轮 Codex `gpt-6.3-astra (high)` 独立只读对抗审查指出其存在粘连干扰物外泄（`1.76–1.85 mm` 偏置）、配置 ROI 前置变更及 CPU 延迟增加（`+1.36 ms`）问题，并定位出 `predict_masks` 未扣 LetterBox 填充的真正根因。遂回退 `_hsv_blue_mask` 保持严格逐像素交集，仅在 `YoloBlueGate` 新增 `_unpad_and_resize_mask`（按 `ultralytics.utils.ops.letterbox_span` 扣除填充再缩放，支持横/竖图及 `float16/float32`），并在 `test_m21_ibvs.py` 增补 LetterBox 还原与紧贴干扰条端到端回归测试。
- **离线验证**　5 组实录（`eHDA54`、`plZ4Qz`、`LuT2DT`、`1MMeSR`、`VW8njt`）共 **139 帧** CUDA Graph 回放，`|W_yolo - W_hsv|` 全局最大 **`0.0000 mm`**、IoU 差 **`+0.0000`**、`obs_med = 16.47–17.54 ms`（`p95 ≤ 19.26 ms`）；`eHDA54` 帧 1001 双机差由 `4.09 mm` 降至 `3.00 mm`（IoU `0.934 → 0.9663`）；全量单测与两种 `--dry-run` 均通过，未改 Task 1 文件或 `2.5 mm` 门卫，未连接真机。

<a id="handeye-multisource-apply"></a>

### 2026-12-22 多源联合手眼标定落地、任务导向验收升级与原子写回

**背景与单源复盘**　严格划分训练集与独立留出集（10 组跨日跨 `F5` 历史蓝块实录全部留出、不参与多源拟合，16:46 空爪最闭档 `1912 tick` 留出测零 FK 活动指轮廓误差），离线横评 18 组候选外参及 6 组真实历史预抓点（`213912#228`、`224245#176`、`231131#290`、`231319#257`、`231319#477`、`191214#338`）的对抗 P2 MuJoCo 接触回放（控制器读取候选外参的真实腕部 3D 估计，MuJoCo 物理块按真实残差偏移放置）：

- **全部单源棋盘格解均无法放行**：`low338` 自由解因旋转激励仅 `[21.6°, 11.2°, 1.2°]` 把棋盘拉偏 `4.67 mm / 1.40°`，低位 XY 反而恶化至 `4.02 mm`，对抗 P2 仅 `1/6`；`low338` Gemini 锚定解跨 `F5` 升至 `3.32 mm` 且在 `224245#176` 实锤 P2 碰块（`4/6`）；昨日高位第 2 轮在 `191214#338` 达 `3.20 mm` 被双机门卫拦截（`5/6`）。
- **三源物理互补与刚性 6DoF 下限**：零 FK 双指原始 STL 网格锁定相机相对夹爪刚体几何（无前五轴 FK 污染），两轮高位棋盘提供充分 3D 旋转激励（`[132.5°, 35.1°, 32.0°]`），低位 `low338` 约束真实预抓工作区。三源自由板联合优化（不强制 PCB X）在 8 组完全未见的低位跨 `F5` 蓝块实录上做到最大组中位 **`1.99 mm`**、最大单帧 **`2.13 mm`**、固定指外法向 **`[-1.79, +0.38] mm`**，已逼近将 Gate-3 蓝块纳入拟合的诊断下限（`1.81 mm`、`[-1.93, +0.75] mm`），说明剩余 `~1.8–2.0 mm` 属跨姿态 FK/柔度下限。

**本次代码与配置落地（未修改 Task 1 `config/`、`src/` 或 `task2.json` 安全门限）**

1. **自包含多源求解（`calibrate_wrist_handeye.py solve-multisource`）**：内置基于 Task 2 URDF 与 `wrist_roll_follower_so101_v1.stl` / `moving_jaw_so101_v1.stl` 的 `_DualJawMeshModel` 零 FK 轮廓投影器，统一归一化到像素尺度后以 `soft_l1(f_scale=3.0, x_scale="jac")` 多初值联合优化 6DoF `T_tool_cam`、全开参考角与每轮独立棋盘位姿；严禁输出至 Task 1 `config/` 或 `src/`；仅输入 `low338` 等诊断会话时自动保留 `diagnostic_only=True` 禁止 `apply`。
2. **任务导向验收（`task_oriented_v2`）**：
   - **Gate 1**：单会话保持 `RMSE < 2.0 / LOO < 2.5 px`；多源模式强制零 FK 活动指留出 `MAE ≤ 3.0 px`、有效棋盘格 `≥ 12` 姿、最优单轮 `RMSE ≤ 3.5 px` 与联合 `RMSE ≤ 8.5 px`（拒收纯双指零棋盘解）；
   - **Gate 2**：按组长决策仅以固定指在 `exclude_polygons[0]` 内（`p95 ≤ 3.0 px`）为硬门限，PCB X 与旧凸包实拍照片降级为非否决诊断字段；
   - **Gate 3**：默认覆盖 8 组跨 `F5`（`-124.2° ~ -49.5°`、`74.8°` 跨度）历史缓降实录，强制 `≥ 2` 组、`F5` 跨度 `≥ 45°`、选帧 100% 完整拟合、每组中位 `< 2.2 mm`、单帧 `< 2.5 mm` 且固定指外法向 `∈ [-2.1, +2.0] mm`；
   - **`apply` 严格门控**：校验三门均显式 `passed=True` 且 `skipped=False`、`gate2.reference == "task_oriented_v2"`、Gate 3 含法向/单帧/跨度字段、`np.allclose(..., rtol=0.0, atol=1e-9)` 精确匹配候选矩阵。
3. **正式求解与原子写回**：对 `opening-20261222-164634` + `214839` + `215350` + `low338-combined-20261222-162551`（`--jaw-weight 2.0 --cb-weights 0.6 0.6 1.0`）产出 `outputs/wrist-handeye-calib/multisource-20261222/{solution.json,verify_report.json}`，求解 `t = [-10.530, 70.016, -95.992] mm`、`jaw_HO = 1.72 px`、低位棋盘 XY `1.05 mm`、8 组跨 `F5` 中位 `0.31–1.99 mm` / 最大单帧 `2.13 mm` / 固定指法向 `[-1.79, +0.38] mm`（诊断 PCB X `-10.91 mm`，旧 15 张低位照片亦 `15/15` 通过），三门全过并原子写回 `task2_visual_servoing/config/wrist_camera.json`（原配置已备份于 `outputs/wrist-handeye-calib/multisource-20261222/wrist_camera.bak-20261222-173417.json`）。

**离线验证与 1 轮 Codex 对抗审查**　完成 1 轮 `gpt-6.3-astra (high)` 独立只读对抗审查并修复其复现的 5 项边界漏洞（补齐对应负例单测）。最终离线验证：全量单测 **378/378 PASS**（含新增 `solve-multisource` 合成双会话恢复与全部绕过拦截单测；`test_wrist_rgbd_recovery.py` 显式保留生产 20 mm 拒收回归并在 12-19 历史夹具放宽至 25 mm 验证实拍恢复）、`run_task2_pick_stack --dry-run` 与 `--pick-only --dry-run`、IBVS 离线仿真 `4/4`、`capture --dry-run`、`codex/task2-sim@0a271f7` 近中区 `--near-grid` **48/48**（`0.85s/0.95s` 零碰块，最大滑移 `1.59 mm`）及 6 组真实预抓点对抗 P2 回放 **6/6**（零碰块，最大双机差 `2.12 mm`，最大滑移 `1.12 mm`）。未连接硬件，待受监护按 `check → pick --track-only → pick --pick-only → stack` 顺序实机验收。

<a id="handeye-task-criteria"></a>

### 2026-12-22 组长决策与手眼验收复核

**组长决策**　组长质疑固定指和支架模型对实物的代表性。后续判断腕部手眼外参时，以实际任务中的空间定位精度和固定指碰块风险为主。推算 PCB 中心 X（−10.40 ± 1.00 mm）和固定指 CAD 投影与实拍轮廓同时达标的照片比例（≥80%，15 张中至少 12 张）保留为辅助诊断。任一项不符时记录差异、检查模型和安装，避免仅凭该项淘汰候选，也不因两项通过就批准实抓。无需为贴合 CAD 标称值强行调整外参。

**同组对照**　四套外参统一使用 [12 月 22 日低位 15 张腕图](#low338-review)和同一套原 Gate 2 照片判据。低位 XY 列为每姿 40 点在 Gemini 棋盘平面上的平均偏差向量长度的中位数。历史蓝块列为三组不同 F5 实录各自 XY 差中位数的最大值。两列都以 Gemini 为参照，未独立测定绝对真值。

| 候选 | 推算 PCB X（mm） | 固定指照片通过 | 低位 XY（mm） | 历史蓝块最大组中位差（mm） |
|---|---:|---:|---:|---:|
| 当前配置 | −14.435 | 0/15 | 3.641 | 5.488 |
| 12 月 21 日第二轮高位自由解 | −9.440 | 15/15 | 2.293 | 2.676 |
| B2 工具系平移 (+4.002,+2.231,0) mm | −10.433 | 0/15 | 1.024 | 1.443 |
| 12 月 22 日低位自由解 | −5.997 | 0/15 | 4.022 | 4.311 |

高位第二轮解的两项 CAD 指标都通过，实际定位差仍大于 B2。另见[支架孔组中心与光轴假设](#mount-center)、[凸包遗漏局部轮廓及原始网格对照](#jaw-opening)。这些证据支持降低两项指标的决策权重，未证明实物支架一定偏移。低位自由解自身还存在分组留一 2.764 px 和跨腕角超限，不能据此放行。复算见本机 `outputs/wrist-handeye-calib/low338-review-20261222/results.txt` 中的 `current/high2/B2/lowFree`，脚本见[低位复核](#low338-review)。

**现行程序与保护**　截至 `task2@a6303e3`，两项仍参与 `calibrate_wrist_handeye.py` 的 Gate 2、整体验收与常规写回判断，实机闭环不读取这两项评分。实际夹指侧向和高度余量、桌面净空、腕部遮挡掩膜、双机 XY 差 2.5 mm 拦截继续保留。此次仅同步记忆，未改代码、未写回、未放行实抓，low338 仍仅供诊断。

**建议的后续验证**　先划分拟合与独立留出数据，再比较不强制 PCB 中心的多源联合解、CAD 约束解和 B2。分别报告低位预抓、跨 F5 和跨日期的 XY 差、沿固定指法向的有符号差，回放[第 338 帧及后续轨迹](#contact-338)检查最小余量。棋盘重投影和分组留一继续记录。B2 已使用第 338 帧等部分历史数据，相关回放只能作故障复现。后续若将今日棋盘纳入求解，须另留独立验证组。B2 是对照候选，尚未选定生产外参。

<a id="low338-review"></a>

### 2026-12-22 最新低位 15 姿独立复核

- **取数**　仅用 [12 月 22 日两段](#low338-combined)求低位解。逐字节核对两段的 15 张腕图、关节记录及两个锚定 JSON，在临时副本运行 `solve --redetect`、`verify --solution`，600 个角点与缓存一致，复现上述三门拒绝。第 3 门按既定规则另查历史蓝块。补采 917 条 actual 按记录角复算最低 46.453 mm（向第 14 姿运动第 28 步），第 13 姿拍摄时 49.157 mm。记录不覆盖连续运动的每个时刻。默认 43.6 mm 守卫会拒绝原停机读数对应的 39.28 mm。未改代码和配置。
- **排查分段影响**　全部 / 仅前 12 姿 / 去第 13 姿分组留一分别 2.764 / 3.643 / 3.924 px，PCB X 为 −6.00 / −5.65 / −6.71 mm。去掉 12 和 13 后旋转第二奇异值仅 4.05°，不足 5°。第 01、05、13 姿留出分别 5.48、4.74、4.86 px。第 13 姿有误差，无法单独解释失败。自由解将板心相对 Gemini 移动 4.67 mm，固定指左缘偏 +30.5 px。锁定 Gemini 后实拍也只过 4/15。01/15 跨恢复后残差 4.71 px，06/08 同段为 1.61 px，前者还混有路线、时间和重新上力矩等变化。
- **[碰块假设](#contact-338)的新数据验证**　预先固定 B2 工具系平移 (+4.002,+2.231,0) mm。按实测角做 FK，将腕部去畸变射线交到本轮首次 Gemini 棋盘平面，求每姿 40 点相对同编号锚点的平均 XY 差向量长度。现配置 → B2 在 15/15 姿均下降，中位 3.641 → 1.024 mm。04/06/08 同预抓目标分别 3.782/4.145/3.853 → 0.916/0.750/0.839 mm。13–15 仍差 2.265/1.936/2.300 mm，改用补采锚定仍为 2.284/1.946/2.296 mm。B2 固定指顶端、左缘中位差 −10.55、−12.0 px，顶端超 ±6 px，0/15 同时过关。结果支持修正方向，无法据此判定 FK、Gemini 无误或直接采用 B2。
- **单独跨日对照**　另将 [12 月 21 日两轮高位](#handeye-215350)与本轮低位合计 45 姿，四种初值拟合同一外参、每轮独立板位姿，整体重投影 RMSE 均为 3.894 px，各轮 4.438/4.295/2.711 px。锁定各自 Gemini 板位姿时整体 8.614 px。仅作诊断，跨日机位稳定性未独立验证。下一步优先独立核对固定指与相机安装几何，再用相同进场路径重复同一低位姿、对照反向进场与独立工具位姿观测，避免把回差或形变直接写进相机外参。暂不重跑原 15 姿，不放宽门限。
- **复现**　基线 `task2@585a0fc`。本地运行 `PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv-arm/bin/python outputs/wrist-handeye-calib/low338-review-20261222/recheck.py`，参看同目录 `results.txt`、`check.png` 和 `B2.png`。原始数据与诊断附件保留在本机，未提交。未连接设备或写回。

<a id="jaw-opening"></a>

### 2026-12-22 16:46 仅 F6 空爪往返与腕部独立拟合

**依据与边界**　组长确认固定指保持出厂状态，12 月 21 日两轮高位与 22 日低位之间未调整相机、支架或镜头。三轮共 45 个采集样本均为 2146 tick。现行 [Gate 2](#jaw-photo) 的顶端和左缘仍有模型局限。先取整件凸包顶点再按 Z 截取会漏掉局部轮廓。B2 下第 680 行该方法的固定指左右范围为 393–434 px，直接栅格化原始 STL 为 327–540，低位 15 张蓝色梯度中位约 352–542。右缘未参与原 Gate 2。改变饱和度下限 70–145 时实测顶端为 481–485 px，不能据此推断支架移动。使用原始网格做独立诊断，未改碰撞包络或放宽验收。

**现场**　组长单独授权且在旁监护。16:40 Gemini 静臂 1280×800、Default + SW_TD1、AE/AWB、按档校正，12 帧有效率 85.1%–85.8%。固定指身小区域逐像素时间标准差中位 4.28 mm，指尖约 1.72 mm。16:46:10 初次双机未获得合格外置新帧，未发动作。16:46:34 延长等帧，保持前五轴目标，F6 每次 2 tick、写后等待 40 ms，目标 2150→2070→1990→1910→1990→2070→2150，反馈 2146/2073/1993/1912/1987/2067/2146。325 条记录前五轴最大读数变化 0°、F6 最大负载幅值 48。未切换力矩，末次目标回读与初始一致，串口和相机已释放。此次授权动作已完成。

- **实拍**　每停留点 4 张腕图共 28 张。相对起点，各停留点固定指左右缘中位轮廓差的绝对值 p95 最大 1.5 px，回到全开为 1 px。中间两档两方向反馈均差 6 tick，活动指左右缘约差 4 px。Gemini SDK 发生时间戳异常，只有 01、05、06、07 各 5 个静止窗口内 RGB-D 帧。外置活动指尖区域代表像素依次约 (390,234)、(414,255)、(401,246)、(390,234)，固定指尖约 (517,279)。仅用于核对开合趋势与回位，未做逐帧同步或绝对光心定位。02–04 无外置补配。
- **方法**　用 Task 2 URDF 将两件原始 STL 变换到工具系，取三角形轮廓边逐行与实拍 HSV 连通域比对。固定指 500–704、活动指 590–668 隔行，两侧和顶端共同约束。另用三角形栅格化复核。沿用腕部内参和畸变，以活动指反馈差 × 360/4095° 估计转角变化，联合估计全开角与刚性手眼 6 自由度。整个 1910 档留出，其他六个停留点用于拟合，输入不含外置位姿、前五轴 FK 或棋盘。现配置和 B2 也各自重拟合全开角。另试将 PCB X 强约束为 −10.40 mm。PCB 偏置 −28.4 mm 为脚本假设，MJCF 提供的是候选模块名义尺寸，未独立实测光心。固定指单独拟合会与活动指发生明显矛盾。
- **离线结果**　现配置 / B2 / 双指自由解 / PCB 约束解在留出档活动指轮廓平均绝对差为 9.50/4.20/3.03/1.49 px。用四者分别复算 [low338](#low338-review) 棋盘平均偏差向量长度的中位数 3.641/1.024/0.802/1.087 mm。12 月 21 日 338 帧用同一 3D 蓝块拟合、Gemini 初始化，XY 差为 4.183/1.211/1.940/2.061 mm，固定指法向为 −3.956/+0.097/−0.707/−1.214 mm。B2 曾使用该帧。双指自由解推算 PCB X −12.89 mm，三组历史蓝块 0.760/1.787/1.730 mm；强约束解为 1.136/2.264/2.061 mm。两者均未达到跨腕角每组 <1.5 mm 的要求。保留生产配置，下一步核实 PCB 到光心与安装面关系、投影轮廓选取和不同深度下的定位残差。未依此修正实机或重启抓取。
- **复现**　基线 `task2@3ee807e`。本地 `outputs/wrist-handeye-calib/jaw-review-20261222/` 下 `opening-20261222-164634` 为正式实录，`gemini-20261222-164058` 为外置静止短采。仓库根目录以 `PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv-arm/bin/python` 分别执行该目录下的离线 `sens.py`、`analyze.py`、`outer.py`、`confirm.py`、`test338.py`。附件和实录仅本地保存。实机脚本快照仅供追溯，不沿用本次授权。

<a id="mount-center"></a>

### 2026-12-22 支架孔位与光轴假设复核

- **模型**　按 `task2@b9c70cf` 的支架 XML 安装变换和 Task 2 URDF 工具系，直接取 `wrist_camera_hex_mount.stl` 相机侧板局部高度 0、2.1、4.2 mm 三层，每层四圈各 36 点拟合圆。孔径 2 mm，孔距 27 × 27 mm，孔组中心工具系 X 约 −10.4003 mm，与 Gate 2 用支架 X 两极值算出的中点一致。本机复现用 `PYTHONPATH=. .venv-arm/bin/python outputs/wrist-handeye-calib/jaw-review-20261222/mount_check.py`。
- **实物待核**　[模型说明](../models/so101/mujoco/README.md)所列候选 PCB 孔距 28 × 28 mm，尚缺实装孔距、支架配准及光轴偏心实测。对称孔距差不能单独解释中心偏移。脚本假设 PCB 中心在光轴后 28.4 mm，故 X = tx − 28.4 R[0,2]。[双指自由解](#jaw-opening)的 tx 为 −12.275 mm，R[0,2] 为 0.02172。假设轴向距离减少 10 mm 仅使 X 增加约 0.22 mm，无法单独解释 2.49 mm 差距。后续独立测量横向偏心及实物安装变换，保留跨腕角验证。未改验收和设备。

<a id="jaw-photo"></a>

### 2026-12-22 固定指实拍验收

`calibrate_wrist_handeye.py verify --solution "$SESSION" --out "$SESSION/verify_photo.json" --overlay-out "$SESSION/gate2_photo.png"`。CAD 从完整投影取凸包再裁剪，避免画外点丢失导致边缘截短。以 1280×720 原图固定种子 (530,545) 的 HSV 蓝色连通域测量顶端与左侧，H 87–125、S≥95、V≥50，490–704 隔行至少 90 行。所有求解姿态均须可测；按本次工程选择至少 80% 同时满足 |dy|≤6、|dx|≤12 px。保留 PCB X ±1 mm 和遮挡覆盖 p95≤3 px，遮挡边界不再充当实物边缘。缺图、混入其他蓝物或换机位须人工复核。常规 apply 拒绝旧报告和候选不匹配；锚定解缺独立 LOO 时不再借用自由解。

本机 214839、215350 两轮各 15 张均可测，各 13 张双边通过，顶端中位 +1.0/+2.9 px，左边均 +2 px。首轮 PCB 超限，次轮 Gate 2 通过，Gate 1/3 均未通过。原报告保留，不写回。下一步补低位数据。

<a id="handeye-215350"></a>

### 2026-12-22 两轮手眼配对与验收复核

- **来源与复现**　`task2@6d795ac`，本机 `outputs/wrist-handeye-calib/session-20261221-{214839,215350}`。两轮分别用手册的 `solve` 和 `verify --solution`。第二轮目录下本地分析附件 `paired.py`、`paired.txt`、`paired.png` 随实采数据保留，未提交；仓库根目录用 `PYTHONPATH=. .venv-arm/bin/python outputs/wrist-handeye-calib/session-20261221-215350/paired.py` 复算。未连接硬件、未写回。第二轮自由解联合/留一 RMSE 4.275/5.736 px，PCB X −9.44 mm，固定指相对遮挡多边形顶端 +12.9 px、左边 +17 px，三组历史蓝块中位差 1.56/1.19/2.68 mm，三项均拒绝。
- **配对**　按姿态号与角点 ID 对齐，规划角最大差 0.0064°，反馈最大差 0.264°。30 张各 40 点，原图重检与缓存相同，两次 Gemini 板心差 0.039 mm（重复性）。两轮自由解相差 0.784 mm、0.183°。两轮分别用实测角做 FK，展平得到各 1200 个带符号像素残差分量，相关系数 0.970。逐图残差均值的平方和乘 40 占总平方误差 82.5%/82.9%。第一轮解直接预测第二轮 RMSE 4.365 px，反向 4.494 px。同一套路径重复，不能证明对新姿态泛化。
- **离线诊断**　保持原始观测，分别按轮重拟合手眼和板位姿，留一时同时留出该姿态全部 40 角点。基线 5.782/5.736 px，额外拟合 F2–4 零位 5.925/6.044，F2–3 重力柔度 5.993/6.007。仅在模型角 F1 增加与 F2 读数线性相关的偏转项，降到 4.564/4.572；再加上相邻目标 F1 差的方向项（≤1° 记 0，首姿从 home 起算），降到 4.217/4.209，仍高于 2.5。两轮 F2 与 F3 相关约 −0.85，方向变量也只是目标变化的代理，不能断言底座回差、肩轴形变或某个零位错误。以上为探索性对照，禁止据此写控制补偿。
- **固定指投影**　`evaluate_gate2_zero_fk` 对照 `exclude_polygons[0]`。按实拍 HSV H=87–125、S≥95、V≥50 取含 (530,545) 的连通域，沿用 y=490..704 隔行左边缘中位差。30 张实拍顶部中位 y=482，多边形 y=472。第二轮 CAD 投影相对实拍顶部/左边中位差 +2.9/+1 px，S 下限 65/95/125/150 扫描时左边中位差 −2 至 +3 px。遮挡区与物理边界有间距，需用独立轮廓标注复核，保留原门限。
- **待验证**　先离线规划高位无遮挡的对照姿态，受监护空爪条件下同一目标从两侧接近，固定终态和 F5，再分开扫肩、肘。对照读回角修正后的横向残差是否随接近方向翻转、是否随单轴角度稳定变化，同时跟踪固定指纹理以区分支架相对位移。现有 `capture` 重跑无法独立控制这些变量。独立新姿态与三项验收通过前不写回。

<a id="contact-338"></a>

### 2026-12-22 复核 19:12 碰块与腕部定位差

**结论与范围**　`task2@1f95c7d` 离线复核。旧手眼偏差很可能是固定指侧余量不足的重要诱因。两个效应共用同一投影链，未证明相互独立，不能把接触全部归因于外参。以 Gemini 为参照，未把它当独立真值。未写配置或上机。

- **外参来源**　取 `03635e8f^` 的旧 FK 与相机参数，在 home 计算逆新工具变换 × 新外置变换 × 逆旧外置变换 × 旧腕部世界变换，复现现配置平移至数值精度。PCB X 从 −14.43 mm 加 4.002 后为 −10.43，接近支架中心 −10.40。这支持修正方向，不能唯一确定六自由度。P1-1 独立 3D RMSE 1.363 mm 是该次测试统计量。两轮棋盘格对照也不支持把 FK 当作无误差真值。
- **原图复算**　`191214-plZ4Qz` descent 338，腕部减外置 XY 为 (+4.720,+1.232) mm。固定指法向由当帧关节和外置偏航确定。记录值、仅用仓库 3D 轮廓拟合、再加工具系 B2 平移 (+4.002,+2.231,0) mm 的 XY 距离为 4.88/4.18/1.21 mm，法向有符号差 −4.04/−3.96/+0.10 mm，切向 −2.73/+1.36/−1.21 mm。B2 只作假设检验。原审查图高位 185859 第 20 帧为 13.59→2.52 mm，0.91–1.06 只覆盖其余三张。原拟合清单包含 338 及多组同期实录，不能视为全部独立留出。
- **扩展回放**　12 月 20 日 192113、213912 两段未列入原 B2 拟合清单，另测 21 日 191214。取同时有腕部与 Gemini 定位、图像和曝光角的缓降帧 96/129/111 张。以 Gemini 初始化，原外参 3D 拟合对外置的中位 XY 差 4.47/4.39/4.50 mm，B2 后 0.46/1.11/1.17 mm。改用腕部 XY 初始化后 0.53/1.11/1.25 mm，偏航缺失时沿用外置。连续帧有相关性。
- **实际轨迹的几何敏感性**　74 次下探读位（从 0 编号）。guard 0 固定侧水平余量按腕部为 +0.79 mm，按外置为 −3.27 mm，仍高于顶面 10.82 mm。固定外置预抓中心、偏航与 40 mm 立方体，将 FK 固定指 CAD 点转到块坐标，首次有点在块内为 guard 51，通道越界在 73。以各点到最近盒面的有符号内距取全程最大，原轨迹 4.28 mm，假设轨迹仅平移新旧定位差，单改 3D 为 4.19 mm，3D+B2 为 0.13 mm。此为静态几何对照，未重规划、未模拟碰后推移，无法确定实际接触时刻或穿入量。下一步独立核对低位相机与夹指几何、跨姿态 FK 及轨迹余量，保留末段保护。
- **本机复现**　仓库根目录 `PYTHONPATH=. .venv-arm/bin/python outputs/wrist-handeye-calib/session-20261221-215350/audit338.py`，同目录 `audit338.txt`。脚本、输出与原图一起保留在本机，未提交。

<a id="field-1221"></a>

### 2026-12-21 离线测试边界与固定指碰块

**离线封存**　`task2@10be970`，仿真树 `0a271f7`。按[回放命令](#static-replay)保留 `--sweep`，加 `--response-sweep --close-s 0.85`，联动另加 `--linked --green-pose 308.24 -16.29 38.89 60`。两组均为 7 个昨晚的悬停起点 × 6 组相机 × 10 组五轴响应。单抓、联动分别 420/420 完成，独立自由块接触各 420/420 通过，最大下探横偏 3.536 mm。给定合成绿块偏航下的转运几何规划 420/420 可行。报告在本机 `/tmp/kaola21/{pick_cross3,linked_cross3}.json`。另有单测 341/341、三种入口预检、轻量 IBVS 4/4、PBVS 9/9 通过。闭爪 0.85 s 是离线物理回放条件，不能据此估计真实夹取成功率。保留[近中区边界反例](#wrist-corner)。此后只针对实录新故障和相关回归修正，停止按合成个例追调参数。

**现场**　下文时间均为北京时间，日志位于 `outputs/task2-so101-runs/run-20261221-*`。两机位和从臂在组长监护下使用。只读 `185859-8nBhAq` 90 周期配对通过，另见[时序记录](Task2腕部时序与缓降对照.md#field-1221)。空爪在高位原地由 1476 张到 2146 tick。悬停 `190042-hskClr` 尾 50 帧腕部 XY 中位 1.25 mm，最大 1.41 mm。主动中止后单抓 `190153-LuT2DT` 从包络 86.92 mm 经单肩上抬回观察位，默认 XY 2 mm 两次进入缓降。首段横偏 5.24 mm 时腕部中心变化 0.40 mm，回抬，第二段到总时限 75 s。两段肩轴分别停在 24.044°、23.429°，各有 54、38 帧只差预抓俯角。由当时关节反馈与观测保持 0.13 s 复算，第 306、1094 帧分别为 20.87°、21.40°，均能规划 15° 下探和持物抬升。此处须与重跑原图的结果分开。

**现场恢复**　超时后最低包络 44.57 mm，夹爪 2146 tick，F2 差 7 tick 即 0.615°，自动启动按 0.55° 限步拒绝。现场核验并监护，只对该次稳定姿态作单肩向上恢复。第一次到 3.08° 预紧差时主动停下，目视检查和同轮正常起升轨迹显示此前约 4.66°–4.75° 才开始上行。逐 tick 续接原目标，峰值差 4.923°，其余五轴目标不变。包络升到 96.67 mm。未调整常规启动限步，此操作仅是该次现场恢复记录，不可直接套在其他起姿。

**接触与停机**　`191214-plZ4Qz` 采用试验下限 20°，第 338 帧通过静止预抓，规划终点 15°。全程不检查推块。固定指碰块为现场确认，疑似顶棱，是否同时碰桌未知。第 30/46 步后通道越界，取消后自动回抬第 7 步又被量化净空拦截，未发闭爪命令。按末次读位估算包络最低点 −1.07 mm，裸桌 −1.11 mm。组长确认现场安全停机，此后仅离线工作。不要从该姿态重启或复用上次恢复方式。

**当前预抓**　组长指定 `state_machine.static_pregrasp_min_tilt_deg=18.0`。平放定高、静止缓降、带分段下探规划时，仅放宽预抓俯角下限。跟踪和缓降仍追踪 25°，上限 28.5°，动态及未指定该字段的旧配置沿用 25±3.5°。对中、关节速度、下探高度和净空保护独立。复现用 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_static_pick`。18° 未在真机运行。上述单测及 M2.1、起身与夹取回放相关共 140 项通过。用 `replay_wrist_descent` 重跑 12 月 20 日 6 份缓降实录及 21 日两次单抓共 2249 帧，历史已进入下探的 9 段全部可规划，19:01 首段也能规划。报告 `/tmp/kaola21/raw18.json`。这只验证决策，尚未消除碰棱风险。

<a id="static-entry"></a>

### 2026-12-21 静止块固定指避让、保持预抓俯角与离桌起升

**边界**　现场在 19:12 固定指碰块后已停机。以下只改 Task 2，基于 `2f6aea7` 和只读 `codex/task2-sim@0a271f7`，未再连接设备。动态跟随、显式移位保护、张爪 TCP 标定、F6 持物门限和 M2.2 均保留。当前策略替代下方历史静止单抓选角顺序。

- **悬停和预抓**　仍追踪 25°。仅定高、静止模式的低速有效悬停或通过悬停后的缓降，在 F2 上行参考饱和且实测俯角位于 18°–25° 时，将俯角项权重乘 0.04，减少在 21.5° 边界反复改变权重引起的对中停滞。保留悬停测速、XY、Z、偏航和预抓 18°–28.5° 验收。模拟悬停曾在两次现场日志共 12 组停滞，现场已能进入预抓，不能据此推断实机同样停滞。
- **间隙**　`_plan_static_entry` 按腕部最后的顶面 XY、定高与偏航，选取朝向工具 +X 的侧面法向。`open_jaw_gaps` 投影张爪 CAD 指尖，计算两指到各自侧面与顶面的分离下界。固定侧优先补至 4 mm，位移上限取 4 mm、横偏上限的 80% 及活动指保留 2 mm 后的余量三者最小值。优先试所需位移，再试可用最大值和零位移。前两段完成横移，之后锁定 XY。无须重叠历史 −5 mm 与当前 −3.75 mm 标定。
- **角度**　静止分段规划优先用实际预抓俯角，再按角差尝试配置候选。每条路径检查 IK、关节、F5 分支、夹指与桌面净空及持物抬升。参考 Task 1 的严格档，闭合轴与目标侧面法向的总夹角限制 12°。仅固定指较低时增加经验筛选，候选俯角超过 20° 时下倾不超过 5°，超过 15° 至 20° 时不超过 8°。这些档位来自本轮 P2，尚无实机稳定性保证。回退角差至少 10° 且 F4 向上行程不足一个精细步时，快筛路径在前三段完成调姿，避免量化指令在低位与蓝块冲突。其余平缓插值。忽略蓝块移位仍要求相机在线。
- **执行**　计划各路点与中点的双指分离下界须 ≥2 mm。实际反馈估算 ≤1.25 mm 时触发 `PlungeSafetyStop`，不重入追踪。量化指令预估相交时先筛除该候选。让位期间按上一参考点纠偏，全程相对终点的横偏上限仍为 5 mm。带物先按抓取俯角规划抬高 12 mm，再调姿。起升有已核验预紧时，腕俯仰向下的指令随肩肘实测抬升进度增加，连续限步仍从上次已发指令计算。块底角及持物保护保留。

**实录对照**　[预抓回放](#plunge-replay)的 9 个起点中，7 个保持原俯角，257 号回退到 20°，338 号回退到 15°。前 8 个保留原路径横向位置。338 号原始固定侧余量 0.94 mm，向固定侧让位 3.06 mm。仅固定 20.78° 的对照滑移 5.34 mm，双侧夹持失败。改用 15° 后 10 组均通过，最大模拟滑移 1.68 mm。上次实机腕部与外置顶面 XY 相差 4.88 mm，沿固定侧约 4.04 mm。把外置坐标改作物块真值的敏感性对照仍可能提前接触。两路均无独立真值，不能据此放行真机或回写外参。恢复条件见[现场交接](Task2实机调试与协作学习手册.md#field-1221)。

**单抓验证**　`.venv-arm/bin/python -B -m unittest discover -s task2_visual_servoing/tests -t .` 全部 354 项通过。实测预抓 9 × 10 响应、悬停起点 9 × 6 合成相机条件、近中区合成网格 48 组，控制与 P2 自由块接触分别通过 90/90、54/54、48/48。P1 只模拟五轴响应，持物 tick 与负载为桩值。独立 P2 使用 0.85 s 闭合、腕部定位假设，检查起升超一块高、闭爪与起升双侧接触、tick、标定范围和禁止接触。未验证真机、其他闭合时长、任意摆位或 M2.2 叠放。

初版近中区 39/48。下表为原 9 组失败复测。对所有大角差一律提前转腕曾使 `225 / 135 / 78` 越界及 `265 / 135 / 78` 提前接触，改为按 F4 行程选择后这两组恢复。网格中 `300 / 135 / 78` 下探最长为 651 拍，按 40 Hz 约 16.3 s，包含反馈暂停，需现场复核耗时和负载。

| X / Y (mm) / 偏航 (°) | 初版问题 | 修正后名义俯角 | 让位 mm | 下探写入拍数 | 最大滑移 mm |
| --- | --- | ---: | ---: | ---: | ---: |
| 190 / 20 / 38 | 肘轴触限 | 15.0° | 0.00 | 102 | 1.95 |
| 190 / 135 / 78 | 活动指偏高，双侧夹持中断 | 15.0° | 1.94 | 88 | 2.29 |
| 225 / 20 / 38 | 活动指偏高，双侧夹持中断 | 15.0° | 1.04 | 107 | 2.60 |
| 265 / 20 / 38 | 活动指偏高，双侧夹持中断 | 15.0° | 2.24 | 76 | 1.92 |
| 300 / 20 / 38 | 活动指偏高，双侧夹持中断 | 15.0° | 2.28 | 196 | 1.73 |
| 265 / 85 / 38 | 活动指偏高，双侧夹持中断 | 20.0° | 0.78 | 55 | 2.84 |
| 300 / 85 / 38 | 活动指偏高，双侧夹持中断 | 20.0° | 1.14 | 56 | 2.99 |
| 300 / -40 / 38 | 量化指令预测相交，反馈暂停超时 | 15.0° | 1.54 | 373 | 1.64 |
| 300 / 135 / 0 | 量化指令预测相交，反馈暂停超时 | 10.0° | 4.00 | 644 | 1.45 |

复现预抓见[命令](#plunge-replay)。仓库根目录另执行下列两组，`193347` 缺失的腕部偏航显式给定 1.728°。报告用 `done` 和 `contact_pass` 分开判读。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
replay=(.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick
        --sim-root ../kaola-winter-task2-sim --jobs 10 --missing-yaw-deg 1.728 --close-s .85)
"${replay[@]}" --near-grid
"${replay[@]}" --sweep \
  outputs/task2-so101-runs/run-20261220-{193347,205521,213912,222217,224245,231131,231319}-* \
  outputs/task2-so101-runs/run-20261221-{190153,191214}-*
```

<a id="plunge-lead"></a>

### 2026-12-21 肘轴中途换向时的肩轴下行

第 338 帧原计划首段 F2、F3 同向，F3 随后才反向，旧逻辑未细分。实机肩轴起步目标落后实测约 3.96°，第 27 步下压目标已领先约 1.76°，第 30 步后快速掉高。无力传感器，无法用这段数据拆分停滞、下沉和接触的贡献。

初版 `2f6aea7` 从肩轴上抬预紧进入下行时，名义路径 F2 每拍不超过 0.16°，不依赖肘轴首段方向。保留原有反向时 F3 的 0.10° 步长。量化目标和微调的 F2 正向领先至多一个精细步长加一个编码器 tick，默认 0.55° + 360°/4095，实际可整取 7 tick，指令间步长仍为 0.55°。仅在高于参考、肩肘均未跟上时加快卸去上行预紧，快速卸载止于实测位。单纯限制在 0.55° 会使 22:42 的三拍延迟高摩擦回归终点 Z 偏高 1.42 mm。加一格余量后恢复到 1 mm 内，未延长 1 s 暂停上限。

离线 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_{m21_plunge_feedback,m21_plunge_blind_guard,servo_gravity_trim,replay_static_pick}` 共 79 项通过。含第 338 帧原抓取轨迹的三拍延迟、肩肘卡死和量化限步。按[预抓实录起步](#plunge-replay)单独修改肩轴，90 组均执行完成，最大横偏从 3.26 降至 2.115 mm，固定指接触仍为同 10 组，P2 80/90。报告 `/tmp/kaola21/m3.json`。此项只验证了跟随改进，未在真机运行。当前仅在 F2 初始上抬预紧超出常规补偿范围（默认 3.5°）且路径有下行时套用额外细分和 7 tick 正向限幅，避免常规预紧的近端姿态无法克服静摩擦。首段肩下肘上时仍按原有 0.16° / 0.10° 细分。

<a id="plunge-stop"></a>

### 2026-12-21 下探越界终止与冻结回读

`191214-plZ4Qz` 在横偏超过 5 mm 后执行了冻结，但随后按普通视觉中断回到跟踪，进入低位回抬。改为实测 XY 越界、闭爪前 XY 或高度越界均抛出 `PlungeSafetyStop`，跳出单抓或联动，不再调用中断重试。缺帧和可选的外置移位检查仍走原有观测路径。未改静止块的移位策略。

舵机冻结写回并核验目标后置 `freeze_confirmed`。同一异常的外层清理不再按后续下垂姿态重复写入。任何新目标写入尝试（含仅写夹爪）、重连、断连均使确认失效。冻结失败仍尝试退出保持。回读确认仅说明目标寄存器一致，不能证明机械臂静止或接触解除。见[字段](Task2腕部时序与缓降对照.md#field-1221)。

离线复现用 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_{m21_plunge_blind_guard,m21_plunge_feedback,servo_gravity_trim}`。模拟首拍写入后底座偏 15 tick，冻结后肩轴再沉 8 tick。仅首次写入与一次冻结，无闭爪、重试或退出覆写。另覆盖闭爪前 XY / Z 突变、冻结回读异常和下一次写入通信失败。未上机。

<a id="static-height"></a>

### 2026-12-21 静止目标可从稍高位置接入末段

**决定**　名义预抓仍在顶面上方 25 mm。静止缓降且已经对中时，切换窗口由 24.2–25.8 mm 改为 24.2–27.0 mm。精确夹取高度仍为顶面下 18 mm，末段从实际高度分段求逆解，联动继续检查持物抬升。下侧余量、XY ≤2 mm、当时俯角 25±3.5°（[后续静止预抓调整](#field-1221)）、五轴速度范数 <0.1 rad/s、稳定 0.13 s、总超时和安全保护均保持。动态模式上下各 0.8 mm。详见[操作手册](Task2实机调试与协作学习手册.md#static-descent)。

**单因素对照**　沿用[交叉扰动](#wrist-corner)的排序与相机条件。`96d7192` 腕部定位的第 339 组（零起始，23:11，25 Hz、65 ms、0.55 px 抖动、五轴延时 ×1.8）在 75 s 内反复等高度和俯角。只改上侧余量，1.0、1.2、1.5 mm 均超时，2.0、2.5、3.0 mm 均在合成样本 448 首次发出计划，高出 1.64 mm，途中最大横偏 0.97 mm，取通过对照的最小值。另用新腕部定位，`0a90b63` 单抓、联动控制各为 411/420、415/420，失败主要在起升首拍，另有 22:42 第 279 组在横偏 5.21 mm 时回抬，悬停重新对中超时。加入[闭爪后读位](#grip-pose)及新窗口后，该组提前在高出约 1.61 mm 时锁定，单抓、联动均在样本 384 下探，最大横偏 1.15 mm，独立 0.85 s 持物检查通过。

**多组复核**　新窗口在[原图复算](Task2腕部时序与缓降对照.md#raw-descent)上仍有 8 段完整缓降生成计划。20:55 第 2 次提前 21 帧，23:13 第 1 次提前 7 帧。六组相机 × 七个起点的单抓和联动均为 42/42 完成控制及 0.85 s 独立接触检查，最大下探横偏分别 2.51 和 2.06 mm。给定居中绿块偏航 60° 时 42/42 可规划转运。近中区仍 48 组抬起、47 组严格通过。报告 `/tmp/kaola21/{relaxout,probe2all,raw_upper2.json}`，仅离线。35 项专项测试通过，复现 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_static_pick task2_visual_servoing.tests.test_m21_plunge_feedback task2_visual_servoing.tests.test_replay_static_pick`。

<a id="grip-pose"></a>

### 2026-12-21 以闭爪核验后的五轴姿态建立持物几何

**原因**　[交叉扰动](#wrist-corner)中 4 个 `No adjacent tick goal` 全部发生在 `M2.1 lift` 第一次写入之前。执行器从闭爪前的实测角建立块底基准，闭爪期间空爪响应模型中的 F2 或 F3 继续移动 1–2 tick，五轴反馈对应的闭爪 TCP 下降 0.25–0.87 mm。第一步用新读数检查旧持物模型，起点本身就比允许的最低点低 0.047–0.342 mm，任意目标组合都会触发块底净空保护。

**修改**　`_run_pick` 保留闭爪前的五轴保持指令。连续位置、负载核验通过后再同步读取一次六轴，仍按 open TCP 复核原下探通道和相对计划终点的高度差（绝对值小于 3 mm）。越界时中止并由实机清理流程保留夹爪目标，不带物重新搜索。合法时用新读数初始化 `last_grasp_q_deg`、块底方向与首拍净空。持物下限仍取桌面减 0.4 mm 与抓取时最低角点减 0.25 mm 的较小值。未修改闭爪力矩、限位、逐步检查和相机标定。[日志](Task2腕部时序与缓降对照.md#static-lift)和[受监护复核](Task2实机调试与协作学习手册.md#static-lift)已同步。

**单因素复现**　保留 `96d7192` 的腕部定位，按单抓 `--sweep --response-sweep --close-s 0.85` 的零起始序号重放，149、153 对应 21:39，197、233 对应 22:22。4 组均通过起升及 0.85 s 接触检查，升高 78.76–81.92 mm。作为对照，原有 411、419 的提前接触仍如实报错。详见本机 `/tmp/kaola21/cross/{old,pose}*_0.log`。25 项专项单测通过，含 2 tick 沉降和超出 XY 或高度范围的拒绝。复测用 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_m21_plunge_blind_guard task2_visual_servoing.tests.test_task2_hardening task2_visual_servoing.tests.test_replay_static_pick`。未实测持物时机械变形。

<a id="wrist-corner"></a>

### 2026-12-21 腕部夹指掩膜切角与近中区抓取

**定位**　在基座 XY 为 (300, 135) mm、顶高 38.8 mm、偏航 0° 的合成预抓位，腕部夹指排除区切去约 7.2% 的顶面。可见面积已超过原来 91% 的完整性门限，平面质心仍偏约 1.51 mm。现在 `WristBlueTracker._primary_shape` 只对通过原有完整性检查且贴夹指的轮廓，用求偏航时已有的顶面平面最小外接矩形核对两条边。两边都在 40 mm 加减约两像素对应尺度内才取矩形中心，本例误差 0.02 mm 以内。其余沿用平面质心，严重遮挡、检测丢失、夹指屏蔽和标定保持原口径。见[原图复核](Task2腕部时序与缓降对照.md#raw-descent)及[受监护检查](Task2实机调试与协作学习手册.md#pick-view)。

**复现**　在根目录运行 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick --sim-root ../kaola-winter-task2-sim --near-grid --close-s 0.85 --jobs 8`。替代实录起点的 48 组为 X 取 190、225、265、300，Y 取 −40、20、85、135（mm），偏航 0°、38°、78°，顶面 38.8 mm。用 Home 作种子求顶面上方 65 mm 的 25° 悬停解，虚拟反馈和指令从此解起步。30 Hz、56 ms、零像素抖动，空爪响应模型与自由块评分同[悬停回放](#static-replay)。此前默认绿块 (239, −85) mm 在 6 组中挡住夹指或蓝块，4 组没有抬起。此处明确把绿块移至 (205, −170) mm、12°，无框，仅评单抓。

**结果**　分轴预紧后在相同的无干扰布局中，控制均 48/48 完成，47 组 0°、1 组 5°。校正前 4 组提前触及固定指，校正后严格接触通过 47/48，模型抬升 82.26–87.00 mm。剩余 (300, 135, 0°) 在下探第 7.148 s 起有固定指受力，模型接触余量 1.25 mm，最小几何距离约 1.07 mm，蓝块水平位移最多约 0.37 mm。仍计严格失败，命令退出 1。结果见本机 `/tmp/kaola21/{isolated,near1.json,distance}`。改锁最近五帧腕部中位数仍有 1 组提前接触且远区单抓仅 35/42。四种提早转腕的时序在 8 个针对性样例中各有 1–2 个失败。保留预抓已对中 TCP 锁定和原下探俯角插值。

**交叉扰动基线**　按[分轴预紧](#lift-response)命令保留 `--sweep`，每模式 7 × 6 × 10 组。`96d7192` 单抓控制 415/420、0.85 s 接触 413/420，联动控制、接触及给定 60° 转运规划均 417/420。本机 `/tmp/kaola21/{pick_cross1,linked_cross1}.json`。两模式共有 22:22 的 2 个起升失败和 23:11 的 1 个超时，单抓另有 21:39 的 2 个起升失败和 23:13 的 2 个固定指提前接触。相同扰动下只换本次腕部定位后，这些样例均能通过，闭爪后净空基准问题另做了[单因素对照](#grip-pose)。静止假设不等于可以忽略夹指与物块提前接触。

<a id="lift-response"></a>

### 2026-12-21 按首段抬升方向预紧与远伸角度余量

**复现**　按[悬停起点回放](#static-replay)生成 Bash 数组，去掉 `--sweep`，分别运行 `"${replay[@]}" --response-sweep --close-s 0.85` 和同命令追加 `--linked --green-pose 308.24 -16.29 38.89 60`。固定 30 Hz、时延 56 ms、像素抖动 0。按 `response_keys` 依次缩放空爪模型的时间常数、死区、重力静差和延迟，标称加 9 组扰动见脚本 `RESPONSE_SCALES`。这是敏感性试验，倍率不代表实测偏差。去除回放自行设置的 18 s 取图上限，沿用实机配置 75 s 超时。两个扫描开关同时指定则做笛卡尔积。

**起升故障**　7 个起点 × 10 组响应 × 单抓及联动。固定相同闭爪状态重放抬升，`741553f` 的窄条件预紧通过 126/140，10 组无相邻安全 tick，4 组步长失败。比较两种提前预紧，固定肩肘一起上行与按首段方向分轴选择均为 138/140。仅统计成功轨迹，在持物最低角点抬高不足 10 mm 阶段，刚性附着模型的块底中心最大水平偏移分别约 5.42 和 2.72 mm，旧版约 10.08 mm。该量由五轴反馈外推，与下探 TCP 横偏和自由块滑移分开计算。

**生效接口**　`SO101ServoBus.move_smooth_to(..., lift_preload=False)` 默认沿用原插值。本树静止模式持物抬升传 `True`，仅在保留 F6、上行、有途经点和净空回调的路径允许。按第一路点减起点实测角选择差值小于 −0.25° 的 F2、F3，沿用方向前馈死区。选中的轴在首段前平滑建立上行补偿，不撤掉已有更强预紧，首段后过渡至终点方向补偿，插值时扣除重复项。其他轴仍渐增前馈。终点物理目标和到位判据不变，关节角单位 deg。此布尔开关取代本轮 `73540c7` 的 `prime_lift` 和 `39314f2` 的字符串参数，实际分轴记录见[日志](Task2腕部时序与缓降对照.md#static-lift)。

**剩余两组**　22:22 的联合高响应参数扰动（1.25、1.1、1.08、1.25），15° 抓姿原位抬升可解，终点实际俯角 28.44° 接近 28.5° 界限，F2 仍差约 1.24°，超过 1.2°。静止抓姿 15° 或 20° 且原位解的俯角余量不足 1.2° 时，优先试[先抬离再回收](#static-lift)。回收不安全仍保留原位解。原位无解时只对 20° 允许这条回收路径。

**结果**　两模式各 70/70 完成控制与 0.85 s 独立接触检查，单抓、联动下探最大横偏分别为 3.154、2.888 mm。两模式各 8 组 20°、2 组 15° 采用回收，其余原位。联动给定 60° 的转运规划 70/70 可行。另按下节 6 组相机重跑，0.80 s 接触与 0.85 s 接触计数未变。报告位于本机 `/tmp/kaola21/{pick_pressure1,linked_pressure1,pick_after,linked_after}.json`。337 项单测通过，未接设备。现场须复核[闭爪后是否先抬离、失持与净空](Task2实机调试与协作学习手册.md#static-lift)。

<a id="linked-lift"></a>

### 2026-12-21 联动抓取与肩轴先预紧

**故障与处理**　用 `87d1ea1` 的[悬停起点回放](#static-replay)复现联动 18 组起升失败。19:33 第 1 组闭爪后 F4 目标 89.98°，抬升第 32 步 F2 实测仍为 58.07°，F3 先从 −62.42° 松到 −62.33°，块底净空逐渐不足，下一次量化无合法解。直接沿用回收路径的肩肘预紧仍失败。首轮修复 `39314f2` 在静止模式下，原位起升首路点 F4 距上限 ≤精细到位容差（1.2°）、F2 减小且 F3 增大时，先维持 F3 指令，把 F2 的 35 tick 上行前馈提前建立并保持。插值时扣除该轴的渐增项，终点仍按原关节角验收。步长、关节、持物、净空保护和 8° 放置倾角上限均不变。

**后续**　扩大五轴响应对照后改为[按首段方向预紧](#lift-response)，当前接口与首轮不同。保护测试见 `tests/test_m21_plunge_feedback.py`。

**离线结果**　下节命令分别取单抓、联动，两组 42/42 到 `DONE`，途中下探最大横偏 2.045 mm。联动 24 组 10°、12 组 15°、6 组 20°，不改变小角度优先顺序。MuJoCo 另以 0.80 s 闭爪，单抓及联动均 42/42 升高超过 40 mm、无禁止接触，严格接触通过 30/42 和 24/42，最长缺双指接触 1 ms。0.85 s 各 42/42 通过，联动升高 79.24–82.40 mm。新增逐拍 `grip_sample`，未添加固定闭爪等待。报告 `/tmp/kaola21/{pick_final,linked_final}.json`，两份因含 0.80 s 检查退出 1。单抓只选 0.85 s 时退出 0。

**交接边界**　`--linked --green-pose 239 -85 37.6 12` 的转运规划 6/42 → 22/42。使用 `codex/task2-sim@0a271f7` 记录的 12 月 20 日 22:11 居中静态测量（`#sim-release-center`），`--linked --green-pose 308.24 -16.29 38.89 2.88` 为 24/42，另 18 组放置倾角超 8°，退出 1。绿块数据与各次蓝块采集不同步，仅用于条件对照。取未通过的 3 个摆位首组，10°–20° 每 0.5° 做候选几何筛选，即便允许各角度回收，22:22 最小可规划抓姿为 15.5°，22:42 和 23:11 为 12.5°，均无法解决该摆位的倾角超限。未改 M2.2。

**摆位对照**　以实测居中 XY 和顶高为常量，只改变绿块的合成偏航。7 个首组姿态按 5° 步长扫 0°–85°，55°、60°、65°、70°、75° 均可规划。再用回放记录的角度（保留 2 位小数）分别复查 55°、60°、65°，各 42/42 可规划。完整重跑下节命令并改为 `--linked --green-pose 308.24 -16.29 38.89 60 --close-s 0.85`，控制、独立持物检查与转运规划各 42/42，最大预测放置倾角 2.41°。见 `/tmp/kaola21/{anglecheck,yaw,scan55,linked_60.json}`，最后一份退出 0。这里的 60° 是 90° 对称偏航，亦即 −30°。该参数只供转运几何检查，P2 接触验证仍用默认绿块位置、无框。未验证带载转运、视觉跟踪、释放和撤爪。

<a id="plunge-replay"></a>

### 2026-12-21 从真实预抓反馈起步复现固定指接触

悬停回放使用合成腕部帧，会重新对中，漏掉了 19:12 预抓残差。新增 `--from-plunge`，逐次取 `pick_plunge` 对应的 `descent` 腕部定位和编码器读位，以及紧邻的已发流式目标。用记录的 0.01° 指令还原整 tick 预紧。假定已稳定、首拍关节速度为零，按原有预抓门限与实际单抓入口运行。缺外置检测时只模拟在线帧，取消、不相邻及跨轮的指令不配对。禁止叠加合成帧率扫描，允许响应扰动和独立接触评分。与[悬停回放](#static-replay)都不模拟串口故障或真实夹爪负载。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick \
  --sim-root ../kaola-winter-task2-sim --jobs 10 --missing-yaw-deg 1.728 \
  --from-plunge --response-sweep --close-s 0.85 \
  outputs/task2-so101-runs/run-20261220-{193347,205521,213912,224245,231131,231319}-* \
  outputs/task2-so101-runs/run-20261221-191214-*
```

**修正前**　控制基线 `dafdae3`，仿真树 `0a271f7`。9 次预抓 × 10 组空爪响应，控制 90/90，P2 独立自由块接触 80/90，失败全部来自 19:12 第 338 帧。10 组均在闭爪前出现固定指提前接触并越出夹持 tick 窗口，标称响应先触发 `fixed_jaw_box3`。接触时间与位置取决于碰撞体、自由块及边距，不能确定实机触碰位置和时刻。输出 `close_blue_tool_mm` 和 `lift_blue_tool_mm` 是 P2 的蓝块中心在工具系的位置，另记录运动段写入次数和肩轴最大正向领先角。报告在本机 `/tmp/kaola21/pbaseline.json`，接触评分不全通过时退出码为 1。相关回放单测 9 项通过。

**与 Task 1 对照**　[12 月 1 日实录](项目设备与当前方案.md)中的 3/3 桌面稳抓采用 25°、2150 tick 和当时的 −5 mm 张爪偏置。全流程悬停精修 0.8 mm，落点距框中心 15.2 mm，不能把落点容差当成夹取精度。[候选生成](../src/kaola_arm/grasp.py)先使用标定张爪 TCP，另有沿工具轴增加 4 mm 的候选。当前两套本地配置的张爪增量均为 −3.75 mm。以第 338 帧起姿，沿固定指所对侧面的外法向分解，预抓残差 1.60 mm 中约 1.48 mm 挤占固定指侧余量。沿用预抓原 XY 的方案需对照有限避让和俯角变化，不能直接再加历史标定量。M2.2 的 `observe_blue` 仍需可用的持物观测才能修正夹后偏差。

<a id="static-replay"></a>

### 2026-12-21 从首次悬停回放实际夹取入口

在 `task2` 仓库根目录用 Bash 运行。只读相邻可信仿真树的 `sim` 包，验证基线 `codex/task2-sim@0a271f7`，不需要打开设备。旧日志 19:33 缺偏航，显式指定 1.728°，其余日志均取原值。每份日志读取首次悬停发出的五轴目标和进入跟踪后第一份双路有效观测。回放用腕部当时估计作为合成静止顶面和桌高基准，初始外置 XY 固定。无原图检测、YOLO 和断流，不能用作视觉精度或真机成功率。

```bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
replay=(.venv-arm/bin/python -B -m task2_visual_servoing.scripts.replay_static_pick
        outputs/task2-so101-runs/run-20261220-{193347,205521,213912,222217,224245,231131,231319}-*
        --sim-root ../kaola-winter-task2-sim --missing-yaw-deg 1.728 --jobs 8 --sweep)
"${replay[@]}" --close-s 0.8 0.85
"${replay[@]}" --linked --green-pose 239 -85 37.6 12
```

**判读**　`done` 是 `_run_pick` 完成数，六个相机条件见[缓降对照](#static-descent)。触发前每次决策模拟 25 ms 处理时间，取帧延迟 3 ms，空爪模型只模拟五轴，F6 和在线 Gemini 为桩。可选的 `contact_pass` 另按闭爪时长（s）重放反馈轨迹，检查双指、超过一个块高、无禁止接触、位置在持物及已标定区间。独立的 `transit_planned` 用闭爪反馈、末次抬升反馈和指定绿块 X、Y、顶高（mm）、偏航（°）调用 `_plan_transit`，不执行转运或释放。报告完整时退出 0 表示所选检查均通过，1 表示存在失败，参数错误退出 2。多组时长有任一不通过就报 1。

**首轮回归**　控制基线 `73540c7`，单抓 42/42，0.80 s 接触 30/42、0.85 s 42/42，符合[原接触对照](#static-lift)。联动 24/42 到位，余下 18 组均为 10° 起升时 F2 尚未抬起、F3 已卸预紧。示例绿块仅 6 组可规划转运。若联动直接照搬单抓的 15° 优先，虽 42/42 夹起，示例摆位放置时 42 组均超过 8° 块体倾角上限，因此保留联动小角度优先。两轮报告 `/tmp/kaola21/{sweep_base,linked_before}.json`，退出 1。示例绿块 XY 和偏航来自仿真默认布局，顶高按 37.6 mm，非当晚实测位置。原型对照详见下节。

<a id="static-lift"></a>

### 2026-12-21 远伸抬升与闭爪交接

**原因与改动**　下节 `645a9d3` 的 6 个无解组合均来自 `222217`。腕俯仰 F4 在同一 XY 抬到终点时触限，预先规划抬升就会否决下探。仍优先原位抬升。在 15° 与 25° 之间增加 20° 候选，仅平放静止模式的 20° 抓姿在原位无解时允许回收。按闭爪 TCP 从实测抓取方向先上抬 12 mm，再沿同一 XY 抬到相对起点 55 mm，最后朝肩轴收半个块宽 20 mm 并升至顶面上方 65 mm。横移段按持物最低角点高于原物块顶面预检。全程保留逐步限位、净空、持物与取消检查。

**起升**　远伸时腕部先响应，肩肘静摩擦使模型预测的块底先下沉约 2 mm，触发原有净空检查。18°–25° 逐度试验仅换抓姿无法稳定通过。首版在回收路径起升前同时预紧 F2、F3，随后改为[按首段方向分轴预紧](#lift-response)，并对贴近俯角上限的原位解优先检查回收余量。新增路径逐段预检，不写 F6。见[现场核对](Task2实机调试与协作学习手册.md#static-lift)与[记录口径](Task2腕部时序与缓降对照.md#static-lift)。

**离线**　以上述 7 个实录起点和下节 6 组相机参数调用本树 `_run_pick`，从第一次悬停后开始，虚拟时钟、Gemini 常量新鲜估计、合成腕部 HSV，空爪响应外推到持物，F6 用 1818 tick 和模拟负载 65。42/42 到 `DONE`，36 组 15° 原位，6 组 20° 回收，途中下探最大横偏 2.05 mm。将每组五轴反馈另交 `codex/task2-sim@0a271f7` 的 MuJoCo 自由块模型，40 Hz、1 ms 步长、2146 → 1792 tick、无框。按平台默认 0.80 s 闭爪，42/42 升高 79.39–81.37 mm 且无禁止接触，闭爪末刻 39/42 双指接触，抬升每步均双指接触 30/42，最长中断 1 ms。0.85、0.90、1.00 s 各 42 组均保持接触。闭爪时间为单独的仿真输入，未据此外加实机固定等待。复核命令 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_m21_plunge_feedback`，中间对照 `/tmp/kaola21/{l2,d3,check34,check36,check40}`。持物负载、轴间滞后、相机断流和人手干扰仍需分别验收。

<a id="static-descent"></a>

### 2026-12-21 悬停确认与静止缓降

**范围**　基于 `780ce4f`，仍须完成裸桌测量、外置引导与悬停稳定。默认平放模式从进入缓降起假定蓝块静止。差分速度会随相机运动和短帧间隔波动，静止块缓降不用速度前馈，不再等待推块确认、两路位移或末帧速度趋势。腕部完整定位、偏航、工作区余量、实时 TCP 对中和机械稳定仍是硬条件。Gemini 必须在流式写入前在线，使用其补检时复核来源。丢腕部只允许短时原地等待或回抬。开启 `check_plunge_shift` 时全程恢复动态策略，旧 JSON 缺 `static_after_hover` 则沿用原缓降。详见[现场说明](Task2实机调试与协作学习手册.md#static-descent)和[字段](Task2腕部时序与缓降对照.md#static-descent)。旧版移位对照数据限对应版本。

**实录决策回放**　取下节 8 段 `motion.jsonl` 的连续 `descent`，上一 `pick_sample` 建锚。用 `read_end_s` 作决策时刻、`joint_s` 差分五轴，保留 `wrist_mm`、`obs_s`、偏航和速度。按当时已获完整观测处理，19:33 偏航采用历史值。沿录制反馈重放，8 段首次发出 `EXECUTE_GRASP` 的样本依次为 206、198、417、228、176、230、257、475。均无测速 HOLD。上述对照直接用记录的估计。另以[938 帧腕部原图](Task2腕部时序与缓降对照.md#raw-descent)重新跑 YOLO，8 段完整记录的首个计划样本均一致。另有 20:55 第 3 段人工中断的 19 帧，未触发。两种回放均未模拟新指令改变关节反馈。

**合成反馈对照**　19:33 至 23:13 的 7 份日志各取首次进入跟踪的实测五轴、上一悬停指令和腕部估计，合成固定蓝块顶面，使用 `task2-sim@0a271f7` 五轴空爪响应与本树量化、插值、腕部 HSV 和状态机。6 组（Hz、相机时延 ms、像素抖动标准差）为 (30,56,0)、(25,56,0.3)、(20,48,0.3)、(25,65,0.55)、(15,56,0)、(30,70,0.2)。种子 42，14 s 比较窗。基线 35/42，新版 36/42，`231319` 第 4 组原先超窗。新版 36 组缓降最大横偏 4.19 mm，基线 35 组为 3.93 mm，仍保留 5 mm 拦截。另 6 组均为 `222217`，能对中但原位抬升无解。中间结果 `/tmp/kaola21/{tlog,full0,full2}`。独立验证用 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_static_pick task2_visual_servoing.tests.test_ibvs_timing`，不连接设备。

<a id="static-plunge"></a>

### 2026-12-21 静止蓝块单抓与末段回放

**实录**　以 `task2@3e443b7` 为起点。12 月 20 日 19:33、20:55（两次）、21:39、22:42、23:11、23:13（两次）共 8 个 `pick_plunge`。最后 3 次的首步都缺检测帧，11 拍测速暂停后均恢复，详见[前次回放](#plunge-frame-start)。原日志没有独立采集戳，无法证明这三次相机仍在线。此前的横偏与反馈超时另见[19:33](#pick-feedback)、[21:39](#plunge-sat-deadlock)、[22:42](#plunge-release)。

**实现**　静止末段以有效采集的单调秒判断在线，检测和存图仍按同帧配对。单抓关闭移位检查时免去外置可见性筛选。默认顺序 0°、5°、15°、10°、20°、25°，联动与移位保护为 0°、5°、10°、15°、20°、25°。快筛沿 F5 邻近分支求整条下探与闭爪抬升，保留完整枚举回退、关节限位、净空与分支跳变否决。[日志](Task2腕部时序与缓降对照.md#plunge-feedback)与[复测](Task2实机调试与协作学习手册.md#plunge-feedback)。

**离线对照**　只读 `codex/task2-sim@0a271f7` 的 `sim/response.py`、`encoder_response_20261220.json` 和 P2 接触模型。仿真树当时有两份无关遮挡脚本改动，未加载或修改。用末拍锁定位置、流式指令、`smooth_start.actual` 和 4096 tick 虚拟总线驱动本树 `move_smooth_to`，19:33 偏航缺项取历史 1.728°。分别按最小可达角、固定 15°、固定 25°，每起点各跑标称与 9 组延迟、时间常数、死区、重力比例扰动。三组各 80/80 到达闭爪位。最小角策略下探耗时中位 14.01 s，15° 为 4.94 s，25° 为 4.29 s。15° 最大途中横偏 2.07 mm、终点横偏 0.46 mm，25° 为 4.46 / 1.63 mm。保留 15° 作为远伸单抓首选回退。

**接触范围**　MuJoCo 3.3.7，自由块按腕部末次估计摆放、逐轮桌高、无框、40 Hz 闭爪命令、规划抬升。24 条标称输入（含重合路径）在模拟闭爪结束均双指接触，抬升阶段双指占比 100%，蓝块升高 80.66–85.18 mm。这是按给定五轴轨迹的接触预测，未验证实物负载和带载响应。仿真树另跑 `check_mujoco_alignment --motion-log` 复核 21:39 至 23:13 四份记录，两档均通过（退出 0）。`check_mujoco_trajectory` 默认摆位 1,187 点无禁止接触，规定持物轨迹在 lift 第 375 号样本缺双指接触（退出 2），与自由块模型分开看。临时报告 `/tmp/kaola21/{align*.json,trajectory.json,stress0,p2base}`。未连接设备，未更改仿真平台。

<a id="plunge-frame-start"></a>

### 2026-12-20 23:11、23:13 测速复核与下探起步缺帧（`492a908`）

- **实机记录**　`outputs/task2-so101-runs/run-20261220-231131-zOZERT` 与 `run-20261220-231319-JWhDH7`，双 RGB，悬停 2.5 mm、预抓 2 mm，`check_plunge_shift=false`。按 `sample_id` 配对 `motion.jsonl` 的 `descent` 和 `pick_decision`。两轮分别暂停 4 次、2 次，均在 42–121 ms 内恢复。后一轮 155、179 号样本的腕部 XY 估计在 19.1、22.6 ms 内变化 0.645、0.696 mm，瞬时 33.76、30.76 mm/s 超过 25，三帧趋势仅 14.34、3.25 mm/s。157、181 号样本均恢复到瞬时与趋势 ≤10 mm/s。没有独立位移真值。终端只打印新 HOLD 原因，恢复流式控制不打印，第二段缓降全程无测速暂停。
- **取消点**　依次检查 290、257、477 号样本。缓降最后一帧到 `FINAL_GRASP` 决策间隔 4.696、1.636、1.633 s。三次首条 `pick_plunge_guard` 均为 `gemini_frame_s=null`、`ok=false`，报 `plunge observation timestamp missing or expired`，未执行下探步或闭爪，回到跟踪并回抬。257 号取消约 34 ms 后下一条采样已有检测帧。两轮最终均为键盘中断。
- **原因与边界**　`492a908` 的 `frame_only` 跳过了原有的刷新位姿和最多 180 ms 等待蓝块的步骤，`cancel_plunge` 仍要求有 ≤250 ms 的检测帧。规划期间 `poll_planning` 会尝试刷新位姿。同期 SDK 报队列满丢帧，无法仅凭空值区分采集积压、检测尚未发布或位姿断档。
- **离线复核**　用进入缓降的 `pick_sample` 初始化 `SpeedReview.seed`，逐条以 `joint_s`、`obs_s`、`wrist_mm[:2]`、`speed_mm_s` 调用 `update`，判定和原因与日志一致（143/143、256/256）。`.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_ibvs_timing task2_visual_servoing.tests.test_m21_plunge_blind_guard` 通过 22 项。未改控制或接入设备。

**2026-12-20 修复与离线验证（基于 `824f69c`）**

- **执行路径**　`_run_pick` 在静止块规划后读实测关节，`_wait_for_plunge_frame` 最多等 180 ms，轮询间隔 10 ms，继续检查停止请求和舵机健康。沿用 80 ms 起步余量，要求同锁检测帧龄在 0–170 ms 内，允许无蓝块。超时走原有下探中断计数，不发下探或闭爪指令。保留逐步检查、写前截止、闭爪保护和开启移位检查时的等蓝块路径。新增 [`pick_plunge_frame_wait` 事件](Task2腕部时序与缓降对照.md#plunge-feedback)，不改共用接口。
- **测速提示**　复核恢复且本周期流式写入成功时打印一次 `Wrist speed resumed`，写前否决时只报拦截原因。门限、滤波和状态机未改。重放 399 个缓降周期判定一致，符合提示条件的样本分别为 227、231、249、266 和 157、181。
- **时序对照**　假时钟下无蓝块但新鲜帧延迟 34 ms 到达，约 40 ms 放行。持续缺帧等满 180 ms 取消。用 `Gemini305Stream` 缓存复核 23:13 第 258 号保存帧，其关节读回时帧龄约 194.6 ms，单靠该帧不能起步。合成后续 60 ms 帧龄的检测帧时可通过，位姿过期仍拒绝。原始记录未连续采样后台检测帧，不能推断三次实机均可通过。按[手册](Task2实机调试与协作学习手册.md#plunge-feedback)受监护复测等帧、首步及闭爪。

- **回归**　用 `.venv-arm/bin/python -B -m unittest` 分组执行 `task2_visual_servoing/tests/test_*.py`，18 个模块 319/319 通过，含起步超时零写入、写前过期、停止请求及恢复提示。运行 `task2_visual_servoing.scripts` 下的 `test_ibvs_sim_offline`、`test_task2_pbvs_sim_offline`（`--output` 指向临时目录），4/4、9/9 通过，安全违规计数均为 0。`run_task2_pick_stack --dry-run` 与加 `--pick-only` 的预检均通过。未接入硬件。

<a id="plunge-shift"></a>

### 2026-12-20 静止蓝块的下探移位对照（基于 `a9f186a`）

- **现场约定**　组长确保预抓到位后蓝块不再被推走。主入口单抓和联动均按 `state_machine.check_plunge_shift=false` 执行，整个末段均适用，不按 Z 分段。缓降仍按两路各自起点检查 7.5 mm 移位，预抓对中、测速、可达性和单抓规划视野预筛不变。没有证据表明 22:42 的停机由移位引起。
- **边界**　`_pick_machine` 透传可选布尔值给 `M21StateMachine`，旧配置缺省和直接构造默认开启。关闭后从 `EXECUTE_GRASP` 起保留预抓锁定的 XY，不再等待新蓝块检测，不因外置蓝块缺测、移位或超过自遮挡窗口而取消。下探、微调、五轴保持与首次闭爪前仍核对外置检测帧在线和位置保护。若蓝块被意外推走可能空夹。恢复检测设为 `true`，自遮挡窗口为 4 s。原始记录和单调时间戳语义见[时序](Task2腕部时序与缓降对照.md#plunge-feedback)，操作见[手册](Task2实机调试与协作学习手册.md#plunge-feedback)。
- **复现**　运行 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_m21_plunge_blind_guard task2_visual_servoing.tests.test_m21_ibvs.M21Test.test_descent_fault_identifies_drift_push_and_loss task2_visual_servoing.tests.test_m21_ibvs.M21Test.test_table_pick_config_uses_geometry_and_preserves_old_profiles`。模拟新鲜帧下无目标、移位 12 mm、帧龄 300 ms、写前断流及闭爪前横向和高度偏离，另覆盖开启模式和缓降推块。同一模拟路径下，蓝块静止两档均可到闭爪步骤，起步缺测或移位 12 mm 仅关闭检查时继续，帧龄 300 ms 两档均中断。分组单测 315/315，IBVS 4/4、PBVS 9/9 与单抓、联动预检通过。未使用串口或相机，未验证实机夹持。

<a id="plunge-release"></a>

### 2026-12-20 22:42 肩部卸载、肘部反向跟随与下探暂停

**实机证据**　`task2@63d1726`，`scripts/task2-so101-save pick --sync-frames --relax-hover-xy`，`run-20261220-224245-1MMeSR/motion.jsonl`。73/73 次缓降有 Gemini 估计，53/53 次下探守卫通过，未走自遮挡分支。样本 176 锁定 XY，腕部偏航 85.919°，选 15° 抓取。桌面基座 Z −0.993 mm，顶面 39.007 mm，预抓采样 63.544 mm，规划后实测起步 63.267 mm，预期闭爪 21.007 mm。第 12/62 步后首次暂停（行 1401）高度差 +3.308 mm，横偏 0.286 mm。末拍（行 1479）Z 约 63.45 mm，参考 60.11 mm，偏高 3.341 mm，横偏 0.373 mm。约 1.01 s 未恢复，冻结，未闭爪。位置均由编码器 FK 推算。

**方向与原因**　F2 实测 35.03°，该步参考 35.84°，F3 实测 −38.15°，参考 −38.32°。在该姿态单独改变 F2 至参考约降低 TCP 3.84 mm，单独改变 F3 约抬高 0.52 mm。F2 承接上抬预紧约 −3.96°，首次暂停至末拍下发 32.13° → 34.59°，仍比实测低约 0.44°。F3 同期 −38.95° → −39.47°。两轴反馈未变。旧非饱和分支偏高时仅按关节差约 8%/拍积分，F2 每拍约 +0.064°，F3 约 −0.013°。指令曾改变，未测到关节力矩，静摩擦阈值与实际负载不能从本轮唯一确定。[21:39](#plunge-sat-deadlock) 则需 F2 上抬，保留对应预紧余量与饱和代偿。

**控制与保护**　`_PlungeFeedback.update` 仅在高度偏高触发暂停、横偏与关节滞后合格且肩轴未饱和时，按肩肘各自的参考差和 Z 雅可比方向加快释放反向预紧，快卸增量不跨越实测位置，单拍仍 ≤0.1°。起步带 F2 负预紧且首段 F2 增大、F3 减小时，肩肘名义步长分别 ≤0.16° 和 ≤0.10°，给肘部足够跟随时间。原路径由 62 步细分为 216 步（40 Hz 名义 5.40 s），不改变几何终点。按组长要求将途中双向高度暂停线改为 3.5 mm，终点与首次闭爪前仍须 <3 mm。连续暂停 1 s 冻结、5 mm 横偏硬限、7.5 mm 移位保护、逐拍预紧及量化限步不变。

**离线对照**　用 `.venv-arm/bin/python -B -m unittest task2_visual_servoing.tests.test_m21_plunge_feedback task2_visual_servoing.tests.test_m21_plunge_blind_guard` 复现代表组。固定上述路径、关节静摩擦区间外每拍跟随 60%、两拍延迟，F2 下行临界差依次取 −0.40、−0.30、0、0.15、0.40°，F3 上行取 −2.38°。旧版 5 组都在第 12 步超时，只改途中门限 4 组走完、1 组第 13 步超时。新控制上述 5 组延迟 1–3 拍共 15 组，另取 F2 下行 −0.65、0、0.20°，F3 上行 −1.6、−2.9°，延迟 1、2、4 拍共 18 组，33 组均到位，最大横偏约 1.35 mm，最大提前下沉约 1.73 mm。强制卡死 F2、F3、肩肘、五轴均超时冻结，单卡 F3 曾提前下沉约 4.76 mm，暂停线不保证消除动态越限。以上为合成响应，未验证夹持与接触。

**遮挡复核**　848×530 张爪 FK 遮罩投影按末次外置中心估计，名义路径最后 134 拍可能遮挡。对照上述测试中的 3 组能运动的反馈与缓降首末外置、末次腕部共 3 个顶面中心，按偏航 85.919° 预测直到到位微调结束的连续遮挡约 3.375–3.425 s。按组长要求将已确认自遮挡时限从 2.5 s 改为 4.0 s，给帧龄和调度留余量。可见时继续检查移位，遮挡帧不能续期。完全遮挡时无法独立确认蓝块是否移动。见[时序与日志](Task2腕部时序与缓降对照.md#plunge-feedback)与[受监护复测](Task2实机调试与协作学习手册.md#plunge-feedback)。全量单测 314/314、IBVS 4/4、PBVS 9/9、单抓及联动预检通过，未连接实机。

<a id="hover-xy-trial"></a>

### 2026-12-20 单抓悬停对中临时对照

- **范围**　按组长要求小幅放宽腕部中心判定。仅 `pick --relax-hover-xy` 把 `IBVS_TRACK → IBVS_DESCENT` 的 TCP 与腕部蓝块中心 XY 距离容差增加 0.5 mm。本轮状态机实例保存 `hover_settle_xy_mm`，不改配置。保留连续稳定 0.6 s、预抓 2 mm、缓降跟踪 5 mm、移位 7.5 mm 和全部规划检查。仿真树无需改接口。
- **复核**　`222217-7gx5Qm` 第 3–32 / 33–1066 个样本的最小 XY 距离为 4.30 / 9.29 mm。旧实录没有一拍能单靠临时选项进入缓降。两帧估计差约 2.34 mm，属于位置变化量，不能当成对中误差。首拍超时、低位起身及末段可达性不受选项影响。
- **离线**　`.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_m21_ibvs.M21Test.test_relax_hover_xy_is_per_pick_and_does_not_relax_pregrasp` 验证临时 2.50 mm 放行、2.51 mm 拒绝，下一实例 2.30 mm 拒绝、2.00 mm 放行。临时模式到预抓仍偏 2.50 mm 时不能执行下探。本次分组单测 311/311 通过。悬停修复另已通过 IBVS 4/4、PBVS 9/9 及单抓和联动离线预检。实机待按[手册](Task2实机调试与协作学习手册.md#hover-xy-trial)受监护复核。

<a id="hover-pitch-limit"></a>

### 2026-12-20 22:22 远伸悬停时腕俯仰触顶

- **实机**　`run-20261220-222217-7gx5Qm`，`pick --sync-frames`，本轮顶面 38.785 mm。第 3 个样本写前过期，第 4 个已恢复，详见[时序复核](Task2腕部时序与缓降对照.md#hover-expiry)。第 4–31 个样本 28 次流式写入，F4 目标均为 90°，反馈均为 89.80°。TCP 从 103.135 mm 降到第 32 个样本的 88.531 mm，低于 88.785 mm 下限，触发原 XY 回抬。`source=None` 表示恢复动作不使用物块坐标。
- **持续失配**　回抬后跟踪 39.28 s，直至 `KeyboardInterrupt`。第 150–1066 个样本，F4 目标一直触顶，F2 参考比反馈低 2.20°，发送值比反馈低约 3.96°。TCP 相对腕部估计 XY 误差中位 10.64 mm，高度比目标 103.785 mm 高 3.37 mm，无法连续 0.6 s 满足 XY ≤2 mm、绝对高度误差 <1.5 mm。没有进入缓降或验证 21:39 的末段修复。
- **改动**　原加权 DLS 在求解后裁剪 F4，肩肘仍按腕部可继续转动的假设执行。现在按积分参考到 F4 上界的剩余角度限制正向速度，触限时固定该轴、俯角权重取原值的 1/4，重解其余关节。若 F2 上抬也耗尽余量，两轴一起固定后重解。保留 25° 目标、末段俯角检查、工作区制动、量化与步长保护。仅修改 Task 2 IBVS 求解器内部，仿真树未同步。
- **离线复现**　运行 `.venv-arm/bin/python -m unittest task2_visual_servoing.tests.test_m21_ibvs.M21Test.test_hover_at_wrist_pitch_limit_keeps_clearance_and_enters_descent`。实测初始角，固定腕部第 3 个样本的中心、偏航 87.8°，外置固定在第 3 个样本，图像速度为零。40 ms 步长，合成静摩擦和滞后，沿用实际量化器。另以腕部第 500 个样本的中心替换，分别取 F2 静摩擦 1.8° / 2.0°。旧版 `057fcae` 四组均在第 12–19 拍跌出 XY 追踪高度区间（目标以下 8 mm）。新版最大掉高 4.70 mm，第 140–144 拍进入缓降，切入时 XY 误差 0.76–0.78 mm。
- **边界**　继续上述合成响应到预抓位，第 3 个样本的中心 [307.692, 188.985] mm 两组均因下探和抬升无法同时规划而中止。第 500 个样本的中心 [305.408, 188.490] mm 两组均进入 `FINAL_GRASP`。两处是不同时间的估计，不能作为真实移块量或成功率。未仿真实际遮挡、闭爪和带载动作。22:23 重启见[低位条件](Task2实机调试与协作学习手册.md#low-start)。下次先受监护验空爪起姿和跟踪，复核悬停、两路定位和路径可达性，再验缓降及单抓。

<a id="plunge-sat-deadlock"></a>

### 2026-12-20 21:39 远伸下探第 43 步暂停超时修复

**实机现象与日志证据**　受监护实机 `run-20261220-213912-VW8njt`（`table_z=-1.07 mm, top_z=38.93 mm`）顺利通过裸桌自检、`IBVS_TRACK`、`IBVS_DESCENT`（`129/129` 帧零缺测，中位帧龄 `102.1 ms`）与规划（`1.79 s`），进入 `M2.1 plunge` 后 `pick_plunge_guard` 连续 `94/94` 帧 `ok=True`（`71` 帧唯一图像、约 `29.6 fps`，零误取消），证实 `7272644` 的 FIFO 活锁与下探守卫修复生效。但下探至第 `43/99` 步（`Z=47.3 mm`）后连续暂停 `1.006 s` 并安全冻结，报 `Plunge feedback failed to recover within 1 s`。

**三重耦合根因**
1. **肩轴向上预紧零余量**：同次运行 `M2.1 Startup lift` 第 58–75 步实测表明，在远伸位（`R≈343 mm, τ₂=0.605 Nm`）F2 仅静止悬停即需 `-3.95°` 预紧，向上突破静摩擦需 `-4.13°`、平稳上抬需 `-4.22°~-4.66°`；而 `7272644` 把下探 `limit_deg` 精确卡死在 `initial_preload=3.954°`，令 `sent[1]` 全程锁定在 `20.09°`，F2 始终停在 `24.04°` 一格不动，无法跟随路径中段 `-1.89°` 上抬（终点 `-1.15°`）。
2. **饱和代偿与原始关节角滞后判据死锁**：第 43 步时 `xy=0.73 mm`、`z=-2.13 mm` 均远在 `3.0 mm` 暂停线内，唯一触发暂停的是 `lag[2]=+2.01° >= 2.0°`。肩轴饱和时 `_PlungeFeedback` 主动用 F3/F4 偏离参考轨迹来托住 TCP 高度（0 mm 误差要求 `dJ3=-2.89°~-3.54°`、`dJ4=+2.33°~+3.03°`，俯角仅差 `1.0°~1.4°`），而 `pause` 仍强制 `max(|lag|) < 2.0°`，导致控制器越托高越永久暂停；同时 `bias[2]` 相对 `intended` 限幅使 F3 实际相对 `actual` 仅剩 `-1.94°`（低于自身 `-2.38°` 重力静差），F3 饱和后 F4 单边积分把 XY 拉偏至 `2.02 mm`。
3. **末段到位微调未适配饱和态**：若肩轴在终点仍落后 `-1.15°`，原 `smooth_settling` 会按原始 `target_q - actual` 将 F3 往低处推并破坏已代偿高度。

**修复与对抗核验加固（仅修改 `task2_visual_servoing/core/servo_bus.py` 与 `tests/test_m21_plunge_feedback.py`）**
1. **分轴分方向预紧包络与量化器硬过滤**：仅对承担臂重的 `J2/J3` 向上方向（`sent < start`）放宽至 `min(5.0°, max(3.5°, -init + 0.85° + quant/2))`，其余轴及全部下压方向严守 `3.5°`；下探与微调每拍均将分方向预紧包络与连续步长取交集并传入 `_quantized_goal(..., goal_bounds=...)` 过滤每个解码 tick（无交集即冻结）；`_last_settled_preload_bounds` 把分轴分方向边界延续到 `_hold_settled_preload` 与抬升起点，消费后恢复 `3.5°`。
2. **活动集饱和迟滞、任务空间代偿与双饱和防风偏**：`_PlungeFeedback` 加入 `0.25°` 退出迟滞防止 `±1 tick` 编码器抖动反复切换模式；饱和时暂停判据改为 `xy >= 3 mm | |z| >= 3 mm | |lag[0]| >= 2° | |lag[4]| >= 2° | |Δtilt| >= 3.5°`，代偿轴按相对 `actual` 物理预紧限幅，J3 同向饱和时停止单边积分；非饱和提前下沉（`lag_z < 0`）并入雅可比上抬修正加快破静摩擦。
3. **饱和态任务空间到位微调**：`smooth_settling` 在肩轴持续饱和时改为保 `(XY, Z, F5)` 微调，并要求 `xy < 3 mm`、`|Δz| < 3 mm`、`|Δtilt| <= 3.5°`、`J1/J5 <= 1.2°` 与分方向预紧合格才放行闭爪。

<a id="plunge-bobbing-fix"></a>

### 2026-12-20 20:55 下探前外置消失与反复上下浮动排查修复

**实机现象与日志证据**　`run-20261220-205521-rCYrLX` 在 `table_z=-1.221 mm`（`top_z=38.779 mm`）双 RGB 模式下，两次稳定缓降至预抓位（`sample_id=220, Z=64.21 mm` 与 `sample_id=419, Z=63.39 mm`，`gemini_age_s=43.1 / 21.7 ms`），进入 `FINAL_GRASP` 规划分别耗时 `3.55 s` 与 `3.40 s`。同期 `Log/OrbbecSDK.log.txt` 连续报告 10 帧输出 FIFO 满溢丢帧；`M2.1 plunge` 第 0 步 `pick_plunge_guard` 读到 `gemini_s=null, gemini_frame_s=null` 触发 `Guard canceled smooth motion` → 回退 `IBVS_TRACK` → `Below hover floor` 抬升至 `98–106 mm` 反复升降。

**四项修复与对抗复核加固**
1. **FIFO 积压排空与规划快筛**：`Gemini305Stream._read_latest_capture_frame()` 在后台排空 Orbbec FIFO 积压旧帧（不被中间重复时间戳打断），若队尾帧已逼近 `250 ms` 时效上限则重读下一帧新图，避免在准过期帧上耗时拟合形成活锁；`_plan_erect_plunge()` 增加同腕部分支终点快筛，实机起步前对 `Gemini305Stream` 刷新位姿并最多等待 `180 ms` 同步新鲜观测。
2. **远伸流式重力预紧全链路承接**：今日 4 轮实机流式记录中远伸肩轴稳态静差恒达 `3.96°`（流式限 `4.5°`）。`SO101ServoBus.move_smooth_to(plunge_xy_mm=...)` 新增 `PLUNGE_PRELOAD_TOL_DEG=5.0°`，按本次起始流式预紧动态承接上限（无初始预紧时仍严守 `3.5°`），同步约束到位微调 `|actual - sent|`、闭爪保持 `_hold_settled_preload` 与紧随的抬升起步，消费后恢复默认 `3.5°`。
3. **蓝色从臂遮罩边缘漏色几何筛除**：`detect_blue_cube_from_rgb()` 遍历全部 `>=64 px` 连通域做桌面反投影与 `fit_pick_patch` 立方体几何校验；贴靠 `ignore_mask`（`5×5` 膨胀邻域）的非立方体前臂漏条不再误杀唯一合法蓝块，多个合法方块或独立于遮罩的 `>=50%` 面积未知蓝块仍按歧义拒绝。
4. **正向确认的末段 FK 自遮挡盲区与中断上限**：新增 `pick_target_self_occluded()`（须先确认无机器人遮罩时目标在画面与工作区 ROI 内可见，排除越界/出 ROI 伪自遮挡）。仅当本次下探入盲区前已在 `2.5 s` 内验证过可见静止目标、TCP 保持在 `5 mm` 锁定走廊、相机检测帧与位姿遮罩实时在线（`<250 ms`）且确属机器人自身 FK 遮挡时，允许末段无外置检出完成闭爪；`pick_plunge_guard` 记录 `ok / self_occluded / reason`，连续 `max_plunge_interrupts=3` 次下探中断即报错停机，杜绝无限升降。

<a id="wsl-serial"></a>

### 从臂串口与 Gemini 的 WSL 挂载恢复

**2026-12-20 20:51**　`205052-eb9vGS` 已通过显示预检和腕部 CUDA Graph 预热，随后在握手阶段空读。20:51:02 内核报告 USB/IP 连接重置和设备移除。Windows 仍能识别从臂，重新挂载后六轴只读核验通过。重置原因未确认。启动阶段允许按配置的 CH343 序列号恢复一次，运动期间不重连、不自动续跑。26 项相关回归和带窗口单抓离线预检通过。未主动断开设备复现，未实际抓取。[现场排查](Task2实机调试与协作学习手册.md#wsl-serial)与[核验记录](Task2腕部时序与缓降对照.md#serial-exclusion)。

**2026-12-22 23:33**　`run-20261222-233328-JK9Wfs` 腕部预热完成后等待串口超时。Windows `usbipd state` 中从臂 `5B90100526`（当时 `3-1`）和 Gemini（当时 `2-2`）均显示挂载到本机，Ubuntu `6.18.58.1-microsoft-standard-WSL2` 中 `/sys/bus/usb` 和 `vhci_hcd` 均不存在。加载 `vhci_hcd`、`cdc_acm` 后，虚拟控制器的端口表仍为空。解除两台设备的残留挂载并逐台挂载后，从臂 by-id 恢复到 `ttyACM0`。腕部相机按 `dshow:USB HD Camera` 走 Windows，复测前已交还 Windows。`run-20261222-233616-zfTJFG` 的 `observe 8` 完成 8 周期。`run-20261222-233645-RUpIeA` 的 `observe 8 --save-frames` 再完成 8 周期，保存腕部 8 张、外置 5 张唯一帧，两轮配对核验均无异常。保存原图这轮的裸桌自检法向差 `0.77°`、高度差 `+0.38 mm`、内点 `69.9%`。验证期间保持现有力矩和位姿，未执行抓取。系统层操作仅在当前 WSL 实例生效，启动时的异常状态成因未确认。[复测与恢复步骤](Task2实机调试与协作学习手册.md#wsl-serial)。

**2026-12-23 21:15**　Ubuntu `6.18.58.1-microsoft-standard-WSL2` 中无 `/sys/bus/usb/devices`，Windows `usbipd list` 中从臂 `5B90100526`（当时 `2-1`）与 Gemini 305 `CV284600007R`（当时 `3-2`）均为 `Shared`。载入 `vhci_hcd` 和 `cdc_acm` 后，按本次 BUSID 逐台执行 `usbipd attach --wsl --busid <BUSID>`，两台均转为 `Attached`。从臂 by-id 指向 `/dev/ttyACM0`，六轴 EEPROM 与本机校准一致，`Present_Position` 连续 5 次均回读六轴。Gemini 以 5 Gbit/s 枚举，运行 `.venv-arm/bin/python -B -m task2_visual_servoing.scripts.check_green_cube_rgbd --plane-only`，获得 15 帧通过 75% 有效深度门限的 `848×530` RGB-D，裸桌法向差 `0.624°`、高度差 `+0.300 mm`、内点 `71.5%`。诊断结束后释放串口和相机取流连接，两台设备保持挂载。复查时以本次 `usbipd list` 和设备序列号为准。抓取与叠放验收沿用受监护实测流程。

<a id="gemini-usb-stream"></a>

### 2026-12-24 Gemini 10 Gbps 标称口出流实测

02:55–02:59，按 `usbipd list` 确认 `2bc5:0840` 在 `1-24`，用 `usbipd attach --wsl --busid 1-24` 挂载。Windows 对该设备所在的根集线器 24 号口执行 [USB 连接速率查询](https://learn.microsoft.com/en-us/windows-hardware/drivers/ddi/usbioctl/ns-usbioctl-_usb_node_connection_information_ex_v2_flags)，返回 `0x3`，SuperSpeed 运行位为真，SuperSpeedPlus 运行位为假。WSL 相机设备节点 `speed=5000`，收发各 1 lane。12 月 23 日的旧口记录也是 5 Gbps。本次只测新口，无同条件端口吞吐对照。

基于 `task2@ca1d40c`，在 `.venv-arm` 中调用 `Gemini305Stream.start()`，逐档在内存设置 `gemini305.profile` 为 `[848,530,30]`、`[1280,800,30]`。沿用 MJPG + Y16、软件 D2C、`Default` + `SW_TD1`、AE/AWB 和各档视差校正。15 帧启动自检后，各轮以约 1 ms 间隔轮询 `get_latest_frame()` 约 15 s，按递增时间戳计数，发布频率取首末帧间隔。只开 Gemini，结束后停流并保留挂载。

| 请求档位 | 裸桌法向差 / 高度差 / 内点率 | 发布帧数 / 频率 | 帧间隔 P95 / 最大值 |
| --- | --- | --- | --- |
| `848×530 @ 30` | `0.452° / +0.344 mm / 66.8%`，通过 | `452 / 30.02 Hz` | `36.0 / 49.2 ms` |
| `1280×800 @ 30` | `0.173° / +0.247 mm / 63.1%`，通过 | `183 / 12.47 Hz` | `189.0 / 1725.2 ms` |

高档复测在停止后台检测线程后，各用约 10 s 顺序采样。直接从 SDK 取同时含彩色和深度的帧组为 `13.39 Hz`，另一个窗口走 Task 2 的对齐、有效深度筛选和解码为 `17.47 Hz`。SDK 在本轮记录一次彩色时间戳异常，帧率波动在 SDK 同步帧层已可观测，成因待查。高档能采原尺寸彩色与配对深度，静态采图可用。闭环默认保持 `848×530 @ 30`，高档需复核同步帧间隔后再评估闭环，未验证运动时的定位收益。

<a id="wslg-show"></a>

### 2026-12-20 WSLg 窗口预检

`204517-7W8nqE` 在设备启动前因 OpenCV HighGUI 不可用退出。快捷入口按 `--show` 单独加载同版 Qt 构建，保留原无窗口依赖。未设 `DISPLAY` 时在本机 WSLg 下通过 `dry-run --pick-only --show`。模拟实机入口并导入 YOLO 后，测试画面可见。未运行真实抓取。[安装与复测](Task2实机调试与协作学习手册.md#wslg-show)。

<a id="pick-feedback"></a>

### 2026-12-20 末段反馈与低位恢复（基于 `a3e36d9`，未连接设备）

**末段横偏**　19:33 记录 `193347-once-yf96zhff` 的第 207 个采样、`smooth_start` 与 `guards.jsonl` 末帧可复算出实测起始俯角 22.812°、F2 命令与反馈相差约 3.96°、末帧横偏 5.055 mm。以原来选中的 25°、偏航 1.728°、终点 Z 20.438 mm 重解，首段肩轴目标由约 20.99° 变为 23.98°，接近 24.66° 实测起点。横偏是编码器 FK 推算，不能作外参修正依据。

- `_plan_erect_plunge` 从实测俯角开始分段插值，动作携带锁定的 `target_xy_mm`。生产下探调用 `move_smooth_to(plunge_xy_mm=...)`，从实测位置规划。上一条指令仅用于限步和预紧续接。以实测反馈对照上一物理参考点，横偏 ≥3 mm、绝对高度差 ≥3 mm（[22:42 后改为 3.5 mm](#plunge-release)）或单轴误差 ≥2° 暂停进度。每拍仍核对新鲜外置观测、量化步长和净空。连续暂停 1 s 无恢复则冻结退出，横偏 >5 mm 或移位超限仍中止本次下探。
- `_PlungeFeedback` 按阻尼最小二乘纠正横偏，预紧增量每拍限 0.1°。早期单向高度判断未拦下肩轴多转 1.75° 造成的约 8 mm 提前下沉。改双向后，固定肩轴压力例曾因高度差一直超限而冻结。现在肩轴上抬预紧达到上限且仍落后时，去掉雅可比肩轴列，用其余轴同时修正 XY 和高度。保留 3.5° 预紧和 0.55° 量化步长约束。末端到位、闭爪保持与第一步闭合前复查高度，实测与目标须相差 <3 mm。即使图像未换帧，闭爪前也重读关节、核对锁定线和观测截止时间。
- 理想 4096 tick 反馈下 25° 最大横偏 0.476 mm。F2 固定 24.66°、其余轴保留首帧静差并延迟两拍，最大横偏 0.689 mm，绝对高度差最大 1.563 mm。两者均到位。用旧末帧注入 5.055 mm 横偏仍冻结。近区 [221, −40, 62.6] mm、偏航 8° 分别固定 0° / 5°，理想反馈最大横偏 0.381 / 0.400 mm。19:33 远伸姿态仅检查下探与抬升几何时首个可用角为 10°，配置按 0°、5°、10°、15°、25° 依次尝试。单抓还会预筛张爪可见性。联动仍需实测低位遮挡，不能把近区结果外推到远端。

**低位起身**　19:30 `193035-once-9nv1rjy9` 回观察位时，肩轴反向约 0.88°，下方包络从 47.73 降至 37.74 mm。现由 [observation_start.py](../task2_visual_servoing/control/observation_start.py) 在自检前全路径检查包络 >43.6 mm（名义桌高 −2.4、最大上浮 3、块高 40、净空 3 mm）。低于 90 mm 时只续接已通电、位置模式且静稳的空爪目标，首写前拒绝不重写预紧，已尝试写入后出错才刹停冻结。单肩先抬 15°，其余轴包括微调阶段均保持原目标，实测包络 ≥90 mm 才继续。19:30 起姿离线抬升终点 116.86 mm，TCP 水平弧线最大约 6.83 mm。19:32 / 19:41 专门恢复的起姿低于自动启动下限，仍拒绝。

**复现与验收**　2026-12-20 在仓库根目录运行以下离线回归。全量 `unittest` 290/290，轻量 IBVS 4/4、PBVS 9/9、单抓与联动预检均通过。覆盖实际样本的几何复算、合成延迟和卡滞、同帧闭爪前漂移、起身首写失败与静差。完整验收另见[实机手册](Task2实机调试与协作学习手册.md#low-start)与[反馈日志](Task2腕部时序与缓降对照.md#plunge-feedback)。本轮未检验碰撞接触、真实伺服动态或夹持负载。

```bash
.venv-arm/bin/python -B -m unittest \
  task2_visual_servoing.tests.test_m21_plunge_feedback \
  task2_visual_servoing.tests.test_observation_start \
  task2_visual_servoing.tests.test_m22_pbvs.TestM22.test_pick_rechecks_changed_gemini_cache_before_motion_and_first_closure_write
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
.venv-arm/bin/python -B -m unittest discover -s task2_visual_servoing/tests -t .
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.run_task2_pick_stack --dry-run --pick-only
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.run_task2_pick_stack --dry-run
report_dir=$(mktemp -d)
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.test_ibvs_sim_offline --output "$report_dir/ibvs.json"
.venv-arm/bin/python -B -m task2_visual_servoing.scripts.test_task2_pbvs_sim_offline --output "$report_dir/pbvs.json"
```

<a id="pick-rgb"></a>

### 2026-12-20 M2.1 启动测桌高，运动时用双 RGB 与编码器（代码已接入，待实机）

**当前实现**　主入口在 `blue_on_table=true` 时调用 `Gemini305Stream.start(pick_rgb=True)`。保留原同步深度自检，通过后停流，按同设备同分辨率仅启用 MJPG 并预热。运动中只用新鲜彩色帧、腕部观测与编码器。单抓结束关闭流。联动抬起后先退订张爪遮罩，`resume_rgbd(poll)` 清缓存、重建同步流并重新预热，期间检查舵机健康和持物负载。收到新鲜且有效深度 ≥75% 的同步帧才进入 M2.2。切流失败按持物异常处理，保留夹爪目标。独立 `stack` 和 `check` 仍走同步 RGB-D。

**移位与遮挡**　`detect_blue_cube_from_rgb` 用本轮顶面和可见轮廓解 XY 与偏航，拒绝多目标歧义、可见面积不足、轮廓残差过大和 FK 过期。悬停、缓降、写前、末段与闭爪守卫按相对本路锚点的距离加量化余量对照 7.5 mm。腕部补检仍须通过本帧轮廓验证。19:33 原摆位合成 8 mm 漏检由 20/336 降至 0/336。额外三个摆位及 17 次缺测见[回放记录](Task2腕部时序与缓降对照.md#rgb-guard)。已通过 41 项独立离线测试。未接入硬件，不能据此判定真实移块拦截率或切流延迟。

**历史基线与需求（`45d4022`）**

**组长确认的范围**　蓝块直接平放在桌面，抓起前可移动和改变面内朝向，不垫高。每轮空爪先到观察位 1，再用 Gemini 深度窗口做裸桌自检。沿用法向差 ≤1°、高度差绝对值 ≤3 mm、内点比例 ≥40% 的检查。通过后，中心 Z 取本轮桌高加半个边长，顶面取桌高加一个边长。禁止写死 37.6 mm。组长已确认橙框实物高度与 Task 1 的 10 mm 设计值不符，历史粗测值也不作桌高基准。

| 环节 | 已确认的目标 | `45d4022` 的实现和缺口 |
| --- | --- | --- |
| 外置观测 | 启动自检后，M2.1 只用 Gemini 彩色帧。用工作区、颜色、张爪遮罩与 40 mm 立方体可见轮廓估计 XY 和偏航，独立监测移位 | `Gemini305Stream._read_frame` 仍等待同步彩色与深度，`_capture` 使用 RGB-D 检测。需让采集、定位和时效检查都能独立于逐帧深度工作 |
| 腕部追抓 | 保留 YOLO-Seg、HSV 精修、按本轮顶面反投影、测速及 IBVS 跟踪与缓降 | 腕部补检、初始悬停、缓降、写前与闭爪检查仍依赖外置估计。改造时保留新鲜观测、遮挡和移位检查，不能用固定高度伪造有效深度或直接取消外置守卫 |
| 末段下探 | 独立解决肩、肘、腕不同步引起的横偏，保留 5 mm 停止条件 | 当前 `final_grasp_observation_ok` 用编码器正运动学（FK）检查张爪 TCP 至锁定竖直线的水平距离，超限中断。尚未按该偏差实时修正下探轨迹 |
| M2.2 叠放 | 维持现有 RGB-D 流程 | 离桌后平放定高假设失效。持物位姿、人手与深度空洞检查、落稳验收仍用深度。联动时需在进入 M2.2 前验证同步流和观测时效 |

**决策依据**　9 次同机位启动桌高极差 0.411 mm，520 条蓝块逐帧顶高与本轮预期值的绝对偏差最大 5.64 mm。前者反映重复性，尚无独立绝对高度真值。[外置彩色图离线对照](Task2腕部时序与缓降对照.md#pick-rgb-replay)中两轮静止块 XY 抖动 P95 均下降。19:33 的末段停机由 TCP 横偏触发，移除逐帧测深无法消除关节跟随误差。当前操作边界见[实机手册](Task2实机调试与协作学习手册.md#pick-rgb-status)。

**原始排查清单（实现进度见上文，保留当时实录与复现条件）**

1. **移位与遮挡**　保留 7.5 mm 保护。用多朝向、已知位移和遮挡变化复核 8 mm 临界漏检、12 mm 对照、缺帧和过期帧。固定 Z 后不能再靠三维距离判断离桌异常，需明确可见性不足、轮廓不符或观测失效时的停止条件。未验证前保留现行保护。
2. **末段横偏**　`193347-once-yf96zhff` 的 `smooth_start` 记录肩轴命令起点 20.70°、反馈 24.66°。临时 `guards.jsonl` 中肩轴一直为 24.66°，肘、腕俯仰分别变化 +7.03°、−5.19°。末帧相对锁定线的基座 XY 分量为 −4.07、−3.00 mm，合计 5.055 mm，来自 FK 推算。外置蓝块 XY 相对锚点只变了 1.87 mm。候选修复从实测姿态规划，用反馈协调各轴，横偏增大时先减缓或暂停下降，验证限幅修正和超限冻结。未把 FK 当作夹爪的独立视觉真值。
3. **低位启动**　`193035-once-9nv1rjy9` 回观察位时肩轴滞后、夹爪短暂下降，步长与姿态检查拦截。随后 `193229-home-p10k3a6d` 和单抓后 `194125-home-oi9hmr2w` 均为受监护的专门抬升归位。普通低位启动尚需独立验证，不能据此推断自动归位已通过。最后一次实机记录为空爪回观察位 1，本轮只做离线评估与记录。
4. **接入与验收**　上述问题先分别离线回归。再接入 M2.1 彩色采集和定位，核对启动自检失败仍停止、运行时无深度帧也能跟踪、外置彩色帧失效时禁止继续下探或闭爪。分别统计帧龄、决策周期和实际写入间隔，验证单抓与 M2.2 切换。实机测试另行安排。

<a id="pick-table"></a>

### 2026-12-20 按每次启动的裸桌测量锁定本轮中心高度

- **场景与实现**　组长确认蓝块平放，不垫高，可平移并改变朝向。默认 `state_machine.blue_on_table=true`，旧自定义配置缺项或显式关闭时保留原实时测高。只接受本次通过的裸桌自检。封板法向与基座 +Z 一致，平面方程为 `n·p+d=0`，用工作区质心处的 `table_z_mm - offset_error_mm` 求本轮桌面高度，避免直接取相机原点处的截距。中心和顶面分别加配置边长的一半和全长。每次启动重算一次，既不覆盖标定也不逐帧改变控制高度。腕部仍使用本帧朝向。桌面偏高时同步提高本轮物理净空下限，偏低保留原下限。
- **保护**　`_pick_machine(..., table_z_mm=None)` 新增可选本轮桌高（基座系 mm）。未传值的离线调用保留原路径。固定 Z 仍设 `require_external=True`，初始估计缺失时原地等待，禁止盲搜。外置测量独立保留，`blue_height_tol_mm` 默认 6，必须为正且不超过 `push_shift_mm`。超差不授权跟踪、下探或闭爪，原有 7.5 mm 三维移位、5 mm 实际通道、轮廓质量、时效、腕部与速度检查不变。未更改 M2.2 绿块拟合、仿真树或 Task 1。
- **重放**　以下一节 7 份启动窗口及 `193303-KPXV4L`、`193347-once-yf96zhff` 的 `startup_plane.npz` 复算，桌面 −1.294 至 −0.883 mm，中心 18.706 至 19.117 mm，顶面 38.706 至 39.117 mm。19:07:27 法向超限样本仍拒绝。对 19:21 缓降与 19:33 缓降、下探的 217 个原图文件强制固定外置轮廓拟合高度至名义 37.6 mm，漏 10 帧，保留独立测深原路径 217/217。[容差统计与日志字段](Task2腕部时序与缓降对照.md#pick-table)给出复现方法。新配置尚未实机抓取。
- **19:33 受监护单抓**　`193347-once-yf96zhff` 运行 `--pick-only --sync-frames`，另加单次限制和临时末段采样。初始悬停写前两次腕部过期，随后恢复，93 个缓降外置帧均定位，下探选 25°。首末保护读数 TCP 高 62.84 → 44.71 mm，偏移 0.12 → 5.055 mm，超 5 mm 停止。此时外置水平位移约 1.87 mm，置信度 0.773。未闭爪。19:41:25 经组长确认无卡阻，仅抬臂归位，`194125-home-oi9hmr2w` 反馈最大偏差 0.27°，开爪 2146 tick。

<a id="observation-1"></a>

### 2026-12-20 先回第一观察位，再验裸桌

- **决策与入口**　按组长要求固定自检姿态。沿用 Task 1 第一观察位在 Task 2 中已有的 `home_deg`，五轴为 `[-6.50, -53.62, 31.47, 85.84, -90.46]°`。完整流程、`pick` 和 `pick --track-only` 都先准备腕相机和门控、检查舵机反馈与健康，再以空爪在原底座方向抬升并于高位转向。已在位时省去移动。预检及发送时检查限位、工作区与张闭爪及腕相机包络。疑似持物、包络不高于桌面方块、到位或预热后五轴最大误差超过 1.2° 时停止。只在到位后启动 Gemini、预热及采样，失败时冻结，不进入追踪。未改裸桌拟合、标定或门限。只读及持物入口见[手册](Task2实机调试与协作学习手册.md#observation-1)。
- **实机启动**　`191835-view1-s89vscqb` 从远伸悬停经两段到位，提前在采样完成后结束。实测最大角差 0.27°。接着在该姿态跑三次 `scripts/task2-so101-save check --plane-only` 和一次 `check`（19:19:09、14、19、24），再加 19:19:49 和 19:21:13 两次限程单抓启动。用 `replay_bare_table` 重放七份 `startup_plane.npz`，法向差 0.270°–0.567°、高度误差绝对值最大 1.52 mm、内点占比最低 62.1%。仅代表当前双块摆位，未验证水平外参。
- **实机缓降**　`pick --sync-frames` 加临时限程，进入末段下探前退出。`191949-capture-50se6_3s` 有 26 次写前否决和两次低于悬停高度回抬。`192113-capture-kh8080fp` 两次起始悬停取消后恢复，TCP 从 102.24 降至 61.96 mm，规划选 25°，两次腕部速度复核后继续，未因 Gemini 回抬。[同帧重算](Task2腕部时序与缓降对照.md#gemini-pick)旧法 89/96，新法 96/96。
- **离线边界**　全量单测 258/258。仿真树 `4be57a3` 对 `feafd60` 在另一摆位（18:42）的旧路径复核，模拟 −X 移 8 mm 时一次量成 7.482 mm，落在 7.5 mm 窗内。此处实测静止，未做跨摆位移块验收。未修改仿真树。

<a id="m21-wrist-speed"></a>

### 2026-12-20 腕部测速尖峰导致缓降反复中断

**实机记录**　`task2-so101-save pick` 生成 `outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/`。裸桌自检通过。对照 `run.log` 与 `motion.jsonl`，6 次进入缓降，前 5 次均报 `Descent interrupted: wrist speed`，其中 3 次回抬、2 次近悬停保持，第 6 次人工中止。126 条缓降观测均由腕部 YOLO 定位，未触发 Gemini 补检。TCP 与腕部目标的最大 XY 误差为 2.83 mm。Gemini 写前移位 8.02 mm 曾单独触发一次暂停。

**离线复算**　[腕部跟踪器](../task2_visual_servoing/perception/wrist_tracker.py) 用相邻两帧基座系 XY 位移除以帧间隔判断推块，跟踪前馈的滤波不作用于该速度。5 次超限时仅相隔 20.9–32.3 ms，位置变化 0.59–1.19 mm。取 `descent` 记录，按每次缓降分段，遇 `speed_mm_s=null` 从该帧重建历史。用 `wrist_dt_s` 累加时间，对连续三帧的 `wrist_mm` 中 X、Y 分别做最小二乘直线拟合，取两个斜率的向量长度。

| 5 次中断点（按发生顺序） | 第 1 次 | 第 2 次 | 第 3 次 | 第 4 次 | 第 5 次 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 原两帧速度（mm/s） | 27.96 | 28.77 | 26.15 | 45.71 | 28.47 |
| 三帧拟合速度（mm/s） | 2.06 | 2.43 | 2.64 | 2.66 | 11.53 |

110 个三帧窗口最高 21.11 mm/s，均低于 25 mm/s。另在各连续段中，从第 3 帧起选取后续至少有 150 ms 数据的各帧作为起点，沿 ±X、±Y 分别叠加 30 mm/s 匀速位移。340 组中，首次测速超限的中位耗时从约 65 ms 增至 126 ms。这个对照只评估测速，未模拟停臂或回抬。短帧间隔可能放大定位抖动，缺少同步原图和关节采样，尚无法区分轮廓波动、时间错位及真实目标运动。

**已确认的工作与进度**　保留现有 IBVS 控制框架。默认开启三帧拟合与暂停复核，实机效果待验证。

| 优先级 | 工作 | 目标与验收 |
| --- | --- | --- |
| P0 | 腕部相机与编码器时间标定 | **已完成实机 3 轮标定并更新配置（`capture_latency_s: 0.025 → 0.056`）**。工具位于 [wrist_latency.py](../task2_visual_servoing/perception/wrist_latency.py) 与 [calibrate_wrist_latency.py](../task2_visual_servoing/scripts/calibrate_wrist_latency.py)（含 8 项单测 [test_wrist_latency.py](../task2_visual_servoing/tests/test_wrist_latency.py)）。2026-12-20 02:14 受监护实机采集 `outputs/wrist-latency-calib/session-20261220-021457/`（`8×5` 现有棋盘格、`combo` 轨迹中心 `[235, 35, 140] mm` 俯角 `25°`、峰值速度 `18.5 deg/s`、3 轮共 853 帧 100% 检出、棋盘首尾漂移最大 `0.54 mm`，汇总结论 `PASS`）：速度幅值互相关中位 **`57.77 ms`**（`std=1.99 ms`, `r_min=0.936`）、FK 投影 2D 速度互相关中位 **`57.33 ms`**（`std=1.87 ms`, `r_min=0.968`）、重投影最小化中位 **`51.17 ms`**（`std=1.35 ms`, `RMSE=2.00 px`）；分轴 `yaw` (`55.3–60.6 ms`) 与 `pitch_z` (`60.4–70.7 ms`) 一致。45–65 ms 细扫确认 `52–58 ms` 为平坦谷底，选取 **`0.056 s`** 更新至 [task2.json](../task2_visual_servoing/config/task2.json)（`pose_history` `maxlen=14` 在 30 Hz 下覆盖 ~466 ms 充裕）：相比旧 `25 ms`，静止棋盘反投影 `XY_std` 由 `1.214 → 0.659 mm`、`XY_P95` 由 `2.666 → 1.479 mm`、伪速度 P95 由 `28.60 → 21.16 mm/s`、超 `25 mm/s` 伪超速帧数由 `47 → 20`（降 57%）、重投影 RMSE 由 `3.775 → 2.204 px`。同时实测 WSL2 `dshow` 帧间隔中位 `32.6 ms` 但 5% 分位低至 `24.3 ms`（最短 `16.8 ms`），剩余 20 次伪超速中 19 次接收间隔短于 `30 ms`，进一步确认下两项 P0（联合测速与缓降暂停确认）的必要性。无需重标 Gemini 空间外参。 |
| P0 | 瞬时与多帧测速联合判断 | **默认启用，边界修复，实机待复测**。[descent_speed.py](../task2_visual_servoing/control/descent_speed.py) 与 [task2.json](../task2_visual_servoing/config/task2.json) `state_machine.descent_speed_review`（`enabled=true`, 3 帧窗口, 最大跨度 `0.35 s`, 恢复/确认瞬时门限 `10 mm/s`, 超时 `0.25 s`）已接入 [m21_state_machine.py](../task2_visual_servoing/control/m21_state_machine.py) 与 [loader.py](../task2_visual_servoing/config/loader.py) 校验：切入缓降用锚点初始化，仅相邻两步瞬时超速才比较方向。趋势缺失时重置预抓稳定计时，详见[修复记录](Task2腕部时序与缓降对照.md#p0-fixes)。012226 原日志 5 个超速点全进暂停分支；实测间隔 + 模拟计算与写入耗时（`25+8 ms`）下模拟 30 mm/s 慢移，联合方案与纯瞬时同帧停下行（`199.0 ms`）、额外下降同为 `2.059 mm`，11 px 单帧偏移用例恢复缓降。 |
| P0 | 缓降暂停、运动确认与冻结双层防护 | **默认启用，边界修复，实机待复测**。① 仅速度初次超 `25 mm/s` 时立即 `HOLD` 停止下行并保留起始锚点，独立新帧复核回落至 `<= 10 mm/s` 后按实测高度恢复，确认真实运动或超时 `0.25 s` 即中断（`wrist speed confirmed / expired`），`7.5 mm` 推移、`5 mm` 对准、`6°` 偏航、遮挡与时效保护全程优先；② 针对 `restamp` 冻结漏洞补齐双层防护：[wrist_stream.py](../task2_visual_servoing/core/wrist_stream.py) 默认过滤逐像素完全重复帧并记录 `duplicate_frames`（不刷新时间戳），[wrist_tracker.py](../task2_visual_servoing/perception/wrist_tracker.py) 在相机 3D 位移 `>= 1.5 mm` 或旋转 `>= 0.5°` 且全帧 64-bit CRC32 零变化时拦截并锁定 `frozen_frame`（`restamp` 盲写由 6–11 次降至 0–1 次，静态无噪声合成图零误报）；③ `motion.jsonl` 保留换态前的测速判据。原 `452a3df` 离线验收：`226/226` 单测、IBVS 4/4（`push` `67 ms` 回退）、PBVS 全链路与 `--dry-run` 全过。 |
| P0 | 同步诊断记录（只读实采完成，运动待验） | 见[静臂对照](Task2腕部时序与缓降对照.md#pick-recording)。已核对双路存图、关节插值与周期。闭环还需按 `sample_id` 关联决策和流式写入，复核写前帧龄。 |
| P0 | 轻量闭环与时序回放（已实施） | [时序对照入口](../task2_visual_servoing/scripts/compare_ibvs_timing.py) 支持实测间隔和帧龄、独立曝光与补偿、历史插值、断帧与冻结。复现参数及限制见[实验记录](Task2腕部时序与缓降对照.md)。 |
| P1 / P2 | MuJoCo 离线验证（待实施） | 先对齐坐标与相机，复核轨迹、禁止碰撞及遮挡，再辨识舵机和夹爪参数，检查侧推、滑移、触地与撤离后的叠放误差。实机控制不依赖 MuJoCo。 |

**后续验收**　已复算日志并完成静止目标、断帧恢复和推块回退的离线对照。按[实机手册](Task2实机调试与协作学习手册.md)第 2.3 节清场并在监护下依次执行 `check → pick --track-only → pick`。静止蓝块应能稳定对中、进入 `FINAL_GRASP` 并夹起，单次测速尖峰不应造成反复回抬。保留新日志核查暂停原因、恢复高度及保护响应。

### Task 2 感知与伺服实现避坑要点

1. **深度预处理与档位纪律**：所有绝对 3D 反投影必须先按分辨率套用 $z_{\text{true}} = \frac{1}{1/z_{\text{meas}} + c}$，从对应档位的 `disparity_shift_c_inv_mm` 读取 $c$（两档参数不可混用）。当前封板 `1280×800` 的 $c$ 为 `4.893967540972266e-05 mm⁻¹`（等效 `0.549 px`，6 姿 LOOCV **`0.733 mm`**），`848×530` 的 $c$ 为 `5.3088636869254325e-05 mm⁻¹`（等效 `0.394 px`，6 姿 LOOCV **`0.944 mm`**）。统一使用 `Default` 预设 + `SW_TD1` 对齐，禁用 `Close Range Default`；开流后必须丢弃整图有效深度占比 `< 75%` 的起始脏帧；正式取流建议串联 SDK v2 `Threshold` + `Noise Removal` + 轻度 `Spatial` 滤波（动态伺服避免强 `Temporal`，谨慎用 `Hole Filling`）。**深度校正参数 $c$ 仅允许使用高纹理、深度测量正常的刚性参照面（黑白棋盘格内区）拟合，严禁将纯色无纹理物块纳入拟合；蓝块数据仅作独立验收测试。**
2. **抑制纯色无纹理深度塌陷**：`848×530` 下无纹理纯蓝顶面可复现 `-3~-7 mm` 负向塌陷；表面加铅笔涂痕并在正常曝光下已稳定达标（2026-12-11 独立裸桌复测：`1280×800` 测高 `39.97 mm` / 误差 `-0.33 mm` / RGB-D vs 腕部 3D 差 `0.52 mm`，`848×530` 测高 `39.36 mm` / 误差 `-0.94 mm` / `100.0%` 零空洞 / 3D 差 `1.87 mm`）；后续物块均会在表面做铅笔涂痕（若更换新块需同步复核 HSV 阈值、实测边长与深度稳定性），软件测高仍须先向内腐蚀 `2–3 px` 再取中值/高分位数，关键测高可切换/采帧 `1280×800`。
3. **禁止对小块纯深度拟合倾角**：`40×40 mm` 纯色小块用纯深度自由拟合平面会算出 `21°–30°` 假倾角；朝向与姿态估计必须依赖 RGB/腕部相机，深度仅作高度与消歧参考。
4. **规避 45° 斜拍顶面分割偏移**：用亮度/粗高度阈值切顶面取 2D 均值易混入朝向镜头侧（`+X`）立面上棱边，产生 `+2~+4 mm` `+X` 偏移；正式感知应做严谨的 3D 顶面切片或标定 3D 轮廓几何拟合，并借助 M2.1 腕部 IBVS 与 M2.2 Look-at-Both（$\mathbf{p}_{\text{green}} - \mathbf{p}_{\text{blue}}$ 作差）进一步抵消同向残差。
5. **冷光灯色偏、AE/AWB 全程开启（方案 A）与 ROI 裁剪**。冷光灯下黑/深色背景易偏蓝（饱和度可达 `160`），蓝块掩膜需收紧下限（如 `S >= 165`）。2026-12-18 实机确认，Gemini 305 的手动曝光、增益和白平衡寄存器保持上电默认值，帧元数据也未提供自动收敛值。关闭 AE 会立即切回默认手动曝光，亮光下灰度从 `141.5` 降至 `126.9`。采用方案 A，开流前开启 `color_ae`、`depth_ae`、`color_awb`，按 `ae_warmup_s` 预热（默认 `1.5 s`）后取有效帧进行裸桌自检，取流全程保持开启，`close()` 停流前再次启用。2026-12-11 的 `bare_table_blue_exp156` 裸桌自检失败（内点率 `0.187`），`bare_table_blue_ae` 通过（内点率 `0.498`），蓝块两档测高误差分别为 `-0.33 mm`（`1280×800`）和 `-0.94 mm`（`848×530`）。所有目标分割与 M2.2 人手侵入检测必须裁剪在 `workspace_xy_mm` 投影 ROI 内，屏蔽右侧灰色主臂与鼠标手（桌面 4 处草标贴点偏差达 `10–24 mm`，不可作坐标真值）。
6. **开机裸桌机位自检（注意水平滑动盲区）**：程序启动时拟合裸桌平面并与 `bare_table_plane_rgb_cam` 比对，法向偏移 `> 1°` 或高度偏移 `> 3 mm` 即报警提示支架可能碰歪；但裸桌自检无法察觉沿桌面的水平平移或偏航，底座/支架重新紧固后仍须依托桌面定位标记并做棋盘格水平复检。
7. **独立评估口径**：腕部相机 3D 真值验证严禁使用 4 角手点 `IPPE_SQUARE`（内缩 `1–2 px` 会引入 `4–6 mm` Z 偏），应采用已知桌面高度的 3D 轮廓 IoU 拟合。
