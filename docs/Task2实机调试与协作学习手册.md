# SO-ARM101 × Gemini 305 真机调试与人机协作学习手册

> **定位**：面向本项目的 **Task 2（M2.1 动态蓝块 IBVS 追抓 → M2.2 绿块 40×40 四边对齐 PBVS 精准叠放与自动回 Home）** 真机联调实战手册。  
> **编写原则**：与即将开展的真机调试、参数微调、异常排障强相关的内容**结合当前代码逐层讲透**；纯数学推导和外围理论**只讲工程直觉并附优质外部链接**。  
> **适用代码基线**：独立目录 [task2_visual_servoing/](../task2_visual_servoing/)（不改动 Task 1 的 `src/` 与 `config/local.json`）及 2026-12-11 重固机位封板标定 [gemini305_calibration.json](../task2_visual_servoing/config/gemini305_calibration.json)。
>
> **12 月 24 日 [M2.2 腕滚余量复测](#m22-roll-room)**　转运前优先选避开 10° 制动区的 90° 等价方向。若都进入制动区，仍选余量最大的安全路径。留意 `run.log` 的 `min_room` 和触地倾角提醒。待带原帧复测。
>
> **12 月 24 日 [M2.2 偏航与放置法向复测](#m22-placement-tilt)**　偏航门限按悬停、暂停与续降、回抬、放置入口依次为 4.5°、5.5°、7.5°、3.5°。放置法向允许至 18°（含），非柔顺开爪测角已扩大搜索范围，待带原帧复测。
>
> **12 月 24 日 [回抬承重和肩肘停滞复测](#m22-support-stall)**　流式回抬按通道保留可用前馈。暂停双轴触限且无响应时尝试小幅纠偏，持续 1.2 s 则回抬。离线验证，仍需观察带载实际高度。
>
> **12 月 24 日 [缓降暂停与续降](#m22-descent-pause)**　暂停时收回超前参考，连续对中并确认底心停稳后续降。与回抬同步改动一起待受监护复测。
>
> **12 月 24 日 [持物回抬 2 mm 或持续纠偏](#m22-retreat-feedback)**　距轴线 2 mm 内可上抬，超出后只允许向绿块持续纠偏，离轴上限暂取 6 mm。流式与分段均核验两组关节先行。离线已验证，待受监护复测。
>
> **12 月 24 日 [回退 M2.2 悬停后保护增量](#soft-direct-lift)**　悬停后的持物净空采样和柔顺放置守卫恢复 `110c243` 父提交的执行口径。当时保留转运预紧及 12° 放置法向上限，待受监护实机复测。
>
> **12 月 24 日 [M2.2 早期 12° 放置法向对照](Task2视觉伺服与深度感知规划.md#m22-placement-tilt-011030)**　01:10 摆位的三组近似持物姿态均可离线规划，待受监护复测松爪、撤离与落稳。
>
> **12 月 23 日晚 [零 FK 固定指自检、去高斯重标与 M2.2 转运预紧保压](#zero-fk-fixed-jaw-check)**　M2.1 启动及预抓前新增零 FK 固定指像素自检（`≤ 4.0 px`，直接监控腕部相机支架是否松动，与运动学/Gemini 解耦），双视角门限放宽至 `5.0 mm` 粗异常护栏；移除窄 `F5=-80°` 高斯补丁并完成全腕角多源运动学重标（晚间 11 组盲测中位 `1.69 mm` / 最大 `2.82 mm`）；修复 `221348` M2.2 初始 `HOLD` 卸预紧导致的转运起升净空死锁（保预紧 + 冷启动前置向上前馈 + 受硬物理底线约束的向上恢复）。离线 446/446 单测与两轮 Codex QA 闭环全过，待受监护复测。
>
> **12 月 23 日 [M2.1 默认按夹取成功抬升](#m21-assume-grasp)**　闭爪目标发出后驻留并回读，`mode=assumed` 表示按成功继续。现场观察是否抓到，转入 M2.2 仍核验持物。
>
> **12 月 23 日 [转运前静止校准](#m22-fixed-green)**　五轴原位保持，夹爪维持夹持。8 帧窗口内至少 5 帧蓝块拟合一致才转运，10 s 内未通过会报告校准超时。
>
> **12 月 23 日 [柔顺放置后直接抬升](#soft-direct-lift)**　全开后等高让位 4 mm，再上抬 12 mm 回家。全开确认后即停止核验叠块净空。响应模型已回家，待现场验证。
>
> **12 月 23 日 [M2.2 +8 mm 漏斗 PBVS 与两步柔顺 SOFT_PLACE](#m22-pbvs-soft-place)**　绿块 8 帧锁定后彻底写死（后续控制循环不再跑绿块检测），同步 6-DoF 一次校准持物倾角/吃深/偏航；PBVS 终修停稳 `+8 mm` 后执行两步柔顺放置（先降力矩 `95` 卸预紧下探至 `+1.5 mm`，到位增 `+15 tick` 导向驻留 `0.18 s` 再满力矩全开至 `2150`，空爪沿 `+X_tool` 让位 `4 mm` 撤离回 Home）。离线单测、8 组仿真、实录回放与 Codex QA 全过，待受监护实机验证。
>
> **12 月 23 日 [运行日志改存 E 盘](#task2-run-log-path)**　`task2-so101-save` 启动时打印本轮 E 盘路径。历史日志继续按仓库内原路径回放。
>
> **12 月 23 日 [固定绿块](#m22-fixed-green)**　绿块首次融合后保持固定。01:48 的反复重锁已在离线回放消除，实际叠放仍需复测。运行期间禁止移动绿块。
>
> **12 月 23 日 [M2.2 转运复测](#m22-transit-0134)**　01:34 误停已用实录目标离线复测。关注起升、横移两次停稳和后续开爪验收。当前完整流程跳过抬升视觉复核，深度人手守卫关闭，需现场监护。
>
> **12 月 23 日 [裸桌自检](#table-only)**　薄框和方块边缘附近的点已降低精修权重。双块和橙框在场时独立开流 5/5 通过。保留原门限，仍需空桌和换摆位复查。
>
> **12 月 22 日 [抬升后排查](#post-lift-check)**　恢复相机时记录 F6，抬升拟合已更新，保持原限值。历史两次异常原因未定，近中区复测请加 `--save-frames`。
>
> **12 月 22 日 [悬停预对准](#hover-prealign)**　四次锁点通过，默认尝试并行转腕。可用 `--no-hover-prealign` 回原路径。抬升仍需验证。
>

> **12 月 22 日 [闭爪前微调](#plunge-trim)**　精细下探新增冷却后 4 帧整窗停稳，待复测 22:01 的闭爪漂移。21:29 实录触发后持物复核未通过，待同摆位对照。
>
> **12 月 22 日 [蓝块同中心多角度复测](#local-pan-check)**　肩回转局部补偿已配置，5 段双机离线回放均生成计划。尚未实机复测。双机门限仍为 2.5 mm。
>
> **12 月 22 日 [初始悬停等待](#acquire-wait)**　遮挡坐标仅作观察，常规定位连续缺测 7 s 中止，重获清零。19:30 离线回放通过，待受监护复测。
>
> **12 月 22 日晚统一无限制初始化与首抓实测**　新多源外参首抓 `run-20261222-175539-gVWZyi` 一次通过（固定指净空 `6.80/6.22 mm`，F6 停稳 `1816 / load=108`，抬升视觉复核 `3/3` 通过；极端 `F5=-68.5°` 双机差 `2.482 mm`、抬升倾角差 `12.77°` 待多角度复测）。现已在全部 Task 2 真机入口统一落地无限制初始化（见[`#observation-1`](#observation-1)）：非持物流程（`pick`、完整流程、手眼/时延标定）启动时默认先原地平滑张开夹爪至 `open_tick=2150`，再平滑回观察位 1 `home_deg`，不再报 `Observation 1 requires an empty open gripper`，并新增独立命令 `scripts/task2-so101 init` / `scripts/task2-so101-save init`（以及 `--save-frames` 作为 `--sync-frames` 别名）；持物 `stack` 与只读 `check`/`observe` 跳过初始化。
>
> **12 月 22 日多源手眼重标落地（离线全过，待受监护实测）**　已完成[多源联合手眼重标与任务导向验收升级](Task2视觉伺服与深度感知规划.md#handeye-multisource-apply)（`solve-multisource` 融合 16:46 零 FK 双指原始网格 + 高/低位 45 姿棋盘，不强制 PCB X；`verify` 升级为 `task_oriented_v2`，8 组跨 `F5` `74.8°` 蓝块最大中位 `1.99 mm`、最大单帧 `2.13 mm`、固定指法向 `[-1.79, +0.38] mm`，PCB X 与旧凸包照片降为诊断），三门全过并已原子写回 Task 2 `wrist_camera.json`（`t=[-10.530, 70.016, -95.992] mm`，旧配置已备份，Task 1 与 `task2.json` 护栏不变）。离线 378/378 单测、两种 `--dry-run`、IBVS `4/4`、P2 近中区 `48/48` 及 6 组实录对抗回放 `6/6` 零碰块全通，并经 1 轮 Codex（`gpt-6.3-astra high`）独立审查修复边界漏洞。保持 `pre_tilt_wrist_recheck=false` 与 `2.5 mm` 双机门卫，可按 `check → pick --track-only → pick --pick-only` 顺序进入受监护实测。
>
> **12 月 22 日新合入（仅离线通过）**　已合入[两段式高空预调角直插（变体 2）、F6 速度停稳防空抓与抬升后视觉复核](#pre-tilt-plunge-v2)：默认 `plunge_mode="pre_tilt_guarded"`（高空 `z_top+25 mm` 预调至最小可行俯角、`preferred_fixed_gap_mm=5.5 mm`，保留 `_PlungeFeedback` 轻守卫，`pre_tilt_wrist_recheck=false`）；闭爪 `close_gripper_and_verify` 要求抵达 `goal_tick` 且指爪速度停稳（`|Δtick| ≤ 1`）后连续确认并驻留 `0.15 s`，消除空抓 PWM 假阳性；抬升后（含 `--pick-only`）自动切回 Gemini 同步 RGB-D 做 3 帧离桌与姿态复核（约增 `1.8–2 s`），未通过则保力矩冻结原地中止。
>
> **12 月 22 日 [组长决策 · 手眼验收](Task2视觉伺服与深度感知规划.md#handeye-task-criteria)**　PCB 中心 X 和固定指投影吻合率只作辅助诊断。程序仍执行原三门，暂停写回及实抓，实际夹指余量与双机保护不变。
>
> **12 月 22 日 [空爪分档复核](Task2视觉伺服与深度感知规划.md#jaw-opening)**　仅 F6 受监护往返，已回全开。网格双指解未通过跨腕角检验，保留现配置。
>
> **12 月 22 日更新**　腕部手眼专项已补齐 15 姿。分组留一 RMSE 2.764 px，三门均拒绝。机械臂已回第一观察位，默认净空门限 43.6 mm 已复核。保留外参与 2.5 mm 双机门卫，暂停实抓。[低位复核](Task2视觉伺服与深度感知规划.md#low338-review)显示删除第 13 姿仍拒绝，暂不重复原路线。
>
> **12 月 21 日现场已停机**　[固定指碰块](#field-1221)，本次未闭爪。[静止入爪与离桌跟随](#static-entry)已离线复核，含 18° 预抓下限与越界终止。两机位置差待高位核对，未实机验收。
>
> **当前入口**　空爪先到[观察位 1](#observation-1)，每轮[实测桌面](#pick-table)。[低位单肩起身](#low-start)已在 19:01 单次通过。[末段反馈](#plunge-feedback)已分方向限制肩轴下压，待受监护验收。
>
> **静止蓝块（12 月 21 日）**　[夹指遮角定位](#pick-view)、[末段采集时效与单抓选角](#plunge-feedback)、[闭爪后读位、分轴预紧与远伸抬升](#static-lift)仅离线验证，待受监护复测。默认从[悬停通过后](#static-descent)要求蓝块保持静止，预抓可从顶面上方 24.2–27.0 mm 接入，缓降不做推块测速复核。物块可能移动时设置 `check_plunge_shift=true`。
>
> **单次对照**　[单抓悬停对中 2.5 mm](#hover-xy-trial)须显式指定，预抓仍为 2 mm。22:42 实机已通过预抓，[肩肘反向下探](#plunge-feedback)第 12 步偏高冻结。途中高度暂停线改为 3.5 mm，自遮挡上限改为 4.0 s，仅离线通过。
>
> **22:22–22:23 更新**　[远伸悬停排查](#hover-pitch-limit)已完成离线对照，后续[低位启动](#low-start)因关节差超限拒绝。现场先核对空爪起姿与净空。
>
> **2026-12-20 交接**　[启动测深、运动双 RGB](#pick-rgb-status)及 `20:55` FIFO 排空与下探守卫已在 `213912` 实机验证通过（`pick_plunge_guard 94/94 ok=True`）；`21:39` 第 43 步远伸肩轴预紧余量不足与饱和代偿死锁已离线修复并加固分方向原始 tick 包络，待受监护复测单抓闭爪、已知位移拦截与持物切回同步 RGB-D。
>
> **串口**　[从臂启动恢复](#wsl-serial)涵盖 Windows 显示已挂载但 WSL 无 USB 总线的情况。12 月 22 日恢复后实机只读采样通过。
>
> **窗口自检**　[WSLg 预览](#wslg-show)已通过。可用 `scripts/task2-so101 dry-run --show` 单独验证，不连接设备。
>
> **阅读方式**：本文为 79 KB 完整实机手册。新会话或排障时仅先读下方目录，按章或锚点（如独立裸桌复核 [`#table-only`](#table-only)）局部查阅，勿整文件通读。

---

## 目录

- [第 0 章：全局地图与四步渐进式真机开跑](#第-0-章全局地图与四步渐进式真机开跑)
  - [M2.2 腕滚余量复测](#m22-roll-room)
  - [M2.2 回抬承重和肩肘停滞复测](#m22-support-stall)
  - [M2.2 缓降暂停与续降](#m22-descent-pause)
  - [M2.2 持物回抬通道、纠偏与反馈同步](#m22-retreat-feedback)
  - [M2.2 偏航与放置法向 18° 边界复测](#m22-placement-tilt)
  - [零 FK 固定指自检、5 mm 粗异常门卫与 M2.2 转运预紧复测](#zero-fk-fixed-jaw-check)
  - [悬停后保护回退、全开确认与直接抬升](#soft-direct-lift)
  - [M2.2 +8 mm 漏斗 PBVS 与两步柔顺 SOFT_PLACE 复测](#m22-pbvs-soft-place)
  - [M2.2 静止校准、固定绿块与等待原因](#m22-fixed-green)
  - [M2.2 转运停稳与全流程复测](#m22-transit-0134)
  - [持物保护与抬升视觉复核排查](#post-lift-check)
  - [初始悬停默认预对准与回退](#hover-prealign)
  - [闭爪前微调与停稳复测](#plunge-trim)
  - [M2.1 默认按夹取成功抬升](#m21-assume-grasp)
  - [斜放蓝块与同中心复测](#local-pan-check)
  - [初始悬停、遮挡定位与连续缺测复测](#acquire-wait)
  - [两段式预调角直插（变体 2）、F6 停稳防空抓与抬升视觉复核](#pre-tilt-plunge-v2)
  - [多源手眼重标落地与任务导向验收](Task2视觉伺服与深度感知规划.md#handeye-multisource-apply) · [手眼验收决策与四组对照](Task2视觉伺服与深度感知规划.md#handeye-task-criteria)
  - [低位 338 交接](Task2低位手眼补采交接.md) · [小棋盘](low338-10mm-A4.pdf) · [补采结果](Task2视觉伺服与深度感知规划.md#low338-combined) · [独立复核](Task2视觉伺服与深度感知规划.md#low338-review) · [双指实测](Task2视觉伺服与深度感知规划.md#jaw-opening)
  - [多姿态腕部手眼重标、固定指实拍验收与双机 2.5 mm 门卫](#wrist-calib-3dfit)
  - [12 月 21 日现场停机、肩轴下压限幅、越界终止与复测边界](#field-1221) · [静止入爪与离桌核对](#static-entry)
  - [空爪启动与第一观察位](#observation-1) · [低位条件](#low-start) · [每轮桌高与容差](#pick-table)
  - [首拍超时、回抬与远伸悬停](#hover-pitch-limit) · [临时放宽对中](#hover-xy-trial)
  - [双 RGB 取流、移位与联动切换验收](#pick-rgb-status) · [WSLg 窗口自检](#wslg-show) · [从臂串口与 WSL 枚举](#wsl-serial)
- [第 1 章（详讲）：M2.1 腕部 IBVS 闭环伺服与调参实战](#第-1-章详讲m21-腕部-ibvs-闭环伺服与调参实战)
- [第 2 章（详讲）：状态机门限、遮挡判定与盲区下探抓取](#第-2-章详讲状态机门限遮挡判定与盲区下探抓取)
  - [悬停后静止、预抓高度与动态模式](#static-descent) · [闭爪后读位、分轴预紧和回收核对](#static-lift) · [静止块缺测、夹指遮角与下探视野](#pick-view) · [采集时效、单抓选角、肩肘反向、移位开关与闭爪门限](#plunge-feedback)
- [第 3 章（详讲）：Gemini 305 被动双目与腕部 RGB 实机避坑](#第-3-章详讲gemini-305-被动双目与腕部-rgb-实机避坑)（含独立裸桌自检与启动窗口重放 [`#table-only`](#table-only)）
  - [薄框附近的法向偏差与同窗对照](Task2视觉伺服与深度感知规划.md#table-edges)
- [第 4 章（详讲）：SO-ARM101 机械特性、舵机总线与 6 道安全护栏](#第-4-章详讲so-arm101-机械特性舵机总线与-6-道安全护栏)
- [第 5 章（详讲）：M2.2 绿块 40×40 四边对齐叠放（PBVS）与全流程联调](#第-5-章详讲m22-绿块-4040-四边对齐叠放pbvs与全流程联调)
  - [新日志写入与旧日志回放](#task2-run-log-path)
- [第 6 章（工具箱）：真机排障速查表与高效反馈模板](#第-6-章工具箱真机排障速查表与高效反馈模板)
- [第 7 章（略写）：底层延伸理论与精选外部学习资料](#第-7-章略写底层延伸理论与精选外部学习资料)

---

## 第 0 章：全局地图与四步渐进式真机开跑

<a id="m22-roll-room"></a>

### M2.2 腕滚余量复测

受监护执行 `scripts/task2-so101-save full --save-frames`。在持物校准后查看 `run.log` 的 `M2.2 腕滚规划`。其中 `cube_yaw` 是选定的蓝块目标偏航，与绿块可相差 90° 的整数倍。F5 电机实测角见 `motion.jsonl` 的 `stack_sample.joint_deg[4]`。

- `min_room` 是从起升目标到触地的规划节点距 F5 两侧有效限位的最小角差。达到 `brake`（默认 10°）时，名义路径避开制动区。小于该值时，程序沿通过硬保护且余量最大的候选继续运行。若初始手臂位置或实际跟随偏差使 F5 更靠近限位，实测余量仍可能小于规划值。
- 对照 [21:32 实录与新规划](Task2视觉伺服与深度感知规划.md#m22-roll-room)，关注缓降时 F5 余量、肩肘反馈及实际下降进度。若五轴长时间不动或存在碰撞风险，立即急停并保留原帧。更换对称方向会改变持物法向和遮挡，出现 5° 提醒时重点核对首次接触、绿块移位和最终落稳验收。18° 上限仍生效。

<a id="m22-support-stall"></a>

### M2.2 回抬承重和肩肘停滞复测

沿用[清场与带原帧流程](#m22-retreat-feedback)。保持绿块固定，在正常叠放过程中观察，勿人为阻挡关节。对照 `motion.jsonl` 的 `stack_sample` 和紧随的 `stream`，用 F2/F3 的 `actual`、`target`、`sent` 区分反馈、规划和下发。

- 暂停出现 `shoulder/elbow stall correction` 表示开始尝试配对纠偏。检查肩肘是否有反馈、横偏是否缩小，恢复时应重新满足 3 mm / 5.5° 和连续停稳要求。连续双轴停滞满 1.2 s 转回抬，状态切换原因含 `Shoulder/elbow stalled`。有响应后会重新计时，1.2 s 不限制整段暂停总时长。
- 回抬时核对肩肘下发角是否保留承重余量，结合反馈复算最低底角净空。仅在当拍有新回抬命令时，可用 `32 - dz_mm` 估算净空（mm）。验收看实际上升并回到悬停复核。通道仍可能限制补偿，本次未新增累计下沉保护。若持续下沉或接近碰撞，立即急停，保留日志及同步原帧。详见[离线对照](Task2视觉伺服与深度感知规划.md#m22-support-stall)。

<a id="m22-descent-pause"></a>

### M2.2 缓降暂停与续降

按下节清场和带原帧流程复测，固定绿块，保持人员远离运动区域。检查 `motion.jsonl` 的 `stack_sample.reason`。出现 `Descent paused for alignment and settling` 时仍会发送保持和对准指令。此时 `dz_mm` 表示向上恢复量，应 ≥0。结合 `stream.actual/target/sent` 核对关节参考收回，按固定持物偏移复算底心高度，确认实际未持续下降。回到 3 mm / 5.5° 内还需连续稳定才能恢复，超过 6 mm 或 7.5° 仍进入回抬。若继续下沉或接近碰撞，立即急停并保留原帧与日志。[门限与离线对照](Task2视觉伺服与深度感知规划.md#m22-descent-pause)。

<a id="m22-retreat-feedback"></a>

### M2.2 持物回抬通道、纠偏与反馈同步

清场、急停就绪、空爪且绿块固定，受监护运行 `scripts/task2-so101-save full --save-frames`。若自然触发回抬，核对首条成功 `stream` 后至少 0.5 s 无足够上升进展才切分段。出现 `Waiting for stable feedback` 表示等候五轴和底心停稳。分段起步前漂移仍会冻结复核。

横向检查有两种通过方式。蓝块底心距回抬轴线 ≤2 mm 时可直接上抬。超过 2 mm 时，必须比定轴时更靠近锁定绿块，沿途持续靠近或保持已取得的对中位置，距轴线最多 6 mm。`stack_sample.dxy_mm` 表示控制器对绿块的偏差，回抬等待期间可能沿用上拍值，不能直接当作离轴距离。排查时对照 `stream` 和 `smooth_moving` 的实测与下发角，检查 F1–3 或 F4–5 提前到位是否引起反向横移。

若报 `outside vertical channel` 并停机，先确认持物状态并按现场规程处置，勿直接重启空爪初始化。验收要求实际回抬满足上述横向判据和底角净空，返回悬停复核，无错误松爪。详见[离线对照](Task2视觉伺服与深度感知规划.md#m22-retreat-alignment)。

<a id="m22-placement-tilt"></a>

### M2.2 偏航与放置法向 18° 边界复测

放置法向允许至 18°（含），5° 仅作提醒。非柔顺模式下，开爪复核允许拟合器从先验向两轴各搜索至 25°，以识别超过 18° 的姿态。默认柔顺模式仍使用规划值。实际运行关注测角低估、遮挡、图像帧龄和接触后移位。[离线边界与合成回归](Task2视觉伺服与深度感知规划.md#m22-normal-regression)

悬停偏航 ≤4.5° 才可缓降，进入柔顺放置需 ≤3.5°，落稳验收需 ≤2°。[门限与实录](Task2视觉伺服与深度感知规划.md#m22-alignment-212251)

`Reachable placement exceeds 18° cube normal tilt` 表示已有触地 IK 解，但蓝块的预测触地法向都超过上限。默认柔顺放置沿用规划法向。受监护复测用 `scripts/task2-so101-save full --save-frames` 保存原图和运动日志，观察蓝块首次接触、松爪时绿块是否被带动、撤离后两块是否落稳，并核对 `Stack verification`。[01:10 实录和离线对照](Task2视觉伺服与深度感知规划.md#m22-placement-tilt-011030)

<a id="zero-fk-fixed-jaw-check"></a>

### 零 FK 固定指自检、5 mm 粗异常门卫与 M2.2 转运预紧复测

- **改了什么**（完整根因与标定对比见[规划文档](Task2视觉伺服与深度感知规划.md#dual-cam-zero-fk-221348)）：
  1. **零 FK 固定指像素自检（`≤ 4.0 px`）**：M2.1 启动与进入 `FINAL_GRASP` 下探前，直接在腕部原图测量固定指顶边与左缘像素位移（不依赖编码器 FK 或外置相机），真正捕捉腕部相机支架松动；双相机 XY 门卫同步放宽至 `5.0 mm` 粗异常护栏（仅拦截严重误分割或外置大移位），不再因 `F5≈-120°` 跨姿残差频繁误停。
  2. **去局部高斯补丁 + 全腕角重标运动学**：移除 `F5=-80°` 窄高斯 `local_pan_correction` 并联合 25 组蓝块/棋盘/P1-1 重标（`p1=6.5, cube=24.0`），晚间 11 组全盲实录双机差中位 `1.69 mm`（最大 `2.82 mm`）。
  3. **M2.2 转运起升保预紧与防死锁**：`M2.1 lift → M2.2 LOCK_GREEN_TARGET` 初始 `HOLD` 先校验 5 轴 `Torque_Enable==1`，通过后原样保留抗重力预紧目标而不覆写下垂位；`M2.2 Carried cube transit` 首段起升平滑续接预紧并在冷启动时快速线性建立向上前馈，微压软底线时允许严格高于硬物理底线的单调向上恢复。
- **受监护复测步骤与判读**：
  1. 清场、确认急停就绪，先执行 `scripts/task2-so101-save check` 确认裸桌自检与双块识别正常；
  2. 跑 `scripts/task2-so101-save pick --save-frames`（特别在蓝块 `0°/90°` 即 `F5≈-120°` 摆位复测）：
     - 启动期应打印 `M2.1 零 FK 固定指自检通过 (shift=x.xx px <= 4 px)`（若报 `shift_exceeded`，优先手检腕部相机支架螺丝，而非调运动学参数）；
     - 预抓 `Z+25 mm` 处若蓝块与固定指外沿紧贴，允许沿用本轮已通过的启动/悬停自检（日志 `deferred_to_verified_startup=true`），但出现真实 `shift_exceeded / jaw_not_found / stale_frame` 仍会硬中止；
  3. 跑 `scripts/task2-so101-save full --save-frames`：检查 `motion.jsonl` 中 `stack_initial_hold.preload_preserved=true`，确认 `LOCK_GREEN_TARGET` 不再因初始卸预紧下垂触发 `Arm moved across the initial calibration window`，且 `M2.2 Carried cube transit` 起升顺畅无净空死锁。注意当前正式配置默认关闭 M2.2 深度人手守卫，现场操作员须全程清场监护并在保力矩中止时先托住机械臂/物块再断电。

<a id="soft-direct-lift"></a>

### 柔顺放置后直接抬升

12 月 24 日恢复 `110c243` 父提交的悬停后净空采样、柔顺下探手部判定及夹爪力矩恢复流程。开爪前写回标准 `Torque_Limit`，沿用父提交的退出处理。受监护复测时关注缓降、回抬和松爪日志。[回退范围与验证记录](Task2视觉伺服与深度感知规划.md#m22-post-hover-rollback)

检查运动日志顺序为 `M2.2 open_gripper` → `M2.2 jaw_offset` → `M2.2 lift_12mm` → `M2.2 return_home`。全开反馈应在 2150 ±15 tick 内。让位沿固定指侧水平移动，目标高度不变。开爪期间仍检查叠块包络。确认全开后，水平让位、上抬及回家均不再检查叠块包络。桌面和关节限位保护仍生效。受监护复测需侧拍确认让位无拉挂、抬起及回家未扫碰双块，结合 10 帧验收核对偏心和偏航。当前仅有[离线对照](Task2视觉伺服与深度感知规划.md#soft-direct-lift)。

<a id="m22-pbvs-soft-place"></a>

### M2.2 +8 mm 漏斗 PBVS 与两步柔顺 SOFT_PLACE 复测

- **适用前提**：橙框内绿块全程静止不动；蓝块由 M2.1 浅抓（`grasp_depth_mm=8.0`）稳固夹起后进入 M2.2。
- **现场监护命令**：
  - 已持物单测 M2.2：`scripts/task2-so101-save stack --show --save-frames`
  - 完整 M2.1→M2.2 联动：`scripts/task2-so101-save full --save-frames`
- **关键观测点（对照 `motion.jsonl` 与终端输出）**：
  1. `LOCK_GREEN_TARGET` 通过同帧静止校准后打印 `M2.2 持物 6-DoF 校准 / Held 6-DoF cal`。查 `n`、`spread` 和估计吃深、倾角、偏航，此后的控制循环不再拟合绿块。
  2. 开环转运直达 `+32 mm` 悬停入口进入 `TRACK_HOVER` → `GUARDED_DESCENT` 漏斗精修至 `+8 mm`（`≤12 mm` 自动锁偏航抑制 F5 振荡）。
  3. 进入 `RELEASE_AND_RETREAT` 后依次记录 `stack_soft_place_unload`（`torque_limit=95`、`goal_tick=present-8`）、`M2.2 soft_plunge`（垂直柔顺下探至 `+1.5 mm`）、`stack_soft_place_guide`（`+15 tick` 导向窄槽驻留 `0.18 s`），随后恢复 `close_torque_limit=220` 全开至 `2150`，空爪沿 `+X_tool` 水平让位 `4 mm`，停稳后竖直抬高 `12 mm` 并回 `home_deg` 执行 10 帧叠放验收。
  4. 若柔顺下探途中因流断开/急停中断，程序会原地冻结中止并自动恢复夹爪力矩至 `220`，不带松弛夹持上抬；现场先用手托住蓝块再处理。

<a id="m22-fixed-green"></a>

### M2.2 静止校准、固定绿块与等待原因

先放好绿块并全程保持静止。初次进入 `LOCK_GREEN_TARGET` 时机械臂保持五轴当前位置，夹爪维持原夹持目标。看到 `Collecting initial green and blue observations` 时正在收集默认 8 帧。蓝块必须与绿块来自同一张同步 RGB-D，至少 5 帧 6-DoF 拟合一致才能开始转运。锁定后即使保护回抬重新进入 `LOCK_GREEN_TARGET`，也继续使用原目标和持物校准。若绿块被碰动，立即停止，重新摆放并核对持物状态。

若仍等待，查看 `stack_sample.reason`。关节移动会清空窗口，蓝块缺测或拟合差异过大时会在原位补采，满 10 s 会报告校准超时。优先核对高位是否停稳、夹持是否滑移、蓝块是否遮挡或缺深度，再查日志中的双块置信度和帧时间。成功时 `stack_blue_calibration` 记录入选帧数、窗口帧数和拟合离散程度。只用 `STREAM_JOINTS` 周期的 `dxy_mm`、`dyaw_deg`、`dz_mm` 判断闭环收敛。参见[校准判据与实录对照](Task2视觉伺服与深度感知规划.md#stack-static-calibration)。

<a id="m22-transit-0134"></a>

### M2.2 转运停稳与全流程复测

- 01:34 末段停在带载搬运。若仍持物，先确认负载并处理悬空物块。空爪完整入口会原地开爪，禁止持物直接重跑。当前配置关闭深度人手守卫并跳过抬升视觉复核，运行时工作区清场，现场监护并备好急停。
- 复测准备好空爪、静止双块和原机位后，用 `scripts/task2-so101-save full --save-frames`。以 `motion.jsonl` 中的 `stack_start` 核对交接，在没有回抬且横移净空不变时，`M2.2 Carried cube transit` 应有两对 `smooth_start` 和 `smooth_done`。起升的 `transit_waypoints` 为 1，横移为路点总数，01:34 摆位对应 7。观察横移途中有无停车拉扯，记录 `tick_ms`、`trim_steps` 和末四帧五轴角。日志保留两位小数，临界值以控制器原始反馈为准。
- 仍中止时先查 `freeze.reason` 和前一条 `smooth_start.label`，分清写入前取消、净空拒绝、反馈漂移和停稳超时。出现 `TRACK_HOVER` 才说明搬运已交接。继续核对受保护下降、触地开爪、撤离回家以及 `report.json` 最终验收（中心 ≤3 mm、偏航 ≤2° 和高度等检查）。[实录与离线对照](Task2视觉伺服与深度感知规划.md#m22-transit-0134)另列量化仿真中偏航 0.5° 的严格要求。

### 0.1 M2.1 单帧 30 Hz 闭环到底是怎么跑起来的？

M2.1 和 M2.2 的标称控制频率均为 30 Hz，目标周期约 33.3 ms。取流、推理和串口读写会影响实际周期。实机直接连接相机和从臂，无需启动 MuJoCo。开发时如何复现时序、比较控制器和复核碰撞，见[离线仿真方案与验证记录](Task2离线仿真方案与验证记录.md)。

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 260, "nodeSpacing": 26, "rankSpacing": 32, "padding": 10}, "themeVariables": {"lineColor": "#8295aa"}}}%%
flowchart TD
    W["腕部 USB 相机<br/>BGR 帧 + 时间戳"] --> S["回溯关节角<br/>对齐到曝光时刻"]
    R["SO101ServoBus<br/>读取关节角 q"] --> S
    S -->|camera_q| T["WristBlueTracker<br/>分割、投影、扣除自运动"]
    T -->|WristObservation| M["M21StateMachine<br/>判断门限，选择动作"]
    G["Gemini 305<br/>D2C 对齐与视差校正"] -->|顶面高度与中心| M
    M -->|跟踪或缓降| I["StackedIBVSController<br/>5 任务雅可比、DLS 与制动"]
    M -->|初始悬停、恢复或抓取| J["平滑运动与抓取<br/>轨迹插值、闭爪负载核验"]
    I -->|q_next_deg| B["SO101ServoBus<br/>安全检查、量化、同步写入"]
    J --> B

    classDef focus fill:#193e58,stroke:#66bff2,color:#f5faff
    class M focus
    linkStyle default stroke:#8295aa,stroke-width:2px
```

| 对照代码 | 数据从哪里来、用到哪里 |
| :--- | :--- |
| 估计曝光时刻的关节角 | 腕部相机用 `dshow` 读取 `1280×720` 图像。实机 `_run_pick()` 从软件接收时间减去 `capture_latency_s`，用 `_sample_q()` 在前五轴反馈历史中插值取得 `q_image`。日志 `wrist_dt_s` 是相邻观测的接收时间戳之差，不能用来直接测传输延迟。 |
| 两路观测 | `WristObservation` 给出蓝块中心、偏航、遮挡和速度。Gemini 305 后台线程处理 `848×530` 图像，提供顶面高度 `top_z_base_mm` 和三维中心 `center_xyz_base_mm`。 |
| 下一帧指令 | 跟踪和缓降时，IBVS 控制器计算目标关节角 `q_next_deg`。初始悬停、恢复和抓取使用平滑轨迹（Minimum-Jerk）。两条路径都经过安全检查和步长量化，再由 `sync_write` 同步写入。 |

> Gemini 305 提供外置引导、测高、丢失后重定位和盲区移位监控。腕部相机负责近景精对准。排查更新过慢时要分开统计新帧到达、控制决策和写入间隔。

### 0.2 四步渐进式真机开跑（强烈建议按顺序过关）

先验证桌面蓝块单抓，再联动叠放。**所有实机联调统一使用已加固的主入口 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py)**（内含启动模式校验门控、写前观测时效保护、目标驱动平滑轨迹断流取消与量化限速）；原独立脚本 [run_m21_ibvs_pick.py](../task2_visual_servoing/scripts/run_m21_ibvs_pick.py) 冻结保留作历史 M2.1 归档基线，不再用于实机联调（其 `--no-gemini --fixed-top-z-mm` 仅作离线/归档对照）。

<a id="post-lift-check"></a>

### 12 月 22 日持物保护与抬升视觉复核排查

本轮只在近中区、机位与标定不变、空爪起步且受监护的条件下复测。先完成自检与跟踪，再用 `scripts/task2-so101-save pick --save-frames` 留下复核原图。保持同一摆位，分别测试默认和附加 `--no-hover-prealign`，核对日志是否实际采用预对准。操作员不要在动作或复核期间伸手。异常中止先确认现场和持物状态，避免直接重跑空爪初始化。

1. `Lost grasp while restoring Gemini RGB-D` 先查 [holding_sample](Task2腕部时序与缓降对照.md#post-lift-check) 的位置和负载。F6 须在 1804–1830 tick 且负载幅值 ≥35，单次不合格仍中止。22:06 旧日志缺该读数，无法唯一归因。
2. `post-lift visual verification failed` 查 `pick_post_lift_verify` 和对应三帧。保持至少 2 帧有效、桌面无蓝块、离桌 ≥20 mm、偏移 ≤15 mm、相对倾角与偏航差均 ≤15°。记录肉眼斜夹、滑动、遮挡和复核时长，若再现 22:08 的倾角超限，保留整目录核对真实姿态和估计，勿放宽阈值。详见[离线对照](Task2视觉伺服与深度感知规划.md#post-lift-check)。

<a id="hover-prealign"></a>

### 12 月 22 日初始悬停预对准对照

单抓和联动默认开启，旧参数 `--hover-prealign` 仍可用。先确认本轮标定和裸桌自检，在空爪、周围无人伸手、现场可立即中止的条件下使用 `scripts/task2-so101-save pick --track-only`，再同摆位加 `--no-hover-prealign` 回原路径。两次均会执行初始化。本轮只测近中区，保持蓝块不动，覆盖小角度、明显偏航和接近换边的角度。用[日志](Task2腕部时序与缓降对照.md#hover-prealign)确认实际启用或回退，检查外置是否失锁、腕部能否接管及稳定后的 XY、偏航。仅跟踪不会切入缓降。

跟踪稳定后，受监护用相同两组参数去掉 `--track-only`，每个摆位交替重复。保持悬停 2 mm / 3° 和双机 2.5 mm 原门限。对比从初始决策到缓降和下探停稳的总耗时、闭爪前相对计划点的水平和高度误差、两指净空、持物及抬升视觉复核。出现新增失锁、拦截、碰块或持物失败先停止该组并查日志。若无法同时维持净空、误差与成功率，用 `--no-hover-prealign` 回退并保留日志。见[离线结果](Task2视觉伺服与深度感知规划.md#hover-prealign)。

<a id="plunge-trim"></a>

### 12 月 22 日闭爪前微调复测

22:01 末四帧肘轴仍移动约 4 格。复测检查末次微调后已过 100 ms，末 4 帧每轴极差不超过 1 格（日志角度四舍五入约 0.09°）。保持闭爪前后距计划高度绝对误差 <3 mm。若仍出现 `pose drift after closure`，保留 `pick_grip` 的前后角和 `smooth_settling`，停止本轮，禁止带物重试。

沿用下方受监护的单抓步骤。对同一机位、标定、蓝块中心和朝向，比较基线和新版本的[微调次数与停稳耗时](Task2腕部时序与缓降对照.md#plunge-trim)。优先复核 21:29 的近中区摆位，核对指尖是否提前接触、闭爪前 XY/Z 残差和夹后是否推块。记录 `pick_grip.holding` 与 `pick_post_lift_verify.passed`，两项都通过才计成功。比较配对耗时及成功数，若出现新碰块、滑移或持物失败，保留该轮日志和原图，先排查再继续。见[微调条件与离线对照](Task2视觉伺服与深度感知规划.md#plunge-trim)。

<a id="local-pan-check"></a>

### 12 月 22 日斜放蓝块的同中心复测

[21 时实录与补偿范围](Task2视觉伺服与深度感知规划.md#local-pan)。先确认空爪、底座和相机固定、桌面无物，运动范围清空，全程现场监护。按下列顺序记录。每次换位前停止运行，人员离开运动范围后再开跑。

1. `scripts/task2-so101-save check` 验裸桌。通过后先用 `scripts/task2-so101-save pick --track-only` 做悬停对照。每次按提示摆块，平放不垫高。建议在 (254,147) 和 (254,79) mm 附近分别保持中心，标记一条边，依次试相对桌边 0°、30°、45°、90°。正方形角度按 90° 取模，记录实物标记能区分换面。按相同朝向反向复测一次，区分靠近方向的影响。
2. 对照同一位置停稳时的 `q_image_deg`、`gemini_yaw_deg`、`wrist_yaw_deg` 和相同 `sample_id` 的 `pick_decision.dual_camera_delta_xy_mm`、`dual_camera_xy_diff_mm`。悬停目标 <2 mm。若偏差持续接近或超过 2.5 mm，先停下查机位与[配对回放](Task2腕部时序与缓降对照.md#dual-replay)，保留门限。
3. 跟踪稳定且确认净空后再受监护 `scripts/task2-so101-save pick`。跟踪模式不会验证下探。逐组核对锁点 ≤2.5 mm、预调角与直插无提前碰块、闭爪持物、抬升视觉复核通过。21:00 远伸 IK 和 21:03 抬升倾角异常分开记录，不能只看锁点误差判定单抓通过。

<a id="acquire-wait"></a>

### 12 月 22 日初始悬停连续缺测

正常抓取的 `ACQUIRE_HOVER` 只累计连续缺少有效 Gemini 定位的时间。短缺测先 HOLD，恢复后重新规划，达到 7 s 中止。运动时长仍计入 75 s 整轮限时。单帧最长 250 ms。受监护复测须清空机械臂运动范围，人员远离夹爪，用远端遮片短时遮挡外置视野。确认缺测停住、恢复后重规划，另测持续遮挡 7 s 中止。详见[实录与离线对照](Task2视觉伺服与深度感知规划.md#hover-hand-193056)。

画面出现 `Gemini partial XY` 时仅表示根据剩余可见边估出了位置。[遮挡定位](Task2腕部时序与缓降对照.md#partial-edges)不会重置初始悬停等待。先在只读 `observe` 用遮片核对局部缺口、撤走遮片后的常规定位及全遮挡无定位。凹口检测不能用作人手保护，尤其静止缓降和下探允许外置只检查取流。不得用手在运动路径中测试。

<a id="m21-assume-grasp"></a>

**M2.1 默认按夹取成功抬升（2026-12-23）**　当前 `pick` 和 `full` 在闭爪目标发出后等待 0.40 s 并确认目标寄存器，再进入抬升。闭爪和抬升不再用 F6 负载与持物窗口判定成功。看到 `mode=assumed` 时，请直接观察蓝块是否离桌。完整流程若报 `Lost grasp while restoring Gemini RGB-D`，查交接阶段的 `holding_sample`。

在 `task2_visual_servoing/config/task2.json` 将 `gripper_ticks.verify_m21_holding` 设为 `true` 可恢复下文的停稳和持物判据。单抓抬升视觉复核仍由 `state_machine.post_lift_verify.enabled` 单独控制。详见[规划记录](Task2视觉伺服与深度感知规划.md#m21-assume-grasp)。

<a id="pre-tilt-plunge-v2"></a>

**两段式高空预调角直插（变体 2）、F6 停稳防空抓与抬升后视觉复核（2026-12-22，仅离线通过）**　详见[规划记录](Task2视觉伺服与深度感知规划.md#pre-tilt-plunge-v2)与[日志字段](Task2腕部时序与缓降对照.md#pre-tilt-plunge-v2)：

- **两段式入爪（`plunge_mode="pre_tilt_guarded"`）**：缓降到位后不再带大俯角边下探边拐弯，而是先在 `z_top + 25 mm` 高空（`M2.1 pre_tilt`）完成最小可行俯角（`0°–15°`）切换与固定指让位（`preferred_fixed_gap_mm=5.5 mm`），停稳后再恒定俯角垂直直插（`M2.1 plunge`，保留 `_PlungeFeedback` 轻守卫与全部硬护栏）。`pre_tilt_wrist_recheck` 在 `T_tool_cam` 彻底修复前默认关闭（`false`）。
- **启用核验时的 F6 停稳判据**　若 `verify_m21_holding=true`，`close_gripper_and_verify` 在指令抵达 `close_goal_tick=1792` 且指爪速度停稳（`|Δtick| ≤ 1`）后累计持物帧，并检查目标发出后至少驻留 `holding_settle_s=0.15 s`，降低闭合途中 PWM 造成的误判。
- **抬升后视觉复核（`post_lift_verify`）**：`M2.1 lift` 完成后（**无论全流程还是 `--pick-only`**，只要非 `--track-only`），自动切回 Gemini 同步 RGB-D 并采 3 帧做 3D 离桌与持物位姿复核（要求至少 2 帧有效、桌面无残留蓝块、底面离桌 `≥ 20 mm`、相对 FK 偏移 `≤ 15 mm`、倾角/偏航差 `≤ 15°`）。若复核不通过，立即报错中止并由 `live.cleanup()` 保夹爪目标冻结原地（不松爪防掉落）。
- **手眼标定恢复专项排查**　保留 `max_dual_camera_xy_diff_mm=2.5`，继续暂停实机抓取。

<a id="wrist-calib-3dfit"></a>

**多姿态/多源腕部手眼重标与双机 2.5 mm 门卫（2026-12-22 已更新写回）**　Task 2 `wrist_camera.json` 已于 12 月 22 日通过[多源联合标定与任务导向验收](Task2视觉伺服与深度感知规划.md#handeye-multisource-apply)（`solve-multisource` 融合零 FK 双指原始网格与高/低位棋盘格）完成原子写回，8 组跨 `F5` 实录中位 `0.31–1.99 mm`、最大单帧 `2.13 mm`、固定指法向 `[-1.79, +0.38] mm`。继续保留 `state_machine.max_dual_camera_xy_diff_mm=2.5` 硬门卫与 `pre_tilt_wrist_recheck=false`，严禁跳过门卫盲插。

- **多源求解与新验收命令（`task_oriented_v2`）**：
  ```bash
  # 1. 多源联合求解（零 FK 双指原始网格 + 多轮高/低位棋盘格，不强制 PCB X）
  PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py solve-multisource \
    --jaw-dir outputs/wrist-handeye-calib/jaw-review-20261222/opening-20261222-164634 \
    --jaw-weight 2.0 \
    --cb-sessions outputs/wrist-handeye-calib/session-20261221-214839 \
                  outputs/wrist-handeye-calib/session-20261221-215350 \
                  outputs/wrist-handeye-calib/low338-combined-20261222-162551 \
    --cb-weights 0.6 0.6 1.0 \
    --out outputs/wrist-handeye-calib/multisource-20261222/solution.json

  # 2. 任务导向验收（Gate 1 零 FK 留出 + 棋盘完备 / Gate 2 遮挡安全 + PCB与照片诊断 / Gate 3 8 组跨 F5 与固定指法向）
  PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py verify \
    --solution outputs/wrist-handeye-calib/multisource-20261222/solution.json
  # 直接体检当前生效配置（仅跑任务安全门 Gate 2 + Gate 3）：
  PYTHONPATH=. OPENBLAS_NUM_THREADS=1 .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py verify \
    --wrist-camera task2_visual_servoing/config/wrist_camera.json
  ```
- **[历史验收判读](Task2视觉伺服与深度感知规划.md#handeye-task-criteria)**　PCB 中心 X 和旧凸包固定指照片通过率现已降级为辅助诊断输出，不再单独否决候选；单源 `low338` 仍标记 `diagnostic_only=True` 禁止 `apply`。继续保留夹指真实余量、净空、遮挡掩膜及双机 2.5 mm 一致性保护。
- **low338 专项采集**　路线需 10 mm 小格、空爪全开且已在 Home。先离线预览、再单独检查 Gemini 板位，经组长现场确认后启动受监护采集。补拍第 13–15 姿已在高位转腕后完成，合并数据仅用于诊断求解。35 mm 为当次进程临时值，默认仍为 43.6 mm。保留第 13 姿，不采用低位自由解或两参数修正。[采集交接](Task2低位手眼补采交接.md) · [补采结果](Task2视觉伺服与深度感知规划.md#low338-combined)
- **[原始网格对照](Task2视觉伺服与深度感知规划.md#jaw-opening)**　截取碰撞凸包顶点会遗漏固定指局部轮廓。原 Gate 2 保留，单看轮廓贴合不足以放行。四档实测回到 2146 tick，外置仅四个停留点有合格记录。此次授权已完成。
- **[实拍 Gate 2](Task2视觉伺服与深度感知规划.md#jaw-photo)**　保留会话及每姿 wrist.png，查看报告 photos 逐帧结果和最差帧叠加图。绿色为实拍，黄色为候选，白色仅为遮挡范围。原报告不得用于写回。两轮整体仍拒绝。
- **2026-12-22 [两轮对照](Task2视觉伺服与深度感知规划.md#handeye-215350)**　第二轮也完成，暂不重复原路线或执行 `apply`。旧报告中固定指顶端和左边的偏差以遮挡多边形为参照，不能直接作为实拍轮廓误差。棋盘格和跨 F5 蓝块仍独立超限，保持双机门卫。
- **2026-12-21 首轮实采**　[21:48 会话验收拒绝与对照](Task2视觉伺服与深度感知规划.md#handeye-214839)。保留原始图像和报告，不执行 `apply`。启动前确认空爪已张开。程序在归位前检查夹爪，读数 ≤1830 tick 时拒绝，归位后的自动张爪不会执行。夹爪带力矩时不要手掰。
- **以下为历史普通路线，不适用本次 low338**。普通路线使用 `9×6` 格（`8×5` 内角点、`24.86 mm` 格宽、`2.65 mm` 板厚）黑白棋盘格，平放压实于桌面 **`X ≈ 260 mm, Y ≈ 0 mm`**，**长边（9 格方向）横向平行于桌面左右轴（基座 Y 轴）**，清空周围杂物、确认空爪且两相机无遮挡。
- **受监护采集、求解、三重验收与写回命令**：
  ```bash
  # 0. 可选：纯离线预览 15 姿规划（F5 ∈ {-50,-90,-130}°, F4 ≤ 86°）
  .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py capture --dry-run

  # 1. 受监护实机采集（安全回 home_deg -> Gemini 自动锚定棋盘 -> 15 姿采集 -> 回 home_deg）
  SESSION=outputs/wrist-handeye-calib/session-$(date +%Y%m%d-%H%M%S)
  .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py capture --out-dir "$SESSION"

  # 2. 离线联合求解 6DoF T_tool_cam + LOO-CV
  .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py solve "$SESSION"

  # 3. 自动化三重硬验收（棋盘 RMSE<2px/LOO<2.5px、零FK固定指+PCB、跨F5历史蓝块<1.5mm）
  .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py verify --solution "$SESSION"

  # 4. 三重 PASS 且眼检 gate2_jaw_tips_zoom.png 贴合后，备份并原子写回 Task 2 wrist_camera.json
  .venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py apply "$SESSION"
  ```

<a id="field-1221"></a>

**12 月 21 日停机交接**　[实录](Task2视觉伺服与深度感知规划.md#field-1221)中固定指接触蓝块，疑似顶棱，组长已确认停机。恢复前按现场规程检查指尖、腕相机刚性和线缆，若机位变动须复核标定。程序不能代替现场解除接触或支撑。后续须从空爪高位重新做只读检查，先核对腕部、外置和夹指相对位置，再按现场安排分开验证悬停、入爪及抬升。任何实际碰块、意外掉高或回抬异常都停止运动测试，保留该次日志。

核对 [F2 下行](Task2视觉伺服与深度感知规划.md#plunge-lead)时区分三种量。默认连续指令最大差 0.55°。肩轴初始上抬预紧超过 3.5° 且路径有下行时，F2 名义路径每拍至多 0.16°，正向目标相对实测最多领先 7 tick。常规预紧不套用这条正向限幅。日志 `smooth_moving.sent[1] - actual[1]` 已四舍五入到百分之一度，负值表示上抬预紧。肘轴首段同向也要检查。不能用这些量推断指尖实际净空。

出现 `pick_plunge_stop` 表示实测下探几何越界。程序会结束本次任务，禁止把此类故障当作缺帧继续追踪。检查[冻结回读](Task2视觉伺服与深度感知规划.md#plunge-stop)与末次实测姿态。冻结后没有重复写入也可能继续下沉，须由现场确认机械状态。

**设备分配**　配置使用 `dshow:USB HD Camera` 时腕部相机保留在 Windows，由 `ffmpeg.exe` 取流。只把从臂和 Gemini 305 交给 WSL。先按序列号核对归属。忽略上轮 BUSID。若出现 DirectShow 打不开相机，先查 Windows 能否访问腕部相机。

<a id="observation-1"></a>

**无限制启动初始化与第一观察位（2026-12-22 晚更新）**　所有非持物真机流程（`scripts/task2-so101-save pick`、`pick --track-only`、完整流程、`calibrate_wrist_handeye.py capture`、`calibrate_wrist_latency.py` 与 `run_m21_ibvs_pick.py`）启动时均默认执行统一无限制初始化（`observation_start.initialize_observation_start`）：**先原地平滑张开夹爪至 `open_tick=2150`，再按当前底座方向平滑抬回并转至观察位 1（`home_deg`）**，解除空爪/持物、低位起姿与工作区/桌面净空的前置拦截（不再报 `Observation 1 requires an empty open gripper`），仅保留舵机健康、校准行程/关节软限位单调收敛、慢速平滑插值与跟踪堵转冻结保护。到位后再启动 Gemini 裸桌自检并进入正常流程。启动前若夹爪仍夹持蓝块，请先人工托住或确认下方桌面空旷。

也可随时单独执行一键初始化复位（不启动相机与 YOLO）：`scripts/task2-so101 init` 或 `scripts/task2-so101-save init`（以及 `calibrate_wrist_handeye.py init`、`calibrate_wrist_latency.py --init-only`）。自检失败会保力矩冻结，保留已采满的 `startup_plane.npz`。独立 `check`、`observe` 保持原姿态只读；`dry-run` 离线；持物 `stack`（`--m22-only`）严格跳过开爪初始化，先核对持物状态再做自检。

<a id="low-start"></a>

**22:23 启动拒绝**　`222354-ooh2c8` 在观察位 1 前报 `Joint step 0.879° exceeds 0.550°`。低位续接要求当前角与在用目标的各轴差都不超过 0.55°。这轮没有记录具体轴和原始角度，不能从上一轮末帧推定。保留原目标，先核查起姿，禁止调宽限步绕过拒绝。

**低位起身条件**　全程需保证张爪和腕相机包络高于 43.6 mm。包络 <90 mm 时只允许已通电、六轴位置模式、空爪全开且原目标稳定的起姿。程序连续 5 次每隔 40 ms 复读原目标和反馈，首写前再次检查。若拒绝，保留原目标，排查实际姿态、周边净空、夹持与供电，禁止降低门限或直接复用历史专门抬臂指令。

**独立验收**　恢复实机测试后，先用空工作区、全开空爪和监护条件确认单肩抬升的水平弧线无遮挡。观察 `M2.1 Shoulder lift`，F2 目标单步 ≤0.35°，其余目标不变。实测包络应上升并达到 90 mm，五轴到位误差 ≤1.2°、夹爪距全开 ≤10 tick 才能进入多轴归位。若下沉、卡滞或目标异常，立即中止。19:41 专门抬臂归位不算这项验收。

<a id="pick-table"></a>

**每轮桌高与容差**　蓝块直接平放，可改变 XY 和面内朝向。自检通过后查看 `M2.1 本轮桌面` 一行。程序从当次桌高加半个边长算中心 Z，加一个边长算顶面 Z。腕部按本轮顶面反投影，悬停、预抓和闭爪目标分别为顶面加 65 mm、加 25 mm、减 18 mm。每次启动重测。当前默认 `state_machine.blue_on_table=true`，旧配置缺项保持原测高模式。

纯彩色没有逐帧实测顶高，历史 RGB-D 定高检查的 `blue_height_tol_mm`（默认 6 mm）不用于本路径。保留裸桌自检 ±3 mm 与 TCP 5 mm 横偏保护。7.5 mm 移位检查的范围见[模式选择](#static-descent)。只读 `observe` 使用当前姿态自检。

<a id="hover-pitch-limit"></a>

**首拍超时与悬停掉高**　`wrist observation expired before stream write` 后先查下一条 `pick_stream.sent`。恢复后若有 `Below hover floor source=None`，核对实测 TCP Z、F4 目标是否持续顶限、F2 预紧和腕部 XY 误差。[22:22 实录](Task2视觉伺服与深度感知规划.md#hover-pitch-limit)里两种保护先后出现。确认空爪起姿、净空、机位及设备独占后，先受监护做 `pick --track-only`，检查实测高度误差 <1.5 mm、XY ≤2 mm、偏航误差 ≤3° 能否持续 0.6 s。该模式不会进入缓降。若反复回抬、持续失配或路径规划拒绝，停止并保留日志。

<a id="hover-xy-trial"></a>

**临时放宽悬停对中**　确认起姿、净空、机位及跟踪通过后，受监护单抓对照用 `scripts/task2-so101-save pick --sync-frames --relax-hover-xy`。本次进入缓降的 XY 容差从 2.0 加到 2.5 mm，连续稳定时间仍为 0.6 s。预抓仍须对中到 2.0 mm 内。下一轮去掉该参数即恢复默认。仅单抓可用，禁止与只读、仅跟踪或联动混用。对比[日志项](Task2腕部时序与缓降对照.md#hover-xy-trial)和首次缓降前后误差。低位启动或路径拒绝时该选项无效。

<a id="pick-rgb-status"></a>

**双 RGB 取流、移位与联动切换验收（2026-12-20）**　主入口在裸桌自检通过后重开单彩色流，终端显示“运动期双 RGB”。`--sync-frames` 只保存腕部 BMP 与外置彩色图、FK 遮罩和时间戳，见[日志字段](Task2腕部时序与缓降对照.md#rgb-guard)。独立 `check` 仍用 RGB-D。实机暂停期间仅运行离线命令。

- **恢复实测后**　先独立查机位与桌面，再做静臂 `observe 180`。确认 `gemini_mode=rgb`，外置和腕部均持续有新帧。对照静止、尺量 8 / 12 mm 平移和局部遮挡，实物必须平放。外置原始位移加像素余量后超过 7.5 mm 或观测失效，禁止继续下降或开始闭爪。单色图无独立高度证据，蓝块垫高或翻倒时停止试验。
- **通过单抓后**　联动抬升后停止彩色流，重开并预热同步 RGB-D。检查 `stack_rgbd_ready` 与 M2.2 人手和空洞守卫。切流失败、首帧过期或持物丢失应停止，不得带着旧帧开始叠放。

- **先区分停机原因**　18:49 缓降两次外置缺测，19:33 下探时仍有外置估计。后者因编码器推算的 TCP 偏离锁定竖直线 5.055 mm 而停机，未闭爪。两种情况要分别复核观测日志和关节反馈。
- **本轮只做离线回归**　[已知移位与遮挡](Task2腕部时序与缓降对照.md#rgb-guard)、缺帧过期、肩轴滞后与下探纠偏均已覆盖。现场按静臂、跟踪、限程缓降、单抓、联动逐项验证。
- **历史恢复**　19:41 已受监护空爪抬升并回观察位 1。该次为专门恢复，低位自动归位仍待验证。

先用 `--pick-only` 按以下 4 步隔离验证 M2.1 上半场，再按第 5 章推进到 M2.2 叠放与全流程：

| 阶段 | 推荐命令（先在手边准备好随时 `Ctrl+C`） | 本步只验证什么？ | 过关标准 |
| :--- | :--- | :--- | :--- |
| **Step 0：离线体检** | `.venv-arm/bin/python -m task2_visual_servoing.scripts.run_task2_pick_stack --dry-run --pick-only` | 配置、URDF、FK/IK、竖直下探与安全包络无误（**不动机械臂**） | 输出 `离线预检通过 / Offline preflight passed. Grasp 0° and lift.` |
| **Step 1：只读桌面测姿体检** | `.venv-arm/bin/python -m task2_visual_servoing.scripts.check_green_cube_rgbd --save outputs/rgbd_check.png` | **不动机械臂**，验证 Gemini 305 裸桌自检、AE/AWB 预热、蓝/绿双块 HSV 分离与测高 | 裸桌自检通过；绿块/蓝块线框贴合、高度约 `37.6 mm`、置信度达标 |
| **Step 2：M2.1 接入 Gemini 悬停跟踪** | `.venv-arm/bin/python -m task2_visual_servoing.scripts.run_task2_pick_stack --pick-only --track-only --save-overlay outputs/m21_overlay.png` | 启动自检 + 腕部 IBVS 实时追静态/缓慢挪动蓝块 + 平移和面内偏航跟踪（注：M2.1 依赖腕部遮挡/速度异常门限，不含 M2.2 深度人手守卫） | 用**长柄惰性工具**缓慢平移或转动平放的蓝块（通电期间严禁将手伸入工作区），手臂柔顺跟随无震荡；绿十字与黄点重合；`F5` 随块转动 |
| **Step 3：M2.1 完整动态追抓** | `.venv-arm/bin/python -m task2_visual_servoing.scripts.run_task2_pick_stack --pick-only --save-overlay outputs/m21_overlay.png` | 全套抓取：悬停跟踪 → 手离场静止收敛 → 受控缓降 → 竖直盲区下探闭爪 → 抬升验证 | 稳稳抓起、居中不侧推打翻、抬升不脱手（注意 `--pick-only` 结束时持物保力矩，需人工接稳再处理） |

<a id="wsl-serial"></a>

**从臂串口（2026-12-20）**　若看到 `device reports readiness to read but returned no data`，先看 `ls -l /dev/serial/by-id/` 和 Windows 端 `usbipd list`。启动时指定节点消失会按配置序列号查找并尝试恢复一次。只使用从臂 `5B90100526` 对应的当前 BUSID，不要照搬上次的编号。若提示未共享，先在 Windows 核对设备再按提示共享。若串口仍存在，排查占用和供电。运动期间断线须先确认现场安全和机械臂状态，不能假定冻结指令已送达。[诊断证据](Task2腕部时序与缓降对照.md#serial-exclusion)。

**Windows 显示 `Attached`，WSL 无设备节点（2026-12-22）**　确认机械臂已停、实机程序已退出。若 WSL 连 `/sys/bus/usb` 都没有，且本机存在对应内核模块，先在 Ubuntu 执行 `sudo modprobe -a vhci_hcd cdc_acm`。如果 Windows 仍显示 `Attached` 而 WSL 确认未枚举该设备，在 PowerShell 按本次实际 BUSID 执行 `usbipd detach --busid <BUSID>`，待 `usbipd list` 显示 `Shared` 再执行 `usbipd attach --wsl --busid <BUSID>`。对有相同现象的 Gemini 逐台处理，`dshow:USB HD Camera` 腕部相机由 Windows 取流。确认 `/dev/serial/by-id/` 下序列号正确后，在适合裸桌自检的现场运行 `scripts/task2-so101-save observe 8` 只读复测。[实机恢复记录](Task2视觉伺服与深度感知规划.md#wsl-serial) · [Microsoft USB 挂载命令](https://learn.microsoft.com/en-us/windows/wsl/connect-usb#attach-a-usb-device)。

<a id="wslg-show"></a>

**WSLg 窗口自检（2026-12-20）**　`scripts/task2-so101` 和 `scripts/task2-so101-save` 带 `--show` 时优先加载 `.venv-arm/task2-gui` 的 OpenCV 4.11.0 Qt 版。若 `DISPLAY` 为空且本地 X0 确认来自 WSLg，快捷入口自动使用 `:0`。未请求预览时保留 LeRobot 和 YOLO 使用的无窗口版。重建环境时在仓库根目录执行以下命令，日常只需第二行。自检时不加 `--sync-frames`，该选项需要实际采集。

```bash
.venv-arm/bin/python -m pip install --no-deps --target .venv-arm/task2-gui opencv-python==4.11.0.86
scripts/task2-so101 dry-run --show
```

实机预览时按 Esc 或 q 停止。若显示不可用，程序在连接设备前退出。无窗口采集可去掉 `--show`，用保存入口查看当轮 `overlay.png`。

---

## 第 1 章（详讲）：M2.1 腕部 IBVS 闭环伺服与调参实战

这一章是你真机调试时**最频繁动参数、最需要听懂原理**的核心。对应代码：[ibvs_controller.py](../task2_visual_servoing/control/ibvs_controller.py) 和 [task2.json](../task2_visual_servoing/config/task2.json) 的 `"ibvs"` 段。

### 1.1 一眼看懂 Overlay 画面：三步定位“谁的锅”

在 `--show` 或 `--save-overlay` 画面上，你会看到两个十字准星（见 [run_m21_ibvs_pick.py](../task2_visual_servoing/scripts/run_m21_ibvs_pick.py#L85-L100)）：
- **黄色十字**（局部遮挡时变**橙色十字**）：腕部跟踪器算出来的**当前蓝块顶面中心 `obs.uv`**。
- **绿色十字**：运动学模型算出来的**当前姿态下“能正中夹到块”的理想像素点 `desired.uv_dist`**。

真机调试时，先盯着这两个十字看 3 秒，问题立刻一分为三：

```mermaid
%%{init: {"htmlLabels":false,"flowchart": {"wrappingWidth": 260, "nodeSpacing": 20, "rankSpacing": 32, "padding": 10}, "themeVariables": {"lineColor": "#8295aa"}}}%%
flowchart TD
    Q["对比黄、绿十字"] --> A["黄十字偏离蓝块中心<br/>或乱跳、变橙"]
    Q --> B["黄十字稳定<br/>绿十字滞后或振荡"]
    Q --> C["两处十字重合<br/>夹爪仍然偏向一侧"]
    A --> A1["查感知<br/>wrist_tracker"]
    B --> B1["查控制<br/>ibvs"]
    C --> C1["查标定与几何<br/>TCP 与相机外参"]
    classDef focus fill:#193e58,stroke:#66bff2,color:#f5faff
    class A1,B1,C1 focus
    linkStyle default stroke:#8295aa,stroke-width:2px
```

| 排查方向 | 优先检查 |
| :--- | :--- |
| 感知 | `wrist_tracker` 的 HSV 阈值、反光、固定指掩膜和 `area_ratio` |
| 控制 | `ibvs` 的增益、阻尼、死区、前馈和边界制动 |
| 标定与几何 | 顶面高度 `z_top_mm`、开爪 TCP `open_tcp`、相机外参 `T_tool_cam` 和重力静差 |

### 1.2 我们的 IBVS 控制器到底怎么算下一帧关节角？

教科书里的 IBVS 通常只控制 2D 像素点，但 SO-101 只有 5 个自由度，而且我们需要一边追像素，一边锁住悬停高度、25° 俯角和夹爪朝向。所以代码实现的是 **5 任务堆栈加权阻尼最小二乘（Stacked 5-Task Weighted DLS）**，公式非常干净：

$$
\dot{\mathbf{q}} = \left(\mathbf{J}^T \mathbf{W} \mathbf{J} + \mu^2 \mathbf{I}\right)^{-1} \mathbf{J}^T \mathbf{W} \mathbf{r}
$$

你不需要手算矩阵，但必须知道里面的 **5 行任务** 和 **核心符号** 分别对应机械臂的什么动作：

1. **前 2 行：图像误差任务（让绿十字追上黄点）**
   - 误差 \(\mathbf{e}_{xy} = \text{observed\_xy} - \text{desired\_xy}\)（在去畸变的归一化相机平面计算，避免镜头边缘广角畸变拉歪方向）。
   - **交互矩阵 \(L_s(x, y, Z)\)**（[kinematics.py](../task2_visual_servoing/core/kinematics.py#L52-L59)）：把“相机 6 维速度”翻译成“图像特征点移动速度”。**注意它里面除以了 \(Z\)（相机到物块距离）**——如果 Gemini 305 测高偏矮，控制器以为物块更远/更近，增益比例就会失真。
   - **动态期望雅可比 \(J^*\)**（`desired_xy_jacobian`）：因为我们的腕部相机是斜装的，机械臂移动或俯仰变化时，**绿十字自己也会在画面里移动**。代码用 `J_err = J_img - J_star` 把“黄点动”和“绿十字动”同时算进去了，避免互相扯皮。
   - **期望图像速度**：
     $$
     \dot{\mathbf{s}}_{\text{des}} = -\lambda(\|\mathbf{e}\|) \cdot \text{deadband} \cdot \mathbf{e}_{xy} - k_{\text{ff}} \cdot \dot{\mathbf{s}}_{\text{ext}}
     $$
     前一项是“哪里偏了往哪拉”（反馈），后一项是“物块正在往哪跑就提前往哪跟”（前馈）。
2. **第 3 行：高度保持任务（`weights[2] = 20.0`，权重最高！）**
   - 死死盯住末端 TCP 高度等于 `z_des_mm`（悬停时为 `z_top_mm + 65 mm`，缓降时匀速下移）。权重设到 `20.0` 是为了宁可水平稍微慢半拍，也绝不让爪子乱掉高度撞桌或蹭块。
3. **第 4 行：俯仰角保持任务（`tilt_des_deg = 25.0°`，权重 `0.45`）**
   - 保持腕部近似 25° 俯视进给，防止角度太斜抓偏、或太直进入奇异区。
4. **第 5 行：方块偏航对齐任务（`yaw_error`，权重 `0.4`）**
   - 识别 40 mm 方块顶面两条正交边中更接近当前夹爪的那一条（利用 90° 对称性，误差永远在 `[-45°, +45°]`），驱动 `F5 (wrist_roll)` 对准。如果方块被局部遮挡、边算不准，第 5 行自动切为锁定 5 轴不动（`[0,0,0,0,1]`），防止夹爪乱拧。

### 1.3 真机调参宝典（对应 [task2.json](../task2_visual_servoing/config/task2.json#L249-L277)）

下面把实机最可能微调的参数按**物理手感**归类，调参时切记**每次只动 1 个参数，幅度 20%–30%**：

| 参数名 | 当前值 | 物理含义（白话） | 调大了会怎样？ | 调小了会怎样？ |
| :--- | :---: | :--- | :--- | :--- |
| **`lambda_min` / `lambda_max`** | `1.8` / `4.2` | **比例增益**（远时用 `max` 快追，靠近 `< adaptive_err_px(35 px)` 时平滑降到 `min`） | 追得快，但太大一定在目标附近**来回震荡/过冲** | 稳、不抖，但跟手慢，甚至克服不了舵机静摩擦停在半路 |
| **`deadband_px`** | `2.2` | **软死区半径（像素）**。误差小于此值时增益平滑压低到 5% | 静止时更“沉得住气”不嗡嗡抽动，但最终对准精度变糙 | 精修更死磕，但容易把 1–2 px 相机噪点放大成电机高频颤动 |
| **`output_tau_s`** | `0.025 s` | **输出一阶低通滤波时间常数**（控制指令的“柔顺度”） | 动作丝滑、抗噪强，但**相位滞后增大**，容易追过头再回摆 | 反应极敏锐、延迟小，但机械臂显得生硬、有颗粒感 |
| **`damping` (\(\mu\))** | `0.03` | **DLS 奇异点阻尼** | 伸直/靠近边界时更稳、不抽风，但整体响应变绵软 | 追踪更干脆，但一靠近工作区远端容易单轴猛甩 |
| **`k_ff`** | `0.9` | **目标移动速度前馈系数**（搭配 `wrist_tracker.velocity_tau_s = 0.085`） | 手拖方块时跟得更紧、几乎不落后；太大如果视觉速度有噪点会引起**前冲震荡** | 拖块时稳，但机械臂始终落后方块一截 |
| **`capture_latency_s`** | `0.056 s` | **腕部图像管道延迟补偿**（`dshow` 取帧+解码落后于读舵机的秒数，2026-12-20 棋盘格 3 轮实测由 `0.025 s` 标定更新为 `0.056 s`） | 若设得偏小会导致运动补偿算错，**机械臂一动就自己把自己吓出一股假目标速度**，进而引发震荡或误触发缓降超速回退 | 设太大同理会反向过补偿；若更换摄像头、分辨率或取流链路，可用 `calibrate_wrist_latency.py` 重标 |
| **`track_speed_deg_s` / `max_accel_deg_s2`** | `38.0` / `260.0` | 跟踪态关节最大角速度 / 角加速度上限 | 追快移动块更有余量，但舵机跟随滞后风险增加 | 更安全柔和，适合初次上机试水（首测可临时降到 `25°/s`） |
| **`weights`** | `[1, 1, 20, 0.45, 0.4]` | 5 任务优先级 `[x, y, z, tilt, yaw]` | 某项权重越高越优先满足，可能挤压其他项 | 若发现高度总稳但 XY 慢或反之，微调相对比例即可 |
| **`workspace_margin_mm` / `roll_brake_deg`** | `14.0 mm` / `10.0°` | 靠近工作区边缘/5 轴限位前的**平滑制动缓冲带** | 提前减速，不易撞硬限位报停 | 有效工作范围更大，但撞限位刹车更突兀 |

> **关键调试规律——“增益 × 延迟 = 震荡”**：  
> 如果你在 Step 1 看到手臂在静止蓝块上方以 `2–4 Hz` 持续画圈或左右点头，**不要只盯着视觉**！闭环伺服震荡只有两个经典根因：① `lambda_min / lambda_max` 相对实际通信+图像总延迟过大；② `capture_latency_s`（2026-12-20 已实测标定为 `56 ms`）与当前取流链路真实延迟失配（可重跑 `calibrate_wrist_latency.py` 核验，或先临时把 `k_ff` 降为 `0` 对比验证是不是前馈在放大震荡）。

---

## 第 2 章（详讲）：状态机门限、遮挡判定与盲区下探抓取

对应代码：[m21_state_machine.py](../task2_visual_servoing/control/m21_state_machine.py) 与已加固主入口 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py)（`--pick-only`；原 [run_m21_ibvs_pick.py](../task2_visual_servoing/scripts/run_m21_ibvs_pick.py) 冻结保留仅作历史归档阅读）。  
很多时候你会觉得“明明已经对准了，怎么机械臂傻停在上面不下降？”或者“刚降到一半怎么又缩回去了？”——答案 100% 在状态机的门限里。

### 2.1 M2.1 七态流转图

先沿**蓝色实线**看一次成功抓取，再看**黄色虚线**如何回到跟踪或重新找块。**红色虚线**指向终止状态。节点中的英文名与代码中的 `State` 一一对应。

```mermaid
%%{init: {"flowchart": {"wrappingWidth": 260, "nodeSpacing": 48, "rankSpacing": 42, "padding": 10}, "themeVariables": {"lineColor": "#8295aa"}}}%%
flowchart TD
    A("初始悬停<br/>ACQUIRE_HOVER") -->|到位| T("悬停跟踪<br/>IBVS_TRACK")
    T -->|稳定 0.6 s| D("跟踪缓降<br/>IBVS_DESCENT")
    T -.->|丢失| R("丢失恢复<br/>LOST_RECOVERY")
    R -.->|重获| T
    D -->|稳定 0.13 s| F("下探抓取<br/>FINAL_GRASP")
    D -.->|受扰| T
    F -.->|下探中断| T
    F -.->|重试| R
    F -->|抬升成功| OK(["抓取完成 · DONE"])
    R -.->|超时| X(["终止 · ABORTED"])
    A -.->|启动失败| X
    F -.->|重试耗尽| X

    classDef focus fill:#193e58,stroke:#66bff2,color:#f5faff
    class A,T,D,F focus
    style OK fill:#123e32,stroke:#57ca99,color:#e0fff2
    style R fill:#473416,stroke:#ebba66,color:#fff6db
    style X fill:#51282f,stroke:#fa8b92,color:#fff0ef
    linkStyle 0,1,4,8 stroke:#3899d4,stroke-width:2.5px
    linkStyle 2,3,5,6,7 stroke:#cc963b,stroke-width:2px
    linkStyle 9,10,11 stroke:#d36b76,stroke-width:2px
```

**按当前状态查跳转条件**（完整抓取模式，使用默认配置）

| 当前状态 | 进入下一步的条件 | 回退或终止的条件 |
| :--- | :--- | :--- |
| 初始悬停 | 本轮桌面测量通过并读到 Gemini 目标，`SMOOTH_MOVE` 到达初始悬停位后开始跟踪 | 等待超时或找不到安全的 IK 解时终止 |
| 悬停跟踪 | 第 2.2 节的 9 项条件连续满足 `settle_s = 0.6 s` 后缓降 | 腕部连续丢失目标达到 `lost_s = 0.25 s` 时进入恢复 |
| 跟踪缓降 | 到达顶面上方 `25 mm`，连续稳定 `final_settle_s = 0.13 s` 后下探 | 遮挡无法恢复或误差超限时，按高度保持或回抬。动态模式还检查移位和速度 |
| 下探抓取 | 闭爪核验通过，抬升至顶面上方 `65 mm` 且未脱手，进入 `DONE` | 相机断流、TCP 横偏超过 `5 mm` 或启用末段移位检查后目标检查失败时中断下探返回跟踪（连续中断 `3` 次则终止防无限升降）。空夹或脱手时进入恢复，最多重试 1 次，再失败则终止 |
| 丢失恢复 | 回到悬停高度，腕部重新看到目标或 Gemini 引导重新到位后恢复跟踪 | 超过 `recovery_timeout_s = 7.0 s` 仍未恢复则终止 |

### 2.2 卡在 `IBVS_TRACK` 不下降？逐项核对这 9 个硬条件

[状态机的 `_advance()`](../task2_visual_servoing/control/m21_state_machine.py) 要求以下 **9 条同时连续满足 `settle_s = 0.6 s`** 才切到 `IBVS_DESCENT`。

1. 未开 `--track-only`；
2. 腕部目标能完整定位，包括 Gemini 辅助拟合成功的帧（`not obs.partial_occlusion`）；
3. 偏航角有效（`obs.orientation_valid`）；
4. 速度有效且 ≤10 mm/s，静止模式允许瞬时 10–25 mm/s 时由 ≤10 mm/s 的三帧趋势确认。无效、超 25 mm/s 或缺趋势的超限帧仍打断计时。
5. 开启 Gemini 时，外置估计未过期（`<= 0.25 s` 且 `confidence >= 0.35`）；
6. 水平对准误差 **`<= 2.0 mm`**（`settle_xy_mm`）；
7. 悬停高度误差 **`< 1.5 mm`**；
8. 腕部偏航对齐误差 **`<= 3.0°`**（`roll_error`）；
9. 方块距工作区边缘留有 **`>= 8.0 mm`** 安全余量（`min_grasp_margin_mm`）。

> 在 `pick_decision.settle_blocker` 查看阻止换态的首个条件。`dwell` 表示正在累计稳定时间，测速不达标会显示 `target_speed`。写前取消会清空稳定计时。

<a id="static-descent"></a>

### 2.3 悬停后静止与动态模式

**默认平放单抓和联动**　悬停阶段仍追踪物块。进入 `IBVS_DESCENT` 后请勿再移动蓝块，保持工作区无人。默认 `static_after_hover=true` 且 `check_plunge_shift=false`。此时继续用腕部完整观测闭环对中，不用速度前馈、推块速度复核或两路锚点位移检查。直接腕部定位只要求 Gemini 在线，使用外置补检时还需有效来源。腕部丢失不能授权下降。物块若缓慢移动可能被跟随，预抓锁定后物块移走可能空夹。

缓降上限 24 mm/s，每拍最多 0.8 mm，横偏接近 3 mm 时先对中。预抓目标为顶面上方 25 mm，[静止模式](Task2视觉伺服与深度感知规划.md#static-height)允许 24.2–27.0 mm，动态模式为 24.2–25.8 mm。新配置的静止预抓俯角为 18°–28.5°，由 `static_pregrasp_min_tilt_deg` 单独控制下限。动态预抓仍为 25±3.5°。两种模式均需 XY ≤2 mm、关节速度范数 <0.1 rad/s，所有条件持续 0.13 s。5 mm 横偏、6° 偏航、遮挡和边界检查继续生效。[下探后续检查](#plunge-feedback)。

**需要推块保护时**　在 Task 2 配置把 `state_machine.check_plunge_shift` 设为 `true` 并重启，覆盖静止假设，缓降与末段都检查移位。只把 `static_after_hover` 改为 `false` 可恢复旧版双路缓降、末段仍按静止处理。以下测速暂停逻辑仅适用于动态缓降。

**断帧后检查下探授权**　`speed_trend_mm_s=null` 表示缺少趋势。恢复瞬时测速后可继续对中和缓降，预抓稳定计时须等趋势重建后重新开始。重复使用缓存帧不能补齐拟合窗口。默认配置下，进入 `FINAL_GRASP` 当帧应能查到达标的趋势值。旧版 `452a3df` 的缺陷及新旧对照见[时序记录](Task2腕部时序与缓降对照.md#p0-review)。

[状态机的 `_descent_fault`](../task2_visual_servoing/control/m21_state_machine.py) 逐帧检查以下情况，终端和 `motion.jsonl` 的 `state.reason` 会显示最先触发的一项。

- 方块相对开始下降时的锚点移动超过 **`push_shift_mm = 7.5 mm`**（无论是腕部还是 Gemini 看到的）；
- 跟随误差扩大超过 **`max_descent_error_mm = 5.0 mm`**；
- 腕部估计的方块瞬时速度或三帧趋势速度 **`> 25.0 mm/s`**（默认启用 `state_machine.descent_speed_review` 暂停复核：初次超限立刻 `HOLD` 停止下行，独立新帧复核确认持续运动或超 `0.25 s` 超时才中断回抬）；
- 局部遮挡后，Gemini 引导的补充识别也无法恢复可靠中心和偏航，仍为 `partial_occlusion`；
- 偏航误差恶化超过 **`6.0°`**。
- 腕部方向无效、目标距边界不足 `8 mm`，或必要观测缺失、过期、置信度过低。仅剩 Gemini 时的短时保持见 3.4 节。

**先做静臂只读对照**　2026-12-20 复测中，7 次采样启动有 4 次裸桌法向差超 1°，另一次独立 `check` 未定位绿块。先查相机支架与底座定位标记、桌面遮挡及蓝绿块位置，必要时用棋盘格复核。保留裸桌检查及原门限，勿靠反复重启放行运动。

```bash
scripts/task2-so101-save observe 360 --compare-frames
```

该命令使用真实双相机、YOLO 和关节反馈，保持原舵机状态，不发运动指令。按关、开、开、关四段各 90 周期对照，退出后查看本轮 `pairing.json` 的 `paired`、`issues`、`comparison` 和 `stats`。首轮只读周期中位数已超过 33.33 ms，配对通过只说明记录可用。双路 180 组约占 1.15 GB。默认运行仅保存日志和叠加图。短时诊断可加 `--sync-frames`，详见[时序记录](Task2腕部时序与缓降对照.md#pick-recording)。

**串口须独占**　只读采集和运动也会争用回包。若出现 `Task 2 serial port busy`，先确认其他会话、工作树、标定和运动入口已正常退出。不要删除锁文件。新版 Task 2 同用户 Linux 进程之间有[连接互斥](Task2腕部时序与缓降对照.md#serial-exclusion)，旧版和第三方串口程序仍可能争用。发生通信异常后先确认实际姿态及现场状态，不能仅靠日志中的 `freeze` 判断已停稳。

**排查 30 Hz 周期**　先运行 `scripts/task2-so101-save observe 180`，无需加存图参数。查看 `pairing.json` 里的 `cycle_hz`、`cycle_ms`、`to_end_ms` 和 `stage_ms`。关注 `poll`（含巡检）、`wait`、`joints`、`yolo`、`tracker_other`、`record` 和 `overlay`。启动信息 `graph=True` 表示 FP32 配置下已通过 CUDA Graph 预热对照。CUDA 不可用或预热加速失败时保留普通 YOLO，检查警告与实际频率。只保存叠加图时按原刷新节奏在后台绘制，`--show` 仍在前台逐帧绘制。含 M2.1 的主入口每 0.75 s 按状态、温度、负载各同步读一次六轴并检查完整性，越限后仍单轴复读。独立 `stack` 维持原巡检路径。详见[分阶段对照](Task2腕部时序与缓降对照.md#pick-performance)。

**复核观测和决策**　按[腕部时序与缓降对照](Task2腕部时序与缓降对照.md)用 `sample_id` 关联观测、决策和写入。对比 `frame_seq`、`receive_s`、`joint_s` 和 `exposure_est_s`。使用可选原图时先看 `queue_full` 和保存失败计数，避免把存图失败当作相机断帧。

**动态缓降下区分超速、暂停复核、冻结与测速缺失**　腕部相机与编码器时间标定已完成并更新至 `0.056 s`；瞬时+三帧联合测速与缓降暂停复核（`state_machine.descent_speed_review`）及双层画面冻结防护现已默认启用（详见[腕部时序与缓降对照](Task2腕部时序与缓降对照.md)）：
- 仅速度初次超 `25.0 mm/s` 且其他硬保护（`7.5 mm` 推移、`5.0 mm` 对准、`6.0°` 偏航、遮挡、时效与边界）均通过时，状态机立刻输出 `HOLD  Confirming wrist speed` 原位停止下行并保留下降起始锚点；
- 在后续独立新帧中，瞬时与三帧趋势都回落到 `10 mm/s` 以内时，从当前实测高度恢复缓降。当次流式指令成功发送才打印一次 `M2.1 IBVS_DESCENT  Wrist speed resumed`。若写前被拦截，按新的 HOLD 原因排查。
- 复核时有两种情况会确认运动。一种是趋势 `> 25 mm/s` 且瞬时 `> 10 mm/s`。另一种是相邻两次新观测的瞬时速度均 `> 25 mm/s` 且位移方向相近（夹角余弦大于 0.3）。任一未超速步都会打断方向判定的连续性。确认运动或达到 `0.25 s` 仍未稳定时，中断缓降并按高度保持或回抬。
- 画面冻结防护分两层：① `WristCameraStream` 默认过滤逐像素完全重复的驱动/ffmpeg 补帧（不刷新时间戳，计数记入 `motion.jsonl` 的 `wrist_duplicates`）；② `WristBlueTracker` 在相机 3D 位移 `>= 1.5 mm` 或旋转 `>= 0.5°` 且全帧内容零变化时拦截并记 `wrist_velocity_status="frozen_frame"`。
- 排错时在 `motion.jsonl` 中按 `sample_id` 对照 `descent` 的 `speed_mm_s`、`wrist_dt_s`、`wrist_duplicates`、`wrist_velocity_status` 与 `pick_decision` 的 `speed_trend_mm_s`、`speed_review`。换态当帧保留复核状态和趋势。`speed_review_verdict` 为复核结论，`speed_review_reason` 说明原因。`confirmed_motion` 表示趋势与瞬时速度联合确认，`confirmed_sustained_speed` 表示相邻两步同向超速，`review_timeout` 表示超时。实际动作按 `action` 判断。旧日志缺少这两项时结合 `state.reason` 排查。`wrist velocity unavailable` 仍表示无法测速，按下文处理。

**腕部测速短暂中断**　当前帧须在 `130 ms` 内，写前再次检查。两帧能否测速由帧时间戳之差决定，允许间隔为 `0 < dt ≤ 150 ms`。上一帧在读取关节反馈时已超过 `130 ms`，仍可能与新帧构成有效的测速样本。上一帧只供差分和跟踪使用，不能单独作为过期的控制输入。

断帧或写前取消后，跟踪器重建的首帧可能没有速度。仅当上次有效测速距今不超过 `250 ms`、腕部帧更新且其余检查全部通过，程序才会在 `IBVS_DESCENT` 原位保持一个控制周期，打印 `HOLD  Waiting for next wrist frame to measure velocity`。期间不发下降指令，预抓稳定计时清零。下一周期测速仍无效、任一相机移位超限或其他检查失败，立即中断缓降。单次写前拦截仍会冻结手臂。

这里用滞回避免小扰动导致反复起落。进入缓降要求对准误差不超过 `2 mm`、偏航不超过 `3°`、速度不超过 `10 mm/s`，缓降时对准误差超过 `5 mm` 或偏航超过 `6°` 会中断，速度超过 `25 mm/s` 则先暂停复核。

<a id="pick-view"></a>

**贴近夹指时的对中**　若 `wrist_touches_gripper=true`，查看同步腕部原图及 `wrist_rectified_area_ratio`。仅在轮廓仍完整且两条顶面跨度与 40 mm 边长相符时，改用顶面外接矩形中心。严重遮挡仍退出或补检。蓝块周围给张开的夹指留空，先在无遮挡处单抓。若固定指在闭爪前擦块，保留原图、`pick_plunge` 和末段反馈。见[近中区复现](Task2视觉伺服与深度感知规划.md#wrist-corner)。

**静止块缺测与下探视野**　`Descent interrupted` 表示某项保护未通过。若原因是 `Gemini estimate missing, stale or invalid`，先看本次 `gemini_mm`、`gemini_age_s`、`confidence`，再检查 `pick_stream.veto`。有腕部中心不表示外置测高仍有效。受监护短时复现可用 `scripts/task2-so101-save pick --sync-frames`，会实际运动，保留双路原图与遮罩。把 `gemini_npz` 中的已校正深度直接传给检测器并指定 `fit_contour=True`，不要重复视差校正。详见[实录对照](Task2视觉伺服与深度感知规划.md#pick-contour)。

仅启用末段移位检查的单抓优先选择 FK 预测可见的路径。按该模式依次尝试 0°、5°、10°、15°、20°、25°，下探与抬升都要满足几何检查。若无解，保持工作区清空，停机后调整物块摆位。不得关闭遮罩或延长缓存放行。

**排查静止蓝块反复回退**　看到 `TCP XY error` 时对比 `motion.jsonl` 的 `descent` 记录中 `tcp_mm`、`wrist_mm` 和 `gemini_mm`。若两路目标稳定而 TCP 偏离，优先检查关节反馈和预紧。看到 `wrist velocity unavailable` 时对比当前帧龄 `wrist_age_s`、前帧龄 `wrist_prev_age_s` 和帧间隔 `wrist_dt_s`。间隔为 `0` 表示未更新，缺少前帧或当前帧时为 `null`。`speed_mm_s=null` 表示无法测速。写前取消会单独打印 `HOLD` 原因，Gemini 移位超限时显示实际偏移和门限。

**受监护复测**　保持人手和杂物远离工作区，按顺序运行 `task2-so101-save check`、`task2-so101-save pick --track-only` 和 `task2-so101-save pick`。前两步确认自检通过且悬停稳定，再用静止蓝块检查能否进入 `FINAL_GRASP` 并完成夹取。缓降中断时，低于悬停目标超过 `2 mm` 会先平滑回抬，其余情况保持。跟踪时跌破悬停下限也会触发回抬，回抬后仍低于下限则终止。若持续掉高或偏离工作区，立即按 `Ctrl+C` 停止并保留日志。

<a id="static-lift"></a>

#### 闭爪后读位、分轴预紧和回收核对（12 月 21 日）

如果看到 `M2.1 pose drift after closure`，夹持核验已通过，但闭爪后五轴读数对应的 open TCP 超出原 5 mm 横向通道或高度误差达到 3 mm。先确认持物状态，避免持物时重新启动空爪入口。对照 `pick_grip.pre_close_deg`、`post_close_deg` 和末次 `smooth_done` 核查肩肘沉降。见[起升首拍净空](Task2视觉伺服与深度感知规划.md#grip-pose)。

先用近区静止块受监护单抓。确认 `pick_grip.holding=true`、夹爪持续夹住、无刮桌或掉块后，再试 22:22 对应的远区。通过 `pick_plunge.lift_inset_mm` 确认抬升路线。0 表示原位，20 表示沿原 XY 抬高约 55 mm 后朝底座回收 20 mm，须预留通道。`tilt_deg` 表示抓姿，15°、20° 都可能回收。抬升保持夹爪目标，首段按向上运动的轴预紧。查看 `smooth_start.lift_preload` 区分肩、肘或两轴。若闭爪压块、蓝块未离桌就横移、失持或净空检查中止，停止本轮并保留日志，核对 `pick_grip` 与 `M2.1 lift` 首段实测角。[模型对照](Task2视觉伺服与深度感知规划.md#static-lift)尚未验证真机带载响应。

查 `grip_sample` 最后 4 拍是否持续在 1804–1830 tick 且负载幅值 ≥35，并确认 `M2.1 lift` 到达 `smooth_done`。不要把回放用的 1818 tick、负载 65 或 0.85 s 当作实机设定值。联动还需核对绿块位姿与可放置倾角。12 月 20 日居中位置约 (308, −16) mm 的离线对照中，绿块偏航约 60°（等效 −30°）优于原来的 2.88°。仅作后续联调候选，见[交接边界](Task2视觉伺服与深度感知规划.md#linked-lift)。

<a id="plunge-feedback"></a>

### 2.4 从预抓位到闭爪的末段下探（`FINAL_GRASP`）

<a id="static-entry"></a>

**静止入爪与离桌核对（2026-12-21，仅离线）**　单抓和联动的静止模式在实测 18°–28.5° 内优先保持预抓俯角。根据双指空间先让出固定侧，按可达性、净空、闭合方向和抬离路径选择最接近的可行候选。启用移位保护时仍走原有流程。参见[策略与九组回归](Task2视觉伺服与深度感知规划.md#static-entry)。

- 恢复前按[停机交接](#field-1221)处理。19:12 第 338 帧两路定位相差 4.88 mm，大于本次规划让位 3.06 mm。高位静臂时先核对同一蓝块两路顶面、夹爪在腕部画面的相对位置及固定指朝向，查明差异再决定试抓。禁止直接叠加 Task 1 旧标定或把仿真通过视作接触已排除。
- 对照 `pick_plunge.tilt_deg`、`jaw_offset_mm`、`target_xy_mm` 和 `pick_plunge_guard.jaw_gap_mm`。原有间隙充足时允许让位为零。若有固定指顶棱、活动指挂边、相机碰框或异常下沉，按现场规程停机。不得在低位继续重试。
- 观察 `pick_grip` 的闭爪前后姿态、tick、负载及 `M2.1 lift` 首段，确认夹持连续且块底先离桌。后续联动再由 Gemini 修正持物偏差。单抓接触仿真未验收叠放精度。

**起步等帧**　默认静止块模式下，规划后先读实测关节，最多等 180 ms。采集帧在起步时至少要有 80 ms 剩余有效期，默认帧龄 ≤170 ms。无需等待 FK 遮罩或蓝块检测。若显示 `Gemini capture frame timeout before plunge`，本次未发下探指令。查看 `pick_plunge_frame_wait`，核对相机队列与采集时效。受监护复测时需确认 `ok=true` 后首个 `pick_plunge_guard` 也通过并实际开始下探。反复取消回抬时停止复测，保留日志。

**静止块模式**　默认 `task2_visual_servoing/config/task2.json` 中 `state_machine.check_plunge_shift` 为 `false`。只在已确保蓝块静止的情况下使用。单抓与联动从预抓到位进入 `FINAL_GRASP` 起，整段含首次闭爪前均不根据蓝块移位或缺测中止，没有 60 mm 分界。若蓝块可能被推走，将该项恢复为 `true` 后重启。缓降是否检查移位见[模式说明](#static-descent)。相机断流、夹爪偏离锁定位置仍会中断。核对终端“末段已锁定 XY”和 [日志字段](Task2腕部时序与缓降对照.md#plunge-feedback)。

**22:42 后的复测**　先确认空爪起姿与净空，按上节顺序复核只读和跟踪。受监护复测 [15° 与 25° 两种实录路径](Task2视觉伺服与深度感知规划.md#plunge-release)，核对实际选角。15° 路径起步 F2 卸预紧、F3 反向运动时名义步长分别限为 0.16°、0.10°，预计耗时增加。25° 对照检查 F2 能否上抬或由肘腕代偿。两者均须通过下探与闭爪前检查、无持续暂停超时、成功夹持并抬升。对照逐拍记录，卡滞或异常提前下沉应先停机核查，禁止凭离线通过认定已验收。

预抓稳定 `final_settle_s = 0.13 s` 后切换为分段下探。腕部可能被夹爪遮挡，继续检查外置帧在线。
1. 按实测俯角和位置规划到顶面以下 18 mm 的分段 IK，名义总下降 43 mm、每段高度差 ≤6 mm。上一指令保留作预紧和限步参考。
2. 运动名义 40 Hz。检查 Gemini 帧龄 ≤250 ms 和 TCP 横偏 ≤5 mm。启用末段移位检查时另要求外置移位（含余量）≤7.5 mm。相对上一参考点的横向跟随误差 ≥3 mm（无让位时按固定 XY）、相对上个参考点的高度差绝对值 ≥3.5 mm 或正常模式下任一关节偏差 ≥2°（肩轴上抬预紧饱和由肘腕代偿时改为检查 `J1/J5 >= 2°` 或俯角偏差 `>= 3.5°`）时，暂停推进并限幅修正；肩/肘轴向上预紧允许在初始静差上预留 `+0.85°` 破静摩擦余量（硬上限 `5.0°`，其余轴及下压方向严守 `3.5°`）。连续暂停 1 s 无恢复则冻结退出。详见[反馈日志](Task2腕部时序与缓降对照.md#plunge-feedback)。
3. 到位后在保持五轴与首次闭爪写入前复核关节、图像、横偏及高度差（绝对值 <3 mm）。启用末段移位检查时，当立腕下探进入正向确认的张爪 FK 自遮挡盲区（无遮罩时目标在工作区 ROI 内可见、距末次有效可见观测 ≤4.0 s、且相机检测帧 `<250 ms` 实时在线）时，允许无外置检出继续闭爪，但一旦重现移位超限或断流仍立即取消。通过才以 `close_torque_limit = 220` 逐步闭爪到 `close_goal_tick = 1792`，必须连续 4 帧同时满足
   - 夹爪实际位置落在 `holding_tick_range = [1804, 1830]`（空夹会直接关到 `~1796`，说明没抓到）；
   - 夹爪实际负载 `Present_Load >= 35`（`min_holding_load`）。
4. 确认抓实后，带**上行重力前馈（`z_dir="up"`）** 先按夹取姿态规划向上 12 mm，随后调姿至顶面以上 `lift_mm = 65 mm`。抬升途中持续监控夹爪负载与块底净空。

---

## 第 3 章（详讲）：Gemini 305 被动双目与腕部 RGB 实机避坑

对应代码：[gemini305_rgbd.py](../task2_visual_servoing/perception/gemini305_rgbd.py)、[wrist_tracker.py](../task2_visual_servoing/perception/wrist_tracker.py) 与项目记忆中的 **7 条硬约束**。

### 3.1 Gemini 305 启动时的 5 步初始化（哪步报错看这里）

调用 [`gemini.start()`](../task2_visual_servoing/perception/gemini305_rgbd.py#L300) 时，程序按以下顺序初始化。

1. **切回 `Default` 预设**（严禁 `Close Range Default`）并配置 `SW_TD1` 软件对齐（`AlignFilter` 开 `TargetDistortion=1.0`）+ 轻量滤波链（`ThresholdFilter [150, 1400] mm` + `NoiseRemovalFilter` + `SpatialFastFilter radius=2`，**刻意不开强 `TemporalFilter` 防止动态拖影**）。
2. **开启彩色和深度 AE、彩色 AWB**，再启动管线，按 `ae_warmup_s` 预热（默认 `1.5 s`）。方案 A 在预热和后续取流期间全程保持三项开启。
3. **读取相机模型**，核对 RGB 分辨率并构建工作区 ROI。
4. **等待整图有效深度 `>= 75%`**，丢弃开流起始脏帧。
5. **开机多帧中值裸桌平面自检（`_check_startup_plane`）**：
   - 按默认 `startup_plane_frames = 15` 连取合格深度（约 0.5 s）。`sample_bare_table()` 取桌面投影内区每 4 像素的深度中值。仅在棋盘格覆盖的光轴 Z 范围 `z_span_mm`（848 档约 369.4–491.3 mm，1280 档约 369.4–491.6 mm）做 MSAC 和 Tukey 主平面拟合。自 2026-12-20 起，至少 3 帧时再按各点有效帧比例、深度绝对中位差与首帧局部纹理精修。详见[实录对照](Task2视觉伺服与深度感知规划.md#table-replay)。
   - **怎么看日志**　`initial_normal_error_deg` 保留原算法的角度供对照。对照封板 `bare_table_plane_rgb_cam`，最终 `normal_error_deg` ≤ 1°、精修前后工作区质心处 `offset_error_mm` 绝对值均 ≤ 3 mm、精修前后 `inlier_ratio` 均 ≥ 40% 才可能放行。内点率分母是全 ROI 有效点 `roi_points`，含标定范围外的遮挡，`fit_points` 只统计范围内的点。多帧精修还要求 `effective_points` ≥ 30 且 ≥ 有效 ROI 点的 10%，防少量点主导平面。
   - **失败时**　`failed_checks` 的 `normal` 或 `offset` 提示检查机位和桌面，`inlier_ratio`、`effective_points` 提示检查遮挡、光照和纹理，`initial_` 前缀表示初始拟合已超限。清空桌面、移开线材，保持支架和照明稳定。若仍超限，停止运动测试，做棋盘格水平复检或重标。不要反复启动直到偶然通过。
   - **牢记自检盲区**：桌面是无限平面，**如果你不小心把支架/底座沿桌面平移或面内旋转了，裸桌自检依然会通过**！所以每次上机先用肉眼核对桌面物理定位标记，确认支架和底座没挪位。

程序正常退出或启动异常时，`close()` 都会在停流前尝试重新启用三项 AE/AWB。

<a id="table-only"></a>

**摆框后法向超限**　12 月 23 日的[同窗对照](Task2视觉伺服与深度感知规划.md#table-edges)中，薄框附近有深度稳定但偏离桌面的点，会拉偏精修法向。新版对高反差边缘和邻点降权，仍以全 ROI 有效点计算内点率。若出现 `failed_checks=('normal',)`，保留当次启动文件，对照初始和最终角度、内点率，再按下面步骤分别检查空桌和摆框。初始角度合格不能代替最终检查。旧存档用新版重放会重新计算权重，原判据结果查当次 `run.log`。

**单独复测裸桌**　复核蓝色底座、相机支架和桌面定位标记。相机接入 WSL 后，退出其他占用相机的程序，保持照明稳定。以下两条命令都只开 Gemini，不连接从臂或腕部相机。

1. 清空工作区，运行 `scripts/task2-so101-save check --plane-only`。只检查启动平面，无需绿块，不生成方块叠加图。建议独立开流 5 次，保留每次结果。若任何一次失败，先看失败项与采样，避免只保留通过的轮次。
2. 在工作区内按任务摆回蓝块、绿块及边框，再独立运行 `scripts/task2-so101-save check` 5 次。分别核对每轮 `bare_table_check.passed` 和 `green_height_ok`。前者通过但后者失败时查 `green_check.png` 的位置、颜色和遮挡，不能归为裸桌失败。若移动或重新夹紧过支架或底座，须先用棋盘格复检水平定位。两类检查通过也不能单独作为运动许可。

`task2-so101-save` 正常实机入口在采满窗口后、拟合前将稀疏输入写到本轮目录的 `startup_plane.npz`，包括拟合超限或点数不足的轮次。预热或同步取流失败、离线预检以及跳过自检时无此文件。直接使用 Python 入口可通过 `--save-plane 新文件.npz` 指定路径，不覆盖已有文件。若只读或写盘失败，查路径和磁盘空间。

**离线重放**　用实际文件路径替换下方第一条命令的目录。第二条按采样时间对照 12 月 20 日两批历史数据，追加 `--stride 1` 可做滑窗检查。每个来源输出一行 JSON，任何窗口不通过或输入无效时退出码非零。

```bash
.venv-arm/bin/python -m task2_visual_servoing.scripts.replay_bare_table /mnt/e/kaola-winter/task2-so101-runs/run-YYYYMMDD-HHMMSS-XXXXXX/startup_plane.npz
.venv-arm/bin/python -m task2_visual_servoing.scripts.replay_bare_table outputs/task2-so101-runs/run-20261220-03{1653,2023}*/gemini
```

启动文件携带当次参考面和深度范围。历史同步帧目录使用当前封板的对应分辨率内参和当前窗口长度，只用于同机位复算。两种输入都已经过视差校正。MP4 画面和热图不含可直接重放的深度。

2026-12-18 实机确认，AE/AWB 开启时，固件手动寄存器仍读出上电默认值 `156 / 16 / 15600 / 16 / 4600`（依次为彩色曝光、彩色增益、深度曝光、深度增益、彩色白平衡），帧元数据也未提供自动收敛值。关闭 AE 会立即切回默认手动曝光，亮光下灰度从 `141.5` 降至 `126.9`。2026-12-11 的 `bare_table_blue_exp156` 在手动 `exp=156/gain=16` 下蓝块灰度为 `53`、深度塌陷 `-6~-7.5 mm`，裸桌自检失败（内点率 `0.187`）。开启 AE 后，`bare_table_blue_ae` 自检通过（内点率 `0.498`），灰度回升至 `136`，两档测高误差为 `-0.33 mm`（`1280×800`）和 `-0.94 mm`（`848×530`）。

### 3.2 为什么被动双目这么挑“曝光”和“表面纹理”？

- **物理原理（一句话版）**：Gemini 305 是**被动 RGB 双目**（左右两颗彩色镜头看同一个物体，通过找相同纹理的水平像素错位——**视差 \(d\)**——按 \(Z = \frac{f \cdot B}{d}\) 算深度）。它没有红外激光散斑投射器。
- **历史复现条件**　纯色无纹理蓝块在 `848×530` 下曾出现约 `−3 至 −7 mm` 塌陷。手动欠曝是另一组故障条件。两者用于压力测试，不能据此设置当前正常场景的默认偏差。
- **已改善的实测结果**　2026-12-11 重固机位、铅笔纹理蓝块、正常自动曝光和分档校正下，测高误差为 `−0.33 mm`（1280×800）和 `−0.94 mm`（848×530），后者该次 30 帧顶面测区无空洞。2026-12-18 确认全程保持 AE/AWB。2026-12-19 限制平面拟合深度范围后，独立重启只读自检 5/5 通过。上述结果分别对应顶面测高与启动自检，不外推到所有光照、轮廓边缘和遮挡场景。
- **仍需保留的保护**　维持 `Default + SW_TD1`、分档校正、有效深度筛选、顶面内缩与遮挡拒绝。边缘飞点、空洞和 D2C 残差可单独测试。缺少新测量时，不把它们列为当前已确认故障，也不把腕部测速尖峰归因于 Gemini 对齐。
- **视差零点校正 \(c\)**：双目系统误差在视差域是一个常数偏移，所以反投影前必须逐像素执行：
  $$
  z_{\text{true}} = \frac{1}{\frac{1}{z_{\text{meas}}} + c}
  $$
  其中 `848×530` 和 `1280×800` 的 `c` 不同（代码按 `task2.json` 的 `profile` 自动从封板 JSON 里读取，绝对不能混用）。

### 3.3 45° 斜拍顶面为什么容易产生 `+X` 偏移？代码怎么治的？

Gemini 305 从前上方 ~45° 斜看 `40×40×40 mm` 蓝块时，镜头里同时能看到**顶面**和**朝向镜头的近侧立面（`+X` 侧）**。如果简单拿蓝色掩膜的 2D 质心反投影，中心必然往立面方向偏 `+2 ~ +4 mm`。

[detect_blue_cube_from_rgbd](../task2_visual_servoing/perception/gemini305_rgbd.py#L247-L388) 用了一套 6 步组合拳来治它（并防蓝色机械臂自身抢锁）：
1. **张爪 FK 自臂遮挡剔除（2026-12-19 新增）**：M2.1 期间 `SO101ServoBus` 每次 `motor_snapshot()` 自动向 `Gemini305Stream` 推送 5 轴实测角，`project_robot_exclusion_mask` 按张爪包络（`moving_jaw_open_mm`，保留两指间蓝块视野）在当前与曝光延迟双时刻投影剔除同色蓝色机械臂/夹爪像素；位姿反馈过期或断档时自动失效缓存（防旧帧复活）；
2. **高饱和度掩膜（`min_saturation = 165`）+ 3D 棱柱 ROI 裁剪**：防冷光灯下深色桌面泛蓝，并切掉视野右侧的灰色主臂和鼠标手；
3. **微闭运算 + 向内腐蚀 `erode_px = 3`**：闭运算把铅笔涂痕造成的微小掩膜裂纹粘合，向内腐蚀剥掉方块边缘容易出飞点的深度边界像素（轮廓填充后再次按 `ignore_mask` 扣空）；
4. **3D 点云再按 `workspace_xy_mm`、`Z ∈ [table_z + 10 mm, max_cube_top_z_mm(115 mm)]` 硬裁切**，并剔除顶面薄层实际 XY `ptp` 超过 `max_cube_footprint_mm(85 mm)` 的非方块轮廓；
5. **取 `top_percentile = 75%` 作为顶面高度 `top`**，再只截取 `[top - 3 mm, top + 4 mm]` 这一层极薄的顶面切片（把立面点彻底切掉）；
6. 对薄片 XY 取 `[5%, 95%]` 分位数的中点抗飞点；当轮廓单侧贴靠机器人遮罩时按对侧可见边与标称边长锚定中心防漂移，若出现四周包围、双侧夹逼、斜向/旋转截断或遮挡边缺深度导致无法可靠锚定，则直接返回 `None` 宁缺毋滥。

### 3.4 腕部跟踪器（`WristBlueTracker`）怎样处理夹指遮挡和历史观测

调试腕部视觉时，优先检查 [wrist_tracker.py](../task2_visual_servoing/perception/wrist_tracker.py) 的以下三处。

1. **`exclude_polygons` 屏蔽区**　配置用多边形排除画面两侧的蓝色夹指。当蓝块轮廓碰到屏蔽区边界（`touches_gripper`），腕部初检的面积比门槛从 `0.78` 提高到 `0.91`。低于门槛时尝试 Gemini 补检，补检失败才保留 `partial_occlusion = True`（十字变橙），防止残缺轮廓的质心把夹爪带偏。
2. **先反投影到水平顶面，再求质心和朝向**：斜着看正方形，透视投影下是个梯形，直接算 2D 质心会偏移、2D `minAreaRect` 角度也会歪。代码把去畸变轮廓射线全部打到 `Z = z_top_mm` 水平面上，还原成真实正方形后再求中心和 `base_yaw`。
3. **分清前馈与推块保护**　`_measure_velocity()` 在归一化图像平面扣除估计的相机自运动并滤波，用于跟踪前馈。推块保护单独使用相邻完整帧的基座系 XY 位移除以接收时间差。时间错位会影响反投影，短间隔又会放大定位抖动。调前馈滤波参数不能直接消除保护测速尖峰。

**蓝色夹爪挡住蓝块，会判丢失吗？**　腕部通过固定屏蔽区排除张开的蓝色夹指。看 `motion.jsonl` 的 `descent` 记录，`wrist_touches_gripper` 表示轮廓碰到屏蔽区，不能单凭它确认物理遮挡。`wrist_rectified_area_ratio` 是反投影到顶面后的轮廓面积除以标称顶面面积，约等于可见比例。其他几何检查也要通过。

| 腕部观测 | 悬停跟踪 `IBVS_TRACK` | 缓降 `IBVS_DESCENT` |
| --- | --- | --- |
| 贴边但顶面面积比 ≥ 0.91，其他检查通过 | 正常跟踪 | 仍须满足测速、对准和两路移位检查 |
| 夹指挡住部分方块或 YOLO 漏检，Gemini 引导下找回可靠轮廓 | 用本帧拟合的中心和偏航跟踪 | 通过原有测速、移位、对准和写前检查后可继续下降 |
| 局部轮廓仍在，补充拟合失败 | 标记 `occluded`，位置增益乘 0.35，关闭目标运动前馈，不允许进入缓降 | 以 `wrist target partially occluded` 中断，按高度保持或回抬 |
| 腕部无可用轮廓，Gemini 仍能定位 | 暂停，达到 250 ms 后尝试外置重定位 | 距上次有效腕部测速最多保持 250 ms，期间不推进，超时回退 |
| 两路都无法定位 | 保持，持续 250 ms 进入丢失恢复 | 立即中断 |

**Gemini 怎样补足腕部识别**　[腕部跟踪器](../task2_visual_servoing/perception/wrist_tracker.py) 先跑原来的腕部识别，成功就直接采用。只有失败或局部遮挡才调用 `_recover_rgbd()`。它把 Gemini 彩色分割和校正深度联合测出的 3D 位置投影到腕部图像，在附近重新找蓝色轮廓。把轮廓投到顶面，按 40 mm 正方形拟合中心与偏航，再从预测图形扣掉夹指屏蔽区，计算可见部分和实际蓝色像素的交并比（IoU）。最终位置取自腕部本帧实测轮廓，避免外置定位噪声直接进入测速。

**补充识别参数**　`wrist_tracker.rgbd_recovery` 只影响补充路径。两路帧时间差至多 120 ms，中心相差至多 20 mm。RGB 补检须匹配本轮顶高，历史 RGB-D 路径要求顶高差至多 8 mm。触及夹指屏蔽区时，顶面剩余面积比至少 0.55，可见 IoU 至少 0.86。未碰到夹指时面积比至少 0.91。20 mm 是半个块宽，只用来关联两相机看到的目标，原来的推块门限仍是相对各自起点 7.5 mm。缓降时若没有腕部轮廓，只有 Gemini 帧龄不超过 130 ms、未超移位门限、TCP 高度和横向位置正常，才允许短时保持。Gemini 新帧不能给腕部测速续期。

**查看补回帧数**　双 RGB 的补检记录为 `event=rgb_recovery` 和 `wrist_gate=gemini_rgb`。旧 RGB-D 路径保留 `rgbd_recovery` 和 `gemini_rgbd`。可用 `grep -Ec '"event":"rgbd?_recovery"' <本轮目录>/motion.jsonl` 统计。结合两路位置、时间差、可见 IoU 与腕部失败原因复核，恢复次数本身不能说明正确率。

外置 Gemini 独立检查张爪遮罩和目标移位。进入 `FINAL_GRASP` 后，正式入口按第 2.4 节使用 Gemini 和实测 TCP 通道守卫，允许腕部看不清蓝块。

**历史数据的使用**　`_match_center()` 保留最近 250 ms 内最多 8 帧完整位置。连续跟踪用最近一帧，断续后有至少 3 帧时取最近 3 帧坐标中值，重投影到当前腕部画面帮助选择候选。旧位置无法独立生成新观测，重建锁时仍须通过工作区和轮廓检查。启用 YOLO 时需要重新命中语义门控或由 Gemini 引导拟合成功。`wrist_gate` 记录定位来源，`wrist_confidence` 仅在有 YOLO 掩膜覆盖中心时记录分数。

**速度与前馈**　`invalidate_velocity()` 终止两帧差分。遮挡、无候选、间隔超过 150 ms 或写前取消后，首张合格图像只提供位置，下一张连续合格图像才恢复测速。`wrist_velocity_status` 中 `warmup_after_occluded` 表示遮挡后等待第二帧，`warmup_after_write_canceled` 表示写前冻结后等待第二帧，`valid` 表示已恢复。内部滤波速度按 `exp(-Δt / 0.085 s)` 衰减，测速失效时输出前馈为零。恢复时仅保留与新测速同向且不超过新测速的分量，避免停下或反向后沿旧方向追赶。完整位置超时、时钟异常和平滑移动或抓取结束时调用 `reset()` 重新建锁。关节控制器的预紧及重力补偿独立管理。

---

## 第 4 章（详讲）：SO-ARM101 机械特性、舵机总线与 6 道安全护栏

### 4.1 单侧活动指非对称夹爪：分清“视觉偏”还是“推块偏”

这是 SO-101 实机抓取最容易误判的地方（已在 Task 1 的 [抓取居中与精校实测交接文档.md](抓取居中与精校实测交接文档.md) 里彻底验证过）：
- **结构特点**：SO-101 **固定指完全不动，只有活动指绕铰链张合**。
- **物理后果**：
  - 张爪到 `open_tick = 2150` 时，两指内面几何中点比闭爪持物中心偏向活动指侧。2026-12-18 完成 **P1-1（20 姿 M2+6DoF 桌面调平运动学 + F2/F3 重力柔度 `k_flex=[2.70, 0.96] deg/(N·m)`，独立 3D RMSE `1.36 mm`）** 与 **P1-2（多姿态 `roll-sweep` + 3 轮 `open-gap` 全程录像标定）** 后，已将 Task 1 与 Task 2 统一更新为 **`tcp_offset_mm = [-21.26, 0.0, -1.50]`**（消除旧 `[-15.13, +3.50, +1.71]` 的 `X` 偏移 `+5 mm` 与 `Y` 主动偏心 `+3.5 mm`）以及 **`open_tcp_offset_delta_mm = [-3.75, 0.0, 0.0]`**（3 轮 0°/90° 实测闭爪净推距仅 `[+0.47, +0.39] mm`、偏航变化 `<= 0.7°`）；
  - 因活动指为**单铰链摆动式**（非平行导轨），夹紧 40 mm 硬方块时活动指仍张开约 `15°–20°`，闭合瞬间会对活动指侧施加向内且略向上的楔形分力，使方块活动指一侧轻微离桌约 `2–4 mm`（M2.2 触地阶段已通过 `estimate_tilt=True` 实测法向倾角补偿）；
  - **绝不用闭爪瞬间的编码器位置去反推修改 `T_base_ext` 或 `T_tool_cam`**！

### 4.2 重力静差前馈（`gravity_feedforward_ticks`）与到位编码器软积分微补（2026-12-18 P0 升级）

STS3215 是位置控制舵机，没有力矩前馈环，靠自身 PID 扛重力时会有几个 tick 的稳态下垂（1 tick ≈ `0.088°`，在 250 mm 臂长上 10 tick 就是 ~3.8 mm 偏差）：
- **下行（`down`）** 与 **上行（`up`）** 方向不同，静摩擦力方向相反，所以分别标定了两套前馈：`down = [3, 5, 3, 8, -2]`、`up = [1, 35, 28, -2, -3]`（注意 `F1` 竖直轴几乎不受重力，`down[0]` 已从历史偏大的 `6` 调小为 `3`）。
- **逐轴方向选型 + 双向编码器软积分微补（2026-12-18 已在 [servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 与 [follower.py](../src/kaola_arm/follower.py) 同步落地，离线单测已通过、待实机验证）**：2026-12-12 与 2026-12-18 两次 Gemini 305 同步录像实测发现，旧版按步骤名写死整条臂 `up/down` 会导致顺重力悬停过补 `+11~12 mm`、以及垫高/斜靠下探中 `F2` 或 `F3` 逆重力回拉欠补 `-6.5~-14 mm`。现已升级为：
  1. 对 `F2/F3` 各自按 `target - start` 位移方向（`|delta| > 0.25°`）独立选取 `up/down` 前馈；
  2. 插值到位稳定后，若真实编码器与物理目标偏差仍 `> 0.25°`（精调）或 `> 0.5°`（快速过渡），执行限幅双向软积分微补（受总补偿限幅、单步步长、净空/碰撞守卫与写前取消检查约束；Task 1 原地闭爪/松爪步自动沿用上一停稳步的精确 F1–F5 刻度，避免开合期间抖动或塌陷）；
  3. 遇到在容差内持续抖动（连续 8 帧未稳）或窄量化窗口无法再微调时自动回落常规到位判定，杜绝假超时。
- **2026-12-19 Task 1 实机验收与二次微抬修复（`run-20261219-010046-eHUjhC` + Gemini 305 `rec-20261219-005950`）**：落地 P1-1（Option A）与 P1-2 后首次 Task 1 全流程实机验证通过——腕部两视角与悬停精修偏差压缩至 `1.00 mm`、下探零碰触（`[+0.01, -0.21, -0.01] mm`）、闭爪推偏 `2.9 mm`、工具系居中偏差 `0.5–2.6 mm`、橙框落点偏心 `6.28 mm`（自报 `6.6 mm`）。同步排查 `motion.jsonl` 发现非显式方向路点（如 `第二观察位`）因跳过前馈而在 `settling` 阶段补拉 `+14.19 mm`，且微补 `25 ms` 节拍短于 STS3215 静摩擦起动延迟（`~60–100 ms`）导致 `悬停/抬离/撤离/恢复` 出现 `+3.0–4.4 mm` 二次微抬与 `+2–3 mm` 过冲（接触段无误抬）。已在 [follower.py](../src/kaola_arm/follower.py) 落地两项改进：① 未指定 `direction` 的路点按目标姿态 F2/F3 静态重力力矩比例（`tau / [0.445, 0.352] N·m` 截断至 `[0, 1]`）自动施加逐轴前馈（后倾观察位自动降为 `0` 防反向过补）；② 软积分微补增加 `trim_cooldown_s = 0.10 s` 冷静期、连续 `2` 帧停稳门槛，并将默认 `trim_gain` / `trim_max_step_deg` 收敛至 `0.45` / `0.40°`（122/122 Task 1 离线单测通过，待下轮实机复验平滑度）。
- **2026-12-19 复测与远工位带载抬升防抖/柔刹修复（`run-20261219-012334-uDuCSU` + Gemini 305 `rec-20261219-012210`）**：上轮修复已将 `第二观察位` 二次微抬从 `+14.19 mm` 压至 `+0.74 mm`（零过冲）、`粉色框上方悬停` 压至 `+0.37 mm`（零过冲）；但当蓝块位于较远工位（`r = 323 mm`、`yaw ≈ 45°` 相对径向触发 `grasp.py` `25° → 12° → 12° → 25°` 俯角切换，`F2 = +33.5° → +12.6°` 满载大行程上抬）时，`垂直抬离粉色框` 在 `k=0` 丢掉闭爪遗留的 `-2.99°` 重力预紧且以 `fast_step_deg = 1.0°/tick`（`40°/s`）硬拉，导致追随误差达 `8.09° > 8.0°` 急停，随后 `hold_on_motion_error` 在 `Acceleration = 45` 下瞬时反抽引发剧烈甩臂（录像 `f=1098–1105`）。现已修复：① [motion.py](../src/kaola_arm/motion.py) 将 `pick_lift` / `place_up` 纳入 `FINE_WAYPOINTS`（`0.55°/tick = 22°/s` 慢速抬升，保留 `transit_settle_frames=2`）；② [local.json](../config/local.json) 将 `fast_step_deg` 下调至 `0.75`（`30°/s ≈ 0.52 rad/s`）、`acceleration` 下调至 `25`；③ [follower.py](../src/kaola_arm/follower.py) `move()` 连续动作从 `prev_record[1]` 续接插值避免丢预紧，`hold_on_motion_error` 先降五轴 `Acceleration = 12` 柔刹再写保持位（`181 + 5` 离线单测通过；同日 `run-20261219-014443-X7TMnQ` + Gemini 305 `rec-20261219-014300` 1,706 帧实机复测在同等远工位 `ΔF2 = -22.0°` 工况下全程无抖动一次通过：`垂直抬离粉色框` 首帧零下坠、`max|G-J| = 6.24° < 8°`、终值 `|dTCP| = 0.39 mm`，全流程 16 段 `max|ddJ| ≤ 0.35°/tick²`、`第二观察位` 二次微抬 `+0.59 mm` 零过冲，橙框落点偏心 `7.8 mm`）。
- **2026-12-19 Task 2 同步加固与双任务舵机健康毛刺复读确认**：① 已将同等防抖/柔刹/预紧续接/冷静期升级完整同步至 [task2.json](../task2_visual_servoing/config/task2.json)（`fast_step_deg = 0.75`、`acceleration = 25`）、[servo_bus.py](../task2_visual_servoing/core/servo_bus.py)（`_last_settled_goal` 跨步与闭爪重力预紧续接、`_freeze_after_error` `Acceleration = 12` 柔刹与下次正常运动自动恢复、`settling` `100 ms` 静摩擦冷静期 + 2 帧停稳 + `trim_gain = 0.45` / `0.40°` 单步限幅 + `2.5 s` 超时）与 [run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py)（`FINAL_GRASP` 垂直抬升与 M2.2 带载转运/爬升统一 `fine=True`）；② Task 1 [follower.py](../src/kaola_arm/follower.py) 与 Task 2 [servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 的 `check_servo_health` 均已加入单帧串口遥测毛刺（如单次 `62°C`）即时同电机复读 1 次确认，仅连续两次越限才报错（Task 2 `126/126` 单测 + `--dry-run` 预检通过，Task 1 `192+5` 单测通过）。
- **2026-12-19 Task 2 首次实机联调日志排查与全栈控制/取流修复（`run-20261219-020322-HW0aCf` 与 `run-20261219-020339-kTG50y`）**：
  - **两项实机故障根因**：① `020322` 在 Gemini 裸桌自检通过后紧接启动腕部 `ffmpeg.exe dshow` 管道，冷启动首帧超过默认 `1.0 s` 超时并被 `stderr=DEVNULL` 屏蔽诊断信息；② `020339` 进入 `ACQUIRE_HOVER`（`home → 蓝块悬停`，`Δq ≈ 58°`）约 `1–2.5 s` 后报 `Smooth move goal diverged from feedback by more than 4.5°`——对照同硬件同参 Task 1 `run-20261219-014443-X7TMnQ` 实机 `motion.jsonl`，正常大行程平滑运动滞后达 `4.92–7.47°`（Task 1 分离为 `8.0°` 跟踪限与 `9.0°` 相对目标限），而 Task 2 用单一 `4.5°` 同时卡未下发 `intended`、`_quantized_goal`（致滞后 `> 2.5°` 时静默丢前馈）及预紧容差；同时代码审计定位出流式闭环 `send_stream_goal` / `pbvs_controller` 在真机静差下会因 `|actual - prev| > 2 * limit`（`0.60–0.74°`）崩溃，以及跨模式（`STREAM ↔ SMOOTH_MOVE`）丢失上一条已写 `Goal_Position` 的跳步隐患。
  - **已落地修复（`148/148` 离线单测、`--dry-run`、IBVS 4 场景及 PBVS 3 个量化生产仿真全过，待实机复测）**：① [servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 与 [pbvs_controller.py](../task2_visual_servoing/control/pbvs_controller.py) 解耦 `SMOOTH_TRACKING_LIMIT_DEG = 8.0`、`SMOOTH_RELATIVE_LIMIT_DEG = 9.0`、`PRELOAD_GOAL_TOL_DEG = 3.5` 与 `STREAM_FEEDBACK_LIMIT_DEG = 4.5`；平滑插值改为比对上一步已发 `sent`、按五次 S 曲线进度平滑渐入前馈、统一 `next_tick += dt` 节拍锚定，并新增 `z_dir="auto"` 力矩比例前馈（仅用于 `M2.1 SMOOTH_MOVE` 与 `M2.2 return_home`，不扰动盲区下探与 M2.2 转运/触地）；双向补齐 `STREAM ↔ SMOOTH_MOVE` 连续限步衔接与初始读取异常 `Acceleration=12` 柔刹冻结，并仅在 `sync_write` 成功后切换指令参考；② [wrist_stream.py](../task2_visual_servoing/core/wrist_stream.py) 增加精确满帧读取、有界 `ffmpeg` `stderr` 诊断线程与超时详情，[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 首帧预热放宽至 `5.0 s`（后续 `2.0 s`）并在进入 M2.2 前关闭腕部相机流；③ 外置目标驱动的 `cancel_hover` / `cancel_plunge` 跳过冗余腕部解码与阻塞、移除流式写前二次 `live.poll()`、叠加图改单槽后台异步写盘并支持可重试 `close()`；④ 全链路补齐关节级报错与去重 `HOLD` 日志，新增 `--motion-log JSONL` 并由 [task2-so101-save](../scripts/task2-so101-save) 实机自动落盘 `motion.jsonl`。
- **2026-12-19 Task 1 → Task 2 遗漏修复全量代码审计与同步补齐**：对照 Task 1（`src/kaola_arm/` 与 `config/local.json`）逐项核查 Task 2 独立基线，确认 P1-1/P1-2 运动学、外参与关节限位已 100% 数值一致（`< 5e-12 mm`），同时定位并修复 6 处 Task 1 已落地但尚未同步到 Task 2 的控制与安全缺口：① [task2.json](../task2_visual_servoing/config/task2.json) 与 [loader.py](../task2_visual_servoing/config/loader.py) 将 `gravity_feedforward_limit_deg` 由 `2.0°`（校验上限 `3.0°`）提升至与 Task 1 `trim_total_limit_deg` 和 `PRELOAD_GOAL_TOL_DEG` 一致的 **`3.5°`**，消除对实测 `up` 前馈（`F2 = 35 tick ≈ 3.08°`、`F3 = 28 tick ≈ 2.46°`）的静默截断及远工位 ~`3.0°` 带载下垂微补封顶超时风险；② [servo_bus.py](../task2_visual_servoing/core/servo_bus.py) `minimum_jerk_samples` 计入 `extra_arm_delta`（`nominal_ff`），避免完整 `3.08°` 前馈在短/中程 S 曲线中段被单步上限截断；③ `move_smooth_to` 补齐 Task 1 的**原地开合爪预紧锁持**（`in_place_gripper`），`M2.2 open_gripper` 期间锁死五轴于触地预紧指令并跳过臂轴微补，防止开爪时把重力预紧插值回落到下垂实测位砸向叠放方块或卸载回弹抖动；④ 沉降期静稳判定与 Task 1 对齐至 `<= 0.20°`（容忍 2-tick 静态噪声）、等待夹爪到位后再微补，并按 `active_mask` 仅约束活跃微补轴，防止非活跃轴被 `trim_bounds` 误夹；⑤ `SO101ServoBus` 新增 `soft_brake()`，[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) `_LiveArm.cleanup()` 在 `Ctrl+C`/`SIGTERM`/流式异常退出冻结前统一先降 `Acceleration = 12` 柔刹；⑥ `configure_servo_mode` 对**未上力矩**电机补齐 Task 1 的 `Return_Delay_Time = 0`、`Maximum_Acceleration`、PID（`16/0/32`）及夹爪保护寄存器（`500/250/25`），已上力矩轴仍严格不改写 EPROM。离线回归：`154/154` 单测、`--dry-run`、IBVS 4 场景及 PBVS 3 个量化生产仿真全部通过，待受监护实机复测。
- **在 IBVS 跟踪态**，视觉闭环本身就会把重力静差自动“拉回零”（这是闭环相对开环最大的威力）；重力前馈与软积分微补主要在 **Task 1 开环抓放** 与 **Task 2 平滑过渡段（`SMOOTH_MOVE`）和 `FINAL_GRASP` 垂直抬升** 阶段大幅压缩编码器到位误差。

### 4.3 读懂代码里的 6 道硬安全护栏（报错翻译表）

[servo_bus.py](../task2_visual_servoing/core/servo_bus.py) 和 [kinematics.py](../task2_visual_servoing/core/kinematics.py) 写死了 6 道保护，**触发运动中护栏时会立即尝试保力矩冻结在当前姿态并回读核验 `Goal_Position`（绝不主动掉电砸桌）；若总线通信中断或冻结回读与目标不匹配，程序会立即抛出不可恢复的 `RuntimeError` 强制退出循环；启动阶段的模式/漂移校验失败会直接保力矩安全断开串口（若顺序上力矩中途失败则会明示已上力矩轴并保留力矩防砸桌，需先人工托稳再处理）**。遇到报错直接查下表：

| 终端报错关键词 | 触发了哪道护栏？ | 现场最常见原因与处理 |
| :--- | :--- | :--- |
| `EEPROM calibration does not match` | **护栏 1：EEPROM 与本地校准核对** | 接错了臂/重刷过零位。禁止强行跳过，先核对校准文件。 |
| `Joint step ... exceeds ...` / `diverged from feedback by more than 8°` / `step limits do not overlap` | **护栏 2：单步步长 & 跟踪偏差限幅** | 目标跳变太大，或某轴卡滞/负载过大跟不上指令（平滑运动跟踪限 `8.0°` / 相对限 `9.0°`，流式伺服跟随滞后限 `4.5°`）。报错现已附带关节名、实测/指令角、步号与耗时，结合 `motion.jsonl` 检查是否撞物或负载异常。 |
| `Wrist roll is outside its cable-safe range` | **护栏 3：F5 相机线缆防缠绕限位** | `F5` 超出 `[-150°, -25°]`。手动把腕部摆回安全角度再启动。 |
| `... is below table clearance` / `physical envelope is below table clearance` | **护栏 4：桌面净空 & 3D 物理包络防撞** | 连杆、TCP、夹爪扫掠面或相机外壳 (`table_clearance_envelope.npz`) 算出来低于 `table_z(-2.4) + 3.0 = +0.6 mm`。检查 `z_top_mm` 是否测矮了或 `grasp_depth_mm` 设太深。 |
| `TCP is outside the calibrated workspace` | **护栏 5：工作区多边形边界** | `open_tcp` 或 `closed_tcp` 越出 `X∈[160, 390], Y∈[-220, 220]`。把蓝块往工作区中央挪一点。 |
| `reports status ..., temperature ...°C` / `load ... exceeds the arm limit` | **护栏 6：0.75 s 周期舵机健康巡检** | 某关节温度 `>= 55°C`、硬件状态码非 0、或臂关节负载 `>= 550`（撞东西/堵转）。立即查机械干涉并让舵机降温。 |

---

## 第 5 章（详讲）：M2.2 绿块 40×40 四边对齐叠放（PBVS）与全流程联调

对应代码：[cube_model_rgbd.py](../task2_visual_servoing/perception/cube_model_rgbd.py)、[pbvs_controller.py](../task2_visual_servoing/control/pbvs_controller.py)、[m22_state_machine.py](../task2_visual_servoing/control/m22_state_machine.py)、[run_task2_pick_stack.py](../task2_visual_servoing/scripts/run_task2_pick_stack.py) 与 [check_green_cube_rgbd.py](../task2_visual_servoing/scripts/check_green_cube_rgbd.py)。

### 5.1 为什么用“标定模型 3D 联合拟合 + Look-at-Both PBVS”而不是神经网络？

1. **下半场必须换外置 Gemini 305 主导**：抓起 40 mm 蓝块后，腕部画面被爪内蓝块遮死，必须由前上方斜俯视的 Gemini 305 主导 3D 视觉伺服。
2. **目标定版与色相隔离**：目标块为橙框内**静止平放于桌面、带铅笔涂痕的 `40×40×40 mm` 绿色方块**（顶面约 `37.6 mm`，无其他颜色干扰），四边对齐指标为**中心误差 `≤ 2–3 mm`、90° 对称偏航 `≤ 2°`**。配置中严格分离色相：`green_hsv H∈[50, 91], S≥110` 与 `blue_hsv H∈[94, 125], S≥165` 零重叠。
3. **无神经网络的 Model-Based RGB-D 几何拟合**：因为方块边长（`40 mm`）和 Gemini 305 标定精度（`0.284 px` / `0.73–0.94 mm`）均精确已知，代码先用视差校正深度反投影定位，再将标准 3D 立方体投影凸包与去畸变可见边界的**双向 SDF 距离**以及**深度表面残差**联合优化求解 `(x, y, yaw)`（触地阶段开启 6-DoF `estimate_tilt=True` 实测持物法向倾角）。实测 CPU 单帧仅 `~17–26 ms`，闭环仿真中心误差 `0.04–0.43 mm`、偏航 `0.02°–0.29°`，远超神经网络在无标注小目标上的工程性价比与确定性。
4. **FK 蓝色夹爪剔除 + Look-at-Both 双目标作差**：SO-101 蓝色夹爪与蓝块颜色几乎相同；代码按当前关节角正运动学投影夹爪/连杆生成 `robot_mask` 遮罩，保留两指间与下方的可见蓝面，同时追踪爪内蓝块底面与桌面绿块顶面，把工具系闭爪滑移/柔度偏移（3–5 mm）在线滤波吸收，并通过 $\Delta \mathbf{p} = \mathbf{p}_{\text{green\_top}} - \mathbf{p}_{\text{blue\_bottom}}$ 直接抵消外参平移残差。
5. **5-DoF 抓取与叠放衔接**　跟踪与缓降以 25° 为目标。联动下探从实测俯角开始，优先 0°–5°，配置允许回退到 10°、15°、20°、25°。核对 `pick_plunge.tilt_deg` 和低位外置可见性。叠放另按持物几何选择悬停和触地俯角，不得用抓取选角代替触地姿态守卫。

### 5.2 M2.2 七态状态机与核心安全机制

`M22StateMachine` 包含 7 个状态：`LOCK_GREEN_TARGET → TRACK_HOVER → GUARDED_DESCENT → RELEASE_AND_RETREAT → RETREAT_HOVER / DONE / ABORTED`。
- **全分辨率 3 态深度人手/空洞守卫（含已知物理盲区）**：`detect_hand_intrusion_rgbd` 在工作区 ROI 内以**全分辨率**对异常高出目标与无效深度空洞执行连通域检测，输出 `clear` / `intrusion` / `unknown`（深度突然出现大片空洞也视为 `unknown` 立即暂停/回抬，绝不盲走）。注意其固有光学盲区：绿块顶面上方 `22 mm` 以内的极低位空间，以及 FK 投影剔除的机械臂/夹爪自身阴影区。
- **确认开爪边界 + 空爪垂直抽离 + 自动回 `home_deg`**：触地阶段每帧复核实测持物姿态与倾角；开爪后必须同时确认**发出了开爪写入**且**夹爪实测 tick 越过 `holding_tick_range[1]`（`1830`）**，才允许切入空爪垂直抽离通道抬过 80 mm 叠放顶面，再安全回到 `home_deg`。若开爪在确认释放后被中断，恢复时会重新读取释放后的实时姿态原地续开并改用空爪 `extraction_guard`，避免回压旧姿态或被带载净空误拦。
- **流式重力保持、遮挡兼容与异常链留痕（2026-12-19 离线审计加固）**：① M2.2 `TRACK_HOVER` / `GUARDED_DESCENT` 现已同步启用 `z_dir="hold"` 重力保持前馈并跨态保留 `_cmd_ref_q`（压低带载切入悬停掉高），`RETREAT_HOVER` 当时使用 `z_dir=None`（现见[回抬承重](#m22-support-stall)），在真机滞后导致量化通道报错时先冻结重置参考以转入分段爬升；② M2.1 抓起抬升（`M2.1 lift`）滑脱取消已纳入状态机重试流程，且闭爪/开爪锁定观测时效窗前会通过 `refresh_health_before_window()` 提前完成临期舵机健康巡检；③ `kinematics.py` 补全 P1-2 后固定指尖 FK 掩膜，`cube_model_rgbd.py` 在竖直缓降重度支架遮挡下按持物尺度归一化置信度并在 `0.22–0.30` 可见边占比区间仅放行高质拟合；④ `main()` 与 `motion.jsonl` 均保留完整异常与 `__context__/__cause__` 链，退出冻结二次通信失败不再掩盖原始根因。实机叠放前请确认绿块位于 `0°` 竖直可达区 `X ∈ [220, 260] mm`（`X ≥ 318 mm` 会触发 `> 8°` 法向倾角保护）。
- **写前观测时效保护（`before_write_cancel`）与量化限速**：无论是平滑轨迹还是 30 Hz 流式 PBVS，在真正调用 `sync_write("Goal_Position")` 前均再次核验观测是否过期，并将当前活跃 PBVS 速度上限（如缓降 `18°/s`）直接传入整数 tick 量化器，杜绝过期指令或超速跳步。
- **撤臂后同帧配对叠放验收**：回到 `home_deg` 后自动连拍 10 帧，同时校验两块同帧相对 XY/偏航/层高，以及遮挡绿块由未遮挡底边/侧面独立拟合出的高度与锁定目标的一致性（不再自动二次重抓）。

### 5.3 M2.2 与全流程分阶段实机开跑顺序

<a id="task2-run-log-path"></a>

`task2-so101-save` 启动时会打印本轮目录，默认保存到 `/mnt/e/kaola-winter/task2-so101-runs/`（Windows `E:\kaola-winter\task2-so101-runs`）。目录包含运行日志 `run.log`、运动遥测 `motion.jsonl`、启动桌面样本、叠加图、验收报告和按需保存的原帧。旧记录仍从仓库内的 `outputs/task2-so101-runs/` 访问，原有回放命令可继续使用。

常用入口为 `task2-so101-save dry-run`、`check`、`pick --track-only --show`、`pick`、`stack [--save-frames]` 和 `full [--show] [--save-frames]`。`full` 也可写成 `pick-stack` 或省略。

| 阶段 | 推荐命令（手边随时准备 `Ctrl+C`） | 本步只验证什么？ | 过关标准 |
| :--- | :--- | :--- | :--- |
| **Step A：离线体检** | `task2-so101-save dry-run`（或 `task2-so101-save full --dry-run`） | 完整 M2.1+M2.2 配置、竖直抓取、悬停/放置俯角、13 点撤离与回 Home（**不动机械臂**） | 输出 `离线预检通过 / Offline preflight passed. Grasp 0°, hover 15°, place 0°, return home (13 retreat points).`（`place` 在可达范围 `0°–5°` 内） |
| **Step B：绿块桌面只读体检** | `task2-so101-save check` | 橙框内静止铅笔涂痕绿块（及蓝块）的掩膜、3D 线框与顶高（**不动机械臂**） | 绿块线框四边贴合、顶高 `≈ 37.6 mm`、深度有效率与置信度稳定 |
| **Step C：M2.2 悬停跟踪（不放块）** | `task2-so101-save stack --track-only --show` | 先手动或用 `pick` 稳稳夹起蓝块后，仅测转运悬停、Look-at-Both 对齐与遮挡守卫（**不下降放块**） | 蓝/绿双线框贴合，灰色 FK 遮罩扣住蓝爪；`dXY < 2 mm`、`dYaw < 1.5°`；用**长柄惰性替代物（如纸板/泡沫棒，严禁通电时直接伸手入区）**切入工作区上方时，HUD 显示 `HAND` 并停住 |
| **Step D：M2.2 独立叠放与回 Home** | `task2-so101-save stack --save-frames` | 完整下半场：锁定绿块 → 悬停收敛 → 受保护缓降竖直 → 确认开爪 → 垂直抽离 → 回 `home_deg` → 验收（同时落盘 `gemini/*.npz`） | 叠放四边平行对齐，机械臂平稳回 `home_deg`，`report.json` 报告 `passed: true`、`xy_error_mm ≤ 3.0`、`yaw_error_deg ≤ 2.0` |
| **Step E：Task 2 全自动追抓叠放** | `task2-so101-save`（或 `task2-so101-save full --show --save-frames`） | 自动初始化 → M2.1 追抓蓝块 → 释放腕部/YOLO 并切回同步 RGB-D → M2.2 四边对齐叠放绿块 → 回 Home → 同帧验收全闭环（完整流程跳过 M2.1 抬升视觉复核） | 一次通过抓→叠→撤→回 Home→验收全流程，`report.json` 输出叠放验收结果 |

> **看懂 M2.2 Overlay 画面**：**绿色 3D 线框** = 拟合的目标绿块；**青色 3D 线框** = 拟合的爪内蓝块；**灰色细轮廓** = FK 投影剔除的蓝色夹爪/连杆区域；左上角 HUD 实时显示当前状态、`dXY`、`dYaw`、`dZ` 以及 `HAND` / `DEPTH UNKNOWN` 守卫告警。

---

## 第 6 章（工具箱）：真机排障速查表与高效反馈模板

### 6.1 真机“望闻问切”速查表（按现象查病因）

| # | 真机看到的现象 | 先看哪个证据？ | 最可能的根因（按概率排序） | 常见改进方向 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | **静止蓝块上方高频小幅抖动（嗡嗡颤）** | Overlay 黄点是否也在跳？ | ① 黄点跳：HSV 噪点/反光；② 黄点稳：`deadband_px` 小、`lambda_min` 大、`output_tau_s` 小 | 增大 `deadband_px`（如 `2.2 → 3.5`）或 `output_tau_s`（`0.025 → 0.04`） |
| 2 | **慢速拖块跟得慢，或停下后冲过头再晃回来（过冲）** | 录一小段手机视频 + 关掉前馈对比 | ① 过冲：`capture_latency_s` 偏小或 `lambda_max` 过大；② 跟得慢：`k_ff` 小或 `track_speed_deg_s` 顶满 | 先把 `k_ff=0` 看纯反馈是否过冲；校准 `capture_latency_s`；微调 `lambda_max` 与 `k_ff` |
| 3 | **绿十字和黄点一直差 10–30 px 不动了** | 终端是否报状态 / 是否靠近边缘 | ① 触发了 `boundary_braking`（工作区边缘）；② 到达 `wrist_roll_safe_deg` 或 `damping` 过大；③ 舵机死区摩擦 | 核对工作区坐标与 `F5` 角度；提高 `lambda_min` |
| 4 | **对得很准但死活不进入 `IBVS_DESCENT`** | Overlay 十字颜色（黄还是橙？） | 9 项静止条件之一未过（最常见：十字变橙触发 `partial_occlusion`、偏航 `> 3°`、或 `target_speed_mm_s` 抖动 `> 10`） | 让我输出 9 项条件的实时逐项布尔日志，一帧定位卡点 |
| 5 | **降到一半突然缩回悬停** | 终端打印的跳转 reason | 夹爪横漂、目标移位、遮挡或观测失效 | 按第 2.3 节对比 `descent` 中 TCP 与两路目标的轨迹 |
| 6 | **绿黄重合，但下探闭爪总偏固定指/活动指一侧** | 侧前方手机慢动作视频 | ① 下探前就偏：`open_tcp_offset_delta_mm` 或 `T_tool_cam`；② 闭爪后被推偏：夹爪推距正常但初始偏置不够 | 微调 `open_tcp_offset_delta_mm[0]`（1 mm 步进） |
| 7 | **下探浅了/深了（差 3–8 mm）** | 核对本轮 `pick_table` 与实际桌面、边长 | ① Gemini 深度塌陷（查纹理/曝光）；② `grasp_depth_mm` 需微调；③ `F2/F3` 下行重力静差 | 先跑只读工具 `check_green_cube_rgbd --save ...` 对比测高与卡尺实测值，立刻分清是深度问题还是机械问题 |
| 8 | **启动就报 `bare-table self-check failed`** | 终端打印的 `normal_error_deg` / `offset_error_mm` | ① 桌面上放了大物体挡住采样点；② 支架碰歪了；③ 桌面反光严重 | 清空工作区后用 [`task2-so101-save check --plane-only`](#table-only) 复测。若持续超限，停止运动测试，用棋盘格复核机位，必要时重标 |
| 9 | **Gemini 报 `No fresh Gemini cube estimate` 或 `Initial hover` 反复取消** | 核对[初始悬停等待](#acquire-wait)与目标可见度 | 移块遮角、目标偏移、光照或外置缺帧 | 运动期为单 RGB。比对 `gemini_frame_s`、`gemini_mm` 与同拍原图，分清无帧和有帧无定位，检查工作区及机器人遮罩 |
| 10 | **抓起后报 `holding False` 或抬升中途停下** | 终端 `Gripper tick ..., load ...` | `tick` 掉出 `[1804, 1830]`（滑脱/偏夹咬边角）或 `load < 35` | 核对实测读数：若抓稳了但 tick 略偏，微调 `holding_tick_range` |
| 11 | **M2.2 一直卡在 `LOCK_GREEN_TARGET` 或绿块线框飘** | 跑 `check_green_cube_rgbd` 看掩膜与高度 | 绿块反光/曝光偏暗、`green_hsv` 边缘偏青或无铅笔纹理导致深度空洞 | 先复查表面铅笔涂痕与室内冷光；根据 `check_green_cube_rgbd` 实测 HSV 微调 `green_hsv` / `green_min_saturation` |
| 12 | **M2.2 画面无人却频繁报 `HAND` 或 `DEPTH UNKNOWN` 暂停/回抬** | M2.2 Overlay 灰色 FK 掩膜与 HUD 文字 | ① `DEPTH UNKNOWN`：工作区某处桌面/反光造成大片 0 深度空洞；② `HAND`：夹爪/手臂投影略超出 FK 掩膜边缘 | 核对工作区是否清洁无反光物、检查裸桌机位有无平移；使用 `check_green_cube_rgbd --save ...` 检查深度有效率与 ROI（实机所有 M2.2 运动模式均强制开启深度防侵入守卫，禁止关闭） |
| 13 | **M2.2 触地前反复回抬 `Touchdown guard interrupted`** | 终端状态日志与 Overlay 青色蓝块线框 | 非柔顺模式下蓝块滑移、低位深度残差超标，或最终开爪复核的实测法向倾角 `> 18°` | 检查蓝块夹持是否歪斜、低位深度拟合是否可靠 |
| 14 | **叠放肉眼对齐但 `stack_report.json` 报 `passed: false`** | 查看 `stack_report.json` 的 `xy_error_mm / yaw_error_deg / height_delta_mm / paired_frames` | 绿块被蹭移超过容差、撤臂后绿块侧面深度不足、或叠放后层高偏差超限 | 对比 `locked_green` 与验收输出，确认放块瞬间未蹭歪绿块且撤臂已完全回到 `home_deg` 视野外 |

### 6.2 给我的“高质量调试反馈模板”（建议直接复制填空）

每次你在工位跑完测试、想让我帮你分析原因或改参数/改代码时，按下面 5 条发我，**能省去 80% 来回追问**：

```markdown
### 实机测试反馈
1. **运行模式与命令**：（例如：Step 2 `run_task2_pick_stack --pick-only --track-only`，或 Step D `--m22-only` / Step E 全流程）
2. **现场物理布置**：（蓝/绿块大概在桌面什么位置？蓝块是否平放？静止还是用长柄惰性工具缓慢移动？灯光/纹理有无变化？）
3. **终端关键输出**：（粘贴状态切换日志、报错信息、或 `Gripper tick / load` 数值）
4. **视觉与动作观察**：
   - Overlay 里黄/橙十字和绿十字的位置关系：（稳不稳？是否变橙？差大概多少像素/往哪偏？）
   - 机械臂真实动作现象：（抖动频率/过冲/卡在哪个状态/偏向固定指还是活动指/偏浅几毫米？）
5. **附件与我的目标**：（附 Overlay 截图或侧拍短视频/关键帧；希望下一步怎么改——例如“优先消抖”或“放宽进入下降的偏航门限”）
```

---

## 第 7 章（略写）：底层延伸理论与精选外部学习资料

以下底层理论不必在调试前逐行啃完，**用到哪块查哪块即可**。这里只给“为什么值得看”的导读，并附上精选的权威免费资料链接：

### 1. 视觉伺服经典理论（IBVS / PBVS / 交互矩阵）
- **工程直觉**：我们项目 M2.1（Eye-in-Hand IBVS）和 M2.2（Eye-to-Hand PBVS）分别对应视觉伺服的两大主流范式。如果你想彻底看懂交互矩阵 \(L_s\) 那 6 列是怎么推出来的，以及 IBVS 为什么会出现“相机后退/旋转耦合”问题，下面两篇是机器人学界公认最清晰的入门圣经（短小精悍、图非常清楚）：
  - **Chaumette & Hutchinson — *Visual Servo Control, Part I: Basic Approaches*（IEEE RAM 2006，IBVS 与 PBVS 基础）**：[Inria HAL 免费全文](https://inria.hal.science/inria-00350283)
  - **Chaumette & Hutchinson — *Visual Servo Control, Part II: Advanced Approaches*（IEEE RAM 2007，Eye-to-Hand 与混合视觉伺服）**：[Inria HAL 免费 PDF](https://inria.hal.science/inria-00350638/document)
  - **ViSP（Inria 官方视觉伺服开源库与图文教程）**：[ViSP Documentation & Tutorials](https://visp-doc.inria.fr/doxygen/visp-daily/index.html)（重点看 `IBVS` 和 `PBVS` 仿真示例图，直观感受两种伺服在图像空间和 3D 空间里的轨迹差异）

### 2. 机器人运动学、雅可比矩阵与阻尼最小二乘（DLS）
- **工程直觉**：理解 `base_link → tool → camera` 的齐次变换链、`v = J q_dot` 速度映射、以及为什么奇异点需要阻尼项 \(\mu^2 I\)。
  - **Kevin M. Lynch & Frank C. Park — *Modern Robotics: Mechanics, Planning, and Control*（西北大学免费教材 + 光板短视频课程）**：[Modern Robotics 官方主页](https://hades.mech.northwestern.edu/index.php/Modern_Robotics)（优先看 **Chapter 4 正运动学**、**Chapter 5 速度运动学与雅可比**、**Chapter 6 逆运动学**，视频每个 5–10 分钟，极其友好）
  - **项目内配套文档**：[几何标定与逆运动学.md](几何标定与逆运动学.md)

### 3. 相机内参、去畸变与重投影误差
- **工程直觉**：搞清像素坐标 `(u, v)`、去畸变归一化坐标 `(x, y)` 和 3D 相机坐标 `(X, Y, Z)` 之间的三角投影关系，就能秒懂 `undistortPointsIter` 和 `plane_intersection`。
  - **OpenCV 官方 Python 相机标定教程**：[OpenCV Camera Calibration Tutorial](https://docs.opencv.org/4.x/dc/dbb/tutorial_py_calibration.html)

### 4. Orbbec Gemini 305 SDK v2 与深度后处理滤波
- **工程直觉**：了解 D2C 对齐（软件 `AlignFilter` vs 硬件 D2C）、滤波顺序（Threshold → Noise Removal → Spatial → Temporal → Hole Filling）以及为什么动态伺服慎用强时域滤波。
  - **Orbbec SDK v2 核心仓库与说明**：[github.com/orbbec/OrbbecSDK_v2](https://github.com/orbbec/OrbbecSDK_v2)
  - **Orbbec Python 封装与示例**：[github.com/orbbec/pyorbbecsdk](https://github.com/orbbec/pyorbbecsdk)
  - **项目内实测文档**：[深度相机参数.md](深度相机参数.md)、[深度相机装机与实测交接文档.md](深度相机装机与实测交接文档.md)

### 5. SO-ARM101 机械臂与 Feetech STS3215 舵机底层
- **工程直觉**：遇到舵机读数异常、负载 `Present_Load` 符号位解析、EEPROM 行程与加速度寄存器 `Acceleration` 含义时直接翻内存表。
  - **Feetech STS 系列舵机官方内存表**：[FTServo STS Memory Table](https://ftservo.github.io/ftservo-wiki/reference/parameter/memory-sts/)
  - **HuggingFace LeRobot SO-101 官方文档**：[LeRobot SO-101 Guide](https://huggingface.co/docs/lerobot/so101)
  - **项目内实测交接**：[项目设备与当前方案.md](项目设备与当前方案.md)、[抓取居中与精校实测交接文档.md](抓取居中与精校实测交接文档.md)

---

> **最后一句话**：真机调试时，你不需要把所有公式背下来，只需要做到——**看清 Overlay 两颗十字、记下终端状态和读数、用侧拍分清“对准偏”还是“闭爪推偏”**，剩下的数学定位与代码调优交给我们一起闭环迭代即可。
