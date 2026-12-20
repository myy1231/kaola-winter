# Task 2 离线仿真方案与验证记录

## 共享进度 · 仿真平台（2026-12-20）

- **供 `task2` Agent 直接调用**　P1 可查几何、视野与碰撞，P2 可复现夹持和释放偏差。在仿真树只读运行已有脚本，按 [Agent 选型与回报](#sim-agent) 执行。从任一树用 `git show codex/task2-sim:docs/Task2离线仿真方案与验证记录.md | sed -n '/^<a id="sim-agent"/,/^<a id=/p'` 读取。默认叠放仍为 0/1，当前 P0 改动需在 `task2` 另验。
- **叠放波动离线复核**　[90 帧复算与 11 个合成对照](#sim-stack-jitter)。同一摆位 19 个共同配对时刻，固定深度后相对偏航标准差从 2.64° 降到 0.76°，固定彩色仍为 2.82°。整窗深度中位数仍 0/3 窗通过，另漏掉一次末帧沿视线移块。保留原实机判据。
- **22:11–22:13 静态对照**　[居中](#sim-release-center)、[人工叠放和移开蓝块](#sim-release-manual)各 30 帧。绿块距框壁约 21.6 mm。组长观察到轻微移位，无遮挡前后融合 XY 差 0.29 mm。叠放时 3 个窗口偏心估计 0.70–1.32 mm，但均未通过稳定性检查。相机已释放，未开串口，未采到动态释放。
- **撤爪离线候选**　[保持 F5、张爪后向固定指侧偏移 4.5 mm](#sim-retreat-continuous)。原扫描及加密中 157 条已规划路径未见干涉，17 组原拒绝保留。量化后最小间隙仅 0.089 mm，偏块 0.1 mm 仍有反例。[自由块对照](#sim-retreat-free)中 −45° 再碰消失，但 5 组落稳偏心均超标。核对 `task2@7c97972`，未改实机。
- **远伸实录**　[同步配对](#sim-sync-replay)复现 717/717 个唯一外置帧。[659 帧留出](#sim-sync-methods)顶面和无先验轮廓均在窗内，低位自由估高轮廓仅 489 帧。实拍最低 87.486 mm。按 18:49 日志合成未复现两次缺测，但有 1 个 8 mm 顶面漏检。
- **新版检测器**　[单独复核 task2@feafd60](#sim-pick-contour)，实拍留出 657/659 在窗内，另两帧残差超限。18:42 摆位旧路径合成静止 92/149，异常漏过 1/299（291 号 −X 移 8 mm）。未合并，未检验新版单抓路径。
- **设备已交还组长**　[18:40–18:44 只读复测](#sim-live)使用 `task2@133ffe6`，空桌与双块各 5/5 通过。摆块法向差最大 0.976°。腕部独立约 30 Hz。[静臂联采](#sim-live-blocks)在折叠位被工作区检查拦截（0/360）。无运动、力矩写入，已释放串口和相机。
- **优先复核**　[按本次摆位合成 RGB-D](#sim-live-guard)，`task2@133ffe6` 的下探观测检查静止通过 56/149，299 个异常中 8 个未拦截，均为 8 mm 移块。轮廓候选静止 149/149，异常误放行 0/299，未接入实机。暂缓该摆位自动下探，先做静态与已知位移对照。
- **复现入口**　[快速测试](../README.md#从仿真工作树开始)与[模块指南](../task2_visual_servoing/README.md)已按 `f9093bf` 核对，[47 项测试及示例](#sim-guide)复现下述基线。实机与 P0 进度以 `task2` 分支为准。
- **原撤爪扫描**　[七种布局 142 组](#sim-retreat-scan)中 77 组撤离未见干涉、49 组固定指干涉、16 组规划拒绝。18:42 摆位在 ±45° 附近出现约 93.5° 的 F5 跨度，几何穿透约 10.38 mm。已在上方候选中复核。
- **本次摆位**　[线框复算与桌面对照](#sim-live-layout)估计最小框边间隙约 13 mm，桌面法向对橙框附近点敏感。[五次估计的模拟](#sim-live-stack)均出现 P1 撤离干涉；P2 开爪时已偏移，落稳偏心 5.63–5.71 mm，无撤离再碰指。未实测抓放。
- **离线进度**　基于 `e58b0c3` 的双块、双相机和 P1 轨迹已推进到 P2。[几何修正](#sim-housing)后腕部电路板 13 姿分组投影 RMSE 3.81–4.31 px。原两条规定路径无禁止碰撞，强制持物双指接触仍未通过。
- **低位与时序**　[保留完整 FK 超限否决](#sim-bounded)的候选通过同步静止 783/783，3,887 个异常组合零误放行，反馈错位时静止 97/99。实拍仅 16/24 在窗内，无位移真值。复用 `task2@d23297f`，保持前馈时 12 场景三种成像决策、写入相同。
- **响应与接触**　[空爪](#sim-response)编码器推算 FK 位置留出 RMSE 1.47–1.87 mm，F6 快动作跨档预测较差。[历史闭爪](#sim-contact)筛选 720 组有效参数，25° 留出 7.36 tick，松爪位置偏差 2.34–2.84 mm。无独立力标定。
- **历史带载**　[三条记录](#sim-real-load)持物 F6 误差 1.37 / 1.37 / 0.83 tick。两次完整桌面落点相对实拍偏差 1.69 / 2.28 mm，偏航 −2.70° / +1.39°。[逐帧投影](#sim-handoff)更接近两次完整录像，但夹持法向分歧尚未消除。
- **叠放风险**　[自由块 72 组](#sim-stack)无一通过全部离线检查。默认开爪前中心偏差 1.91 mm，倾斜约 9.5°，落稳后 5.76 / 5.87 mm。无指同姿偏差仍大，水平对照约 1.8 mm。仅为模拟，未据此调整控制。
- **下一步**　优先复核下层绿块遮挡时的高度偏差，保留逐帧变化检测。再按[现场顺序](#sim-handoff)补 M2.2 释放阶段同步记录与独立真值。撤离候选仍仅离线，保留 Task 1 和实机控制、保护。

---

## 章节导航

- **从这里开始**　[Agent 选型与回报](#sim-agent) · [复现入口与示例结果](#sim-guide) · [工作树与分叉基线](#sim-worktree) · [P2 验收口径](#sim-criteria)
- **当前交接**　[现场恢复与空桌](#sim-live) · [摆块与起姿拦截](#sim-live-blocks) · [实拍投影、离线边界与真机待办](#sim-handoff) · [时标、夹持与实拍落点](#sim-real-load)
- **远伸静止蓝块**　[同步实录配对](#sim-sync-replay) · [四法实拍与缺测姿态合成](#sim-sync-methods) · [新版检测器复核](#sim-pick-contour)
- **12 月 20 日现场数据回放**　[框壁间隙和桌面法向](#sim-live-layout) · [低位观测与位移反例](#sim-live-guard) · [撤离与落稳对照](#sim-live-stack) · [撤爪角度与摆位扫描](#sim-retreat-scan)
- **撤离候选**　[手机侧拍与静态检查](#sim-release-view) · [居中与分窗对照](#sim-release-center) · [人工叠放与遮挡](#sim-release-manual) · [分离彩色和深度波动](#sim-stack-jitter) · [角度连续性、净空与量化反例](#sim-retreat-continuous) · [自由块再碰与复现](#sim-retreat-free)
- **P2 动力学**　[自由块转运、释放](#sim-stack) · [闭爪与松爪残差](#sim-contact) · [夹爪响应](#sim-drive) · [五轴响应与冻结反例](#sim-response)
- **定位与保护**　[完整 FK 优先与反馈错位](#sim-bounded)
- **当前结论**　[低位故障](#sim-guards) · [同色前景与实录](#sim-solid) · [板与光心](#sim-housing) · [射线修正](#sim-ray-fix)
- **P1 复现**　[坐标](#sim-alignment) · [双块双相机](#sim-scene) · [轨迹](#sim-path) · [P0 兼容](#sim-p0-compat) · [时序](#sim-timing) · [下探失锁](#sim-plunge)
- **夹爪数据**　[空爪采集](#sim-jaw-data) · [开度拟合](#sim-jaw-fit) · [带载复核](#sim-loaded-jaw)

**2026-12-20 决策**　保留轻量仿真，开发调试时按需使用 MuJoCo。实机 IBVS、PBVS 直接读取真实传感器并控制从臂，启动和运行均不依赖 MuJoCo。已完成现状核查、日志复算、运动学对照和性能抽测。分叉时的计划保留在下文，实施结果见文首进度。

<a id="sim-agent"></a>

## Task 2 Agent 离线验证选型与回报

**按问题选一项。** 在 `task2` 处理实机问题时，先明确要检验的假设、目标提交、摆位和日志。核对 [仿真树 AGENTS.md](../AGENTS.md) 和两树状态。把以下命令放在仿真树的独立 Bash 会话中运行，避免从实机树导入同名模块。只用离线输入，无需连接设备、摆放道具或修改两树配置。

```bash
cd ~/projects/kaola-winter-task2-sim || exit 1
git rev-parse --show-toplevel
git status --short --branch
git log -5 --oneline
git rev-parse --short task2
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=$(mktemp -d) || exit 1
echo "$OUT"
run_sim() {
    local module=$1
    shift
    "$PY" -B -E -m "task2_visual_servoing.scripts.$module" "$@"
}
```

| 待查问题 | 在同一会话按需执行 | 先读哪些证据 |
| --- | --- | --- |
| 坐标或双相机投影不一致 | `run_sim check_mujoco_alignment > "$OUT/alignment.json"` | 两档 `passed`、`projection`。可追加 `--motion-log` 和绝对路径，以日志的 `stream.actual` 替换内置姿态。只验证模型间一致性 |
| 两块是否都在画面内 | `run_sim check_mujoco_scene > "$OUT/scene.json"` | `in_frame_corners`、`overlaps`。角点入画仍可能遮挡 |
| 抬升、转运时碰撞或夹指漏接触 | `run_sim check_mujoco_trajectory > "$OUT/path.json"` | 退出码 1 查 `first_forbidden`，2 查 `first_missing_bilateral`，0 表示采样点两项均通过。遮挡看 `phase_ends`。蓝块按规定轨迹运动 |
| 夹持滑移、开爪带偏或落稳失败 | `run_sim replay_mujoco_stack --output "$OUT/stack.json"` | `results[0].checks`、`contacts`、`states` 中 `touchdown` 和 `settle` 的 `relative.xy_mm`。物块自由运动。看 `simulation_pass`，默认退出码 0 仅说明已生成报告 |
| 下探漏检、时延或保护误判 | [低位故障注入](#sim-bounded)、[实录配对](#sim-sync-replay)、[双流时序](#sim-timing) | 分开报告静止误拦和移块漏拦。`compare_mujoco_timing` 固定加载 `task2@d23297f`，当前 P0 改动用 `task2` 本树回放另验 |
| 撤爪干涉、叠放测量抖动 | [撤爪扫描](#sim-retreat-continuous)、[彩深分离](#sim-stack-jitter) | 分开统计规划拒绝、禁止接触与落稳偏差。静态测量波动和动态释放需分别取证 |

**回报与复核。** 记录仿真及控制代码实际版本、相关未提交差异、命令、输入来源、场景参数、退出码、关键数值和报告路径。非零退出先核对 JSON 是否完整及标准错误，避免将程序异常记作物理失败。对照实验保持其余条件一致，指出首个差异的阶段与索引。若目标摆位、控制版本或传感器数据尚未覆盖，写明待补证据。仅在本方文档记录结论，不据此改实机门限、标定或启动运动。

**2026-12-20 复核**　仿真 `76d1765`，MuJoCo 3.3.7，默认布局、垫高 0 mm。两档对齐通过，848×530 初始场景双相机各见两块全部角点，无初始穿透。规定轨迹 1,187 点无禁止碰撞，抬升索引 375 仅活动指接触，退出码 2。自由块叠放退出码 0，评分 0/1，仅 `geometry` 未通过。蓝绿中心水平偏差从开爪前 1.91 mm 增至落稳 5.76 mm，超过 3 mm。两种模型的接触结果不可互代。未验证 `task2@057fcae` 的实机控制改动，动态释放仍待同步实拍。

<a id="sim-guide"></a>

## 2026-12-20 复现入口与示例结果

[根目录 README](../README.md) 说明环境与分支分工，[模块指南](../task2_visual_servoing/README.md) 列出脚本、数据来源和判读方法，[模型说明](../models/so101/mujoco/README.md) 仅介绍 Task 1 基线。本树在这份仿真记录中维护实验结论与跨树需求。实机规划、手册和腕部时序记录的本地副本仅供追溯，当前版本按[分支索引](../README.md#分支与文档归属)从 `task2` 只读查看。

按两份 README 的命令复核 `f9093bf`，使用相邻树的 Python 3.12、MuJoCo 3.3.7 和独立临时报告目录。四组基础测试 29/29、四组补充测试 18/18 通过。两档坐标对齐和 848×530 默认场景通过。低位故障抽样（848×530、开度拟合、步长 13）中 `bounded` 静止通过 12/12，276 个故障零误放行。1280×800、垫高 20 mm 的 1,174 点轨迹无禁止碰撞，抬升时首次缺少双指接触（索引 372，退出码 2）。默认自由块叠放 0/1。此次仅抽查文档示例，完整对照见[低位保护](#sim-bounded)和[叠放实验](#sim-stack)，现场待办不变。

<a id="sim-worktree"></a>

## 2026-12-20 仿真工作树与分叉基线

- **本树基线**　`~/projects/kaola-winter-task2-sim` 位于原仓库旁，分支 `codex/task2-sim` 从本地 `task2@e58b0c3` 创建。已核对 [AGENTS.md](../AGENTS.md) 和四份 Task 2 文档在分叉时一致。继承了 56 ms 腕部补偿、同步诊断接口和已有仿真。原树未提交的代码、本地未跟踪的采集记录和虚拟环境没有复制过来。
- **原树进度**　`task2` 随后提交了 `26fae9f`。该版本已完成 P0 两帧、三帧与暂停复核的离线对照，联合策略仍为离线候选。画面冻结但时间戳更新时仍可能写入，慢移响应待实机核查。此提交未引入本树。衔接时先用 `git show 26fae9f:docs/Task2腕部时序与缓降对照.md` 查看证据，再对照该版本的 `scripts/compare_ibvs_timing.py`、`control/descent_speed.py` 和 `tests/test_ibvs_timing.py`（均相对 `task2_visual_servoing/`）。下文 P0 章节保留为分叉时的需求，避免重复开发。
- **分叉时计划**　P1 先复核工具系、张闭爪 TCP 和相机投影，再建立含绿块和外置相机的独立场景，检查轨迹碰撞与可见性。定量记录位姿差、重投影残差和禁止接触，区分标定误差与模型差异。P2 舵机辨识和夹取接触留到几何对齐后。工作树初始化未改控制逻辑或场景。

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
| 受监护实机 | 延迟、静摩擦、夹爪形变和最终叠放精度实际如何？ | 由实机负责人使用 `task2` 分支的 `run_task2_pick_stack.py`，按该分支手册逐步验证。用实测日志修订模型和回归用例。仿真通过不能替代实机验收。 |

尽量共用生产感知、控制器、状态机、执行器与写前保护。只替换时钟、相机、关节总线、夹爪及环境响应。可参考现有 PBVS 的 `run_production_scenario()` 和 [gauntlet 扰动封装](https://github.com/eust-w/open-robotics-plugin/blob/64bcd9fbef88ff1136dba822cb0c8dc0ba98c04e/skills/sim2real-gauntlet/src/robosim_gauntlet/wrappers.py)。具体文件布局、扰动分布、时间窗和成功率目标留待实验定案。

## P0　先复现缓降误报，再比较控制策略

1. **补齐实机路径。** 当前 `run_scenario()` 用同一组延迟关节角生成和解析腕部图像，默认不走 YOLO，外置观测简化为目标坐标。保留此基线，新增对照时核对实机 `_pick_machine()`、`_run_pick()`，包括 YOLO 门控、Gemini 补检、写前时效与最终抓取俯角选择。实机 `--pick-only` 也走加固入口。
2. **分离真值和估计。** 统一虚拟时钟，分别调度物理更新、曝光、图像送达、编码器采样、推理结束、控制和指令生效。用曝光时的真值渲染，控制侧只用已送达的最新帧、接收时间减配置补偿和 `_sample_q()` 历史插值。保留实机以接收时间戳计算测速间隔的行为。模拟真实延迟与配置补偿可独立变化。真值只用于生成观测和评分，单设真值对照组时明确标注。
3. **区分两类回放。** 固定历史观测可复算测速和决策，无法预测新指令下的后续位置。闭环实验保留实测长短间隔顺序，按新轨迹重新生成观测。新日志按 `git show task2:docs/Task2腕部时序与缓降对照.md` 中的字段说明关联帧号、可选原图、接收及采样时间、实测角、指令、决策和写入时间。区分存图队列丢图与相机断帧，避免对已包含的抖动重复加噪。
4. **逐项注入扰动。** 先单独测试轮廓抖动、漏检、时间错位、短时及连续断帧、画面冻结且时间戳停滞或继续更新，再组合编码器量化和偏置、控制超时保持旧指令、写入延迟与限幅。确定性测试按虚拟时间推进，另用实录帧测实际计算耗时。
5. **同条件比较。** 对照原两帧差分、多帧趋势、瞬时拦截后暂停复核。覆盖静止、缓慢移动、突然推块、断帧恢复和远伸缓降。保留 25 mm/s、7.5 mm 推移、5 mm 对准和原时效等保护。分别统计误暂停、误回退、恢复时间、进入 `FINAL_GRASP` 的比例、最大横漂、推块至停止下行和至回退的时间、实际额外下降距离。不能只比较误报数。

### 2026-12-20 实机数据与离线复算

- **抓取日志**　取 `outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/motion.jsonl`，按状态切换分开 6 次缓降。126 条 `descent` 中 125 个非空 `wrist_dt_s` 为 20.9–165.9 ms。对 124 条有效测速按 1/30 s 分组，短间隔组 28 条中 5 条超速，较长组 96 条中 0 条超速。段内 120 个相邻日志时间差中位数 62.60 ms，P95 为 78.85 ms。两种间隔都不能直接当作曝光到接收的延迟，单凭该记录无法判定尖峰根因。
- **棋盘格时差**　`outputs/wrist-latency-calib/session-20261220-021457` 为 1280×720、8×5 棋盘格、`combo` 三轮实采。用下方命令复算得到 PASS，速度互相关建议 57.77 ms。采集时配置 25 ms，细扫后采用 56 ms。用两版配置分别复算，静物伪速度 P95 中位数从 28.6 降至 21.2 mm/s，超 25 mm/s 共 47 帧降至 20 帧。运行值以当次加载的 [task2.json](../task2_visual_servoing/config/task2.json) 为准，分叉时数据见[标定及测速历史快照](Task2视觉伺服与深度感知规划.md#m21-wrist-speed)。建议值、运行配置和蓝块闭环结果要分开记录。棋盘格补偿后仍有伪超速，待用静止蓝块及真实移动复测。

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

<a id="sim-criteria"></a>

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

> 本节及下方空爪、带载与下探章节保留初测。含网格遮挡的可见率和空爪映射已由[逐射线复算](#sim-ray-fix)更新。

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

<a id="sim-loaded-jaw"></a>

## 2026-12-20 离线 · 历史带载夹指与固定指轮廓

[复算入口](../task2_visual_servoing/scripts/check_loaded_jaw.py)使用 12 月 18 日两个独立 roll-sweep，每组 8 姿 × 8 帧，1280×800@10。两次夹取各自只对应一个物块在爪内的初始位置。两组采集清单都标明跳过了裸桌自检，无法用这些实录证明机位精度。采集时闭爪 TCP 分别为 `[-15.129,3.501,1.712]`、`[-20,0,0]` mm，重放统一使用本树 `[-21.26,0,-1.50]` mm。核对基座、零位、重力柔度、Gemini 外参及 1280 档视差系数一致，直接读取已校正深度，不重复校正。未操作硬件。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PROBE=outputs/task2-sim-jaw/session-20261220-0300
CAL=../kaola-winter/outputs/p1-tcp-calib
OUT=$(mktemp -d)
"$PY" -B -E -m task2_visual_servoing.scripts.fit_mujoco_jaw "$PROBE" > "$OUT/empty.json"
"$PY" -B -E -m task2_visual_servoing.scripts.check_loaded_jaw "$OUT/empty.json" \
  "$CAL"/session-20261218-{232712,233933} > "$OUT/loaded.json"
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_mujoco_geometry
```

- **筛选**　使用本树 `detect_held_blue_cube_rgbd` 的 RGB 轮廓与校正深度联合拟合、闭爪 FK 遮罩及 [P1-2 聚合器](../scripts/p1_fit_tcp.py)，沿用标定搜索参数 25 mm，置信度 ≥0.35，IoU ≥0.55，每姿至少 3 帧，MAD 剔除后离散度 ≤3 mm。原报告 5/8 和 4/8 均有刚性夹持残差警告。当前重放分别保留 01/03/05/06 和 01/03/05/06/07，合计 62 帧。两组 04、08 均无有效帧，02 离散度超限，第一组 07 同样超限。版本和拟合先验有变化，保留旧报告。
- **距离**　逐帧将顶面中心沿拟合法向退 20 mm 得几何中心，随后用该帧姿态、五轴反馈和实际夹爪 tick 求两指到方块的有符号最小距离。先逐姿取中位数，再对各姿中位数的绝对值取中位数。负号表示模型穿透，正号表示模型间隙。对照组保持中心不变，强制块轴和工具系对齐，单独考察旋转影响。没有把观测当作接触真值。

| 会话 / 实测 tick | 工具系中心 Y 中位数 | 活动指原映射 → 空爪候选 | 固定指绝对间距 / 有符号范围 | 强制对齐后活动指 / 固定指 |
| --- | ---: | ---: | ---: | ---: |
| 232712 / 1813 | +8.03 mm | 6.99 → 0.77 mm | 1.36 / +0.70 至 +3.64 mm | 0.87 / 2.06 mm |
| 233933 / 1814 | −0.81 mm | 11.13 → 5.42 mm | 2.13 / −2.13 至 +5.46 mm | 1.23 / 1.40 mm |

- **反例**　233933 第 06 姿只有 3 帧有效，空爪候选活动指 −6.20 mm，强制对齐后 −0.61 mm。第 07 姿固定指 +5.46 mm、活动指 −5.42 mm，对齐后仍 +5.71 / −4.96 mm。方块朝向和位置都能显著影响结果。两次夹持的反馈各自恒定，不足以分离抓取偏心、遮挡拟合偏差、五轴误差、机械形变和滑移。
- **固定指外轮廓**　逐姿取工具系块中心最接近中值的有效帧，对固定指外观网格的末端（工具 Z > −35 mm）做去畸变射线投影。只取工作区中与背景相邻的可见边，排除方块投影外扩 6 px，至少 12 个采样点。到实图蓝色打印件 HSV 边界的单向距离中位数在 7 姿为 3.61–5.00 px，另 2 姿可见边不足。该量不测内面厚度。保留原碰撞体，后续若要辨识形变，需同机位、同五轴姿态的空爪与带载对照，并独立观测方块及指内面。
- **测距回归**　MuJoCo 3.3.7 中复现 `mj_geomDistance` 返回 0、见证点却相隔 15.45 mm。仅在零值与见证点矛盾时，对蓝块几何中心各轴同时平移 ±1/2/3 nm 重查并恢复，要求至少两个有效结果且极差 ≤0.01 mm，否则报错。固定指尖最近球面位于工具 X 约 −0.55 mm。用块中心 X=−26 mm、工具系正放，21 个腕转姿态均复得间隙 5.45 mm。几何专项 12/12 通过。

<a id="sim-timing"></a>

## 2026-12-20 P1 第四步 · 轻量投影与 MuJoCo 缓降对照

[启动器](../task2_visual_servoing/scripts/compare_mujoco_timing.py)从本地 Git 提取固定的 `task2@d23297f` 到一次性目录，只链接本树的 `sim`。没有合并原树。沿用归档的 `read_log`、一阶 `Plant`、`render_top`、`GeminiRenderer` 和 `_run_pick`。实机入口无 MuJoCo 依赖，未接设备。需本地有该提交及可选 MuJoCo 环境。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
LOG=../kaola-winter/outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/motion.jsonl
OUT=$(mktemp -d)
"$PY" -B -E -m task2_visual_servoing.scripts.compare_mujoco_timing --log "$LOG" --mesh --output "$OUT/all.json"
"$PY" -B -E -m task2_visual_servoing.scripts.compare_mujoco_timing --log "$LOG" --quantize --jitter-px .15 \
  --scenario restamp --scenario write_stall --scenario duplicate --scenario static --output "$OUT/jitter.json"
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_mujoco_timing
```

- [虚拟设备](../task2_visual_servoing/sim/timing.py)从悬停跟踪开始，状态机自行测高、稳定、建立两路锚点和测速窗口。记录生产 `pick_decision` 复核字段、关节采样、腕部接收时间、流式写入角度及过期拦截。到下探授权、首次回退或 12 s 即停。遮挡诊断、目标轨迹和评分不传入控制器。物块、相机、TCP 使用 mm，电机反馈 deg，单调时间 s。
- [合成相机](../task2_visual_servoing/sim/sensors.py)中 light 用生产 FK，mujoco 用 `mj_forward` 的腕部光心，两者用同一标定投影蓝块顶面。mesh 另从 Gemini 向蓝块像素发射射线，遇到前方机械臂外观网格时清空该像素。三组均使用 848 档合成对齐 RGB-D、反馈插值的张爪 FK 遮罩和生产蓝块检测，不注入真实中心或高度。保留校正深度口径。空图测试确认即使存在目标真值也返回缺失。
- 共用种子 7、曝光延迟与补偿各 56 ms、读回 2 ms、写前计算 5 ms、写延迟 3 ms。用 125 组已消费的接收间隔与帧龄重排虚拟时间，长等待折叠到采样，积压时只消费最新帧。省略 `--log` 则按 30 Hz。P0 一阶响应时间常数 38 ms，两组均按反馈和前一目标限步，无实机重力前馈或动力学辨识。未启用 YOLO、生产相机线程、Gemini 双时刻遮罩并集或完整同色机械臂渲染。
- 第一个命令 36 次运行，24 对比较的逐帧记录、流式写入和终态一致。全部于 0.7619 s 进入缓降，故障从缓降后 650 ms 注入。下表时间按虚拟时钟，首次停止指 HOLD 或回退决策，额外下降为事件后至试验结束的决策采样最大值。不能据此估算实机停车距离或成功率。

| 场景 | 观察结果 |
| --- | --- |
| 静止 / 远伸 | 4.1323 / 4.0648 s 授权，均无暂停。静止场景 mesh 最多遮 59 px，FK 后最少保留 1,933 px |
| 单次 11 px 跳动 / 单帧漏检 / 60 或 120 ms 断帧 | 各有 2 / 2 / 2 / 3 次 HOLD 决策，均恢复并授权 |
| 360 ms 断帧 / 模拟上游去重 / 冻结图重打时间戳 | 均回退。模拟去重累计 4 帧，刻意绕过上游过滤时跟踪器记录 4 次 frozen_frame |
| 30 mm/s 移动 | 144.0 ms 首次暂停，196.6 ms 确认超速回退，额外下降 1.559 mm |
| 350 mm/s 突推 | 87.1 ms 时 Gemini 相对锚点位移 19.04 mm，超过 7.5 mm 触发回退，额外下降 0.893 mm |
| 额外 150 ms 写前停顿 | 过期写入拦截 1 次，重建测速后授权 |

第二个命令叠加 4096 tick 量化和 0.15 px 高斯扰动，四对结果仍一致。专项测试 2/2 通过。试验只验证缓降到下探授权之间的对照链路，尚不表示盲区下探会通过。按默认规划逐点试算，低位出现 Gemini 丢失，需单独定位。

<a id="sim-plunge"></a>

## 2026-12-20 离线 · 下探授权之后的 Gemini 失锁

[四组逐点检查](../task2_visual_servoing/scripts/check_plunge_visibility.py)与上节闭环分开。这里使用本树默认规定轨迹，蓝块静止于 (225,85) mm。用悬停最后一帧**检测值**作为起始锚点，用预抓末端 TCP 锁定 XY，逐点调用 `final_grasp_observation_ok`。每个样本假设相机与关节完全同步、帧龄为零，时间标签仅作索引。首次拦截后仍枚举剩余规划点以检查几何，不向控制端发指令。单位 mm，编号沿用全轨迹零基索引。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=$(mktemp -d)
CHECK=task2_visual_servoing.scripts.check_plunge_visibility
"$PY" -B -E -m "$CHECK" > "$OUT/848.json"
"$PY" -B -E -m "$CHECK" --profile 1280x800 > "$OUT/1280.json"
"$PY" -B -E -m "$CHECK" --riser-mm 20 > "$OUT/raised.json"
"$PY" -B -E -m "$CHECK" --yaw-deg 30 > "$OUT/rotated.json"
```

| 裸桌 8°，132 个下探样本 | 848×530 拒绝数 | 1280×800 拒绝数 | 首次拒绝 |
| --- | ---: | ---: | --- |
| 仅方块，无网格遮挡及 FK 遮罩 | 0 | 0 | 无 |
| 仅 FK 遮罩 | 42 | 42 | 250，Z=32.78，未检出 |
| 仅网格遮挡 | 40 | 27 | 248，Z=33.95，相对锚点假移位 8.08 / 7.75 mm |
| 网格遮挡与 FK 遮罩并用 | 42 | 42 | 250，Z=32.78，未检出 |

- **首次失败**　五轴角度 `[-35.090,-7.352,33.262,63.918,-108.856]°`。848 档蓝块投影 1,877 px，网格挡住 417，FK 另遮 307，仍有 1,153 px。对 249 和 250 两个样本检查 [detect_blue_cube_from_rgbd](../task2_visual_servoing/perception/gemini305_rgbd.py#L331) 的顶面薄层。X 轴 5% 到 95% 分位跨度分别从 12.40 降至 10.35 mm 和从 13.13 降至 11.80 mm，贴遮挡边的点数 49 / 80 超过最小数量 7 / 11。两档均因跨度小于 0.30 × 40 = 12 mm 触发 `ambiguous`。总像素数不能代表顶面有效跨度。
- **适用边界**　848 档垫高 20 mm 时 37/124 个点被拒绝，首次在 Z=51.34 mm。裸桌改为 30° 后 54/131 个点被拒绝，首次在 Z=35.95 mm，末端还剩 1,052 px。无 FK 的网格组在 30° 下未误触发，8° 下会误判。网格组把被挡像素置为背景与无效深度，尚未模拟同色夹指、线缆、纹理和动态测深。无 FK 组只用于归因。实机和正常闭环均保留遮罩、有效跨度及 7.5 mm 位移保护。此结果不能解释进入下探以前的历史测速尖峰。
- **衔接实机分支**　新增 `task2@c58226d` 记录两路原图、已校正深度、实际 FK 掩膜及样本时刻。原树静臂诊断报告有裸桌自检超限，未验收闭环。用上节启动器在独立 Python 进程临时将模块常量 `P0` 指向该提交完整 ID，复跑 `--log "$LOG" --mesh --scenario static --scenario push`，6 组输出与固定基线一致，未启用存图或设备。下一步优先对照有同步数据的低位姿态，查曝光与读回时差、掩膜后顶面跨度和双路位置差。若缺少实录，待原树通过机位复查和受监护验收流程后采集。验收须同时检查静止块保持定位、发生推移时仍能拒绝下探。
- **回归**　全量发现 227 项，225 通过，2 项缺实拍素材跳过。只在测试进程内将这两项的素材路径指到相邻原树，均通过。随后新增的低位 132 点专项单独通过。原模型轨迹 4/4、IBVS 4/4、PBVS 9/9 通过。未改原树、实机入口、控制器或标定。

<a id="sim-ray-fix"></a>

## 2026-12-20 离线修正 · 腕部电路板与活动指的最近交点

在 `37b2af6` 的默认裸桌下探末点，向 848 档工作区发射 126,269 条同源单位射线，MuJoCo 3.3.7 的 `mj_multiRay` 与逐条 `mj_ray` 在 2,521 条射线上返回不同的首个可见几何体。前者漏掉电路板与接头，并漏计部分肩部。沿 Gemini 光心至板中心的射线，用独立的 `mju_rayGeom` 盒体求交复核。给相机体显式设零惯量系后仍有 127 条不一致，未采用该补丁。[统一逐射线查询](../task2_visual_servoing/sim/visibility.py)用于两路可见性、缓降与下探遮挡、空爪拟合和带载边缘。缩小查询范围至统计所需像素，不改 MJCF、光心、惯量或碰撞体。代价为批量图像评分耗时增加。

复跑上文[轨迹两组](#sim-path)、[下探四组](#sim-plunge)、[空爪与带载](#sim-loaded-jaw)命令。几何与时序单测共 16/16 通过，含独立板面交点、遮挡末点和旧版 P0 隔离回归。

- 848 裸桌和 1280 垫高的轨迹仍为 1,187 / 1,174 点，均零禁止碰撞、持物段双指接触未通过，退出码 2。每 4 px 采样的下探末端 Gemini 可见率改为 24.8% / 31.8%。默认 848 逐像素为 1,877 → 483 → 117，ROI 内机器人 9,097 px，FK 漏遮 186、多遮 3,554，其中蓝块 366。1280 裸桌为 4,214 → 1,095 → 276。
- 双档下探同时使用网格和 FK 时仍各拒绝 42/132，首次在 250。848 首次实际遮住 488 px，FK 另遮 236。只启用网格时双档各拒绝 44/132。保留 7.5 mm 守卫及原有遮罩。该组仍用背景色和无效深度代替前景。
- 逐射线重算的空爪角度（°）为 `20.3621013 + 0.08797862 × (实测 tick − 1800)`，实测 1811–2146 tick，回程平均 IoU 0.3998 → 0.9208，角度平均绝对差 0.113°。默认名义抓取 1811 / 1826 tick 时活动指间距 −0.968 / +0.345 mm，固定指均 +0.555 mm。两次历史带载的活动指绝对间距中位数为 0.72 / 5.88 mm，强制对齐后 1.36 / 1.67 mm。只更新离线候选，不能由这两次抓取推定弹性或改外参。

<a id="sim-housing"></a>
### 2026-12-20 · 腕部板与标定光心分离（离线，基于 `a50149e`）

[Seeed 模组尺寸图第 3 页](https://files.seeedstudio.com/Bazaar/product_pdf/100079619.pdf#page=3)给出的候选 100079619 包络为 38 × 38 × 24.5 mm。[六角螺母版 SO101 支架说明](https://github.com/TheRobotStudio/SO-ARM100/blob/main/Optional/SO101_Wrist_Cam_Hex-Nut_Mount_32x32_UVC_Module/README.md)配 32 × 32 mm 模组。相机单购，具体型号、孔距及光心到板背距离均未实测。用两种板宽做比较，保留原模型 38 mm 板与 1.6 mm 名义厚度。由支架 STL 在板中心附近的局部 Z 极值 0 / 4.2 mm 得到安装面间距。板背向远离镜头方向移至原装配原点 +5.8 mm。只在[独立 MJCF 装配](../task2_visual_servoing/sim/geometry.py)内反解相机局部刚性变换，世界光心与光轴仍由手眼标定确定。板子和镜头实体跟随支架，未改原资产。

[手工标注](../task2_visual_servoing/sim/data/wrist_board_20261218.csv)取原树 `outputs/p1-tcp-calib/` 三组 1280×800 实拍。两次带载取 `pose_03–08_rgb.png` 与 `q_actual_deg`，各自前两姿接近侧视，四角不清，剔除。低位取 `cycle_01_pre_close_rgb.png` 和 `q_pre_close_deg`。核对三份清单的 K、畸变和外参与本树一致。四角是板背外边缘按模块轴序的近似人工读数，未按物块求姿、未调手眼或深度参数。板边、柔度及关节读数均可能贡献误差，三次均跳过裸桌自检。

```bash
../kaola-winter/.venv-arm/bin/python -B -E -m task2_visual_servoing.scripts.check_wrist_housing
```

| 角点重投影 RMSE，px | 随光心移至镜头端 | 原 CAD 镜头侧 | 背面 32 mm | 背面 38 mm |
| --- | ---: | ---: | ---: | ---: |
| 232712 带载 6 姿 | 39.28 | 16.03 | 7.95 | 4.00 |
| 233933 带载 6 姿 | 41.28 | 16.56 | 8.48 | 4.31 |
| 233700 低位张爪 1 姿 | 18.78 | 7.94 | 8.38 | 3.81 |

复跑上节相同组合。裸桌末点 848 档 1877 → 560 → 117、1280 档 4214 → 1255 → 276 px。开启 FK 后仍各拒绝 42/132，首次 250。去掉 FK 后首次拒绝提前到 247。垫高和旋转的 FK 拒绝仍有 37 和 54 点。两条规定轨迹仍返回 2。空爪与带载报告和逐射线修正结果逐字节一致。实体位置改变了遮挡量，未消除失锁。

<a id="sim-solid"></a>
### 2026-12-20 · 同色前景与闭爪前实录（离线，基于 `5864d35`）

[工作区前景](../task2_visual_servoing/sim/foreground.py)在 Gemini 去畸变光线上求最近外观交点。射线长度换算成沿相机 Z 轴的 mm，与桌面及物块逐像素比较深度。打印件取与物块相近的蓝色，舵机与相机取中性灰。该颜色用于压力测试，未标定材质和光照。按实际射线方向把像素分块、用几何包围盒筛掉无交集的块，双档各检查 Home、缓降末段及下探末点，与全工作区逐像素计算相同。评分布尔图、实际角度和场景真值均不传入[估计器](../task2_visual_servoing/sim/low_view.py)。保留原有轻量、纯 FK 与空洞式网格遮挡模式。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=$(mktemp -d)
LOG=../kaola-winter/outputs/task2-so101-runs/run-20261220-012226-1ZiUjF/motion.jsonl
SESSION=../kaola-winter/outputs/p1-tcp-calib/session-20261218-233700
"$PY" -B -E -m task2_visual_servoing.scripts.fit_mujoco_jaw outputs/task2-sim-jaw/session-20261220-0300 > "$OUT/jaw.json"
"$PY" -B -E -m task2_visual_servoing.scripts.replay_preclose "$SESSION" "$OUT/jaw.json" > "$OUT/open.json"
"$PY" -B -E -m task2_visual_servoing.scripts.compare_mujoco_timing --log "$LOG" --solid --output "$OUT/solid.json"
```

[实录回放](../task2_visual_servoing/scripts/replay_preclose.py)核对原始清单、机位、内参、五轴及视差档位，直接读 `depth_frames_mm`，无二次校正。每次取无遮挡抓前 8 帧中位位置作各方法自己的锚点。按抓前轮廓窗口中双帧有效且深度前移超过 12 mm 统计遮挡。将实录低位关节对应的前景合成到抓前深度，比较实拍闭爪前 8 帧。12 mm 只用于评估遮挡。名义及空爪拟合角在该窗口结果相同，无法据此辨识活动指。

| 1280×800@10，倾角 10°，2146 tick | 遮挡 IoU 中位数 | 交集深度绝对差中位数 mm | 顶面法窗内帧 | 轮廓法窗内帧 |
| --- | ---: | ---: | ---: | ---: |
| cycle 01 | 0.910 | 1.26 | 0/8 | 6/8 |
| cycle 02 | 0.907 | 1.34 | 1/8 | 7/8 |
| cycle 03 | 0.860 | 1.36 | 0/8 | 6/8 |

张爪投影按 1280 档膨胀 6 px。顶面法 21 帧无解、2 帧超窗。轮廓法复用 `fit_cube_pose_rgbd` 独立优化高度并校验侧面，3 帧无解、2 帧超窗。最高相对抓前偏 +7.28 mm。保留原信心、工作区、高度及 7.5 mm 限制。历史采集跳过裸桌自检，只记录停稳后的一次关节角，没有配对曝光时间或独立块位置真值，不能由窗内比例推定误判率、动态帧龄或闭环效果。

固定 P0 归档的 `--solid` 按原模型名义开度，12 个场景 × 3 种模式的 24 对比较均同决策、同写入、同结果，最大遮挡 59 px。这里的比较止于最终下探授权或首次回退。低位与时序单测 7/7 通过。

<a id="sim-guards"></a>

## 2026-12-20 离线 · 下探独立测量和故障注入

基于 `010daa7` 的[逐姿对照](../task2_visual_servoing/scripts/compare_plunge_guards.py)共用同一张 RGB-D、同一张爪反馈和 `final_grasp_observation_ok`。各法用各自悬停帧的实测锚点。完整 FK 下比较生产顶面法（top）和独立高度轮廓法（contour）。第三种 adaptive 保留可能到达锚点顶高 +15 mm 以内的全部 FK 分组，较高分组只对实测基座 Z 处于桌面 −6 到锚点 +6 mm 的像素恢复轮廓。空洞、不确定边界及邻域不恢复。三种方法都不传递真值或固定高度，约束照旧。试验性距离只用于离线对照。

复用[上一节](#sim-solid)的环境和 `$OUT/jaw.json`，按 2146 tick 的空爪实测映射 50.80° 合成前景。省略 `--fit` 可复跑名义角。以下命令每次输出一个独立 JSON，首段 `summary` 含静止通过数、拦截原因、接受帧 3D 误差 P95 与异常误放行索引。

```bash
GUARD=task2_visual_servoing.scripts.compare_plunge_guards
for profile in 848x530 1280x800; do
  for mode in clean noise; do
    args=()
    if [[ $mode == noise ]]; then args+=(--noise); fi
    "$PY" -B -E -m "$GUARD" --fit "$OUT/jaw.json" --profile "$profile" "${args[@]}" > "$OUT/$profile-$mode.json"
    "$PY" -B -E -m "$GUARD" --fit "$OUT/jaw.json" --profile "$profile" "${args[@]}" --faults --every 13 > "$OUT/$profile-$mode-faults.json"
  done
done
"$PY" -B -E -m "$GUARD" --fit "$OUT/jaw.json" --riser-mm 20 > "$OUT/raised.json"
"$PY" -B -E -m "$GUARD" --fit "$OUT/jaw.json" --yaw-deg 30 > "$OUT/rotated.json"
```

| 静止窗内 / 点数 | top | contour | adaptive |
| --- | ---: | ---: | ---: |
| 裸桌 848 / 132 | 90 | 123 | 131 |
| 裸桌 1280 / 132 | 90 | 127 | 132 |
| 加噪 848 / 132 | 90 | 123 | 123 |
| 加噪 1280 / 132 | 91 | 127 | 129 |
| 垫高 20 mm，848 / 124 | 87 | 120 | 124 |
| 偏航 30°，848 / 131 | 77 | 131 | 131 |

加噪取 seed 7、深度 σ 0.6 mm、深度突变边缘 32% 空洞及 3×3 轻度 RGB 模糊，均为压力参数。每组从全轨迹 160 起每 13 点另含末点，共 12 姿。每姿 23 个异常包括物块移除、丢失颜色、深度全空、过期和未来帧、8 / 12 mm 的八方向平移与抬高。瞬移仅检验当前帧测量和保护，不模拟推动过程。四组共 1,104 个异常，top、contour、adaptive 分别误放行 80、0、2 个。两次均为 277 号姿态向 225° 移动 8 mm，1280 无噪和 848 加噪测到 7.41 mm，完整 FK 轮廓法在这两帧均判为超限。垫高前段全工作区局部恢复中曾含 2–3 px 机械臂。复跑历史 `replay_preclose`，adaptive 有 22/24 在窗内，1 帧无解、1 帧超限。**提升静止覆盖率不足以支持启用该策略。** 保留实机保护和负例。

<a id="sim-bounded"></a>

## 2026-12-20 离线 · 保留完整 FK 的超限判断并补测反馈错位

基于 `f8c8434` 给[低位对照](../task2_visual_servoing/sim/low_view.py)增加 `bounded`。先看完整 FK 下的独立高度轮廓测量。置信度达标时沿用其判断，低置信但存在超限证据也不另找窗内解。无足够测量时，才在实测锚点 XY 各 ±45 mm 内复核。保持低处夹指及高处已测前景邻域遮挡，空洞自身始终排除，连续可测的窄侧面内缩 2 px。保留原置信度及 7.5 mm 上限，在窗内边界额外留出约 2 个像素的横向长度。拒判带只作试验余量，不保证统计误差界。未把仿真位姿、标签、恒定高度、上一帧估计直接传给控制器。

复跑[上节命令](#sim-guards)。默认 848 / 1280 无噪、加噪各 132/132。分别有 9 / 5 个样本需要局部测量。位置误差 P95 按无噪 848、1280 和有噪 848、1280 顺序分别为 0.201、0.164、0.262、0.235 mm。垫高 124/124，旋转 131/131。六组共 783/783。两次 277 号 8 mm 斜移都由完整 FK 拦截，已加入单测。额外运行下列加噪组合，表中每行均加 `--faults --noise`，未注明时用 848、8°、裸桌。`--lag-steps` 仅将反馈和 FK 相对成像姿态向前错开 N 个规划点，时标无额外延迟，不能当作实测毫秒数。

| 额外参数 | 静止通过 | 拦截异常 |
| --- | ---: | ---: |
| `--every 13 --seed 23 --yaw-deg 22` | 11/11 | 253/253 |
| `--every 13 --seed 44 --riser-mm 20` | 11/11 | 253/253 |
| `--every 7 --seed 99 --lag-steps 1` | 20/20 | 460/460 |
| `--every 9 --seed 42 --lag-steps 2`，双档各一组 | 32/32 | 736/736 |
| `--every 9 --seed 28 --lag-steps 4`，默认、`--yaw-deg 30`、`--riser-mm 20` | 45/47 | 1081/1081 |

上述与原 1,104 个异常合计拦截 3,887/3,887。它们是预定义组合，包含相关样本。记录的恢复区均未重新放入机器人像素。错位 4 步时五轴最大差约 2.06°。默认 286 和垫高 282 两个静止点置信度 0.313 / 0.320，仍拒绝。复跑 `replay_preclose` 后三组历史窗内帧 7/8、4/8、5/8，共 16/24，另 4 帧落在额外拒判带，3 帧超窗，1 帧无解。保留局部恢复原型和失败记录。离线理想深度的结果不能代表实机可靠率。

**待测条件**　用户回到现场后，先按原树手册检查固定机位及两相机时序。由实机负责人在监护下采集接近当前 0°–5° 的静止下探与受控移块，保留抓前和闭爪前同步 RGB-D、关节时间戳和独立位移参照。离线对照重放应无超限、过期或空洞误放行，逐帧列出无解段，核查帧龄和计算耗时后再决定是否送原树评估。当前无硬件操作与控制参数变更。

<a id="sim-response"></a>

## 2026-12-20 P2 · 空爪五轴响应与跨轨迹验证

[拟合脚本](../task2_visual_servoing/scripts/fit_mujoco_response.py)与[虚拟设备](../task2_visual_servoing/sim/response.py)基于 `aa770dd`。读取 `motion.jsonl` 中 `smooth_moving`、`smooth_settling`、`stream`。时间为日志相对秒，`actual` 为本周期读数，`sent` 为该时刻起的已发电机角度（deg），不用未限幅的期望代替。保持、冻结、启动、完成、模式切换或间隔超过 150 ms 时断段，舍弃少于 5 点的段。每段只以首个读数初始化，后续整段预测不回灌真实反馈。整份日志留出，验证重复路径和跨日志重复指令段。各次只覆盖空爪的有效记录，末尾中断不算任务成功。

将下发角度叠加基于该命令名义关节重力矩的等效偏置，再经过每轴独立延迟、对称死区和一阶响应。以稳健损失、多起点拟合指令至下一次及后续读数。输入、输出均在编码器系，生产柔度仅在 FK 评分或成像时计算。日志包含读写抖动，方向依赖、静摩擦、负载和总线延迟无法分别唯一辨识。下表保留参数以便重放，不能据此更改寄存器或标定。

| 参数 | F1 | F2 | F3 | F4 | F5 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 时间常数 ms | 57.7 | 94.8 | 39.6 | 6.6 | 62.8 |
| 等效延迟 ms | 0.0 | 0.0 | 66.2 | 81.6 | 83.5 |
| 死区半宽 ° | 0.762 | 1.624 | 1.133 | 0.490 | 0.389 |
| 重力项 °/(N·m) | 0 | 4.155 | 4.021 | 5.914 | 0 |

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
RUN=../kaola-winter/outputs/task2-so101-runs
OUT=$(mktemp -d)
"$PY" -B -E -m task2_visual_servoing.scripts.fit_mujoco_response \
  --train "$RUN"/run-20261219-180337-*/motion.jsonl "$RUN"/run-20261220-{000752,003119}-*/motion.jsonl \
  --validate "$RUN"/run-20261219-223610-*/motion.jsonl "$RUN"/run-20261220-{012226,033252}-*/motion.jsonl \
  --cross-check > "$OUT/response.json"
"$PY" -B -E -m task2_visual_servoing.scripts.compare_mujoco_timing \
  --log "$RUN"/run-20261220-012226-*/motion.jsonl --response "$OUT/response.json" \
  --feedforward --solid --output "$OUT/timing.json"
```

已附[五轴响应快照](../task2_visual_servoing/sim/data/encoder_response_20261220.json)可代替 `--response` 的输入、[空爪映射快照](../task2_visual_servoing/sim/data/empty_jaw_20261220.json)可代替 `--fit` 的输入，两者都只供仿真显式读取。实时虚拟时钟支持查询早于最后一条命令的曝光时刻，单测独立核对批量拟合积分与逐时钟回放。无 `--response` 时仍用原归档 38 ms 一阶模型。

| 运行编号 | 用途 | 有效段/预测点 | 张爪 TCP 误差 RMSE，原 38 ms → 拟合 mm | 拟合 P95 mm |
| --- | --- | ---: | ---: | ---: |
| 12-19 180337 | 训练 | 3 / 479 | 7.01 → 1.46 | 2.50 |
| 12-20 000752 | 训练 | 6 / 858 | 19.83 → 1.12 | 2.23 |
| 12-20 003119 | 训练 | 11 / 795 | 14.67 → 1.21 | 2.21 |
| 12-19 223610 | 留出，含分段悬停 | 3 / 226 | 12.01 → 1.87 | 3.14 |
| 12-20 012226 | 留出，含流式与回退 | 12 / 724 | 13.16 → 1.47 | 2.53 |
| 12-20 033252 | 留出，通信故障前短段 | 1 / 59 | 7.83 → 1.54 | 2.81 |

训练组逐个整段留出时，三份日志的末端 RMSE 为 2.09、1.56、1.41 mm。去掉首段后 F1 时间常数触及 3 ms 搜索下限，需补测不同方向与幅度。所有位置均以相同 FK 应用于预测、实录编码器后计算，未测空间绝对误差。

**闭环与反例**　`--feedforward` 只复用生产保持重力前馈的纯计算及步幅交集，未连接设备或模拟寄存器写入。原 `d23297f` 12 场景三后端共 24 对均同决策、同写入。只读用 `7b02854` 替换启动器归档版本重放两后端，12 场景输出仍一致。静止 4.467 s 进入下探授权。慢移 30 mm/s、快推 350 mm/s 分别中断，故障后最大继续下移 2.67 / 1.49 mm。写入迟滞拦截 1 次。额外 `--quantize --jitter-px .15 --compute-ms 25` 保持相同的 7 个授权、5 个中断场景集合。

去掉 `--feedforward` 作为负对照，只有 static、restamp 获授权。restamp 刻意绕过上游重复帧过滤。按实际插值编码器重算，6 帧重复期间相机最大移动 0.847 mm / 0.252°，不足跟踪器第二层 1.5 mm 或 0.5° 门限。开启保持前馈时首次重复移动 1.780 mm，触发冻结。保留上游过滤的 duplicate 在两种设置下均中断。不可由该负对照推断真实系统漏检，保留双层防护。响应与时序单测 8/8 通过。

**待实测**　先处理原树串口占用与机位核对。受监护时采集独立往返轨迹，分别覆盖正反向小步、恒速、停止及空爪 / 已知载荷，保留实际下发值、读写时刻和编码器。验证时按整条轨迹留出，对比逐轴误差、FK 末端 RMSE/P95、停稳残差及中断后的继续下移量。不得用空爪响应直接宣称带载达标。

<a id="sim-drive"></a>

## 2026-12-20 P2 · F6 空载与快速开合响应

基于 `316d27a`。[拟合脚本](../task2_visual_servoing/scripts/fit_jaw_response.py)读取前文的空爪往返和原树 Task 1 三次快速开合，产生[参考轨迹参数](../task2_visual_servoing/sim/data/jaw_drive_20261220.json)。`sweep2/3` 共有 67 / 157 条记录。采集快照与 `src/kaola_arm/follower.py` 都先记录上一目标，再写下一条命令，按下一行的目标重建当前指令，不用下一行反馈预测。扫描时间用关节读取中点 `tq`，超过 250 ms 断段。Task 1 取 `elapsed_s`，逐帧用反馈核对当时 `1461 + 15.16 × 开度百分数` 与 tick 的关系。只用起始张爪、闭爪和松爪步骤。闭合首次低于 1850 tick 后的部分剔除，减少接触影响，松爪起段仍可能含预载。`39b5357` 将配置加速度从 45 改为 25，按提交时间和项目记录分组，未逐次读取寄存器。

```bash
PY=../kaola-winter/.venv-arm/bin/python
RUN=../kaola-winter/outputs/task1-so101-runs
"$PY" -B -E -m task2_visual_servoing.scripts.fit_jaw_response outputs/task2-sim-jaw/session-20261220-0300 \
  "$RUN"/run-20261219-{010046,012334,014443}-*/motion.jsonl
```

[夹爪驱动](../task2_visual_servoing/sim/jaw_drive.py)以命令、初始反馈、时标和加速度档位为输入，输出未受力的参考 tick。低速拟合只用 sweep2 时，简单一阶加死区和延迟已能把 sweep3 误差从 6.69 降至 0.96 tick，但预测快速开合相差数十 tick。联合拟合增加速度、加速度和制动距离约束，45 档上限 673.75 tick/s、3,139.4 tick/s²，死区半宽 3.98 tick，时间常数 53.55 ms，扫描与运动日志等效时延 31.03 / 25.20 ms。它们包含采样、写入和设备响应，不能解释为单独的串口延迟。

| 记录 | 预测点 | 用途 | 反馈 RMSE / P95，tick |
| --- | ---: | --- | ---: |
| sweep2 | 62 | 慢速训练 | 0.71 / 1.30 |
| sweep3 | 156 | 慢速留出 | 1.07 / 2.02 |
| 12-19 010046 | 83 | 45 档训练 | 1.42 / 2.84 |
| 12-19 012334 | 25 | 45 档留出 | 2.17 / 3.21 |
| 12-19 014443 | 57 | 按 25/45 比例外推 | 18.48 / 33.27 |

仅在 014443 上分别重估有效加速度，闭合约 1,970、张开约 2,466 tick/s²，同段 RMSE 2.09 / 2.32 tick。该组只能作为敏感性对照。仍缺少另一条 25 档快动作和独立带载接触力数据。驱动只作离线输入，开度与负载读数不能唯一决定夹紧力。单测 3/3 通过。

<a id="sim-contact"></a>

## 2026-12-20 P2 · 自由块闭爪辨识与松爪反例

基于 `da76ecc`。[历史样本](../task2_visual_servoing/sim/data/grip_trials_20261218.json)来自原树 `outputs/p1-tcp-calib`，可在缺少原始日志时复算。带 `--history` 从三次 10° 原位开合和两次 25° 抬升前的原始记录重新提取，检查 40 mm 边长、基座、五轴零位及柔度。两种输入对 720 组排序完全相同。起始 XY 和偏航只用无遮挡 `p_before` 或 `pickup_cube_pose`，高度按桌面约束。三次撤回后无遮挡的 `p_after` 仅作独立对照，跳过指尖遮挡下的蓝块估计。三组实录均跳过裸桌自检。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=$(mktemp -d)
"$PY" -B -E -m task2_visual_servoing.scripts.fit_mujoco_contact \
  --history ../kaola-winter/outputs/p1-tcp-calib --jobs 8 \
  --output "$OUT/contact-grid.json" --candidate "$OUT/contact.json"
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_mujoco_contact \
  task2_visual_servoing.tests.test_mujoco_geometry
```

[动力学](../task2_visual_servoing/sim/dynamics.py)每个物理子步重放给定的五轴有效姿态和速度，柔度仅计算一次。前五轴附加惯量设为 1000，近似规定运动。夹爪在空载参考外叠加限矩位置驱动，铰轴附加惯量 0.00005，按等效惯量配阻尼，不重复施加原滞后和静摩擦。两块沿用各 20 g 假设，均为自由关节，无焊接或跟随。椭圆摩擦锥取法向力 >1 µN 的蓝块与两指接触，区分几何接近与实际承载。碰撞分类供 P1 与 P2 共用。每次重置后不指定物块轨迹。空载 1792 目标低于 1811 的拟合下界，夹爪每个检查点标记等效读数是否超出拟合区间。

[筛选脚本](../task2_visual_servoing/scripts/fit_mujoco_contact.py)按 `51dfa42` 采集流程和当时配置还原，45 档，15 tick/25 ms。10° 用闭合前后反馈在前 0.6 s 线性插值，25° 只有闭合末姿，固定姿态、假设从 2146 tick 开始。闭爪核验时间无逐次读数，统一取 0.8 s。`session-20261218-233700/gemini305_recording.avi` 左上角从 `cN_close` 到 `cN_post_open` 首帧分别为 218→252、576→610、940→972（0 起），标时差 3.45 / 3.40 / 3.21 s，按 25 ms 取整，约 10 Hz 录像有帧间不确定度。25° 另保持 0.5 s，未复现抬升。松爪按档位中点起步，1.2 s 末复测，未重放此后的回 Home。

- **筛选**　1 ms 步长。刚度 1/2/4/8/16 N·m/rad、有效摩擦 0.15/0.2/0.25/0.3/0.4/0.65/1/1.5、单指接触余量 0–2 mm 每 0.25 mm、接触时间常数 4/8 ms。仅按三次 10° 核验和保持末端双指承载缺失次数、核验读数 RMSE 排序。347 组均满足三次双指承载。[第一名](../task2_visual_servoing/sim/data/contact_20261220.json)为 16 / 0.2 / 1.25 / 8，部分时刻碰到假设的 0.5 N·m 力矩上限。余量作用于碰撞检测，不能解释为真实垫片厚度或真实夹力。
- **读数与位移**　对照 8 / 1 / 0 / 4 和候选在 10° 训练 RMSE 26.98 → 1.26 tick，25° 留出 18.95 → 7.36 tick。后两次实测均为 1817，模拟 1827.09 / 1819.57。三次松爪实测净位移 1.19 / 0.77 / 0.23 mm，模拟 1.70 / 2.11 / 2.25 mm。**按终点向量求偏差**，对照 2.15 / 2.21 / 2.24 mm，候选 2.84 / 2.81 / 2.34 mm。读数改善并未同时改善松爪位置，暂不识别唯一物理参数，不换算负载寄存器。
- **稳定性**　同一候选步长改成 0.5 / 1.25 ms，五次预测相对 1 ms 最大变化 0.91 / 0.37 tick。核验改为 0.75 / 0.85 s，最大变化 1.88 / 0.43 tick。接触与几何专项 18/18 通过，含自由落体、复位、读数隔离和错配时间拒绝。原树 `task2@133ffe6` 更新文档指引，未合并。

<a id="sim-stack"></a>

## 2026-12-20 P2 · 自由块转运、释放及撤爪

基于 `ed95498`。[整程脚本](../task2_visual_servoing/scripts/replay_mujoco_stack.py)从 P1 的 1,187 / 1,174 个路点仅接收阶段名和五轴角度。双块初始姿态来自场景，步骤中不写蓝绿块位姿。无视觉控制或实机连接，评分不回写规划器。仅 `encoder_stress` 把计划角当作未补偿指令经过空载模型，其他组规定前五轴姿态，均未模拟负载引起的五轴跟踪误差。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
OUT=$(mktemp -d)
for h in 0 20; do
  "$PY" -B -E -m task2_visual_servoing.scripts.replay_mujoco_stack \
    --riser-mm "$h" --suite --jobs 8 --output "$OUT/stack-$h.json"
done
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_mujoco_contact \
  task2_visual_servoing.tests.test_mujoco_stack
```

- **运动与评分**　[转运模型](../task2_visual_servoing/sim/transport.py)按 40 Hz、25 档、16 tick/周期闭向 1792，0.8 s 后抬升。开爪按持物窗口中点至 2150 的最小加加速度轨迹及 0.25 s 停留，回 Home 后另静置 1 s。无实际负载保护，发现异常仍继续仿真以记录后果。每个物理子步检查两指法向承载、开爪前提前碰绿、掉回桌面及撤爪再碰。记录闭爪结束和转运阶段的等效 tick、工具系滑移与转动，分离接触余量、反馈外推及超出持物窗口。最终按两块中心差、90° 对称偏航、层高、绿块漂移套用 3 mm / 2° / 8 mm 几何限值，另检查抬升超过一块边长、末秒持续支撑、最终速度 <1 mm/s、角速度 <1°/s 和倾角 ≤2°。这些是离线诊断条件，实机仍需负载及同帧 RGB-D 多帧验收。
- **同一模型单因素变化**　两种起始高度各 36 场，改变摩擦、块重、余量、驱动力矩、惯量、刚度、接触时间常数、步长、开合及编码器响应。蓝块初始 X/Y/偏航分别独立 ±2 mm/°，规划、框、垫台不动。两组双指承载无缺失分别 23 / 24，提前碰绿 11 / 10，未提起或掉回桌面各 5，撤爪再碰均 0。只有未加余量的基准组合终点几何合格（1.29 / 1.19 mm），却有单指失载、等效 tick 越界及提前接触。**全项 0/72**，这些是相关的敏感性实验，不可估算实机成功率。默认仅报告，`--require-pass` 单例返回 2，与并行版同结果。专项 8/8 通过。

| 默认对照 | 裸桌 | 20 mm 垫台 |
| --- | ---: | ---: |
| 闭爪移动 ΔXYZ (mm) | −0.48 / +3.46 / +2.79 | −0.48 / +3.46 / +2.79 |
| 转运两指承载 / 最大工具系位移 / 转角 | 100% / 1.68 mm / 3.00° | 100% / 1.66 mm / 2.99° |
| 开爪前 XY 偏差 / 倾角 | 1.91 mm / 9.54° | 1.91 mm / 9.53° |
| 开爪后 / 撤爪后 / 稳定 XY 偏差 (mm) | 5.753 / 5.754 / 5.755 | 5.865 / 5.866 / 5.867 |
| 稳定相对偏航 / 层高 / 绿块漂移 | +0.03° / 39.93 mm / 0.003 mm | −0.07° / 39.93 mm / 0.003 mm |
| 无指同姿 / 放平同中心 / 放平同最低角净空 (mm) | 5.50 / 1.71 / 1.81 | 5.47 / 1.72 / 1.82 |

**反事实对照**　默认裸桌首次叠放接触 18.894 s，双指首次都无力 18.929 s，活动指于 18.931 s 重新接触，至 19.046 s 才完全退出。1 µN 分类阈值出现 23 次间断，含数值抖动，不能解释为 23 次真实撞击。保留逐步首末事件和约 10 ms 的开爪轨迹。在另一个物理状态中复制开爪前两块的位姿及速度，把手臂置于 Home，演算 1 s。保持倾斜时大部分偏差仍在，水平放置后显著缩小。两种高度各 31 组满足重放条件，同姿几何合格各 1，放平同中心 28 / 27，放平同最低角净空 26 / 25。此诊断不可当作可执行的放平动作。默认裸桌改步长为 0.5 / 1.25 / 2.5 ms，稳定偏差 5.75 / 5.97 / 4.96 mm。应先核实真实夹持姿态和夹指接触形状，不能按模拟偏移直接改 PBVS 或 TCP。

<a id="sim-real-load"></a>

## 2026-12-20 P2 · 12 月 19 日历史带载回放

基于 `811f727`。[读取器](../task2_visual_servoing/sim/recorded_rgbd.py)只读原树 `outputs/task1-so101-runs` 与 `outputs/gemini305-grasp-diag`。对照三次相同硬件、不同于 Task 2 竖直叠放的桌面抓取。这些运行没有用于 12 月 18 日接触参数筛选。010046 的开合片段曾用于 F6 空载训练，另两条曾用于空载留出与跨档复核，不能视作整套模型的全新盲测。

```bash
PY=../kaola-winter/.venv-arm/bin/python
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
ROOT=../kaola-winter/outputs
OUT=$(mktemp -d)
"$PY" -B -E -m task2_visual_servoing.scripts.align_recorded_rgbd "$ROOT" \
  --jobs 3 --output "$OUT/host.json"
"$PY" -B -E -m task2_visual_servoing.scripts.replay_recorded_transport "$ROOT" \
  "$OUT/host.json" --output "$OUT/transport.json"
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_recorded_rgbd
```

**时标**　[配对与观察脚本](../task2_visual_servoing/scripts/align_recorded_rgbd.py)以开始事件带时区的主机时间减 `elapsed_s` 为零点，逐帧读取 `wall_unix_s`、设备时间及单调时间。校验 Default、SW_TD1、12 月 11 日封板和 1280×800，原始 uint16 D2C 用各自比例尺和 1280 档视差校正一次。三组 1,131 / 1,319 / 1,706 个有效深度比例达标的帧，约 10 Hz，帧间偶有缺失。空爪段工作区投影内按 12 px 间隔采样，选相隔四个反馈点工具移动 ≥4 mm 的帧，只比较基座 Z>60 mm 的机械臂与实测前景。考察接收时间减 −60 至 +200 ms，步长 20 ms。在有效像素上用深度差 ≤10 mm 的交集除以轮廓并集，取帧均值。46 / 25 / 57 帧的最优值都在 60 ms，较零偏移分别从 0.438 / 0.433 / 0.491 提升到 0.486 / 0.494 / 0.517。`--stride 8` 与 `--device-clock`（各自独立复算，后者消除相对接收抖动）同为 60 ms。分阶段最优点 40–140 ms，包含位姿误差与运动方向影响，只作同批录像对照。未套用腕部 56 ms 或更改 Gemini 参数。

**输入和留出**　静止窗口各抽 7 帧，用固定桌面高度、RGB-D 轮廓及测高复核，至少 4 帧合格，位置跨度 ≤2.5 mm、偏航跨度 ≤3°。两次起始窗口中心差 0.22 / 0.15 / 0.18 mm。只用第一窗初始化平放蓝块，移开绿块并移除未知框壁。[回放脚本](../task2_visual_servoing/scripts/replay_recorded_transport.py)用实际五轴角和夹爪命令重建 520 / 259 / 701 条轨迹采样，时标就近取 1 ms 网格。同动作内由下一行目标恢复当前写入。F6 只从首行反馈起步，后续实测仅用于评分。中断组止于最后反馈。无相机或串口操作。

| 运行 / 外置录像 | 持物反馈数 | F6 基准 → 候选 RMSE (tick) | 撤离落点偏差 / 偏航 | 运动观察可用 | 相对 RGB-D 中心 / 法向中位差 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 010046 / 005950 | 272 | 15.66 → 1.37 | 1.69 mm / −2.70° | 69/69 | 5.15 mm / 11.00° |
| 012334 / 012210 | 25 | 8.48 → 1.37 | 抬升中止，未评分 | 5/6 | 3.38 mm / 12.16° |
| 014443 / 014300 | 333 | 17.90 → 0.83 | 2.28 mm / +1.39° | 60/84 | 3.15 mm / 6.13° |

- 持物从抬升首帧到开爪前，不含闭爪加速段。三次闭爪最后一条反馈偏差 +2.27 / +0.84 / +7.72 tick。对照无余量模型两次落点偏差 3.31 / 161.59 mm。候选换第二起始窗为 1.65 / 2.23 mm，缩到 0.5 ms 为 1.67 / 2.27 mm。落点是模拟与实拍物块中心的差，区别于实机对橙框中心的偏心。
- 运动段以历史反馈插值的 FK 作初值，用六参数 RGB-D 立方体模型和遮罩，保留置信度 ≥0.35、IoU ≥0.55、通过可见性条件且有拟合倾角的帧。取顶面中心沿名义边长的一半退回几何中心。法向比较不混入 90° 对称偏航。40/60/80 ms 三档下两次完整运动的法向差中位数分别约 10.9–11.0° / 6.1–7.4°。换设备时标的 60 ms 分别 11.13° / 6.50°。这批拟合受 FK 先验、刚度和遮挡影响，不能作为独立倾角真值。实录工具测试 5/5 通过。

<a id="sim-sync-replay"></a>

## 2026-12-20 远伸静止蓝块 · 同步实录配对

复核 `task2@0ef5f8a` 记录的三次开流，原始采集基于 `133ffe6`。只读取相邻工作树的已存数据。本树的顶面检测函数、轮廓拟合和所用标定与该次采集一致。没有引入另一分支的悬停控制修复。以 `pick_sample` 的 `gemini_frame_s` 核验文件名、NPZ 时间和有解时的估计时间。每个文件只取首次使用，直接读取保存的 BGR、已校正 float32 深度和当时的机器人遮罩，不重复视差校正，不拿腕部曝光时的关节角重建外置遮罩。

| 实录 | 用途 | 周期 | 首次出现的 RGB-D | 顶面 XYZ 复现 | TCP 高度 mm |
| --- | --- | ---: | ---: | ---: | ---: |
| 185522 | 独立静臂基准 | 60 | 58 | 58 | 139.691 |
| 185600 | 悬停跟踪 | 605 | 605 | 605 | 97.139–139.691 |
| 185808 | 悬停及掉高 | 55 | 54 | 54 | 87.486–102.278 |

首段第 1 周期无 Gemini 配对，第 19 周期与末段第 3 周期分别复用了本段的既有图像。717 帧坐标均与三位小数日志一致。659 帧评估集按 `read_end_s - gemini_frame_s` 统计的帧龄中位 60.88 ms、最大 87.03 ms。85–90 mm 有 18 帧，90–95 mm 有 21 帧，85 mm 以下没有同步实拍。机器人遮罩与基准轮廓的重叠占轮廓面积最大 0.196%，只衡量遮罩覆盖，无法据此排除真实遮挡。

<a id="sim-sync-methods"></a>

## 2026-12-20 顶面和轮廓 · 同帧对照与缺测复核

假定三次开流期间蓝块静止且未重摆。对静臂段独立求各方法 XYZ 中位数，顶面为 (321.10, 139.74, 38.12) mm，轮廓为 (317.71, 140.30, 38.13) mm，按 90° 对称求轮廓平均偏航 2.21°。以此衡量后两段的重复性。沿用外置观测有效性和 7.5 mm 三维位移窗，不运行闭爪授权或轨迹控制。各分位数只统计有解帧，缺测另列。

| 同帧方法 | 窗内 / 659 | 缺测 | 偏移中位 / P95 / 最大 mm | 85–90 mm 窗内 / 18 |
| --- | ---: | ---: | --- | ---: |
| 当前顶面 | 659 | 0 | 1.604 / 3.723 / 6.503 | 18 |
| 低位轮廓，先验起算、自由估高 | 489 | 170 | 1.148 / 2.682 / 3.577 | 12 |
| 同一遮罩，无解才以 2 px 内腐蚀重试 | 541 | 118 | 1.152 / 2.685 / 3.577 | 14 |
| 无先验轮廓，顶面测高 | 659 | 0 | 0.957 / 2.448 / 4.592 | 18 |

- **同帧复核**　四法共同有解的 489 帧中，顶面、低位轮廓、无先验轮廓的偏移中位为 1.462、1.148、0.945 mm。对应与腕部 XY 差中位为 6.499、4.529、4.623 mm。腕部与外置有时差，且可能共享测高，均非独立真值。无先验模式还改变了 Z 估计方式，不能将改善单独归功于去掉先验。
- **失解原因**　对 170 帧回查 `fit_cube_pose_rgbd` 的拒绝分支，167 帧侧面残差中位超过 2.5 mm，另 3 帧整体表面残差超过 2.5 mm。没有放宽门限。2 px 对照沿用完整遮罩，未复原 `bounded` 的局部恢复。现有证据支持将无先验轮廓用于顶面清晰时的离线对照，不能据此切换实机定位。
- **低位合成**　18:49 的 89 个 `descent` 点只有日志。借用 18:55 轮廓 XY 和偏航、标称顶高 37.6 mm、拟合 2146 tick 开度，按各点 `joint_deg` 合成同步无噪声前景。各方法只从合成静臂图取锚。静止均在窗内。277 和 339 号在遮罩后各剩 2,418 / 2,439 个合成可见蓝块像素，未复现实机缺测。两点各注入 23 个异常，顶面法在 277 号将 225° 的 8 mm 平移估为 7.224 mm，落入窗内。两种轮廓及受限恢复均为 0/46 误放行。此为外置单点反例，不能推断真实下探行为或缺测根因。下一步仍需在 75–81 mm 附近及更低处取得同帧实录与独立移位真值。

**复现**　在仿真树根目录离线执行。报告位于本树 `outputs/task2-sim-jaw/session-20261220-p1/`，另有本机拒绝分支跟踪 `fit-trace.json`。仅合成对照需要 MuJoCo。

```bash
P=../kaola-winter/.venv-arm/bin/python
O=../kaola-winter/outputs/task2-so101-runs
T=task2_visual_servoing
"$P" -B -m $T.scripts.replay_sync_low_view "$O"/run-20261220-185522-* \
  "$O"/run-20261220-185600-* "$O"/run-20261220-185808-* > sync.json
"$P" -B -m $T.scripts.render_logged_descent sync.json "$O"/run-20261220-185522-* \
  "$O"/run-20261220-184914-* "$T"/sim/data/empty_jaw_20261220.json > render.json
"$P" -B -m unittest $T.tests.test_sync_low_view $T.tests.test_low_view
```

<a id="sim-pick-contour"></a>

## 2026-12-20 实机分支更新后的同图复核

任务期间 `task2` 新增 `feafd60`。采集时的顶面法、上节仿真树的无先验轮廓和实机新启用的 `fit_contour=True` 是三条不同路径。按 `git show feafd60:task2_visual_servoing/perception/<模块>.py` 单独装载 `gemini305_rgbd` 与 `cube_model_rgbd`，沿用上节数据和判定，只替换离线检测函数，启用新轮廓。未合并该分支的单抓可见路径或 F5 保护。

- 新版静臂锚为 (317.68, 140.09, 38.12) mm。18:56 为 603/605，18:58 为 54/54，合计 657/659 在窗内。有解帧三维偏移中位 / P95 / 最大为 0.922 / 2.465 / 4.626 mm。18:56 第 254、263 周期在约 100 mm 高处无解。两者轮廓 IoU 均超过 0.91，全内缩点表面残差中位 3.035、3.171 mm，被 3 mm 检查拒绝。这两帧在实机分支取的最后 250 帧以外，与该分支 250/250 结果一致。保留门限。
- 另取 `190909-SCqi3q` 静臂 90 周期，以同一方法去重，外置独立帧 68/68 复现当时的 XYZ 日志。18:49 姿态合成对照中新版静止 89/89、异常误放行 0/46。仅覆盖几何和单帧判据，未验证实机运动。
- **跨摆位反例**　沿用[18:42 摆位](#sim-live-guard)的旧几何路径和观测判据，单独替换为 `feafd60` 检测器。静止通过 92/149，另 57 点无解。异常中 1/299 落窗，索引 291 沿基座 −X 平移 8 mm，测得 7.482 mm，置信度 0.511，同点静止为 0.111 mm。原先的 8 个反例均已拒绝。新反例仅比门限小 0.018 mm，应保留原保护和已知位移实测，不能当成新版单抓规划会执行此步的证据。
- **复现记录**　本机 `outputs/task2-sim-jaw/session-20261220-p1/` 中 `latest.py`、`reject.py`、`field.py` 分别复现同图检测、两帧残差和跨摆位反例。输入为上节 `sync.json`、同名原始记录及隔离目录 `feafd60/` 下从该提交只读提取的两模块。根目录设 `W=$PWD/outputs/task2-sim-jaw/session-20261220-p1`、`O=$PWD/../kaola-winter/outputs/task2-so101-runs` 和 `PYTHONPATH=$PWD` 并导出，依次用相邻树 Python 运行 `"$W/latest.py" sync`、`"$W/latest.py" render`、`"$W/reject.py"`、`"$W/field.py"`。结果在 `sync-feafd60.json`、`render-feafd60.json`、`reject.log` 和 `field-feafd60.json`。后两份合成 JSON 沿用旧的字段名 `top` 或评分字段，实际检测器为新版。

<a id="sim-release-view"></a>

## 2026-12-20 22:07 释放取景与静态检查

组长确认设备已释放、静止空爪、定位未变，仅做只读检查。在仿真输出目录用 `git archive` 提取 `task2@7272644` 的 Task 2 模块，使用相邻树解释器，运行 `python -B -m task2_visual_servoing.scripts.check_green_cube_rgbd --frames 15 --save green_check.png --save-plane startup_plane.npz`。证据在本机 `outputs/task2-sim-jaw/session-20261220-2207-static/initial/`。未开串口或腕部相机，Gemini 已释放。

- **静态实测**　848×530 单次启动，带块桌面法向差 0.241°、高度差 −1.245 mm、内点率 55.0%。15 帧有效深度比例中位数 83.45%，汇总图有双块线框。绿块中心 XY (299.30, 10.72) mm、顶面 Z 38.96 mm、偏航 7.85°、IoU 0.862。与 18:42 摆位分开记录。
- **框壁估计**　按[前次方法](#sim-live-layout)，橙框外角 (218,374)、(282,283)、(376,311)、(325,417) px，假定框顶 Z 7.6 mm、内宽 100 mm。最近间隙估计 1.83 mm，四角各坐标 ±2 px 的 256 组重算为 −1.26 至 4.91 mm。无法确认是否贴壁，未经居中复核不作侧推基准。该间隙与仿真夹指间隙是两个不同量。
- **采集边界**　首张手机照中近侧指尖与蓝块重叠，无法判定接触。需从能分辨左右两指的方向取景。`task2@7272644` 的 `--sync-frames` 只覆盖 M2.1，联动进入 M2.2 前关闭腕部流。释放确认后配置等待 0.25 s。若后续由实机负责人安排受监护验证，先确认同一取流进程能留存 M2.2 原始 RGB-D 与运动时标。用侧视连续录像核对开爪前、开爪后未上提、撤离落稳后三段。手持单视角只作投影和时序旁证，不能证明三维净空或真实倾角。

<a id="sim-release-center"></a>

### 22:11 居中与分窗对照

手机第二视角两指左右分开，后续保持方向、降低镜头并将橙框与上方撤离区同时入镜。组长将绿块移到框中。仅开启 Gemini，沿用上节版本和配置。本机同一输出目录的 `static_rgbd.py` 用 `Gemini305Stream.start(save_plane=...)` 自检，在 `get_latest_frame()` 取 30 个严格递增时标的帧后关闭流。在 `centered/static.npz` 保存 BGR、已做视差校正的毫米深度、单调时间、内外参与 ROI。复算时用相邻树解释器、`PYTHONPATH=$PWD/ref`，在输出目录运行 `python -B spread.py`、`python -B center_gap.py` 和 `python -B verify.py centered`，不重复做深度校正。

- **实测**　带块平面法向差 0.254°、高度差 −1.370 mm，内点率 53.4%。帧跨度 0.966 s，最大间隔 59.7 ms，有效深度中位数 83.84%。绿块 30/30 有解，融合 XY (308.24, −16.29) mm、顶面 Z 38.89 mm、偏航 2.88°。按原框角估计最近间隙 21.63 mm，扰动范围 18.96–24.10 mm。只说明远离框壁。
- **静止对照**　每 10 帧一组，绿块 XY 中位数为 (308.15, −16.42)、(308.45, −16.28)、(308.00, −16.25) mm。单帧距融合 XY 最大 3.50 mm，不能据单帧变化认定侧推。用 `verify_stacked_cubes_rgbd` 分别带 30 帧融合绿块先验和无先验复算，未叠放时两种方法均 0/3 窗通过，上层蓝块有效帧均为零，符合预期。窗口同源，不代表独立试次。

<a id="sim-release-manual"></a>

### 22:12–22:13 人工叠放与遮挡

组长人工叠放并报告绿块轻微偏移，取走蓝块时确认未碰绿块和框。按上节方法独立开流至 `manual/` 和 `uncovered/`，两次桌面检查均通过。3 组共 90 帧尺寸、时标递增及标定一致性通过。叠放时普通桌面诊断因下层顶面被遮挡未检出绿块，返回 1，数据已保存。改用 `task2@7272644` 的叠放验收函数复算，同目录依次运行 `python -B verify.py manual`、`python -B windows.py`、`python -B compare.py`，环境同上。第二项读取验收函数返回时的中间值，核对 6 个报告与直接调用完全一致。

| 以居中绿块为先验 | 配对帧 | 偏心 mm | 相对偏航 ° | 层高 mm | 窗内相对 XY / 偏航 / 层高极差范数或跨度 |
| --- | ---: | ---: | ---: | ---: | --- |
| 1–10 | 10 | 0.70 | 2.52 | 36.82 | 2.40 mm / 4.27° / 2.33 mm |
| 11–20 | 9 | 1.32 | 1.99 | 36.64 | 2.93 mm / 7.16° / 5.64 mm |
| 21–30 | 10 | 1.05 | 1.52 | 34.86 | 2.94 mm / 10.51° / 5.70 mm |

三个窗口上述三项波动均超过 2 mm / 2° / 2 mm，首窗偏航也超过 2°。无先验时 25/30 配对，三窗均不稳定。移开蓝块后，绿块 30/30 有解，融合 XY (308.06, −16.52) mm、顶面 Z 38.61 mm、偏航 1.54°。前后 XY 差 0.295 mm、偏航差 −1.34°，量级与静态波动重叠，不能作为实际移动真值。用移开后绿块作为事后先验，30/30 配对，偏心 0.72 / 1.47 / 1.32 mm，仍 0/3 窗通过。此次对照不能验证抓放、侧推或夹指净空。保留原门限，先检查遮挡下测高和偏航波动。

<a id="sim-stack-jitter"></a>

### 2026-12-20 分离彩色和深度波动（仅离线）

[复算脚本](../task2_visual_servoing/scripts/analyze_stack_jitter.py)与[诊断模块](../task2_visual_servoing/sim/stack_jitter.py)读取上节三个静态序列，使用保存的校正深度、单调秒时标和 848×530 标定。前后无遮挡各 30 帧独立复算，只有叠前绿块作为先验。单线程临时观察本树验收函数的拟合返回值。原始三窗报告逐字段复现 `task2@7272644` 的 `manual/verification.json` 中 locked 组。未合并分支或修改控制和感知代码。

**分通道对照**　用人工叠放序列的第 1–10 帧逐像素中位数构造固定彩色图或固定深度图，与后 20 帧的另一通道配对。另测每 10 帧取深度中位数，只取有效数过半的像素且保留当帧空洞。四种方法在后两窗共同配对 19 帧，原始组第 17 帧缺测。按相同时间点计算总体标准差，偏航按四倍角圆均值展开。各窗来自同一秒，固定通道仅用于定位敏感性。

| 输入 | 绿 / 蓝偏航标准差 ° | 相对偏航标准差 ° | 层高标准差 mm |
| --- | --- | ---: | ---: |
| 原始 | 2.86 / 1.61 | 2.64 | 1.88 |
| 固定彩色 | 2.40 / 1.67 | 2.82 | 2.14 |
| 固定深度 | 0.72 / 0.48 | 0.76 | 0.80 |
| 整窗深度中位数 | 0.67 / 0.68 | 0.97 | 1.04 |

**限制**　当前拟合对深度变化敏感，不能单独归因为传感器噪声。叠放时原始三窗绿块顶高估计中位数 41.25 / 42.09 / 42.86 mm，无遮挡前后 38.89 / 38.61 mm。优先排查顶面不可见时的侧面拟合和深度残差。整窗深度中位数虽将相对 XY 极差范数压至 0.46 / 1.16 / 0.92 mm，但偏航跨度 4.07 / 2.79 / 3.11°、层高跨度 3.47 / 3.54 / 3.20 mm，仍全部超限。不能用重复的深度数据证明多帧稳定。

**反例**　沿用轻量 GeminiRenderer，绿块 XY (308, −16) mm、偏航 3°，关闭噪声。对齐通过。蓝块单独 X 或 Y 移 6 mm、转 5°、升 10 mm、沿视线升 10 mm，各测全窗和仅末帧。原始 10/10 异常均拒绝。整窗深度中位数只拒绝 9/10，末帧 (5.58, 5.05, 10.00) mm 位移被掩盖。该合成反例检验观测突变，不代表自由块轨迹或真实漏检率。不采用此滤波替换原始验收。

**复现**　本轮 86 项测试中 85 项直接通过，另 1 项历史 HSV 用例在内存中重定向素材目录到相邻树后通过。从本树根目录运行，实录和报告保存在 Git 忽略目录，合成对照无需实录。报告中 `pairs` 按绿、蓝记录顶面 X/Y/Z（mm）和偏航（°），缺测保留 null，索引从 0 开始。

```bash
PY=../kaola-winter/.venv-arm/bin/python
R=outputs/task2-sim-jaw/session-20261220-2207-static
mkdir -p "$R/analysis"
"$PY" -B -m task2_visual_servoing.scripts.analyze_stack_jitter --captures "$R" --output "$R/analysis/replay.json"
"$PY" -B -m task2_visual_servoing.scripts.analyze_stack_jitter --challenge --output "$R/analysis/challenge.json"
"$PY" -B -m unittest task2_visual_servoing.tests.test_stack_jitter task2_visual_servoing.tests.test_m22_pbvs
```

<a id="sim-live"></a>

## 2026-12-20 现场恢复与实测

按组长要求恢复设备。实机入口只读使用相邻树 `task2@133ffe6` 的 Python 3.12 环境和代码，包含串口互斥、质量加权桌面拟合、同步诊断。未合并至本树。新记录均在本树忽略目录 `outputs/task2-sim-jaw/session-20261220-1840-live/`，下文时间为北京时间。原树已有的未跟踪材料未修改。

- **USB 与时标**　核对序列号后用 `usbipd` 将 Gemini 305（2-2）和从臂 CH343（3-1，尾号 0526，`/dev/ttyACM0`）接入 WSL2 Ubuntu。腕部相机 3-3 枚举后从 WSL 释放，按现有 `dshow:USB HD Camera` 从 Windows 取流，保留 56 ms 配置。丢弃 5 帧后 61 帧 1280×720 接收频率 30.06 Hz，重复计数 0，间隔 p50/p95 为 31.93/48.16 ms。此为独立取流，不能代替闭环周期。
- **空桌**　初查 `survey/` 的桌面通过，未摆绿块故 `check` 退出 1。随后按实机手册 `#table-only` 独立启动 `check_green_cube_rgbd --plane-only --save-plane <新路径>` 五次（`empty-1` 至 `empty-5`）。848×530、30 Hz、Default + SW_TD1、AE/AWB、每窗 15 帧，5/5 通过，法向差 0.100–0.220°、高度差 0.076–0.225 mm、内点率 83.09%–84.00%。`replay_bare_table` 重放含初查的 6 个 `startup_plane.npz`，逐项与现场报告相同。平面检查无法确认水平平移与面内旋转。
- **预检与取证范围**　`run_task2_pick_stack --dry-run` 分别带和不带 `--pick-only` 均通过，抓取 0°，全程预检悬停 15°、落位 0°、撤离 13 点。只是离线路径检查。现有 `--sync-frames` 只在 M2.1 调用观测时记录双路帧，闭爪循环、带载抬升及 M2.2 释放并不连续存帧。不能将后续配对通过当作已测侧推、滑移或落稳。

<a id="sim-live-blocks"></a>

### 18:42 双块检查与静臂采集拦截

组长确认已摆块、定位未变、从臂有电并有人监护。使用上述相同档位与门限，独立启动 `check_green_cube_rgbd --save green_check.png --save-plane startup_plane.npz` 五次，每次取 10 帧，目录 `blocks-1` 至 `blocks-5`。五轮桌面及绿块高度均通过，蓝绿线框可见，色相分位间隙 10–12，绿块顶面 Z 为 38.66–39.33 mm（基座系，标称 37.6），IoU 0.844–0.852。法向差依次 0.574/0.579/0.731/0.537/0.976°，高度差 −1.405 至 −0.776 mm，内点率 54.60%–65.04%。第 5 窗接近 1° 上限，五窗离线重放均与实测报告一致。场景变化与误差相关，不能据此推断支架移动。

18:43 按实机入口 `run_task2_pick_stack --pick-only --observe-samples 360 --compare-frames` 配合 `--motion-log`、`--save-plane` 和 `--save-overlay` 启动只读采集（`observe/`）。平面通过（0.474°），CUDA Graph 就绪。初次姿态检查报 `TCP is outside the calibrated workspace`，尚未进入观测循环。日志无 `pick_sample`，没有存图、配对或实机闭环结果。

随后在新版串口互斥下只读复核（`posture-1.log`），当时六轴力矩均关闭、状态码全零，健康检查通过。五轴角约 (73.80, −92.79, 86.24, 82.59, −90.33)°，F6 为 2146 tick。正解张爪/闭爪 TCP 分别为 (59.02, −91.89, 22.67) 与 (62.72, −91.38, 22.96) mm，X 均小于工作区下限 160 mm。配置 Home 张爪 TCP 为 (212.15, −5.02, 145.05) mm，**只算了正解，未从折叠位执行归位**。保留起姿保护，不从该姿态直接启动追抓。

18:44 组长需使用从臂做其他测试。已退出采集并确认串口、两路相机均已释放，USB 接入方式不变。上述读数仅代表交接前。待组长明确交还后，重新检查独占、现场净空、定位标记与实际起姿，再复测双块和 `observe 360 --compare-frames`。按实机手册核查配对、周期与时效，受监护逐级验证，未完成项见下文。

<a id="sim-live-layout"></a>

### 18:42 摆位复算与桌面法向敏感性（离线）

输入来自上述五次独立开流，同一摆位。实机脚本只报绿块数值，蓝块仅有诊断线框。按 848×530 封板内参、畸变及外参，对 `green_check.png` 中青色线框用 40 mm 直立方块 12 条棱的投影拟合 XY、偏航和顶面 Z。取顶面初值 (365,347)、(387,315)、(422,332)、(401,366) px，Z=37.6 mm。用同法反读绿线框，与已有日志 XY 差最大 0.36 mm，只检验读图一致性。蓝块拟合顶高 35.76–36.94 mm；启动窗口按方块局部 XY 向内缩 4 mm，已校正稀疏点的 Z 中位数 34.85–37.14 mm。两者采样时刻不同，不作高度真值，未用深度估倾角。

橙框顶面外缘近似取 (185,337)、(262,258)、(343,296)、(276,387) px。去畸变后交于 Z=7.6 mm 平面，以四角均值及四边方向按 90° 对称平均。外边长回算约 116–118 mm，有读图偏差。采用模型 100 mm 内宽，绿块四角变换到框系后取距内壁最小值。五次为 13.71、13.43、13.10、13.18、13.27 mm。每个框角的 u、v 各扰动 ±2 px，256 种组合 × 5 组绿块，间隙 9.58–16.29 mm。只评估读点变化，不含尺寸、外参等系统误差。本次画面未见粉框，未验证旧摆位实物是否贴壁。

**平面复查**　用 `task2@133ffe6` 的 `check_bare_table_plane` 重放 10 个启动窗口。固定每窗的 MSAC 初值、分档深度范围及评分点集。下表为各 5 窗相对封板法向的夹角中位数（度）。初值为原 5 轮精修，后四列再精修 12 轮。时域项包含有效比例和深度 MAD，纹理项用首帧局部灰度标准差。

| 场景 | 初值 | 等权 | 仅时域 | 仅纹理 | 现行组合 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 空桌 | 0.397 | 0.393 | 0.250 | 0.309 | 0.116 |
| 摆块 | 0.112 | 0.124 | 0.389 | 0.334 | 0.579 |

诊断对照仅将指定区域的精修质量权重置为 `1e-8`，保留全部评分点。按采样射线交桌面后在框系的最大绝对坐标取 44–76 mm 环带，五次摆块法向差中位数降至 0.383°，最大 0.452°。改用 48–68 mm 窄带中位 0.456°，镜像至桌面另一侧为 0.640°，只降两块各自中心 ±36 mm 方区为 0.567°。第 5 窗现行 0.976°，宽带对照 0.383°，只降两块反达 1.007°。本轮法向对橙框附近的点较敏感，不能区分框边、阴影和桌面纹理。保留现行保护，不按结果挑选权重或遮罩。后续可在固定光照和机位下做空桌、仅框、仅双块、框加双块的分组采集。

本机 `session-20261220-1840-live/` 下的 `layout.py`、`solve.py` 与 `solved.json` 用于线框复算，`diagnose.py`、`fixed.py` 及 `quality.json`、`fixed.json` 用于平面对照。读取 `startup_plane.npz` 不重复校正深度。仅保存于本机，未提交现场图像。

<a id="sim-live-guard"></a>

### 本次摆位的下探观测与 8 mm 位移反例（离线）

使用[下节](#sim-live-stack)中位摆位、848×530、2146 tick 空爪映射、`solid` 同色前景、种子 7。取蓝块偏航 −19.78° 的等价角 70.22°，核对 149 个下探点的五轴角逐项相同。按 `compare_plunge_guards` 独立检查每个点，即使前一点拒绝也继续离线评分。每种定位方法只从各自悬停测量取锚点，守卫不读仿真位置。下表统计的是**单点判据**，不能据此计算闭环失败率。

| 输入 | 现行顶面法静止通过 | 现行异常误放行 | 完整 FK 轮廓和 bounded 静止通过 | 两种轮廓各自异常误放行 |
| --- | ---: | ---: | ---: | ---: |
| 同步、无噪声 | 56/149 | 未注入 | 149/149 | 未注入 |
| 深度噪声、边缘空洞、模糊 | 56/149 | 未注入 | 149/149 | 未注入 |
| 同步、每 13 点及末点 | 5/13 | 8/299 | 13/13 | 0/299 |
| 上述噪声、反馈滞后两路点，最大差 1.055° | 5/13 | 8/299 | 13/13 | 0/299 |

**实机分支代码复算**　`current_guard.py` 从 `task2@133ffe6` 导入检测、FK 掩膜、状态机和配置，禁用设备入口，从仿真树仅补充离线工具。用无噪声输入核对 149 个静止点与 299 个独立故障，共 448 次 `final_grasp_observation_ok`。按 40 Hz 规划点构造反馈历史，分别计算单姿掩膜和现行 30 ms 延迟双姿掩膜，本次两者掩膜与判定均相同。这未模拟真实总线、相机相位和闭环动作。

- 现行顶面法静止时在 295–387 号点连续缺估计，首个缺失点张爪 TCP 高约 41.94 mm，末点约 19.60 mm。末点合成可见蓝块 1,247 px，完整 FK 遮罩后仍有 623 px。同步静止时 `bounded` 全部使用完整 FK 的轮廓结果，未触发局部恢复。
- 两组压力测试出现相同的 8 个反例。按索引和基座 XY 方向列出，239（45°、90°、225°），252（225°、270°），265（225°、270°），278（270°）。同步时注入 8 mm，估计相对锚点仅 4.672–7.495 mm，未超过 7.5 mm。索引 265 的 225° 移块最明显。过期、未来帧、撤块、无颜色、无深度与 12 mm 移块均被拒绝。不能把顶面法的绝对定位误差直接当作相对位移。
- **现场下一步**　先恢复工作区内静臂采集。通过后单独做悬停与已知位移的无闭爪复核，优先检查上述点位附近的遮挡。对比完整 FK 轮廓、当前顶面法和受限恢复，独立核对位置、时效与拒绝原因。实拍静止与超限移块未复核前，保持原保护，暂缓本摆位自动下探。没有把仿真候选写入实机。

**复现**　在仿真树根目录运行以下同步异常抽样，`patch` 只在离线调用中替换脚本默认的场景摆位。去掉 `every=13, faults=True` 得逐点静止对照。加 `noise=True, lag_steps=2` 得滞后压力对照。

```bash
../kaola-winter/.venv-arm/bin/python -B -E - <<'PY'
from dataclasses import replace
import json
from pathlib import Path
from unittest.mock import patch
import cv2
from task2_visual_servoing.scripts import compare_plunge_guards as g
cv2.setNumThreads(1)
fit = json.loads(Path("task2_visual_servoing/sim/data/empty_jaw_20261220.json").read_text())
scene = g.Layout((308.04, 82.34, 70.22), (292.38, -70.95, 24.91), None, (289.59, -61.20, -17.38))
with patch.object(g, "Layout", lambda **kw: replace(scene, **kw)):
    report = g.compare(fit, yaw_deg=70.22, every=13, faults=True)
print(report["summary"])
PY
```

**证据目录**　`session-20261220-1840-live/` 下 `low-*.json` 为四组对照，`current-guard.json` 为实机分支离线判定，`summary.json` 汇总本轮实测和模拟。使用 `sha256sum -c checksums.sha256` 可在该目录核验本地资料。仿真树 `test_low_view`、`test_mujoco_geometry`、`test_mujoco_stack` 共 25/25，实机分支 `test_bare_table`、`test_pick_recording` 共 16/16。软件回归不代表现场验收。

<a id="sim-live-stack"></a>

### 本次摆位的撤离与落稳对照（离线）

在 `codex/task2-sim@02999a6` 对应的仿真代码上重放上述五次估计和逐分量中位摆位。坐标为基座系 XY（mm）及面内偏航（°），两块平放，边长 40 mm，标称顶面 Z=37.6 mm。起点用配置 Home，不含现场折叠位到 Home 的运动。命令在仿真树根目录执行。

```bash
../kaola-winter/.venv-arm/bin/python -B -E - <<'PY'
from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.sim.scene import Layout
from task2_visual_servoing.sim.trajectory import planned_samples
from task2_visual_servoing.scripts.check_mujoco_trajectory import replay
from task2_visual_servoing.scripts.replay_mujoco_stack import Case, run
cfg = load_config()
layout = Layout((308.04, 82.34, -19.78), (292.38, -70.95, 24.91), None, (289.59, -61.20, -17.38))
p1 = replay(cfg, layout, "848x530", stride=2)
print(p1["samples"], p1["first_forbidden"], p1["peak_contacts"].get("forbidden"))
seq = [(s.phase, s.q) for s in planned_samples(cfg, SO101Kinematics(cfg), layout)]
p2 = run(cfg, layout, seq, [Case("nominal")], 1)[0]
print(p2["checks"], p2["states"]["settle"]["relative"])
PY
```

| 估计来源 | 蓝块 X, Y, 偏航 | 绿块 X, Y, 偏航 | P1 撤离最大穿透 mm | P2 开爪前 → 落稳偏心 mm |
| --- | --- | --- | ---: | ---: |
| 1 | 307.96, 82.19, −19.36 | 292.52, −70.54, 25.07 | 1.086 | 1.83 → 5.64 |
| 2 | 308.04, 82.34, −19.78 | 292.34, −70.78, 25.04 | 1.084 | 1.82 → 5.63 |
| 3 | 308.19, 82.40, −20.27 | 292.38, −71.16, 23.84 | 1.003 | 1.84 → 5.71 |
| 4 | 307.39, 82.14, −19.72 | 292.67, −71.19, 23.29 | 0.969 | 2.07 → 5.65 |
| 5 | 308.04, 82.37, −20.44 | 292.34, −70.95, 24.91 | 1.072 | 1.82 → 5.69 |
| 中位 | 308.04, 82.34, −19.78 | 292.38, −70.95, 24.91 | 1.076 | 1.82 → 5.60 |

- **规定轨迹**　中位摆位 1,224 个采样点。首次禁止接触在撤离索引 911，固定指尖碰蓝块，954 达到峰值。五次估计各 45–46 个撤离点报告干涉。强制持物的双指接触仍不成立。这里开爪后保留规定蓝块的 XY 和姿态。
- **自由块**　五组在触地阶段均提前接触绿块。开爪后已超过 3 mm，撤离阶段未再碰指。中位摆位闭爪水平侧移 3.40 mm，携带最大相对滑移 1.36 mm，开爪前倾角 14.17°。开爪后、撤离后、落稳偏心依次 5.601、5.601、5.603 mm，落稳相对偏航误差 −0.44°，层高 39.93 mm。去指保留姿态落稳偏心 5.29 mm，水平对照 1.84 mm，水平且等底角净空 1.81 mm。
- **单因素复核**　中位摆位只将绿块偏航对齐框边（−17.38°）时，P1 未见禁止接触，P2 无提前触地但偏心仍为 5.57 mm。只将绿块转成 0° 时 P1 也无干涉，P2 仍提前触地、偏心 5.72 mm。摆位可影响撤离干涉，无法据此解决落稳偏差。五次是同一现场的重复估计，不能当成五次真机夹取。接触模型的倾角尚无独立真值，未调实机补偿。

本机同目录 `live-P1.json`、`case-0.json` 为中位结果，`case-1.json` 至 `case-5.json` 为五次对照。复测时区分闭爪前后、抬升后、开爪前后和撤离后的相对位姿。若只记录最终偏心，无法区分倾斜落位和撤爪干涉。

<a id="sim-retreat-scan"></a>

## 2026-12-20 P1 撤爪干涉 · 摆位和偏航

在 `codex/task2-sim` 的 P1 规定轨迹上用 MuJoCo 3.3.7 逐点前向计算。复用 `planned_samples` 和原轨迹检查器的姿态写入、接触分类。固定蓝块在开爪后的规划位置，不步进动力学。逐组重算从 Home 到返回 Home 的路径，分别报告撤离阶段禁止接触和其他阶段禁止接触。扫描的自变量是**绿块相对基座的偏航**。主网格从 −45° 到 40°，间隔 5°，再补 −17.38°、24.91° 和布局原角度，去重后共 142 组。

| 布局 | 撤离未见干涉 | 撤离干涉 | 规划拒绝 | 0° 固定指间距 mm | 24.91° 固定指间距 mm |
| --- | ---: | ---: | ---: | ---: | ---: |
| 默认双框 | 17 | 4 | 0 | 0.642 | −0.186 |
| 18:42 中位摆位 | 11 | 9 | 0 | 0.458 | −1.076 |
| 远伸估计 | 11 | 5 | 5 | 0.388 | 0.019 |
| 18:42 仅换远伸蓝块 | 12 | 4 | 4 | 0.388 | 0.020 |
| 18:42 绿块移到框心 | 11 | 9 | 0 | 0.517 | −1.027 |
| 18:42 绿块 X 减 10 mm | 11 | 9 | 0 | 0.437 | −1.143 |
| 18:42 绿块 X 加 10 mm | 4 | 9 | 7 | 0.378 | −1.090 |
| 合计 | 77 | 49 | 16 | | |

- **布局来源**　除默认布局外沿用[18:42 橙框](#sim-live-layout)，无粉框。远伸布局组合 18:55 蓝块轮廓 (317.71, 140.30, 2.21°) 和 18:57 绿块检查 (292.45, −71.07, 25.29°)，单位 mm，假定橙框未移。其余单因素对照只改表列变量。16 组因放置法向倾角超 8° 被拒绝，不能计作无干涉。126 条生成路径的其他阶段未见禁止接触。49 组干涉峰值均为固定指与蓝块接触。间距为负表示穿透，接近零的符号对模型误差敏感。
- **偏航边界**　另跑 32 组加密及重复对照，20 组干涉、11 组未见干涉、1 组规划拒绝，未重复计入主表。18:42 在 7° 未见干涉，8° 穿透 0.005 mm，24.91° 在索引 911 首次干涉、954 达 1.076 mm。只将绿块移到框心仍有 1.027 mm。只把蓝块换为远伸位，24.91° 变为约 0.020 mm 间隙。远伸布局在 25.1° 尚有间隙，25.2° 穿透 0.006 mm，25.29° 穿透 0.013 mm。上述临界值受测量、夹持姿态和模型影响，不能作为实机摆放容差。
- **对称角附近**　18:42 布局在 −45° 与 +45° 均穿透约 10.38 mm，撤离期间 F5 角度跨度约 93.50°，张爪 TCP 相对撤离首点的最大 XY 偏移为 5.38 mm。24.91° 对应 1.74° 和 0.05 mm。−44° 虽未报告干涉，仍有约 92° 的跨度。主扫描 5 组 F5 跨度超过 45°，均有干涉。加密对照有 11 组超过 45°，其中 10 组干涉。下一步应分别检查腕部解的连续性和整个夹指扫过区域。实机分支的最新单抓下探筛选不覆盖这里的叠放撤离。
- **数值复核**　首次扫描有 6 组未报告接触但距离复查出现矛盾。对返回零或微扰复核失败的几何对，另按盒面法向和两组边的叉积做投影。网格使用全部顶点，球和胶囊计入半径。正投影间隙仅作分离下界，不能证明分离的保留为未决。主表共 26 次投影复核，均得到正下界，原 49 组接触及峰值不变。未改原距离查询或实机碰撞门限。
- **适用范围**　0° 对七种布局均未见撤离干涉，最小固定指间距仅 0.378 mm。35° 七种均发生干涉。优先保留 0° 与原角作为后续对照，不能据此授权运动。[P2 自由块](#sim-live-stack)在开爪时已经移动，撤离未再碰指。P1 的规定姿态干涉与真实碰撞概率、叠放落稳误差应分开评估。

**复核**　增加 F5 和 TCP 输出后重跑主扫描与加密集，174 组的原有字段逐项一致。同步与低位测试 12/12、撤爪及几何测试 20/20 通过。

**复现**　本树根目录执行，`--workers` 可按可用 CPU 调整。报告保存在本机 `outputs/task2-sim-jaw/session-20261220-p1/`。

```bash
P=../kaola-winter/.venv-arm/bin/python
T=task2_visual_servoing
OPENBLAS_NUM_THREADS=1 "$P" -B -m $T.scripts.scan_retreat --workers 4 > retreat-main.json
OPENBLAS_NUM_THREADS=1 "$P" -B -m $T.scripts.scan_retreat --workers 4 --boundaries > retreat-fine.json
"$P" -B -m unittest $T.tests.test_retreat_scan $T.tests.test_mujoco_geometry
```

<a id="sim-retreat-continuous"></a>

## 2026-12-20 开爪后保持 F5，沿固定指方向让出间隙

**范围**　基于本树 `42d3e3b`，核对 `task2@7c97972` 的 `core/kinematics.py`、M2.2 状态机、PBVS 控制器及撤离配置，相关基线一致。实机树另有 M2.1 反馈、双 RGB、串口等改动，未合并。全程离线，未打开相机或串口。下述路径只供仿真对照，原有 `planned_samples` 不传新参数时仍走原规划。

**原因**　`_plan_release` 在张爪后仍按绿块偏航逐点调用 `topdown_ik(..., exact_yaw=True)`。后者会尝试四种相差 90° 的等价方向。18:42 的 −45° 对照中，触地时 F5 在 −25° 端点，第 4 个撤离路点换到 −117.22°，之后到 −118.50°，最后又回 −25°。插值限制了单步，无法消除累计转角。24.91° 时腕部跨度只有 1.74° 仍擦块，说明还需要核查固定指的实际扫掠区域。

**候选**　`sim/retreat.py::continuous_retreat` 只接收运动学、原释放动作、叠放配置、放置俯角和偏移量。先通过原抓取、带载、触地和撤离规划，保留原拒绝结果。开爪后以触地 F5 为常数，不再搜索方块等价偏航。用张爪 TCP 和工具 +X 轴的水平投影确定固定指一侧，上升前 7 mm 逐渐向该侧平移，随后保持偏移，直到原撤离高度再回 Home。保留原 13 个路点高度、俯角候选、关节及线缆限位、工作区、桌面与叠块包络检查。重解后复核位置残差及路点高度单调上升，无解拒绝。夹指距离和物块真值只用于回放评分。

**偏移量选择**　以相邻关节样本最大 0.1° 加密，包含开爪终点。选默认 35°、18:42 的 −45°、−44°、24.91°、40°、远伸 25.29° 和绿块 X 加 10 mm 的 −45°。保持 F5 而不横移仍有 5/7 组干涉。偏移 3 和 4.5 mm 均无干涉，上升 7 mm 后七组中最小固定指距离分别为 0.540 和 2.029 mm。选择 4.5 mm 继续检查。这是仿真对照量，尚无实机容差依据。

### 撤离几何、取整和反例

沿用[主扫描及加密组](#sim-retreat-scan)逐项配对。主扫描原有 49/126 条已规划路径干涉，加密对照 20/31 条干涉。4.5 mm 候选的原始插值及限位内取整对照，均为主扫描 0/126、加密组 0/31 干涉，零未决，其他阶段未见禁止接触。另 16 + 1 组仍因放置或触地倾角超限拒绝。加密组包含重复角，不能把 157 条当成独立试验。

| 复核方式 | 固定指最小间距 mm | 活动指最小间距 mm | 抬高 7 mm 后固定指最小间距 mm |
| --- | ---: | ---: | ---: |
| 原始分段插值，自撤离首点计 | 0.463 | 16.082 | 2.028 |
| 0.1° 加密，含开爪终点，67,723 个姿态 | 0.260 | 16.082 | 2.029 |
| 一次途经点插值并在限位内取整 | 0.089 | 16.075 | 2.005 |

- **角度与位移**　原始插值相对开爪 F5 最大变化 0°，每步五轴最大 0.549°，TCP 横移最大 4.550 mm。取整后撤离内部 F5 跨度仍为 0°，从未取整的开爪终点到首点最大 0.055°，每步五轴最大 0.527°。TCP 横移最大 4.767 mm，单步 Z 最多回落 0.450 mm。这里只对开爪至撤离末端保持 F5，返回 Home 仍转腕。
- **取整口径**　仅对撤离使用一次带途经点的最小加加速度插值，0.55° 步长预留 360/4095°，按离线 STS3215 模型选择限位内最近 tick。最初直接四舍五入使主扫描 101 组越界，例如 F4 的 90° 被取整到 90.022°，已修正量化模型并保留原关节检查。未仿真反馈落后、负载、前馈和在线相邻 tick 组合搜索，不能当作硬件控制记录。
- **余量反例**　以 18:42 布局只改用远伸蓝块，绿块偏航 35°。在取整轨迹上固定所有关节样本，刚开爪后将规定蓝块向工具 +X 水平投影方向平移。原最小间距 0.089 mm，平移 0.1 mm 后索引 1461 穿透 0.011 mm。平移 0.5 mm 时穿透 0.411 mm。已加回归。原始开爪间隙无法靠后续撤离扩大，优先复核真实松爪偏移和量化后首段横移。未验证实机净空，暂不下发。

<a id="sim-retreat-free"></a>

### 自由块能否复现改进

按 `sim/transport.py` 的默认接触候选重放五组布局。下表为蓝绿块水平中心距离，单位 mm。两条路径共用开爪之前的全部动作。

| 布局 | 开爪后 | 原轨迹落稳 | 新轨迹落稳 |
| --- | ---: | ---: | ---: |
| 默认 | 5.753 | 5.755 | 5.755 |
| 18:42 原角 | 5.601 | 5.603 | 5.603 |
| 远伸原角 | 7.412 | 7.415 | 7.415 |
| 18:42 绿块 −45° | 5.834 | 13.342 | 5.836 |
| 18:42 绿块 0° | 5.714 | 5.716 | 5.716 |

原轨迹 1/5 撤爪再碰指，出现在 −45°。候选 0/5 再碰指。两者均有 4/5 在触地阶段提前接触，落稳偏心均超过 3 mm，完整通过均为 0/5。真实夹持倾角和释放侧移仍缺独立真值。下一步优先对同一开爪姿态核对夹持倾斜、初始间隙及开爪侧移，再考虑实机接入。不能由这些结果推导放置补偿或修改保护门限。

### 回放和复核

在仿真树根目录执行下列命令。保留 `--offset-mm 4.5` 得候选，设为 0 只固定 F5，省略则使用原撤离动作。`--boundaries` 切换到加密角组。上述选择均不影响实机入口。扫描报告中 `closest` 从撤离第一个插值点开始统计，`after_7mm` 按 FK 相对开爪终点的实际升高筛选。初始间隙另由 0.1° 加密复核包含开爪终点。原有 `f5_span_deg` 记录撤离内部跨度，新增 `max_f5_from_open_deg` 覆盖从开爪到首点的变化。

```bash
P=../kaola-winter/.venv-arm/bin/python
T=task2_visual_servoing
export OPENBLAS_NUM_THREADS=1
"$P" -B -m $T.scripts.scan_retreat --workers 4 --offset-mm 4.5 > clear-main.json
"$P" -B -m $T.scripts.scan_retreat --workers 4 --offset-mm 4.5 --boundaries > clear-fine.json
"$P" -B -m $T.scripts.scan_retreat --workers 4 --offset-mm 4.5 --ticks > bounded-main.json
"$P" -B -m $T.scripts.scan_retreat --workers 4 --offset-mm 4.5 --ticks --boundaries > bounded-fine.json
"$P" -B -m unittest $T.tests.test_retreat_scan $T.tests.test_mujoco_geometry $T.tests.test_mujoco_stack
```

本机报告在 `outputs/task2-sim-jaw/session-20261220-retreat/`。加密复核按 `cases()` 与 `boundary_cases()` 重建每组开爪终点的两块位姿、关节角和原释放动作，调用 `continuous_retreat` 后从开爪终点开始，在相邻路点间以最大 0.1° 关节间隔线性采样。每个采样前向计算两指至蓝块的距离及禁止接触，零值或不一致距离沿用分离投影复查。对应本机 `probe.py`、`dense.py`、`dense_all.py` 及 `dense-all.json`。自由块对照在每个选定布局上取 `planned_samples(..., retreat_offset_mm=None)` 和 `4.5` 的 (phase, q)，用 `replay_mujoco_stack.run` 的 `Case("nominal")` 各运行一次，见 `dynamics.py`、`free.json`。不使用其他工作树的未提交代码。

本轮几何、撤离与自由块回归共 30 项通过（联合运行 28 项，后补的自由块再碰和 0.1 mm 反例各单独通过）。

<a id="sim-handoff"></a>

## 2026-12-20 离线收口 · 实拍投影、模型局限与现场待办

基于 `1d065ab`。[带载投影](../task2_visual_servoing/scripts/check_held_projection.py)沿用上节的接收时间与 60 ms 有效偏移。在实拍 FK 预测中心附近同一个 221×221 px 窗口内裁工作区，排除同一个 FK 遮罩。比较刚性 FK、自由夹持模型和实图拟合。逐射线取有向方块近表面，方向在相机系 Z 分量为 1，直接与已校正的 D2C 光轴深度比较。轮廓统计无遮挡像素的交并比。深度只取两掩膜交集内腐蚀 2 px 后的有效区域，每帧至少 30 点。三种方法覆盖的蓝面可能不同，不能单独按深度差判断真实倾角。使用上一节新版 `align_recorded_rgbd` 生成含旋转矩阵的 `host.json`，再执行下列命令。

```bash
"$PY" -B -E -m task2_visual_servoing.scripts.check_held_projection \
  "$ROOT" "$OUT/host.json" --output "$OUT/project.json"
"$PY" -B -E -m unittest task2_visual_servoing.tests.test_recorded_rgbd
```

| 录像 / 带载帧 | 轮廓 IoU 中位数，刚性 FK → 接触 | 逐帧绝对深度差中位数，刚性 FK → 接触 | 实图拟合有效帧 |
| --- | ---: | ---: | ---: |
| 005950 / 69 | 0.867 → 0.899 | 5.02 → 3.62 mm | 69 |
| 012210 / 6（中止） | 0.815 → 0.793 | 4.66 → 3.62 mm | 5 |
| 014300 / 84 | 0.837 → 0.910 | 5.57 → 3.89 mm | 60 |

- **证据边界**　即使实图拟合无解，两条无图像反馈的预测也参与计分。两次完整录像的结果支持保留接触模型作离线比较。实图拟合在参与拟合的像素上轮廓较好，不能独立裁定真实倾角。视差、同色夹爪、FK 和夹持形变仍会共同影响结果。未从纯深度自由拟合小平面。
- **不采纳的反例**　在保持接触候选其他参数不变时，临时对照夹指 `geom_friction[:,2]` 为 0 / 0.5 / 1 / 2 / 3 / 4 / 5 / 7.5 / 10 mm（写入模型换算成 m）与 `opt.impratio` 1 / 5 / 20 / 100。10 mm 和 20 的组合把默认模拟落点偏差减至 2.65 mm，但 10° / 25° 历史闭爪误差增至 15.31 / 17.75 tick。保留原值 0.5 mm 和 10。禁止把为某一落点调出的数值当作实测参数。
- **可追溯结果**　本机 `outputs/task2-sim-jaw/session-20261220-1512-contact/` 存放本轮关键 JSON、36 组对照表和回归日志，位于 Git 忽略目录，不含原始相机视频。可按各节命令复算。已随代码提交的参数与小样本在 `task2_visual_servoing/sim/data/`。

**软件回归**　`python -m unittest discover -s task2_visual_servoing/tests -v` 启动时共 258 项，256 直接通过。另两项因本树没有历史素材跳过，在内存中仅重定向 `test_m22_pbvs` 与 `test_wrist_rgbd_recovery` 的素材基准目录至原树，原测试代码补跑 2/2 通过。期间新增平行射线和遮挡空洞两项，`test_recorded_rgbd` 7/7 复跑通过。当前 260 项均有通过记录。`python -m unittest discover -s models/so101/mujoco -p test_trajectory.py` 4/4，`test_ibvs_sim_offline` 4/4、`test_task2_pbvs_sim_offline` 9/9。轻量回归与 P2 自由块 0/72 分开解释。

### 恢复真机后的顺序

1. **先核对采集条件。** 由实机负责人按 `task2` 树手册确认单一串口占用、固定机位、裸桌自检、配对时标及工作区。确认蓝绿块尺寸、质量和框壁间隙。记录相机分辨率、预设、姿态、开度和反馈时刻。若重新固定过机位，按封板约定复核平移和偏航。此阶段保留只读检查。
2. **优先补低位同步证据。** 在现场监护及已有保护下，保留近竖直 0°–5° 抓取前、闭爪前、闭爪后、抬升与释放的同步 RGB-D、五轴反馈、F6 目标、反馈和负载。静止与已知位移对照应能独立确定蓝块位置，并核查超出 7.5 mm、过期和无有效深度时均不误授权。当前候选只离线比较。
3. **再核实倾角与落稳。** 同姿对照空爪与带载，记录独立侧视或其他可见参照，区分真实倾斜与遮挡拟合误差。逐段比较闭爪侧推、转运相对滑移、开爪前后及撤离后两块相对中心、偏航、层高。沿用中心 ≤3 mm、90° 对称偏航 ≤2°、层高 40±8 mm 及原保护与多帧验收。未核实前不按本轮拟合修改真机力矩、TCP、外参或释放补偿。
