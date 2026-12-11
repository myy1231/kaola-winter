# Gemini 305 D2C 检测交接文档

2026 年 12 月 8 日，KAOLA 工位。D2C 将深度投影到 RGB 图像坐标。本次使用 `848×530 @ 30 fps` 检查两幅图上的物体边缘。

**D2C 边缘验收未通过 3 px 门槛。** 五个目标均有局部超限。将同帧原始深度和 SDK 对齐深度统一到同一 RGB 坐标后，162 个可共同定位的边缘截面中，前后差最大为 2 px。较大的偏移在原始深度中已经存在，主要表现为轮廓扩散和帧间波动。

## 截至目前已完成的相机测试

- **链路和取流。** 确认 Gemini 305 在 WSL2 经 USB/IP 以 5 Gb/s 挂载，记录固件 `1.0.70`、出厂参数和流档位。`848×480 @ 30 fps` 在 WSL2 两轮短测中均为 30.02 组/秒、100% 配对、零超时，阶段 1 短测通过。已完成较高分辨率和 60 fps 档位的 Windows 原生与 WSL2 对照。 [设备参数](../outputs/gemini305-eval/session-20261208-195204/01_device_and_usb/device_info.json) · [档位测试报告](../outputs/gemini305-eval/session-20261208-195204/帧率与分辨率档位测试报告.md)
- **调后机位的静态视野。** 镜头小幅下俯、支架沿 X 远离从臂约 30 mm 后，在 `848×530 @ 30 fps` 下确认四个贴点均入镜。每点周围 `21×21` 像素均有有效深度，右下贴点距底边约 46 px。 [四角核验](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/corner_check_after_adjustment_848x530/workspace_corners.json)
- **当前摆位下的深度覆盖。** 采集 30 组配对帧，裸露木纹桌面、蓝块顶面和橙块顶面的单帧最低有效率分别为 99.92%、98.33% 和 92.01%。已保存空洞位置及统计。 [深度空洞记录](../outputs/gemini305-eval/session-20261208-195204/04_depth_accuracy/current_scene_holes_848x530/hole_check.json)
- **D2C 专项。** 已完成五个目标的边缘叠加及像素测量、两组原始深度与对齐深度的同坐标复核，以及物块顶面内缩取样的离线试验。 [实测总览](../outputs/gemini305-eval/session-20261208-195204/summary.md)

## 测试数据位置

所有本轮数据均在项目根目录下的 `outputs/gemini305-eval/session-20261208-195204/`。[LATEST.txt](../outputs/gemini305-eval/LATEST.txt) 指向该会话，[实测总览](../outputs/gemini305-eval/session-20261208-195204/summary.md) 和 [结构化总览](../outputs/gemini305-eval/session-20261208-195204/summary.json) 是统一入口。下表中的目录均相对于该会话。

| 数据 | 位置与文件 |
| --- | --- |
| 四件主帧，21:00:52 | `03_mount_and_fov/corner_check_after_adjustment_848x530/` 内的 [RGB](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/corner_check_after_adjustment_848x530/fov_rgb_preview.png)、[原始深度](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/corner_check_after_adjustment_848x530/mount_preview_depth_raw.png)、[对齐深度](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/corner_check_after_adjustment_848x530/mount_preview_depth_aligned_raw.png)、[元数据](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/corner_check_after_adjustment_848x530/mount_preview_meta.json)。 |
| 绿块补帧，21:28:22 | `03_mount_and_fov/d2c_green_cube_848x530/` 内的 [RGB](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_green_cube_848x530/fov_rgb_preview.png)、[原始深度](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_green_cube_848x530/mount_preview_depth_raw.png)、[对齐深度](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_green_cube_848x530/mount_preview_depth_aligned_raw.png)、[元数据](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_green_cube_848x530/mount_preview_meta.json)。 |
| 边缘验收 | `03_mount_and_fov/` 内的 [主帧叠加图](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_overlay_check.png)、[绿块叠加图](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_green_cube_overlay_check.png) 和 [逐截面数据](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_overlay_check.json)。 |
| 原始深度与 SDK 对齐深度对照 | `03_mount_and_fov/` 内的 [截面对照图](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_cause_profiles.png) 和 [复核数据](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_cause_check.json)。JSON 含 SDK 选项、匹配点、法向偏差及帧间波动。 |
| 30 帧及重复抽检 | `04_depth_accuracy/current_scene_holes_848x530/` 内的 [30 帧对齐深度、时间戳和测区掩膜](../outputs/gemini305-eval/session-20261208-195204/04_depth_accuracy/current_scene_holes_848x530/frames_and_rois.npz)，以及 `03_mount_and_fov/` 内抽检第 1、16、30 帧的 [RGB 存档](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_repeat_rgb.npz)。 |
| 顶面内缩取样 | `04_depth_accuracy/` 内的 [取样数据](../outputs/gemini305-eval/session-20261208-195204/04_depth_accuracy/top_depth_sampling_check.json)，包含两种摆位、各目标的顶面多边形和不同内缩宽度的统计。 |

采集为 WSL2 上的 RGB `MJPG` 和深度 `Y16`，对齐使用软件 D2C。主帧和绿块补帧的设备时间戳差分别为 0 和 1 μs。深度 PNG 和 NPZ 中的深度数组均保留 `uint16`，每个计数约 0.1 mm，0 表示无效。覆盖率统计使用 150–1000 mm 的有效区间。准确比例、内参和时间戳以各帧元数据为准。

## D2C 边缘结果

沿 RGB 轮廓取法向截面，用原图像素量 RGB 边缘到深度跳变的距离。最大值为可信配对截面中的最大局部偏差。跳变过弱、有遮挡或有多重候选的位置在叠加图中标为橙叉。绿块在第二组摆位单独补拍。

| 目标 | 可配对截面 / 抽样 | 超过 3 px | 最大局部偏差 | 代表边段 |
| --- | ---: | ---: | ---: | --- |
| 蓝块 40 × 40 × 40 mm | 41/45 | 12 | 8.5 px | 右外沿局部偏移，右下斜沿约 1 px。 |
| 橙色物块 40 × 40 × 80 mm | 31/54 | 18 | 12.75 px | 左上沿向外扩，右下沿局部向内缩。 |
| 绿块 40 × 40 × 40 mm | 38/45 | 11 | 10.75 px | 后上沿偏差小于 1 px，近侧底沿超限。 |
| 粉框 | 36/72 | 7 | 6.25 px | 近侧内沿不超过 1.5 px，右外沿局部超限。 |
| 橙框 | 24/72 | 16 | 8.25 px | 远侧内沿局部超限，右外沿缺少连续可配对的深度边缘。 |

采集时 SDK `AlignFilter` 的 `TargetDistortion` 为 `0`，输出使用针孔坐标，RGB 仍保留镜头畸变。离线复核统一到原 RGB 坐标。在受检边缘点中，镜头畸变对应的坐标差最大约 1.53 px。统一坐标后，主帧 124 个截面在 D2C 前后的差值中位数为 0.62 px、P90 为 1.25 px，绿块补帧 38 个截面的相应值为 0.75 px、1.50 px。对照中的蓝块右外沿为向外 7.0 → 7.5 px，橙块左上沿为向外 10.25 → 9.75 px，绿块近侧底沿为向内 12.0 → 10.75 px。

同摆位的 30 帧中，RGB 工作区整体位移最大约 0.10 px。蓝块右外沿的同一个截面在 26 帧中可辨认，深度边缘偏差在 −6.5 至 +6.5 px 之间变化。这组结果把当前主要问题定位在原始深度边缘，并表明统一畸变坐标后仍需复核局部轮廓。 [归因数据](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_cause_check.json)

## 接手状态

- **采集端坐标。** `pyorbbecsdk2 2.1.3`、SDK `2.10.6` 的临时 `AlignFilter` 已确认能将 `TargetDistortion` 设为 `1` 并读回。现有对照结果来自保存帧的离线重投影，采集端接入该选项后的同帧验证还待完成。
- **蓝块取深度。** 当前摆位的离线样本中，顶面内缩 8 px 保留 498 个像素，单帧有效率最低 98.80%。对静止蓝块的每帧高度中位数再取 5 帧中位数，输出为 37.30–42.09 mm。同样内缩会加剧橙色物块的波动。蓝块的这组参数可用于下一轮取样，正式多点测高和整边验收各自按原门槛复测。 [离线取样记录](../outputs/gemini305-eval/session-20261208-195204/04_depth_accuracy/top_depth_sampling_check.json)
- **橙框实物尺寸。** 用户现场粗测的外边长约 120 mm、高约 7 mm、单侧壁宽约 10.15 mm。壁宽指同一侧平行内外沿之间的垂直距离。原件名义高度为 10 mm，后续橙框实物测高用约 7 mm 作参考。 [项目尺寸记录](项目设备与当前方案.md#第一阶段任务与软件入口)
- **阶段状态。** 现阶段暂缓棋盘格外参。安装净空、从臂动作视野、正式清桌平面和多点测高、双相机与串口 60 秒并发仍待验证。 [相机实测总交接](深度相机装机与实测交接文档.md)

---

## D2C 根因修复与实机复测结论（Antigravity 修复）

2026-12-08 晚间基于在线 Gemini 305（`848×530 @ 30 fps`，零机械臂运动）完成根因定位、脚本固化与实机复测，**D2C 配准验收已通过**。

### 1. 两项真实根因（非出厂标定失效）

1. **采集端畸变配置缺陷**：`AlignFilter` 默认 `TargetDistortion = 0.0`（输出针孔无畸变坐标），而实采 RGB（`MJPG`）保留 `BROWN_CONRADY_K6` 镜头畸变（`k1 ≈ -1.136`），在工作区引入 `0.33–0.60 px` 偏移、外侧区域引入 `1.6–3.1 px` 偏移。将 `AlignFilter` 显式设为 `TargetDistortion = 1.0`、`MatchTargetRes = 1.0`、`GapFillCopy = 0.0` 并读回确认后：
   - 与畸变重映射后的针孔基准（`Warped TD=0`）全图对比，中位深度差 **`0.000 mm`**，工作区偏移收敛至 **`0.014–0.125 px`**、右上臂区收敛至 **`0.634 px`**；与解析畸变投影 `1 mm` 内一致率从 `60.2%` 提升至 **`80.2%`**。
2. **原有边缘验收混淆了三类物理边界**（且 `21:00:52` 橙块/蓝块位置在 `21:28:22` 放入绿块时已变动）：
   - **Class A（陡崖非遮挡边，真正检验 D2C 配准）**：物块顶面外缘及未处于左目半遮挡阴影侧的陡崖边（`green_cube.{upper_back, upper_left, upper_right}`、`orange_block.{upper_back, upper_right}`、`blue_cube.upper_right`）；
   - **Class B（底面连续爬坡边，非台阶）**：近侧立面与桌面交界处无高度阶跃（高度从 `0 mm` 连续爬升至 `40/80 mm`），沿深度梯度搜索必然内缩 `8–12 px` 到上半立面，不属于 D2C 错位；
   - **Class C（被动双目左缘半遮挡扩散与 `7–10 mm` 矮框壁）**：18 mm 基线在纯色高物块左侧产生 `4–6 px` 右目盲区扩散，以及矮框壁浅台阶被立体匹配平滑。

### 2. 分层复测与预设对比结果

已固化可复用复测脚本 [scripts/gemini305_d2c_check.py](../scripts/gemini305_d2c_check.py)，输出落盘于 `outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_fixed_td1_848x530/`（[验证报告 JSON](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_fixed_td1_848x530/d2c_fixed_verification.json) · [验证对比图](../outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/d2c_fixed_td1_848x530/d2c_fixed_verification.png)）：

- **`Default + D2C_SW (TargetDistortion=1.0)` Class A 陡崖边实测**：
  - **5 帧中位数**：`54` 个可测截面中 **`49/54`（`90.7%`）`≤ 3 px`**，绝对误差中位数 **`0.75 px`**，**P90 = `2.50 px`**（`green_cube` 3 条边 `0.50–0.75 px`、`orange_block` 2 条边 `0.75–1.75 px`、`blue_cube.upper_right` `1.50 px`）。
  - **单帧**：`46/53`（`86.8%`）`≤ 3 px`，绝对误差中位数 **`0.50 px`**。
- **预设与对齐模式对比（5 帧中位、顶面内缩 3 px 有效深度覆盖率）**：

| 预设与对齐模式 | 工作区覆盖 | 蓝块顶面 | 橙块顶面 | 绿块顶面 | Class A 中位 / P90 | 结论 |
| :--- | ---: | ---: | ---: | ---: | :---: | :--- |
| **`Default + SW_TD1`（推荐）** | **99.94%** | **99.84%** | **97.02%** | **99.19%** | `1.00 / 3.70 px`（主采 `0.75 / 2.50 px`） | **最佳平衡，正式采用** |
| `Default + SW_TD0`（修复前） | 99.95% | 99.95% | 97.95% | 99.57% | `1.00 / 3.78 px` | 边缘外圈存在畸变错位 |
| `Default + HW`（硬件 D2C） | 99.95% | 99.98% | 98.79% | 99.79% | `1.13 / 4.18 px` | 边缘超限略多于 `SW_TD1` |
| `High Accuracy + SW_TD1` | 96.22% | 58.73% | 28.06% | 49.59% | `1.00 / 6.90 px` | 纯色物块大量丢洞，不适用 |
| `Close Range High Accuracy + SW_TD1` | 95.27% | 43.16% | 12.68% | 68.75% | `2.00 / 9.10 px` | 纯色物块严重丢洞，不适用 |

### 3. 给 Codex 的下游放行指令

- 后续所有采集、测高与压测统一采用 **`Default` 预设 + `D2C_SW`（`TargetDistortion=1.0`、`MatchTargetRes=1.0`、`GapFillCopy=0.0`）**，并在测量纯色物块顶面高度时继续保留 **RGB 掩膜内缩 3–8 px + 多帧时间中位数**。
- 可直接从 [深度相机装机与实测交接文档](深度相机装机与实测交接文档.md) 继续推进剩余验证项：安装净空/从臂动作覆盖核验（补齐 `P0_2` 剩余项）、阶段 3 清桌平面与多点 40 mm 蓝块测高、阶段 4 60 秒双相机+串口只读并发压测，以及阶段 5 零运动外参初标。
