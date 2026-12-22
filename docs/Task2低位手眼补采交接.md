# 给另一个 Codex 对话的任务书｜Task 2 腕部低位补采

请在 `/home/myy1231/projects/kaola-winter` 的 `task2` 分支协助我完成 **一组 low338 空爪采集及离线计算**。我负责现场监护和启动运动。你负责核对环境、指导摆板、运行不动臂的检查、核对数据、计算并汇报。最终判断由原对话做。请按仓库 AGENTS.md 恢复上下文，以下步骤分阶段执行，不要整篇粘入终端。

- 不改代码、配置、门限或硬件安装，不做抓取、闭爪、下探、切换力矩或单独开爪。不执行 `apply`、`--force` 或 `--no-gemini`。原始记录、失败目录和报告均须保留，不提交采集数据。
- 如需排错，只检查设备归属、文件和日志。未确认现场条件时只跑纯离线预览。未满足某一步就停在该步，报告具体原因，不自动重跑运动。
- 这组固定目标尚未实机验收。目标来自 2026-12-21 19:12 的第 338 帧预抓。旧两轮为 `outputs/wrist-handeye-calib/session-20261221-{214839,215350}`，不要混入新目录或覆盖旧报告。

## 1. 检查版本和离线预览

```bash
cd /home/myy1231/projects/kaola-winter
git rev-parse --show-toplevel
git status --short --branch
git log -5 --oneline
PY=.venv-arm/bin/python
CAL=task2_visual_servoing/scripts/calibrate_wrist_handeye.py
"$PY" "$CAL" capture --help | grep -E 'low338|board-only'
"$PY" "$CAL" capture --low338 --dry-run
```

预期 15 姿，04、06、08 的五轴目标均约为 `[-35.82, 24.04, -17.49, 69.23, -49.54]°`。如无这些选项或姿态不符，停止，不切分支或退回普通 capture。各段命令默认在同一 Bash 会话执行。换终端时重设 PY、CAL，沿用已记录的确切路径。

## 2. 现场准备与小棋盘

1. 打印 [low338-10mm-A4.pdf](low338-10mm-A4.pdf)，A4、实际大小 100%、关闭缩放。测 100 mm 校验线和图案外沿宽高（90 × 60 mm），裁下含白边的 120 × 90 mm 纸片，保留 9 × 6 黑白格、8 × 5 内角点。若宽高缩放不一致或打印变形，重新打印。单格边长取实测图案宽/9，并核对高/6，记录实测值。**移走旧大棋盘和所有方块**，只留一张小板。
2. 直接平贴桌面，四角不翘，不垫旧棋盘。默认纸厚 0.1 mm。中心约为基座 X=341、Y=180 mm（原蓝块中心沿 +X 移 23 mm、+Y 移 33 mm）。长边偏航 −24°，从长边一端到另一端沿 +X 约 82 mm、−Y 约 37 mm。不要根据屏幕左右猜方向。只在机械臂静止且现场安全时调整纸片，拍摄中保持不动。
3. 确认腕相机支架、机械臂底座、Gemini 机位均未变，线缆有余量。腕部 `USB HD Camera` 留在 Windows 用 DirectShow；Gemini 305、从臂 CH343（`5B90100526`）在 WSL。不要按旧 BUSID 猜设备。确认无其他客户端取流或占用串口。
4. 需要机械臂已在第一观察位 `home_deg`、空爪全开（2150±10 tick），人员离开运动区、周围无障碍、现场有人监护且能立即停机。脚本检查起姿，五轴与 home 最大差不得超过配置容差（当前 1.2°）。不满足则先报告，勿手掰或尝试带物归位。

## 3. 只开 Gemini 检查摆板

现场确认后执行。该步骤不连接从臂、不打开腕部相机。按实测值设置 SQ、TH，后续沿用。下面是标称值。

```bash
SQ=10.00
TH=0.10
ROOT=outputs/wrist-handeye-calib
CHECK="$ROOT/check-low338-$(date +%Y%m%d-%H%M%S)"
"$PY" "$CAL" capture --low338 --board-only --square-mm "$SQ" --board-thickness-mm "$TH" --out-dir "$CHECK"
```

查看 `$CHECK/gemini_board_overlay.png` 与 `gemini_board.json`，确认识别的是小板、40 点完整。只在出现 `[BOARD-ONLY] ... Plan accepted.` 后继续。虽然计划表标有 DRY-RUN，这一步实际读取 Gemini。若没有同步帧、识别失败或无法规划，先查原图、摆位和设备状态。调整后只重做第 3 步，用新的 CHECK 路径。

板中心与目标的平面距离应 ≤12 mm，长边角差 ≤6°，板面高度差 ≤5 mm，法向偏差 ≤6°，锚定 PnP RMSE ≤0.6 px。按打印的 center 调整，平移量约为 `(341−X, 180−Y)` mm，转角约为 `−yaw error`。即使达标，外沿投影和夹指遮挡检查也要通过。这些是本次实验的工程筛选值。

## 4. 仅由我在现场执行一次运动命令

请先向我展示预检结果，提醒我确认空爪、起姿、净空和停机条件。将下面完整命令发给我，填入上一步的实际 SQ、TH 数值。**由我在 WSL 终端执行，你不要再启动第二次。**

```bash
cd /home/myy1231/projects/kaola-winter
SESSION="outputs/wrist-handeye-calib/low338-$(date +%Y%m%d-%H%M%S)"
echo "$SESSION"
.venv-arm/bin/python task2_visual_servoing/scripts/calibrate_wrist_handeye.py capture --low338 --square-mm 10.00 --board-thickness-mm 0.10 --settle-s 0.8 --out-dir "$SESSION"
```

实采会复测板位，随后自动依次运动、拍摄、正常结束回 home。若出现异常下沉、擦碰、拉线、失控或人进入运动区，立即按现场停机规程中断。异常后可能保留力矩停在当前位置，不保证自动归位。保留日志，不自动恢复或续跑。

## 5. 原图复算与报告

等我明确回复采集完成。使用我提供的 SESSION 路径，或按时间和 `meta.json` 核实唯一新会话。不要拿最近的普通手眼会话代替。以下命令中的 SESSION 必须先在你的终端设置为该实际路径。

```bash
cd /home/myy1231/projects/kaola-winter
PY=.venv-arm/bin/python
CAL=task2_visual_servoing/scripts/calibrate_wrist_handeye.py
"$PY" - "${SESSION:?先设置实采目录}" <<'PY'
import json, sys
from pathlib import Path
d = Path(sys.argv[1])
m = json.loads((d / "meta.json").read_text())
assert m["profile"] == "low338" and len(m["poses"]) == 15
assert m["board_pose_source"] == "gemini_1280x800"
for p in m["poses"]:
    folder = d / p["pose_id"]
    r = json.loads((folder / "joints.json").read_text())
    assert (folder / "wrist.png").stat().st_size and r["detected"] and len(r["corner_ids"]) == 40
    print(p["pose_id"], r["planned"]["role"], r["min_margin_px"], r["stationary_drift_deg"])
print("15/15", m["board"], m["gemini_anchor"]["pnp_rmse_px"])
PY
```

核对通过后分别运行。若文件缺失或 solve 失败，保留现场，报告异常，不继续验收。

```bash
"$PY" "$CAL" solve "$SESSION" --redetect
```

```bash
"$PY" "$CAL" verify --solution "$SESSION"
```

`verify` 打印 REJECT 并生成报告时返回 1 是正常的验收结果，不能据此重采或调参。检查 `solution.json` 的 `diagnostic_only` 为真、`low338.loo_target_groups` 为 12，重复目标已成组留出。即使 PASS 也不得写回。

## 6. 返回给原对话

直接回复下列原始事实即可，不做最终归因或放行。保留目录，原对话能直接读取。

- Git 分支和提交、实际 SESSION 和 CHECK 的绝对路径、格宽、纸厚、摆板位置、是否动过机位或出现异常、结束是否回到 home。
- 有效姿态数、最小边距、最大采样漂移、Gemini 锚定 RMSE、自由解 RMSE、分组留一 RMSE、锚定解 RMSE。
- `solution.json` 的 `low338.pairs`，特别是 06/08 两方向回到目标的角度差、原始角点差和扣除编码器变化后的差值。04/06/08 是同一目标，01/15 是进出时的同一过渡姿态。
- `verify_report.json` 的三项结果、固定指可测数及通过数，连同 `gate2_jaw_tips_zoom.png` 路径。若有错误，贴出失败步骤和日志尾部。
- 明确是否有任何写回。请勿删除、搬移或提交这些数据。原对话收到 SESSION 路径后负责最终判断。
