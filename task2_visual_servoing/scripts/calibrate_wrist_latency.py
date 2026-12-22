"""使用现有固定棋盘格标定腕部相机与从臂编码器之间的端到端时间延迟。

支持四种模式：
1. `--dry-run`：纯离线校验轨迹、安全护栏、视野边距与合成延迟求解；
2. `--check-only`：只读预检（不动机械臂），检查棋盘格检出、像素边距与全程视野；
3. `--replay <dir>`：纯离线复算已采集会话，重新输出统计报告与诊断图；
4. 实机受监护采集：按安全平滑往复轨迹重复采集多轮，归位后离线求解延迟并验证
   当前配置与补偿后静止目标定位稳定性及伪速度压降效果。
"""

from __future__ import annotations

import argparse
from datetime import datetime
import json
from pathlib import Path
import signal
import sys
from threading import Event, Thread
import time

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.observation_start import initialize_observation_start
from ..core.kinematics import Bounds, SO101Kinematics
from ..core.servo_bus import ARM_STEP_CEILING_DEG, SO101ServoBus
from ..core.wrist_stream import WristCameraStream
from ..perception.wrist_latency import (
    BOARD_THICKNESS_MM,
    PATTERN_SIZE,
    SQUARE_MM,
    analyze_trial,
    board_object_points,
    corner_margin_px,
    detect_chessboard_corners,
    estimate_static_board_pose,
    project_board_corners,
    summarize_trials,
    to_json_ready,
)

MAX_SAFE_SPEED_DEG_S = 25.0
MAX_SAFE_STEP_DEG = min(0.65, ARM_STEP_CEILING_DEG)
DEFAULT_CENTER_XYZ_MM = (235.0, 0.0, 135.0)
DEFAULT_TILT_DEG = 25.0


def _parse_pattern(text: str) -> tuple[int, int]:
    parts = text.lower().replace("*", "x").split("x")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("棋盘格格式应为 COLSxROWS，例如 8x5")
    cols, rows = int(parts[0]), int(parts[1])
    if cols < 3 or rows < 3:
        raise argparse.ArgumentTypeError("棋盘格内角点至少为 3x3")
    return cols, rows


def _parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--init-only", action="store_true", help="独立无限制初始化：原地平滑张开夹爪并回观察位 1 (home_deg)")
    mode.add_argument("--dry-run", action="store_true", help="纯离线校验轨迹、安全护栏与合成延迟闭环")
    mode.add_argument("--check-only", action="store_true", help="只读预检棋盘格可见性与像素边距（绝不动臂）")
    mode.add_argument("--replay", type=Path, metavar="SESSION_DIR", help="离线复算已有采集目录")
    parser.add_argument("--no-arm", action="store_true", help="仅配合 --check-only 使用，不连接机械臂串口")
    parser.add_argument("--config", type=Path, help="Task 2 配置文件路径，默认使用 task2.json")
    parser.add_argument("--trials", type=int, default=3, help="重复采集轮次（默认 3）")
    parser.add_argument("--motion-mode", choices=("combo", "yaw", "pitch_z"), default="combo",
                        help="激励轨迹模式：combo(水平F1+垂向F2/F3/F4)、yaw(仅F1)、pitch_z(仅F2/F3/F4)")
    parser.add_argument("--center-xyz", type=float, nargs=3, metavar=("X", "Y", "Z"),
                        default=list(DEFAULT_CENTER_XYZ_MM), help="悬停中心 TCP 坐标 mm（默认 235 0 135）")
    parser.add_argument("--tilt-deg", type=float, default=DEFAULT_TILT_DEG, help="悬停俯角 deg（默认 25）")
    parser.add_argument("--use-current-pose", action="store_true", help="以当前机械臂姿态作为往复中心，不先去默认悬停位")
    parser.add_argument("--amp-f1-deg", type=float, default=9.0, help="F1 水平往复幅值 deg（默认 9.0）")
    parser.add_argument("--amp-pitch-deg", type=float, default=3.5, help="F2/F3 承重轴耦合往复幅值 deg（默认 3.5）")
    parser.add_argument("--max-speed-deg-s", type=float, default=22.0,
                        help="轨迹峰值关节速度上限 deg/s（默认 22.0，硬上限 25.0）")
    parser.add_argument("--static-pad-s", type=float, default=0.6, help="每轮首尾静止段时长 s（默认 0.6）")
    parser.add_argument("--min-margin-px", type=float, default=20.0, help="轨迹预检要求 40 角点距四边最小边距 px")
    parser.add_argument("--pattern", type=_parse_pattern, default=PATTERN_SIZE, help="棋盘格内角点（默认 8x5）")
    parser.add_argument("--square-mm", type=float, default=SQUARE_MM, help="棋盘格单格边长 mm（默认 24.86）")
    parser.add_argument("--board-thickness-mm", type=float, default=BOARD_THICKNESS_MM,
                        help="棋盘底板厚度 mm（默认 2.65）")
    parser.add_argument("--out-dir", type=Path, help="输出目录（默认 outputs/wrist-latency-calib/session-<时间戳>）")
    parser.add_argument("--save-frames", action="store_true", help="额外保存全量灰度帧压缩包（体积较大）")
    parser.add_argument("--no-return-home", action="store_true", help="采集完成后停在中心位，不自动回 home_deg")
    parser.add_argument("--show", action="store_true", help="预检时弹窗显示棋盘格叠加图")
    args = parser.parse_args(argv)
    if args.no_arm and not args.check_only:
        parser.error("--no-arm 仅允许与 --check-only 同时使用")
    if args.trials < 1 or args.trials > 20:
        parser.error("--trials 应在 [1, 20] 内")
    if not 2.0 <= args.max_speed_deg_s <= MAX_SAFE_SPEED_DEG_S:
        parser.error(f"--max-speed-deg-s 必须在 [2.0, {MAX_SAFE_SPEED_DEG_S:g}] 范围内（< 0.50 rad/s 安全上限）")
    if args.static_pad_s < 0.3:
        parser.error("--static-pad-s 至少 0.3 s 以保证静止位姿锚定")
    if args.min_margin_px < 0:
        parser.error("--min-margin-px 不能为负")
    return args


def _raised_cosine_pulses(
    direction: np.ndarray,
    pulses: tuple[tuple[float, float], ...],
    control_hz: float,
    max_speed_deg_s: float,
    max_step_deg: float,
) -> np.ndarray:
    """按非对称变周期余弦脉冲生成 C1 平滑（端点速度为 0）的关节偏移序列。"""
    direction = np.asarray(direction, dtype=float)
    peak_axis = float(np.max(np.abs(direction)))
    if peak_axis <= 1e-9:
        raise ValueError("Excitation direction must be non-zero")
    dt = 1.0 / control_hz
    speed_cap = min(max_speed_deg_s, max_step_deg * control_hz * 0.95)
    segments: list[np.ndarray] = []
    for scale, nominal_duration in pulses:
        amp_max = abs(scale) * peak_axis
        min_duration = (np.pi * amp_max) / max(1e-6, speed_cap)
        duration = max(nominal_duration, min_duration)
        steps = max(4, int(np.ceil(duration * control_hz)))
        u = np.arange(1, steps + 1, dtype=float) / steps
        wave = 0.5 * (1.0 - np.cos(2.0 * np.pi * u))
        segments.append(np.outer(scale * wave, direction))
    return np.vstack(segments)


def build_excitation_trajectory(
    q_center_deg: np.ndarray,
    kin: SO101Kinematics,
    bounds: Bounds,
    *,
    mode: str = "combo",
    control_hz: float = 30.0,
    amp_f1_deg: float = 9.0,
    amp_pitch_deg: float = 3.5,
    max_speed_deg_s: float = 22.0,
    static_pad_s: float = 0.6,
    max_step_deg: float = MAX_SAFE_STEP_DEG,
) -> tuple[np.ndarray, np.ndarray, list[str], dict]:
    """生成经过完整几何与速度安全护栏核验的往复激励轨迹。

    返回 `(t_rel_s, q_traj_deg, segment_tags, stats)`。
    """
    if max_speed_deg_s > MAX_SAFE_SPEED_DEG_S + 1e-9:
        raise ValueError(f"max_speed_deg_s={max_speed_deg_s} exceeds safety cap {MAX_SAFE_SPEED_DEG_S}")
    step_limit = min(float(max_step_deg), MAX_SAFE_STEP_DEG, kin.max_step_deg)
    q0 = np.asarray(q_center_deg, dtype=float)
    kin.check_step_safety(q0, q0, bounds=bounds, max_step_deg=step_limit)

    yaw_dir = np.array([amp_f1_deg, 0.0, 0.0, 0.0, 0.0], dtype=float)
    # F2/F3 协同微幅往复：激发主重力承重轴，且单位角位移像素灵敏度与 F1 基本一致（~68 px_vec/deg）。
    pitch_dir = np.array([0.0, 0.80, 0.20, 0.0, 0.0], dtype=float) * amp_pitch_deg

    # 非对称变周期脉冲，打破单频周期对称性，防止互相关产生等高次峰。
    yaw_pulses_combo = ((1.0, 1.15), (-0.85, 0.90), (0.95, 1.35))
    pitch_pulses_combo = ((1.0, 1.10), (-0.85, 0.88), (0.95, 1.30))
    single_pulses = ((1.0, 1.15), (-0.85, 0.90), (0.95, 1.35), (-0.75, 1.00))

    n_static = max(4, int(round(static_pad_s * control_hz)))
    blocks: list[tuple[str, np.ndarray]] = [("static_start", np.zeros((n_static, 5), dtype=float))]
    if mode == "combo":
        blocks.append(("yaw", _raised_cosine_pulses(yaw_dir, yaw_pulses_combo, control_hz, max_speed_deg_s, step_limit)))
        blocks.append(("pause", np.zeros((max(3, int(round(0.40 * control_hz))), 5), dtype=float)))
        blocks.append(("pitch_z", _raised_cosine_pulses(pitch_dir, pitch_pulses_combo, control_hz, max_speed_deg_s, step_limit)))
    elif mode == "yaw":
        blocks.append(("yaw", _raised_cosine_pulses(yaw_dir, single_pulses, control_hz, max_speed_deg_s, step_limit)))
    elif mode == "pitch_z":
        blocks.append(("pitch_z", _raised_cosine_pulses(pitch_dir, single_pulses, control_hz, max_speed_deg_s, step_limit)))
    else:
        raise ValueError(f"Unsupported motion mode: {mode!r}")
    blocks.append(("static_end", np.zeros((n_static, 5), dtype=float)))

    offsets = np.vstack([arr for _, arr in blocks])
    tags: list[str] = []
    for tag, arr in blocks:
        tags.extend([tag] * len(arr))
    q_traj = q0[None, :] + offsets
    t_rel = np.arange(len(q_traj), dtype=float) / control_hz

    # 全轨迹逐点安全与速度上限核验。
    max_step_actual = 0.0
    for idx in range(len(q_traj) - 1):
        step = float(np.max(np.abs(q_traj[idx + 1] - q_traj[idx])))
        max_step_actual = max(max_step_actual, step)
        kin.check_step_safety(q_traj[idx], q_traj[idx + 1], bounds=bounds, max_step_deg=step_limit)
    peak_speed = max_step_actual * control_hz
    if peak_speed > MAX_SAFE_SPEED_DEG_S + 1e-6:
        raise ValueError(f"Trajectory peak speed {peak_speed:.2f} deg/s exceeds {MAX_SAFE_SPEED_DEG_S:g} deg/s")

    stats = {
        "mode": mode,
        "steps": int(len(q_traj)),
        "duration_s": float(t_rel[-1]) if len(t_rel) else 0.0,
        "control_hz": float(control_hz),
        "max_step_deg": float(max_step_actual),
        "peak_speed_deg_s": float(peak_speed),
        "peak_speed_rad_s": float(np.deg2rad(peak_speed)),
        "joint_span_deg": np.ptp(q_traj, axis=0).round(3).tolist(),
    }
    return t_rel, q_traj, tags, stats


def validate_trajectory_visibility(
    kin: SO101Kinematics,
    q_traj_deg: np.ndarray,
    T_base_board: np.ndarray,
    obj_points: np.ndarray,
    image_size: tuple[int, int],
    *,
    min_margin_px: float = 20.0,
) -> dict:
    """在真正运动前，用静止标定的棋盘格位姿模拟整条轨迹的 40 角点视野边距。"""
    worst_margin = float("inf")
    worst_step = 0
    all_in_front = True
    u_min, v_min = float("inf"), float("inf")
    u_max, v_max = -float("inf"), -float("inf")
    for idx, q in enumerate(q_traj_deg):
        uv, in_front = project_board_corners(kin, q, T_base_board, obj_points)
        if not in_front:
            all_in_front = False
            worst_margin = -float("inf")
            worst_step = idx
            break
        margin = corner_margin_px(uv, image_size)
        if margin < worst_margin:
            worst_margin = margin
            worst_step = idx
        u_min = min(u_min, float(uv[:, 0].min()))
        u_max = max(u_max, float(uv[:, 0].max()))
        v_min = min(v_min, float(uv[:, 1].min()))
        v_max = max(v_max, float(uv[:, 1].max()))
    passed = bool(all_in_front and worst_margin >= min_margin_px)
    return {
        "passed": passed,
        "all_in_front": all_in_front,
        "min_margin_px": float(worst_margin),
        "required_margin_px": float(min_margin_px),
        "worst_step": int(worst_step),
        "u_bounds_px": [round(u_min, 1), round(u_max, 1)] if np.isfinite(u_min) else None,
        "v_bounds_px": [round(v_min, 1), round(v_max, 1)] if np.isfinite(v_min) else None,
    }


def _draw_chessboard_overlay(
    image: np.ndarray,
    corners: np.ndarray | None,
    pattern_size: tuple[int, int],
    lines: list[str],
    *,
    bbox_uv: tuple[float, float, float, float] | None = None,
) -> np.ndarray:
    canvas = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR) if image.ndim == 2 else image.copy()
    if corners is not None:
        cv2.drawChessboardCorners(canvas, pattern_size, corners.reshape(-1, 1, 2).astype(np.float32), True)
        p0 = tuple(np.rint(corners[0]).astype(int))
        cv2.circle(canvas, p0, 8, (0, 255, 255), 2)
    if bbox_uv is not None:
        u0, v0, u1, v1 = [int(round(v)) for v in bbox_uv]
        cv2.rectangle(canvas, (u0, v0), (u1, v1), (255, 180, 0), 2)
    for row, text in enumerate(lines):
        y = 28 + row * 26
        cv2.putText(canvas, text, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(canvas, text, (16, y), cv2.FONT_HERSHEY_SIMPLEX, 0.68, (80, 255, 120), 1, cv2.LINE_AA)
    return canvas


def _save_diagnostic_plot(out_path: Path, trial_results: list[dict], summary: dict) -> None:
    """绘制三联诊断图：速度对齐曲线、互相关/重投影曲线、补偿前后静物伪速度与偏移。"""
    if not trial_results:
        return
    # 选择主方法相关性最高的有效轮次作为代表展示（无有效轮时取第一轮）。
    rep = max(
        trial_results,
        key=lambda t: t["methods"]["velocity_xcorr"].get("r")
        if t["methods"]["velocity_xcorr"].get("r") is not None else -1.0,
    )
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        return

    fig, axes = plt.subplots(3, 1, figsize=(11.5, 11.0), dpi=130)
    vel = rep["methods"]["velocity_xcorr"]
    proj = rep["methods"]["projected_velocity_xcorr"]
    reproj = rep["methods"]["reprojection"]
    cal_key = summary.get("recommended_source") or "velocity_xcorr"
    cal_ms = summary.get("recommended_latency_ms")
    cur_ms = summary.get("current_latency_ms", 25.0)

    # Panel 1: 归一化速度幅值对比（当前配置 vs 标定延迟）。
    ax = axes[0]
    t_grid = np.asarray(vel.get("grid_t_s", []), dtype=float)
    ref_spd = np.asarray(vel.get("reference_speed", []), dtype=float)
    vis_spd = np.asarray(vel.get("visual_speed", []), dtype=float)
    if len(t_grid) and len(ref_spd) == len(t_grid) and len(vis_spd) == len(t_grid):
        t0 = t_grid[0]
        r_norm = ref_spd / max(1e-9, float(np.max(ref_spd)))
        v_norm = vis_spd / max(1e-9, float(np.max(vis_spd)))
        ax.plot(t_grid - t0, r_norm, label="Encoder |dq/dt| (norm)", color="#1f77b4", lw=1.6)
        ax.plot(t_grid - t0 - cur_ms / 1000.0, v_norm, label=f"Visual |du/dt| shifted -{cur_ms:.1f} ms (current)",
                color="#ff7f0e", lw=1.2, alpha=0.8, ls="--")
        if vel.get("latency_s") is not None:
            ax.plot(t_grid - t0 - vel["latency_s"], v_norm,
                    label=f"Visual |du/dt| shifted -{vel['latency_ms']:.1f} ms (calibrated)",
                    color="#2ca02c", lw=1.5)
    ax.set_title(f"{rep['trial']} - Speed Envelope Alignment (status={summary['status']})")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Normalized Speed")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.5)

    # Panel 2: 互相关曲线与重投影 RMSE 曲线。
    ax = axes[1]
    if len(vel.get("lag_ms", [])):
        ax.plot(vel["lag_ms"], vel["corr"], label=f"Vel-Mag XCorr (r={vel.get('r') or 0:.3f}, {vel.get('latency_ms') or 0:.1f} ms)",
                color="#1f77b4", lw=1.6)
    if len(proj.get("lag_ms", [])):
        ax.plot(proj["lag_ms"], proj["corr"], label=f"Proj-2D XCorr (r={proj.get('r') or 0:.3f}, {proj.get('latency_ms') or 0:.1f} ms)",
                color="#2ca02c", lw=1.4)
    ax.axvline(cur_ms, color="#ff7f0e", ls="--", lw=1.2, label=f"Current cfg ({cur_ms:.1f} ms)")
    if cal_ms is not None:
        ax.axvline(cal_ms, color="#d62728", ls="-.", lw=1.3, label=f"Recommended ({cal_ms:.1f} ms)")
    ax.set_xlabel("Lag (ms)  [positive = visual frame arrives later than encoder]")
    ax.set_ylabel("Normalized Cross-Correlation")
    ax.grid(True, alpha=0.3)
    ax2 = ax.twinx()
    if len(reproj.get("lag_ms", [])):
        ax2.plot(reproj["lag_ms"], reproj["rmse_px"], color="#9467bd", lw=1.2, alpha=0.8,
                 label=f"Reproj RMSE ({reproj.get('latency_ms') or 0:.1f} ms)")
        ax2.set_ylabel("Reprojection RMSE (px)", color="#9467bd")
    h1, l1 = ax.get_legend_handles_labels()
    h2, l2 = ax2.get_legend_handles_labels()
    ax.legend(h1 + h2, l1 + l2, loc="lower left", fontsize=8.0)

    # Panel 3: 静止棋盘格反投影伪速度对比（当前配置 vs 标定值，附 25 mm/s M2.1 门限）。
    ax = axes[2]
    stab_cur = rep["stability"].get("current")
    stab_cal = rep["stability"].get(cal_key)
    t_ref0 = None
    if stab_cur and len(stab_cur.get("speed_t_vis", [])):
        t_ref0 = stab_cur["speed_t_vis"][0]
        ax.plot(stab_cur["speed_t_vis"] - t_ref0, stab_cur["speed_mm_s"],
                label=f"Current {cur_ms:.1f} ms (p95={stab_cur['speed_p95_mm_s']:.1f}, max={stab_cur['speed_max_mm_s']:.1f} mm/s, >25: {stab_cur['exceed_25_count']})",
                color="#ff7f0e", lw=1.2, alpha=0.85)
    if stab_cal and len(stab_cal.get("speed_t_vis", [])):
        base_t = stab_cal["speed_t_vis"][0] if t_ref0 is None else t_ref0
        ax.plot(stab_cal["speed_t_vis"] - base_t, stab_cal["speed_mm_s"],
                label=f"Calibrated {stab_cal['latency_s']*1000:.1f} ms (p95={stab_cal['speed_p95_mm_s']:.1f}, max={stab_cal['speed_max_mm_s']:.1f} mm/s, >25: {stab_cal['exceed_25_count']})",
                color="#2ca02c", lw=1.4)
    ax.axhline(25.0, color="#d62728", ls="--", lw=1.2, label="M2.1 push_speed_mm_s limit (25 mm/s)")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Static Board Pseudo-Speed (mm/s)")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="upper right", fontsize=8.0)

    fig.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path)
    plt.close(fig)


def _format_report_md(meta: dict, trial_results: list[dict], summary: dict) -> str:
    def _fmt(val, unit: str = "", digits: int = 2) -> str:
        if val is None:
            return "—"
        return f"{val:.{digits}f}{unit}"

    lines = [
        "# 腕部相机与编码器时间延迟标定报告",
        "",
        f"- **结论状态**：`{summary['status']}`",
        f"- **当前配置值**：`capture_latency_s = {summary['current_latency_s']:.4f} s`（`{summary['current_latency_ms']:.1f} ms`）",
        f"- **建议标定值**：`capture_latency_s = {summary['recommended_latency_s']}` s（`{_fmt(summary['recommended_latency_ms'], ' ms')}`，来源 `{summary['recommended_source']}`）",
        f"- **跨方法极差**：{_fmt(summary['cross_method_spread_ms'], ' ms')}",
        f"- **棋盘格首尾静止漂移最大值**：{_fmt(summary['max_board_start_end_drift_mm'], ' mm')}",
        f"- **棋盘格参数**：`{meta['pattern_size'][0]}×{meta['pattern_size'][1]}` 内角点，格宽 `{meta['square_mm']} mm`，运动模式 `{meta.get('motion_mode', 'unknown')}`",
        "",
    ]
    if summary["fail_reasons"]:
        lines.append("> **失败项**：" + "；".join(summary["fail_reasons"]))
        lines.append("")
    if summary["warn_reasons"]:
        lines.append("> **告警项**：" + "；".join(summary["warn_reasons"]))
        lines.append("")

    lines.extend([
        "## 各轮结果明细",
        "",
        f"| 轮次 | 有效帧 | Vel-XCorr (ms / r) | Proj-2D (ms / r) | Reproj (ms / RMSE px) | {summary['current_latency_ms']:.1f} ms 静物 XY std / 伪速 P95 / >25帧 | 标定后静物 XY std / 伪速 P95 / >25帧 |",
        "| :--- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    rec_src = summary.get("recommended_source") or "velocity_xcorr"
    for tr in trial_results:
        m_vel = tr["methods"]["velocity_xcorr"]
        m_proj = tr["methods"]["projected_velocity_xcorr"]
        m_rep = tr["methods"]["reprojection"]
        sc = tr["stability"].get("current", {})
        scal = tr["stability"].get(rec_src, {})
        lines.append(
            f"| {tr['trial']} | {tr['vis_valid_frames']}/{tr['vis_frames']} ({tr['vis_valid_ratio']*100:.1f}%) "
            f"| {_fmt(m_vel.get('latency_ms'), ' ms', 1)} / {_fmt(m_vel.get('r'), '', 3)} "
            f"| {_fmt(m_proj.get('latency_ms'), ' ms', 1)} / {_fmt(m_proj.get('r'), '', 3)} "
            f"| {_fmt(m_rep.get('latency_ms'), ' ms', 1)} / {_fmt(m_rep.get('reproj_rmse_px'), ' px', 2)} "
            f"| {_fmt(sc.get('xy_std_mm'), ' mm')} / {_fmt(sc.get('speed_p95_mm_s'), ' mm/s', 1)} / {sc.get('exceed_25_count', '—')} "
            f"| {_fmt(scal.get('xy_std_mm'), ' mm')} / {_fmt(scal.get('speed_p95_mm_s'), ' mm/s', 1)} / {scal.get('exceed_25_count', '—')} |"
        )

    lines.extend([
        "",
        "## 跨轮汇总统计",
        "",
        "| 方法 | 有效轮次 | 中位数 (ms) | 均值 (ms) | 标准差 (ms) | 极差 (ms) | 最低 / 中位相关性 r |",
        "| :--- | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for name, stat in summary["methods"].items():
        r_text = "—" if stat.get("r_min") is None else f"{stat['r_min']:.3f} / {stat['r_median']:.3f}"
        lines.append(
            f"| `{name}` | {stat['n_valid']}/{stat['n_total']} | {_fmt(stat['median_ms'], '', 2)} "
            f"| {_fmt(stat['mean_ms'], '', 2)} | {_fmt(stat['std_ms'], '', 2)} "
            f"| {_fmt(stat['range_ms'], '', 2)} | {r_text} |"
        )

    # 若存在 combo 分段（如 yaw vs pitch_z），输出对比。
    seg_rows = []
    for tr in trial_results:
        for seg_name, seg_data in tr.get("segments", {}).items():
            sv = seg_data.get("velocity_xcorr", {})
            sp = seg_data.get("projected_velocity_xcorr", {})
            seg_rows.append(
                f"| {tr['trial']} | `{seg_name}` | {seg_data.get('frames', 0)} "
                f"| {_fmt(sv.get('latency_ms'), ' ms', 1)} / {_fmt(sv.get('r'), '', 3)} "
                f"| {_fmt(sp.get('latency_ms'), ' ms', 1)} / {_fmt(sp.get('r'), '', 3)} |"
            )
    if seg_rows:
        lines.extend([
            "",
            "## 分轴子段交叉对比（水平轴 vs 重力轴）",
            "",
            "| 轮次 | 子段 | 有效帧 | Vel-XCorr (ms / r) | Proj-2D (ms / r) |",
            "| :--- | :--- | ---: | ---: | ---: |",
            *seg_rows,
        ])

    lines.extend([
        "",
        "## 静止目标定位稳定性汇总对比（各轮中位数）",
        "",
        "| 延迟配置 | XY std (mm) | XY P95 (mm) | XY max (mm) | 伪速度 P95 (mm/s) | 伪速度 max (mm/s) | 超 25 mm/s 总帧数 | 重投影 RMSE (px) |",
        "| :--- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |",
    ])
    for label, key in (("0 ms（未补偿）", "zero"), (f"{summary['current_latency_ms']:.1f} ms（现配置）", "current"),
                       (f"{_fmt(summary['recommended_latency_ms'], ' ms', 1)}（标定值）", "calibrated")):
        st = summary["stability_comparison"].get(key, {})
        lines.append(
            f"| {label} | {_fmt(st.get('xy_std_mm'))} | {_fmt(st.get('xy_p95_mm'))} | {_fmt(st.get('xy_max_mm'))} "
            f"| {_fmt(st.get('speed_p95_mm_s'), '', 1)} | {_fmt(st.get('speed_max_mm_s'), '', 1)} "
            f"| {st.get('total_exceed_25_count', '—')} | {_fmt(st.get('reproj_rmse_px'))} |"
        )
    lines.append("")
    return "\n".join(lines)


def _write_outputs(out_dir: Path, meta: dict, trial_results: list[dict], summary: dict) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "meta.json").write_text(json.dumps(to_json_ready(meta), ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    payload = {
        "summary": to_json_ready(summary),
        "trials": to_json_ready(trial_results, drop_series=True),
    }
    (out_dir / "summary.json").write_text(json.dumps(payload, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (out_dir / "report.md").write_text(_format_report_md(meta, trial_results, summary), encoding="utf-8")
    _save_diagnostic_plot(out_dir / "latency_diag.png", trial_results, summary)


def _print_summary(summary: dict, out_dir: Path | None = None) -> None:
    print(f"\n=== 腕部时间延迟标定汇总 [{summary['status']}] ===")
    print(f"当前配置: {summary['current_latency_ms']:.1f} ms ({summary['current_latency_s']:.4f} s)")
    rec_ms = summary["recommended_latency_ms"]
    rec_s = summary["recommended_latency_s"]
    print(f"推荐标定: {rec_ms:.2f} ms ({rec_s:.5f} s, source={summary['recommended_source']})" if rec_ms is not None else "推荐标定: 无效")
    for name, stat in summary["methods"].items():
        if stat["median_ms"] is not None:
            r_info = f", r_min={stat['r_min']:.3f}" if stat.get("r_min") is not None else ""
            print(f"  - {name:24s}: median={stat['median_ms']:.2f} ms, std={stat['std_ms']:.2f} ms, "
                  f"range={stat['range_ms']:.2f} ms (n={stat['n_valid']}/{stat['n_total']}{r_info})")
    cur = summary["stability_comparison"]["current"]
    cal = summary["stability_comparison"]["calibrated"]
    if cur.get("speed_p95_mm_s") is not None and cal.get("speed_p95_mm_s") is not None:
        print(f"静物定位稳定性 ({summary['current_latency_ms']:.1f} ms -> 标定值): "
              f"XY_std {cur['xy_std_mm']:.2f} -> {cal['xy_std_mm']:.2f} mm | "
              f"伪速P95 {cur['speed_p95_mm_s']:.1f} -> {cal['speed_p95_mm_s']:.1f} mm/s | "
              f">25mm/s帧数 {cur['total_exceed_25_count']} -> {cal['total_exceed_25_count']}")
    for msg in summary["fail_reasons"]:
        print(f"[FAIL] {msg}")
    for msg in summary["warn_reasons"]:
        print(f"[WARN] {msg}")
    if out_dir is not None:
        print(f"输出目录: {out_dir}")


def _run_dry_run(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> None:
    obj_points = board_object_points(args.pattern, args.square_mm)
    home = np.asarray(cfg["home_deg"], dtype=float)
    kin.check_step_safety(home, home)
    q_center = kin.topdown_ik(np.asarray(args.center_xyz, dtype=float), args.tilt_deg, None, seed=home)
    kin.check_step_safety(home, q_center, max_step_deg=float(np.max(np.abs(q_center - home))))
    t_rel, q_traj, tags, traj_stats = build_excitation_trajectory(
        q_center, kin, kin.bounds, mode=args.motion_mode, control_hz=cfg["ibvs"]["control_hz"],
        amp_f1_deg=args.amp_f1_deg, amp_pitch_deg=args.amp_pitch_deg,
        max_speed_deg_s=args.max_speed_deg_s, static_pad_s=args.static_pad_s,
    )

    # 在工作区中心桌面放置一块虚拟平放棋盘格，检查全程 40 角点视野边距。
    cam0 = kin.forward_camera(q_center)
    board_z = cfg["geometry"]["table_z_mm"] + args.board_thickness_mm
    ray = cam0[:3, :3] @ np.array([0.0, 0.0, 1.0])
    scale = (board_z - cam0[2, 3]) / ray[2]
    center_xy = cam0[:2, 3] + scale * ray[:2]
    T_base_board = np.eye(4)
    T_base_board[:3, 3] = np.r_[center_xy - obj_points.mean(axis=0)[:2], board_z]
    vis_check = validate_trajectory_visibility(
        kin, q_traj, T_base_board, obj_points, tuple(cfg["image_size"]), min_margin_px=args.min_margin_px,
    )
    if not vis_check["passed"]:
        raise RuntimeError(f"Offline visibility check failed: {vis_check}")

    # 合成 68 ms 真实延迟 + 30 Hz 帧间隔抖动 + 0.25 px 像素噪声，验证整套求解与稳定性对比闭环。
    true_latency_s = 0.068
    rng = np.random.default_rng(20261220)
    t_proprio = np.linspace(t_rel[0], t_rel[-1], len(t_rel) * 2)
    q_proprio = np.column_stack([np.interp(t_proprio, t_rel, q_traj[:, j]) for j in range(5)])
    t_vis = t_rel + rng.normal(0.0, 0.002, size=len(t_rel))
    t_vis = np.maximum.accumulate(t_vis + np.arange(len(t_vis)) * 1e-6)
    corners = np.empty((len(t_vis), len(obj_points), 2), dtype=float)
    for idx, tv in enumerate(t_vis):
        q_exp = np.array([np.interp(tv - true_latency_s, t_proprio, q_proprio[:, j]) for j in range(5)])
        uv, ok = project_board_corners(kin, q_exp, T_base_board, obj_points)
        if not ok:
            raise RuntimeError("Synthetic projection failed")
        corners[idx] = uv + rng.normal(0.0, 0.25, size=uv.shape)
    trial = analyze_trial(
        kin, t_proprio, q_proprio, t_vis, corners, obj_points,
        current_latency_s=cfg["wrist_tracker"]["capture_latency_s"],
        segment_tags=tags, trial_name="dry_run_synth",
    )
    summary = summarize_trials([trial], current_latency_s=cfg["wrist_tracker"]["capture_latency_s"], min_trials=1)
    est_ms = trial["methods"]["velocity_xcorr"]["latency_ms"]
    proj_ms = trial["methods"]["projected_velocity_xcorr"]["latency_ms"]
    reproj_ms = trial["methods"]["reprojection"]["latency_ms"]
    if est_ms is None or abs(est_ms - 68.0) > 2.5 or proj_ms is None or abs(proj_ms - 68.0) > 2.0 or reproj_ms is None or abs(reproj_ms - 68.0) > 2.0:
        raise RuntimeError(f"Dry-run synthetic latency accuracy failed: vel={est_ms}, proj={proj_ms}, reproj={reproj_ms}")
    print(
        f"离线预检通过 / Offline dry-run passed. mode={args.motion_mode}, "
        f"steps={traj_stats['steps']}, peak_speed={traj_stats['peak_speed_deg_s']:.2f} deg/s "
        f"({traj_stats['peak_speed_rad_s']:.3f} rad/s), min_margin={vis_check['min_margin_px']:.1f} px, "
        f"synth(68.0 ms) -> vel={est_ms:.2f} ms (r={trial['methods']['velocity_xcorr']['r']:.4f}), "
        f"proj={proj_ms:.2f} ms, reproj={reproj_ms:.2f} ms, summary={summary['status']}"
    )


def _run_replay(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> None:
    session_dir = args.replay.expanduser().resolve()
    meta_path = session_dir / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {
        "pattern_size": list(args.pattern),
        "square_mm": float(args.square_mm),
        "board_thickness_mm": float(args.board_thickness_mm),
        "motion_mode": args.motion_mode,
        "current_latency_s": float(cfg["wrist_tracker"]["capture_latency_s"]),
    }
    pattern = tuple(int(v) for v in meta.get("pattern_size", args.pattern))
    square_mm = float(meta.get("square_mm", args.square_mm))
    obj_points = board_object_points(pattern, square_mm)
    trial_files = sorted(session_dir.glob("trial_*.npz"))
    trial_files = [p for p in trial_files if not p.stem.endswith("_frames")]
    if not trial_files:
        raise FileNotFoundError(f"No trial_*.npz files found in {session_dir}")

    current_latency_s = float(cfg["wrist_tracker"]["capture_latency_s"])
    trial_results: list[dict] = []
    for path in trial_files:
        with np.load(path, allow_pickle=False) as data:
            t_proprio = data["t_proprio"]
            q_proprio = data["q_proprio"]
            t_vis = data["t_vis"]
            corners_px = data["corners_px"]
            valid_mask = data["valid_mask"].astype(bool) if "valid_mask" in data else None
            segment_tags = data["segment_tags"].tolist() if "segment_tags" in data else None
        trial_results.append(analyze_trial(
            kin, t_proprio, q_proprio, t_vis, corners_px, obj_points,
            current_latency_s=current_latency_s, valid_mask=valid_mask,
            segment_tags=segment_tags, trial_name=path.stem,
        ))
    summary = summarize_trials(trial_results, current_latency_s=current_latency_s)
    out_dir = session_dir if args.out_dir is None else args.out_dir.expanduser().resolve()
    _write_outputs(out_dir, meta, trial_results, summary)
    _print_summary(summary, out_dir)


def _default_out_dir() -> Path:
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    return Path("outputs/wrist-latency-calib") / f"session-{stamp}"


class _FrameCollector:
    """采集期间在后台拉取腕部原始帧并转灰度缓存于内存，避免阻塞控制循环。"""

    def __init__(self, stream: WristCameraStream):
        self._stream = stream
        self._stop = Event()
        self._thread: Thread | None = None
        self.frames: list[np.ndarray] = []
        self.timestamps: list[float] = []
        self.seqs: list[int] = []
        self.error: Exception | None = None

    def start(self) -> None:
        self._stop.clear()
        self._thread = Thread(target=self._run, name="wrist-latency-collector", daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while not self._stop.is_set():
            try:
                frame = self._stream.read_latest(0.15)
            except TimeoutError:
                continue
            except Exception as exc:
                self.error = exc
                return
            gray = cv2.cvtColor(frame.bgr, cv2.COLOR_BGR2GRAY)
            self.frames.append(gray)
            self.timestamps.append(float(frame.timestamp_s))
            self.seqs.append(int(frame.seq))

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def _warmup_wrist(stream: WristCameraStream, frames: int = 5) -> np.ndarray:
    latest = None
    for idx in range(max(1, frames)):
        latest = stream.read_latest(5.0 if idx == 0 else 2.0)
    assert latest is not None
    return latest.bgr


def _run_check_only(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> None:
    obj_points = board_object_points(args.pattern, args.square_mm)
    out_dir = _default_out_dir() if args.out_dir is None else args.out_dir.expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    stream = WristCameraStream(cfg["camera"], tuple(cfg["image_size"]), cfg.get("camera_fourcc", "YUYV"))
    arm = None if args.no_arm else SO101ServoBus(cfg, kin)
    try:
        stream.start()
        bgr = _warmup_wrist(stream, int(cfg.get("camera_warmup_frames", 5)))
        det = detect_chessboard_corners(bgr, args.pattern)
        q_now = None
        bounds = kin.bounds
        if arm is not None:
            arm.connect()
            bounds = arm.read_joint_bounds()
            q_now, _ = arm.motor_snapshot()
        lines = []
        bbox_uv = None
        if det is None:
            lines.append(f"Chessboard {args.pattern[0]}x{args.pattern[1]} NOT FOUND")
            print(f"[CHECK] 未检测到 {args.pattern[0]}x{args.pattern[1]} 棋盘格，请调整棋盘格位置或照明。")
            corners = None
        else:
            corners, margin = det
            lines.append(f"Detected {args.pattern[0]}x{args.pattern[1]} | min_margin={margin:.1f} px")
            print(f"[CHECK] 检出 {args.pattern[0]}x{args.pattern[1]} 棋盘格，四边最小边距 = {margin:.1f} px")
            if q_now is not None:
                static = estimate_static_board_pose(kin, [q_now[:5]], [corners], obj_points)
                center = static["board_center_base_mm"]
                lines.append(f"Board base center=({center[0]:.1f}, {center[1]:.1f}, {center[2]:.1f}) mm | RMSE={static['reproj_rmse_px']:.2f} px")
                print(f"[CHECK] 当前姿态估算棋盘中心 = ({center[0]:.1f}, {center[1]:.1f}, {center[2]:.1f}) mm, "
                      f"静态 PnP RMSE = {static['reproj_rmse_px']:.2f} px")
                try:
                    q_center = q_now[:5] if args.use_current_pose else kin.topdown_ik(
                        np.asarray(args.center_xyz, dtype=float), args.tilt_deg, None, bounds=bounds, seed=q_now[:5],
                    )
                    _, q_traj, _, _ = build_excitation_trajectory(
                        q_center, kin, bounds, mode=args.motion_mode, control_hz=cfg["ibvs"]["control_hz"],
                        amp_f1_deg=args.amp_f1_deg, amp_pitch_deg=args.amp_pitch_deg,
                        max_speed_deg_s=args.max_speed_deg_s, static_pad_s=args.static_pad_s,
                    )
                    vis = validate_trajectory_visibility(
                        kin, q_traj, static["T_base_board"], obj_points, tuple(cfg["image_size"]),
                        min_margin_px=args.min_margin_px,
                    )
                    status_str = "PASS" if vis["passed"] else "TIGHT/OUT"
                    lines.append(f"Trajectory visibility ({args.motion_mode}): {status_str} min_margin={vis['min_margin_px']:.1f} px")
                    print(f"[CHECK] 预测 {args.motion_mode} 轨迹全程视野: {status_str}, "
                          f"最小角点边距 = {vis['min_margin_px']:.1f} px (要求 >= {args.min_margin_px:.1f} px)")
                    if vis["u_bounds_px"] is not None:
                        bbox_uv = (vis["u_bounds_px"][0], vis["v_bounds_px"][0],
                                   vis["u_bounds_px"][1], vis["v_bounds_px"][1])
                except ValueError as exc:
                    lines.append(f"Trajectory check skipped: {exc}")
                    print(f"[CHECK] 轨迹视野预检跳过: {exc}")
        overlay = _draw_chessboard_overlay(bgr, corners, args.pattern, lines, bbox_uv=bbox_uv)
        preview_path = out_dir / "preview.png"
        cv2.imwrite(str(preview_path), overlay)
        print(f"[CHECK] 预览图已保存: {preview_path}")
        if args.show:
            cv2.imshow("Wrist Latency Check", overlay)
            cv2.waitKey(0)
            cv2.destroyAllWindows()
    finally:
        stream.close()
        if arm is not None and arm.robot is not None:
            arm.disconnect(disable_torque=False)


def _assign_segment_tags(t_vis: np.ndarray, t_cmd: np.ndarray, cmd_tags: list[str]) -> list[str]:
    if len(t_cmd) == 0:
        return ["unknown"] * len(t_vis)
    idx = np.clip(np.searchsorted(t_cmd, t_vis, side="right") - 1, 0, len(cmd_tags) - 1)
    return [cmd_tags[int(i)] for i in idx]


def _run_live(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> None:
    obj_points = board_object_points(args.pattern, args.square_mm)
    out_dir = _default_out_dir() if args.out_dir is None else args.out_dir.expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    current_latency_s = float(cfg["wrist_tracker"]["capture_latency_s"])
    control_hz = float(cfg["ibvs"]["control_hz"])
    period = 1.0 / control_hz

    def _sigterm_handler(_signum, _frame):
        raise KeyboardInterrupt("Received SIGTERM")

    prev_sigterm = signal.signal(signal.SIGTERM, _sigterm_handler)
    stream = WristCameraStream(cfg["camera"], tuple(cfg["image_size"]), cfg.get("camera_fourcc", "YUYV"))
    arm = SO101ServoBus(cfg, kin)
    bounds = kin.bounds
    completed = False
    raw_trials: list[dict] = []
    traj_stats: dict = {}

    try:
        stream.start()
        _warmup_wrist(stream, int(cfg.get("camera_warmup_frames", 5)))
        arm.connect()
        bounds = arm.read_joint_bounds()
        if args.use_current_pose:
            arm.configure_servo_mode(
                acceleration=int(cfg["motion"]["acceleration"]),
                preserve_gripper_goal=False,
                check_cartesian_safety=False,
            )
            arm.open_gripper_smoothly(bounds, label="latency_init_open_gripper")
            current_pose, _ = arm.motor_snapshot()
            kin.check_step_safety(current_pose[:5], current_pose[:5], bounds=bounds)
            open_grip = arm.open_gripper_percent()
            q_center = current_pose[:5].copy()
        else:
            print("[LIVE] 执行无限制初始化：先原地平滑张开夹爪，再平滑回观察位 1 (home_deg) ...")
            initialize_observation_start(
                cfg, kin, arm, bounds,
                poll=lambda: (arm.check_servo_health(), False)[1],
                label_prefix="latency_init",
            )
            open_grip = arm.open_gripper_percent()
            current_pose, _ = arm.motor_snapshot()
            q_center = kin.topdown_ik(
                np.asarray(args.center_xyz, dtype=float), args.tilt_deg, None,
                bounds=bounds, seed=current_pose[:5],
            )
            print(f"[LIVE] 平滑移动到标定中心悬停位 {np.round(q_center, 2).tolist()} ...")
            arm.move_smooth_to(q_center, open_grip, bounds, fine=True, z_dir="auto", label="latency_center")

        _, q_traj, cmd_tags, traj_stats = build_excitation_trajectory(
            q_center, kin, bounds, mode=args.motion_mode, control_hz=control_hz,
            amp_f1_deg=args.amp_f1_deg, amp_pitch_deg=args.amp_pitch_deg,
            max_speed_deg_s=args.max_speed_deg_s, static_pad_s=args.static_pad_s,
        )
        step_limit = min(MAX_SAFE_STEP_DEG, kin.max_step_deg)

        # 运动前静止抓拍 3 帧标定棋盘格位置，并预检全程 40 角点不出框。
        static_qs, static_corners, ref_corners = [], [], None
        last_bgr = None
        for _ in range(3):
            frame = stream.read_latest(2.0)
            q_s, _ = arm.motor_snapshot()
            det = detect_chessboard_corners(frame.bgr, args.pattern, reference_corners=ref_corners)
            last_bgr = frame.bgr
            if det is not None:
                ref_corners = det[0]
                static_qs.append(q_s[:5].copy())
                static_corners.append(det[0])
        if len(static_corners) < 2:
            if last_bgr is not None:
                cv2.imwrite(str(out_dir / "visibility_check_failed.png"), last_bgr)
            raise RuntimeError("中心悬停位未能稳定检出 8x5 棋盘格，已拒绝运动。请先用 --check-only 调整摆位。")
        pre_static = estimate_static_board_pose(kin, static_qs, static_corners, obj_points)
        vis_check = validate_trajectory_visibility(
            kin, q_traj, pre_static["T_base_board"], obj_points, tuple(cfg["image_size"]),
            min_margin_px=args.min_margin_px,
        )
        bbox_uv = None
        if vis_check["u_bounds_px"] is not None:
            bbox_uv = (vis_check["u_bounds_px"][0], vis_check["v_bounds_px"][0],
                       vis_check["u_bounds_px"][1], vis_check["v_bounds_px"][1])
        pre_overlay = _draw_chessboard_overlay(
            last_bgr, static_corners[-1], args.pattern,
            [
                f"Pre-check {args.motion_mode} | min_margin={vis_check['min_margin_px']:.1f} px (req>={args.min_margin_px:.1f})",
                f"Peak speed={traj_stats['peak_speed_deg_s']:.1f} deg/s | trials={args.trials}",
            ],
            bbox_uv=bbox_uv,
        )
        cv2.imwrite(str(out_dir / "visibility_check.png"), pre_overlay)
        if not vis_check["passed"]:
            raise RuntimeError(
                f"轨迹视野预检未通过（最小角点边距 {vis_check['min_margin_px']:.1f} px < {args.min_margin_px:.1f} px），"
                f"已拒绝运动。请查看 {out_dir / 'visibility_check.png'} 并微调棋盘格或减小幅值。"
            )
        print(f"[LIVE] 视野预检通过（全程最小角点边距 {vis_check['min_margin_px']:.1f} px），"
              f"开始采集 {args.trials} 轮 {args.motion_mode} 往复（峰值 {traj_stats['peak_speed_deg_s']:.1f} deg/s）...")

        for trial_idx in range(1, args.trials + 1):
            if trial_idx > 1:
                arm.move_smooth_to(q_center, open_grip, bounds, fine=True, z_dir="auto",
                                   label=f"latency_recenter_{trial_idx}")
                time.sleep(0.35)
            proprio_t: list[float] = []
            proprio_q: list[np.ndarray] = []

            def _record_pose(t_mid: float, q5: np.ndarray) -> None:
                proprio_t.append(float(t_mid))
                proprio_q.append(q5.copy())

            collector = _FrameCollector(stream)
            cmd_t: list[float] = []
            last_health = time.monotonic()
            # 先清一帧并记录头部编码器位姿，保证 t_proprio[0] 早于首帧 t_vis[0]。
            try:
                stream.read_latest(0.2)
            except TimeoutError:
                pass
            arm.set_pose_listener(_record_pose)
            arm.motor_snapshot()
            collector.start()
            try:
                next_tick = time.monotonic()
                for step_idx, q_ref in enumerate(q_traj):
                    now = time.monotonic()
                    if now < next_tick:
                        time.sleep(next_tick - now)
                    tick_now = time.monotonic()
                    if tick_now - last_health >= 0.75:
                        arm.check_servo_health()
                        last_health = tick_now
                    pose, _ = arm.motor_snapshot()
                    cmd_t.append(time.monotonic())
                    arm.send_stream_goal(q_ref, open_grip, bounds, actual_pose=pose,
                                         z_dir="hold", max_step_deg=step_limit)
                    if collector.error is not None:
                        raise RuntimeError(f"Wrist collector error during trial {trial_idx}") from collector.error
                    # 半周期额外读取一次编码器中点，提高编码器时间分辨率（~60 Hz）且不阻塞。
                    mid_target = next_tick + 0.5 * period
                    rem = mid_target - time.monotonic()
                    if rem > 0.002:
                        time.sleep(rem)
                        arm.motor_snapshot()
                    next_tick += period
                # 补采少量尾部编码器样本，确保末帧延迟查询完全落在编码器时间支持区间内。
                tail_end = time.monotonic() + 0.25
                while time.monotonic() < tail_end:
                    arm.motor_snapshot()
                    time.sleep(0.015)
            finally:
                collector.stop()
                arm.set_pose_listener(None)

            print(f"[LIVE] Trial {trial_idx}/{args.trials} 采集完成："
                  f"编码器 {len(proprio_t)} 点，腕部 {len(collector.frames)} 帧。")
            raw_trials.append({
                "trial_name": f"trial_{trial_idx:02d}",
                "t_proprio": np.asarray(proprio_t, dtype=float),
                "q_proprio": np.asarray(proprio_q, dtype=float),
                "t_vis": np.asarray(collector.timestamps, dtype=float),
                "frame_seq": np.asarray(collector.seqs, dtype=np.int64),
                "frames": collector.frames,
                "t_cmd": np.asarray(cmd_t, dtype=float),
                "cmd_tags": list(cmd_tags),
                "q_cmd": q_traj.copy(),
            })

        if not args.no_return_home:
            print("[LIVE] 全部轮次采集结束，平滑返回 home_deg ...")
            arm.move_smooth_to(np.asarray(cfg["home_deg"], dtype=float), open_grip, bounds,
                               fine=True, z_dir="auto", label="latency_return_home")
        else:
            arm.move_smooth_to(q_center, open_grip, bounds, fine=True, z_dir="auto", label="latency_park_center")
        completed = True
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        stream.close()
        if arm.robot is not None:
            try:
                if not completed:
                    arm.soft_brake()
                    arm.hold_current_pose(bounds, preserve_gripper_goal=True)
            finally:
                arm.disconnect(disable_torque=False)

    # 机械臂安全归位并断开串口后，离线检测棋盘格角点、求解延迟并落盘全部结果。
    print("\n[OFFLINE] 正在离线检测棋盘格角点并求解时间延迟...")
    trial_results: list[dict] = []
    for raw in raw_trials:
        n_frames = len(raw["frames"])
        corners_arr = np.full((n_frames, len(obj_points), 2), np.nan, dtype=float)
        valid_mask = np.zeros(n_frames, dtype=bool)
        ref_corners = None
        for idx, gray in enumerate(raw["frames"]):
            det = detect_chessboard_corners(gray, args.pattern, reference_corners=ref_corners)
            if det is not None:
                corners_arr[idx] = det[0]
                valid_mask[idx] = True
                ref_corners = det[0]
        seg_tags = _assign_segment_tags(raw["t_vis"], raw["t_cmd"], raw["cmd_tags"])

        npz_path = out_dir / f"{raw['trial_name']}.npz"
        np.savez_compressed(
            npz_path,
            t_proprio=raw["t_proprio"],
            q_proprio=raw["q_proprio"],
            t_vis=raw["t_vis"],
            frame_seq=raw["frame_seq"],
            corners_px=corners_arr,
            valid_mask=valid_mask,
            segment_tags=np.asarray(seg_tags),
            t_command=raw["t_cmd"],
            q_command=raw["q_cmd"],
        )
        if args.save_frames and n_frames:
            np.savez_compressed(out_dir / f"{raw['trial_name']}_frames.npz",
                                frames=np.asarray(raw["frames"], dtype=np.uint8))
        # 保存首/中/末三张抽样叠加图，便于人工复查角点质量。
        if n_frames:
            for tag_name, sample_idx in (("first", 0), ("mid", n_frames // 2), ("last", n_frames - 1)):
                c = corners_arr[sample_idx] if valid_mask[sample_idx] else None
                ov = _draw_chessboard_overlay(
                    raw["frames"][sample_idx], c, args.pattern,
                    [f"{raw['trial_name']} {tag_name} frame={sample_idx} valid={bool(valid_mask[sample_idx])}"],
                )
                cv2.imwrite(str(out_dir / f"{raw['trial_name']}_{tag_name}.png"), ov)

        result = analyze_trial(
            kin, raw["t_proprio"], raw["q_proprio"], raw["t_vis"], corners_arr, obj_points,
            current_latency_s=current_latency_s, valid_mask=valid_mask,
            segment_tags=seg_tags, trial_name=raw["trial_name"],
        )
        trial_results.append(result)

    meta = {
        "created_at": datetime.now().isoformat(timespec="seconds"),
        "pattern_size": list(args.pattern),
        "square_mm": float(args.square_mm),
        "board_thickness_mm": float(args.board_thickness_mm),
        "motion_mode": args.motion_mode,
        "trials": int(args.trials),
        "current_latency_s": current_latency_s,
        "camera": cfg["camera"],
        "image_size": cfg["image_size"],
        "trajectory": traj_stats,
    }
    summary = summarize_trials(trial_results, current_latency_s=current_latency_s)
    _write_outputs(out_dir, meta, trial_results, summary)
    _print_summary(summary, out_dir)


def _run_init_only(cfg: dict, kin: SO101Kinematics) -> None:
    arm = SO101ServoBus(cfg, kin)
    try:
        arm.connect()
        bounds = arm.read_joint_bounds()
        print("[INIT] 先原地平滑张开夹爪，再平滑回观察位 1 (home_deg) ...")
        res = initialize_observation_start(
            cfg, kin, arm, bounds,
            poll=lambda: (arm.check_servo_health(), False)[1],
            label_prefix="latency_init",
        )
        print(f"[INIT] 完成: home={np.round(res['actual_deg'], 2).tolist()} gripper_tick={res['gripper_tick']}")
    finally:
        if arm.robot is not None:
            arm.disconnect(disable_torque=False)


def main(argv: list[str] | None = None) -> int:
    args = _parse_args(argv)
    cfg = load_config(args.config)
    kin = SO101Kinematics(cfg)
    if args.init_only:
        _run_init_only(cfg, kin)
    elif args.dry_run:
        _run_dry_run(cfg, kin, args)
    elif args.replay is not None:
        _run_replay(cfg, kin, args)
    elif args.check_only:
        _run_check_only(cfg, kin, args)
    else:
        _run_live(cfg, kin, args)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
