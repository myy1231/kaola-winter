"""裸桌采样前的空爪归位。低位先单独抬肩，确认净空后再联动肘腕。"""

from __future__ import annotations

from collections.abc import Callable
from functools import partial

import numpy as np

from ..core.kinematics import Bounds, SO101Kinematics
from ..core.servo_bus import SO101ServoBus

# 19:32 专项起身的肩轴行程和切入多轴归位的实测包络下限。
LOW_START_MM = 90.
_SHOULDER_LIFT = "Shoulder lift"


def check_observation_clearance(cfg: dict, kin: SO101Kinematics, start: np.ndarray, goal: np.ndarray) -> None:
    """自检前桌高未知。按允许的最大上浮 3 mm 预留余量，且整段高于方块一个桌面净空。"""
    geo = cfg["geometry"]
    floor = geo["table_z_mm"] + 3. + cfg["gemini305"]["cube_edge_mm"] + geo["table_clearance_mm"]
    steps = int(np.ceil(np.max(abs(goal - start)) / .5))
    for q in np.linspace(start, goal, steps + 1):
        if not kin.minimum_envelope_z_mm(q) > floor:
            raise ValueError("Observation 1 path too low for a cube. Start with the empty arm raised.")


def observation_path(cfg: dict, kin: SO101Kinematics, bounds: Bounds, current: np.ndarray,
                     gripper_tick: int, *, prior: np.ndarray | None = None) -> list[tuple[str, np.ndarray]]:
    """第一观察位沿用 Task 1 的 home。低位单肩抬起时只改变原目标的 F2，底座在高位转向。"""
    if gripper_tick <= cfg["gripper_ticks"]["holding_tick_range"][1]:
        raise RuntimeError("Observation 1 requires an empty open gripper. Check for a held cube.")
    home = np.asarray(cfg["home_deg"], dtype=float)
    tolerance = cfg["motion"]["fine_settle_deg"]
    if np.max(abs(current - home)) <= tolerance:
        return []
    path = []
    start = current
    if kin.minimum_envelope_z_mm(current) < LOW_START_MM:
        check_observation_clearance(cfg, kin, current, current)
        if abs(gripper_tick - cfg["gripper_ticks"]["open_tick"]) > 10:
            raise RuntimeError("Low startup requires a fully open gripper")
        if prior is not None:
            kin.check_step_safety(current, prior, bounds=bounds, max_step_deg=cfg["motion"]["fine_step_deg"])
            check_observation_clearance(cfg, kin, current, prior)
            start = prior
        shoulder = start.copy()
        shoulder[1] = current[1] - 15.
        steps = int(np.ceil(abs(start[1] - shoulder[1]) / .5))
        heights = [kin.minimum_envelope_z_mm(q) for q in np.linspace(start, shoulder, steps + 1)]
        if not np.all(np.diff(heights) > 0.) or heights[-1] < LOW_START_MM:
            raise ValueError("Shoulder lift cannot establish rising clearance. Raise the empty arm first.")
        path.append((_SHOULDER_LIFT, shoulder))
    lift = home.copy()
    lift[0] = start[0]
    if np.max(abs(lift - start)) > tolerance and abs(lift[0] - home[0]) > tolerance:
        path.append(("Startup lift", lift))
    path.append(("Observation 1", home))
    for _, goal in path:
        span = float(np.max(abs(goal - start)))
        # 单肩起身存在水平弧线，需沿弧线核对开/闭爪 TCP 工作区和实际包络。
        kin.check_step_safety(start, goal, bounds=bounds, max_step_deg=max(1., span))
        check_observation_clearance(cfg, kin, start, goal)
        start = goal
    return path


def execute_observation_path(cfg: dict, kin: SO101Kinematics, arm: SO101ServoBus, bounds: Bounds,
                             path: list[tuple[str, np.ndarray]], poll: Callable[[], bool],
                             before_write: Callable[[], None] | None) -> None:
    guard = partial(check_observation_clearance, cfg, kin)
    for label, goal in path:
        if label == _SHOULDER_LIFT:
            if before_write is None:
                raise RuntimeError("Low startup requires verified active servo goals")
            arm.move_smooth_to(goal, None, bounds, fine=True, z_dir=None, check_cancel=poll, step_guard=guard,
                               shoulder_lift_start=before_write, max_step_deg=.35, label=f"M2.1 {label}")
            actual, ticks = arm.motor_snapshot()
            kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)
            if (kin.minimum_envelope_z_mm(actual[:5]) < LOW_START_MM
                    or np.max(abs(actual[:5] - goal)) > cfg["motion"]["fine_settle_deg"]
                    or abs(ticks["gripper"] - cfg["gripper_ticks"]["open_tick"]) > 10):
                raise RuntimeError("Shoulder lift feedback insufficient for multi-axis return")
        else:
            arm.move_smooth_to(goal, None, bounds, fine=True, z_dir="auto", check_cancel=poll,
                               step_guard=guard, label=f"M2.1 {label}")
