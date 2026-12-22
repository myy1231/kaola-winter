"""裸桌采样前的空爪归位。低位先单独抬肩，确认净空后再联动肘腕。"""

from __future__ import annotations

from collections.abc import Callable
from functools import partial
from typing import Any

import numpy as np

from ..core.kinematics import Bounds, SO101Kinematics
from ..core.servo_bus import SO101ServoBus

# 19:32 专项起身的肩轴行程和切入多轴归位的实测包络下限。
LOW_START_MM = 90.
_SHOULDER_LIFT = "Shoulder lift"
_OPEN_GRIPPER_TOL_TICKS = 15


def unrestricted_observation_segments(
    cfg: dict,
    bounds: Bounds,
    current: np.ndarray,
) -> list[tuple[str, np.ndarray]]:
    """生成无桌面/工作区拦截的柔和回观察位 1（home_deg）分段路点。

    底座角差较大且上臂未到位时，先保持当前底座方向将上臂抬回 home 姿态，再转底座回 home。
    """
    home = np.asarray(cfg["home_deg"], dtype=float)
    q = np.asarray(current, dtype=float)[:5]
    tol = float(cfg["motion"]["fine_settle_deg"])
    if float(np.max(abs(q - home))) <= tol:
        return []
    path: list[tuple[str, np.ndarray]] = []
    if abs(q[0] - home[0]) > tol and float(np.max(abs(q[1:] - home[1:]))) > tol:
        via = home.copy()
        via[0] = float(np.clip(q[0], bounds[0][0], bounds[1][0]))
        if float(np.max(abs(via - q))) > tol and abs(via[0] - home[0]) > tol:
            path.append(("Startup lift", via))
    path.append(("Observation 1", home))
    return path


def initialize_observation_start(
    cfg: dict,
    kin: SO101Kinematics,
    arm: SO101ServoBus,
    bounds: Bounds,
    *,
    poll: Callable[[], bool] | None = None,
    motion_log: Callable[[dict], None] | None = None,
    label_prefix: str = "Init",
    on_before_motion: Callable[[], None] | None = None,
) -> dict[str, Any]:
    """无业务前置限制的 Task 2 启动初始化：先原地平滑张开夹爪，再平滑回到观察位 1。

    解除空爪/持物、低位起姿及工作区/桌面净空拦截，仅保留舵机健康、关节限位与慢速平滑防猛甩。
    """
    del kin  # 保留统一签名，初始化阶段不施加笛卡尔工作区/桌高拦截。
    home = np.asarray(cfg["home_deg"], dtype=float)
    tol = float(cfg["motion"]["fine_settle_deg"])
    open_tick = int(cfg["gripper_ticks"]["open_tick"])
    if poll is not None and poll():
        raise RuntimeError("Initialization canceled before servo configuration")
    arm.configure_servo_mode(
        int(cfg["motion"]["acceleration"]),
        preserve_gripper_goal=False,
        check_cartesian_safety=False,
    )
    if on_before_motion is not None:
        on_before_motion()
    grip_info = arm.open_gripper_smoothly(
        bounds,
        check_cancel=poll,
        label=f"{label_prefix} open gripper",
    )
    actual, _ = arm.motor_snapshot()
    segments = unrestricted_observation_segments(cfg, bounds, actual[:5])
    for seg_label, goal in segments:
        arm.move_joints_unrestricted(
            goal,
            bounds,
            check_cancel=poll,
            label=f"{label_prefix} {seg_label}",
        )
    actual, ticks = arm.motor_snapshot()
    arm_err = float(np.max(abs(actual[:5] - home)))
    if not arm_err <= tol:
        raise RuntimeError(f"Observation 1 feedback error {arm_err:.2f} deg")
    grip_tick = int(ticks["gripper"])
    if abs(grip_tick - open_tick) > _OPEN_GRIPPER_TOL_TICKS:
        raise RuntimeError(
            f"Observation 1 gripper did not reach open_tick={open_tick} (actual={grip_tick})"
        )
    result = {
        "actual_deg": actual[:5].tolist(),
        "gripper_tick": grip_tick,
        "moved": bool(segments),
        "gripper_moved": bool(grip_info.get("moved", False)),
        "segments": [label for label, _ in segments],
        "unrestricted_init": True,
    }
    if motion_log is not None:
        motion_log({"event": "observation_1", **result})
    return result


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
