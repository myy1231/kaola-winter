"""P1-2 闭爪 TCP（roll-sweep）与张爪入爪偏置（open-gap）多姿态标定采集脚本。

默认先执行 --dry-run 检查 8 姿态净空、工作区、Gemini 305 1280x800 ROI 与轨迹安全，
再由操作员监督运行实机采集。本脚本不修改任何生产配置文件。
"""

from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import signal
import sys
from threading import Event, Thread
import time

import cv2
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import JOINTS, MOTORS, SO101Kinematics
from task2_visual_servoing.core.servo_bus import (
    MotionCanceled,
    SO101ServoBus,
    load_magnitude,
    minimum_jerk_samples,
)
from task2_visual_servoing.perception.cube_model_rgbd import (
    CubePoseEstimate,
    _CORNERS,
    detect_held_blue_cube_rgbd,
    draw_cube_wireframe,
    fit_cube_pose_rgbd,
    fuse_static_cube_poses,
    project_fk_exclusion_mask,
)
from task2_visual_servoing.perception.gemini305_rgbd import (
    Gemini305Stream,
    build_workspace_roi_mask,
)

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "task2_visual_servoing/config/task2.json"
ROI_TOP_MM = 290.0
MIN_CLEARANCE_MM = 45.0
MAX_CAPTURE_SPEED_RAD_S = 0.40
HEALTH_INTERVAL_S = 0.4
ROLL_SWEEP_SPECS = (
    # 6 个中央高位 F5 旋转姿（跨度 100°）：在 Gemini 1280x800 视野内干净分离工具 X/Y 偏置。
    ("roll_m145", (265.0, -10.0, 138.0), 25.0, -145.0),
    ("roll_m125", (265.0, -10.0, 138.0), 25.0, -125.0),
    ("roll_m105", (265.0, -10.0, 138.0), 25.0, -105.0),
    ("roll_m85", (265.0, -10.0, 138.0), 25.0, -85.0),
    ("roll_m65", (265.0, -10.0, 138.0), 25.0, -65.0),
    ("roll_m45", (265.0, -10.0, 138.0), 25.0, -45.0),
    # 2 个不同伸展半径与俯角姿（10° vs 35°）：解耦工具 Z 偏置并复核跨伸展一致性。
    ("near_low_tilt", (225.0, -45.0, 88.0), 10.0, -105.0),
    ("far_high_tilt", (305.0, 35.0, 155.0), 35.0, -75.0),
)


class OperatorCancel(RuntimeError):
    """操作员显式请求中止采集并执行安全收尾。"""


class GeminiFrameError(RuntimeError):
    """标记 Gemini 305 取流异常，用于与舵机/安全故障区分。"""


class GeminiFrameTimeout(TimeoutError):
    """等待新的同步 RGB-D 帧超时。"""


def save_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(
        json.dumps(data, default=lambda v: v.tolist(), allow_nan=False, indent=2) + "\n",
        encoding="utf-8",
    )
    tmp.replace(path)


def limit_capture_speed(cfg: dict) -> None:
    """将轨迹速度限制在 <= 0.38 rad/s（量化后仍 <= 0.45 rad/s），保证持物运动平稳。"""
    motion = cfg["motion"]
    control_hz = min(float(motion["control_hz"]), 25.0)
    motion["control_hz"] = control_hz
    safe_step = min(0.55, 0.36 * (180.0 / np.pi) / control_hz)
    motion["fast_step_deg"] = min(float(motion["fast_step_deg"]), safe_step)
    motion["fine_step_deg"] = min(float(motion["fine_step_deg"]), safe_step)
    motion["gripper_step"] = min(float(motion.get("gripper_step", 1.0)), 1.0)


def calibration_kinematics(cfg: dict, clearance_mm: float = MIN_CLEARANCE_MM) -> SO101Kinematics:
    """构造用于规划或实机护栏的 Option A 运动学实例。"""
    kin = SO101Kinematics(cfg)
    kin.clearance_z_mm = max(kin.clearance_z_mm, float(cfg["geometry"]["table_z_mm"]) + float(clearance_mm))
    return kin


def _camera_model_1280(cfg: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    gem = cfg["gemini305"]
    cal = gem["calibration"]
    rgb = gem["offline_camera_models"]["1280x800"]
    return (
        np.asarray(cal["T_base_ext"], dtype=float),
        np.asarray(rgb["K"], dtype=float),
        np.asarray(rgb["dist"], dtype=float),
    )


def _carried_bottom_offset_mm(cfg: dict) -> np.ndarray:
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])
    return np.array([0.0, 0.0, edge - grasp_depth], dtype=float)


def check_segment(
    kin: SO101Kinematics,
    start: np.ndarray,
    end: np.ndarray,
    bounds: tuple[np.ndarray, np.ndarray],
    *,
    carried_bottom_offset_mm: np.ndarray | None = None,
    min_bottom_z_mm: float | None = None,
) -> None:
    """按 0.5° 采样检查机械臂限位、包络净空、工作区及可选持物方块底角净空。"""
    span = max(1.0, float(np.max(np.abs(np.asarray(end, dtype=float) - np.asarray(start, dtype=float)))))
    if carried_bottom_offset_mm is not None and min_bottom_z_mm is not None:
        kin.check_carried_cube_clearance(
            np.asarray(start, dtype=float),
            np.asarray(end, dtype=float),
            carried_bottom_offset_mm,
            float(min_bottom_z_mm),
            bounds=bounds,
            max_step_deg=span,
        )
    else:
        kin.check_step_safety(
            np.asarray(start, dtype=float),
            np.asarray(end, dtype=float),
            bounds=bounds,
            max_step_deg=span,
        )


def safe_via(
    kin: SO101Kinematics,
    start: np.ndarray,
    end: np.ndarray,
    bounds: tuple[np.ndarray, np.ndarray],
    *,
    carried_bottom_offset_mm: np.ndarray | None = None,
    min_bottom_z_mm: float | None = None,
) -> tuple[np.ndarray, ...]:
    """直连不安全时经中央高位安全点中转。"""
    start_arr = np.asarray(start, dtype=float)
    end_arr = np.asarray(end, dtype=float)
    try:
        check_segment(
            kin,
            start_arr,
            end_arr,
            bounds,
            carried_bottom_offset_mm=carried_bottom_offset_mm,
            min_bottom_z_mm=min_bottom_z_mm,
        )
        return ()
    except ValueError:
        high = np.array([-6.0, -43.0, 23.0, 68.0, 0.5 * (start_arr[4] + end_arr[4])], dtype=float)
        check_segment(
            kin,
            start_arr,
            high,
            bounds,
            carried_bottom_offset_mm=carried_bottom_offset_mm,
            min_bottom_z_mm=min_bottom_z_mm,
        )
        check_segment(
            kin,
            high,
            end_arr,
            bounds,
            carried_bottom_offset_mm=carried_bottom_offset_mm,
            min_bottom_z_mm=min_bottom_z_mm,
        )
        return (high,)


def _cube_projection_metrics(
    q_deg: np.ndarray,
    kin: SO101Kinematics,
    cfg: dict,
    T_base_ext: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    roi: np.ndarray,
) -> dict:
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])
    table_z = float(cfg["geometry"]["table_z_mm"])
    tcp = kin.forward_tcp(q_deg, kin.tcp_offset_mm)
    R_cube = tcp[:3, :3] @ np.diag([1.0, -1.0, -1.0])
    top_base = tcp[:3, 3] + tcp[:3, :3] @ np.array([0.0, 0.0, -grasp_depth], dtype=float)
    corners_base = top_base + edge * (_CORNERS @ R_cube.T)
    corners_cam = (corners_base - T_base_ext[:3, 3]) @ T_base_ext[:3, :3]
    if np.any(corners_cam[:, 2] <= 50.0):
        raise ValueError("Planned held cube extends too close to or behind Gemini camera")
    uv = cv2.projectPoints(corners_cam, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
    h, w = roi.shape
    margin_px = float(np.minimum(uv, np.array([w, h], dtype=float) - uv).min())
    u, v = np.rint(uv).astype(int).T
    in_image = bool(((u >= 0) & (u < w) & (v >= 0) & (v < h)).all())
    in_roi = bool(in_image and (roi[v, u] > 0).all())
    tilt_deg = float(np.rad2deg(kin.tilt_and_jacobian(q_deg)[0]))
    return {
        "tcp_xyz_mm": tcp[:3, 3],
        "cube_top_xyz_mm": top_base,
        "cube_center_xyz_mm": top_base - 0.5 * edge * R_cube[:, 2],
        "tilt_deg": tilt_deg,
        "envelope_clearance_mm": float(kin.minimum_envelope_z_mm(q_deg) - table_z),
        "cube_bottom_clearance_mm": float(corners_base[:, 2].min() - table_z),
        "uv_center_px": uv.mean(axis=0),
        "margin_px": margin_px,
        "in_roi": in_roi,
        "z_cam_min_mm": float(corners_cam[:, 2].min()),
        "z_cam_max_mm": float(corners_cam[:, 2].max()),
    }


def plan_roll_sweep_poses(
    cfg: dict,
    kin: SO101Kinematics,
    *,
    bounds: tuple[np.ndarray, np.ndarray] | None = None,
    min_clearance_mm: float = MIN_CLEARANCE_MM,
) -> dict:
    """规划 8 个安全空中持物标定姿态，逐段校验净空、工作区与 Gemini 1280x800 ROI。"""
    eff_bounds = kin.bounds if bounds is None else bounds
    guard = calibration_kinematics(cfg, clearance_mm=min_clearance_mm)
    table_z = float(cfg["geometry"]["table_z_mm"])
    bottom_offset = _carried_bottom_offset_mm(cfg)
    min_bottom_z = table_z + float(min_clearance_mm)
    T_base_ext, K, dist = _camera_model_1280(cfg)
    cal = cfg["gemini305"]["calibration"]
    roi = build_workspace_roi_mask(
        (800, 1280),
        K,
        dist,
        T_base_ext,
        cal["workspace_xy_mm"],
        z_levels_mm=(table_z, ROI_TOP_MM),
    )

    home = np.asarray(cfg["home_deg"], dtype=float)
    previous = home.copy()
    records = []
    rotations = []

    for idx, (name, xyz, tilt_deg, f5_deg) in enumerate(ROLL_SWEEP_SPECS, 1):
        seed = previous.copy()
        seed[4] = float(f5_deg)
        q = guard.topdown_ik(
            np.asarray(xyz, dtype=float),
            float(tilt_deg),
            None,
            tcp_mm=guard.tcp_offset_mm,
            bounds=eff_bounds,
            seed=seed,
        )
        metrics = _cube_projection_metrics(q, guard, cfg, T_base_ext, K, dist, roi)
        if metrics["envelope_clearance_mm"] < min_clearance_mm:
            raise ValueError(f"Pose {name} envelope clearance {metrics['envelope_clearance_mm']:.1f} mm < {min_clearance_mm}")
        if metrics["cube_bottom_clearance_mm"] < min_clearance_mm:
            raise ValueError(f"Pose {name} cube clearance {metrics['cube_bottom_clearance_mm']:.1f} mm < {min_clearance_mm}")
        if not metrics["in_roi"] or metrics["margin_px"] < 40.0:
            raise ValueError(f"Pose {name} outside Gemini 1280x800 ROI (margin={metrics['margin_px']:.1f} px)")

        via = safe_via(
            guard,
            previous,
            q,
            eff_bounds,
            carried_bottom_offset_mm=bottom_offset,
            min_bottom_z_mm=min_bottom_z,
        )
        # 确保每个姿态均可安全直接或经高位返回 home。
        safe_via(
            guard,
            q,
            home,
            eff_bounds,
            carried_bottom_offset_mm=bottom_offset,
            min_bottom_z_mm=min_bottom_z,
        )
        rotations.append(guard.forward_tool(q)[:3, :3])
        records.append({
            "idx": idx,
            "name": name,
            "q_deg": q,
            "via_deg": [v.copy() for v in via],
            "target_tcp_xyz_mm": np.asarray(xyz, dtype=float),
            "target_tilt_deg": float(tilt_deg),
            "wrist_roll_deg": float(q[4]),
            **metrics,
        })
        previous = q

    home_via = safe_via(
        guard,
        previous,
        home,
        eff_bounds,
        carried_bottom_offset_mm=bottom_offset,
        min_bottom_z_mm=min_bottom_z,
    )
    # 计算 [p_tool, b_world] 6 自由度可观性，验证 roll + pitch 组合能分离世界常值偏置。
    A = np.vstack([np.hstack([R, np.eye(3)]) for R in rotations])
    sv = np.linalg.svd(A, compute_uv=False)
    observability = {
        "roll_span_deg": float(np.ptp([r["wrist_roll_deg"] for r in records])),
        "tilt_span_deg": float(np.ptp([r["tilt_deg"] for r in records])),
        "joint_tcp_world_bias_singular_values": sv.tolist(),
        "joint_tcp_world_bias_condition_number": float(sv[0] / sv[-1]) if sv[-1] > 1e-12 else None,
    }
    return {
        "mode": "roll-sweep",
        "min_clearance_mm": float(min_clearance_mm),
        "roi_top_mm": float(ROI_TOP_MM),
        "poses": records,
        "home_via_deg": [v.copy() for v in home_via],
        "observability": observability,
    }


def plan_grasp_sequence(
    cfg: dict,
    kin: SO101Kinematics,
    cube_top_xyz_mm: np.ndarray,
    cube_yaw_deg: float,
    *,
    bounds: tuple[np.ndarray, np.ndarray] | None = None,
    tilt_candidates_deg: tuple[float, ...] = (25.0, 20.0, 15.0, 10.0, 0.0),
    lift_z_mm: float | None = None,
    seed: np.ndarray | None = None,
) -> dict:
    """为桌面静止蓝块规划 hover → pregrasp → open_tcp grasp → lift 安全关节序列。"""
    eff_bounds = kin.bounds if bounds is None else bounds
    sm = cfg["state_machine"]
    grasp_depth = float(sm["grasp_depth_mm"])
    hover_z = float(cube_top_xyz_mm[2]) + float(sm["hover_offset_mm"])
    pregrasp_z = float(cube_top_xyz_mm[2]) + float(sm["pregrasp_clearance_mm"])
    grasp_z = float(cube_top_xyz_mm[2]) - grasp_depth
    target_lift_z = hover_z if lift_z_mm is None else max(hover_z, float(lift_z_mm))
    xy = np.asarray(cube_top_xyz_mm[:2], dtype=float)
    q_seed = np.asarray(cfg["home_deg"] if seed is None else seed, dtype=float)

    last_err: Exception | None = None
    for tilt in tilt_candidates_deg:
        try:
            q_hover = kin.topdown_ik(
                np.r_[xy, hover_z], float(tilt), float(cube_yaw_deg),
                tcp_mm=kin.open_tcp_mm, bounds=eff_bounds, seed=q_seed,
            )
            q_pregrasp = kin.topdown_ik(
                np.r_[xy, pregrasp_z], float(tilt), float(cube_yaw_deg),
                tcp_mm=kin.open_tcp_mm, bounds=eff_bounds, seed=q_hover, exact_yaw=True,
            )
            q_grasp = kin.topdown_ik(
                np.r_[xy, grasp_z], float(tilt), float(cube_yaw_deg),
                tcp_mm=kin.open_tcp_mm, bounds=eff_bounds, seed=q_pregrasp, exact_yaw=True,
            )
            q_lift = kin.topdown_ik(
                np.r_[xy, target_lift_z], float(tilt), float(cube_yaw_deg),
                tcp_mm=kin.tcp_offset_mm, bounds=eff_bounds, seed=q_grasp, exact_yaw=True,
            )
            check_segment(kin, q_hover, q_pregrasp, eff_bounds)
            check_segment(kin, q_pregrasp, q_grasp, eff_bounds)
            check_segment(kin, q_grasp, q_lift, eff_bounds)
            return {
                "tilt_deg": float(tilt),
                "cube_top_xyz_mm": np.asarray(cube_top_xyz_mm, dtype=float),
                "cube_yaw_deg": float(cube_yaw_deg),
                "hover_z_mm": hover_z,
                "pregrasp_z_mm": pregrasp_z,
                "grasp_z_mm": grasp_z,
                "lift_z_mm": target_lift_z,
                "q_hover_deg": q_hover,
                "q_pregrasp_deg": q_pregrasp,
                "q_grasp_deg": q_grasp,
                "q_lift_deg": q_lift,
            }
        except ValueError as err:
            last_err = err
            continue
    raise ValueError(f"No safe grasp sequence for cube at {cube_top_xyz_mm}: {last_err}")


def plan_open_gap_preview(
    cfg: dict,
    kin: SO101Kinematics,
    *,
    repeats: int = 3,
    demo_cube_xyz_mm: tuple[float, float, float] | None = None,
    demo_cube_yaw_deg: float = 0.0,
    bounds: tuple[np.ndarray, np.ndarray] | None = None,
) -> dict:
    """为 --mode open-gap --dry-run 生成参考抓取轨迹与安全核验预览。"""
    table_z = float(cfg["geometry"]["table_z_mm"])
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    cube_top = np.asarray(
        (260.0, 0.0, table_z + edge) if demo_cube_xyz_mm is None else demo_cube_xyz_mm,
        dtype=float,
    )
    seq = plan_grasp_sequence(
        cfg,
        kin,
        cube_top,
        float(demo_cube_yaw_deg),
        bounds=bounds,
        tilt_candidates_deg=(25.0, 20.0, 15.0),
    )
    home = np.asarray(cfg["home_deg"], dtype=float)
    eff_bounds = kin.bounds if bounds is None else bounds
    to_hover_via = safe_via(kin, home, seq["q_hover_deg"], eff_bounds)
    to_home_via = safe_via(kin, seq["q_hover_deg"], home, eff_bounds)
    return {
        "mode": "open-gap",
        "repeats": int(repeats),
        "demo_sequence": {
            **seq,
            "to_hover_via_deg": [v.copy() for v in to_hover_via],
            "to_home_via_deg": [v.copy() for v in to_home_via],
            "open_tcp_mm": kin.open_tcp_mm,
            "closed_tcp_mm": kin.tcp_offset_mm,
            "open_tcp_offset_delta_mm": np.asarray(cfg["gripper_ticks"]["open_tcp_offset_delta_mm"], dtype=float),
        },
    }


def check_stop(stop: Event | None) -> None:
    if stop is not None and stop.is_set():
        raise OperatorCancel("Operator requested safe stop and return")


def check_health(bus: SO101ServoBus) -> None:
    """舵机健康检查，对偶发单字节温度毛刺做 30 ms 二次复读防抖。"""
    try:
        bus.check_servo_health()
    except Exception as error:
        if "status 0, temperature" in str(error):
            time.sleep(0.03)
            try:
                bus.check_servo_health()
                return
            except Exception as retry_error:
                error = retry_error
        raise RuntimeError(f"Servo health check failed: {error}") from error


def _read_telemetry_and_guard(bus: SO101ServoBus) -> tuple[np.ndarray, dict[str, dict[str, int]]]:
    pose, ticks = bus.motor_snapshot()
    values: dict[str, dict[str, int]] = {"Present_Position": ticks}
    for name in ("Present_Load", "Present_Voltage", "Present_Temperature"):
        values[name] = bus.bus.sync_read(name, normalize=False)
    for motor in JOINTS:
        if load_magnitude(int(values["Present_Load"][motor])) > 550:
            raise RuntimeError(f"Servo overload on {motor}: load={values['Present_Load'][motor]}")
    for motor in MOTORS:
        if float(values["Present_Temperature"][motor]) >= 65.0:
            time.sleep(0.03)
            retry_temps = bus.bus.sync_read("Present_Temperature", normalize=False)
            values["Present_Temperature"] = retry_temps
            if float(retry_temps[motor]) >= 65.0:
                raise RuntimeError(f"Servo over-temperature on {motor}: temp={retry_temps[motor]}")
    return pose, values


def move_joints(
    bus: SO101ServoBus,
    kin: SO101Kinematics,
    bounds: tuple[np.ndarray, np.ndarray],
    goal_q: np.ndarray,
    gripper_opening: float | None,
    stop: Event | None = None,
    *,
    via_deg: tuple[np.ndarray, ...] = (),
    carried_bottom_offset_mm: np.ndarray | None = None,
    min_bottom_z_mm: float | None = None,
) -> None:
    """受保护的 Minimum-Jerk 关节运动。gripper_opening=None 时保持夹爪原预载不覆写。"""
    current_full, _ = bus.motor_snapshot()
    current = current_full[:5]
    goal = np.asarray(goal_q, dtype=float)
    waypoints = tuple(np.asarray(v, dtype=float) for v in via_deg)
    if not waypoints:
        waypoints = safe_via(
            kin,
            current,
            goal,
            bounds,
            carried_bottom_offset_mm=carried_bottom_offset_mm,
            min_bottom_z_mm=min_bottom_z_mm,
        )

    hz = float(bus.cfg["motion"]["control_hz"])
    dt = 1.0 / hz
    step_deg = float(bus.cfg["motion"]["fast_step_deg"])
    grip_step = float(bus.cfg["motion"].get("gripper_step", 1.0))
    limits = np.array([step_deg] * 5 + [grip_step], dtype=float)
    cycles = 0
    next_health = 0.0

    for waypoint in (*waypoints, goal):
        start_full, _ = bus.motor_snapshot()
        target_grip = float(start_full[5]) if gripper_opening is None else float(gripper_opening)
        target_full = np.r_[waypoint, target_grip]
        prev_cmd = start_full[:5].copy()
        for ref in minimum_jerk_samples(start_full, target_full, limits):
            t0 = time.monotonic()
            check_stop(stop)
            actual_full, _ = bus.motor_snapshot()
            if np.max(np.abs(actual_full[:5] - ref[:5])) > 9.0:
                raise RuntimeError("Calibration move diverged from feedback by more than 9.0°")
            check_segment(
                kin,
                prev_cmd,
                ref[:5],
                bounds,
                carried_bottom_offset_mm=carried_bottom_offset_mm,
                min_bottom_z_mm=min_bottom_z_mm,
            )
            if cycles >= 10 or t0 >= next_health:
                check_health(bus)
                next_health = t0 + HEALTH_INTERVAL_S
                cycles = 0
            cycles += 1
            check_stop(stop)
            cmd = {m: float(ref[i]) for i, m in enumerate(JOINTS)}
            if gripper_opening is not None:
                cmd["gripper"] = float(ref[5])
            bus.bus.sync_write("Goal_Position", cmd, normalize=True)
            prev_cmd = ref[:5].copy()
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        # P0 双向编码器软积分微补：在终点用小步长消除重力静差，确保入爪精度 <= 0.5 mm。
        trim = np.zeros(5, dtype=float)
        trim_limit = min(2.0, float(bus.cfg["motion"].get("gravity_feedforward_limit_deg", 2.0)))
        for _ in range(6):
            t0 = time.monotonic()
            check_stop(stop)
            actual_full, _ = bus.motor_snapshot()
            err = waypoint - actual_full[:5]
            if float(np.max(np.abs(err))) <= 0.35:
                break
            trim = np.clip(trim + np.clip(0.55 * err, -0.45, 0.45), -trim_limit, trim_limit)
            cmd_q = np.clip(waypoint + trim, bounds[0], bounds[1])
            check_segment(
                kin,
                prev_cmd,
                cmd_q,
                bounds,
                carried_bottom_offset_mm=carried_bottom_offset_mm,
                min_bottom_z_mm=min_bottom_z_mm,
            )
            cmd = {m: float(cmd_q[i]) for i, m in enumerate(JOINTS)}
            if gripper_opening is not None:
                cmd["gripper"] = float(target_grip)
            bus.bus.sync_write("Goal_Position", cmd, normalize=True)
            prev_cmd = cmd_q.copy()
            time.sleep(max(0.0, 0.04 - (time.monotonic() - t0)))
        time.sleep(0.12)


def open_gripper_ticks(bus: SO101ServoBus, stop: Event | None = None) -> int:
    """沿原始 tick 平滑张爪至标定 open_tick，不扰动前五轴目标。"""
    goal_tick = int(bus.cfg["gripper_ticks"]["open_tick"])
    bus._check_ticks({"gripper": goal_tick})
    _, ticks = bus.motor_snapshot()
    command = int(ticks["gripper"])
    calibration = bus.bus.calibration["gripper"]
    step = int((calibration.range_max - calibration.range_min) * bus.cfg["motion"]["gripper_step"] / 100.0)
    step = min(18, max(1, step))
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        t0 = time.monotonic()
        check_stop(stop)
        if command != goal_tick:
            command += int(np.clip(goal_tick - command, -step, step))
            bus.bus.sync_write("Goal_Position", {"gripper": command}, normalize=False)
        present = int(bus.bus.read("Present_Position", "gripper", normalize=False))
        if command == goal_tick and abs(present - goal_tick) <= 15:
            return present
        time.sleep(max(0.0, 0.025 - (time.monotonic() - t0)))
    return int(bus.bus.read("Present_Position", "gripper", normalize=False))


def close_gripper_ticks(
    bus: SO101ServoBus,
    bounds: tuple[np.ndarray, np.ndarray],
    stop: Event | None = None,
) -> tuple[bool, int, int]:
    """保持当前实测臂姿，按标定 close_goal_tick 与限力逐步闭爪并核验持物。"""
    actual_q = bus.motor_snapshot()[0][:5]
    return bus.close_gripper_and_verify(
        actual_q,
        bounds,
        check_cancel=(lambda: bool(stop is not None and stop.is_set())),
    )


def _wait_fresh_frame(
    stream: Gemini305Stream,
    last_stamp: float,
    bus: SO101ServoBus | None,
    stop: Event | None,
    next_health: float,
) -> tuple[np.ndarray, np.ndarray, float, float]:
    deadline = time.monotonic() + 3.5
    while True:
        check_stop(stop)
        now = time.monotonic()
        if bus is not None and now >= next_health:
            check_health(bus)
            next_health = now + HEALTH_INTERVAL_S
        try:
            frame = stream.get_latest_frame(max_age_s=0.35)
        except TimeoutError as error:
            raise GeminiFrameTimeout(str(error)) from error
        except RuntimeError as error:
            raise GeminiFrameError(str(error)) from error
        if frame is not None and frame[2] > last_stamp:
            rgb, depth, stamp = frame
            if rgb.shape != (800, 1280, 3) or depth.shape != (800, 1280):
                raise GeminiFrameError(f"Unexpected RGB-D resolution: {rgb.shape} / {depth.shape}")
            return rgb, depth, stamp, next_health
        if now > deadline:
            raise GeminiFrameTimeout("No fresh synchronized 1280x800 Gemini frame")
        if stop is not None:
            stop.wait(0.01)
        else:
            time.sleep(0.01)


def _settle_wait(wait_s: float, bus: SO101ServoBus | None, stop: Event | None) -> None:
    remaining = float(wait_s)
    while remaining > HEALTH_INTERVAL_S:
        if stop is not None:
            stop.wait(HEALTH_INTERVAL_S)
        else:
            time.sleep(HEALTH_INTERVAL_S)
        check_stop(stop)
        if bus is not None:
            check_health(bus)
        remaining -= HEALTH_INTERVAL_S
    if remaining > 0:
        if stop is not None:
            stop.wait(remaining)
        else:
            time.sleep(remaining)
    check_stop(stop)
    if bus is not None:
        check_health(bus)


def _cube_estimate_to_dict(est: CubePoseEstimate | None) -> dict | None:
    if est is None:
        return None
    return {
        "center_xyz_base_mm": est.center_xyz_base_mm.tolist(),
        "top_z_mm": float(est.top_z_mm),
        "yaw_deg": float(est.yaw_deg),
        "iou": float(est.iou),
        "edge_rmse_px": float(est.edge_rmse_px),
        "confidence": float(est.confidence),
        "visible_edge_fraction": float(est.visible_edge_fraction),
        "measured_top_z_mm": None if est.measured_top_z_mm is None else float(est.measured_top_z_mm),
        "surface_residual_median_mm": (
            None if est.surface_residual_median_mm is None else float(est.surface_residual_median_mm)
        ),
        "tilt_measured": bool(est.tilt_measured),
        "rotation_base_cube": None if est.rotation_base_cube is None else est.rotation_base_cube.tolist(),
        "timestamp_s": est.timestamp_s,
    }


def detect_table_blue_cube(
    stream: Gemini305Stream,
    cfg: dict,
    *,
    n_frames: int = 5,
    bus: SO101ServoBus | None = None,
    stop: Event | None = None,
    ignore_mask_fn=None,
) -> tuple[CubePoseEstimate, list[tuple[np.ndarray, np.ndarray, float]], list[CubePoseEstimate | None]]:
    """采集多帧 1280x800 RGB-D，使用 fit_cube_pose_rgbd 求取桌面静止蓝块中值位姿。"""
    gem = cfg["gemini305"]
    geom = cfg["geometry"]
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    min_z = float(geom["table_z_mm"]) + 8.0
    last = time.monotonic()
    next_health = last + HEALTH_INTERVAL_S
    frames: list[tuple[np.ndarray, np.ndarray, float]] = []
    estimates: list[CubePoseEstimate | None] = []
    valid: list[CubePoseEstimate] = []
    for _ in range(int(n_frames)):
        rgb, depth, last, next_health = _wait_fresh_frame(stream, last, bus, stop, next_health)
        frames.append((rgb, depth, last))
        ignore_mask = None if ignore_mask_fn is None else ignore_mask_fn(rgb.shape)
        est = fit_cube_pose_rgbd(
            rgb,
            depth,
            stream.K,
            stream.dist,
            stream.T_base_ext,
            stream.roi,
            gem["blue_hsv"],
            workspace_xy_mm=geom["workspace_xy_mm"],
            min_z_mm=min_z,
            erode_px=int(gem["erode_px"]),
            min_saturation=165,
            cube_edge_mm=edge,
            ignore_mask=ignore_mask,
            timestamp_s=last,
        )
        estimates.append(est)
        if est is not None and est.confidence >= 0.35:
            valid.append(est)
    fused = fuse_static_cube_poses(valid)
    if fused is None:
        raise RuntimeError(f"Failed to detect stationary blue cube on table ({len(valid)}/{n_frames} valid frames)")
    return fused, frames, estimates


def _save_stage_bundle(
    out: Path,
    stem: str,
    frames: list[tuple[np.ndarray, np.ndarray, float]],
    rep_index: int = 0,
    overlay: np.ndarray | None = None,
) -> dict:
    frames_dir = out / f"{stem}_frames"
    frames_dir.mkdir(parents=True, exist_ok=True)
    frame_rgb_files = []
    depth_stack = []
    for i, (rgb, depth, _) in enumerate(frames):
        rel = f"{stem}_frames/frame_{i:02d}_rgb.png"
        if not cv2.imwrite(str(out / rel), rgb):
            raise OSError(f"Cannot write {rel}")
        frame_rgb_files.append(rel)
        depth_stack.append(depth.astype(np.float32))
    rep_rgb, rep_depth, rep_stamp = frames[rep_index]
    rgb_file = f"{stem}_rgb.png"
    depth_file = f"{stem}_depth.npz"
    if not cv2.imwrite(str(out / rgb_file), rep_rgb):
        raise OSError(f"Cannot write {rgb_file}")
    if overlay is not None:
        if not cv2.imwrite(str(out / f"{stem}_overlay.png"), overlay):
            raise OSError(f"Cannot write {stem}_overlay.png")
    np.savez_compressed(
        out / depth_file,
        depth_mm=rep_depth.astype(np.float32),
        depth_frames_mm=np.stack(depth_stack, axis=0),
    )
    return {
        "rgb_file": rgb_file,
        "depth_file": depth_file,
        "frame_rgb_files": frame_rgb_files,
        "saved_frame_s": float(rep_stamp),
    }


def capture_roll_sweep_pose(
    out: Path,
    args: argparse.Namespace,
    cfg: dict,
    kin: SO101Kinematics,
    record: dict,
    bus: SO101ServoBus,
    stream: Gemini305Stream,
    stop: Event,
) -> dict:
    """稳定等待后采集单姿态的同步 1280x800 RGB-D 序列、电机反馈和持物方块实时诊断。"""
    _settle_wait(args.settle_wait_s, bus, stop)
    last = time.monotonic()
    next_health = last + HEALTH_INTERVAL_S
    frames: list[tuple[np.ndarray, np.ndarray, float]] = []
    q_frames: list[np.ndarray] = []
    grip_ticks: list[int] = []
    grip_loads: list[int] = []
    telemetry_samples: list[dict[str, dict[str, int]]] = []
    live_estimates: list[CubePoseEstimate | None] = []

    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])
    blue_hsv = cfg["gemini305"]["blue_hsv"]
    hold_lo, hold_hi = cfg["gripper_ticks"]["holding_tick_range"]
    min_load = int(cfg["gripper_ticks"]["min_holding_load"])

    for _ in range(int(args.frames_per_pose)):
        rgb, depth, last, next_health = _wait_fresh_frame(stream, last, bus, stop, next_health)
        pose, values = _read_telemetry_and_guard(bus)
        g_tick = int(values["Present_Position"]["gripper"])
        g_load = int(load_magnitude(int(values["Present_Load"]["gripper"])))
        if not (hold_lo <= g_tick <= hold_hi and g_load >= min_load):
            raise RuntimeError(
                f"Gripper lost cube during pose {record['idx']:02d} ({record['name']}): "
                f"tick={g_tick} not in [{hold_lo}, {hold_hi}] or load={g_load} < {min_load}"
            )
        est = detect_held_blue_cube_rgbd(
            rgb,
            depth,
            stream.K,
            stream.dist,
            stream.T_base_ext,
            stream.roi,
            kin,
            pose[:5],
            blue_hsv,
            cube_edge_mm=edge,
            grasp_depth_mm=grasp_depth,
            max_visual_offset_mm=25.0,
            estimate_tilt=True,
            timestamp_s=last,
            workspace_xy_mm=cfg["geometry"]["workspace_xy_mm"],
            erode_px=int(cfg["gemini305"]["erode_px"]),
        )
        frames.append((rgb, depth, last))
        q_frames.append(pose[:5].copy())
        grip_ticks.append(g_tick)
        grip_loads.append(g_load)
        telemetry_samples.append(values)
        live_estimates.append(est)

    valid_idx = [i for i, e in enumerate(live_estimates) if e is not None and e.confidence >= 0.35]
    rep_index = valid_idx[len(valid_idx) // 2] if valid_idx else 0
    overlay = frames[rep_index][0].copy()
    rep_est = live_estimates[rep_index]
    if rep_est is not None:
        draw_cube_wireframe(overlay, rep_est, stream.K, stream.dist, stream.T_base_ext, (0, 255, 0), edge_mm=edge)
    stem = f"pose_{record['idx']:02d}"
    cv2.putText(
        overlay,
        f"{stem} {record['name']}  valid={len(valid_idx)}/{len(frames)}  tick={int(np.median(grip_ticks))}",
        (16, 36),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 220, 255),
        2,
    )
    saved = _save_stage_bundle(out, stem, frames, rep_index=rep_index, overlay=overlay)

    q_actual = np.mean(q_frames, axis=0)
    telemetry_mean = {
        reg: {m: float(np.mean([s[reg][m] for s in telemetry_samples])) for m in MOTORS}
        for reg in telemetry_samples[0]
    }
    valid_ests = [live_estimates[i] for i in valid_idx]
    fused_live = fuse_static_cube_poses(valid_ests)
    pose_doc = {
        "pose_idx": int(record["idx"]),
        "pose_name": record["name"],
        "file": f"{stem}.json",
        "q_target_deg": record["q_deg"],
        "q_actual_deg": q_actual,
        "q_frames_deg": [q.tolist() for q in q_frames],
        "gripper_tick_mean": float(np.mean(grip_ticks)),
        "gripper_load_mean": float(np.mean(grip_loads)),
        "gripper_ticks_frames": grip_ticks,
        "gripper_loads_frames": grip_loads,
        "holding_valid": True,
        "telemetry_raw_mean": telemetry_mean,
        "timestamps_s": [float(f[2]) for f in frames],
        "detected_frames": len(valid_ests),
        "total_frames": len(frames),
        "live_cube_median": _cube_estimate_to_dict(fused_live),
        "live_cube_estimates": [_cube_estimate_to_dict(e) for e in live_estimates],
        **saved,
    }
    save_json(out / f"{stem}.json", pose_doc)
    return {
        "pose_idx": int(record["idx"]),
        "pose_name": record["name"],
        "file": f"{stem}.json",
        "detected_frames": len(valid_ests),
        "total_frames": len(frames),
        "gripper_tick_mean": float(np.mean(grip_ticks)),
        "gripper_load_mean": float(np.mean(grip_loads)),
        "live_confidence_median": None if fused_live is None else float(fused_live.confidence),
    }


class _GeminiVideoRecorder:
    """后台非阻塞 Gemini 305 RGB 连续录像器（独立线程写 MJPG AVI，不阻塞舵机心跳）。"""

    def __init__(self, stream: Gemini305Stream, video_path: Path, fps: float = 10.0) -> None:
        self.stream = stream
        self.video_path = video_path
        self.fps = float(fps)
        self.stage = "init"
        self.frame_count = 0
        self._stop = Event()
        self._thread: Thread | None = None
        self._writer: cv2.VideoWriter | None = None
        self._t0 = time.monotonic()

    def start(self) -> None:
        self._t0 = time.monotonic()
        self._thread = Thread(target=self._loop, name="gemini-video-rec", daemon=True)
        self._thread.start()

    def set_stage(self, stage: str) -> None:
        self.stage = stage

    def _loop(self) -> None:
        last_stamp = float("-inf")
        period = 1.0 / max(1.0, self.fps)
        while not self._stop.is_set():
            pair = self.stream.get_latest_frame(max_age_s=0.5)
            if pair is not None:
                rgb, _, stamp = pair
                if stamp > last_stamp:
                    last_stamp = stamp
                    frame = rgb.copy()
                    elapsed = time.monotonic() - self._t0
                    cv2.putText(
                        frame,
                        f"t={elapsed:6.2f}s | {self.stage}",
                        (14, 32),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.85,
                        (0, 255, 255),
                        2,
                        cv2.LINE_AA,
                    )
                    if self._writer is None:
                        h, w = frame.shape[:2]
                        fourcc = cv2.VideoWriter_fourcc(*"MJPG")
                        self._writer = cv2.VideoWriter(str(self.video_path), fourcc, self.fps, (w, h))
                    if self._writer.isOpened():
                        self._writer.write(frame)
                        self.frame_count += 1
            self._stop.wait(period * 0.5)

    def stop(self) -> int:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._writer is not None:
            self._writer.release()
            self._writer = None
        return self.frame_count


def _startup_gemini_and_manifest(
    stream: Gemini305Stream,
    cfg: dict,
    args: argparse.Namespace,
    out: Path,
    manifest: dict,
) -> Path:
    manifest_path = out / "capture_manifest.json"
    stream.start(skip_plane_check=bool(args.skip_plane_check))
    if args.skip_plane_check:
        plane_dict: dict = {"skipped": True, "reason": "--skip-plane-check"}
        print("[WARN] Bare-table plane self-check explicitly skipped (--skip-plane-check).", flush=True)
    else:
        if not (stream.plane_report and stream.plane_report.passed):
            raise RuntimeError("Missing or failed bare-table self-check")
        plane_dict = asdict(stream.plane_report)
    manifest.update(
        K=stream.K,
        dist=stream.dist,
        bare_table_plane_check=plane_dict,
        status="capturing",
    )
    save_json(manifest_path, manifest)
    return manifest_path


def run_roll_sweep_live(
    cfg: dict,
    kin: SO101Kinematics,
    args: argparse.Namespace,
    planned: dict,
    out: Path,
    stop: Event,
    hard_stop: Event | None = None,
) -> None:
    """执行 P1-2 roll-sweep 实机采集：自主抓起 → 8 姿扫掠 → 放回桌面并安全回 Home。"""
    limit_capture_speed(cfg)
    stream = Gemini305Stream(cfg)
    bus = SO101ServoBus(cfg, kin)
    home = np.asarray(cfg["home_deg"], dtype=float)
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])
    bottom_offset = _carried_bottom_offset_mm(cfg)
    table_z = float(cfg["geometry"]["table_z_mm"])
    min_sweep_bottom_z = table_z + MIN_CLEARANCE_MM

    manifest: dict = {
        "mode": "roll-sweep",
        "profile": cfg["gemini305"]["profile"],
        "frames_per_pose": int(args.frames_per_pose),
        "settle_wait_s": float(args.settle_wait_s),
        "skip_plane_check": bool(args.skip_plane_check),
        "already_grasped": bool(args.already_grasped),
        "cube_edge_mm": edge,
        "grasp_depth_mm": grasp_depth,
        "T_base_ext": stream.T_base_ext,
        "disparity_shift_c_inv_mm": stream.c_inv_mm,
        "base_mount_transform": cfg["geometry"].get("base_mount_transform"),
        "model_zero_deg": cfg["geometry"]["model_zero_deg"],
        "gravity_compliance_deg_per_nm": cfg["geometry"].get("gravity_compliance_deg_per_nm"),
        "tcp_offset_mm_config": cfg["geometry"]["tcp_offset_mm"],
        "open_tcp_offset_delta_mm_config": cfg["gripper_ticks"]["open_tcp_offset_delta_mm"],
        "requires_supervised_recovery": False,
        "returned_home": False,
        "cube_returned_to_table": False,
        "poses": [],
        "status": "starting",
    }
    manifest_path = out / "capture_manifest.json"
    holding_cube = bool(args.already_grasped)
    pickup_seq: dict | None = None
    bounds: tuple[np.ndarray, np.ndarray] | None = None
    recorder: _GeminiVideoRecorder | None = None

    try:
        manifest_path = _startup_gemini_and_manifest(stream, cfg, args, out, manifest)
        if not getattr(args, "no_record_video", False):
            video_path = out / "gemini305_recording.avi"
            recorder = _GeminiVideoRecorder(stream, video_path, fps=float(cfg["gemini305"]["profile"][2]))
            recorder.start()
            manifest["video_file"] = video_path.name
        check_stop(stop)
        manifest["requires_supervised_recovery"] = True
        bus.connect()
        bounds = bus.read_joint_bounds()
        bus.configure_servo_mode(
            acceleration=int(cfg["motion"]["acceleration"]),
            preserve_gripper_goal=bool(args.already_grasped),
        )
        opening = bus.open_gripper_percent()

        def safe_teardown() -> None:
            nonlocal holding_cube
            check_health(bus)
            if holding_cube and pickup_seq is not None:
                # 若持有蓝块且已知原桌面拾取位置，先轻放回桌面再空爪回 Home。
                release_z = float(pickup_seq["grasp_z_mm"]) + 2.0
                q_release = kin.topdown_ik(
                    np.r_[pickup_seq["cube_top_xyz_mm"][:2], release_z],
                    float(pickup_seq["tilt_deg"]),
                    float(pickup_seq["cube_yaw_deg"]),
                    tcp_mm=kin.tcp_offset_mm,
                    bounds=bounds,
                    seed=pickup_seq["q_hover_deg"],
                    exact_yaw=True,
                )
                move_joints(bus, kin, bounds, pickup_seq["q_lift_deg"], None, hard_stop)
                move_joints(bus, kin, bounds, pickup_seq["q_hover_deg"], None, hard_stop)
                move_joints(bus, kin, bounds, q_release, None, hard_stop)
                open_gripper_ticks(bus, hard_stop)
                holding_cube = False
                manifest["cube_returned_to_table"] = True
                move_joints(bus, kin, bounds, pickup_seq["q_hover_deg"], opening, hard_stop)
                move_joints(bus, kin, bounds, home, opening, hard_stop)
            elif holding_cube:
                # --already-grasped 无桌面原位：保持夹爪预载回到 Home，避免空中松爪摔块。
                move_joints(
                    bus, kin, bounds, home, None, hard_stop,
                    carried_bottom_offset_mm=bottom_offset,
                    min_bottom_z_mm=min_sweep_bottom_z,
                )
                print("[INFO] Returned to home while holding cube (--already-grasped); retrieve cube safely.", flush=True)
            else:
                move_joints(bus, kin, bounds, home, opening, hard_stop)
            manifest.update(returned_home=True, requires_supervised_recovery=False)

        try:
            if not args.already_grasped:
                open_gripper_ticks(bus, stop)
                move_joints(bus, kin, bounds, home, opening, stop)
                _settle_wait(0.4, bus, stop)
                table_cube, _, _ = detect_table_blue_cube(stream, cfg, n_frames=5, bus=bus, stop=stop)
                pickup_seq = plan_grasp_sequence(
                    cfg,
                    kin,
                    table_cube.center_xyz_base_mm,
                    table_cube.yaw_deg,
                    bounds=bounds,
                    tilt_candidates_deg=(0.0, 5.0, 10.0, 15.0, 20.0, 25.0),
                    lift_z_mm=150.0,
                    seed=home,
                )
                manifest["pickup_cube_pose"] = _cube_estimate_to_dict(table_cube)
                manifest["pickup_grasp_tilt_deg"] = float(pickup_seq["tilt_deg"])
                save_json(manifest_path, manifest)

                if recorder is not None:
                    recorder.set_stage(f"pickup tilt={pickup_seq['tilt_deg']:.0f}deg")
                move_joints(bus, kin, bounds, pickup_seq["q_hover_deg"], opening, stop)
                move_joints(bus, kin, bounds, pickup_seq["q_pregrasp_deg"], opening, stop)
                move_joints(bus, kin, bounds, pickup_seq["q_grasp_deg"], opening, stop)
                if recorder is not None:
                    recorder.set_stage("close_gripper")
                held, g_tick, g_load = close_gripper_ticks(bus, bounds, stop)
                manifest["pickup_gripper"] = {"held": bool(held), "tick": int(g_tick), "load": int(g_load)}
                if not held:
                    open_gripper_ticks(bus, stop)
                    raise RuntimeError(f"Pickup grasp verification failed (tick={g_tick}, load={g_load})")
                holding_cube = True
                manifest["pickup_q_grasp_deg"] = bus.motor_snapshot()[0][:5]
                save_json(manifest_path, manifest)
                move_joints(bus, kin, bounds, pickup_seq["q_lift_deg"], None, stop)
            else:
                cur_q, cur_ticks = bus.motor_snapshot()
                if not bus._gripper_preload_valid(cur_ticks):
                    raise RuntimeError("--already-grasped requires active closing gripper preload on the cube")
                manifest["handoff_q_deg"] = cur_q[:5]
                save_json(manifest_path, manifest)

            for record in planned["poses"]:
                check_stop(stop)
                if recorder is not None:
                    recorder.set_stage(f"pose_{record['idx']:02d}_{record['name']}")
                move_joints(
                    bus,
                    kin,
                    bounds,
                    record["q_deg"],
                    None,
                    stop,
                    via_deg=tuple(record["via_deg"]),
                    carried_bottom_offset_mm=bottom_offset,
                    min_bottom_z_mm=min_sweep_bottom_z,
                )
                summary = capture_roll_sweep_pose(out, args, cfg, kin, record, bus, stream, stop)
                manifest["poses"].append(summary)
                save_json(manifest_path, manifest)
                print(summary, flush=True)
        except (OperatorCancel, MotionCanceled, GeminiFrameTimeout, GeminiFrameError):
            safe_teardown()
            raise

        safe_teardown()
        manifest["status"] = "complete"
    except BaseException as error:
        if bus.robot is not None and bounds is not None and manifest["requires_supervised_recovery"]:
            try:
                bus.hold_current_pose(bounds, preserve_gripper_goal=holding_cube)
            except Exception:
                pass
        manifest.update(status="aborted", error=str(error))
        if manifest["requires_supervised_recovery"]:
            message = (
                f"{error}. Supervised recovery required. Automatic motion stopped. "
                "Torque left enabled where active. Support the arm before power-off."
            )
            manifest["error"] = message
            raise RuntimeError(message) from error
        raise
    finally:
        try:
            bus.disconnect(disable_torque=False)
        finally:
            try:
                if recorder is not None:
                    manifest["video_frames"] = recorder.stop()
            finally:
                try:
                    stream.close()
                finally:
                    if stream.plane_report is not None and not args.skip_plane_check:
                        manifest["bare_table_plane_check"] = asdict(stream.plane_report)
                    save_json(manifest_path, manifest)


def run_open_gap_live(
    cfg: dict,
    kin: SO101Kinematics,
    args: argparse.Namespace,
    out: Path,
    stop: Event,
    hard_stop: Event | None = None,
) -> None:
    """执行 P1-2 open-gap 实机采集：before → pre_close → post_close → post_open（无遮挡）。"""
    limit_capture_speed(cfg)
    stream = Gemini305Stream(cfg)
    bus = SO101ServoBus(cfg, kin)
    home = np.asarray(cfg["home_deg"], dtype=float)
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])

    manifest: dict = {
        "mode": "open-gap",
        "profile": cfg["gemini305"]["profile"],
        "repeats": int(args.repeats),
        "frames_per_pose": int(args.frames_per_pose),
        "settle_wait_s": float(args.settle_wait_s),
        "skip_plane_check": bool(args.skip_plane_check),
        "cube_edge_mm": edge,
        "grasp_depth_mm": grasp_depth,
        "T_base_ext": stream.T_base_ext,
        "disparity_shift_c_inv_mm": stream.c_inv_mm,
        "base_mount_transform": cfg["geometry"].get("base_mount_transform"),
        "model_zero_deg": cfg["geometry"]["model_zero_deg"],
        "gravity_compliance_deg_per_nm": cfg["geometry"].get("gravity_compliance_deg_per_nm"),
        "tcp_offset_mm_config": cfg["geometry"]["tcp_offset_mm"],
        "open_tcp_offset_delta_mm_config": cfg["gripper_ticks"]["open_tcp_offset_delta_mm"],
        "requires_supervised_recovery": False,
        "returned_home": False,
        "cycles": [],
        "status": "starting",
    }
    manifest_path = out / "capture_manifest.json"
    bounds: tuple[np.ndarray, np.ndarray] | None = None
    gripper_closed = False
    recorder: _GeminiVideoRecorder | None = None

    try:
        manifest_path = _startup_gemini_and_manifest(stream, cfg, args, out, manifest)
        if not getattr(args, "no_record_video", False):
            video_path = out / "gemini305_recording.avi"
            recorder = _GeminiVideoRecorder(stream, video_path, fps=float(cfg["gemini305"]["profile"][2]))
            recorder.start()
            manifest["video_file"] = video_path.name
        check_stop(stop)
        manifest["requires_supervised_recovery"] = True
        bus.connect()
        bounds = bus.read_joint_bounds()
        bus.configure_servo_mode(acceleration=int(cfg["motion"]["acceleration"]))
        opening = bus.open_gripper_percent()

        def return_home() -> None:
            nonlocal gripper_closed
            check_health(bus)
            if gripper_closed:
                open_gripper_ticks(bus, hard_stop)
                gripper_closed = False
            move_joints(bus, kin, bounds, home, opening, hard_stop)
            manifest.update(returned_home=True, requires_supervised_recovery=False)

        try:
            open_gripper_ticks(bus, stop)
            move_joints(bus, kin, bounds, home, opening, stop)

            for cycle_idx in range(1, int(args.repeats) + 1):
                check_stop(stop)
                stem = f"cycle_{cycle_idx:02d}"
                _settle_wait(args.settle_wait_s, bus, stop)

                # 1. before：臂在 Home，无遮挡测量静止蓝块 3D 位姿。
                p_before, before_frames, before_ests = detect_table_blue_cube(
                    stream, cfg, n_frames=int(args.frames_per_pose), bus=bus, stop=stop,
                )
                before_saved = _save_stage_bundle(out, f"{stem}_before", before_frames)

                # 为不同轮次交替尝试 0° / +90° 夹取方向（优先竖直 0°/5° 进给，避免斜咬踢块）。
                yaw_target = float(p_before.yaw_deg + (90.0 if cycle_idx % 2 == 0 else 0.0))
                try:
                    seq = plan_grasp_sequence(
                        cfg, kin, p_before.center_xyz_base_mm, yaw_target,
                        bounds=bounds, tilt_candidates_deg=(0.0, 5.0, 10.0, 15.0, 20.0, 25.0), seed=home,
                    )
                except ValueError:
                    seq = plan_grasp_sequence(
                        cfg, kin, p_before.center_xyz_base_mm, p_before.yaw_deg,
                        bounds=bounds, tilt_candidates_deg=(0.0, 5.0, 10.0, 15.0, 20.0, 25.0), seed=home,
                    )

                # 2. pre_close：张爪下探至 open_tcp 抓取深度，核验固定指是否碰偏蓝块。
                if recorder is not None:
                    recorder.set_stage(f"c{cycle_idx}_approach_tilt{seq['tilt_deg']:.0f}")
                move_joints(bus, kin, bounds, seq["q_hover_deg"], opening, stop)
                move_joints(bus, kin, bounds, seq["q_pregrasp_deg"], opening, stop)
                move_joints(bus, kin, bounds, seq["q_grasp_deg"], opening, stop)
                if recorder is not None:
                    recorder.set_stage(f"c{cycle_idx}_pre_close")
                _settle_wait(args.settle_wait_s, bus, stop)
                q_pre_close, pre_vals = _read_telemetry_and_guard(bus)
                T_tool_grasp = kin.forward_tool(q_pre_close[:5])
                R_tool = T_tool_grasp[:3, :3]

                def fk_mask_pre(shape):
                    return project_fk_exclusion_mask(
                        shape, stream.K, stream.dist, stream.T_base_ext, kin, q_pre_close[:5],
                        cube_edge_mm=edge, dilate_px=3,
                    )

                try:
                    p_pre, pre_frames, pre_ests = detect_table_blue_cube(
                        stream, cfg, n_frames=int(args.frames_per_pose), bus=bus, stop=stop,
                        ignore_mask_fn=fk_mask_pre,
                    )
                except RuntimeError:
                    p_pre, pre_frames, pre_ests = None, [], []
                pre_saved = _save_stage_bundle(out, f"{stem}_pre_close", pre_frames) if pre_frames else None

                # 3. post_close：轻柔闭爪并停留记录，测量单侧活动指闭合瞬间推块量。
                if recorder is not None:
                    recorder.set_stage(f"c{cycle_idx}_close")
                held, g_tick, g_load = close_gripper_ticks(bus, bounds, stop)
                gripper_closed = True
                _settle_wait(args.settle_wait_s, bus, stop)
                q_post_close, post_vals = _read_telemetry_and_guard(bus)

                def fk_mask_post(shape):
                    return project_fk_exclusion_mask(
                        shape, stream.K, stream.dist, stream.T_base_ext, kin, q_post_close[:5],
                        cube_edge_mm=edge, dilate_px=3,
                    )

                try:
                    p_post, post_frames, post_ests = detect_table_blue_cube(
                        stream, cfg, n_frames=int(args.frames_per_pose), bus=bus, stop=stop,
                        ignore_mask_fn=fk_mask_post,
                    )
                except RuntimeError:
                    p_post, post_frames, post_ests = None, [], []
                post_saved = _save_stage_bundle(out, f"{stem}_post_close", post_frames) if post_frames else None

                # 4. post_open：原地松爪将蓝块留在桌面，抬回悬停并撤回 Home 做无遮挡真值复测。
                if recorder is not None:
                    recorder.set_stage(f"c{cycle_idx}_post_open")
                open_gripper_ticks(bus, stop)
                gripper_closed = False
                move_joints(bus, kin, bounds, seq["q_hover_deg"], opening, stop)
                move_joints(bus, kin, bounds, home, opening, stop)
                _settle_wait(args.settle_wait_s, bus, stop)
                p_after, after_frames, after_ests = detect_table_blue_cube(
                    stream, cfg, n_frames=int(args.frames_per_pose), bus=bus, stop=stop,
                )
                after_saved = _save_stage_bundle(out, f"{stem}_post_open", after_frames)

                delta_world = p_after.center_xyz_base_mm - p_before.center_xyz_base_mm
                delta_tool = R_tool.T @ delta_world
                shift_pre_world = None if p_pre is None else (p_pre.center_xyz_base_mm - p_before.center_xyz_base_mm)
                shift_pre_tool = None if shift_pre_world is None else (R_tool.T @ shift_pre_world)

                cycle_doc = {
                    "cycle_idx": cycle_idx,
                    "file": f"{stem}.json",
                    "grasp_tilt_deg": float(seq["tilt_deg"]),
                    "q_pre_close_deg": q_pre_close[:5],
                    "q_post_close_deg": q_post_close[:5],
                    "T_base_tool_grasp": T_tool_grasp,
                    "pre_close_gripper_tick": int(pre_vals["Present_Position"]["gripper"]),
                    "post_close_gripper": {"held": bool(held), "tick": int(g_tick), "load": int(g_load)},
                    "p_before": _cube_estimate_to_dict(p_before),
                    "p_pre_close": _cube_estimate_to_dict(p_pre),
                    "p_post_close": _cube_estimate_to_dict(p_post),
                    "p_after": _cube_estimate_to_dict(p_after),
                    "shift_pre_world_mm": shift_pre_world,
                    "shift_pre_tool_mm": shift_pre_tool,
                    "delta_world_mm": delta_world,
                    "delta_tool_mm": delta_tool,
                    "stages": {
                        "before": before_saved,
                        "pre_close": pre_saved,
                        "post_close": post_saved,
                        "post_open": after_saved,
                    },
                    "per_frame_estimates": {
                        "before": [_cube_estimate_to_dict(e) for e in before_ests],
                        "pre_close": [_cube_estimate_to_dict(e) for e in pre_ests],
                        "post_close": [_cube_estimate_to_dict(e) for e in post_ests],
                        "post_open": [_cube_estimate_to_dict(e) for e in after_ests],
                    },
                }
                save_json(out / f"{stem}.json", cycle_doc)
                summary = {
                    "cycle_idx": cycle_idx,
                    "file": f"{stem}.json",
                    "holding_ok": bool(held),
                    "shift_pre_tool_mm": None if shift_pre_tool is None else np.round(shift_pre_tool, 2).tolist(),
                    "delta_tool_mm": np.round(delta_tool, 2).tolist(),
                }
                manifest["cycles"].append(summary)
                save_json(manifest_path, manifest)
                print(summary, flush=True)
        except (OperatorCancel, MotionCanceled, GeminiFrameTimeout, GeminiFrameError):
            return_home()
            raise

        return_home()
        manifest["status"] = "complete"
    except BaseException as error:
        if bus.robot is not None and bounds is not None and manifest["requires_supervised_recovery"]:
            try:
                bus.hold_current_pose(bounds, preserve_gripper_goal=False)
            except Exception:
                pass
        manifest.update(status="aborted", error=str(error))
        if manifest["requires_supervised_recovery"]:
            message = (
                f"{error}. Supervised recovery required. Automatic motion stopped. "
                "Torque left enabled where active. Support the arm before power-off."
            )
            manifest["error"] = message
            raise RuntimeError(message) from error
        raise
    finally:
        try:
            bus.disconnect(disable_torque=False)
        finally:
            try:
                if recorder is not None:
                    manifest["video_frames"] = recorder.stop()
            finally:
                try:
                    stream.close()
                finally:
                    if stream.plane_report is not None and not args.skip_plane_check:
                        manifest["bare_table_plane_check"] = asdict(stream.plane_report)
                    save_json(manifest_path, manifest)


def _print_roll_sweep_plan(planned: dict) -> None:
    print("idx | name           | q_deg F1..F5                    | tcp XYZ mm        | "
          "tilt | env_clr | cube_clr | margin | z_cam mm  | roi")
    for r in planned["poses"]:
        q_str = " ".join(f"{v:6.1f}" for v in r["q_deg"])
        xyz_str = " ".join(f"{v:5.1f}" for v in r["tcp_xyz_mm"])
        via_tag = " via" if r["via_deg"] else ""
        print(
            f"{r['idx']:02d}  | {r['name']:14s} | {q_str} | {xyz_str} | "
            f"{r['tilt_deg']:4.1f} | {r['envelope_clearance_mm']:7.1f} | {r['cube_bottom_clearance_mm']:8.1f} | "
            f"{r['margin_px']:6.1f} | {r['z_cam_min_mm']:3.0f}..{r['z_cam_max_mm']:3.0f} | "
            f"{r['in_roi']}{via_tag}"
        )
    obs = planned["observability"]
    print(
        f"Roll span: {obs['roll_span_deg']:.1f} deg | Tilt span: {obs['tilt_span_deg']:.1f} deg | "
        f"[p_tool, b_world] cond: {obs['joint_tcp_world_bias_condition_number']:.2f}"
    )


def _print_open_gap_preview(preview: dict) -> None:
    seq = preview["demo_sequence"]
    print(f"Mode: open-gap | repeats={preview['repeats']} | grasp_tilt={seq['tilt_deg']:.1f} deg")
    print(f"  demo cube top XYZ mm : {np.round(seq['cube_top_xyz_mm'], 2).tolist()}")
    print(f"  closed tcp_offset_mm : {np.round(seq['closed_tcp_mm'], 3).tolist()}")
    print(f"  open_tcp_delta_mm    : {np.round(seq['open_tcp_offset_delta_mm'], 3).tolist()}")
    print(f"  open_tcp_mm          : {np.round(seq['open_tcp_mm'], 3).tolist()}")
    for label in ("q_hover_deg", "q_pregrasp_deg", "q_grasp_deg", "q_lift_deg"):
        print(f"  {label:16s}: {np.round(seq[label], 2).tolist()}")


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--mode", choices=("roll-sweep", "open-gap"), required=True,
                   help="roll-sweep: 闭爪 8 姿标定 tcp_offset_mm；open-gap: 张爪闭合推块测 open_tcp_offset_delta_mm")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--out-dir", type=Path, default=None)
    p.add_argument("--frames-per-pose", type=int, default=8)
    p.add_argument("--settle-wait-s", type=float, default=0.5)
    p.add_argument("--skip-plane-check", action="store_true",
                   help="桌面已放蓝块时跳过裸桌平面自检（将显式记录到 manifest）")
    p.add_argument("--already-grasped", action="store_true",
                   help="仅 roll-sweep：跳过自主抓块，从已闭爪持物状态直接开始扫掠")
    p.add_argument("--repeats", type=int, default=3,
                   help="仅 open-gap：重复抓放测量轮数（默认 3）")
    p.add_argument("--tcp-override", nargs=3, type=float, metavar=("X", "Y", "Z"), default=None,
                   help="临时覆盖 tcp_offset_mm（mm）进行实机测试，不改写配置文件")
    p.add_argument("--open-delta-override", nargs=3, type=float, metavar=("DX", "DY", "DZ"), default=None,
                   help="临时覆盖 open_tcp_offset_delta_mm（mm）进行实机测试，不改写配置文件")
    p.add_argument("--no-record-video", action="store_true",
                   help="关闭实机全程 Gemini 305 RGB 连续录像（默认开启）")
    p.add_argument("--dry-run", action="store_true", help="仅做离线规划、净空与 ROI 校验，不连接硬件")
    p.add_argument("--yes", action="store_true", help="跳过实机运动前的人工确认输入")
    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.frames_per_pose < 1 or not np.isfinite(args.settle_wait_s) or args.settle_wait_s < 0:
        parser.error("Invalid --frames-per-pose or --settle-wait-s")
    if args.repeats < 1:
        parser.error("Invalid --repeats")
    if args.mode == "open-gap" and args.already_grasped:
        parser.error("--already-grasped is only valid for --mode roll-sweep")

    cfg = load_config(args.config)
    if args.tcp_override is not None:
        cfg["geometry"]["tcp_offset_mm"] = [float(v) for v in args.tcp_override]
    if args.open_delta_override is not None:
        cfg["gripper_ticks"]["open_tcp_offset_delta_mm"] = [float(v) for v in args.open_delta_override]
    cfg["gemini305"].update(profile=[1280, 800, 10], ae_warmup_s=1.5, roi_top_mm=ROI_TOP_MM)
    limit_capture_speed(cfg)
    kin = SO101Kinematics(cfg)

    if args.mode == "roll-sweep":
        planned = plan_roll_sweep_poses(cfg, kin)
        _print_roll_sweep_plan(planned)
    else:
        planned = plan_open_gap_preview(cfg, kin, repeats=args.repeats)
        _print_open_gap_preview(planned)

    if args.dry_run and args.out_dir is None:
        return 0

    out = args.out_dir or (ROOT / "outputs/p1-tcp-calib" / datetime.now().strftime("session-%Y%m%d-%H%M%S"))
    if (out / "capture_manifest.json").exists() or any(out.glob("pose_*")) or any(out.glob("cycle_*")):
        parser.error(f"Existing capture found in {out}")

    if not args.dry_run and not args.yes:
        prompt = (
            f"确认机位标记、工作区安全、线缆余量及蓝块状态（mode={args.mode}）。输入 YES 开始运动："
        )
        if input(prompt) != "YES":
            return 0

    out.mkdir(parents=True, exist_ok=True)
    save_json(out / "planned_plan.json", planned)
    print(out)
    if args.dry_run:
        return 0

    stop = Event()
    hard_stop = Event()

    def on_signal(*_) -> None:
        if not stop.is_set():
            stop.set()
        else:
            hard_stop.set()

    handlers = {sig: signal.signal(sig, on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        if args.mode == "roll-sweep":
            run_roll_sweep_live(cfg, kin, args, planned, out, stop, hard_stop)
        else:
            run_open_gap_live(cfg, kin, args, out, stop, hard_stop)
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
