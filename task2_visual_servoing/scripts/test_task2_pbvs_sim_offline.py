"""30 Hz 合成 Gemini RGB-D 和腕部图像的叠放闭环，无设备依赖。"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, replace
import io
from contextlib import redirect_stdout
from functools import lru_cache
import json
from pathlib import Path
from time import perf_counter
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import ActionType as PickAction
from ..control.m22_state_machine import ActionType, M22StateMachine, State
from ..core.kinematics import JOINTS, MOTORS, SO101Kinematics, wrap_angle_90
from ..core.servo_bus import SO101ServoBus, minimum_jerk_samples
from ..core import servo_bus as servo_module
from ..perception.cube_model_rgbd import (CubePoseEstimate, _project, detect_blue_cube_from_rgb,
                                          project_cube_silhouette, rotation_z, verify_stacked_cubes_rgbd)
from ..perception.gemini305_rgbd import build_workspace_roi_mask
from ..perception.wrist_tracker import WristBlueTracker
from .run_task2_pick_stack import _StackVision, _carried_guard, _pick_machine, _stack_controller, _touchdown_guard
from . import run_task2_pick_stack as runner

DEFAULT_OUTPUT = Path(__file__).resolve().parents[1] / "tests" / "pbvs_sim_summary.json"
SCENARIOS = (
    "static_aligned", "far_workspace_tilt_fallback", "nudged_green_retreat",
    "hand_intrusion_retreat", "full_m21_to_m22_vertical_grasp",
    "realistic_grasp_flexure", "quantized_sts3215_zero_slip", "quantized_sts3215_tool_x_slip",
    "production_executor_quantized",
)


def _bgr(hue: int, saturation: int, value: int) -> tuple:
    return tuple(map(int, cv2.cvtColor(np.uint8([[[hue, saturation, value]]]),
                                        cv2.COLOR_HSV2BGR)[0, 0]))


BLUE, GREEN, JAW = _bgr(103, 222, 222), _bgr(86, 206, 200), _bgr(104, 230, 185)
SIGNS = np.array([[-1, -1, -1], [-1, -1, 1], [-1, 1, -1], [-1, 1, 1],
                  [1, -1, -1], [1, -1, 1], [1, 1, -1], [1, 1, 1]])


@lru_cache(maxsize=6)
def _rays(height: int, width: int, intrinsic: tuple, distortion: tuple, rotation: tuple) -> np.ndarray:
    y, x = np.indices((height, width), dtype=np.float32)
    uv = np.stack((x, y), axis=-1).reshape(-1, 1, 2)
    xy = cv2.undistortPointsIter(
        uv, np.array(intrinsic).reshape(3, 3), np.array(distortion), None, None,
        (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-9)).reshape(height, width, 2)
    rays = np.dstack((xy, np.ones((height, width), np.float32)))
    return rays @ np.array(rotation, np.float32).reshape(3, 3).T


class GeminiRenderer:
    """用畸变反投影射线、盒体交点和 Z-buffer 合成对齐深度。"""

    def __init__(self, cfg: dict, *, seed: int = 5):
        gem = cfg["gemini305"]
        self.width, self.height, self.fps = gem["profile"]
        model = gem["offline_camera_models"][f"{self.width}x{self.height}"]
        self.K, self.dist = np.asarray(model["K"]), np.asarray(model["dist"])
        self.T_base_ext = np.asarray(gem["calibration"]["T_base_ext"])
        self.table_z = cfg["geometry"]["table_z_mm"]
        self.edge = gem["cube_edge_mm"]
        self.rng = np.random.default_rng(seed)
        shape = (self.height, self.width)
        self.roi = build_workspace_roi_mask(
            shape, self.K, self.dist, self.T_base_ext, cfg["geometry"]["workspace_xy_mm"],
            (self.table_z, gem["roi_top_mm"]))
        self.rays = _rays(*shape, tuple(self.K.flat), tuple(self.dist.flat),
                          tuple(self.T_base_ext[:3, :3].flat))
        self.origin = self.T_base_ext[:3, 3]
        rays_z = self.rays[..., 2]
        self.table = np.zeros(shape, np.float32)
        np.divide(self.table_z-self.origin[2], rays_z, out=self.table, where=rays_z < -.05)
        self.table[self.table > 1400.] = 0
        self._background = np.full((*shape, 3), 45, np.uint8)
        self.frame = None

    def _box(self, rgb: np.ndarray, depth: np.ndarray, top: np.ndarray, R: np.ndarray,
             size: np.ndarray, paint: tuple) -> None:
        half = size / 2
        center = top - R[:, 2] * half[2]
        corners = center + (SIGNS*half) @ R.T
        uv = _project(corners, self.K, self.dist, self.T_base_ext)
        x0, y0 = np.maximum(np.floor(uv.min(axis=0)).astype(int)-2, 0)
        x1, y1 = np.minimum(np.ceil(uv.max(axis=0)).astype(int)+3, [self.width, self.height])
        if x1 <= x0 or y1 <= y0:
            return
        patch = np.s_[y0:y1, x0:x1]
        direction = self.rays[patch] @ R
        observer = (self.origin-center) @ R
        with np.errstate(divide="ignore", invalid="ignore"):
            a, b = (-half-observer) / direction, (half-observer) / direction
        near = np.minimum(a, b).max(axis=-1)
        far = np.maximum(a, b).min(axis=-1)
        zbuffer = depth[patch]
        foreground = (near > 0) & (far >= near) & ((zbuffer == 0) | (near < zbuffer))
        zbuffer[foreground] = near[foreground]
        rgb[patch][foreground] = paint

    def render(self, green: CubePoseEstimate, blue: CubePoseEstimate | None = None, *,
               kin: SO101Kinematics | None = None, q: np.ndarray | None = None,
               hand_xyz: np.ndarray | None = None, stamp: float = 0.,
               noise: bool = True) -> tuple[np.ndarray, np.ndarray, float]:
        rgb, depth = self._background.copy(), self.table.copy()
        if kin is not None and q is not None:
            # 合成同色夹指与掌部，随标定 tcp_offset_mm 与 CAD 固定指尺寸对齐真实持物遮挡。
            tool = kin.forward_tool(q)
            R = tool[:3, :3]
            cube_x_min = float(kin.tcp_offset_mm[0]) - self.edge / 2.
            cube_z_top = float(kin.tcp_offset_mm[2]) - 18.
            for center, size in (([5.5, 0., -2.], [10., 12., 16.]),
                                 ([cube_x_min - 4.5, 2., -19.], [7., 24., 38.]),
                                 ([-13., 1., cube_z_top - 29.], [49., 32., 24.])):
                top = tool[:3, 3] + R @ (np.array(center)+[0., 0., size[2]/2])
                self._box(rgb, depth, top, R, np.array(size), JAW)
        for cube, color in ((green, GREEN), (blue, BLUE)):
            if cube is not None:
                R = cube.rotation_base_cube
                if R is None:
                    R = rotation_z(cube.yaw_deg)
                self._box(rgb, depth, cube.center_xyz_base_mm, R, np.full(3, self.edge), color)
        if hand_xyz is not None:
            self._box(rgb, depth, hand_xyz, rotation_z(20.), np.array([36., 42., 30.]), (90, 151, 228))
        if noise:
            # 只对前景扰动深度，轮廓易丢失视差。
            foreground = depth != self.table
            n = int(foreground.sum())
            depth[foreground] += self.rng.normal(0., .6, n).astype(np.float32)
            boundary = (cv2.morphologyEx(foreground.astype(np.uint8), cv2.MORPH_GRADIENT,
                                         np.ones((3, 3), np.uint8)) != 0) & foreground
            depth[boundary] = np.where(self.rng.random(int(boundary.sum())) < .32, 0., depth[boundary])
        self.frame = rgb, depth, stamp
        return self.frame

    def get_latest_frame(self, max_age_s: float | None = None) -> tuple | None:
        return self.frame


class EncoderBus:
    """无串口的 STS3215 寄存器与 4096 tick 整数量化。"""
    degrees_per_tick = 360. / 4095.

    def __init__(self, q: np.ndarray, gripper_tick: int = 1818):
        self.motors = {m: SimpleNamespace(id=i, model="sts3215") for i, m in enumerate(MOTORS)}
        self.calibration = dict.fromkeys(MOTORS, SimpleNamespace(range_min=200, range_max=3900))
        self.model_resolution_table = {"sts3215": 4096}
        self.position = {name: int(round(value/self.degrees_per_tick+2050))
                         for name, value in zip(JOINTS, q, strict=True)}
        self.position["gripper"] = gripper_tick
        self.goal = self.position | {"gripper": 1792}
        self.writes: list[tuple[str, dict]] = []
        self.load = 65
        self.powered = True

    def _normalize(self, values: dict) -> dict:
        return {i: (value-2050)*self.degrees_per_tick if i < 5 else (value-200)/37.
                for i, value in values.items()}

    def _unnormalize(self, values: dict) -> dict:
        return {i: int(2050+value/self.degrees_per_tick) if i < 5 else int(200+value*37.)
                for i, value in values.items()}

    def sync_read(self, register: str, *, normalize: bool) -> dict:
        return self.goal.copy() if register == "Goal_Position" else self.position.copy()

    def sync_write(self, register: str, values: dict, *, normalize: bool) -> None:
        self.writes.append((register, values.copy()))
        self.position.update(values)
        self.goal.update(values)

    def read(self, register: str, motor: str, *, normalize: bool) -> int:
        if register == "Present_Position":
            return self.position[motor]
        if register == "Goal_Position":
            return self.goal[motor]
        return {"Present_Load": self.load, "Torque_Enable": int(self.powered),
                "Operating_Mode": 0, "Present_Temperature": 26, "Status": 0}[register]

    def write(self, register: str, motor: str, value: int) -> None:
        self.writes.append((register, {motor: value}))

    def arm(self, cfg: dict, kin: SO101Kinematics) -> SO101ServoBus:
        arm = SO101ServoBus(cfg, kin)
        arm.robot = SimpleNamespace(bus=self)
        return arm


def observation(xyz: np.ndarray | list, yaw: float, stamp: float = 0.,
                rotation: np.ndarray | None = None) -> CubePoseEstimate:
    return CubePoseEstimate(np.asarray(xyz, dtype=float), yaw % 90., 1., 0., 1., stamp,
                            rotation_base_cube=rotation,
                            surface_residual_median_mm=0. if rotation is not None else None,
                            tilt_measured=rotation is not None)


def held_cube(kin: SO101Kinematics, q: np.ndarray, controller, slip: np.ndarray, twist: float,
              edge: float, stamp: float) -> CubePoseEstimate:
    tcp = kin.forward_tcp(q, kin.tcp_offset_mm)
    R = tcp[:3, :3] @ controller.nominal_rotation_tool @ rotation_z(twist)
    bottom = tcp[:3, 3] + tcp[:3, :3] @ (controller.nominal_bottom_offset_tool_mm + slip)
    yaw = np.rad2deg(np.arctan2(R[1, 0], R[0, 0]))
    return observation(bottom + edge*R[:, 2], yaw, stamp, R)


@dataclass
class ScenarioResult:
    scenario: str
    passed: bool
    final_state: str
    safety_violations: int
    final_xy_mm: float | None
    final_yaw_deg: float | None
    place_tilt_deg: float | None
    hover_tilt_deg: float | None
    grasp_tilt_deg: float | None
    retreats: int
    returned_home: bool
    elapsed_s: float
    rgbd_frames: int
    median_vision_ms: float | None
    verified: bool
    transitions: list[tuple[float, str, str]]
    failure: str | None
    home_max_error_deg: float | None = None
    guarded_phases: tuple[str, ...] = ()
    descent_max_step_ticks: int | None = None
    descent_tick_rate_violations: int = 0


def _run_m21(cfg: dict, kin: SO101Kinematics, camera: GeminiRenderer, green: CubePoseEstimate,
             target: np.ndarray) -> tuple:
    """按实机 M2.1 的每轮定高、双 RGB 轮廓定位和双机门限，返回持物姿态。"""
    pick = _pick_machine(cfg, kin, kin.bounds, False, table_z_mm=camera.table_z)
    tracker = WristBlueTracker(cfg, kin)
    tilt = cfg["state_machine"]["tilt_deg"]
    q = kin.topdown_ik(target + [9., -7., 65.], tilt, None, seed=np.array(cfg["home_deg"]))
    qdot = np.zeros(5)
    dt = 1. / cfg["ibvs"]["control_hz"]
    external = None
    active = None
    phase = None
    blue_yaw = 8.
    for index in range(round(19 / dt)):
        t = index*dt
        if index % 2 == 0:
            rgb, _, _ = camera.render(green, observation(target, blue_yaw), stamp=t)
            external = detect_blue_cube_from_rgb(
                rgb, camera.K, camera.dist, camera.T_base_ext, camera.roi,
                cfg["gemini305"]["blue_hsv"], camera.table_z,
                workspace_xy_mm=cfg["geometry"]["workspace_xy_mm"])
            if external is not None:
                external = replace(external, timestamp_s=t)
        z = pick.z_top_mm if pick.z_top_mm is not None else target[2]
        # 斜视时还可见立面。仅画顶面会给八顶点拟合输入错误的轮廓。
        hull, _ = project_cube_silhouette(target, blue_yaw, kin.K, kin.dist, kin.forward_camera(q),
                                          cube_edge_mm=camera.edge)
        image = np.full((*cfg["image_size"][::-1], 3), 38, dtype=np.uint8)
        cv2.fillConvexPoly(image, np.rint(hull).astype(np.int32), BLUE)
        obs = tracker.observe(image, t, q, qdot, z, external=pick._external(t, external))
        desired = q
        if active is not None:
            if phase == "pre_tilt":
                if active.jaw_target is not None and not kin.open_jaw_gaps(q, active.jaw_target).minimum_mm > 1.25:
                    raise RuntimeError("M2.1 pre-tilt open finger clearance violated")
                ext_pre = pick._external(t, external)
                if pick.require_external and (ext_pre is None or ext_pre.timestamp_s is None):
                    raise RuntimeError("M2.1 lost external observation during pre-tilt")
                if not pick.require_external and pick._wrist(t, obs) is None:
                    raise RuntimeError("M2.1 lost wrist observation during pre-tilt")
            elif phase == "plunge" and not pick.final_grasp_observation_ok(t, q, obs, external):
                raise RuntimeError("M2.1 lost the grasp target")
            next_q = next(samples, None)
            if next_q is not None:
                desired = next_q
            elif phase == "pre_tilt":
                phase = "plunge"
                samples = minimum_jerk_samples(q, active.q_deg, np.full(5, .85), via=active.via_deg)
            elif phase == "plunge":
                if np.linalg.norm(kin.forward_tcp(q)[:2, 3]-target[:2]) > 2.:
                    raise RuntimeError("M2.1 plunge missed the blue cube")
                phase = "lift"
                samples = minimum_jerk_samples(q, active.lift_deg, np.full(5, .84), via=active.lift_via_deg)
            else:
                pick.complete_action(t, active, True)
                active = None
                tracker.reset()
        else:
            action = pick.step(t, q, qdot, obs, external)
            if action.kind == PickAction.STREAM_JOINTS:
                desired = q + .8*(action.q_deg-q)
            elif action.kind in (PickAction.SMOOTH_MOVE, PickAction.EXECUTE_GRASP):
                active = action
                if action.kind == PickAction.EXECUTE_GRASP and action.pre_tilt_deg is not None:
                    phase = "pre_tilt"
                    samples = minimum_jerk_samples(q, action.pre_tilt_deg, np.full(5, .85),
                                                   via=action.pre_tilt_via_deg)
                else:
                    phase = "plunge" if action.kind == PickAction.EXECUTE_GRASP else "hover"
                    samples = minimum_jerk_samples(q, action.q_deg, np.full(5, .85), via=action.via_deg)
            elif action.kind == PickAction.ABORT:
                raise RuntimeError(action.reason)
            elif action.kind == PickAction.DONE:
                return pick, q
        kin.check_step_safety(q, desired)
        qdot = np.deg2rad(desired-q)/dt
        q = desired.copy()
    raise RuntimeError(f"M2.1 simulation timed out in {pick.state.name}")


def run_scenario(name: str) -> ScenarioResult:
    if name.startswith("quantized_sts3215_") or name == "production_executor_quantized":
        return run_production_scenario(name)
    cfg = load_config()
    if name == "hand_intrusion_retreat":
        cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"] = True
    kin = SO101Kinematics(cfg)
    camera = GeminiRenderer(cfg)
    top = camera.table_z + camera.edge
    home = np.asarray(cfg["home_deg"])
    # 远工作区检验 0° 不可达时的候选俯角选择（P1-1/P1-2 重标后 [265, 50] 已可达 0°，5° 回退边界在 X≈285 mm）。
    xy = [285., 50.] if name == "far_workspace_tilt_fallback" else [239., -27.]
    green = observation([*xy, top], 12.)
    pick = None
    qdot = np.zeros(5)
    start_q = kin.topdown_ik(np.array([228., -35., top+66.]), 20., 8., seed=home)
    if name == "full_m21_to_m22_vertical_grasp":
        # 原 Y=-65 与绿块 Y=-27 的两个旋转方块实体相交，且外置视角缺边。
        pick, start_q = _run_m21(cfg, kin, camera, green, np.array([221., -90., top]))
    q = start_q.copy()
    controller = _stack_controller(cfg, kin, kin.bounds, pick)
    machine = M22StateMachine(cfg, kin, controller)
    now = 0.
    vision = _StackVision(cfg, kin, camera, machine, clock=lambda: now)
    slip, twist = np.array([.65, -.95, .45]), 1.15
    if name == "static_aligned":
        slip, twist = np.array([1.05, -.65, .4]), -1.35
    elif name == "realistic_grasp_flexure":
        slip, twist = np.array([4.2, -3.4, .8]), 4.3
    dt = machine.nominal_dt
    safety_violations = retreats = count = 0
    vision_times = []
    transitions = [(0., machine.state.name, machine.last_transition_reason)]
    previous = machine.state
    failure = None
    released = stack_obs = None
    active = phase = None
    segment = None
    nudge_time = hand_time = None
    final_xy = final_yaw = None
    floor = None

    def begin_path(start: np.ndarray, waypoints: tuple[np.ndarray, ...], step: float):
        return minimum_jerk_samples(start, waypoints[-1], np.full(5, step), via=waypoints[:-1])

    def transit_path(start: np.ndarray, action):
        for target, floor in zip((*action.via_deg, action.q_deg), action.path_floors_mm, strict=True):
            for sample in begin_path(start, (target,), .88):
                yield sample, floor
            start = target

    for frame_id in range(round(35/dt)):
        now = frame_id*dt
        if machine.state == State.GUARDED_DESCENT and machine._clearance < 29.:
            if name == "nudged_green_retreat" and nudge_time is None:
                green = observation(green.center_xyz_base_mm + [-8., 3., 0.], green.yaw_deg+7.)
                nudge_time = now
            if name == "hand_intrusion_retreat" and hand_time is None:
                hand_time = now
        hand = np.array([205., 58., 115.]) if hand_time is not None and now-hand_time < .62 else None
        blue = held_cube(kin, q, controller, slip, twist, camera.edge, now) if released is None else released
        camera.render(green, blue, kin=kin, q=q, hand_xyz=hand, stamp=now)
        start = perf_counter()
        frame = vision.observe(now, q)
        vision_times.append((perf_counter()-start)*1000.)
        count += 1
        desired = q
        applied = active
        if active is not None:
            soft_place = bool(machine.soft_place.get("enabled", False))
            if phase == "touchdown" and not soft_place and not _touchdown_guard(machine, frame, now, holding_ok=True):
                machine.complete_action(now, active, False, "Touchdown guard interrupted", interrupted=True)
                active = applied = None
            elif phase == "touchdown" and soft_place and machine.hand_guard and (
                    machine.update_hand(now, frame.hand, now) or not machine._clear(now)):
                machine.complete_action(now, active, False, "Hand guard interrupted soft touchdown", interrupted=False)
                active = applied = None
            else:
                sample = next(segment, None)
                if sample is not None:
                    if phase == "transit":
                        desired, floor = sample
                    else:
                        desired = sample
                elif phase == "transit":
                    machine.complete_action(now, active, True)
                    active = None
                elif phase == "touchdown":
                    if not soft_place and not _touchdown_guard(machine, frame, now, holding_ok=True, final=True):
                        machine.complete_action(now, active, False, "Live relative pose blocks release",
                                                interrupted=True)
                        active = applied = None
                        continue
                    actual_bottom = blue.bottom_center(camera.edge)
                    final_xy = float(np.linalg.norm(actual_bottom[:2]-green.center_xyz_base_mm[:2]))
                    final_yaw = abs(wrap_angle_90(blue.yaw_deg-green.yaw_deg))
                    released = observation([*actual_bottom[:2], green.top_z_mm + camera.edge], blue.yaw_deg)
                    vision.released = True
                    phase = "retreat"
                    goals = (machine.soft_open_goal(q, offset=True),) if soft_place else active.retreat_deg
                    segment = begin_path(q, goals, .85)
                elif phase == "retreat" and soft_place:
                    phase = "lift"
                    segment = begin_path(q, (machine.soft_open_goal(q, offset=False),), .85)
                elif phase in ("retreat", "lift"):
                    phase = "home"
                    segment = begin_path(q, (active.home_deg,), .9)
                else:
                    machine.complete_action(now, active, True)
                    active = None
        else:
            action = machine.step(now, q, qdot, frame.green, frame.blue, True, frame.hand,
                                  frame_timestamp_s=now, blue_q_deg=frame.blue_q_image)
            if action.kind == ActionType.STREAM_JOINTS:
                desired = q + .82*(action.q_deg-q)
                applied = action
            elif action.kind == ActionType.SMOOTH_MOVE:
                active = action
                phase = "transit"
                segment = transit_path(q, action)
            elif action.kind == ActionType.EXECUTE_RELEASE:
                active = action
                phase = "touchdown"
                segment = begin_path(q, (*action.via_deg, action.q_deg), .50)
            elif action.kind == ActionType.ABORT:
                failure = action.reason
                break
            elif action.kind == ActionType.DONE:
                break
        if machine.state != previous:
            transitions.append((round(now, 3), machine.state.name, machine.last_transition_reason))
            if machine.state == State.RETREAT_HOVER:
                retreats += 1
            previous = machine.state
        try:
            kin.check_step_safety(q, desired)
            step_guard = None
            if applied is not None and applied.carried is not None and (released is None):
                clearance = floor if applied.kind == ActionType.SMOOTH_MOVE else applied.floor_z_mm
                if clearance is not None:
                    step_guard = _carried_guard(kin, kin.bounds, applied, clearance)
            elif applied is not None and (phase == "retreat" or (phase == "home" and not soft_place)):
                clearance = applied.stack_top_z_mm if phase == "home" else applied.extraction_floor_z_mm

                def step_guard(a, b):
                    kin.check_empty_retreat_step(a, b, applied.stack_xy_mm, applied.stack_yaw_deg,
                                                 clearance)
            if step_guard is not None:
                step_guard(q, desired)
        except ValueError as error:
            safety_violations += 1
            failure = str(error)
            break
        qdot = np.deg2rad(desired-q)/dt
        q = desired.copy()
    returned = machine.state == State.DONE and bool(np.allclose(q, home, atol=1e-5))
    if returned and released is not None:
        frames = [camera.render(green, released, stamp=now+i*dt) for i in range(10)]
        stack_obs = verify_stacked_cubes_rgbd(
            frames, camera.K, camera.dist, camera.T_base_ext, camera.roi, cfg,
            locked_green=machine.locked_green)
    verified = stack_obs is not None and stack_obs.passed
    passed = (safety_violations == 0 and returned and verified and final_xy is not None
              and final_xy <= 1.0 and final_yaw <= .5)
    if name in ("nudged_green_retreat", "hand_intrusion_retreat"):
        passed &= retreats >= 1
    if name == "far_workspace_tilt_fallback":
        passed = passed and machine.place_tilt_deg == 5. and retreats == 0 and final_xy <= .43
    if pick is not None:
        passed &= pick.last_grasp_tilt_deg in (0., 5.)
    if not passed and failure is None:
        failure = "Completion, guard transition or alignment metric failed"
    return ScenarioResult(name, bool(passed), machine.state.name, safety_violations, final_xy, final_yaw,
                          machine.place_tilt_deg, machine.hover_tilt_deg,
                          None if pick is None else pick.last_grasp_tilt_deg, retreats, returned,
                          round(now, 3), count, round(float(np.median(vision_times)), 3),
                          verified, transitions, failure)


def run_production_scenario(name: str) -> ScenarioResult:
    """用生产执行器与整数寄存器运行转运、开爪、撤离和回 home。"""
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    home = np.asarray(cfg["home_deg"])
    clock = SimpleNamespace(now=0.)
    clock.monotonic = lambda: clock.now

    def sleep(duration: float) -> None:
        clock.now += max(duration, .0002)

    clock.sleep = sleep
    inject_faults = name == "production_executor_quantized"
    if inject_faults:
        cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"] = True
        cfg["m22_stack"]["soft_place"]["enabled"] = False
    fault_phases = {"transit", "descent", "touchdown", "opening", "retreat_hover", "extraction", "home"}
    stream_fault_frames = {"descent": 0, "retreat_hover": 0}
    slip = np.array([4. if name.endswith("tool_x_slip") else 0., 0., 0.])
    green = observation([239., -27., 37.6], 12.)
    initial = kin.topdown_ik(np.array([228., -35., 103.6]), 20., 8., seed=home)
    bus = EncoderBus(initial)
    rendered = GeminiRenderer(cfg)
    seen, blocked, injected = set(), set(), set()
    transitions = []
    vision_times = []
    machine = None
    vision = None
    released = None
    actual_blue_yaw = None
    fault_until = 0.
    fault_phase = None
    motion_during_fault = set()
    write_violations = 0
    descent_speed_deg_s = cfg["m22_stack"]["pbvs"]["descent_speed_deg_s"]
    streaming_descent = False
    descent_max_step_ticks = descent_tick_rate_violations = 0
    last_observation_stamp = None
    extraction_guard_passes = 0
    stall_pending = stall_injected = stall_blocked = False
    retreat_start_z = None
    retreat_climbed = False
    motion_phase = None
    previous_state = None
    frames = 0

    class Arm(SO101ServoBus):
        def send_stream_goal(self, *args, **kwargs):
            nonlocal streaming_descent
            streaming_descent = machine.state == State.GUARDED_DESCENT
            try:
                return super().send_stream_goal(*args, **kwargs)
            finally:
                streaming_descent = False

        def motor_snapshot(self):
            nonlocal stall_pending, stall_injected
            if stall_pending:
                stall_pending = False
                stall_injected = True
                clock.sleep(.350)
            return super().motor_snapshot()

        def move_smooth_to(self, q_target_deg, gripper_opening, bounds, *, check_cancel=None,
                           before_write_cancel=None, **opts):
            nonlocal motion_phase
            if gripper_opening is not None:
                phase = "opening"
            elif machine.state == State.LOCK_GREEN_TARGET:
                phase = "transit"
            elif machine.state == State.RETREAT_HOVER:
                phase = "retreat_hover"
            elif not vision.released:
                phase = "touchdown"
            elif np.allclose(q_target_deg, home):
                phase = "home"
            else:
                phase = "extraction"
            motion_phase = phase
            seen.add(phase)

            def checked() -> bool:
                nonlocal extraction_guard_passes, stall_pending
                denied = check_cancel is None or check_cancel()
                if denied and fault_phase == phase and clock.now < fault_until:
                    blocked.add(phase)
                if inject_faults and phase == "extraction" and not denied and not stall_injected:
                    extraction_guard_passes += 1
                    stall_pending = extraction_guard_passes == 5
                return denied

            def checked_before_write() -> bool:
                nonlocal stall_blocked
                denied = before_write_cancel is not None and before_write_cancel()
                if denied and stall_injected and phase == "extraction":
                    stall_blocked = True
                return denied

            try:
                return super().move_smooth_to(q_target_deg, gripper_opening, bounds, check_cancel=checked,
                                              before_write_cancel=checked_before_write, **opts)
            finally:
                motion_phase = None

    arm = Arm(cfg, kin)
    arm.robot = SimpleNamespace(bus=bus)
    real_write = bus.sync_write

    def apply_write(register, ticks, *, normalize):
        nonlocal released, actual_blue_yaw, write_violations
        nonlocal descent_max_step_ticks, descent_tick_rate_violations
        if register == "Goal_Position" and any(tick != bus.position[motor] for motor, tick in ticks.items()):
            active_fault = clock.now < fault_until
            if active_fault or not machine.frame_is_fresh(clock.now, last_observation_stamp):
                write_violations += 1
            if active_fault:
                motion_during_fault.add(fault_phase)
            if streaming_descent:
                step_ticks = max(max(abs(ticks[m] - bus.position[m]), abs(ticks[m] - bus.goal[m])) for m in JOINTS)
                descent_max_step_ticks = max(descent_max_step_ticks, step_ticks)
                if step_ticks * bus.degrees_per_tick > descent_speed_deg_s * machine.nominal_dt + 1e-8:
                    descent_tick_rate_violations += 1
        real_write(register, ticks, normalize=normalize)
        if (released is None and machine is not None and
                bus.position["gripper"] > cfg["gripper_ticks"]["holding_tick_range"][1]):
            q = arm.motor_snapshot()[0][:5]
            truth = held_cube(kin, q, machine.controller, slip, 0., 40., clock.now)
            bottom = truth.bottom_center(40.)
            actual_blue_yaw = truth.yaw_deg
            released = observation([*bottom[:2], green.top_z_mm+40.], truth.yaw_deg)

    bus.sync_write = apply_write

    class Capture:
        K, dist, roi, T_base_ext, fps = rendered.K, rendered.dist, rendered.roi, rendered.T_base_ext, 30

        def get_latest_frame(self, max_age_s=None):
            nonlocal last_observation_stamp
            # 校验帧按物理开爪时的真实姿态生成。控制帧复用标称 30 Hz 的曝光。
            if rendered.frame is None or clock.now-rendered.frame[2] >= 1./30.-1e-8:
                q = arm.motor_snapshot()[0][:5]
                blue = released or held_cube(kin, q, machine.controller, slip, 0., 40., clock.now)
                rendered.render(green, blue, kin=kin if released is None else None,
                                q=q, stamp=clock.now)
            if not inject_faults and rendered.frame is not None:
                last_observation_stamp = rendered.frame[2]
            return rendered.frame

    class Vision(_StackVision):
        def __init__(self, cfg, kin, gemini, controller):
            nonlocal machine, vision
            machine = controller
            super().__init__(cfg, kin, gemini, machine, clock=clock.monotonic)
            vision = self

        def observe(self, stamp_q, q):
            nonlocal previous_state, frames, fault_until, fault_phase, retreat_start_z, retreat_climbed
            nonlocal last_observation_stamp
            state = machine.state
            if state != previous_state:
                transitions.append((round(clock.now, 3), state.name, machine.last_transition_reason))
                previous_state = state
            stamp = clock.now
            if inject_faults:
                phase = motion_phase or {State.GUARDED_DESCENT: "descent",
                                         State.RETREAT_HOVER: "retreat_hover"}.get(state)
                # 在开爪反馈越过持物窗口后注入故障，验证已释放时的暂停和恢复。
                if (phase in fault_phases - injected and stamp >= fault_until
                        and (phase != "opening" or released is not None)):
                    injected.add(phase)
                    fault_phase, fault_until = phase, stamp+.09
                    if phase == "retreat_hover":
                        retreat_start_z = kin.forward_tcp(q)[2, 3]
                # 故障注入集中验证执行器。位姿跟随实际 tick，验收仍用合成 RGB-D。
                blue = None if released is not None else held_cube(
                    kin, q, machine.controller, slip, 0., 40., stamp)
                hand = "unknown" if stamp < fault_until else "clear"
                if hand == "unknown" and phase == fault_phase and phase in stream_fault_frames:
                    stream_fault_frames[phase] += 1
                if (phase == "retreat_hover" and hand == "clear" and retreat_start_z is not None
                        and kin.forward_tcp(q)[2, 3] > retreat_start_z + 1.):
                    retreat_climbed = True
                last_observation_stamp = stamp
                return runner._StackFrame(None, stamp, replace(green, timestamp_s=stamp), blue,
                                          hand, q, None, q)
            start = perf_counter()
            frame = super().observe(stamp_q, q)
            vision_times.append((perf_counter()-start)*1000.)
            frames += 1
            last_observation_stamp = None if frame is None else frame.stamp
            return frame

    args = SimpleNamespace(track_only=False, disable_hand_guard=False, show=False,
                           report_json=None, save_overlay=None)
    live = runner._LiveArm(arm, kin.bounds, args)
    failure = None
    code = 1
    capture = Capture()
    with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
          patch.object(runner, "_StackVision", Vision), redirect_stdout(io.StringIO())):
        try:
            code = runner._run_stack(cfg, kin, live, capture, None)
        except (ValueError, RuntimeError) as error:
            failure = str(error)
    home_error = float(np.max(abs(arm.motor_snapshot()[0][:5]-home)))
    returned = machine is not None and machine.state == State.DONE and home_error < .5
    xy = None if released is None else float(np.linalg.norm(
        released.center_xyz_base_mm[:2]-green.center_xyz_base_mm[:2]))
    yaw = None if released is None else abs(wrap_angle_90(actual_blue_yaw-green.yaw_deg))
    if inject_faults:
        blocked.update(phase for phase, count in stream_fault_frames.items() if count >= 2)
        blocked.difference_update(motion_during_fault)
        if injected != fault_phases or blocked != fault_phases or not retreat_climbed or not stall_blocked:
            failure = (f"Guard injection coverage failed. Injected {sorted(injected)}. Blocked {sorted(blocked)}. "
                       f"Retreat climbed after clear depth {retreat_climbed}. "
                       f"Post-guard stall blocked {stall_blocked}. {failure or ''}").rstrip()
        if stall_blocked:
            blocked.add("post_guard_stall")
    if descent_tick_rate_violations or not descent_max_step_ticks:
        failure = f"Guarded descent tick rate violations {descent_tick_rate_violations}, maximum step {descent_max_step_ticks} ticks. {failure or ''}".rstrip()
    good = (failure is None and write_violations == 0 and returned and code == 0 and xy is not None
            and xy <= 1.0 and yaw <= .5 and clock.now < 25.)
    if not good and failure is None:
        failure = f"Production timing, pose or verification failed. Exit code {code}."
    return ScenarioResult(name, bool(good), machine.state.name, write_violations,
                          xy, yaw, machine.place_tilt_deg, machine.hover_tilt_deg, None,
                          sum(state == "RETREAT_HOVER" for _, state, _ in transitions),
                          returned, round(clock.now, 3), frames,
                          round(float(np.median(vision_times)), 3) if vision_times else None,
                          code == 0, transitions, failure, home_error,
                          tuple(sorted(blocked if inject_faults else seen)),
                          descent_max_step_ticks, descent_tick_rate_violations)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", action="append", choices=SCENARIOS)
    parser.add_argument("--output", type=Path, default=DEFAULT_OUTPUT)
    args = parser.parse_args(argv)
    cv2.setNumThreads(1)
    results = []
    for scenario in args.scenario or SCENARIOS:
        try:
            result = asdict(run_scenario(scenario))
        except (ValueError, RuntimeError) as error:
            result = dict(scenario=scenario, passed=False, failure=str(error))
        results.append(result)
        print(json.dumps(result, ensure_ascii=False, allow_nan=False), flush=True)
    args.output.write_text(json.dumps(results, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    return 0 if all(result["passed"] for result in results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
