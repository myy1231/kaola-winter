"""固定绿块的悬停、受保护缓降、放置和撤离。"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum, auto
from itertools import product
from math import isclose

import numpy as np
from scipy.optimize import least_squares

from ..core.kinematics import (
    RETREAT_MAX_RADIUS_MM, RETREAT_RADIUS_MM, SO101Kinematics, retreat_xy_allowed, wrap_angle_90,
)
from ..perception.cube_model_rgbd import CubePoseEstimate, HandStatus, fuse_static_cube_poses
from .pbvs_controller import (
    PAUSE_STILL_DEG, PAUSE_TRIM_MAX_DEG, BlueBottomPose, LookAtBothPBVSController, PBVSCommand,
)

PLACE_TILT_MAX_DEG = 18.
INITIAL_LOCK_TIMEOUT_S = 10.
INITIAL_LOCK_WINDOW_S = 5.
INITIAL_LOCK_JOINT_SPAN_DEG = .5
RETREAT_STALL_S = .5
RETREAT_STABLE_S = .10
RETREAT_STABLE_DEG = .10
RETREAT_STABLE_MM = .30
DESCENT_RESUME_S = .12
DESCENT_RESUME_Z_SPAN_MM = .40
PAUSE_TRIM_DELAY_S = .35
PAUSE_STALL_S = 1.2


def _place_tilt_ok(tilt_deg: float) -> bool:
    """包含 18° 本身，只容忍旋转矩阵转角度时的浮点舍入误差。"""
    return tilt_deg <= PLACE_TILT_MAX_DEG or isclose(
        tilt_deg, PLACE_TILT_MAX_DEG, rel_tol=0., abs_tol=1e-12)


@dataclass
class _PauseStall:
    start: float
    last: float
    axes: np.ndarray
    direction: tuple[int, int]
    initial_error: float


@dataclass(frozen=True)
class _InitialLockSample:
    green: CubePoseEstimate
    q_deg: np.ndarray
    blue: CubePoseEstimate | None


def normalize_hand_status(value: HandStatus | bool | None) -> HandStatus:
    if value is True or value == "intrusion":
        return "intrusion"
    if value is False or value == "clear":
        return "clear"
    return "unknown"


class State(Enum):
    LOCK_GREEN_TARGET = auto()
    TRACK_HOVER = auto()
    GUARDED_DESCENT = auto()
    RELEASE_AND_RETREAT = auto()
    RETREAT_HOVER = auto()
    DONE = auto()
    ABORTED = auto()


class ActionType(Enum):
    STREAM_JOINTS = auto()
    SMOOTH_MOVE = auto()
    EXECUTE_RELEASE = auto()
    HOLD = auto()
    DONE = auto()
    ABORT = auto()


@dataclass(frozen=True)
class StateAction:
    kind: ActionType
    q_deg: np.ndarray | None = None
    via_deg: tuple[np.ndarray, ...] = ()
    retreat_deg: tuple[np.ndarray, ...] = ()
    home_deg: np.ndarray | None = None
    floor_z_mm: float | None = None
    carried: BlueBottomPose | None = None
    reason: str = ""
    command: PBVSCommand | None = None
    path_floors_mm: tuple[float, ...] = ()
    stack_xy_mm: np.ndarray | None = None
    stack_yaw_deg: float | None = None
    extraction_floor_z_mm: float | None = None
    stack_top_z_mm: float | None = None
    retreat_xy_mm: np.ndarray | None = None
    retreat_start_deg: np.ndarray | None = None
    retreat_green_xy_mm: np.ndarray | None = None


class M22StateMachine:
    """锁定平放绿块，借助两块的相对位姿完成叠放。"""

    def __init__(self, cfg: dict, kin: SO101Kinematics, controller: LookAtBothPBVSController, *,
                 track_only: bool = False, disable_hand_guard: bool = False,
                 poll_fn: Callable[[], None] | None = None):
        self.stack = cfg["m22_stack"]
        self.cfg = self.stack["state_machine"]
        self.soft_place = self.stack.get("soft_place", {})
        self.kin = kin
        self.controller = controller
        self.bounds = controller.bounds
        self.home_deg = np.asarray(cfg["home_deg"], dtype=float)
        self.table_z_mm = cfg["geometry"]["table_z_mm"]
        self.nominal_dt = 1. / self.stack["pbvs"]["control_hz"]
        self.track_only = track_only
        self.hand_guard = self.cfg["hand_intrusion_enabled"] and not disable_hand_guard
        self.poll_fn = poll_fn
        ext_T = cfg.get("gemini305", {}).get("calibration", {}).get("T_base_ext")
        self._ext_cam_pos_mm = None if ext_T is None else np.asarray(ext_T, dtype=float)[:3, 3]
        self.state = State.LOCK_GREEN_TARGET
        self.locked_green: CubePoseEstimate | None = None
        self.blue_calibration: dict[str, object] | None = None
        self.hover_tilt_deg: float | None = None
        self.place_tilt_deg: float | None = None
        self.actual_place_cube_tilt_deg: float | None = None
        self.planned_roll_room_deg: float | None = None
        self.place_tilt_warning = False
        self.last_transition_reason = "startup"
        self.last_command: PBVSCommand | None = None
        self._initial_frames: deque[_InitialLockSample] = deque(maxlen=self.stack["green_lock_frames"])
        self._initial_lock_started: float | None = None
        self._initial_lock_reason = "waiting for first observation"
        self._last_hand_stamp = None
        self._target_yaw_deg: float | None = None
        self._start = self._last = self._stable_since = None
        self._blue_lost_since: float | None = None
        self._hand_count = 0
        self._unknown_count = 0
        self._hand_status: HandStatus = "unknown"
        self._hand_active = False
        self._clear_since = None
        self._anchor: CubePoseEstimate | None = None
        self._pending: StateAction | None = None
        self._clearance = self.stack["hover_clearance_mm"]
        self._pause_blue: BlueBottomPose | None = None
        self._pause_stall: _PauseStall | None = None
        self._resume_samples: deque[tuple[float, float, float]] = deque()
        self._retreat_xy = self._retreat_tilt = self._retreat_floor = self._retreat_start_z = None
        self._retreat_carried: BlueBottomPose | None = None
        self._retreat_progress_since: float | None = None
        self._retreat_progress_z: float | None = None
        self._retreat_written = False
        self._retreat_last_xy: np.ndarray | None = None
        self._retreat_stable: deque[tuple[float, np.ndarray, np.ndarray]] = deque()

    def _poll(self) -> None:
        if self.poll_fn is not None:
            self.poll_fn()

    def _transition(self, state: State, reason: str, *, reset_controller: bool = True) -> None:
        self.state = state
        self.last_transition_reason = reason
        self._stable_since = None
        self._blue_lost_since = None
        self._pause_blue = None
        self._pause_stall = None
        self._resume_samples.clear()
        if reset_controller:
            self.controller.reset()
        if state in (State.LOCK_GREEN_TARGET, State.TRACK_HOVER, State.RETREAT_HOVER):
            self.controller.set_yaw_locked(False)
        if state == State.RETREAT_HOVER:
            self._retreat_xy = self._retreat_tilt = self._retreat_floor = self._retreat_start_z = None
            self._retreat_carried = None
            self._retreat_progress_since = self._retreat_progress_z = None
            self._retreat_written = False
            self._retreat_last_xy = None
            self._retreat_stable.clear()

    def _abort(self, reason: str) -> StateAction:
        self._pending = None
        self._transition(State.ABORTED, reason)
        return StateAction(ActionType.ABORT, reason=reason)

    def _issue(self, action: StateAction) -> StateAction:
        self._pending = action
        return action

    def complete_action(self, now_s: float, action: StateAction, success: bool, reason: str = "", *,
                        interrupted: bool = False, released: bool = False) -> None:
        """执行器回报动作结果，开爪中断后停止并保力矩。"""
        if action is not self._pending:
            raise ValueError("Unexpected M2.2 action completion")
        self._pending = None
        self._last = now_s
        retreat_move = action.kind == ActionType.SMOOTH_MOVE and action.retreat_xy_mm is not None
        if retreat_move and (success or interrupted) and not released:
            # 分段执行后同样沿用原轴线，防止后续回抬重复获得横移余量。
            self._retreat_written = True
            self._retreat_progress_since = self._retreat_progress_z = None
            self._retreat_stable.clear()
            self.controller.reset()
            self.last_transition_reason = reason or "Vertical retreat segment completed"
        elif interrupted and not released:
            self._transition(State.RETREAT_HOVER, reason or "Protected move interrupted")
        elif not success:
            self._abort(reason or "Protected move failed")
        elif action.kind == ActionType.EXECUTE_RELEASE:
            self._transition(State.DONE, "Released, retreated and returned home")
        else:
            self._transition(State.TRACK_HOVER, "Transit complete")

    def _fresh(self, now: float, obs: CubePoseEstimate | None, confidence: float,
               *, check_age: bool = True) -> bool:
        if obs is None or obs.confidence < confidence or obs.timestamp_s is None:
            return False
        age = now - obs.timestamp_s
        if age < 0 or (check_age and age > self.cfg["external_max_age_s"]):
            return False
        return self.kin.point_in_workspace(obs.center_xyz_base_mm[:2])

    def fresh_green(self, now: float, obs: CubePoseEstimate | None,
                    *, check_age: bool = True) -> CubePoseEstimate | None:
        height = self.table_z_mm + self.stack["green_expected_height_mm"]
        if (self._fresh(now, obs, self.cfg["min_green_confidence"], check_age=check_age)
                and abs(obs.top_z_mm - height) <= self.stack["green_height_tol_mm"]
                and (self.locked_green is None or not self._height_invalid(obs, self.locked_green))):
            return obs
        return None

    def frame_is_fresh(self, now: float, stamp: float | None) -> bool:
        return stamp is not None and 0. <= now-stamp <= self.cfg["external_max_age_s"]

    def update_hand(self, now: float, hand_status: HandStatus | bool | None, frame_timestamp_s: float | None) -> None:
        """只用不同的 RGB-D 帧计数，低位与 FK 投影阴影内的空间无法判定。"""
        if not self.hand_guard:
            self._last_hand_stamp = frame_timestamp_s
            return
        if not self.frame_is_fresh(now, frame_timestamp_s):
            self._hand_status = "unknown"
            self._clear_since = None
            self._hand_count = 0
            self._unknown_count = 0
            return
        status = normalize_hand_status(hand_status)
        if frame_timestamp_s == self._last_hand_stamp:
            return
        if (self._last_hand_stamp is not None
                and frame_timestamp_s-self._last_hand_stamp > self.cfg["external_max_age_s"]):
            self._clear_since = None
            self._hand_count = self._unknown_count = 0
        self._last_hand_stamp = frame_timestamp_s
        self._hand_status = status
        if status == "intrusion":
            self._hand_count += 1
            self._unknown_count = 0
            self._clear_since = None
            self._hand_active |= self._hand_count >= self.cfg["hand_trigger_frames"]
        elif status == "unknown":
            self._hand_count = 0
            self._unknown_count += 1
            self._clear_since = None
        else:
            self._hand_count = 0
            self._unknown_count = 0
            if self._clear_since is None:
                self._clear_since = now
            if now - self._clear_since >= self.cfg["hand_clear_s"]:
                self._hand_active = False

    def _clear(self, now: float) -> bool:
        return not self.hand_guard or (
            self._hand_status == "clear" and self.frame_is_fresh(now, self._last_hand_stamp)
            and not self._hand_active and self._clear_since is not None
            and now - self._clear_since >= self.cfg["hand_clear_s"])

    def _height_invalid(self, obs: CubePoseEstimate, anchor: CubePoseEstimate) -> bool:
        """只核查净空所依赖的高度。锁定后拟合顶高固定，仍须检查独立实测高度。"""
        limit = self.cfg.get("target_z_abort_mm", max(self.cfg["settle_z_mm"], 4.5))
        return (abs(obs.top_z_mm - anchor.top_z_mm) > limit
                or (obs.measured_top_z_mm is not None
                    and abs(obs.measured_top_z_mm - anchor.top_z_mm) > limit))

    @staticmethod
    def live_blue_geometry(cube: CubePoseEstimate, edge_mm: float) -> tuple[np.ndarray, float, float]:
        """返回图像实测底心、最低角和立方体法向俯角。"""
        rotation = cube.rotation_base_cube
        if rotation is None:
            raise ValueError("Held blue cube requires a measured pose with a normal")
        bottom = cube.bottom_center(edge_mm)
        lowest = bottom[2] - .5*edge_mm*np.sum(abs(rotation[2, :2]))
        tilt = np.rad2deg(np.arccos(np.clip(rotation[2, 2], -1., 1.)))
        return bottom, float(lowest), float(tilt)

    def release_guard_ok(self, now: float, green: CubePoseEstimate | None = None, *,
                         holding_ok: bool, hand_intrusion: HandStatus | bool | None,
                         frame_timestamp_s: float | None) -> bool:
        """下探和开爪前复核持物、锁定锚点及当前手部遮挡；绿块锁定后不再重测。"""
        self.update_hand(now, hand_intrusion, frame_timestamp_s)
        if self.locked_green is None:
            live_green = self.fresh_green(now, green)
            if live_green is None:
                return False
        return (holding_ok and self.frame_is_fresh(now, frame_timestamp_s)
                and self._anchor is not None and self._clear(now)
                and (not self.hand_guard or normalize_hand_status(hand_intrusion) == "clear"))

    def release_pose_ok(self, green: CubePoseEstimate, blue: CubePoseEstimate, *, final: bool = True) -> bool:
        """持续核查下探通道，开爪时额外核查实测法向和拟合残差。"""
        if blue.rotation_base_cube is None:
            return False
        bottom, lowest, tilt = self.live_blue_geometry(blue, self.stack["cube_edge_mm"])
        xy = np.linalg.norm(bottom[:2]-green.center_xyz_base_mm[:2])
        yaw = abs(wrap_angle_90(blue.yaw_deg-green.yaw_deg))
        if not final:
            touchdown_xy = min(self.cfg["descent_max_xy_mm"], 4.0)
            touchdown_yaw = min(self.cfg["descent_max_yaw_deg"], 4.0)
            return (xy <= touchdown_xy and yaw <= touchdown_yaw
                    and lowest >= green.top_z_mm+.4)
        return (xy <= min(self.cfg["verify_max_xy_mm"], self.cfg["settle_xy_mm"]+.5)
                and yaw <= min(self.cfg["verify_max_yaw_deg"], self.cfg["settle_yaw_deg"]+.3)
                and green.top_z_mm+.5 <= lowest <= green.top_z_mm+self.stack["contact_clearance_mm"]+2.
                and blue.tilt_measured and blue.edge_rmse_px <= 2.2
                and blue.surface_residual_median_mm is not None and blue.surface_residual_median_mm <= 1.8
                and _place_tilt_ok(tilt))

    def _settled(self, condition: bool, now: float, duration: float) -> bool:
        if not condition:
            self._stable_since = None
            return False
        if self._stable_since is None:
            self._stable_since = now
        return now - self._stable_since >= duration

    def _plan_step(self, a: np.ndarray, b: np.ndarray, carried: BlueBottomPose | None = None,
                   floor: float | None = None, *, dense_sampling: bool = False) -> None:
        step = float(np.max(abs(b-a)))
        if carried is None:
            self.kin.check_step_safety(a, b, bounds=self.bounds, max_step_deg=step)
        else:
            self.kin.check_carried_cube_clearance(a, b, carried.offset_tool_mm, floor,
                                                 bounds=self.bounds, max_step_deg=step,
                                                 cube_rotation_tool=carried.rotation_tool_cube,
                                                 dense_sampling=dense_sampling)

    def _ik_bottom(self, point: np.ndarray, tilt: float, yaw: float, seed: np.ndarray,
                   blue: BlueBottomPose, *, lowest_z: bool = False,
                   fixed_yaw: bool = False) -> np.ndarray:
        target = np.asarray(point, dtype=float).copy()
        tcp = self.kin.tcp_offset_mm + blue.offset_tool_mm
        tool_yaw = self.controller.tool_yaw_for_cube_yaw(seed, yaw)
        # 由期望底心求 IK，最低底角目标用一次高度修正再解。
        q = self.kin.topdown_ik(target, tilt, tool_yaw, tcp_mm=tcp, bounds=self.bounds,
                                seed=seed, exact_yaw=True, fixed_yaw=fixed_yaw)
        if lowest_z:
            drop = self._drop_at(q, blue)
            target[2] += drop
            tool_yaw2 = self.controller.tool_yaw_for_cube_yaw(q, yaw)
            q = self.kin.topdown_ik(target, tilt, tool_yaw2, tcp_mm=tcp, bounds=self.bounds,
                                    seed=q, exact_yaw=True, fixed_yaw=fixed_yaw)
        return q

    def _bottom_at(self, q: np.ndarray, blue: BlueBottomPose) -> np.ndarray:
        return self.kin.forward_tcp(q, self.kin.tcp_offset_mm + blue.offset_tool_mm)[:3, 3]

    def _drop_at(self, q: np.ndarray, blue: BlueBottomPose) -> float:
        return float(self._bottom_at(q, blue)[2] - self.controller.lowest_bottom_z(q, blue))

    def _pcb_camera_score(self, q_deg: np.ndarray, target_xyz_mm: np.ndarray) -> float:
        """越小越好：让腕部 PCB (+Y_tool) 背离外置 Gemini 305 相机以降低低位遮挡。"""
        if self._ext_cam_pos_mm is None:
            return 0.0
        tool_y = self.kin.forward_tool(q_deg)[:3, 1]
        to_cam = self._ext_cam_pos_mm - target_xyz_mm
        norm = float(np.linalg.norm(to_cam))
        return 0.0 if norm < 1e-6 else float(tool_y @ (to_cam / norm))

    def _preview_descent(self, hover: np.ndarray, place: np.ndarray, green: CubePoseEstimate,
                         blue: BlueBottomPose, hover_tilt: float, place_tilt: float,
                         yaw: float) -> list[np.ndarray]:
        """按缓降控制器的平滑俯角曲线检查名义路径，实际下行仍由 PBVS 闭环控制。"""
        xy, top = green.center_xyz_base_mm[:2], green.top_z_mm
        high, low = self.stack["hover_clearance_mm"], self.stack["pre_release_clearance_mm"]
        points = [hover]
        for mix in (.25, .5, .75):
            self._poll()
            tilt = hover_tilt + mix**2 * (3. - 2. * mix) * (place_tilt - hover_tilt)
            z = top + high + mix * (low - high)
            points.append(self._ik_bottom(np.r_[xy, z], tilt, yaw, points[-1], blue,
                                          lowest_z=True, fixed_yaw=True))
        points.append(place)
        for start, end in zip(points, points[1:]):
            self._plan_step(start, end, blue, top + .5)
        return points

    def _preview_release(self, place: np.ndarray, green: CubePoseEstimate, blue: BlueBottomPose,
                         tilt: float, yaw: float) -> StateAction:
        release = self._plan_release(place, green, blue, place_tilt=tilt, target_yaw=yaw)
        if self.soft_place.get("enabled", False):
            self._poll()
            offset = self.soft_open_goal(release.q_deg, offset=True)
            raised = self.soft_open_goal(offset, offset=False)
            self._plan_step(raised, self.home_deg)
        return release

    def _roll_room(self, poses: list[np.ndarray]) -> float:
        """路径上 F5 距两侧有效限位的最小余量（度）。"""
        low = max(self.bounds[0][4], self.kin.roll_safe_deg[0])
        high = min(self.bounds[1][4], self.kin.roll_safe_deg[1])
        angles = np.asarray(poses)[:, 4]
        return float(min(angles.min() - low, high - angles.max()))

    def _plan_transit(self, q: np.ndarray, green: CubePoseEstimate, blue: BlueBottomPose,
                      *, skip_transit: bool = False) -> StateAction | None:
        """比较通过转运、缓降、释放和撤离检查的完整候选，选定后才更新执行状态。"""
        stack = self.stack
        xy, top = green.center_xyz_base_mm[:2], green.top_z_mm
        pre = np.r_[xy, top + stack["pre_release_clearance_mm"]]
        low, high = self.bounds
        brake = self.controller.cfg["roll_brake_deg"]
        options = []
        min_tilt = np.inf
        last_error = "No reachable placement tilt"
        for tilt in stack["place_tilt_candidates_deg"]:
            for delta in (0., 90., -90., 180.):
                self._poll()
                yaw = green.yaw_deg + delta
                # 回抬后直接恢复 PBVS，不允许切到需要重新高位转腕的等价分支。
                if skip_transit and abs((yaw - blue.yaw_deg + 180.) % 360. - 180.) > 45.:
                    continue
                try:
                    place = self._ik_bottom(pre, tilt, yaw, q, blue, lowest_z=True, fixed_yaw=True)
                    contact = self._ik_bottom(np.r_[xy, top + stack["contact_clearance_mm"]],
                                              tilt, yaw, place, blue, lowest_z=True, fixed_yaw=True)
                except ValueError:
                    continue
                cube_tilt = self._cube_tilt(contact, blue)
                min_tilt = min(min_tilt, cube_tilt)
                if _place_tilt_ok(cube_tilt):
                    # 必经的预放位给出整条路径余量的上界。制动区外不再为余量牺牲落座姿态。
                    upper = min(brake, self._roll_room([place]))
                    options.append((upper, cube_tilt, tilt, yaw, place))
        if not options:
            if np.isfinite(min_tilt):
                raise ValueError(f"Reachable placement exceeds {PLACE_TILT_MAX_DEG:g}° cube normal tilt")
            raise ValueError(last_error)

        candidates = []
        best_score = (-np.inf, -np.inf)
        best_tilt = np.inf
        for upper, _, tilt, yaw, place in sorted(options, key=lambda item: (-item[0], item[1])):
            if upper < best_score[0]:
                break
            try:
                release = self._preview_release(place, green, blue, tilt, yaw)
            except ValueError as exc:
                last_error = str(exc)
                continue
            cube_tilt = self._cube_tilt(release.q_deg, blue)
            # 更安全的对称分支即使法向倾角较大也要检查完整路径。
            if (upper, upper) == best_score and cube_tilt > best_tilt + .5:
                continue
            for h_tilt in stack["hover_tilt_candidates_deg"]:
                self._poll()
                try:
                    hover = self._ik_bottom(np.r_[xy, top + stack["hover_clearance_mm"]],
                                            h_tilt, yaw, place, blue, lowest_z=True, fixed_yaw=True)
                    reached = np.rad2deg(self.controller.signed_tilt_and_jacobian(hover)[0])
                    if abs(reached - h_tilt) > .75:
                        raise ValueError("Hover tilt outside tolerance")
                    descent = self._preview_descent(hover, place, green, blue, h_tilt, tilt, yaw)
                    if skip_transit:
                        self._plan_step(q, hover, blue, top + .5)
                        action = None
                        path = [q, hover]
                    else:
                        action = self._transit_path(q, green, blue, hover, h_tilt, yaw)
                        path = [q, *action.via_deg, hover]
                except ValueError as exc:
                    last_error = str(exc)
                    continue
                servo = [*descent, *release.via_deg, release.q_deg]
                # 初始实测角无法选择。若起升等共用路径决定瓶颈，再单独比较悬停至触地段。
                servo_room = self._roll_room(servo)
                room = min(servo_room, self._roll_room(path[1:]))
                score = (min(room, brake), min(servo_room, brake))
                if score < best_score:
                    continue
                if score > best_score:
                    candidates.clear()
                    best_score = score
                    best_tilt = np.inf
                best_tilt = min(best_tilt, cube_tilt)
                flex = np.asarray(servo)[:, 3]
                flex_room = min(flex.min() - low[3], high[3] - flex.max())
                travel = np.abs(np.diff(path, axis=0)).sum()
                pcb = self._pcb_camera_score(place, pre)
                # 同档近似同倾角时保留 F4 余量、相机视野与行程偏好。
                rank = (flex_room < .1, pcb, travel)
                candidates.append((cube_tilt, rank, tilt, h_tilt, yaw, action, room))
        if not candidates:
            raise ValueError(f"No safe complete stack path: {last_error}")
        selected = min((item for item in candidates if item[0] <= best_tilt + .5),
                       key=lambda item: (item[1], item[0]))
        (self.actual_place_cube_tilt_deg, _, self.place_tilt_deg, self.hover_tilt_deg,
         self._target_yaw_deg, action, self.planned_roll_room_deg) = selected
        self.place_tilt_warning = self.actual_place_cube_tilt_deg > stack["place_tilt_warn_deg"]
        return action

    def _cube_tilt(self, q: np.ndarray, blue: BlueBottomPose) -> float:
        rotation = self.kin.forward_tool(q)[:3, :3] @ blue.rotation_tool_cube
        return float(np.rad2deg(np.arccos(np.clip(rotation[2, 2], -1., 1.))))

    def _transit_path(self, q: np.ndarray, green: CubePoseEstimate, blue: BlueBottomPose,
                      hover: np.ndarray, hover_tilt: float, yaw: float) -> StateAction:
        stack = self.stack
        xy, top = green.center_xyz_base_mm[:2], green.top_z_mm
        floor = top + stack["transit_clearance_mm"]
        start_low = self.controller.lowest_bottom_z(q, blue)
        physical_floor = max(self.kin.clearance_z_mm, top + .5)
        lift_floor = (max(physical_floor, start_low - 3.) if start_low >= physical_floor
                      else max(self.kin.clearance_z_mm, start_low - 1.5))
        transit_floor = max(physical_floor, floor - 5.)
        hover_floor = max(physical_floor, top + stack["hover_clearance_mm"] - 2.0)
        start_yaw = blue.yaw_deg
        yaw_delta = (yaw - start_yaw + 180.0) % 360.0 - 180.0
        # 同一悬停位也可能有多条高位路径。若途中先进入制动区，继续比较其他转运俯角。
        target_room = min(self.controller.cfg["roll_brake_deg"], self._roll_room([hover]))
        best_room = -np.inf
        best_action = None
        for tilt in dict.fromkeys((hover_tilt, *stack["hover_tilt_candidates_deg"])):
            self._poll()
            try:
                transit_z = max(floor + 1.5, start_low + .5)
                rx, ry = blue.xyz_mm[:2]
                raised = self._ik_bottom(np.r_[rx, ry, transit_z], tilt, start_yaw, q,
                                         blue, lowest_z=True, fixed_yaw=True)
                self._plan_step(q, raised, blue, lift_floor, dense_sampling=True)
                path = [raised]
                floors = [lift_floor]
                prev = raised
                segments = max(1, int(np.ceil(np.linalg.norm(xy - [rx, ry]) / 24.)))
                for fraction in np.linspace(0., 1., segments+1)[1:]:
                    self._poll()
                    target_xy = [rx, ry] + fraction * (xy - [rx, ry])
                    target_yaw = start_yaw + fraction * yaw_delta
                    prev_goal = self._ik_bottom(np.r_[target_xy, transit_z], tilt, target_yaw, prev,
                                                blue, lowest_z=True, fixed_yaw=True)
                    self._plan_step(prev, prev_goal, blue, floor, dense_sampling=True)
                    path.append(prev_goal)
                    floors.append(transit_floor)
                    prev = prev_goal
                # 高位横移到达绿块正上方后，开环直降至 PBVS 入口悬停高度 (+32 mm)。
                self._plan_step(prev, hover, blue, hover_floor, dense_sampling=True)
                path.append(hover)
                floors.append(hover_floor)
            except ValueError:
                continue
            room = self._roll_room(path)
            if room > best_room:
                best_room = room
                best_action = StateAction(ActionType.SMOOTH_MOVE, path[-1], tuple(path[:-1]),
                                          floor_z_mm=floor, carried=blue, reason="Carried cube transit",
                                          path_floors_mm=tuple(floors))
            if room >= target_room:
                break
        if best_action is None:
            raise ValueError("No safe transit and hover path")
        return best_action

    def soft_open_goal(self, q: np.ndarray, *, offset: bool) -> np.ndarray:
        """按当前空爪 TCP 直接求下一条指令，先让位，再从实际让位终点抬高 12 mm。"""
        tcp = self.kin.forward_tcp(q)
        target = tcp[:3, 3].copy()
        if offset:
            direction = tcp[:2, 0]
            target[:2] += self.soft_place["retreat_fixed_jaw_offset_mm"] * direction / np.linalg.norm(direction)
        else:
            target[2] += 12.
        # 固定 F5。位置优先，允许腕俯仰在接近限位时随动，避免切换偏航分支。
        def residual(arm: np.ndarray) -> np.ndarray:
            pose = self.kin.forward_tcp(np.r_[arm, q[4]])
            return np.r_[pose[:3, 3] - target, 10. * (pose[:3, 2] - tcp[:3, 2]), .01 * (arm - q[:4])]

        fit = least_squares(residual, q[:4], bounds=tuple(v[:4] for v in self.bounds))
        if not fit.success or np.linalg.norm(fit.fun[:3]) > .5:
            raise ValueError(f"Unreachable open-gripper TCP target {target.tolist()} mm")
        goal = np.r_[fit.x, q[4]]
        self._plan_step(q, goal)
        return goal

    def _plan_release(self, q: np.ndarray, green: CubePoseEstimate, blue: BlueBottomPose, *,
                      place_tilt: float | None = None, target_yaw: float | None = None) -> StateAction:
        """沿锁定 XY 分段竖直触地，释放后先沿固定指背离方向微让位再垂直抽离并回 home。"""
        top = green.top_z_mm
        xy, raw_yaw = green.center_xyz_base_mm[:2], green.yaw_deg
        place_tilt = self.place_tilt_deg if place_tilt is None else place_tilt
        yaw = self._target_yaw_deg if target_yaw is None else target_yaw
        if yaw is None:
            cur_yaw = blue.yaw_deg
            yaw = cur_yaw + wrap_angle_90(raw_yaw - cur_yaw)
        contact_z = top + self.stack["contact_clearance_mm"]
        floor = top + .5
        start_low = self.controller.lowest_bottom_z(q, blue)
        if start_low < contact_z:
            raise ValueError("Blue cube is already below touchdown entry height")
        path = []
        prev = q
        for z in np.linspace(start_low, contact_z, 5)[1:]:
            self._poll()
            target = self._ik_bottom(np.r_[xy, z], place_tilt, yaw, prev, blue,
                                     lowest_z=True, fixed_yaw=True)
            self._plan_step(prev, target, blue, floor)
            path.append(target)
            prev = target
        touchdown = path[-1]
        if not _place_tilt_ok(self._cube_tilt(touchdown, blue)):
            raise ValueError(f"Touchdown exceeds {PLACE_TILT_MAX_DEG:g}° cube normal tilt")
        final_error = np.linalg.norm(self._bottom_at(touchdown, blue)[:2] - xy)
        if final_error > self.cfg["settle_xy_mm"]:
            raise ValueError("Touchdown IK does not preserve XY alignment")
        # 柔顺放置仅在开爪至确认全开期间使用此叠块底线。
        stack_top = top + self.stack["cube_edge_mm"]
        extraction_floor = min(
            stack_top,
            max(self.kin.clearance_z_mm, self.kin.gripper_height_over_stack(touchdown, xy, raw_yaw) - 1.),
        )
        if self.soft_place.get("enabled", False):
            # 柔顺放置只预规划到触地。全开后由执行器按实测位置逐次求目标。
            return StateAction(ActionType.EXECUTE_RELEASE, touchdown, tuple(path[:-1]),
                               home_deg=self.home_deg, floor_z_mm=floor, carried=blue,
                               reason="Soft touchdown and direct lift", stack_xy_mm=xy.copy(),
                               stack_yaw_deg=raw_yaw, extraction_floor_z_mm=extraction_floor)

        retreat_top = stack_top + self.stack["retreat_clearance_mm"]
        opened = self.kin.forward_tcp(touchdown)[:3, 3]
        tool_td = self.kin.forward_tool(touchdown)
        # 固定指位于 +X_tool 侧，向 +X_tool 水平微移 3.5-4.5 mm 可使固定指脱离蓝块侧面避免拉挂。
        x_xy = tool_td[:2, 0]
        x_norm = float(np.linalg.norm(x_xy))
        fixed_away_xy = x_xy / x_norm if x_norm > 1e-6 else np.zeros(2)
        req_offset = float(self.soft_place.get("retreat_fixed_jaw_offset_mm", 4.0))
        offset_lift = float(self.soft_place.get("retreat_offset_lift_mm", 6.0))
        offset_candidates = tuple(dict.fromkeys((req_offset, 2.0, 0.0))) if req_offset > 0.0 else (0.0,)
        tool_yaw_locked = self.kin.tool_yaw_deg(touchdown)
        for retreat_offset in offset_candidates:
            for retreat_tilt in dict.fromkeys((place_tilt, *self.stack["hover_tilt_candidates_deg"],
                                             30., 35., 40.)):
                self._poll()
                retreat = []
                prev = touchdown
                try:
                    # 初始撤离段保持 F5 与放置俯角不变，先沿 +X_tool 让位再垂直抽离。
                    if retreat_offset > 0.0:
                        init_stations = (
                            (opened[:2] + 0.5 * retreat_offset * fixed_away_xy, opened[2] + 0.45 * offset_lift),
                            (opened[:2] + retreat_offset * fixed_away_xy, opened[2] + offset_lift),
                        )
                    else:
                        init_stations = ((opened[:2], opened[2] + 3.0),)
                    for station_xy, station_z in init_stations:
                        self._poll()
                        next_q = self.kin.topdown_ik(
                            np.r_[station_xy, station_z], place_tilt, tool_yaw_locked,
                            bounds=self.bounds, seed=prev, exact_yaw=True, fixed_yaw=True)
                        self.kin.check_empty_retreat_step(
                            prev, next_q, xy, raw_yaw, extraction_floor, bounds=self.bounds,
                            max_step_deg=float(max(abs(next_q-prev))))
                        retreat.append(next_q)
                        prev = next_q
                    retreat_xy = opened[:2] + retreat_offset * fixed_away_xy
                    z_start = opened[2] + (offset_lift if retreat_offset > 0.0 else 3.0)
                    for z in np.linspace(max(z_start + 1.0, opened[2] + 7.0), retreat_top, 11):
                        self._poll()
                        blend = np.clip((z - z_start) / 29., 0., 1.)
                        tilt = place_tilt + blend * (retreat_tilt - place_tilt)
                        next_q = self.kin.topdown_ik(
                            np.r_[retreat_xy, z], tilt, tool_yaw_locked,
                            bounds=self.bounds, seed=prev, exact_yaw=True, fixed_yaw=True)
                        self.kin.check_empty_retreat_step(
                            prev, next_q, xy, raw_yaw, extraction_floor, bounds=self.bounds,
                            max_step_deg=float(max(abs(next_q-prev))))
                        retreat.append(next_q)
                        prev = next_q
                    self.kin.check_empty_retreat_step(
                        prev, self.home_deg, xy, raw_yaw, stack_top, bounds=self.bounds,
                        max_step_deg=float(max(abs(self.home_deg-prev))))
                except ValueError:
                    continue
                return StateAction(ActionType.EXECUTE_RELEASE, touchdown, tuple(path[:-1]), tuple(retreat),
                                   self.home_deg, floor, blue, "Guarded touchdown and retreat",
                                   stack_xy_mm=xy.copy(), stack_yaw_deg=raw_yaw,
                                   extraction_floor_z_mm=extraction_floor, stack_top_z_mm=stack_top)
        raise ValueError("No safe vertical retreat and return-home path")

    def _stream(self, q: np.ndarray, green: CubePoseEstimate, dt: float, z: float, tilt: float,
                floor: float, **kwargs) -> StateAction:
        try:
            self.last_command = self.controller.solve(q, green, z, tilt, dt, update_visual=False,
                                                      min_blue_bottom_z_mm=floor, **kwargs)
        except ValueError as error:
            self.last_command = None
            self.controller.reset()
            return StateAction(ActionType.HOLD, reason=str(error))
        reason = ""
        if kwargs.get("pause_descent"):
            reason = "Descent paused for alignment and settling"
            if kwargs.get("pause_trim_deg"):
                reason += " (shoulder/elbow stall correction)"
        return StateAction(ActionType.STREAM_JOINTS, self.last_command.q_next_deg,
                           floor_z_mm=floor, carried=self.last_command.blue, command=self.last_command,
                           reason=reason)

    def retreat_stream_written(self, now: float) -> None:
        """只给首次成功写入留出完整响应时间。重复写入不能掩盖无进展。"""
        if self.state == State.RETREAT_HOVER and not self._retreat_written:
            self._retreat_written = True
            self._retreat_progress_since = now
            self._retreat_stable.clear()

    def _retreat_settled(self, now: float, q: np.ndarray, xyz: np.ndarray) -> bool:
        samples = self._retreat_stable
        if samples and (now <= samples[-1][0] or now - samples[-1][0] > .15):
            samples.clear()
        samples.append((now, q.copy(), xyz.copy()))
        while len(samples) > 3 and now - samples[1][0] >= RETREAT_STABLE_S:
            samples.popleft()
        return (len(samples) >= 3 and now - samples[0][0] >= RETREAT_STABLE_S
                and np.max(np.ptp([s[1] for s in samples], axis=0)) <= RETREAT_STABLE_DEG
                and np.linalg.norm(np.ptp([s[2] for s in samples], axis=0)) <= RETREAT_STABLE_MM)

    def retreat_start_valid(self, action: StateAction, actual: np.ndarray) -> bool:
        """分段规划后再核对实测。越出原通道必须停止，通道内漂移可冻结后重规划。"""
        xyz = self._bottom_at(actual, action.carried)
        radial = np.linalg.norm(xyz[:2] - action.retreat_xy_mm)
        start = action.retreat_start_deg
        origin = self._bottom_at(start, action.carried)
        if not retreat_xy_allowed(xyz[:2], action.retreat_xy_mm, action.retreat_green_xy_mm, origin[:2]):
            raise RuntimeError(f"Retreat feedback outside vertical channel ({radial:.3f} mm)")
        return (np.max(abs(actual - start)) <= RETREAT_STABLE_DEG
                and np.linalg.norm(xyz - origin) <= RETREAT_STABLE_MM)

    def check_retreat_feedback(self, action: StateAction, actual: np.ndarray) -> None:
        """仅实测更新上一底心。预检、量化候选均不能改写反馈历史。"""
        xy = self._bottom_at(actual, action.carried)[:2]
        if not retreat_xy_allowed(xy, action.retreat_xy_mm, action.retreat_green_xy_mm, self._retreat_last_xy):
            radial = np.linalg.norm(xy - action.retreat_xy_mm)
            raise ValueError(f"Retreat feedback outside vertical channel ({radial:.3f} mm)")
        self._retreat_last_xy = xy.copy()

    def _retreat(self, now: float, q: np.ndarray, green: CubePoseEstimate | None,
                 blue: BlueBottomPose, dt: float) -> StateAction:
        if (not self.frame_is_fresh(now, self._last_hand_stamp)
                or (self.hand_guard and (self._hand_status != "clear" or self._hand_active))):
            self.controller.reset()
            self._retreat_progress_since = None
            self._retreat_stable.clear()
            return StateAction(ActionType.HOLD, reason="Retreat waiting for fresh, clear depth")
        reference = self._anchor or self.locked_green
        if reference is None:
            return self._abort("No reference height for vertical retreat")
        physical_floor = max(self.kin.clearance_z_mm, reference.top_z_mm + .5)
        if self._retreat_xy is None:
            self._retreat_xy = blue.xyz_mm[:2].copy()
            self._retreat_tilt = np.rad2deg(self.controller.signed_tilt_and_jacobian(q)[0])
            self._retreat_start_z = blue.xyz_mm[2]
            self._retreat_carried = blue
            self._retreat_floor = max(physical_floor, self.controller.lowest_bottom_z(q, blue) - 1.)
        xyz = self._bottom_at(q, self._retreat_carried)
        blue = BlueBottomPose(xyz, blue.yaw_deg, self._retreat_carried.offset_tool_mm,
                             self._retreat_carried.rotation_tool_cube)
        current_low = self.controller.lowest_bottom_z(q, blue)
        radial = np.linalg.norm(xyz[:2] - self._retreat_xy)
        green_xy = reference.center_xyz_base_mm[:2]
        if self._retreat_written and not retreat_xy_allowed(
                xyz[:2], self._retreat_xy, green_xy, self._retreat_last_xy):
            return self._abort(f"Retreat feedback outside vertical channel ({radial:.3f} mm)")
        self._retreat_last_xy = xyz[:2].copy()
        if current_low >= physical_floor:
            relaxed_floor = max(physical_floor, current_low - 1.)
            if relaxed_floor < self._retreat_floor:
                self._retreat_floor = relaxed_floor
            # 首次有效回抬写入前，允许沿用原有的高位重力下垂恢复。写入后固定轴线。
            if not self._retreat_written and radial > .5:
                self._retreat_xy = blue.xyz_mm[:2].copy()
                self._retreat_stable.clear()
        z_goal = reference.top_z_mm + self.stack["hover_clearance_mm"] + self._drop_at(q, blue)
        above = blue.xyz_mm[2] >= z_goal - self.cfg["settle_z_mm"]
        if above and self._clear(now) and (self.locked_green is not None or green is not None):
            self._transition(State.LOCK_GREEN_TARGET, "Retreated above target; checking held pose")
            return StateAction(ActionType.HOLD)
        if above:
            return StateAction(ActionType.HOLD, reason="Waiting for clear workspace and fresh target")
        settled = self._retreat_settled(now, q, xyz)
        if (self._retreat_progress_since is None
                or blue.xyz_mm[2] >= self._retreat_progress_z + 1.):
            self._retreat_progress_since = now
            self._retreat_progress_z = blue.xyz_mm[2]
        elif now-self._retreat_progress_since >= RETREAT_STALL_S:
            if not settled:
                self.controller.reset()
                return StateAction(ActionType.HOLD, reason="Waiting for stable feedback before segmented retreat")
            hover_floor = reference.top_z_mm+self.stack["hover_clearance_mm"]
            return self._issue(self._plan_retreat_climb(q, blue, hover_floor, green_xy))
        progress = np.clip((blue.xyz_mm[2]-self._retreat_start_z) /
                           max(z_goal-self._retreat_start_z, 1.), 0., 1.)
        tilt = self._retreat_tilt + progress * (self.hover_tilt_deg-self._retreat_tilt)
        action = self._stream(q, reference, dt, z_goal, tilt, self._retreat_floor,
                              xy_enabled=False, retreat_xy_mm=self._retreat_xy, blue_override=blue)
        if action.kind == ActionType.HOLD:
            return action
        return StateAction(action.kind, action.q_deg, floor_z_mm=action.floor_z_mm, carried=action.carried,
                           command=action.command, retreat_xy_mm=self._retreat_xy.copy(),
                           retreat_green_xy_mm=green_xy.copy())

    def _correcting_climb_ik(self, seed: np.ndarray, blue: BlueBottomPose,
                             xy: np.ndarray, low_z: float) -> np.ndarray:
        """通道外保持腕部角度，以前三轴同时求底心 XY 和最低底角 Z，避免腕部先行反向横移。"""
        def residual(arm: np.ndarray) -> np.ndarray:
            q = np.r_[arm, seed[3:]]
            return np.r_[self._bottom_at(q, blue)[:2] - xy, self.controller.lowest_bottom_z(q, blue) - low_z]

        fit = least_squares(residual, seed[:3], bounds=tuple(v[:3] for v in self.bounds), max_nfev=50)
        if not fit.success or np.linalg.norm(fit.fun) > .05:
            raise ValueError("No fixed-wrist correcting climb within joint limits")
        return np.r_[fit.x, seed[3:]]

    def _plan_retreat_climb(self, q: np.ndarray, blue: BlueBottomPose, goal_low_z: float,
                            green_xy: np.ndarray) -> StateAction:
        """量化流式回抬停滞时，验证分段竖直上升再下发。"""
        start_z = self.controller.lowest_bottom_z(q, blue)
        tcp = self.kin.tcp_offset_mm + blue.offset_tool_mm
        tilt_start = np.rad2deg(self.controller.signed_tilt_and_jacobian(q)[0])
        radius = np.linalg.norm(blue.xyz_mm[:2] - self._retreat_xy)
        correcting = radius > RETREAT_RADIUS_MM
        stations = max(1, int(np.ceil((goal_low_z-start_z)/3.)))
        if correcting:
            # 只使用剩余径向余量，末段保留对中余量，避免经过最近点后又远离绿块。
            delta = green_xy - blue.xyz_mm[:2]
            remaining = max(0., RETREAT_MAX_RADIUS_MM - radius)
            xy_step = delta * min(1., remaining / max(np.linalg.norm(delta), 1e-9)) / (stations + 1)
            profiles = [(None, None)]
        else:
            tilts = dict.fromkeys((self.hover_tilt_deg, *self.stack["hover_tilt_candidates_deg"]))
            profiles = product(tilts, (20., 12., 30.))
        for tilt_end, ramp_mm in profiles:
            path, prev = [], q
            try:
                for index, z in enumerate(np.linspace(start_z, goal_low_z+.25, stations+1)[1:], 1):
                    self._poll()
                    if correcting:
                        xy = blue.xyz_mm[:2] + index * xy_step
                        target = self._correcting_climb_ik(prev, blue, xy, z)
                    else:
                        blend = np.clip((z-start_z)/ramp_mm, 0., 1.)
                        tilt = tilt_start + blend*(tilt_end-tilt_start)
                        target = self._ik_bottom(np.r_[self._retreat_xy, z], tilt, blue.yaw_deg,
                                                 prev, blue, lowest_z=True)
                    self._plan_step(prev, target, blue, self._retreat_floor)
                    self.kin.check_retreat_channel(prev, target, tcp, self._retreat_xy, green_xy)
                    path.append(target)
                    prev = target
            except ValueError:
                continue
            return StateAction(ActionType.SMOOTH_MOVE, path[-1], tuple(path[:-1]),
                               floor_z_mm=self._retreat_floor, carried=blue,
                               reason="Segmented climb after quantized retreat stalled",
                               path_floors_mm=(self._retreat_floor,)*len(path),
                               retreat_xy_mm=self._retreat_xy.copy(), retreat_start_deg=q.copy(),
                               retreat_green_xy_mm=green_xy.copy())
        raise ValueError("No safe segmented climb after quantized retreat stalled")

    def step(self, now_s: float, q_deg: np.ndarray, q_dot_rad_s: np.ndarray,
             green_obs: CubePoseEstimate | None, blue_obs: CubePoseEstimate | None,
             holding_ok: bool, hand_intrusion: HandStatus | bool | None = None, *,
             frame_timestamp_s: float | None = None, blue_q_deg: np.ndarray | None = None) -> StateAction:
        if self.state == State.DONE:
            return StateAction(ActionType.DONE)
        if self.state == State.ABORTED:
            return StateAction(ActionType.ABORT, reason=self.last_transition_reason)
        if not holding_ok:
            return self._abort("Gripper load or holding position lost")
        if self._pending is not None:
            return StateAction(ActionType.HOLD, reason="Awaiting guarded motion")
        if self._start is None:
            self._start = now_s
        if not self.track_only and now_s - self._start > self.cfg["timeout_s"]:
            return self._abort("M2.2 timed out")
        dt = self.nominal_dt if self._last is None else float(
            np.clip(now_s-self._last, self.nominal_dt*.5, self.nominal_dt*2.))
        self._last = now_s
        initial_lock = self.state == State.LOCK_GREEN_TARGET and self.locked_green is None
        # 绿块在 8 帧锁定后写死，不再依赖或消费实时绿块观测。
        # 初始静止校准不因单帧拟合耗时超龄丢弃样本，只保留质量与时间戳单调校验。
        green = None if self.locked_green is not None else self.fresh_green(
            now_s, green_obs, check_age=not initial_lock)
        hand_stamp = frame_timestamp_s
        if hand_stamp is None and blue_obs is not None:
            hand_stamp = blue_obs.timestamp_s
        if hand_stamp is None and green_obs is not None:
            hand_stamp = green_obs.timestamp_s
        self.update_hand(now_s, hand_intrusion, hand_stamp)
        if not self._fresh(now_s, blue_obs, self.cfg["min_blue_confidence"], check_age=not initial_lock):
            blue_obs = None
        q_blue = q_deg if blue_q_deg is None else blue_q_deg
        # 在 observe_blue 之前即按当前净空更新低位锁偏航标志，避免越过阈值首帧仍污染偏航偏置。
        yaw_lock_clear = float(self.stack["pbvs"].get("yaw_lock_clearance_mm", 12.0))
        if self.state == State.GUARDED_DESCENT and self._clearance <= yaw_lock_clear:
            self.controller.set_yaw_locked(True)
        try:
            self.kin.check_step_safety(q_deg, q_deg, bounds=self.bounds)
            if self.state == State.LOCK_GREEN_TARGET and self.locked_green is None:
                return self._initial_lock(now_s, q_deg, q_dot_rad_s, green, blue_obs, q_blue, frame_timestamp_s)
            self.controller.observe_blue(q_blue, blue_obs, dt)
            return self._advance(now_s, q_deg, q_dot_rad_s, green, self.controller.blue_pose(q_deg), dt,
                                 None if blue_obs is None else blue_obs.timestamp_s)
        except (ValueError, np.linalg.LinAlgError) as error:
            return self._abort(str(error))

    def _hold_initial_lock(self, reason: str) -> StateAction:
        self._initial_lock_reason = reason
        return StateAction(ActionType.HOLD, reason=reason)

    def _initial_lock(self, now: float, q: np.ndarray, velocity: np.ndarray, green: CubePoseEstimate | None,
                      blue: CubePoseEstimate | None, q_blue: np.ndarray, frame_stamp: float | None) -> StateAction:
        if self._initial_lock_started is None:
            self._initial_lock_started = now
        if now - self._initial_lock_started >= INITIAL_LOCK_TIMEOUT_S:
            return self._abort(f"Initial green/blue calibration timed out: {self._initial_lock_reason}")
        frames = self._initial_frames
        if not self._clear(now):
            frames.clear()
            return self._hold_initial_lock("Waiting for clear workspace before initial calibration")
        if np.linalg.norm(velocity) >= .12:
            frames.clear()
            return self._hold_initial_lock("Waiting for arm to settle before initial calibration")
        if green is None or (frame_stamp is not None and green.timestamp_s != frame_stamp):
            return self._hold_initial_lock("Waiting for fresh green observation")
        stamp = green.timestamp_s
        while frames and stamp - frames[0].green.timestamp_s > INITIAL_LOCK_WINDOW_S:
            frames.popleft()
        if frames and stamp <= frames[-1].green.timestamp_s:
            return self._hold_initial_lock(self._initial_lock_reason)
        paired_blue = blue if blue is not None and blue.timestamp_s == stamp else None
        sample_q = q_blue if paired_blue is not None else q
        if np.max(np.ptp([f.q_deg for f in frames] + [sample_q, q], axis=0)) > INITIAL_LOCK_JOINT_SPAN_DEG:
            frames.clear()
            return self._hold_initial_lock("Arm moved across the initial calibration window")
        frames.append(_InitialLockSample(green, sample_q.copy(), paired_blue))
        if len(frames) < self.stack["green_lock_frames"]:
            return self._hold_initial_lock("Collecting initial green and blue observations")
        if paired_blue is None:
            return self._hold_initial_lock("Waiting for a paired held blue observation")
        samples = [(f.q_deg, f.blue) for f in frames if f.blue is not None]
        cal = self.controller.calibrate_held_pose(samples)
        if cal is None:
            return self._hold_initial_lock("Waiting for five consistent paired blue 6-DoF observations")

        self.locked_green = fuse_static_cube_poses([f.green for f in frames])
        self.blue_calibration = {**cal, "window_frames": len(frames)}
        frames.clear()
        action = self._plan_transit(q, self.locked_green, self.controller.blue_pose(q))
        if action is not None:
            return self._issue(action)
        self._transition(State.TRACK_HOVER, "Tracking fixed green target")
        return StateAction(ActionType.HOLD)

    def _pause_stall_time(self, q: np.ndarray, stamp: float | None, error: float) -> float:
        """仅在新鲜蓝块帧上累计同向双轴饱和、反馈不动且横偏未改善的时间。"""
        direction = self.controller.pause_saturation(q)
        if stamp is None or 0 in direction:
            self._pause_stall = None
            return 0.
        window = self._pause_stall
        if (window is not None and direction == window.direction and 0. <= stamp - window.last <= .15
                and np.max(abs(q[1:3] - window.axes)) <= PAUSE_STILL_DEG and error > window.initial_error - .5):
            window.last = stamp
            return stamp - window.start
        self._pause_stall = _PauseStall(stamp, stamp, q[1:3].copy(), direction, error)
        return 0.

    def _resume_ready(self, now: float, stamp: float | None, z: float, aligned: bool) -> bool:
        """只用不同曝光的连续反馈确认底心停稳，不把视觉偏移更新计作升降。"""
        samples = self._resume_samples
        if not aligned or stamp is None:
            samples.clear()
            return False
        if samples and (stamp < samples[-1][1] or now - samples[-1][0] > .15):
            samples.clear()
        if samples and stamp == samples[-1][1]:
            return False
        samples.append((now, stamp, z))
        while len(samples) > 3 and now - samples[1][0] >= DESCENT_RESUME_S:
            samples.popleft()
        return (len(samples) >= 3 and now - samples[0][0] >= DESCENT_RESUME_S
                and np.ptp([s[2] for s in samples]) <= DESCENT_RESUME_Z_SPAN_MM)

    def _advance(self, now: float, q: np.ndarray, velocity: np.ndarray,
                 green: CubePoseEstimate | None, blue: BlueBottomPose, dt: float,
                 blue_stamp: float | None) -> StateAction:
        cfg, stack = self.cfg, self.stack
        hover = stack["hover_clearance_mm"]
        visual_blue = self.controller.visual_available
        clear = self._clear(now)
        if self.state == State.RETREAT_HOVER:
            return self._retreat(now, q, green, blue, dt)
        if self.state == State.LOCK_GREEN_TARGET:
            if not clear or not visual_blue:
                return StateAction(ActionType.HOLD, reason="Waiting for held blue and clear workspace")
            action = self._plan_transit(q, self.locked_green, blue, skip_transit=True)
            if action is not None:
                return self._issue(action)
            self._transition(State.TRACK_HOVER, "Tracking fixed green target")
            return StateAction(ActionType.HOLD)
        if self.state == State.TRACK_HOVER and (not clear or not visual_blue):
            self._stable_since = None
            self.controller.reset()
            return StateAction(ActionType.HOLD, reason="Waiting at hover for fresh vision and clear workspace")

        target = self.locked_green if self.state == State.TRACK_HOVER else self._anchor
        top = target.top_z_mm
        dz_corner = self._drop_at(q, blue)
        xy_error = float(np.linalg.norm(target.center_xyz_base_mm[:2] - blue.xyz_mm[:2]))
        yaw_error = abs(wrap_angle_90(blue.yaw_deg - target.yaw_deg))
        floor = max(self.table_z_mm, top + .5)
        aligned = (xy_error <= cfg["settle_xy_mm"] and yaw_error <= cfg["settle_yaw_deg"]
                   and np.linalg.norm(velocity) < .12)
        if self.state == State.TRACK_HOVER:
            self.controller.set_yaw_locked(False)
            hover_xy_tol = float(cfg.get("hover_align_xy_mm", max(cfg["settle_xy_mm"], 2.5)))
            hover_yaw_tol = float(cfg.get("hover_align_yaw_deg", max(cfg["settle_yaw_deg"], 2.5)))
            hover_z_tol = max(cfg["settle_z_mm"], 3.0)
            hover_aligned = (xy_error <= hover_xy_tol and yaw_error <= hover_yaw_tol
                             and np.linalg.norm(velocity) < .12)
            z_goal = top + hover + dz_corner
            if self._settled(not self.track_only and hover_aligned
                             and abs(z_goal-blue.xyz_mm[2]) <= hover_z_tol,
                             now, cfg["settle_s"]):
                self._anchor = target
                self._clearance = hover
                # 悬停到受保护缓降为连续流式切换，保留累积参考以避免重力保持前馈阶跃或回落。
                self._transition(State.GUARDED_DESCENT, "Static target and relative pose settled",
                                 reset_controller=False)
            return self._stream(q, target, dt, z_goal, self.hover_tilt_deg, floor,
                                descent=self.state == State.GUARDED_DESCENT)
        if self.hand_guard and self._hand_status == "unknown":
            self._pause_stall = None
            self._stable_since = None
            self._resume_samples.clear()
            self.controller.reset()
            return StateAction(ActionType.HOLD, reason="Depth visibility unknown during descent")
        yaw_lock_clear = float(self.stack["pbvs"].get("yaw_lock_clearance_mm", 18.0))
        if self._clearance <= yaw_lock_clear:
            self.controller.set_yaw_locked(True)
        violation = None
        if self._hand_active:
            violation = "Hand intrusion during descent"
        elif not visual_blue:
            self._pause_stall = None
            if self._blue_lost_since is None:
                self._blue_lost_since = now
            grace = float(cfg.get("descent_lost_grace_s", 0.25))
            if now - self._blue_lost_since <= grace:
                self._stable_since = None
                self._resume_samples.clear()
                self.controller.reset()
                return StateAction(ActionType.HOLD, reason="Waiting for transient blue dropout during descent")
            violation = "Held blue target lost during descent"
        else:
            self._blue_lost_since = None
            if xy_error > cfg["descent_max_xy_mm"] or yaw_error > cfg["descent_max_yaw_deg"]:
                violation = "Relative alignment exceeded descent guard"
        if violation is not None:
            self._transition(State.RETREAT_HOVER, violation)
            return self._retreat(now, q, green, blue, dt)
        pre = stack["pre_release_clearance_mm"]
        speed = cfg["descent_speed_mm_s"]
        pause_xy = float(cfg.get("funnel_pause_xy_mm", max(cfg["settle_xy_mm"], 3.0)))
        pause_yaw = float(cfg.get("funnel_pause_yaw_deg", max(cfg["settle_yaw_deg"], 3.0)))
        funnel_ok = xy_error <= pause_xy and yaw_error <= pause_yaw
        if xy_error <= pause_xy or not clear:
            self._pause_stall = None
        if not clear:
            self._stable_since = None
            self._resume_samples.clear()
            self.controller.reset()
            return StateAction(ActionType.HOLD, reason="Depth guard awaiting clear dwell")
        if not funnel_ok and self._pause_blue is None:
            self._pause_blue = blue
        if self._pause_blue is not None:
            self._stable_since = None
            fixed_z = self._bottom_at(q, self._pause_blue)[2]
            ready = funnel_ok and np.linalg.norm(velocity) < .12 and self.controller.reference_caught_up(q)
            if not self._resume_ready(now, blue_stamp, fixed_z, ready):
                stalled = self._pause_stall_time(q, blue_stamp, xy_error) if xy_error > pause_xy else 0.
                if stalled >= PAUSE_STALL_S:
                    self._transition(State.RETREAT_HOVER, "Shoulder/elbow stalled during descent alignment")
                    return self._retreat(now, q, green, blue, dt)
                trim = 0.
                if stalled > PAUSE_TRIM_DELAY_S and self.controller.pause_saturation(q) == (-1, 1):
                    # 起步约三格，避免肩轴单独走一格后就撤回尚未克服静摩擦的肘轴修正。
                    trim = min(PAUSE_TRIM_MAX_DEG, .26 + .5 * (stalled - PAUSE_TRIM_DELAY_S))
                # 锁住进入暂停时的 FK 高度，抵消下沉；继续用最新视觉修正 XY 和偏航。
                hold_z = blue.xyz_mm[2] + max(0., self._pause_blue.xyz_mm[2] - fixed_z)
                hold_tilt = np.rad2deg(self.controller.signed_tilt_and_jacobian(q)[0])
                return self._stream(q, target, dt, hold_z, hold_tilt, floor, descent=True, pause_descent=True,
                                    pause_trim_deg=trim)
            # 恢复时从实测最低底角接续，避免追赶暂停前的低目标。
            self._clearance = float(np.clip(blue.xyz_mm[2] - dz_corner - top, pre, hover))
            self._pause_blue = None
            self._resume_samples.clear()
        self._clearance = max(pre, self._clearance - speed * dt)
        mix = float(np.clip((hover - self._clearance) / max(1.0, hover - pre), 0., 1.))
        smooth = mix**2 * (3. - 2. * mix)
        tilt = self.hover_tilt_deg + smooth * (self.place_tilt_deg - self.hover_tilt_deg)
        z_goal = top + self._clearance + dz_corner
        if self._settled(clear and self._clearance <= pre and aligned
                         and abs(z_goal-blue.xyz_mm[2]) <= cfg["settle_z_mm"], now, cfg["final_settle_s"]):
            action = self._plan_release(q, target, blue)
            self._transition(State.RELEASE_AND_RETREAT, "Pre-release pose settled")
            return self._issue(action)
        feedforward = 0. if self._clearance <= pre else -min(
            speed, self.controller.cfg["k_z"] * max(0., blue.xyz_mm[2] - (top + pre + dz_corner)))
        return self._stream(q, target, dt, z_goal, tilt, floor, descent=True,
                            v_z_ff_m_s=.001*feedforward)
