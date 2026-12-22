"""固定绿块的悬停、受保护缓降、放置和撤离。"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum, auto

import numpy as np

from ..core.kinematics import SO101Kinematics, wrap_angle_90
from ..perception.cube_model_rgbd import CubePoseEstimate, HandStatus, fuse_static_cube_poses
from .pbvs_controller import BlueBottomPose, LookAtBothPBVSController, PBVSCommand

PLACE_TILT_MAX_DEG = 8.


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


class M22StateMachine:
    """锁定平放绿块，借助两块的相对位姿完成叠放。"""

    def __init__(self, cfg: dict, kin: SO101Kinematics, controller: LookAtBothPBVSController, *,
                 track_only: bool = False, disable_hand_guard: bool = False,
                 poll_fn: Callable[[], None] | None = None):
        self.stack = cfg["m22_stack"]
        self.cfg = self.stack["state_machine"]
        self.kin = kin
        self.controller = controller
        self.bounds = controller.bounds
        self.home_deg = np.asarray(cfg["home_deg"], dtype=float)
        self.table_z_mm = cfg["geometry"]["table_z_mm"]
        self.nominal_dt = 1. / self.stack["pbvs"]["control_hz"]
        self.track_only = track_only
        self.hand_guard = self.cfg["hand_intrusion_enabled"] and not disable_hand_guard
        self.poll_fn = poll_fn
        self.state = State.LOCK_GREEN_TARGET
        self.locked_green: CubePoseEstimate | None = None
        self.hover_tilt_deg: float | None = None
        self.place_tilt_deg: float | None = None
        self.actual_place_cube_tilt_deg: float | None = None
        self.place_tilt_warning = False
        self.last_transition_reason = "startup"
        self.last_command: PBVSCommand | None = None
        self._green_frames = deque(maxlen=self.stack["green_lock_frames"])
        self._last_green_stamp = self._last_hand_stamp = None
        self._start = self._last = self._stable_since = None
        self._hand_count = 0
        self._unknown_count = 0
        self._hand_status: HandStatus = "unknown"
        self._hand_active = False
        self._clear_since = None
        self._anchor: CubePoseEstimate | None = None
        self._pending: StateAction | None = None
        self._clearance = self.stack["hover_clearance_mm"]
        self._retreat_xy = self._retreat_tilt = self._retreat_floor = self._retreat_start_z = None
        self._retreat_carried: BlueBottomPose | None = None
        self._retreat_progress_since: float | None = None
        self._retreat_progress_z: float | None = None

    def _poll(self) -> None:
        if self.poll_fn is not None:
            self.poll_fn()

    def _transition(self, state: State, reason: str, *, reset_controller: bool = True) -> None:
        self.state = state
        self.last_transition_reason = reason
        self._stable_since = None
        if reset_controller:
            self.controller.reset()
        if state == State.RETREAT_HOVER:
            self._retreat_xy = self._retreat_tilt = self._retreat_floor = self._retreat_start_z = None
            self._retreat_carried = None
            self._retreat_progress_since = self._retreat_progress_z = None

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
            self._retreat_progress_since = self._retreat_progress_z = None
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

    def _fresh(self, now: float, obs: CubePoseEstimate | None, confidence: float) -> bool:
        return (obs is not None and obs.confidence >= confidence
                and obs.timestamp_s is not None and 0 <= now - obs.timestamp_s <= self.cfg["external_max_age_s"]
                and self.kin.point_in_workspace(obs.center_xyz_base_mm[:2]))

    def fresh_green(self, now: float, obs: CubePoseEstimate | None) -> CubePoseEstimate | None:
        height = self.table_z_mm + self.stack["green_expected_height_mm"]
        if (self._fresh(now, obs, self.cfg["min_green_confidence"])
                and abs(obs.top_z_mm - height) <= self.stack["green_height_tol_mm"]):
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

    def _shifted(self, obs: CubePoseEstimate | None, anchor: CubePoseEstimate) -> bool:
        z_abort = float(self.cfg.get(
            "target_z_abort_mm",
            max(self.cfg["settle_z_mm"], self.cfg["target_shift_abort_mm"]),
        ))
        return (obs is None
                or np.linalg.norm(obs.center_xyz_base_mm[:2] - anchor.center_xyz_base_mm[:2])
                > self.cfg["target_shift_abort_mm"]
                or abs(wrap_angle_90(obs.yaw_deg - anchor.yaw_deg)) > self.cfg["target_yaw_abort_deg"]
                or abs(obs.top_z_mm - anchor.top_z_mm) > z_abort
                or (obs.measured_top_z_mm is not None
                    and abs(obs.measured_top_z_mm - anchor.top_z_mm) > z_abort))

    def _drifted(self, obs: CubePoseEstimate, anchor: CubePoseEstimate) -> bool:
        return (np.linalg.norm(obs.center_xyz_base_mm[:2]-anchor.center_xyz_base_mm[:2])
                > self.cfg["settle_xy_mm"]
                or abs(wrap_angle_90(obs.yaw_deg-anchor.yaw_deg)) > self.cfg["settle_yaw_deg"])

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

    def release_guard_ok(self, now: float, green: CubePoseEstimate | None, *,
                         holding_ok: bool, hand_intrusion: HandStatus | bool | None,
                         frame_timestamp_s: float | None) -> bool:
        """下探和开爪前逐步复核持物、静止绿块及当前手部遮挡。"""
        self.update_hand(now, hand_intrusion, frame_timestamp_s)
        live_green = self.fresh_green(now, green)
        return (holding_ok and self.frame_is_fresh(now, frame_timestamp_s)
                and self._anchor is not None and self._clear(now)
                and (not self.hand_guard or normalize_hand_status(hand_intrusion) == "clear")
                and not self._shifted(live_green, self._anchor)
                and not self._drifted(live_green, self._anchor))

    def release_pose_ok(self, green: CubePoseEstimate, blue: CubePoseEstimate, *, final: bool = True) -> bool:
        """持续核查下探通道，开爪时额外核查实测法向和拟合残差。"""
        if blue.rotation_base_cube is None:
            return False
        bottom, lowest, tilt = self.live_blue_geometry(blue, self.stack["cube_edge_mm"])
        xy = np.linalg.norm(bottom[:2]-green.center_xyz_base_mm[:2])
        yaw = abs(wrap_angle_90(blue.yaw_deg-green.yaw_deg))
        if not final:
            return (xy <= self.cfg["descent_max_xy_mm"] and yaw <= self.cfg["descent_max_yaw_deg"]
                    and lowest >= green.top_z_mm+.4)
        return (xy <= min(self.cfg["verify_max_xy_mm"], self.cfg["settle_xy_mm"]+.5)
                and yaw <= min(self.cfg["verify_max_yaw_deg"], self.cfg["settle_yaw_deg"]+.3)
                and green.top_z_mm+.5 <= lowest <= green.top_z_mm+self.stack["contact_clearance_mm"]+2.
                and blue.tilt_measured and blue.edge_rmse_px <= 2.2
                and blue.surface_residual_median_mm is not None and blue.surface_residual_median_mm <= 1.8
                and tilt <= PLACE_TILT_MAX_DEG)

    def _settled(self, condition: bool, now: float, duration: float) -> bool:
        if not condition:
            self._stable_since = None
            return False
        if self._stable_since is None:
            self._stable_since = now
        return now - self._stable_since >= duration

    def _plan_step(self, a: np.ndarray, b: np.ndarray, carried: BlueBottomPose | None = None,
                   floor: float | None = None) -> None:
        step = float(np.max(abs(b-a)))
        if carried is None:
            self.kin.check_step_safety(a, b, bounds=self.bounds, max_step_deg=step)
        else:
            self.kin.check_carried_cube_clearance(a, b, carried.offset_tool_mm, floor,
                                                 bounds=self.bounds, max_step_deg=step,
                                                 cube_rotation_tool=carried.rotation_tool_cube)

    def _ik_bottom(self, point: np.ndarray, tilt: float, yaw: float, seed: np.ndarray,
                   blue: BlueBottomPose, *, lowest_z: bool = False) -> np.ndarray:
        target = np.asarray(point, dtype=float).copy()
        tcp = self.kin.tcp_offset_mm + blue.offset_tool_mm
        tool_yaw = yaw - self.controller.yaw_offset_deg
        # 由期望底心求 IK，最低底角目标用一次高度修正再解。
        q = self.kin.topdown_ik(target, tilt, tool_yaw, tcp_mm=tcp, bounds=self.bounds,
                                seed=seed, exact_yaw=True)
        if lowest_z:
            drop = self._drop_at(q, blue)
            target[2] += drop
            q = self.kin.topdown_ik(target, tilt, tool_yaw, tcp_mm=tcp, bounds=self.bounds,
                                    seed=q, exact_yaw=True)
        return q

    def _bottom_at(self, q: np.ndarray, blue: BlueBottomPose) -> np.ndarray:
        return self.kin.forward_tcp(q, self.kin.tcp_offset_mm + blue.offset_tool_mm)[:3, 3]

    def _drop_at(self, q: np.ndarray, blue: BlueBottomPose) -> float:
        return float(self._bottom_at(q, blue)[2] - self.controller.lowest_bottom_z(q, blue))

    def _plan_transit(self, q: np.ndarray, green: CubePoseEstimate, blue: BlueBottomPose,
                      *, skip_transit: bool = False) -> StateAction | None:
        """先找可达放置、悬停俯角，再规划先升后平移的持物轨迹。"""
        stack = self.stack
        xy, top, yaw = green.center_xyz_base_mm[:2], green.top_z_mm, green.yaw_deg
        placements = []
        for tilt in stack["place_tilt_candidates_deg"]:
            self._poll()
            try:
                place = self._ik_bottom(np.r_[xy, top + stack["pre_release_clearance_mm"]],
                                        tilt, yaw, q, blue, lowest_z=True)
                contact = self._ik_bottom(np.r_[xy, top + stack["contact_clearance_mm"]],
                                          tilt, yaw, place, blue, lowest_z=True)
            except ValueError:
                continue
            R = self.kin.forward_tool(contact)[:3, :3] @ blue.rotation_tool_cube
            cube_tilt = float(np.rad2deg(np.arccos(np.clip(R[2, 2], -1., 1.))))
            placements.append((round(cube_tilt, 6), tilt))
        if not placements:
            raise ValueError("No reachable placement tilt")
        self.actual_place_cube_tilt_deg, self.place_tilt_deg = min(placements)
        self.place_tilt_warning = self.actual_place_cube_tilt_deg > stack["place_tilt_warn_deg"]
        if self.actual_place_cube_tilt_deg > PLACE_TILT_MAX_DEG:
            raise ValueError(f"Reachable placement exceeds {PLACE_TILT_MAX_DEG:g}° cube normal tilt")
        floor = top + stack["transit_clearance_mm"]
        start_low = self.controller.lowest_bottom_z(q, blue)
        for tilt in stack["hover_tilt_candidates_deg"]:
            self._poll()
            try:
                hover = self._ik_bottom(np.r_[xy, top + stack["hover_clearance_mm"]],
                                        tilt, yaw, q, blue, lowest_z=True)
                reached_tilt = np.rad2deg(self.controller.signed_tilt_and_jacobian(hover)[0])
                if abs(reached_tilt-tilt) > .75:
                    continue
            except ValueError:
                continue
            self.hover_tilt_deg = tilt
            break
        else:
            raise ValueError("No reachable hover tilt")
        if skip_transit:
            return None
        physical_floor = max(self.kin.clearance_z_mm, top + .5)
        lift_floor = (max(physical_floor, start_low - 3.) if start_low >= physical_floor
                      else max(self.kin.clearance_z_mm, start_low - 1.5))
        transit_floor = max(physical_floor, floor - 5.)
        for tilt in stack["hover_tilt_candidates_deg"]:
            self._poll()
            try:
                transit_z = max(floor + 1.5, start_low + .5)
                rx, ry = blue.xyz_mm[:2]
                raised = self._ik_bottom(np.r_[rx, ry, transit_z], tilt, blue.yaw_deg, q,
                                         blue, lowest_z=True)
                self._plan_step(q, raised, blue, lift_floor)
                path = [raised]
                floors = [lift_floor]
                prev = raised
                segments = max(1, int(np.ceil(np.linalg.norm(xy - [rx, ry]) / 24.)))
                for fraction in np.linspace(0., 1., segments+1)[1:]:
                    self._poll()
                    target_xy = [rx, ry] + fraction * (xy - [rx, ry])
                    target_yaw = blue.yaw_deg + fraction * wrap_angle_90(yaw - blue.yaw_deg)
                    prev_goal = self._ik_bottom(np.r_[target_xy, transit_z], tilt, target_yaw, prev,
                                                blue, lowest_z=True)
                    self._plan_step(prev, prev_goal, blue, floor)
                    path.append(prev_goal)
                    floors.append(transit_floor)
                    prev = prev_goal
                # 悬停 IK 同时作为缓慢 PBVS 降至悬停的可达性检查。
                self._plan_step(prev, hover, blue, top + stack["hover_clearance_mm"] - 1.5)
            except ValueError:
                continue
            return StateAction(ActionType.SMOOTH_MOVE, path[-1], tuple(path[:-1]),
                               floor_z_mm=floor, carried=blue, reason="Carried cube transit",
                               path_floors_mm=tuple(floors))
        raise ValueError("No safe transit and hover path")

    def _plan_release(self, q: np.ndarray, green: CubePoseEstimate, blue: BlueBottomPose) -> StateAction:
        """沿锁定 XY 分段触地，再沿原通道上升并回 home。"""
        top = green.top_z_mm
        xy, yaw = green.center_xyz_base_mm[:2], green.yaw_deg
        contact_z = top + self.stack["contact_clearance_mm"]
        floor = top + .5
        start_low = self.controller.lowest_bottom_z(q, blue)
        if start_low < contact_z:
            raise ValueError("Blue cube is already below touchdown entry height")
        path = []
        prev = q
        for z in np.linspace(start_low, contact_z, 5)[1:]:
            self._poll()
            target = self._ik_bottom(np.r_[xy, z], self.place_tilt_deg, yaw, prev, blue, lowest_z=True)
            self._plan_step(prev, target, blue, floor)
            path.append(target)
            prev = target
        touchdown = path[-1]
        R = self.kin.forward_tool(touchdown)[:3, :3] @ blue.rotation_tool_cube
        if np.rad2deg(np.arccos(np.clip(R[2, 2], -1., 1.))) > PLACE_TILT_MAX_DEG:
            raise ValueError(f"Touchdown exceeds {PLACE_TILT_MAX_DEG:g}° cube normal tilt")
        # 开爪后按空爪 TCP 撤离，直到越过叠放顶面才允许回 home。
        stack_top = top + self.stack["cube_edge_mm"]
        retreat_top = stack_top + self.stack["retreat_clearance_mm"]
        final_error = np.linalg.norm(self._bottom_at(touchdown, blue)[:2] - xy)
        if final_error > self.cfg["settle_xy_mm"]:
            raise ValueError("Touchdown IK does not preserve XY alignment")
        opened = self.kin.forward_tcp(touchdown)[:3, 3]
        extraction_floor = min(
            stack_top,
            max(self.kin.clearance_z_mm, self.kin.gripper_height_over_stack(touchdown, xy, yaw) - 1.),
        )
        for retreat_tilt in dict.fromkeys((self.place_tilt_deg, *self.stack["hover_tilt_candidates_deg"],
                                         30., 35., 40.)):
            self._poll()
            retreat = []
            prev = touchdown
            try:
                for z in np.r_[opened[2] + 3., np.linspace(opened[2]+7., retreat_top, 12)]:
                    self._poll()
                    blend = np.clip((z-opened[2]-3.)/29., 0., 1.)
                    tilt = self.place_tilt_deg + blend * (retreat_tilt-self.place_tilt_deg)
                    next_q = self.kin.topdown_ik(
                        np.r_[opened[:2], z], tilt, yaw-self.controller.yaw_offset_deg,
                        bounds=self.bounds, seed=prev, exact_yaw=True)
                    self.kin.check_empty_retreat_step(
                        prev, next_q, xy, yaw, extraction_floor, bounds=self.bounds,
                        max_step_deg=float(max(abs(next_q-prev))))
                    retreat.append(next_q)
                    prev = next_q
                self.kin.check_empty_retreat_step(
                    prev, self.home_deg, xy, yaw, stack_top, bounds=self.bounds,
                    max_step_deg=float(max(abs(self.home_deg-prev))))
            except ValueError:
                continue
            return StateAction(ActionType.EXECUTE_RELEASE, touchdown, tuple(path[:-1]), tuple(retreat),
                               self.home_deg, floor, blue, "Guarded touchdown and retreat",
                               stack_xy_mm=xy.copy(), stack_yaw_deg=yaw,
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
        return StateAction(ActionType.STREAM_JOINTS, self.last_command.q_next_deg,
                           floor_z_mm=floor, carried=self.last_command.blue, command=self.last_command)

    def _retreat(self, now: float, q: np.ndarray, green: CubePoseEstimate | None,
                 blue: BlueBottomPose, dt: float) -> StateAction:
        if (not self.frame_is_fresh(now, self._last_hand_stamp)
                or (self.hand_guard and (self._hand_status != "clear" or self._hand_active))):
            self.controller.reset()
            self._retreat_progress_since = None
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
        if current_low >= physical_floor:
            relaxed_floor = max(physical_floor, current_low - 1.)
            if relaxed_floor < self._retreat_floor:
                self._retreat_floor = relaxed_floor
            if np.linalg.norm(blue.xyz_mm[:2] - self._retreat_xy) > .5:
                self._retreat_xy = blue.xyz_mm[:2].copy()
        z_goal = reference.top_z_mm + self.stack["hover_clearance_mm"] + self._drop_at(q, blue)
        above = blue.xyz_mm[2] >= z_goal - self.cfg["settle_z_mm"]
        if above and self._clear(now) and green is not None:
            self._green_frames.clear()
            self._last_green_stamp = None
            self._transition(State.LOCK_GREEN_TARGET, "Retreated above target; reacquiring green lock")
            return StateAction(ActionType.HOLD)
        if above:
            return StateAction(ActionType.HOLD, reason="Waiting for clear workspace and fresh target")
        if (self._retreat_progress_since is None
                or blue.xyz_mm[2] >= self._retreat_progress_z + 1.):
            self._retreat_progress_since = now
            self._retreat_progress_z = blue.xyz_mm[2]
        elif now-self._retreat_progress_since >= .5:
            hover_floor = reference.top_z_mm+self.stack["hover_clearance_mm"]
            return self._issue(self._plan_retreat_climb(q, blue, hover_floor))
        progress = np.clip((blue.xyz_mm[2]-self._retreat_start_z) /
                           max(z_goal-self._retreat_start_z, 1.), 0., 1.)
        tilt = self._retreat_tilt + progress * (self.hover_tilt_deg-self._retreat_tilt)
        action = self._stream(q, reference, dt, z_goal, tilt, self._retreat_floor,
                              xy_enabled=False, retreat_xy_mm=self._retreat_xy, blue_override=blue)
        if action.kind == ActionType.HOLD:
            return action
        return StateAction(action.kind, action.q_deg, floor_z_mm=action.floor_z_mm, carried=action.carried,
                           command=action.command, retreat_xy_mm=self._retreat_xy.copy())

    def _plan_retreat_climb(self, q: np.ndarray, blue: BlueBottomPose, goal_low_z: float) -> StateAction:
        """量化流式回抬停滞时，验证分段竖直上升再下发。"""
        start_z = self.controller.lowest_bottom_z(q, blue)
        tcp = self.kin.tcp_offset_mm + blue.offset_tool_mm
        tilt_start = np.rad2deg(self.controller.signed_tilt_and_jacobian(q)[0])
        stations = max(1, int(np.ceil((goal_low_z-start_z)/3.)))
        for tilt_end in dict.fromkeys((self.hover_tilt_deg, *self.stack["hover_tilt_candidates_deg"])):
            for ramp_mm in (20., 12., 30.):
                path, prev = [], q
                try:
                    for z in np.linspace(start_z, goal_low_z+.25, stations+1)[1:]:
                        self._poll()
                        blend = np.clip((z-start_z)/ramp_mm, 0., 1.)
                        tilt = tilt_start + blend*(tilt_end-tilt_start)
                        target = self._ik_bottom(np.r_[self._retreat_xy, z], tilt, blue.yaw_deg,
                                                 prev, blue, lowest_z=True)
                        self._plan_step(prev, target, blue, self._retreat_floor)
                        self.kin.check_retreat_channel(prev, target, tcp, self._retreat_xy)
                        path.append(target)
                        prev = target
                except ValueError:
                    continue
                return StateAction(ActionType.SMOOTH_MOVE, path[-1], tuple(path[:-1]),
                                   floor_z_mm=self._retreat_floor, carried=blue,
                                   reason="Segmented climb after quantized retreat stalled",
                                   path_floors_mm=(self._retreat_floor,)*len(path),
                                   retreat_xy_mm=self._retreat_xy.copy())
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
        green = self.fresh_green(now_s, green_obs)
        hand_stamp = frame_timestamp_s
        if hand_stamp is None and green_obs is not None:
            hand_stamp = green_obs.timestamp_s
        self.update_hand(now_s, hand_intrusion, hand_stamp)
        if not self._fresh(now_s, blue_obs, self.cfg["min_blue_confidence"]):
            blue_obs = None
        self.controller.observe_blue(q_deg if blue_q_deg is None else blue_q_deg, blue_obs, dt)
        blue = self.controller.blue_pose(q_deg)
        try:
            self.kin.check_step_safety(q_deg, q_deg, bounds=self.bounds)
            return self._advance(now_s, q_deg, q_dot_rad_s, green, blue, dt)
        except (ValueError, np.linalg.LinAlgError) as error:
            return self._abort(str(error))

    def _advance(self, now: float, q: np.ndarray, velocity: np.ndarray,
                 green: CubePoseEstimate | None, blue: BlueBottomPose, dt: float) -> StateAction:
        cfg, stack = self.cfg, self.stack
        hover = stack["hover_clearance_mm"]
        visual_blue = self.controller.visual_available
        clear = self._clear(now)
        if self.state == State.RETREAT_HOVER:
            return self._retreat(now, q, green, blue, dt)
        if self.state == State.LOCK_GREEN_TARGET:
            if green is None:
                self._green_frames.clear()
            elif green.timestamp_s != self._last_green_stamp:
                if self._green_frames and self._shifted(green, self._green_frames[0]):
                    self._green_frames.clear()
                self._green_frames.append(green)
                self._last_green_stamp = green.timestamp_s
            if len(self._green_frames) < stack["green_lock_frames"] or not clear or not visual_blue:
                return StateAction(ActionType.HOLD, reason="Waiting for static green, held blue and clear workspace")
            new_lock = fuse_static_cube_poses(list(self._green_frames))
            recovering = self.locked_green is not None
            self.locked_green = new_lock
            action = self._plan_transit(q, new_lock, blue, skip_transit=recovering)
            if action is not None:
                return self._issue(action)
            self._transition(State.TRACK_HOVER, "Green target relocked after retreat")
            return StateAction(ActionType.HOLD)
        if self.state == State.TRACK_HOVER:
            if green is not None and (self._shifted(green, self.locked_green)
                                      or self._drifted(green, self.locked_green)):
                self._green_frames.clear()
                self._last_green_stamp = None
                self._transition(State.LOCK_GREEN_TARGET, "Green moved while tracking hover")
                return StateAction(ActionType.HOLD)
            if not clear or green is None or not visual_blue:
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
            z_goal = top + hover + dz_corner
            live_aligned = (np.linalg.norm(blue.xyz_mm[:2]-green.center_xyz_base_mm[:2]) <= cfg["settle_xy_mm"]
                            and abs(wrap_angle_90(blue.yaw_deg-green.yaw_deg)) <= cfg["settle_yaw_deg"])
            if self._settled(not self.track_only and aligned and live_aligned
                             and abs(z_goal-blue.xyz_mm[2]) <= cfg["settle_z_mm"],
                             now, cfg["settle_s"]):
                self._anchor = target
                self._clearance = hover
                # 悬停到受保护缓降为连续流式切换，保留累积参考以避免重力保持前馈阶跃或回落。
                self._transition(State.GUARDED_DESCENT, "Static target and relative pose settled",
                                 reset_controller=False)
            return self._stream(q, target, dt, z_goal, self.hover_tilt_deg, floor,
                                descent=self.state == State.GUARDED_DESCENT)
        if self.hand_guard and self._hand_status == "unknown":
            self._stable_since = None
            self.controller.reset()
            return StateAction(ActionType.HOLD, reason="Depth visibility unknown during descent")
        violation = None
        if self._hand_active:
            violation = "Hand intrusion during descent"
        elif green is None:
            violation = "Green target lost during descent"
        elif self._shifted(green, target):
            violation = "Green target shifted during descent"
        elif self._drifted(green, target):
            violation = "Green target drifted during descent"
        elif not visual_blue:
            violation = "Held blue target lost during descent"
        elif xy_error > cfg["descent_max_xy_mm"] or yaw_error > cfg["descent_max_yaw_deg"]:
            violation = "Relative alignment exceeded descent guard"
        if violation is not None:
            self._transition(State.RETREAT_HOVER, violation)
            return self._retreat(now, q, green, blue, dt)
        pre = stack["pre_release_clearance_mm"]
        speed = cfg["descent_speed_mm_s"]
        if clear:
            self._clearance = max(pre, self._clearance - speed * dt)
        mix = (hover - self._clearance) / (hover - pre)
        smooth = mix**2 * (3. - 2. * mix)
        tilt = self.hover_tilt_deg + smooth * (self.place_tilt_deg - self.hover_tilt_deg)
        z_goal = top + self._clearance + dz_corner
        live_aligned = (np.linalg.norm(blue.xyz_mm[:2]-green.center_xyz_base_mm[:2]) <= cfg["settle_xy_mm"]
                        and abs(wrap_angle_90(blue.yaw_deg-green.yaw_deg)) <= cfg["settle_yaw_deg"])
        if self._settled(clear and self._clearance <= pre and aligned and live_aligned
                         and abs(z_goal-blue.xyz_mm[2]) <= cfg["settle_z_mm"], now, cfg["final_settle_s"]):
            action = self._plan_release(q, target, blue)
            self._transition(State.RELEASE_AND_RETREAT, "Pre-release pose settled")
            return self._issue(action)
        if not clear:
            self.controller.reset()
            return StateAction(ActionType.HOLD, reason="Depth guard awaiting clear dwell")
        feedforward = 0. if self._clearance <= pre else -min(
            speed, self.controller.cfg["k_z"] * max(0., blue.xyz_mm[2] - (top + pre + dz_corner)))
        return self._stream(q, target, dt, z_goal, tilt, floor, descent=True,
                            v_z_ff_m_s=.001*feedforward)
