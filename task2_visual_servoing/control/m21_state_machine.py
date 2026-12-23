"""M2.1 七态追抓流程，按两路观测与静止门限生成动作，由入口脚本执行。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, replace
from enum import Enum, auto

import numpy as np

from ..core.kinematics import JawTarget, SO101Kinematics
from ..core.servo_bus import ARM_STEP_CEILING_DEG
from ..perception.cube_model_rgbd import project_cube_silhouette
from ..perception.gemini305_rgbd import ExternalCubeEstimate, guarded_shift_mm
from ..perception.wrist_tracker import WristObservation
from .descent_speed import SpeedReview, SpeedReviewResult
from .ibvs_controller import StackedIBVSController

# Task 1 的严格侧面对齐档。偏角过大时，即使指尖未碰棱也可能只咬住一角。
_MAX_CLOSING_MISALIGNMENT_DEG = 12.
_PREFERRED_FIXED_GAP_MM = 4.
_MAX_ENTRY_OFFSET_MM = 4.
_PLANNED_JAW_GAP_MM = 2.


class State(Enum):
    """从初始悬停、跟踪、缓降和下探，到丢失恢复、完成或终止。"""

    ACQUIRE_HOVER = auto()
    IBVS_TRACK = auto()
    IBVS_DESCENT = auto()
    FINAL_GRASP = auto()
    LOST_RECOVERY = auto()
    DONE = auto()
    ABORTED = auto()


class ActionType(Enum):
    """入口脚本可执行的流式指令、平滑运动、抓取、保持与退出动作。"""

    STREAM_JOINTS = auto()
    SMOOTH_MOVE = auto()
    EXECUTE_GRASP = auto()
    HOLD = auto()
    DONE = auto()
    ABORT = auto()


@dataclass(frozen=True)
class StateAction:
    """本轮动作及其目标、抬升位和可选途经点，关节角统一为 deg。"""

    kind: ActionType
    q_deg: np.ndarray | None = None
    lift_deg: np.ndarray | None = None
    reason: str = ""
    fine: bool = False
    boundary_braking: bool = False
    via_deg: tuple[np.ndarray, ...] = ()
    lift_via_deg: tuple[np.ndarray, ...] = ()
    target_source: str | None = None
    target_xy_mm: np.ndarray | None = None
    max_step_deg: float | None = None
    lift_inset_mm: float = 0.
    jaw_target: JawTarget | None = None
    jaw_offset_mm: float = 0.
    pre_tilt_deg: np.ndarray | None = None
    pre_tilt_via_deg: tuple[np.ndarray, ...] = ()
    pre_tilt_z_mm: float | None = None
    grasp_tilt_deg: float | None = None
    grasp_yaw_deg: float | None = None
    plunge_final_z_mm: float | None = None
    cube_xy_mm: np.ndarray | None = None
    hover_prealign: str | None = None


class M21StateMachine:
    """协调腕部精追和 Gemini 测高，按门限从悬停过渡到受保护的盲区下探。"""

    _NO_VELOCITY = "wrist velocity unavailable"

    def __init__(self, cfg: dict, kin: SO101Kinematics, controller: StackedIBVSController,
                 track_only: bool = False, fixed_top_z_mm: float | None = None,
                 *, require_external: bool | None = None, grasp_tilt_deg: float | None = None,
                 grasp_tilt_fallbacks_deg: tuple[float, ...] = (),
                 check_plunge_shift: bool = True,
                 poll_fn: Callable[[], None] | None = None):
        """绑定运动学与控制器，可指定 base 顶面 Z（mm）或仅跟踪模式。"""
        self.cfg = cfg["state_machine"]
        self._image_size = np.asarray(cfg["image_size"])
        self._fine_settle_deg = cfg["motion"]["fine_settle_deg"]
        self._fine_step_deg = cfg["motion"]["fine_step_deg"]
        # 仅悬停切入缓降可做单轮对照，预抓到位始终读取原 settle_xy_mm。
        self.hover_settle_xy_mm = self.cfg["settle_xy_mm"]
        self._min_external_z_mm = float(cfg["geometry"]["table_z_mm"]) + 10.0
        self._max_external_z_mm = float(cfg.get("gemini305", {}).get("max_cube_top_z_mm", 115.0))
        self.kin = kin
        self.controller = controller
        self.track_only = track_only
        self.fixed_z = fixed_top_z_mm
        self.require_external = fixed_top_z_mm is None if require_external is None else require_external
        self.check_plunge_shift = check_plunge_shift
        self.nominal_dt = 1.0 / cfg["ibvs"]["control_hz"]
        self.state = State.ACQUIRE_HOVER
        self.z_top_mm = fixed_top_z_mm
        self._started = self._last_step = self._entered = None
        self._stable_since = self._lost_since = None
        # 默认启用瞬时+多帧测速联合判断与缓降暂停复核，可通过配置关闭或由离线对照替换。
        review_cfg = self.cfg.get("descent_speed_review") or {}
        self.speed_review: SpeedReview | None = (
            SpeedReview(self.cfg) if review_cfg.get("enabled", True) else None
        )
        self.last_speed_review: SpeedReviewResult | None = None
        self.settle_blocker: str | None = None
        self.hover_trend_mm_s: float | None = None
        self._descent_anchor = None
        self._descent_external = None
        self._descent_z = None
        self._last_descent_velocity_s = None
        self._plunge_xy = None
        self._grasp_tries = 0
        self._plunge_interrupts = 0
        self.max_plunge_interrupts = max(1, int(self.cfg.get("max_plunge_interrupts", 3)))
        self._pending = None
        self._search_done = False
        self._verify_retreat = False
        self._last_recovery_xyz = None
        self._abort_reason = ""
        self.last_transition_reason = "startup"
        self.last_dual_camera_xy_diff_mm: float | None = None
        self.last_dual_camera_delta_xy_mm: np.ndarray | None = None
        self.last_dual_camera_tool_delta_xy_mm: np.ndarray | None = None
        self.grasp_tilt_deg = self.cfg.get("grasp_tilt_deg") if grasp_tilt_deg is None else grasp_tilt_deg
        self.grasp_tilt_fallbacks_deg = tuple(grasp_tilt_fallbacks_deg)
        self.plunge_mode: str = str(self.cfg.get("plunge_mode", "legacy"))
        self.pre_tilt_clearance_mm: float = float(
            self.cfg.get("pre_tilt_clearance_mm", self.cfg["pregrasp_clearance_mm"])
        )
        self.pre_tilt_tilt_policy: str = str(self.cfg.get("pre_tilt_tilt_policy", "min"))
        self.preferred_fixed_gap_mm: float = float(
            self.cfg.get("preferred_fixed_gap_mm", _PREFERRED_FIXED_GAP_MM)
        )
        self.last_grasp_tilt_deg: float | None = None
        self.last_grasp_yaw_deg: float | None = None
        self.last_grasp_q_deg: np.ndarray | None = None
        self.last_grasp_top_z_mm: float | None = None
        self._lift_path: tuple[np.ndarray, ...] = ()
        self.lift_inset_mm = 0.
        self.poll_fn = poll_fn
        self.hover_visible: Callable[[np.ndarray, np.ndarray, float], bool] | None = None
        self.plunge_visible: Callable[[np.ndarray, np.ndarray, float], bool] | None = None
        self.target_self_occluded: Callable[[np.ndarray, np.ndarray, float], bool] | None = None

    @property
    def static_descent(self) -> bool:
        """仅平放定高、明确选择静止且未要求移位保护时，悬停通过后按静止目标对中。"""
        return (self.fixed_z is not None and self.require_external and not self.check_plunge_shift
                and self.cfg.get("static_after_hover", False))

    def _poll(self) -> None:
        if self.poll_fn is not None:
            self.poll_fn()

    def _transition(self, state: State, now: float, reason: str) -> None:
        """连续流式缓降保留悬停预紧，其他换态清除控制器历史。"""
        continuous = self.state == State.IBVS_TRACK and state == State.IBVS_DESCENT
        if self.speed_review is not None:
            self.speed_review.reset()
        self.state = state
        self._entered = now
        self.last_transition_reason = reason
        self._stable_since = self._lost_since = None
        if not continuous:
            self.controller.reset()

    def _issue(self, action: StateAction) -> StateAction:
        self._pending = action
        return action

    def complete_action(self, now_s: float, action: StateAction, success: bool, reason: str = "",
                        *, interrupted: bool = False) -> None:
        """在单调时刻 now_s（s）回报待处理动作的实测结果，决定续跑、重试或终止。"""
        if action is not self._pending:
            raise ValueError("Action completion does not match the pending action")
        self._pending = None
        self._last_step = now_s
        if action.kind == ActionType.EXECUTE_GRASP:
            if interrupted:
                self._plunge_interrupts += 1
                if not self.track_only and self._plunge_interrupts >= self.max_plunge_interrupts:
                    self._abort(now_s, f"Final plunge interrupted {self._plunge_interrupts} times: "
                                       f"{reason or 'Final plunge interrupted'}")
                else:
                    self._transition(State.IBVS_TRACK, now_s, reason or "Final plunge interrupted")
            elif success:
                self._plunge_interrupts = 0
                self._transition(State.DONE, now_s, reason or "Grasp verified and lifted")
            elif self._grasp_tries < self.cfg["max_grasp_retries"]:
                self._grasp_tries += 1
                self._last_recovery_xyz = None
                self._transition(State.LOST_RECOVERY, now_s, reason or "Grasp verification failed")
            else:
                self._abort(now_s, reason or "Grasp verification exhausted")
        elif not success:
            if (action.kind == ActionType.SMOOTH_MOVE and interrupted
                    and action.reason in ("Initial hover", "External re-acquisition")):
                self._last_recovery_xyz = None
                self.controller.reset()
            else:
                self._abort(now_s, reason or "Smooth move failed")
        elif action.reason in ("Initial hover", "External re-acquisition"):
            self._transition(State.IBVS_TRACK, now_s, action.reason)
        elif action.kind == ActionType.SMOOTH_MOVE:
            self.controller.reset()

    def _abort(self, now: float, reason: str) -> StateAction:
        self._abort_reason = reason
        self._transition(State.ABORTED, now, reason)
        return StateAction(ActionType.ABORT, reason=reason)

    def _external(self, now: float, ext: ExternalCubeEstimate | None) -> ExternalCubeEstimate | None:
        """筛掉过期、低置信度、坐标无效或超出工作区和高度范围的外置估计。"""
        if (ext is not None and ext.confidence >= self.cfg["min_external_confidence"]
                and np.isfinite(ext.center_xyz_base_mm).all() and np.isfinite(ext.top_z_base_mm)
                and self._min_external_z_mm <= ext.top_z_base_mm <= self._max_external_z_mm
                and (ext.matches_table_rgb(self.fixed_z) if ext.valid_depth_ratio is None else
                     (self.fixed_z is None or not self.require_external
                      or abs(ext.top_z_base_mm - self.fixed_z) <= self.cfg["blue_height_tol_mm"]))
                and (ext.timestamp_s is None or 0 <= now - ext.timestamp_s <= self.cfg["external_max_age_s"])
                and self.kin.point_in_workspace(ext.center_xyz_base_mm[:2])):
            return ext
        return None

    def _wrist(self, now: float, obs: WristObservation | None) -> WristObservation | None:
        if obs is not None and 0 <= now - obs.timestamp_s <= self.cfg["wrist_max_age_s"]:
            # 低增益跟踪和缓降守卫需要看到遮挡标记，重新建锁则要求完整定位。
            if (self.state in (State.ACQUIRE_HOVER, State.LOST_RECOVERY)
                    and (obs.partial_occlusion or not obs.orientation_valid)):
                return None
            return obs
        return None

    def _hover_z(self) -> float:
        return self.z_top_mm + self.cfg["hover_offset_mm"]

    def _hover_floor_z(self) -> float:
        """悬停跟踪阶段允许的最低 TCP 高度，防止重力静差或扰动把夹爪拖到预抓面以下。"""
        return max(self.z_top_mm + self.cfg["pregrasp_clearance_mm"], self._hover_z() - 15.0)

    def _ik(self, xyz: np.ndarray, q: np.ndarray) -> np.ndarray:
        return self.kin.topdown_ik(xyz, self.cfg["tilt_deg"], None,
                                  bounds=self.controller.bounds, seed=q)

    def _initial_hover(self, target: np.ndarray, q: np.ndarray,
                       ext: ExternalCubeEstimate | None) -> tuple[np.ndarray, str]:
        """先保留原悬停解，只有可见且不需明显延长移动时才并行转腕。"""
        base = self._ik(target, q)
        if self.hover_visible is None:
            return base, "off"
        if ext is None or ext.timestamp_s is None or ext.yaw_deg is None or not np.isfinite(ext.yaw_deg):
            return base, "no_yaw"
        yaw = float(ext.yaw_deg)
        # 在原悬停姿态选边，按 IBVS 的斜投影误差判断。保留小角度及换边附近的原路径。
        error = self.controller.roll_error_for_yaw(base, yaw)
        if not 12. <= abs(error) <= 40.:
            return base, "small_or_ambiguous"
        bounds = self.controller.bounds
        self._poll()
        try:
            goal = self.kin.topdown_ik(target, self.cfg["tilt_deg"], yaw, bounds=bounds,
                                       seed=base, single_roll_branch=True)
            # 远伸时 F4 接近上限，下垂后可能无法再补偿。原解和候选均须保留上抬余量。
            if bounds[1][3] - max(base[3], goal[3]) < 10.:
                return base, "pitch_margin"
            # F5 沿最近的方块对称解转动，给腕部闭环保留双向制动余量。
            room = min(goal[4] - bounds[0][4], bounds[1][4] - goal[4])
            # 最大关节行程决定轨迹时长。最多额外花约 0.64 s（40 Hz、0.75°、最小加加速度）。
            extra_span = min(9., abs(error) * .25)
            if (abs(goal[4] - base[4] + error) > 3. or room < self.controller.cfg["roll_brake_deg"]
                    or np.max(abs(goal - q)) > np.max(abs(base - q)) + extra_span):
                return base, "roll_or_span"
            self.kin.check_step_safety(q, goal, bounds=bounds, max_step_deg=float(np.max(abs(goal - q))))
        except (ValueError, np.linalg.LinAlgError):
            return base, "unsafe_ik"
        top = np.r_[target[:2], self.z_top_mm]
        # 途中靠外置监视，接管时腕部须能容纳完整顶面及边缘余量。
        camera = self.kin.forward_camera(goal)
        _, face = project_cube_silhouette(top, yaw, self.kin.K, self.kin.dist, camera,
                                          cube_edge_mm=self.kin.cube_edge_mm)
        if not np.all((face >= 8) & (face < self._image_size - 8)):
            return base, "wrist_view"
        for sample in np.linspace(q, goal, 9):
            self._poll()
            if (self.kin.minimum_envelope_z_mm(sample) < self.z_top_mm + 10.
                    or not self.hover_visible(sample, top, yaw)):
                return base, "clearance_or_view"
        return goal, "applied"

    def _retreat_to_hover(self, tcp: np.ndarray, q: np.ndarray, reason: str) -> StateAction:
        """在实测 XY 原位回抬，禁止低位继续流式追踪或依赖已丢失的腕部目标。"""
        goal = self._ik(np.r_[tcp[:2], self._hover_z()], q)
        self._verify_retreat = True
        return self._issue(StateAction(ActionType.SMOOTH_MOVE, goal, fine=True, reason=reason))

    def reset_settling(self) -> None:
        """写前取消后重新收敛，禁止把未实际下发的周期计入稳定期。"""
        self._stable_since = None
        if self.static_descent and self.speed_review is not None:
            self.speed_review.reset()

    def _hover_speed_ok(self, obs: WristObservation) -> bool:
        """静止模式允许短时间差分尖峰由同一批有效新帧的趋势复核。"""
        valid = obs.velocity_valid and np.isfinite(obs.target_speed_mm_s)
        if self.static_descent and self.speed_review is not None:
            if not valid or obs.partial_occlusion or not obs.orientation_valid:
                self.speed_review.reset()
                return False
            self.hover_trend_mm_s = self.speed_review.fit(obs.timestamp_s, obs.center_base_mm[:2])
        threshold = self.cfg["settle_speed_mm_s"]
        return valid and (obs.target_speed_mm_s <= threshold or (
            obs.target_speed_mm_s <= self.cfg["push_speed_mm_s"]
            and self.hover_trend_mm_s is not None and self.hover_trend_mm_s <= threshold
        ))

    def _settled(self, conditions: tuple[tuple[str, bool], ...], now: float, duration: float) -> bool:
        """只记录首个不满足条件，便于区分对中、测速、机械到位和等待计时。"""
        self.settle_blocker = next((name for name, passed in conditions if not passed), None)
        if self.settle_blocker is not None:
            self._stable_since = None
            return False
        if self._stable_since is None:
            self._stable_since = now
        if now - self._stable_since < duration:
            self.settle_blocker = "dwell"
            return False
        return True

    def grasp_observation_ok(self, now: float, q: np.ndarray, obs: WristObservation | None,
                             ext: ExternalCubeEstimate | None) -> bool:
        """判断腕部引导缓降能否继续。

        输入当前单调时刻（s）、五轴反馈（deg）及两路可空观测。使用 base 系
        位移与对准误差（mm）、速度（mm/s）和偏航（deg），通过时返回 True。
        """
        return self._descent_fault(q, self._wrist(now, obs), self._external(now, ext)) is None

    def _dual_camera_xy_metrics(
        self,
        q: np.ndarray,
        obs: WristObservation,
        ext_xy_mm: np.ndarray | None,
    ) -> tuple[float, np.ndarray, np.ndarray] | None:
        """计算腕部与外置在 base XY 及 tool XY 的位置差（mm），无有效外置时返回 None。"""
        if ext_xy_mm is None:
            return None
        delta_base = np.asarray(obs.center_base_mm[:2], dtype=float) - np.asarray(ext_xy_mm[:2], dtype=float)
        if not np.isfinite(delta_base).all():
            return None
        diff_mm = float(np.linalg.norm(delta_base))
        tool_rot = self.kin.forward_tool(q)[:2, :2]
        delta_tool = tool_rot.T @ delta_base
        return diff_mm, delta_base, delta_tool

    def _descent_fault(self, q: np.ndarray, obs: WristObservation | None,
                       ext: ExternalCubeEstimate | None, *, check_speed: bool = True) -> str | None:
        """使用已通过时效检查的两路观测，返回首个打断原因供终端和运动日志共用。"""
        cfg = self.cfg
        if obs is None:
            return "wrist target missing or stale"
        if obs.partial_occlusion:
            return "wrist target partially occluded"
        if not obs.orientation_valid:
            return "wrist orientation invalid"
        if not self.static_descent and self.require_external and ext is None:
            return "Gemini estimate missing, stale or invalid"
        if self._descent_anchor is None:
            return "wrist anchor missing"
        # 两路各自相对下降起点测移位，不能把两相机的固定偏差算作推块。
        if not self.static_descent and ext is not None and self._descent_external is not None:
            shift = guarded_shift_mm(ext, self._descent_external)
            if not shift <= cfg["push_shift_mm"]:
                return f"Gemini XYZ shift {shift:.2f} mm (limit {cfg['push_shift_mm']:g})"
        target = obs.center_base_mm[:2]
        shift = np.linalg.norm(target - self._descent_anchor)
        if not self.static_descent and not shift <= cfg["push_shift_mm"]:
            return f"wrist XY shift {shift:.2f} mm (limit {cfg['push_shift_mm']:g})"
        error = np.linalg.norm(target - self.kin.forward_tcp(q)[:2, 3])
        if not error <= cfg["max_descent_error_mm"]:
            return f"TCP XY error {error:.2f} mm (limit {cfg['max_descent_error_mm']:g}, wrist shift {shift:.2f})"
        margin = self.kin.workspace_signed_margin_mm(target)
        if not margin >= cfg["min_grasp_margin_mm"]:
            return f"workspace margin {margin:.2f} mm (minimum {cfg['min_grasp_margin_mm']:g})"
        roll = abs(self.controller.roll_error(q, obs))
        if not roll <= 6.0:
            return f"yaw error {roll:.2f} deg (limit 6)"
        if self.static_descent:
            return None
        # 仅在其他保护全部通过后，才允许区分测速重建和真实异常。
        if not obs.velocity_valid:
            return self._NO_VELOCITY
        if not np.isfinite(obs.target_speed_mm_s):
            return "invalid wrist speed"
        if check_speed and obs.target_speed_mm_s > cfg["push_speed_mm_s"]:
            return f"wrist speed {obs.target_speed_mm_s:.2f} mm/s (limit {cfg['push_speed_mm_s']:g})"
        return None

    def plunge_corridor_ok(self, q: np.ndarray) -> bool:
        """检查实测 open_tcp 是否保持在锁定的 base XY 下探通道内。"""
        if self.state != State.FINAL_GRASP or self._plunge_xy is None:
            return False
        tcp = self.kin.forward_tcp(q)[:3, 3]
        return bool(np.linalg.norm(tcp[:2] - self._plunge_xy) <= self.cfg["max_descent_error_mm"])

    def is_plunge_self_occluded(self, q: np.ndarray) -> bool:
        """仅在具备正向 FK 自遮挡判定器且确认目标因机器人自身遮罩不可见时返回 True。"""
        if (self.state != State.FINAL_GRASP or self.target_self_occluded is None
                or self._descent_external is None or self.last_grasp_yaw_deg is None):
            return False
        target = self._descent_external
        if self.fixed_z is not None:
            target = np.r_[target[:2], self.fixed_z]
        return bool(self.target_self_occluded(q, target, self.last_grasp_yaw_deg))

    def final_grasp_observation_ok(self, now: float, q: np.ndarray, obs: WristObservation | None,
                                   ext: ExternalCubeEstimate | None) -> bool:
        """检查盲区下探能否继续，输入单调时间（s）、五轴角度（deg）和两路观测。

        始终复核锁定的 base XY 通道（mm）。外置移位检查可在末段单独关闭，
        相机在线与帧龄由实机入口独立检查。无需外置观测时沿用腕部门限。
        """
        if not self.plunge_corridor_ok(q):
            return False
        if not self.require_external:
            return self.grasp_observation_ok(now, q, obs, ext)
        if not self.check_plunge_shift:
            return True
        external = self._external(now, ext)
        return (external is not None and self._descent_external is not None
                and guarded_shift_mm(external, self._descent_external)
                <= self.cfg["push_shift_mm"])

    def _plan_plunge(self, tcp: np.ndarray, final_z: float, q: np.ndarray,
                     target_yaw_deg: float | None = None) -> tuple[np.ndarray, ...]:
        """沿锁定的 base XY 分段改 Z（mm），逐点求下探关节角（deg）。"""
        if self.grasp_tilt_deg is not None:
            return self._plan_erect_plunge(tcp, final_z, q, target_yaw_deg)
        # 以短段 IK 逼近垂直下探，并以上一段解作种子，降低关节插值横向偏移。
        segments = max(1, int(np.ceil((tcp[2] - final_z) / 8.0)))
        path = []
        for z in np.linspace(tcp[2], final_z, segments + 1)[1:]:
            self._poll()
            q = self._ik(np.r_[tcp[:2], z], q)
            path.append(q)
        return tuple(path)

    def _plunge_aligned(self, goal: np.ndarray, tilt: float, jaw_target: JawTarget | None) -> bool:
        if jaw_target is None:
            return True
        axis = self.kin.forward_tool(goal)[:3, 0]
        # 固定指更低时，单侧活动指会从高处斜压。P2 近端对照得到的候选筛选档，
        # 仅限这种朝向。相反朝向仍按两侧面与闭合轴的 12° 总夹角验收。
        down_limit = 5. if tilt > 20. else 8. if tilt > 15. else _MAX_CLOSING_MISALIGNMENT_DEG
        return bool(axis[2] >= -np.sin(np.deg2rad(down_limit))
                    and axis[:2] @ jaw_target.fixed_normal_xy >= np.cos(np.deg2rad(_MAX_CLOSING_MISALIGNMENT_DEG)))

    def plan_constant_tilt_plunge(
        self, q_start: np.ndarray, xy: np.ndarray, z_start: float, final_z: float,
        tilt: float, yaw_deg: float, jaw_target: JawTarget | None, *,
        check_vis: bool = False, visibility_target: np.ndarray | None = None,
    ) -> tuple[tuple[np.ndarray, ...], tuple[np.ndarray, ...]]:
        """从已调姿高空起点规划恒定俯角垂直直插与闭爪抬升，单 F5 分支。"""
        bounds = self.controller.bounds
        start_tilt = float(np.rad2deg(self.kin.tilt_and_jacobian(q_start)[0]))
        # 43–48 mm 垂直行程采用 5 段（4 个等高 via_deg 路点），将关节插值弓形横偏压到 <0.2 mm。
        segments = max(5, int(np.ceil((z_start - final_z) / 10.0)))
        path = []
        prev = q_start
        for t in np.linspace(0., 1., segments + 1)[1:]:
            self._poll()
            z_wp = z_start + t * (final_z - z_start)
            tilt_wp = start_tilt + t * (tilt - start_tilt)
            goal = self.kin.topdown_ik(
                np.r_[xy, z_wp], tilt_wp, yaw_deg, bounds=bounds, seed=prev,
                single_roll_branch=True)
            if abs(goal[4] - prev[4]) >= 45.:
                raise ValueError("Wrist roll branch change during constant-tilt plunge")
            if check_vis and visibility_target is not None and not self.plunge_visible(goal, visibility_target, yaw_deg):
                raise ValueError("Gemini view obstructed during constant-tilt plunge")
            self.kin.check_step_safety(prev, goal, bounds=bounds,
                                       max_step_deg=float(max(abs(goal - prev))))
            if jaw_target is not None:
                for sample in ((prev + goal) * .5, goal):
                    if not self.kin.open_jaw_gaps(sample, jaw_target).minimum_mm >= _PLANNED_JAW_GAP_MM:
                        raise ValueError("Insufficient planned finger clearance during constant-tilt plunge")
            path.append(goal)
            prev = goal
        if not self._plunge_aligned(prev, tilt, jaw_target):
            raise ValueError("Closing direction is too far from the cube face normal")
        lift_path = self._plan_closed_lift(prev, tilt, yaw_deg, final_z, True)
        return tuple(path), lift_path

    def _plan_pre_tilt_plunge(
        self, tcp: np.ndarray, final_z: float, q: np.ndarray, obs: WristObservation,
    ) -> tuple[tuple[np.ndarray, ...], tuple[np.ndarray, ...], JawTarget, float, np.ndarray, float]:
        """两段式静止入爪：阶段 A 高空预调角与横向让位，阶段 B 恒定俯角垂直直插。"""
        bounds = self.controller.bounds
        start_tilt = float(np.rad2deg(self.kin.tilt_and_jacobian(q)[0]))
        obs_xy = obs.center_base_mm[:2].copy()
        yaw_deg = float(obs.base_yaw_deg)
        z_pre = max(float(tcp[2]), float(self.z_top_mm + self.pre_tilt_clearance_mm))
        visibility_target = self._descent_external
        if visibility_target is not None and self.fixed_z is not None:
            visibility_target = np.r_[visibility_target[:2], self.fixed_z]
        raw = tuple(dict.fromkeys((self.grasp_tilt_deg, *self.grasp_tilt_fallbacks_deg)))
        if self.pre_tilt_tilt_policy == "nearest":
            candidates = tuple(dict.fromkeys((start_tilt, *sorted(raw, key=lambda t: abs(t - start_tilt)))))
        else:
            candidates = tuple(sorted(raw))
        has_vis = self.plunge_visible is not None and visibility_target is not None
        vis_passes = (True, False) if has_vis else (False,)
        for check_vis in vis_passes:
            for tilt in candidates:
                self._poll()
                # 按候选抓取俯角实算张爪几何与固定指侧让位，避免沿用 25° 预抓角的旧间隙；
                # 严禁通过过量让位强行把原本超展的俯角拉入可达区，以免闭爪推块倾翻。
                try:
                    q_center = self.kin.topdown_ik(
                        np.r_[obs_xy, final_z], tilt, yaw_deg, bounds=bounds, seed=q,
                        single_roll_branch=True)
                    if abs(q_center[4] - q[4]) >= 45.:
                        continue
                    jaw_target = self.kin.jaw_target(q_center, np.r_[obs_xy, self.z_top_mm], yaw_deg)
                    gaps = self.kin.open_jaw_gaps(q_center, jaw_target)
                    maximum = max(0., min(_MAX_ENTRY_OFFSET_MM, .8 * self.cfg["max_descent_error_mm"],
                                          gaps.moving_side - _PLANNED_JAW_GAP_MM))
                    shift = float(np.clip(self.preferred_fixed_gap_mm - gaps.fixed_side, 0., maximum))
                    offsets = tuple(dict.fromkeys((shift, 0.)))
                except ValueError:
                    continue
                for offset in offsets:
                    xy = obs_xy + offset * jaw_target.fixed_normal_xy
                    if not self.kin.point_in_workspace(xy):
                        continue
                    try:
                        # 双高度快速初筛：高空预调角位 z_pre 与抓深 final_z 须同 F5 分支且净空达标。
                        q_pre = self.kin.topdown_ik(
                            np.r_[xy, z_pre], tilt, yaw_deg, bounds=bounds, seed=q,
                            single_roll_branch=True)
                        if abs(q_pre[4] - q[4]) >= 45.:
                            continue
                        pre_gaps = self.kin.open_jaw_gaps(q_pre, jaw_target)
                        if not (pre_gaps.fixed_above >= 8.0 and pre_gaps.moving_above >= 8.0
                                and pre_gaps.minimum_mm >= _PLANNED_JAW_GAP_MM):
                            continue
                        q_end_screen = self.kin.topdown_ik(
                            np.r_[xy, final_z], tilt, yaw_deg, bounds=bounds, seed=q_pre,
                            single_roll_branch=True)
                        if (abs(q_end_screen[4] - q_pre[4]) >= 45.
                                or not self._plunge_aligned(q_end_screen, tilt, jaw_target)
                                or not self.kin.open_jaw_gaps(q_end_screen, jaw_target).minimum_mm >= _PLANNED_JAW_GAP_MM):
                            continue
                        if check_vis and not self.plunge_visible(q_end_screen, visibility_target, yaw_deg):
                            continue
                        # 阶段 A：在安全高度 z_pre 完成横向对中/让位与俯角切换。
                        # 每 5° 取一个插值路点压平大跨度变俯角时的关节插值弓形误差（< 0.5 mm），防止触发高空横偏守卫。
                        pre_tilt_actual = float(np.rad2deg(self.kin.tilt_and_jacobian(q_pre)[0]))
                        pre_segments = max(3, int(np.ceil(abs(start_tilt - pre_tilt_actual) / 5.0)))
                        pre_path = []
                        prev = q
                        for idx, t in enumerate(np.linspace(0., 1., pre_segments + 1)[1:], 1):
                            self._poll()
                            if idx == pre_segments:
                                wp = q_pre
                            else:
                                wp_xy = tcp[:2] + t * (xy - tcp[:2])
                                wp_tilt = start_tilt + t * (pre_tilt_actual - start_tilt)
                                wp = self.kin.topdown_ik(
                                    np.r_[wp_xy, z_pre], wp_tilt, yaw_deg, bounds=bounds, seed=prev,
                                    single_roll_branch=True)
                            if abs(wp[4] - prev[4]) >= 45.:
                                raise ValueError("Wrist roll branch change during pre-tilt")
                            if check_vis and not self.plunge_visible(wp, visibility_target, yaw_deg):
                                raise ValueError("Gemini view obstructed during pre-tilt")
                            self.kin.check_step_safety(prev, wp, bounds=bounds,
                                                       max_step_deg=float(max(abs(wp - prev))))
                            for sample in ((prev + wp) * .5, wp):
                                sg = self.kin.open_jaw_gaps(sample, jaw_target)
                                if not (sg.fixed_above >= 5.0 and sg.moving_above >= 5.0
                                        and sg.minimum_mm >= _PLANNED_JAW_GAP_MM):
                                    raise ValueError("Insufficient fingertip clearance above cube during pre-tilt")
                            pre_path.append(wp)
                            prev = wp
                        # 阶段 B：保持恒定俯角与锁定 XY，等高分段垂直直插并核验闭爪抬升。
                        plunge_path, lift_path = self.plan_constant_tilt_plunge(
                            q_pre, xy, z_pre, final_z, tilt, yaw_deg, jaw_target,
                            check_vis=check_vis, visibility_target=visibility_target)
                    except ValueError:
                        continue
                    self._lift_path = lift_path
                    self.last_grasp_tilt_deg = float(tilt)
                    self.last_grasp_yaw_deg = yaw_deg
                    self.last_grasp_q_deg = plunge_path[-1].copy()
                    self.last_grasp_top_z_mm = float(final_z + self.cfg["grasp_depth_mm"])
                    return tuple(pre_path), plunge_path, jaw_target, offset, xy, z_pre
        raise ValueError("No safe pre-tilt and constant-tilt vertical plunge for both grasp and lift")

    def _plan_static_entry(self, tcp: np.ndarray, final_z: float, q: np.ndarray,
                           obs: WristObservation) -> tuple[tuple[np.ndarray, ...], JawTarget, float]:
        """只沿固定指所对侧面向外让位，保留张爪标定、夹入深度和原抬升检查。"""
        target = self.kin.jaw_target(q, np.r_[obs.center_base_mm[:2], self.z_top_mm], obs.base_yaw_deg)
        gaps = self.kin.open_jaw_gaps(q, target)
        # 4 mm 是希望在指尖留出的横向余量，不再叠加历史 TCP 标定值。
        # 让位不得耗尽另一指的空间或起点与锁定位置间的横偏余量。
        maximum = max(0., min(_MAX_ENTRY_OFFSET_MM, .8 * self.cfg["max_descent_error_mm"],
                              gaps.moving_side - _PLANNED_JAW_GAP_MM))
        shift = float(np.clip(_PREFERRED_FIXED_GAP_MM - gaps.fixed_side, 0., maximum))
        for offset in dict.fromkeys((shift, maximum, 0.)):
            try:
                plunge = self._plan_erect_plunge(tcp, final_z, q, obs.base_yaw_deg,
                                                  jaw_target=target, offset_mm=offset)
            except ValueError:
                continue
            return plunge, target, offset
        raise ValueError("No safe static entry for both open fingers, plunge and lift")

    def _plan_erect_plunge(self, tcp: np.ndarray, final_z: float, q: np.ndarray,
                           yaw_deg: float, *, jaw_target: JawTarget | None = None,
                           offset_mm: float = 0.) -> tuple[np.ndarray, ...]:
        """优先保持静止块预抓姿态，必要时取最近的可达、对齐且可安全抬离的俯角。"""
        bounds = self.controller.bounds
        # 切换前允许俯角有小幅静差。首段若直接拉到标称俯角，会把几度的
        # 肩轴回抬和肘腕下压挤进同一段，肩轴尚未跟上时 TCP 已横移。
        start_tilt = float(np.rad2deg(self.kin.tilt_and_jacobian(q)[0]))
        visibility_target = self._descent_external
        if visibility_target is not None and self.fixed_z is not None:
            visibility_target = np.r_[visibility_target[:2], self.fixed_z]
        segments = max(4, int(np.ceil((tcp[2] - final_z) / 6.0)))
        xy = tcp[:2] if jaw_target is None else tcp[:2] + offset_mm * jaw_target.fixed_normal_xy
        candidates = (self.grasp_tilt_deg, *self.grasp_tilt_fallbacks_deg)
        if jaw_target is not None:
            candidates = tuple(dict.fromkeys((start_tilt, *sorted(candidates, key=lambda t: abs(t - start_tilt)))))

        def aligned(goal: np.ndarray, tilt: float) -> bool:
            if jaw_target is None:
                return True
            axis = self.kin.forward_tool(goal)[:3, 0]
            # 固定指更低时，单侧活动指会从高处斜压。P2 近端对照得到的候选筛选档，
            # 仅限这种朝向。相反朝向仍按两侧面与闭合轴的 12° 总夹角验收。
            down_limit = 5. if tilt > 20. else 8. if tilt > 15. else _MAX_CLOSING_MISALIGNMENT_DEG
            return bool(axis[2] >= -np.sin(np.deg2rad(down_limit))
                        and axis[:2] @ jaw_target.fixed_normal_xy >= np.cos(np.deg2rad(_MAX_CLOSING_MISALIGNMENT_DEG)))

        has_vis = self.plunge_visible is not None and visibility_target is not None
        passes = ((True, True), (True, False), (False, True), (False, False)) if has_vis else ((False, True), (False, False))
        # 同一条路径禁止跳换 F5 分支。快筛时沿种子最近分支求解全程，失败仍回退完整枚举。
        for check_vis, fast_screen in passes:
            for tilt in candidates:
                self._poll()
                early_tilt = False
                if fast_screen:
                    # 先做终点可达与可见性快筛，跳过注定失败的俯角，避免在 8 段细分上耗费数秒。
                    try:
                        end_goal = self.kin.topdown_ik(
                            np.r_[xy, final_z], tilt, yaw_deg, bounds=bounds, seed=q,
                            single_roll_branch=True)
                    except ValueError:
                        continue
                    if abs(end_goal[4] - q[4]) >= 45. or not aligned(end_goal, tilt):
                        continue
                    if check_vis and not self.plunge_visible(end_goal, visibility_target, yaw_deg):
                        continue
                    # 跨至少两个 5° 档且 F4 向上行程不足一个精细步时，肩肘
                    # 需要承担几乎全部转角。先在高处调姿，避开低位的预紧冲突。
                    # 其余路径保留平缓插值，完整枚举时也可回退到缓变轨迹。
                    early_tilt = (jaw_target is not None and start_tilt - tilt >= 10.
                                  and end_goal[3] >= q[3] - self._fine_step_deg)
                path = []
                prev = q
                try:
                    for t in np.linspace(0, 1, segments + 1)[1:]:
                        self._poll()
                        # 在前两段仍高于顶棱时完成横移，之后保持同一 XY 下探。
                        waypoint_xy = tcp[:2] + min(1., t * segments / 2.) * (xy - tcp[:2])
                        tilt_fraction = min(1., t * segments / 3.) if early_tilt else t
                        goal = self.kin.topdown_ik(
                            np.r_[waypoint_xy, tcp[2] + t * (final_z - tcp[2])],
                            start_tilt + tilt_fraction * (tilt - start_tilt), yaw_deg, bounds=bounds, seed=prev,
                            single_roll_branch=fast_screen)
                        # 正方形的 90° 等价解不等于夹爪能在贴近物块时切换抓取方向。
                        if abs(goal[4] - prev[4]) >= 45.:
                            raise ValueError("Wrist roll branch change during plunge")
                        if check_vis and not self.plunge_visible(goal, visibility_target, yaw_deg):
                            raise ValueError("Gemini view obstructed during plunge")
                        self.kin.check_step_safety(prev, goal, bounds=bounds,
                                                   max_step_deg=float(max(abs(goal - prev))))
                        if jaw_target is not None:
                            for sample in ((prev + goal) * .5, goal):
                                if not self.kin.open_jaw_gaps(sample, jaw_target).minimum_mm >= _PLANNED_JAW_GAP_MM:
                                    raise ValueError("Insufficient planned finger clearance")
                        path.append(goal)
                        prev = goal
                    if not aligned(prev, tilt):
                        raise ValueError("Closing direction is too far from the cube face normal")
                    lift_path = self._plan_closed_lift(prev, tilt, yaw_deg, final_z, fast_screen)
                except ValueError:
                    continue
                self._lift_path = lift_path
                self.last_grasp_tilt_deg = float(tilt)
                self.last_grasp_yaw_deg = float(yaw_deg)
                self.last_grasp_q_deg = prev.copy()
                self.last_grasp_top_z_mm = float(final_z + self.cfg["grasp_depth_mm"])
                return tuple(path)
        raise ValueError("No safe grasp tilt for both plunge and lift")

    def _plan_closed_lift(self, grasp: np.ndarray, grasp_tilt: float, yaw_deg: float,
                          final_z: float, single_roll_branch: bool = False) -> tuple[np.ndarray, ...]:
        closed_tcp = self.kin.tcp_offset_mm
        xyz = self.kin.forward_tcp(grasp, closed_tcp)[:3, 3]
        top = final_z + self.cfg["grasp_depth_mm"]
        height = top + self.cfg["lift_mm"]
        bottom_distance = self.kin.cube_edge_mm - self.cfg["grasp_depth_mm"]
        rotation = self.kin.forward_tool(grasp)[:3, :3]
        angle = np.deg2rad(yaw_deg)
        c, s = np.cos(angle), np.sin(angle)
        cube_rotation = rotation.T @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
        bottom = rotation.T @ [0., 0., -bottom_distance]
        floor = float(xyz[2] - bottom_distance - 0.25)
        bounds = self.controller.bounds

        def waypoint(prev: np.ndarray, xy: np.ndarray, z: float, tilt: float,
                     min_bottom: float = floor) -> np.ndarray:
            self._poll()
            goal = self.kin.topdown_ik(np.r_[xy, z], tilt, yaw_deg,
                                       tcp_mm=closed_tcp, bounds=bounds, seed=prev,
                                       single_roll_branch=single_roll_branch)
            if abs(goal[4] - prev[4]) >= 45.:
                raise ValueError("Wrist roll branch change during lift")
            self.kin.check_carried_cube_clearance(
                prev, goal, bottom, min_bottom, bounds=bounds,
                max_step_deg=float(max(abs(goal - prev))), cube_rotation_tool=cube_rotation)
            return goal

        # 先在抓取方向抬离桌面，所有末端俯角共享这个路点。
        self.lift_inset_mm = 0.
        first = waypoint(grasp, xyz[:2], xyz[2] + 12., grasp_tilt)
        straight = None
        for lift_tilt in (15., 20., 25.):
            try:
                end = waypoint(first, xyz[:2], height, lift_tilt)
            except ValueError:
                continue
            straight = (first, end)
            # 极远端 F4 触顶，IK 仍可能在俯角容差的最外缘给出解。保留原解，
            # 不足一个精细到位容差时优先尝试有余量的回收路径。
            if not self.static_descent or grasp_tilt not in (15., 20.):
                return straight
            reached = np.rad2deg(self.kin.tilt_and_jacobian(end)[0])
            if reached <= self.cfg["tilt_deg"] + self.kin.tilt_tol_deg - self._fine_settle_deg:
                return straight
            break

        # 原位无解时只用已验证的 20° 回收路径。横移前抬过一个块高，
        # 向底座收半个块宽时整段持物底角均须高于原物块顶面。
        if straight is None and (not self.static_descent or grasp_tilt != 20.):
            raise ValueError("No safe closed-gripper lift")
        edge = self.kin.cube_edge_mm
        clearance_z = xyz[2] + edge + 15.
        frames, _ = self.kin.forward_chain(grasp)
        radial = xyz[:2] - frames[0, :2, 3]
        reach = np.linalg.norm(radial)
        inset = edge / 2.
        try:
            if reach <= inset or clearance_z >= height:
                raise ValueError("Insufficient space for inward lift")
            clear = waypoint(first, xyz[:2], clearance_z, self.cfg["tilt_deg"])
            raised = waypoint(clear, xyz[:2] - radial * (inset / reach), height, self.cfg["tilt_deg"], top)
        except ValueError:
            if straight is not None:
                return straight
            raise
        self.lift_inset_mm = inset
        return first, clear, raised

    def _stream(self, q: np.ndarray, obs: WristObservation, z: float, dt: float,
                *, descent: bool = False, z_ff: float = 0.0, xy_enabled: bool = True,
                min_tcp_z_mm: float | None = None) -> StateAction:
        if self.state == State.IBVS_DESCENT and self.static_descent:
            # 位置、朝向仍用本帧，静止目标不把帧间差分噪声作为前馈送给控制器。
            obs = replace(obs, velocity_valid=False)
        static_alignment = (self.static_descent and not self.track_only and xy_enabled
                            and not obs.partial_occlusion and obs.orientation_valid
                            and (descent or (self.state == State.IBVS_TRACK and obs.velocity_valid
                                             and obs.target_speed_mm_s <= self.cfg["settle_speed_mm_s"])))
        result = self.controller.solve(q, obs, self.z_top_mm, z, self.cfg["tilt_deg"], dt,
                                       descent=descent, v_z_ff_m_s=z_ff, xy_enabled=xy_enabled,
                                       min_tcp_z_mm=min_tcp_z_mm,
                                       alignment_min_tilt_deg=(self.cfg.get("static_pregrasp_min_tilt_deg")
                                                               if static_alignment else None))
        speed = self.controller.cfg["descent_speed_deg_s" if descent else "track_speed_deg_s"]
        return StateAction(ActionType.STREAM_JOINTS, result.q_next_deg,
                           boundary_braking=result.boundary_braking,
                           max_step_deg=min(ARM_STEP_CEILING_DEG, self.kin.max_step_deg, speed * dt))

    def step(self, now_s: float, q_deg: np.ndarray, q_dot_rad_s: np.ndarray,
             wrist_obs: WristObservation | None, ext_obs: ExternalCubeEstimate | None) -> StateAction:
        """用一帧反馈推进状态机，返回调用方应执行的 StateAction。

        now_s 为单调时间（s），q_deg 和 q_dot_rad_s 为前五轴反馈，单位为 deg
        和 rad/s。两路观测可缺失，平滑运动或抓取须回报完成后才发下一条动作。
        """
        now = now_s
        self.hover_trend_mm_s = None
        self.settle_blocker = None
        self.last_dual_camera_xy_diff_mm = None
        self.last_dual_camera_delta_xy_mm = None
        self.last_dual_camera_tool_delta_xy_mm = None
        self.last_speed_review = (SpeedReviewResult() if self.speed_review is not None
                                  and not self.static_descent else None)
        if self.state == State.DONE:
            return StateAction(ActionType.DONE)
        if self.state == State.ABORTED:
            return StateAction(ActionType.ABORT, reason=self._abort_reason)
        if self._pending is not None:
            return StateAction(ActionType.HOLD, reason="Action completion pending")
        if self._started is None:
            self._started = self._entered = now
        # 限制单帧积分周期，避免取流或处理时间抖动导致指令突跳。
        dt = self.nominal_dt if self._last_step is None else np.clip(
            now - self._last_step, self.nominal_dt * 0.5, self.nominal_dt * 2.0
        )
        self._last_step = now
        if not self.track_only and now - self._started > self.cfg["timeout_s"]:
            return self._abort(now, "M2.1 timed out")
        try:
            self.kin.check_step_safety(q_deg, q_deg, bounds=self.controller.bounds)
            return self._advance(now, q_deg, q_dot_rad_s, self._wrist(now, wrist_obs),
                                 self._external(now, ext_obs), float(dt))
        except (ValueError, np.linalg.LinAlgError) as error:
            return self._abort(now, str(error))

    def _advance(self, now: float, q: np.ndarray, q_dot: np.ndarray, obs: WristObservation | None,
                 ext: ExternalCubeEstimate | None, dt: float) -> StateAction:
        """按当前状态选择动作，输入为已过滤观测、关节反馈和本帧周期。"""
        cfg = self.cfg
        # 悬停等阶段平滑吸收测高变化，缓降期间锁定顶面，避免安全平面随噪声跳动。
        if self.fixed_z is None and ext is not None and self.state != State.IBVS_DESCENT:
            self.z_top_mm = (ext.top_z_base_mm if self.z_top_mm is None
                             else self.z_top_mm + min(1.0, dt / 0.15) * (ext.top_z_base_mm - self.z_top_mm))
        if self.state == State.ACQUIRE_HOVER:
            # 平滑运动阻塞 step。只从首个缺测决策计时，重获有效目标后清零。
            if self.z_top_mm is None or (self.fixed_z is not None and self.require_external and ext is None):
                if self._lost_since is None:
                    self._lost_since = now
                if not self.track_only and now - self._lost_since >= cfg["recovery_timeout_s"]:
                    return self._abort(now, "No fresh Gemini cube estimate for acquisition")
                return StateAction(ActionType.HOLD, reason="Waiting for Gemini cube")
            self._lost_since = None
            if ext is not None or obs is not None:
                center = ext.center_xyz_base_mm if ext is not None else obs.center_base_mm
                source = "external" if ext is not None else "wrist"
                target = np.r_[center[:2], self._hover_z()]
            elif self.fixed_z is not None:
                if self._search_done:
                    if not self.track_only and now - self._entered > cfg["recovery_timeout_s"]:
                        return self._abort(now, "Cube not visible from fixed-height search pose")
                    return StateAction(ActionType.HOLD)
                target = np.asarray(cfg["initial_search_xyz_mm"], dtype=float).copy()
                target[2] = self._hover_z()
                self._search_done = True
                return self._issue(StateAction(ActionType.SMOOTH_MOVE, self._ik(target, q),
                                               reason="Fixed-height search"))
            else:
                return StateAction(ActionType.HOLD)
            try:
                goal, prealign = self._initial_hover(target, q, ext)
            except ValueError:
                if not self.track_only:
                    raise
                return StateAction(ActionType.HOLD, reason="Waiting for a reachable hover target")
            return self._issue(StateAction(ActionType.SMOOTH_MOVE, goal, reason="Initial hover",
                                           hover_prealign=prealign,
                                           target_source=source, target_xy_mm=target[:2].copy()))

        tcp = self.kin.forward_tcp(q)[:3, 3]
        if self.state == State.LOST_RECOVERY:
            if not self.track_only and now - self._entered > cfg["recovery_timeout_s"]:
                return self._abort(now, "Lost-target recovery timed out")
            # 先在原 XY 抬回安全高度，再横向寻找目标。
            if tcp[2] < self._hover_z() - 2.0:
                retreat = self._ik(np.r_[tcp[:2], self._hover_z()], q)
                return self._issue(StateAction(ActionType.SMOOTH_MOVE, retreat, reason="Lost-target retreat"))
            if obs is not None and not obs.partial_occlusion and self.kin.point_in_workspace(obs.center_base_mm[:2]):
                self._transition(State.IBVS_TRACK, now, "Wrist target recovered")
                return self._stream(q, obs, self._hover_z(), dt, min_tcp_z_mm=self._hover_floor_z())
            if ext is not None:
                target = np.r_[ext.center_xyz_base_mm[:2], self._hover_z()]
                if (self._last_recovery_xyz is None or np.linalg.norm(target - self._last_recovery_xyz) > 8):
                    try:
                        goal = self._ik(target, q)
                    except ValueError:
                        return StateAction(ActionType.HOLD, reason="Waiting for a reachable recovery target")
                    self._last_recovery_xyz = target
                    return self._issue(StateAction(ActionType.SMOOTH_MOVE, goal, reason="External re-acquisition",
                                                   target_source="external", target_xy_mm=target[:2].copy()))
            return StateAction(ActionType.HOLD, reason="Waiting for a fresh recovery target")

        if self.state == State.IBVS_DESCENT:
            review = None if self.static_descent else self.speed_review
            fault = self._descent_fault(q, obs, ext, check_speed=review is None)
            last = self._last_descent_velocity_s
            if review is not None:
                if fault is None:
                    pending = review.pending_since is not None
                    verdict = review.update(now, obs.timestamp_s, obs.center_base_mm[:2], obs.target_speed_mm_s)
                    # 本轮可能切回跟踪或进入最终下探，换态清窗前保留实际判据。
                    self.last_speed_review = review.snapshot()
                    if verdict == "hold":
                        self._stable_since = None
                        self.controller.reset()
                        return StateAction(ActionType.HOLD, reason="Confirming wrist speed")
                    if verdict == "retreat":
                        trend_txt = "n/a" if review.trend is None else f"{review.trend:.1f}"
                        if review.last_reason == "review_timeout":
                            fault = (f"wrist speed review expired ({review.timeout:g}s, "
                                     f"inst={obs.target_speed_mm_s:.1f}, trend={trend_txt} mm/s)")
                        else:
                            fault = (f"wrist speed confirmed (inst={obs.target_speed_mm_s:.1f}, "
                                     f"trend={trend_txt} mm/s, limit {review.limit:g})")
                    elif pending:
                        # 不追赶暂停前的下降参考，也不改变起始移位锚点。
                        self._descent_z = tcp[2]
                elif review.pending_since is not None:
                    # 复核中失去连续观测时禁止再延长等待或恢复下降。
                    last = None
                else:
                    review.reset()
            # 短缺帧只允许原位等腕部，不能继续走。动态模式还需外置目标锁。
            if (obs is None and last is not None and now - last <= cfg["lost_s"]
                    and (self.static_descent or (
                        ext is not None and ext.timestamp_s is not None
                        and now - ext.timestamp_s <= cfg["wrist_max_age_s"] and self._descent_external is not None
                        and guarded_shift_mm(ext, self._descent_external) <= cfg["push_shift_mm"]))
                    and self._descent_anchor is not None
                    and np.linalg.norm(tcp[:2] - self._descent_anchor) <= cfg["max_descent_error_mm"]
                    and tcp[2] >= self.z_top_mm + cfg["pregrasp_clearance_mm"] - .8):
                self._stable_since = None
                self.controller.reset()
                return StateAction(ActionType.HOLD, reason="Waiting for wrist target" if self.static_descent
                                   else "Gemini tracking, waiting for wrist target")
            # 跟踪器在帧间隔过长或写前取消后重新建锁，首帧无法差分。
            # 仅允许近期连续缓降中的新帧原位等一次，不能用零速替代无效速度。
            if (fault == self._NO_VELOCITY and last is not None
                    and obs.timestamp_s > last and now - last <= cfg["lost_s"]):
                self._last_descent_velocity_s = None
                self._stable_since = None
                self.controller.reset()
                return StateAction(ActionType.HOLD, reason="Waiting for next wrist frame to measure velocity")
            if fault is not None:
                self._transition(State.IBVS_TRACK, now, f"Descent interrupted: {fault}")
                if tcp[2] < self._hover_z() - 2.0:
                    return self._retreat_to_hover(tcp, q, "Descent retreat")
                return StateAction(ActionType.HOLD, reason=fault)

            self._last_descent_velocity_s = obs.timestamp_s
            final_z = self.z_top_mm - cfg["grasp_depth_mm"]
            pregrasp_z = self.z_top_mm + cfg["pregrasp_clearance_mm"]
            error = np.linalg.norm(obs.center_base_mm[:2] - tcp[:2])
            # 单次最多推进一个标称周期。实测滞后时不累积欠下的下降行程，
            # 横向误差达到中断线的 60% 时先对中，同时撤掉下行前馈。
            ratio = max(0., 1. - (error / (0.6 * cfg["max_descent_error_mm"])) ** 2)
            speed = cfg["descent_speed_mm_s"] * min(1., self.nominal_dt / dt) * ratio
            self._descent_z = max(pregrasp_z, max(self._descent_z, tcp[2]) - speed * dt)
            ff = -min(speed, self.controller.cfg["lambda_z"] * max(tcp[2] - pregrasp_z, 0.0)) * 0.001
            # 预抓高度对准且机械臂已稳定。动态模式额外复核瞬时与趋势速度。
            trend_ok = review is None or (
                review.trend is not None and np.isfinite(review.trend) and review.trend <= cfg["settle_speed_mm_s"]
            )
            speed_ok = self.static_descent or (
                obs.velocity_valid and obs.target_speed_mm_s <= cfg["settle_speed_mm_s"] and trend_ok
            )
            # 静止块已对中时允许从略高处接入。末段按实测起点重新分段求解，
            # 不必贴着预抓高度反复调腕。下侧余量与最终夹取深度保持不变。
            above_mm = 2.0 if self.static_descent else .8
            tilt = np.rad2deg(self.kin.tilt_and_jacobian(q)[0])
            min_tilt = cfg["tilt_deg"] - self.kin.tilt_tol_deg
            if self.static_descent and self.grasp_tilt_deg is not None:
                # 远伸时肩轴预紧到顶，强追 25° 会让肘腕牺牲已对准的 XY。
                # 仅调整静止块预抓的下限。下探与抬升仍从实测位完整求解。
                min_tilt = cfg.get("static_pregrasp_min_tilt_deg", min_tilt)
            final_ready = (
                ("pregrasp_z", -.8 <= tcp[2] - pregrasp_z <= above_mm),
                ("pregrasp_xy", error <= cfg["settle_xy_mm"]),
                ("target_speed", speed_ok),
                ("arm_speed", np.linalg.norm(q_dot) < .1),
                ("tilt", min_tilt <= tilt <= cfg["tilt_deg"] + self.kin.tilt_tol_deg),
            )
            if self._settled(final_ready, now, cfg["final_settle_s"]):
                # 进入 FINAL_GRASP 锁点前硬校验双相机 XY 一致性，阻断未察觉手眼外参或机位偏置硬插碰块。
                if self.require_external:
                    ext_xy = (
                        ext.center_xyz_base_mm[:2]
                        if ext is not None
                        else (self._descent_external[:2] if self.static_descent and self._descent_external is not None else None)
                    )
                    dual = self._dual_camera_xy_metrics(q, obs, ext_xy)
                    if dual is not None:
                        diff_mm, delta_base, delta_tool = dual
                        self.last_dual_camera_xy_diff_mm = diff_mm
                        self.last_dual_camera_delta_xy_mm = delta_base
                        self.last_dual_camera_tool_delta_xy_mm = delta_tool
                        max_dual_mm = float(cfg.get("max_dual_camera_xy_diff_mm", 2.5))
                        if diff_mm > max_dual_mm:
                            return self._abort(
                                now,
                                f"Dual-camera XY mismatch {diff_mm:.2f} mm exceeds limit {max_dual_mm:g} mm "
                                f"(base dxy=[{delta_base[0]:+.2f}, {delta_base[1]:+.2f}] mm, "
                                f"tool dxy=[{delta_tool[0]:+.2f}, {delta_tool[1]:+.2f}] mm); "
                                f"check wrist hand-eye T_tool_cam or Gemini mount calibration",
                            )
                jaw_target, offset = None, 0.
                pre_path: tuple[np.ndarray, ...] = ()
                pre_z: float | None = None
                cube_xy: np.ndarray | None = None
                if self.grasp_tilt_deg is None:
                    plunge = self._plan_plunge(tcp, final_z, q)
                    lift = self._ik(np.r_[tcp[:2], self.z_top_mm + cfg["lift_mm"]], plunge[-1])
                    self._plunge_xy = tcp[:2].copy()
                elif self.static_descent and self.plunge_mode != "legacy":
                    pre_path, plunge, jaw_target, offset, target_xy, pre_z = self._plan_pre_tilt_plunge(
                        tcp, final_z, q, obs)
                    lift = self._lift_path[-1]
                    self._plunge_xy = target_xy.copy()
                    cube_xy = obs.center_base_mm[:2].copy()
                elif self.static_descent:
                    plunge, jaw_target, offset = self._plan_static_entry(tcp, final_z, q, obs)
                    lift = self._lift_path[-1]
                    self._plunge_xy = tcp[:2] + offset * jaw_target.fixed_normal_xy
                else:
                    plunge = self._plan_plunge(tcp, final_z, q, obs.base_yaw_deg)
                    lift = self._lift_path[-1]
                    self._plunge_xy = tcp[:2].copy()
                self._transition(State.FINAL_GRASP, now, "Settled at pregrasp height")
                return self._issue(StateAction(
                    ActionType.EXECUTE_GRASP, plunge[-1], lift,
                    fine=True, via_deg=plunge[:-1], lift_via_deg=self._lift_path[:-1],
                    target_xy_mm=self._plunge_xy.copy(), lift_inset_mm=self.lift_inset_mm,
                    jaw_target=jaw_target, jaw_offset_mm=offset,
                    pre_tilt_deg=pre_path[-1] if pre_path else None,
                    pre_tilt_via_deg=pre_path[:-1] if pre_path else (),
                    pre_tilt_z_mm=pre_z,
                    grasp_tilt_deg=self.last_grasp_tilt_deg,
                    grasp_yaw_deg=self.last_grasp_yaw_deg,
                    plunge_final_z_mm=float(final_z),
                    cube_xy_mm=cube_xy,
                ))
            return self._stream(q, obs, self._descent_z, dt, descent=True, z_ff=ff,
                                min_tcp_z_mm=pregrasp_z)

        # 指令净空不能保证实测净空。重力或关节饱和导致的持续掉高必须退出流式控制。
        if tcp[2] < self._hover_floor_z():
            if self._verify_retreat:
                return self._abort(now, f"TCP Z {tcp[2]:.2f} mm still below hover floor after retreat")
            self._stable_since = None
            return self._retreat_to_hover(tcp, q, "Below hover floor")
        self._verify_retreat = False

        if self.fixed_z is not None and self.require_external and ext is None:
            self.controller.reset()
            self.reset_settling()
            return StateAction(ActionType.HOLD, reason="Waiting for Gemini cube within table height tolerance")
        if obs is None:
            self.controller.reset()
            self.reset_settling()
            if self._lost_since is None:
                self._lost_since = now
            if now - self._lost_since >= cfg["lost_s"]:
                self._last_recovery_xyz = None
                reason = "Re-acquire wrist target via Gemini" if ext is not None else "Wrist target lost"
                self._transition(State.LOST_RECOVERY, now, reason)
            return StateAction(ActionType.HOLD, reason="Wrist target missing" if ext is None
                               else "Gemini tracking, waiting for wrist target")
        self._lost_since = None
        height_error = abs(tcp[2] - self._hover_z())
        error = np.linalg.norm(obs.center_base_mm[:2] - tcp[:2])
        settled = (
            ("track_only", not self.track_only),
            ("occlusion", not obs.partial_occlusion),
            ("orientation", obs.orientation_valid),
            ("target_speed", self._hover_speed_ok(obs)),
            ("gemini", not self.require_external or ext is not None),
            ("hover_xy", error <= self.hover_settle_xy_mm),
            ("hover_z", height_error < 1.5),
            ("yaw", abs(self.controller.roll_error(q, obs)) <= 3.0),
            ("workspace", self.kin.workspace_signed_margin_mm(obs.center_base_mm[:2]) >= cfg["min_grasp_margin_mm"]),
        )
        if self._settled(settled, now, cfg["settle_s"]):
            # 保存两路起始位置，供下降中检测被推或滑动。
            self._descent_anchor = obs.center_base_mm[:2].copy()
            self._descent_external = None if ext is None else ext.center_xyz_base_mm.copy()
            self._last_descent_velocity_s = obs.timestamp_s
            self._descent_z = self._hover_z()
            self._transition(State.IBVS_DESCENT, now, "Wrist target settled")
            if self.speed_review is not None and not self.static_descent:
                self.speed_review.seed(obs.timestamp_s, obs.center_base_mm[:2])
        return self._stream(q, obs, self._hover_z(), dt,
                            xy_enabled=tcp[2] >= self._hover_z() - 8.0,
                            min_tcp_z_mm=self._hover_floor_z())
