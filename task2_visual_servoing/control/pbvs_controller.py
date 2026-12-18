"""持物底面中心的五任务 Look-at-Both PBVS。"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.kinematics import Bounds, JOINTS, SO101Kinematics, wrap_angle_90
from ..core.servo_bus import ARM_STEP_CEILING_DEG, STREAM_FEEDBACK_LIMIT_DEG
from ..perception.cube_model_rgbd import CubePoseEstimate, rotation_z


@dataclass(frozen=True)
class BlueBottomPose:
    xyz_mm: np.ndarray
    yaw_deg: float
    offset_tool_mm: np.ndarray
    rotation_tool_cube: np.ndarray


@dataclass(frozen=True)
class PBVSCommand:
    q_next_deg: np.ndarray
    q_dot_rad_s: np.ndarray
    blue: BlueBottomPose
    xy_error_mm: float
    z_error_mm: float
    yaw_error_deg: float
    boundary_braking: bool
    max_step_deg: float = 0.0


def _deadband(value, width: float):
    return np.sign(value) * np.maximum(abs(value) - width, 0.)


class LookAtBothPBVSController:
    """融合外相机的视觉偏置和持物 FK，控制 XY、Z、俯角及偏航。"""

    def __init__(self, cfg: dict, kin: SO101Kinematics, bounds: Bounds | None = None, *,
                 nominal_bottom_offset_tool_mm: np.ndarray | None = None,
                 grasp_q_deg: np.ndarray | None = None, grasp_yaw_deg: float | None = None):
        stack = cfg["m22_stack"]
        self.cfg = stack["pbvs"]
        self.min_confidence = stack["state_machine"]["min_blue_confidence"]
        self.edge_mm = stack["cube_edge_mm"]
        self.kin = kin
        self.bounds = kin.bounds if bounds is None else bounds
        distance = self.edge_mm - cfg["state_machine"]["grasp_depth_mm"]
        self.nominal_rotation_tool = np.diag([1., -1., -1.])
        self.nominal_bottom_offset_tool_mm = np.array([0., 0., distance])
        if grasp_q_deg is not None:
            grasp_R = kin.forward_tool(grasp_q_deg)[:3, :3]
            yaw = kin.tool_yaw_deg(grasp_q_deg) if grasp_yaw_deg is None else grasp_yaw_deg
            self.nominal_rotation_tool = grasp_R.T @ rotation_z(yaw)
            self.nominal_bottom_offset_tool_mm = grasp_R.T @ [0., 0., -distance]
        if nominal_bottom_offset_tool_mm is not None:
            self.nominal_bottom_offset_tool_mm = np.asarray(nominal_bottom_offset_tool_mm, dtype=float)
        self._grasp_offset_tool_mm = np.zeros(3)
        self._grasp_yaw_offset_deg = 0.
        self._live_offset = None
        self._live_yaw_offset = None
        self._last_visual_stamp = None
        self.reset()

    def reset(self) -> None:
        """切态时清零速度，保留对同一夹持的估计。"""
        self.previous = np.zeros(5)
        self._cmd_ref_q: np.ndarray | None = None

    def _tool_yaw(self, q_deg: np.ndarray) -> float:
        return self.kin.tool_yaw_deg(q_deg)

    def observe_blue(self, q_deg: np.ndarray, blue_obs: CubePoseEstimate | None, dt: float) -> None:
        """用图像曝光时的关节角更新 tool 系持物偏置。"""
        self._live_offset = self._live_yaw_offset = None
        if blue_obs is None or blue_obs.confidence < self.min_confidence:
            return
        cfg = self.cfg
        tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)
        offset = tcp[:3, :3].T @ (blue_obs.bottom_center(self.edge_mm) - tcp[:3, 3])
        delta = offset - self.nominal_bottom_offset_tool_mm
        yaw = wrap_angle_90(blue_obs.yaw_deg - self._tool_yaw(q_deg))
        maximum = cfg["max_visual_offset_mm"]
        if np.linalg.norm(delta) > maximum * 1.5 or abs(yaw) > cfg["max_visual_yaw_offset_deg"] * 1.5:
            return
        self._live_offset = delta * min(1., maximum / max(1e-9, np.linalg.norm(delta)))
        self._live_yaw_offset = float(np.clip(yaw, -cfg["max_visual_yaw_offset_deg"],
                                              cfg["max_visual_yaw_offset_deg"]))
        if blue_obs.timestamp_s is None or blue_obs.timestamp_s != self._last_visual_stamp:
            if self._last_visual_stamp is not None and blue_obs.timestamp_s is not None:
                dt = np.clip(blue_obs.timestamp_s - self._last_visual_stamp, 0., .25)
            alpha = -np.expm1(-dt / cfg["grasp_offset_tau_s"])
            self._grasp_offset_tool_mm += alpha * (self._live_offset - self._grasp_offset_tool_mm)
            self._grasp_yaw_offset_deg += alpha * (self._live_yaw_offset - self._grasp_yaw_offset_deg)
            self._last_visual_stamp = blue_obs.timestamp_s

    @property
    def visual_available(self) -> bool:
        return self._live_offset is not None

    @property
    def yaw_offset_deg(self) -> float:
        if self._live_yaw_offset is None:
            return self._grasp_yaw_offset_deg
        return .8 * self._grasp_yaw_offset_deg + .2 * self._live_yaw_offset

    def blue_pose(self, q_deg: np.ndarray) -> BlueBottomPose:
        """用滤波偏置和最新可见帧估计当前持物底面。"""
        delta = self._grasp_offset_tool_mm if self._live_offset is None else (
            .8 * self._grasp_offset_tool_mm + .2 * self._live_offset)
        offset = self.nominal_bottom_offset_tool_mm + delta
        tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)
        yaw = self._tool_yaw(q_deg) + self.yaw_offset_deg
        rotation = self.nominal_rotation_tool @ rotation_z(self.yaw_offset_deg)
        return BlueBottomPose(tcp[:3, 3] + tcp[:3, :3] @ offset, yaw, offset, rotation)

    def model_tilt_rotation(self, q_deg: np.ndarray) -> np.ndarray:
        """返回应用到任意 RGB 偏航上的 FK 俯角先验。"""
        tcp = self.kin.forward_tool(q_deg)
        orientation = tcp[:3, :3] @ self.nominal_rotation_tool
        return orientation @ rotation_z(-self._tool_yaw(q_deg))

    def signed_tilt_and_jacobian(self, q_deg: np.ndarray) -> tuple[float, np.ndarray]:
        """绕肩轴的有符号俯角，在竖直目标处仍有连续导数（含底座调平与重力柔度链式法则）。"""
        frames, tool = self.kin.forward_chain(q_deg)
        axes = self.kin._axes_base(frames)
        up = np.array([0., 0., 1.])
        v = np.cross(axes[1], up)
        reach = tool[:2, 3] - frames[0, :2, 3]
        flip = -1.0 if v[:2] @ reach < 0 else 1.0
        v = flip * v
        v_norm = float(np.linalg.norm(v))
        radial = v / v_norm
        # axes[1] 随第 1 轴转动；当底座存在调平倾角时，radial 相对第 1 轴存在非零导数。
        dv_dq0 = flip * np.cross(np.cross(axes[0], axes[1]), up)
        dradial_dq0 = (dv_dq0 - (dv_dq0 @ radial) * radial) / v_norm
        z = tool[:3, 2]
        horizontal, vertical = float(z @ radial), float(-z[2])
        dz = np.cross(axes, z)
        dhoriz = dz @ radial
        dhoriz[0] += float(z @ dradial_dq0)
        derivative = (vertical * dhoriz + horizontal * dz[:, 2]) / (horizontal**2 + vertical**2)
        if self.kin._has_compliance:
            derivative = derivative @ self.kin._compliance_jacobian(q_deg)
        return float(np.arctan2(horizontal, vertical)), derivative

    def _brake(self, q_deg: np.ndarray, velocity: np.ndarray, blue: BlueBottomPose,
               J_blue: np.ndarray, dt: float) -> tuple[np.ndarray, bool]:
        cfg = self.cfg
        rows = []
        points = [(blue.xyz_mm, J_blue)]
        for offset in (self.kin.open_tcp_mm, self.kin.tcp_offset_mm):
            xyz = self.kin.forward_tcp(q_deg, offset)[:3, 3]
            if self.kin.workspace_signed_margin_mm(xyz[:2]) < cfg["workspace_margin_mm"]:
                points.append((xyz, self.kin.tcp_jacobian_base(q_deg, offset)))
        for xyz, jac in points:
            distance = self.kin.workspace_signed_margin_mm(xyz[:2])
            if distance < cfg["workspace_margin_mm"]:
                normal = self.kin.workspace_outward_normal(xyz[:2])
                rows.append((normal @ jac[:2], .0035 * max(0., distance - cfg["workspace_guard_mm"])))
        braked = False
        for _ in range(3):
            for row, limit in rows:
                excess = row @ velocity - limit
                if excess > 1e-9 and row @ row > 1e-12:
                    velocity = velocity - row * (excess / (row @ row))
                    braked = True
        room = self.bounds[1][4] - q_deg[4] if velocity[4] > 0 else q_deg[4] - self.bounds[0][4]
        roll_scale = np.clip(room / cfg["roll_brake_deg"], 0., 1.)
        # 同比限速以保留 DLS 的制动方向。
        if abs(velocity[4]) > 1e-6 and roll_scale < 1.:
            velocity *= max(roll_scale, min(1., np.deg2rad(max(0., room)) / (abs(velocity[4])*dt) * .10))
            braked = True
        return velocity, braked

    def lowest_bottom_z(self, q_deg: np.ndarray, blue: BlueBottomPose) -> float:
        tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)
        corners = self.kin.carried_bottom_corners_mm(blue.offset_tool_mm, blue.rotation_tool_cube)
        return float(np.min(corners @ tcp[2, :3] + tcp[2, 3]))

    def corner_drop_mm(self, q_deg: np.ndarray, blue: BlueBottomPose) -> float:
        return float(blue.xyz_mm[2] - self.lowest_bottom_z(q_deg, blue))

    def solve(self, q_deg: np.ndarray, green_obs: CubePoseEstimate, z_des_bottom_mm: float,
              tilt_des_deg: float, dt: float, *, blue_obs: CubePoseEstimate | None = None,
              blue_q_deg: np.ndarray | None = None, update_visual: bool = True, descent: bool = False,
              v_z_ff_m_s: float = 0., xy_enabled: bool = True,
              min_blue_bottom_z_mm: float | None = None,
              retreat_xy_mm: np.ndarray | None = None,
              blue_override: BlueBottomPose | None = None) -> PBVSCommand:
        """求下一帧角度，底面目标高度和硬下限以 base 系 mm 给定。"""
        if not 0. < dt <= .25:
            raise ValueError("Invalid PBVS timestep")
        cfg = self.cfg
        speed_deg_s = cfg["descent_speed_deg_s"] if descent else cfg["track_speed_deg_s"]
        max_step = self.kin.max_step_deg
        reference_limit = min(ARM_STEP_CEILING_DEG, max_step, speed_deg_s * dt)
        feedback_limit = max(reference_limit, STREAM_FEEDBACK_LIMIT_DEG)
        step_low = np.maximum(self.bounds[0], q_deg - feedback_limit)
        step_high = np.minimum(self.bounds[1], q_deg + feedback_limit)
        if self._cmd_ref_q is not None:
            step_low = np.maximum(step_low, self._cmd_ref_q - reference_limit)
            step_high = np.minimum(step_high, self._cmd_ref_q + reference_limit)
        if np.any(step_low > step_high):
            idx = int(np.argmax(step_low - step_high))
            ref = q_deg if self._cmd_ref_q is None else self._cmd_ref_q
            diff = abs(float(q_deg[idx] - ref[idx]))
            raise ValueError(
                f"PBVS feedback and previous reference speed intervals do not intersect on {JOINTS[idx]} "
                f"(actual={q_deg[idx]:.2f}°, ref={ref[idx]:.2f}°, diff={diff:.2f}°, "
                f"step_limit={reference_limit:.2f}°, feedback_limit={feedback_limit:.2f}°)")
        if update_visual:
            self.observe_blue(q_deg if blue_q_deg is None else blue_q_deg, blue_obs, dt)
        blue = self.blue_pose(q_deg) if blue_override is None else blue_override
        J_blue = self.kin.tcp_jacobian_base(q_deg, self.kin.tcp_offset_mm + blue.offset_tool_mm)
        tilt, J_tilt = self.signed_tilt_and_jacobian(q_deg)
        yaw, J_yaw = self.kin.tool_yaw_error_and_jacobian(q_deg, green_obs.yaw_deg - self.yaw_offset_deg)
        yaw_rate = -self.cfg["k_yaw"] * np.deg2rad(_deadband(yaw, self.cfg["yaw_deadband_deg"]))
        xy_error = green_obs.center_xyz_base_mm[:2] - blue.xyz_mm[:2]
        xy_task = xy_error if xy_enabled else (
            np.zeros(2) if retreat_xy_mm is None else retreat_xy_mm - blue.xyz_mm[:2])
        if not xy_enabled:
            yaw_rate = 0.
        xy_rate = .001 * cfg["k_xy"] * _deadband(xy_task, cfg["xy_deadband_mm"])
        z_error = z_des_bottom_mm - blue.xyz_mm[2]
        J = np.vstack((J_blue, J_tilt, J_yaw))
        weights = np.array(cfg["weights"])
        if not xy_enabled:
            weights[:2] *= 8.  # 回抬期间优先约束横向速度。
        rhs = np.r_[xy_rate, .001 * cfg["k_z"] * z_error + v_z_ff_m_s,
                    -cfg["k_tilt"] * (tilt - np.deg2rad(tilt_des_deg)), yaw_rate]
        weighted = J.T * weights
        normal = weighted @ J + cfg["damping"]**2 * np.eye(5)
        target = weighted @ rhs
        velocity = np.linalg.solve(normal, target)
        free = np.ones(5, dtype=bool)
        for _ in range(5):
            # 有效限位到最后可写 tick 的距离可能接近 0.088°。
            blocked = free & (((q_deg <= self.bounds[0]+.10) & (velocity < 0))
                              | ((q_deg >= self.bounds[1]-.10) & (velocity > 0)))
            if not blocked.any():
                break
            free[blocked] = False
            velocity[blocked] = 0.
            if not free[3]:
                # F4 到限位时仍保持底心的垂直通道，允许俯角暂时滞后。
                weights[3] = self.cfg["weights"][3] * .003
                weighted = J.T * weights
                normal = weighted @ J + cfg["damping"]**2 * np.eye(5)
                target = weighted @ rhs
            velocity[free] = np.linalg.solve(normal[np.ix_(free, free)], target[free])
        speed = np.deg2rad(speed_deg_s)
        velocity *= min(1., speed / max(1e-12, max(abs(velocity))))
        accel = np.deg2rad(cfg["max_accel_deg_s2"]) * dt
        alpha = -np.expm1(-dt / cfg["output_tau_s"])
        velocity = self.previous + np.clip(alpha * (velocity - self.previous), -accel, accel)
        velocity[~free] = 0.
        velocity, braked = self._brake(q_deg, velocity, blue, J_blue, dt)
        velocity *= min(1., min(speed, np.deg2rad(max_step) / dt) / max(1e-12, max(abs(velocity))))
        # 累积小于半个编码器 tick 的增量，反馈和净空始终使用实测关节角。
        feedback_origin = np.clip(q_deg, step_low, step_high)
        base_q = feedback_origin
        if self._cmd_ref_q is not None and not braked:
            base_q = np.where(free, self._cmd_ref_q, feedback_origin)
        for scale in (1., .5, .25, .125, 0.):
            origin = base_q if scale == 1. else feedback_origin
            candidate = np.clip(origin + np.rad2deg(velocity * dt * scale), step_low, step_high)
            try:
                if min_blue_bottom_z_mm is None:
                    self.kin.check_step_safety(q_deg, candidate, bounds=self.bounds, max_step_deg=feedback_limit)
                else:
                    self.kin.check_carried_cube_clearance(
                        q_deg, candidate, blue.offset_tool_mm, min_blue_bottom_z_mm,
                        bounds=self.bounds, max_step_deg=feedback_limit, cube_rotation_tool=blue.rotation_tool_cube)
                distance = self.kin.workspace_signed_margin_mm(blue.xyz_mm[:2])
                next_bottom = self.kin.forward_tcp(
                    candidate, self.kin.tcp_offset_mm + blue.offset_tool_mm)[:3, 3]
                if self.kin.workspace_signed_margin_mm(next_bottom[:2]) < min(distance, cfg["workspace_guard_mm"]) - 1e-7:
                    raise ValueError("Carried cube center would leave the workspace guard")
            except ValueError:
                braked = True
                continue
            if (retreat_xy_mm is not None and scale > 0. and
                    (next_bottom[2] < blue.xyz_mm[2]-1e-6
                     or np.linalg.norm(next_bottom[:2]-retreat_xy_mm) > 1.)):
                braked = True
                continue
            previous_ref = q_deg if self._cmd_ref_q is None else self._cmd_ref_q
            commanded_speed = np.deg2rad(candidate-previous_ref)/dt
            self._cmd_ref_q = candidate.copy()
            self.previous = np.deg2rad(candidate-origin) / dt
            return PBVSCommand(candidate, commanded_speed, blue, float(np.linalg.norm(xy_error)),
                               float(z_error), yaw, braked, reference_limit)
        raise ValueError("No safe PBVS step from current pose")


StackedPBVSController = LookAtBothPBVSController
