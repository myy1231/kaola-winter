"""持物底面中心的五任务 Look-at-Both PBVS。"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from ..core.kinematics import Bounds, JOINTS, RETREAT_RADIUS_MM, SO101Kinematics, wrap_angle_90
from ..core.servo_bus import ARM_STEP_CEILING_DEG, STREAM_FEEDBACK_LIMIT_DEG
from ..perception.cube_model_rgbd import CubePoseEstimate, rotation_z

PAUSE_TRIM_MAX_DEG = .45
PAUSE_STILL_DEG = .10  # 允许一轴先响应一个编码器刻度（约 0.088°）。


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
        self._uncalibrated_rotation_tool = self.nominal_rotation_tool.copy()
        self._uncalibrated_bottom_offset_tool_mm = self.nominal_bottom_offset_tool_mm.copy()
        self._grasp_offset_tool_mm = np.zeros(3)
        self._grasp_yaw_offset_deg = 0.
        self._yaw_initialized = False
        self._yaw_locked = False
        self._calibrated = False
        self._live_offset = None
        self._live_yaw_offset = None
        self._last_visual_stamp = None
        self.reset()

    def reset(self) -> None:
        """切态时清零速度，保留对同一夹持的估计。"""
        self.previous = np.zeros(5)
        self._cmd_ref_q: np.ndarray | None = None

    @staticmethod
    def _pause_bounds(q_deg: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        # F2/F3 承重方向另留一步克服静摩擦。下压方向和其余轴均只留一步。
        low = q_deg - ARM_STEP_CEILING_DEG
        low[1:3] -= ARM_STEP_CEILING_DEG
        return low, q_deg + ARM_STEP_CEILING_DEG

    def pause_saturation(self, q_deg: np.ndarray) -> tuple[int, int]:
        """暂停纠偏时肩肘各自触及的参考边界，负向为 -1，正向为 1。"""
        if self._cmd_ref_q is None:
            return (0, 0)
        low, high = self._pause_bounds(q_deg)
        return tuple(-1 if ref <= lo + PAUSE_STILL_DEG else 1 if ref >= hi - PAUSE_STILL_DEG else 0
                     for ref, lo, hi in zip(self._cmd_ref_q[1:3], low[1:3], high[1:3], strict=True))

    def reference_caught_up(self, q_deg: np.ndarray, *, pair_trim_deg: float = 0.) -> bool:
        """只比较未加承重前馈的 PBVS 参考，避免把静态预紧当作关节滞后。"""
        low, high = self._pause_bounds(q_deg)
        low[1] -= pair_trim_deg
        high[2] += pair_trim_deg
        return (self._cmd_ref_q is not None and np.all(self._cmd_ref_q >= low - 1e-8)
                and np.all(self._cmd_ref_q <= high + 1e-8))

    def _pause_pair_trim(self, candidate: np.ndarray, trim: float, blue: BlueBottomPose,
                         goal_xy: np.ndarray) -> np.ndarray:
        """只接受比原参考更接近目标、又不降低名义底心的肩肘配对微调。"""
        paired = candidate.copy()
        paired[1:3] += [-trim, trim]
        offset = self.kin.tcp_offset_mm + blue.offset_tool_mm
        nominal = self.kin.forward_tcp(candidate, offset)[:3, 3]
        adjusted = self.kin.forward_tcp(paired, offset)[:3, 3]
        if (adjusted[2] >= nominal[2] and np.linalg.norm(adjusted[:2] - goal_xy)
                < min(np.linalg.norm(nominal[:2] - goal_xy), np.linalg.norm(blue.xyz_mm[:2] - goal_xy))):
            return paired
        return candidate

    def _pause_origin(self, q: np.ndarray, nearest: np.ndarray, jac_z: np.ndarray) -> np.ndarray:
        """旧参考超前多步时，先撤下压分量，保留维持底心高度所需的上抬分量。"""
        if self._cmd_ref_q is None or np.array_equal(nearest, q):
            return nearest
        mm_per_deg = jac_z * (1000. * np.pi / 180.)
        dz = float(mm_per_deg @ (nearest - q))
        if dz >= 0.:
            return nearest
        # 只在上拍参考到本拍最近合法位置之间选取，不增加任何轴的领先量。
        remaining = self._cmd_ref_q - nearest
        support = np.where(mm_per_deg * remaining > 0., remaining, 0.)
        lift = float(mm_per_deg @ support)
        return nearest + support * min(1., (.05 - dz) / max(lift, 1e-9))

    @property
    def yaw_locked(self) -> bool:
        return self._yaw_locked

    @property
    def calibrated(self) -> bool:
        return self._calibrated

    def set_yaw_locked(self, locked: bool) -> None:
        """低位降落阶段锁定 tool-cube 相对偏航，抑制弱可见度下的 F5 偏航振荡。"""
        self._yaw_locked = bool(locked)
        if self._yaw_locked:
            self._live_yaw_offset = None

    def calibrate_held_pose(self, samples: list[tuple[np.ndarray, CubePoseEstimate]]) -> dict[str, object] | None:
        """静止窗口内至少五个一致的 6-DoF 拟合才能更新持物几何。"""
        max_surf = float(self.cfg.get("max_surface_residual_mm", 2.2))
        max_off = float(self.cfg["max_visual_offset_mm"])
        base_off = self._uncalibrated_bottom_offset_tool_mm
        base_rot = self._uncalibrated_rotation_tool
        offsets, rotations, accepted_indices = [], [], []
        for index, (q_deg, obs) in enumerate(samples):
            if (not obs.tilt_measured or obs.rotation_base_cube is None
                    or not np.isfinite(obs.rotation_base_cube).all()
                    or not np.isfinite(obs.edge_rmse_px) or obs.edge_rmse_px > 2.5
                    or (obs.surface_residual_median_mm is not None
                        and not 0.0 <= obs.surface_residual_median_mm <= max_surf)
                    or not obs.confidence >= self.min_confidence):
                continue
            tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)
            offset = tcp[:3, :3].T @ (obs.bottom_center(self.edge_mm) - tcp[:3, 3])
            if not np.linalg.norm(offset - base_off) <= max_off * 1.5:
                continue
            raw = tcp[:3, :3].T @ obs.rotation_base_cube
            rotation = max((raw @ rotation_z(k) for k in (0., 90., 180., 270.)),
                           key=lambda candidate: float(np.trace(candidate.T @ base_rot)))
            if rotation[:, 2] @ base_rot[:, 2] < np.cos(np.deg2rad(20.)):
                continue
            accepted_indices.append(index)
            offsets.append(offset)
            rotations.append(rotation)

        if len(offsets) < 5 or accepted_indices[-1] != len(samples) - 1:
            return None

        offsets = np.stack(offsets)
        rotations = Rotation.from_matrix(np.stack(rotations))
        ref_rotation = Rotation.from_matrix(base_rot)
        rotvecs = (ref_rotation.inv() * rotations).as_rotvec()
        median_rotation = ref_rotation * Rotation.from_rotvec(np.median(rotvecs, axis=0))
        pos_error = np.linalg.norm(offsets - np.median(offsets, axis=0), axis=1)
        rot_error_deg = np.rad2deg((median_rotation.inv() * rotations).magnitude())
        inliers = (pos_error <= 3.0) & (rot_error_deg <= 5.0)
        count = int(np.count_nonzero(inliers))
        if count < 5 or not inliers[-1]:
            return None

        off_med = np.median(offsets[inliers], axis=0)
        delta = off_med - base_off
        norm = float(np.linalg.norm(delta))
        if norm > max_off:
            off_med = base_off + delta * (max_off / norm)
        R_tool_cube = (ref_rotation * Rotation.from_rotvec(np.median(rotvecs[inliers], axis=0))).as_matrix()
        q_ref = samples[-1][0]
        R_base_cal = self.kin.forward_tool(q_ref)[:3, :3] @ R_tool_cube
        yaw_base_cal = float(np.rad2deg(np.arctan2(R_base_cal[1, 0], R_base_cal[0, 0])))
        yaw_report = wrap_angle_90(yaw_base_cal - self._tool_yaw(q_ref))
        tilt_cos = float(np.clip(R_tool_cube[:, 2] @ base_rot[:, 2], -1., 1.))

        self.nominal_rotation_tool = R_tool_cube
        self.nominal_bottom_offset_tool_mm = off_med
        self._grasp_offset_tool_mm = np.zeros(3)
        self._grasp_yaw_offset_deg = 0.
        self._yaw_initialized = True
        self._live_offset = None
        self._live_yaw_offset = None
        self._calibrated = True
        return {
            "samples": count,
            "tilt_samples": count,
            "grasp_depth_mm": round(float(self.edge_mm - off_med[2]), 2),
            "tilt_deg": round(float(np.rad2deg(np.arccos(tilt_cos))), 2),
            "yaw_offset_deg": round(float(yaw_report), 2),
            "offset_delta_mm": (off_med - base_off).round(2).tolist(),
            "position_spread_mm": round(float(pos_error[inliers].max()), 2),
            "rotation_spread_deg": round(float(rot_error_deg[inliers].max()), 2),
        }

    def _tool_yaw(self, q_deg: np.ndarray) -> float:
        return self.kin.tool_yaw_deg(q_deg)

    def _nominal_cube_yaw(self, q_deg: np.ndarray) -> float:
        R = self.kin.forward_tool(q_deg)[:3, :3] @ self.nominal_rotation_tool
        return float(np.rad2deg(np.arctan2(R[1, 0], R[0, 0])))

    def observe_blue(self, q_deg: np.ndarray, blue_obs: CubePoseEstimate | None, dt: float) -> None:
        """用图像曝光时的关节角更新 tool 系持物偏置。"""
        self._live_offset = self._live_yaw_offset = None
        if blue_obs is None or blue_obs.confidence < self.min_confidence:
            return
        cfg = self.cfg
        tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)
        offset = tcp[:3, :3].T @ (blue_obs.bottom_center(self.edge_mm) - tcp[:3, 3])
        delta = offset - self.nominal_bottom_offset_tool_mm
        yaw = float(wrap_angle_90(blue_obs.yaw_deg - self._nominal_cube_yaw(q_deg)))
        maximum = cfg["max_visual_offset_mm"]
        if np.linalg.norm(delta) > maximum * 1.5:
            return
        self._live_offset = delta * min(1., maximum / max(1e-9, np.linalg.norm(delta)))

        max_surf = float(cfg.get("max_surface_residual_mm", 2.2))
        max_yaw_jump = float(cfg.get("max_visual_yaw_offset_deg", 15.0))
        surf_ok = (blue_obs.surface_residual_median_mm is None
                   or blue_obs.surface_residual_median_mm <= max_surf)
        occluded_jump = (
            self._yaw_initialized
            and blue_obs.visible_edge_fraction < 0.50
            and abs(wrap_angle_90(yaw - self._grasp_yaw_offset_deg)) > max_yaw_jump
        )
        yaw_valid = (not self._yaw_locked) and surf_ok and (not occluded_jump)
        if yaw_valid:
            self._live_yaw_offset = yaw
        if blue_obs.timestamp_s is None or blue_obs.timestamp_s != self._last_visual_stamp:
            if self._last_visual_stamp is not None and blue_obs.timestamp_s is not None:
                dt = np.clip(blue_obs.timestamp_s - self._last_visual_stamp, 0., .25)
            alpha = -np.expm1(-dt / cfg["grasp_offset_tau_s"])
            self._grasp_offset_tool_mm += alpha * (self._live_offset - self._grasp_offset_tool_mm)
            if yaw_valid:
                if not self._yaw_initialized:
                    self._grasp_yaw_offset_deg = float(wrap_angle_90(alpha * self._live_yaw_offset))
                    self._yaw_initialized = True
                else:
                    diff = wrap_angle_90(self._live_yaw_offset - self._grasp_yaw_offset_deg)
                    self._grasp_yaw_offset_deg = float(wrap_angle_90(self._grasp_yaw_offset_deg + alpha * diff))
            self._last_visual_stamp = blue_obs.timestamp_s

    @property
    def visual_available(self) -> bool:
        return self._live_offset is not None

    @property
    def yaw_offset_deg(self) -> float:
        if self._live_yaw_offset is None:
            return self._grasp_yaw_offset_deg
        diff = wrap_angle_90(self._live_yaw_offset - self._grasp_yaw_offset_deg)
        return float(wrap_angle_90(self._grasp_yaw_offset_deg + .2 * diff))

    def blue_pose(self, q_deg: np.ndarray) -> BlueBottomPose:
        """用滤波偏置和最新可见帧估计当前持物底面。"""
        delta = self._grasp_offset_tool_mm if self._live_offset is None else (
            .8 * self._grasp_offset_tool_mm + .2 * self._live_offset)
        offset = self.nominal_bottom_offset_tool_mm + delta
        tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)
        rotation = self.nominal_rotation_tool @ rotation_z(self.yaw_offset_deg)
        R_base = tcp[:3, :3] @ rotation
        yaw = float(np.rad2deg(np.arctan2(R_base[1, 0], R_base[0, 0])))
        return BlueBottomPose(tcp[:3, 3] + tcp[:3, :3] @ offset, yaw, offset, rotation)

    def model_tilt_rotation(self, q_deg: np.ndarray) -> np.ndarray:
        """返回应用到任意 RGB 偏航上的 FK 俯角先验。"""
        tcp = self.kin.forward_tool(q_deg)
        orientation = tcp[:3, :3] @ self.nominal_rotation_tool
        nom_yaw = float(np.rad2deg(np.arctan2(orientation[1, 0], orientation[0, 0])))
        return orientation @ rotation_z(-nom_yaw)

    def tool_yaw_for_cube_yaw(self, q_deg: np.ndarray, cube_yaw_deg: float) -> float:
        """由期望方块偏航反算当前姿态对应的工具目标偏航（计入 3D 持物倾角与残差偏航）。"""
        return self._tool_yaw(q_deg) + (cube_yaw_deg - self.blue_pose(q_deg).yaw_deg)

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
              blue_override: BlueBottomPose | None = None, pause_descent: bool = False,
              pause_trim_deg: float = 0.) -> PBVSCommand:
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
        yaw_target_tool = self.tool_yaw_for_cube_yaw(q_deg, green_obs.yaw_deg)
        yaw, J_yaw = self.kin.tool_yaw_error_and_jacobian(q_deg, yaw_target_tool)
        yaw_rate = -self.cfg["k_yaw"] * np.deg2rad(_deadband(yaw, self.cfg["yaw_deadband_deg"]))
        xy_error = green_obs.center_xyz_base_mm[:2] - blue.xyz_mm[:2]
        xy_task = xy_error if xy_enabled else (
            np.zeros(2) if retreat_xy_mm is None else retreat_xy_mm - blue.xyz_mm[:2])
        correcting_retreat = retreat_xy_mm is not None and np.linalg.norm(xy_task) > RETREAT_RADIUS_MM
        if correcting_retreat:
            # 已经向绿块纠偏时，继续向目标靠近，避免拉回旧轴线。
            xy_task = xy_error
        if not xy_enabled:
            yaw_rate = 0.
        xy_rate = .001 * cfg["k_xy"] * _deadband(xy_task, cfg["xy_deadband_mm"])
        z_error = z_des_bottom_mm - blue.xyz_mm[2]
        if pause_descent:
            z_error = max(0., z_error)
            v_z_ff_m_s = 0.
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
        ref_q = q_deg if self._cmd_ref_q is None else self._cmd_ref_q
        for _ in range(5):
            # 有效限位到最后可写 tick 的距离可能接近 0.088°；静摩擦下实测角滞后于已贴限位的参考指令时也视为受阻。
            blocked = free & ((((q_deg <= self.bounds[0]+.10) | (ref_q <= self.bounds[0]+.10)) & (velocity < 0))
                              | (((q_deg >= self.bounds[1]-.10) | (ref_q >= self.bounds[1]-.10)) & (velocity > 0)))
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
        # 暂停时不再滤入上一拍的下降速度。参考与总线仍分别遵守相邻指令限步。
        previous = np.zeros(5) if pause_descent else self.previous
        velocity = previous + np.clip(alpha * (velocity - previous), -accel, accel)
        velocity[~free] = 0.
        velocity, braked = self._brake(q_deg, velocity, blue, J_blue, dt)
        velocity *= min(1., min(speed, np.deg2rad(max_step) / dt) / max(1e-12, max(abs(velocity))))
        # 累积小于半个编码器 tick 的增量，反馈和净空始终使用实测关节角。
        feedback_origin = np.clip(q_deg, step_low, step_high)
        base_q = feedback_origin
        if self._cmd_ref_q is not None and not braked:
            # 受限位阻挡的轴保持在裁剪后的参考指令，避免静摩擦下退回实测角引起限位附近反复抖动。
            base_q = np.clip(self._cmd_ref_q, step_low, step_high)
        trim = 0.
        if pause_descent:
            # 短周期内若一步退不回普通暂停范围，沿用原有的逐拍制动。
            pause_trim_deg = min(pause_trim_deg, PAUSE_TRIM_MAX_DEG, reference_limit)
            if not self.reference_caught_up(q_deg, pair_trim_deg=pause_trim_deg):
                # 超出暂停的跟随范围时只制动，下一拍重新评估。不能越过反馈安全界限。
                base_q = feedback_origin = np.clip(self._pause_origin(q_deg, feedback_origin, J_blue[2]),
                                                   step_low, step_high)
                velocity = np.zeros(5)
            else:
                low, high = self._pause_bounds(q_deg)
                # 两轴反向抵消升降。增量只用于已饱和且停滞的纠偏，不能逐拍累加。
                trim = min(pause_trim_deg, low[1] - step_low[1], step_high[2] - high[2])
                step_low = np.maximum(step_low, low)
                step_high = np.minimum(step_high, high)
        for scale in (1., .5, .25, .125, 0.):
            origin = base_q if scale == 1. else feedback_origin
            candidate = np.clip(origin + np.rad2deg(velocity * dt * scale), step_low, step_high)
            if trim > 0. and scale == 1. and candidate[1] == step_low[1] and candidate[2] == step_high[2]:
                candidate = self._pause_pair_trim(candidate, trim, blue, green_obs.center_xyz_base_mm[:2])
            if correcting_retreat and 0. < scale <= .25:
                # 腕部先行会抵消纠偏时，缩步回退再尝试保持腕部，仅由肩肘组抬升。
                candidate[3:] = feedback_origin[3:]
            try:
                if min_blue_bottom_z_mm is None:
                    self.kin.check_step_safety(q_deg, candidate, bounds=self.bounds, max_step_deg=feedback_limit)
                else:
                    self.kin.check_carried_cube_clearance(
                        q_deg, candidate, blue.offset_tool_mm, min_blue_bottom_z_mm,
                        bounds=self.bounds, max_step_deg=feedback_limit, cube_rotation_tool=blue.rotation_tool_cube,
                        dense_sampling=False)
                distance = self.kin.workspace_signed_margin_mm(blue.xyz_mm[:2])
                next_bottom = self.kin.forward_tcp(
                    candidate, self.kin.tcp_offset_mm + blue.offset_tool_mm)[:3, 3]
                if self.kin.workspace_signed_margin_mm(next_bottom[:2]) < min(distance, cfg["workspace_guard_mm"]) - 1e-7:
                    raise ValueError("Carried cube center would leave the workspace guard")
                if retreat_xy_mm is not None:
                    self.kin.check_retreat_channel(
                        q_deg, candidate, self.kin.tcp_offset_mm + blue.offset_tool_mm,
                        retreat_xy_mm, green_obs.center_xyz_base_mm[:2], check_async=True,
                        min_bottom_z_mm=min_blue_bottom_z_mm, cube_rotation_tool=blue.rotation_tool_cube)
            except ValueError:
                braked = True
                continue
            if pause_descent and scale > 0. and next_bottom[2] < blue.xyz_mm[2] - .05:
                # 退到最接近反馈的合法参考；旧参考超前多步时仍须逐拍制动。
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
