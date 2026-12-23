"""M2.1 腕部 IBVS 的 5 任务堆栈加权 DLS，求解五轴的下一帧位置指令。"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..core.kinematics import SO101Kinematics, Bounds, interaction_xy
from ..core.servo_bus import ARM_STEP_CEILING_DEG, STREAM_FEEDBACK_LIMIT_DEG
from ..perception.wrist_tracker import WristObservation

IBVS_REF_LEAD_LIMIT_DEG = 2.2
IBVS_ROLL_BRANCH_ENTER_MARGIN_DEG = 1.5
IBVS_ROLL_BRANCH_EXIT_MARGIN_DEG = 4.5
IBVS_ROLL_BRANCH_GAIN_MARGIN_DEG = 5.0


@dataclass(frozen=True)
class IBVSCommand:
    """下一帧角度（deg）、实际采用的速度（rad/s）和误差诊断（px、deg）。"""

    q_next_deg: np.ndarray
    q_dot_rad_s: np.ndarray
    error_px: float
    yaw_error_deg: float
    boundary_braking: bool


class StackedIBVSController:
    """联合跟踪图像 XY、高度、俯角和偏航，并在积分后验证候选关节步。"""

    def __init__(self, cfg: dict, kin: SO101Kinematics, bounds: Bounds | None = None):
        self.cfg = cfg["ibvs"]
        self.kin = kin
        self.bounds = kin.bounds if bounds is None else bounds
        self.weight = np.asarray(self.cfg["weights"], dtype=float)
        self.reset()

    def reset(self) -> None:
        """清零上一帧速度和累积命令参考，避免跨状态或重新获取目标后沿用旧指令。"""
        self.previous = np.zeros(5)
        self._cmd_ref_q: np.ndarray | None = None
        self._roll_branch_latched = False

    @staticmethod
    def _yaw_edges(rotation: np.ndarray, base_yaw_deg: float) -> list[tuple[float, np.ndarray, np.ndarray]]:
        # 把两条正交边投到 tool 的 XY 平面；误差均落在 [-90, 90) deg。
        angles = np.deg2rad(base_yaw_deg + np.array([0.0, 90.0]))
        edges = np.column_stack((np.cos(angles), np.sin(angles), [0.0, 0.0]))
        projected = edges @ rotation[:, :2]
        errors = (np.rad2deg(np.arctan2(projected[:, 1], projected[:, 0])) + 90.0) % 180.0 - 90.0
        return [(float(errors[i]), edges[i], projected[i]) for i in range(2)]

    @classmethod
    def _yaw_edge(cls, rotation: np.ndarray, base_yaw_deg: float) -> tuple[float, np.ndarray, np.ndarray]:
        # 默认选最接近夹爪对齐轴的一条边，雅可比只对当前选中的边求导。
        return min(cls._yaw_edges(rotation, base_yaw_deg), key=lambda item: abs(item[0]))

    @staticmethod
    def _edge_yaw_jacobian(rotation: np.ndarray, axes: np.ndarray,
                           edge: np.ndarray, projected: np.ndarray) -> np.ndarray:
        x, y = projected
        dx = np.cross(axes, rotation[:, 0]) @ edge
        dy = np.cross(axes, rotation[:, 1]) @ edge
        return (x * dy - y * dx) / max(x * x + y * y, 1e-12)

    def roll_error(self, q_deg: np.ndarray, obs: WristObservation) -> float:
        """用已校正透视的顶面边求偏航误差（deg），供抓取门限判断。"""
        return self.roll_error_for_yaw(q_deg, obs.base_yaw_deg)

    def roll_error_for_yaw(self, q_deg: np.ndarray, base_yaw_deg: float) -> float:
        """给定基座系方块偏航，返回投影到工具平面的最近边误差（deg）。"""
        return self._yaw_edge(self.kin.forward_tool(q_deg)[:3, :3], base_yaw_deg)[0]

    def yaw_error_and_jacobian(self, q_deg: np.ndarray, obs: WristObservation) -> tuple[float, np.ndarray]:
        """返回偏航误差（deg）和五轴导数（误差 rad / 电机 rad）。"""
        rotation, axes = self.kin.tool_rotation_and_axes(q_deg)
        error, edge, projected = self._yaw_edge(rotation, obs.base_yaw_deg)
        return error, self._edge_yaw_jacobian(rotation, axes, edge, projected)

    def _yaw_task(self, q_deg: np.ndarray, obs: WristObservation, *,
                  allow_branch_switch: bool) -> tuple[float, np.ndarray]:
        """求偏航任务误差与雅可比；悬停跟踪时若最短边将触/越 F5 限位则切到安全的正交等价边。"""
        rotation, axes = self.kin.tool_rotation_and_axes(q_deg)
        candidates = self._yaw_edges(rotation, obs.base_yaw_deg)
        short_item, alt_item = sorted(candidates, key=lambda item: abs(item[0]))
        short_err, short_edge, short_proj = short_item
        short_jac = self._edge_yaw_jacobian(rotation, axes, short_edge, short_proj)
        if not allow_branch_switch:
            self._roll_branch_latched = False
            return short_err, short_jac

        alt_err, alt_edge, alt_proj = alt_item
        alt_jac = self._edge_yaw_jacobian(rotation, axes, alt_edge, alt_proj)
        if abs(short_jac[4]) <= 0.3 or abs(alt_jac[4]) <= 0.3:
            self._roll_branch_latched = False
            return short_err, short_jac

        low, high = float(self.bounds[0][4]), float(self.bounds[1][4])
        short_target = float(q_deg[4]) - short_err / float(short_jac[4])
        alt_target = float(q_deg[4]) - alt_err / float(alt_jac[4])
        short_margin = min(short_target - low, high - short_target)
        alt_margin = min(alt_target - low, high - alt_target)
        threshold = (IBVS_ROLL_BRANCH_EXIT_MARGIN_DEG
                     if self._roll_branch_latched else IBVS_ROLL_BRANCH_ENTER_MARGIN_DEG)
        if (short_margin < threshold
                and alt_margin >= max(IBVS_ROLL_BRANCH_EXIT_MARGIN_DEG,
                                      short_margin + IBVS_ROLL_BRANCH_GAIN_MARGIN_DEG)):
            self._roll_branch_latched = True
            return alt_err, alt_jac
        self._roll_branch_latched = False
        return short_err, short_jac

    def _brake(self, q_deg: np.ndarray, velocity: np.ndarray, tcp: np.ndarray,
               Jtcp: np.ndarray) -> tuple[np.ndarray, bool]:
        """在 base 工作区边缘限制 TCP 朝外法向速度（m/s），通过修正关节速度（rad/s）实现。"""
        margin = self.cfg["workspace_margin_mm"]
        guard = self.cfg["workspace_guard_mm"]
        closed_tcp = self.kin.forward_tcp(q_deg, self.kin.tcp_offset_mm)[:3, 3]
        closed_jac = (self.kin.tcp_jacobian_base(q_deg, self.kin.tcp_offset_mm)
                      if self.kin.workspace_signed_margin_mm(closed_tcp[:2]) < margin + 5 else Jtcp)
        rows, limits = [], []
        for point, jac in ((tcp, Jtcp), (closed_tcp, closed_jac)):
            distance = self.kin.workspace_signed_margin_mm(point[:2])
            if distance >= margin:
                continue
            rows.append(self.kin.workspace_outward_normal(point[:2]) @ jac[:2])
            # 朝外速度上限随可用净距线性缩小，使 TCP 渐近于内侧预留边界。
            # 只削减超限的法向分量，仍可沿边缘走或向工作区内退。
            limits.append(max(0.0, distance - guard) * 0.001 * 3.5)
        braked = False
        for _ in range(3):
            for row, limit in zip(rows, limits, strict=True):
                excess = float(row @ velocity) - limit
                norm_sq = float(row @ row)
                if excess > 1e-9 and norm_sq > 1e-12:
                    velocity = velocity - row * (excess / norm_sq)
                    braked = True
        return velocity, braked

    def solve(self, q_deg: np.ndarray, wrist_obs: WristObservation, z_top_mm: float, z_des_mm: float,
              tilt_des_deg: float, dt: float, *, descent: bool = False, v_z_ff_m_s: float = 0.0,
              xy_enabled: bool = True, min_tcp_z_mm: float | None = None,
              alignment_min_tilt_deg: float | None = None) -> IBVSCommand:
        """用腕部观测和当前五轴角度（deg）解一次 5 任务加权 DLS。

        顶面、期望 TCP 和可选下限高度均为 base 系 Z（mm），俯角为 deg，
        步进周期为 s，高度速度前馈为 m/s。返回通过几何检查的下一帧关节角
        和积分后实际采用的速度。缓降使用独立速度上限，退避可关闭 XY 追踪输入。
        """
        cfg = self.cfg
        if not 0 < dt <= 0.25:
            raise ValueError("Invalid IBVS timestep")
        camera, tcp, Jc, Jtcp, tilt, Jtilt = self.kin.task_geometry(q_deg)
        desired = self.kin.desired_wrist_feature(q_deg, z_top_mm)
        # 观测中心由曝光时刻的姿态反投影得到，重投影到当前 camera，
        # 使观测点和当前期望点在同一姿态下相减。
        point = camera[:3, :3].T @ (wrist_obs.center_base_mm - camera[:3, 3])
        if point[2] <= 0:
            raise ValueError("Wrist target is behind the current camera")
        observed_xy = point[:2] / point[2]
        e_xy = observed_xy - desired.xy
        err_px = float(np.linalg.norm(e_xy * self.kin.focal))
        gain = cfg["lambda_min"] + (cfg["lambda_max"] - cfg["lambda_min"]) * min(
            1.0, err_px / cfg["adaptive_err_px"]
        )
        # 远处用较高增益追目标，近处用软死区压低噪声引起的抖动，并保留微调能力。
        deadband = max(0.05, 1.0 - (cfg["deadband_px"] / max(err_px, 1e-9)) ** 2)
        # 局部遮挡时悬停只做低增益位置修正。测速未恢复时禁用目标运动前馈。
        if wrist_obs.partial_occlusion:
            gain *= cfg["occluded_position_scale"]
        s_dot_des = -gain * deadband * e_xy
        if wrist_obs.velocity_valid and not wrist_obs.partial_occlusion:
            s_dot_des -= cfg["k_ff"] * wrist_obs.s_dot_ext
        if not xy_enabled:
            s_dot_des = np.zeros(2)
        J_img = interaction_xy(*observed_xy, point[2] * 0.001) @ Jc
        J_star = self.kin.desired_xy_jacobian(camera, tcp, Jc, Jtcp, z_top_mm)
        # 期望绿十字也随斜装相机和 TCP 移动。误差是观测减期望，故 J_err = J_img - J_star。
        J_err = J_img - J_star

        yaw_error, J_yaw = self._yaw_task(
            q_deg, wrist_obs,
            allow_branch_switch=xy_enabled and not descent and wrist_obs.orientation_valid,
        )
        yaw_dot = 0.0
        if xy_enabled and wrist_obs.orientation_valid:
            if abs(yaw_error) > cfg["yaw_deadband_deg"]:
                yaw_dot = -cfg["lambda_roll"] * np.deg2rad(yaw_error)
                motor_direction = yaw_dot * J_yaw[4]
                room = (self.bounds[1][4] - q_deg[4] if motor_direction > 0
                        else q_deg[4] - self.bounds[0][4])
                yaw_dot *= np.clip(room / cfg["roll_brake_deg"], 0.0, 1.0)
        else:
            # 无可靠边缘时把第五项换成 F5 零速度软约束，避免夹爪追随错误朝向。
            J_yaw = np.array([0.0, 0.0, 0.0, 0.0, 1.0])

        # 依次堆叠归一化图像 x、y、base 高度、俯角和偏航。
        # 默认 weights[2] = 20 优先满足高度任务，减少水平追踪牵连 Z 引起的净空损失。
        J = np.vstack((J_err, Jtcp[2], Jtilt, J_yaw))
        rhs = np.r_[s_dot_des, -cfg["lambda_z"] * (tcp[2] - z_des_mm) * 0.001 + v_z_ff_m_s,
                    -cfg["lambda_tilt"] * (tilt - np.deg2rad(tilt_des_deg)), yaw_dot]
        # 阻尼限制近奇异姿态的速度放大，各轴再等比限速以保留求解方向。
        weighted = J.T * self.weight
        regularizer = cfg["damping"] ** 2 * np.eye(5)
        velocity = np.linalg.solve(weighted @ J + regularizer, weighted @ rhs)
        # 远伸时 F4 可能已顶住上限，实测仍因静差留有几拍假余量。按积分参考计算
        # 剩余行程，避免单独裁掉腕俯仰后，肩肘仍按腕部能继续转动的假设下压。
        ref = q_deg if self._cmd_ref_q is None else self._cmd_ref_q
        wrist_room = max(0., self.bounds[1][3] - ref[3])
        wrist_max = np.deg2rad(wrist_room) / dt
        shoulder_room = max(0., ref[1] - q_deg[1] + IBVS_REF_LEAD_LIMIT_DEG)
        shoulder_min = -np.deg2rad(shoulder_room) / dt
        fixed = []
        # 每次固定一轴，重解后另一轴也可能触限。F2 的限制只针对已有预紧参考。
        while len(fixed) < 2:
            if 3 not in fixed and wrist_room < ARM_STEP_CEILING_DEG and velocity[3] > wrist_max:
                fixed.append(3)
                velocity[3] = wrist_max
            elif 1 not in fixed and self._cmd_ref_q is not None and velocity[1] < shoulder_min:
                fixed.append(1)
                velocity[1] = shoulder_min
            else:
                break
            free = [i for i in range(5) if i not in fixed]
            # 保留俯角目标，腕部顶限时优先保高度和对中。末段俯角验收仍由状态机独立检查。
            # 静止目标悬停时，F2 已无上行余量。若俯角仍在可用范围内，
            # 跨过标称俯角容差时不要突然恢复全权重，避免 F4 来回摆动而无法对中。
            static_alignment = (1 in fixed and alignment_min_tilt_deg is not None
                                and alignment_min_tilt_deg <= np.rad2deg(tilt) <= tilt_des_deg)
            if static_alignment:
                weighted[:, 3] = J[3] * self.weight[3] * .04
            elif 3 in fixed or abs(np.rad2deg(tilt) - tilt_des_deg) < self.kin.tilt_tol_deg:
                weighted[:, 3] = J[3] * self.weight[3] * 0.25
            residual = rhs - J[:, fixed] @ velocity[fixed]
            velocity[free] = np.linalg.solve(
                weighted[free] @ J[:, free] + regularizer[np.ix_(free, free)], weighted[free] @ residual)
        speed = np.deg2rad(cfg["descent_speed_deg_s"] if descent else cfg["track_speed_deg_s"])
        velocity *= min(1.0, speed / max(np.max(abs(velocity)), 1e-12))
        accel_step = np.deg2rad(cfg["max_accel_deg_s2"]) * dt
        # 低通与加速度限幅平滑帧间指令，边界制动随后约束外向速度。
        alpha = dt / (cfg["output_tau_s"] + dt)
        velocity = self.previous + np.clip(alpha * (velocity - self.previous), -accel_step, accel_step)
        velocity, braked = self._brake(q_deg, velocity, tcp, Jtcp)
        max_step = self.kin.max_step_deg
        reference_limit = min(ARM_STEP_CEILING_DEG, max_step, np.rad2deg(speed) * dt)
        lead_limit = max(reference_limit, min(STREAM_FEEDBACK_LIMIT_DEG, IBVS_REF_LEAD_LIMIT_DEG))
        velocity *= min(1.0, min(speed, np.deg2rad(reference_limit) / dt) / max(np.max(abs(velocity)), 1e-12))

        self.kin.check_step_safety(q_deg, q_deg, bounds=self.bounds)
        low, high = self.bounds
        step_low = np.maximum(low, q_deg - lead_limit)
        step_high = np.minimum(high, q_deg + lead_limit)
        if self._cmd_ref_q is not None:
            ref_low = np.maximum(step_low, self._cmd_ref_q - reference_limit)
            ref_high = np.minimum(step_high, self._cmd_ref_q + reference_limit)
            overlap = ref_low <= ref_high
            step_low = np.where(overlap, ref_low, step_low)
            step_high = np.where(overlap, ref_high, step_high)
        feedback_origin = np.clip(q_deg, step_low, step_high)
        # 累积小于静摩擦门槛与半个 tick 的增量，抗重力静差；边界制动或缩短步长时回退到实测原点。
        base_q = (feedback_origin if self._cmd_ref_q is None or braked
                  else np.clip(self._cmd_ref_q, step_low, step_high))
        # 完整步不可行就缩短，直到找到经过净空检查的步长，必要时原地保持。
        for scale in (1.0, 0.5, 0.25, 0.125, 0.0):
            origin = base_q if scale == 1.0 else feedback_origin
            candidate = np.clip(origin + np.rad2deg(velocity * dt * scale), step_low, step_high)
            if min_tcp_z_mm is not None and scale > 0:
                floor_z = min(min_tcp_z_mm, tcp[2])
                step_q = np.clip(q_deg + np.rad2deg(velocity * dt * scale), low, high)
                step_z = float(self.kin.forward_tcp(step_q)[2, 3])
                cand_z = float(self.kin.forward_tcp(candidate)[2, 3])
                # 实测高于下限时允许累积参考留出有限静摩擦预紧，贴近或低于下限时严禁任何向下步进。
                candidate_floor = min_tcp_z_mm - 8.0 if tcp[2] > min_tcp_z_mm + 0.1 else floor_z
                if step_z < floor_z - 1e-7 or cand_z < candidate_floor - 1e-7:
                    continue
            try:
                self.kin.check_step_safety(q_deg, candidate, bounds=self.bounds, max_step_deg=lead_limit)
            except ValueError:
                braked = True
                continue
            previous_ref = q_deg if self._cmd_ref_q is None else self._cmd_ref_q
            self._cmd_ref_q = candidate.copy()
            self.previous = np.deg2rad(candidate - origin) / dt
            return IBVSCommand(candidate, np.deg2rad(candidate - previous_ref) / dt, err_px, yaw_error, braked)
        raise RuntimeError("No safe IBVS step from current pose")
