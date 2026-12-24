"""SO-101 正逆运动学、腕部投影、任务雅可比和桌面几何护栏。"""

from __future__ import annotations

from functools import lru_cache
from itertools import product
from pathlib import Path
from typing import NamedTuple
import warnings
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from ..config.loader import validate_local_pan_correction

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
LINKS = ("shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link")
MOTORS = (*JOINTS, "gripper")
Bounds = tuple[np.ndarray, np.ndarray]
RETREAT_RADIUS_MM = 2.
RETREAT_MAX_RADIUS_MM = 6.


def retreat_xy_allowed(xy: np.ndarray, axis: np.ndarray, green: np.ndarray | None,
                       previous: np.ndarray | None = None) -> bool:
    """底心可在通道内横移，通道外须沿途靠近锁定绿块。坐标均为 base 系 XY，单位 mm。"""
    radius = np.linalg.norm(xy - axis)
    if radius <= RETREAT_RADIUS_MM:
        return True
    if green is None or not np.isfinite(radius) or radius > RETREAT_MAX_RADIUS_MM:
        return False
    error = xy - green
    if not np.isfinite(green).all() or np.linalg.norm(error) >= np.linalg.norm(axis - green):
        return False
    # 线段终点仍在靠近或垂直保持。越过最近点后即使优于起点，也不能继续横移。
    return previous is None or float(error @ (xy - previous)) <= 1e-8


class JawTarget(NamedTuple):
    """静止方块顶面中心（base mm）和朝固定指一侧的水平面法向。"""

    top_mm: np.ndarray
    fixed_normal_xy: np.ndarray


class JawGaps(NamedTuple):
    """指尖相对各自侧面的横向余量和相对顶面的高度，单位 mm。"""

    fixed_side: float
    moving_side: float
    fixed_above: float
    moving_above: float

    @property
    def minimum_mm(self) -> float:
        # 每个指尖可从侧面或顶面分离。取较大的分离量作为保守下界。
        return min(max(self.fixed_side, self.fixed_above), max(self.moving_side, self.moving_above))


def wrap_angle_90(angle_deg: float) -> float:
    """将方块偏航差折叠至 [-45°, 45°)。"""
    return float((angle_deg + 45.0) % 90.0 - 45.0)


class WristFeature(NamedTuple):
    """归一化期望点、理想与畸变像素（px），以及 camera 光轴深度（m）。"""

    xy: np.ndarray
    uv: np.ndarray
    uv_dist: np.ndarray
    z_cam_m: float


@lru_cache(maxsize=4)
def _load_chain(path: Path) -> tuple:
    """缓存 URDF 串联链，读取固定变换、转轴和限位，平移换算到 mm。"""
    root = ET.parse(path).getroot()
    chain = []
    parent = "base_link"
    for name in (*JOINTS, "gripper_frame_joint"):
        node = root.find(f"joint[@name='{name}']")
        if node is None or node.find("parent").get("link") != parent:
            raise ValueError(f"Invalid URDF chain at {name}")
        parent = node.find("child").get("link")
        origin = node.find("origin")
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
        T[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ") * 1000.0
        axis = np.fromstring(node.find("axis").get("xyz"), sep=" ")
        limit = node.find("limit")
        bounds = None
        if name in JOINTS:
            axis /= np.linalg.norm(axis)
            bounds = np.rad2deg([float(limit.get("lower")), float(limit.get("upper"))])
        chain.append((T, axis, bounds))
    return tuple(chain)


@lru_cache(maxsize=4)
def _load_inertials(path: Path) -> tuple[np.ndarray, np.ndarray]:
    """读取五根运动连杆的质量（kg）和局部质心（m），供重力柔度补偿使用。"""
    root = ET.parse(path).getroot()
    masses, coms = [], []
    for name in LINKS:
        inertial = root.find(f"link[@name='{name}']/inertial")
        if inertial is None:
            raise ValueError(f"Missing URDF inertial for {name}")
        masses.append(float(inertial.find("mass").get("value")))
        coms.append(np.fromstring(inertial.find("origin").get("xyz"), sep=" "))
    return np.asarray(masses, dtype=float), np.asarray(coms, dtype=float)


def _validate_joint_axis_tilt_deg(raw_tilt) -> np.ndarray:
    """校验可选五轴关节非正交静态倾角 (5, 2)（单位 deg，绕各关节局部 X/Y 轴）。"""
    if raw_tilt is None:
        return np.zeros((5, 2), dtype=float)
    if isinstance(raw_tilt, np.ndarray):
        if raw_tilt.dtype == bool or raw_tilt.shape != (5, 2):
            raise ValueError("joint_axis_tilt_deg requires a (5, 2) array of finite numbers")
        tilts = raw_tilt.astype(float, copy=True)
    else:
        if (not isinstance(raw_tilt, (list, tuple)) or len(raw_tilt) != 5
                or any(not isinstance(row, (list, tuple)) or len(row) != 2 for row in raw_tilt)):
            raise ValueError("joint_axis_tilt_deg requires a (5, 2) array of finite numbers")
        for row in raw_tilt:
            for value in row:
                if isinstance(value, (bool, np.bool_)) or not isinstance(value, (int, float, np.integer, np.floating)):
                    raise ValueError("joint_axis_tilt_deg requires a (5, 2) array of finite numbers")
        tilts = np.asarray(raw_tilt, dtype=float)
    if not np.isfinite(tilts).all() or np.any(np.abs(tilts) > 10.0):
        raise ValueError("joint_axis_tilt_deg values must be finite and within [-10, 10] deg")
    return tilts


def _apply_joint_axis_tilts(base_chain: tuple, tilts_deg: np.ndarray) -> tuple:
    """将各关节绕局部 X/Y 轴的静态非正交倾角右乘到串联链副本（绝不修改 lru_cache 原对象）。"""
    if not np.any(tilts_deg != 0.0):
        return base_chain
    tilted = []
    for index, (origin, axis, bounds) in enumerate(base_chain):
        if index < 5 and np.any(tilts_deg[index] != 0.0):
            rx, ry = np.deg2rad(tilts_deg[index])
            origin_copy = origin.copy()
            origin_copy[:3, :3] = origin_copy[:3, :3] @ Rotation.from_rotvec([rx, ry, 0.0]).as_matrix()
            tilted.append((origin_copy, axis, bounds))
        else:
            tilted.append((origin, axis, bounds))
    return tuple(tilted)


def _validate_rigid_transform(matrix, name: str) -> np.ndarray:
    T = np.asarray(matrix, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError(f"Invalid {name}")
    rotation = T[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6)
            or not np.isclose(np.linalg.det(rotation), 1.0, atol=1e-6)
            or not np.allclose(T[3], [0, 0, 0, 1], atol=1e-9)):
        raise ValueError(f"Invalid {name}")
    return T


def interaction_xy(x: float, y: float, z_m: float) -> np.ndarray:
    """返回点特征交互矩阵 Ls（2×6），输入为去畸变归一化坐标和正光轴深度（m）。

    Ls 将 camera 系的相机自身速度 [v（m/s）, ω（rad/s）] 映射为固定场景点
    在归一化平面上的坐标变化率。相机的横向运动使静止点向反方向移动。
    """
    if z_m <= 0 or not np.isfinite(z_m):
        raise ValueError("Point must be in front of camera")
    # 对 X/Z、Y/Z 求导后，平移项带 1/Z：同一平移对近点的图像作用更大。
    # 绕光心旋转时深度因子相消，旋转项只依赖归一化坐标。
    return np.array([
        [-1 / z_m, 0, x / z_m, x * y, -(1 + x * x), y],
        [0, -1 / z_m, y / z_m, 1 + y * y, -x * y, -x],
    ])


class SO101Kinematics:
    """统一五轴电机坐标与 URDF 几何，服务悬停 IK、IBVS 和写入前的安全检查。

    位姿写作目标系 from 源系，平移统一用 mm。关节接口以电机角 deg 表示，
    速度雅可比按电机 rad 求导，线速度部分以 m/s 输出。
    """

    def __init__(self, cfg: dict):
        geometry = cfg["geometry"]
        urdf_path = Path(geometry["urdf_file"])
        self.joint_axis_tilt_deg = _validate_joint_axis_tilt_deg(geometry.get("joint_axis_tilt_deg"))
        self.chain = _apply_joint_axis_tilts(_load_chain(urdf_path), self.joint_axis_tilt_deg)
        self._masses, self._coms_m = _load_inertials(urdf_path)
        self._local_axes = np.asarray([joint[1] for joint in self.chain[:5]], dtype=float)
        self.sign = np.asarray(geometry["model_sign"], dtype=float)
        self.offset = np.asarray(geometry["model_zero_deg"], dtype=float)
        if self.sign.shape != (5,) or not np.isin(self.sign, [-1, 1]).all():
            raise ValueError("model_sign requires five values of +1 or -1")
        self.k_flex = np.asarray(geometry.get("gravity_compliance_deg_per_nm", (0.0,) * 5), dtype=float)
        if self.k_flex.shape != (5,) or not np.isfinite(self.k_flex).all():
            raise ValueError("gravity_compliance_deg_per_nm requires five finite numbers")
        validate_local_pan_correction(geometry)
        pan = geometry.get("local_pan_correction")
        self._pan_peak = float(pan["peak_deg"]) if pan else 0.
        self._tool_x_peak_mm = float(pan.get("tool_x_xy_mm", 0.)) if pan else 0.
        if self._pan_peak or self._tool_x_peak_mm:
            self._pan_center = np.asarray(pan["center_deg"], dtype=float)
            self._pan_inv_var = np.asarray(pan["sigma_deg"], dtype=float) ** -2
        self._has_gravity = bool(np.any(self.k_flex != 0.0))
        self._has_compliance = self._has_gravity or bool(self._pan_peak)
        self.T_world_base = _validate_rigid_transform(
            geometry.get("base_mount_transform", np.eye(4)), "base_mount_transform")
        self.tcp_offset_mm = np.asarray(geometry["tcp_offset_mm"], dtype=float)
        # 单侧活动指使张爪时的两指中点偏离闭爪中心，追抓对齐沿用 open_tcp。
        self.open_tcp_mm = self.tcp_offset_mm + cfg["gripper_ticks"]["open_tcp_offset_delta_mm"]
        camera = geometry["camera"]
        self.T_tool_cam = _validate_rigid_transform(camera["tool_from_camera"], "wrist hand-eye transform")
        rotation = self.T_tool_cam[:3, :3]
        with np.load(geometry["clearance_envelope_file"], allow_pickle=False) as asset:
            groups = [asset[key].astype(float) for key in ("fixed_jaw_mm", "moving_jaw_sweep_mm", "camera_bracket_mm")]
            if "moving_jaw_open_mm" in asset:
                moving_open = asset["moving_jaw_open_mm"].astype(float)
            else:
                # 旧包络缺少张爪 CAD，用沿指根到指尖的斜盒近似，避免全行程扫掠遮住指间。
                warnings.warn("table_clearance_envelope.npz lacks moving_jaw_open_mm; using fallback open-jaw envelope",
                              RuntimeWarning, stacklevel=2)
                corners = np.array(list(product((-1., 1.), repeat=3)))
                moving_open = [-54., 0., -44.] + corners @ np.array([
                    [-26., 0., 33.], [0., 15., 0.], [12., 0., 9.45],
                ])
        # 将 CAD 标称的 38 mm 电路板和镜头外壳包络用手眼外参转入 tool，
        # 让相机实体随夹爪一起参与桌面净空检查。
        housing = np.asarray(list(product((-19.0, 19.0), (-19.0, 19.0), (-32.3, -24.5)))
                             + list(product((-7.0, 7.0), (-7.0, 7.0), (-24.5, 0.0))))
        groups.append(housing @ rotation.T + self.T_tool_cam[:3, 3])
        if any(group.ndim != 2 or group.shape[1] != 3 or len(group) == 0
               or not np.isfinite(group).all() for group in (*groups, moving_open)):
            raise ValueError("Invalid tabletop clearance envelope")
        self._envelope_tool_mm = np.concatenate(groups)
        fixed, _, bracket, housing = groups
        # 视觉遮罩为腕部 PCB 与镜头筒留出 +1.5 mm 外参余量（兼顾浅抓遮挡消除与深抓可见带），不改变桌面碰撞净空包络。
        fk_housing = (
            np.asarray(list(product((-20.5, 20.5), (-20.5, 20.5), (-33.5, -23.5)))
                       + list(product((-7.8, 7.8), (-7.8, 7.8), (-24.5, 0.5))))
            @ rotation.T + self.T_tool_cam[:3, 3]
        )
        self._fk_open_tool_groups = (fixed, moving_open, bracket, fk_housing)
        self.cube_edge_mm = cfg.get("m22_stack", {}).get("cube_edge_mm", 40.0)
        grasp_depth = cfg.get("state_machine", {}).get("grasp_depth_mm", 18.0)
        cube_half = self.cube_edge_mm / 2.0
        cube_x_min = float(self.tcp_offset_mm[0]) - cube_half
        cube_x_max = float(self.tcp_offset_mm[0]) + cube_half
        cube_z_top = float(self.tcp_offset_mm[2]) - grasp_depth
        # 分开夹指与手掌，并相对标定 tcp_offset_mm 留出蓝块包络，避免把蓝块自身误当作活动指剔除。
        z_split = min(-15.0, cube_z_top)
        # 用现有张爪 CAD 的指尖段，排除掌部和未张开时的活动指扫掠体。
        self._open_tips = tuple(points[points[:, 2] >= z_split] for points in (fixed, moving_open))
        rear = fixed[fixed[:, 2] < z_split]
        # 浅抓时固定指在 Z∈[-22.1, -9.6] 跨过 z_split，保留全 Z 范围且严格在蓝块 X 外侧的点，消除中段遮罩缺口。
        tip = fixed[(fixed[:, 0] > cube_x_max + 1.0) | (fixed[:, 0] < cube_x_min)]
        closed_root = np.array(list(product(
            (min(-48.0, cube_x_min - 13.0), min(-12.0, float(self.tcp_offset_mm[0]) + 3.0)),
            (-16.0, 21.0),
            (-55.0, min(-16.0, cube_z_top - 1.5)),
        )))
        closed_tip = np.array(list(product(
            (cube_x_min - 9.0, cube_x_min - 1.5),
            (-16.0, 21.0),
            (cube_z_top, float(self.tcp_offset_mm[2]) + 2.0),
        )))
        self._fk_tool_groups = (rear, tip, closed_root, closed_tip, bracket, fk_housing)
        self.K = np.asarray(camera["K"], dtype=float)
        self.dist = np.asarray(camera["dist"], dtype=float)
        self.focal = self.K.diagonal()[:2]
        self.workspace = np.asarray(geometry["workspace_xy_mm"], dtype=float)
        self._polygon = self.workspace.astype(np.float32)
        self._edge_vectors = np.roll(self.workspace, -1, axis=0) - self.workspace
        self._edge_lengths_sq = np.sum(self._edge_vectors ** 2, axis=1)
        if (len(self.workspace) < 3 or (self._edge_lengths_sq <= 0).any()
                or not cv2.isContourConvex(self._polygon)):
            raise ValueError("Workspace requires a convex polygon with distinct adjacent vertices")
        self.clearance_z_mm = geometry["table_z_mm"] + geometry["table_clearance_mm"]
        self.roll_safe_deg = tuple(cfg["wrist_roll_safe_deg"])
        self.position_tol_mm = geometry["position_tol_mm"]
        self.tilt_tol_deg = geometry["tilt_tol_deg"]
        model_limits = (np.array([entry[2] for entry in self.chain[:5]]) - self.offset[:, None])
        model_limits *= self.sign[:, None]
        self._raw_low = np.maximum(model_limits.min(axis=1), cfg["joint_min_deg"])
        self._raw_high = np.minimum(model_limits.max(axis=1), cfg["joint_max_deg"])
        self._margin = cfg["joint_margin_deg"]
        self.bounds = self.joint_bounds()
        self.max_step_deg = cfg["motion"]["fast_step_deg"] + 0.1

    def joint_bounds(self, hardware: Bounds | None = None) -> Bounds:
        """取模型、项目和可选硬件限位的交集，留出余量并叠加 F5 线缆限位（deg）。"""
        low, high = self._raw_low.copy(), self._raw_high.copy()
        if hardware is not None:
            low = np.maximum(low, hardware[0])
            high = np.minimum(high, hardware[1])
        low += self._margin
        high -= self._margin
        low[4] = max(low[4], self.roll_safe_deg[0])
        high[4] = min(high[4], self.roll_safe_deg[1])
        if not np.all(low < high):
            raise ValueError("Empty effective joint range")
        return low, high

    def _rigid_frames_base(self, model_deg: np.ndarray) -> np.ndarray:
        """在 URDF base_link 中沿五轴模型角（deg）计算五个关节坐标系，支持单组或批量。"""
        q_deg = np.asarray(model_deg, dtype=float)
        vectors = np.deg2rad(q_deg)[..., None] * self._local_axes
        rotations = Rotation.from_rotvec(vectors.reshape(-1, 3)).as_matrix().reshape(*q_deg.shape, 3, 3)
        frames = np.empty((*q_deg.shape, 4, 4), dtype=float)
        T = np.eye(4)
        for index, (origin, _, _) in enumerate(self.chain[:5]):
            frame = frames[..., index, :, :]
            frame[...] = T @ origin
            frame[..., :3, :3] = frame[..., :3, :3] @ rotations[..., index, :, :]
            T = frame
        return frames

    def gravity_torques_nm(self, model_deg: np.ndarray) -> np.ndarray:
        """按标称模型角（deg）计算各轴沿 URDF 正转轴承受的静态重力力矩（N·m）。"""
        frames = self._rigid_frames_base(model_deg)
        R = frames[..., :3, :3]
        joints = frames[..., :3, 3] * 0.001
        axes = np.einsum("...ijk,ik->...ij", R, self._local_axes)
        com = joints + np.einsum("...ijk,ik->...ij", R, self._coms_m)
        moments = np.cumsum((com * self._masses[:, None])[..., ::-1, :], axis=-2)[..., ::-1, :]
        arms = moments - joints * np.cumsum(self._masses[::-1])[::-1, None]
        return np.sum(axes * np.cross(arms, [0.0, 0.0, -9.81]), axis=-1)

    def local_pose_weight(self, q_motor_deg: np.ndarray) -> float | np.ndarray:
        """肩回转和工具横移共用一份姿态权重，只依赖编码器角度。"""
        if not (self._pan_peak or self._tool_x_peak_mm):
            return 0.
        delta = q_motor_deg * self.sign - self._pan_center
        return np.exp(-.5 * (delta * delta @ self._pan_inv_var))

    def pan_correction_deg(self, q_motor_deg: np.ndarray) -> float | np.ndarray:
        return self._pan_peak * self.local_pose_weight(q_motor_deg)

    def tool_x_shift_mm(self, q_motor_deg: np.ndarray) -> float:
        """投影前沿工具 X 的等效横移量。仅标定了平面残差，不可据此修正 Z。"""
        return float(self._tool_x_peak_mm * self.local_pose_weight(q_motor_deg))

    def effective_model_deg(self, q_motor_deg: np.ndarray) -> np.ndarray:
        """电机角 → 有效 URDF 模型角（deg）。重力和回转残差均以原始读数为输入。"""
        q = np.asarray(q_motor_deg, dtype=float)
        model = q * self.sign + self.offset
        if self._has_gravity:
            model += self.k_flex * self.gravity_torques_nm(model)
        if self._pan_peak:
            model[..., 0] += self.pan_correction_deg(q)
        return model

    def _compliance_jacobian(self, q_motor_deg: np.ndarray) -> np.ndarray:
        """返回 ∂(q_eff_motor_rad)/∂(q_motor_rad)（5×5），无柔度时为单位阵。"""
        if not self._has_compliance:
            return np.eye(5)
        q = np.asarray(q_motor_deg, dtype=float)
        M = np.eye(5)
        if self._has_gravity:
            h = np.rad2deg(1e-6)
            steps = np.eye(5) * h
            batch_nom = np.vstack((q + steps, q - steps)) * self.sign + self.offset
            taus = self.gravity_torques_nm(batch_nom)
            M += (self.sign * self.k_flex)[:, None] * (taus[:5] - taus[5:]).T / (2. * h)
        if self._pan_peak:
            M[0] -= self.sign[0] * self.pan_correction_deg(q) * (q - self.sign * self._pan_center) * self._pan_inv_var
        return M

    def forward_chain(self, q_motor_deg: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """将五轴电机角（deg）转换为五个工作系←joint 位姿和末端工作系←tool 位姿。

        每个变换的平移均为 mm，末端位姿包含底座桌面调平外参、重力柔度及 tool 固定变换。
        """
        q = np.asarray(q_motor_deg, dtype=float)
        if q.shape != (5,) or not np.isfinite(q).all():
            raise ValueError("Expected five finite motor angles in degrees")
        frames_base = self._rigid_frames_base(self.effective_model_deg(q))
        tool_base = frames_base[4] @ self.chain[5][0]
        tool = self.T_world_base @ tool_base
        if self._tool_x_peak_mm:
            tool[:2, 3] += self.tool_x_shift_mm(q) * tool[:2, 0]
        return self.T_world_base @ frames_base, tool

    def forward_tool(self, q_motor_deg: np.ndarray) -> np.ndarray:
        """由五轴电机角（deg）求 base←tool 齐次变换，平移为 mm。"""
        return self.forward_chain(q_motor_deg)[1]

    def forward_tcp(self, q_motor_deg: np.ndarray, tcp_mm: np.ndarray | None = None) -> np.ndarray:
        """将 tool 系 TCP 偏置（mm）换算成 base 位姿，默认使用 open_tcp。"""
        tool = self.forward_tool(q_motor_deg)
        tool[:3, 3] += tool[:3, :3] @ (self.open_tcp_mm if tcp_mm is None else tcp_mm)
        return tool

    def forward_camera(self, q_motor_deg: np.ndarray) -> np.ndarray:
        """把腕部手眼外参接到 tool 位姿上，得到 base←camera，平移为 mm。"""
        return self.forward_tool(q_motor_deg) @ self.T_tool_cam

    def _axes_base(self, frames: np.ndarray) -> np.ndarray:
        local = np.asarray([joint[1] for joint in self.chain[:5]]) * self.sign[:, None]
        return np.einsum("ijk,ik->ij", frames[:, :3, :3], local)

    @staticmethod
    def _point_jacobian(frames: np.ndarray, axes: np.ndarray, point_mm: np.ndarray) -> np.ndarray:
        """由转轴叉乘力臂得到 base 点速度雅可比，力臂从 mm 转 m。"""
        return np.cross(axes, (point_mm - frames[:, :3, 3]) * 0.001).T

    def task_geometry(self, q_motor_deg: np.ndarray, tcp_mm: np.ndarray | None = None) -> tuple:
        """由五轴电机角（deg）一次求齐相机、TCP 和俯角的微分几何。

        返回 base←camera、base TCP（mm）、camera 系的 Jc、base 系的 Jtcp、
        tool Z 轴相对 base 向下方向的俯角（rad）及其雅可比。各雅可比以五轴
        电机 rad 为自变量，线速度用 m/s，角速度用 rad/s。
        """
        frames, tool = self.forward_chain(q_motor_deg)
        camera = tool @ self.T_tool_cam
        tcp = tool[:3, 3] + tool[:3, :3] @ (self.open_tcp_mm if tcp_mm is None else tcp_mm)
        axes = self._axes_base(frames)
        # 刚体叉乘只含原始力臂。工具平移的投影和姿态权重在链式求导后单独处理。
        shift = self.tool_x_shift_mm(q_motor_deg)
        x = tool[:3, 0]
        offset = np.array([shift * x[0], shift * x[1], 0.])
        Jcamera = self._point_jacobian(frames, axes, camera[:3, 3] - offset)
        Jtcp = self._point_jacobian(frames, axes, tcp - offset)
        z = tool[:3, 2]
        tilt = float(np.arccos(np.clip(-z[2], -1, 1)))
        sin_tilt = np.linalg.norm(z[:2])
        # 无符号俯角在竖直处有尖点，采用对称导数零以避免除以极小的 sin(tilt)。
        Jtilt = np.cross(axes, z)[:, 2] / sin_tilt if sin_tilt > 1e-9 else np.zeros(5)
        if self._has_compliance:
            M = self._compliance_jacobian(q_motor_deg)
            Jcamera = Jcamera @ M
            Jtcp = Jtcp @ M
            Jtilt = Jtilt @ M
            axes = M.T @ axes
        if self._tool_x_peak_mm:
            # d(s * X_xy)/dq = s * (dX_xy/dq + X_xy * dlog(s)/dq)，q 单位 rad。
            dlog = np.rad2deg((self.sign * self._pan_center - q_motor_deg) * self._pan_inv_var)
            Jxy = shift * .001 * (np.cross(axes, x)[:, :2].T + x[:2, None] * dlog)
            Jcamera[:2] += Jxy
            Jtcp[:2] += Jxy
        Jc = np.vstack((camera[:3, :3].T @ Jcamera, camera[:3, :3].T @ axes.T))
        return camera, tcp, Jc, Jtcp, tilt, Jtilt[None, :]

    def camera_jacobian_cam_frame(self, q_motor_deg: np.ndarray) -> np.ndarray:
        return self.task_geometry(q_motor_deg)[2]

    def tool_rotation_and_axes(self, q_motor_deg: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """返回 base←tool 旋转矩阵和按电机角求导的有效转轴（已含柔度链式法则）。"""
        frames, tool = self.forward_chain(q_motor_deg)
        axes = self._axes_base(frames)
        if self._has_compliance:
            axes = self._compliance_jacobian(q_motor_deg).T @ axes
        return tool[:3, :3], axes

    def jaw_target(self, q_deg: np.ndarray, top_mm: np.ndarray, yaw_deg: float) -> JawTarget:
        """以预抓时工具 +X 选定方块的固定指侧，保持 90° 等价偏航不变。"""
        top = np.asarray(top_mm, dtype=float)
        if top.shape != (3,) or not np.isfinite(top).all() or not np.isfinite(yaw_deg):
            raise ValueError("Expected finite cube top and yaw")
        a = np.deg2rad(yaw_deg)
        axes = np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
        dot = axes @ self.forward_tool(q_deg)[:2, 0]
        i = int(np.argmax(abs(dot)))
        return JawTarget(top.copy(), axes[i] * np.sign(dot[i]))

    def open_jaw_gaps(self, q_deg: np.ndarray, target: JawTarget) -> JawGaps:
        """分别检查固定指、活动指的张爪 CAD 相对静止块顶面和两侧面的余量。"""
        tool = self.forward_tool(q_deg)
        normal = target.fixed_normal_xy
        shift = tool[:3, 3] - target.top_mm
        direction = normal @ tool[:2, :3]
        lateral = float(normal @ shift[:2])
        fixed, moving = self._open_tips
        half = self.cube_edge_mm / 2.
        return JawGaps(float(np.min(fixed @ direction) + lateral - half),
                       float(-np.max(moving @ direction) - lateral - half),
                       float(np.min(fixed @ tool[2, :3]) + shift[2]),
                       float(np.min(moving @ tool[2, :3]) + shift[2]))

    def _minimum_envelope_z_mm(self, T_base_tool: np.ndarray) -> float:
        # 最低点再留 0.1 mm，覆盖夹指扫掠包络离散采样的弦误差。
        heights = self._envelope_tool_mm @ T_base_tool[2, :3] + T_base_tool[2, 3]
        return float(heights.min()) - 0.1

    def minimum_envelope_z_mm(self, q_motor_deg: np.ndarray) -> float:
        return self._minimum_envelope_z_mm(self.forward_tool(q_motor_deg))

    def tcp_jacobian_base(self, q_motor_deg: np.ndarray, tcp_mm: np.ndarray | None = None) -> np.ndarray:
        return self.task_geometry(q_motor_deg, tcp_mm)[3]

    def tilt_and_jacobian(self, q_motor_deg: np.ndarray) -> tuple[float, np.ndarray]:
        return self.task_geometry(q_motor_deg)[4:]

    def tool_yaw_deg(self, q_motor_deg: np.ndarray) -> float:
        """夹爪闭合轴在 base XY 中的偏航（deg）。"""
        x, y = self.forward_tool(q_motor_deg)[:2, 0]
        return float(np.rad2deg(np.arctan2(y, x)))

    def tool_yaw_error_and_jacobian(self, q_motor_deg: np.ndarray,
                                    target_yaw_deg: float) -> tuple[float, np.ndarray]:
        """返回当前减目标偏航（deg），以及误差 rad / 电机 rad。"""
        rotation, axes = self.tool_rotation_and_axes(q_motor_deg)
        axis = rotation[:, 0]
        x, y = axis[:2]
        dx, dy = np.cross(axes, axis)[:, :2].T
        denominator = x*x + y*y
        if denominator < 1e-10:
            raise ValueError("Closing axis has no well-defined XY yaw")
        error = wrap_angle_90(np.rad2deg(np.arctan2(y, x)) - target_yaw_deg)
        return error, (x * dy - y * dx) / denominator

    def arm_gripper_points_base_mm(self, q_motor_deg: np.ndarray, *,
                                   include_cube_region: bool = False,
                                   cube_bottom_offset_mm: float = 22.0,
                                   cube_edge_mm: float = 40.0,
                                   open_gripper: bool = False) -> list[np.ndarray]:
        """给出各连杆、夹爪与相机分组包络，供外置 RGB-D 投影遮挡。"""
        frames, tool = self.forward_chain(q_motor_deg)
        centers = np.vstack((self.T_world_base[:3, 3], frames[:4, :3, 3], frames[4, :3, 3]))
        corners = np.array(list(product((-1.0, 1.0), repeat=3)))
        # M2.1 张爪时覆盖蓝色舵机支架，M2.2 持物时保留原有的可见蓝面。
        radii = (32, 32, 28, 30, 26) if open_gripper else (24, 20, 16, 15, 11)
        groups = [np.vstack((a + radius * corners, b + radius * corners))
                  for a, b, radius in zip(centers[:-1], centers[1:], radii, strict=True)]
        local_groups = list(self._fk_open_tool_groups if open_gripper else self._fk_tool_groups)
        if include_cube_region:
            half = cube_edge_mm / 2
            cube = np.array(list(product((-half, half), (-half, half),
                                         (cube_bottom_offset_mm - cube_edge_mm, cube_bottom_offset_mm))))
            local_groups.append(cube + self.tcp_offset_mm)
        groups.extend(p @ tool[:3, :3].T + tool[:3, 3] for p in local_groups if len(p) >= 3)
        return groups

    def carried_bottom_corners_mm(self, bottom_offset_tool_mm: np.ndarray,
                                  cube_rotation_tool: np.ndarray | None = None) -> np.ndarray:
        """返回相对于闭爪 TCP 的四个底角（tool 系 mm）。"""
        half = self.cube_edge_mm / 2
        square = np.array(list(product((-half, half), (-half, half), (0.,))))
        if cube_rotation_tool is not None:
            square = square @ cube_rotation_tool.T
        return square + np.asarray(bottom_offset_tool_mm)

    def check_carried_cube_clearance(self, q_curr_deg: np.ndarray, q_next_deg: np.ndarray,
                                     bottom_offset_tool_mm: np.ndarray, min_bottom_z_mm: float, *,
                                     bounds: Bounds | None = None, max_step_deg: float | None = None,
                                     require_workspace: bool = True,
                                     cube_rotation_tool: np.ndarray | None = None,
                                     dense_sampling: bool = True) -> None:
        """逐段检查机臂安全与持物底角的最低高度（base 系 mm）。"""
        self.check_step_safety(q_curr_deg, q_next_deg, bounds=bounds, max_step_deg=max_step_deg,
                               require_workspace=require_workspace)
        corners = self.carried_bottom_corners_mm(bottom_offset_tool_mm, cube_rotation_tool)
        if not np.isfinite(corners).all() or not np.isfinite(min_bottom_z_mm):
            raise ValueError("Invalid carried-cube clearance geometry")
        span = float(np.max(abs(np.asarray(q_next_deg) - q_curr_deg)))
        steps = 0 if dense_sampling else int(np.ceil(span / 0.5))
        if dense_sampling and span > 1e-12:
            steps = max(2, int(np.ceil(span / 0.25)))
            steps += steps % 2  # 保证偶数段、奇数采样点，任何非零段必然覆盖精确中点 0.5
        for q in np.linspace(q_curr_deg, q_next_deg, steps + 1):
            tcp = self.forward_tcp(q, self.tcp_offset_mm)
            if np.min(corners @ tcp[2, :3] + tcp[2, 3]) < min_bottom_z_mm - 1e-7:
                raise ValueError("Carried cube bottom corner violates clearance")

    def gripper_height_over_stack(self, q_deg: np.ndarray, stack_xy_mm: np.ndarray,
                                  stack_yaw_deg: float, margin_mm: float = 1.) -> float:
        """取叠块 XY 范围内的爪、相机与扫掠包络最低高度。"""
        tool = self.forward_tool(q_deg)
        envelope = self._envelope_tool_mm @ tool[:3, :3].T + tool[:3, 3]
        angle = np.deg2rad(stack_yaw_deg)
        c, s = np.cos(angle), np.sin(angle)
        xy = (envelope[:, :2]-stack_xy_mm) @ np.array([[c, -s], [s, c]])
        in_stack = np.max(abs(xy), axis=1) <= self.cube_edge_mm/2 + margin_mm
        return float(envelope[in_stack, 2].min(initial=np.inf))

    def check_empty_retreat_step(self, q_curr_deg: np.ndarray, q_next_deg: np.ndarray,
                                 stack_xy_mm: np.ndarray, stack_yaw_deg: float,
                                 min_z_mm: float, *, bounds: Bounds | None = None,
                                 max_step_deg: float | None = None) -> None:
        """在叠块周围检查空爪净空，允许沿原夹持通道抽离。"""
        self.check_step_safety(q_curr_deg, q_next_deg, bounds=bounds, max_step_deg=max_step_deg)
        span = float(np.max(abs(q_next_deg-q_curr_deg)))
        for q in np.linspace(q_curr_deg, q_next_deg, int(np.ceil(span/.5))+1):
            if self.gripper_height_over_stack(q, stack_xy_mm, stack_yaw_deg) < min_z_mm - 1e-7:
                raise ValueError("Empty gripper intrudes into the stacked cube")

    def retreat_skew_mm(self, start: np.ndarray, end: np.ndarray,
                        tcp_mm: np.ndarray, xy_mm: np.ndarray) -> float:
        """流式回抬时分别估计 F1–3 与 F4–5 先到位造成的最大底心横偏。"""
        return max(float(np.linalg.norm(self.forward_tcp(q, tcp_mm)[:2, 3] - xy_mm))
                   for q in (np.r_[start[:3], end[3:]], np.r_[end[:3], start[3:]]))

    def check_retreat_channel(self, start: np.ndarray, end: np.ndarray,
                              tcp_mm: np.ndarray, xy_mm: np.ndarray,
                              green_xy_mm: np.ndarray | None = None, *,
                              check_async: bool = False,
                              min_bottom_z_mm: float | None = None,
                              cube_rotation_tool: np.ndarray | None = None) -> None:
        """沿上升路径检查底心，发令前另查肩肘组或腕部组先到位的情形。"""
        span = float(max(abs(end-start)))
        origin = self.forward_tcp(start, tcp_mm)[:3, 3]
        if not retreat_xy_allowed(origin[:2], xy_mm, green_xy_mm):
            raise ValueError("Retreat feedback outside vertical channel")
        if span == 0.:
            return
        previous = origin
        for q in np.linspace(start, end, int(np.ceil(span/.35))+1)[1:]:
            point = self.forward_tcp(q, tcp_mm)[:3, 3]
            if point[2] < previous[2]-1e-6 or not retreat_xy_allowed(
                    point[:2], xy_mm, green_xy_mm, previous[:2]):
                raise ValueError("Retreat would leave the vertical clearance channel")
            previous = point
        if not check_async:
            return
        if min_bottom_z_mm is not None:
            corners = self.carried_bottom_corners_mm(np.zeros(3), cube_rotation_tool)
        for mixed in (np.r_[start[:3], end[3:]], np.r_[end[:3], start[3:]]):
            pose = self.forward_tcp(mixed, tcp_mm)
            xy = pose[:2, 3]
            if (not retreat_xy_allowed(xy, xy_mm, green_xy_mm, origin[:2])
                    or not retreat_xy_allowed(previous[:2], xy_mm, green_xy_mm, xy)):
                raise ValueError("Asynchronous wrist response would leave the vertical clearance channel")
            if min_bottom_z_mm is not None:
                if np.min(corners @ pose[2, :3] + pose[2, 3]) < min_bottom_z_mm - 1e-7:
                    raise ValueError("Asynchronous wrist response violates carried cube clearance")

    @staticmethod
    def _camera_plane_point(camera: np.ndarray, tcp: np.ndarray, z_top_mm: float) -> np.ndarray:
        return camera[:3, :3].T @ (np.r_[tcp[:2], z_top_mm] - camera[:3, 3])

    def desired_wrist_feature(
        self, q_motor_deg: np.ndarray, z_top_mm: float, tcp_mm: np.ndarray | None = None,
    ) -> WristFeature:
        """投影 TCP 正下方的顶面点，得到腕部 IBVS 动态期望特征。

        输入五轴电机角（deg）、base 顶面 Z（mm）和可选 tool 系 TCP 偏置（mm）。
        返回 camera 归一化坐标、两种像素坐标（px）和正光轴深度（m）。
        控制用归一化坐标，原始画面的绿色十字用带畸变像素。
        """
        tool = self.forward_tool(q_motor_deg)
        camera = tool @ self.T_tool_cam
        tcp = tool[:3, 3] + tool[:3, :3] @ (self.open_tcp_mm if tcp_mm is None else tcp_mm)
        # 期望点借 TCP 的 base XY 定位，但以蓝块顶面 Z 求投影，因此随姿态变化。
        point = self._camera_plane_point(camera, tcp, z_top_mm)
        if point[2] <= 0 or not np.isfinite(point).all():
            raise ValueError("Desired wrist feature is behind the camera")
        xy = point[:2] / point[2]
        uv_dist = cv2.projectPoints(point[None, :], np.zeros(3), np.zeros(3), self.K, self.dist)[0]
        return WristFeature(xy, xy * self.focal + self.K[:2, 2], uv_dist.ravel(), point[2] * 0.001)

    def desired_xy_jacobian(self, camera: np.ndarray, tcp: np.ndarray, Jc: np.ndarray,
                            Jtcp: np.ndarray, z_top_mm: float) -> np.ndarray:
        """求动态期望雅可比 J*（2×5），单位为归一化特征坐标 / 电机 rad。

        camera 为 base←camera，tcp 与 z_top_mm 为 base 系位置和高度（mm）。
        Jc 在 camera 系表达，Jtcp 在 base 系表达，两者的线速度部分使用 m/s。
        """
        p = self._camera_plane_point(camera, tcp, z_top_mm)
        x, y = p[:2] / p[2]
        z_m = p[2] * 0.001
        project = np.array([[1, 0, -x], [0, 1, -y]]) / z_m
        # 顶面高度在此求导中固定，目标点只继承 TCP 的 XY 运动。
        # 将该平移转入 camera 后投影，并叠加由相机自运动带来的图像变化。
        point_motion = camera[:3, :3].T[:, :2] @ Jtcp[:2]
        return interaction_xy(x, y, z_m) @ Jc + project @ point_motion

    @staticmethod
    def plane_intersection(camera: np.ndarray, xy: np.ndarray, z_top_mm: float) -> tuple[np.ndarray, float]:
        """用 base←camera 把归一化射线与水平顶面相交，返回 base 点（mm）和光轴深度（m）。"""
        ray = camera[:3, :3] @ np.r_[xy, 1.0]
        if abs(ray[2]) < 1e-8:
            raise ValueError("Wrist ray is parallel to the cube top")
        z_mm = (z_top_mm - camera[2, 3]) / ray[2]
        if z_mm <= 0 or not np.isfinite(z_mm):
            raise ValueError("Cube plane intersection is behind the wrist camera")
        return camera[:3, 3] + z_mm * ray, z_mm * 0.001

    def workspace_signed_margin_mm(self, xy_mm: np.ndarray) -> float:
        """返回 base XY 到工作区边界的有符号距离（mm），内侧为正。"""
        xy = (float(xy_mm[0]), float(xy_mm[1]))
        return cv2.pointPolygonTest(self._polygon, xy, True)

    def point_in_workspace(self, xy_mm: np.ndarray) -> bool:
        return self.workspace_signed_margin_mm(xy_mm) >= 0

    def workspace_outward_normal(self, xy_mm: np.ndarray) -> np.ndarray:
        """返回最近工作区边界处的 base XY 朝外单位方向，用于制动。"""
        xy = np.asarray(xy_mm, dtype=float)
        along = np.sum((xy - self.workspace) * self._edge_vectors, axis=1) / self._edge_lengths_sq
        closest = self.workspace + np.clip(along, 0, 1)[:, None] * self._edge_vectors
        dist = closest - xy
        index = int(np.argmin(np.linalg.norm(dist, axis=1)))
        length = np.linalg.norm(dist[index])
        if length > 1e-8:
            return dist[index] / length * (1 if self.point_in_workspace(xy) else -1)
        center = self.workspace.mean(axis=0)
        edge = self._edge_vectors[index]
        normal = np.array([edge[1], -edge[0]]) / np.linalg.norm(edge)
        return normal if (center - xy) @ normal <= 0 else -normal

    def check_step_safety(self, q_curr_deg: np.ndarray, q_next_deg: np.ndarray, *,
                          bounds: Bounds | None = None, max_step_deg: float | None = None,
                          require_workspace: bool = True) -> None:
        """检查两个五轴姿态之间的关节步（deg），通过时返回 None，违规时抛 ValueError。

        核对有效限位、F5 线缆范围、单步步长、base 系桌面净空（mm）和工作区。
        工作区检查同时约束开爪与闭爪 TCP 的 XY，可由调用方关闭 XY 检查。
        """
        start = np.asarray(q_curr_deg, dtype=float)
        end = np.asarray(q_next_deg, dtype=float)
        low, high = self.bounds if bounds is None else bounds
        for q in (start, end):
            if q.shape != (5,) or not np.isfinite(q).all():
                raise ValueError("Expected five finite joint angles")
            if np.any(q < low - 1e-8) or np.any(q > high + 1e-8):
                raise ValueError("Joint angle exceeds effective bounds")
            if not self.roll_safe_deg[0] <= q[4] <= self.roll_safe_deg[1]:
                raise ValueError("Wrist roll is outside its cable-safe range")
        span = float(np.max(np.abs(end - start)))
        limit = self.max_step_deg if max_step_deg is None else max_step_deg
        if span > limit + 1e-8:
            raise ValueError(f"Joint step {span:.3f}° exceeds {limit:.3f}°")
        # FK 随角度非线性变化，端点通过也可能在中途擦桌，故沿关节步取样检查。
        samples = (start,) if span == 0 else np.linspace(start, end, max(2, int(np.ceil(span / 0.5)) + 1))
        for sample in samples:
            frames, tool = self.forward_chain(sample)
            open_tcp = tool[:3, 3] + tool[:3, :3] @ self.open_tcp_mm
            closed_tcp = tool[:3, 3] + tool[:3, :3] @ self.tcp_offset_mm
            camera = (tool @ self.T_tool_cam)[:3, 3]
            heights = np.r_[frames[:, 2, 3], tool[2, 3], open_tcp[2], closed_tcp[2], camera[2]]
            if np.any(heights <= self.clearance_z_mm):
                raise ValueError("Joint, tool, TCP or camera is below table clearance")
            # 点位净空之外再检查固定指、活动指扫掠和相机实体最低点。
            if self._minimum_envelope_z_mm(tool) <= self.clearance_z_mm:
                raise ValueError("Gripper or wrist camera physical envelope is below table clearance")
            if require_workspace and not all(self.point_in_workspace(p[:2]) for p in (open_tcp, closed_tcp)):
                raise ValueError("TCP is outside the calibrated workspace")

    def topdown_ik(self, target_xyz_mm: np.ndarray, tilt_deg: float, target_yaw_deg: float | None,
                   *, tcp_mm: np.ndarray | None = None, bounds: Bounds | None = None,
                   seed: np.ndarray | None = None, exact_yaw: bool = False,
                   single_roll_branch: bool = False, fixed_yaw: bool = False) -> np.ndarray:
        """为悬停、恢复和下探求受限俯视 IK，返回五轴标定电机角（deg）。

        目标是 base 系 TCP 位置（mm）、俯角和可选平面偏航（deg）。TCP 偏置
        在 tool 系以 mm 给定。无偏航目标时把种子 F5 当作约束目标。
        解须满足残差容差、关节限位和几何安全检查。
        """
        target = np.asarray(target_xyz_mm, dtype=float)
        if (target.shape != (3,) or not np.isfinite(target).all()
                or target[2] <= self.clearance_z_mm or not self.point_in_workspace(target[:2])):
            raise ValueError("IK target is outside the task workspace or table clearance")
        low, high = (v.copy() for v in (self.bounds if bounds is None else bounds))
        low[4] = max(low[4], self.roll_safe_deg[0])
        high[4] = min(high[4], self.roll_safe_deg[1])
        tilt_tol = np.deg2rad(self.tilt_tol_deg)
        radial = target[:2] - (self.T_world_base @ self.chain[0][0])[:2, 3]
        pan = -np.rad2deg(np.arctan2(radial[1], radial[0])) - 10
        initial = np.array([pan, -25.0, 32.0, 76.0, -90.0])
        start = np.clip(initial if seed is None else seed, low, high)
        # 方块边与夹爪对齐有 90° 等价解，从安全解中选更靠近种子的姿态；fixed_yaw 锁定指定单一 F5 分支。
        if target_yaw_deg is None:
            rolls = [None]
        elif fixed_yaw:
            rolls = [float(target_yaw_deg)]
            exact_yaw = True
        else:
            rolls = [target_yaw_deg + delta for delta in (0, 90, -90, 180)]
            if exact_yaw or single_roll_branch:
                seed_yaw = self.tool_yaw_deg(start)
                rolls.sort(key=lambda value: abs((value-seed_yaw+180.) % 360.-180.))
                if single_roll_branch:
                    rolls = [rolls[0]]
        solutions = []
        for yaw in rolls:
            closing = None
            if yaw is not None:
                angle = np.deg2rad(yaw)
                closing = np.array([np.cos(angle), np.sin(angle), 0.0])

            def residual(q: np.ndarray) -> np.ndarray:
                pose = self.forward_tcp(q, tcp_mm)
                # 按位置和角度容差缩放残差，使 mm 与 rad 在优化中可比较。
                pos = (pose[:3, 3] - target) / self.position_tol_mm
                z = pose[:3, 2]
                tilt = np.arctan2(np.linalg.norm(z[:2]), -z[2])
                if z[:2] @ radial < 0:
                    tilt = -tilt
                roll = np.deg2rad(q[4] - start[4])
                if closing is not None:
                    if exact_yaw:
                        x, y = pose[:2, 0]
                        delta = np.arctan2(y, x) - angle
                        roll = np.arctan2(np.sin(delta), np.cos(delta))
                    else:
                        x, y = pose[:3, :2].T @ closing
                        roll = np.arctan2(y, x)
                return np.r_[pos, (tilt - np.deg2rad(tilt_deg)) / tilt_tol, roll / tilt_tol]

            fit = least_squares(residual, start, bounds=(low, high), max_nfev=100)
            errors = residual(fit.x)
            if not fit.success or np.linalg.norm(errors[:3]) > 1.0 or np.max(abs(errors[3:])) > 1.0:
                continue
            try:
                self.check_step_safety(fit.x, fit.x, bounds=(low, high))
            except ValueError:
                continue
            # 分段规划沿最接近种子的 90° 分支，避免做多次等价的优化。
            if exact_yaw and np.linalg.norm(errors[:3]) < .18 and np.max(abs(errors[3:])) < .10:
                return fit.x
            solutions.append(fit.x)
        if not solutions:
            raise ValueError(f"No safe top-down IK for {target.tolist()} mm at {tilt_deg:g}°")
        return min(solutions, key=lambda q: np.linalg.norm(q - start))

    def select_min_tilt_ik(self, target_xyz_mm: np.ndarray, tilt_candidates_deg: tuple[float, ...],
                           target_yaw_deg: float | None, *, tcp_mm: np.ndarray | None = None,
                           bounds: Bounds | None = None,
                           seed: np.ndarray | None = None) -> tuple[np.ndarray, float]:
        """按指定顺序返回第一组成功的关节解与俯角（deg）。"""
        for tilt in tilt_candidates_deg:
            try:
                q = self.topdown_ik(target_xyz_mm, tilt, target_yaw_deg, tcp_mm=tcp_mm,
                                    bounds=bounds, seed=seed, exact_yaw=True)
            except ValueError:
                continue
            return q, float(tilt)
        raise ValueError(f"No safe IK among tilts {tilt_candidates_deg} for {target_xyz_mm}")
