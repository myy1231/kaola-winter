"""腕部 RGB 跟踪，输出 M2.1 的蓝块位置、方形顶面朝向、遮挡和目标速度。"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np

from ..core.kinematics import SO101Kinematics, interaction_xy
from .gemini305_rgbd import blue_mask


def wrap_angle_90(angle_deg: float) -> float:
    """利用正方形的 90° 对称性，把角误差折回 [-45°, 45°)。"""
    return (angle_deg + 45.0) % 90.0 - 45.0


@dataclass(frozen=True)
class WristObservation:
    """单帧腕部观测，包含畸变像素（px）、归一化特征及 base 顶面中心（mm）。

    时间戳为单调时钟（s），角度为 deg，光轴深度为 m。外部图像速度分别以
    归一化坐标每秒和等效 px/s 表示，目标平移速度为 base XY 平面内的 mm/s。
    """

    uv: np.ndarray
    xy: np.ndarray
    timestamp_s: float
    theta_deg: float
    yaw_error_deg: float
    orientation_valid: bool
    partial_occlusion: bool
    area_px: float
    area_ratio: float
    z_cam_m: float
    center_base_mm: np.ndarray
    base_yaw_deg: float
    s_dot_ext: np.ndarray
    s_dot_ext_px_s: np.ndarray
    target_speed_mm_s: float
    velocity_valid: bool


class WristBlueTracker:
    """将腕部蓝色轮廓校正到已知顶面，并从帧间运动中扣除相机自运动。"""

    def __init__(self, cfg: dict, kinematics: SO101Kinematics):
        """按标定分辨率建立掩膜，将固定夹指屏蔽区缩放到当前图像。"""
        self.cfg = cfg["wrist_tracker"]
        self.kin = kinematics
        self.width, self.height = cfg["image_size"]
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (self.cfg["morph_size_px"],) * 2)
        self.allowed = np.full((self.height, self.width), 255, np.uint8)
        ref_size = self.cfg.get("exclude_image_size", cfg["image_size"])
        for polygon in self.cfg["exclude_polygons"]:
            points = np.rint(np.asarray(polygon) * (np.array([self.width, self.height]) / ref_size))
            cv2.fillPoly(self.allowed, [points.astype(np.int32)], 0)
        self.exclusion_edge = cv2.dilate(255 - self.allowed, np.ones((3, 3), np.uint8))
        self.reset()

    def reset(self) -> None:
        """清除历史观测和速度，避免丢失目标后的首帧产生差分尖峰。"""
        self.previous = None
        self.velocity = np.zeros(2)

    def _undistort(self, pixels: np.ndarray) -> np.ndarray:
        """把畸变像素（px）转换为 camera 归一化坐标。"""
        return cv2.undistortPointsIter(np.asarray(pixels, dtype=float).reshape(-1, 1, 2),
                                       self.kin.K, self.kin.dist, None, None,
                                       (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-10)
                                       ).reshape(-1, 2)

    def observe(self, bgr: np.ndarray, timestamp_s: float, q_deg: np.ndarray, q_dot_rad_s: np.ndarray,
                z_top_mm: float, theta_ref_deg: float | None = None) -> WristObservation | None:
        """处理一帧标定尺寸的 BGR 图像，返回目标观测，无法定位时返回 None。

        timestamp_s 为同一单调时钟上的帧时间（s），关节角（deg）和速度
        （rad/s）应已回溯到估计曝光时刻。z_top_mm 是 base 系水平顶面的 Z，
        可选 theta_ref_deg 是图像内参考角。偏航和速度有单独的有效性标志。
        """
        if bgr.shape != (self.height, self.width, 3):
            raise ValueError("Wrist observations require the calibrated image size")
        previous = self.previous
        dt = np.inf if previous is None else timestamp_s - previous.timestamp_s
        if not 0 < dt <= self.cfg["max_dt_s"]:
            self.reset()
            previous = None
        mask = blue_mask(bgr, self.cfg["hsv"], min_saturation=0) & self.allowed
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel) & self.allowed
        if self.cfg.get("roi") is not None:
            x, y, width, height = self.cfg["roi"]
            roi = np.zeros_like(mask)
            roi[y:y + height, x:x + width] = mask[y:y + height, x:x + width]
            mask = roi

        tool = self.kin.forward_tool(q_deg)
        camera, _, Jc, _, _, _ = self.kin.task_geometry(q_deg)
        last_uv = None
        if previous is not None:
            # 用当前 camera 重投影上帧的 base 中心，让连续性门限容忍腕部自身运动。
            last_cam = camera[:3, :3].T @ (previous.center_base_mm - camera[:3, 3])
            if last_cam[2] > 0:
                last_uv = cv2.projectPoints(last_cam[None], np.zeros(3), np.zeros(3),
                                            self.kin.K, self.kin.dist)[0].ravel()
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        image_area = mask.size
        for contour in contours:
            area = cv2.contourArea(contour)
            if not (self.cfg["min_area_fraction"] * image_area <= area
                    <= self.cfg["max_area_fraction"] * image_area):
                continue
            moments = cv2.moments(contour)
            uv = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
            distance = 0 if last_uv is None else np.linalg.norm(uv - last_uv)
            if distance <= self.cfg["continuity_gate_px"]:
                candidates.append((distance, -area, uv, contour))
        if not candidates:
            self.reset()
            return None
        _, negative_area, uv, contour = min(candidates, key=lambda item: item[:2])
        area = -negative_area
        xy = self._undistort(uv)[0]
        try:
            center, z_cam = self.kin.plane_intersection(camera, xy, z_top_mm)
        except ValueError:
            self.reset()
            return None

        rect = cv2.minAreaRect(contour)
        width, height = rect[1]
        theta = float(rect[2])
        expected = (self.kin.focal[0] * self.cfg["cube_edge_mm"] / (z_cam * 1000.0)) ** 2
        area_ratio = float(area / expected)
        low, high = self.cfg["area_ratio_bounds"]
        x, y, w, h = cv2.boundingRect(contour)
        clipped = x <= 1 or y <= 1 or x + w >= self.width - 1 or y + h >= self.height - 1
        pixels = contour[:, 0, :]
        touches_gripper = self.exclusion_edge[pixels[:, 1], pixels[:, 0]].any()
        partial = (clipped or not low <= area_ratio <= high
                   or max(width, height) / max(min(width, height), 1.0) > self.cfg["max_aspect_ratio"])
        # 斜视使正方形在图像中变形。将整条轮廓射线打到已知顶面，
        # 再在 base 平面测边缘朝向和面积。原始图像角仍用于像素域角误差。
        npixels = self._undistort(contour[:, 0, :])
        rays = np.c_[npixels, np.ones(len(npixels))] @ camera[:3, :3].T
        valid = abs(rays[:, 2]) > 1e-7
        base_yaw = 0.0
        if valid.all():
            scales = (z_top_mm - camera[2, 3]) / rays[:, 2]
            valid = scales > 0
            if valid.all():
                plane_xy = camera[:2, 3] + scales[:, None] * rays[:, :2]
                plane_contour = plane_xy.astype(np.float32)
                base_yaw = float(cv2.minAreaRect(plane_contour)[2])
                moments = cv2.moments(plane_contour)
                min_ratio = self.cfg["min_rectified_area_ratio"]
                if touches_gripper:
                    # 轮廓碰到固定指掩膜时提高面积门槛，把缺角方块标记为局部遮挡（partial_occlusion）。
                    min_ratio = max(min_ratio, self.cfg["min_area_ratio_near_gripper"])
                partial |= moments["m00"] < min_ratio * self.cfg["cube_edge_mm"] ** 2
                if not partial:
                    # 用完整顶面的平面质心代替图像质心，消除斜视导致的质心偏差。
                    if moments["m00"] > 0:
                        center[:2] = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
                        corrected = camera[:3, :3].T @ (center - camera[:3, 3])
                        xy = corrected[:2] / corrected[2]
                        z_cam = corrected[2] * 0.001
                        uv = cv2.projectPoints(corrected[None], np.zeros(3), np.zeros(3),
                                               self.kin.K, self.kin.dist)[0].ravel()
        if theta_ref_deg is None:
            points = np.array([center, center + np.r_[tool[:2, 0] * 10.0, 0.0]])
            pts_cam = (points - camera[:3, 3]) @ camera[:3, :3]
            image = cv2.projectPoints(pts_cam, np.zeros(3), np.zeros(3), self.kin.K, self.kin.dist)[0][:, 0]
            delta = image[1] - image[0]
            theta_ref_deg = float(np.rad2deg(np.arctan2(delta[1], delta[0])))

        velocity_valid = previous is not None and not (partial or previous.partial_occlusion)
        speed = 0.0
        if velocity_valid:
            # 帧间图像变化包含目标运动和腕部自运动。用两端 Ls @ Jc @ qdot 的均值
            # 近似这段时间的相机光流，扣除后低通再供 IBVS 前馈。
            measured = (xy - previous.xy) / dt
            previous_twist, previous_L = self._previous_motion
            twist = Jc @ q_dot_rad_s
            L = interaction_xy(*xy, z_cam)
            camera_motion = 0.5 * (L @ twist + previous_L @ previous_twist)
            instant = measured - camera_motion
            alpha = dt / (self.cfg["velocity_tau_s"] + dt)
            self.velocity += alpha * (instant - self.velocity)
            speed = float(np.linalg.norm(center[:2] - previous.center_base_mm[:2]) / dt)
        elif previous is not None:
            # 遮挡时让已有前馈衰减，抓取门限仍以 velocity_valid 判断是否可信。
            self.velocity *= self.cfg["velocity_tau_s"] / (self.cfg["velocity_tau_s"] + dt)
        self._previous_motion = (Jc @ q_dot_rad_s, interaction_xy(*xy, z_cam))
        observation = WristObservation(
            uv, xy, timestamp_s, theta, wrap_angle_90(theta - theta_ref_deg),
            bool(valid.all() and not partial), partial, area, area_ratio, z_cam, center, base_yaw,
            self.velocity.copy(), self.velocity * self.kin.focal, speed, velocity_valid,
        )
        self.previous = observation
        return observation
