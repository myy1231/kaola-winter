"""腕部 RGB 跟踪，输出 M2.1 的蓝块位置、方形顶面朝向、遮挡和目标速度。"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from ..core.kinematics import SO101Kinematics, interaction_xy
from .gemini305_rgbd import blue_mask


def wrap_angle_90(angle_deg: float) -> float:
    """利用正方形的 90° 对称性，把角误差折回 [-45°, 45°)。"""
    return (angle_deg + 45.0) % 90.0 - 45.0


class YoloBlueGate:
    """用 Task 1 训练的 YOLO-Seg 模型在腕部画面上做低延迟语义门控（仅保留蓝块实例）。"""

    def __init__(self, gate_cfg: dict):
        self.cfg = dict(gate_cfg)
        self.weights = Path(self.cfg["weights"]).expanduser().resolve()
        if not self.weights.is_file():
            raise FileNotFoundError(f"Wrist YOLO-Seg weights not found: {self.weights}")
        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise ImportError("ultralytics is required when wrist_tracker.yolo_gate is enabled") from error
        self.device = self._resolve_device(str(self.cfg.get("device", "auto")))
        self.imgsz = int(self.cfg.get("imgsz", 640))
        self.conf = float(self.cfg.get("conf", 0.45))
        self.half = bool(self.cfg.get("half", False)) and self.device.startswith("cuda")
        self.class_name = str(self.cfg.get("class_name", "blue_cube"))

        self.model = YOLO(str(self.weights))
        if getattr(self.model, "task", None) != "segment":
            raise ValueError(f"Wrist YOLO gate requires a segment model, got {getattr(self.model, 'task', None)!r}")
        names = getattr(self.model, "names", None) or {}
        if isinstance(names, list):
            names = {idx: name for idx, name in enumerate(names)}
        matched = [int(k) for k, v in names.items() if str(v) == self.class_name]
        if not matched:
            raise ValueError(f"Wrist YOLO gate class {self.class_name!r} not found in model names {names}")
        self.class_id = matched[0]

    @staticmethod
    def _resolve_device(device: str) -> str:
        if device != "auto":
            return device
        try:
            import torch
            if torch.cuda.is_available():
                return "cuda:0"
        except Exception:
            pass
        return "cpu"

    def predict_masks(self, bgr: np.ndarray) -> list[tuple[float, np.ndarray]]:
        """返回按置信度降序排列的 (score, binary_uint8_mask) 列表，尺寸与输入图一致。"""
        if self.model is None:
            return []
        height, width = bgr.shape[:2]
        kwargs = dict(
            imgsz=self.imgsz,
            retina_masks=False,
            conf=self.conf,
            classes=[self.class_id],
            device=self.device,
            verbose=False,
        )
        if self.half:
            kwargs["half"] = True
        result = self.model.predict(bgr, **kwargs)[0]
        if result.masks is None or result.boxes is None or len(result.boxes) == 0:
            return []
        scores = result.boxes.conf.detach().cpu().numpy().astype(float)
        masks_data = result.masks.data.detach().cpu().numpy()
        outputs: list[tuple[float, np.ndarray]] = []
        for score, raw in zip(scores, masks_data):
            if raw.shape != (height, width):
                raw = cv2.resize(raw.astype(np.float32), (width, height), interpolation=cv2.INTER_LINEAR)
            binary = (raw >= 0.5).astype(np.uint8) * 255
            if np.any(binary):
                outputs.append((float(score), binary))
        outputs.sort(key=lambda item: item[0], reverse=True)
        return outputs

    def __call__(self, bgr: np.ndarray) -> list[tuple[float, np.ndarray]]:
        return self.predict_masks(bgr)

    def warmup(self, bgr: np.ndarray, runs: int = 2) -> None:
        """上电前预热 CUDA 核与推理管线，避免首帧闭环产生延迟尖峰。"""
        for _ in range(max(1, int(runs))):
            self.predict_masks(bgr)

    def close(self) -> None:
        """释放模型引用与 CUDA 缓存（M2.1 结束切入 M2.2 前调用）。"""
        self.model = None
        if self.device.startswith("cuda"):
            try:
                import torch
                if torch.cuda.is_available():
                    torch.cuda.empty_cache()
            except Exception:
                pass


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
    velocity_status: str = "initial"
    gate_source: str = "hsv"
    yolo_confidence: float | None = None
    touches_gripper: bool = False
    rectified_area_ratio: float | None = None


class WristBlueTracker:
    """将腕部蓝色轮廓校正到已知顶面，并从帧间运动中扣除相机自运动。

    可选启用 YOLO-Seg 语义门控：先用低延迟分割锁定真蓝块实例并轻度膨胀为门控区，
    再与原生分辨率 HSV 及夹指屏蔽多边形取交集保留锐利边缘，并叠加 3D 工作区防呆校验。
    """

    # 已锁目标在工作区边界被拖拽时允许短距越界，供 IBVS 边界制动；未锁建锁严格要求在工作区内。
    _TRACKING_WORKSPACE_SLACK_MM = -35.0

    def __init__(
        self,
        cfg: dict,
        kinematics: SO101Kinematics,
        *,
        yolo_gate: YoloBlueGate | Callable[[np.ndarray], list[tuple[float, np.ndarray]]] | bool | None = None,
    ):
        """按标定分辨率建立掩膜，将固定/活动夹指屏蔽区缩放到当前图像。"""
        self.cfg = cfg["wrist_tracker"]
        self._match_window_s = cfg["state_machine"]["lost_s"]
        self.kin = kinematics
        self.width, self.height = cfg["image_size"]
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (self.cfg["morph_size_px"],) * 2)
        self.allowed = np.full((self.height, self.width), 255, np.uint8)
        ref_size = self.cfg.get("exclude_image_size", cfg["image_size"])
        for polygon in self.cfg["exclude_polygons"]:
            points = np.rint(np.asarray(polygon) * (np.array([self.width, self.height]) / ref_size))
            cv2.fillPoly(self.allowed, [points.astype(np.int32)], 0)
        self.exclusion_edge = cv2.dilate(255 - self.allowed, np.ones((3, 3), np.uint8))

        gate_cfg = self.cfg.get("yolo_gate") or {}
        dilate_px = int(gate_cfg.get("dilate_px", 5))
        self._yolo_dilate_kernel = (
            cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * dilate_px + 1, 2 * dilate_px + 1))
            if dilate_px > 0 else None
        )
        self._max_missed_yolo_frames = int(gate_cfg.get("max_missed_frames", 2))
        self._fallback_radius_px = float(gate_cfg.get("fallback_radius_px", 110.0))
        self._owns_yolo_gate = False
        if yolo_gate is True:
            if gate_cfg.get("enabled", False):
                self.yolo_gate = YoloBlueGate(gate_cfg)
                self._owns_yolo_gate = True
            else:
                self.yolo_gate = None
        elif yolo_gate is False or yolo_gate is None:
            self.yolo_gate = None
        else:
            self.yolo_gate = yolo_gate

        self.last_gate_source = "hsv"
        self._positions: deque[WristObservation] = deque(maxlen=8)
        self.reset()

    @property
    def previous(self) -> WristObservation | None:
        """最近的完整定位，只能作为匹配提示或连续差分的起点。"""
        return self._positions[-1] if self._positions else None

    def reset(self) -> None:
        """新任务、时钟异常或目标失锁后重新建锁。"""
        self._positions.clear()
        self._last_frame_s = None
        self.velocity = np.zeros(2)
        self._missed_yolo_frames = 0
        self.invalidate_velocity("initial")

    def invalidate_velocity(self, reason: str) -> None:
        """打断差分，不丢弃用于重新匹配的位置，也不把失效速度当成静止。"""
        self._previous_flow = None
        self.velocity_status = reason

    def _match_center(self, timestamp_s: float) -> np.ndarray | None:
        """连续跟踪用最近位置，断续后用近期最多三个完整位置的中值抑制单帧偏移。"""
        while self._positions and timestamp_s - self._positions[0].timestamp_s > self._match_window_s:
            self._positions.popleft()
        if not self._positions:
            return None
        if self._previous_flow is not None or len(self._positions) < 3:
            return self.previous.center_base_mm
        return np.median([self._positions[i].center_base_mm for i in (-3, -2, -1)], axis=0)

    def _decay(self, elapsed_s: float) -> None:
        """无可靠测速时按实际帧间隔衰减，内部记忆不直接输出给控制器。"""
        self.velocity *= np.exp(-elapsed_s / self.cfg["velocity_tau_s"])

    def _measure_velocity(self, xy: np.ndarray, center: np.ndarray, flow: np.ndarray,
                          elapsed_s: float) -> float | None:
        """完整帧更新归一化前馈，返回基座平面的原始速度（mm/s）供推块守卫使用。"""
        previous = self.previous
        old_flow, self._previous_flow = self._previous_flow, flow
        if previous is None or old_flow is None:
            self._decay(elapsed_s)
            if self.velocity_status != "initial":
                self.velocity_status = f"warmup_after_{self.velocity_status}"
            return None

        # 仅相邻完整帧可差分，两端 Ls @ Jc @ qdot 的均值近似腕部自运动的光流。
        instant = (xy - previous.xy) / elapsed_s - .5 * (flow + old_flow)
        if not previous.velocity_valid:
            # 恢复后的首次测速只沿用与新运动同向且不超过新测速的分量。
            # 遮挡期间停下或反向时，不能让旧前馈把夹爪带向原来的方向。
            length_sq = float(instant @ instant)
            keep = np.clip((self.velocity @ instant) / length_sq, 0., 1.) if length_sq > 0. else 0.
            self.velocity = keep * instant
        alpha = elapsed_s / (self.cfg["velocity_tau_s"] + elapsed_s)
        self.velocity += alpha * (instant - self.velocity)
        self.velocity_status = "valid"
        return float(np.linalg.norm(center[:2] - previous.center_base_mm[:2]) / elapsed_s)

    def close(self) -> None:
        """释放由本跟踪器持有的 YOLO 门控资源。"""
        if self._owns_yolo_gate and hasattr(self.yolo_gate, "close"):
            self.yolo_gate.close()
            self.yolo_gate = None
            self._owns_yolo_gate = False

    def _undistort(self, pixels: np.ndarray) -> np.ndarray:
        """把畸变像素（px）转换为 camera 归一化坐标。"""
        return cv2.undistortPointsIter(np.asarray(pixels, dtype=float).reshape(-1, 1, 2),
                                       self.kin.K, self.kin.dist, None, None,
                                       (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-10)
                                       ).reshape(-1, 2)

    def _hsv_blue_mask(self, bgr: np.ndarray, region_mask: np.ndarray | None = None) -> np.ndarray:
        """提取原生分辨率 HSV 蓝块掩膜；给定门控区时仅在紧包围盒内做色彩与形态学运算以降低延迟。"""
        if region_mask is None:
            mask = blue_mask(bgr, self.cfg["hsv"], min_saturation=0) & self.allowed
            mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, self.kernel)
            mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, self.kernel) & self.allowed
        else:
            ys, xs = np.nonzero(region_mask)
            if ys.size == 0:
                return np.zeros((self.height, self.width), np.uint8)
            pad = int(self.cfg["morph_size_px"]) + 2
            x0, x1 = max(0, int(xs.min()) - pad), min(self.width, int(xs.max()) + pad + 1)
            y0, y1 = max(0, int(ys.min()) - pad), min(self.height, int(ys.max()) + pad + 1)
            sub_allowed = self.allowed[y0:y1, x0:x1]
            sub = blue_mask(bgr[y0:y1, x0:x1], self.cfg["hsv"], min_saturation=0) & sub_allowed
            sub = cv2.morphologyEx(sub, cv2.MORPH_OPEN, self.kernel)
            sub = cv2.morphologyEx(sub, cv2.MORPH_CLOSE, self.kernel) & sub_allowed & region_mask[y0:y1, x0:x1]
            mask = np.zeros((self.height, self.width), np.uint8)
            mask[y0:y1, x0:x1] = sub
        if self.cfg.get("roi") is not None:
            x, y, width, height = self.cfg["roi"]
            roi = np.zeros_like(mask)
            roi[y:y + height, x:x + width] = mask[y:y + height, x:x + width]
            mask = roi
        return mask

    def _semantic_gate_mask(
        self,
        detections: list[tuple[float, np.ndarray]],
        last_uv: np.ndarray | None,
    ) -> tuple[np.ndarray | None, bool, bool]:
        """第 1 层：返回 (门控区掩膜或 None, 是否命中门控/允许继续, 是否处于短时漏检兜底)。"""
        if self.yolo_gate is None:
            self.last_gate_source = "hsv"
            return None, True, False
        if detections:
            self._missed_yolo_frames = 0
            gate_mask = np.zeros((self.height, self.width), np.uint8)
            for _, raw_mask in detections:
                if raw_mask.shape != (self.height, self.width):
                    raw_mask = cv2.resize(raw_mask, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
                gate_mask |= np.where(raw_mask > 0, np.uint8(255), np.uint8(0))
            if self._yolo_dilate_kernel is not None:
                gate_mask = cv2.dilate(gate_mask, self._yolo_dilate_kernel)
            self.last_gate_source = "yolo"
            return gate_mask, True, False

        # YOLO 偶发单帧漏检且已有稳定锁时，仅在上帧重投影局部圆窗内短时续跟；无锁绝不盲回纯 HSV。
        if (self._previous_flow is not None and last_uv is not None
                and self._missed_yolo_frames < self._max_missed_yolo_frames):
            self._missed_yolo_frames += 1
            local_gate = np.zeros((self.height, self.width), np.uint8)
            center_px = (int(round(float(last_uv[0]))), int(round(float(last_uv[1]))))
            cv2.circle(local_gate, center_px, int(round(self._fallback_radius_px)), 255, -1)
            self.last_gate_source = "fallback"
            return local_gate, True, True

        self.last_gate_source = "none"
        return None, False, False

    def observe(self, bgr: np.ndarray, timestamp_s: float, q_deg: np.ndarray, q_dot_rad_s: np.ndarray,
                z_top_mm: float, theta_ref_deg: float | None = None) -> WristObservation | None:
        """处理一帧标定尺寸的 BGR 图像，返回目标观测，无法定位时返回 None。

        timestamp_s 为同一单调时钟上的帧时间（s），关节角（deg）和速度
        （rad/s）应已回溯到估计曝光时刻。z_top_mm 是 base 系水平顶面的 Z，
        可选 theta_ref_deg 是图像内参考角。偏航和速度有单独的有效性标志。
        """
        if bgr.shape != (self.height, self.width, 3):
            raise ValueError("Wrist observations require the calibrated image size")
        if not np.isfinite(timestamp_s) or (self._last_frame_s is not None and timestamp_s <= self._last_frame_s):
            self.reset()
            self.velocity_status = "invalid_timestamp"
            return None
        if self.previous is not None and timestamp_s - self.previous.timestamp_s > self._match_window_s:
            self.reset()
            self.velocity_status = "lost"
        elapsed = 0. if self._last_frame_s is None else timestamp_s - self._last_frame_s
        self._last_frame_s = timestamp_s
        if elapsed > self.cfg["max_dt_s"] and self._previous_flow is not None:
            self.invalidate_velocity("frame_gap")

        tool = self.kin.forward_tool(q_deg)
        camera, _, Jc, _, _, _ = self.kin.task_geometry(q_deg)
        last_uv = None
        hint = self._match_center(timestamp_s)
        if hint is not None:
            # 即使测速已中断，仍可用近期位置重投影筛选目标。旧位置不能单独续锁。
            last_cam = camera[:3, :3].T @ (hint - camera[:3, 3])
            if last_cam[2] > 0:
                last_uv = cv2.projectPoints(last_cam[None], np.zeros(3), np.zeros(3),
                                            self.kin.K, self.kin.dist)[0].ravel()
            if last_uv is None or not np.isfinite(last_uv).all():
                self.reset()
                self._last_frame_s = timestamp_s
                last_uv = None

        continuous = self._previous_flow is not None
        detections = [] if self.yolo_gate is None else self.yolo_gate(bgr)
        gate_mask, ok, used_fallback = self._semantic_gate_mask(detections, last_uv)
        if not ok:
            self.invalidate_velocity("gate_miss")
            self._decay(elapsed)
            return None
        mask = self._hsv_blue_mask(bgr, gate_mask)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        rejected_at_gripper = False
        image_area = mask.size
        low, high = self.cfg["area_ratio_bounds"]
        for contour in contours:
            area = cv2.contourArea(contour)
            if not (self.cfg["min_area_fraction"] * image_area <= area
                    <= self.cfg["max_area_fraction"] * image_area):
                continue
            moments = cv2.moments(contour)
            if moments["m00"] <= 0:
                continue
            uv = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
            distance = 0.0 if last_uv is None else float(np.linalg.norm(uv - last_uv))
            if distance > self.cfg["continuity_gate_px"]:
                continue
            xy = self._undistort(uv)[0]
            try:
                center, z_cam = self.kin.plane_intersection(camera, xy, z_top_mm)
            except ValueError:
                continue

            # 第 3 层：3D 反投影工作区硬过滤，杜绝底座或桌外蓝色干扰物建锁/续跟。
            margin_mm = float(self.kin.workspace_signed_margin_mm(center[:2]))
            min_margin = 0.0 if (not continuous or used_fallback) else self._TRACKING_WORKSPACE_SLACK_MM
            if margin_mm < min_margin:
                continue

            expected = (self.kin.focal[0] * self.cfg["cube_edge_mm"] / (z_cam * 1000.0)) ** 2
            area_ratio = float(area / expected)
            x, y, w, h = cv2.boundingRect(contour)
            clipped = x <= 1 or y <= 1 or x + w >= self.width - 1 or y + h >= self.height - 1
            pixels = contour[:, 0, :]
            touches_gripper = bool(self.exclusion_edge[pixels[:, 1], pixels[:, 0]].any())
            if used_fallback and (clipped or touches_gripper):
                rejected_at_gripper |= touches_gripper
                continue
            # 无历史跟踪锁时拒绝贴边残影或尺度严重异常的轮廓，避免误建锁。
            if not continuous and (clipped or not (low * 0.7 <= area_ratio <= high * 1.25)):
                continue

            candidates.append((distance, -area, uv, xy, center, z_cam, area_ratio, clipped, touches_gripper, contour))
        if not candidates:
            self.invalidate_velocity("fallback_at_gripper" if rejected_at_gripper else "no_candidate")
            self._decay(elapsed)
            return None
        (_, negative_area, uv, xy, center, z_cam, area_ratio,
         clipped, touches_gripper, contour) = min(candidates, key=lambda item: item[:2])
        area = -negative_area

        rect = cv2.minAreaRect(contour)
        width, height = rect[1]
        theta = float(rect[2])
        partial = (clipped or not low <= area_ratio <= high
                   or max(width, height) / max(min(width, height), 1.0) > self.cfg["max_aspect_ratio"])
        # 斜视使正方形在图像中变形。将整条轮廓射线打到已知顶面，
        # 再在 base 平面测边缘朝向和面积。原始图像角仍用于像素域角误差。
        npixels = self._undistort(contour[:, 0, :])
        rays = np.c_[npixels, np.ones(len(npixels))] @ camera[:3, :3].T
        valid = abs(rays[:, 2]) > 1e-7
        base_yaw = 0.0
        rectified_area_ratio = None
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
                    # 轮廓碰到夹指屏蔽多边形时提高面积门槛，把缺角方块标记为局部遮挡（partial_occlusion）。
                    min_ratio = max(min_ratio, self.cfg["min_area_ratio_near_gripper"])
                rectified_area_ratio = moments["m00"] / self.cfg["cube_edge_mm"] ** 2
                partial |= rectified_area_ratio < min_ratio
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

        complete = bool(valid.all() and not partial)
        if complete:
            flow = interaction_xy(*xy, z_cam) @ (Jc @ q_dot_rad_s)
            speed = self._measure_velocity(xy, center, flow, elapsed)
        else:
            self.invalidate_velocity("occluded" if partial else "invalid_geometry")
            self._decay(elapsed)
            speed = None

        # YOLO 可能同时输出多个蓝色实例，仅记录覆盖本次候选中心的实例分数。
        confidence = None
        for score, raw in detections:
            x = int(uv[0] * raw.shape[1] / self.width)
            y = int(uv[1] * raw.shape[0] / self.height)
            if 0 <= x < raw.shape[1] and 0 <= y < raw.shape[0] and raw[y, x] > 0:
                confidence = float(score)
                break
        feedforward = self.velocity.copy() if speed is not None else np.zeros(2)
        observation = WristObservation(
            uv, xy, timestamp_s, theta, wrap_angle_90(theta - theta_ref_deg),
            complete, partial, area, area_ratio, z_cam, center, base_yaw,
            feedforward, feedforward * self.kin.focal, speed if speed is not None else 0., speed is not None,
            self.velocity_status, self.last_gate_source, confidence, touches_gripper, rectified_area_ratio,
        )
        if complete:
            self._positions.append(observation)
        return observation
