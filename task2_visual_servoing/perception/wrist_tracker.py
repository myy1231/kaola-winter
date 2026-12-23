"""腕部 RGB 跟踪，输出 M2.1 的蓝块位置、方形顶面朝向、遮挡和目标速度。"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path
from time import perf_counter
import warnings
import zlib

import cv2
import numpy as np

from ..core.kinematics import SO101Kinematics, interaction_xy
from .gemini305_rgbd import ExternalCubeEstimate, blue_mask

_CUBE_CORNERS_8 = np.array([
    [-0.5, -0.5, 0.0], [0.5, -0.5, 0.0], [0.5, 0.5, 0.0], [-0.5, 0.5, 0.0],
    [-0.5, -0.5, -1.0], [0.5, -0.5, -1.0], [0.5, 0.5, -1.0], [-0.5, 0.5, -1.0],
], dtype=float)
_CUBE_EDGES_12 = (
    (0, 1), (1, 2), (2, 3), (3, 0),
    (4, 5), (5, 6), (6, 7), (7, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)
_CUBE_WIRE_20 = np.vstack((
    _CUBE_CORNERS_8,
    [0.5 * (_CUBE_CORNERS_8[a] + _CUBE_CORNERS_8[b]) for a, b in _CUBE_EDGES_12],
))
_CONTOUR_SAMPLE_FRACS = (np.arange(64, dtype=float) + 0.5) / 64.0


def _convex_hull_8_idx(u_list: list[float], v_list: list[float]) -> list[int]:
    """8 个投影顶点的 Andrew 单调链凸包顶点索引（标准坐标 CCW）。"""
    order = sorted(range(8), key=lambda i: (u_list[i], v_list[i]))
    lower: list[int] = []
    for i in order:
        xi, yi = u_list[i], v_list[i]
        while len(lower) >= 2:
            a, b = lower[-2], lower[-1]
            if (u_list[b] - u_list[a]) * (yi - v_list[a]) - (v_list[b] - v_list[a]) * (xi - u_list[a]) <= 0.0:
                lower.pop()
            else:
                break
        lower.append(i)
    upper: list[int] = []
    for i in reversed(order):
        xi, yi = u_list[i], v_list[i]
        while len(upper) >= 2:
            a, b = upper[-2], upper[-1]
            if (u_list[b] - u_list[a]) * (yi - v_list[a]) - (v_list[b] - v_list[a]) * (xi - u_list[a]) <= 0.0:
                upper.pop()
            else:
                break
        upper.append(i)
    return lower[:-1] + upper[:-1]


def _project_distorted_fast(points_cam: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    """快速畸变投影：5 参数 Brown-Conrady 直接向量化，其余阶数回退 OpenCV。"""
    if len(dist) == 5:
        x = points_cam[:, 0] / points_cam[:, 2]
        y = points_cam[:, 1] / points_cam[:, 2]
        r2 = x * x + y * y
        k1, k2, p1, p2, k3 = (float(v) for v in dist)
        radial = 1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))
        xy2 = 2.0 * x * y
        xd = x * radial + p1 * xy2 + p2 * (r2 + 2.0 * x * x)
        yd = y * radial + p1 * (r2 + 2.0 * y * y) + p2 * xy2
        return np.column_stack((K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2]))
    return cv2.projectPoints(points_cam, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)


def wrap_angle_90(angle_deg: float) -> float:
    """利用正方形的 90° 对称性，把角误差折回 [-45°, 45°)。"""
    return (angle_deg + 45.0) % 90.0 - 45.0


class _GraphInference:
    """单线程固定尺寸 PyTorch 前向。每帧仍走同一预测器的预处理、NMS 和分割后处理。"""

    def __init__(self, predictor, bgr):
        import torch

        self.predictor = predictor
        self.shape = bgr.shape
        with torch.inference_mode(), torch.cuda.device(predictor.device):
            self.image = predictor.preprocess([bgr])
            stream = torch.cuda.Stream()
            stream.wait_stream(torch.cuda.current_stream())
            with torch.cuda.stream(stream):
                for _ in range(3):
                    predictor.inference(self.image)
            torch.cuda.current_stream().wait_stream(stream)
            self.graph = torch.cuda.CUDAGraph()
            with torch.cuda.graph(self.graph, stream=stream):
                self.prediction = predictor.inference(self.image)

    def __call__(self, bgr):
        import torch

        with torch.inference_mode(), torch.cuda.device(self.predictor.device):
            if bgr.shape != self.shape:
                raise ValueError("Wrist frame shape changed after CUDA graph warmup")
            self.image.copy_(self.predictor.preprocess([bgr]))
            self.graph.replay()
            return self.predictor.postprocess(self.prediction, self.image, [bgr])[0]


class YoloBlueGate:
    """用 Task 1 训练的 YOLO-Seg 模型在腕部画面上做低延迟语义门控（仅保留蓝块实例）。"""

    def __init__(self, gate_cfg: dict):
        self.cfg = dict(gate_cfg)
        self._graph = None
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

    @staticmethod
    def _unpad_and_resize_mask(raw: np.ndarray, height: int, width: int) -> np.ndarray:
        """扣除 YOLO LetterBox 居中填充后再缩放到原图尺寸，避免纵横比压缩导致目标边缘被裁切。"""
        mh, mw = raw.shape[:2]
        if (mh, mw) == (height, width):
            return raw
        gain = min(mh / height, mw / width)
        content_h = max(int(round(height * gain)), 1)
        content_w = max(int(round(width * gain)), 1)
        top = max(0, int(round((mh - content_h) / 2.0 - 0.1)))
        left = max(0, int(round((mw - content_w) / 2.0 - 0.1)))
        bottom = min(mh, top + content_h)
        right = min(mw, left + content_w)
        cropped = raw[top:bottom, left:right]
        if cropped.shape == (height, width):
            return cropped
        return cv2.resize(cropped.astype(np.float32, copy=False), (width, height), interpolation=cv2.INTER_LINEAR)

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
        result = self._graph(bgr) if self._graph is not None else self.model.predict(bgr, **kwargs)[0]
        if result.masks is None or result.boxes is None or len(result.boxes) == 0:
            return []
        scores = result.boxes.conf.detach().cpu().numpy().astype(float)
        masks_data = result.masks.data.detach().cpu().numpy()
        outputs: list[tuple[float, np.ndarray]] = []
        for score, raw in zip(scores, masks_data):
            if raw.shape != (height, width):
                raw = self._unpad_and_resize_mask(raw, height, width)
            binary = (raw >= 0.5).astype(np.uint8) * 255
            if np.any(binary):
                outputs.append((float(score), binary))
        outputs.sort(key=lambda item: item[0], reverse=True)
        return outputs

    def __call__(self, bgr: np.ndarray) -> list[tuple[float, np.ndarray]]:
        return self.predict_masks(bgr)

    def warmup(self, bgr: np.ndarray, runs: int = 2) -> None:
        """上电前预热 CUDA 核与推理管线，避免首帧闭环产生延迟尖峰。"""
        self._graph = None
        for _ in range(max(1, int(runs))):
            expected = self.predict_masks(bgr)
        if self.device.startswith("cuda") and self.cfg.get("cuda_graph", False):
            try:
                self._graph = _GraphInference(self.model.predictor, bgr)
                actual = self.predict_masks(bgr)
                if len(actual) != len(expected) or any(
                        a != b or not np.array_equal(mask_a, mask_b)
                        for (a, mask_a), (b, mask_b) in zip(actual, expected)):
                    raise ValueError("CUDA graph warmup predictions differ")
            except Exception as error:
                # 只在预热时回退。闭环中推理报错必须交给上层停止，不能复用上帧输出。
                self._graph = None
                warnings.warn(f"Wrist CUDA graph unavailable, using model.predict: {error}", RuntimeWarning)
                self.predict_masks(bgr)

    @property
    def graph_active(self) -> bool:
        return self._graph is not None

    def close(self) -> None:
        """释放模型引用与 CUDA 缓存（M2.1 结束切入 M2.2 前调用）。"""
        self._graph = None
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
    visible_iou: float | None = None
    primary_failure: str | None = None


@dataclass(frozen=True)
class FixedJawCheckResult:
    """零 FK 固定指像素自检结果（完全不依赖关节编码器或外置相机）。"""

    passed: bool
    status: str
    shift_px: float | None = None
    dx_px: float | None = None
    dy_px: float | None = None
    top_v_px: float | None = None
    scanlines: int = 0
    max_shift_px: float = 4.0


@dataclass(frozen=True)
class _WristShape:
    """腕部轮廓的定位结果，尚未写入测速历史。"""
    center: np.ndarray
    theta: float
    yaw: float
    area: float
    area_ratio: float
    touches_gripper: bool
    rectified_area_ratio: float | None
    partial: bool
    visible_iou: float | None = None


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
        freeze_motion_mm: float = 1.5,
        freeze_motion_deg: float = 0.5,
    ):
        """按标定分辨率建立掩膜，将固定/活动夹指屏蔽区缩放到当前图像。"""
        self.cfg = cfg["wrist_tracker"]
        self._match_window_s = cfg["state_machine"]["lost_s"]
        self._min_external_confidence = cfg["state_machine"]["min_external_confidence"]
        self._recovery = self.cfg["rgbd_recovery"]
        self.kin = kinematics
        self.width, self.height = cfg["image_size"]
        self.kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (self.cfg["morph_size_px"],) * 2)
        self.allowed = np.full((self.height, self.width), 255, np.uint8)
        ref_size = self.cfg.get("exclude_image_size", cfg["image_size"])
        for polygon in self.cfg.get("exclude_polygons") or []:
            if isinstance(polygon, (list, tuple, np.ndarray)) and len(polygon) >= 3:
                points = np.rint(np.asarray(polygon, dtype=float) * (np.array([self.width, self.height]) / ref_size))
                cv2.fillPoly(self.allowed, [points.astype(np.int32)], 0)
        self.exclusion_edge = cv2.dilate(255 - self.allowed, np.ones((3, 3), np.uint8))
        self._init_fixed_jaw_check(ref_size)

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

        self._freeze_motion_mm = float(freeze_motion_mm)
        self._freeze_motion_deg = float(freeze_motion_deg)
        self.fit_3d_cube = bool(self.cfg.get("fit_3d_cube", True))
        self.last_gate_source = "hsv"
        self.last_gate_ms = None
        self.last_fit_3d_ms: float | None = None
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
        self._last_frame_digest: tuple[int, int] | None = None
        self._last_change_camera: np.ndarray | None = None
        self._frame_frozen = False
        self._same_frame_as_prev = False
        self.velocity = np.zeros(2)
        self._missed_yolo_frames = 0
        self.invalidate_velocity("initial")

    @staticmethod
    def _frame_digest(bgr: np.ndarray) -> tuple[int, int]:
        """全帧 64-bit 内容摘要（无下采样盲区），用于交叉核对冻结重打时间戳的重复画面。"""
        raw = np.ascontiguousarray(bgr)
        mid = raw.shape[0] // 2
        return zlib.crc32(memoryview(raw[:mid])), zlib.crc32(memoryview(raw[mid:]))

    def _camera_moved_enough(self, camera: np.ndarray) -> bool:
        if self._last_change_camera is None:
            return False
        pos_diff = float(np.linalg.norm(camera[:3, 3] - self._last_change_camera[:3, 3]))
        if pos_diff >= self._freeze_motion_mm:
            return True
        cos_val = float(np.clip(
            0.5 * (np.trace(camera[:3, :3].T @ self._last_change_camera[:3, :3]) - 1.0),
            -1.0, 1.0,
        ))
        return float(np.rad2deg(np.arccos(cos_val))) >= self._freeze_motion_deg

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

    def _init_fixed_jaw_check(self, exclude_ref_size) -> None:
        """预计算零 FK 固定指自检搜索掩膜、外沿粘连环及解耦边缘参考。"""
        jcfg = self.cfg.get("fixed_jaw_check")
        self._fixed_jaw_enabled = bool(isinstance(jcfg, dict) and jcfg.get("enabled", False))
        self._fixed_jaw_misconfigured = False
        self._fixed_jaw_max_shift_px = float(jcfg.get("max_shift_px", 4.0)) if isinstance(jcfg, dict) else 4.0
        self._fixed_jaw_startup_frames = int(jcfg.get("startup_frames", 5)) if isinstance(jcfg, dict) else 5
        if not self._fixed_jaw_enabled:
            return
        polys = self.cfg.get("exclude_polygons")
        if not isinstance(polys, list) or not polys or len(polys[0]) < 3:
            self._fixed_jaw_misconfigured = True
            return
        scale_excl = np.array([self.width, self.height], dtype=float) / np.asarray(exclude_ref_size, dtype=float)
        poly0 = np.rint(np.asarray(self.cfg["exclude_polygons"][0], dtype=float) * scale_excl).astype(np.int32)
        base_mask = np.zeros((self.height, self.width), dtype=np.uint8)
        cv2.fillPoly(base_mask, [poly0], 255)
        ref_size = np.asarray(jcfg["ref_image_size"], dtype=float)
        sx, sy = self.width / ref_size[0], self.height / ref_size[1]
        base_area = int(cv2.countNonZero(base_mask))
        if base_area < max(100, int(round(400.0 * sx * sy))):
            self._fixed_jaw_misconfigured = True
            return
        s_min = min(sx, sy)
        dilate_px = max(4, int(round(int(jcfg["search_dilate_px"]) * s_min)))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * dilate_px + 1, 2 * dilate_px + 1))
        search_mask = cv2.dilate(base_mask, kernel)
        eroded = cv2.erode(search_mask, np.ones((5, 5), dtype=np.uint8))
        outer_ring = (search_mask > 0) & (eroded == 0)
        bottom_margin = max(4, int(round(8.0 * sy)))
        outer_ring[self.height - bottom_margin:, :] = False
        self._fixed_jaw_base_mask = base_mask
        self._fixed_jaw_base_area = int(cv2.countNonZero(base_mask))
        self._fixed_jaw_search_mask = search_mask
        self._fixed_jaw_outer_ring = outer_ring
        self._fixed_jaw_ring_hit_limit = max(6, int(round(15.0 * s_min)))
        self._fixed_jaw_seed_uv = (
            int(np.clip(round(float(jcfg["seed_uv"][0]) * sx), 0, self.width - 1)),
            int(np.clip(round(float(jcfg["seed_uv"][1]) * sy), 0, self.height - 1)),
        )
        self._fixed_jaw_ref_top_v = float(jcfg["reference_top_v_px"]) * sy
        rows = np.rint(np.asarray(jcfg["reference_left_rows"], dtype=float) * sy).astype(int)
        rows = np.clip(rows, 0, self.height - 1)
        left_u = np.asarray(jcfg["reference_left_u"], dtype=float) * sx
        self._fixed_jaw_rows = rows
        self._fixed_jaw_ref_left_u = left_u
        # 左缘斜率 du/dv，用于从固定扫描行左缘位移中解耦垂直位移 dy 带来的伪横移。
        self._fixed_jaw_left_slope = float(np.polyfit(rows.astype(float), left_u, 1)[0])
        self._fixed_jaw_min_row_width = max(4, int(round(int(jcfg["min_row_width_px"]) * sx)))
        self._fixed_jaw_min_scanlines = int(jcfg["min_scanlines"])
        self._fixed_jaw_hsv = jcfg["hsv"]
        self._fixed_jaw_bottom_touch_y = self.height - max(5, int(round(10.0 * sy)))

    def check_fixed_jaw_mount(self, bgr: np.ndarray | None) -> FixedJawCheckResult:
        """在腕部原图中做零 FK 固定指位置自检，独立判断 T_tool_cam 是否相对夹爪松动。"""
        max_shift = self._fixed_jaw_max_shift_px
        if not self._fixed_jaw_enabled:
            return FixedJawCheckResult(True, "disabled", max_shift_px=max_shift)
        if self._fixed_jaw_misconfigured:
            return FixedJawCheckResult(False, "misconfigured", max_shift_px=max_shift)
        if bgr is None or not isinstance(bgr, np.ndarray) or bgr.shape != (self.height, self.width, 3):
            return FixedJawCheckResult(False, "invalid_frame", max_shift_px=max_shift)
        blue = blue_mask(bgr, self._fixed_jaw_hsv)
        masked = cv2.bitwise_and(blue, self._fixed_jaw_search_mask)
        num, labels, stats, _ = cv2.connectedComponentsWithStats(masked)
        seed_u, seed_v = self._fixed_jaw_seed_uv
        lbl = int(labels[seed_v, seed_u])
        if lbl == 0:
            min_area = max(400, int(round(0.30 * self._fixed_jaw_base_area)))
            best_area = 0
            for cid in range(1, num):
                area = int(stats[cid, cv2.CC_STAT_AREA])
                bottom = int(stats[cid, cv2.CC_STAT_TOP] + stats[cid, cv2.CC_STAT_HEIGHT])
                if area >= min_area and bottom >= self._fixed_jaw_bottom_touch_y and area > best_area:
                    if np.any((labels == cid) & (self._fixed_jaw_base_mask > 0)):
                        best_area = area
                        lbl = cid
        if lbl == 0:
            return FixedJawCheckResult(False, "jaw_not_found", max_shift_px=max_shift)
        jaw_mask = labels == lbl
        if int(np.count_nonzero(jaw_mask & self._fixed_jaw_outer_ring)) >= self._fixed_jaw_ring_hit_limit:
            return FixedJawCheckResult(False, "merged_or_clipped", max_shift_px=max_shift)
        row_counts = jaw_mask.sum(axis=1)
        wide_rows = np.flatnonzero(row_counts >= self._fixed_jaw_min_row_width)
        if len(wide_rows) == 0:
            return FixedJawCheckResult(False, "jaw_not_found", max_shift_px=max_shift)
        top_v = float(wide_rows[0])
        dy_px = top_v - self._fixed_jaw_ref_top_v
        min_edge_px = max(6, self._fixed_jaw_min_row_width // 2)
        dx_samples: list[float] = []
        for row_y, ref_u in zip(self._fixed_jaw_rows, self._fixed_jaw_ref_left_u, strict=True):
            xs = np.flatnonzero(jaw_mask[int(row_y)])
            if len(xs) >= min_edge_px:
                dx_samples.append(float(xs[0]) - float(ref_u))
        if len(dx_samples) < self._fixed_jaw_min_scanlines:
            return FixedJawCheckResult(
                False, "jaw_not_found", top_v_px=round(top_v, 2),
                scanlines=len(dx_samples), max_shift_px=max_shift,
            )
        dx_obs = float(np.median(dx_samples))
        dx_px = float(dx_obs + self._fixed_jaw_left_slope * dy_px)
        shift_px = float(np.hypot(dx_px, dy_px))
        passed = shift_px <= max_shift
        return FixedJawCheckResult(
            passed=passed,
            status="ok" if passed else "shift_exceeded",
            shift_px=float(round(shift_px, 2)),
            dx_px=float(round(dx_px, 2)),
            dy_px=float(round(dy_px, 2)),
            top_v_px=float(round(top_v, 2)),
            scanlines=len(dx_samples),
            max_shift_px=float(max_shift),
        )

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
            # Gemini 补检区域可覆盖大半幅图，避免枚举每一个非零像素。
            x, y, w, h = cv2.boundingRect(region_mask)
            if w == 0 or h == 0:
                return np.zeros((self.height, self.width), np.uint8)
            pad = int(self.cfg["morph_size_px"]) + 2
            x0, x1 = max(0, x - pad), min(self.width, x + w + pad)
            y0, y1 = max(0, y - pad), min(self.height, y + h + pad)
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
                if raw_mask.dtype == np.uint8:
                    cv2.bitwise_or(gate_mask, raw_mask, dst=gate_mask)
                else:
                    gate_mask |= (raw_mask > 0).astype(np.uint8) * 255
            cv2.threshold(gate_mask, 0, 255, cv2.THRESH_BINARY, dst=gate_mask)
            if self._yolo_dilate_kernel is not None:
                # 保留膨胀核半径的边界，结果与整幅图膨胀逐像素一致。
                kernel = self._yolo_dilate_kernel
                x, y, w, h = cv2.boundingRect(gate_mask)
                pad = kernel.shape[0] // 2
                region = gate_mask[max(0, y-pad):y+h+pad, max(0, x-pad):x+w+pad]
                cv2.dilate(region, kernel, dst=region)
            self.last_gate_source = "yolo"
            return gate_mask, True, False

        # YOLO 偶发单帧漏检且已有稳定锁时，仅在上帧重投影局部圆窗内短时续跟；无锁绝不盲回纯 HSV。
        if (self._previous_flow is not None and last_uv is not None
                and self.previous.gate_source not in ("gemini_rgbd", "gemini_rgb")
                and self._missed_yolo_frames < self._max_missed_yolo_frames):
            self._missed_yolo_frames += 1
            local_gate = np.zeros((self.height, self.width), np.uint8)
            center_px = (int(round(float(last_uv[0]))), int(round(float(last_uv[1]))))
            cv2.circle(local_gate, center_px, int(round(self._fallback_radius_px)), 255, -1)
            self.last_gate_source = "fallback"
            return local_gate, True, True

        self.last_gate_source = "none"
        return None, False, False

    def _plane_contour(self, pixels: np.ndarray, camera: np.ndarray, z_top_mm: float) -> np.ndarray | None:
        """把畸变轮廓射线打到已知高度水平面，返回基座 XY（mm）。"""
        rays = np.c_[self._undistort(pixels), np.ones(len(pixels))] @ camera[:3, :3].T
        if not np.all(abs(rays[:, 2]) > 1e-7):
            return None
        scale = (z_top_mm - camera[2, 3]) / rays[:, 2]
        if not np.all(scale > 0):
            return None
        return (camera[:2, 3] + rays[:, :2] * scale[:, None]).astype(np.float32)

    def _sample_visible_contour(self, contour: np.ndarray) -> np.ndarray | None:
        """沿外轮廓弧长均匀采样，仅保留远离夹指屏蔽边界和图像边缘的实拍边缘点。"""
        pts = contour[:, 0, :].astype(float)
        if len(pts) < 3:
            return None
        nxt = np.empty_like(pts)
        nxt[:-1] = pts[1:]
        nxt[-1] = pts[0]
        diff = nxt - pts
        seg_len = np.hypot(diff[:, 0], diff[:, 1])
        cum = np.cumsum(seg_len)
        total = float(cum[-1])
        if total < 12.0:
            return None
        arc = _CONTOUR_SAMPLE_FRACS * total
        idx = np.searchsorted(cum, arc)
        np.minimum(idx, len(pts) - 1, out=idx)
        t = (arc - (cum[idx] - seg_len[idx])) / np.maximum(seg_len[idx], 1e-9)
        sampled = pts[idx] + diff[idx] * t[:, None]
        ix = np.clip(np.rint(sampled[:, 0]).astype(int), 0, self.width - 1)
        iy = np.clip(np.rint(sampled[:, 1]).astype(int), 0, self.height - 1)
        vis = (
            (self.exclusion_edge[iy, ix] == 0)
            & (ix > 1) & (iy > 1)
            & (ix < self.width - 2) & (iy < self.height - 2)
        )
        out = sampled[vis]
        return out if len(out) >= 12 else None

    def _cube_hull_distorted(self, cx: float, cy: float, yaw_rad: float, z_top_mm: float,
                             edge_mm: float, camera: np.ndarray) -> np.ndarray | None:
        """投影 8 顶点与 12 条棱中点到畸变图像，返回立体轮廓凸包像素坐标。"""
        c, s = float(np.cos(yaw_rad)), float(np.sin(yaw_rad))
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        w_pts = _CUBE_WIRE_20 @ (edge_mm * Rz.T) + np.array([cx, cy, z_top_mm])
        pc = (w_pts - camera[:3, 3]) @ camera[:3, :3]
        if not np.all(pc[:, 2] > 1.0):
            return None
        uv_dist = _project_distorted_fast(pc, self.kin.K, self.kin.dist)
        if not np.isfinite(uv_dist).all() or np.max(np.abs(uv_dist)) > 4 * max(self.width, self.height):
            return None
        return cv2.convexHull(uv_dist.astype(np.float32)).reshape(-1, 2)

    def _fit_3d_cube(
        self,
        contour: np.ndarray,
        camera: np.ndarray,
        z_top_mm: float,
        init_xy: np.ndarray,
        init_yaw_deg: float,
        *,
        max_shift_mm: float = 28.0,
    ) -> dict | None:
        """用 8 顶点 3D 立方体投影凸包对可见边缘做解析雅可比 IRLS 精修 (cx, cy, yaw)。

        去畸变实拍边缘点仅计算一次，迭代全在针孔投影域解析求导以保证 <2 ms 实时预算；
        收敛后做一次带畸变 20 点凸包光栅化，输出 allowed 区域内可见 IoU、可见比例与边缘残差。
        """
        start = perf_counter()
        pairs = self._sample_visible_contour(contour)
        if pairs is None:
            return None
        norm_xy = cv2.undistortPointsIter(
            pairs.reshape(-1, 1, 2), self.kin.K, self.kin.dist, None, None,
            (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 8, 1e-8),
        ).reshape(-1, 2)
        fx, fy = float(self.kin.K[0, 0]), float(self.kin.K[1, 1])
        u0, v0 = float(self.kin.K[0, 2]), float(self.kin.K[1, 2])
        ox = norm_xy[:, 0] * fx + u0
        oy = norm_xy[:, 1] * fy + v0
        ox_col = ox[:, None]
        oy_col = oy[:, None]

        edge = float(self.cfg["cube_edge_mm"])
        cam_R = camera[:3, :3]
        cam_t = camera[:3, 3]
        r00, r01, r02 = float(cam_R[0, 0]), float(cam_R[0, 1]), float(cam_R[0, 2])
        r10, r11, r12 = float(cam_R[1, 0]), float(cam_R[1, 1]), float(cam_R[1, 2])
        r20, r21, r22 = float(cam_R[2, 0]), float(cam_R[2, 1]), float(cam_R[2, 2])
        tx_c, ty_c, tz_c = float(cam_t[0]), float(cam_t[1]), float(cam_t[2])
        ex = _CUBE_CORNERS_8[:, 0] * edge
        ey = _CUBE_CORNERS_8[:, 1] * edge
        wz = _CUBE_CORNERS_8[:, 2] * edge + (z_top_mm - tz_c)
        wz_r20, wz_r21, wz_r22 = wz * r20, wz * r21, wz * r22

        # 预剥离斜视立面平移初值：若用顶面质心起算，首步可跳过 ~30% 迭代。
        cx, cy = float(init_xy[0]), float(init_xy[1])
        yaw_rad = float(np.deg2rad(init_yaw_deg))
        row_idx = np.arange(len(ox))
        err: np.ndarray | None = None

        for it in range(6):
            c = float(np.cos(yaw_rad))
            s = float(np.sin(yaw_rad))
            rx = c * ex - s * ey
            ry = s * ex + c * ey
            wx = rx + (cx - tx_c)
            wy = ry + (cy - ty_c)
            pcx = wx * r00 + wy * r10 + wz_r20
            pcy = wx * r01 + wy * r11 + wz_r21
            pcz = wx * r02 + wy * r12 + wz_r22
            if float(pcz.min()) <= 1.0:
                return None
            inv_z = 1.0 / pcz
            xn = pcx * inv_z
            yn = pcy * inv_z
            u = xn * fx + u0
            v = yn * fy + v0
            hidx = _convex_hull_8_idx(u.tolist(), v.tolist())
            if len(hidx) < 3:
                return None
            ha_arr = np.asarray(hidx, dtype=int)
            hb_arr = np.roll(ha_arr, -1)
            px = u[ha_arr]
            py = v[ha_arr]
            edx = u[hb_arr] - px
            edy = v[hb_arr] - py
            elen = np.hypot(edx, edy)
            inv_l = 1.0 / np.maximum(elen, 1e-12)
            tx_e = edx * inv_l
            ty_e = edy * inv_l
            dx = ox_col - px
            dy = oy_col - py
            t_param = np.clip((dx * tx_e + dy * ty_e) * inv_l, 0.0, 1.0)
            rx_o = dx - t_param * edx
            ry_o = dy - t_param * edy
            d2 = rx_o * rx_o + ry_o * ry_o
            best_k = np.argmin(d2, axis=1)
            min_d = np.sqrt(d2[row_idx, best_k])
            inside = (dx * ty_e - dy * tx_e).max(axis=1) <= 0.0
            err = np.where(inside, -min_d, min_d)

            fx_z = fx * inv_z
            fy_z = fy * inv_z
            du_dcx = fx_z * (r00 - xn * r02)
            dv_dcx = fy_z * (r01 - yn * r02)
            du_dcy = fx_z * (r10 - xn * r12)
            dv_dcy = fy_z * (r11 - yn * r12)
            du_dy = fx_z * ((-ry * r00 + rx * r10) - xn * (-ry * r02 + rx * r12))
            dv_dy = fy_z * ((-ry * r01 + rx * r11) - yn * (-ry * r02 + rx * r12))

            tb = t_param[row_idx, best_k]
            ta = 1.0 - tb
            ia = ha_arr[best_k]
            ib = hb_arr[best_k]
            on_edge = (tb > 1e-6) & (tb < 1.0 - 1e-6)
            r_x = rx_o[row_idx, best_k]
            r_y = ry_o[row_idx, best_k]
            inv_d = np.where(min_d > 1e-9, np.where(inside, -1.0, 1.0) / np.maximum(min_d, 1e-9), 0.0)
            nx = np.where(on_edge, ty_e[best_k], r_x * inv_d)
            ny = np.where(on_edge, -tx_e[best_k], r_y * inv_d)

            j0 = -(nx * (ta * du_dcx[ia] + tb * du_dcx[ib]) + ny * (ta * dv_dcx[ia] + tb * dv_dcx[ib]))
            j1 = -(nx * (ta * du_dcy[ia] + tb * du_dcy[ib]) + ny * (ta * dv_dcy[ia] + tb * dv_dcy[ib]))
            j2 = -(nx * (ta * du_dy[ia] + tb * du_dy[ib]) + ny * (ta * dv_dy[ia] + tb * dv_dy[ib]))
            w_irls = 1.0 / np.maximum(1.0, np.abs(err) * 0.5)
            wj0, wj1, wj2 = w_irls * j0, w_irls * j1, w_irls * j2
            A00 = float(j0 @ wj0) + 0.01
            A01 = float(j0 @ wj1)
            A02 = float(j0 @ wj2)
            A11 = float(j1 @ wj1) + 0.01
            A12 = float(j1 @ wj2)
            A22 = float(j2 @ wj2) + 0.1
            b0 = float(wj0 @ err)
            b1 = float(wj1 @ err)
            b2 = float(wj2 @ err)
            c00 = A11 * A22 - A12 * A12
            c01 = A12 * A02 - A01 * A22
            c02 = A01 * A12 - A11 * A02
            det = A00 * c00 + A01 * c01 + A02 * c02
            if abs(det) < 1e-12:
                break
            inv_det = 1.0 / det
            c11 = A00 * A22 - A02 * A02
            c12 = A01 * A02 - A00 * A12
            c22 = A00 * A11 - A01 * A01
            dx_step = max(-8.0, min(8.0, (c00 * b0 + c01 * b1 + c02 * b2) * inv_det))
            dy_step = max(-8.0, min(8.0, (c01 * b0 + c11 * b1 + c12 * b2) * inv_det))
            dyaw_step = max(-0.25, min(0.25, (c02 * b0 + c12 * b1 + c22 * b2) * inv_det))
            cx -= dx_step
            cy -= dy_step
            yaw_rad -= dyaw_step
            if abs(dx_step) < 0.03 and abs(dy_step) < 0.03 and abs(dyaw_step) < 0.002:
                break

        if err is None or np.hypot(cx - init_xy[0], cy - init_xy[1]) > max_shift_mm:
            return None
        hull_dist = self._cube_hull_distorted(cx, cy, yaw_rad, z_top_mm, edge, camera)
        if hull_dist is None or len(hull_dist) < 3:
            return None
        bx, by, bw, bh = cv2.boundingRect(contour)
        hx0 = max(0, min(bx - 1, int(np.floor(hull_dist[:, 0].min())) - 1))
        hy0 = max(0, min(by - 1, int(np.floor(hull_dist[:, 1].min())) - 1))
        hx1 = min(self.width, max(bx + bw + 1, int(np.ceil(hull_dist[:, 0].max())) + 2))
        hy1 = min(self.height, max(by + bh + 1, int(np.ceil(hull_dist[:, 1].max())) + 2))
        if hx1 <= hx0 or hy1 <= hy0:
            return None
        exp_full = np.zeros((hy1 - hy0, hx1 - hx0), np.uint8)
        cv2.fillConvexPoly(exp_full, np.rint((hull_dist - [hx0, hy0]) * 16).astype(np.int32), 255, shift=4)
        exp_full_area = cv2.countNonZero(exp_full)
        if exp_full_area < 20:
            return None
        exp_vis = exp_full & self.allowed[hy0:hy1, hx0:hx1]
        exp_vis_area = cv2.countNonZero(exp_vis)
        act_mask = np.zeros_like(exp_full)
        cv2.drawContours(act_mask, [contour], -1, 255, cv2.FILLED, offset=(-hx0, -hy0))
        inter = cv2.countNonZero(exp_vis & act_mask)
        union = cv2.countNonZero(exp_vis | act_mask)
        iou = inter / max(1, union)
        vis_frac = exp_vis_area / max(1, exp_full_area)
        model_area_ratio = cv2.countNonZero(act_mask) / max(1, exp_full_area)
        rmse = float(np.sqrt(np.mean(err * err)))
        hull_clipped = bool(
            np.any(hull_dist[:, 0] <= 1.0) or np.any(hull_dist[:, 1] <= 1.0)
            or np.any(hull_dist[:, 0] >= self.width - 2.0) or np.any(hull_dist[:, 1] >= self.height - 2.0)
        )
        self.last_fit_3d_ms = (perf_counter() - start) * 1000.0
        return {
            "center_xy": np.array([cx, cy], dtype=float),
            "yaw_deg": float(np.rad2deg(yaw_rad) % 90.0),
            "iou": float(iou),
            "vis_frac": float(vis_frac),
            "model_area_ratio": float(model_area_ratio),
            "rmse_px": rmse,
            "hull_clipped": hull_clipped,
        }

    def _primary_shape(self, bgr: np.ndarray, camera: np.ndarray, z_top_mm: float,
                       last_uv: np.ndarray | None, detections: list[tuple[float, np.ndarray]]
                       ) -> tuple[_WristShape | None, str | None]:
        """优先使用原有腕部检测，返回候选和需要补充识别的原因。"""
        continuous = self._previous_flow is not None
        gate_mask, ok, used_fallback = self._semantic_gate_mask(detections, last_uv)
        if not ok:
            return None, "gate_miss"
        mask = self._hsv_blue_mask(bgr, gate_mask)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        candidates = []
        rejected_at_gripper = False
        image_area = mask.size
        low, high = self.cfg["area_ratio_bounds"]
        # 启用 3D 立方体拟合时，大斜视角下可见立面可使投影面积达到顶面名义值的 ~2.0×，
        # 放宽建锁预筛上限，真实形状由后续 3D 凸包 IoU + 边缘残差守卫。
        high_filter = max(high * 1.25, 2.35) if self.fit_3d_cube else high * 1.25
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
            if not continuous and (clipped or not (low * 0.7 <= area_ratio <= high_filter)):
                continue

            candidates.append((distance, -area, center, area_ratio, clipped, touches_gripper, contour))
        if not candidates:
            return None, "fallback_at_gripper" if rejected_at_gripper else "no_candidate"
        (_, negative_area, center, area_ratio,
         clipped, touches_gripper, contour) = min(candidates, key=lambda item: item[:2])
        area = -negative_area

        rect = cv2.minAreaRect(contour)
        width, height = rect[1]
        theta = float(rect[2])
        partial = (clipped or not low <= area_ratio <= high
                   or max(width, height) / max(min(width, height), 1.0) > self.cfg["max_aspect_ratio"])
        # 斜视使正方形在图像中变形。将整条轮廓射线打到已知顶面，
        # 再在 base 平面测边缘朝向和面积。原始图像角仍用于像素域角误差。
        plane = self._plane_contour(contour[:, 0, :], camera, z_top_mm)
        if plane is None:
            return None, "invalid_geometry"
        rect_center, sides, plane_yaw = cv2.minAreaRect(plane)
        base_yaw = float(plane_yaw)
        moments = cv2.moments(plane)
        min_ratio = self.cfg["min_rectified_area_ratio"]
        if touches_gripper:
            min_ratio = max(min_ratio, self.cfg["min_area_ratio_near_gripper"])
        rectified_area_ratio = moments["m00"] / self.cfg["cube_edge_mm"] ** 2
        partial |= rectified_area_ratio < min_ratio

        if self.fit_3d_cube:
            # 连续跟踪且与上一帧非完全相同静帧时，若位置与偏航变化较小则以上帧 3D 解热启动，
            # 可减少迭代并稳定压低耗时；完全重复静帧保持冷启动以保证输出零浮点漂移。
            init_xy = center[:2]
            init_yaw = base_yaw
            if (continuous and not self._same_frame_as_prev and self.previous is not None
                    and np.linalg.norm(self.previous.center_base_mm[:2] - center[:2]) <= 12.0
                    and abs(wrap_angle_90(self.previous.base_yaw_deg - base_yaw)) <= 12.0):
                init_xy = self.previous.center_base_mm[:2]
                init_yaw = self.previous.base_yaw_deg
            fit = self._fit_3d_cube_with_check(
                contour, camera, z_top_mm, init_xy, init_yaw, clipped, touches_gripper,
                rectified_area_ratio, min_ratio, continuous, used_fallback,
            )
            if fit is not None:
                fit_center = np.array([fit["center_xy"][0], fit["center_xy"][1], z_top_mm], dtype=float)
                fit_partial = fit["partial"]
                fit_yaw = fit["yaw_deg"]
                # 图像域偏航仍用拟合后的顶面边投影，避免立面斜边或夹指缺角拉偏像素角。
                fit_theta = self._project_top_theta(fit_center, fit_yaw, camera, theta)
                shape = _WristShape(
                    fit_center, fit_theta, fit_yaw, area, fit["model_area_ratio"],
                    touches_gripper, rectified_area_ratio, fit_partial, fit["iou"],
                )
                return shape, "occluded" if fit_partial else None

        if not partial:
            # 固定夹指掩膜可能只切去顶面一角，剩余面积的质心会向外偏。
            # 两个跨度都与实物边长相符时沿用求偏航的外接矩形中心。每侧
            # 允许约一个像素的栅格误差，其他完整观测仍用顶面平面质心。
            span_tol_mm = 2. * z_cam * 1000. / min(self.kin.focal)
            if touches_gripper and max(abs(s - self.cfg["cube_edge_mm"]) for s in sides) <= span_tol_mm:
                center[:2] = rect_center
            else:
                center[:2] = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
        shape = _WristShape(center, theta, base_yaw, area, area_ratio, touches_gripper,
                            rectified_area_ratio, partial)
        return shape, "occluded" if partial else None

    def _project_top_theta(self, center: np.ndarray, yaw_deg: float, camera: np.ndarray,
                           fallback_theta: float) -> float:
        """将 3D 拟合后的方块顶面 +X 边方向投影到图像，返回与 minAreaRect 同口径的像素角。"""
        a = np.deg2rad(yaw_deg)
        pts = np.array([center, center + np.array([10.0 * np.cos(a), 10.0 * np.sin(a), 0.0])])
        pc = (pts - camera[:3, 3]) @ camera[:3, :3]
        if not np.all(pc[:, 2] > 1.0):
            return fallback_theta
        uv = _project_distorted_fast(pc, self.kin.K, self.kin.dist)
        delta = uv[1] - uv[0]
        if not np.isfinite(delta).all() or np.hypot(delta[0], delta[1]) < 1e-6:
            return fallback_theta
        return float(np.rad2deg(np.arctan2(delta[1], delta[0])))

    def _fit_3d_cube_with_check(
        self,
        contour: np.ndarray,
        camera: np.ndarray,
        z_top_mm: float,
        init_xy: np.ndarray,
        init_yaw_deg: float,
        clipped: bool,
        touches_gripper: bool,
        rectified_area_ratio: float,
        min_rectified_ratio: float,
        continuous: bool,
        used_fallback: bool,
    ) -> dict | None:
        """执行 3D 轮廓精修并综合 IoU、可见比例与边缘残差给出遮挡判定。"""
        # 用 2D 顶面切片做斜视验证时，实拍高度应按 3D 立方体投影面积检验；
        # 若拟合中心漂出工作区则视为无效拟合，回退原路径由原门限处理。
        fit = self._fit_3d_cube(contour, camera, z_top_mm, init_xy, init_yaw_deg)
        if fit is None:
            return None
        margin_mm = float(self.kin.workspace_signed_margin_mm(fit["center_xy"]))
        min_margin = 0.0 if (not continuous or used_fallback) else self._TRACKING_WORKSPACE_SLACK_MM
        if margin_mm < min_margin:
            return None
        # 质量底线：allowed 内可见轮廓 IoU、未贴边、且在夹指外遮挡时有足够可见比例。
        # 斜视角度大时可见立面会自动进入 3D 凸包，不再用 2D 顶面 area_ratio/长宽比误杀。
        # 贴近夹指时允许可见立面一角被遮（vis_frac >= 0.85 且 rectified_area_ratio >= min_rectified_ratio），
        # 顶面缺口较大时仍标记 partial_occlusion 以触发 Gemini 补检或跟踪保守增益。
        min_iou = 0.84 if touches_gripper else 0.80
        min_vis_frac = self.cfg["min_area_ratio_near_gripper"] if touches_gripper else self.cfg["min_rectified_area_ratio"]
        max_rmse_px = 7.5
        vis_ok = fit["vis_frac"] >= min_vis_frac or (
            touches_gripper and rectified_area_ratio >= min_rectified_ratio and fit["vis_frac"] >= 0.85
        )
        fit_partial = bool(
            clipped or fit["hull_clipped"]
            or fit["iou"] < min_iou
            or fit["rmse_px"] > max_rmse_px
            or not vis_ok
            or not (0.70 <= fit["model_area_ratio"] <= 1.25)
        )
        fit["partial"] = fit_partial
        return fit

    def _recover_rgbd(self, bgr: np.ndarray, camera: np.ndarray, z_top_mm: float, timestamp_s: float,
                      external: ExternalCubeEstimate, last_uv: np.ndarray | None) -> _WristShape | None:
        """Gemini 提供独立搜索区，用本帧腕部可见轮廓拟合标准方块，避免沿用残缺质心。"""
        cfg = self._recovery
        prior = external.center_xyz_base_mm
        if (external.timestamp_s is None or not abs(timestamp_s - external.timestamp_s) <= cfg["max_skew_s"]
                or not self._min_external_confidence <= external.confidence <= 1.
                or not (external.matches_table_rgb(z_top_mm) if external.valid_depth_ratio is None
                        else .3 <= external.valid_depth_ratio <= 1.)
                or not np.isfinite(prior).all() or not self.kin.point_in_workspace(prior[:2])
                or not abs(external.top_z_base_mm - z_top_mm) <= cfg["max_height_delta_mm"]):
            return None

        edge = self.cfg["cube_edge_mm"]
        corners = np.array([[-1., -1.], [1., -1.], [1., 1.], [-1., 1.]])
        # 用多段边界保留近距离腕部图像的镜头畸变。
        t = np.arange(12)[:, None, None] / 12.
        outline = (corners + t * (np.roll(corners, -1, axis=0) - corners)).transpose(1, 0, 2).reshape(-1, 2)

        def project(points):
            xyz = np.column_stack((points, np.full(len(points), z_top_mm)))
            cam = (xyz - camera[:3, 3]) @ camera[:3, :3]
            if np.any(cam[:, 2] <= 0):
                return None
            uv = cv2.projectPoints(cam, np.zeros(3), np.zeros(3), self.kin.K, self.kin.dist)[0][:, 0]
            if not np.isfinite(uv).all() or np.max(abs(uv)) > 4 * max(self.width, self.height):
                return None
            return np.rint(uv).astype(np.int32)

        radius = edge / np.sqrt(2.) + cfg["max_center_delta_mm"] + 3.
        roi = project(prior[:2] + radius * outline)
        if roi is None:
            return None
        search = np.zeros_like(self.allowed)
        cv2.fillPoly(search, [roi], 255)
        mask = self._hsv_blue_mask(bgr, search)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        best = None
        for contour in contours:
            area = cv2.contourArea(contour)
            if not self.cfg["min_area_fraction"] <= area / mask.size <= self.cfg["max_area_fraction"]:
                continue
            pixels = contour[:, 0, :]
            if np.any(pixels <= 1) or np.any(pixels >= [self.width - 2, self.height - 2]):
                continue
            touches = bool(self.exclusion_edge[pixels[:, 1], pixels[:, 0]].any())
            plane = self._plane_contour(pixels, camera, z_top_mm)
            if plane is None:
                continue
            ratio = cv2.contourArea(plane) / edge**2
            if self.fit_3d_cube:
                # 3D 立方体可见轮廓补检：以 Gemini 先验或平面质心为初值精修，
                # 允许大斜视下立面使 plane 面积大于 1.12，仍要求 allowed 内可见 IoU 与可见比例达标。
                init_yaw = float(cv2.minAreaRect(plane)[2])
                seeds = [prior[:2]]
                pm = cv2.moments(plane)
                if pm["m00"] > 0:
                    plane_ctr = np.array([pm["m10"] / pm["m00"], pm["m01"] / pm["m00"]], dtype=float)
                    if np.linalg.norm(plane_ctr - prior[:2]) <= cfg["max_center_delta_mm"] + 15.0:
                        seeds.insert(0, plane_ctr)
                for seed_xy in seeds:
                    fit = self._fit_3d_cube(contour, camera, z_top_mm, seed_xy, init_yaw, max_shift_mm=32.0)
                    if fit is None or fit["hull_clipped"]:
                        continue
                    center = fit["center_xy"]
                    if (not self.kin.point_in_workspace(center)
                            or np.linalg.norm(center - prior[:2]) > cfg["max_center_delta_mm"]):
                        continue
                    min_vis = cfg["min_visible_fraction"] if touches else self.cfg["min_area_ratio_near_gripper"]
                    if fit["vis_frac"] < min_vis or fit["iou"] < cfg["min_visible_iou"]:
                        continue
                    xyz = np.r_[center, z_top_mm]
                    cam_pt = camera[:3, :3].T @ (xyz - camera[:3, 3])
                    if cam_pt[2] <= 0:
                        continue
                    uv_c = _project_distorted_fast(cam_pt[None], self.kin.K, self.kin.dist)[0]
                    if (np.any(uv_c <= 1) or np.any(uv_c >= [self.width - 2, self.height - 2])
                            or (last_uv is not None and np.linalg.norm(uv_c - last_uv) > self.cfg["continuity_gate_px"])):
                        continue
                    if best is not None and best.visible_iou is not None and fit["iou"] <= best.visible_iou:
                        continue
                    theta = self._project_top_theta(xyz, fit["yaw_deg"], camera, float(cv2.minAreaRect(contour)[2]))
                    best = _WristShape(xyz, theta, fit["yaw_deg"], area, fit["model_area_ratio"],
                                       touches, ratio, False, fit["iou"])
                    break
                continue
            # 只有已知夹指能解释缺角时才放宽面积要求，拒绝任意遮挡或蓝色碎片。
            min_fraction = cfg["min_visible_fraction"] if touches else self.cfg["min_area_ratio_near_gripper"]
            if not min_fraction <= ratio <= 1.12:
                continue
            middle, sides, yaw = cv2.minAreaRect(plane)
            if not (.5 * edge <= min(sides) and max(sides) <= 1.10 * edge):
                continue
            angle = np.deg2rad(yaw)
            axes = np.array([[np.cos(angle), np.sin(angle)], [-np.sin(angle), np.cos(angle)]])
            boundary = .5 * edge * outline @ axes
            # 缺角时外接矩形通常仍有两条完整跨度。整条边被遮住时，从相对边反推中心。
            delta = np.maximum(0., edge - np.array(sides)) * .5
            offsets = [[0.] if d < .5 else [-d, d] for d in delta]
            for dx in offsets[0]:
                for dy in offsets[1]:
                    center = middle + np.array([dx, dy]) @ axes
                    if (not self.kin.point_in_workspace(center)
                            or np.linalg.norm(center - prior[:2]) > cfg["max_center_delta_mm"]):
                        continue
                    uv = project(np.vstack((center, center + boundary)))
                    if (uv is None or np.any(uv <= 1) or np.any(uv >= [self.width - 2, self.height - 2])
                            or (last_uv is not None and np.linalg.norm(uv[0] - last_uv) > self.cfg["continuity_gate_px"])):
                        continue
                    x, y, w, h = cv2.boundingRect(np.vstack((uv[1:], pixels)))
                    expected = np.zeros((h, w), np.uint8)
                    cv2.fillPoly(expected, [uv[1:] - np.array([x, y], np.int32)], 255)
                    expected &= self.allowed[y:y+h, x:x+w]
                    actual = mask[y:y+h, x:x+w]
                    iou = cv2.countNonZero(expected & actual) / max(1, cv2.countNonZero(expected | actual))
                    if iou < cfg["min_visible_iou"] or (best is not None and iou <= best.visible_iou):
                        continue
                    xyz = np.r_[center, z_top_mm]
                    depth = (xyz - camera[:3, 3]) @ camera[:3, 2]
                    area_ratio = area / (self.kin.focal[0] * edge / depth)**2
                    best = _WristShape(xyz, float(cv2.minAreaRect(contour)[2]), yaw, area, area_ratio,
                                       touches, ratio, False, iou)
        return best

    def observe(self, bgr: np.ndarray, timestamp_s: float, q_deg: np.ndarray, q_dot_rad_s: np.ndarray,
                z_top_mm: float, theta_ref_deg: float | None = None, *,
                external: ExternalCubeEstimate | None = None) -> WristObservation | None:
        """处理一帧标定尺寸的 BGR 图像，返回目标观测，无法定位时返回 None。

        timestamp_s 为同一单调时钟上的帧时间（s），关节角（deg）和速度
        （rad/s）应已回溯到估计曝光时刻。z_top_mm 是 base 系水平顶面的 Z，
        可选 theta_ref_deg 是图像内参考角。external 由入口检查时效后提供，只在主检测不足时使用。
        """
        self.last_gate_ms = None
        self.last_fit_3d_ms = None
        if bgr.shape != (self.height, self.width, 3):
            raise ValueError("Wrist observations require the calibrated image size")
        if not np.isfinite(timestamp_s) or (self._last_frame_s is not None and timestamp_s <= self._last_frame_s):
            self.reset()
            self.velocity_status = "invalid_timestamp"
            return None
        elapsed = 0. if self._last_frame_s is None else timestamp_s - self._last_frame_s
        tool = self.kin.forward_tool(q_deg)
        camera, _, Jc, _, _, _ = self.kin.task_geometry(q_deg)
        digest = self._frame_digest(bgr)
        if self._last_frame_digest is not None and digest == self._last_frame_digest:
            self._same_frame_as_prev = True
            if self._frame_frozen or self._camera_moved_enough(camera):
                # 相机在 3D 空间已显著位移/转动但整帧像素零变化，判定为冻结重打时间戳。
                self._frame_frozen = True
                self._last_frame_s = timestamp_s
                self.invalidate_velocity("frozen_frame")
                self._decay(elapsed)
                return None
        else:
            self._same_frame_as_prev = False
            self._last_frame_digest = digest
            self._last_change_camera = camera.copy()
            self._frame_frozen = False
        if self.previous is not None and timestamp_s - self.previous.timestamp_s > self._match_window_s:
            self.reset()
            self._last_frame_digest = digest
            self._last_change_camera = camera.copy()
            self.velocity_status = "lost"
        self._last_frame_s = timestamp_s
        if elapsed > self.cfg["max_dt_s"] and self._previous_flow is not None:
            self.invalidate_velocity("frame_gap")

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

        detections = []
        if self.yolo_gate is not None:
            start = perf_counter()
            detections = self.yolo_gate(bgr)
            self.last_gate_ms = (perf_counter() - start) * 1000
        shape, primary_failure = self._primary_shape(bgr, camera, z_top_mm, last_uv, detections)
        if primary_failure and external is not None:
            recovered = self._recover_rgbd(bgr, camera, z_top_mm, timestamp_s, external, last_uv)
            if recovered is not None:
                shape = recovered
                self.last_gate_source = "gemini_rgb" if external.valid_depth_ratio is None else "gemini_rgbd"
        if shape is None:
            self.invalidate_velocity(primary_failure)
            self._decay(elapsed)
            return None
        center, theta = shape.center, shape.theta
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

        complete = not shape.partial
        if complete:
            flow = interaction_xy(*xy, z_cam) @ (Jc @ q_dot_rad_s)
            speed = self._measure_velocity(xy, center, flow, elapsed)
        else:
            self.invalidate_velocity(primary_failure)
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
            complete, shape.partial, shape.area, shape.area_ratio, z_cam, center, shape.yaw,
            feedforward, feedforward * self.kin.focal, speed if speed is not None else 0., speed is not None,
            self.velocity_status, self.last_gate_source, confidence, shape.touches_gripper,
            shape.rectified_area_ratio, shape.visible_iou, primary_failure,
        )
        if complete:
            self._positions.append(observation)
        return observation
