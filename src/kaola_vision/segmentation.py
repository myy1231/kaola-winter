"""YOLO11m-Seg 实例分割前端与在线桌面背景/未知遮挡物（Don't-Care）掩膜估计。

设计目标：
1. 语义实例分割：用 `YOLO11m-Seg` 直接输出 `blue_cube`、`pink_frame`、`orange_frame` 三类掩膜，
   避免对称物体关键点编号跳变，并在源头屏蔽同色蓝色夹爪与光照色温波动。
2. 颜色无关的未知遮挡检测：无需为绿色/黄色/黑色等杂物单独定义类别，直接在粉框外侧在线采样当前空桌面
   的 CIE Lab 颜色统计；在蓝块附近把“既不是蓝块、又明显偏离空桌面”的区域（绿块、粉框壁、夹爪等）统一标记为
   遮挡忽略区（`valid_mask = 0`），避免后续 6D 渲染对齐被遮挡物推偏。
"""

from __future__ import annotations

from pathlib import Path
from typing import Iterable

import cv2
import numpy as np

from .hsv_segmentation import color_exclusion_mask

SEG_CLASSES: dict[int, str] = {
    0: "blue_cube",
    1: "pink_frame",
    2: "orange_frame",
}

COLOR_TO_CLASS: dict[str, str] = {
    "blue": "blue_cube",
    "pink": "pink_frame",
    "orange": "orange_frame",
}

CLASS_TO_COLOR: dict[str, str] = {v: k for k, v in COLOR_TO_CLASS.items()}


def resolve_device(device: str = "auto") -> str:
    """自动优先选择本地 CUDA GPU（RTX 5060），不可用时安全回退 CPU。"""
    if device != "auto":
        return device
    try:
        import torch
        if torch.cuda.is_available():
            return "cuda:0"
    except Exception:
        pass
    return "cpu"


class SegModel:
    """封装 Ultralytics YOLO11-Seg 权重，带单帧结果缓存与原生分辨率掩膜输出。"""

    def __init__(
        self,
        weights: str | Path,
        *,
        device: str = "auto",
        imgsz: int = 1280,
        conf: float = 0.25,
        iou: float = 0.45,
    ) -> None:
        self.weights = Path(weights).expanduser().resolve()
        if self.weights.suffix not in (".pt", ".onnx", ".engine") or not self.weights.is_file():
            raise ValueError(f"未找到分割模型权重：{self.weights}")
        try:
            from ultralytics import YOLO
        except ImportError as error:
            raise ImportError("请先安装 ultralytics 依赖后再启用分割模型") from error

        self.model = YOLO(str(self.weights))
        if getattr(self.model, "task", None) != "segment":
            raise ValueError(f"权重任务类型为 {getattr(self.model, 'task', None)!r}，需要 segment 实例分割权重")
        names = getattr(self.model, "names", None) or {}
        if isinstance(names, list):
            names = {i: n for i, n in enumerate(names)}
        expected = set(SEG_CLASSES.values())
        if not expected.issubset(set(names.values())):
            raise ValueError(
                f"分割权重类别须包含 {sorted(expected)}，当前权重类别为 {names}"
            )
        self.class_names: dict[int, str] = {int(k): str(v) for k, v in names.items()}
        self.device = resolve_device(device)
        self.imgsz = int(imgsz)
        self.conf = float(conf)
        self.iou = float(iou)
        self._recent_frames: list[tuple[np.ndarray, dict[str, list[tuple[float, np.ndarray]]]]] = []

    def _predict_instances(self, frame: np.ndarray) -> dict[str, list[tuple[float, np.ndarray]]]:
        """对同一帧只推理一次，返回按颜色名归类的 (score, binary_mask_uint8) 列表。"""
        for index, (recent, cached) in enumerate(self._recent_frames):
            if recent is frame:
                self._recent_frames.insert(0, self._recent_frames.pop(index))
                return cached

        h, w = frame.shape[:2]
        result = self.model.predict(
            frame,
            imgsz=max(self.imgsz, max(h, w)),
            retina_masks=True,
            device=self.device,
            conf=self.conf,
            iou=self.iou,
            verbose=False,
        )[0]

        instances: dict[str, list[tuple[float, np.ndarray]]] = {"blue": [], "pink": [], "orange": []}
        if result.masks is not None and result.boxes is not None and len(result.boxes) > 0:
            cls_ids = result.boxes.cls.detach().cpu().numpy().astype(int)
            scores = result.boxes.conf.detach().cpu().numpy().astype(float)
            masks_data = result.masks.data.detach().cpu().numpy()
            for cls_id, score, raw_mask in zip(cls_ids, scores, masks_data):
                class_name = self.class_names.get(int(cls_id))
                color = CLASS_TO_COLOR.get(class_name or "")
                if color is None:
                    continue
                if raw_mask.shape != (h, w):
                    raw_mask = cv2.resize(raw_mask.astype(np.float32), (w, h), interpolation=cv2.INTER_LINEAR)
                binary = (raw_mask >= 0.5).astype(np.uint8) * 255
                if np.any(binary):
                    instances[color].append((float(score), binary))

        for color in instances:
            instances[color].sort(key=lambda item: -item[0])

        self._recent_frames = [(frame, instances), *self._recent_frames[:2]]
        return instances

    def segment_colors(
        self,
        frame: np.ndarray,
        vision: dict | None = None,
        colors: Iterable[str] | None = None,
    ) -> dict[str, np.ndarray]:
        """输出与 hsv_segmentation.segment_colors 完全兼容的二值掩膜字典。"""
        selected = tuple(colors) if colors is not None else ("pink", "orange", "blue")
        instances = self._predict_instances(frame)
        h, w = frame.shape[:2]
        masks: dict[str, np.ndarray] = {}

        for color in selected:
            if color not in instances:
                # 兼容旧测试里的 red 等非模型类别，回退到 HSV。
                from .hsv_segmentation import segment_colors as hsv_segment
                masks[color] = hsv_segment(frame, vision, colors=(color,))[color]
                continue
            merged = np.zeros((h, w), np.uint8)
            for _, inst_mask in instances[color]:
                merged |= inst_mask
            settings = (vision or {}).get(color, {})
            excluded = color_exclusion_mask((h, w), settings)
            if excluded is not None:
                merged[excluded > 0] = 0
            masks[color] = merged
        return masks

    def segment_instances(
        self,
        frame: np.ndarray,
        vision: dict | None = None,
        color: str = "pink",
    ) -> list[np.ndarray]:
        """返回指定颜色的逐实例二值掩膜列表（已按配置排除禁区），用于保留单实例断边归属。"""
        instances = self._predict_instances(frame)
        if color not in instances:
            return []
        h, w = frame.shape[:2]
        settings = (vision or {}).get(color, {})
        excluded = color_exclusion_mask((h, w), settings)
        result: list[np.ndarray] = []
        for _, inst_mask in instances[color]:
            cleaned = inst_mask.copy()
            if excluded is not None:
                cleaned[excluded > 0] = 0
            if np.any(cleaned):
                result.append(cleaned)
        return result


def _detect_clutter_near_target(
    frame: np.ndarray,
    target_bin: np.ndarray,
    known_non_table: np.ndarray,
    anchor: np.ndarray,
    *,
    roi_pad_px: int = 80,
    min_area_floor: int = 200,
    min_area_ratio: float = 0.025,
) -> tuple[np.ndarray, bool]:
    """在目标附近检测偏离当前空桌面颜色模型的异色/高亮/纯黑杂物，返回 `(clutter_mask, has_desk_sample)`。"""
    h, w = frame.shape[:2]
    clutter = np.zeros((h, w), np.uint8)
    if not np.any(target_bin):
        return clutter, False

    ys, xs = np.nonzero(target_bin)
    x0 = max(0, int(xs.min()) - roi_pad_px)
    y0 = max(0, int(ys.min()) - roi_pad_px)
    x1 = min(w, int(xs.max()) + roi_pad_px + 1)
    y1 = min(h, int(ys.max()) + roi_pad_px + 1)

    ay, ax = np.nonzero(anchor)
    sx0 = max(0, int(ax.min()) - 110)
    sy0 = max(0, int(ay.min()) - 110)
    sx1 = min(w, int(ax.max()) + 110)
    sy1 = min(h, int(ay.max()) + 110)

    sample_non_table = known_non_table[sy0:sy1, sx0:sx1]
    inner_avoid = cv2.dilate(sample_non_table, np.ones((15, 15), np.uint8))
    ring_mask = inner_avoid == 0
    if int(ring_mask.sum()) < 400:
        ring_mask = sample_non_table == 0
    if int(ring_mask.sum()) < 100:
        return clutter, False

    crop_sample_bgr = frame[sy0:sy1, sx0:sx1]
    sample_hsv = cv2.cvtColor(crop_sample_bgr, cv2.COLOR_BGR2HSV)
    sample_lab = cv2.cvtColor(crop_sample_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)

    ring_sat = sample_hsv[:, :, 1][ring_mask]
    ring_lab = sample_lab[ring_mask]

    # 只取低饱和度主体像素（下 65% 分位，或 S <= 60）估计桌面，避免环内的绿色杂物或暗线带偏统计。
    sat_cut = max(45.0, float(np.percentile(ring_sat, 65)))
    desk_pixels = ring_lab[ring_sat <= sat_cut]
    if len(desk_pixels) < 80:
        desk_pixels = ring_lab

    med_lab = np.median(desk_pixels, axis=0)
    mad_lab = np.median(np.abs(desk_pixels - med_lab), axis=0)
    # 设稳健底限：避免纯色合成图（MAD=0）或轻微木纹阴影产生误报。
    tol_a = max(11.0, 4.5 * float(mad_lab[1]))
    tol_b = max(11.0, 4.5 * float(mad_lab[2]))
    tol_l = max(42.0, 5.5 * float(mad_lab[0]))
    chroma_tol = max(14.0, float(np.hypot(tol_a, tol_b)))

    roi_bgr = frame[y0:y1, x0:x1]
    roi_lab = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2LAB).astype(np.float32)
    roi_hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    roi_target = target_bin[y0:y1, x0:x1]
    roi_known = known_non_table[y0:y1, x0:x1]

    da = roi_lab[:, :, 1] - med_lab[1]
    db = roi_lab[:, :, 2] - med_lab[2]
    d_chroma = np.hypot(da, db)
    med_sat = (
        float(np.median(ring_sat[ring_sat <= sat_cut]))
        if np.any(ring_sat <= sat_cut)
        else float(np.median(ring_sat))
    )

    # 严格区分“真实异色/高亮/纯黑杂物”与“物体在木纹桌面上投下的自然阴影”：
    # 阴影只降低亮度 L*，色度 (a*, b*) 和饱和度 S 与桌面接近，绝不能误判为杂物。
    sat_f = roi_hsv[:, :, 1].astype(np.float32)
    l_diff = roi_lab[:, :, 0] - med_lab[0]
    chroma_clutter = (d_chroma > max(16.0, chroma_tol)) & (sat_f > max(52.0, med_sat + 25.0))
    bright_clutter = l_diff > max(52.0, tol_l)
    jet_black_clutter = (roi_lab[:, :, 0] < 28.0) & (med_lab[0] > 95.0)
    foreign = ((roi_known == 0) & (chroma_clutter | bright_clutter | jet_black_clutter)).astype(np.uint8)

    # 形态学去噪，仅保留面积够大且紧贴目标（8 px 内）的异物连通块，避免远处的桌面物体或阴影误入。
    foreign = cv2.morphologyEx(foreign, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    foreign = cv2.morphologyEx(foreign, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    near_target = cv2.dilate(roi_target, np.ones((9, 9), np.uint8)) > 0
    min_clutter_area = max(min_area_floor, int(min_area_ratio * int(roi_target.sum())))

    n_labels, labels, stats, _ = cv2.connectedComponentsWithStats(foreign, connectivity=8)
    roi_clutter = np.zeros_like(foreign)
    for label_id in range(1, n_labels):
        area = int(stats[label_id, cv2.CC_STAT_AREA])
        if area < min_clutter_area:
            continue
        comp = labels == label_id
        if np.any(comp & near_target):
            roi_clutter[comp] = 255

    if np.any(roi_clutter):
        # 向外轻微膨胀 2 px，盖住杂物与目标交界处的混色过渡像素。
        roi_clutter_dil = cv2.dilate(roi_clutter, np.ones((5, 5), np.uint8))
        roi_clutter_dil[roi_target > 0] = 0
        clutter[y0:y1, x0:x1] = roi_clutter_dil
    return clutter, True


def estimate_frame_clutter_mask(
    frame: np.ndarray,
    frame_mask: np.ndarray,
    *,
    blue_mask: np.ndarray | None = None,
    orange_mask: np.ndarray | None = None,
    exclude_mask: np.ndarray | None = None,
    roi_pad_px: int = 60,
) -> np.ndarray:
    """估计压在或紧贴粉色框边界的非蓝未知杂物掩膜（如绿色/黄色/黑白物件），用于断边桥接与外边遮挡核验。"""
    h, w = frame.shape[:2]
    frame_bin = (frame_mask > 0).astype(np.uint8)
    if not np.any(frame_bin):
        return np.zeros((h, w), np.uint8)

    known_non_table = frame_bin.copy()
    anchor = frame_bin.copy()
    for mask in (blue_mask, orange_mask, exclude_mask):
        if mask is not None:
            known_non_table |= (mask > 0).astype(np.uint8)
    if blue_mask is not None and np.any(blue_mask):
        anchor |= (blue_mask > 0).astype(np.uint8)

    clutter, _ = _detect_clutter_near_target(
        frame,
        frame_bin,
        known_non_table,
        anchor,
        roi_pad_px=roi_pad_px,
        min_area_floor=120,
        min_area_ratio=0.015,
    )
    return clutter


def estimate_occluder_mask(
    frame: np.ndarray,
    blue_mask: np.ndarray,
    *,
    pink_mask: np.ndarray | None = None,
    orange_mask: np.ndarray | None = None,
    exclude_mask: np.ndarray | None = None,
    roi_pad_px: int = 80,
) -> tuple[np.ndarray, np.ndarray]:
    """在线估计未知异色杂物与前景遮挡区，返回 `(valid_mask, clutter_mask)`。

    原理：
    - 在目标外围环形区域采样当前木纹桌面的 CIE Lab 统计（只用饱和度较低的主体像素求中位数与 MAD，
      即使采样环内存在绿色杂物也不会污染桌面模型）；
    - 在蓝块外扩 ROI 内，凡是不属于 `blue_mask` 且显著偏离桌面色度/亮度的连通块，若紧邻蓝块边界，
      则归入 `clutter_mask`（任意颜色杂物，如绿块、黄块、深色物体）；
    - `valid_mask` 在 `clutter_mask`、`pink_mask`、`orange_mask`、`exclude_mask` 上置 0（Don't-Care），
      其余确认桌面与可见蓝块区域为 255。
    """
    h, w = frame.shape[:2]
    valid = np.full((h, w), 255, np.uint8)
    clutter = np.zeros((h, w), np.uint8)

    blue_bin = (blue_mask > 0).astype(np.uint8)
    if not np.any(blue_bin):
        return valid, clutter

    known_non_table = blue_bin.copy()
    frame_union = np.zeros((h, w), np.uint8)
    for mask in (pink_mask, orange_mask, exclude_mask):
        if mask is not None:
            m = (mask > 0).astype(np.uint8)
            known_non_table |= m
            frame_union |= m

    # 构建局部桌面采样环：优先绕粉框与蓝块并集向外扩一圈，尽量覆盖干净木纹桌面。
    anchor = blue_bin.copy()
    if pink_mask is not None and np.any(pink_mask):
        anchor |= (pink_mask > 0).astype(np.uint8)

    clutter, has_desk_sample = _detect_clutter_near_target(
        frame,
        blue_bin,
        known_non_table,
        anchor,
        roi_pad_px=roi_pad_px,
        min_area_floor=200,
        min_area_ratio=0.025,
    )
    if not has_desk_sample:
        # 画面几乎全是目标时，仅把已知框和排除区设为 Don't-Care。
        if np.any(frame_union):
            valid[cv2.dilate(frame_union, np.ones((5, 5), np.uint8)) > 0] = 0
        return valid, clutter

    if np.any(clutter):
        valid[clutter > 0] = 0

    if np.any(frame_union):
        frame_dil = cv2.dilate(frame_union, np.ones((5, 5), np.uint8))
        frame_dil[blue_bin > 0] = 0
        valid[frame_dil > 0] = 0

    return valid, clutter


def clutter_directions_in_base(
    clutter_mask: np.ndarray | None,
    cube_center_xyz: np.ndarray,
    camera: dict,
    *,
    min_pixels: int = 120,
) -> list[list[float]]:
    """把紧邻蓝块的未知杂物（如绿色块）反投影到蓝块高度平面，输出基座 XY 方向单位向量列表。

    供 grasp.py 在四向侧面夹取候选里优先避开杂物所在一侧。
    """
    if clutter_mask is None or int(np.count_nonzero(clutter_mask)) < min_pixels:
        return []
    K = np.asarray(camera["K"], dtype=float)
    dist = np.asarray(camera["dist"], dtype=float)
    R = cv2.Rodrigues(np.asarray(camera["rvec"], dtype=float).reshape(3))[0]
    t = np.asarray(camera["t_mm"], dtype=float).reshape(3)
    origin = -R.T @ t
    plane_z = float(cube_center_xyz[2])

    n_labels, labels, stats, centroids = cv2.connectedComponentsWithStats((clutter_mask > 0).astype(np.uint8))
    directions: list[list[float]] = []
    for label_id in range(1, n_labels):
        if int(stats[label_id, cv2.CC_STAT_AREA]) < min_pixels:
            continue
        cu, cv_ = centroids[label_id]
        xy_u = cv2.undistortPoints(np.array([[[cu, cv_]]], dtype=float), K, dist).ravel()
        ray = R.T @ np.r_[xy_u, 1.0]
        if abs(ray[2]) < 1e-6:
            continue
        depth = (plane_z - origin[2]) / ray[2]
        if not np.isfinite(depth) or depth <= 0:
            continue
        hit_xy = (origin + depth * ray)[:2]
        vec = hit_xy - np.asarray(cube_center_xyz[:2], dtype=float)
        norm = float(np.linalg.norm(vec))
        if 8.0 <= norm <= 140.0:
            directions.append((vec / norm).tolist())
    return directions
