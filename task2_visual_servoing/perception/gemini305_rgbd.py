"""Gemini 305 的对齐深度校正、裸桌自检与蓝块顶面测量，供 M2.1 引导和下探监测。"""

from __future__ import annotations

from collections import deque
from collections.abc import Callable
from dataclasses import dataclass, replace
from importlib import import_module
from pathlib import Path
import sys
from threading import Event, Lock, Thread
import time
import warnings

import cv2
import numpy as np
from scipy.spatial import cKDTree

from ..core.kinematics import SO101Kinematics


@dataclass(frozen=True)
class ExternalCubeEstimate:
    """base 系顶面中心及 Z（mm），附 RGB 像素范围、置信度和单调时钟时间戳（s）。轮廓模式另返回偏航（度，90° 对称）。"""

    center_xyz_base_mm: np.ndarray
    top_z_base_mm: float
    mask_area_px: int
    valid_depth_ratio: float | None  # 纯彩色估计没有独立测深，禁止用固定 Z 充当有效深度。
    confidence: float
    bbox: tuple[int, int, int, int]
    timestamp_s: float | None = None
    yaw_deg: float | None = None
    shift_margin_mm: float = 0.0

    def matches_table_rgb(self, top_z_mm: float | None) -> bool:
        """纯彩色观测仅适用于本轮定高，有明确偏航、时间戳和量化余量。"""
        return (self.valid_depth_ratio is None and top_z_mm is not None
                and self.top_z_base_mm == top_z_mm and self.timestamp_s is not None
                and self.yaw_deg is not None and np.isfinite(self.yaw_deg)
                and 0 < self.shift_margin_mm < np.inf)


def guarded_shift_mm(cube: ExternalCubeEstimate, anchor: np.ndarray) -> float:
    """相对本路锚点的位移加测量余量，保留旧 RGB-D 估计的零余量语义。"""
    margin = getattr(cube, "shift_margin_mm", 0.)
    if not np.isfinite(margin) or margin < 0:
        return np.inf
    return float(np.linalg.norm(cube.center_xyz_base_mm[:len(anchor)] - anchor) + margin)


@dataclass(frozen=True)
class PartialCubeObservation:
    """单帧遮挡定位，仅供诊断。与可用于运动的 ExternalCubeEstimate 分离。"""

    center_xyz_base_mm: np.ndarray
    yaw_deg: float
    edge_rmse_px: float
    visible_edge_fraction: float


@dataclass(frozen=True)
class DetectionFrame:
    """M2.1 检测实际使用的不可改写数组引用。未检出时也保留原帧。"""

    bgr: np.ndarray
    depth_mm: np.ndarray | None
    robot_mask: np.ndarray
    timestamp_s: float
    partial_cube: PartialCubeObservation | None = None


@dataclass(frozen=True)
class PlaneCheck:
    """Gemini RGB camera 系平面自检报告，法向夹角用 deg，偏移和残差用 mm。"""

    passed: bool
    normal: np.ndarray
    offset_mm: float
    normal_error_deg: float
    offset_error_mm: float
    inlier_ratio: float
    rmse_mm: float
    fit_points: int | None = None
    roi_points: int | None = None
    initial_normal_error_deg: float | None = None
    initial_offset_error_mm: float | None = None
    initial_inlier_ratio: float | None = None
    effective_points: float | None = None
    failed_checks: tuple[str, ...] = ()


def measured_table_z_mm(reference_z_mm: float, report: PlaneCheck | None) -> float:
    """封板法向是 base +Z，平面偏移 d 增大即桌面降低。"""
    if (report is None or not report.passed or not np.isfinite(report.offset_error_mm)
            or abs(report.offset_error_mm) > 3.):
        raise RuntimeError("A passing bare-table height measurement is required for M2.1")
    return float(reference_z_mm - report.offset_error_mm)


def apply_disparity_shift_mm(depth_raw_u16: np.ndarray, depth_scale_mm: float,
                             c_inv_mm: float) -> np.ndarray:
    """反投影前应用 1 参数视差零点深度校正，返回 Z 深度图（mm）。

    输入 SDK 原始深度、帧比例尺（mm/原始单位）和当前分辨率的 c（mm⁻¹）。
    c 由封板时的高纹理棋盘格拟合，蓝块用于独立验收。输出保留图像尺寸，
    仍用 0 表示无效深度。
    """
    if not np.isfinite([depth_scale_mm, c_inv_mm]).all() or depth_scale_mm <= 0:
        raise ValueError("Invalid depth scale or disparity shift")
    valid = depth_raw_u16 > 0
    z = depth_raw_u16[valid].astype(np.float64) * depth_scale_mm
    # 双目视差零点偏移在倒数深度域为常数，按 1 / (1/z + c) 逐像素恢复距离。
    denominator = 1.0 / z + c_inv_mm
    corrected = np.zeros(depth_raw_u16.shape, dtype=np.float32)
    corrected[valid] = np.divide(1.0, denominator, out=np.zeros_like(z), where=denominator > 0)
    return corrected


def temporal_median_depth(depth_frames: list[np.ndarray]) -> np.ndarray:
    """融合相同尺寸的深度帧，至少半数样本有效的像素才保留中值。"""
    frame_count = len(depth_frames)
    if frame_count == 0:
        raise ValueError("At least one depth frame is required")
    shape = np.shape(depth_frames[0])
    if len(shape) != 2 or any(np.shape(frame) != shape for frame in depth_frames[1:]):
        raise ValueError("Depth frames must have matching 2D shapes")
    if frame_count == 1:
        return np.asarray(depth_frames[0], dtype=np.float32)

    stack = np.stack(depth_frames, dtype=np.float32)
    valid = np.isfinite(stack) & (stack > 0)
    counts = valid.sum(axis=0)
    keep = counts >= (frame_count + 1) // 2
    sorted_vals = stack[:, keep]
    sorted_vals[~valid[:, keep]] = np.inf
    sorted_vals.sort(axis=0)
    kept_counts = counts[keep]
    idx = np.arange(kept_counts.size)
    lower = sorted_vals[(kept_counts - 1) // 2, idx]
    upper = sorted_vals[kept_counts // 2, idx]
    depth = np.zeros(shape, dtype=np.float32)
    # 用双精度求和，避免两个较大的有效 float32 样本相加溢出。
    depth[keep] = 0.5 * np.add(lower, upper, dtype=np.float64)
    return depth


def _refine_plane(points: np.ndarray, normal: np.ndarray, offset: float,
                  quality: np.ndarray | None = None) -> tuple[np.ndarray, float, np.ndarray, float]:
    """Tukey 双权重精修，逐点观测质量独立于当前法向和封板参考。"""
    for _ in range(5 if quality is None else 12):
        u = (points @ normal + offset) / 5.0
        weights = np.where(np.abs(u) < 1.0, (1.0 - u * u) ** 2, 0.0)
        if quality is not None:
            weights *= quality
        weight_sum = weights.sum()
        if np.count_nonzero(weights > 0) < 30 or weight_sum <= 1e-9:
            raise ValueError("No dominant bare-table plane")
        mean = (weights[:, None] * points).sum(axis=0) / weight_sum
        centered = points - mean
        covariance = (centered * weights[:, None]).T @ centered
        eigenvalues, eigenvectors = np.linalg.eigh(covariance)
        if eigenvalues[1] / weight_sum < 25.0:
            raise ValueError("Bare-table inliers do not span a plane")
        normal = eigenvectors[:, 0]
        offset = float(-normal @ mean)
    effective = float(weight_sum ** 2 / (weights @ weights))
    return normal, offset, mean, effective


def check_bare_table_plane(points_cam_mm: np.ndarray, ref_normal: np.ndarray, ref_offset_mm: float,
                           max_normal_deg: float = 1.0, max_offset_mm: float = 3.0, *,
                           z_span_mm: tuple[float, float] | None = None,
                           point_quality: np.ndarray | None = None) -> PlaneCheck:
    """对 Gemini RGB camera 系点云（mm）拟合桌面 n·p+d=0，再比对封板平面。

    z_span_mm 是当前分辨率棋盘格覆盖的光轴 Z 范围。仅用范围内的校正点拟合，
    仍对全部有效 ROI 采样点评分，避免滤除遮挡后虚高的内点率。
    point_quality 与原点云逐行对应，仅影响多帧精修。高度差和内点率需在精修前后均达标。
    """
    roi = np.asarray(points_cam_mm, dtype=float)
    finite = np.isfinite(roi).all(axis=1)
    roi = roi[finite]
    fit = np.ones(len(roi), dtype=bool)
    if z_span_mm is not None:
        near, far = z_span_mm
        if not 0 < near < far < np.inf:
            raise ValueError("Invalid calibrated Gemini z_span_mm")
        fit = (roi[:, 2] >= near) & (roi[:, 2] <= far)
    points = roi[fit]
    if point_quality is not None:
        quality = np.asarray(point_quality, dtype=float)
        if quality.shape != finite.shape or not np.all(np.isfinite(quality) & (quality > 0) & (quality <= 1)):
            raise ValueError("Expected one bare-table quality in (0, 1] per point")
        quality = quality[finite][fit]
    if len(points) < 30:
        raise ValueError("Too few valid points for bare-table self-check")
    ref_normal = np.asarray(ref_normal, dtype=float)
    magnitude = np.linalg.norm(ref_normal)
    if not np.isfinite(magnitude) or magnitude < 1e-9:
        raise ValueError("Invalid reference table normal")
    ref_normal = ref_normal / magnitude
    ref_d = ref_offset_mm / magnitude

    # MSAC 用截断平方残差选初始平面，限制方块和边框等离群点的影响。
    samples = points if len(points) <= 5000 else points[np.linspace(0, len(points) - 1, 5000, dtype=int)]
    rng = np.random.default_rng(42)
    msac_thresh_mm = 4.0
    msac_thresh_sq = msac_thresh_mm ** 2
    best_cost = np.inf
    best_plane = None
    for _ in range(400):
        a, b, c = samples[rng.choice(len(samples), 3, replace=False)]
        normal = np.cross(b - a, c - a)
        norm = np.linalg.norm(normal)
        if norm < 1e-8:
            continue
        normal /= norm
        offset = float(-normal @ a)
        dist_sq = (samples @ normal + offset) ** 2
        if np.count_nonzero(dist_sq < msac_thresh_sq) < 30:
            continue
        cost = np.minimum(dist_sq, msac_thresh_sq).sum()
        if cost < best_cost:
            best_cost = cost
            best_plane = normal, offset
    if best_plane is None:
        raise ValueError("No dominant bare-table plane")

    # 先按原方法从全部标定范围内的点找主平面。观测质量不能参与初选，
    # 避免边框、方块等少量高纹理点抢占桌面。无论初值是否通过都执行相同精修。
    normal, offset, mean, _ = _refine_plane(points, *best_plane)
    initial_angle = initial_offset = initial_ratio = effective = None
    failures = []
    if point_quality is not None:
        initial_angle = float(np.rad2deg(np.arccos(np.clip(abs(normal @ ref_normal), 0., 1.))))
        initial_offset = float(-ref_normal @ mean - ref_d)
        initial_ratio = float((np.abs(roi @ normal + offset) < 3.).mean())
        normal, offset, mean, effective = _refine_plane(points, normal, offset, quality)
        if abs(initial_offset) > max_offset_mm:
            failures.append("initial_offset")
        if initial_ratio < .4:
            failures.append("initial_inlier_ratio")
        # 少量稳定像素集中过大权重时，不能代表整个工作区。
        if effective < max(30, .1 * len(roi)):
            failures.append("effective_points")

    if normal @ ref_normal < 0:
        normal = -normal
        offset = -offset
    residuals = roi @ normal + offset
    inlier_mask = np.abs(residuals) < 3.0
    if inlier_mask.sum() < 30:
        raise ValueError("No dominant bare-table plane")
    inlier_ratio = float(inlier_mask.mean())
    rmse_mm = float(np.sqrt(np.mean(residuals[inlier_mask] ** 2)))
    normal_error = float(np.rad2deg(np.arccos(np.clip(normal @ ref_normal, -1.0, 1.0))))
    # 在工作区桌面质心处比较高度，避免绕质心的法向误差被相机原点处的力臂放大。
    offset_error = float((-ref_normal @ mean) - ref_d)
    if not normal_error <= max_normal_deg:
        failures.append("normal")
    if not abs(offset_error) <= max_offset_mm:
        failures.append("offset")
    if inlier_ratio < .4:
        failures.append("inlier_ratio")
    return PlaneCheck(not failures, normal, offset, normal_error, offset_error, inlier_ratio, rmse_mm,
                      len(points), len(roi), initial_angle, initial_offset, initial_ratio, effective, tuple(failures))


def build_workspace_roi_mask(image_shape: tuple, K: np.ndarray, dist: np.ndarray, T_base_ext: np.ndarray,
                             workspace_xy_mm: np.ndarray, z_levels_mm: tuple = (0.0, 90.0)) -> np.ndarray:
    """将 base 系工作区截面或棱柱（mm）投影到 Gemini RGB 图，生成像素 ROI。"""
    workspace = np.asarray(workspace_xy_mm, dtype=float)
    # RGB 畸变下投影边缘会弯曲，沿边采样能让凸包更完整地覆盖工作区。
    fraction = np.linspace(0, 1, 16)[:, None, None]
    next_vertex = np.roll(workspace, -1, axis=0)
    perimeter = (workspace + fraction * (next_vertex - workspace)).reshape(-1, 2)
    faces = [np.c_[perimeter, np.full(len(perimeter), z)] for z in z_levels_mm]
    vertical = np.concatenate([
        np.c_[workspace, np.full(len(workspace), z)] for z in np.linspace(min(z_levels_mm), max(z_levels_mm), 16)
    ])
    camera_pts = (np.vstack((*faces, vertical)) - T_base_ext[:3, 3]) @ T_base_ext[:3, :3]
    if np.any(camera_pts[:, 2] <= 0):
        raise ValueError("Gemini workspace prism extends behind camera")
    pixels = cv2.projectPoints(camera_pts, np.zeros(3), np.zeros(3), K, dist)[0]
    mask = np.zeros(image_shape[:2], dtype=np.uint8)
    cv2.fillConvexPoly(mask, cv2.convexHull(np.rint(pixels).astype(np.int32)), 255)
    return mask


def project_robot_exclusion_mask(image_shape: tuple, K: np.ndarray, dist: np.ndarray,
                                 T_base_ext: np.ndarray, kin: SO101Kinematics, q_deg: np.ndarray, *,
                                 include_cube_region: bool = False, dilate_px: int = 2,
                                 cube_edge_mm: float = 40.0, open_gripper: bool = False) -> np.ndarray:
    """按部件分别投影 FK 包络，避免一个大凸包遮掉夹指间的蓝块。"""
    mask = np.zeros(image_shape[:2], np.uint8)
    groups = kin.arm_gripper_points_base_mm(q_deg, include_cube_region=include_cube_region,
                                            cube_edge_mm=cube_edge_mm, open_gripper=open_gripper)
    zero = np.zeros(3)
    for points in groups:
        camera = (points - T_base_ext[:3, 3]) @ T_base_ext[:3, :3]
        if np.any(camera[:, 2] <= 1):
            continue
        xy = cv2.projectPoints(camera, zero, zero, K, dist)[0]
        cv2.fillConvexPoly(mask, cv2.convexHull(np.rint(xy).astype(np.int32)), 255)
    if dilate_px:
        mask = cv2.dilate(mask, np.ones((2*dilate_px+1,)*2, np.uint8))
    return mask


def color_mask(bgr: np.ndarray, hsv_ranges: list, *, min_saturation: int = 0) -> np.ndarray:
    """把 BGR 转 HSV，合并颜色阈值区间。"""
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    mask = np.zeros(hsv.shape[:2], np.uint8)
    for low, high in hsv_ranges:
        minimum = (int(low[0]), max(min_saturation, int(low[1])), int(low[2]))
        mask |= cv2.inRange(hsv, minimum, tuple(map(int, high)))
    return mask


def blue_mask(bgr: np.ndarray, blue_hsv: list, *, min_saturation: int = 0) -> np.ndarray:
    return color_mask(bgr, blue_hsv, min_saturation=min_saturation)


def _backproject(depth_mm: np.ndarray, select: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    """去畸变后用对齐深度恢复 Gemini RGB camera 系 XYZ（mm）。"""
    y, x = np.nonzero(select)
    if not len(x):
        return np.empty((0, 3))
    pixels = np.column_stack((x, y)).astype(np.float64)
    xy = cv2.undistortPointsIter(pixels[:, None], K, dist, None, None,
                                (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-10))
    z = depth_mm[y, x].astype(float)
    return np.column_stack((xy.reshape(-1, 2) * z[:, None], z))


@dataclass(frozen=True)
class BareTableSamples:
    """自检使用的稀疏点云、各帧已校正光轴深度（帧 × 点）和局部灰度标准差。"""

    points_cam_mm: np.ndarray
    depth_mm: np.ndarray
    texture_std: np.ndarray

    def quality(self) -> np.ndarray | None:
        """按时域 MAD、局部纹理和边缘距离加权，不使用参考平面或测得的倾角。"""
        if len(self.depth_mm) < 3:
            return None
        valid = np.isfinite(self.depth_mm) & (self.depth_mm > 0)
        deviations = np.abs(self.depth_mm - self.points_cam_mm[:, 2])
        deviations[~valid] = np.nan
        mad_mm = np.nanmedian(deviations, axis=0)
        # 波动达到 1 mm 时权重减半，正常桌纹的增益在灰度标准差 5 处封顶。
        texture = np.clip(self.texture_std, 1., 5.) / 5.
        quality = valid.mean(axis=0) * texture / (1. + mad_mm ** 2)

        # 薄框与方块边缘附近的深度可能稳定地偏离桌面。用归一化像面距离，
        # 避免跨深度台阶时漏掉邻点，两档相机及旧启动存档可共用同一尺度。
        edges = self.texture_std > 10.
        if edges.any():
            xy = self.points_cam_mm[:, :2] / self.points_cam_mm[:, 2:]
            full_penalty_radius, recovery_radius = .04, .07
            distance, _ = cKDTree(xy[edges]).query(xy, distance_upper_bound=recovery_radius)
            # 848 档约 16–28 px 线性恢复。仅降低精修权重，保留全 ROI 内点率检查。
            recovery = (distance - full_penalty_radius) / (recovery_radius - full_penalty_radius)
            quality *= .01 + .99 * np.clip(recovery, 0., 1.)
        return quality


def sample_bare_table(depth_frames: list[np.ndarray], bgr: np.ndarray | None, K: np.ndarray,
                      dist: np.ndarray, calibration: dict) -> BareTableSamples:
    """只融合投影桌面内区的采样像素，保持原 4 像素步长、半数有效和行优先顺序。"""
    if not depth_frames:
        raise ValueError("At least one depth frame is required")
    shape = depth_frames[0].shape
    if len(shape) != 2 or any(frame.shape != shape for frame in depth_frames):
        raise ValueError("Depth frames must have matching 2D shapes")
    mask = build_workspace_roi_mask(shape, K, dist, np.asarray(calibration["T_base_ext"]),
                                    calibration["workspace_xy_mm"], (calibration["table_z_mm"],))
    mask = cv2.erode(mask, np.ones((9, 9), np.uint8))
    sample = np.zeros(shape, dtype=bool)
    sample[::4, ::4] = mask[::4, ::4] != 0
    depths = np.stack([frame[sample] for frame in depth_frames])
    median = temporal_median_depth([row[None, :] for row in depths])[0]
    keep = np.isfinite(median) & (median > 0)
    depth = np.zeros(shape, np.float32)
    depth[sample] = median
    selected = sample & (depth > 0) & np.isfinite(depth)
    points = _backproject(depth, selected, K, dist)
    texture = np.ones(len(points))
    if bgr is not None and len(depth_frames) >= 3:
        if bgr.shape != (*shape, 3):
            raise ValueError("Bare-table RGB and depth must be aligned")
        # 首帧 RGB 只用于估计局部纹理，两档取近似相同视角的邻域。
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY).astype(np.float32)
        kernel = (11, 11) if shape[1] == 848 else (17, 17)
        variance = cv2.blur(gray * gray, kernel) - cv2.blur(gray, kernel) ** 2
        texture = np.sqrt(np.maximum(variance[selected], 0.))
    return BareTableSamples(points, depths[:, keep], texture)


def detect_blue_cube_from_rgbd(rgb_bgr: np.ndarray, depth_corr_mm: np.ndarray, K: np.ndarray,
                              dist: np.ndarray, T_base_ext: np.ndarray, roi_mask: np.ndarray,
                              blue_hsv: list, table_z_mm: float, erode_px: int = 3,
                              top_percentile: float = 75.0, *,
                              workspace_xy_mm: np.ndarray | None = None,
                              ignore_mask: np.ndarray | None = None,
                              max_top_z_mm: float | None = None,
                              max_footprint_mm: float | None = None,
                              cube_edge_mm: float = 40.0,
                              fit_contour: bool = False,
                              ) -> ExternalCubeEstimate | None:
    """从 D2C 对齐的 BGR 图与已校正深度（mm）提取蓝块顶面。

    K、dist 属于 Gemini RGB，T_base_ext 将 camera 点变换到 base，table_z_mm
    和可选工作区多边形也用 base 系 mm。erode_px 是掩膜内缩半径（px），
    top_percentile 是顶面高度分位数（0–100）。可排除机器人像素、限制绝对
    顶高和顶面薄层的 XY 跨度。单侧被机器人遮挡时按边长 cube_edge_mm 补偿
    中心并降低置信度。开启 fit_contour 时以同帧立方体轮廓和深度联合估计 XYZ，
    拟合失败不回退至残条中心。
    """
    if rgb_bgr.shape[:2] != depth_corr_mm.shape or roi_mask.shape != depth_corr_mm.shape:
        raise ValueError("Gemini RGB, aligned depth and ROI sizes disagree")
    if ignore_mask is not None and ignore_mask.shape != depth_corr_mm.shape:
        raise ValueError("Gemini ignore_mask and aligned depth sizes disagree")
    # 冷光灯下深色背景会泛蓝，提高饱和度下限并用投影 ROI 排除工作区外的干扰。
    mask = blue_mask(rgb_bgr, blue_hsv, min_saturation=165) & np.where(roi_mask, 255, 0).astype(np.uint8)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * erode_px + 1,) * 2)
    # 闭运算连回铅笔纹理造成的小裂缝，再恢复 ROI 边界。
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    mask[roi_mask == 0] = 0
    occ_near = occ_touch = None
    unknown = roi_mask == 0
    if ignore_mask is not None:
        unknown |= ignore_mask != 0
        mask[unknown] = 0
    if ignore_mask is not None and not fit_contour:
        ign = (ignore_mask != 0).astype(np.uint8)
        # 在深度过滤前判断轮廓是否贴靠遮罩，边缘深度空洞不能抹掉遮挡证据。
        occ_touch = cv2.dilate(ign, np.ones((5, 5), np.uint8)) != 0
        # 越过轮廓内缩的距离，标出紧贴机器人遮罩的第一圈测深像素。
        occ_near = cv2.dilate(ign, np.ones((2 * erode_px + 3,) * 2, np.uint8)) != 0
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    best_score = 0.0
    valid_map = np.isfinite(depth_corr_mm) & (depth_corr_mm > 0)
    for contour in contours:
        area = int(cv2.contourArea(contour))
        if area < 64:
            continue
        component = cv2.drawContours(np.zeros_like(mask), [contour], -1, 255, cv2.FILLED)
        touches_ignore = bool(occ_touch is not None and np.any((component != 0) & occ_touch))
        # 内缩去掉边缘容易混入背景视差的像素，有效深度过少的轮廓直接舍弃。
        # RETR_EXTERNAL 填充轮廓时会填回内部空洞，测深前再次排除。
        core = (cv2.erode(component, kernel) != 0) & ~unknown
        valid = core & valid_map
        ratio = np.count_nonzero(valid) / max(1, np.count_nonzero(core))
        if ratio < 0.3:
            continue
        points = _backproject(depth_corr_mm, valid, K, dist)
        base = points @ T_base_ext[:3, :3].T + T_base_ext[:3, 3]
        keep = base[:, 2] >= table_z_mm + 10.0
        if max_top_z_mm is not None:
            keep &= base[:, 2] <= max_top_z_mm
        if workspace_xy_mm is not None:
            # 同一像素射线可能穿过 ROI 内外，反投影后用 base XY 再裁剪一遍。
            polygon = np.asarray(workspace_xy_mm, dtype=float)
            edges = np.roll(polygon, -1, axis=0) - polygon
            relative = base[:, None, :2] - polygon
            crosses = edges[:, 0] * relative[:, :, 1] - edges[:, 1] * relative[:, :, 0]
            keep &= (crosses >= 0).all(axis=1) | (crosses <= 0).all(axis=1)
        base = base[keep]
        if len(base) < 25:
            continue
        # 默认取 Z 的 75% 分位作为顶面高度，减小低处立面点和零星高飞点的影响。
        top = float(np.percentile(base[:, 2], top_percentile))
        in_slice = (base[:, 2] >= top - 10) & (base[:, 2] <= top + 4)
        top_slice = base[in_slice]
        if len(top_slice) < 20:
            continue
        # 宽带筛过后只用 [top - 3, top + 4] mm 薄层估计 XY，减轻 45° 斜拍时
        # 近侧立面造成的 +X 偏移。用 5% 和 95% 分位中点抑制孤立飞点。
        in_upper = top_slice[:, 2] >= top - 3
        upper = top_slice[in_upper]
        if len(upper) < 20:
            continue
        if max_footprint_mm is not None and np.any(np.ptp(upper[:, :2], axis=0) > max_footprint_mm):
            continue
        low, high = np.percentile(upper[:, :2], [5, 95], axis=0)
        xy = 0.5 * (low + high)
        if fit_contour:
            from .cube_model_rgbd import fit_pick_patch

            bbox = cv2.boundingRect(contour)
            fit = fit_pick_patch(component, unknown, bbox, np.r_[xy, top], base, K, dist, T_base_ext,
                                 cube_edge_mm)
            if fit is None or fit.top_z_mm < table_z_mm + 10.0:
                continue
            if max_top_z_mm is not None and fit.top_z_mm > max_top_z_mm:
                continue
            if workspace_xy_mm is not None and cv2.pointPolygonTest(
                    polygon.astype(np.float32), tuple(fit.center_xyz_base_mm[:2]), False) < 0:
                continue
            confidence = float(ratio * fit.confidence)
            score = len(upper) * confidence
            if score > best_score:
                best = ExternalCubeEstimate(fit.center_xyz_base_mm, fit.top_z_mm, area, ratio,
                                            confidence, bbox, yaw_deg=fit.yaw_deg)
                best_score = score
            continue
        vis_factor = 1.0
        ambiguous = False
        if occ_near is not None:
            # 布尔索引与 _backproject 的 np.nonzero 顺序相同，复用各层筛选保持点与标记对应。
            occ_up = occ_near[valid][keep][in_slice][in_upper]
            occ_count = int(np.count_nonzero(occ_up))
            spans = high - low
            anchored = [False, False]
            expected_span = 0.9 * cube_edge_mm
            min_side_pts = max(3, int(round(0.4 * np.sqrt(len(upper)))))
            if occ_count > 0:
                occ_xy = upper[occ_up, :2]
                min_anchor_span = 0.30 * cube_edge_mm
                # 遮挡边的点数随边长增长。要求至少半数遮挡点靠近该侧，避免角点触发垂直轴补偿。
                side_thresh = max(min_side_pts, int(np.ceil(0.5 * occ_count)))
                for axis in (0, 1):
                    span = float(spans[axis])
                    if span >= expected_span:
                        continue
                    # 可见条带过窄或两侧均被夹住时，无法从可见边可靠反推中心。
                    if span < min_anchor_span and occ_count >= min_side_pts:
                        ambiguous = True
                        break
                    # 两侧判定带之间至少留出 30% 的跨度，避免重复统计同一遮挡点。
                    tol = min(max(4.0, 0.25 * span), 0.35 * span)
                    low_cnt = int(np.count_nonzero(occ_xy[:, axis] <= low[axis] + tol))
                    high_cnt = int(np.count_nonzero(occ_xy[:, axis] >= high[axis] - tol))
                    mid_cnt = occ_count - low_cnt - high_cnt
                    if (low_cnt >= min_side_pts and high_cnt >= min_side_pts
                            and low_cnt + high_cnt >= side_thresh and mid_cnt < min_side_pts):
                        ambiguous = True
                        break
                    low_occ = low_cnt >= side_thresh and high_cnt < min_side_pts
                    high_occ = high_cnt >= side_thresh and low_cnt < min_side_pts
                    # 仅一侧有遮挡证据时，从对侧可见边反推中心，保留真实推移。
                    if low_occ == high_occ:
                        continue
                    xy[axis] = high[axis] - 0.5 * expected_span if low_occ else low[axis] + 0.5 * expected_span
                    anchored[axis] = True
                    vis_factor = min(vis_factor, max(0.4, span / expected_span))
            if not ambiguous and touches_ignore:
                # 包围、旋转斜切或边缘缺深度时排除无锚点残条；minAreaRect 对任意旋转角保持宽度不变。
                min_rot_span = float(min(cv2.minAreaRect(upper[:, :2].astype(np.float32))[1]))
                if (any(not anchored[a] and float(spans[a]) < 0.68 * expected_span for a in (0, 1))
                        or (not any(anchored) and min_rot_span < 0.68 * expected_span)):
                    ambiguous = True
                elif occ_count >= min_side_pts and not any(anchored) and float(np.min(spans)) < 0.85 * expected_span:
                    ambiguous = True
        if ambiguous:
            continue
        center = np.r_[xy, top]
        confidence = float(ratio * min(1.0, len(upper) / 120) * vis_factor)
        score = len(upper) * confidence
        if score > best_score:
            best = ExternalCubeEstimate(center, top, area, ratio, confidence, cv2.boundingRect(contour))
            best_score = score
    return best


def _load_sdk(sdk_path: str | None):
    """按可选 SDK 路径、环境或本机临时安装目录查找 Orbbec Python 模块。"""
    if sdk_path:
        sys.path.insert(0, str(Path(sdk_path).expanduser().resolve()))
    try:
        return import_module("pyorbbecsdk")
    except ModuleNotFoundError as error:
        if error.name != "pyorbbecsdk" or sdk_path:
            raise
        for path in sorted(Path("/tmp").glob("kaola-gemini305.*/sdk"), reverse=True):
            if (path / "pyorbbecsdk").is_dir():
                sys.path.insert(0, str(path))
                return import_module("pyorbbecsdk")
        raise


class Gemini305Stream:
    """使用封板档位取流，自检通过后由后台发布带单调时间戳的顶面估计。"""

    AUTO = ("COLOR_AUTO_EXPOSURE_BOOL", "DEPTH_AUTO_EXPOSURE_BOOL", "COLOR_AUTO_WHITE_BALANCE_BOOL")

    def __init__(self, cfg: dict, sdk_path: str | None = None):
        self.cfg = cfg["gemini305"]
        self.calibration = self.cfg["calibration"]
        self.T_base_ext = np.asarray(self.calibration["T_base_ext"], dtype=float)
        self.sdk_path = sdk_path
        self._max_age_s = cfg["state_machine"]["external_max_age_s"]
        self.width, self.height, self.fps = self.cfg["profile"]
        profile = f"{self.width}x{self.height}"
        # 视差零点参数随分辨率独立标定，读取当前档位对应的 c。
        model = self.calibration["depth_calibration"][profile]
        self.c_inv_mm = model["disparity_shift_c_inv_mm"]
        self.z_span_mm = tuple(model["z_span_mm"])
        self.pipeline = None
        self.device = None
        self.worker = None
        self._stop = Event()
        self._latest = self._detection_frame = None
        self._latest_frame = None
        self._capture_s: float | None = None
        self.latest_depth_scale_mm: float | None = None
        self._error = None
        self._streaming = False
        self._rgb_table_z_mm: float | None = None
        self._last_color_us = None
        self._color_clock_offset_s = np.inf
        self._last_color = None
        self._dropped_stale_color = False
        self._auto_ids = ()
        self.plane_report = None
        self.plane_samples: BareTableSamples | None = None
        self._pose_lock = Lock()
        self._pose_history: deque[tuple[float, np.ndarray]] = deque(maxlen=64)
        self._exclusion_generation = 0
        self.disable_robot_exclusion()

    def enable_robot_exclusion(self, kin: SO101Kinematics, *, open_gripper: bool = True,
                               dilate_px: int | None = None, max_pose_age_s: float | None = None,
                               latency_s: float = 0.03) -> None:
        """启用 M2.1 自身遮挡剔除，保留连接后已写入的首个位姿。"""
        if dilate_px is None:
            dilate_px = self.cfg.get("robot_mask_dilate_px", 4)
        if max_pose_age_s is None:
            max_pose_age_s = self.cfg.get("robot_pose_max_age_s", 0.5)
        with self._pose_lock:
            self._exclusion_kin = kin
            self._exclusion_open_gripper = open_gripper
            self._exclusion_dilate_px = dilate_px
            self._exclusion_max_age_s = max_pose_age_s
            self._exclusion_latency_s = latency_s
            self._exclusion_generation += 1
            self._pose_epoch_s = -np.inf
            self._latest = self._detection_frame = None

    def disable_robot_exclusion(self) -> None:
        """离开抓取阶段时清空关节历史，叠放阶段独立按持物包络投影。"""
        with self._pose_lock:
            self._exclusion_kin = None
            self._exclusion_open_gripper = False
            self._exclusion_dilate_px = 0
            self._exclusion_max_age_s = self._exclusion_latency_s = 0.0
            self._pose_history.clear()
            self._exclusion_generation += 1
            self._pose_epoch_s = -np.inf
            self._latest = self._detection_frame = None

    def update_robot_pose(self, timestamp_s: float, q_deg: np.ndarray) -> None:
        """记录单调时钟下的五轴实测角度，忽略无效或乱序反馈。"""
        q = np.array(q_deg, dtype=float, copy=True)
        if q.shape != (5,) or not np.isfinite(q).all() or not np.isfinite(timestamp_s):
            return
        with self._pose_lock:
            if self._pose_history and timestamp_s <= self._pose_history[-1][0]:
                return
            # 即使断档期间无人读取，也不能让恢复前的缓存或在途结果重新生效。
            if (self._exclusion_kin is not None and self._pose_history
                    and timestamp_s - self._pose_history[-1][0] > self._exclusion_max_age_s):
                self._latest = self._detection_frame = None
                self._exclusion_generation += 1
                self._pose_epoch_s = timestamp_s
            self._pose_history.append((timestamp_s, q))

    def _robot_exclusion_mask(self, frame_shape: tuple, timestamp_s: float) -> tuple[bool, np.ndarray | None]:
        """用曝光估计时刻和接收时刻的 FK 掩膜覆盖快速摆动，反馈过期时跳过检测。"""
        with self._pose_lock:
            kin = self._exclusion_kin
            if kin is None:
                return True, None
            max_age = self._exclusion_max_age_s
            if not self._pose_history or abs(timestamp_s - self._pose_history[-1][0]) > max_age:
                return False, None
            history = tuple(self._pose_history)
            latency = self._exclusion_latency_s
            dilate = self._exclusion_dilate_px
            open_gripper = self._exclusion_open_gripper

        # 锁外插值和投影，避免阻塞舵机读回。超出采样区间时只沿用足够新的端点。
        def sample(t: float) -> np.ndarray | None:
            right = None
            for stamp, q in reversed(history):
                if stamp <= t:
                    if t - stamp > max_age:
                        break
                    if right is None or right[0] - t > max_age:
                        return q
                    return q + (right[1] - q) * ((t - stamp) / (right[0] - stamp))
                right = stamp, q
            return right[1] if right is not None and right[0] - t <= max_age else None

        q_lat, q_now = sample(timestamp_s - latency), sample(timestamp_s)
        if q_lat is None or q_now is None:
            return False, None
        pixels = max(1, int(round(dilate * self.width / 848.0))) if dilate > 0 else 0

        def project(q: np.ndarray) -> np.ndarray:
            return project_robot_exclusion_mask(frame_shape, self.K, self.dist, self.T_base_ext,
                                                kin, q, dilate_px=pixels, open_gripper=open_gripper)

        mask = project(q_now)
        if float(np.max(np.abs(q_now - q_lat))) > 0.8:
            mask |= project(q_lat)
        return True, mask

    def _set_automation(self, enabled: bool) -> None:
        errors = []
        for prop in self._auto_ids:
            try:
                self.device.set_bool_property(prop, enabled)
                if bool(self.device.get_bool_property(prop)) != enabled:
                    raise RuntimeError(f"Gemini automation property {prop} readback disagrees")
            except Exception as error:
                errors.append(error)
        if errors:
            raise RuntimeError(f"Gemini AE/AWB update failed: {errors}") from errors[0]

    def _configure_filters(self, ob) -> None:
        """安装范围、去噪和轻度空间滤波，避免时域滤波引入动态目标拖影。"""
        self._filters = []
        for name in ("ThresholdFilter", "NoiseRemovalFilter", "SpatialFastFilter"):
            try:
                filt = getattr(ob, name)()
                if name == "ThresholdFilter" and not filt.set_value_range(*self.cfg["threshold_mm"]):
                    raise RuntimeError("SDK rejected threshold range")
                if name == "SpatialFastFilter":
                    params = filt.get_filter_params()
                    limits = filt.get_radius_range()
                    params.radius = min(limits.max, max(limits.min, 2))
                    filt.set_filter_params(params)
                filt.enable(True)
                self._filters.append((name, filt))
            except Exception as error:
                warnings.warn(f"Gemini optional {name} unavailable: {error}", RuntimeWarning, stacklevel=2)

    def start(self, *, skip_plane_check: bool = False, save_plane: Path | None = None,
              pick_rgb: bool = False) -> None:
        """按封板档位开启同步 RGB-D，使用 Default 预设和 SW_TD1 软件对齐。

        按 ae_warmup_s 预热并全程保持 AE/AWB。关闭自动模式会切回固件的
        默认手动值，引发欠曝和深度塌陷。预热后取有效帧做裸桌自检，启动
        失败则清理管线并重新启用 AE/AWB。
        """
        if self.pipeline is not None:
            raise RuntimeError("Gemini stream already started")
        if pick_rgb and skip_plane_check:
            raise ValueError("RGB picking requires a fresh bare-table check")
        if save_plane is not None and (skip_plane_check or save_plane.suffix.lower() != ".npz"):
            raise ValueError("Saving bare-table samples requires a plane check and a .npz path")
        try:
            ob = _load_sdk(self.sdk_path)
            self._stop.clear()
            self._capture_s = None
            self._latest = self._detection_frame = self._latest_frame = self._error = self.plane_report = None
            self.plane_samples = None
            self._rgb_table_z_mm = None
            # 提前解析属性 ID，确保选定设备后即使初始化失败也能恢复 AE/AWB。
            self._auto_ids = tuple(getattr(ob.OBPropertyID, "OB_PROP_" + p) for p in self.AUTO)
            self.latest_depth_scale_mm = None
            self._context = ob.Context()
            devices = self._context.query_devices()
            matches = []
            for index in range(devices.get_count()):
                device = devices.get_device_by_index(index)
                if "305" in device.get_device_info().get_name():
                    matches.append(device)
            if len(matches) != 1:
                raise RuntimeError(f"Expected one Gemini 305, found {len(matches)}")
            self.device = matches[0]
            self.device.load_preset("Default")
            deadline = time.monotonic() + 5.0
            preset = None
            while time.monotonic() < deadline:
                try:
                    preset = self.device.get_current_preset_name()
                except Exception:
                    preset = None
                if preset == "Default":
                    break
                time.sleep(0.15)
            if preset != "Default":
                raise RuntimeError("Gemini Default preset readback failed")

            self._ob = ob
            self._open_pipeline()
            frame = self._wait_valid_frame()
            if not skip_plane_check:
                plane_frames = int(self.cfg.get("startup_plane_frames", 15))
                first_bgr = frame[0]
                depths = [frame[1]]
                if plane_frames > 1:
                    deadline = time.monotonic() + self.cfg["startup_timeout_s"]
                    for _ in range(plane_frames - 1):
                        frame = self._wait_valid_frame(deadline)
                        depths.append(frame[1])
                self._check_startup_plane(depths, first_bgr, save_plane=save_plane)
            if pick_rgb:
                self._rgb_table_z_mm = measured_table_z_mm(self.calibration["table_z_mm"], self.plane_report)
                self._open_pipeline()
                self._wait_valid_frame()
            else:
                self._latest_frame = frame
            self._start_worker()
        except BaseException:
            self.close()
            raise

    def _start_worker(self) -> None:
        name = "gemini305-rgb" if self._rgb_table_z_mm is not None else "gemini305-rgbd"
        self.worker = Thread(target=self._capture, name=name, daemon=True)
        self.worker.start()

    def _open_pipeline(self, poll: Callable[[], None] | None = None) -> None:
        """切流时先停旧管线再新建，杜绝旧队列和跨模式时间戳。"""
        ob = self._ob
        rgb_only = self._rgb_table_z_mm is not None
        if self._streaming:
            self._set_automation(True)
            self.pipeline.stop()
            self._streaming = False
        self.latest_depth_scale_mm = self._last_color_us = self._last_color = None
        self._dropped_stale_color = False
        self._color_clock_offset_s = np.inf
        self.pipeline = ob.Pipeline(self.device)
        config = ob.Config()
        sensors = [(ob.OBSensorType.COLOR_SENSOR, ob.OBFormat.MJPG)]
        if not rgb_only:
            sensors.append((ob.OBSensorType.DEPTH_SENSOR, ob.OBFormat.Y16))
        for sensor, fmt in sensors:
            profiles = self.pipeline.get_stream_profile_list(sensor)
            config.enable_stream(profiles.get_video_stream_profile(self.width, self.height, fmt, self.fps))
        # 关闭管线内对齐，由软件滤镜将深度对到畸变 RGB 像素网格，保留深度空洞。
        config.set_align_mode(ob.OBAlignMode.DISABLE)
        if not rgb_only:
            self._align = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
            for name, value in (("TargetDistortion", 1.0), ("MatchTargetRes", 1.0), ("GapFillCopy", 0.0)):
                self._align.set_config_value(name, value)
                if self._align.get_config_value(name) != value:
                    raise RuntimeError(f"Gemini alignment readback failed for {name}")
            self._configure_filters(ob)
        # 先开彩色和深度 AE、彩色 AWB，避免沿用上次暗曝光造成纯色顶面深度塌陷。
        self._set_automation(True)
        if rgb_only:
            self.pipeline.disable_frame_sync()
        else:
            self.pipeline.enable_frame_sync()
        self.pipeline.start(config)
        self._streaming = True
        warm_until = time.monotonic() + self.cfg["ae_warmup_s"]
        while time.monotonic() < warm_until:
            if poll is not None:
                poll()
            self.pipeline.wait_for_frames(150)
        # 固件的手动寄存器只返回默认值，帧元数据也没有自动收敛值。
        # 保持 AE/AWB 开启，避免切回默认值后画面变暗。
        # 单彩色仍选用同设备、同档位的 MJPG。沿用自检时的 RGB 标定，避免查询不存在的深度流。
        if not rgb_only:
            self._camera_model()

    def resume_rgbd(self, poll: Callable[[], None]) -> float:
        """M2.1 持物后恢复同步 RGB-D，等待期间巡检，返回首个合格新帧的单调时刻。"""
        if self._rgb_table_z_mm is None or not self._streaming or self.worker is None:
            raise RuntimeError("RGB pick stream is not running")
        try:
            self._stop.set()
            self.worker.join(2.)
            if self.worker.is_alive():
                raise RuntimeError("Gemini RGB worker did not stop")
            self.worker = None
            if self._error is not None:
                raise RuntimeError("Gemini capture failed") from self._error
            poll()
            self._capture_s = self._latest = self._detection_frame = self._latest_frame = None
            self._rgb_table_z_mm = None
            self._open_pipeline(poll)
            frame = self._wait_valid_frame(poll=poll)
            poll()
            if not 0 <= time.monotonic() - frame[2] <= self._max_age_s:
                raise RuntimeError("Gemini synchronized frame expired at handoff")
            self._latest_frame = frame
            self._stop.clear()
            self._start_worker()
            return frame[2]
        except BaseException:
            self.close()
            raise

    def _camera_model(self) -> None:
        """核对 SDK 返回的 RGB 分辨率与请求档位一致，读取内参/畸变并构建工作区像素 ROI。"""
        params = self.pipeline.get_camera_param()
        rgb = params.rgb_intrinsic
        if (rgb.width, rgb.height) != (self.width, self.height):
            raise RuntimeError("Gemini intrinsics profile disagrees with requested profile")
        self.K = np.array([[rgb.fx, 0, rgb.cx], [0, rgb.fy, rgb.cy], [0, 0, 1.0]])
        order = ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")
        self.dist = np.array([getattr(params.rgb_distortion, k) for k in order])
        self.roi = build_workspace_roi_mask(
            (self.height, self.width), self.K, self.dist, self.T_base_ext,
            self.calibration["workspace_xy_mm"],
            (self.calibration["table_z_mm"], self.cfg["roi_top_mm"]),
        )

    def _decode_color_frameset(self, frames, timestamp: float) -> tuple | None:
        """校验并解码单彩色帧，标记因 FIFO 排队超龄被丢弃的旧帧。"""
        color = None if frames is None else frames.get_color_frame()
        if color is None:
            return None
        # 用本次开流以来最小的主机与设备时差估计接收时刻，扣除相对排队时间。
        # 第一次接收仍有未知传输时延，此时间戳不是绝对曝光时刻。
        stamp_us = color.get_timestamp_us()
        if (not np.isfinite(stamp_us) or stamp_us < 0
                or (self._last_color_us is not None and stamp_us <= self._last_color_us)):
            return None
        self._last_color_us = stamp_us
        device_s = stamp_us * 1e-6
        self._color_clock_offset_s = min(self._color_clock_offset_s, timestamp - device_s)
        stamp = min(timestamp, device_s + self._color_clock_offset_s)
        if timestamp - stamp > self._max_age_s:
            self._dropped_stale_color = True
            return None
        rgb = cv2.imdecode(np.frombuffer(color.get_data(), dtype=np.uint8), cv2.IMREAD_COLOR)
        if (rgb is None or rgb.shape[:2] != (self.height, self.width)
                or (self._last_color is not None and np.array_equal(rgb, self._last_color))):
            return None
        self._last_color = rgb
        return rgb, None, stamp

    def _read_frame(self) -> tuple | None:
        """返回 BGR、校正深度（mm，纯彩色为 None）及接收时刻（s），无合格帧时返回 None。"""
        self._dropped_stale_color = False
        frames = self.pipeline.wait_for_frames(150)
        timestamp = time.monotonic()
        if self._rgb_table_z_mm is not None:
            return self._decode_color_frameset(frames, timestamp)
        if frames is None or frames.get_depth_frame() is None or frames.get_color_frame() is None:
            return None
        aligned = self._align.process(frames)
        if aligned is None:
            return None
        frames_aligned = aligned.as_frame_set()
        depth = frames_aligned.get_depth_frame()
        color = frames_aligned.get_color_frame()
        if depth is None or color is None:
            return None
        shape = (self.height, self.width)

        def depth_array(frame):
            return np.frombuffer(frame.get_data(), dtype=np.uint16).reshape(shape)

        raw = depth_array(depth)
        # 滤波前先检查整图非零率，防止起始脏帧被当作可用观测。
        if np.count_nonzero(raw) / raw.size < self.cfg["valid_depth_ratio"]:
            return None
        for name, filt in self._filters.copy():
            try:
                filtered = filt.process(depth)
                if filtered is not None:
                    depth = filtered.as_depth_frame()
            except Exception as error:
                self._filters.remove((name, filt))
                warnings.warn(f"Gemini {name} disabled after SDK error: {error}", RuntimeWarning, stacklevel=2)
        scale = depth.get_depth_scale()
        corrected = apply_disparity_shift_mm(depth_array(depth), scale, self.c_inv_mm)
        rgb = cv2.imdecode(np.frombuffer(color.get_data(), dtype=np.uint8), cv2.IMREAD_COLOR)
        if rgb is None or rgb.shape[:2] != shape:
            return None
        self.latest_depth_scale_mm = float(scale)
        return rgb, corrected, timestamp

    def _wait_valid_frame(self, deadline: float | None = None, *,
                          poll: Callable[[], None] | None = None) -> tuple:
        if deadline is None:
            deadline = time.monotonic() + self.cfg["startup_timeout_s"]
        while time.monotonic() < deadline:
            if poll is not None:
                poll()
            frame = self._read_frame()
            if frame is not None:
                return frame
        if self._rgb_table_z_mm is not None:
            raise RuntimeError("Gemini did not produce a fresh color frame")
        raise RuntimeError("Gemini did not produce a synchronized frame with >=75% valid depth")

    def _check_startup_plane(self, depth: np.ndarray | list[np.ndarray], bgr: np.ndarray | None = None,
                             *, save_plane: Path | None = None) -> None:
        """对校正后的 RGB 对齐深度（mm）做裸桌自检，失败时阻止启动。

        在工作区投影内采样，拟合 Gemini RGB camera 系平面，和封板记录比对。
        默认要求法向差 ≤ 1 deg、偏移差绝对值 ≤ 3 mm、内点率 ≥ 40%。
        沿桌面平移和面内偏航对该项检查不敏感，须配合物理机位标记。
        """
        ref = self.calibration["bare_table_plane_rgb_cam"]
        self.plane_report = None
        depths = [depth] if isinstance(depth, np.ndarray) else depth
        samples = sample_bare_table(depths, bgr, self.K, self.dist, self.calibration)
        self.plane_samples = samples
        # 先存拟合输入，确保超限、退化或有效点不足时仍能重放。只保存稀疏数据，不录整张 RGB。
        if save_plane is not None:
            save_plane.parent.mkdir(parents=True, exist_ok=True)
            with save_plane.open("xb") as output:
                np.savez_compressed(output, points_cam_mm=samples.points_cam_mm, depth_mm=samples.depth_mm,
                                    texture_std=samples.texture_std, profile=self.cfg["profile"],
                                    c_inv_mm=self.c_inv_mm, z_span_mm=self.z_span_mm,
                                    ref_normal=ref["normal"], ref_offset_mm=ref["offset_mm"])
        self.plane_report = check_bare_table_plane(samples.points_cam_mm, ref["normal"], ref["offset_mm"],
                                                   z_span_mm=self.z_span_mm, point_quality=samples.quality())
        if not self.plane_report.passed:
            raise RuntimeError(f"Gemini bare-table self-check failed: {self.plane_report}")

    def _read_latest_capture_frame(self) -> tuple | None:
        """后台取流时排空 Orbbec FIFO 积压旧帧，避免在临近过期的帧上耗时拟合导致活锁。"""
        frame = self._read_frame()
        if self._rgb_table_z_mm is None:
            return frame
        # 规划或 GIL 争用后队头可能连续积压 >250 ms 旧帧，立即排空直到拿到有效帧或确认断流。
        drains = 0
        while frame is None and self._dropped_stale_color and not self._stop.is_set() and drains < 16:
            drains += 1
            frame = self._read_frame()
        if frame is None or self.pipeline is None or self._stop.is_set():
            return frame
        fresh_budget_s = 1.5 / max(1, int(self.fps))
        while time.monotonic() - frame[2] > fresh_budget_s and not self._stop.is_set() and drains < 16:
            drains += 1
            self._dropped_stale_color = False
            queued = self.pipeline.wait_for_frames(1)
            if queued is None:
                break
            newer = self._decode_color_frameset(queued, time.monotonic())
            if newer is not None:
                frame = newer
        # 若排空队列后手头帧已逼近时效上限（剩余寿命不足一次检测耗时），再阻塞等待下一帧新图，绝不发布准过期观测。
        min_detect_headroom_s = min(0.07, 0.3 * self._max_age_s)
        if (not self._stop.is_set()
                and time.monotonic() - frame[2] > max(fresh_budget_s, self._max_age_s - min_detect_headroom_s)):
            replacement = self._read_frame()
            if replacement is None:
                return None
            frame = replacement
        return frame

    def _capture(self) -> None:
        """彩色模式只发布同帧检测。同步 RGB-D 另向 M2.2 发布原始帧对。"""
        try:
            while not self._stop.is_set():
                with self._pose_lock:
                    generation = self._exclusion_generation
                frame = self._read_latest_capture_frame()
                if frame is None:
                    if self._rgb_table_z_mm is not None:
                        with self._pose_lock:
                            self._latest = self._detection_frame = None
                    continue
                rgb, depth, timestamp = frame
                # 已通过解码、设备时间戳及彩色去重。仅用于在线检查，不能补配检测或延长其寿命。
                self._capture_s = timestamp
                if depth is not None:
                    self._latest_frame = frame
                with self._pose_lock:
                    if generation != self._exclusion_generation or timestamp < self._pose_epoch_s:
                        continue
                ready, robot_mask = self._robot_exclusion_mask(rgb.shape, timestamp)
                if not ready:
                    with self._pose_lock:
                        if generation == self._exclusion_generation:
                            self._latest = self._detection_frame = None
                    continue
                partial_cube = None
                if self._rgb_table_z_mm is not None:
                    # 起动和退订期间没有张爪遮罩，禁止无掩膜检测或沿用历史帧。
                    if robot_mask is None:
                        continue
                    from .cube_model_rgbd import detect_blue_cube_from_rgb
                    cube = detect_blue_cube_from_rgb(
                        rgb, self.K, self.dist, self.T_base_ext, self.roi, self.cfg["blue_hsv"],
                        self._rgb_table_z_mm, workspace_xy_mm=self.calibration["workspace_xy_mm"],
                        ignore_mask=robot_mask, cube_edge_mm=self.cfg["cube_edge_mm"], report_partial=True)
                    if isinstance(cube, PartialCubeObservation):
                        partial_cube, cube = cube, None
                else:
                    cube = detect_blue_cube_from_rgbd(
                        rgb, depth, self.K, self.dist, self.T_base_ext, self.roi,
                        self.cfg["blue_hsv"], self.calibration["table_z_mm"], self.cfg["erode_px"],
                        self.cfg["top_percentile"], workspace_xy_mm=self.calibration["workspace_xy_mm"],
                        ignore_mask=robot_mask, max_top_z_mm=self.cfg.get("max_cube_top_z_mm"),
                        max_footprint_mm=self.cfg.get("max_cube_footprint_mm"),
                        cube_edge_mm=self.cfg.get("cube_edge_mm", 40.0),
                        fit_contour=robot_mask is not None,
                    )
                with self._pose_lock:
                    # 采集或检测期间可能切换遮挡状态或跨过位姿断档，禁止旧纪元结果回写。
                    if generation != self._exclusion_generation or timestamp < self._pose_epoch_s:
                        continue
                    if robot_mask is not None:
                        self._detection_frame = DetectionFrame(rgb, depth, robot_mask, timestamp, partial_cube)
                    if cube is not None:
                        self._latest = replace(cube, timestamp_s=timestamp)
                    elif self._exclusion_kin is not None:
                        # 下探时当前帧已无法定位蓝块，不让控制端继续使用遮挡前的中心。
                        self._latest = None
        except Exception as error:
            self._latest = self._detection_frame = None
            self._capture_s = self._latest_frame = None
            self._error = error

    def get_capture_timestamp_s(self) -> float | None:
        """返回最近一次合格采集的单调时刻（秒），独立于 FK 遮罩、检测结果和 RGB-D 缓存。"""
        if self._error is not None:
            raise RuntimeError("Gemini capture failed") from self._error
        stamp = self._capture_s
        if self._stop.is_set() or stamp is None or not 0. <= time.monotonic() - stamp <= self._max_age_s:
            return None
        return stamp

    def get_latest_frame(self, max_age_s: float | None = None) -> tuple[np.ndarray, np.ndarray, float] | None:
        """读取同一同步帧的 BGR、校正深度（mm）和时间戳（s）。"""
        if self._error is not None:
            raise RuntimeError("Gemini capture failed") from self._error
        frame = self._latest_frame
        if frame is not None and 0 <= time.monotonic() - frame[2] <= (self._max_age_s if max_age_s is None else max_age_s):
            return frame
        return None

    def get_latest_cube(self) -> ExternalCubeEstimate | None:
        return self.get_latest_detection()[0]

    def get_latest_detection(self) -> tuple[ExternalCubeEstimate | None, DetectionFrame | None]:
        """同锁读取蓝块与实际检测帧。禁止用可能已先行刷新的 _latest_frame 补配。"""
        if self._error is not None:
            raise RuntimeError("Gemini capture failed") from self._error
        now = time.monotonic()
        with self._pose_lock:
            if self._exclusion_kin is not None:
                if not self._pose_history or abs(now - self._pose_history[-1][0]) > self._exclusion_max_age_s:
                    self._latest = self._detection_frame = None
                    self._exclusion_generation += 1
                    return None, None
            cube, frame = self._latest, self._detection_frame
        if frame is not None and not 0 <= now - frame.timestamp_s <= self._max_age_s:
            frame = None
        if cube is not None and 0 <= now - cube.timestamp_s <= self._max_age_s:
            return cube, frame
        return None, frame

    def has_fresh_detection_frame(self, now: float | None = None) -> bool:
        """确认相机取流与机器人 FK 遮罩均在有效期内（用于区分盲区自遮挡与相机断流/卡死）。"""
        if self._error is not None:
            raise RuntimeError("Gemini capture failed") from self._error
        t = time.monotonic() if now is None else now
        with self._pose_lock:
            if self._exclusion_kin is not None:
                if not self._pose_history or abs(t - self._pose_history[-1][0]) > self._exclusion_max_age_s:
                    return False
            frame = self._detection_frame
        return frame is not None and 0 <= t - frame.timestamp_s <= self._max_age_s

    def wait_for_fresh_cube(self, max_wait_s: float, *,
                            min_remaining_s: float = 0.08,
                            poll: Callable[[], None] | None = None) -> ExternalCubeEstimate | None:
        """长耗时规划后在静止起步前短暂等待后台排空积压并发布新鲜观测。"""
        deadline = time.monotonic() + max(0., max_wait_s)
        while True:
            if poll is not None:
                poll()
            cube = self.get_latest_cube()
            now = time.monotonic()
            if (cube is not None and cube.timestamp_s is not None
                    and 0 <= now - cube.timestamp_s <= max(0., self._max_age_s - min_remaining_s)):
                return cube
            if now >= deadline:
                return cube
            time.sleep(min(0.01, max(0., deadline - now)))

    def close(self) -> None:
        """停止后台线程和管线，退出时尝试恢复彩色与深度 AE 及彩色 AWB。"""
        self._stop.set()
        worker, self.worker = self.worker, None
        try:
            try:
                if worker is not None and worker.is_alive():
                    worker.join(2.0)
            except Exception as error:
                warnings.warn(f"Could not join Gemini capture worker: {error}", RuntimeWarning, stacklevel=2)
        finally:
            try:
                if self.device is not None:
                    self._set_automation(True)
            except Exception as error:
                warnings.warn(str(error), RuntimeWarning, stacklevel=2)
            finally:
                try:
                    if self._streaming:
                        self.pipeline.stop()
                finally:
                    try:
                        if worker is not None and worker.is_alive():
                            worker.join(1.0)
                    except Exception as error:
                        warnings.warn(f"Could not join Gemini capture worker: {error}", RuntimeWarning, stacklevel=2)
                    finally:
                        self.pipeline = self.device = None
                        self._streaming = False
                        self._auto_ids = ()
                        self._context = self._ob = None
                        self._last_color = self._last_color_us = self._rgb_table_z_mm = None
                        self.disable_robot_exclusion()
                        self._capture_s = self._latest = self._detection_frame = self._latest_frame = None
