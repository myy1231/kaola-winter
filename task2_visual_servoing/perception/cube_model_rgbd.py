"""外置相机的方块轮廓拟合、机器人遮挡与工作区深度守卫。"""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from functools import lru_cache
from itertools import product
from typing import Literal

import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from ..core.kinematics import SO101Kinematics, wrap_angle_90
from .gemini305_rgbd import (ExternalCubeEstimate, PartialCubeObservation, _backproject,
                             color_mask, project_robot_exclusion_mask)


@dataclass(frozen=True)
class CubePoseEstimate:
    """顶面中心（base 系 mm）、90° 对称偏航与拟合置信度。"""

    center_xyz_base_mm: np.ndarray
    yaw_deg: float
    iou: float
    edge_rmse_px: float
    confidence: float
    timestamp_s: float | None = None
    visible_edge_fraction: float = 1.0
    rotation_base_cube: np.ndarray | None = None
    measured_top_z_mm: float | None = None
    surface_residual_median_mm: float | None = None
    tilt_measured: bool = False

    @property
    def top_z_mm(self) -> float:
        return float(self.center_xyz_base_mm[2])

    def bottom_center(self, edge_mm: float) -> np.ndarray:
        up = [0., 0., 1.] if self.rotation_base_cube is None else self.rotation_base_cube[:, 2]
        return self.center_xyz_base_mm - edge_mm * np.asarray(up)


HandStatus = Literal["clear", "intrusion", "unknown"]


@dataclass(frozen=True)
class HandIntrusionReport:
    status: HandStatus
    largest_area_px: int
    mask: np.ndarray
    local_valid_ratio: float
    invalid_blob_area_px: int

    @property
    def detected(self) -> bool:
        return self.status == "intrusion"

    @property
    def unknown(self) -> bool:
        return self.status == "unknown"


@dataclass(frozen=True)
class StackVerificationReport:
    passed: bool
    dx_mm: float | None
    dy_mm: float | None
    xy_error_mm: float | None
    yaw_error_deg: float | None
    height_delta_mm: float | None
    green_frames: int
    blue_frames: int
    paired_frames: int


@dataclass(frozen=True)
class PostLiftVerifyReport:
    passed: bool
    reason: str
    captured_frames: int
    held_valid_frames: int
    table_blue_frames: int
    median_offset_mm: float | None
    median_lift_height_mm: float | None
    median_tilt_diff_deg: float | None
    median_yaw_diff_deg: float | None
    median_confidence: float | None


# 前四角为顶面；边上含两个内点及端点。
_CORNERS = np.array([[-.5, -.5, 0], [.5, -.5, 0], [.5, .5, 0], [-.5, .5, 0],
                     [-.5, -.5, -1], [.5, -.5, -1], [.5, .5, -1], [-.5, .5, -1]])
_EDGES = np.array([(i+j, (i+1) % 4+j) for j in (0, 4) for i in range(4)]
                  + [(i, i+4) for i in range(4)])
_EDGE_POINTS = (_CORNERS[_EDGES[:, 0], None] +
                np.array([1/3, 2/3])[None, :, None] *
                (_CORNERS[_EDGES[:, 1]] - _CORNERS[_EDGES[:, 0]])[:, None]).reshape(-1, 3)
_WIRE = np.vstack((_CORNERS, _EDGE_POINTS))
_ZERO = np.zeros(3)
_PERIMETER_FRACTIONS = (np.arange(48, dtype=np.float32) + .5) / 48
_HELD_DEPTH_WEIGHT = 2.4
_TILT_SEARCH_DIRECTIONS = np.column_stack((np.cos(np.arange(8)*np.pi/4),
                                           np.sin(np.arange(8)*np.pi/4)))


def rotation_z(yaw_deg: float) -> np.ndarray:
    c, s = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg))
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def cube_rotation(yaw_deg: float, tilt_R: np.ndarray | None = None) -> np.ndarray:
    """先绕水平立方体的 Z 选取偏航，再应用已知刚性俯角。"""
    yaw = rotation_z(yaw_deg)
    return yaw if tilt_R is None else tilt_R @ yaw


def _project(points: np.ndarray, K: np.ndarray, dist: np.ndarray, T: np.ndarray) -> np.ndarray:
    camera = (points - T[:3, 3]) @ T[:3, :3]
    return cv2.projectPoints(camera, _ZERO, _ZERO, K, dist)[0].reshape(-1, 2)


def project_cube_silhouette(top_xyz_mm: np.ndarray, yaw_deg: float, K: np.ndarray,
                            dist: np.ndarray, T_base_ext: np.ndarray, *,
                            cube_edge_mm: float = 40.0,
                            tilt_R: np.ndarray | None = None) -> tuple[np.ndarray, np.ndarray]:
    """返回畸变 RGB 坐标中的立体轮廓凸包和顶面边界。"""
    R = cube_rotation(yaw_deg, tilt_R)
    xy = _project(top_xyz_mm + cube_edge_mm * (_WIRE @ R.T), K, dist, T_base_ext)
    top = xy[[0, 8, 9, 1, 10, 11, 2, 12, 13, 3, 14, 15]]
    return cv2.convexHull(xy.astype(np.float32)).reshape(-1, 2), top


def draw_cube_wireframe(canvas: np.ndarray, cube: CubePoseEstimate, K: np.ndarray,
                        dist: np.ndarray, T_base_ext: np.ndarray, color: tuple[int, int, int],
                        edge_mm: float = 40.0) -> None:
    R = cube.rotation_base_cube
    if R is None:
        R = rotation_z(cube.yaw_deg)
    xy = _project(cube.center_xyz_base_mm + edge_mm * (_WIRE @ R.T), K, dist, T_base_ext)
    pixels = np.rint(xy).astype(np.int32)
    for i, (a, b) in enumerate(_EDGES):
        cv2.polylines(canvas, [pixels[[a, i*2+8, i*2+9, b]]], False, color, 1, cv2.LINE_AA)


def project_fk_exclusion_mask(image_shape: tuple, K: np.ndarray, dist: np.ndarray,
                              T_base_ext: np.ndarray, kin: SO101Kinematics, q_deg: np.ndarray, *,
                              include_cube_region: bool = False, dilate_px: int = 2,
                              cube_edge_mm: float = 40.0, open_gripper: bool = False) -> np.ndarray:
    """按部件投影机器人包络；检测持物时保留夹指间和下方的可见蓝面。"""
    return project_robot_exclusion_mask(
        image_shape, K, dist, T_base_ext, kin, q_deg, include_cube_region=include_cube_region,
        dilate_px=dilate_px, cube_edge_mm=cube_edge_mm, open_gripper=open_gripper)


def _in_workspace(xy: np.ndarray, workspace: np.ndarray | None) -> np.ndarray:
    if workspace is None:
        return np.ones(len(xy), dtype=bool)
    polygon = np.asarray(workspace)
    vec = np.roll(polygon, -1, axis=0) - polygon
    orientation = np.sign(np.sum(polygon[:, 0] * vec[:, 1] - polygon[:, 1] * vec[:, 0]))
    inside = np.ones(len(xy), dtype=bool)
    for p, e in zip(polygon, vec, strict=True):
        inside &= orientation * (e[0] * (xy[:, 1] - p[1]) - e[1] * (xy[:, 0] - p[0])) >= 0
    return inside


def _sample_perimeter(poly: np.ndarray) -> np.ndarray:
    edge = np.concatenate((poly[1:], poly[:1])) - poly
    length = np.hypot(edge[:, 0], edge[:, 1])
    end = np.cumsum(length)
    arc = _PERIMETER_FRACTIONS * end[-1]
    i = np.searchsorted(end, arc)
    return poly[i] + edge[i] * ((arc - end[i] + length[i]) / length[i])[:, None]


def _boundary_distance_sq(points: np.ndarray, poly: np.ndarray) -> np.ndarray:
    return np.fromiter((cv2.pointPolygonTest(poly, p, True)**2 for p in points),
                       dtype=float, count=len(points))


def _surface_residual(points: np.ndarray, top: np.ndarray, rotation: np.ndarray, half: float) -> np.ndarray:
    local = (points-top) @ rotation
    local[:, 2] += half
    outside = abs(local)-half
    return np.linalg.norm(np.maximum(outside, 0.), axis=1) + np.minimum(outside.max(axis=1), 0.)


def _solve_pick_edges(initial, geometry, observed):
    """以当前测高固定 Z，按可见 RGB 边的带符号像素距离更新 X、Y、偏航。"""
    def distances(params):
        poly = geometry(params)[0]
        return np.fromiter((cv2.pointPolygonTest(poly, p, True) for p in observed),
                           dtype=float, count=len(observed))

    params = initial.copy()
    # 投影凸包是 float32。用有限步长（mm、mm、度）避免数值差分落到同一像素。
    steps = np.array([.05, .05, .1])
    for _ in range(7):
        errors = distances(params)
        jac = np.column_stack([distances(params + step) - errors for step in np.diag(steps)]) / steps
        weights = 1. / np.maximum(1., abs(errors) / 1.5)
        delta = np.linalg.solve((jac.T * weights) @ jac + .01 * np.eye(3), jac.T @ (weights * errors))
        params -= np.clip(delta, -6., 6.)
        if max(abs(delta)) < .02:
            break
    return params


def _fit_patch(mask: np.ndarray, ignored: np.ndarray, origin: np.ndarray, seed: np.ndarray,
               K: np.ndarray, dist: np.ndarray, T: np.ndarray, edge_mm: float,
               tilt_R: np.ndarray | None, prior: np.ndarray | None,
               refine_z: bool, reference_yaw_deg: float | None,
               tracking_hint: CubePoseEstimate | None, depth_points: np.ndarray,
               estimate_tilt: bool, independent_z: bool = False, *,
               pick_mode: bool = False, post_lift: bool = False, release_check: bool = False) -> tuple | None:
    """用可见边界的双向距离和深度锚点拟合局部位姿。"""
    known = ~ignored
    dist_type = cv2.DIST_L2
    inside = cv2.distanceTransform(mask, dist_type, cv2.DIST_MASK_PRECISE)
    outside = cv2.distanceTransform(1-mask, dist_type, cv2.DIST_MASK_PRECISE)
    sdf = outside - inside
    unknown_near = cv2.dilate(ignored.astype(np.uint8), np.ones((3, 3), np.uint8)) != 0
    edge = (inside <= 1.01) & (mask != 0) & ~unknown_near
    if edge.sum() < 12:
        return None
    edge_dt = cv2.distanceTransform((~edge).astype(np.uint8), dist_type, cv2.DIST_MASK_PRECISE)
    # 二值轮廓穿过像素间线段的中点，避免把边界内像素的中心当成真实轮廓。
    horizontal = (mask[:, 1:] != mask[:, :-1]) & ~(unknown_near[:, 1:] | unknown_near[:, :-1])
    vertical = (mask[1:] != mask[:-1]) & ~(unknown_near[1:] | unknown_near[:-1])
    yh, xh = np.nonzero(horizontal)
    yv, xv = np.nonzero(vertical)
    pairs = np.vstack((np.column_stack((xh+.5, yh)), np.column_stack((xv, yv+.5))))
    if len(pairs) < 12:
        return None
    pick = np.linspace(0, len(pairs)-1, min(54, len(pairs)), dtype=int)
    observed = [tuple(p) for p in pairs[pick].tolist()]
    h, w = mask.shape
    # 将像素坐标原点移入局部图，保留原内参焦距与畸变。
    camera_K = K.copy()
    camera_K[:2, 2] -= origin
    robot_pixels = np.any(ignored)
    raster = np.zeros_like(mask)
    half = edge_mm / 2
    wire = edge_mm * _WIRE
    fields = np.dstack((sdf, edge_dt))
    upper = np.array([w-1.01, h-1.01], dtype=np.float32)
    # 顶面高度已单独锚定，多采侧面以约束平面 XY 与偏航。
    side = depth_points[depth_points[:, 2] < seed[2]-3.]
    pool = side if not refine_z and len(side) >= 30 else depth_points
    sample_limit = 240 if estimate_tilt else 85
    samples = pool[np.linspace(0, len(pool)-1, min(len(pool), sample_limit), dtype=int)]
    z_range = 15. if independent_z else 5.

    def geometry(params: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        x, y, yaw = params[:3]
        z = seed[2] + (params[3] if refine_z else 0.)
        R = cube_rotation(yaw, tilt_R)
        top = np.array([x, y, z])
        if len(params) == 6:
            adjusted = Rotation.from_rotvec(np.deg2rad([params[4], params[5], 0.])).as_matrix() @ R
            top += half*(adjusted[:, 2]-R[:, 2])
            R = adjusted
        xyz = wire @ R.T + top
        poly = cv2.convexHull(_project(xyz, camera_K, dist, T).astype(np.float32)).reshape(-1, 2)
        return poly, top, R

    def iou(poly: np.ndarray) -> float:
        raster.fill(0)
        cv2.fillConvexPoly(raster, np.rint(poly * 16).astype(np.int32), 1, shift=4)
        intersection, union = raster & mask, raster | mask
        return float(np.count_nonzero(intersection & known) / max(1, np.count_nonzero(union & known)))

    def forward(poly: np.ndarray) -> tuple[float, float]:
        uv = _sample_perimeter(poly)
        uv = np.clip(uv, 0., upper)
        ix, iy = np.rint(uv).astype(np.int32).T
        visible = ~unknown_near[iy, ix]
        visible_fraction = float(visible.mean())
        if visible.sum() < 9:
            return 100., visible_fraction
        uv = uv[visible, None, :]
        signed, boundary = cv2.remap(fields, uv, None, cv2.INTER_LINEAR)[:, 0].T
        # 二值边界位于内外像素中心之间；去掉距离变换的半像素台阶。
        signed = np.maximum(.5*abs(signed), abs(signed) - 0.5)
        return float(np.mean(.88 * signed**2 + .12 * boundary**2)), visible_fraction

    # 非柔顺开爪复核须能看到超过 18° 的倾斜。这里限制相对先验的搜索分量，验收看绝对法向。
    tilt_search_deg = 25. if post_lift or release_check else 15.

    def loss(params: np.ndarray) -> float:
        shift = params[:2] - seed[:2]
        measuring_tilt = len(params) == 6
        if (np.max(abs(shift)) > half+12 or (refine_z and abs(params[3]) > (8. if measuring_tilt else z_range))
                or (measuring_tilt and max(abs(params[4:])) > tilt_search_deg)):
            return 1e4 + float(params @ params)
        poly, top, R = geometry(params)
        direct, fraction = forward(poly)
        reverse = _boundary_distance_sq(observed, poly)
        cost = .5 * direct + .5 * float(np.mean(np.minimum(reverse, 36.)))
        cost += 4. * max(0., .45 - fraction)**2
        if robot_pixels and prior is not None and not independent_z:
            cost += .002 * float(np.sum((params[:2] - prior[:2])**2))
        if refine_z or len(side) >= 30:
            # 按已知的平放或 FK 法向，校核深度点到立方体表面的残差。
            signed = _surface_residual(samples, top, R, half)
            weight = _HELD_DEPTH_WEIGHT if refine_z else 1.05
            if independent_z or post_lift:
                # 独立估高与抬升复核用 Huber 尾项，避免大倾角的表面残差在 2.5 mm 外失去梯度。
                abs_signed = abs(signed)
                depth_penalty = np.where(abs_signed <= 2.5, signed**2, 6.25 + 5.0 * (abs_signed - 2.5))
                cost += weight * float(np.mean(depth_penalty))
            else:
                cost += weight * float(np.mean(np.minimum(signed**2, 6.25)))
            if refine_z and not measuring_tilt and not independent_z:
                cost += .025 * params[3]**2
        if tracking_hint is not None and refine_z and not measuring_tilt and not independent_z:
            delta = top - tracking_hint.center_xyz_base_mm
            dyaw = wrap_angle_90(params[2]-tracking_hint.yaw_deg)
            cost += .05 * float(delta @ delta) + .006 * dyaw**2
        if measuring_tilt:
            # 顶面遮挡时抑制高度与倾角的耦合漂移，有界先验仍允许深度和轮廓识别大倾角。
            angular_sq = float(params[4:] @ params[4:])
            cost += .020 * angular_sq / (1. + angular_sq/8.)
        return cost

    hints = np.arange(0., 90., 5.) if tracking_hint is None else [tracking_hint.yaw_deg]
    if independent_z and tracking_hint is not None:
        hints = tracking_hint.yaw_deg + np.array([-5., 0., 5.])
    options = []
    centers = [seed[:2]]
    if tracking_hint is not None:
        centers.insert(0, tracking_hint.center_xyz_base_mm[:2])
    elif prior is not None and np.linalg.norm(prior[:2] - seed[:2]) > 2.0:
        centers.append(prior[:2])
    for center in centers:
        for yaw in hints:
            if independent_z:
                for dz in (-12., -6., 0., 6., 12.):
                    params = np.array([*center, yaw, dz])
                    options.append((loss(params), params))
                continue
            if refine_z:
                dz = 0. if tracking_hint is None else np.clip(tracking_hint.top_z_mm-seed[2], -3., 3.)
                params = np.array([*center, yaw, dz])
            else:
                params = np.array([*center, yaw])
            poly, _, _ = geometry(params)
            distance, _ = forward(poly)
            options.append((distance + 8.*(1. - iou(poly)), params))
    options.sort(key=lambda item: item[0])
    initial = options[0][1]
    other = next((p for _, p in options[1:] if abs(wrap_angle_90(p[2]-initial[2])) >= 10.), None)
    if independent_z:
        other = next((p for _, p in options[1:] if np.linalg.norm(p[:2]-initial[:2]) > 2.
                      or abs(wrap_angle_90(p[2]-initial[2])) >= 5.), other)
    if other is None and tracking_hint is None:
        other = options[1][1]
    if pick_mode:
        # 测高固定，按可见轮廓做三变量优化。每帧独立求解，避免历史位置掩盖真实推移。
        best_params = _solve_pick_edges(initial, geometry, observed)
        starts = ()
    else:
        best_params, best_cost = initial, loss(initial)
        starts = (initial,) if other is None else (initial, other)
    for params in starts:
        if tracking_hint is not None and best_cost < .12 and not independent_z:
            break
        delta = [1., 1., 2., .6] if refine_z else [1., 1., 2.]
        simplex = np.vstack((params, params + np.diag(delta)))
        # 允许四参数跟踪拟合在部分遮挡下继续收敛偏航。
        max_evals = (48 if refine_z else 31) if tracking_hint is not None else (65 if refine_z else 52)
        result = minimize(loss, params, method="Nelder-Mead", options={
            "initial_simplex": simplex, "maxfev": 130 if independent_z else max_evals,
            "xatol": .10, "fatol": .01})
        if result.fun < best_cost:
            best_params, best_cost = result.x, result.fun
    if estimate_tilt:
        # 六参数拟合同时使用可见 RGB 边缘和已知尺寸立方体表面，不用深度点自由拟平面。
        zero = np.r_[best_params, 0., 0.]
        start = zero.copy()
        if tracking_hint is not None and tracking_hint.tilt_measured and tracking_hint.rotation_base_cube is not None:
            # 只比较顶面法向，避免 90° 对称偏航在 rotation_base_cube @ nominal.T 中混入伪倾斜。
            z_nom = tilt_R[:, 2]
            z_hint = tracking_hint.rotation_base_cube[:, 2]
            cross = np.cross(z_nom, z_hint)
            sin_a = float(np.linalg.norm(cross))
            if sin_a > 1e-8:
                angle = float(np.arctan2(sin_a, float(np.clip(np.dot(z_nom, z_hint), -1., 1.))))
                start[4:] = np.clip(np.rad2deg((angle/sin_a)*cross[:2]), -12., 12.)
        # 增加宽角度种子，避免倾斜明显时局部优化仍被困在 FK 邻域。
        angles = (10., 18.) if release_check else (10.,)
        wide = [np.r_[best_params, a*direction] for a in angles for direction in _TILT_SEARCH_DIRECTIONS]
        seed_wide = min(wide, key=loss)
        candidates = [start]
        if float(np.linalg.norm(start[4:])) > 1.5 and loss(zero) < loss(start)+.5:
            candidates.append(zero)
        if loss(seed_wide) < min(loss(c) for c in candidates)+1.6:
            candidates.append(seed_wide)
        if post_lift:
            # 遮挡时固定俯角的初解会把倾斜误差吸收到中心和偏航中。另从夹持中心
            # 与预期偏航独立起步，允许真实倾角越过 15° 验收线，按同一轮廓和深度代价择优。
            closing = cube_rotation(reference_yaw_deg, tilt_R)[:, 0]
            fk_centers = []
            for shift in (0., -5., 5.):
                xyz = prior + shift * closing
                for yaw in (reference_yaw_deg, reference_yaw_deg-6., reference_yaw_deg+6.):
                    fk_centers.append(np.r_[xyz[:2], yaw, np.clip(xyz[2]-seed[2], -7., 7.)])
            for angle in (9., 18.):
                seeds = (np.r_[center, angle*d] for center in fk_centers for d in _TILT_SEARCH_DIRECTIONS)
                candidates.append(min(seeds, key=loss))
        best_cost = float("inf")
        for candidate in candidates:
            simplex = np.vstack((candidate, candidate + np.diag([1., 1., 1.5, 1., 3., 3.])))
            result = minimize(loss, candidate, method="Nelder-Mead", options={
                "initial_simplex": simplex, "maxfev": 200, "xatol": .12, "fatol": .012})
            if result.fun < best_cost:
                best_params, best_cost = result.x, result.fun
    poly, xyz, rotation = geometry(best_params)
    overlap = iou(poly)
    direct, visible = forward(poly)
    rmse = float(np.sqrt(.5 * direct + .5 * _boundary_distance_sq(observed, poly).mean()))
    yaw = best_params[2] % 90.0
    if reference_yaw_deg is not None:
        orientation_yaw = reference_yaw_deg + wrap_angle_90(yaw - reference_yaw_deg)
    else:
        orientation_yaw = yaw
    if abs((orientation_yaw-best_params[2]+180.) % 360.-180.) > 45.:
        spin = orientation_yaw-best_params[2]
        rotation = rotation @ rotation_z(spin)
    if estimate_tilt:
        yaw = np.rad2deg(np.arctan2(rotation[1, 0], rotation[0, 0])) % 90.
    surface_median = float(np.median(abs(_surface_residual(samples, xyz, rotation, half)))) if len(samples) else None
    return xyz, yaw, overlap, rmse, visible, rotation, surface_median


def _cube_visible_against_mask(hidden: np.ndarray, poly: np.ndarray, top: np.ndarray) -> bool:
    u, v = np.rint(_sample_perimeter(poly)).astype(int).T
    if np.any((u < 0) | (v < 0) | (u >= hidden.shape[1]) | (v >= hidden.shape[0])):
        return False
    near = cv2.dilate(hidden.astype(np.uint8), np.ones((3, 3), np.uint8))
    if np.mean(near[v, u] == 0) < .4:
        return False
    # 仅剩立面时，75% 高分位不再能代表顶面。保留足够顶面用于内缩测深。
    face = np.zeros(hidden.shape, np.uint8)
    cv2.fillConvexPoly(face, np.rint(top).astype(np.int32), 1)
    return np.count_nonzero(face & ~hidden) >= .4 * max(1, np.count_nonzero(face))


def pick_target_visible(q_deg: np.ndarray, top_xyz_mm: np.ndarray, yaw_deg: float, *,
                        kin: SO101Kinematics, K: np.ndarray, dist: np.ndarray, T: np.ndarray,
                        roi: np.ndarray, edge_mm: float, dilate_px: int) -> bool:
    """用张爪 FK 预筛候选路径。规划预测只可否决，不能代替写前的实测。"""
    robot = project_robot_exclusion_mask(roi.shape, K, dist, T, kin, q_deg,
                                         open_gripper=True, dilate_px=dilate_px)
    poly, top = project_cube_silhouette(top_xyz_mm, yaw_deg, K, dist, T, cube_edge_mm=edge_mm)
    return _cube_visible_against_mask((robot != 0) | (roi == 0), poly, top)


def pick_target_self_occluded(q_deg: np.ndarray, top_xyz_mm: np.ndarray, yaw_deg: float, *,
                              kin: SO101Kinematics, K: np.ndarray, dist: np.ndarray, T: np.ndarray,
                              roi: np.ndarray, edge_mm: float, dilate_px: int) -> bool:
    """仅当目标本身在画面与工作区 ROI 内可见、且确因当前张爪 FK 遮罩覆盖才不可见时返回 True。"""
    poly, top = project_cube_silhouette(top_xyz_mm, yaw_deg, K, dist, T, cube_edge_mm=edge_mm)
    if not _cube_visible_against_mask(roi == 0, poly, top):
        return False
    robot = project_robot_exclusion_mask(roi.shape, K, dist, T, kin, q_deg,
                                         open_gripper=True, dilate_px=dilate_px)
    return not _cube_visible_against_mask((robot != 0) | (roi == 0), poly, top)


def fit_pick_patch(component: np.ndarray, unknown: np.ndarray, bbox: tuple[int, int, int, int],
                   seed: np.ndarray, base: np.ndarray | None, K: np.ndarray, dist: np.ndarray, T: np.ndarray,
                   edge_mm: float) -> CubePoseEstimate | None:
    """单帧可见轮廓拟合。base 为内缩测深点，纯 RGB 模式传 None 并固定本轮顶面 Z。"""
    x, y, w, h = bbox
    pad = max(23, min(45, max(w, h) // 2))
    a, b = max(0, x - pad), max(0, y - pad)
    patch = np.s_[b:y+h+pad, a:x+w+pad]
    ignored = unknown[patch]
    visible = ((component[patch] != 0) & ~ignored).astype(np.uint8)
    points = np.empty((0, 3)) if base is None else base
    fit = _fit_patch(visible, ignored, np.array([a, b]), seed, K, dist, T, edge_mm,
                     None, None, False, None, None, points, False, pick_mode=True)
    if fit is None:
        return None
    xyz, yaw, iou, rmse, fraction, rotation, _ = fit
    if not (iou >= .76 and rmse <= 2. and fraction >= .4):
        return None
    residual = None
    if base is not None:
        # RGB-D 保留全部内缩点的顶面和立面检验，缺深度时拒绝。
        if not len(base):
            return None
        residual = float(np.median(abs(_surface_residual(base, xyz, rotation, edge_mm / 2))))
        if not residual <= 3.:
            return None
    confidence = iou * min(1., fraction / .7) / (1. + rmse / 6.)
    return CubePoseEstimate(xyz, yaw, iou, rmse, confidence, visible_edge_fraction=fraction,
                            rotation_base_cube=rotation, surface_residual_median_mm=residual)


def _occluded_edge(contour: np.ndarray, mask: np.ndarray, unknown: np.ndarray,
                   bbox: tuple[int, int, int, int]) -> np.ndarray | None:
    """立方体投影应为凸形。只屏蔽单个明显凹口及其朝外的缺色区域，保留所有实测蓝色。"""
    if len(contour) < 4:
        return None
    hull = cv2.convexHull(contour, returnPoints=False)
    # 自接触的像素轮廓可能使凸包索引非单调，不能交给 convexityDefects。
    if np.count_nonzero(np.diff(hull[:, 0], append=hull[0, 0]) > 0) not in (1, len(hull)-1):
        return None
    defects = cv2.convexityDefects(contour, hull)
    if defects is None:
        return None
    _, _, w, h = bbox
    # OpenCV 深度以 1/256 px 表示。排除锯齿和机器人/ROI 已解释的裁边。
    deep = defects[:, 0][defects[:, 0, 3] >= 256 * max(3., .05 * min(w, h))]
    if len(deep) != 1:
        return None
    start, end, far, _ = deep[0]
    arc = contour[start:end+1] if start < end else np.concatenate((contour[start:], contour[:end+1]))
    if cv2.contourArea(arc) < .015 * cv2.contourArea(contour):
        return None  # 低照度下侧面漏色的细缝不足以判定为外来遮挡。
    x, y = contour[far, 0]
    if unknown[max(0, y-2):y+3, max(0, x-2):x+3].any():
        return None
    p, q = contour[[start, end], 0]
    dx, dy = q - p
    normal = np.array([dy, -dx], dtype=float)
    if normal @ (contour[far, 0] - p) > 0:
        normal = -normal
    normal *= max(w, h) / np.linalg.norm(normal)
    polygon = np.vstack((arc[:, 0], np.rint([q + normal, p + normal]).astype(np.int32)))
    hidden = np.zeros_like(mask)
    cv2.fillPoly(hidden, [polygon], 1)
    hidden = cv2.dilate(hidden, np.ones((7, 7), np.uint8))
    return unknown | ((hidden != 0) & (mask == 0))


def detect_blue_cube_from_rgb(rgb_bgr: np.ndarray, K: np.ndarray, dist: np.ndarray,
                              T_base_ext: np.ndarray, roi_mask: np.ndarray, blue_hsv: list,
                              table_z_mm: float, *, workspace_xy_mm: np.ndarray | None = None,
                              ignore_mask: np.ndarray | None = None,
                              cube_edge_mm: float = 40., report_partial: bool = False,
                              ) -> ExternalCubeEstimate | PartialCubeObservation | None:
    """M2.1 单帧平放蓝块。局部凹口仅在显式请求时返回独立的遮挡观测，禁止用于运动。"""
    if (rgb_bgr.shape != (*roi_mask.shape, 3) or roi_mask.ndim != 2
            or (ignore_mask is not None and ignore_mask.shape != roi_mask.shape)):
        raise ValueError("Gemini RGB, workspace and robot mask sizes disagree")
    if not np.isfinite(table_z_mm) or not (np.isfinite(cube_edge_mm) and cube_edge_mm > 0):
        raise ValueError("Invalid pick table height or cube edge")
    unknown = roi_mask == 0
    if ignore_mask is not None:
        unknown |= ignore_mask != 0
    mask = color_mask(rgb_bgr, blue_hsv, min_saturation=165)
    mask[roi_mask == 0] = 0
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    mask[unknown] = 0
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = sorted((c for c in contours if cv2.contourArea(c) >= 64), key=cv2.contourArea, reverse=True)
    if not candidates:
        return None
    near_ignore = (cv2.dilate((ignore_mask != 0).astype(np.uint8), np.ones((5, 5), np.uint8)) != 0
                   if ignore_mask is not None else None)
    origin = T_base_ext[:3, 3]
    frame_limit = np.array(roi_mask.shape[::-1]) - 1
    valid_estimates: list[tuple[ExternalCubeEstimate, float]] = []
    unattached_non_cube_areas: list[float] = []
    # 蓝色从臂遮罩边缘可能漏出细长色条。贴靠机器人遮罩的非立方体漏边允许剔除；
    # 遍历全部 >=64 px 连通域，独立于遮罩的大面积未知蓝块或多个合法方块一律按歧义拒绝。
    for contour in candidates:
        area = float(cv2.contourArea(contour))
        bbox = cv2.boundingRect(contour)
        x, y, w, h = bbox
        component = np.zeros_like(mask)
        cv2.drawContours(component, [contour], 0, 255, -1)
        touches_robot = bool(near_ignore is not None and np.any((component != 0) & near_ignore))
        pixel = np.array([[[x + (w-1)/2, y + (h-1)/2]]])
        uv = cv2.undistortPoints(pixel, K, dist)[0, 0]
        ray = T_base_ext[:3, :3] @ np.r_[uv, 1.]
        if abs(ray[2]) < 1e-8:
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        distance = (table_z_mm + cube_edge_mm/2 - origin[2]) / ray[2]
        if not (np.isfinite(distance) and distance > 0):
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        seed = origin + distance * ray
        seed[2] = table_z_mm + cube_edge_mm
        occluded = _occluded_edge(contour, mask, unknown, bbox)
        if occluded is not None and (not report_partial or len(candidates) != 1):
            return None
        ignored = unknown if occluded is None else occluded
        fit = fit_pick_patch(component, ignored, bbox, seed, None, K, dist, T_base_ext, cube_edge_mm)
        if fit is None or not _in_workspace(fit.center_xyz_base_mm[None, :2], workspace_xy_mm)[0]:
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        # 用原掩膜复核顶面和整个可见投影，防止填外轮廓掩盖大块内部缺失。
        xyz = fit.center_xyz_base_mm
        poly, top = project_cube_silhouette(xyz, fit.yaw_deg, K, dist, T_base_ext, cube_edge_mm=cube_edge_mm)
        if np.any(poly < 0.) or np.any(poly >= frame_limit):
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        face = np.zeros_like(mask)
        cv2.fillConvexPoly(face, np.rint(top).astype(np.int32), 1)
        if np.count_nonzero(face & mask) < .4 * max(1, np.count_nonzero(face)):
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        cv2.fillConvexPoly(face, np.rint(poly).astype(np.int32), 1)
        if np.count_nonzero(face & mask) < .76 * max(1, np.count_nonzero(face & ~ignored)):
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        if occluded is not None:
            # 观察缺口不能成为任意删边的理由。另按完整投影面积和周长检查支持度。
            if (fit.visible_edge_fraction < .55 or fit.iou < .85
                    or np.count_nonzero(face & mask) < .65 * np.count_nonzero(face)):
                return None
            return PartialCubeObservation(xyz, fit.yaw_deg, fit.edge_rmse_px, fit.visible_edge_fraction)
        # 锚点、当前帧各预留横纵半像素的量化误差。用局部投影最不敏感方向换算为
        # mm，交给守卫加在位移上。此余量不涵盖标定偏差、误分割或物块离桌。
        center = xyz - np.array([0., 0., cube_edge_mm/2])
        pixels = _project(center + np.array([[0., 0., 0.], [1., 0., 0.], [0., 1., 0.]]), K, dist, T_base_ext)
        scale = np.linalg.svd(pixels[1:] - pixels[0], compute_uv=False)[-1]
        if not scale > 1e-8:
            if not touches_robot:
                unattached_non_cube_areas.append(area)
            continue
        valid_estimates.append((
            ExternalCubeEstimate(xyz, fit.top_z_mm, int(area), None, fit.confidence, bbox,
                                 yaw_deg=fit.yaw_deg, shift_margin_mm=float(np.sqrt(2.) / scale)),
            area,
        ))
        if len(valid_estimates) > 1:
            return None
    if len(valid_estimates) != 1:
        return None
    chosen, chosen_area = valid_estimates[0]
    if any(other_area >= .5 * chosen_area for other_area in unattached_non_cube_areas):
        return None
    return chosen


def _eroded_top_face_z_mm(top_mask: np.ndarray, component: np.ndarray, ignored: np.ndarray,
                          depths: np.ndarray, local_K: np.ndarray, dist: np.ndarray,
                          T_base_ext: np.ndarray, workspace_xy_mm: np.ndarray | None,
                          min_z_mm: float, erode_px: int) -> float | None:
    """对反投影纯顶面多边形向内腐蚀 2–3 px 避开棱边与立面，取有效深度中值作为顶高。"""
    visible_top = ((top_mask != 0) & (component != 0) & (~ignored)).astype(np.uint8)
    first_radius = min(3, max(2, int(erode_px)))
    radii = (first_radius, 2) if first_radius > 2 else (first_radius,)
    for radius in radii:
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius + 1, 2 * radius + 1))
        core_top = cv2.erode(visible_top, kernel) != 0
        valid_top = core_top & np.isfinite(depths) & (depths > 0)
        if int(valid_top.sum()) < 12:
            continue
        cam_top = _backproject(depths, valid_top, local_K, dist)
        base_top = cam_top @ T_base_ext[:3, :3].T + T_base_ext[:3, 3]
        selected = (base_top[:, 2] >= min_z_mm) & _in_workspace(base_top[:, :2], workspace_xy_mm)
        if int(np.count_nonzero(selected)) >= 12:
            return float(np.median(base_top[selected, 2]))
    return None


def fit_cube_pose_rgbd(rgb_bgr: np.ndarray, depth_corr_mm: np.ndarray, K: np.ndarray,
                       dist: np.ndarray, T_base_ext: np.ndarray, roi_mask: np.ndarray, hsv_ranges: list, *,
                       workspace_xy_mm: np.ndarray | None = None, min_z_mm: float = 8.0,
                       erode_px: int = 3, min_saturation: int = 0, cube_edge_mm: float = 40.0,
                       ignore_mask: np.ndarray | None = None, prior_xyz_mm: np.ndarray | None = None,
                       search_radius_mm: float = 45.0, fixed_top_z_mm: float | None = None,
                       top_z_tol_mm: float = 8.0, expected_tilt_R: np.ndarray | None = None,
                       timestamp_s: float | None = None, refine_z: bool = False,
                       reference_yaw_deg: float | None = None,
                       tracking_hint: CubePoseEstimate | None = None,
                       allow_occluded_top: bool = False,
                       estimate_tilt: bool = False, post_lift: bool = False,
                       release_check: bool = False) -> CubePoseEstimate | None:
    """用校正深度定位局部区域，再用标定轮廓估计 XY 和偏航。"""
    if rgb_bgr.shape[:2] != depth_corr_mm.shape or roi_mask.shape != depth_corr_mm.shape:
        raise ValueError("RGB-D and ROI shapes disagree")
    if estimate_tilt and (not refine_z or expected_tilt_R is None):
        raise ValueError("Measured tilt requires a held-cube depth model and FK orientation prior")
    if release_check and not estimate_tilt:
        raise ValueError("Release check requires measured tilt")
    if post_lift and (not estimate_tilt or prior_xyz_mm is None or reference_yaw_deg is None):
        raise ValueError("Post-lift fit requires measured tilt, FK position and yaw")
    independent_z = allow_occluded_top and refine_z and fixed_top_z_mm is None and ignore_mask is not None
    height, width = depth_corr_mm.shape
    x0, y0, x1, y1 = 0, 0, width, height
    if prior_xyz_mm is not None:
        r = search_radius_mm
        z_margin = 15. if independent_z else 8.
        box = prior_xyz_mm + np.array(list(product((-r, r), (-r, r), (-cube_edge_mm-z_margin, z_margin))))
        pixels = _project(box, K, dist, T_base_ext)
        x0, y0 = np.maximum(np.floor(pixels.min(axis=0)).astype(int), 0)
        x1, y1 = np.minimum(np.ceil(pixels.max(axis=0)).astype(int)+1, [width, height])
        if x0 >= x1 or y0 >= y1:
            return None
    crop = np.s_[y0:y1, x0:x1]
    unknown = roi_mask[crop] == 0
    if ignore_mask is not None:
        unknown |= ignore_mask[crop] != 0
    mask = color_mask(rgb_bgr[crop], hsv_ranges, min_saturation=min_saturation)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    mask[unknown] = 0
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2*erode_px+1,)*2)
    best = None
    for contour in sorted(contours, key=cv2.contourArea, reverse=True)[:3]:
        if cv2.contourArea(contour) < 45:
            break
        x, y, w, h = cv2.boundingRect(contour)
        pad = max(23, min(45, max(w, h)//2))
        a, b = max(0, x-pad), max(0, y-pad)
        patch = np.s_[b:min(y+h+pad, mask.shape[0]), a:min(x+w+pad, mask.shape[1])]
        ignored = unknown[patch]
        component = np.zeros(mask[patch].shape, np.uint8)
        cv2.drawContours(component, [contour - (a, b)], -1, 1, cv2.FILLED)
        component[ignored] = 0
        core = cv2.erode(component, kernel) != 0
        depths = depth_corr_mm[crop][patch]
        valid = core & np.isfinite(depths) & (depths > 0)
        if valid.sum() < 22 and erode_px > 2 and expected_tilt_R is not None and ignore_mask is not None:
            # 持物竖直下降时可见蓝块带可窄至 7–8 px，7×7 腐蚀易抽空；退到 2 px（5×5）仍保留内腐蚀边距。
            core2 = cv2.erode(component, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))) != 0
            valid2 = core2 & np.isfinite(depths) & (depths > 0)
            if valid2.sum() >= 22:
                core, valid = core2, valid2
        ratio = np.count_nonzero(valid) / max(1, np.count_nonzero(core))
        if ratio < .28 or valid.sum() < 22:
            continue
        origin = np.array([x0+a, y0+b])
        local_K = K.copy()
        local_K[:2, 2] -= origin
        camera = _backproject(depths, valid, local_K, dist)
        base = camera @ T_base_ext[:3, :3].T + T_base_ext[:3, 3]
        select = (base[:, 2] >= min_z_mm) & _in_workspace(base[:, :2], workspace_xy_mm)
        if prior_xyz_mm is not None:
            select &= np.max(abs(base[:, :2] - prior_xyz_mm[:2]), axis=1) < search_radius_mm
            select &= abs(base[:, 2] - prior_xyz_mm[2] + cube_edge_mm / 2) < cube_edge_mm / 2 + 22
        base = base[select]
        if len(base) < 22:
            continue
        up = np.array([0., 0., 1.]) if expected_tilt_R is None else expected_tilt_R[:, 2]
        levels = base @ up
        measured = float(np.percentile(levels, 75.))
        upper = base[(levels >= measured-3.) & (levels <= measured+4.)]
        if len(upper) < 12:
            continue
        seed = np.percentile(upper, [5, 95], axis=0).mean(axis=0)
        top_z = seed[2] + (measured - seed @ up) / up[2]
        depth_top = float(top_z)
        check_visible_sides = False
        if fixed_top_z_mm is not None:
            if abs(top_z - fixed_top_z_mm) > top_z_tol_mm:
                if not (allow_occluded_top and ignore_mask is not None
                        and fixed_top_z_mm-cube_edge_mm < top_z < fixed_top_z_mm):
                    continue
                check_visible_sides = True
            top_z = fixed_top_z_mm
        elif independent_z and prior_xyz_mm is not None:
            # 锁定高度仅用于搜索起点。Z 由未遮挡轮廓和深度表面共同估计。
            top_z = prior_xyz_mm[2]
        elif expected_tilt_R is not None and prior_xyz_mm is not None:
            # 遮住顶面时，侧面深度仅验证高度区间，轮廓可在先验附近细调 Z。
            prior_level = prior_xyz_mm @ up
            if measured > prior_level + 9. or measured < prior_level - cube_edge_mm:
                continue
            if measured < prior_level - 4.:
                top_z = prior_xyz_mm[2]
        seed[2] = top_z
        fit = _fit_patch(component, ignored, origin, seed, K, dist, T_base_ext, cube_edge_mm,
                         expected_tilt_R, prior_xyz_mm, refine_z, reference_yaw_deg, tracking_hint, base,
                         estimate_tilt, independent_z=independent_z, post_lift=post_lift,
                         release_check=release_check)
        if fit is None:
            continue
        xyz, yaw, iou, rmse, visible, rotation, surface_median = fit
        if iou < .45 or rmse > 5. or not _in_workspace(xyz[None, :2], workspace_xy_mm)[0]:
            continue
        top_mask = None
        if expected_tilt_R is None and not independent_z:
            _, top_face = project_cube_silhouette(xyz, yaw, local_K, dist, T_base_ext,
                                                  cube_edge_mm=cube_edge_mm)
            top_mask = np.zeros_like(component)
            cv2.fillConvexPoly(top_mask, np.rint(top_face).astype(np.int32), 1)
            if not check_visible_sides:
                eroded_top_z = _eroded_top_face_z_mm(
                    top_mask, component, ignored, depths, local_K, dist, T_base_ext,
                    workspace_xy_mm, min_z_mm, erode_px)
                if eroded_top_z is not None:
                    depth_top = eroded_top_z
                    if fixed_top_z_mm is None:
                        seed_top = np.array([xyz[0], xyz[1], eroded_top_z], dtype=float)
                        if abs(eroded_top_z - xyz[2]) > .2:
                            hint_top = CubePoseEstimate(seed_top, yaw, iou, rmse, 1.0, timestamp_s,
                                                        visible, rotation, eroded_top_z, surface_median)
                            refined = _fit_patch(
                                component, ignored, origin, seed_top, K, dist, T_base_ext, cube_edge_mm,
                                expected_tilt_R, prior_xyz_mm, refine_z, reference_yaw_deg, hint_top, base,
                                estimate_tilt, independent_z=independent_z, post_lift=post_lift,
                                release_check=release_check)
                            if (refined is not None and refined[2] >= .45 and refined[3] <= 5.
                                    and _in_workspace(refined[0][None, :2], workspace_xy_mm)[0]):
                                xyz, yaw, iou, rmse, visible, rotation, surface_median = refined
                        else:
                            xyz = seed_top
        if independent_z:
            side_points = base[(base-xyz) @ rotation[:, 2] < -3.]
            if len(side_points) < 22 or surface_median > 2.5:
                continue
            side_residual = abs(_surface_residual(side_points, xyz, rotation, cube_edge_mm/2))
            if np.median(side_residual) > 2.5:
                continue
            depth_top = float(xyz[2])
        elif fixed_top_z_mm is not None and allow_occluded_top and ignore_mask is not None:
            if top_mask is None:
                _, top_face = project_cube_silhouette(xyz, yaw, local_K, dist, T_base_ext,
                                                      cube_edge_mm=cube_edge_mm)
                top_mask = np.zeros_like(component)
                cv2.fillConvexPoly(top_mask, np.rint(top_face).astype(np.int32), 1)
            occluded = np.count_nonzero(top_mask & ignored) / max(1, int(top_mask.sum()))
            if check_visible_sides and occluded < .35:
                continue
            # 顶面被盖住时，侧面深度校核锁定高度。仅在顶面可测时报告测得的 Z。
            plateau = np.count_nonzero(abs(base[:, 2] - depth_top) < 1.2) / len(base)
            if check_visible_sides or (occluded >= .35 and plateau < .28):
                residual = abs(_surface_residual(base, xyz, rotation, cube_edge_mm/2))
                if np.median(residual) > 2.5:
                    continue
                depth_top = None
        # 持物模式下夹爪与腕部相机支架在斜视下会合法遮挡 55%–75% 轮廓，按持物可见尺度归一化置信度。
        visible_ref = .45 if (expected_tilt_R is not None and ignore_mask is not None) else .7
        confidence = float(iou * min(1., ratio / .65) * min(1., visible / visible_ref) / (1. + rmse / 6.))
        estimate = CubePoseEstimate(xyz, yaw, iou, rmse, confidence, timestamp_s, visible, rotation,
                                    None if check_visible_sides else depth_top, surface_median, estimate_tilt)
        if best is None or estimate.confidence > best.confidence:
            best = estimate
        if confidence > .75 or tracking_hint is not None:
            break
    if best is None and tracking_hint is not None:
        # 跟踪角附近无解时恢复全角度搜索。
        return fit_cube_pose_rgbd(
            rgb_bgr, depth_corr_mm, K, dist, T_base_ext, roi_mask, hsv_ranges,
            workspace_xy_mm=workspace_xy_mm, min_z_mm=min_z_mm, erode_px=erode_px,
            min_saturation=min_saturation, cube_edge_mm=cube_edge_mm, ignore_mask=ignore_mask,
            prior_xyz_mm=prior_xyz_mm, search_radius_mm=search_radius_mm, fixed_top_z_mm=fixed_top_z_mm,
            top_z_tol_mm=top_z_tol_mm, expected_tilt_R=expected_tilt_R, timestamp_s=timestamp_s,
            refine_z=refine_z, reference_yaw_deg=reference_yaw_deg, allow_occluded_top=allow_occluded_top,
            estimate_tilt=estimate_tilt, post_lift=post_lift, release_check=release_check)
    return best


def fuse_static_cube_poses(estimates: list[CubePoseEstimate]) -> CubePoseEstimate | None:
    """对静止目标的 XYZ 取中值，偏航在四倍角圆周上求均值。"""
    if not estimates:
        return None
    xyz = np.median([e.center_xyz_base_mm for e in estimates], axis=0)
    angle = np.deg2rad([4 * e.yaw_deg for e in estimates])
    yaw = (np.rad2deg(np.arctan2(np.sin(angle).mean(), np.cos(angle).mean())) / 4) % 90.
    return CubePoseEstimate(xyz, float(yaw), float(np.median([e.iou for e in estimates])),
                            float(np.median([e.edge_rmse_px for e in estimates])),
                            float(np.median([e.confidence for e in estimates])),
                            estimates[-1].timestamp_s)


def detect_held_blue_cube_rgbd(rgb_bgr: np.ndarray, depth_corr_mm: np.ndarray, K: np.ndarray,
                              dist: np.ndarray, T_base_ext: np.ndarray, roi_mask: np.ndarray,
                              kin: SO101Kinematics, q_deg: np.ndarray, blue_hsv: list, *,
                              cube_edge_mm: float = 40., grasp_depth_mm: float = 18.,
                              expected_tilt_R: np.ndarray | None = None,
                              bottom_offset_tool_mm: np.ndarray | None = None,
                              max_visual_offset_mm: float = 18., ignore_mask: np.ndarray | None = None,
                              tracking_hint: CubePoseEstimate | None = None, estimate_tilt: bool = True,
                              **fit_options) -> CubePoseEstimate | None:
    """用 FK 缩小搜索区域并排除同色夹爪，拟合可见的蓝块表面。"""
    tcp = kin.forward_tcp(q_deg, kin.tcp_offset_mm)
    yaw = float(np.rad2deg(np.arctan2(tcp[1, 0], tcp[0, 0])))
    if expected_tilt_R is None:
        # tool Z 向下，tool X 为闭合轴；改用右手系、Z 向上的方块基。
        expected_tilt_R = tcp[:3, :3] @ np.diag([1., -1., -1.]) @ rotation_z(-yaw)
    if bottom_offset_tool_mm is None:
        bottom_offset_tool_mm = np.array([0., 0., cube_edge_mm-grasp_depth_mm])
    bottom = tcp[:3, 3] + tcp[:3, :3] @ bottom_offset_tool_mm
    prior = bottom + cube_edge_mm * expected_tilt_R[:, 2]
    if ignore_mask is None:
        ignore_mask = project_fk_exclusion_mask(rgb_bgr.shape, K, dist, T_base_ext, kin, q_deg,
                                                cube_edge_mm=cube_edge_mm, dilate_px=3)
    cube = fit_cube_pose_rgbd(
        rgb_bgr, depth_corr_mm, K, dist, T_base_ext, roi_mask, blue_hsv,
        cube_edge_mm=cube_edge_mm, ignore_mask=ignore_mask, prior_xyz_mm=prior,
        search_radius_mm=45., expected_tilt_R=expected_tilt_R, reference_yaw_deg=yaw,
        refine_z=True, min_saturation=165, tracking_hint=tracking_hint, estimate_tilt=estimate_tilt, **fit_options)
    if cube is None or np.linalg.norm(cube.center_xyz_base_mm - prior) > max_visual_offset_mm * 1.5 or cube.iou < .55:
        return None
    # 竖直缓降阶段腕部相机支架在 45° 斜视下可能仅留 22%–30% 蓝块轮廓边，仅在拟合质量严格达标时放行。
    if cube.visible_edge_fraction < .30 and (
            cube.visible_edge_fraction < .22 or cube.iou < .75 or cube.edge_rmse_px > 2.0):
        return None
    return cube


@lru_cache(maxsize=4)
def _full_rays(shape: tuple[int, int], K_flat: tuple, dist_flat: tuple) -> np.ndarray:
    yy, xx = np.indices(shape, dtype=np.float32)
    pixels = np.stack((xx, yy), axis=-1).reshape(-1, 1, 2)
    rays = cv2.undistortPoints(pixels, np.array(K_flat).reshape(3, 3), np.array(dist_flat))
    return np.column_stack((rays.reshape(-1, 2), np.ones(len(pixels), dtype=np.float32)))


def detect_hand_intrusion_rgbd(depth_corr_mm: np.ndarray, K: np.ndarray, dist: np.ndarray,
                               T_base_ext: np.ndarray, roi_mask: np.ndarray, workspace_xy_mm: np.ndarray,
                               green_top_z_mm: float, arm_and_cube_mask: np.ndarray, *,
                               min_height_above_green_mm: float = 22., max_height_base_mm: float = 300.,
                               min_area_px: int = 220) -> HandIntrusionReport:
    """检查工作区内的高处连通域和深度空洞，返回清场、侵入或未知。

    绿块顶上 22 mm 内的低位空间和 FK 机器人投影阴影内为盲区。
    """
    roi_full = (roi_mask != 0) & (arm_and_cube_mask == 0)
    valid_full = np.isfinite(depth_corr_mm) & (depth_corr_mm > 0)
    indices = np.flatnonzero(roi_full & valid_full)
    valid_ratio = len(indices) / max(1, np.count_nonzero(roi_full))
    rays = _full_rays(depth_corr_mm.shape, tuple(K.flat), tuple(dist.flat))
    ray = np.take(rays, indices, axis=0)
    z = np.take(depth_corr_mm, indices)
    base_z = (ray @ T_base_ext[2, :3].astype(np.float32)) * z + T_base_ext[2, 3]
    elevated = np.flatnonzero(
        (base_z >= green_top_z_mm + min_height_above_green_mm) & (base_z <= max_height_base_mm))
    xy = (ray[elevated] @ T_base_ext[:2, :3].astype(np.float32).T) * z[elevated, None] + T_base_ext[:2, 3]
    mask = np.zeros(depth_corr_mm.shape, np.uint8)
    mask.flat[indices[elevated[_in_workspace(xy, workspace_xy_mm)]]] = 255

    def largest_area(binary: np.ndarray) -> int:
        # 跳过前景边界框之外的空白像素，框内仍按原始分辨率计数。
        x, y, w, h = cv2.boundingRect(binary)
        if w == 0:
            return 0
        _, _, stats, _ = cv2.connectedComponentsWithStats(binary[y:y+h, x:x+w], connectivity=8)
        return int(stats[1:, cv2.CC_STAT_AREA].max(initial=0))

    area_px = largest_area(mask)
    invalid_px = largest_area((roi_full & ~valid_full).astype(np.uint8))
    status: HandStatus = "clear"
    if area_px >= min_area_px:
        status = "intrusion"
    elif valid_ratio < .85 or invalid_px >= min_area_px:
        status = "unknown"
    return HandIntrusionReport(status, area_px, mask, valid_ratio, invalid_px)


def verify_stacked_cubes_rgbd(frames: list[tuple[np.ndarray, np.ndarray, float]], K: np.ndarray,
                              dist: np.ndarray, T_base_ext: np.ndarray, roi_mask: np.ndarray, cfg: dict, *,
                              locked_green: CubePoseEstimate | None = None) -> StackVerificationReport:
    """从撤臂后的独立帧汇总两块的相对位置、偏航与层高。"""
    geometry, gem, stack = cfg["geometry"], cfg["gemini305"], cfg["m22_stack"]
    limits = stack["state_machine"]
    edge = stack["cube_edge_mm"]
    expected = geometry["table_z_mm"] + stack["green_expected_height_mm"]
    green_count = blue_count = 0
    paired = []
    paired_green, paired_blue = [], []
    last_stamp = float("-inf")
    common = dict(workspace_xy_mm=geometry["workspace_xy_mm"], cube_edge_mm=edge, erode_px=gem["erode_px"])
    for rgb, depth, stamp in frames:
        if not np.isfinite(stamp) or stamp <= last_stamp:
            continue
        last_stamp = stamp
        green = fit_cube_pose_rgbd(
            rgb, depth, K, dist, T_base_ext, roi_mask, gem["green_hsv"], min_z_mm=expected-edge+8.,
            min_saturation=gem["green_min_saturation"], ignore_mask=color_mask(rgb, gem["blue_hsv"]),
            timestamp_s=stamp, allow_occluded_top=True, refine_z=True,
            prior_xyz_mm=locked_green.center_xyz_base_mm if locked_green is not None else None,
            tracking_hint=locked_green, **common)
        green_ok = (green is not None and green.measured_top_z_mm is not None
                    and green.confidence >= limits["min_green_confidence"])
        green_count += int(green_ok)
        ground = green.top_z_mm if green_ok else expected
        blue = fit_cube_pose_rgbd(
            rgb, depth, K, dist, T_base_ext, roi_mask, gem["blue_hsv"],
            min_z_mm=ground+10., min_saturation=165, timestamp_s=stamp, **common)
        blue_ok = blue is not None and blue.confidence >= limits["min_blue_confidence"]
        blue_count += int(blue_ok)
        if green_ok and blue_ok:
            paired.append((*map(float, blue.center_xyz_base_mm[:2]-green.center_xyz_base_mm[:2]),
                           wrap_angle_90(blue.yaw_deg-green.yaw_deg), blue.top_z_mm-green.top_z_mm))
            paired_green.append(green)
            paired_blue.append(blue)
    counts = green_count, blue_count, len(paired)
    if not paired:
        return StackVerificationReport(False, None, None, None, None, None, *counts)
    values = np.asarray(paired)
    dx, dy, _, height = map(float, np.median(values, axis=0))
    xy = float(np.hypot(dx, dy))
    angles = np.deg2rad(4.*values[:, 2])
    yaw = wrap_angle_90(np.rad2deg(np.arctan2(np.sin(angles).mean(), np.cos(angles).mean()))/4.)
    yaw_delta = np.array([wrap_angle_90(a-yaw) for a in values[:, 2]])
    green_xy = [green.center_xyz_base_mm[:2] for green in paired_green]
    blue_xy = [blue.center_xyz_base_mm[:2] for blue in paired_blue]
    stable = (np.linalg.norm(np.ptp(values[:, :2], axis=0)) <= 2.
              and np.ptp(yaw_delta) <= 2. and np.ptp(values[:, 3]) <= 2.
              and np.linalg.norm(np.ptp(green_xy, axis=0)) <= 2.5
              and np.linalg.norm(np.ptp(blue_xy, axis=0)) <= 2.5)
    green_height = float(np.median([green.measured_top_z_mm for green in paired_green]))
    passed = (len(paired) >= max(1, (len(frames)+1)//2) and stable and xy <= limits["verify_max_xy_mm"]
              and abs(green_height-expected) <= stack["green_height_tol_mm"]
              and abs(yaw) <= limits["verify_max_yaw_deg"]
              and abs(height-edge) <= limits["verify_height_tol_mm"])
    if locked_green is not None:
        green_pose = fuse_static_cube_poses(paired_green)
        green_shift = np.linalg.norm(green_pose.center_xyz_base_mm[:2]-locked_green.center_xyz_base_mm[:2])
        green_turn = abs(wrap_angle_90(green_pose.yaw_deg-locked_green.yaw_deg))
        blue_top = float(np.median([blue.top_z_mm for blue in paired_blue]))
        passed = (passed and green_shift <= limits["verify_max_xy_mm"] and green_turn <= limits["verify_max_yaw_deg"]
                  and abs(green_height-locked_green.top_z_mm) <= stack["green_height_tol_mm"]
                  and abs(blue_top-(locked_green.top_z_mm+edge)) <= limits["verify_height_tol_mm"])
    return StackVerificationReport(bool(passed), dx, dy, xy, yaw, height, *counts)


def verify_post_lift_grasp_rgbd(
    frames: list[tuple[np.ndarray, np.ndarray, float]],
    q_deg: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    T_base_ext: np.ndarray,
    roi_mask: np.ndarray,
    kin: SO101Kinematics,
    cfg: dict,
    *,
    table_z_mm: float | None = None,
    expected_tilt_R: np.ndarray | None = None,
    bottom_offset_tool_mm: np.ndarray | None = None,
    held_roi_mask: np.ndarray | None = None,
    poll: Callable[[], None] | None = None,
) -> PostLiftVerifyReport:
    """抬升后用同步 RGB-D 复核蓝块确实已离桌并处于预期持物位置与姿态，拦截空抓、撞翻与严重斜咬。"""
    from .gemini305_rgbd import build_workspace_roi_mask

    limits = cfg["state_machine"].get("post_lift_verify") or {}
    min_valid = int(limits.get("min_valid_frames", 2))
    min_lift_mm = float(limits.get("min_lift_height_mm", 20.0))
    max_offset_mm = float(limits.get("max_offset_mm", 15.0))
    max_tilt_deg = float(limits.get("max_tilt_diff_deg", 15.0))
    min_conf = float(limits.get("min_confidence", 0.35))

    gem = cfg["gemini305"]
    workspace = np.asarray(cfg["geometry"]["workspace_xy_mm"])
    table_z = float(cfg["geometry"]["table_z_mm"] if table_z_mm is None else table_z_mm)
    edge = float(gem["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])

    q_arr = np.asarray(q_deg, dtype=float)[:5]
    tcp = kin.forward_tcp(q_arr, kin.tcp_offset_mm)
    expected_yaw = float(np.rad2deg(np.arctan2(tcp[1, 0], tcp[0, 0])))
    if expected_tilt_R is None:
        expected_tilt_R = tcp[:3, :3] @ np.diag([1., -1., -1.]) @ rotation_z(-expected_yaw)
    if bottom_offset_tool_mm is None:
        bottom_offset_tool_mm = np.array([0., 0., edge - grasp_depth])
    expected_bottom = tcp[:3, 3] + tcp[:3, :3] @ bottom_offset_tool_mm
    expected_prior = expected_bottom + edge * expected_tilt_R[:, 2]
    expected_up = expected_tilt_R[:, 2] / max(1e-9, float(np.linalg.norm(expected_tilt_R[:, 2])))

    if held_roi_mask is None:
        held_top = max(
            float(expected_prior[2]) + edge + 25.0,
            table_z + edge + float(cfg["m22_stack"]["transit_clearance_mm"]) + edge + 20.0,
        )
        held_roi_mask = build_workspace_roi_mask(
            roi_mask.shape, K, dist, T_base_ext, workspace, (table_z, held_top))

    captured = 0
    table_blue_frames = 0
    held_metrics: list[tuple[float, float, float, float, float]] = []
    last_stamp = float("-inf")
    for rgb, depth, stamp in frames:
        if poll is not None:
            poll()
        if not np.isfinite(stamp) or stamp <= last_stamp:
            continue
        last_stamp = float(stamp)
        captured += 1
        robot = project_fk_exclusion_mask(rgb.shape, K, dist, T_base_ext, kin, q_arr, dilate_px=3)
        # 1) 桌面残留蓝块检测：若桌面仍可见完整蓝块，直接判定未离桌/掉落/撞翻在桌面。
        table_blue = fit_cube_pose_rgbd(
            rgb, depth, K, dist, T_base_ext, roi_mask, gem["blue_hsv"],
            workspace_xy_mm=workspace, min_z_mm=table_z + 5.0, erode_px=gem["erode_px"],
            min_saturation=165, cube_edge_mm=edge, ignore_mask=robot,
            fixed_top_z_mm=table_z + edge, top_z_tol_mm=10.0, timestamp_s=stamp,
        )
        if table_blue is not None and table_blue.confidence >= min_conf:
            table_blue_frames += 1
        # 2) 预期持物位 3D 轮廓与倾角拟合：校验离桌高度、偏心偏移与姿态角。
        held = detect_held_blue_cube_rgbd(
            rgb, depth, K, dist, T_base_ext, held_roi_mask, kin, q_arr, gem["blue_hsv"],
            cube_edge_mm=edge, grasp_depth_mm=grasp_depth, expected_tilt_R=expected_tilt_R,
            bottom_offset_tool_mm=bottom_offset_tool_mm,
            max_visual_offset_mm=max(max_offset_mm, 18.0),
            ignore_mask=robot, estimate_tilt=True, post_lift=True, workspace_xy_mm=workspace,
            erode_px=gem["erode_px"], min_z_mm=table_z + 3.0, timestamp_s=stamp,
        )
        if held is not None and held.confidence >= min_conf:
            offset_mm = float(np.linalg.norm(held.center_xyz_base_mm - expected_prior))
            lift_height_mm = float(held.bottom_center(edge)[2] - table_z)
            meas_up = expected_up if held.rotation_base_cube is None else held.rotation_base_cube[:, 2]
            meas_up = meas_up / max(1e-9, float(np.linalg.norm(meas_up)))
            tilt_diff_deg = float(np.rad2deg(np.arccos(np.clip(float(meas_up @ expected_up), -1.0, 1.0))))
            yaw_diff_deg = abs(float(wrap_angle_90(held.yaw_deg - expected_yaw)))
            held_metrics.append((offset_mm, lift_height_mm, tilt_diff_deg, yaw_diff_deg, float(held.confidence)))

    held_valid = len(held_metrics)
    if held_valid:
        arr = np.asarray(held_metrics, dtype=float)
        med_offset = round(float(np.median(arr[:, 0])), 3)
        med_lift = round(float(np.median(arr[:, 1])), 3)
        med_tilt = round(float(np.median(arr[:, 2])), 3)
        med_yaw = round(float(np.median(arr[:, 3])), 3)
        med_conf = round(float(np.median(arr[:, 4])), 3)
    else:
        med_offset = med_lift = med_tilt = med_yaw = med_conf = None

    reasons: list[str] = []
    if table_blue_frames > 0:
        reasons.append(f"blue cube still detected on table in {table_blue_frames}/{captured} frames")
    if held_valid < min_valid:
        reasons.append(f"held cube verified in only {held_valid}/{captured} frames (need {min_valid})")
    else:
        assert med_lift is not None and med_offset is not None and med_tilt is not None and med_yaw is not None
        if med_lift < min_lift_mm:
            reasons.append(f"lift height {med_lift:.1f} mm < {min_lift_mm:g} mm")
        if med_offset > max_offset_mm:
            reasons.append(f"carried offset {med_offset:.1f} mm > {max_offset_mm:g} mm")
        if med_tilt > max_tilt_deg:
            reasons.append(f"carried tilt diff {med_tilt:.1f} deg > {max_tilt_deg:g} deg")

    return PostLiftVerifyReport(
        passed=not reasons,
        reason="ok" if not reasons else "; ".join(reasons),
        captured_frames=captured,
        held_valid_frames=held_valid,
        table_blue_frames=table_blue_frames,
        median_offset_mm=med_offset,
        median_lift_height_mm=med_lift,
        median_tilt_diff_deg=med_tilt,
        median_yaw_diff_deg=med_yaw,
        median_confidence=med_conf,
    )
