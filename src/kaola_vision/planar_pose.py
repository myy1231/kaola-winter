"""将去畸变的轮廓投影到基座水平面，估计物体中心与主轴。"""

import cv2
import numpy as np


def _canonicalize_2d_axis(
    vec_2d: np.ndarray, prev_yaw_deg: float | None = None,
) -> tuple[np.ndarray, float]:
    """选取主轴的符号，优先保持与上一帧朝向连续。"""
    vec = np.asarray(vec_2d[:2], dtype=float)
    norm = np.linalg.norm(vec)
    vec = vec / norm if norm >= 1e-12 else np.array([1.0, 0.0])
    if prev_yaw_deg is not None:
        prev = np.deg2rad(prev_yaw_deg)
        if vec @ np.array([np.cos(prev), np.sin(prev)]) < 0:
            vec = -vec
    elif vec[0] < -1e-9 or (abs(vec[0]) <= 1e-9 and vec[1] < 0):
        vec = -vec
    return vec, float(np.degrees(np.arctan2(vec[1], vec[0])))


def ray_plane_contour_pose(
    mask: np.ndarray,
    camera: dict,
    plane_z_mm: float,
    *,
    valid_mask: np.ndarray | None = None,
    min_area_px: float = 100.0,
    min_aspect: float = 1.0,
    anisotropy_threshold: float = 2.0,
    prev_yaw_deg: float | None = None,
    contour: np.ndarray | None = None,
) -> dict | None:
    """用基座系轮廓弧长加权 PCA，返回毫米坐标与主轴偏航角。"""
    work = mask > 0
    if valid_mask is not None:
        if valid_mask.shape != mask.shape[:2]:
            raise ValueError("valid_mask 分辨率必须与 mask 一致")
        work &= valid_mask > 0

    if contour is None:
        candidates, _ = cv2.findContours(work.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    else:
        candidates = (contour,)

    pts_uv = None
    aspect_val, best_area = 0.0, -1.0
    for candidate in candidates:
        uv = np.asarray(candidate, dtype=np.float64).reshape(-1, 2)
        if len(uv) < 3:
            continue
        uv_cv = uv.astype(np.float32)
        area = cv2.contourArea(uv_cv)
        if area < min_area_px or area <= best_area:
            continue
        _, (w, h), _ = cv2.minAreaRect(uv_cv)
        if min(w, h) < 1.5:
            continue
        aspect = max(w, h) / min(w, h)
        if aspect >= min_aspect:
            pts_uv, aspect_val, best_area = uv, aspect, area
    if pts_uv is None:
        return None

    K = np.asarray(camera["K"], dtype=float)
    dist = np.asarray(camera["dist"], dtype=float)
    rvec = np.asarray(camera["rvec"], dtype=float).reshape(3)
    t_mm = np.asarray(camera["t_mm"], dtype=float).reshape(3)
    xy_u = cv2.undistortPoints(pts_uv.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
    R_bc = cv2.Rodrigues(rvec)[0].T
    origin = -R_bc @ t_mm
    rays_w = np.column_stack((xy_u, np.ones(len(xy_u)))) @ R_bc.T
    rays_w = rays_w[np.abs(rays_w[:, 2]) > 1e-6]
    s = (float(plane_z_mm) - origin[2]) / rays_w[:, 2]
    forward = s > 0.0
    if np.count_nonzero(forward) < 4:
        return None
    xy_w = origin[:2] + s[forward, None] * rays_w[forward, :2]

    # 为每个点分配相邻两段弧长的一半，抵消透视造成的采样密度差异。
    seg_next = np.linalg.norm(np.roll(xy_w, -1, axis=0) - xy_w, axis=1)
    weights = 0.5 * (seg_next + np.roll(seg_next, 1))
    w_sum = weights.sum()
    w_norm = weights / w_sum if w_sum > 1e-12 else np.full(len(xy_w), 1.0 / len(xy_w))
    mean_xy = np.sum(xy_w * w_norm[:, None], axis=0)
    centered = xy_w - mean_xy
    cov = (centered * w_norm[:, None]).T @ centered
    eigvals, eigvecs = np.linalg.eigh(cov)
    major, yaw_deg = _canonicalize_2d_axis(eigvecs[:, 1], prev_yaw_deg)
    minor = np.array([-major[1], major[0]])
    anisotropy = float(max(eigvals[1], 0.0) / max(eigvals[0], 1e-12))

    proj_major, proj_minor = centered @ major, centered @ minor
    major_lo, major_hi = proj_major.min(), proj_major.max()
    minor_lo, minor_hi = proj_minor.min(), proj_minor.max()
    obb_xy = mean_xy + 0.5 * (major_lo + major_hi) * major + 0.5 * (minor_lo + minor_hi) * minor
    return {
        "center_xy_mm": obb_xy.tolist(),
        "weighted_mean_xy_mm": mean_xy.tolist(),
        "z_mm": float(plane_z_mm),
        "yaw_deg": yaw_deg,
        "anisotropy": anisotropy,
        "should_align_yaw": bool(anisotropy >= anisotropy_threshold),
        "length_mm": float(major_hi - major_lo),
        "width_mm": float(minor_hi - minor_lo),
        "aspect": float(aspect_val),
    }
