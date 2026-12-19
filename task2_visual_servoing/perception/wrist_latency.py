"""腕部时间标定。所有查询使用 t_exposure = t_vis - latency_s。"""

from __future__ import annotations

import cv2
import numpy as np
from scipy.optimize import minimize_scalar
from scipy.spatial.transform import Rotation

PATTERN_SIZE = (8, 5)
SQUARE_MM = 24.86
BOARD_THICKNESS_MM = 2.65
METHODS = ("velocity_xcorr", "projected_velocity_xcorr", "reprojection")
_BINOMIAL = np.array([1, 8, 28, 56, 70, 56, 28, 8, 1], dtype=float) / 256.0


def board_object_points(pattern_size=PATTERN_SIZE, square_mm=SQUARE_MM) -> np.ndarray:
    """生成按图像行排列的内角点 (N, 3)，棋盘平面为 Z=0，单位 mm。"""
    if len(pattern_size) != 2 or min(pattern_size) < 3 or not np.isfinite(square_mm) or square_mm <= 0:
        raise ValueError("Expected a chessboard of at least 3x3 and a positive square size")
    cols, rows = pattern_size
    x, y = np.meshgrid(np.arange(cols), np.arange(rows))
    return np.column_stack((x.ravel(), y.ravel(), np.zeros(x.size))) * square_mm


def corner_margin_px(corners, image_size) -> float:
    """到四边最近的像素距离，负值表示超出图像。"""
    points = np.asarray(corners).reshape(-1, 2)
    return float(min(points.min(), (np.asarray(image_size) - 1 - points).min()))


def detect_chessboard_corners(image, pattern_size=PATTERN_SIZE, reference_corners=None):
    """返回 (N×2 角点, 四边最小边距)，失败返回 None。"""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 and image.shape[2] == 3 else image
    if gray.ndim == 3 and gray.shape[2] == 1:
        gray = gray[..., 0]
    if gray.dtype != np.uint8:
        gray = np.clip(gray, 0, 255).astype(np.uint8)
    gray = np.ascontiguousarray(gray)
    ok, corners = cv2.findChessboardCornersSB(
        gray, pattern_size, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok or corners is None or len(corners) != np.prod(pattern_size):
        ok, corners = cv2.findChessboardCorners(
            gray, pattern_size, flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not ok or corners is None or len(corners) != np.prod(pattern_size):
            return None
        corners = cv2.cornerSubPix(gray, corners, (7, 7), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4))
    points = corners.reshape(-1, 2).astype(float)
    if reference_corners is not None:
        reference = np.asarray(reference_corners).reshape(points.shape)
        direct = np.linalg.norm(points - reference, axis=1).mean()
        reversed_order = np.linalg.norm(points[::-1] - reference, axis=1).mean()
        if reversed_order < direct:
            points = points[::-1].copy()
    return points, corner_margin_px(points, gray.shape[::-1])


def _timestamps(t):
    t = np.asarray(t, dtype=float)
    if t.ndim != 1 or not np.isfinite(t).all() or np.any(np.diff(t) <= 0):
        raise ValueError("Timestamps must be finite and strictly increasing")
    return t


def _interpolate(times, values, query):
    # 与生产 _sample_q 一样，为编码器时间差保留 1 ms 下限。
    if len(times) == 1:
        return np.broadcast_to(values[0], (*np.shape(query), values.shape[1])).copy()
    i = np.clip(np.searchsorted(times, query, side="left"), 1, len(times) - 1)
    u = np.clip((query - times[i - 1]) / np.maximum(0.001, times[i] - times[i - 1]), 0, 1)
    result = values[i - 1] + u[..., None] * (values[i] - values[i - 1])
    return np.where((query > times[-1])[..., None], values[-1], result)


def interpolate_pose(t_proprio, q_proprio, query_t):
    """分段线性插值并钳位。返回 (关节角, 查询是否在闭区间内)。"""
    times, values = _timestamps(t_proprio), np.asarray(q_proprio, dtype=float)
    query = np.asarray(query_t, dtype=float)
    if not len(times) or values.shape != (len(times), 5) or not np.isfinite(values).all():
        raise ValueError("Expected at least one finite five-axis pose")
    return _interpolate(times, values, query), (query >= times[0]) & (query <= times[-1])


def _visual_data(times, signal, valid_mask):
    times, signal = _timestamps(times), np.asarray(signal, dtype=float)
    if signal.ndim < 2 or len(signal) != len(times):
        raise ValueError("Expected one vector of visual features per timestamp")
    flat = signal.reshape(len(times), int(np.prod(signal.shape[1:])))
    valid = np.isfinite(flat).all(axis=1)
    if valid_mask is not None:
        mask = np.asarray(valid_mask, dtype=bool)
        if mask.shape != times.shape:
            raise ValueError("valid_mask must match t_vis")
        valid &= mask
    return times, flat, valid


def _velocity_grid(grid, times, values, dt, *, magnitude):
    samples = np.column_stack([np.interp(grid, times, column) for column in values.T])
    velocity = np.gradient(samples, dt, axis=0)
    if magnitude:
        velocity = np.linalg.norm(velocity, axis=1)[:, None]
    half = len(_BINOMIAL) // 2
    out_len = len(velocity) - 2 * half
    return sum(weight * velocity[index:index + out_len]
               for index, weight in enumerate(_BINOMIAL))


def _solve_xcorr(t_ref, ref, t_vis, vis, *, max_lag_s, dt_grid_s, min_r, valid_mask, magnitude):
    if not (0 < dt_grid_s <= max_lag_s < np.inf and 0 < min_r <= 1):
        raise ValueError("Invalid cross-correlation search parameters")
    t_ref = _timestamps(t_ref)
    ref = np.asarray(ref, dtype=float)
    t_vis, vis, valid = _visual_data(t_vis, vis, valid_mask)
    tv, values = t_vis[valid], vis[valid]
    overlap = max(0., min(t_ref[-1], tv[-1]) - max(t_ref[0], tv[0])) if len(t_ref) and len(tv) else 0.
    max_gap = float(np.diff(np.r_[t_vis[0], tv, t_vis[-1]]).max()) if len(t_vis) else None
    result = {"status": "INCONCLUSIVE", "latency_s": None, "latency_ms": None, "r": None,
              "second_peak_r": None, "peak_margin": None, "lag_ms": [], "corr": [],
              "valid_frames": len(tv), "valid_ratio": float(valid.mean()) if len(valid) else 0.,
              "max_gap_s": max_gap, "overlap_s": float(overlap)}
    if len(tv) < 10 or overlap < 1.5:
        return {**result, "reason": "有效角点少于 10 帧或重叠不足 1.5 s"}
    if ref.ndim != 2 or len(ref) != len(t_ref) or not np.isfinite(ref).all():
        raise ValueError("Reference trajectory must contain finite vectors")
    if not magnitude and ref.shape[1] != vis.shape[1]:
        raise ValueError("Projected and measured corner dimensions disagree")
    t0, t1 = max(t_ref[0], tv[0]), min(t_ref[-1], tv[-1])
    grid = np.arange(0., t1 - t0, dt_grid_s) + t0
    half = len(_BINOMIAL) // 2
    pad = max(half, int(round(0.05 / dt_grid_s)))
    shifts = int(np.floor(max_lag_s / dt_grid_s + 1e-9))
    if len(grid) - 2 * pad <= shifts + 2:
        return {**result, "reason": "平滑和裁边后重叠不足"}
    sl = slice(pad - half, len(grid) - pad - half)
    reference_speed, visual_speed = (
        _velocity_grid(grid, t, v, dt_grid_s, magnitude=magnitude)[sl]
        for t, v in ((t_ref, ref), (tv, values)))
    a = reference_speed - reference_speed.mean(axis=0)
    b = visual_speed - visual_speed.mean(axis=0)
    lags = np.arange(-shifts, shifts + 1)
    corr = np.full(len(lags), np.nan)
    for j, shift in enumerate(lags):
        aa = a[max(0, -shift):len(a) - max(0, shift)]
        bb = b[max(0, shift):len(b) - max(0, -shift)]
        denominator = np.sqrt(np.sum(aa ** 2) * np.sum(bb ** 2))
        if denominator > 1e-12:
            corr[j] = np.clip(np.sum(aa * bb) / denominator, -1, 1)
    result.update(lag_ms=lags * dt_grid_s * 1000, corr=corr, grid_t_s=grid[pad:-pad],
                  reference_speed=np.linalg.norm(reference_speed, axis=1),
                  visual_speed=np.linalg.norm(visual_speed, axis=1))
    if not np.isfinite(corr).any():
        return {**result, "reason": "速度信号没有可辨识的变化"}
    peak = int(np.nanargmax(corr))
    r = float(corr[peak])
    near_edge = peak <= 1 or peak >= len(corr) - 2
    fraction = 0.
    if 0 < peak < len(corr) - 1:
        left, center, right = corr[peak - 1:peak + 2]
        curvature = left - 2 * center + right
        if curvature < -1e-12:
            fraction = float(np.clip(0.5 * (left - right) / curvature, -.5, .5))
    latency = float((lags[peak] + fraction) * dt_grid_s)
    distant = corr[abs(lags - lags[peak]) * dt_grid_s >= 0.15 - 1e-12]
    second = float(np.nanmax(distant)) if np.isfinite(distant).any() else None
    margin = r - second if second is not None else None
    result.update(latency_s=latency, latency_ms=1000 * latency, r=r, second_peak_r=second, peak_margin=margin)
    if r < min_r:
        return {**result, "reason": f"相关峰 r={r:.3f} 低于 {min_r:.2f}"}
    warnings = []
    if near_edge or not -.005 <= latency <= .25:
        warnings.append("峰值靠近搜索边界或超出预期延迟范围")
    if margin is not None and margin < .05:
        warnings.append("存在相近的次峰，激励可能混叠")
    if result["valid_ratio"] < .7 or max_gap > .15:
        warnings.append("有效帧占比偏低或角点断帧超过 150 ms")
    return {**result, "status": "WARN" if warnings else "OK", "reason": "。".join(warnings) or "相关峰通过"}


def solve_velocity_xcorr(t_proprio, q_proprio, t_vis, vis_signal, *,
                         max_lag_s=.35, dt_grid_s=.005, min_r=.60, valid_mask=None):
    """比较关节速度和视觉角点速度的模长。视觉晚到时，峰值滞后为正。"""
    return _solve_xcorr(t_proprio, q_proprio, t_vis, vis_signal, max_lag_s=max_lag_s,
                        dt_grid_s=dt_grid_s, min_r=min_r, valid_mask=valid_mask, magnitude=True)


def _point_rmse(residual):
    return float(np.sqrt(np.mean(np.sum(residual ** 2, axis=-1))))


def estimate_static_board_pose(kin, q_samples, corners_samples, obj_points):
    """融合静止帧的 base←board 及静态重投影、位置和角度离散度。"""
    obj = np.ascontiguousarray(obj_points, dtype=float)
    poses, residuals = [], []
    for q, points in zip(q_samples, corners_samples, strict=True):
        points = np.ascontiguousarray(points, dtype=float).reshape(-1, 2)
        if not np.isfinite(points).all():
            continue
        try:
            ok, rvec, tvec = cv2.solvePnP(obj, points, kin.K, kin.dist, flags=cv2.SOLVEPNP_ITERATIVE)
        except cv2.error:
            continue
        if not ok:
            continue
        camera_board = np.eye(4)
        camera_board[:3, :3] = cv2.Rodrigues(rvec)[0]
        camera_board[:3, 3] = tvec.ravel()
        if np.min(obj @ camera_board[2, :3] + tvec[2, 0]) <= 0:
            continue
        pixels = cv2.projectPoints(obj, rvec, tvec, kin.K, kin.dist)[0].reshape(-1, 2)
        poses.append(kin.forward_camera(q) @ camera_board)
        residuals.append(pixels - points)
    if not poses:
        raise ValueError("没有可用于棋盘格 PnP 的静止帧")
    poses = np.asarray(poses)
    u, _, vh = np.linalg.svd(poses[:, :3, :3].mean(axis=0))
    transform = np.eye(4)
    transform[:3, :3] = u @ np.diag([1., 1., np.linalg.det(u @ vh)]) @ vh
    transform[:3, 3] = poses[:, :3, 3].mean(axis=0)
    shifts = np.linalg.norm(poses[:, :3, 3] - transform[:3, 3], axis=1)
    angles = Rotation.from_matrix(transform[:3, :3].T @ poses[:, :3, :3]).magnitude()
    return {"T_base_board": transform, "board_center_base_mm": transform[:3, :3] @ obj.mean(axis=0) + transform[:3, 3],
            "static_frames": len(poses), "reproj_rmse_px": _point_rmse(np.asarray(residuals)),
            "translation_std_mm": float(np.sqrt(np.mean(shifts ** 2))), "translation_max_mm": float(shifts.max()),
            "rotation_std_deg": float(np.rad2deg(np.sqrt(np.mean(angles ** 2))))}


def _project(camera, kin, base_points):
    cam_points = (base_points - camera[:3, 3]) @ camera[:3, :3]
    pixels = cv2.projectPoints(cam_points, np.zeros(3), np.zeros(3), kin.K, kin.dist)[0].reshape(-1, 2)
    return pixels, bool(np.all(cam_points[:, 2] > 0) and np.isfinite(pixels).all())


def _base_points(transform, points):
    return np.asarray(points) @ transform[:3, :3].T + transform[:3, 3]


def project_board_corners(kin, q_deg, T_base_board, obj_points):
    """从固定棋盘格三维点得到腕部畸变像素及正深度标志。"""
    return _project(kin.forward_camera(q_deg), kin, _base_points(T_base_board, obj_points))


def solve_projected_velocity_xcorr(kin, t_proprio, q_proprio, t_vis, vis_corners, T_base_board,
                                   obj_points, *, max_lag_s=.35, dt_grid_s=.005, min_r=.60, valid_mask=None):
    """保留像素速度方向，对角点速度矩阵执行归一化互相关。"""
    predicted = []
    for q in q_proprio:
        corners, in_front = project_board_corners(kin, q, T_base_board, obj_points)
        if not in_front:
            return {"status": "INCONCLUSIVE", "reason": "编码器轨迹中棋盘格投影无效",
                    "latency_s": None, "latency_ms": None, "r": None}
        predicted.append(corners.ravel())
    return _solve_xcorr(t_proprio, predicted, t_vis, vis_corners, max_lag_s=max_lag_s,
                        dt_grid_s=dt_grid_s, min_r=min_r, valid_mask=valid_mask, magnitude=False)


def evaluate_static_stability(kin, t_proprio, q_proprio, t_vis, vis_corners, T_base_board, obj_points,
                              latency_s, *, push_speed_limit_mm_s=25., max_dt_s=.15, valid_mask=None):
    """用棋盘平面回投固定目标，评估补偿后的基座系位置抖动和伪速度。"""
    tv, visual, valid = _visual_data(t_vis, vis_corners, valid_mask)
    q, supported = interpolate_pose(t_proprio, q_proprio, tv[valid] - latency_s)
    points = _base_points(T_base_board, obj_points)
    target, normal = points.mean(axis=0), T_base_board[:3, 2]
    centers, residuals, stamps = [], [], []
    for pose, obs, stamp in zip(q[supported], visual[valid][supported], tv[valid][supported], strict=True):
        obs = obs.reshape(-1, 2)
        camera = kin.forward_camera(pose)
        predicted, in_front = _project(camera, kin, points)
        if not in_front:
            continue
        xy = cv2.undistortPointsIter(obs.reshape(-1, 1, 2), kin.K, kin.dist, None, None,
                                    (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-10)).reshape(-1, 2)
        rays = np.column_stack((xy, np.ones(len(xy)))) @ camera[:3, :3].T
        denominator = rays @ normal
        if np.any(np.abs(denominator) <= 1e-7):
            continue
        scale = ((target - camera[:3, 3]) @ normal) / denominator
        if np.any(scale <= 0) or not np.isfinite(scale).all():
            continue
        centers.append(camera[:2, 3] + (rays[:, :2] * scale[:, None]).mean(axis=0))
        residuals.append(predicted - obs)
        stamps.append(stamp)
    centers = np.asarray(centers).reshape(-1, 2)
    stamps = np.asarray(stamps)
    dt = np.diff(stamps)
    neighbors = (dt > 0) & (dt <= max_dt_s)
    speed = np.linalg.norm(np.diff(centers, axis=0)[neighbors], axis=1) / dt[neighbors]
    offset = np.linalg.norm(centers - target[:2], axis=1)
    exceed = int(np.count_nonzero(speed > push_speed_limit_mm_s))
    return {"latency_s": latency_s, "frames": len(centers), "t_vis": stamps, "center_xy_mm": centers,
            "xy_offset_mm": offset, "speed_t_vis": stamps[1:][neighbors], "speed_mm_s": speed,
            "xy_std_mm": float(np.linalg.norm(centers.std(axis=0))) if len(offset) else None,
            "xy_p95_mm": float(np.percentile(offset, 95)) if len(offset) else None,
            "xy_max_mm": float(offset.max()) if len(offset) else None,
            "speed_median_mm_s": float(np.median(speed)) if len(speed) else None,
            "speed_p95_mm_s": float(np.percentile(speed, 95)) if len(speed) else None,
            "speed_max_mm_s": float(speed.max()) if len(speed) else None,
            "exceed_25_count": exceed, "exceed_25_ratio": exceed / len(speed) if len(speed) else None,
            "reproj_rmse_px": _point_rmse(np.asarray(residuals)) if residuals else None}


def solve_reprojection_latency(kin, t_proprio, q_proprio, t_vis, vis_corners, T_base_board, obj_points,
                               *, min_lag_s=-.10, max_lag_s=.35, valid_mask=None):
    """固定所有候选延迟的评估帧，5 ms 粗扫后在最佳邻域细化。"""
    if not -np.inf < min_lag_s < max_lag_s < np.inf:
        raise ValueError("Invalid reprojection lag interval")
    tq = _timestamps(t_proprio)
    tv, visual, valid = _visual_data(t_vis, vis_corners, valid_mask)
    valid &= (tv - max_lag_s >= tq[0]) & (tv - min_lag_s <= tq[-1]) if len(tq) else False
    tv, observed = tv[valid], visual[valid].reshape(-1, len(obj_points), 2)
    result = {"status": "INCONCLUSIVE", "latency_s": None, "latency_ms": None,
              "reproj_rmse_px": None, "lag_ms": [], "rmse_px": [], "frames": len(tv)}
    if len(tv) < 10 or tv[-1] - tv[0] < 1.5:
        return {**result, "reason": "共同支持区间需至少 10 帧和 1.5 s"}
    q = np.asarray(q_proprio, dtype=float)
    if np.max(np.ptp(q, axis=0)) < .1:
        return {**result, "reason": "编码器轨迹无足够运动"}
    points = _base_points(T_base_board, obj_points)

    def _eval_subset(lag, t_sub, obs_sub):
        poses = _interpolate(tq, q, t_sub - lag)
        total = 0.
        for pose, obs in zip(poses, obs_sub, strict=True):
            uv, in_front = _project(kin.forward_camera(pose), kin, points)
            if not in_front:
                return np.inf
            total += np.sum((uv - obs) ** 2)
        return float(np.sqrt(total / (len(t_sub) * len(points))))

    def objective(lag):
        return _eval_subset(lag, tv, observed)

    # 粗扫按 10 ms 步进并对长序列均匀抽样提速，随后在最优邻域用全部有效帧精确寻优。
    coarse_idx = np.linspace(0, len(tv) - 1, min(len(tv), 70), dtype=int)
    tv_coarse, obs_coarse = tv[coarse_idx], observed[coarse_idx]
    lags = np.r_[np.arange(min_lag_s, max_lag_s - 1e-10, .010), max_lag_s]
    curve = np.array([_eval_subset(lag, tv_coarse, obs_coarse) for lag in lags])
    result.update(lag_ms=1000 * lags, rmse_px=curve)
    if not np.isfinite(curve).any() or np.ptp(curve[np.isfinite(curve)]) < 1e-6:
        return {**result, "reason": "重投影曲线没有可辨识的最小值"}
    index = int(np.argmin(curve))
    lo = lags[max(0, index - 2)]
    hi = lags[min(index + 2, len(lags) - 1)]
    best_lag = float(lags[index])
    best_rmse = objective(best_lag)
    fit = minimize_scalar(objective, bounds=(lo, hi), method="bounded", options={"xatol": 1e-5})
    if fit.success and fit.fun < best_rmse:
        best_lag, best_rmse = float(fit.x), float(fit.fun)
    warn = index in (0, len(lags) - 1) or not -.005 <= best_lag <= .25
    return {**result, "status": "WARN" if warn else "OK", "latency_s": float(best_lag),
            "latency_ms": float(1000 * best_lag), "reproj_rmse_px": float(best_rmse),
            "reason": "最小值靠近搜索边界或超出预期延迟范围" if warn else "重投影最小值通过"}


def _proprio_speed_deg_s(t_proprio: np.ndarray, q_proprio: np.ndarray) -> np.ndarray:
    """估算编码器采样时刻的五轴关节角速度模长（deg/s）。"""
    tq = _timestamps(t_proprio)
    q = np.asarray(q_proprio, dtype=float)
    if len(tq) < 2:
        return np.zeros(len(tq), dtype=float)
    dq = np.gradient(q, tq, axis=0)
    return np.linalg.norm(dq, axis=1)


def _select_static_and_motion_masks(
    t_proprio: np.ndarray,
    q_proprio: np.ndarray,
    t_vis: np.ndarray,
    valid: np.ndarray,
    *,
    segment_tags: np.ndarray | list[str] | tuple[str, ...] | None = None,
    static_speed_thresh_deg_s: float = 1.5,
    guard_s: float = 0.20,
) -> tuple[np.ndarray, np.ndarray, np.ndarray | None, np.ndarray | None]:
    """区分静止帧与动态帧；静止帧避开运动过渡区以防延迟串扰。"""
    tq = _timestamps(t_proprio)
    tv = _timestamps(t_vis)
    speed_q = _proprio_speed_deg_s(tq, q_proprio)
    speed_vis = np.interp(tv, tq, speed_q)
    in_range = (tv >= tq[0]) & (tv <= tq[-1])
    base_valid = valid & in_range

    start_mask = None
    end_mask = None
    if segment_tags is not None and len(segment_tags) == len(tv):
        tags = np.asarray([str(x) for x in segment_tags])
        moving_tags = (tags != "static_start") & (tags != "static_end") & (tags != "pause")
        moving_t = tv[moving_tags]
        if len(moving_t):
            far_from_motion = np.min(np.abs(tv[:, None] - moving_t[None, :]), axis=1) >= guard_s
        else:
            far_from_motion = np.ones(len(tv), dtype=bool)
        start_mask = base_valid & (tags == "static_start") & far_from_motion & (speed_vis <= static_speed_thresh_deg_s * 2.0)
        end_mask = base_valid & (tags == "static_end") & far_from_motion & (speed_vis <= static_speed_thresh_deg_s * 2.0)
        # 若静止段较短导致避让后不足 2 帧，放宽避让半径但仍以低速约束保护。
        if int(start_mask.sum()) < 2:
            start_mask = base_valid & (tags == "static_start") & (speed_vis <= static_speed_thresh_deg_s * 2.0)
        if int(end_mask.sum()) < 2:
            end_mask = base_valid & (tags == "static_end") & (speed_vis <= static_speed_thresh_deg_s * 2.0)
        static_mask = start_mask | end_mask
        motion_mask = base_valid & moving_tags
        if int(static_mask.sum()) >= 3 and int(motion_mask.sum()) >= 10:
            return static_mask, motion_mask, start_mask, end_mask

    moving = speed_vis > static_speed_thresh_deg_s
    if np.any(moving):
        moving_t = tv[moving]
        far_from_motion = np.min(np.abs(tv[:, None] - moving_t[None, :]), axis=1) >= guard_s
        static_mask = base_valid & (~moving) & far_from_motion
        if int(static_mask.sum()) < 3:
            static_mask = base_valid & (~moving)
    else:
        static_mask = base_valid.copy()
    if int(static_mask.sum()) < 3 and int(base_valid.sum()) >= 3:
        # 兜底取角速度最小的若干帧（仅用于极短合成样本）。
        valid_idx = np.flatnonzero(base_valid)
        order = valid_idx[np.argsort(speed_vis[valid_idx])[: max(3, min(8, len(valid_idx) // 5))]]
        static_mask = np.zeros(len(tv), dtype=bool)
        static_mask[order] = True
    motion_mask = base_valid & moving
    if int(motion_mask.sum()) < 10:
        motion_mask = base_valid.copy()
    return static_mask, motion_mask, start_mask, end_mask


def analyze_trial(
    kin,
    t_proprio: np.ndarray,
    q_proprio: np.ndarray,
    t_vis: np.ndarray,
    vis_corners: np.ndarray,
    obj_points: np.ndarray,
    *,
    current_latency_s: float = 0.025,
    max_lag_s: float = 0.35,
    dt_grid_s: float = 0.005,
    min_r: float = 0.60,
    valid_mask: np.ndarray | None = None,
    segment_tags: np.ndarray | list[str] | tuple[str, ...] | None = None,
    static_speed_thresh_deg_s: float = 1.5,
    push_speed_limit_mm_s: float = 25.0,
    max_dt_s: float = 0.15,
    trial_name: str = "trial",
) -> dict:
    """完整分析单轮往复采集：静态板位姿、三路延迟估计、子段诊断与静物稳定性对比。"""
    tq = _timestamps(t_proprio)
    q = np.asarray(q_proprio, dtype=float)
    tv, visual_flat, valid = _visual_data(t_vis, vis_corners, valid_mask)
    corners = visual_flat.reshape(len(tv), len(obj_points), 2)

    static_mask, motion_mask, start_mask, end_mask = _select_static_and_motion_masks(
        tq, q, tv, valid, segment_tags=segment_tags, static_speed_thresh_deg_s=static_speed_thresh_deg_s,
    )
    q_static, _ = interpolate_pose(tq, q, tv[static_mask])
    static_pose = estimate_static_board_pose(kin, q_static, corners[static_mask], obj_points)
    T_base_board = static_pose["T_base_board"]

    # 若首尾均有静止段，额外检验全程棋盘格是否发生移动或滑动。
    start_end_drift_mm = None
    start_end_rot_deg = None
    if start_mask is not None and end_mask is not None and int(start_mask.sum()) >= 2 and int(end_mask.sum()) >= 2:
        q_start, _ = interpolate_pose(tq, q, tv[start_mask])
        q_end, _ = interpolate_pose(tq, q, tv[end_mask])
        p_start = estimate_static_board_pose(kin, q_start, corners[start_mask], obj_points)
        p_end = estimate_static_board_pose(kin, q_end, corners[end_mask], obj_points)
        start_end_drift_mm = float(np.linalg.norm(p_end["board_center_base_mm"] - p_start["board_center_base_mm"]))
        rel_r = p_start["T_base_board"][:3, :3].T @ p_end["T_base_board"][:3, :3]
        start_end_rot_deg = float(np.rad2deg(Rotation.from_matrix(rel_r).magnitude()))
    static_pose["start_end_drift_mm"] = start_end_drift_mm
    static_pose["start_end_rot_deg"] = start_end_rot_deg

    vel_res = solve_velocity_xcorr(
        tq, q, tv, corners, max_lag_s=max_lag_s, dt_grid_s=dt_grid_s, min_r=min_r, valid_mask=valid,
    )
    proj_res = solve_projected_velocity_xcorr(
        kin, tq, q, tv, corners, T_base_board, obj_points,
        max_lag_s=max_lag_s, dt_grid_s=dt_grid_s, min_r=min_r, valid_mask=valid,
    )
    reproj_res = solve_reprojection_latency(
        kin, tq, q, tv, corners, T_base_board, obj_points,
        min_lag_s=-min(0.10, max_lag_s), max_lag_s=max_lag_s, valid_mask=valid,
    )

    # 分段诊断：当 combo 模式包含多个独立运动轴段时，分别评估各段延迟。
    segments: dict[str, dict] = {}
    if segment_tags is not None and len(segment_tags) == len(tv):
        tags = np.asarray([str(x) for x in segment_tags])
        unique_motion_tags = [
            tag for tag in dict.fromkeys(tags.tolist())
            if tag not in ("static_start", "static_end", "pause")
        ]
        if len(unique_motion_tags) >= 2:
            for tag in unique_motion_tags:
                seg_idx = np.flatnonzero(tags == tag)
                if len(seg_idx) < 12:
                    continue
                # 尾部外扩至多 0.35 s 以完整保留视觉延迟响应，但不侵入其他运动子段。
                other_motion = (tags != tag) & (tags != "static_start") & (tags != "static_end") & (tags != "pause")
                after_other = np.flatnonzero(other_motion & (np.arange(len(tv)) > seg_idx[-1]))
                before_other = np.flatnonzero(other_motion & (np.arange(len(tv)) < seg_idx[0]))
                t_lo = float(tv[seg_idx[0]]) - 0.15
                if len(before_other):
                    t_lo = max(t_lo, float(tv[before_other[-1]]) + 0.05)
                t_hi = float(tv[seg_idx[-1]]) + 0.35
                if len(after_other):
                    t_hi = min(t_hi, float(tv[after_other[0]]) - 0.02)
                if t_hi - t_lo < 1.8:
                    continue
                q_sel = (tq >= t_lo - max_lag_s) & (tq <= t_hi + max_lag_s)
                v_sel = (tv >= t_lo) & (tv <= t_hi)
                if int(q_sel.sum()) < 10 or int((v_sel & valid).sum()) < 10:
                    continue
                seg_vel = solve_velocity_xcorr(
                    tq[q_sel], q[q_sel], tv[v_sel], corners[v_sel],
                    max_lag_s=min(max_lag_s, 0.25), dt_grid_s=dt_grid_s, min_r=min_r, valid_mask=valid[v_sel],
                )
                seg_proj = solve_projected_velocity_xcorr(
                    kin, tq[q_sel], q[q_sel], tv[v_sel], corners[v_sel], T_base_board, obj_points,
                    max_lag_s=min(max_lag_s, 0.25), dt_grid_s=dt_grid_s, min_r=min_r, valid_mask=valid[v_sel],
                )
                segments[tag] = {
                    "velocity_xcorr": seg_vel,
                    "projected_velocity_xcorr": seg_proj,
                    "frames": int((v_sel & valid).sum()),
                    "duration_s": float(tv[seg_idx[-1]] - tv[seg_idx[0]]),
                }

    # 静止目标定位稳定性对比（聚焦动态运动帧，并限定共同支持区间保证各延迟对比帧集一致）。
    eval_lags: dict[str, float] = {
        "zero": 0.0,
        "current": float(current_latency_s),
    }
    for name, res in (
        ("velocity_xcorr", vel_res),
        ("projected_velocity_xcorr", proj_res),
        ("reprojection", reproj_res),
    ):
        if res.get("status") != "INCONCLUSIVE" and res.get("latency_s") is not None:
            eval_lags[name] = float(res["latency_s"])

    common_motion = (
        motion_mask
        & (tv - max(eval_lags.values()) >= tq[0])
        & (tv - min(eval_lags.values()) <= tq[-1])
    )
    eval_mask = common_motion if int(common_motion.sum()) >= 5 else motion_mask
    stability = {
        label: evaluate_static_stability(
            kin, tq, q, tv, corners, T_base_board, obj_points, lag_s,
            push_speed_limit_mm_s=push_speed_limit_mm_s, max_dt_s=max_dt_s, valid_mask=eval_mask,
        )
        for label, lag_s in eval_lags.items()
    }

    dt_vis = np.diff(tv)
    dt_q = np.diff(tq)
    return {
        "trial": trial_name,
        "duration_s": float(tv[-1] - tv[0]) if len(tv) >= 2 else 0.0,
        "proprio_samples": int(len(tq)),
        "proprio_hz": float(1.0 / np.median(dt_q)) if len(dt_q) else 0.0,
        "vis_frames": int(len(tv)),
        "vis_valid_frames": int(valid.sum()),
        "vis_valid_ratio": float(valid.mean()) if len(valid) else 0.0,
        "vis_fps": float(1.0 / np.median(dt_vis)) if len(dt_vis) else 0.0,
        "motion_frames_evaluated": int(motion_mask.sum()),
        "static_board_pose": static_pose,
        "methods": {
            "velocity_xcorr": vel_res,
            "projected_velocity_xcorr": proj_res,
            "reprojection": reproj_res,
        },
        "segments": segments,
        "stability": stability,
    }


def summarize_trials(
    trial_results: list[dict],
    *,
    current_latency_s: float = 0.025,
    min_trials: int = 3,
    good_r: float = 0.80,
    max_std_ms: float = 10.0,
    max_method_spread_ms: float = 15.0,
    max_board_drift_mm: float = 3.0,
) -> dict:
    """汇总多轮标定结果，输出各方法统计、跨方法一致度、静物稳定性改善与验收结论。"""
    method_stats: dict[str, dict] = {}
    for name in METHODS:
        vals_ms: list[float] = []
        r_vals: list[float] = []
        statuses: list[str] = []
        for trial in trial_results:
            entry = trial.get("methods", {}).get(name, {})
            status = entry.get("status", "INCONCLUSIVE")
            statuses.append(status)
            if status != "INCONCLUSIVE" and entry.get("latency_ms") is not None:
                vals_ms.append(float(entry["latency_ms"]))
                if entry.get("r") is not None:
                    r_vals.append(float(entry["r"]))
        arr = np.asarray(vals_ms, dtype=float)
        stat: dict = {
            "n_valid": int(len(arr)),
            "n_total": int(len(trial_results)),
            "statuses": statuses,
            "values_ms": [round(v, 3) for v in vals_ms],
            "median_ms": float(np.median(arr)) if len(arr) else None,
            "mean_ms": float(np.mean(arr)) if len(arr) else None,
            "std_ms": float(np.std(arr, ddof=1)) if len(arr) >= 2 else (0.0 if len(arr) == 1 else None),
            "min_ms": float(np.min(arr)) if len(arr) else None,
            "max_ms": float(np.max(arr)) if len(arr) else None,
            "range_ms": float(np.ptp(arr)) if len(arr) else None,
        }
        if r_vals:
            r_arr = np.asarray(r_vals, dtype=float)
            stat.update(
                r_values=[round(v, 4) for v in r_vals],
                r_min=float(np.min(r_arr)),
                r_median=float(np.median(r_arr)),
                r_mean=float(np.mean(r_arr)),
            )
        method_stats[name] = stat

    primary = method_stats["velocity_xcorr"]
    medians_ms = [
        method_stats[m]["median_ms"]
        for m in METHODS
        if method_stats[m]["median_ms"] is not None
    ]
    cross_method_spread_ms = float(np.ptp(medians_ms)) if len(medians_ms) >= 2 else None

    recommended_ms = primary["median_ms"]
    recommended_source = "velocity_xcorr"
    if recommended_ms is None:
        for fallback in ("projected_velocity_xcorr", "reprojection"):
            if method_stats[fallback]["median_ms"] is not None:
                recommended_ms = method_stats[fallback]["median_ms"]
                recommended_source = fallback
                break

    # 汇总补偿前（current_latency_s）与补偿后（velocity_xcorr，缺失时回退其他有效方法）静物定位指标。
    def _agg_stability(key: str) -> dict:
        keys = ("xy_std_mm", "xy_p95_mm", "xy_max_mm", "speed_median_mm_s", "speed_p95_mm_s",
                "speed_max_mm_s", "reproj_rmse_px")
        out: dict = {}
        for metric in keys:
            samples = [
                float(t["stability"][key][metric])
                for t in trial_results
                if key in t.get("stability", {}) and t["stability"][key].get(metric) is not None
            ]
            out[metric] = float(np.median(samples)) if samples else None
        exceed_counts = [
            int(t["stability"][key]["exceed_25_count"])
            for t in trial_results
            if key in t.get("stability", {}) and t["stability"][key].get("exceed_25_count") is not None
        ]
        out["total_exceed_25_count"] = int(sum(exceed_counts)) if exceed_counts else None
        return out

    stability_comparison = {
        "zero": _agg_stability("zero"),
        "current": _agg_stability("current"),
        "calibrated": _agg_stability(recommended_source),
    }

    drifts = [
        float(t["static_board_pose"]["start_end_drift_mm"])
        for t in trial_results
        if t.get("static_board_pose", {}).get("start_end_drift_mm") is not None
    ]
    max_drift = float(max(drifts)) if drifts else None

    fail_reasons: list[str] = []
    warn_reasons: list[str] = []
    if primary["n_valid"] < 1:
        fail_reasons.append("主方法 velocity_xcorr 没有有效标定轮次")
    if max_drift is not None and max_drift > max_board_drift_mm:
        fail_reasons.append(f"棋盘格起止静止位姿漂移 {max_drift:.2f} mm > {max_board_drift_mm:g} mm，标定板可能发生滑动")
    if primary["n_valid"] < min_trials:
        warn_reasons.append(f"有效轮次 {primary['n_valid']} 少于建议最小值 {min_trials}")
    if primary.get("r_min") is not None and primary["r_min"] < good_r:
        warn_reasons.append(f"主方法最低相关系数 r={primary['r_min']:.3f} < {good_r:.2f}")
    if primary["std_ms"] is not None and primary["std_ms"] > max_std_ms:
        warn_reasons.append(f"跨轮延迟标准差 {primary['std_ms']:.2f} ms > {max_std_ms:g} ms")
    if cross_method_spread_ms is not None and cross_method_spread_ms > max_method_spread_ms:
        warn_reasons.append(f"三路方法跨方法极差 {cross_method_spread_ms:.2f} ms > {max_method_spread_ms:g} ms")
    if any(s == "WARN" for s in primary["statuses"]):
        warn_reasons.append("存在带 WARN 标记的单轮结果，请核查次峰、断帧或边界告警")

    if fail_reasons:
        status = "FAIL"
    elif warn_reasons:
        status = "WARN"
    else:
        status = "PASS"

    return {
        "status": status,
        "current_latency_s": float(current_latency_s),
        "current_latency_ms": float(current_latency_s * 1000.0),
        "recommended_latency_s": None if recommended_ms is None else round(recommended_ms / 1000.0, 6),
        "recommended_latency_ms": None if recommended_ms is None else round(recommended_ms, 3),
        "recommended_source": recommended_source if recommended_ms is not None else None,
        "cross_method_spread_ms": cross_method_spread_ms,
        "max_board_start_end_drift_mm": max_drift,
        "methods": method_stats,
        "stability_comparison": stability_comparison,
        "fail_reasons": fail_reasons,
        "warn_reasons": warn_reasons,
    }


def to_json_ready(obj, *, drop_series: bool = False):
    """递归将 numpy 数组与标量转换为可 JSON 序列化的 Python 原生对象。"""
    series_keys = {"lag_ms", "corr", "rmse_px", "grid_t_s", "reference_speed", "visual_speed",
                   "t_vis", "center_xy_mm", "xy_offset_mm", "speed_t_vis", "speed_mm_s"}
    if isinstance(obj, dict):
        return {
            str(k): to_json_ready(v, drop_series=drop_series)
            for k, v in obj.items()
            if not (drop_series and k in series_keys)
        }
    if isinstance(obj, (list, tuple)):
        return [to_json_ready(v, drop_series=drop_series) for v in obj]
    if isinstance(obj, np.ndarray):
        return [to_json_ready(v, drop_series=drop_series) for v in obj.tolist()]
    if isinstance(obj, (np.floating, float)):
        val = float(obj)
        return val if np.isfinite(val) else None
    if isinstance(obj, (np.integer, int)):
        return int(obj)
    if isinstance(obj, (np.bool_, bool)):
        return bool(obj)
    return obj
