"""用粉框顶面的两条方形边界，估计每张照片相对于同一水平参考面的外参。"""

import cv2
import numpy as np
from scipy.optimize import least_squares


class RimNotFound(ValueError):
    """实拍粉框边段不足以可靠估计外参。"""


def rim_points(pink_pose, task, table_z):
    outer, inner, height = (float(task[k]) for k in ("frame_outer_mm", "frame_inner_mm", "frame_height_mm"))
    if not (np.isfinite([outer, inner, height]).all() and outer > inner > 0 and height > 0):
        raise ValueError("粉框参照需要有效的内外边长和框高")
    a = np.deg2rad(pink_pose["angle_deg"])
    square = np.array([[-1., 1.], [1., 1.], [1., -1.], [-1., -1.]])
    axes = square @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    xy = np.vstack((axes * outer / 2, axes * inner / 2)) + pink_pose["center_xy_mm"]
    return np.column_stack((xy, np.full(8, table_z + height)))


def _fit_edges(gx, gy, quad, search, valid_image):
    """在初估边缘两侧采样，用有梯度支持的直线求四个交点，避开圆角。"""
    lines = []
    segments = np.full((4, 2, 2), np.nan)
    for edge, (a, b) in enumerate(zip(quad, np.roll(quad, -1, axis=0))):
        along = b - a
        length = np.linalg.norm(along)
        if length < 4:
            raise RimNotFound("粉框顶沿投影过小")
        normal = np.array([-along[1], along[0]]) / length
        samples = a + np.linspace(.12, .88, 64)[:, None] * along
        offsets = np.arange(-search, search + .25, .5)
        uv = (samples[:, None, :] + offsets[:, None] * normal).astype(np.float32)
        # 在采样点处取彩色梯度，纯色度边缘也能用于定位。
        dx = cv2.remap(gx, uv[:, :, 0], uv[:, :, 1], cv2.INTER_LINEAR)
        dy = cv2.remap(gy, uv[:, :, 0], uv[:, :, 1], cv2.INTER_LINEAR)
        strength = np.linalg.norm(dx * normal[0] + dy * normal[1], axis=2)
        inside = cv2.remap(valid_image, uv[:, :, 0], uv[:, :, 1], cv2.INTER_NEAREST)
        strength[inside == 0] = 0
        peak = strength.argmax(axis=1)
        valid = (strength.max(axis=1) > 15) & (np.abs(offsets[peak]) < search)
        hits = samples + offsets[peak, None] * normal
        # 蓝块可遮住一部分内沿。先按相对预估边的偏移取共识，再做直线拟合。
        shifts = offsets[peak]
        candidates = valid & (np.abs(shifts[:, None] - shifts) <= 2.)
        inliers = candidates[candidates.sum(axis=1).argmax()]
        if inliers.sum() < len(hits) * .35 or np.ptp(np.flatnonzero(inliers)) < .45 * len(hits):
            lines.append(np.full(3, np.nan))
            continue
        vx, vy, x, y = cv2.fitLine(hits[inliers].astype(np.float32), cv2.DIST_HUBER, 0, .01, .01).ravel()
        line = np.array([vy, -vx, vx * y - vy * x])
        residual = np.abs(hits @ line[:2] + line[2])
        inliers = valid & (residual <= 2.)
        if inliers.sum() < .35 * len(hits) or np.ptp(np.flatnonzero(inliers)) < .45 * len(hits):
            lines.append(np.full(3, np.nan))
            continue
        vx, vy, x, y = cv2.fitLine(hits[inliers].astype(np.float32), cv2.DIST_HUBER, 0, .01, .01).ravel()
        lines.append(np.array([vy, -vx, vx * y - vy * x]))
        direction = np.array([vx, vy])
        origin = np.array([x, y])
        along_line = (hits[inliers] - origin) @ direction
        segments[edge] = origin + np.array([along_line.min(), along_line.max()])[:, None] * direction
    intersections = np.cross(np.roll(lines, 1, axis=0), lines)
    intersections[np.abs(intersections[:, 2]) < .25] = np.nan
    return intersections[:, :2] / intersections[:, 2, None], segments


def _rim_observations(frame, contour, nominal, world):
    """以关节投影给角点编号；裁切线上的端点不参与顶沿搜索。"""
    if contour is None:
        raise RimNotFound("粉框测高需要两张照片均可见粉框")
    h, w = frame.shape[:2]
    K, dist = np.array(nominal["K"]), np.array(nominal["dist"])
    hull = cv2.convexHull(contour)
    corners = cv2.approxPolyDP(hull, .025 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    inside = ((corners > 2) & (corners < [w - 3, h - 3])).all(axis=1)
    if inside.sum() < 2:
        raise RimNotFound("粉框可辨认的外角不足")
    corners = cv2.undistortPoints(corners[inside, None].astype(np.float32), K, dist, P=K).reshape(-1, 2)
    expected = cv2.projectPoints(world[:4], nominal["rvec"], nominal["t_mm"], K, None)[0].reshape(4, 2)
    side = np.mean(np.linalg.norm(np.roll(expected, 1, axis=0) - expected, axis=1))
    distances = np.linalg.norm(expected[:, None] - corners, axis=2)
    order = distances.argmin(axis=1)
    # 怀疑裁切时只取互为最近邻的真实外角，再由已知方形投影补齐搜索初值。
    usable = (distances.argmin(axis=0)[order] == np.arange(4)) & (distances.min(axis=1) < .25 * side)
    if usable.all() and len(corners) != 4:
        usable[distances.min(axis=1).argmax()] = False
    if usable.sum() < 2:
        raise RimNotFound("粉框物理角点与关节位姿不一致")
    if usable.all():
        seeds = corners[order].copy()
    else:
        src = expected[usable].astype(np.float32)
        dst = corners[order[usable]]
        if len(src) == 3:
            affine = cv2.getAffineTransform(src, dst)
        else:
            affine = cv2.estimateAffinePartial2D(src, dst)[0]
        if affine is None or not np.isfinite(affine).all():
            raise RimNotFound("粉框可见角点不足以初始化边段搜索")
        seeds = cv2.transform(expected[None], affine)[0]
    und = cv2.undistort(frame, K, dist)
    blur = cv2.GaussianBlur(und, (5, 5), 1.)
    gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0)
    gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1)
    side = np.mean(np.linalg.norm(np.roll(seeds, 1, axis=0) - seeds, axis=1))
    search = np.clip(.026 * side, 4., 10.)
    # 去畸变图像的黑色边界也会产生强梯度，向内留出 Sobel 和模糊核的宽度。
    valid = cv2.undistort(np.full((h, w), 255, np.uint8), K, dist)
    valid = cv2.erode((valid == 255).astype(np.uint8), np.ones((9, 9), np.uint8),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0)
    outer, outer_segments = _fit_edges(gx, gy, seeds, search, valid)
    refined = np.where(np.isfinite(outer), outer, seeds)
    H = cv2.getPerspectiveTransform(world[:4, :2].astype(np.float32), refined.astype(np.float32))
    inner_seed = cv2.perspectiveTransform(world[4:, :2].reshape(1, 4, 2), H)[0]
    inner, inner_segments = _fit_edges(gx, gy, inner_seed, search, valid)
    return np.vstack((outer, inner)), np.vstack((outer_segments, inner_segments))


def _camera_from_segments(nominal, world, segments):
    """在可见线段上比较点到模型投影直线的距离，每条边的两端都提供约束。"""
    visible = np.isfinite(segments).all(axis=(1, 2))
    sides = visible.reshape(2, 4)
    if (sides.any(axis=0).sum() < 3 or sides.sum(axis=1).min() < 2
            or visible.sum() < 5):
        raise RimNotFound("粉框测高须在至少三侧找到边段，并能核对内外沿")
    edges = np.stack((world, np.roll(world.reshape(2, 4, 3), -1, axis=1).reshape(8, 3)), axis=1)[visible]
    hits = segments[visible]
    K = np.asarray(nominal["K"], float)
    seed = np.r_[nominal["rvec"], nominal["t_mm"]]

    def residual(p):
        uv = cv2.projectPoints(edges.reshape(-1, 3), p[:3], p[3:], K, None)[0].reshape(-1, 2, 2)
        along = uv[:, 1] - uv[:, 0]
        normals = np.column_stack((-along[:, 1], along[:, 0])) / np.linalg.norm(along, axis=1)[:, None]
        return ((hits - uv[:, :1]) * normals[:, None]).sum(axis=2).ravel()

    R0 = cv2.Rodrigues(seed[:3])[0]

    def with_wrist_prior(p):
        # 少一侧时，沿该方向的透视收缩和相机倾角容易混淆。用手眼姿态约束旋转，
        # 平移（包括测高）仍由可见边段独立求解。每度姿态偏差约相当于 1.6 px。
        relative = cv2.Rodrigues(p[:3])[0] @ R0.T
        rotation_error = cv2.Rodrigues(relative)[0].ravel()
        return np.r_[residual(p), 90. * rotation_error]

    fit = least_squares(with_wrist_prior, seed, x_scale="jac", max_nfev=100)
    r, t = fit.x[:3], fit.x[3:]
    R = cv2.Rodrigues(r)[0]
    # 缺边可能使平面姿态产生歧义，用关节外参排除翻面或严重倾斜的解。
    tilt = cv2.norm(cv2.Rodrigues(R @ R0.T)[0])
    if (not fit.success or not np.isfinite(fit.fun).all() or np.max(np.abs(residual(fit.x))) > 3.5
            or tilt > np.deg2rad(15)
            or np.min(world @ R[2] + t[2]) <= 0 or (-R.T @ t)[2] <= world[0, 2]):
        raise RimNotFound("粉框可见边段与已知尺寸的投影不符")
    return dict(nominal, rvec=r, t_mm=t)


def solve_rim_camera(nominal, world, uv):
    K = np.asarray(nominal["K"], dtype=float)
    visible = np.isfinite(uv).all(axis=1)
    world, uv = world[visible], uv[visible]
    ok, r, t = cv2.solvePnP(world, uv, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RimNotFound("无法从粉框顶沿估计相机位姿")
    R = cv2.Rodrigues(r)[0]
    projected = cv2.projectPoints(world, r, t, K, None)[0].reshape(-1, 2)
    if (not np.isfinite(projected).all() or np.max(np.linalg.norm(projected - uv, axis=1)) > 3.5
            or np.min(world @ R[2] + t[2, 0]) <= 0 or (-R.T @ t)[2, 0] <= world[0, 2]):
        raise RimNotFound("粉框顶沿投影与实拍不符，无法可靠测高")
    return dict(nominal, rvec=r.ravel(), t_mm=t.ravel())


def rim_camera(frame, contour, nominal, world):
    uv, segments = _rim_observations(frame, contour, nominal, world)
    if np.isfinite(uv[:4]).all() and np.isfinite(uv[4:]).all(axis=1).sum() >= 2:
        return solve_rim_camera(nominal, world, uv)
    return _camera_from_segments(nominal, world, segments)


def pink_cameras(first, second, world):
    """粉框顶面确定 Z，首帧关节外参把框的位置和朝向锚定到基座 XY。"""
    cameras = [rim_camera(*view, world) for view in (first, second)]
    nominal = first[2]
    R = cv2.Rodrigues(np.asarray(nominal["rvec"], float))[0]
    origin = -R.T @ np.asarray(nominal["t_mm"], float).reshape(3)
    first_uv = cv2.projectPoints(world[:4], cameras[0]["rvec"], cameras[0]["t_mm"],
                                 np.asarray(nominal["K"]), None)[0].reshape(4, 2)
    rays = np.column_stack((first_uv, np.ones(4))) @ np.linalg.inv(nominal["K"]).T @ R
    if np.any(rays[:, 2] >= -1e-6) or origin[2] <= world[0, 2]:
        raise ValueError("观察位无法将粉框顶沿定位到基座平面")
    xy = origin[:2] + (world[0, 2] - origin[2]) * rays[:, :2] / rays[:, 2, None]
    center = world[:4, :2].mean(axis=0)
    u, _, vt = np.linalg.svd((world[:4, :2] - center).T @ (xy - xy.mean(axis=0)))
    rot = u @ vt
    if np.linalg.det(rot) < 0:
        raise ValueError("粉框角点顺序不一致")
    # 将已解出的两台相机一起变换到首帧锚定的基座 XY 坐标系。
    basis = np.eye(3)
    basis[:2, :2] = rot
    shift = np.r_[xy.mean(axis=0) - center @ rot, 0.]
    for camera in cameras:
        rotation = cv2.Rodrigues(camera["rvec"])[0] @ basis
        camera["rvec"] = cv2.Rodrigues(rotation)[0].ravel()
        camera["t_mm"] = camera["t_mm"] - rotation @ shift
    return tuple(cameras)
