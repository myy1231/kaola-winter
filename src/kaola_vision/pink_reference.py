"""用粉框顶面的两条方形边界，估计每张照片相对于同一水平参考面的外参。"""

import cv2
import numpy as np
from scipy.optimize import least_squares

from .hsv_segmentation import color_exclusion_mask, segment_colors
from .segmentation import estimate_frame_clutter_mask


class RimNotFound(ValueError):
    """实拍粉框边段不足以可靠估计外参。"""


def _segment(frame, vision, colors, seg_model=None):
    if seg_model is not None:
        return seg_model.segment_colors(frame, vision, colors=colors)
    return segment_colors(frame, vision, colors=colors)


def _camera_origin_from_rt(rvec, t_mm):
    R = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3))[0]
    return -R.T @ np.asarray(t_mm, dtype=float).reshape(3)


def _check_nominal_consistency(nominal, rvec, t_mm, *, max_tilt_deg=12.0, max_shift_mm=22.0):
    """用手眼标定外参作为强先验核验：拒绝内外沿错配引起的剧烈跳变。"""
    R0 = cv2.Rodrigues(np.asarray(nominal["rvec"], dtype=float).reshape(3))[0]
    R = cv2.Rodrigues(np.asarray(rvec, dtype=float).reshape(3))[0]
    tilt = float(cv2.norm(cv2.Rodrigues(R @ R0.T)[0]))
    origin0 = -R0.T @ np.asarray(nominal["t_mm"], dtype=float).reshape(3)
    origin = -R.T @ np.asarray(t_mm, dtype=float).reshape(3)
    shift = float(np.linalg.norm(origin - origin0))
    return tilt <= np.deg2rad(max_tilt_deg) and shift <= max_shift_mm


def rim_points(pink_pose, task, table_z):
    outer, inner, height = (float(task[k]) for k in ("frame_outer_mm", "frame_inner_mm", "frame_height_mm"))
    if not (np.isfinite([outer, inner, height]).all() and outer > inner > 0 and height > 0):
        raise ValueError("粉框参照需要有效的内外边长和框高")
    a = np.deg2rad(pink_pose["angle_deg"])
    square = np.array([[-1., 1.], [1., 1.], [1., -1.], [-1., -1.]])
    axes = square @ np.array([[np.cos(a), np.sin(a)], [-np.sin(a), np.cos(a)]])
    xy = np.vstack((axes * outer / 2, axes * inner / 2)) + pink_pose["center_xy_mm"]
    return np.column_stack((xy, np.full(8, table_z + height)))


def _fit_edges(gx, gy, quad, search, valid_image, *, pink_dist=None, is_outer=True):
    """在初估边缘两侧采样，用有梯度支持的直线求四个交点，避开圆角。

    提供 `pink_dist`（去畸变粉框掩膜平滑场，粉框内为正、外为负）时，
    按内外沿极性过滤错误峰：外沿只接受“非粉→粉”跃迁，内沿只接受“粉→非粉”跃迁，
    彻底防止斜视下外沿误追到内沿。
    """
    lines = []
    segments = np.full((4, 2, 2), np.nan)
    center = np.mean(quad, axis=0)
    for edge, (a, b) in enumerate(zip(quad, np.roll(quad, -1, axis=0))):
        along = b - a
        length = np.linalg.norm(along)
        if length < 4:
            raise RimNotFound("粉框顶沿投影过小")
        normal = np.array([-along[1], along[0]]) / length
        # 约定 normal 指向四边形内侧。
        mid = 0.5 * (a + b)
        if np.dot(center - mid, normal) < 0:
            normal = -normal
        samples = a + np.linspace(.12, .88, 64)[:, None] * along
        offsets = np.arange(-search, search + .25, .5)
        uv = (samples[:, None, :] + offsets[:, None] * normal).astype(np.float32)
        # 在采样点处取彩色梯度，纯色度边缘也能用于定位。
        dx = cv2.remap(gx, uv[:, :, 0], uv[:, :, 1], cv2.INTER_LINEAR)
        dy = cv2.remap(gy, uv[:, :, 0], uv[:, :, 1], cv2.INTER_LINEAR)
        strength = np.linalg.norm(dx * normal[0] + dy * normal[1], axis=2)
        inside = cv2.remap(valid_image, uv[:, :, 0], uv[:, :, 1], cv2.INTER_NEAREST)
        strength[inside == 0] = 0
        if pink_dist is not None:
            # 沿法向检查粉框掩膜跃迁方向，仅排除极性明显相反的误检边（如外沿误追内沿），不误杀弱边。
            uv_in = (uv + 3.0 * normal).astype(np.float32)
            uv_out = (uv - 3.0 * normal).astype(np.float32)
            p_in = cv2.remap(pink_dist, uv_in[:, :, 0], uv_in[:, :, 1], cv2.INTER_LINEAR)
            p_out = cv2.remap(pink_dist, uv_out[:, :, 0], uv_out[:, :, 1], cv2.INTER_LINEAR)
            transition = (p_in - p_out) if is_outer else (p_out - p_in)
            strength[transition < -0.10] = 0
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


def _rim_observations(frame, contour, nominal, world, vision, *, seg_model=None):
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
    # 根据预期内外沿像素间距限制最大搜索半径，防止斜视窄壁处跨壁追边。
    expected_inner = cv2.projectPoints(world[4:], nominal["rvec"], nominal["t_mm"], K, None)[0].reshape(4, 2)
    wall_px = float(np.min(np.linalg.norm(expected - expected_inner, axis=1))) / np.sqrt(2.0)
    search = float(np.clip(min(0.026 * side, 0.45 * max(wall_px, 6.0)), 4.0, 9.0))
    # 去畸变图像的黑色边界也会产生强梯度，向内留出 Sobel 和模糊核的宽度。
    # 蓝块压住框边时，它自己的强边缘不能参与框沿标定。
    seg_masks = _segment(frame, vision, colors=("pink", "blue"), seg_model=seg_model)
    blue = seg_masks["blue"]
    pink = seg_masks["pink"]
    valid = cv2.undistort(cv2.bitwise_not(blue), K, dist)
    valid = cv2.erode((valid == 255).astype(np.uint8), np.ones((9, 9), np.uint8),
                      borderType=cv2.BORDER_CONSTANT, borderValue=0)
    pink_und = cv2.undistort((pink > 0).astype(np.uint8) * 255, K, dist)
    pink_field = cv2.GaussianBlur(pink_und.astype(np.float32) / 255.0, (5, 5), 1.0)
    outer, outer_segments = _fit_edges(gx, gy, seeds, search, valid, pink_dist=pink_field, is_outer=True)
    refined = np.where(np.isfinite(outer), outer, seeds)
    H = cv2.getPerspectiveTransform(world[:4, :2].astype(np.float32), refined.astype(np.float32))
    inner_seed = cv2.perspectiveTransform(world[4:, :2].reshape(1, 4, 2), H)[0]
    inner, inner_segments = _fit_edges(gx, gy, inner_seed, search, valid, pink_dist=pink_field, is_outer=False)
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
        # 平移（包括测高）仍由可见边段独立求解，并加轻量平移防飘正则。
        relative = cv2.Rodrigues(p[:3])[0] @ R0.T
        rotation_error = cv2.Rodrigues(relative)[0].ravel()
        return np.r_[residual(p), 90. * rotation_error]

    fit = least_squares(with_wrist_prior, seed, loss="soft_l1", f_scale=1.5, x_scale="jac", max_nfev=100)
    r, t = fit.x[:3], fit.x[3:]
    R = cv2.Rodrigues(r)[0]
    res_vec = residual(fit.x)
    seg_max_err = np.max(np.abs(res_vec.reshape(-1, 2)), axis=1)
    inlier_mask = np.zeros(8, dtype=bool)
    inlier_mask[visible] = seg_max_err <= 3.5
    inlier_sides = inlier_mask.reshape(2, 4)
    # 缺边可能使平面姿态产生歧义，用关节外参排除翻面、严重倾斜或剧烈平移跳变。
    if (not fit.success or not np.isfinite(fit.fun).all() or float(np.median(np.abs(res_vec))) > 2.0
            or inlier_sides.any(axis=0).sum() < 3 or inlier_sides.sum(axis=1).min() < 2
            or inlier_sides.sum() < 5
            or not _check_nominal_consistency(nominal, r, t, max_tilt_deg=15.0, max_shift_mm=24.0)
            or np.min(world @ R[2] + t[2]) <= 0 or (-R.T @ t)[2] <= world[0, 2]):
        raise RimNotFound("粉框可见边段与已知尺寸的投影不符")
    return dict(nominal, rvec=r, t_mm=t)


def solve_rim_camera(nominal, world, uv):
    K = np.asarray(nominal["K"], dtype=float)
    visible = np.isfinite(uv).all(axis=1)
    world_vis, uv_vis = world[visible], uv[visible]
    ok, r, t = cv2.solvePnP(world_vis, uv_vis, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RimNotFound("无法从粉框顶沿估计相机位姿")
    R = cv2.Rodrigues(r)[0]
    projected = cv2.projectPoints(world_vis, r, t, K, None)[0].reshape(-1, 2)
    if (not np.isfinite(projected).all() or np.max(np.linalg.norm(projected - uv_vis, axis=1)) > 3.5
            or not _check_nominal_consistency(nominal, r, t, max_tilt_deg=15.0, max_shift_mm=24.0)
            or np.min(world_vis @ R[2] + t[2, 0]) <= 0 or (-R.T @ t)[2, 0] <= world_vis[0, 2]):
        raise RimNotFound("粉框顶沿投影与实拍不符，无法可靠测高")
    return dict(nominal, rvec=r.ravel(), t_mm=t.ravel())


def _camera_from_pink_mask(frame, nominal, world, vision, *, seg_model=None):
    """可见边段因蓝块搭框或杂物遮挡不足时，用可见粉框掩膜与手眼先验做掩膜轮廓对齐。"""
    K, dist = np.asarray(nominal["K"], float), np.asarray(nominal["dist"], float)
    colors = ("pink", "blue", "orange") if (vision and "orange" in vision) or seg_model is not None else ("pink", "blue")
    seg_masks = _segment(frame, vision, colors=colors, seg_model=seg_model)
    excluded = color_exclusion_mask(seg_masks["pink"].shape, (vision or {}).get("blue"))
    pink_clutter = estimate_frame_clutter_mask(
        frame, seg_masks["pink"], blue_mask=seg_masks["blue"],
        orange_mask=seg_masks.get("orange"), exclude_mask=excluded,
    )
    occ = ((seg_masks["blue"] > 0).astype(np.uint8) * 255) | pink_clutter
    if excluded is not None:
        occ |= (excluded > 0).astype(np.uint8) * 255
    pink_und = cv2.undistort((seg_masks["pink"] > 0).astype(np.uint8) * 255, K, dist)
    occ_und = cv2.undistort(occ, K, dist)
    occ_dil = cv2.dilate(occ_und, np.ones((7, 7), np.uint8))

    # 要求至少 3 条侧边存在可见粉框像素，避免单边残片误求解。
    exp_outer = cv2.projectPoints(world[:4], nominal["rvec"], nominal["t_mm"], K, None)[0].reshape(4, 2)
    exp_inner = cv2.projectPoints(world[4:], nominal["rvec"], nominal["t_mm"], K, None)[0].reshape(4, 2)
    h, w = pink_und.shape[:2]
    visible_sides = 0
    for i in range(4):
        j = (i + 1) % 4
        poly = np.array([exp_outer[i], exp_outer[j], exp_inner[j], exp_inner[i]], dtype=np.int32)
        side_mask = np.zeros((h, w), np.uint8)
        cv2.fillConvexPoly(side_mask, poly, 255)
        area = int(np.count_nonzero(side_mask & (occ_dil == 0)))
        pink_vis = int(np.count_nonzero(side_mask & pink_und & (occ_dil == 0)))
        if area > 100 and pink_vis >= 0.35 * area:
            visible_sides += 1
    if visible_sides < 3:
        raise RimNotFound("粉框测高须在至少三侧找到边段，并能核对内外沿")

    # 用掩膜边缘距离场 + 手眼强正则微调相机外参。
    pink_clean = cv2.morphologyEx(pink_und, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    edges_img = cv2.Canny(pink_clean, 50, 150)
    edges_img[occ_dil > 0] = 0
    if int(np.count_nonzero(edges_img)) < 80:
        raise RimNotFound("粉框掩膜有效边界不足")
    dt = cv2.distanceTransform(cv2.bitwise_not(edges_img), cv2.DIST_L2, 3)

    # 沿 4 条外边 + 4 条内边采样 3D 点。
    sample_pts = []
    for ring in (world[:4], world[4:]):
        for i in range(4):
            a, b = ring[i], ring[(i + 1) % 4]
            for frac in np.linspace(0.15, 0.85, 10):
                sample_pts.append(a + frac * (b - a))
    sample_pts = np.asarray(sample_pts, dtype=float)

    r0 = np.asarray(nominal["rvec"], float).reshape(3)
    R0 = cv2.Rodrigues(r0)[0]
    t0 = np.asarray(nominal["t_mm"], float).reshape(3)
    nominal_uv = cv2.projectPoints(sample_pts, r0, t0, K, None)[0].reshape(-1, 2)
    in_view = ((nominal_uv >= [4, 4]) & (nominal_uv <= [w - 5, h - 5])).all(axis=1)
    sample_u, sample_v = np.rint(nominal_uv[in_view]).astype(int).T
    active_pts = sample_pts[in_view][occ_dil[sample_v, sample_u] == 0]
    if len(active_pts) < 24:
        raise RimNotFound("粉框掩膜有效边界不足")

    def residual(dp):
        R = cv2.Rodrigues(dp[:3])[0] @ R0
        rv = cv2.Rodrigues(R)[0].ravel()
        t = t0 + dp[3:]
        uv = cv2.projectPoints(active_pts, rv, t, K, None)[0].reshape(-1, 2)
        u = np.clip(uv[:, 0], 0, w - 1).astype(np.float32)
        v = np.clip(uv[:, 1], 0, h - 1).astype(np.float32)
        out = (np.maximum(0.0, 4.0 - uv[:, 0]) + np.maximum(0.0, uv[:, 0] - (w - 5.0))
               + np.maximum(0.0, 4.0 - uv[:, 1]) + np.maximum(0.0, uv[:, 1] - (h - 5.0)))
        dists = cv2.remap(dt, u[:, None], v[:, None], cv2.INTER_LINEAR).ravel() + 5.0 * out
        # 强手眼先验：旋转每度 ~1.8 px，平移每毫米 ~0.25 px，保证温和修正不漂移。
        return np.r_[dists, 100.0 * dp[:3], 0.25 * dp[3:]]

    diff_step = np.array([1e-3, 1e-3, 1e-3, 0.5, 0.5, 0.5])

    def jacobian(dp):
        # remap 的亚像素坐标有量化，零增量处的默认差分步长可能测不到梯度。
        return np.column_stack([
            (residual(dp + step) - residual(dp - step)) / (2.0 * size)
            for step, size in zip(np.diag(diff_step), diff_step, strict=True)
        ])

    fit = least_squares(
        residual,
        np.zeros(6),
        jac=jacobian,
        loss="soft_l1",
        f_scale=2.0,
        x_scale="jac",
        diff_step=diff_step,
        max_nfev=80,
    )
    R = cv2.Rodrigues(fit.x[:3])[0] @ R0
    r = cv2.Rodrigues(R)[0].ravel()
    t = t0 + fit.x[3:]
    if (not fit.success
            or not _check_nominal_consistency(nominal, r, t, max_tilt_deg=8.0, max_shift_mm=16.0)
            or np.min(world @ R[2] + t[2]) <= 0 or (-R.T @ t)[2] <= world[0, 2]
            or not float(np.median(residual(fit.x)[:len(active_pts)])) <= 4.0):
        raise RimNotFound("粉框掩膜对齐未能收敛到可信位姿")
    return dict(nominal, rvec=r, t_mm=t, rim_source="mask_align")


def rim_camera(frame, contour, nominal, world, *, vision=None, seg_model=None):
    try:
        uv, segments = _rim_observations(frame, contour, nominal, world, vision, seg_model=seg_model)
        if np.isfinite(uv[:4]).all() and np.isfinite(uv[4:]).all(axis=1).sum() >= 2:
            try:
                return solve_rim_camera(nominal, world, uv)
            except RimNotFound:
                pass
        return _camera_from_segments(nominal, world, segments)
    except RimNotFound:
        if contour is None:
            raise
        return _camera_from_pink_mask(frame, nominal, world, vision, seg_model=seg_model)


def pink_cameras(first, second, world, *, vision=None, seg_model=None):
    """粉框顶面确定 Z，首帧关节外参把框的位置和朝向锚定到基座 XY。"""
    cameras = [rim_camera(*view, world, vision=vision, seg_model=seg_model) for view in (first, second)]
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
