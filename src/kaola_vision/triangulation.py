"""静止、水平放置的正方体：用两个已标定的腕部视角重建三维位姿（基座系，mm）。

提取顶面四角并做双视角三角化与正方形刚体拟合。小夹角时用完整轮廓复核角点解；
无法获得有效角点时，使用双视角三维轮廓联合优化。
"""

from dataclasses import dataclass
from itertools import product

import cv2
import numpy as np
from scipy.optimize import minimize

MIN_RAY_ANGLE_DEG = 5.0
COMPARE_BELOW_ANGLE_DEG = 10.0
MIN_SILHOUETTE_IOU_GAIN = 0.02
MIN_CORNER_IOU = 0.78
MIN_SILHOUETTE_IOU = 0.80


def full_cube_contour(frame, selected, vision):
    """用粉框内已选蓝块作为种子，恢复抬高或贴边后在图像上越过框边的完整轮廓。"""
    from .contour_localization import clean_mask
    from .hsv_segmentation import segment_colors

    blue = clean_mask(segment_colors(frame, vision, colors=("blue",))["blue"])
    h_img, w_img = blue.shape[:2]
    selected_mask = np.zeros((h_img, w_img), np.uint8)
    cv2.drawContours(selected_mask, [np.asarray(selected, np.int32)], -1, 255, -1)
    if not np.any(selected_mask):
        raise ValueError("蓝块轮廓被画面截断或无法与粉框内目标对应")

    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_contour = None
    best_overlap = 0
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x + w >= w_img or y + h >= h_img:
            continue
        roi_sel = selected_mask[y:y + h, x:x + w]
        if not np.any(roi_sel):
            continue
        cand_mask = np.zeros((h, w), np.uint8)
        cv2.drawContours(cand_mask, [contour - np.array([x, y], np.int32)], -1, 255, -1)
        overlap = int(np.count_nonzero(cand_mask & roi_sel))
        if overlap > best_overlap:
            best_overlap = overlap
            best_contour = contour
    if best_contour is not None:
        return best_contour
    raise ValueError("蓝块轮廓被画面截断或无法与粉框内目标对应")


def _face_candidates(frame, contour):
    """从蓝块轮廓及内部多阈值亮暗分区提取四边形候选，保留实际图像角点。"""
    x, y, w, h = cv2.boundingRect(contour)
    mask = np.zeros((h, w), np.uint8)
    cv2.drawContours(mask, [contour - np.array([x, y], np.int32)], -1, 255, -1)
    crop = frame[y:y + h, x:x + w]
    raw_bright = crop.max(axis=2)
    inside = raw_bright[mask > 0]
    if inside.size == 0:
        return []

    # 模糊前先用内部亮度中位数填充轮廓外像素，防止明亮木纹桌面渗入暗侧面边缘。
    filled = np.where(mask > 0, raw_bright, int(np.median(inside))).astype(np.uint8)
    brightness = cv2.GaussianBlur(filled, (5, 5), 0)
    masked_vals = brightness[mask > 0]
    otsu, _ = cv2.threshold(masked_vals, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    q45, q60 = np.percentile(masked_vals, [45, 60])
    thresholds = []
    for th in (otsu, q45, q60):
        if all(abs(th - prev) >= 4.0 for prev in thresholds):
            thresholds.append(th)

    parts = [mask]
    for th in thresholds:
        parts.append(mask * (brightness > th))
        parts.append(mask * (brightness <= th))

    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    contour_area = cv2.contourArea(contour)
    faces = []
    for part in parts:
        contours, _ = cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        region = max(contours, key=cv2.contourArea)
        region_area = cv2.contourArea(region)
        if region_area < 0.25 * contour_area:
            continue
        hull = cv2.convexHull(region)
        peri = cv2.arcLength(hull, True)
        quad = None
        for eps in (0.02, 0.03, 0.04, 0.05):
            approx = cv2.approxPolyDP(hull, eps * peri, True)
            if len(approx) == 4 and region_area >= 0.85 * cv2.contourArea(approx):
                quad = approx
                break
        if quad is None:
            continue
        corners = (quad.reshape(4, 2) + [x, y]).astype(np.float32)
        if cv2.contourArea(corners, oriented=True) < 0:
            corners = corners[::-1].copy()
        refined = cv2.cornerSubPix(gray, corners.copy(), (5, 5), (-1, -1),
                                   (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 25, 0.05))
        close = np.linalg.norm(refined - corners, axis=1) <= 4.0
        candidate = corners.copy()
        candidate[close] = refined[close]
        if cv2.isContourConvex(candidate):
            corners = candidate
        cand = corners.astype(float)
        if not any(
            min(np.linalg.norm(cand - np.roll(prev, s, axis=0), axis=1).max() for s in range(4)) < 3.0
            for prev in faces
        ):
            faces.append(cand)
    return faces


def _cube_vertices(cx, cy, support_z, yaw_deg, edge):
    half = edge / 2.0
    rad = np.deg2rad(yaw_deg)
    c, s = np.cos(rad), np.sin(rad)
    rot = np.array([[c, -s], [s, c]])
    sq = (np.array([[-half, -half], [half, -half], [half, half], [-half, half]]) @ rot.T) + [cx, cy]
    top = np.column_stack((sq, np.full(4, support_z + edge)))
    bot = np.column_stack((sq, np.full(4, support_z)))
    return top, np.vstack((top, bot))


def _min_ray_angle_deg(views, xyz):
    rays = []
    for view in views:
        if np.min(xyz @ view.projection[2, :3] + view.projection[2, 3]) <= 0:
            return -1.0
        ray = xyz - view.origin
        norms = np.linalg.norm(ray, axis=1, keepdims=True)
        if np.any(norms < 1e-9):
            return -1.0
        rays.append(ray / norms)
    cos_angles = np.abs(np.sum(rays[0] * rays[1], axis=1))
    return float(np.rad2deg(np.arccos(np.clip(float(np.max(cos_angles)), 0.0, 1.0))))


@dataclass
class _View:
    projection: np.ndarray
    origin: np.ndarray
    intrinsics: np.ndarray
    distortion: np.ndarray
    rotation: np.ndarray
    contour: np.ndarray
    observed_hull: np.ndarray
    observed_area: float
    centroid_norm: np.ndarray
    faces: list

    @classmethod
    def from_frame(cls, frame, contour, cam):
        if list(frame.shape[1::-1]) != list(cam["image_size"]):
            raise ValueError("双视角图片分辨率与相机标定不一致")
        r = np.asarray(cam["rvec"], float).reshape(3)
        R = cv2.Rodrigues(r)[0]
        t = np.asarray(cam["t_mm"], float).reshape(3)
        K, dist = np.asarray(cam["K"], float), np.asarray(cam["dist"], float)
        observed_hull = cv2.convexHull(contour.astype(np.float32))
        observed_area = float(cv2.contourArea(observed_hull))
        moments = cv2.moments(observed_hull)
        if moments["m00"] <= 0:
            raise ValueError("蓝块轮廓面积无效")
        c_uv = np.array([[[moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]]]], dtype=float)
        centroid_norm = cv2.undistortPoints(c_uv, K, dist).reshape(2)
        faces = []
        for uv in _face_candidates(frame, contour):
            xy = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
            faces.append((uv, xy))
        return cls(np.column_stack((R, t)), -R.T @ t, K, dist, r, contour,
                   observed_hull, observed_area, centroid_norm, faces)

    def project(self, xyz):
        return cv2.projectPoints(xyz, self.rotation, self.projection[:, 3],
                                 self.intrinsics, self.distortion)[0].reshape(-1, 2)

    def silhouette_iou(self, cube):
        if np.min(cube @ self.projection[2, :3] + self.projection[2, 3]) <= 0:
            return 0.0
        predicted = cv2.convexHull(self.project(cube).astype(np.float32))
        intersection, _ = cv2.intersectConvexConvex(predicted, self.observed_hull)
        union = cv2.contourArea(predicted) + self.observed_area - intersection
        return max(0., intersection) / max(union, 1.)

    def boundary_error_px(self, cube):
        """计算投影凸包顶点与观测凸包边界之间的最大对称像素偏差。"""
        predicted = cv2.convexHull(self.project(cube).astype(np.float32))
        obs_poly = cv2.approxPolyDP(self.observed_hull, 0.01 * cv2.arcLength(self.observed_hull, True), True)
        errs = [abs(cv2.pointPolygonTest(self.observed_hull, (float(p[0]), float(p[1])), True))
                for p in predicted.reshape(-1, 2)]
        errs.extend(abs(cv2.pointPolygonTest(predicted, (float(p[0]), float(p[1])), True))
                    for p in obs_poly.reshape(-1, 2))
        return float(max(errs)) if errs else float("inf")

    def centroid_xy_at_z(self, z):
        ray = self.projection[:, :3].T @ np.array([self.centroid_norm[0], self.centroid_norm[1], 1.0])
        if abs(ray[2]) < 1e-6:
            return None
        depth = (z - self.origin[2]) / ray[2]
        if not np.isfinite(depth) or depth <= 0:
            return None
        return (self.origin + depth * ray)[:2]


def _fit_horizontal_square(xyz, edge):
    """将 4 个三角化角点按严格 2D 旋转（det=+1）拟合到边长为 edge 的水平正方形。"""
    center = xyz.mean(axis=0)
    centered = xyz[:, :2] - center[:2]
    # 按实际环绕方向构造模板正方形，再通过 Kabsch 约束 det(R)=+1 杜绝镜像翻转。
    signed = float(cv2.contourArea(centered.astype(np.float32), oriented=True))
    base = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]], float) * (edge / 2.0)
    if signed < 0:
        base = base[::-1]
    u, _, vt = np.linalg.svd(base.T @ centered)
    rot = u @ np.diag([1.0, float(np.sign(np.linalg.det(u @ vt)) or 1.0)]) @ vt
    fitted_xy = base @ rot + center[:2]
    top = np.column_stack((fitted_xy, np.full(4, center[2])))
    return center, fitted_xy, top


def _match(views, pixels, normalized, edge):
    a, b = views
    points = cv2.triangulatePoints(a.projection, b.projection, normalized[0].T, normalized[1].T)
    if np.any(np.abs(points[3]) < 1e-9):
        return None
    xyz = (points[:3] / points[3]).T
    if not np.isfinite(xyz).all():
        return None
    min_angle = _min_ray_angle_deg(views, xyz)
    if min_angle < MIN_RAY_ANGLE_DEG:
        return None

    # 拟合边长已知的水平正方形，排除侧面、交叉匹配及形状畸变的结果。
    center, fitted_xy, top = _fit_horizontal_square(xyz, edge)
    if max(np.linalg.norm(xyz - top, axis=1)) > 0.15 * edge:
        return None
    cube = np.vstack((top, top - [0, 0, edge]))
    errors = np.concatenate([np.linalg.norm(v.project(xyz) - uv, axis=1)
                             for v, uv in zip(views, pixels)])
    if errors.max() > 4.:
        return None
    overlap = min(view.silhouette_iou(cube) for view in views)
    if overlap < MIN_CORNER_IOU:
        return None
    # 在两幅原图上评估完整的正方体；能同时解释顶面与侧面轮廓的解优先。
    fitted_error = max(np.linalg.norm(v.project(top) - uv, axis=1).mean()
                       for v, uv in zip(views, pixels))
    score = float(fitted_error + 20 * (1 - overlap))
    dx, dy = fitted_xy[1] - fitted_xy[0]
    pose = {
        "center_xy_mm": center[:2].tolist(),
        "center_xyz_mm": (center - [0, 0, edge / 2]).tolist(),
        "top_z_mm": float(center[2]),
        "support_z_mm": float(center[2] - edge),
        "yaw_deg": float(np.rad2deg(np.arctan2(dy, dx)) % 90),
        "min_ray_angle_deg": min_angle,
        "max_reprojection_error_px": float(errors.max()),
        "silhouette_iou": float(overlap),
        "method": "corners",
    }
    return score, pose


def _triangulate_silhouette(views, edge, *, support_plane=None):
    """不依赖顶面明暗分割：通过质心射线三角化初值 + 双视角三维轮廓联合优化求解位姿。"""
    a, b = views
    pt4 = cv2.triangulatePoints(
        a.projection, b.projection,
        a.centroid_norm.reshape(2, 1), b.centroid_norm.reshape(2, 1),
    )
    if abs(pt4[3, 0]) < 1e-9:
        return None
    p0 = pt4[:3, 0] / pt4[3, 0]
    if not np.isfinite(p0).all():
        return None
    if _min_ray_angle_deg(views, p0.reshape(1, 3)) < MIN_RAY_ANGLE_DEG:
        return None

    def eval_ious(cx, cy, sz, yaw):
        _, cube = _cube_vertices(cx, cy, sz, yaw, edge)
        return a.silhouette_iou(cube), b.silhouette_iou(cube)

    coarse = []
    heights = ([support_plane] if support_plane is not None else
               np.linspace(p0[2] - 1.2 * edge, p0[2] + 0.3 * edge, 13))
    for sz in heights:
        z_mid = sz + 0.65 * edge
        xy_a = a.centroid_xy_at_z(z_mid)
        xy_b = b.centroid_xy_at_z(z_mid)
        if xy_a is None or xy_b is None:
            continue
        cx, cy = 0.5 * (xy_a + xy_b)
        for yaw in range(0, 90, 10):
            iou_a, iou_b = eval_ious(cx, cy, sz, yaw)
            obj = 0.5 * (iou_a + iou_b) + 0.5 * min(iou_a, iou_b)
            coarse.append((obj, float(cx), float(cy), float(sz), float(yaw)))
    if not coarse:
        return None
    coarse.sort(key=lambda item: item[0], reverse=True)

    seeds = []
    for cand in coarse:
        if all(
            abs(cand[3] - s[3]) > 0.2 * edge or abs(((cand[4] - s[4] + 45.0) % 90.0) - 45.0) > 15.0
            for s in seeds
        ):
            seeds.append(cand)
        if len(seeds) >= 3:
            break

    polished = []
    for _, cx0, cy0, sz0, yaw0 in seeds:
        # 贴桌模式仅优化 X、Y、yaw，始终在同一个物理平面上比较两幅投影。
        if support_plane is None:
            initial = [cx0, cy0, sz0, yaw0]
            increments = [0.1 * edge, 0.1 * edge, 0.15 * edge, 8.]
        else:
            initial = [cx0, cy0, yaw0]
            increments = [0.1 * edge, 0.1 * edge, 8.]

        def loss(params):
            sz = params[2] if support_plane is None else support_plane
            i0, i1 = eval_ious(params[0], params[1], sz, params[-1])
            return -(0.5 * (i0 + i1) + 0.5 * min(i0, i1))

        simplex = np.vstack((initial, initial + np.diag(increments)))
        res = minimize(loss, initial, method="Nelder-Mead",
                       options={"initial_simplex": simplex, "xatol": 0.15, "fatol": 1e-4, "maxiter": 200})
        cx, cy = map(float, res.x[:2])
        sz = float(res.x[2]) if support_plane is None else support_plane
        yaw = float(res.x[-1]) % 90.0
        top, cube = _cube_vertices(cx, cy, sz, yaw, edge)
        min_angle = _min_ray_angle_deg(views, top)
        if min_angle < MIN_RAY_ANGLE_DEG:
            continue
        iou_a, iou_b = a.silhouette_iou(cube), b.silhouette_iou(cube)
        overlap = min(iou_a, iou_b)
        if overlap < MIN_SILHOUETTE_IOU:
            continue
        boundary_err = max(a.boundary_error_px(cube), b.boundary_error_px(cube))
        max_allowed_px = max(6.0, 0.12 * np.sqrt(max(a.observed_area, b.observed_area)))
        if boundary_err > max_allowed_px:
            continue
        score = float(-(0.5 * (iou_a + iou_b) + 0.5 * overlap))
        pose = {
            "center_xy_mm": [cx, cy],
            "center_xyz_mm": [cx, cy, sz + edge / 2.0],
            "top_z_mm": sz + edge,
            "support_z_mm": sz,
            "yaw_deg": yaw,
            "min_ray_angle_deg": min_angle,
            "max_reprojection_error_px": boundary_err,
            "silhouette_iou": float(overlap),
            "method": "silhouette" if support_plane is None else "table_silhouette",
        }
        polished.append((score, pose))

    if not polished:
        return None
    polished.sort(key=lambda m: m[0])
    best_score, best = polished[0]
    for score, alt in polished[1:]:
        distance = np.linalg.norm(np.subtract(best["center_xyz_mm"], alt["center_xyz_mm"]))
        yaw_delta = abs((best["yaw_deg"] - alt["yaw_deg"] + 45.0) % 90.0 - 45.0)
        if score - best_score < 0.02 and (distance > 0.1 * edge or yaw_delta > 10.0):
            raise ValueError("双视角角点对应存在多个位姿解")
    return best


def triangulate_cube(first, second, edge_mm, *, support_plane=None):
    """每个视角输入 (原始 BGR 图, 框内蓝块轮廓, camera_at 返回的相机)，输出基座系位姿。"""
    if not np.isfinite(edge_mm) or edge_mm <= 0:
        raise ValueError("蓝块边长必须为正")
    views = (_View.from_frame(*first), _View.from_frame(*second))
    free = _free_cube_pose(views, edge_mm)
    if support_plane is None:
        return free
    if not np.isfinite(support_plane):
        raise ValueError("已知支撑面高度必须为有限数")
    raw_height = free["top_z_mm"] - support_plane
    if free["support_z_mm"] - support_plane > 5.0:
        raise ValueError(f"自由测高为 {raw_height:.1f} mm，蓝块可能垫高，请核查贴桌条件")
    tabletop = _triangulate_silhouette(views, edge_mm, support_plane=support_plane)
    if tabletop is None:
        raise ValueError(f"贴桌模型与双视角轮廓不符，自由测高为 {raw_height:.1f} mm")
    tabletop["free_top_z_mm"] = free["top_z_mm"]
    tabletop["free_method"] = free["method"]
    return tabletop


def _free_cube_pose(views, edge_mm):
    matches = []
    for (uv_a, xy_a), (uv_b, xy_b) in product(views[0].faces, views[1].faces):
        # 两个视角都从上方观察水平顶面，沿轮廓的绕行方向一致，起始角点未知。
        for shift in range(4):
            match = _match(views, (uv_a, np.roll(uv_b, shift, axis=0)),
                           (xy_a, np.roll(xy_b, shift, axis=0)), edge_mm)
            if match is not None:
                matches.append(match)
    if matches:
        matches.sort(key=lambda m: m[0])
        best_score, best = matches[0]
        for score, alternative in matches[1:]:
            distance = np.linalg.norm(np.subtract(best["center_xyz_mm"], alternative["center_xyz_mm"]))
            yaw_delta = abs((best["yaw_deg"] - alternative["yaw_deg"] + 45) % 90 - 45)
            if score - best_score < 1. and (distance > 0.1 * edge_mm or yaw_delta > 10.):
                raise ValueError("双视角角点对应存在多个位姿解")
        if best["min_ray_angle_deg"] < COMPARE_BELOW_ANGLE_DEG:
            silhouette = _triangulate_silhouette(views, edge_mm)
            if silhouette is not None:
                # 两条路径的像素误差定义不同。用同一对实拍轮廓、同一最差视图 IoU 比较。
                gain = silhouette["silhouette_iou"] - best["silhouette_iou"]
                chosen = silhouette if gain >= MIN_SILHOUETTE_IOU_GAIN else best
                return dict(chosen, small_angle_comparison={
                    "corners_top_z_mm": best["top_z_mm"],
                    "silhouette_top_z_mm": silhouette["top_z_mm"],
                    "corners_iou": best["silhouette_iou"],
                    "silhouette_iou": silhouette["silhouette_iou"],
                })
        return best

    fallback = _triangulate_silhouette(views, edge_mm)
    if fallback is not None:
        return fallback
    raise ValueError("双视角三角测量失败：检查视差、角点可见性和两次拍摄时的实际关节角")
