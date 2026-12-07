"""从两个已标定的腕部视角重建静止方块，在基座系联合估计中心与三维旋转。"""

from dataclasses import dataclass
from itertools import product

import cv2
import numpy as np
from scipy.optimize import least_squares, minimize

from .cube_pose import UNIT_CORNERS, cube_geometry

MIN_RAY_ANGLE_DEG = 5.0
COMPARE_BELOW_ANGLE_DEG = 10.0
MIN_SILHOUETTE_IOU_GAIN = 0.02
MIN_CORNER_IOU = 0.78
MIN_SILHOUETTE_IOU = 0.80


class CubeContourNotFound(ValueError):
    """未找到与所选目标对应的可用轮廓。"""


class CubePoseNotFound(ValueError):
    """视差、轮廓或角点不足以从这对照片确定唯一刚体位姿。"""


def full_cube_contour(frame, selected, vision, *, allow_clipped=False, seg_model=None):
    """用粉框内已选蓝块作为种子，恢复抬高或贴边后在图像上越过框边的完整轮廓。"""
    from .contour_localization import clean_mask
    from .hsv_segmentation import segment_colors

    raw_blue = (
        seg_model.segment_colors(frame, vision, colors=("blue",))["blue"]
        if seg_model is not None
        else segment_colors(frame, vision, colors=("blue",))["blue"]
    )
    blue = clean_mask(raw_blue)
    h_img, w_img = blue.shape[:2]
    selected_mask = np.zeros((h_img, w_img), np.uint8)
    cv2.drawContours(selected_mask, [np.asarray(selected, np.int32)], -1, 255, -1)
    if not np.any(selected_mask):
        raise CubeContourNotFound("蓝块轮廓被画面截断或无法与粉框内目标对应")

    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best_contour = None
    best_overlap = 0
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if not allow_clipped and (x <= 0 or y <= 0 or x + w >= w_img or y + h >= h_img):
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
    raise CubeContourNotFound("蓝块轮廓被画面截断或无法与粉框内目标对应")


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
    rim_mask: np.ndarray | None

    @classmethod
    def from_frame(cls, frame, contour, cam, *, rim_mask=None):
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
        near_rim = None if rim_mask is None else cv2.dilate(rim_mask, np.ones((7, 7), np.uint8))
        return cls(np.column_stack((R, t)), -R.T @ t, K, dist, r, contour,
                   observed_hull, observed_area, centroid_norm, faces, near_rim)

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
        errors = []
        for vertices, outline in ((predicted, self.observed_hull), (obs_poly, predicted)):
            points = vertices.reshape(-1, 2)
            if self.rim_mask is not None:
                h, w = self.rim_mask.shape
                u, v = np.clip(np.rint(points).astype(int), 0, [w - 1, h - 1]).T
                points = points[self.rim_mask[v, u] == 0]
            if len(points) < 2:
                return float("inf")
            errors.extend(abs(cv2.pointPolygonTest(outline, (float(x), float(y)), True)) for x, y in points)
        return float(max(errors))

    def centroid_xy_at_z(self, z):
        ray = self.projection[:, :3].T @ np.array([self.centroid_norm[0], self.centroid_norm[1], 1.0])
        if abs(ray[2]) < 1e-6:
            return None
        depth = (z - self.origin[2]) / ray[2]
        if not np.isfinite(depth) or depth <= 0:
            return None
        return (self.origin + depth * ray)[:2]


def _fit_on_table(views, edge, support_plane):
    """仅供显式 --on-table 的已知平面约束，拟合 XY 和偏航。"""
    a, b = views
    xy = [v.centroid_xy_at_z(support_plane + .65 * edge) for v in views]
    if any(point is None for point in xy):
        return None
    cx, cy = np.mean(xy, axis=0)
    sz = support_plane

    def loss(params):
        _, cube = _cube_vertices(*params[:2], sz, params[2], edge)
        ious = [v.silhouette_iou(cube) for v in views]
        return -(np.mean(ious) + .5 * min(ious))

    coarse = sorted((loss([cx, cy, yaw]), yaw) for yaw in range(0, 90, 10))
    seeds = []
    for _, yaw in coarse:
        if all(abs((yaw - previous + 45.) % 90. - 45.) > 15. for previous in seeds):
            seeds.append(yaw)
        if len(seeds) == 3:
            break
    polished = []
    for yaw in seeds:
        initial = np.array([cx, cy, yaw])
        simplex = np.vstack((initial, initial + np.diag([.1 * edge, .1 * edge, 8.])))
        res = minimize(loss, initial, method="Nelder-Mead",
                       options={"initial_simplex": simplex, "xatol": .15, "fatol": 1e-4, "maxiter": 200})
        px, py, yaw = map(float, res.x)
        yaw %= 90.
        top, cube = _cube_vertices(px, py, sz, yaw, edge)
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
            "center_xy_mm": [px, py],
            "center_xyz_mm": [px, py, sz + edge / 2.0],
            "top_z_mm": sz + edge,
            "support_z_mm": sz,
            "yaw_deg": yaw,
            "min_ray_angle_deg": min_angle,
            "max_reprojection_error_px": boundary_err,
            "silhouette_iou": float(overlap),
            "method": "table_silhouette",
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


def _upright_axes(rotation):
    """立方体有 24 个等价坐标系，取最朝上的面作为顶面。"""
    z = int(np.argmax(np.abs(rotation[2])))
    normal = rotation[:, z] * np.sign(rotation[2, z])
    side = rotation[:, (z + 1) % 3]
    return np.column_stack((side, np.cross(normal, side), normal))


def _outline_corners(view):
    """由各长边中段的像素拟合交点，减小形态学开运算把尖角磨圆后的测高偏差。"""
    polygon = cv2.approxPolyDP(view.observed_hull, .009 * cv2.arcLength(view.observed_hull, True),
                               True).reshape(-1, 2).astype(float)
    samples = view.contour.reshape(-1, 2)
    lines = []
    for a, b in zip(polygon, np.roll(polygon, -1, axis=0)):
        delta = b - a
        t = (samples - a) @ delta / (delta @ delta)
        normal = np.array([-delta[1], delta[0]]) / np.linalg.norm(delta)
        points = samples[(t > .1) & (t < .9) & (np.abs((samples - a) @ normal) < 3.5)]
        if len(points) >= 4:
            vx, vy, x, y = cv2.fitLine(points, cv2.DIST_HUBER, 0, .01, .01).ravel()
            normal = np.array([-vy, vx])
            a = np.array([x, y])
        lines.append(np.r_[normal, -a @ normal])
    intersections = np.cross(np.roll(lines, 1, axis=0), lines)
    use = np.abs(intersections[:, 2]) > .15
    refined = polygon.copy()
    refined[use] = intersections[use, :2] / intersections[use, 2:]
    return np.where((np.linalg.norm(refined - polygon, axis=1) < 8.)[:, None], refined, polygon)


def _oriented_seeds(views, polygons, edge):
    a, b = views
    # 两图的四边形可能从不同角开始。用已知边长做三维刚体拟合，保留每个角的高度。
    square = UNIT_CORNERS[:4, :2] * edge
    for (uv_a, xy_a), (uv_b, xy_b) in product(a.faces, b.faces):
        for shift in range(4):
            points = cv2.triangulatePoints(a.projection, b.projection, xy_a.T, np.roll(xy_b, shift, axis=0).T)
            if np.any(np.abs(points[3]) < 1e-9):
                continue
            xyz = (points[:3] / points[3]).T
            face = xyz.mean(axis=0)
            u, _, vt = np.linalg.svd(square.T @ (xyz - face), full_matrices=False)
            axes = u @ vt
            if np.max(np.linalg.norm(face + square @ axes - xyz, axis=1)) > .12 * edge:
                continue
            shape = square @ axes
            pixels = (uv_a, np.roll(uv_b, shift, axis=0))

            def reprojection(params):
                projected_face = face + params[:3] + shape @ cv2.Rodrigues(params[3:])[0].T
                return np.concatenate([(v.project(projected_face) - uv).ravel() for v, uv in zip(views, pixels)])

            fit = least_squares(reprojection, np.zeros(6), loss="soft_l1", max_nfev=30)
            # 双视角对应点的重投影误差和刚体外轮廓误差分别报告。
            corner_error = max(np.linalg.norm(v.project(xyz) - uv, axis=1).max()
                               for v, uv in zip(views, pixels))
            if not fit.success or corner_error > 4.:
                continue
            face = face + fit.x[:3]
            axes = axes @ cv2.Rodrigues(fit.x[3:])[0].T
            normal = np.cross(*axes)
            if normal @ (a.origin - face) < 0:
                normal = -normal
            center = face - normal * edge / 2
            yield center, np.column_stack((axes[0], np.cross(normal, axes[0]), normal)), "corners", corner_error

    # 同色顶面和侧面可能没有可用分界。普通视角的立方体剪影是去掉两个体对角点后的六边环。
    # 穷举环的起点与绕行方向，在另一视角核对每个 PnP 候选。
    ring = np.ascontiguousarray(UNIT_CORNERS[[0, 1, 5, 6, 7, 3]] * edge)
    for view, polygon in zip(views, polygons):
        if len(polygon) not in (5, 6):
            continue
        for winding in (polygon, polygon[::-1]):
            for shift in range(len(polygon)):
                image_pts = np.ascontiguousarray(np.roll(winding, shift, axis=0))
                # 五边形表示某个很短的投影边被简化掉了。
                rings = [ring] if len(polygon) == 6 else [np.delete(ring, i, axis=0) for i in range(6)]
                for model in rings:
                    ok, r, t = cv2.solvePnP(model, image_pts, view.intrinsics, view.distortion,
                                            flags=cv2.SOLVEPNP_EPNP)
                    if ok and np.isfinite(t).all() and t[2, 0] > edge / 2:
                        inverse = view.projection[:, :3].T
                        yield (inverse @ (t.ravel() - view.projection[:, 3]),
                               inverse @ cv2.Rodrigues(r)[0], "silhouette", None)


def _outline_matches(views, polygons, cube):
    correspondences = []
    for v, observed in zip(views, polygons):
        projected = v.project(cube).astype(np.float32)
        visible = cv2.convexHull(projected, returnPoints=False).ravel()
        distances = np.linalg.norm(observed[:, None] - projected[visible], axis=2)
        nearest = distances.argmin(axis=1)
        use = ((distances.argmin(axis=0)[nearest] == np.arange(len(observed))) &
               (distances.min(axis=1) < .15 * np.sqrt(v.observed_area)))
        correspondences.append((v, visible[nearest[use]], observed[use]))
    return correspondences


def _stereo_outline_error(matches):
    """同一物理顶点在两张图上的射线重投影误差，与整块外轮廓误差分别检查。"""
    mappings = [dict(zip(ids, uv)) for _, ids, uv in matches]
    common = sorted(mappings[0].keys() & mappings[1].keys())
    if len(common) < 3:
        return None
    pixels = [np.asarray([m[i] for i in common]) for m in mappings]
    views = [view for view, _, _ in matches]
    xy = [cv2.undistortPoints(uv[:, None], v.intrinsics, v.distortion).reshape(-1, 2).T
          for uv, v in zip(pixels, views)]
    points = cv2.triangulatePoints(views[0].projection, views[1].projection, *xy)
    if np.any(np.abs(points[3]) < 1e-9):
        return float("inf")
    xyz = (points[:3] / points[3]).T
    return max(np.linalg.norm(v.project(xyz) - uv, axis=1).max() for v, uv in zip(views, pixels))


def _rigid_cube_pose(views, edge):
    polygons = [_outline_corners(v) for v in views]
    local = UNIT_CORNERS * edge
    seeds = []
    for center, rotation, method, corner_error in _oriented_seeds(views, polygons, edge):
        rotation = _upright_axes(rotation)
        cube = center + local @ rotation.T
        overlap = min(v.silhouette_iou(cube) for v in views)
        if overlap > .67:
            seeds.append((overlap, center, rotation, method, corner_error))
    seeds.sort(key=lambda s: -s[0])
    solutions = []
    tried = []
    for overlap, center, rotation, method, corner_error in seeds:
        cube = center + local @ rotation.T
        # 去掉立方体对称造成的重复解，同时保留倾向相反的候选供歧义检查。
        if any(m == method and np.linalg.norm(prev[:, None] - cube, axis=2).min(axis=1).max() < 2.
               for m, prev in tried):
            continue
        tried.append((method, cube))
        if len(tried) > 6:
            break
        # 用两个轮廓的可见拐角共同精修六个自由度。略过被遮住或近乎重合的投影角。
        correspondences = _outline_matches(views, polygons, cube)

        def residual(params):
            xyz = center + params[:3] + local @ (cv2.Rodrigues(params[3:])[0] @ rotation).T
            return np.concatenate([(v.project(xyz)[ids] - uv).ravel() for v, ids, uv in correspondences])

        if method == "silhouette" and all(len(ids) >= 3 for _, ids, _ in correspondences):
            fit = least_squares(residual, np.zeros(6), loss="soft_l1", f_scale=1.5, max_nfev=35)
            fitted_center = center + fit.x[:3]
            fitted_rotation = _upright_axes(cv2.Rodrigues(fit.x[3:])[0] @ rotation)
            fitted_cube = fitted_center + local @ fitted_rotation.T
            fitted_overlap = min(v.silhouette_iou(fitted_cube) for v in views)
            if fit.success and fitted_overlap >= overlap:
                center, rotation, cube, overlap = fitted_center, fitted_rotation, fitted_cube, fitted_overlap

        if overlap < (MIN_CORNER_IOU if method == "corners" else MIN_SILHOUETTE_IOU):
            continue
        angle = _min_ray_angle_deg(views, cube)
        error = max(v.boundary_error_px(cube) for v in views)
        if angle < MIN_RAY_ANGLE_DEG or any(v.boundary_error_px(cube) > max(6., .10 * np.sqrt(v.observed_area))
                                            for v in views):
            continue
        if method == "silhouette":
            corner_error = _stereo_outline_error(_outline_matches(views, polygons, cube))
            if corner_error is not None and corner_error > 4.:
                continue
        pose = cube_geometry(center, rotation, edge)
        pose.update(method=method, silhouette_iou=overlap, max_outline_error_px=error,
                    max_reprojection_error_px=error if corner_error is None else float(corner_error),
                    min_ray_angle_deg=angle)
        solutions.append((overlap, pose, cube))
    if not solutions:
        raise CubePoseNotFound("双视角三角测量失败：检查视差、物块完整轮廓及实际关节角")
    solutions.sort(key=lambda s: -s[0])
    best, pose, cube = solutions[0]
    for score, _, other in solutions[1:]:
        if best - score < .012 and np.linalg.norm(other[:, None] - cube, axis=2).min(axis=1).max() > .13 * edge:
            raise CubePoseNotFound("双视角无法区分蓝块的倾斜方向")
    corners = next((s for s in solutions if s[1]["method"] == "corners"), None)
    silhouette = next((s for s in solutions if s[1]["method"] == "silhouette"), None)
    if corners and silhouette:
        chosen = silhouette if silhouette[0] >= corners[0] + MIN_SILHOUETTE_IOU_GAIN else corners
        pose = chosen[1]
        if pose["min_ray_angle_deg"] < COMPARE_BELOW_ANGLE_DEG:
            pose = dict(pose, small_angle_comparison={
                "corners_top_z_mm": corners[1]["top_z_mm"], "silhouette_top_z_mm": silhouette[1]["top_z_mm"],
                "corners_iou": corners[0], "silhouette_iou": silhouette[0],
            })
    return pose


def _render_compare_fallback(first, second, edge_mm, *, rim_masks=(None, None),
                             valid_masks=(None, None), clutter_masks=(None, None),
                             blue_masks=(None, None), pink_frame_3d=None, task=None, table_z=None):
    from .render_compare import RenderView, solve_render_compare_pose

    render_views = []
    for (frame, contour, cam), rmask, vmask, cmask, bmask in zip(
        (first, second), rim_masks, valid_masks, clutter_masks, blue_masks, strict=True
    ):
        if bmask is None:
            bmask = np.zeros(frame.shape[:2], np.uint8)
            cv2.drawContours(bmask, [np.asarray(contour, np.int32)], -1, 255, -1)
        render_views.append(
            RenderView.build(
                frame,
                bmask,
                cam,
                valid_mask=vmask,
                clutter_mask=cmask,
                pink_mask=rmask,
                pink_frame_3d=pink_frame_3d,
                task=task,
                table_z=table_z,
            )
        )
    return solve_render_compare_pose(
        tuple(render_views),
        edge_mm,
        pink_frame_3d=pink_frame_3d,
        table_z=table_z,
        min_ray_angle_deg=MIN_RAY_ANGLE_DEG,
        min_iou=MIN_CORNER_IOU,
    )


def triangulate_cube(first, second, edge_mm, *, support_plane=None, rim_masks=(None, None),
                     valid_masks=(None, None), clutter_masks=(None, None), blue_masks=(None, None),
                     exclude_masks=(None, None), prefer_render_compare: bool = False,
                     pink_frame_3d=None, task=None, table_z=None):
    """每个视角输入 (原始 BGR 图, 框内蓝块轮廓, camera_at 返回的相机)，输出基座系位姿。"""
    if not np.isfinite(edge_mm) or edge_mm <= 0:
        raise ValueError("蓝块边长必须为正")
    views = tuple(_View.from_frame(*view, rim_mask=mask)
                  for view, mask in zip((first, second), rim_masks, strict=True))
    has_clutter = any(
        cmask is not None and int(np.count_nonzero(cmask)) >= max(250, int(0.08 * view.observed_area))
        for cmask, view in zip(clutter_masks, views, strict=True)
    )
    has_finger_occlusion = False
    render_valid_masks = list(valid_masks)
    render_clutter_masks = list(clutter_masks)
    for index, (emask, bmask, view) in enumerate(zip(exclude_masks, blue_masks, views, strict=True)):
        if emask is None or not np.any(emask):
            continue
        near_fingers = cv2.dilate((emask > 0).astype(np.uint8), np.ones((7, 7), np.uint8)) > 0
        if bmask is None:
            bmask = np.zeros(emask.shape, np.uint8)
            cv2.drawContours(bmask, [np.asarray(view.contour, np.int32)], -1, 255, -1)
        if np.any(near_fingers & (bmask > 0)):
            has_finger_occlusion = True
        # 夹指遮挡在渲染时不计入轮廓误差，包括与粉框投影重合的区域。
        valid = valid_masks[index]
        clutter = clutter_masks[index]
        if valid is not None:
            render_valid_masks[index] = (valid > 0) & ~near_fingers
        render_clutter_masks[index] = near_fingers if clutter is None else near_fingers | (clutter > 0)
    rc_kwargs = dict(
        rim_masks=rim_masks,
        valid_masks=tuple(render_valid_masks),
        clutter_masks=tuple(render_clutter_masks),
        blue_masks=blue_masks,
        pink_frame_3d=pink_frame_3d,
        task=task,
        table_z=table_z if table_z is not None else support_plane,
    )
    if has_clutter or has_finger_occlusion or prefer_render_compare:
        # 检测到绿色等未知杂物紧邻遮挡蓝块时，直接优先走抗遮挡 6D 渲染对齐，避免传统凸包 IoU 被杂物推偏。
        free = _render_compare_fallback(first, second, edge_mm, **rc_kwargs)
        if free is None:
            if has_finger_occlusion:
                raise CubePoseNotFound("夹指遮挡下双视角无法唯一确定蓝块位姿")
            free = _rigid_cube_pose(views, edge_mm)
    else:
        try:
            free = _rigid_cube_pose(views, edge_mm)
        except CubePoseNotFound:
            free = _render_compare_fallback(first, second, edge_mm, **rc_kwargs)
            if free is None:
                raise
        # 若传统角点解给出明显穿入桌面的物理非法高度（> 6 mm），用带桌面物理约束的 6D 渲染对齐复算。
        if support_plane is None and table_z is not None:
            verts = (
                np.asarray(free["center_xyz_mm"], float)
                + edge_mm * (UNIT_CORNERS @ np.asarray(free["rotation_base_from_cube"], float).T)
            )
            if float(verts[:, 2].min()) < float(table_z) - 6.0:
                rc = _render_compare_fallback(first, second, edge_mm, **rc_kwargs)
                if rc is not None:
                    free = rc
    if support_plane is None:
        return free
    if not np.isfinite(support_plane):
        raise ValueError("已知支撑面高度必须为有限数")
    if np.ptp(free["top_z_range_mm"]) > 5.0:
        raise ValueError("蓝块顶面有明显高差，与 --on-table 的平放条件不符")
    raw_height = free["top_z_mm"] - support_plane
    if free["support_z_mm"] - support_plane > 5.0:
        raise ValueError(f"自由测高为 {raw_height:.1f} mm，蓝块可能垫高，请核查贴桌条件")
    tabletop = _fit_on_table(views, edge_mm, support_plane)
    if tabletop is None:
        raise ValueError(f"贴桌模型与双视角轮廓不符，自由测高为 {raw_height:.1f} mm")
    tabletop["free_top_z_mm"] = free["top_z_mm"]
    tabletop["free_method"] = free["method"]
    yaw = np.deg2rad(tabletop["yaw_deg"])
    rotation = cv2.Rodrigues(np.array([0., 0., yaw]))[0]
    tabletop.update(cube_geometry(tabletop["center_xyz_mm"], rotation, edge_mm))
    tabletop["support_z_mm"] = float(support_plane)
    return tabletop
