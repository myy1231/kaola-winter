"""静止、水平放置的正方体：用两个已标定的腕部视角重建顶面四角（基座系，mm）。"""

from dataclasses import dataclass
from itertools import product

import cv2
import numpy as np


def full_cube_contour(frame, selected, vision):
    """用粉框内已选蓝块作为种子，恢复抬高后在图像上越过框边的顶角。"""
    from .contour_localization import clean_mask
    from .hsv_segmentation import segment_colors

    blue = clean_mask(segment_colors(frame, vision, colors=("blue",))["blue"])
    moments = cv2.moments(selected)
    seed = (moments["m10"] / moments["m00"], moments["m01"] / moments["m00"])
    contours, _ = cv2.findContours(blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for contour in contours:
        if cv2.pointPolygonTest(contour, seed, False) >= 0:
            x, y, w, h = cv2.boundingRect(contour)
            if x > 0 and y > 0 and x + w < blue.shape[1] and y + h < blue.shape[0]:
                return contour
    raise ValueError("蓝块轮廓被画面截断或无法与粉框内目标对应")


def _face_candidates(frame, contour):
    """从蓝块轮廓及内部亮暗分区提取四边形，保留实际图像角点。"""
    x, y, w, h = cv2.boundingRect(contour)
    mask = np.zeros((h, w), np.uint8)
    cv2.drawContours(mask, [contour - np.array([x, y], np.int32)], -1, 255, -1)
    crop = frame[y:y + h, x:x + w]
    brightness = cv2.GaussianBlur(crop.max(axis=2), (5, 5), 0)
    threshold, _ = cv2.threshold(brightness[mask > 0], 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    faces = []
    for part in (mask, mask * (brightness > threshold), mask * (brightness <= threshold)):
        contours, _ = cv2.findContours(part, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            continue
        region = max(contours, key=cv2.contourArea)
        if cv2.contourArea(region) < 0.30 * cv2.contourArea(contour):
            continue
        hull = cv2.convexHull(region)
        quad = cv2.approxPolyDP(hull, 0.02 * cv2.arcLength(hull, True), True)
        if len(quad) != 4 or cv2.contourArea(region) < 0.85 * cv2.contourArea(quad):
            continue
        corners = (quad.reshape(4, 2) + [x, y]).astype(np.float32)
        refined = cv2.cornerSubPix(gray, corners.copy(), (5, 5), (-1, -1),
                                   (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 25, 0.05))
        close = np.linalg.norm(refined - corners, axis=1) <= 6
        corners[close] = refined[close]
        faces.append(corners.astype(float))
    if not faces:
        raise ValueError("蓝块顶面缺少可匹配的四角")
    return faces


@dataclass
class _View:
    projection: np.ndarray
    origin: np.ndarray
    intrinsics: np.ndarray
    distortion: np.ndarray
    rotation: np.ndarray
    contour: np.ndarray
    faces: list

    @classmethod
    def from_frame(cls, frame, contour, cam):
        if list(frame.shape[1::-1]) != list(cam["image_size"]):
            raise ValueError("双视角图片分辨率与相机标定不一致")
        r = np.asarray(cam["rvec"], float)
        R = cv2.Rodrigues(r)[0]
        t = np.asarray(cam["t_mm"], float).reshape(3)
        K, dist = np.asarray(cam["K"], float), np.asarray(cam["dist"], float)
        faces = []
        for uv in _face_candidates(frame, contour):
            xy = cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist).reshape(-1, 2)
            faces.append((uv, xy))
        return cls(np.column_stack((R, t)), -R.T @ t, K, dist, r, contour, faces)

    def project(self, xyz):
        return cv2.projectPoints(xyz, self.rotation, self.projection[:, 3],
                                 self.intrinsics, self.distortion)[0].reshape(-1, 2)

    def silhouette_iou(self, cube):
        predicted = cv2.convexHull(self.project(cube).astype(np.float32))
        observed = cv2.convexHull(self.contour.astype(np.float32))
        intersection, _ = cv2.intersectConvexConvex(predicted, observed)
        union = cv2.contourArea(predicted) + cv2.contourArea(observed) - intersection
        return max(0., intersection) / max(union, 1.)


def _match(views, pixels, normalized, edge):
    a, b = views
    points = cv2.triangulatePoints(a.projection, b.projection, normalized[0].T, normalized[1].T)
    if np.any(np.abs(points[3]) < 1e-9):
        return None
    xyz = (points[:3] / points[3]).T
    if not np.isfinite(xyz).all():
        return None
    rays = []
    for view in views:
        if np.min(xyz @ view.projection[2, :3] + view.projection[2, 3]) <= 0:
            return None
        ray = xyz - view.origin
        rays.append(ray / np.linalg.norm(ray, axis=1, keepdims=True))
    cos_angles = np.abs(np.sum(rays[0] * rays[1], axis=1))
    min_angle = float(np.rad2deg(np.arccos(np.clip(max(cos_angles), 0., 1.))))
    if min_angle < 5.:
        return None

    # 拟合边长已知的水平正方形，排除侧面、交叉匹配及形状畸变的结果。
    center = xyz.mean(axis=0)
    square = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * (edge / 2)
    u, _, vt = np.linalg.svd(square.T @ (xyz[:, :2] - center[:2]))
    fitted_xy = square @ (u @ vt) + center[:2]
    top = np.column_stack((fitted_xy, np.full(4, center[2])))
    if max(np.linalg.norm(xyz - top, axis=1)) > 0.15 * edge:
        return None
    cube = np.vstack((top, top - [0, 0, edge]))
    errors = np.concatenate([np.linalg.norm(v.project(xyz) - uv, axis=1)
                             for v, uv in zip(views, pixels)])
    if errors.max() > 4.:
        return None
    overlap = min(view.silhouette_iou(cube) for view in views)
    if overlap < 0.78:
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
    }
    return score, pose


def triangulate_cube(first, second, edge_mm):
    """每个视角输入 (原始 BGR 图, 框内蓝块轮廓, camera_at 返回的相机)，输出基座系位姿。"""
    if not np.isfinite(edge_mm) or edge_mm <= 0:
        raise ValueError("蓝块边长必须为正")
    views = (_View.from_frame(*first), _View.from_frame(*second))
    matches = []
    for (uv_a, xy_a), (uv_b, xy_b) in product(views[0].faces, views[1].faces):
        # 两个视角都从上方观察水平顶面，沿轮廓的绕行方向一致，起始角点未知。
        for shift in range(4):
            match = _match(views, (uv_a, np.roll(uv_b, shift, axis=0)),
                           (xy_a, np.roll(xy_b, shift, axis=0)), edge_mm)
            if match is not None:
                matches.append(match)
    if not matches:
        raise ValueError("双视角三角测量失败：检查视差、角点可见性和两次拍摄时的实际关节角")
    matches.sort(key=lambda m: m[0])
    best_score, best = matches[0]
    for score, alternative in matches[1:]:
        distance = np.linalg.norm(np.subtract(best["center_xyz_mm"], alternative["center_xyz_mm"]))
        yaw_delta = abs((best["yaw_deg"] - alternative["yaw_deg"] + 45) % 90 - 45)
        if score - best_score < 1. and (distance > 0.1 * edge_mm or yaw_delta > 10.):
            raise ValueError("双视角角点对应存在多个位姿解")
    return best
