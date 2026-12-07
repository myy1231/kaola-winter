"""从当前观测预测换位后的框边可见性，候选关节轨迹由机械臂几何模型核验。"""

import cv2
import numpy as np

from kaola_vision.contour_localization import clean_mask, locate_color
from kaola_vision.hsv_segmentation import color_exclusion_mask, segment_colors
from kaola_vision.pipeline import analyze_frame
from kaola_vision.triangulation import CubeContourNotFound, MIN_RAY_ANGLE_DEG, full_cube_contour

from .geometry import ClippedFrameError, frame_pose_3d, pixel_to_base, touches_image_border, validate_path
from .wrist import camera_at

MAX_REOBSERVATIONS = 3


def _frame_outline(frame, color, cfg, camera, seg_model=None):
    """输出用于预测视野的四角。仅剩裁切边段时用边长估计画面外的范围。"""
    task = cfg["stage1_task"]
    vision = cfg.get("vision")
    if color == "blue":
        selected = analyze_frame(frame, vision, colors=("pink", "blue"), seg_model=seg_model)[2]["blue"].contour
        if selected is None:
            return None
        try:
            contour = full_cube_contour(frame, selected, vision, allow_clipped=True, seg_model=seg_model)
        except CubeContourNotFound:
            return None
        edge = float(task.get("cube_edge_mm", 40.))
        z = cfg["geometry"]["table_z_mm"] + edge / 2
        return _image_extent(contour, edge, z, camera)

    segment = segment_colors if seg_model is None else seg_model.segment_colors
    pink_colors = ("pink", "orange", "blue") if (vision and "orange" in vision) else ("pink", "blue")
    masks = segment(frame, vision, colors=pink_colors if color == "pink" else (color,))
    mask = masks[color]
    pink_instances = (
        seg_model.segment_instances(frame, vision, "pink")
        if color == "pink" and seg_model is not None and hasattr(seg_model, "segment_instances")
        else None
    )
    result = locate_color(
        mask,
        color,
        vision,
        blue_mask=masks.get("blue"),
        frame=frame,
        orange_mask=masks.get("orange"),
        instance_masks=pink_instances,
    )
    contour = result.contour
    if contour is None:
        if result.candidate_count != 0:
            return None
        contours, _ = cv2.findContours(clean_mask(mask), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        fragments = [c for c in contours if cv2.contourArea(c) > .001 * mask.size
                     and (color == "pink" or touches_image_border(c, camera["image_size"]))]
        if len(fragments) != 1:
            return None
        contour = fragments[0]

    side = float(task.get("frame_outer_mm", 120.))
    table = cfg["geometry"]["table_z_mm"]
    height = task.get("frame_height_mm", 10.)
    z = table + height / 2
    try:
        pose = frame_pose_3d(contour, camera, z, outer_mm=side)
    except ClippedFrameError:
        pose = None
    if pose is not None:
        (x, y), (w, h), angle = pose["center_xy_mm"], pose["size_mm"], pose["angle_deg"]
        # 完整轮廓用实测方向；裁切轮廓的尺寸由已知边长给出。
        if min(w, h) >= .65 * side and max(w, h) <= 1.4 * side:
            xy = cv2.boxPoints(((x, y), (side, side), angle))
            return np.column_stack((xy, np.full(4, table + height)))

    # 稀疏边段只用于选视角。依据触及的画面边界，向外扩展一个预计可见边长。
    if color != "pink" and not touches_image_border(contour, camera["image_size"]):
        return None
    return _image_extent(contour, side, z, camera)


def _image_extent(contour, side, z, camera):
    """只用于选视角：按实物尺寸在触边方向补足包围框，再反投影到估计高度。"""
    x, y, w, h = cv2.boundingRect(contour)
    lower = np.array([x, y], float)
    upper = lower + [w - 1, h - 1]
    limit = np.asarray(camera["image_size"]) - 1
    center = pixel_to_base((lower + upper) / 2, z, camera, camera["image_size"])
    scale_points = center + np.array([[-.5, 0, 0], [.5, 0, 0], [0, -.5, 0], [0, .5, 0]]) * side
    projected = _project(scale_points, camera)
    if projected is None:
        return None
    span = np.ptp(projected, axis=0)
    extension = np.maximum(.25 * span, span - (upper - lower))
    low_edge, high_edge = lower <= 1, upper >= limit - 1
    hidden = np.maximum(0., span - (upper - lower))
    both_sides = .5 * hidden * ~(low_edge | high_edge)
    lower -= extension * low_edge + both_sides
    upper += extension * high_edge + both_sides
    u0, v0 = lower
    u1, v1 = upper
    return np.array([pixel_to_base(uv, z, camera, camera["image_size"], allow_outside=True)
                     for uv in ((u0, v0), (u1, v0), (u1, v1), (u0, v1))])


def _project(points, camera):
    r, t = camera["rvec"], camera["t_mm"]
    if np.min(points @ cv2.Rodrigues(r)[0][2] + t[2]) <= 0:
        return None
    uv = cv2.projectPoints(points, r, t, np.asarray(camera["K"]), np.asarray(camera["dist"]))[0]
    return uv.reshape(-1, 2)


def _camera_origin(camera):
    return -cv2.Rodrigues(camera["rvec"])[0].T @ camera["t_mm"]


def frame_recovery_targets(frame, cfg, joints, color, keep_colors, *, seg_model=None):
    """从一次停稳观测估计缺边框和仍需保留在视野内的框。"""
    camera = camera_at(cfg, joints)
    if list(frame.shape[1::-1]) != list(camera["image_size"]):
        return None
    outline = _frame_outline(frame, color, cfg, camera, seg_model)
    if outline is None and color == "blue":
        # 无法唯一对应蓝色碎片时，用粉框定位搜索区域，避免追随同色夹爪。
        color = "pink"
        outline = _frame_outline(frame, color, cfg, camera, seg_model)
    if outline is None:
        return None
    keep = [_frame_outline(frame, name, cfg, camera, seg_model) for name in keep_colors if name != color]
    return outline, [other for other in keep if other is not None]


def choose_recovery_joints(cfg, current, bounds, targets, visited, *, first_q=None, target_xyz=None,
                           return_to=None, required_color=None):
    """用腕部相机投影选可见边界更多的高位，输出可直接从当前姿态插值到达的关节角。"""
    outline, keep = targets
    fractions = np.linspace(0., 1., 21)[1:]
    all_edges = [outline, *keep]
    samples = np.vstack([corners[:, None, :] + fractions[None, :, None] *
                         (np.roll(corners, -1, axis=0) - corners)[:, None, :]
                         for corners in all_edges]).reshape(-1, 3)
    width, height = cfg["image_size"]
    size = np.array([width, height])
    if return_to is None:
        return_to = first_q
    first_origin = _camera_origin(camera_at(cfg, first_q)) if first_q is not None else None

    finger_distance = None
    if required_color == "blue":
        excluded = color_exclusion_mask((height, width), (cfg.get("vision") or {}).get("blue"))
        if excluded is not None:
            finger_distance = cv2.distanceTransform(cv2.bitwise_not(excluded), cv2.DIST_L2, 3)

    def visibility(camera):
        uv = _project(samples, camera)
        if uv is None:
            return None
        margin = np.minimum(uv, size - 1 - uv).min(axis=1).reshape(len(all_edges), -1)
        if finger_distance is not None:
            pixels = np.rint(np.clip(uv[:margin.shape[1]], 0, size - 1)).astype(int)
            margin[0] = np.minimum(margin[0], finger_distance[pixels[:, 1], pixels[:, 0]])
        visible = np.clip(margin / 18., 0., 1.).mean(axis=1)
        return visible, margin[0].min()

    current_camera = camera_at(cfg, current)
    baseline = visibility(current_camera)
    current_origin = _camera_origin(current_camera)
    # 只在现有高位附近微调俯仰和底座，并复用已配置的抬高姿态。
    anchor = first_q if first_q is not None else visited[0]
    elevations = [np.zeros(5)]
    elevations += [np.asarray(offset, float) for offset in cfg["stage1_task"].get("observation_offsets_deg", [])
                   if offset[0] == 0 and offset[1] < 0]
    candidates = []
    for elevation in elevations:
        for pan in (0., -9., 9., -18., 18., -24., 24.):
            for pitch in (0., -8., 8., -16., 16.):
                q = anchor + elevation + [pan, 0., 0., pitch, 0.]
                if np.any(q < bounds[0]) or np.any(q > bounds[1]):
                    continue
                if any(np.max(np.abs(q - tried)) < 4. for tried in visited):
                    continue
                camera = camera_at(cfg, q)
                if first_origin is not None:
                    origins = np.array([first_origin, _camera_origin(camera)])
                    rays = target_xyz - origins
                    theta = np.degrees(np.arctan2(np.linalg.norm(np.cross(*rays)), rays[0] @ rays[1]))
                    uv = _project(target_xyz.reshape(1, 3), camera)
                    if theta < MIN_RAY_ANGLE_DEG + 1 or uv is None or np.any(uv < 10) or np.any(uv > size - 11):
                        continue
                predicted = visibility(camera)
                if predicted is None:
                    continue
                visible, margin = predicted
                if required_color is not None and margin < 10.:
                    continue
                if visible[0] < .55 or np.any(visible[1:] < .50):
                    continue
                if baseline is not None and baseline[0][0] < .98 and visible[0] < baseline[0][0] + .02:
                    continue
                # 视野中本就看得到模型四边时，换一个角度重拍，实际遮挡由新照片核验。
                viewpoint = 0.
                if baseline is not None and baseline[0][0] >= .98:
                    shift = np.linalg.norm(_camera_origin(camera) - current_origin)
                    viewpoint = .002 * min(shift, 60.)
                cost = (2 * visible[0] + visible[1:].sum() + .001 * np.clip(margin, -150, 50)
                        + viewpoint - .003 * np.max(np.abs(q - current)))
                candidates.append((cost, q))
    for _, q in sorted(candidates, key=lambda item: item[0], reverse=True):
        try:
            validate_path(cfg, current, q, label="补拍观察位", bounds=bounds)
            if return_to is not None:
                validate_path(cfg, q, return_to, label="补拍返回观察位", bounds=bounds)
        except ValueError:
            continue
        return q
    return None
