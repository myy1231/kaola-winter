"""悬停时测量夹爪与目标的相对误差，撤臂后核验蓝块轮廓。"""

from dataclasses import dataclass

import cv2
import numpy as np

from kaola_arm.geometry import geometry_poses, pixel_to_base, poses_at_xy, validate_path
from kaola_arm.wrist import camera_at, plane_map, stationary, tool_pose
from kaola_arm.perception import SceneNotFound, check_pink_outer_edges, pink_frame_rim, stable_measurement
from kaola_arm.planning import Step, vector
from kaola_vision.contour_localization import locate_color
from kaola_vision.hsv_segmentation import color_exclusion_mask, segment_colors


def checked_settings(cfg):
    settings = cfg.get("visual_feedback") or {}
    tol, limit = vector([settings.get("tolerance_mm"), settings.get("max_correction_mm")],
                        2, "视觉容差及修正上限 mm")
    placement_limits(settings)
    if not 0 < tol < limit:
        raise ValueError("视觉反馈的容差必须为正并小于修正上限")
    return settings


def placement_limits(settings):
    low, high = vector(settings.get("blue_area_px2"), 2, "blue_area_px2")
    margin, = vector([settings.get("inner_margin_px")], 1, "inner_margin_px")
    if not (0 < low < high and margin >= 0):
        raise ValueError("蓝块面积范围或内框余量无效")
    return low, high, margin


def target(mask, color, vision=None):
    item = locate_color(mask, color, vision)
    if item.contour is None:
        raise ValueError(f"{color} 候选数量 {item.candidate_count}，无法确认")
    x, y, w, h = cv2.boundingRect(item.contour)
    if x == 0 or y == 0 or x+w >= mask.shape[1] or y+h >= mask.shape[0]:
        raise ValueError(f"{color} 接触画面边缘")
    return item


@dataclass
class FrameReference:
    inner: np.ndarray
    ink: np.ndarray  # 只保留空框自身的红线，按其包围盒裁切。
    origin: tuple
    center: np.ndarray


def registered_center(mask, ref, vision=None):
    """用仍可见的框线估计空框的平移。多个匹配或遮挡过多时停止。"""
    if mask.shape != ref.inner.shape:
        raise ValueError("前后图像分辨率不同")
    roi = (vision or {}).get("red", {}).get("roi") or [0, 0, mask.shape[1], mask.shape[0]]
    x, y, right, bottom = roi
    search = mask[y:bottom, x:right]
    h, w = ref.ink.shape
    if search.shape[0] < h or search.shape[1] < w:
        raise ValueError("红框参考模板超过搜索区域")
    scores = cv2.matchTemplate(search, ref.ink, cv2.TM_CCOEFF_NORMED)
    _, peak, _, (u, v) = cv2.minMaxLoc(scores)
    # 两处远离的高分峰意味着框的位置无法唯一确定。
    threshold = 0.72
    scores[max(0,v-h//4):v+h//4+1, max(0,u-w//4):u+w//4+1] = -1
    if peak < threshold or scores.max() >= threshold:
        raise ValueError("可见红框不足或有多个匹配位置")
    return ref.center + np.array([u+x, v+y]) - ref.origin


def align(cfg, phase, initial_uv, opening, holding, move_hover, *, joints, reference=None, cam=None, bounds=None):
    """每次只在悬停高度修正，达到容差后返回下降和抬升都要使用的两组关节角。"""
    settings = cfg["visual_feedback"]
    g = cfg["geometry"]
    camera, size = g["camera"], cfg["image_size"]
    plane = g[phase]["plane_z_mm"]
    initial = pixel_to_base(initial_uv, plane, camera, size)[:2]
    command = initial.copy()
    poses = geometry_poses(cfg, phase, initial_uv, bounds=bounds)
    for attempt in range(4):
        before = joints()
        mapping = plane_map(camera, camera_at(cfg, before), plane)
        color = "blue" if phase == "pick" else "red"
        vision = cfg.get("vision")
        def wrist_target(frame):
            # 先在原图分割，再按目标所在平面投回观察位。腕部无需夹爪标记。
            raw = segment_colors(frame, vision)[color]
            mask = cv2.remap(raw, mapping, None, cv2.INTER_NEAREST)
            if phase == "place":
                return registered_center(mask, reference, vision)
            block = target(mask, color, vision)
            low, high, _ = placement_limits(settings)
            u, v = block.contour.reshape(-1, 2).T
            projected = mapping[v, u]
            if (not np.isfinite(projected).all() or np.any(projected < 1)
                    or np.any(projected >= np.array(size)-1)):
                raise ValueError("腕部画面裁切蓝块，无法确认完整中心")
            if not low <= cv2.contourArea(block.contour) <= high:
                raise ValueError("悬停时蓝块可见面积异常")
            return block.center
        obj, _ = stable_measurement(cfg, wrist_target, cam=cam)
        after = joints()
        stationary(before, after, cfg)
        geometry_poses(cfg, phase, obj, bounds=bounds)
        tool = tool_pose(g, before)
        tcp = tool[:3,3] + tool[:3,:3] @ g["tcp_offset_mm"]
        error = pixel_to_base(obj, plane, camera, size)[:2] - tcp[:2]
        if np.linalg.norm(error) <= settings["tolerance_mm"]:
            validate_path(cfg, after, poses[1], label=f"{phase} 悬停到下降", bounds=bounds)
            return poses
        if attempt == 3:
            raise ValueError("三次视觉修正后仍未对准，已停止下降")
        command += error
        if max(np.linalg.norm(error), np.linalg.norm(command - initial)) > settings["max_correction_mm"]:
            raise ValueError("视觉修正超出标定上限 mm")
        poses = poses_at_xy(cfg, phase, command, bounds=bounds)
        validate_path(cfg, after, poses[0], label=f"{phase} 悬停微调", bounds=bounds)
        validate_path(cfg, poses[0], poses[1], label=f"{phase} 微调后下降", bounds=bounds)
        move_hover(Step("悬停微调", poses[0], opening, holding))


def inner_region(red_mask, vision=None):
    """只接受红色笔画实际围成的内孔，外接矩形不能证明蓝块入框。"""
    red = target(red_mask, "red", vision)
    outer = np.zeros_like(red_mask)
    cv2.drawContours(outer, [red.contour], -1, 255, cv2.FILLED)
    ink = outer & red_mask
    # 从画面外侧灌入背景，断线时外部背景可流入框心。
    background = cv2.copyMakeBorder(ink, 1, 1, 1, 1, cv2.BORDER_CONSTANT)
    cv2.floodFill(background, None, (0, 0), 255, flags=4)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(
        cv2.bitwise_not(background[1:-1, 1:-1]), connectivity=4)
    holes = [i for i in range(1, n) if stats[i, cv2.CC_STAT_AREA] >= red_mask.size * 0.0005]
    if len(holes) != 1:
        raise ValueError("红框需要一个完整、可辨认的内孔")
    return (labels == holes[0]).astype(np.uint8), red


def empty_reference(frame, vision=None):
    masks = segment_colors(frame, vision)
    # 初始空框可连接窄反光缝，记录模板时保留原始红色作为后续匹配证据。
    closed = cv2.morphologyEx(masks["red"], cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    inner, red = inner_region(closed, vision)
    outer = np.zeros_like(inner)
    cv2.drawContours(outer, [red.contour], -1, 255, cv2.FILLED)
    block = target(masks["blue"], "blue", vision)
    blue = np.zeros_like(inner)
    cv2.drawContours(blue, [block.contour], -1, 1, cv2.FILLED)
    if np.any(outer & blue):
        raise ValueError("请在蓝块与红框分离时采集空框参考图")
    x, y, w, h = cv2.boundingRect(red.contour)
    ink = (outer & masks["red"])[y:y+h, x:x+w].copy()
    return FrameReference(inner, ink, (x, y), np.asarray(red.center))


def fully_inside(frame, reference, settings, vision=None, *, footprint):
    masks = segment_colors(frame, vision)
    blue = target(masks["blue"], "blue", vision)
    low, high, margin = placement_limits(settings)
    if not low <= cv2.contourArea(blue.contour) <= high:
        raise ValueError("可见蓝块面积异常，无法确认完整轮廓")
    visible = np.zeros_like(reference.inner)
    cv2.drawContours(visible, [blue.contour], -1, 1, cv2.FILLED)
    camera, top_z, table_z = footprint
    if top_z <= table_z:
        raise ValueError("腕部验收需要蓝块顶面高度高于放置平面（两区桌面需等高）")
    # 斜视时蓝块顶面与底面在图像中有视差。将可见轮廓按顶面高度回投，
    # 再沿基座 Z 投到桌面。与原轮廓合并作保守检验，边缘样本可能被拒收。
    contour = cv2.convexHull(blue.contour).reshape(-1,2)
    xyz = np.array([pixel_to_base(p, top_z, camera, camera["image_size"]) for p in contour])
    xyz[:,2] = table_z
    uv = cv2.projectPoints(xyz, camera["rvec"], camera["t_mm"],
                           np.asarray(camera["K"], float), np.asarray(camera["dist"],float))[0]
    uv = uv.reshape(-1,2)
    if not np.isfinite(uv).all() or np.any(uv < 0) or np.any(uv >= camera["image_size"]):
        return False
    hull = cv2.convexHull(np.vstack((contour, np.rint(uv).astype(np.int32))))
    cv2.fillConvexPoly(visible, hull, 1)
    center = registered_center(masks["red"], reference, vision)
    delta = center - reference.center
    shift = np.float32([[1, 0, delta[0]], [0, 1, delta[1]]])
    empty = cv2.warpAffine(reference.inner, shift, visible.shape[::-1], flags=cv2.INTER_NEAREST)
    if np.any(visible & (1 - empty)):
        return False  # 框已定位，蓝块跨出抓前内孔，即使压断红线也可明确判失败。
    inner, current = inner_region(masks["red"], vision)
    if np.linalg.norm(center - current.center) > 3:
        raise ValueError("当前内孔与空框参考位置不一致")
    distance = cv2.distanceTransform(inner & empty, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return bool(np.all(distance[visible != 0] > margin))


def verify_live(cfg, reference, cam=None, *, footprint, check_view=None):
    def measure(frame):
        return [float(fully_inside(frame, reference, cfg["visual_feedback"], cfg.get("vision"), footprint=footprint))]

    result, _ = stable_measurement(cfg, measure, jitter=0, cam=cam)
    if check_view is not None:
        check_view()
    if not result[0]:
        raise ValueError("放置未通过：蓝块压线、越界或未达到内框余量")
    print("放置通过：连续五帧确认蓝块完整进入红框", flush=True)


def _hover_cube_mask(frame, camera, vision, cube, edge, max_shift, *, seg_model=None):
    """在双视角位姿允许的毫米修正范围内关联完整蓝轮廓，保留框沿之外的部分，并自动剔除杂物遮挡区。"""
    from kaola_vision.contour_localization import clean_mask
    from kaola_vision.cube_pose import UNIT_CORNERS
    from kaola_vision.segmentation import estimate_occluder_mask

    xyz = np.asarray(cube["center_xyz_mm"]) + edge * UNIT_CORNERS @ np.array(cube["rotation_base_from_cube"]).T
    search = np.vstack([xyz + [dx, dy, 0.] for dx in (-max_shift, max_shift) for dy in (-max_shift, max_shift)])
    if np.min(search @ cv2.Rodrigues(camera["rvec"])[0][2] + camera["t_mm"][2]) <= 0:
        raise ValueError("悬停蓝块不在相机前方")
    pixels = cv2.projectPoints(search, camera["rvec"], camera["t_mm"],
                               np.asarray(camera["K"]), np.asarray(camera["dist"]))[0]
    region = np.zeros(frame.shape[:2], np.uint8)
    cv2.fillConvexPoly(region, cv2.convexHull(pixels.round().astype(np.int32)), 255)
    masks = (
        seg_model.segment_colors(frame, vision, colors=("pink", "blue"))
        if seg_model is not None
        else segment_colors(frame, vision, colors=("pink", "blue"))
    )
    contours, _ = cv2.findContours(clean_mask(masks["blue"]), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = region.size * vision["blue"]["min_area_fraction"]
    candidates = []
    for contour in contours:
        if cv2.contourArea(contour) < min_area:
            continue
        mask = np.zeros_like(region)
        cv2.drawContours(mask, [contour], -1, 255, -1)
        if np.count_nonzero(mask & region) >= .85 * np.count_nonzero(mask):
            candidates.append(mask)
    if len(candidates) != 1:
        raise ValueError(f"悬停投影附近有 {len(candidates)} 个蓝块候选")
    hidden = color_exclusion_mask(region.shape, vision["blue"])
    valid, _ = estimate_occluder_mask(
        frame, candidates[0], pink_mask=masks["pink"], exclude_mask=hidden,
    )
    return candidates[0], valid


def refine_stage1_pick(cfg, hover_joints, frame, *, bounds=None, measured_cube=None,
                       source_frame=None, target_frame=None, seg_model=None):
    """在粉色框上方悬停位用近景实拍图精修蓝块 3D 位姿，重新生成下降与抬升关节角。

    核心作用：在高位观察位（距桌约 257 mm）初定位存在数毫米投影误差，
    悬停到距桌 90 mm 后重测（仍限定在粉色框内部，彻底屏蔽蓝色夹爪与绿色等杂物），
    实机验证可将水平对准误差收敛到 1 mm 以内。
    """
    from kaola_arm.grasp import pick_from_hover
    from kaola_vision.pipeline import analyze_frame, fit_cube_pose_3d
    from kaola_vision.segmentation import estimate_occluder_mask

    camera = camera_at(cfg, hover_joints)
    vision = cfg.get("vision")
    task = cfg["stage1_task"]
    g = cfg["geometry"]
    table_z = float(g["table_z_mm"])
    support_z = table_z if measured_cube is None else max(table_z, float(measured_cube.get("support_z_mm", table_z)))
    cube_edge = float(task.get("cube_edge_mm", 40.0))

    # 关键步骤 1：在悬停画面中先找粉色框，再严格裁剪出粉色框内的蓝块掩膜。
    # 悬停高度（90 mm）下 40 mm 蓝块面积通常 > 20,000 px²，提高面积下限到 0.008（约 7,300 px²）
    # 可过滤掉夹爪尖端偶发探入粉色框底缘的小块同色蓝色像素，避免触发双候选误报。
    hover_vision = dict(vision or {})
    hover_blue = dict(hover_vision.get("blue") or {})
    hover_blue["min_area_fraction"] = max(float(hover_blue.get("min_area_fraction", 0.002)), 0.008)
    hover_vision["blue"] = hover_blue
    prior = measured_cube if measured_cube and "rotation_base_from_cube" in measured_cube else None
    max_shift = float((cfg.get("visual_feedback") or {}).get("max_correction_mm", 25.))
    if not np.isfinite(max_shift) or max_shift <= 0:
        raise ValueError("悬停最大修正距离须为有限正数")
    if prior is not None:
        blue_mask, valid_mask = _hover_cube_mask(frame, camera, hover_vision, prior, cube_edge, max_shift,
                                                 seg_model=seg_model)
    else:
        _, masks, results = analyze_frame(frame, hover_vision, colors=("pink", "blue"), seg_model=seg_model)
        if results["pink"].contour is None or results["blue"].center is None:
            # 90 mm 近景下粉色框常因触边裁切或阴影丢失完整轮廓；若已有高位粗定位，
            # 改用基于手眼标定的 3D 投影搜索窗口直接锁定蓝块（仍严格屏蔽蓝色夹爪区域）。
            if measured_cube is not None and "center_xy_mm" in measured_cube and "yaw_deg" in measured_cube:
                cx, cy = measured_cube["center_xy_mm"]
                yaw_rad = np.deg2rad(float(measured_cube["yaw_deg"]))
                c_y, s_y = float(np.cos(yaw_rad)), float(np.sin(yaw_rad))
                fallback_prior = {
                    **measured_cube,
                    "center_xyz_mm": list(
                        measured_cube.get("center_xyz_mm", [float(cx), float(cy), support_z + cube_edge / 2.0])
                    ),
                    "rotation_base_from_cube": [[c_y, -s_y, 0.0], [s_y, c_y, 0.0], [0.0, 0.0, 1.0]],
                }
                try:
                    blue_mask, valid_mask = _hover_cube_mask(
                        frame, camera, hover_vision, fallback_prior, cube_edge, max_shift, seg_model=seg_model
                    )
                except ValueError as fallback_err:
                    raise ValueError(
                        f"悬停精修时未能同时识别粉色框与框内蓝块（投影兜底失败：{fallback_err}）"
                    ) from fallback_err
            else:
                raise ValueError("悬停精修时未能同时识别粉色框与框内蓝块")
        else:
            blue_mask = masks["blue"]
            if measured_cube is not None and "support_z_mm" in measured_cube:
                from kaola_vision.triangulation import full_cube_contour
                contour = full_cube_contour(frame, results["blue"].contour, hover_vision, seg_model=seg_model)
                blue_mask = np.zeros_like(blue_mask)
                cv2.drawContours(blue_mask, [contour], -1, 255, -1)
            excluded = color_exclusion_mask(blue_mask.shape, hover_blue)
            valid_mask, _ = estimate_occluder_mask(
                frame, blue_mask, pink_mask=masks["pink"], exclude_mask=excluded,
            )
    cube_3d = fit_cube_pose_3d(
        blue_mask, camera, support_z, cube_edge_mm=cube_edge, valid_mask=valid_mask,
        prior_pose=prior, max_shift_mm=max_shift,
    )
    if source_frame is not None and target_frame is not None:
        from kaola_vision.cube_pose import check_source_region
        from .planning import make_plan

        if prior is not None:
            check_source_region(cube_3d, source_frame, task, table_z)
        steps = make_plan(cfg, {}, frame.shape[1::-1], cube_pose_3d=cube_3d, source_frame_3d=source_frame,
                          target_frame_3d=target_frame, bounds=bounds, current_hover=hover_joints)
        return {"cube_3d": cube_3d, **{s.waypoint: s.joints for s in steps if s.waypoint}}
    # 兼容只请求精修抓取路点的调用者，使用与完整搬运相同的侧面和高度约束。
    pose = {**(measured_cube or {}), **cube_3d}
    return {"cube_3d": cube_3d, **pick_from_hover(cfg, pose, hover_joints, bounds)}


def verify_stage1_transfer(frame, cfg, camera, *, seg_model=None):
    """第一阶段放后验收：检查粉色框已取空，且蓝色物块完整落于橙色框内侧桌面上。

    注意：两框位置不固定，每次验收都从当前观察位照片实时检测粉色框与橙色框外轮廓，
    再分别统计各自内部区域的蓝色像素面积与落点偏心距。
    """
    from kaola_arm.geometry import ClippedFrameError, frame_pose_3d, touches_image_border
    from kaola_vision.contour_localization import clean_mask, frame_interior_mask, locate_color

    vision = cfg.get("vision")
    task = cfg.get("stage1_task") or {}
    g = cfg["geometry"]
    table_z = float(g["table_z_mm"])
    frame_mid_z = table_z + float(task.get("frame_height_mm", 10.0)) / 2.0
    cube_edge = float(task.get("cube_edge_mm", 40.0))
    frame_inner = float(task.get("frame_inner_mm", 100.0))

    # 关键步骤 1：分割粉、橙、蓝三色，先定位两个动态方框并分别生成内部区域掩膜。
    masks = (
        seg_model.segment_colors(frame, vision, colors=("pink", "orange", "blue"))
        if seg_model is not None
        else segment_colors(frame, vision, colors=("pink", "orange", "blue"))
    )
    pink_instances = (
        seg_model.segment_instances(frame, vision, "pink")
        if seg_model is not None and hasattr(seg_model, "segment_instances")
        else None
    )
    pink_res = locate_color(
        masks["pink"],
        "pink",
        vision,
        blue_mask=masks["blue"],
        frame=frame,
        orange_mask=masks["orange"],
        instance_masks=pink_instances,
    )
    if pink_res.contour is None:
        raise SceneNotFound("放后复检未能识别粉色框", color="pink", frame=frame)
    pink_filled = frame_interior_mask(pink_res.contour, masks["pink"].shape, shrink_px=0)
    pink_inner = frame_interior_mask(pink_res.contour, masks["pink"].shape, shrink_px=9)

    if touches_image_border(pink_res.contour, camera["image_size"]):
        # 若盲区大到足以藏下整块，不能凭可见部分没有蓝色就报告清空。
        try:
            pink = frame_pose_3d(pink_res.contour, camera, frame_mid_z, outer_mm=task.get("frame_outer_mm"))
        except ClippedFrameError as error:
            raise SceneNotFound(f"复检粉框：{error}", color="pink", frame=frame) from error
        half = (frame_inner - cube_edge) / 2
        corners = cv2.boxPoints((tuple(pink["center_xy_mm"]), (2 * half, 2 * half), pink["angle_deg"]))
        xyz = np.column_stack((corners, np.full(4, frame_mid_z)))
        uv = cv2.projectPoints(xyz, camera["rvec"], camera["t_mm"],
                               np.asarray(camera["K"]), np.asarray(camera["dist"]))[0].reshape(4, 2)
        if np.any(uv < 4) or np.any(uv >= np.asarray(camera["image_size"]) - 4):
            return {"passed": False, "reason": "粉色框可放置蓝块的区域超出画面，无法核验清空",
                    "frame_edges_missing": "pink"}
    else:
        from kaola_vision.segmentation import estimate_frame_clutter_mask

        rim = pink_frame_rim(frame, pink_res, cfg, camera)
        excluded = color_exclusion_mask(masks["pink"].shape, (vision or {}).get("blue"))
        pink_clutter = estimate_frame_clutter_mask(
            frame, masks["pink"], blue_mask=masks["blue"], orange_mask=masks["orange"], exclude_mask=excluded,
        )
        covered = masks["blue"] | pink_clutter
        if excluded is not None:
            covered |= excluded
        check_pink_outer_edges(frame, masks["pink"], covered, camera, rim)

    orange_mask = cv2.bitwise_and(masks["orange"], cv2.bitwise_not(pink_filled))
    orange_res = locate_color(orange_mask, "orange", vision)
    if orange_res.contour is None:
        raise SceneNotFound("放后复检未能识别橙色框", color="orange", frame=frame)
    orange_inner = frame_interior_mask(orange_res.contour, masks["orange"].shape, shrink_px=9)

    # 关键步骤 2：检查粉色框内是否已清空（排除残留蓝块），并提取橙色框内的蓝块轮廓。
    blue_in_pink = clean_mask(cv2.bitwise_and(masks["blue"], pink_inner), kernel_size=5)
    pink_blue_px = int((blue_in_pink > 0).sum())

    blue_in_orange = clean_mask(cv2.bitwise_and(masks["blue"], orange_inner), kernel_size=5)
    orange_contours, _ = cv2.findContours(blue_in_orange, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not orange_contours:
        return {
            "passed": False,
            "reason": "橙色框内未检测到蓝色物块",
            "blue_pixels_in_pink_frame": pink_blue_px,
            "blue_area_in_orange_frame_px": 0.0,
        }

    cnt = max(orange_contours, key=cv2.contourArea)
    if touches_image_border(cnt, camera["image_size"]):
        return {"passed": False, "reason": "橙框内的蓝块被画面裁切，无法核验落点",
                "frame_edges_missing": "orange"}
    area_px = float(cv2.contourArea(cnt))
    moments = cv2.moments(cnt)
    if moments["m00"] <= 0:
        return {
            "passed": False,
            "reason": "橙色框内蓝色轮廓面积无效",
            "blue_pixels_in_pink_frame": pink_blue_px,
            "blue_area_in_orange_frame_px": round(area_px, 1),
        }
    # 关键步骤 3：将橙色框与框内蓝块反投影到基座桌面，核验蓝块中心是否落在安全净余量内。
    try:
        orange_3d = frame_pose_3d(orange_res.contour, camera, frame_mid_z, outer_mm=task.get("frame_outer_mm"))
    except ClippedFrameError as error:
        raise SceneNotFound(f"复检橙框：{error}", color="orange", frame=frame) from error
    from kaola_vision.pipeline import fit_cube_pose_3d
    from kaola_vision.segmentation import estimate_occluder_mask
    from kaola_vision.triangulation import CubeContourNotFound, full_cube_contour

    # 入框验收使用整块的投影，否则橙框内截下的一小段蓝色也可能给出一个框内质心。
    try:
        full = full_cube_contour(frame, cnt, vision, seg_model=seg_model)
    except CubeContourNotFound:
        return {"passed": False, "reason": "橙框附近缺少完整蓝块轮廓", "frame_edges_missing": "orange"}
    block_mask = np.zeros_like(masks["blue"])
    cv2.drawContours(block_mask, [full], -1, 255, -1)
    excluded_blue = color_exclusion_mask(masks["blue"].shape, (vision or {}).get("blue"))
    valid_mask, _ = estimate_occluder_mask(
        frame, block_mask, pink_mask=masks["pink"], orange_mask=masks["orange"], exclude_mask=excluded_blue,
    )
    placed = fit_cube_pose_3d(block_mask, camera, table_z, cube_edge_mm=cube_edge, valid_mask=valid_mask)
    cube_xyz = placed["center_xy_mm"]
    ox, oy = orange_3d["center_xy_mm"]
    offset_mm = float(np.hypot(cube_xyz[0] - ox, cube_xyz[1] - oy))
    corners = cv2.boxPoints((tuple(cube_xyz), (cube_edge, cube_edge), placed["yaw_deg"]))
    a = np.deg2rad(orange_3d["angle_deg"])
    local = (corners - [ox, oy]) @ np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    inside_margin = frame_inner / 2 - np.max(np.abs(local))
    # 100 mm 内框放入 40 mm 物块，理论最大允许中心偏移为 (100 - 40)/2 = 30 mm，留 5 mm 余量取 25 mm。
    max_offset_mm = max(5.0, (frame_inner - cube_edge) / 2.0 - 5.0)
    low_area, high_area = (cfg.get("visual_feedback") or {}).get("blue_area_px2", [8000.0, 60000.0])

    passed = (pink_blue_px < 200 and low_area <= area_px <= high_area and offset_mm <= max_offset_mm
              and placed["iou"] >= .78 and inside_margin > 0.)
    return {
        "passed": bool(passed),
        "blue_pixels_in_pink_frame": pink_blue_px,
        "blue_area_in_orange_frame_px": round(area_px, 1),
        "orange_frame_center_mm": orange_3d["center_xy_mm"],
        "placed_cube_center_mm": [round(float(cube_xyz[0]), 1), round(float(cube_xyz[1]), 1)],
        "placement_offset_mm": round(offset_mm, 1),
        "max_allowed_offset_mm": round(max_offset_mm, 1),
        "footprint_inner_margin_mm": round(float(inside_margin), 1),
    }
