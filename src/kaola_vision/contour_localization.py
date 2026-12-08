"""从颜色掩膜中提取矩形方框与物块轮廓，并支持用方框内部区域屏蔽蓝色夹爪干扰。"""

from dataclasses import dataclass

import cv2
import numpy as np

from .hsv_segmentation import color_exclusion_mask

# 示例：640×480 图像中 0.0005 约对应 154 px²；1280×720 中 0.002 约对应 1843 px²。
MIN_AREA_FRACTION = 0.0005
MIN_RECTANGULARITY = 0.65
FRAME_COLORS = ("pink", "orange", "red")


@dataclass
class Localization:
    candidate_count: int
    center: tuple[float, float] | None = None
    box: np.ndarray | None = None
    contour: np.ndarray | None = None
    angle_deg: float | None = None


def clean_mask(mask: np.ndarray, kernel_size: int = 5) -> np.ndarray:
    """形态学开运算去孤立噪点，闭运算修补边框反光或轻微阴影造成的小断口。"""
    kernel = np.ones((kernel_size, kernel_size), np.uint8)
    opened = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    return cv2.morphologyEx(opened, cv2.MORPH_CLOSE, kernel)


def frame_interior_mask(frame_contour: np.ndarray, shape: tuple[int, int], shrink_px: int = 9) -> np.ndarray:
    """由方框外轮廓生成“方框内部区域”掩膜，用于限定蓝块搜索范围。

    原理：
    1. 对方框外轮廓取凸包（cv2.convexHull）并实心填充，得到完整方框覆盖区；
    2. 向内轻微腐蚀 shrink_px 像素，去掉最外缘背景，同时保留紧贴内壁放置的蓝块；
    3. 与蓝块掩膜按位与后，画面底部大片同色蓝色机械臂夹爪会被彻底屏蔽。
    """
    hull = cv2.convexHull(frame_contour)
    filled = np.zeros(shape, np.uint8)
    cv2.drawContours(filled, [hull], -1, 255, thickness=cv2.FILLED)
    if shrink_px > 0:
        kernel = np.ones((shrink_px, shrink_px), np.uint8)
        return cv2.erode(filled, kernel)
    return filled


def edge_samples(corners):
    """在每条边的 8%–92% 处取样，避开圆角。"""
    delta = np.roll(corners, -1, axis=0) - corners
    points = corners[:, None] + np.linspace(.08, .92, 33)[None, :, None] * delta[:, None]
    u, v = np.rint(points).astype(int).transpose(2, 0, 1)
    tolerance = np.maximum(3., .035 * np.linalg.norm(delta, axis=1))[:, None]
    return u, v, tolerance


def pink_edges_supported(visible_ratio, explained_ratio) -> bool:
    """核验粉框各边的可见比例和遮挡解释比例。"""
    vis = np.asarray(visible_ratio, dtype=float)
    exp = np.asarray(explained_ratio, dtype=float)
    if np.any(exp < 0.50):
        return False
    strong = int((vis >= 0.30).sum())
    if strong >= 3 and np.all((vis >= 0.30) | ((vis >= 0.15) & (exp >= 0.70))):
        return True
    if strong >= 2 and np.all((vis >= 0.30) | ((vis >= 0.22) & (exp >= 0.85))):
        return True
    return False


def _supports_pink_quad(hull, distance, occluder):
    """用凸包上有粉色支持的四段长边求交点，排除穿过框内的弦。"""
    polygon = cv2.approxPolyDP(hull, .012 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    if len(polygon) < 4:
        return False
    u, v, tolerance = edge_samples(polygon)
    length = np.linalg.norm(np.roll(polygon, -1, axis=0) - polygon, axis=1)
    support = (distance[v, u] <= tolerance).mean(axis=1)
    indices = np.sort(np.argsort(length * support)[-4:])
    homogeneous = np.column_stack((polygon, np.ones(len(polygon))))
    lines = np.cross(homogeneous, np.roll(homogeneous, -1, axis=0))[indices]
    intersections = np.cross(np.roll(lines, 1, axis=0), lines)
    if np.any(np.abs(intersections[:, 2]) < 1e-6):
        return False
    quad = intersections[:, :2] / intersections[:, 2:]
    height, width = distance.shape
    if np.any(quad < 0) or np.any(quad > [width - 1, height - 1]):
        return False
    quad = np.rint(quad).astype(np.int32)
    if not cv2.isContourConvex(quad) or cv2.contourArea(hull) < .75 * cv2.contourArea(quad):
        return False
    u, v, tolerance = edge_samples(quad)
    visible = distance[v, u] <= tolerance
    explained = visible | (occluder[v, u] > 0)
    if not pink_edges_supported(visible.mean(axis=1), explained.mean(axis=1)):
        return False
    # 两个相邻实心色块也可能凑出四条外边，方框中间应有开口。
    t = np.linspace(.25, .75, 9)[:, None]
    left = quad[0] + t * (quad[3] - quad[0])
    right = quad[1] + t * (quad[2] - quad[1])
    interior = np.rint(left[:, None] + t * (right - left)[:, None]).astype(int)
    x, y = interior.transpose(2, 0, 1)
    return (distance[y, x] == 0).mean() <= .10


def _merge_pink_group(group, distance, bridge, min_area):
    """核验一组粉框断边能否共同围出唯一的中空方框；若已有独立完整框则不合并。"""
    if len(group) == 1:
        return list(group)
    hulls = [cv2.convexHull(c) for c in group]
    merged = cv2.convexHull(np.vstack(hulls))
    if max(map(cv2.contourArea, hulls)) >= .90 * cv2.contourArea(merged):
        # 小碎点对现有外框影响甚微，沿用独立轮廓。
        return list(group)
    # 已独立定位的框不能与相邻目标合并。
    has_frame = any(cv2.contourArea(h) >= min_area and _supports_pink_quad(h, distance, bridge)
                    for h in hulls)
    if not has_frame and _supports_pink_quad(merged, distance, bridge):
        return [merged]
    return list(group)


def _pink_contours(mask, contours, occluder, min_area):
    # 由蓝块、夹指或异色杂物连接的断边可组成候选框。遮挡像素本身不参与拟合。
    groups = {}
    fragments = [c for c in contours if cv2.contourArea(c) >= .05 * min_area]
    if len(fragments) < 2:
        return contours
    bridge = cv2.dilate(occluder, np.ones((9, 9), np.uint8))
    _, labels = cv2.connectedComponents(bridge | mask)
    for contour in fragments:
        x, y = contour[0, 0]
        groups.setdefault(labels[y, x], []).append(contour)

    output = [c for c in contours if cv2.contourArea(c) < .05 * min_area]
    distance = None
    for group in groups.values():
        if len(group) == 1:
            output.extend(group)
            continue
        if distance is None:
            distance = cv2.distanceTransform(cv2.bitwise_not(mask), cv2.DIST_L2, 3)
        output.extend(_merge_pink_group(group, distance, bridge, min_area))
    return output


def _pink_instance_contours(instance_masks, occluder, min_area):
    """保留 YOLO-Seg 同一粉框实例的归属：单实例内被遮挡截断的碎片直接按同组几何核验。"""
    bridge = (
        cv2.dilate(occluder, np.ones((9, 9), np.uint8))
        if occluder is not None
        else None
    )
    output = []
    for inst_mask in instance_masks:
        cleaned = clean_mask(inst_mask, kernel_size=5)
        contours, _ = cv2.findContours(cleaned, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        fragments = [c for c in contours if cv2.contourArea(c) >= .05 * min_area]
        small = [c for c in contours if cv2.contourArea(c) < .05 * min_area]
        output.extend(small)
        if len(fragments) < 2:
            output.extend(fragments)
            continue
        distance = cv2.distanceTransform(cv2.bitwise_not(cleaned), cv2.DIST_L2, 3)
        inst_bridge = bridge if bridge is not None else np.zeros_like(cleaned)
        output.extend(_merge_pink_group(fragments, distance, inst_bridge, min_area))
    return output


def _has_split_fragments(mask: np.ndarray, min_area: float) -> bool:
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    count = 0
    for contour in contours:
        if cv2.contourArea(contour) >= .05 * min_area:
            count += 1
            if count >= 2:
                return True
    return False


def _select_rectangular_candidates(
    contours,
    mask_size: int,
    *,
    min_area: float,
    max_area_fraction: float,
    min_rectangularity: float,
    roi=None,
    use_convex_hull: bool = False,
    min_aspect_ratio: float = 0.0,
):
    candidates = []
    for contour in contours:
        # 对空心 3D 打印方框启用凸包：即使单边因反光/阴影出现微小断口，凸包仍能完整还原方形外轮廓。
        shape = cv2.convexHull(contour) if use_convex_hull else contour

        # 面积过滤：剔除零星色块噪点和超出上限的误检区域。
        area = cv2.contourArea(shape)
        if area < min_area or area > mask_size * max_area_fraction:
            continue

        if roi is not None:
            x, y, w, h = cv2.boundingRect(shape)
            if x < roi[0] or y < roi[1] or x + w > roi[2] or y + h > roi[3]:
                continue

        # 最小面积外接矩形能随目标旋转，返回中心、宽高和旋转角。
        rectangle = cv2.minAreaRect(shape)
        center, (width, height), _ = rectangle
        box_area = width * height
        aspect = min(width, height) / max(width, height) if max(width, height) > 0 else 0.0

        # 矩形度与长宽比过滤：正方形方框（120×120 mm）不会呈细长条状，可有效排除单边阴影误检。
        if box_area > 0 and area / box_area >= min_rectangularity and aspect >= min_aspect_ratio:
            candidates.append((center, rectangle, shape))
    return candidates


def locate_rectangular_target(
    mask: np.ndarray,
    min_area_fraction: float = MIN_AREA_FRACTION,
    min_rectangularity: float = MIN_RECTANGULARITY,
    *,
    max_area_fraction=1.,
    roi=None,
    use_convex_hull: bool = False,
    min_aspect_ratio: float = 0.0,
    occluder=None,
    instance_masks=None,
) -> Localization:
    """只在候选唯一时返回目标中心 (u, v)、旋转外接矩形顶点、外轮廓与角度。"""
    if not 0 < min_area_fraction < max_area_fraction <= 1:
        raise ValueError("面积比例应满足 0 < 下限 < 上限 ≤ 1")
    if roi is not None:
        roi = np.asarray(roi)
        if (roi.shape != (4,) or roi.dtype.kind not in "iu"
                or not 0 <= roi[0] < roi[2] <= mask.shape[1] or not 0 <= roi[1] < roi[3] <= mask.shape[0]):
            raise ValueError("roi 应为画面内的 [左, 上, 右, 下]")

    min_area = mask.size * min_area_fraction
    candidates = []
    if instance_masks and len(instance_masks) == 1:
        inst_contours = _pink_instance_contours(instance_masks, occluder, min_area)
        candidates = _select_rectangular_candidates(
            inst_contours,
            mask.size,
            min_area=min_area,
            max_area_fraction=max_area_fraction,
            min_rectangularity=min_rectangularity,
            roi=roi,
            use_convex_hull=use_convex_hull,
            min_aspect_ratio=min_aspect_ratio,
        )
        if len(candidates) != 1:
            return Localization(candidate_count=len(candidates))
        center, rectangle, contour = candidates[0]
        return Localization(
            candidate_count=1,
            center=center,
            box=cv2.boxPoints(rectangle),
            contour=contour,
            angle_deg=float(rectangle[2]),
        )

    # RETR_EXTERNAL 只提取最外层轮廓：空心粉框/橙框/红框可直接按外边界求中心。
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if occluder is not None:
        contours = _pink_contours(mask, contours, occluder, min_area)
    candidates = _select_rectangular_candidates(
        contours,
        mask.size,
        min_area=min_area,
        max_area_fraction=max_area_fraction,
        min_rectangularity=min_rectangularity,
        roi=roi,
        use_convex_hull=use_convex_hull,
        min_aspect_ratio=min_aspect_ratio,
    )
    if not candidates and instance_masks:
        # 若多实例合并掩膜未形成有效候选，回退逐实例检查以保留单实例内部断边归属。
        inst_contours = _pink_instance_contours(instance_masks, occluder, min_area)
        candidates = _select_rectangular_candidates(
            inst_contours,
            mask.size,
            min_area=min_area,
            max_area_fraction=max_area_fraction,
            min_rectangularity=min_rectangularity,
            roi=roi,
            use_convex_hull=use_convex_hull,
            min_aspect_ratio=min_aspect_ratio,
        )

    # 只有在恰好找到 1 个有效目标时才返回抓取/放置坐标，避免多目标歧义引发误抓。
    if len(candidates) != 1:
        return Localization(candidate_count=len(candidates))

    center, rectangle, contour = candidates[0]
    return Localization(
        candidate_count=1,
        center=center,
        box=cv2.boxPoints(rectangle),
        contour=contour,
        angle_deg=float(rectangle[2]),
    )


def locate_color(
    mask: np.ndarray,
    color: str,
    vision=None,
    *,
    blue_mask=None,
    frame=None,
    orange_mask=None,
    occluder_mask=None,
    instance_masks=None,
    min_rectangularity: float = MIN_RECTANGULARITY,
) -> Localization:
    """按颜色配置做形态学预处理并定位矩形目标。"""
    settings = (vision or {}).get(color, {})
    work_mask = mask
    use_hull = False
    min_aspect = 0.0
    if color in ("pink", "orange"):
        # 3D 打印方框边壁较细且易有局部反光，先开闭运算去噪并闭合小缝，再取凸包与长宽比约束稳健拟合。
        work_mask = clean_mask(mask, kernel_size=5)
        use_hull = True
        min_aspect = 0.6
    elif color == "red":
        work_mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))

    min_area_fraction = settings.get("min_area_fraction", MIN_AREA_FRACTION)
    occluder = None
    pink_instances = instance_masks if color == "pink" and instance_masks else None
    if color == "pink":
        excluded = color_exclusion_mask(mask.shape, (vision or {}).get("blue"))
        for piece in (blue_mask, occluder_mask):
            if piece is not None:
                occluder = piece.copy() if occluder is None else (occluder | piece)
        if excluded is not None and (occluder is not None or frame is not None or pink_instances):
            occluder = excluded.copy() if occluder is None else (occluder | excluded)
        if frame is not None:
            min_area = work_mask.size * min_area_fraction
            needs_clutter = _has_split_fragments(work_mask, min_area) or (
                pink_instances is not None
                and (
                    len(pink_instances) >= 2
                    or any(_has_split_fragments(clean_mask(m, kernel_size=5), min_area) for m in pink_instances)
                )
            )
            if needs_clutter:
                from .segmentation import estimate_frame_clutter_mask

                clutter = estimate_frame_clutter_mask(
                    frame,
                    work_mask,
                    blue_mask=blue_mask,
                    orange_mask=orange_mask,
                    exclude_mask=excluded,
                )
                if np.any(clutter):
                    occluder = clutter if occluder is None else (occluder | clutter)
    return locate_rectangular_target(
        work_mask,
        min_area_fraction=min_area_fraction,
        max_area_fraction=settings.get("max_area_fraction", 1.0),
        roi=settings.get("roi"),
        use_convex_hull=use_hull,
        min_aspect_ratio=min_aspect,
        min_rectangularity=min_rectangularity,
        occluder=occluder,
        instance_masks=pink_instances,
    )


def locate_blue_in_frame(
    blue_mask: np.ndarray,
    frame_contour: np.ndarray,
    vision=None,
    *,
    shrink_px: int = 9,
    min_rectangularity: float = MIN_RECTANGULARITY,
) -> tuple[Localization, np.ndarray]:
    """只在指定方框（粉色抓取框）内部搜索蓝色物块，返回定位结果与过滤后的蓝块掩膜。

    核心作用：SO-101 的 3D 打印夹爪本身也是蓝色，如果不先用粉色框内区域做掩膜裁剪，
    腕部相机画面底部的蓝色夹爪会与蓝色物块混淆。当蓝块被垫高或贴近粉框内壁时，
    其 2D 投影可能部分越过框边导致裁切片段矩形度下降，此时回退校验与框内有明显重叠且
    不触及画面边缘的完整蓝块轮廓，既恢复抬高物块又继续屏蔽触底的蓝色夹爪。
    """
    interior = frame_interior_mask(frame_contour, blue_mask.shape, shrink_px=shrink_px)
    masked_blue = clean_mask(cv2.bitwise_and(blue_mask, interior), kernel_size=5)
    result = locate_color(masked_blue, "blue", vision, min_rectangularity=min_rectangularity)
    if result.candidate_count != 0:
        return result, masked_blue

    # 回退路径：检查不触及图像边界的完整蓝块轮廓，避免框边斜切误杀抬高/贴边物块。
    settings = (vision or {}).get("blue", {})
    min_area = blue_mask.size * settings.get("min_area_fraction", MIN_AREA_FRACTION)
    max_area = blue_mask.size * settings.get("max_area_fraction", 1.0)
    roi = settings.get("roi")
    full_blue = clean_mask(blue_mask, kernel_size=5)
    h_img, w_img = full_blue.shape[:2]
    contours, _ = cv2.findContours(full_blue, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    candidates = []
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if x <= 0 or y <= 0 or x + w >= w_img or y + h >= h_img:
            continue
        area = cv2.contourArea(contour)
        if area < min_area or area > max_area:
            continue
        if roi is not None and (x < roi[0] or y < roi[1] or x + w > roi[2] or y + h > roi[3]):
            continue
        rectangle = cv2.minAreaRect(contour)
        center, (rw, rh), _ = rectangle
        box_area = rw * rh
        if box_area <= 0 or area / box_area < min_rectangularity:
            continue
        cand_mask = np.zeros((h, w), np.uint8)
        cv2.drawContours(cand_mask, [contour - np.array([x, y], np.int32)], -1, 255, -1)
        overlap = int(np.count_nonzero(cand_mask & interior[y:y + h, x:x + w]))
        if overlap >= max(200, int(0.15 * area)):
            candidates.append((center, rectangle, contour))

    if len(candidates) != 1:
        return Localization(candidate_count=len(candidates)), masked_blue

    center, rectangle, contour = candidates[0]
    recovered_mask = np.zeros_like(masked_blue)
    cv2.drawContours(recovered_mask, [contour], -1, 255, -1)
    return Localization(
        candidate_count=1,
        center=center,
        box=cv2.boxPoints(rectangle),
        contour=contour,
        angle_deg=float(rectangle[2]),
    ), recovered_mask
