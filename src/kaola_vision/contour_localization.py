"""从颜色掩膜中提取矩形方框与物块轮廓，并支持用方框内部区域屏蔽蓝色夹爪干扰。"""

from dataclasses import dataclass

import cv2
import numpy as np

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


def locate_rectangular_target(
    mask: np.ndarray,
    min_area_fraction: float = MIN_AREA_FRACTION,
    min_rectangularity: float = MIN_RECTANGULARITY,
    *, max_area_fraction=1., roi=None, use_convex_hull: bool = False, min_aspect_ratio: float = 0.0,
) -> Localization:
    """只在候选唯一时返回目标中心 (u, v)、旋转外接矩形顶点、外轮廓与角度。"""
    if not 0 < min_area_fraction < max_area_fraction <= 1:
        raise ValueError("面积比例应满足 0 < 下限 < 上限 ≤ 1")
    if roi is not None:
        roi = np.asarray(roi)
        if (roi.shape != (4,) or roi.dtype.kind not in "iu"
                or not 0 <= roi[0] < roi[2] <= mask.shape[1] or not 0 <= roi[1] < roi[3] <= mask.shape[0]):
            raise ValueError("roi 应为画面内的 [左, 上, 右, 下]")

    # RETR_EXTERNAL 只提取最外层轮廓：空心粉框/橙框/红框可直接按外边界求中心。
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = mask.size * min_area_fraction
    candidates = []

    for contour in contours:
        # 对空心 3D 打印方框启用凸包：即使单边因反光/阴影出现微小断口，凸包仍能完整还原方形外轮廓。
        shape = cv2.convexHull(contour) if use_convex_hull else contour

        # 面积过滤：剔除零星色块噪点和超出上限的误检区域。
        area = cv2.contourArea(shape)
        if area < min_area or area > mask.size * max_area_fraction:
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


def locate_color(mask: np.ndarray, color: str, vision=None) -> Localization:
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
    return locate_rectangular_target(
        work_mask,
        min_area_fraction=settings.get("min_area_fraction", MIN_AREA_FRACTION),
        max_area_fraction=settings.get("max_area_fraction", 1.0),
        roi=settings.get("roi"),
        use_convex_hull=use_hull,
        min_aspect_ratio=min_aspect,
    )


def locate_blue_in_frame(
    blue_mask: np.ndarray,
    frame_contour: np.ndarray,
    vision=None,
    *, shrink_px: int = 9,
) -> tuple[Localization, np.ndarray]:
    """只在指定方框（粉色抓取框）内部搜索蓝色物块，返回定位结果与过滤后的蓝块掩膜。

    核心作用：SO-101 的 3D 打印夹爪本身也是蓝色，如果不先用粉色框内区域做掩膜裁剪，
    腕部相机画面底部的蓝色夹爪会与蓝色物块混淆。
    """
    interior = frame_interior_mask(frame_contour, blue_mask.shape, shrink_px=shrink_px)
    masked_blue = clean_mask(cv2.bitwise_and(blue_mask, interior), kernel_size=5)
    result = locate_color(masked_blue, "blue", vision)
    return result, masked_blue
