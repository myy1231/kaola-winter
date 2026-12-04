"""将 BGR 图像分割成目标颜色掩膜（支持第一阶段粉框/蓝块/橙框，及旧版红框测试）。"""

import cv2
import numpy as np

# OpenCV 的 8 位 HSV 范围为：H 0–179（色相），S 0–255（饱和度），V 0–255（明度）。
# 以下为现场实测标定的默认阈值（2026-12-01 木纹桌面 + 1280×720 腕部相机）：
# - 木纹背景饱和度极低（S ≈ 7–23），通过 S 下限即可与三个目标彻底分离；
# - 粉色框色相集中在 H ≈ 161–175，橙色框集中在 H ≈ 1–14，蓝色物块集中在 H ≈ 99–101。
DEFAULT_HSV_RANGES = {
    "blue": [((90, 80, 60), (125, 255, 255))],
    # 粉色框实测色相集中在 161–174，上限取 175 以避免橙色框边缘跨 179/0 边界时串入粉色掩膜。
    "pink": [((145, 45, 60), (175, 255, 255))],
    "orange": [((0, 75, 70), (18, 255, 255))],
    "red": [((0, 100, 55), (10, 255, 255)), ((170, 100, 55), (179, 255, 255))],
}

# 保留旧常量名，避免外部脚本或测试直接导入时报错。
BLUE_LOWER, BLUE_UPPER = DEFAULT_HSV_RANGES["blue"][0]
RED_LOW_LOWER, RED_LOW_UPPER = DEFAULT_HSV_RANGES["red"][0]
RED_HIGH_LOWER, RED_HIGH_UPPER = DEFAULT_HSV_RANGES["red"][1]


def _target_colors(vision, colors=None):
    """根据配置决定本次要分割的颜色集合。

    - 若显式传入 colors，则严格按 colors 分割；
    - 若 vision 配置中包含 pink 或 orange，自动进入第一阶段三色模式（pink / orange / blue）；
    - 否则保持兼容旧版双色模式（blue / red），保证旧样例和测试可直接运行。
    """
    if colors is not None:
        return tuple(colors)
    if vision and ("pink" in vision or "orange" in vision):
        return ("pink", "orange", "blue")
    return ("blue", "red")


def color_exclusion_mask(shape: tuple[int, int], settings: dict | None) -> np.ndarray | None:
    """根据颜色配置中的 exclude_polygons 生成固定遮挡排除掩膜（255 表示屏蔽区）。

    典型用途：腕部相机刚性固定在从臂第 5 轴输出侧的固定夹指主体上，固定蓝色夹指在画面中的
    像素区域几乎不变。将其配置为 exclude_polygons 后，即使悬停近景中夹指尖端伸入粉色框并与
    蓝色物块相连，也能在 HSV 分割阶段直接剔除夹指像素，避免与蓝块粘连导致矩形度骤降。
    若配置了 exclude_image_size 且当前帧分辨率不符（例如裁切或缩放图），则跳过排除以免错位。
    """
    if not settings:
        return None
    polygons = settings.get("exclude_polygons")
    if not polygons:
        return None
    ref_size = settings.get("exclude_image_size")
    if ref_size is not None:
        if (not isinstance(ref_size, (list, tuple)) or len(ref_size) != 2
                or any(type(v) is not int or v < 1 for v in ref_size)):
            raise ValueError("exclude_image_size 需要两个正整数 [宽, 高]")
        if (shape[1], shape[0]) != (ref_size[0], ref_size[1]):
            return None
    if not isinstance(polygons, (list, tuple)):
        raise ValueError("exclude_polygons 需要由多边形顶点列表组成的数组")
    excluded = np.zeros(shape, np.uint8)
    for polygon in polygons:
        pts = np.asarray(polygon, dtype=float)
        if pts.ndim != 2 or pts.shape[1] != 2 or len(pts) < 3 or not np.isfinite(pts).all():
            raise ValueError("exclude_polygons 中每个多边形至少需要 3 个有限二维像素坐标")
        cv2.fillPoly(excluded, [np.rint(pts).astype(np.int32)], 255)
    return excluded


def segment_colors(frame: np.ndarray, vision=None, colors=None) -> dict[str, np.ndarray]:
    """将 BGR 图像转换到 HSV 空间，按每种颜色的上下限区间生成二值掩膜（0 或 255）。

    每种颜色允许配置多个区间（例如跨 H=0/179 边界的红色），通过按位或（|=）合并。
    若颜色配置中声明了 exclude_polygons（如固定夹指像素区），在输出掩膜前自动置零。
    """
    # 关键步骤 1：从 OpenCV 默认的 BGR 颜色空间转换到 HSV 空间，使颜色筛选对光照亮度变化更稳健。
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    selected = _target_colors(vision, colors)
    masks = {}

    for color in selected:
        settings = (vision or {}).get(color, {})
        default = DEFAULT_HSV_RANGES.get(color)
        ranges = settings.get("hsv", default)
        if ranges is None:
            raise ValueError(f"未配置颜色 {color} 的 HSV 阈值")
        bounds = np.asarray(ranges)
        if (bounds.ndim != 3 or bounds.shape[1:] != (2, 3) or not len(bounds)
                or bounds.dtype.kind not in "iu" or np.any(bounds < 0)
                or np.any(bounds > [179, 255, 255]) or np.any(bounds[:, 0] > bounds[:, 1])):
            raise ValueError(f"{color}.hsv 需要有效的 HSV 上下限区间")

        # 关键步骤 2：逐区间调用 cv2.inRange 提取满足 [low, high] 的像素，并合并到同一张单通道掩膜。
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for low, high in bounds:
            mask |= cv2.inRange(hsv, low.astype(np.uint8), high.astype(np.uint8))

        # 关键步骤 3：屏蔽该颜色的固定排除多边形（如相机视野中固定不动的蓝色夹指），防止与目标粘连。
        excluded = color_exclusion_mask(mask.shape, settings)
        if excluded is not None:
            mask[excluded > 0] = 0
        masks[color] = mask
    return masks
