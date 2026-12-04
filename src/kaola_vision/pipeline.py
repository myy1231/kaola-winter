"""分析单帧图像并绘制定位结果，同时提供无棋盘格的 3D 蓝块轮廓拟合。"""

import cv2
import numpy as np

from .contour_localization import (
    Localization,
    frame_interior_mask,
    locate_blue_in_frame,
    locate_color,
)
from .hsv_segmentation import segment_colors

TARGET_STYLES = {
    "pink": ("Pink frame", (255, 0, 255)),
    "orange": ("Orange frame", (0, 140, 255)),
    "blue": ("Blue block", (255, 220, 0)),
    "red": ("Red frame", (0, 45, 255)),
}


def describe(result: Localization) -> str:
    if result.center is not None:
        u, v = result.center
        return f"({u:.1f}, {v:.1f})"
    if result.candidate_count == 0:
        return "not found"
    return f"ambiguous ({result.candidate_count} candidates)"


def analyze_frame(
    frame: np.ndarray, vision=None, colors=None,
) -> tuple[np.ndarray, dict[str, np.ndarray], dict[str, Localization]]:
    """分析单帧 BGR 图像：输出可视化标注图、各颜色掩膜和定位结果。

    第一阶段核心逻辑（当存在 pink 颜色配置时）：
    1. 先定位粉色框（抓取区）外轮廓；
    2. 定位橙色框（放置区）时先排除粉色框区域，防止色相接近时互相串扰；
    3. 定位蓝色物块时，严格把搜索范围限定在“粉色框内部区域”，彻底屏蔽同色蓝色夹爪。
    """
    masks = segment_colors(frame, vision, colors=colors)
    results: dict[str, Localization] = {}

    if "pink" in masks:
        # 第 1 步：定位粉色抓取框（位置不固定，每次从当前画面动态识别）。
        pink_res = locate_color(masks["pink"], "pink", vision)
        results["pink"] = pink_res
        pink_filled = None
        if pink_res.contour is not None:
            pink_filled = frame_interior_mask(pink_res.contour, masks["pink"].shape, shrink_px=0)

        # 第 2 步：定位橙色放置框（同样动态识别，并剔除粉色框区域避免边缘误连）。
        if "orange" in masks:
            orange_mask = masks["orange"]
            if pink_filled is not None:
                orange_mask = cv2.bitwise_and(orange_mask, cv2.bitwise_not(pink_filled))
                masks["orange"] = orange_mask
            results["orange"] = locate_color(orange_mask, "orange", vision)

        # 第 3 步：只在粉色框内部识别蓝色物块，彻底隔离机械臂自身的蓝色夹指。
        if "blue" in masks:
            if pink_res.contour is not None:
                blue_res, blue_in_pink = locate_blue_in_frame(masks["blue"], pink_res.contour, vision)
                masks["blue"] = blue_in_pink
                results["blue"] = blue_res
            else:
                # 没找到粉色框时无法限定抓取区，返回未找到，避免误把蓝色夹爪当成蓝块。
                results["blue"] = Localization(candidate_count=0)
    else:
        # 兼容旧版双色（blue / red）测试路径。
        for name, mask in masks.items():
            results[name] = locate_color(mask, name, vision)

    # 将每个检测到的方框/物块外接框与中心点绘制到标注图上，方便现场调参观察。
    annotated = frame.copy()
    for row, (name, result) in enumerate(results.items(), start=1):
        label, color = TARGET_STYLES.get(name, (name, (0, 255, 0)))
        if result.center is not None and result.box is not None:
            center_pixel = tuple(round(value) for value in result.center)
            corners = np.rint(result.box).astype(np.int32)
            cv2.polylines(annotated, [corners], True, color, 2)
            cv2.circle(annotated, center_pixel, 5, color, -1)

        text = f"{label}  {describe(result)}"
        position = (12, 23 * row)
        cv2.putText(annotated, text, position, cv2.FONT_HERSHEY_SIMPLEX, 0.55, (25, 25, 25), 3)
        cv2.putText(annotated, text, position, cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 1)

    return annotated, masks, results


def fit_cube_pose_3d(
    blue_mask: np.ndarray,
    camera: dict,
    table_z_mm: float,
    *,
    cube_edge_mm: float = 40.0,
    valid_mask: np.ndarray | None = None,
) -> dict:
    """不依赖棋盘格，利用当前腕部相机位姿 + 桌面高度拟合 40 mm 蓝块的 3D 位置与偏航角。

    核心原理（已在实机连续验证通过）：
    1. 先取蓝块掩膜的质心，沿相机射线反投影到蓝块顶面附近平面（table_z + 0.9 * edge），得到初始粗位置；
    2. 构造边长为 cube_edge_mm 的正方体 8 个 3D 顶点，给定候选 (cx, cy, yaw) 后用 cv2.projectPoints
       投影到当前图像，求投影凸包与实测 blue_mask 的交并比（IoU）；若提供 valid_mask，则只在
       非遮挡区域评估 IoU，避免固定夹指轻微遮挡蓝块边角时引入偏移；
    3. 经过“粗网格搜索 → 细网格精搜”最大化 IoU，同时解出基座系下的精确中心 (cx, cy) 和侧面朝向 yaw，
       供后续第 5 轴（wrist_roll）自动对准蓝块平面，避免斜咬边角。
    """
    if valid_mask is not None and valid_mask.shape != blue_mask.shape:
        raise ValueError("valid_mask 分辨率必须与 blue_mask 一致")
    contours, _ = cv2.findContours(blue_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not contours:
        raise ValueError("蓝块掩膜为空，无法拟合 3D 位姿")
    cnt = max(contours, key=cv2.contourArea)
    moments = cv2.moments(cnt)
    if moments["m00"] <= 0:
        raise ValueError("蓝块轮廓面积无效")

    K = np.asarray(camera["K"], dtype=float)
    dist = np.asarray(camera["dist"], dtype=float)
    rvec = np.asarray(camera["rvec"], dtype=float).reshape(3)
    t_cb = np.asarray(camera["t_mm"], dtype=float).reshape(3)
    R_cb = cv2.Rodrigues(rvec)[0]
    R_bc = R_cb.T
    t_bc = -R_bc @ t_cb

    # 步骤 1：质心反投影求粗中心 (rough_x, rough_y)。
    cu, cv_ = moments["m10"] / moments["m00"], moments["m01"] / moments["m00"]
    xy_u = cv2.undistortPoints(np.array([[[cu, cv_]]], dtype=float), K, dist).ravel()
    ray = R_bc @ np.r_[xy_u, 1.0]
    if abs(ray[2]) < 1e-6:
        raise ValueError("蓝块视线与桌面近似平行")
    rough = t_bc + ((table_z_mm + cube_edge_mm * 0.9 - t_bc[2]) / ray[2]) * ray

    half = cube_edge_mm / 2.0
    cube_local = np.array(
        [[sx, sy, sz] for sx in (-half, half) for sy in (-half, half) for sz in (0.0, cube_edge_mm)],
        dtype=float,
    )
    mask_bool = blue_mask > 0
    # 限制在蓝块包围盒附近做 IoU 运算，大幅提速且结果与全图完全一致。
    bx, by, bw, bh = cv2.boundingRect(cnt)
    pad = 40
    x0, y0 = max(0, bx - pad), max(0, by - pad)
    x1, y1 = min(blue_mask.shape[1], bx + bw + pad), min(blue_mask.shape[0], by + bh + pad)
    crop_bool = mask_bool[y0:y1, x0:x1]
    crop_valid = None if valid_mask is None else (valid_mask > 0)[y0:y1, x0:x1]
    obs_bool = crop_bool if crop_valid is None else (crop_bool & crop_valid)
    crop_h, crop_w = crop_bool.shape
    canvas = np.zeros((crop_h, crop_w), np.uint8)

    def eval_iou(cx: float, cy: float, yaw_deg: float) -> float:
        c, s = np.cos(np.deg2rad(yaw_deg)), np.sin(np.deg2rad(yaw_deg))
        Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        pts = (cube_local @ Rz.T) + np.array([cx, cy, table_z_mm])
        proj = cv2.projectPoints(pts, rvec, t_cb, K, dist)[0].reshape(-1, 2)
        proj_crop = proj - np.array([x0, y0])
        hull = cv2.convexHull(proj_crop.astype(np.float32)).astype(np.int32)
        canvas.fill(0)
        cv2.fillConvexPoly(canvas, hull, 1)
        pred_bool = canvas > 0
        if crop_valid is not None:
            pred_bool = pred_bool & crop_valid
        inter = np.logical_and(pred_bool, obs_bool).sum()
        union = np.logical_or(pred_bool, obs_bool).sum()
        return float(inter / max(union, 1))

    # 步骤 2：由于正方体具有 90° 旋转对称性，只需在 [0°, 90°) 内做“粗搜 + 细搜”。
    best_iou, best_pose = -1.0, (float(rough[0]), float(rough[1]), 0.0)
    for yaw in range(0, 90, 5):
        for dx in range(-15, 16, 3):
            for dy in range(-15, 16, 3):
                iou = eval_iou(rough[0] + dx, rough[1] + dy, yaw)
                if iou > best_iou:
                    best_iou = iou
                    best_pose = (float(rough[0] + dx), float(rough[1] + dy), float(yaw))

    cx0, cy0, yaw0 = best_pose
    for yaw in np.linspace(yaw0 - 5.0, yaw0 + 5.0, 11):
        for dx in np.linspace(-3.0, 3.0, 7):
            for dy in np.linspace(-3.0, 3.0, 7):
                iou = eval_iou(cx0 + dx, cy0 + dy, yaw)
                if iou > best_iou:
                    best_iou = iou
                    best_pose = (float(cx0 + dx), float(cy0 + dy), float(yaw % 90.0))

    return {
        "center_xy_mm": [round(best_pose[0], 2), round(best_pose[1], 2)],
        "yaw_deg": round(best_pose[2], 2),
        "iou": round(best_iou, 4),
    }
