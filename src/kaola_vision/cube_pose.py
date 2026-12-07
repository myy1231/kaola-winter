"""基座系的刚体方块。局部 +Z 指向顶面，前四点按顺序围成顶面。长度单位 mm。"""

import cv2
import numpy as np


UNIT_CORNERS = .5 * np.array([
    [-1, -1, 1], [1, -1, 1], [1, 1, 1], [-1, 1, 1],
    [-1, -1, -1], [1, -1, -1], [1, 1, -1], [-1, 1, -1],
])


def cube_geometry(center, rotation, edge):
    """输出刚体位姿、顶面四角的高度范围、顶面及底面中心的高度。"""
    center = np.asarray(center, dtype=float)
    normal = rotation[:, 2]
    top = center + edge * (UNIT_CORNERS[:4] @ rotation.T)
    return {
        "center_xyz_mm": center.tolist(), "center_xy_mm": center[:2].tolist(),
        "rotation_base_from_cube": rotation.tolist(), "top_normal_base": normal.tolist(),
        "tilt_deg": float(np.degrees(np.arccos(np.clip(normal[2], -1., 1.)))),
        "yaw_deg": float(np.degrees(np.arctan2(rotation[1, 0], rotation[0, 0])) % 90.),
        "top_z_mm": float(top[:, 2].mean()),
        "top_z_range_mm": [float(top[:, 2].min()), float(top[:, 2].max())],
        "support_z_mm": float(center[2] - edge / 2 * normal[2]),
    }


def check_source_region(pose, pink, task, table_z):
    """动态粉框的有效抓取区包括内开口和与框壁接触的物块，兼容框内垫高的旧任务。"""
    edge = float(task["cube_edge_mm"])
    inner, outer = (float(task[key]) / 2 for key in ("frame_inner_mm", "frame_outer_mm"))
    rim_z = table_z + task["frame_height_mm"]
    tolerance = 3.0  # 拟合角点与实物框位的毫米余量
    center = np.array(pose["center_xyz_mm"])
    rotation = np.array(pose["rotation_base_from_cube"])
    bottom = center + edge * (UNIT_CORNERS[4:] @ rotation.T)
    a = np.deg2rad(pink["angle_deg"])
    frame_axes = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    if np.max(np.abs((center[:2] - pink["center_xy_mm"]) @ frame_axes)) <= inner:
        return
    if abs(bottom[:, 2].min() - table_z) > tolerance:
        raise ValueError("蓝块中心在粉框外，最低角与桌面不一致")
    bottom_xy = ((bottom[:, :2] - pink["center_xy_mm"]) @ frame_axes).astype(np.float32)
    normal = rotation[:, 2]
    slope = -(normal[:2] @ frame_axes) / normal[2]
    # 在底面投影与四段框壁的交集中求最低高度。窄边相切也留出水平测量余量。
    contact_heights = []
    for axis in (0, 1):
        for sign in (-1, 1):
            wall = np.array([[inner, -outer], [outer, -outer], [outer, outer], [inner, outer]],
                            dtype=np.float32)
            wall[[0, 3], 0] -= tolerance
            wall[[1, 2], 0] += tolerance
            wall[:, 0] *= sign
            if axis == 1:
                wall = wall[:, ::-1].copy()
            area, polygon = cv2.intersectConvexConvex(bottom_xy, cv2.convexHull(wall))
            if area > 0:
                heights = bottom[0, 2] + (polygon.reshape(-1, 2) - bottom_xy[0]) @ slope
                contact_heights.append(heights.min())
    if not contact_heights or abs(min(contact_heights) - rim_z) > tolerance + tolerance * np.linalg.norm(slope):
        raise ValueError("倾斜蓝块底面与粉框顶沿的接触位置不符")
