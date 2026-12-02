"""腕部相机几何。长度为毫米，矩阵按“局部坐标 → 父坐标”表示。"""

import cv2
import numpy as np

from .geometry import forward, model_mapping, numbers
from .planning import vector


def tool_pose(g, joints):
    """gripper_frame_link 是夹爪主体上的固定参考系，开合夹指不会移动它。"""
    sign, offset = model_mapping(g)
    q = vector(joints, 5, "实测关节角") * sign + offset
    return forward(q, np.zeros(3))


def rigid(matrix):
    T = numbers(matrix, (4, 4), "手眼刚体变换")
    R = T[:3, :3]
    if (not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(R), 1)
            or not np.allclose(T[3], [0, 0, 0, 1])):
        raise ValueError("无效的手眼刚体变换")
    return T


def camera_at(cfg, joints):
    g = cfg["geometry"]
    cam = g["camera"]
    # 相机 → 工具 → 基座。pixel_to_base 接受 OpenCV 的逆方向，即基座 → 相机。
    base_camera = tool_pose(g, joints) @ rigid(cam["tool_from_camera"])
    R = base_camera[:3, :3].T
    return dict(cam, rvec=cv2.Rodrigues(R)[0].ravel(), t_mm=-R @ base_camera[:3, 3])


def stationary(before, after, cfg):
    tol, = vector([cfg.get("view_tolerance_deg")], 1, "view_tolerance_deg")
    if tol <= 0 or np.max(np.abs(np.asarray(before) - after)) > tol:
        raise ValueError("取图关节姿态变化超限，请保持观察姿态稳定")


def plane_map(reference, current, z):
    """反向采样表：观察位原图像素 → 基座水平面 → 当前腕部图像像素。
    在同一参考视角测量，红框模板、蓝块面积和 ROI 才有一致的像素尺度。
    """
    w, h = reference["image_size"]
    pixels = np.indices((h,w), dtype=np.float32)[::-1].transpose(1,2,0).copy().reshape(-1,1,2)
    K, dist = np.asarray(reference["K"], float), np.asarray(reference["dist"], float)
    xy = cv2.undistortPoints(pixels, K, dist).reshape(-1,2)
    R = cv2.Rodrigues(np.asarray(reference["rvec"], float))[0]
    origin = -R.T @ np.asarray(reference["t_mm"])
    rays = np.column_stack((xy, np.ones(len(xy)))) @ R
    dz = rays[:,2]
    depth = np.divide(z-origin[2], dz, out=np.zeros_like(dz), where=abs(dz)>1e-8)
    xyz = origin + depth[:,None]*rays
    r, t = current["rvec"], current["t_mm"]
    valid = (depth > 0) & ((xyz @ cv2.Rodrigues(r)[0][2] + t[2]) > 0)
    uv = cv2.projectPoints(xyz,r,t,K,dist)[0].reshape(-1,2)
    uv[~valid] = -1
    return uv.reshape(h,w,2).astype(np.float32)
