"""抗遮挡双视角 6D 轮廓渲染对齐求解器（Z-Buffer + 遮挡边界剔除 + 内部棱线梯度）。

彻底替代脆弱的“4 角点三角测量”：
- 不需要切顶面亮区，不需要给 4 个对称角点编号；
- 用 3D Z-buffer 同时渲染已知尺寸的粉框（120×120×10 mm）与候选蓝块（40 mm 立方体），
  精确处理“蓝块搭在粉框上”和“近侧框壁挡住蓝块底部”两种互遮挡；
- 对绿色等任意颜色未知杂物使用 Don't-Care 遮挡掩膜（`valid_mask`）并剔除遮挡交界边，
  只用蓝块与确认桌面接壤的真实外轮廓（Free Boundary）做距离场对齐，防止被杂物推偏；
- 利用原图 1280×720 蓝块内部可见棱线的 Sobel 梯度作为软加分项，消除对称剪影的倾斜方向歧义。
"""

from __future__ import annotations

from dataclasses import dataclass

import cv2
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

from .cube_pose import UNIT_CORNERS, cube_geometry

# 立方体 6 个外法向面（顶点索引按从外看逆时针排列）及其局部外法向。
CUBE_FACES: tuple[tuple[tuple[int, int, int, int], tuple[float, float, float]], ...] = (
    ((0, 1, 2, 3), (0.0, 0.0, 1.0)),   # +Z 顶面
    ((4, 7, 6, 5), (0.0, 0.0, -1.0)),  # -Z 底面
    ((0, 4, 5, 1), (0.0, -1.0, 0.0)),  # -Y
    ((1, 5, 6, 2), (1.0, 0.0, 0.0)),   # +X
    ((2, 6, 7, 3), (0.0, 1.0, 0.0)),   # +Y
    ((3, 7, 4, 0), (-1.0, 0.0, 0.0)),  # -X
)

# 立方体 12 条棱：(顶点a, 顶点b, 相邻面idx1, 相邻面idx2)。
CUBE_EDGES: tuple[tuple[int, int, int, int], ...] = (
    (0, 1, 0, 2), (1, 2, 0, 3), (2, 3, 0, 4), (3, 0, 0, 5),  # 顶面四棱
    (4, 5, 1, 2), (5, 6, 1, 3), (6, 7, 1, 4), (7, 4, 1, 5),  # 底面四棱
    (0, 4, 2, 5), (1, 5, 2, 3), (2, 6, 3, 4), (3, 7, 4, 5),  # 竖直四棱
)


def _upright_axes(rotation: np.ndarray) -> np.ndarray:
    """将 24 个等价立方体坐标系规范到最朝上的面为局部 +Z。"""
    z = int(np.argmax(np.abs(rotation[2])))
    normal = rotation[:, z] * np.sign(rotation[2, z])
    side = rotation[:, (z + 1) % 3]
    return np.column_stack((side, np.cross(normal, side), normal))


def _project_points(xyz: np.ndarray, rvec: np.ndarray, t_mm: np.ndarray, K: np.ndarray, dist: np.ndarray) -> np.ndarray:
    return cv2.projectPoints(xyz, rvec, t_mm, K, dist)[0].reshape(-1, 2)


def _paint_quad_depth(
    zbuf: np.ndarray,
    mask_out: np.ndarray,
    uv_crop: np.ndarray,
    cam_z: np.ndarray,
    grid_u: np.ndarray,
    grid_v: np.ndarray,
) -> None:
    """用 1/Z 在像平面上近似仿射的性质，将单个凸四边形的深度写入小 ROI Z-buffer。"""
    h, w = zbuf.shape
    pts_int = np.rint(uv_crop).astype(np.int32)
    x0 = max(0, int(pts_int[:, 0].min()))
    y0 = max(0, int(pts_int[:, 1].min()))
    x1 = min(w, int(pts_int[:, 0].max()) + 1)
    y1 = min(h, int(pts_int[:, 1].max()) + 1)
    if x1 <= x0 or y1 <= y0:
        return

    local_mask = np.zeros((y1 - y0, x1 - x0), np.uint8)
    cv2.fillConvexPoly(local_mask, pts_int - np.array([x0, y0], np.int32), 1)
    sel = local_mask > 0
    if not np.any(sel):
        return

    # 用最小二乘拟合 inv_z = a*u + b*v + c，避免三点共线退化。
    A = np.column_stack((uv_crop[:, 0], uv_crop[:, 1], np.ones(len(uv_crop))))
    inv_z = 1.0 / np.maximum(cam_z, 1.0)
    try:
        coeff, _, _, _ = np.linalg.lstsq(A, inv_z, rcond=None)
        est_inv_z = (
            coeff[0] * grid_u[y0:y1, x0:x1][sel]
            + coeff[1] * grid_v[y0:y1, x0:x1][sel]
            + coeff[2]
        )
        depth = 1.0 / np.clip(est_inv_z, 1e-5, 1.0)
    except np.linalg.LinAlgError:
        depth = np.full(int(sel.sum()), float(np.mean(cam_z)), dtype=np.float32)

    sub_z = zbuf[y0:y1, x0:x1]
    closer = depth < sub_z[sel]
    if np.any(closer):
        ys, xs = np.nonzero(sel)
        sub_z[ys[closer], xs[closer]] = depth[closer]
    mask_out[y0:y1, x0:x1][sel] = 1


def _build_pink_frame_zbuf(
    pink_frame_3d: dict | None,
    task: dict | None,
    table_z: float | None,
    camera: dict,
    origin_xy: tuple[int, int],
    crop_shape: tuple[int, int],
    grid_u: np.ndarray,
    grid_v: np.ndarray,
) -> np.ndarray | None:
    """预渲染粉框四壁在当前 ROI 内的深度图，用于精确裁切被近侧框壁挡住的蓝块像素。"""
    if pink_frame_3d is None or task is None or table_z is None:
        return None
    outer = float(task.get("frame_outer_mm", 120.0))
    inner = float(task.get("frame_inner_mm", 100.0))
    height = float(task.get("frame_height_mm", 10.0))
    wall_w = (outer - inner) / 2.0
    if wall_w <= 0 or height <= 0:
        return None

    rvec = np.asarray(camera["rvec"], dtype=float).reshape(3)
    t_mm = np.asarray(camera["t_mm"], dtype=float).reshape(3)
    R = cv2.Rodrigues(rvec)[0]
    cam_origin = -R.T @ t_mm
    K = np.asarray(camera["K"], dtype=float)
    dist = np.asarray(camera["dist"], dtype=float)

    angle_rad = np.deg2rad(float(pink_frame_3d["angle_deg"]))
    c, s = np.cos(angle_rad), np.sin(angle_rad)
    frame_R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    cx, cy = pink_frame_3d["center_xy_mm"]
    base_center = np.array([cx, cy, float(table_z) + height / 2.0])

    zbuf = np.full(crop_shape, np.inf, dtype=np.float32)
    dummy_mask = np.zeros(crop_shape, np.uint8)
    ox, oy = origin_xy

    # 四段框壁：每段是一个长方体（中心偏移 ±(inner+outer)/4）。
    mid_r = (outer + inner) / 4.0
    for axis in (0, 1):
        ext = np.array([outer, outer, height], dtype=float)
        ext[axis] = wall_w
        for sign in (-1.0, 1.0):
            wall_center = base_center + sign * mid_r * frame_R[:, axis]
            local_verts = UNIT_CORNERS * ext
            verts_world = wall_center + local_verts @ frame_R.T
            cam_pts = verts_world @ R.T + t_mm
            if np.min(cam_pts[:, 2]) <= 10.0:
                continue
            uv_crop = _project_points(verts_world, rvec, t_mm, K, dist) - np.array([ox, oy])
            for face_idx, local_n in CUBE_FACES:
                n_world = frame_R @ np.asarray(local_n)
                f_center = verts_world[list(face_idx)].mean(axis=0)
                if float(n_world @ (cam_origin - f_center)) <= 0.0:
                    continue
                idx = list(face_idx)
                _paint_quad_depth(zbuf, dummy_mask, uv_crop[idx], cam_pts[idx, 2], grid_u, grid_v)

    return zbuf if np.any(np.isfinite(zbuf)) else None


@dataclass
class RenderView:
    """单个视角用于抗遮挡 6D 渲染对齐的预计算数据结构（裁剪到局部 ROI 以加速）。"""

    rvec: np.ndarray
    R: np.ndarray
    t_mm: np.ndarray
    origin: np.ndarray
    K: np.ndarray
    dist: np.ndarray
    crop_origin: np.ndarray  # (x0, y0)
    obs_blue: np.ndarray  # bool (H, W)
    clutter_valid: np.ndarray  # bool (H, W), True=非杂物非夹爪（参与 IoU）
    free_border_dt: np.ndarray | None  # float32 (H, W), 到确认桌面真实边界的距离场
    zbuf_border_dt: np.ndarray | None  # float32 (H, W), 仅排除杂物/夹爪后的蓝块边界距离场（供 use_zbuf=True 使用）
    free_border_pts: np.ndarray  # float32 (N, 2), ROI 内真实蓝块-桌面边界点
    interior_grad: np.ndarray  # float32 (H, W) in [0, 1], 蓝块内部棱线梯度强度
    obs_inner: np.ndarray  # bool (H, W), 腐蚀后的蓝块内部区
    pink_zbuf: np.ndarray | None  # float32 (H, W), 粉框 3D 深度图
    pink_valid: np.ndarray  # bool (H, W), 无粉框 3D 深度时回退用粉框掩膜作 Don't-Care
    grid_u: np.ndarray
    grid_v: np.ndarray
    centroid_uv: np.ndarray  # float64 (2,), 原图像素坐标
    centroid_ray: np.ndarray  # 单位方向向量（基座系）
    obs_area: float

    @classmethod
    def build(
        cls,
        frame: np.ndarray,
        blue_mask: np.ndarray,
        camera: dict,
        *,
        valid_mask: np.ndarray | None = None,
        clutter_mask: np.ndarray | None = None,
        pink_mask: np.ndarray | None = None,
        pink_frame_3d: dict | None = None,
        task: dict | None = None,
        table_z: float | None = None,
    ) -> "RenderView":
        h_img, w_img = frame.shape[:2]
        blue_bin = (blue_mask > 0).astype(np.uint8)
        ys, xs = np.nonzero(blue_bin)
        if len(xs) == 0:
            raise ValueError("蓝块掩膜为空，无法构造渲染对齐视图")

        bw = int(xs.max() - xs.min()) + 1
        bh = int(ys.max() - ys.min()) + 1
        pad = max(bw, bh, 75)
        x0 = max(0, int(xs.min()) - pad)
        y0 = max(0, int(ys.min()) - pad)
        x1 = min(w_img, int(xs.max()) + pad + 1)
        y1 = min(h_img, int(ys.max()) + pad + 1)
        ch, cw = y1 - y0, x1 - x0

        obs_blue = blue_bin[y0:y1, x0:x1] > 0
        if clutter_mask is not None:
            clutter_valid = clutter_mask[y0:y1, x0:x1] == 0
        else:
            clutter_valid = np.ones((ch, cw), dtype=bool)
        if valid_mask is not None:
            all_valid = valid_mask[y0:y1, x0:x1] > 0
        else:
            all_valid = clutter_valid.copy()
        if pink_mask is not None:
            pink_dil = cv2.dilate((pink_mask[y0:y1, x0:x1] > 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
            pink_valid = ~pink_dil
        else:
            pink_valid = np.ones((ch, cw), dtype=bool)

        # 如果 valid_mask 中包含了固定夹爪排除区等，也合入 clutter_valid（排除粉框自身，因为粉框由 Z-buffer 精确处理）。
        if valid_mask is not None:
            non_pink_invalid = (~all_valid) & pink_valid
            clutter_valid = clutter_valid & (~non_pink_invalid)

        # 提取只与确认桌面接壤的真实外边界（Free Boundary），自动剔除与绿块/粉框相接的假遮挡边。
        obs_u8 = obs_blue.astype(np.uint8)
        obs_eroded = cv2.erode(obs_u8, np.ones((3, 3), np.uint8))
        obs_border = (obs_u8 > 0) & (obs_eroded == 0)
        confirmed_desk = (~obs_blue) & all_valid
        near_desk = cv2.dilate(confirmed_desk.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        free_border = obs_border & near_desk
        if int(free_border.sum()) >= 15:
            free_border_dt = cv2.distanceTransform((~free_border).astype(np.uint8), cv2.DIST_L2, 3)
            fy, fx = np.nonzero(free_border)
            step = max(1, len(fx) // 90)
            free_border_pts = np.column_stack((fx[::step], fy[::step])).astype(np.float32)
        else:
            free_border_dt = None
            free_border_pts = np.empty((0, 2), dtype=np.float32)

        non_clutter_bg = (~obs_blue) & clutter_valid
        near_non_clutter = cv2.dilate(non_clutter_bg.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        zbuf_border = obs_border & near_non_clutter
        if int(zbuf_border.sum()) >= 15:
            zbuf_border_dt = cv2.distanceTransform((~zbuf_border).astype(np.uint8), cv2.DIST_L2, 3)
        else:
            zbuf_border_dt = free_border_dt

        # 原图高分辨率内部棱线梯度：只保留腐蚀后的蓝块内部区域，聚焦顶面与侧面交线。
        crop_bgr = frame[y0:y1, x0:x1]
        blur = cv2.GaussianBlur(crop_bgr, (3, 3), 0.8)
        gx = cv2.Sobel(blur, cv2.CV_32F, 1, 0, ksize=3)
        gy = cv2.Sobel(blur, cv2.CV_32F, 0, 1, ksize=3)
        grad_mag = np.sqrt((gx * gx + gy * gy).sum(axis=2))
        obs_inner = cv2.erode(obs_u8, np.ones((7, 7), np.uint8)) > 0
        interior_grad = np.zeros((ch, cw), dtype=np.float32)
        if np.any(obs_inner):
            vals = grad_mag[obs_inner]
            scale = max(25.0, float(np.percentile(vals, 96)))
            interior_grad[obs_inner] = np.clip(vals / scale, 0.0, 1.0)

        rvec = np.asarray(camera["rvec"], dtype=float).reshape(3)
        R = cv2.Rodrigues(rvec)[0]
        t_mm = np.asarray(camera["t_mm"], dtype=float).reshape(3)
        origin = -R.T @ t_mm
        K = np.asarray(camera["K"], dtype=float)
        dist = np.asarray(camera["dist"], dtype=float)

        cu, cv_ = float(xs.mean()), float(ys.mean())
        centroid_uv = np.array([cu, cv_], dtype=np.float64)
        xy_u = cv2.undistortPoints(centroid_uv.reshape(1, 1, 2), K, dist).ravel()
        ray = R.T @ np.r_[xy_u, 1.0]
        ray = ray / max(float(np.linalg.norm(ray)), 1e-9)

        grid_v, grid_u = np.mgrid[0:ch, 0:cw].astype(np.float32)
        pink_zbuf = _build_pink_frame_zbuf(
            pink_frame_3d, task, table_z, camera, (x0, y0), (ch, cw), grid_u, grid_v
        )

        return cls(
            rvec=rvec,
            R=R,
            t_mm=t_mm,
            origin=origin,
            K=K,
            dist=dist,
            crop_origin=np.array([x0, y0], dtype=float),
            obs_blue=obs_blue,
            clutter_valid=clutter_valid,
            free_border_dt=free_border_dt,
            zbuf_border_dt=zbuf_border_dt,
            free_border_pts=free_border_pts,
            interior_grad=interior_grad,
            obs_inner=obs_inner,
            pink_zbuf=pink_zbuf,
            pink_valid=pink_valid,
            grid_u=grid_u,
            grid_v=grid_v,
            centroid_uv=centroid_uv,
            centroid_ray=ray,
            obs_area=float(obs_blue.sum()),
        )

    def evaluate(
        self,
        center: np.ndarray,
        rotation: np.ndarray,
        edge: float,
        *,
        use_zbuf: bool = True,
        use_crease: bool = True,
    ) -> tuple[float, float, float]:
        """评估候选立方体在本视角的 `(occlusion_iou, free_edge_err_px, crease_score)`。"""
        verts = center + edge * (UNIT_CORNERS @ rotation.T)
        cam_pts = verts @ self.R.T + self.t_mm
        if float(np.min(cam_pts[:, 2])) <= 15.0:
            return 0.0, 50.0, 0.0

        uv_crop = _project_points(verts, self.rvec, self.t_mm, self.K, self.dist) - self.crop_origin
        ch, cw = self.obs_blue.shape
        if np.any(uv_crop[:, 0] < -cw) or np.any(uv_crop[:, 0] > 2 * cw):
            return 0.0, 50.0, 0.0

        front_flags = []
        for face_idx, local_n in CUBE_FACES:
            n_world = rotation @ np.asarray(local_n)
            f_center = verts[list(face_idx)].mean(axis=0)
            front_flags.append(float(n_world @ (self.origin - f_center)) > 0.0)

        if use_zbuf and self.pink_zbuf is not None:
            cube_zbuf = np.full((ch, cw), np.inf, dtype=np.float32)
            pred_raw = np.zeros((ch, cw), np.uint8)
            for (face_idx, _), is_front in zip(CUBE_FACES, front_flags):
                if not is_front:
                    continue
                idx = list(face_idx)
                _paint_quad_depth(cube_zbuf, pred_raw, uv_crop[idx], cam_pts[idx, 2], self.grid_u, self.grid_v)
            pred_bool = pred_raw > 0
            # Z-buffer 精确遮挡：近侧粉框壁深度小于蓝块时裁切，蓝块搭在粉框上时保留。
            pred_vis = pred_bool & ((cube_zbuf <= self.pink_zbuf + 1.8) | (~np.isfinite(self.pink_zbuf)))
            eval_valid = self.clutter_valid
        else:
            hull = cv2.convexHull(uv_crop.astype(np.float32))
            pred_raw = np.zeros((ch, cw), np.uint8)
            cv2.fillConvexPoly(pred_raw, np.rint(hull).astype(np.int32), 1)
            pred_bool = pred_raw > 0
            pred_vis = pred_bool
            eval_valid = self.clutter_valid & self.pink_valid

        raw_area = int(pred_bool.sum())
        if raw_area < 50:
            return 0.0, 50.0, 0.0

        p_eval = pred_vis & eval_valid
        o_eval = self.obs_blue & eval_valid
        # 防止优化器把立方体整个藏到杂物或框壁背后骗取高分。
        if int(p_eval.sum()) < int(0.40 * raw_area):
            return 0.0, 50.0, 0.0

        inter = int(np.logical_and(p_eval, o_eval).sum())
        union = int(np.logical_or(p_eval, o_eval).sum())
        iou = float(inter) / float(max(union, 1))

        # 真实外边界距离误差（保持与 eval_valid 同口径：Z-buffer 模式保留粉框上方可见边，否则仅评估桌面边界）。
        border_dt = self.zbuf_border_dt if (use_zbuf and self.pink_zbuf is not None) else self.free_border_dt
        edge_err = 0.0
        if border_dt is not None:
            sil_dists = []
            ts = np.linspace(0.15, 0.85, 6)
            for va, vb, fa, fb in CUBE_EDGES:
                if front_flags[fa] == front_flags[fb]:
                    continue
                pa, pb = uv_crop[va], uv_crop[vb]
                pts = pa[None, :] + ts[:, None] * (pb - pa)[None, :]
                ui = np.rint(pts[:, 0]).astype(int)
                vi = np.rint(pts[:, 1]).astype(int)
                in_b = (ui >= 0) & (ui < cw) & (vi >= 0) & (vi < ch)
                if not np.any(in_b):
                    continue
                ui, vi = ui[in_b], vi[in_b]
                ok = eval_valid[vi, ui]
                if use_zbuf and self.pink_zbuf is not None:
                    z_edge = (cam_pts[va, 2] + ts[in_b] * (cam_pts[vb, 2] - cam_pts[va, 2]))
                    ok = ok & ((z_edge <= self.pink_zbuf[vi, ui] + 2.0) | (~np.isfinite(self.pink_zbuf[vi, ui])))
                if np.any(ok):
                    sil_dists.append(border_dt[vi[ok], ui[ok]])
            if sil_dists:
                edge_err = float(np.mean(np.concatenate(sil_dists)))

        # 原图内部可见棱线梯度加分（区分对称剪影下的倾斜方向）。
        crease_score = 0.0
        if use_crease:
            crease_vals = []
            ts = np.linspace(0.18, 0.82, 9)
            for va, vb, fa, fb in CUBE_EDGES:
                if not (front_flags[fa] and front_flags[fb]):
                    continue
                pa, pb = uv_crop[va], uv_crop[vb]
                pts = pa[None, :] + ts[:, None] * (pb - pa)[None, :]
                ui = np.rint(pts[:, 0]).astype(int)
                vi = np.rint(pts[:, 1]).astype(int)
                in_b = (ui >= 0) & (ui < cw) & (vi >= 0) & (vi < ch)
                if not np.any(in_b):
                    continue
                ui, vi = ui[in_b], vi[in_b]
                inside = self.obs_inner[vi, ui]
                if np.any(inside):
                    crease_vals.append(self.interior_grad[vi[inside], ui[inside]])
            if crease_vals:
                crease_score = float(np.mean(np.concatenate(crease_vals)))

        return iou, edge_err, crease_score


def triangulate_undistorted_points(
    cam_a: dict,
    pts_a_uv: np.ndarray,
    cam_b: dict,
    pts_b_uv: np.ndarray,
    *,
    min_depth_mm: float = 20.0,
    max_reproj_err_px: float | None = None,
) -> dict:
    """对去畸变的匹配点做三角测量，返回基座系毫米坐标及原图像素重投影误差。"""
    if not np.isfinite(min_depth_mm) or min_depth_mm < 0.0:
        raise ValueError("min_depth_mm 需要为有限非负数")
    points_error = "匹配像素点需要相同的非空 (N, 2) 形状及有限数值"
    try:
        uv_a, uv_b = np.asarray(pts_a_uv), np.asarray(pts_b_uv)
        if np.iscomplexobj(uv_a) or np.iscomplexobj(uv_b):
            raise ValueError(points_error)
        uv_a, uv_b = uv_a.astype(np.float64, copy=False), uv_b.astype(np.float64, copy=False)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(points_error) from exc
    if (uv_a.ndim != 2 or uv_a.shape[1] != 2 or len(uv_a) == 0 or uv_a.shape != uv_b.shape
            or not np.isfinite(uv_a).all() or not np.isfinite(uv_b).all()):
        raise ValueError(points_error)

    projections = []
    normalized = []
    camera_params = []
    for cam, uv in ((cam_a, uv_a), (cam_b, uv_b)):
        rvec = np.asarray(cam["rvec"], dtype=float).reshape(3)
        t_mm = np.asarray(cam["t_mm"], dtype=float).reshape(3)
        K = np.asarray(cam["K"], dtype=float)
        dist = np.asarray(cam["dist"], dtype=float)
        R = cv2.Rodrigues(rvec)[0]
        projections.append(np.column_stack((R, t_mm)))
        normalized.append(cv2.undistortPoints(uv.reshape(-1, 1, 2), K, dist).reshape(-1, 2))
        camera_params.append((rvec, t_mm, K, dist))

    homogeneous = cv2.triangulatePoints(projections[0], projections[1], normalized[0].T, normalized[1].T).T
    finite_idx = np.flatnonzero(np.isfinite(homogeneous).all(axis=1) & (np.abs(homogeneous[:, 3]) > 1e-12))
    xyz = homogeneous[finite_idx, :3] / homogeneous[finite_idx, 3, None]
    finite_xyz = np.isfinite(xyz).all(axis=1)
    xyz, finite_idx = xyz[finite_xyz], finite_idx[finite_xyz]

    errors = np.empty(len(xyz), dtype=float)
    good = np.zeros(len(xyz), dtype=bool)
    if len(xyz):
        z1 = xyz @ projections[0][2, :3] + projections[0][2, 3]
        z2 = xyz @ projections[1][2, :3] + projections[1][2, 3]
        err1 = np.linalg.norm(_project_points(xyz, *camera_params[0]) - uv_a[finite_idx], axis=1)
        err2 = np.linalg.norm(_project_points(xyz, *camera_params[1]) - uv_b[finite_idx], axis=1)
        errors = np.maximum(err1, err2)
        good = (z1 > 0.0) & (z2 > 0.0) & (z1 > min_depth_mm) & (z2 > min_depth_mm)
        if max_reproj_err_px is not None:
            good &= errors <= max_reproj_err_px

    inliers = np.zeros(len(uv_a), dtype=bool)
    inliers[finite_idx[good]] = True
    good_3d = xyz[good]
    return {
        "points_3d_mm": good_3d,
        "center_3d_mm": np.median(good_3d, axis=0) if len(good_3d) else None,
        "reproj_err_px": float(errors.max()) if len(errors) else None,
        "inlier_reproj_err_px": float(errors[good].max()) if len(good_3d) else None,
        "inlier_mask": inliers,
        "num_inliers": int(inliers.sum()),
    }


def _triangulate_centroid_with_error(
    view_a: RenderView,
    view_b: RenderView,
    *,
    max_reproj_err_px: float | None = None,
) -> tuple[np.ndarray | None, float | None]:
    if 1.0 - float(view_a.centroid_ray @ view_b.centroid_ray) ** 2 < 1e-4:
        return None, None

    cam_a = dict(K=view_a.K, dist=view_a.dist, rvec=view_a.rvec, t_mm=view_a.t_mm)
    cam_b = dict(K=view_b.K, dist=view_b.dist, rvec=view_b.rvec, t_mm=view_b.t_mm)
    result = triangulate_undistorted_points(
        cam_a, view_a.centroid_uv.reshape(1, 2), cam_b, view_b.centroid_uv.reshape(1, 2),
        min_depth_mm=20.0, max_reproj_err_px=max_reproj_err_px,
    )
    return result["center_3d_mm"], result["inlier_reproj_err_px"]


def triangulate_centroid_rays(
    view_a: RenderView,
    view_b: RenderView,
    *,
    max_reproj_err_px: float | None = None,
) -> np.ndarray | None:
    """对两帧可见蓝块的质心去畸变并三角测量，得到三维粗初值。"""
    center, _ = _triangulate_centroid_with_error(view_a, view_b, max_reproj_err_px=max_reproj_err_px)
    return center


def solve_render_compare_pose(
    views: tuple[RenderView, RenderView],
    edge: float,
    *,
    extra_seeds: list[tuple[np.ndarray, np.ndarray]] | None = None,
    pink_frame_3d: dict | None = None,
    table_z: float | None = None,
    min_ray_angle_deg: float = 5.0,
    min_iou: float = 0.78,
) -> dict | None:
    """用双视角抗遮挡 6D 渲染对齐联合估计蓝块中心与三维旋转。"""
    va, vb = views
    ray_cos = abs(float(va.centroid_ray @ vb.centroid_ray))
    ray_angle = float(np.rad2deg(np.arccos(np.clip(ray_cos, 0.0, 1.0))))
    if ray_angle < min_ray_angle_deg:
        return None

    rough_center, centroid_reproj_px = _triangulate_centroid_with_error(va, vb)
    reproj_gate_px = max(25.0, 0.45 * np.sqrt(max(va.obs_area, vb.obs_area)))
    has_clutter = any(not view.clutter_valid.all() for view in views)
    # 两帧遮挡导致质心沿极线偏移时，即使重投影误差较小，三角测量高度也可能穿桌。
    if table_z is not None and rough_center is not None and rough_center[2] < float(table_z) + 0.25 * edge:
        rough_center = None

    # 收集多模态初值：外部几何种子 + 质心射线平放种子 + 搭粉框斜放种子。
    seeds: list[tuple[np.ndarray, np.ndarray]] = []
    if extra_seeds:
        for c0, r0 in extra_seeds:
            seeds.append((np.asarray(c0, dtype=float), _upright_axes(np.asarray(r0, dtype=float))))

    # 平放朝向网格（立方体 90° 对称）。
    base_centers = []
    if rough_center is not None and centroid_reproj_px is not None and centroid_reproj_px <= reproj_gate_px:
        base_centers.append(rough_center)
        if table_z is not None:
            # 额外补充贴桌高度初值，防止杂物挡住底部时质心射线略微偏高。
            base_centers.append(np.r_[rough_center[:2], float(table_z) + 0.5 * edge])
            if rough_center[2] > float(table_z) + 0.75 * edge:
                base_centers.append(np.r_[rough_center[:2], rough_center[2] - 0.25 * edge])
    if table_z is not None and (
        not base_centers or (has_clutter and base_centers[0][2] < float(table_z) + 0.5 * edge)
    ):
        # 遮挡下的可见质心可能来自物体的不同侧。粗初值低于平放中心时也搜索多种高度。
        heights = np.linspace(0.5, 2.5, 9) if has_clutter else (0.5,)
        for height in heights:
            plane_z = float(table_z) + height * edge
            intersections = []
            for view in views:
                ray = view.centroid_ray
                if ray[2] < -1e-6:
                    distance = (plane_z - view.origin[2]) / ray[2]
                    if distance > 20.0:
                        intersections.append(view.origin[:2] + distance * ray[:2])
            if intersections:
                base_centers.append(np.r_[np.mean(intersections, axis=0), plane_z])

    if not base_centers and not seeds:
        return None

    # 遮挡让粗评分更容易在相邻朝向间跳变，缩小偏航采样间距以保留可精修的初值。
    yaw_step = 7.5 if has_clutter else 15.0
    for c0 in base_centers:
        for yaw in np.arange(0.0, 90.0, yaw_step):
            R0 = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
            seeds.append((c0.copy(), R0))

    # 搭粉框斜放种子（向四个方向倾约 18°）。
    frame_yaw = float(pink_frame_3d["angle_deg"]) if pink_frame_3d is not None else 0.0
    tilt_center = base_centers[0] if base_centers else (rough_center if rough_center is not None else seeds[0][0])
    for az in (0.0, 90.0, 180.0, 270.0):
        R_az = Rotation.from_euler("z", az + frame_yaw, degrees=True).as_matrix()
        R_tilt = R_az @ Rotation.from_euler("y", -18.0, degrees=True).as_matrix()
        c_tilt = tilt_center.copy()
        if table_z is not None:
            c_tilt[2] = max(c_tilt[2], float(table_z) + edge * 0.52)
        seeds.append((c_tilt, _upright_axes(R_tilt)))

    def floor_penalty(center: np.ndarray, R: np.ndarray) -> float:
        if table_z is None:
            return 0.0
        verts = center + edge * (UNIT_CORNERS @ R.T)
        min_z = float(verts[:, 2].min())
        pen = max(0.0, (float(table_z) - 3.5) - min_z)
        return 0.015 * pen * pen

    def coarse_score(center: np.ndarray, R: np.ndarray) -> float:
        i0, e0, g0 = va.evaluate(center, R, edge, use_zbuf=False, use_crease=True)
        i1, e1, g1 = vb.evaluate(center, R, edge, use_zbuf=False, use_crease=True)
        return (
            0.5 * (i0 + i1)
            + 0.5 * min(i0, i1)
            - 0.012 * 0.5 * (e0 + e1)
            + 0.08 * 0.5 * (g0 + g1)
            - floor_penalty(center, R)
        )

    scored_seeds = [(coarse_score(c, R), c, R) for c, R in seeds]
    scored_seeds.sort(key=lambda item: -item[0])

    # 选取前 4 个互不重复（顶点差异 > 4 mm）的多样初值做全 6-DOF 精细优化。
    selected: list[tuple[np.ndarray, np.ndarray]] = []
    selected_cubes: list[np.ndarray] = []
    for sc, c, R in scored_seeds:
        if sc < 0.35 and selected:
            break
        cube = c + edge * (UNIT_CORNERS @ R.T)
        if any(np.linalg.norm(prev[:, None] - cube, axis=2).min(axis=1).max() < 4.5 for prev in selected_cubes):
            continue
        selected.append((c, R))
        selected_cubes.append(cube)
        if len(selected) >= 4:
            break

    if not selected:
        return None

    def full_eval(center: np.ndarray, R: np.ndarray) -> tuple[float, float, float, float]:
        i0, e0, g0 = va.evaluate(center, R, edge, use_zbuf=True, use_crease=True)
        i1, e1, g1 = vb.evaluate(center, R, edge, use_zbuf=True, use_crease=True)
        min_i = min(i0, i1)
        mean_e = 0.5 * (e0 + e1)
        mean_g = 0.5 * (g0 + g1)
        total = (
            0.5 * (i0 + i1)
            + 0.5 * min_i
            - 0.015 * mean_e
            + 0.08 * mean_g
            - floor_penalty(center, R)
        )
        return total, min_i, max(e0, e1), mean_g

    refined_solutions: list[tuple[float, float, float, np.ndarray, np.ndarray, np.ndarray]] = []
    for c_init, R_init in selected:
        def loss(p: np.ndarray) -> float:
            c_try = c_init + p[:3]
            R_try = cv2.Rodrigues(p[3:])[0] @ R_init
            total, _, _, _ = full_eval(c_try, R_try)
            return -total

        step = np.array([8.0, 8.0, 8.0, np.deg2rad(10.0), np.deg2rad(10.0), np.deg2rad(10.0)])
        simplex = np.vstack((np.zeros(6), np.diag(step)))
        res = minimize(
            loss,
            np.zeros(6),
            method="Nelder-Mead",
            options={"initial_simplex": simplex, "xatol": 0.25, "fatol": 5e-4, "maxiter": 180},
        )
        c_opt = c_init + res.x[:3]
        R_opt = _upright_axes(cv2.Rodrigues(res.x[3:])[0] @ R_init)
        total, min_i, max_e, mean_g = full_eval(c_opt, R_opt)
        cube_opt = c_opt + edge * (UNIT_CORNERS @ R_opt.T)
        if min_i >= min_iou:
            refined_solutions.append((total, min_i, max_e, c_opt, R_opt, cube_opt))

    if not refined_solutions:
        return None

    refined_solutions.sort(key=lambda s: -s[0])
    best_total, best_min_i, best_max_e, best_c, best_R, best_cube = refined_solutions[0]

    # 检查是否存在得分极其接近但物理倾角截然不同的歧义解。
    for total, _, _, _, _, other_cube in refined_solutions[1:]:
        vertex_diff = float(np.linalg.norm(other_cube[:, None] - best_cube, axis=2).min(axis=1).max())
        if best_total - total < 0.015 and vertex_diff > 0.16 * edge:
            return None

    # 计算两帧间实际顶角最小视差角。
    rays_a = best_cube - va.origin
    rays_b = best_cube - vb.origin
    rays_a /= np.maximum(np.linalg.norm(rays_a, axis=1, keepdims=True), 1e-9)
    rays_b /= np.maximum(np.linalg.norm(rays_b, axis=1, keepdims=True), 1e-9)
    min_angle = float(np.rad2deg(np.arccos(np.clip(float(np.max(np.abs((rays_a * rays_b).sum(axis=1)))), 0.0, 1.0))))
    if min_angle < min_ray_angle_deg:
        return None

    pose = cube_geometry(best_c, best_R, edge)
    pose.update(
        method="render_compare",
        silhouette_iou=float(best_min_i),
        max_outline_error_px=float(best_max_e),
        max_reprojection_error_px=float(best_max_e),
        min_ray_angle_deg=min_angle,
    )
    return pose
