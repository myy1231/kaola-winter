"""缓降对照的两路离线传感器。物块位姿只用于成像，不传给控制器。"""

from dataclasses import replace

import numpy as np

from ..perception.gemini305_rgbd import detect_blue_cube_from_rgbd, project_robot_exclusion_mask
from ..scripts.test_ibvs_sim_offline import render_top
from ..scripts.test_task2_pbvs_sim_offline import GeminiRenderer, observation


class Cameras:
    def __init__(self, cfg, kin, backend, seed, yaw):
        self.cfg, self.kin, self.yaw = cfg, kin, yaw
        self.gem = GeminiRenderer(cfg, seed=seed)
        self.K, self.dist = kin.K, kin.dist
        self.backend = backend
        if backend not in ("light", "mujoco", "mesh"):
            raise ValueError(backend)
        if backend != "light":
            from .scene import Layout, load_scene
            profile = f"{self.gem.width}x{self.gem.height}"
            self.model, self.data = load_scene(cfg, kin, profile, Layout(source=None))
        self.stats = []

    def _forward(self, q):
        import mujoco as mj
        from .geometry import set_arm

        set_arm(self.model, self.data, self.kin, q, self.cfg["grip_open"])
        mj.mj_forward(self.model, self.data)

    def forward_camera(self, q):
        if self.backend == "light":
            return self.kin.forward_camera(q)
        from .geometry import camera_pose
        self._forward(q)
        return camera_pose(self.data, "wrist_cam")

    def wrist(self, q, target, offset):
        # 分叉时的轻量渲染器尚无 jitter_px 参数。带抖动对照在 P0 归档内运行。
        options = {"jitter_px": offset} if np.any(offset) else {}
        return render_top(self, q, target, self.cfg["image_size"], yaw_deg=self.yaw, **options)

    def _occlude(self, q, rgb, depth, v, u):
        """仅向蓝块像素发射射线。前方网格形成空洞，不额外合成夹指色。"""
        import mujoco as mj

        self._forward(q)
        rays = self.gem.rays[v, u].astype(float)
        scale = np.linalg.norm(rays, axis=1)
        rays /= scale[:, None]
        ids = np.empty(len(rays), np.int32)
        distances = np.empty(len(rays))
        mj.mj_multiRay(self.model, self.data, self.gem.origin.copy()/1000, rays.ravel(),
                       np.array([0, 0, 1, 0, 0, 0], np.uint8), 1, -1, ids, distances, len(ids), 2.)
        hidden = (ids >= 0) & (distances * 1000 < depth[v, u]*scale)
        rgb[v[hidden], u[hidden]] = 45
        depth[v[hidden], u[hidden]] = 0
        return hidden

    def external(self, stamp, target, actual, measured, *, diagnostic_without_mask=False):
        cam, gem = self.gem, self.cfg["gemini305"]
        # 仅合成蓝块和桌面。深度为几何光轴距离，已经是 mm，不做第二次视差校正。
        rgb, depth, _ = cam.render(None, observation(target, self.yaw), stamp=stamp, noise=False)
        v, u = np.nonzero(depth != cam.table)
        hidden = np.zeros(len(v), bool)
        if self.backend == "mesh" and len(v):
            hidden = self._occlude(actual, rgb, depth, v, u)
        mask = None
        if not diagnostic_without_mask:
            mask = project_robot_exclusion_mask(
                rgb.shape, cam.K, cam.dist, cam.T_base_ext, self.kin, measured,
                open_gripper=True, dilate_px=round(gem["robot_mask_dilate_px"]*cam.width/848))
        est = detect_blue_cube_from_rgbd(
            rgb, depth, cam.K, cam.dist, cam.T_base_ext, cam.roi, gem["blue_hsv"], cam.table_z,
            gem["erode_px"], gem["top_percentile"], workspace_xy_mm=self.cfg["geometry"]["workspace_xy_mm"],
            ignore_mask=mask, max_top_z_mm=gem["max_cube_top_z_mm"],
            max_footprint_mm=gem["max_cube_footprint_mm"], cube_edge_mm=cam.edge)
        usable = ~hidden & (cam.roi[v, u] != 0)
        removed = 0 if mask is None else int((usable & (mask[v, u] != 0)).sum())
        self.stats.append(dict(stamp_s=stamp, blue=len(v), hidden=int(hidden.sum()),
                               masked_visible=removed, remaining=int(usable.sum())-removed, detected=est is not None))
        return None if est is None else replace(est, timestamp_s=stamp)
