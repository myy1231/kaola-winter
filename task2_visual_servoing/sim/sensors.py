"""缓降对照的两路离线传感器。物块位姿只用于成像，不传给控制器。"""

import numpy as np

from ..scripts.test_ibvs_sim_offline import render_top
from ..scripts.test_task2_pbvs_sim_offline import GeminiRenderer, observation
from .low_view import LowView


class Cameras:
    def __init__(self, cfg, kin, backend, seed, yaw):
        self.cfg, self.kin, self.yaw = cfg, kin, yaw
        self.gem = GeminiRenderer(cfg, seed=seed)
        self.vision = LowView(cfg, kin, self.gem)
        self.K, self.dist = kin.K, kin.dist
        self.backend = backend
        if backend not in ("light", "mujoco", "mesh", "solid"):
            raise ValueError(backend)
        if backend != "light":
            from .scene import Layout, load_scene
            profile = f"{self.gem.width}x{self.gem.height}"
            self.model, self.data = load_scene(cfg, kin, profile, Layout(source=None))
            if backend == "solid":
                from .foreground import ArmRenderer
                self.renderer = ArmRenderer(self.model, self.gem)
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

    def arm_layer(self, q, angle_deg=None):
        """缓存同一实际姿态的 RGB-D 前景，供多个移块或空洞场景共用。"""
        if self.backend != "solid":
            raise ValueError("An arm layer requires the solid backend")
        self._forward(q)
        if angle_deg is not None:
            import mujoco as mj
            angle = np.deg2rad(angle_deg)
            lo, hi = self.model.joint("gripper").range
            if not lo <= angle <= hi:
                raise ValueError("Jaw angle outside the model range")
            self.data.joint("gripper").qpos[0] = angle
            mj.mj_forward(self.model, self.data)
        return self.renderer.layer(self.data)

    def wrist(self, q, target, offset):
        # 分叉时的轻量渲染器尚无 jitter_px 参数。带抖动对照在 P0 归档内运行。
        options = {"jitter_px": offset} if np.any(offset) else {}
        return render_top(self, q, target, self.cfg["image_size"], yaw_deg=self.yaw, **options)

    def _occlude(self, q, rgb, depth, v, u):
        """仅向蓝块像素发射射线。前方网格形成空洞，不额外合成夹指色。"""
        from .visibility import first_hits

        self._forward(q)
        rays = self.gem.rays[v, u].astype(float)
        scale = np.linalg.norm(rays, axis=1)
        rays /= scale[:, None]
        ids, distances = first_hits(self.model, self.data, self.gem.origin/1000, rays, [0, 0, 1, 0, 0, 0])
        hidden = (ids >= 0) & (distances * 1000 < depth[v, u]*scale)
        rgb[v[hidden], u[hidden]] = 45
        depth[v[hidden], u[hidden]] = 0
        return hidden

    def external(self, stamp, target, actual, measured, *, diagnostic_without_mask=False):
        cam = self.gem
        # 仅合成蓝块和桌面。深度为几何光轴距离，已经是 mm，不做第二次视差校正。
        rgb, depth, _ = cam.render(None, observation(target, self.yaw), stamp=stamp, noise=False)
        v, u = np.nonzero(depth != cam.table)
        hidden = np.zeros(len(v), bool)
        if self.backend == "mesh" and len(v):
            hidden = self._occlude(actual, rgb, depth, v, u)
        elif self.backend == "solid":
            hidden = self.arm_layer(actual).composite(rgb, depth)[v, u]
        mask = None if diagnostic_without_mask else self.vision.mask(measured)
        est = self.vision.top(rgb, depth, mask, stamp)
        usable = ~hidden & (cam.roi[v, u] != 0)
        removed = 0 if mask is None else int((usable & (mask[v, u] != 0)).sum())
        self.stats.append(dict(stamp_s=stamp, blue=len(v), hidden=int(hidden.sum()),
                               masked_visible=removed, remaining=int(usable.sum())-removed, detected=est is not None))
        return est
