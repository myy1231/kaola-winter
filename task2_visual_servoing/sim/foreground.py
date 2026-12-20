"""Gemini 工作区中来自真实网格的机器人前景。只依赖几何和已标定射线。"""

from dataclasses import dataclass
from itertools import product

import mujoco as mj
import numpy as np

from ..scripts.test_task2_pbvs_sim_offline import JAW
from .visibility import first_hits


@dataclass(frozen=True)
class ArmLayer:
    v: np.ndarray
    u: np.ndarray
    depth_mm: np.ndarray
    bgr: np.ndarray

    def composite(self, rgb, depth):
        """就地合成校正后的光轴深度，单独返回评分用的遮挡布尔图。"""
        inside = depth[self.v, self.u]
        front = (inside <= 0) | (self.depth_mm < inside)
        v, u = self.v[front], self.u[front]
        depth[v, u] = self.depth_mm[front]
        rgb[v, u] = self.bgr[front]
        occupied = np.zeros(depth.shape, bool)
        occupied[v, u] = True
        return occupied


class ArmRenderer:
    """相机固定。以无畸变的射线方向对像素分块，保守排除肯定不与外观包围盒相交的块。"""

    def __init__(self, model, camera):
        self.model = model
        self.origin = camera.origin / 1000
        self.rotation = camera.T_base_ext[:3, :3]
        self.v, self.u = np.nonzero(camera.roi)
        rays = camera.rays[self.v, self.u].astype(float)
        self.scale = np.linalg.norm(rays, axis=1)
        self.rays = rays / self.scale[:, None]
        local = rays @ self.rotation
        xy = local[:, :2] / local[:, 2:3]
        _, self.tile = np.unique((self.v // 12) * camera.width + self.u // 12, return_inverse=True)
        self.low = np.full((self.tile.max()+1, 2), np.inf)
        self.high = -self.low
        np.minimum.at(self.low, self.tile, xy)
        np.maximum.at(self.high, self.tile, xy)
        self.visual = np.flatnonzero(model.geom_group == 2)
        box = model.geom_aabb[self.visual]
        signs = np.array(list(product((-1., 1.), repeat=3)))
        self.corners = box[:, None, :3] + signs * box[:, None, 3:]
        # 与物块同色的打印件用于压力测试。板、镜头、连接器及舵机留作中性前景。
        self.colors = np.full((model.ngeom, 3), 48, np.uint8)
        for idx in self.visual:
            if model.geom_type[idx] == mj.mjtGeom.mjGEOM_MESH:
                name = model.mesh(model.geom_dataid[idx]).name
                if not name.startswith(("sts3215", "seeed_")):
                    self.colors[idx] = JAW

    def _candidates(self, data):
        rot = data.geom_xmat[self.visual].reshape(-1, 3, 3)
        rel = data.geom_xpos[self.visual] - self.origin
        p = (self.corners @ rot.transpose(0, 2, 1) + rel[:, None, :]) @ self.rotation
        selected = np.zeros(len(self.low), bool)
        for corners in p:
            if np.max(corners[:, 2]) <= 0:
                continue
            if np.min(corners[:, 2]) <= 0:
                return np.arange(len(self.v))
            xy = corners[:, :2]/corners[:, 2:]
            selected |= ((self.low <= xy.max(axis=0)+1e-7) &
                         (self.high >= xy.min(axis=0)-1e-7)).all(axis=1)
        return np.flatnonzero(selected[self.tile])

    def layer(self, data, *, full=False):
        """在 mj_forward 后读取当前姿态。full 供逐像素交叉校验。"""
        idx = np.arange(len(self.v)) if full else self._candidates(data)
        ids, length = first_hits(self.model, data, self.origin, self.rays[idx], [0, 0, 1, 0, 0, 0])
        hit = ids >= 0
        take = idx[hit]
        return ArmLayer(self.v[take], self.u[take], length[hit]*1000/self.scale[take],
                        self.colors[ids[hit]])
