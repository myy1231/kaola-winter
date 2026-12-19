"""按标定像素发射射线，对比可见网格与生产 FK 遮罩，无需图形上下文。"""

import cv2
import mujoco as mj
import numpy as np

from ..perception.cube_model_rgbd import project_fk_exclusion_mask
from ..perception.gemini305_rgbd import build_workspace_roi_mask
from .geometry import Lens, camera_pose


def box_hits(origin, rays, geom, half_size):
    """不考虑其他遮挡物时，在画幅内穿过指定物块的光线。单位 m。"""
    rotation = geom.xmat.reshape(3, 3)
    local = (origin - geom.xpos) @ rotation
    directions = rays @ rotation
    with np.errstate(divide="ignore"):
        a = (-half_size-local)/directions
        b = (half_size-local)/directions
    return np.minimum(a, b).max(axis=1).clip(min=0) <= np.maximum(a, b).min(axis=1)


class View:
    def __init__(self, name: str, lens: Lens, cfg: dict, stride: int):
        if stride <= 0:
            raise ValueError("Pixel stride must be positive")
        self.name, self.lens = name, lens
        self.shape = (lens.height, lens.width)
        v, u = np.mgrid[stride//2:lens.height:stride, stride//2:lens.width:stride]
        self.v, self.u = v.ravel(), u.ravel()
        xy = cv2.undistortPointsIter(np.c_[self.u, self.v].astype(float)[:, None], lens.K, lens.dist,
                                     None, None, (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-9))
        rays = np.c_[xy[:, 0], np.ones(len(self.v))]
        self.rays = rays / np.linalg.norm(rays, axis=1)[:, None]
        if name == "gemini305":
            gem = cfg["gemini305"]
            self.T = np.array(gem["calibration"]["T_base_ext"])
            self.open_dilate = round(gem["robot_mask_dilate_px"]*lens.width/848)
            roi = build_workspace_roi_mask(self.shape, lens.K, lens.dist, self.T,
                                            cfg["geometry"]["workspace_xy_mm"],
                                            (cfg["geometry"]["table_z_mm"], gem["roi_top_mm"]))
            self.roi = roi[self.v, self.u] != 0

    def measure(self, model, data, kin, q, *, open_gripper):
        pose = camera_pose(data, self.name)
        origin = pose[:3, 3].copy()/1000
        rays = self.rays @ pose[:3, :3].T
        ids = np.empty(len(rays), dtype=np.int32)
        distances = np.empty(len(rays))
        # 0 桌面与框，1 物块，2 机械臂外观。排除同光心的腕部镜头和所有碰撞代理。
        exclude = model.body("wrist_camera_module").id if self.name == "wrist_cam" else -1
        mj.mj_multiRay(model, data, origin, rays.ravel(), np.array([1, 1, 1, 0, 0, 0], np.uint8),
                       1, exclude, ids, distances, len(ids), 2.)
        result = {}
        for color in ("blue", "green"):
            cube = data.geom(color + "_cube_geom")
            hits = box_hits(origin, rays, cube, model.geom(cube.id).size)
            count = int(hits.sum())
            visible = int((ids == cube.id).sum())
            result[color] = dict(in_frame=count, visible=visible, fraction=visible/count if count else None)
        if self.name == "gemini305":
            mask = project_fk_exclusion_mask(self.shape, self.lens.K, self.lens.dist, self.T, kin, q,
                                             open_gripper=open_gripper,
                                             dilate_px=self.open_dilate if open_gripper else 3)
            fk = mask[self.v, self.u] != 0
            robot = (ids >= 0) & (model.geom_group[ids] == 2)
            blue = ids == model.geom("blue_cube_geom").id
            result["fk_roi"] = dict(robot=int((robot & self.roi).sum()),
                                    missed=int((robot & ~fk & self.roi).sum()),
                                    extra=int((~robot & fk & self.roi).sum()),
                                    masked_blue=int((blue & fk & self.roi).sum()))
        return result
