"""按标定像素发射射线，对比可见网格与生产 FK 遮罩，无需图形上下文。"""

import cv2
import mujoco as mj
import numpy as np

from ..perception.cube_model_rgbd import project_fk_exclusion_mask
from ..perception.gemini305_rgbd import build_workspace_roi_mask
from .geometry import Lens, camera_pose


def first_hits(model, data, origin_m, directions, groups, *, exclude=-1):
    """逐射线求最近的外观交点。输入单位方向，返回几何 ID 和距离（m），未命中为 -1。

    MuJoCo 3.3.7 的 mj_multiRay 在当前 MJCF 上会漏掉腕部 PCB 与部分肩部。
    保留模型的原始碰撞、惯量和相机安装，直接用 mj_ray 避免批量查询误剔除。
    """
    origin = np.ascontiguousarray(origin_m, dtype=float)
    rays = np.ascontiguousarray(directions, dtype=float)
    enabled = np.asarray(groups, dtype=np.uint8)
    ids = np.empty(len(rays), np.int32)
    distances = np.empty(len(rays))
    for i, ray in enumerate(rays):
        distances[i] = mj.mj_ray(model, data, origin, ray, enabled, 1, exclude, ids[i:i+1])
    return ids, distances


def box_depth(origin, rays, center, rotation, half_size):
    """光线与有向箱体首次交点参数。相机系 Z 分量为 1 的射线返回光轴深度，未命中为 0。"""
    local = (origin-center) @ rotation
    directions = rays @ rotation
    parallel = abs(directions) < 1e-14
    outside = np.any(parallel & (abs(local) > half_size), axis=1)
    inverse = np.divide(1., directions, where=~parallel, out=np.zeros_like(directions))
    a, b = (-half_size-local)*inverse, (half_size-local)*inverse
    near = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
    far = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
    hit = ~outside & np.isfinite(far) & (near <= far) & (far > 0)
    return np.where(hit, np.where(near > 0, near, far), 0.)


def box_hits(origin, rays, geom, half_size):
    """不考虑其他遮挡物时，在画幅内穿过指定物块的光线。单位 m。"""
    return box_depth(origin, rays, geom.xpos, geom.xmat.reshape(3, 3), half_size) > 0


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
        cubes = {}
        # 只在统计区域求最近交点。腕部只需检查穿过物块的射线。
        selected = self.roi.copy() if self.name == "gemini305" else np.zeros(len(rays), bool)
        for color in ("blue", "green"):
            cube = data.geom(color + "_cube_geom")
            hits = box_hits(origin, rays, cube, model.geom(cube.id).size)
            selected |= hits
            cubes[color] = (cube.id, int(hits.sum()))
        # 0 桌面与框，1 物块，2 机械臂外观。排除同光心的腕部镜头和所有碰撞代理。
        exclude = model.body("wrist_camera_module").id if self.name == "wrist_cam" else -1
        ids = np.full(len(rays), -1, np.int32)
        ids[selected], _ = first_hits(model, data, origin, rays[selected], [1, 1, 1, 0, 0, 0], exclude=exclude)
        result = {}
        for color, (geom_id, count) in cubes.items():
            visible = int((ids == geom_id).sum())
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
