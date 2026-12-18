"""用本轮实测的双框、蓝块和项目的 SO-101 碰撞模型检查抓放轨迹。"""
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import base_mount, effective_model_deg
from .planning import JOINTS


SCENE = Path(__file__).resolve().parents[2] / "models/so101/mujoco/scene.xml"


class GraspCollisionScene:
    def __init__(self, cfg, pink, orange, center, rotation):
        task = cfg["stage1_task"]
        table = cfg["geometry"]["table_z_mm"] / 1000.
        self.tcp_x = float(cfg["geometry"]["tcp_offset_mm"][0]) / 1000.
        height = task["frame_height_mm"] / 1000.
        outer, inner = (task[key] / 2000. for key in ("frame_outer_mm", "frame_inner_mm"))
        if not outer > inner > 0 or height <= 0:
            raise ValueError("方框内外尺寸或高度无效")
        spec = mujoco.MjSpec.from_file(str(SCENE))
        mount = base_mount(cfg["geometry"])
        base_body = spec.body("base_link")
        base_body.pos = mount[:3, 3] / 1000.0
        base_body.quat = Rotation.from_matrix(mount[:3, :3]).as_quat(scalar_first=True)
        spec.geom("table").pos[2] = table - spec.geom("table").size[2]
        spec.geom("blue_cube_geom").size = np.full(3, task["cube_edge_mm"] / 2000.)
        for name, frame in (("source", pink), ("target", orange)):
            body = spec.body(name + "_frame")
            body.pos = np.r_[np.asarray(frame["center_xy_mm"]) / 1000., table + height / 2.]
            a = np.deg2rad(frame["angle_deg"]) / 2.
            body.quat = [np.cos(a), 0., 0., np.sin(a)]
            for axis, direction in (("x", 0), ("y", 1)):
                for sign, suffix in ((1, "pos"), (-1, "neg")):
                    wall = spec.geom(f"{name}_wall_{axis}_{suffix}")
                    wall.pos[direction] = sign * (outer + inner) / 2.
                    wall.size[direction] = (outer - inner) / 2.
                    wall.size[1 - direction] = inner if direction == 0 else outer
                    wall.size[2] = height / 2.
                    wall.margin = .002  # 夹指与框壁之间保留 2 mm 的模型净空
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.geometry = cfg["geometry"]
        self.joints = [self.model.joint(j).qposadr[0] for j in JOINTS]
        self.site = self.model.site("gripper_frame_link").id
        self.cube = self.model.geom("blue_cube_geom").id
        self.cube_q = self.model.joint("blue_cube_free").qposadr[0]
        self.center = np.array(center) / 1000.
        self.rotation = np.array(rotation)
        self.table_geom = self.model.geom("table").id
        self.base_body = self.model.body("base_link").id
        self.walls = {g for g in range(self.model.ngeom) if "_wall_" in self.model.geom(g).name}
        self.supports = self.walls | {self.table_geom}
        self.jaw_bodies = {self.model.body(n).id for n in ("gripper_link", "moving_jaw_so101_v1_link")}

    def _set_arm(self, joints, opening):
        self.data.qpos[self.joints] = np.deg2rad(effective_model_deg(joints, self.geometry))
        jaw = self.model.joint("gripper")
        lo, hi = jaw.range
        self.data.qpos[jaw.qposadr[0]] = lo + opening / 100. * (hi - lo)

    def validate(self, steps):
        """逐段检查开爪、合爪、带物运输及松爪。块的初始支撑接触在脱离前允许。"""
        model, data = self.model, self.data
        center, rotation = self.center, self.rotation
        held_offset = held_rotation = None
        for first, last in zip(steps, steps[1:]):
            if first.holding and held_offset is None:
                self._set_arm(first.joints, first.opening)
                mujoco.mj_kinematics(model, data)
                tool = data.site_xmat[self.site].reshape(3, 3)
                held_offset = tool.T @ (center - data.site_xpos[self.site])
                # 单动夹指闭合时沿工具 +X 将物块推向固定夹指，夹持中心 X 归于标定值。
                held_offset[0] = self.tcp_x
                held_rotation = tool.T @ rotation
            # MuJoCo 夹指行程约 110°。每轴（包括开合）按不超过 1° 采样。
            count = max(1, int(np.ceil(max(np.max(np.abs(last.joints - first.joints)),
                                           1.1 * abs(last.opening - first.opening)))))
            for t in np.linspace(0., 1., count + 1):
                self._set_arm(first.joints + t * (last.joints - first.joints),
                              first.opening + t * (last.opening - first.opening))
                if first.holding:
                    mujoco.mj_kinematics(model, data)
                    tool = data.site_xmat[self.site].reshape(3, 3)
                    center = data.site_xpos[self.site] + tool @ held_offset
                    rotation = tool @ held_rotation
                data.qpos[self.cube_q:self.cube_q + 7] = np.r_[
                    center, Rotation.from_matrix(rotation).as_quat(scalar_first=True)]
                mujoco.mj_forward(model, data)
                for contact in data.contact:
                    g1, g2 = int(contact.geom1), int(contact.geom2)
                    # 底座固定在桌面边缘，调平外参下忽略其固定底座与桌面之间的静态接触。
                    if (self.table_geom in (g1, g2)
                            and self.base_body in (model.geom_bodyid[g1], model.geom_bodyid[g2])):
                        continue
                    if self.cube in (g1, g2):
                        other = g2 if g1 == self.cube else g1
                        if other in self.supports:
                            # 静置、刚开始提取和最终落桌允许支撑，但不允许搬运中扫过框壁。
                            if not first.holding or (last.waypoint == "pick_lift" and contact.dist >= -.003):
                                continue
                            if other not in self.walls and last.waypoint == "place_work" and contact.dist >= -.001:
                                continue
                        if model.geom_bodyid[other] in self.jaw_bodies:
                            if first.holding or last.holding or first.waypoint == "place_work" or contact.dist >= -.001:
                                continue
                    if contact.dist < (.002 if g1 in self.walls or g2 in self.walls else 0.):
                        names = [model.geom(g).name or model.body(model.geom_bodyid[g]).name for g in (g1, g2)]
                        raise ValueError(f"{first.name} → {last.name} 在 {t:.0%} 处净空不足："
                                         f"{' / '.join(names)}，间距 {1000 * contact.dist:.1f} mm")
