"""独立双块场景。所有安装与场景参数均以 Task 2 工作系 mm、deg 给出。"""

from dataclasses import dataclass
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..core.kinematics import MOTORS, SO101Kinematics
from .geometry import ASSETS, aligned_follower, numbers, set_arm, set_transform


@dataclass(frozen=True)
class Layout:
    # (x, y, yaw)，块与框独立，可重现实测偏心。
    blue: tuple = (225., 85., 8.)
    green: tuple = (239., -85., 12.)
    source: tuple | None = (225., 85., 0.)
    target: tuple = (239., -85., 0.)
    riser_mm: float = 0.


# 2026-12-19 只读诊断的近似摆位。图中没有粉框，不假设其实际位置。
HISTORICAL = Layout((305., 123., 62.4), (318.45, -31.65, 60.77), None, (339., -19.6, 15.1))


def planar_pose(xy_yaw: tuple, z: float) -> np.ndarray:
    x, y, yaw = xy_yaw
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
    pose[:3, 3] = [x, y, z]
    return pose


def scene_xml(cfg: dict, kin: SO101Kinematics, profile: str, layout: Layout) -> str:
    root = aligned_follower(cfg, kin, profile)
    root.set("model", "kaola_task2_geometry")
    scene = ET.parse(ASSETS / "scene.xml").getroot()
    root.append(scene.find("statistic"))
    visual = scene.find("visual")
    visual.find("global").set("offheight", "800")
    root.find("visual").extend(visual)
    root.find("asset").extend(scene.find("asset"))
    world = root.find("worldbody")
    world.extend(scene.find("worldbody"))
    table_z = cfg["geometry"]["table_z_mm"]
    edge = kin.cube_edge_mm
    if edge != cfg["gemini305"]["cube_edge_mm"] or not 0 <= layout.riser_mm <= 30:
        raise ValueError("Inconsistent cube dimensions or unsupported riser height")
    table = world.find("geom[@name='table']")
    center = np.fromstring(table.get("pos"), sep=" ")
    center[2] = table_z/1000 - float(table.get("size").split()[2])
    table.set("pos", numbers(center))
    for name, pose in (("source_frame", layout.source), ("target_frame", layout.target)):
        frame = world.find(f"body[@name='{name}']")
        if pose is None:
            world.remove(frame)
        else:
            half_height = float(frame.find("geom").get("size").split()[2])*1000
            set_transform(frame, planar_pose(pose, table_z + half_height))
    if layout.riser_mm:
        pad = ET.SubElement(world, "geom", name="riser", type="box", rgba=".5 .47 .42 1",
                            size=numbers([.025, .025, layout.riser_mm/2000]))
        set_transform(pad, planar_pose(layout.blue, table_z + layout.riser_mm/2))
    blue = world.find("body[@name='blue_cube']")
    set_transform(blue, planar_pose(layout.blue, table_z + layout.riser_mm + edge/2))
    blue.find("geom").set("size", numbers([edge/2000]*3))
    blue.find("geom").set("group", "1")
    green = ET.SubElement(world, "body", name="green_cube")
    set_transform(green, planar_pose(layout.green, table_z + edge/2))
    ET.SubElement(green, "freejoint", name="green_cube_free")
    ET.SubElement(green, "geom", name="green_cube_geom", type="box", group="1",
                  size=numbers([edge/2000]*3), mass=".02", rgba=".06 .75 .39 1",
                  friction=blue.find("geom").get("friction"))
    return ET.tostring(root, encoding="unicode")


def load_scene(cfg: dict, kin: SO101Kinematics, profile: str, layout: Layout) -> tuple:
    """加载并设置 Home，返回模型和已完成 mj_forward 的数据。"""
    model = mj.MjModel.from_xml_string(scene_xml(cfg, kin, profile, layout))
    data = mj.MjData(model)
    set_arm(model, data, kin, cfg["home_deg"], cfg["grip_open"])
    for name in MOTORS:
        data.actuator(name).ctrl[0] = data.joint(name).qpos[0]
    mj.mj_forward(model, data)
    return model, data
