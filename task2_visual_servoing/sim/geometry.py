"""从只读 SO101 MJCF 构造与 Task 2 工作系一致的几何模型。"""

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..core.kinematics import JOINTS, SO101Kinematics

ASSETS = Path(__file__).resolve().parents[2] / "models/so101/mujoco"
CV_TO_GL = np.diag([1., -1., -1., 1.])
# 原模块原点位于支架镜头侧，实拍背板在另一面。支架 STL 厚 4.2 mm。
MOUNT_PLATE_MM = 4.2


def pose_mm(position_m, rotation) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = np.asarray(rotation).reshape(3, 3)
    pose[:3, 3] = np.asarray(position_m) * 1000
    return pose


def camera_pose(data: mj.MjData, name: str) -> np.ndarray:
    cam = data.cam(name)
    return pose_mm(cam.xpos, cam.xmat) @ CV_TO_GL


def numbers(values) -> str:
    return " ".join(str(float(x)) for x in values)


def set_transform(node: ET.Element, transform: np.ndarray) -> None:
    node.attrib.pop("euler", None)
    node.set("pos", numbers(transform[:3, 3] / 1000))
    node.set("quat", numbers(np.roll(Rotation.from_matrix(transform[:3, :3]).as_quat(), 1)))


@dataclass(frozen=True)
class Lens:
    width: int
    height: int
    K: np.ndarray
    dist: np.ndarray

    @property
    def fovy(self) -> float:
        return float(np.degrees(2 * np.arctan(self.height / (2 * self.K[1, 1]))))

    def project(self, points_mm: np.ndarray, world_from_cam: np.ndarray) -> np.ndarray:
        """投影至标定图像，保留画幅外坐标，光心后方返回 NaN。"""
        local = (points_mm - world_from_cam[:3, 3]) @ world_from_cam[:3, :3]
        pixels = np.full((len(local), 2), np.nan)
        front = local[:, 2] > 0
        if front.any():
            pixels[front] = cv2.projectPoints(local[front], np.zeros(3), np.zeros(3),
                                             self.K, self.dist)[0][:, 0]
        return pixels


def lenses(cfg: dict, profile: str) -> dict[str, Lens]:
    wrist = cfg["geometry"]["camera"]
    gem = cfg["gemini305"]["offline_camera_models"][profile]
    return {
        "wrist_cam": Lens(*wrist["image_size"], np.array(wrist["K"]), np.array(wrist["dist"])),
        "gemini305": Lens(*map(int, profile.split("x")), np.array(gem["K"]), np.array(gem["dist"])),
    }


def aligned_follower(cfg: dict, kin: SO101Kinematics, profile: str) -> ET.Element:
    """生成内存 MJCF。基座只在此调平，Gemini 已在工作系中。"""
    root = ET.parse(ASSETS / "follower.xml").getroot()
    root.find("compiler").set("meshdir", str(ASSETS / "assets"))
    world = root.find("worldbody")
    set_transform(world.find("body[@name='base_link']"), kin.T_world_base)
    grip = world.find(".//body[@name='gripper_link']")
    tool = grip.find("site[@name='gripper_frame_link']")
    rotation = Rotation.from_quat(np.roll(np.fromstring(tool.get("quat"), sep=" "), -1))
    grip_from_tool = pose_mm(np.fromstring(tool.get("pos"), sep=" "), rotation.as_matrix())
    for name, offset in (("tcp_open", kin.open_tcp_mm), ("tcp_closed", kin.tcp_offset_mm)):
        tcp = grip_from_tool.copy()
        tcp[:3, 3] += tcp[:3, :3] @ offset
        set_transform(ET.SubElement(grip, "site", name=name, group="3", size="0.001"), tcp)

    grip.remove(grip.find("include[@file='wrist_camera.xml']"))
    mount = ET.parse(ASSETS / "wrist_camera.xml").getroot().find("body")
    grip.append(mount)
    module = mount.find("body[@name='wrist_camera_module']")
    wrist = module.find("camera[@name='wrist_cam']")
    # 机构安装与成像分开。PCB 贴在支架背面，标定光心无需位于镜头前表面。
    tilt = Rotation.from_euler("xyz", np.fromstring(module.get("euler"), sep=" "))
    grip_from_module = pose_mm(np.fromstring(module.get("pos"), sep=" "), tilt.as_matrix())
    pcb = module.find("geom[@name='wrist_camera_pcb']")
    thickness_mm = 2000 * float(pcb.get("size").split()[2])
    grip_from_module[:3, 3] += grip_from_module[:3, 2] * (MOUNT_PLATE_MM + thickness_mm)
    set_transform(module, grip_from_module)
    set_transform(wrist, np.linalg.inv(grip_from_module) @ grip_from_tool @ kin.T_tool_cam @ CV_TO_GL)
    ext = ET.SubElement(world, "camera", name="gemini305", mode="fixed")
    set_transform(ext, np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"]) @ CV_TO_GL)
    for cam, lens in lenses(cfg, profile).items():
        node = world.find(f".//camera[@name='{cam}']")
        node.set("fovy", str(lens.fovy))
        node.set("resolution", f"{lens.width} {lens.height}")
    return root


def set_arm(model: mj.MjModel, data: mj.MjData, kin: SO101Kinematics,
            motor_deg: np.ndarray, opening_pct: float) -> None:
    """仅用于位置回放。写入反馈对应的连杆角，调用方设置物块后执行 mj_forward。"""
    q = np.asarray(motor_deg, dtype=float)
    if q.shape != (5,) or not np.isfinite(q).all() or not 0 <= opening_pct <= 100:
        raise ValueError("Expected five finite motor angles and gripper opening in [0, 100]")
    for name, rad in zip(JOINTS, np.deg2rad(kin.effective_model_deg(q)), strict=True):
        data.joint(name).qpos[0] = rad
    # 继承原模型百分比端点映射。夹指角没有实机独立标定。
    low, high = model.joint("gripper").range
    data.joint("gripper").qpos[0] = low + (high - low) * opening_pct / 100
