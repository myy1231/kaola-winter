"""Build the bundled tool-frame clearance envelope from the local SO-101 CAD."""

from __future__ import annotations

from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation

from ..config.loader import CONFIG_DIR


def _stl_hull(path: Path) -> np.ndarray:
    triangle = np.dtype([("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2")])
    triangles = np.frombuffer(path.read_bytes(), dtype=triangle, offset=84)
    vertices = np.unique(triangles["vertices"].reshape(-1, 3), axis=0)
    return vertices[ConvexHull(vertices).vertices]


def _origin(node: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    origin = node.find("origin")
    return (Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix(),
            np.fromstring(origin.get("xyz"), sep=" ") * 1000)


def main() -> None:
    models = CONFIG_DIR.parents[1] / "models/so101"
    urdf = ET.parse(CONFIG_DIR.parent / "models/so101/so101_new_calib.urdf")
    assets = models / "mujoco/assets"
    tool_rot, tool_pos = _origin(urdf.find("joint[@name='gripper_frame_joint']"))
    fixed = _stl_hull(assets / "wrist_roll_follower_so101_v1.stl")
    node = urdf.find("link[@name='gripper_link']/collision/geometry/mesh[@filename='assets/wrist_roll_follower_so101_v1.stl']/../..")
    fixed_rot, fixed_pos = _origin(node)
    fixed_tool = (fixed @ fixed_rot.T + fixed_pos - tool_pos) @ tool_rot

    finger = _stl_hull(assets / "moving_jaw_so101_v1.stl")
    finger_rot, finger_pos = _origin(urdf.find("link[@name='moving_jaw_so101_v1_link']/collision"))
    finger = finger @ finger_rot.T + finger_pos
    hinge = urdf.find("joint[@name='gripper']")
    hinge_rot, hinge_pos = _origin(hinge)
    axis = np.fromstring(hinge.find("axis").get("xyz"), sep=" ")
    limit = hinge.find("limit")
    angles = np.linspace(float(limit.get("lower")), float(limit.get("upper")), 24)
    assert np.max(np.linalg.norm(np.cross(finger, axis), axis=1)) * (1 - np.cos(max(np.diff(angles)) / 2)) < 0.1

    def sweep_finger(angles_rad: np.ndarray) -> np.ndarray:
        rotations = Rotation.from_rotvec(angles_rad[:, None] * axis).as_matrix()
        swept = (finger @ rotations.transpose(0, 2, 1)).reshape(-1, 3)
        swept = swept[ConvexHull(swept).vertices]
        return (swept @ hinge_rot.T + hinge_pos - tool_pos) @ tool_rot

    sweep_tool = sweep_finger(angles)
    # open_tick=2150 对应约 45°，只扫张爪附近的角度，保留指间可见区域。
    open_tool = sweep_finger(np.deg2rad(np.linspace(38.0, 54.0, 9)))

    bracket = _stl_hull(assets / "wrist_camera_hex_mount.stl")
    camera_xml = ET.parse(models / "mujoco/wrist_camera.xml")
    bracket_pose = camera_xml.find(".//geom[@name='wrist_camera_bracket']")
    bracket_rot = Rotation.from_quat(np.fromstring(bracket_pose.get("quat"), sep=" "), scalar_first=True)
    bracket_pos = np.fromstring(bracket_pose.get("pos"), sep=" ") * 1000
    bracket_tool = (bracket_rot.apply(bracket) + bracket_pos - tool_pos) @ tool_rot

    np.savez_compressed(CONFIG_DIR / "table_clearance_envelope.npz",
                        fixed_jaw_mm=fixed_tool.astype(np.float32),
                        moving_jaw_sweep_mm=sweep_tool.astype(np.float32),
                        moving_jaw_open_mm=open_tool.astype(np.float32),
                        camera_bracket_mm=bracket_tool.astype(np.float32))


if __name__ == "__main__":
    main()
