"""用内置姿态或 motion.jsonl 的 stream.actual 检查工作系与双路投影。"""

import argparse
from itertools import product
import json
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..config.loader import load_config
from ..core.kinematics import JOINTS, SO101Kinematics
from ..perception.cube_model_rgbd import _project
from ..perception.gemini305_rgbd import apply_disparity_shift_mm
from ..sim.geometry import ASSETS, aligned_follower, camera_pose, lenses, pose_mm, set_arm


def pose_error(actual, expected):
    delta = actual[:3, :3].T @ expected[:3, :3]
    return (float(np.linalg.norm(actual[:3, 3] - expected[:3, 3])),
            float(np.degrees(Rotation.from_matrix(delta).magnitude())))


def check_alignment(cfg: dict, poses: list, profile: str) -> dict:
    if not poses:
        raise ValueError("No stream.actual poses")
    kin = SO101Kinematics(cfg)
    root = aligned_follower(cfg, kin, profile)
    model = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    data = mj.MjData(model)
    nominal = mj.MjModel.from_xml_path(str(ASSETS / "follower.xml"))
    old = mj.MjData(nominal)
    mj.mj_forward(nominal, old)
    tool = old.site("gripper_frame_link")
    old_hand_eye = np.linalg.inv(pose_mm(tool.xpos, tool.xmat)) @ camera_pose(old, "wrist_cam")
    ext = np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"])
    cameras = lenses(cfg, profile)
    # 在工作区取两个高度的固定格点。只统计参考相机画幅内、光心前方的投影。
    grid = np.array(list(product(range(160, 391, 20), range(-220, 221, 20), (0., 40.))))
    pose_errors = {}
    pixel_errors = {name: [] for name in cameras}
    raw_errors, unmounted_errors, old_pixels = [], [], []
    for q in poses:
        set_arm(model, data, kin, q, cfg["grip_open"])
        mj.mj_forward(model, data)
        ref_tool = kin.forward_tool(q)
        for name, expected in (("gripper_frame_link", ref_tool), ("tcp_open", kin.forward_tcp(q)),
                               ("tcp_closed", kin.forward_tcp(q, kin.tcp_offset_mm))):
            site = data.site(name)
            pose_errors.setdefault(name, []).append(pose_error(pose_mm(site.xpos, site.xmat), expected))
        for name, lens in cameras.items():
            expected = kin.forward_camera(q) if name == "wrist_cam" else ext
            actual = camera_pose(data, name)
            pose_errors.setdefault(name, []).append(pose_error(actual, expected))
            # 限定在镜头前方的有效归一化域，排除高阶畸变多项式在极斜射线上的折返。
            xyz = (grid - expected[:3, 3]) @ expected[:3, :3]
            front = grid[np.linalg.norm(xyz[:, :2], axis=1) < 1.4 * xyz[:, 2]]
            if not len(front):
                continue
            ref = _project(front, lens.K, lens.dist, expected)
            use = ((ref >= 0) & (ref < [lens.width, lens.height])).all(axis=1)
            points = front[use]
            pixel_errors[name].extend(np.linalg.norm(lens.project(points, actual) - ref[use], axis=1))
            if name == "wrist_cam":
                uv = lens.project(points, ref_tool @ old_hand_eye)
                old_pixels.extend(np.linalg.norm(uv - ref[use], axis=1))
        for name, angle in zip(JOINTS, q, strict=True):
            data.joint(name).qpos[0] = np.deg2rad(angle)
        mj.mj_forward(model, data)
        raw = data.site("gripper_frame_link").xpos*1000
        raw_errors.append(np.linalg.norm(raw - ref_tool[:3, 3]))
        base = kin.T_world_base
        unmounted = base[:3, :3].T @ (raw - base[:3, 3])
        unmounted_errors.append(np.linalg.norm(unmounted - ref_tool[:3, 3]))

    # 合成 SDK 原始 Z，再调用一次生产校正。无效点保持 0。
    c = cfg["gemini305"]["calibration"]["depth_calibration"][profile]["disparity_shift_c_inv_mm"]
    z = np.array([0., 250., 300., 370., 420., 490.])
    raw = np.rint(z / (1 - c*z) / .1).astype(np.uint16)
    depth_error = float(np.max(abs(apply_disparity_shift_mm(raw, .1, c) - z)))
    maxima = {key: np.max(values, axis=0).tolist() for key, values in pose_errors.items()}
    projection = {key: dict(count=len(values), max_px=float(max(values)) if values else None)
                  for key, values in pixel_errors.items()}
    passed = (all(np.max(pair) < 1e-6 for pair in maxima.values())
              and all(len(values) and np.max(values) < 1e-6 for values in pixel_errors.values())
              and depth_error <= .05)
    return dict(profile=profile, samples=len(poses), passed=bool(passed), max_mm_deg=maxima,
                projection=projection, raw_motor_median_mm=float(np.median(raw_errors)),
                raw_motor_unmounted_median_mm=float(np.median(unmounted_errors)),
                nominal_wrist_mm_deg=pose_error(old_hand_eye, kin.T_tool_cam),
                nominal_wrist_median_px=float(np.median(old_pixels)) if old_pixels else None,
                depth_roundtrip_max_mm=depth_error)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--motion-log", type=Path)
    args = parser.parse_args()
    cfg = load_config()
    poses = [cfg["home_deg"], [-41.98, 2.59, -2.81, 72.31, -91.03],
             [6., -68., 35., 72., -107.], [14., -28., 32., 78., -65.]]
    if args.motion_log:
        with args.motion_log.open(encoding="utf-8") as stream:
            poses = [row["actual"][:5] for row in map(json.loads, stream) if row["event"] == "stream"]
    results = [check_alignment(cfg, poses, key) for key in cfg["gemini305"]["offline_camera_models"]]
    print(json.dumps(results, indent=2, allow_nan=False))
    return int(not all(r["passed"] for r in results))


if __name__ == "__main__":
    raise SystemExit(main())
