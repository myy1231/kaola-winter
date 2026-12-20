"""只读配对 2026-12-19 Task 1 运动日志与 Gemini 原始 D2C 录像。时间单位 s。"""

from dataclasses import dataclass
from datetime import datetime
import json
from pathlib import Path

import cv2
import numpy as np

from ..core.kinematics import JOINTS
from ..perception.cube_model_rgbd import fit_cube_pose_rgbd, fuse_static_cube_poses
from ..perception.gemini305_rgbd import apply_disparity_shift_mm, build_workspace_roi_mask

# 运行、视频、加速度档位。第二条运行在抬升途中终止。
PAIRS = (("010046-eHUjhC", "005950", 45), ("012334-uDuCSU", "012210", 45),
         ("014443-X7TMnQ", "014300", 25))


@dataclass
class Recording:
    run: str
    root: Path
    acceleration: int
    motion: list
    frames: list
    times: np.ndarray
    angles: np.ndarray
    camera: tuple
    scale: float
    shift: float

    def joints(self, t):
        if not self.times[0] <= t <= self.times[-1]:
            raise ValueError("Frame outside joint history")
        return np.array([np.interp(t, self.times, a) for a in self.angles.T])

    def depth(self, frame, index=None):
        raw = cv2.imread(str(self.root/frame["depth_file"]), cv2.IMREAD_UNCHANGED)
        if raw is None or raw.dtype != np.uint16 or raw.shape != (800, 1280):
            raise ValueError("Expected raw 1280x800 D2C depth PNG")
        return apply_disparity_shift_mm(raw if index is None else raw[index], self.scale, self.shift)

    def rgbd(self, frame):
        bgr = cv2.imread(str(self.root/frame["rgb_file"]))
        if bgr is None or bgr.shape != (800, 1280, 3):
            raise ValueError("Missing or incompatible color frame")
        return bgr, self.depth(frame)

    def clock_offsets(self):
        """设备时间加整段接收时差中位数。只消除帧间抖动，保留待估计的固定延迟。"""
        host = np.array([f["time"] for f in self.frames])
        device = np.array([f["color_device_us"] for f in self.frames], float)/1e6
        if not np.isfinite(device).all() or (np.diff(device) <= 0).any():
            raise ValueError("Invalid camera clock")
        return host-device-np.median(host-device)


def read_recording(cfg, outputs, pair):
    run, rec, accel = pair
    log = outputs / "task1-so101-runs" / f"run-20261219-{run}" / "motion.jsonl"
    root = outputs / "gemini305-grasp-diag" / f"rec-20261219-{rec}"
    meta = json.loads((root/"meta.json").read_text())
    if (meta["profile"] != "1280x800" or (meta["width"], meta["height"]) != (1280, 800)
            or meta["preset"] != "Default" or meta["align_mode"] != "SW_TD1"
            or cfg["gemini305"]["calibration"]["session_id"] != "session-20261211-190139"
            or "session-20261211-190139/" not in meta["calibration_ref"]
            or not np.isclose(meta["depth_scale_mm"], .1)):
        raise ValueError("Expected 12-11 sealed Gemini profile")
    with log.open() as fp:
        header = json.loads(next(fp))
        if header["event"] != "start" or tuple(header["joint_names"]) != JOINTS:
            raise ValueError("Unexpected motion log or axes")
        t0 = datetime.fromisoformat(header["time"]).timestamp()-header["elapsed_s"]
        motion = [r for r in map(json.loads, fp) if r["event"] == "motion"]
    if any(abs(1461+15.16*r["gripper_percent"]-r["present_ticks"]["gripper"]) > .1 for r in motion):
        raise ValueError("Unexpected gripper calibration")
    times = np.array([r["elapsed_s"] for r in motion])
    angles = np.array([r["joints_deg"] for r in motion])
    if (len(times) < 2 or angles.shape != (len(times), 5) or np.any(np.diff(times) <= 0)
            or not np.isfinite(times).all() or not np.isfinite(angles).all()):
        raise ValueError("Invalid joint history")
    with (root/"frames.jsonl").open() as fp:
        frames = [dict(r, time=r["wall_unix_s"]-t0) for r in map(json.loads, fp)
                  if r["valid_depth_ratio"] >= .75]
    wall = np.array([r["time"] for r in frames])
    mono = np.array([r["monotonic_s"] for r in frames])
    if (not frames or not np.isfinite([wall, mono]).all() or np.any(np.diff(wall) <= 0)
            or any(abs(f["color_device_us"]-f["depth_device_us"]) > 1000 for f in frames)
            or np.ptp(wall-mono) > .01 or wall[-1] < times[-1] or wall[0] > times[0]):
        raise ValueError("Recording does not cover run or host wall clock discontinuity")
    gem = cfg["gemini305"]
    lens = gem["offline_camera_models"][meta["profile"]]
    K, dist = np.asarray(lens["K"]), np.asarray(lens["dist"])
    T = np.asarray(gem["calibration"]["T_base_ext"])
    roi = build_workspace_roi_mask((800, 1280), K, dist, T, cfg["geometry"]["workspace_xy_mm"],
                                   z_levels_mm=(0., 220.))
    shift = gem["calibration"]["depth_calibration"][meta["profile"]]["disparity_shift_c_inv_mm"]
    return Recording(run, root, accel, motion, frames, times, angles, (K, dist, T, roi),
                     meta["depth_scale_mm"], shift)


def stationary(cfg, capture, stamp):
    """从无遮挡时段抽七帧。只用桌面约束、RGB-D 轮廓与工作区，不读取仿真状态。"""
    gem, geo = cfg["gemini305"], cfg["geometry"]
    edge = gem["cube_edge_mm"]
    top = geo["table_z_mm"]+edge
    estimates, indices = [], []
    for t in stamp+.3*np.arange(7):
        frame = min(capture.frames, key=lambda f: abs(f["time"]-t))
        if abs(frame["time"]-t) > .1:
            continue
        estimate = fit_cube_pose_rgbd(
            *capture.rgbd(frame), *capture.camera, gem["blue_hsv"], workspace_xy_mm=geo["workspace_xy_mm"],
            min_z_mm=geo["table_z_mm"]+8., erode_px=gem["erode_px"], min_saturation=165,
            cube_edge_mm=edge, fixed_top_z_mm=top, timestamp_s=frame["time"])
        if (estimate is not None and estimate.confidence >= .35 and estimate.iou >= .55
                and estimate.measured_top_z_mm is not None and abs(estimate.measured_top_z_mm-top) <= 8.):
            estimates.append(estimate)
            indices.append(frame["frame_idx"])
    if len(estimates) < 4:
        raise ValueError(f"Insufficient unobstructed frames at {stamp:g}")
    fused = fuse_static_cube_poses(estimates)
    span = np.linalg.norm(np.ptp([e.center_xyz_base_mm[:2] for e in estimates], axis=0))
    yaw_span = np.ptp([(e.yaw_deg-fused.yaw_deg+45.) % 90.-45. for e in estimates])
    if span > 2.5 or yaw_span > 3.:
        raise ValueError("Unstable table observations")
    return dict(xy_yaw=[*fused.center_xyz_base_mm[:2].tolist(), fused.yaw_deg], frames=indices,
                span_mm=float(span), span_deg=float(yaw_span), iou=fused.iou,
                measured_z_mm=float(np.median([e.measured_top_z_mm for e in estimates])))
