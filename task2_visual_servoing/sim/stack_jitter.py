"""Offline isolation of colour/depth jitter in stationary M2.2 recordings."""

from __future__ import annotations

from dataclasses import asdict
from unittest.mock import patch
import warnings

import numpy as np

from ..core.kinematics import wrap_angle_90
from ..perception import cube_model_rgbd as model


def read_frames(path, cfg):
    with np.load(path, allow_pickle=False) as data:
        rgb, depth, times = (data[key] for key in ("bgr", "corrected_depth_mm", "monotonic_s"))
        camera = tuple(data[key] for key in ("K", "dist", "T", "roi"))
    width, height, _ = cfg["gemini305"]["profile"]
    if times.ndim != 1 or not times.size or not np.isfinite(times).all() or not np.all(np.diff(times) > 0):
        raise ValueError(f"Invalid frame timestamps in {path}")
    if (depth.shape != (len(times), height, width) or rgb.shape != (*depth.shape, 3)
            or camera[3].shape != (height, width) or rgb.dtype != np.uint8
            or not np.issubdtype(depth.dtype, np.floating)):
        raise ValueError(f"Expected aligned colour and corrected depth in mm in {path}")
    gem = cfg["gemini305"]
    intrinsics = gem["offline_camera_models"][f"{width}x{height}"]
    expected = intrinsics["K"], intrinsics["dist"], gem["calibration"]["T_base_ext"]
    if any(not np.array_equal(x, y) for x, y in zip(camera[:3], expected)):
        raise ValueError(f"Unexpected calibration in {path}")
    return list(zip(rgb, depth, times)), camera


def reference(frames, camera, cfg):
    """Fuse unobstructed green observations, before or after manual stacking."""
    gem = cfg["gemini305"]
    poses = []
    for rgb, depth, stamp in frames:
        pose = model.fit_cube_pose_rgbd(
            rgb, depth, *camera, gem["green_hsv"], min_saturation=gem["green_min_saturation"],
            workspace_xy_mm=cfg["geometry"]["workspace_xy_mm"], min_z_mm=cfg["geometry"]["table_z_mm"]+8.,
            cube_edge_mm=gem["cube_edge_mm"], erode_px=gem["erode_px"], timestamp_s=stamp)
        if pose is not None:
            poses.append(pose)
    result = model.fuse_static_cube_poses(poses)
    if result is None or len(poses)*2 < len(frames):
        raise ValueError("Missing unobstructed green reference")
    return result


def median_depth(frames):
    """Use positive finite samples with a strict majority at each pixel."""
    data = np.stack([depth for _, depth, _ in frames])
    valid = (data > 0) & np.isfinite(data)
    data[~valid] = np.nan
    with warnings.catch_warnings():
        warnings.filterwarnings("ignore", message="All-NaN slice encountered", category=RuntimeWarning)
        out = np.nanmedian(data, axis=0)
    out[valid.sum(axis=0)*2 <= len(frames)] = 0
    return out


def depth_control(frames):
    """Non-causal control for offline diagnosis only. Preserve current depth holes."""
    median = median_depth(frames)
    return [(rgb, np.where(np.isfinite(z) & (z > 0), median, 0.), t) for rgb, z, t in frames]


def jitter(pairs):
    """Population dispersion of top-centre poses, with 90-degree square symmetry."""
    if len(pairs) < 2:
        return None
    green, blue = np.asarray(pairs, dtype=float).transpose(1, 0, 2)
    report = {}
    for name, poses in (("green", green), ("blue", blue), ("relative", blue-green)):
        angles = np.deg2rad(4*poses[:, 3])
        center = np.rad2deg(np.arctan2(np.mean(np.sin(angles)), np.mean(np.cos(angles))))/4
        yaw = np.array([wrap_angle_90(a-center) for a in poses[:, 3]])
        report[name] = dict(z_median_mm=float(np.median(poses[:, 2])),
                            yaw_std_deg=float(np.std(yaw)), yaw_span_deg=float(np.ptp(yaw)),
                            z_std_mm=float(np.std(poses[:, 2])), z_span_mm=float(np.ptp(poses[:, 2])),
                            xy_span_mm=float(np.linalg.norm(np.ptp(poses[:, :2], axis=0))))
    return report


def trace_window(frames, camera, cfg, locked):
    """Single-thread offline replay. Observe the verifier's fits without changing its decisions."""
    limits = cfg["m22_stack"]["state_machine"]
    fits = {}
    original = model.fit_cube_pose_rgbd

    def observe(*args, **kwargs):
        # A failed tracking hint can recurse. The outer return is the final pose.
        pose = original(*args, **kwargs)
        color = "green" if kwargs.get("allow_occluded_top") else "blue"
        fits[kwargs["timestamp_s"], color] = pose
        return pose

    with patch.object(model, "fit_cube_pose_rgbd", observe):
        result = model.verify_stacked_cubes_rgbd(frames, *camera, cfg, locked_green=locked)
    pairs = []
    for _, _, stamp in frames:
        green, blue = (fits[stamp, color] for color in ("green", "blue"))
        if (green is None or green.measured_top_z_mm is None or blue is None
                or green.confidence < limits["min_green_confidence"]
                or blue.confidence < limits["min_blue_confidence"]):
            pairs.append(None)
        else:
            pairs.append([[*p.center_xyz_base_mm, p.yaw_deg] for p in (green, blue)])
    valid = [pair for pair in pairs if pair is not None]
    if len(valid) != result.paired_frames:
        raise RuntimeError("Diagnostic and verifier pairing disagree")
    return dict(verification=asdict(result), jitter=jitter(valid), pairs=pairs)
