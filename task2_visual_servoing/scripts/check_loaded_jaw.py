"""从带载 roll-sweep 原帧复算指块间距。只读离线诊断，不更新标定或控制参数。"""

import argparse
import json
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from scripts import p1_fit_tcp as tcp
from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import detect_held_blue_cube_rgbd
from ..sim.geometry import Lens, set_arm
from ..sim.scene import Layout, load_scene
from ..sim.visibility import box_hits
from .check_mujoco_trajectory import finger_distances_mm


def jaw_angles(fit, tick):
    low, high = fit["train_tick_bounds"]
    if not low <= tick <= high:
        raise ValueError(f"Outside measured jaw range: {tick}")
    # 原线性百分比映射取自同次空爪实录，避免在这里另存一份设备零位。
    rows = sorted(fit["rows"], key=lambda r: r["tick"])
    baseline = np.interp(tick, [r["tick"] for r in rows], [r["nominal_deg"] for r in rows])
    candidate = fit["angle_at_1800_deg"] + fit["slope_deg_per_tick"] * (tick-1800)
    return float(baseline), candidate


def place_cube(model, data, center, rotation, angle):
    quat = np.roll(Rotation.from_matrix(rotation).as_quat(), 1)
    data.joint("blue_cube_free").qpos[:] = np.r_[center/1000, quat]
    data.joint("gripper").qpos[0] = np.deg2rad(angle)
    mj.mj_forward(model, data)
    return finger_distances_mm(model, data)


def outer_edge(model, data, rgb, camera):
    """固定指尖外轮廓到实图蓝色边界的单向距离。与同色物块重合的边不评分。"""
    pose, K, dist, roi = camera
    lens = Lens(1280, 800, K, dist)
    tool = data.site("gripper_frame_link")
    uv = lens.project(tool.xpos[None]*1000, pose)[0]
    x, y = np.rint(uv).astype(int)
    v, u = np.mgrid[max(0, y-128):min(800, y+128), max(0, x-128):min(1280, x+128)]
    pixels = np.c_[u.ravel(), v.ravel()].astype(float)
    xy = cv2.undistortPointsIter(pixels[:, None], K, dist, None, None,
                                 (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-9))
    rays = np.c_[xy[:, 0], np.ones(len(xy))] @ pose[:3, :3].T
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    origin = pose[:3, 3].copy()/1000
    ids = np.empty(len(rays), np.int32)
    lengths = np.empty(len(rays))
    # 只渲染机械臂外观。用拟合方块的完整投影（含被遮挡面）另行排除同色边。
    mj.mj_multiRay(model, data, origin, rays.ravel(), np.array([0, 0, 1, 0, 0, 0], np.uint8),
                   1, -1, ids, lengths, len(ids), 2.)
    cube = data.geom("blue_cube_geom")
    overlap = box_hits(origin, rays, cube, model.geom(cube.id).size).reshape(v.shape)
    near_cube = cv2.dilate(overlap.astype(np.uint8), np.ones((13, 13), np.uint8))
    fixed = model.mesh("wrist_roll_follower_so101_v1").id
    z = ((origin + rays*lengths[:, None] - tool.xpos) @ tool.xmat.reshape(3, 3)[:, 2])*1000
    tip = (ids >= 0) & (model.geom_dataid[ids] == fixed) & (z > -35.)
    adjacent_air = cv2.dilate((ids < 0).reshape(v.shape).astype(np.uint8), np.ones((3, 3), np.uint8))
    edge = tip.reshape(v.shape) & (adjacent_air != 0) & (near_cube == 0) & (roi[v, u] != 0)
    hsv = cv2.cvtColor(rgb[v, u], cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, (90, 100, 45), (130, 255, 255))
    boundary = blue - cv2.erode(blue, np.ones((3, 3), np.uint8))
    count = int(edge.sum())
    if count < 12 or not boundary.any():
        return dict(pixels=count, median_px=None)
    distance = cv2.distanceTransform(255-boundary, cv2.DIST_L2, cv2.DIST_MASK_PRECISE)
    return dict(pixels=count, median_px=float(np.median(distance[edge])))


def replay_pose(folder, doc, camera, cfg, kin, model, data, fit):
    frames = tcp._load_pose_frames(folder, doc)
    ticks = doc["gripper_ticks_frames"]
    if not doc["holding_valid"] or len(frames) != len(ticks) or len(ticks) != doc["total_frames"]:
        raise ValueError(f"Missing held frames in {doc['file']}")
    edge, depth = kin.cube_edge_mm, cfg["state_machine"]["grasp_depth_mm"]
    ext, K, dist, roi = camera
    pairs = []
    for rgb, corrected, q in frames:
        # 采集文件已按档位校正过一次。保留历史标定脚本的搜索范围与质量门槛。
        est = detect_held_blue_cube_rgbd(
            rgb, corrected, K, dist, ext, roi, kin, q, cfg["gemini305"]["blue_hsv"],
            cube_edge_mm=edge, grasp_depth_mm=depth, max_visual_offset_mm=25., estimate_tilt=True,
            workspace_xy_mm=cfg["geometry"]["workspace_xy_mm"], erode_px=cfg["gemini305"]["erode_px"])
        pairs.append((q, est))
    obs = tcp._aggregate_pose_estimates(
        doc, kin, pairs, cube_edge_mm=edge, grasp_depth_mm=depth, min_confidence=tcp.DEFAULT_MIN_CONFIDENCE,
        max_frame_std_mm=tcp.DEFAULT_MAX_FRAME_STD_MM, rgb_path=None)
    row = dict(pose=obs.pose_idx, accepted=obs.accepted, reason=obs.reject_reason, frames=len(frames),
               valid=obs.valid_frames, tick=doc["gripper_tick_mean"], load=doc["gripper_load_mean"])
    if not obs.accepted:
        return row

    # 先逐帧求距离再汇总，避免在 90° 对称的两个朝向之间平均出虚假的斜角。
    measured = []
    for i, (q, est) in enumerate(pairs):
        if (est is None or est.confidence < tcp.DEFAULT_MIN_CONFIDENCE or est.iou < .55
                or not est.tilt_measured or est.rotation_base_cube is None):
            continue
        tool = kin.forward_tool(q)
        grasp = est.center_xyz_base_mm - depth * est.rotation_base_cube[:, 2]
        measured.append((i, tool[:3, :3].T @ (grasp-tool[:3, 3])))
    # 旧聚合器只返回保留数，按同一 MAD 规则恢复帧号并核对。
    if len(measured) > obs.valid_frames:
        points = np.asarray([p for _, p in measured])
        errors = np.linalg.norm(points - np.median(points, axis=0), axis=1)
        gate = max(2.5, 3.5 * 1.4826 * np.median(errors))
        measured = [m for m, err in zip(measured, errors, strict=True) if err <= gate]
    if len(measured) != obs.valid_frames:
        raise ValueError("Mismatch between measured orientations and retained frames")
    samples = []
    for i, _ in measured:
        q, est = pairs[i]
        tick = ticks[i]
        center = est.center_xyz_base_mm - edge/2 * est.rotation_base_cube[:, 2]
        tool = kin.forward_tool(q)
        local = tool[:3, :3].T @ (center-tool[:3, 3])
        baseline, candidate = jaw_angles(fit, tick)
        set_arm(model, data, kin, q, 0.)
        original = place_cube(model, data, center, est.rotation_base_cube, baseline)
        gaps = place_cube(model, data, center, est.rotation_base_cube, candidate)
        aligned = place_cube(model, data, center, tool[:3, :3] @ np.diag([1., -1., -1.]), candidate)
        samples.append(dict(frame=i, center_tool_mm=local.tolist(), baseline_moving=original["moving_finger"],
                            fixed=gaps["fixed_finger"], moving=gaps["moving_finger"],
                            aligned_fixed=aligned["fixed_finger"], aligned_moving=aligned["moving_finger"]))
    rep = min(samples, key=lambda r: np.linalg.norm(r["center_tool_mm"] - obs.p_center_tool_mm))["frame"]
    q, est = pairs[rep]
    set_arm(model, data, kin, q, 0.)
    place_cube(model, data, est.center_xyz_base_mm - edge/2 * est.rotation_base_cube[:, 2],
               est.rotation_base_cube, jaw_angles(fit, ticks[rep])[1])
    gaps = {k: float(np.median([s[k] for s in samples]))
            for k in ("baseline_moving", "moving", "fixed", "aligned_moving", "aligned_fixed")}
    row.update(center_tool_mm=obs.p_center_tool_mm.tolist(), tilt_deg=obs.cube_tilt_in_tool_deg,
               frame_std_mm=obs.frame_std_mm, median_gap_mm=gaps, representative=rep,
               fixed_outer_edge=outer_edge(model, data, frames[rep][0], camera), samples=samples)
    return row


def analyze(folder, fit):
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    meta = json.loads((folder/"capture_manifest.json").read_text(encoding="utf-8"))
    calib = cfg["gemini305"]["calibration"]
    expected = {k: cfg["geometry"][k] for k in
                ("gravity_compliance_deg_per_nm", "base_mount_transform", "model_zero_deg")}
    expected.update(T_base_ext=calib["T_base_ext"], cube_edge_mm=kin.cube_edge_mm,
                    grasp_depth_mm=cfg["state_machine"]["grasp_depth_mm"],
                    disparity_shift_c_inv_mm=calib["depth_calibration"]["1280x800"]["disparity_shift_c_inv_mm"])
    if (meta["mode"] != "roll-sweep" or meta["profile"][:2] != [1280, 800]
            or any(not np.allclose(meta[k], v, atol=1e-10, rtol=0) for k, v in expected.items())):
        raise ValueError(f"Incompatible roll-sweep calibration: {folder}")
    camera = tcp._camera_from_manifest(meta, cfg)
    model, data = load_scene(cfg, kin, "1280x800", Layout())
    rows = []
    for item in meta["poses"]:
        doc = json.loads((folder/item["file"]).read_text(encoding="utf-8"))
        rows.append(replay_pose(folder, doc, camera, cfg, kin, model, data, fit))
    accepted = [r for r in rows if r["accepted"]]
    summary = {}
    if accepted:
        summary = {k: float(np.median([abs(r["median_gap_mm"][k]) for r in accepted]))
                   for k in accepted[0]["median_gap_mm"]}
    return dict(session=folder.name, plane_check=meta["bare_table_plane_check"],
                capture_tcp_mm=meta["tcp_offset_mm_config"], replay_tcp_mm=kin.tcp_offset_mm.tolist(),
                accepted=len(accepted), median_abs_pose_gap_mm=summary, rows=rows)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("fit", type=Path, help="JSON from fit_mujoco_jaw")
    parser.add_argument("folders", type=Path, nargs="+")
    args = parser.parse_args()
    fit = json.loads(args.fit.read_text(encoding="utf-8"))
    print(json.dumps([analyze(p, fit) for p in args.folders], indent=2, allow_nan=False))
