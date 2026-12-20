"""离线复核 open-gap 实录中的低位张爪遮挡。采集时未逐帧记录关节，不重建控制时间。"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.sensors import Cameras
from .check_loaded_jaw import jaw_angles
from .run_task2_pick_stack import _pick_machine


def frames(folder, stage, count):
    with np.load(folder / stage["depth_file"], allow_pickle=False) as archive:
        depths = archive["depth_frames_mm"]
    names = stage["frame_rgb_files"]
    if depths.shape != (count, 800, 1280) or len(names) != count:
        raise ValueError(f"Incomplete RGB-D stage: {stage['depth_file']}")
    for name, z in zip(names, depths, strict=True):
        img = cv2.imread(str(folder / name))
        if img is None or img.shape[:2] != z.shape:
            raise ValueError(f"Missing or mismatched RGB: {name}")
        yield img, z


def compare_depth(region, before, current, simulated):
    """只统计同一抓前轮廓内双帧有效像素。前移 12 mm 是遮挡评分边界，不作为测高校正。"""
    valid = region & np.isfinite(before) & (before > 0) & np.isfinite(current) & (current > 0)
    observed = valid & (before-current > 12.)
    predicted = valid & (before-simulated > 12.)
    either = observed | predicted
    both = observed & predicted
    return dict(valid_px=int(valid.sum()), measured_px=int(observed.sum()), predicted_px=int(predicted.sum()),
                iou=float(both.sum()/either.sum()) if either.any() else None,
                depth_median_abs_mm=float(np.median(abs(simulated[both]-current[both]))) if both.any() else None)


def estimate_result(machine, est, anchor, stamp):
    if est is None:
        return dict(status="missing")
    shift = float(np.linalg.norm(est.center_xyz_base_mm-anchor))
    if machine._external(stamp, est) is None:
        status = "invalid"
    elif shift > machine.cfg["push_shift_mm"]:
        status = "shift"
    else:
        status = "within"
    return dict(status=status, xyz_mm=est.center_xyz_base_mm.tolist(), confidence=float(est.confidence),
                shift_mm=shift, dz_mm=float(est.center_xyz_base_mm[2]-anchor[2]))


def analyze_cycle(folder, item, meta, camera, machine, fit):
    doc = json.loads((folder / item["file"]).read_text())
    count = meta["frames_per_pose"]
    q = np.asarray(doc["q_pre_close_deg"])
    tick = doc["pre_close_gripper_tick"]
    angles = dict(zip(("nominal", "fitted"), jaw_angles(fit, tick), strict=True))
    vision = camera.vision
    mask = vision.mask(q)
    # 抓前无逐帧 q，只有无遮挡实拍。分别以各自多帧检测中位数作锚，避免两种方法的静态偏差混用。
    before = list(frames(folder, doc["stages"]["before"], count))
    poses = [vision.fit(rgb, z, None, i) for i, (rgb, z) in enumerate(before)]
    tops = [vision.top(rgb, z, None, i) for i, (rgb, z) in enumerate(before)]
    if any(p is None or p.confidence < machine.cfg["min_external_confidence"] for p in poses+tops):
        raise ValueError(f"No reliable before anchor in {item['file']}")
    prior = np.median([p.center_xyz_base_mm for p in poses], axis=0)
    top_prior = np.median([p.center_xyz_base_mm for p in tops], axis=0)
    yaw = float(np.median([p.yaw_deg for p in poses]))
    region = vision.silhouette(prior, yaw)
    reference_depth = np.median([z for _, z in before], axis=0)
    simulated = {}
    for name, angle in angles.items():
        depth = reference_depth.copy()
        camera.arm_layer(q, angle).composite(before[0][0].copy(), depth)
        simulated[name] = depth
    rows = []
    for i, (rgb, z) in enumerate(frames(folder, doc["stages"]["pre_close"], count)):
        # i 是帧号，占位时间只在本帧内使用。无曝光时刻和同步反馈，不推断真实帧龄和 TCP 通道。
        top = vision.top(rgb, z, mask, i)
        pose = vision.fit(rgb, z, mask, i, prior)
        side = vision.external(pose, rgb, z, mask)
        gated = vision.depth_mask(q, z, prior)
        expanded = vision.fit(rgb, z, gated, i, prior)
        adaptive = vision.external(expanded, rgb, z, gated)
        bounded, _, source = vision.bounded(q, rgb, z, i, prior, side)
        rows.append(dict(index=i, top=estimate_result(machine, top, top_prior, i),
                         contour=estimate_result(machine, side, prior, i),
                         adaptive=estimate_result(machine, adaptive, prior, i),
                         bounded=estimate_result(machine, bounded, prior, i), bounded_source=source,
                         foreground={k: compare_depth(region, reference_depth, z, v)
                                     for k, v in simulated.items()}))
    return dict(cycle=doc["cycle_idx"], tilt_deg=doc["grasp_tilt_deg"], tick=tick, angles_deg=angles,
                top_anchor_mm=top_prior.tolist(), contour_anchor_mm=prior.tolist(), yaw_deg=yaw,
                reference_px=int(region.sum()), frames=rows)


def analyze(folder, fit):
    cfg = load_config()
    meta = json.loads((folder / "capture_manifest.json").read_text())
    g = cfg["gemini305"]
    calib = g["calibration"]
    expected = {k: cfg["geometry"][k] for k in
                ("gravity_compliance_deg_per_nm", "base_mount_transform", "model_zero_deg")}
    expected.update(T_base_ext=calib["T_base_ext"], cube_edge_mm=g["cube_edge_mm"],
                    disparity_shift_c_inv_mm=calib["depth_calibration"]["1280x800"]["disparity_shift_c_inv_mm"],
                    **g["offline_camera_models"]["1280x800"])
    if (meta["mode"] != "open-gap" or meta["profile"][:2] != [1280, 800]
            or not meta["cycles"] or meta["frames_per_pose"] <= 0
            or any(not np.allclose(meta[k], v, atol=1e-10, rtol=0) for k, v in expected.items())):
        raise ValueError(f"Incompatible open-gap capture: {folder}")
    g["profile"] = meta["profile"]
    kin = SO101Kinematics(cfg)
    camera = Cameras(cfg, kin, "solid", 7, 0.)
    machine = _pick_machine(cfg, kin, kin.bounds, False)
    cycles = [analyze_cycle(folder, c, meta, camera, machine, fit) for c in meta["cycles"]]
    return dict(session=folder.name, profile=g["profile"], skip_plane_check=meta["skip_plane_check"],
                per_frame_joints=False, cycles=cycles)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("fit", type=Path, help="JSON from fit_mujoco_jaw")
    args = parser.parse_args()
    cv2.setNumThreads(1)
    print(json.dumps(analyze(args.session, json.loads(args.fit.read_text())), indent=2, allow_nan=False))
