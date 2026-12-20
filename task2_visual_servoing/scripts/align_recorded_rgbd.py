"""用 12-19 空爪段的外置 RGB-D 轮廓与关节历史估计归档时差，再提取独立物块观察。"""

import argparse
from concurrent.futures import ProcessPoolExecutor
from dataclasses import replace
import json
from pathlib import Path

import cv2
import mujoco as mj
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import detect_held_blue_cube_rgbd
from ..sim.dynamics import jaw_rad
from ..sim.recorded_rgbd import PAIRS, read_recording, stationary
from ..sim.scene import Layout, load_scene
from ..sim.visibility import first_hits


EMPTY = {"粉色框上方悬停", "预抓取对准", "下探抓取深度", "垂直撤离橙色框", "恢复抓前观察位"}


def alignment_scores(predicted, measured, predicted_mm, observed_mm):
    """在有效像素中同时报告二值 IoU 和深度相差不超过 10 mm 的交并比。"""
    valid = observed_mm > 0
    common = valid & predicted & measured
    union = max(1, int(np.count_nonzero(valid & (predicted | measured))))
    return [int(common.sum())/union, int(np.sum(common & (abs(predicted_mm-observed_mm) <= 10.)))/union]


def estimate_lag(cfg, kin, capture, stride):
    if not 4 <= stride <= 24:
        raise ValueError("Use a 4–24 px sampling interval")
    model, data = load_scene(cfg, kin, "1280x800", Layout())
    K, dist, T, roi = capture.camera
    y, x = np.nonzero(roi[stride//2::stride, stride//2::stride])
    v, u = y*stride+stride//2, x*stride+stride//2
    pixels = np.column_stack([u, v]).astype(float)
    xy = cv2.undistortPointsIter(pixels[:, None], K, dist, None, None,
                                 (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-9))
    rays = np.c_[xy[:, 0], np.ones(len(xy))] @ T[:3, :3].T
    scale = np.linalg.norm(rays, axis=1)
    unit, origin = rays/scale[:, None], T[:3, 3]
    grid = np.arange(-60, 201, 20)
    curves, used = [], []
    for frame in capture.frames:
        stamp = frame["time"]
        k = np.searchsorted(capture.times, stamp)
        if k < 2 or k+2 >= len(capture.motion):
            continue
        phase = capture.motion[k]["step"]
        if phase not in EMPTY or any(capture.motion[j]["step"] != phase for j in (k-2, k+2)):
            continue
        start, end = (kin.forward_tool(capture.angles[j])[:3, 3] for j in (k-2, k+2))
        if np.linalg.norm(end-start) < 4.:
            continue
        depth = capture.depth(frame, (v, u))
        # 工作区内只用离桌较高的机械臂轮廓，避开静止 40 mm 色块和框壁。
        measured = origin[2]+rays[:, 2]*depth > 60.
        curve = []
        for lag in grid:
            q = capture.joints(stamp-lag/1000)
            data.qpos[:5] = np.deg2rad(kin.effective_model_deg(q))
            data.qpos[5] = jaw_rad(2146)
            mj.mj_forward(model, data)
            ids, length = first_hits(model, data, origin/1000, unit, [0, 0, 1, 0, 0, 0])
            predicted = (ids >= 0) & (origin[2]+unit[:, 2]*length*1000 > 60.)
            curve.append(alignment_scores(predicted, measured, length*1000/scale, depth))
        curves.append(curve)
        used.append(dict(index=frame["frame_idx"], phase=phase))
    if len(used) < 10:
        raise ValueError("Too few moving frames to estimate lag")
    curves = np.asarray(curves)

    def summary(values):
        mean = np.mean(values, axis=0)
        opt = grid[np.argmax(mean, axis=0)]
        return dict(count=len(values), mask_lag_ms=int(opt[0]), depth_lag_ms=int(opt[1]),
                    iou=mean[:, 0].tolist(), depth_iou=mean[:, 1].tolist())

    phases = np.array([v["phase"] for v in used])
    return dict(grid_ms=grid.tolist(), stride_px=stride, frames=used, **summary(curves),
                by_phase={p: summary(curves[phases == p]) for p in np.unique(phases)})


def carried(cfg, kin, capture, lag_ms):
    """只用实录关节、标定和图像。角度来自六参数 RGB-D 立方体模型，受 FK 初值影响。"""
    gem, geo = cfg["gemini305"], cfg["geometry"]
    start = next(r["elapsed_s"] for r in capture.motion if r["step"] == "垂直抬离粉色框")
    end = next((r["elapsed_s"] for r in capture.motion if r["step"] == "松爪释放蓝块"), capture.times[-1])
    observed, count = [], 0
    for frame in capture.frames:
        t = frame["time"]-lag_ms/1000
        if not start <= t < end:
            continue
        count += 1
        q = capture.joints(t)
        est = detect_held_blue_cube_rgbd(
            *capture.rgbd(frame), *capture.camera, kin, q, gem["blue_hsv"], cube_edge_mm=kin.cube_edge_mm,
            grasp_depth_mm=cfg["state_machine"]["grasp_depth_mm"], max_visual_offset_mm=25.,
            estimate_tilt=True, workspace_xy_mm=geo["workspace_xy_mm"], erode_px=gem["erode_px"])
        if est is None or est.confidence < .35 or not est.tilt_measured or est.rotation_base_cube is None:
            continue
        up = est.rotation_base_cube[:, 2]
        center = est.center_xyz_base_mm-kin.cube_edge_mm/2*up
        tool = kin.forward_tool(q)
        observed.append(dict(index=frame["frame_idx"], t_s=t, center_mm=center.tolist(), up=up.tolist(),
                             rotation=est.rotation_base_cube.tolist(),
                             tool_mm=((center-tool[:3, 3]) @ tool[:3, :3]).tolist(),
                             up_tool=(up @ tool[:3, :3]).tolist(), confidence=est.confidence,
                             iou=est.iou, visible=est.visible_edge_fraction, rmse_px=est.edge_rmse_px))
    return dict(lag_ms=lag_ms, frames=count, accepted=len(observed), observations=observed)


def analyze(args):
    outputs, pair, stride, device_clock = args
    cv2.setNumThreads(1)
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    cap = read_recording(cfg, outputs, pair)
    jitter = cap.clock_offsets()
    if device_clock:
        cap = replace(cap, frames=[dict(f, time=float(f["time"]-err))
                                   for f, err in zip(cap.frames, jitter, strict=True)])
    released = any(r["step"] == "松爪释放蓝块" for r in cap.motion)
    before = stationary(cfg, cap, cap.times[0]-4.)
    repeat = stationary(cfg, cap, cap.times[0]+8.)
    after = stationary(cfg, cap, cap.times[-1]+.3) if released else None
    timing = estimate_lag(cfg, kin, cap, stride)
    lag = timing["depth_lag_ms"]
    if lag in (timing["grid_ms"][0], timing["grid_ms"][-1]):
        raise ValueError("Boundary optimum in effective frame timing")
    held = [carried(cfg, kin, cap, stamp) for stamp in (lag-20, lag, lag+20)]
    return dict(run=cap.run, recording=cap.root.name, frames=len(cap.frames), motion_rows=len(cap.times),
                clock="device" if device_clock else "host",
                host_minus_device_ms_p05_p50_p95=(np.percentile(jitter, [5, 50, 95])*1000).tolist(),
                before=before, repeat=repeat, after=after, timing=timing, held=held)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("outputs", type=Path, help="原树 outputs")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--stride", type=int, default=12)
    parser.add_argument("--device-clock", action="store_true", help="对照设备时标加接收偏差中位数")
    parser.add_argument("--jobs", type=int, choices=(1, 2, 3), default=1)
    args = parser.parse_args()
    jobs = [(args.outputs, p, args.stride, args.device_clock) for p in PAIRS]
    if args.jobs == 1:
        records = list(map(analyze, jobs))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            records = list(pool.map(analyze, jobs))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(records, allow_nan=False, indent=2)+"\n")
    for record in records:
        print(record["run"], record["timing"]["depth_lag_ms"], "ms",
              [group["accepted"] for group in record["held"]])


if __name__ == "__main__":
    main()
