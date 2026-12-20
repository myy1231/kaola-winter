"""把带载模拟、刚性 FK 与 RGB-D 拟合投回同一实拍区域，分别评估轮廓与深度。"""

import argparse
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import project_fk_exclusion_mask
from ..perception.gemini305_rgbd import color_mask
from ..sim.dynamics import simulate
from ..sim.recorded_rgbd import PAIRS, read_recording
from ..sim.scene import Layout, load_scene
from ..sim.transport import CANDIDATE
from ..sim.visibility import box_depth
from .replay_recorded_transport import recorded_reference


def pixel_score(observed, depth, predicted, known):
    """轮廓用所有未遮挡像素。深度只看腐蚀后共同可见的蓝面，另列有效数量。"""
    hit = predicted > 0
    area = int(((hit | observed) & known).sum())
    overlap = hit & observed & known
    inner = cv2.erode(overlap.astype(np.uint8), np.ones((5, 5), np.uint8)) != 0
    valid = inner & (depth > 0)
    delta = abs(depth[valid]-predicted[valid])
    return dict(iou=float(overlap.sum()/area) if area else None, valid=int(delta.size),
                depth_mm=float(np.median(delta)) if delta.size >= 30 else None)


def score_frame(cfg, kin, cap, frame, t, poses):
    image, depth = cap.rgbd(frame)
    K, dist, T, roi = cap.camera
    q = cap.joints(t)
    tcp = kin.forward_tcp(q, kin.tcp_offset_mm)
    rotation = tcp[:3, :3] @ np.diag([1., -1., -1.])
    center = tcp[:3, 3]+tcp[:3, 2]*(kin.cube_edge_mm/2-cfg["state_machine"]["grasp_depth_mm"])
    poses["fk"] = center, rotation
    # 统一按 FK 选区，不根据哪个预测更靠近实拍来改变窗口或遮罩。
    optical = (center-T[:3, 3]) @ T[:3, :3]
    point = cv2.projectPoints(optical, np.zeros(3), np.zeros(3), K, dist)[0]
    x, y = np.rint(point.ravel()).astype(int)
    v, u = np.mgrid[max(0, y-110):min(800, y+111), max(0, x-110):min(1280, x+111)]
    mask = project_fk_exclusion_mask(image.shape, K, dist, T, kin, q, cube_edge_mm=kin.cube_edge_mm,
                                     dilate_px=3)
    known = (mask[v, u] == 0) & (roi[v, u] != 0)
    pixels = np.column_stack([u[known], v[known]]).astype(float)
    if not len(pixels):
        return {}
    xy = cv2.undistortPointsIter(pixels[:, None], K, dist, None, None,
                                 (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 12, 1e-9))
    rays = np.c_[xy[:, 0], np.ones(len(xy))] @ T[:3, :3].T
    observed = color_mask(image[v, u], cfg["gemini305"]["blue_hsv"], min_saturation=165) != 0
    result = {}
    for name, (pos, rot) in poses.items():
        predicted = np.zeros(known.shape)
        predicted[known] = box_depth(T[:3, 3], rays, np.asarray(pos), np.asarray(rot), kin.cube_edge_mm/2)
        result[name] = pixel_score(observed, depth[v, u], predicted, known)
    return result


def compare(cfg, kin, cap, observation):
    if cap.run != observation["run"] or cap.root.name != observation["recording"]:
        raise ValueError("Recording mismatch")
    group = next(g for g in observation["held"] if g["lag_ms"] == observation["timing"]["depth_lag_ms"])
    fitted = {o["index"]: (o["center_mm"], o["rotation"]) for o in group["observations"]}
    ref, offset, _, _ = recorded_reference(kin, cap.motion, cap.acceleration, .001)
    start = next(r["elapsed_s"] for r in cap.motion if r["step"] == "垂直抬离粉色框")
    end = next((r["elapsed_s"] for r in cap.motion if r["step"] == "松爪释放蓝块"), cap.times[-1])
    jitter = cap.clock_offsets() if observation["clock"] == "device" else np.zeros(len(cap.frames))
    samples = {}
    for frame, err in zip(cap.frames, jitter, strict=True):
        t = frame["time"]-err-group["lag_ms"]/1000
        if start <= t < end:
            samples[round((t-offset)/ref.dt)] = (frame, t)
    if len(samples) != group["frames"]:
        raise ValueError("Exposure or timestamp mismatch")
    layout = Layout(blue=tuple(observation["before"]["xy_yaw"]), green=(100., -180., 0.), source=None, target=None)
    model, data = load_scene(cfg, kin, "1280x800", layout)
    rows = []

    def record(phase, k, d):
        if k not in samples:
            return
        frame, t = samples[k]
        index = frame["frame_idx"]
        cube = d.body("blue_cube")
        poses = {"contact": (cube.xpos*1000, cube.xmat.reshape(3, 3))}
        if index in fitted:
            poses["fit"] = fitted[index]
        rows.append(dict(index=index, phase=phase, scores=score_frame(cfg, kin, cap, frame, t, poses)))

    simulate(model, data, CANDIDATE, ref, monitor=record)
    record("end", len(ref.target), data)
    return dict(run=cap.run, frames=rows)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("outputs", type=Path)
    parser.add_argument("observations", type=Path, help="align_recorded_rgbd 输出，需含 rotation")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    cv2.setNumThreads(1)
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    records = json.loads(args.observations.read_text())
    results = [compare(cfg, kin, read_recording(cfg, args.outputs, pair), obs)
               for pair, obs in zip(PAIRS, records, strict=True)]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(results, allow_nan=False, indent=2)+"\n")


if __name__ == "__main__":
    main()
