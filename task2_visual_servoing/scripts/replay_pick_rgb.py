"""离线复算静止蓝块缓降和末段 RGB 定位，可选同遮罩下的理想轮廓平移对照。"""

from __future__ import annotations

import argparse
from functools import partial
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..perception.cube_model_rgbd import detect_blue_cube_from_rgb, project_cube_silhouette
from ..perception.gemini305_rgbd import (PartialCubeObservation, build_workspace_roi_mask,
                                         detect_blue_cube_from_rgbd, guarded_shift_mm)
from .replay_bare_table import _archive


def _frames(run: Path) -> list[Path]:
    """按收到外置帧的时间去重，兼容 19:33 附加的末段守卫记录。"""
    with (run / "motion.jsonl").open() as source:
        names = {Path(row["gemini_npz"]).name for row in map(json.loads, source)
                 if row["event"] in ("descent", "pick_plunge_guard") and row.get("gemini_npz")}
    guards = run / "guards.jsonl"
    if guards.exists():
        with guards.open() as source:
            names.update(f"{round(row['stamp'] * 1e9)}.npz" for row in map(json.loads, source)
                         if row["stamp"] is not None)
    if not names:
        raise ValueError(f"No descent or guard frames in {run}")
    return sorted((run / "gemini" / name for name in names), key=lambda p: int(p.stem))


def _jitter_mm(samples: list) -> float | None:
    if not samples:
        return None
    xy = np.array([s.center_xyz_base_mm[:2] for s in samples])
    return float(np.percentile(np.linalg.norm(xy - np.median(xy, axis=0), axis=1), 95))


def _sweep(xy, masks, detect, camera, shape, top, edge, limit):
    """仅按标定投影已知平移，使用实录张爪遮罩。无传感器噪声、光照变化和控制时序。"""
    def image(center, yaw):
        poly, _ = project_cube_silhouette(np.r_[center, top], yaw, *camera, cube_edge_mm=edge)
        bgr = np.zeros((*shape, 3), np.uint8)
        cv2.fillConvexPoly(bgr, np.rint(poly).astype(np.int32), (255, 0, 0))
        return bgr

    results = []
    for distance in (0., 8., 12.):
        offsets = np.arange(0., 360., 45.) if distance else [0.]
        raw, guarded = [], []
        for yaw in np.arange(0., 90., 15.):
            anchor = detect(image(xy, yaw), ignore_mask=masks[0])
            if anchor is None:
                raise ValueError(f"Cannot localize static anchor at {xy}, yaw={yaw}")
            for theta in np.deg2rad(offsets):
                shifted = xy + distance * np.array([np.cos(theta), np.sin(theta)])
                bgr = image(shifted, yaw)
                for mask in masks:
                    cube = detect(bgr, ignore_mask=mask)
                    if cube is None:
                        continue
                    raw.append(float(np.linalg.norm(cube.center_xyz_base_mm - anchor.center_xyz_base_mm)))
                    guarded.append(guarded_shift_mm(cube, anchor.center_xyz_base_mm))
        results.append(dict(distance_mm=distance, total=6*len(offsets)*len(masks), detected=len(raw),
                            raw_within_limit=sum(v <= limit for v in raw), raw_min_mm=min(raw, default=None),
                            guarded_within_limit=sum(v <= limit for v in guarded),
                            guarded_min_mm=min(guarded, default=None), guarded_max_mm=max(guarded, default=None)))
    return dict(xy_mm=xy, shifts=results)


def _observations(run: Path, detect) -> dict:
    """跨悬停、跟踪和缓降按原图去重。移动目标不套用静止位移验收。"""
    seen = set()
    logged = full = recovered = 0
    partial = []
    with (run / "motion.jsonl").open() as source:
        for row in map(json.loads, source):
            if row["event"] not in ("pick_sample", "descent") or not row.get("gemini_npz"):
                continue
            path = run / "gemini" / Path(row["gemini_npz"]).name
            if path in seen:
                continue
            seen.add(path)
            with np.load(path, allow_pickle=False) as f:
                stamp = float(f["timestamp_s"])
                if stamp != row["gemini_frame_s"] or round(stamp * 1e9) != int(path.stem):
                    raise ValueError(f"Frame timestamp mismatch in {path}")
                cube = detect(f["bgr"], ignore_mask=f["robot_mask"], report_partial=True)
            had_estimate = row.get("gemini_mm") is not None
            logged += had_estimate
            if isinstance(cube, PartialCubeObservation):
                recovered += not had_estimate
                partial.append(dict(sample_id=row["sample_id"], logged_full=had_estimate,
                                    xyz_mm=cube.center_xyz_base_mm.round(3).tolist(),
                                    edge_rmse_px=round(cube.edge_rmse_px, 3)))
            elif cube is not None:
                full += 1
    if not seen:
        raise ValueError(f"No recorded pick samples in {run}")
    return dict(run=str(run), frames=len(seen), logged_full=logged, replay_full=full,
                replay_partial=len(partial), partial_on_logged_misses=recovered,
                replay_missing=len(seen)-full-len(partial), partial_observations=partial)


def replay(run: Path, *, compare_depth=False, mask_indices=(), positions=(), observations=False) -> dict:
    cfg = load_config()
    gem = cfg["gemini305"]
    cal = gem["calibration"]
    startup = _archive(run / "startup_plane.npz")
    check = startup["bare_table_check"]
    if not check["passed"]:
        raise ValueError(f"Startup plane rejected in {run}")
    w, h, _ = startup["profile"]
    model = gem["offline_camera_models"][f"{w}x{h}"]
    camera = tuple(map(np.asarray, (model["K"], model["dist"], cal["T_base_ext"])))
    roi = build_workspace_roi_mask((h, w), *camera, cal["workspace_xy_mm"],
                                   (cal["table_z_mm"], gem["roi_top_mm"]))
    table = cal["table_z_mm"] - check["offset_error_mm"]
    edge = gem["cube_edge_mm"]
    limit = cfg["state_machine"]["push_shift_mm"]
    common = dict(K=camera[0], dist=camera[1], T_base_ext=camera[2], roi_mask=roi, blue_hsv=gem["blue_hsv"],
                  workspace_xy_mm=cal["workspace_xy_mm"], cube_edge_mm=edge)
    detect = partial(detect_blue_cube_from_rgb, **common, table_z_mm=table)
    if observations:
        if compare_depth or mask_indices or positions:
            raise ValueError("Observation replay cannot be combined with depth or static shift tests")
        return _observations(run, detect)
    files = _frames(run)
    if any(i < 0 or i >= len(files) for i in mask_indices):
        raise ValueError(f"Mask index outside [0, {len(files) - 1}]")
    masks, rgb, rgbd = {}, [], []
    for i, path in enumerate(files):
        with np.load(path, allow_pickle=False) as f:
            if round(float(f["timestamp_s"])*1e9) != int(path.stem):
                raise ValueError(f"Frame timestamp mismatch in {path}")
            bgr, mask = f["bgr"], f["robot_mask"]
            if i in mask_indices:
                masks[i] = mask
            cube = detect(bgr, ignore_mask=mask)
            if cube is not None:
                rgb.append(cube)
            if compare_depth:
                cube = detect_blue_cube_from_rgbd(
                    bgr, f["depth_mm"], **common, ignore_mask=mask, table_z_mm=cal["table_z_mm"],
                    erode_px=gem["erode_px"], top_percentile=gem["top_percentile"], fit_contour=True,
                    max_top_z_mm=gem["max_cube_top_z_mm"], max_footprint_mm=gem["max_cube_footprint_mm"])
                if cube is not None:
                    rgbd.append(cube)
    shifts = [guarded_shift_mm(s, rgb[0].center_xyz_base_mm) for s in rgb]
    report = dict(run=str(run), table_z_mm=table, frames=len(files), rgb_detected=len(rgb),
                  rgb_jitter_p95_mm=_jitter_mm(rgb), shift_limit_mm=limit,
                  static_guarded_max_mm=max(shifts, default=None), static_within_limit=sum(v <= limit for v in shifts))
    if compare_depth:
        report.update(rgbd_detected=len(rgbd), rgbd_jitter_p95_mm=_jitter_mm(rgbd))
    if mask_indices:
        report.update(mask_indices=mask_indices,
                      sweeps=[_sweep(xy, [masks[i] for i in mask_indices], detect, camera, (h, w), table + edge,
                                     edge, limit) for xy in positions or [[318., 140.5]]])
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("--observations", action="store_true", help="按原图对比全程常规定位与仅供观察的遮挡定位")
    parser.add_argument("--compare-depth", action="store_true", help="另行复算已校正的历史 RGB-D")
    parser.add_argument("--mask-indices", nargs="+", type=int, default=[], help="按去重帧索引选遮罩，开启合成对照")
    parser.add_argument("--xy", nargs=2, type=float, action="append", help="合成锚点，base 系 mm，可重复指定")
    args = parser.parse_args(argv)
    if args.xy and not args.mask_indices:
        parser.error("--xy requires --mask-indices")
    cv2.setNumThreads(1)
    if args.observations and (args.compare_depth or args.mask_indices):
        parser.error("--observations cannot be combined with depth or static shift tests")
    report = replay(args.run, compare_depth=args.compare_depth, mask_indices=args.mask_indices, positions=args.xy,
                    observations=args.observations)
    print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    if args.observations:
        return 0
    failed = report["static_within_limit"] != report["frames"]
    for sweep in report.get("sweeps", []):
        for row in sweep["shifts"]:
            expected = 0 if row["distance_mm"] else row["total"]
            failed |= row["guarded_within_limit"] != expected
    return int(failed)


if __name__ == "__main__":
    raise SystemExit(main())
