"""Gemini 305 绿块 RGB-D 台架诊断，支持离线图片。"""

from __future__ import annotations

import argparse
from contextlib import ExitStack
from dataclasses import asdict
import json
from pathlib import Path
import signal
import sys
import time

import cv2
import numpy as np

from ..config.loader import load_config
from ..perception.cube_model_rgbd import draw_cube_wireframe, fit_cube_pose_rgbd, fuse_static_cube_poses
from ..perception.gemini305_rgbd import (
    Gemini305Stream, apply_disparity_shift_mm, build_workspace_roi_mask, color_mask,
)
from .run_m21_ibvs_pick import _save_overlay


def _offline_frame(paths: list[Path], cfg: dict, depth_scale_mm: float | None = None) -> tuple:
    rgb_path, depth_path = paths
    rgb = cv2.imread(str(rgb_path), cv2.IMREAD_COLOR)
    if rgb is None:
        raise ValueError(f"Unable to read RGB image {rgb_path}")
    gem = cfg["gemini305"]
    height, width = rgb.shape[:2]
    resolution = f"{width}x{height}"
    if resolution not in gem["offline_camera_models"]:
        raise ValueError(f"No sealed Gemini RGB model for {resolution}")
    model = gem["offline_camera_models"][resolution]
    K, dist = np.asarray(model["K"]), np.asarray(model["dist"])
    T = np.asarray(gem["calibration"]["T_base_ext"])
    c = gem["calibration"]["depth_calibration"][resolution]["disparity_shift_c_inv_mm"]
    if depth_path.suffix.lower() == ".npy":
        depth = np.load(depth_path, allow_pickle=False).astype(np.float32)
        source, depth_scale_mm = "corrected_mm_npy", 1.
    else:
        raw = cv2.imread(str(depth_path), cv2.IMREAD_UNCHANGED)
        if raw is None or raw.dtype != np.uint16 or raw.ndim != 2:
            raise ValueError("Depth requires a uint16 raw PNG or a corrected-mm .npy array")
        source = "cli"
        if depth_scale_mm is None:
            # 封板原始 PNG 的帧单位由采集元数据决定。
            sidecars = (depth_path.with_name(depth_path.stem.replace("_depth_raw", "") + "_meta.json"),
                        depth_path.with_name("mount_preview_meta.json"))
            for sidecar in sidecars:
                if sidecar.is_file():
                    meta = json.loads(sidecar.read_text(encoding="utf-8"))
                    depth_scale_mm = meta.get("aligned_depth_scale_mm", meta.get("depth_scale_mm"))
                    if depth_scale_mm is not None:
                        source = str(sidecar)
                        break
        if depth_scale_mm is None:
            raise ValueError("Raw offline depth PNG has no scale metadata. Supply --depth-scale-mm.")
        depth = apply_disparity_shift_mm(raw, depth_scale_mm, c)
    if depth.shape != rgb.shape[:2]:
        raise ValueError("RGB and depth must be aligned at the same resolution")
    geometry = cfg["geometry"]
    roi = build_workspace_roi_mask(rgb.shape, K, dist, T, geometry["workspace_xy_mm"],
                                    (geometry["table_z_mm"], gem["roi_top_mm"]))
    provenance = dict(depth_scale_mm=depth_scale_mm, depth_scale_source=source, disparity_shift_c_inv_mm=c)
    return [(rgb, depth, time.monotonic())], K, dist, T, roi, provenance


def _diagnose(frames: list, K: np.ndarray, dist: np.ndarray, T: np.ndarray, roi: np.ndarray,
              cfg: dict, save: Path | None, provenance: dict) -> int:
    gem, geometry, stack = cfg["gemini305"], cfg["geometry"], cfg["m22_stack"]
    workspace, table, edge = geometry["workspace_xy_mm"], geometry["table_z_mm"], gem["cube_edge_mm"]
    estimates, blue_estimates, ratios = [], [], []
    greens, blues = [], []
    for rgb, depth, stamp in frames:
        ratios.append(float(np.count_nonzero(np.isfinite(depth) & (depth > 0)) / depth.size))
        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        options = dict(workspace_xy_mm=workspace, min_z_mm=table+8., cube_edge_mm=edge,
                       erode_px=gem["erode_px"], timestamp_s=stamp)
        pairs = ((gem["green_hsv"], gem["green_min_saturation"], estimates, greens),
                 (gem["blue_hsv"], 165, blue_estimates, blues))
        for ranges, sat, poses, colors in pairs:
            mask = (color_mask(rgb, ranges, min_saturation=sat) != 0) & (roi != 0)
            if mask.any():
                colors.append(hsv[mask])
            estimate = fit_cube_pose_rgbd(rgb, depth, K, dist, T, roi, ranges,
                                          min_saturation=sat, **options)
            if estimate is not None:
                poses.append(estimate)
    green = fuse_static_cube_poses(estimates)
    blue = fuse_static_cube_poses(blue_estimates)
    green_hsv = np.percentile(np.concatenate(greens), [5, 50, 95], axis=0).round(1) if greens else None
    blue_hsv = np.percentile(np.concatenate(blues), [5, 50, 95], axis=0).round(1) if blues else None
    hue_gap = None if green_hsv is None or blue_hsv is None else float(blue_hsv[0, 0] - green_hsv[2, 0])
    report = dict(frames=len(frames), valid_depth_ratio=float(np.median(ratios)),
                  green_hsv_p5_p50_p95=None if green_hsv is None else green_hsv.tolist(),
                  blue_hsv_p5_p50_p95=None if blue_hsv is None else blue_hsv.tolist(),
                  hue_gap=hue_gap, hue_gap_warning=hue_gap is not None and hue_gap < 4.,
                  top_z_mm=None if green is None else green.top_z_mm,
                  xy_yaw=None if green is None else [*green.center_xyz_base_mm[:2], green.yaw_deg],
                  iou=None if green is None else green.iou,
                  edge_rmse_px=None if green is None else green.edge_rmse_px,
                  green_height_ok=green is not None and
                  abs(green.top_z_mm-table-stack["green_expected_height_mm"]) <= stack["green_height_tol_mm"])
    print(json.dumps(report | provenance, ensure_ascii=False, allow_nan=False))
    if save is not None:
        canvas = frames[-1][0].copy()
        for pose, color in ((green, (30, 245, 30)), (blue, (255, 255, 0))):
            if pose is not None:
                draw_cube_wireframe(canvas, pose, K, dist, T, color, edge)
        label = "Green cube missing" if green is None else (
            f"Green  Z={green.top_z_mm:.2f} mm  yaw={green.yaw_deg:.2f} deg  IoU={green.iou:.2f}")
        cv2.putText(canvas, label, (15, 25), cv2.FONT_HERSHEY_SIMPLEX, .55, (30, 245, 30), 2)
        save.parent.mkdir(parents=True, exist_ok=True)
        _save_overlay(save, canvas)
    return 0 if report["green_height_ok"] else 1


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frames", type=int, default=10)
    parser.add_argument("--save", type=Path, metavar="PNG")
    parser.add_argument("--skip-plane-check", action="store_true")
    parser.add_argument("--plane-only", action="store_true", help="Check startup geometry without requiring cubes")
    parser.add_argument("--save-plane", type=Path, metavar="NPZ", help="Save sparse startup samples before fitting")
    parser.add_argument("--sdk-path")
    parser.add_argument("--config", type=Path)
    parser.add_argument("--offline-image", type=Path, nargs=2, metavar=("RGB", "DEPTH"),
                        help="Aligned RGB with raw uint16 PNG or corrected-mm NPY depth")
    parser.add_argument("--depth-scale-mm", type=float,
                        help="Raw offline PNG mm/tick (required when no sidecar metadata exists)")
    args = parser.parse_args(argv)
    if args.frames < 1 or (args.save is not None and args.save.suffix.lower() != ".png"):
        parser.error("--frames must be positive and --save must be a .png file")
    if (args.plane_only or args.save_plane) and (args.skip_plane_check or args.offline_image):
        parser.error("--plane-only and --save-plane require the live startup check")
    if args.plane_only and args.save:
        parser.error("--plane-only has no cube overlay. Use --save-plane for the startup samples")
    try:
        cv2.setNumThreads(1)
        cfg = load_config(args.config)
        if args.offline_image:
            *data, provenance = _offline_frame(args.offline_image, cfg, args.depth_scale_mm)
            return _diagnose(*data, cfg, args.save, provenance)

        def terminate(_signal, _frame) -> None:
            raise KeyboardInterrupt

        previous = signal.signal(signal.SIGTERM, terminate)
        try:
            with ExitStack() as cleanup:
                stream = Gemini305Stream(cfg, args.sdk_path)
                cleanup.callback(stream.close)
                try:
                    stream.start(skip_plane_check=args.skip_plane_check, save_plane=args.save_plane)
                finally:
                    plane = stream.plane_report
                    if args.plane_only and plane is not None:
                        print(json.dumps({"bare_table_check": asdict(plane) | {"normal": plane.normal.tolist()}},
                                         allow_nan=False))
                if args.plane_only:
                    return 0 if plane is not None and plane.passed else 1
                frames = []
                deadline = time.monotonic() + max(5., args.frames/10)
                while len(frames) < args.frames and time.monotonic() < deadline:
                    frame = stream.get_latest_frame()
                    if frame is not None and (not frames or frame[2] > frames[-1][2]):
                        frames.append(frame)
                    time.sleep(.015)
                if len(frames) < args.frames:
                    raise RuntimeError(f"Only {len(frames)} of {args.frames} valid frames captured")
                provenance = dict(depth_scale_mm=stream.latest_depth_scale_mm, depth_scale_source="sdk",
                                  disparity_shift_c_inv_mm=stream.c_inv_mm)
                if stream.plane_report is not None:
                    plane = stream.plane_report
                    provenance["bare_table_check"] = asdict(plane) | {"normal": plane.normal.tolist()}
                return _diagnose(frames, stream.K, stream.dist, stream.T_base_ext, stream.roi, cfg, args.save,
                                 provenance)
        finally:
            signal.signal(signal.SIGTERM, previous)
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(f"Gemini 台架诊断 / bench check stopped. {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
