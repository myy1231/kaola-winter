#!/usr/bin/env python3
"""Orbbec Gemini 305 D2C acquisition fix and stratified verification tool.

Verifies:
1. Software AlignFilter with TargetDistortion=1.0, MatchTargetRes=1.0, GapFillCopy=0.0
   against raw RGB (with BROWN_CONRADY_K6 lens distortion) and analytic projection.
2. Stratified edge registration separating Class A sharp non-occluded cliff edges
   from Class B continuous base-ramp edges and Class C stereo half-occlusion /
   low-height frame edges.
3. Preset and alignment-mode comparison (Default vs High Accuracy vs HW_MODE).

Hardware safety: read-only camera capture only; zero robot arm/serial access.
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
import time
import warnings
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def _import_pyorbbecsdk(sdk_path: str | None) -> Any:
    """Import pyorbbecsdk, falling back to discovered /tmp staging directories."""
    if sdk_path:
        sys.path.insert(0, str(Path(sdk_path).expanduser().resolve()))
    try:
        import pyorbbecsdk as ob

        return ob
    except ModuleNotFoundError:
        candidates = sorted(glob.glob("/tmp/kaola-gemini305.*/sdk"))
        for cand in reversed(candidates):
            if (Path(cand) / "pyorbbecsdk").is_dir():
                sys.path.insert(0, cand)
                import pyorbbecsdk as ob

                return ob
        raise


DEFAULT_REF_DIR = Path("outputs/gemini305-eval/session-20261208-195204")

# Physics-stratified edge taxonomy for the reference tabletop scene.
EDGE_CLASS_MAP: dict[tuple[str, str], str] = {
    # Class A: sharp non-occluded top/silhouette cliff edges (true D2C test).
    ("green_cube", "upper_back"): "class_a_cliff",
    ("green_cube", "upper_left"): "class_a_cliff",
    ("green_cube", "upper_right"): "class_a_cliff",
    ("blue_cube", "upper_right"): "class_a_cliff",
    ("orange_block", "upper_back"): "class_a_cliff",
    ("orange_block", "upper_right"): "class_a_cliff",
    # Class B: continuous wall-to-floor base edges (no height cliff at RGB bottom boundary).
    ("green_cube", "lower_front"): "class_b_base_ramp",
    ("green_cube", "lower_right"): "class_b_base_ramp",
    ("orange_block", "lower_right"): "class_b_base_ramp",
    ("orange_block", "lower_front"): "class_b_base_ramp",
    ("orange_block", "lower_left"): "class_b_base_ramp",
    ("blue_cube", "lower_right"): "class_b_base_ramp",
    ("blue_cube", "lower_left"): "class_b_base_ramp",
    # Class C: left-side stereo half-occlusion shadow / pink-wall adjacent / thin 7-10 mm frames.
    ("orange_block", "upper_left"): "class_c_occlusion_or_thin",
    ("blue_cube", "upper_left"): "class_c_occlusion_or_thin",
    ("blue_cube", "right_side"): "class_c_occlusion_or_thin",
}


def classify_edge(obj_name: str, edge_name: str) -> str:
    """Return physical edge class for stratified D2C evaluation."""
    if (obj_name, edge_name) in EDGE_CLASS_MAP:
        return EDGE_CLASS_MAP[(obj_name, edge_name)]
    if "frame" in obj_name:
        return "class_c_occlusion_or_thin"
    return "class_c_occlusion_or_thin"


def serialize_intrinsic(intrinsic: Any) -> dict[str, Any]:
    return {
        "width": int(intrinsic.width), "height": int(intrinsic.height),
        "fx": float(intrinsic.fx), "fy": float(intrinsic.fy),
        "cx": float(intrinsic.cx), "cy": float(intrinsic.cy),
    }


def serialize_distortion(distortion: Any) -> dict[str, Any]:
    coefficients = {
        key: float(getattr(distortion, key))
        for key in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")
    }
    return {"model": str(distortion.model), **coefficients}


def serialize_extrinsic(transform: Any) -> dict[str, Any]:
    return {
        "rotation": np.asarray(transform.rot, dtype=float).reshape(3, 3).tolist(),
        "translation_mm": np.asarray(transform.transform, dtype=float).reshape(3).tolist(),
    }


def serialize_camera_param(cp: Any) -> dict[str, Any]:
    """Keep the archived RGB-D metadata schema for all calibration tools."""
    return {
        "depth_intrinsic": serialize_intrinsic(cp.depth_intrinsic),
        "rgb_intrinsic": serialize_intrinsic(cp.rgb_intrinsic),
        "depth_distortion": serialize_distortion(cp.depth_distortion),
        "rgb_distortion": serialize_distortion(cp.rgb_distortion),
        "depth_to_rgb": serialize_extrinsic(cp.transform),
    }


def load_confirmed_preset(device: Any, name: str, timeout_s: float = 5.0) -> str:
    """Allow transient readback errors while the firmware applies a preset."""
    device.load_preset(name)
    time.sleep(0.35)
    deadline = time.monotonic() + timeout_s
    while True:
        try:
            reported = device.get_current_preset_name()
        except Exception as error:  # SDK OBError does not inherit from RuntimeError.
            reported = f"readback failed ({error})"
        if reported == name:
            return reported
        if time.monotonic() >= deadline:
            raise RuntimeError(f"Expected camera preset {name!r}, last readback: {reported!r}")
        time.sleep(0.2)


def read_align_filter_config(af: Any) -> dict[str, float]:
    """Read back all scalar config fields of an AlignFilter."""
    out: dict[str, float] = {}
    for item in af.get_config_schema_vec():
        out[item.name] = float(af.get_config_value(item.name))
    return out


def capture_paired_frames(
    ob: Any,
    dev: Any,
    preset_name: str,
    width: int,
    height: int,
    fps: int,
    align_mode: str,
    n_frames: int,
    warmup_s: float,
    also_capture_raw_and_td0: bool = False,
) -> dict[str, Any]:
    """Capture paired RGB + Depth framesets under a given preset and alignment mode."""
    confirmed_preset = load_confirmed_preset(dev, preset_name)

    pipe = ob.Pipeline(dev)
    cfg = ob.Config()
    c_prof = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR).get_video_stream_profile(
        width, height, ob.OBFormat.MJPG, fps
    )
    d_prof = pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_video_stream_profile(
        width, height, ob.OBFormat.Y16, fps
    )
    cfg.enable_stream(c_prof)
    cfg.enable_stream(d_prof)

    af_main = None
    af_td0 = None
    if align_mode == "HW":
        cfg.set_align_mode(ob.OBAlignMode.HW_MODE)
    else:
        cfg.set_align_mode(ob.OBAlignMode.DISABLE)
        af_main = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
        af_main.set_config_value("TargetDistortion", 1.0 if align_mode == "SW_TD1" else 0.0)
        af_main.set_config_value("MatchTargetRes", 1.0)
        af_main.set_config_value("GapFillCopy", 0.0)
        if also_capture_raw_and_td0:
            af_td0 = ob.AlignFilter(align_to_stream=ob.OBStreamType.COLOR_STREAM)
            af_td0.set_config_value("TargetDistortion", 0.0)
            af_td0.set_config_value("MatchTargetRes", 1.0)
            af_td0.set_config_value("GapFillCopy", 0.0)

    pipe.start(cfg)
    try:
        t0 = time.time()
        while time.time() - t0 < warmup_s:
            pipe.wait_for_frames(500)

        rgbs: list[np.ndarray] = []
        depths_aligned: list[np.ndarray] = []
        depths_raw: list[np.ndarray] = []
        depths_td0: list[np.ndarray] = []
        ts_pairs: list[dict[str, int]] = []
        scale_mm = 0.1
        cam_param = serialize_camera_param(pipe.get_camera_param())
        af_cfg = read_align_filter_config(af_main) if af_main is not None else {}

        deadline = time.time() + max(10.0, n_frames * 0.5 + 5.0)
        while len(depths_aligned) < n_frames and time.time() < deadline:
            fs = pipe.wait_for_frames(500)
            if fs is None:
                continue
            cf_raw = fs.get_color_frame()
            df_raw = fs.get_depth_frame()
            if cf_raw is None or df_raw is None:
                continue

            if af_main is not None:
                fs_main = af_main.process(fs)
                if fs_main is None:
                    continue
                fs_main = fs_main.as_frame_set()
                cf = fs_main.get_color_frame()
                df = fs_main.get_depth_frame()
            else:
                cf, df = cf_raw, df_raw

            if cf is None or df is None:
                continue
            rgb = cv2.imdecode(np.frombuffer(cf.get_data(), dtype=np.uint8), cv2.IMREAD_COLOR)
            if rgb is None:
                continue

            d_arr = np.frombuffer(df.get_data(), dtype=np.uint16).reshape(df.get_height(), df.get_width()).copy()
            scale_mm = float(df.get_depth_scale())

            if also_capture_raw_and_td0 and af_td0 is not None:
                fs0 = af_td0.process(fs)
                if fs0 is None:
                    continue
                df0 = fs0.as_frame_set().get_depth_frame()
                if df0 is None:
                    continue
                d_raw_arr = (
                    np.frombuffer(df_raw.get_data(), dtype=np.uint16)
                    .reshape(df_raw.get_height(), df_raw.get_width())
                    .copy()
                )
                d_td0_arr = (
                    np.frombuffer(df0.get_data(), dtype=np.uint16).reshape(df0.get_height(), df0.get_width()).copy()
                )
                depths_raw.append(d_raw_arr)
                depths_td0.append(d_td0_arr)

            rgbs.append(rgb)
            depths_aligned.append(d_arr)
            ts_pairs.append(
                {
                    "color_device_us": int(cf.get_timestamp_us()),
                    "depth_device_us": int(df.get_timestamp_us()),
                }
            )
    finally:
        pipe.stop()

    return {
        "preset": confirmed_preset,
        "align_mode": align_mode,
        "rgbs": rgbs,
        "depths_aligned": depths_aligned,
        "depths_raw": depths_raw,
        "depths_td0": depths_td0,
        "scale_mm": scale_mm,
        "camera_param": cam_param,
        "align_filter_config": af_cfg,
        "timestamps": ts_pairs,
    }


def fit_tabletop_height_mm(
    depth_u16: np.ndarray,
    scale_mm: float,
    rgb_intrinsic: dict[str, float],
    valid_min_mm: float = 150.0,
    valid_max_mm: float = 1000.0,
) -> tuple[np.ndarray, dict[str, float]]:
    """Back-project aligned depth with RGB pinhole intrinsics and fit tabletop plane via RANSAC."""
    h, w = depth_u16.shape
    z = depth_u16.astype(np.float64) * scale_mm
    valid = (z > valid_min_mm) & (z < valid_max_mm)
    fx, fy = rgb_intrinsic["fx"], rgb_intrinsic["fy"]
    cx, cy = rgb_intrinsic["cx"], rgb_intrinsic["cy"]
    yy, xx = np.mgrid[0:h, 0:w]
    X = (xx - cx) * z / fx
    Y = (yy - cy) * z / fy

    # Use workspace central band for plane fitting.
    mask_ws = valid.copy()
    mask_ws[: int(0.32 * h), :] = False
    mask_ws[int(0.90 * h) :, :] = False
    mask_ws[:, : int(0.16 * w)] = False
    mask_ws[:, int(0.84 * w) :] = False

    pts = np.stack([X[mask_ws], Y[mask_ws], z[mask_ws]], axis=-1)
    rng = np.random.default_rng(42)
    sub = pts[rng.choice(len(pts), size=min(10000, len(pts)), replace=False)]

    best_inliers = np.zeros(len(sub), dtype=bool)
    for _ in range(180):
        tri = sub[rng.choice(len(sub), 3, replace=False)]
        n = np.cross(tri[1] - tri[0], tri[2] - tri[0])
        ln = float(np.linalg.norm(n))
        if ln < 1e-6:
            continue
        n /= ln
        if n[2] > 0:
            n = -n
        d = -float(np.dot(n, tri[0]))
        inl = np.abs(sub @ n + d) < 3.0
        if int(inl.sum()) > int(best_inliers.sum()):
            best_inliers = inl

    in_pts = sub[best_inliers]
    mean = in_pts.mean(axis=0)
    _, _, vt = np.linalg.svd(in_pts - mean)
    n = vt[-1]
    if n[2] > 0:
        n = -n
    d = -float(np.dot(n, mean))
    rmse = float(np.sqrt(np.mean((in_pts @ n + d) ** 2)))

    height = np.full((h, w), np.nan, dtype=np.float64)
    height[valid] = X[valid] * n[0] + Y[valid] * n[1] + z[valid] * n[2] + d
    return height, {"plane_rmse_mm": rmse, "inlier_ratio": float(best_inliers.mean())}


def analytic_project_depth_to_rgb(
    depth_raw_u16: np.ndarray,
    scale_mm: float,
    camera_param: dict[str, Any],
    apply_rgb_distortion: bool,
) -> np.ndarray:
    """Analytically project raw depth into RGB pixels (with or without RGB distortion)."""
    h, w = depth_raw_u16.shape
    z = depth_raw_u16.astype(np.float64) * scale_mm
    valid = (z > 150.0) & (z < 1000.0)

    di = camera_param["depth_intrinsic"]
    ri = camera_param["rgb_intrinsic"]
    rd = camera_param["rgb_distortion"]
    R = np.array(camera_param["depth_to_rgb"]["rotation"], dtype=np.float64)
    t = np.array(camera_param["depth_to_rgb"]["translation_mm"], dtype=np.float64)

    yy, xx = np.mgrid[0:h, 0:w]
    Xd = (xx[valid] - di["cx"]) * z[valid] / di["fx"]
    Yd = (yy[valid] - di["cy"]) * z[valid] / di["fy"]
    Zd = z[valid]
    pts_d = np.stack([Xd, Yd, Zd], axis=-1)
    pts_c = pts_d @ R.T + t[None, :]

    K_rgb = np.array([[ri["fx"], 0.0, ri["cx"]], [0.0, ri["fy"], ri["cy"]], [0.0, 0.0, 1.0]], dtype=np.float64)
    if apply_rgb_distortion:
        dist = np.array(
            [rd["k1"], rd["k2"], rd["p1"], rd["p2"], rd["k3"], rd["k4"], rd["k5"], rd["k6"]],
            dtype=np.float64,
        )
    else:
        dist = np.zeros(8, dtype=np.float64)

    img_pts, _ = cv2.projectPoints(
        pts_c.reshape(-1, 1, 3),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        K_rgb,
        dist,
    )
    uv = img_pts.reshape(-1, 2)
    u = np.round(uv[:, 0]).astype(int)
    v = np.round(uv[:, 1]).astype(int)
    zc_u16 = np.round(pts_c[:, 2] / scale_mm).astype(np.uint16)

    keep = (u >= 0) & (u < w) & (v >= 0) & (v < h) & (pts_c[:, 2] > 150.0)
    u, v, zc_u16 = u[keep], v[keep], zc_u16[keep]

    # Z-buffer splat
    order = np.argsort(zc_u16)[::-1]
    out = np.zeros((h, w), dtype=np.uint16)
    out[v[order], u[order]] = zc_u16[order]
    return out


def verify_coordinate_distortion(
    depth_raw: np.ndarray,
    depth_td1: np.ndarray,
    depth_td0: np.ndarray,
    scale_mm: float,
    camera_param: dict[str, Any],
) -> dict[str, Any]:
    """Compare SDK TD=1 and TD=0 against analytic projections and distortion-warped TD=0."""
    proj_dist = analytic_project_depth_to_rgb(depth_raw, scale_mm, camera_param, apply_rgb_distortion=True)
    proj_pin = analytic_project_depth_to_rgb(depth_raw, scale_mm, camera_param, apply_rgb_distortion=False)

    h, w = depth_raw.shape
    ri = camera_param["rgb_intrinsic"]
    K = np.array([[ri["fx"], 0, ri["cx"]], [0, ri["fy"], ri["cy"]], [0, 0, 1]], dtype=np.float64)
    rd = camera_param["rgb_distortion"]
    dist = np.array([rd["k1"], rd["k2"], rd["p1"], rd["p2"], rd["k3"], rd["k4"], rd["k5"], rd["k6"]], dtype=np.float64)

    # Warp pinhole TD=0 into distorted RGB pixel coordinates using camera_param.
    yy, xx = np.mgrid[0:h, 0:w].astype(np.float64)
    pts = np.stack([xx.ravel(), yy.ravel()], axis=-1).reshape(-1, 1, 2)
    undist_map = cv2.undistortPoints(pts, K, dist, P=K).reshape(h, w, 2)
    td0_warped = cv2.remap(
        depth_td0,
        undist_map[:, :, 0].astype(np.float32),
        undist_map[:, :, 1].astype(np.float32),
        interpolation=cv2.INTER_NEAREST,
    )

    def corr_depth_patch(a: np.ndarray, b: np.ndarray, y0: int, y1: int, x0: int, x1: int) -> tuple[float, float, float]:
        pa = a[y0:y1, x0:x1].astype(np.float32) * float(scale_mm)
        pb = b[y0:y1, x0:x1].astype(np.float32) * float(scale_mm)
        va, vb = pa > 150.0, pb > 150.0
        if va.mean() < 0.3 or vb.mean() < 0.3:
            return 0.0, 0.0, 0.0
        pa[~va] = float(np.median(pa[va]))
        pb[~vb] = float(np.median(pb[vb]))
        pa -= float(pa.mean())
        pb -= float(pb.mean())
        (dx, dy), resp = cv2.phaseCorrelate(pa, pb)
        return float(dx), float(dy), float(resp)

    # Regions with genuine depth structure for phase-correlation registration verification.
    regions = {
        "center_cubes": (280, 420, 350, 460),
        "orange_block_left": (260, 380, 210, 310),
        "arm_top_mid": (40, 240, 300, 480),
        "arm_top_right": (10, 230, 520, 740),
        "workspace_wide": (240, 450, 180, 620),
    }

    region_shifts: dict[str, Any] = {}
    for name, (y0, y1, x0, x1) in regions.items():
        dx1, dy1, r1 = corr_depth_patch(td0_warped, depth_td1, y0, y1, x0, x1)
        dx0, dy0, r0 = corr_depth_patch(depth_td0, depth_td1, y0, y1, x0, x1)
        region_shifts[name] = {
            "td1_vs_warped_td0_px": [round(dx1, 3), round(dy1, 3)],
            "td1_vs_warped_td0_norm_px": round(float(np.hypot(dx1, dy1)), 3),
            "td1_vs_warped_td0_resp": round(r1, 3),
            "td0_vs_td1_px": [round(dx0, 3), round(dy0, 3)],
            "td0_vs_td1_norm_px": round(float(np.hypot(dx0, dy0)), 3),
            "td0_vs_td1_resp": round(r0, 3),
        }

    # Exact pixelwise depth agreement.
    def depth_agreement(a: np.ndarray, b: np.ndarray) -> dict[str, float]:
        m = (a > 0) & (b > 0)
        diff = np.abs(a[m].astype(np.float64) - b[m].astype(np.float64)) * scale_mm
        return {
            "overlap_px": int(m.sum()),
            "within_1mm_ratio": round(float((diff <= 1.0).mean()), 4) if m.any() else 0.0,
            "abs_diff_median_mm": round(float(np.median(diff)), 3) if m.any() else 0.0,
            "abs_diff_p95_mm": round(float(np.percentile(diff, 95)), 3) if m.any() else 0.0,
        }

    # Analytic distortion magnitude at corners & workspace blocks
    sample_uv = np.array(
        [[424, 265], [100, 100], [748, 100], [100, 430], [748, 430], [260, 340], [400, 340]],
        dtype=np.float64,
    ).reshape(-1, 1, 2)
    undist_uv = cv2.undistortPoints(sample_uv, K, dist, P=K).reshape(-1, 2)
    lens_shifts = {}
    labels = ["center", "corner_tl", "corner_tr", "corner_bl", "corner_br", "orange_block", "blue_green_cubes"]
    for lbl, p, u in zip(labels, sample_uv.reshape(-1, 2), undist_uv):
        d = p - u
        lens_shifts[lbl] = {
            "pixel_xy": [float(p[0]), float(p[1])],
            "distortion_shift_px": [round(float(d[0]), 3), round(float(d[1]), 3)],
            "distortion_norm_px": round(float(np.hypot(d[0], d[1])), 3),
        }

    return {
        "td1_vs_warped_td0_agreement": depth_agreement(depth_td1, td0_warped),
        "td1_vs_analytic_distorted_agreement": depth_agreement(depth_td1, proj_dist),
        "td0_vs_analytic_distorted_agreement": depth_agreement(depth_td0, proj_dist),
        "td0_vs_analytic_pinhole_agreement": depth_agreement(depth_td0, proj_pin),
        "region_gradient_shifts": region_shifts,
        "rgb_lens_distortion_shifts": lens_shifts,
    }


def _bilinear_sample_2d(arr: np.ndarray, xs: np.ndarray, ys: np.ndarray) -> np.ndarray:
    """Bilinear sample of a 2D array (NaN-aware for float height maps)."""
    x0 = np.floor(xs).astype(int)
    y0 = np.floor(ys).astype(int)
    dx = xs - x0
    dy = ys - y0
    v00 = arr[y0, x0]
    v10 = arr[y0, x0 + 1]
    v01 = arr[y0 + 1, x0]
    v11 = arr[y0 + 1, x0 + 1]
    return (
        v00 * (1 - dx) * (1 - dy)
        + v10 * dx * (1 - dy)
        + v01 * (1 - dx) * dy
        + v11 * dx * dy
    )


def measure_stratified_edges(
    rgb: np.ndarray,
    height_mm: np.ndarray,
    d2c_ref_json: dict[str, Any],
) -> dict[str, Any]:
    """Measure RGB-to-depth edge offsets along reference segments, stratified by physics class."""
    lab = cv2.cvtColor(rgb, cv2.COLOR_BGR2LAB).astype(np.float64)
    h, w = height_mm.shape

    s_grid = np.arange(-14.0, 14.25, 0.25)  # step 0.25 px
    half_grad = 6  # +-1.5 px -> total 3.0 px span (12 steps)
    s_mid = s_grid[half_grad:-half_grad]

    edge_records: list[dict[str, Any]] = []
    class_buckets: dict[str, list[float]] = {
        "class_a_cliff": [],
        "class_b_base_ramp": [],
        "class_c_occlusion_or_thin": [],
    }

    for obj_name, obj_data in d2c_ref_json["objects"].items():
        is_frame = "frame" in obj_name
        min_step_mm = 2.5 if is_frame else 8.0
        for edge_name, edata in obj_data["edges"].items():
            eclass = classify_edge(obj_name, edge_name)
            p0 = np.array(edata["search_segment_xy_px"][0], dtype=np.float64)
            p1 = np.array(edata["search_segment_xy_px"][1], dtype=np.float64)
            inside = np.array(edata["inside_xy_px"], dtype=np.float64)
            vec = p1 - p0
            length = float(np.linalg.norm(vec))
            if length < 1e-3:
                continue
            t_dir = vec / length
            n_dir = np.array([-t_dir[1], t_dir[0]], dtype=np.float64)
            if np.dot(n_dir, inside - 0.5 * (p0 + p1)) < 0:
                n_dir = -n_dir  # positive s points inward toward object interior

            offsets: list[float] = []
            ts = np.linspace(0.12, 0.88, 9)
            for t in ts:
                c = p0 + t * vec
                pts = c[None, :] + s_grid[:, None] * n_dir[None, :]
                xs, ys = pts[:, 0], pts[:, 1]
                if (xs < 2).any() or (xs > w - 3).any() or (ys < 2).any() or (ys > h - 3).any():
                    continue

                # Bilinear color Lab profile & RGB edge peak within +-4 px
                c_prof = np.stack([_bilinear_sample_2d(lab[:, :, ch], xs, ys) for ch in range(3)], axis=-1)
                cg = np.linalg.norm(c_prof[2 * half_grad :] - c_prof[: -2 * half_grad], axis=1)
                m_c = np.abs(s_mid) <= 4.0
                if not m_c.any() or np.max(cg[m_c]) < 4.0:
                    continue
                s_rgb = float(s_mid[m_c][int(np.argmax(cg[m_c]))])

                # Bilinear height profile & positive step gradient (outside -> inside)
                h_prof = _bilinear_sample_2d(height_mm, xs, ys)
                dh = h_prof[2 * half_grad :] - h_prof[: -2 * half_grad]
                valid_dh = np.isfinite(dh) & (dh >= min_step_mm)
                if not valid_dh.any():
                    continue

                # Find local peaks of dh; prefer the prominent peak closest to s_rgb
                # so interior height noise does not hijack a clean exterior cliff.
                max_dh = float(np.nanmax(dh[valid_dh]))
                prom_thresh = max(min_step_mm, 0.45 * max_dh)
                cand_idx = []
                for idx in range(len(dh)):
                    if not valid_dh[idx] or dh[idx] < prom_thresh:
                        continue
                    left_ok = idx == 0 or not np.isfinite(dh[idx - 1]) or dh[idx] >= dh[idx - 1]
                    right_ok = idx == len(dh) - 1 or not np.isfinite(dh[idx + 1]) or dh[idx] >= dh[idx + 1]
                    if left_ok and right_ok:
                        cand_idx.append(idx)
                if not cand_idx:
                    cand_idx = [int(np.nanargmax(np.where(valid_dh, dh, -1e9)))]

                best_idx = min(cand_idx, key=lambda idx: abs(float(s_mid[idx]) - s_rgb))
                s_dep = float(s_mid[best_idx])
                off = float(s_dep - s_rgb)
                offsets.append(off)

            if offsets:
                class_buckets[eclass].extend(offsets)
            abs_o = [abs(x) for x in offsets]
            edge_records.append(
                {
                    "object": obj_name,
                    "edge": edge_name,
                    "class": eclass,
                    "measured": len(offsets),
                    "sampled": len(ts),
                    "within_3px": sum(x <= 3.0 for x in abs_o),
                    "signed_median_px": round(float(np.median(offsets)), 3) if offsets else None,
                    "abs_median_px": round(float(np.median(abs_o)), 3) if offsets else None,
                    "abs_max_px": round(float(max(abs_o)), 3) if offsets else None,
                    "offsets_px": [round(x, 2) for x in offsets],
                }
            )

    summary_by_class: dict[str, Any] = {}
    for cls, vals in class_buckets.items():
        if not vals:
            summary_by_class[cls] = {"paired_sections": 0}
            continue
        abs_v = [abs(x) for x in vals]
        within = sum(x <= 3.0 for x in abs_v)
        summary_by_class[cls] = {
            "paired_sections": len(vals),
            "within_3px": within,
            "over_3px": len(vals) - within,
            "within_3px_rate": round(within / len(vals), 4),
            "abs_median_px": round(float(np.median(abs_v)), 3),
            "abs_p90_px": round(float(np.percentile(abs_v, 90)), 3),
            "abs_max_px": round(float(max(abs_v)), 3),
        }

    return {"summary_by_class": summary_by_class, "edges": edge_records}


def compute_top_coverage(
    depths_u16: list[np.ndarray],
    scale_mm: float,
    top_sampling_json: dict[str, Any],
    inset_px: int = 3,
) -> dict[str, float]:
    """Compute valid-depth coverage (%) inside inset top polygons of objects and tabletop."""
    h, w = depths_u16[0].shape
    d_stack = np.stack(depths_u16, axis=0).astype(np.float64) * scale_mm
    valid = (d_stack > 150.0) & (d_stack < 1000.0)

    out: dict[str, float] = {}
    # Tabletop rough ROI (central band)
    out["workspace_roi_pct"] = round(float(valid[:, 200:460, 180:650].mean() * 100.0), 2)

    poly_sources = [
        ("blue_cube", top_sampling_json["scenes"]["original"]["objects"]["blue_cube"]["rgb_top_polygon_xy_px"]),
        ("orange_block", top_sampling_json["scenes"]["original"]["objects"]["orange_block"]["rgb_top_polygon_xy_px"]),
        ("green_cube", top_sampling_json["scenes"]["green_supplement"]["objects"]["green_cube"]["rgb_top_polygon_xy_px"]),
    ]
    for name, poly in poly_sources:
        mask = np.zeros((h, w), dtype=np.uint8)
        cv2.fillPoly(mask, [np.array(poly, dtype=np.int32)], 255)
        if inset_px > 0:
            dist = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
            roi = dist >= float(inset_px)
        else:
            roi = mask > 0
        out[f"{name}_top_inset{inset_px}px_pct"] = round(float(valid[:, roi].mean() * 100.0), 2)

    return out


def render_verification_figure(
    out_path: Path,
    rgb: np.ndarray,
    height_med_mm: np.ndarray,
    d2c_ref_json: dict[str, Any],
    stratified_med: dict[str, Any],
    coord_check: dict[str, Any],
    preset_rows: list[dict[str, Any]],
) -> None:
    """Create a 3-panel verification figure summarizing contours, distortion fix, and presets."""
    fig = plt.figure(figsize=(15.5, 8.2), dpi=140, facecolor="#141923")
    gs = fig.add_gridspec(2, 2, width_ratios=[1.45, 1.0], height_ratios=[1.0, 1.0], wspace=0.22, hspace=0.34)

    # Panel 1 (left, spanning 2 rows): RGB + TD=1 height contours + stratified edge segments
    ax1 = fig.add_subplot(gs[:, 0])
    vis = rgb.copy()
    valid = np.isfinite(height_med_mm)
    h_clean = np.nan_to_num(height_med_mm, nan=-999.0)
    for thr, col in [(20.0, (0, 255, 0)), (55.0, (255, 255, 0))]:
        m = ((h_clean > thr) & valid).astype(np.uint8) * 255
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        cv2.drawContours(vis, cnts, -1, col, 1)

    # Overlay stratified segments
    edge_lookup = {(e["object"], e["edge"]): e for e in stratified_med["edges"]}
    class_colors = {
        "class_a_cliff": (0, 230, 118),       # Green in BGR
        "class_b_base_ramp": (170, 170, 170), # Gray in BGR
        "class_c_occlusion_or_thin": (0, 165, 255), # Orange in BGR
    }
    for obj_name, obj_data in d2c_ref_json["objects"].items():
        if "frame" in obj_name:
            continue
        for edge_name, edata in obj_data["edges"].items():
            eclass = classify_edge(obj_name, edge_name)
            p0 = tuple(np.round(edata["search_segment_xy_px"][0]).astype(int))
            p1 = tuple(np.round(edata["search_segment_xy_px"][1]).astype(int))
            cv2.line(vis, p0, p1, class_colors[eclass], 2, cv2.LINE_AA)
            rec = edge_lookup.get((obj_name, edge_name))
            if rec and eclass == "class_a_cliff" and rec["abs_median_px"] is not None:
                mid = np.round(0.5 * (np.array(p0) + np.array(p1))).astype(int)
                cv2.putText(
                    vis,
                    f"{rec['abs_median_px']:.1f}",
                    (int(mid[0]) - 10, int(mid[1]) - 4),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.38,
                    (255, 255, 255),
                    1,
                    cv2.LINE_AA,
                )

    crop = cv2.cvtColor(vis[260:440, 200:495], cv2.COLOR_BGR2RGB)
    ax1.imshow(crop)
    cls_a = stratified_med["summary_by_class"]["class_a_cliff"]
    ax1.set_title(
        f"D2C_SW (TargetDistortion=1.0, 5-frame median)\n"
        f"Class-A Cliff Edges: med={cls_a['abs_median_px']:.2f}px, "
        f"P90={cls_a['abs_p90_px']:.2f}px, <=3px={cls_a['within_3px']}/{cls_a['paired_sections']}",
        color="white",
        fontsize=11,
        pad=8,
    )
    ax1.axis("off")
    # Legend text wrapped cleanly under panel 1
    ax1.text(
        0.01,
        -0.08,
        "Contours: green >20mm, cyan >55mm | Segments: Green=Class-A cliff (med |err| px),\n"
        "Gray=Class-B base ramp (no cliff), Orange=Class-C stereo half-occlusion",
        transform=ax1.transAxes,
        color="#cbd5e1",
        fontsize=8.2,
    )

    # Panel 2 (top right): TD=1 vs warped TD=0 and TD=0 vs TD=1 regional alignment
    ax2 = fig.add_subplot(gs[0, 1], facecolor="#1e2533")
    regs = list(coord_check["region_gradient_shifts"].keys())
    td0_vals = [coord_check["region_gradient_shifts"][r]["td0_vs_td1_norm_px"] for r in regs]
    td1_vals = [coord_check["region_gradient_shifts"][r]["td1_vs_warped_td0_norm_px"] for r in regs]
    x = np.arange(len(regs))
    bw = 0.36
    ax2.bar(x - bw / 2, td0_vals, bw, label="|TD=0 - TD=1| raw shift", color="#f59e0b")
    ax2.bar(x + bw / 2, td1_vals, bw, label="|Warped_TD0 - TD=1| residual", color="#10b981")
    ax2.axhline(1.0, color="#60a5fa", linestyle="--", linewidth=1, label="1.0 px target")
    ax2.set_xticks(x)
    ax2.set_xticklabels(["Center", "Orange\n(BL)", "Arm\n(TopMid)", "Arm\n(TR)", "Work\nWide"], color="#e2e8f0", fontsize=8.3)
    ax2.tick_params(axis="y", colors="#e2e8f0")
    ax2.set_ylabel("Depth-Patch Shift (px)", color="#e2e8f0", fontsize=9)
    ax2.set_title("Lens Distortion Alignment Verification (TD=1 vs Warped TD=0)", color="white", fontsize=10.5)
    ax2.legend(fontsize=8, facecolor="#141923", edgecolor="#334155", labelcolor="white")
    ax2.grid(axis="y", alpha=0.2, color="#94a3b8")

    # Panel 3 (bottom right): Preset valid coverage on solid blocks
    ax3 = fig.add_subplot(gs[1, 1], facecolor="#1e2533")
    short_names = {
        "Default": "Default",
        "High Accuracy": "HighAcc",
        "Close Range High Accuracy": "CloseHighAcc",
    }
    labels_p = [f"{short_names.get(r['preset'], r['preset'])}\n({r['align_mode']})" for r in preset_rows]
    b_cov = [r["coverage"]["blue_cube_top_inset3px_pct"] for r in preset_rows]
    o_cov = [r["coverage"]["orange_block_top_inset3px_pct"] for r in preset_rows]
    g_cov = [r["coverage"]["green_cube_top_inset3px_pct"] for r in preset_rows]
    xp = np.arange(len(preset_rows))
    w3 = 0.25
    ax3.bar(xp - w3, b_cov, w3, label="Blue cube top", color="#38bdf8")
    ax3.bar(xp, o_cov, w3, label="Orange block top", color="#fb923c")
    ax3.bar(xp + w3, g_cov, w3, label="Green cube top", color="#34d399")
    ax3.axhline(75.0, color="#f87171", linestyle="--", linewidth=1, label="75% min gate")
    ax3.set_xticks(xp)
    ax3.set_xticklabels(labels_p, color="#e2e8f0", fontsize=7.8)
    ax3.set_ylim(0, 108)
    ax3.tick_params(axis="y", colors="#e2e8f0")
    ax3.set_ylabel("Valid Depth Coverage (%)", color="#e2e8f0", fontsize=9)
    ax3.set_title("Preset Coverage Trade-off (Inset 3 px)", color="white", fontsize=11)
    ax3.legend(fontsize=8, facecolor="#141923", edgecolor="#334155", labelcolor="white", loc="lower left")
    ax3.grid(axis="y", alpha=0.2, color="#94a3b8")

    fig.savefig(out_path, bbox_inches="tight", facecolor=fig.get_facecolor())
    plt.close(fig)


def main() -> int:
    parser = argparse.ArgumentParser(description="Verify fixed Gemini 305 D2C acquisition and edge registration.")
    parser.add_argument(
        "--out-dir",
        type=Path,
        default=DEFAULT_REF_DIR / "03_mount_and_fov/d2c_fixed_td1_848x530",
        help="Output directory for captured frames and verification report.",
    )
    parser.add_argument(
        "--ref-dir",
        type=Path,
        default=DEFAULT_REF_DIR,
        help="Reference session directory containing d2c_overlay_check.json and top_depth_sampling_check.json.",
    )
    parser.add_argument("--sdk-path", type=str, default=None, help="Optional path containing pyorbbecsdk.")
    parser.add_argument("--width", type=int, default=848)
    parser.add_argument("--height", type=int, default=530)
    parser.add_argument("--fps", type=int, default=30)
    args = parser.parse_args()

    out_dir = args.out_dir.resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    ref_dir = args.ref_dir.resolve()

    d2c_ref_json = json.loads((ref_dir / "03_mount_and_fov/d2c_overlay_check.json").read_text(encoding="utf-8"))
    # Both orange_block and blue_cube were repositioned between 21:00:52 (primary) and 21:28:22 (green_supplement).
    # Replace their stale 21:00:52 segments with their current 21:28:22 / live pose segments.
    d2c_ref_json["objects"]["orange_block"]["edges"] = {
        "upper_back": {"search_segment_xy_px": [[225.0, 281.5], [268.0, 273.0]], "inside_xy_px": [250.0, 295.0]},
        "upper_right": {"search_segment_xy_px": [[269.0, 274.0], [289.5, 342.0]], "inside_xy_px": [260.0, 315.0]},
        "upper_left": {"search_segment_xy_px": [[224.5, 283.0], [254.0, 353.0]], "inside_xy_px": [250.0, 315.0]},
        "lower_front": {"search_segment_xy_px": [[255.0, 353.5], [289.0, 343.0]], "inside_xy_px": [260.0, 330.0]},
    }
    d2c_ref_json["objects"]["blue_cube"]["edges"] = {
        "upper_left": {"search_segment_xy_px": [[431.0, 287.0], [403.0, 307.0]], "inside_xy_px": [428.0, 310.0]},
        "upper_right": {"search_segment_xy_px": [[431.0, 287.0], [455.0, 310.0]], "inside_xy_px": [428.0, 310.0]},
        "right_side": {"search_segment_xy_px": [[455.0, 310.0], [454.5, 326.0]], "inside_xy_px": [428.0, 310.0]},
        "lower_right": {"search_segment_xy_px": [[454.5, 326.0], [426.5, 350.0]], "inside_xy_px": [428.0, 310.0]},
        "lower_left": {"search_segment_xy_px": [[404.0, 324.5], [426.5, 350.0]], "inside_xy_px": [428.0, 310.0]},
    }
    top_sampling_json = json.loads((ref_dir / "04_depth_accuracy/top_depth_sampling_check.json").read_text(encoding="utf-8"))
    # Update live top polygons for blue_cube and orange_block to match 21:28:22 / live scene.
    top_sampling_json["scenes"]["original"]["objects"]["orange_block"]["rgb_top_polygon_xy_px"] = [
        [225, 282], [268, 273], [271, 306], [228, 317]
    ]
    top_sampling_json["scenes"]["original"]["objects"]["blue_cube"]["rgb_top_polygon_xy_px"] = [
        [431, 287], [455, 310], [426, 332], [403, 307]
    ]
    ref_green_rgb = cv2.imread(str(ref_dir / "03_mount_and_fov/d2c_green_cube_848x530/fov_rgb_preview.png"))

    ob = _import_pyorbbecsdk(args.sdk_path)
    ctx = ob.Context()
    devs = ctx.query_devices()
    if devs.get_count() == 0:
        raise RuntimeError("No Orbbec Gemini 305 device detected.")
    dev = devs.get_device_by_index(0)
    dev_info = dev.get_device_info()

    try:
        # 1. Primary capture under Default + SW_TD1 (also saving raw + TD0 from same frameset)
        primary = capture_paired_frames(
            ob,
            dev,
            preset_name="Default",
            width=args.width,
            height=args.height,
            fps=args.fps,
            align_mode="SW_TD1",
            n_frames=10,
            warmup_s=3.0,
            also_capture_raw_and_td0=True,
        )

        rgb_last = primary["rgbs"][-1]
        d_raw_last = primary["depths_raw"][-1]
        d_td1_last = primary["depths_aligned"][-1]
        d_td0_last = primary["depths_td0"][-1]
        scale_mm = primary["scale_mm"]
        cam_param = primary["camera_param"]

        # Save lossless uint16 PNGs + RGB + meta.json
        cv2.imwrite(str(out_dir / "rgb.png"), rgb_last)
        cv2.imwrite(str(out_dir / "depth_raw.png"), d_raw_last)
        cv2.imwrite(str(out_dir / "depth_aligned_td1_raw.png"), d_td1_last)
        cv2.imwrite(str(out_dir / "depth_aligned_td0_raw.png"), d_td0_last)

        meta = {
            "timestamp": datetime.now().astimezone().isoformat(),
            "device": {
                "name": str(dev_info.get_name()),
                "serial_number": str(dev_info.get_serial_number()),
                "firmware_version": str(dev_info.get_firmware_version()),
                "connection_type": str(dev_info.get_connection_type()),
            },
            "preset": "Default",
            "profile": {"width": args.width, "height": args.height, "fps": args.fps},
            "alignment": "D2C_SW",
            "align_filter_config_readback": primary["align_filter_config"],
            "depth_scale_mm": scale_mm,
            "last_frame_timestamps_us": primary["timestamps"][-1],
            "camera_param": cam_param,
        }
        (out_dir / "meta.json").write_text(json.dumps(meta, indent=2, ensure_ascii=False), encoding="utf-8")

        # Scene shift check against prior reference frame
        scene_shift = None
        if ref_green_rgb is not None and ref_green_rgb.shape == rgb_last.shape:
            g_ref = cv2.cvtColor(ref_green_rgb[250:440, 200:500], cv2.COLOR_BGR2GRAY).astype(np.float32)
            g_cur = cv2.cvtColor(rgb_last[250:440, 200:500], cv2.COLOR_BGR2GRAY).astype(np.float32)
            (sdx, sdy), sresp = cv2.phaseCorrelate(g_ref, g_cur)
            scene_shift = {
                "dx_px": round(float(sdx), 3),
                "dy_px": round(float(sdy), 3),
                "norm_px": round(float(np.hypot(sdx, sdy)), 3),
                "response": round(float(sresp), 3),
            }

        # Check 1: Analytic distortion verification (TD=1 vs TD=0)
        coord_check = verify_coordinate_distortion(d_raw_last, d_td1_last, d_td0_last, scale_mm, cam_param)

        # Check 2: Stratified edge verification on single frame & 5-frame median of TD=1
        d_stack_5 = np.stack(primary["depths_aligned"][-5:], axis=0).astype(np.float64)
        d_stack_5[d_stack_5 == 0] = np.nan
        with warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)
            d_med5 = np.nan_to_num(np.nanmedian(d_stack_5, axis=0), nan=0.0).astype(np.uint16)

        h_single, plane_single = fit_tabletop_height_mm(d_td1_last, scale_mm, cam_param["rgb_intrinsic"])
        h_med5, plane_med5 = fit_tabletop_height_mm(d_med5, scale_mm, cam_param["rgb_intrinsic"])

        strat_single = measure_stratified_edges(rgb_last, h_single, d2c_ref_json)
        strat_med5 = measure_stratified_edges(rgb_last, h_med5, d2c_ref_json)

        # Check 3: Preset & align mode comparison
        comparison_configs = [
            ("Default", "SW_TD0"),
            ("Default", "SW_TD1"),
            ("Default", "HW"),
            ("High Accuracy", "SW_TD1"),
            ("Close Range High Accuracy", "SW_TD1"),
        ]
        preset_rows: list[dict[str, Any]] = []
        for p_name, a_mode in comparison_configs:
            cap = capture_paired_frames(
                ob,
                dev,
                preset_name=p_name,
                width=args.width,
                height=args.height,
                fps=args.fps,
                align_mode=a_mode,
                n_frames=5,
                warmup_s=2.0,
                also_capture_raw_and_td0=False,
            )
            cov = compute_top_coverage(cap["depths_aligned"], cap["scale_mm"], top_sampling_json, inset_px=3)
            d_s = np.stack(cap["depths_aligned"], axis=0).astype(np.float64)
            d_s[d_s == 0] = np.nan
            with warnings.catch_warnings():
                warnings.simplefilter("ignore", RuntimeWarning)
                d_m5 = np.nan_to_num(np.nanmedian(d_s, axis=0), nan=0.0).astype(np.uint16)
            h_m5, _ = fit_tabletop_height_mm(d_m5, cap["scale_mm"], cap["camera_param"]["rgb_intrinsic"])
            st = measure_stratified_edges(cap["rgbs"][-1], h_m5, d2c_ref_json)
            preset_rows.append(
                {
                    "preset": p_name,
                    "align_mode": a_mode,
                    "coverage": cov,
                    "class_a_cliff_med5": st["summary_by_class"]["class_a_cliff"],
                }
            )

        # Evaluate overall pass gates
        td1_readback_ok = abs(primary["align_filter_config"].get("TargetDistortion", 0.0) - 1.0) < 1e-6
        corner_max_shift = max(
            v["td1_vs_warped_td0_norm_px"] for v in coord_check["region_gradient_shifts"].values()
        )
        coord_ok = corner_max_shift < 1.0 and coord_check["td1_vs_warped_td0_agreement"]["abs_diff_median_mm"] <= 0.2
        cls_a_med5 = strat_med5["summary_by_class"]["class_a_cliff"]
        class_a_ok = (
            cls_a_med5.get("paired_sections", 0) >= 20
            and cls_a_med5.get("abs_median_px", 99.0) <= 2.0
            and cls_a_med5.get("abs_p90_px", 99.0) <= 3.0
        )

        report = {
            "timestamp": meta["timestamp"],
            "scene_shift_vs_reference": scene_shift,
            "pass_gates": {
                "target_distortion_readback_is_1": td1_readback_ok,
                "analytic_distortion_match_lt_1px": coord_ok,
                "class_a_cliff_med5_pass": class_a_ok,
                "overall_d2c_pass": bool(td1_readback_ok and coord_ok and class_a_ok),
            },
            "coordinate_distortion_check": coord_check,
            "tabletop_plane_fit": {"single": plane_single, "med5": plane_med5},
            "stratified_edge_check": {"single": strat_single, "med5": strat_med5},
            "preset_and_mode_comparison": preset_rows,
        }
        (out_dir / "d2c_fixed_verification.json").write_text(
            json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8"
        )

        render_verification_figure(
            out_dir / "d2c_fixed_verification.png",
            rgb_last,
            h_med5,
            d2c_ref_json,
            strat_med5,
            coord_check,
            preset_rows,
        )

        print(json.dumps(
            {
                "out_dir": str(out_dir),
                "pass_gates": report["pass_gates"],
                "scene_shift": scene_shift,
                "class_a_single": strat_single["summary_by_class"]["class_a_cliff"],
                "class_a_med5": cls_a_med5,
                "class_b_med5": strat_med5["summary_by_class"]["class_b_base_ramp"],
                "class_c_med5": strat_med5["summary_by_class"]["class_c_occlusion_or_thin"],
                "td1_max_region_shift_px": corner_max_shift,
            },
            indent=2,
            ensure_ascii=False,
        ))
        return 0 if report["pass_gates"]["overall_d2c_pass"] else 2
    finally:
        try:
            dev.load_preset("Default")
        except Exception:
            pass


if __name__ == "__main__":
    raise SystemExit(main())
