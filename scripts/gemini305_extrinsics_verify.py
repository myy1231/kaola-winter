"""Scheme A dual-camera extrinsics final-verification script.

Strictly read-only on the robot serial bus (never enables/disables torque or sends motion commands).
Computes wrist-camera ground-truth 3D cube center via 3-DOF silhouette IoU fit on the known table plane
(table_z_mm), and compares against Gemini 305 RGB-D cube localization using T_base_ext under raw,
bias-corrected (-5.57 mm), and scale-corrected (0.9874) depth modes.
"""

from __future__ import annotations

import argparse
import json
import sys
from datetime import datetime
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy.optimize import minimize

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
SCRIPTS_DIR = ROOT / "scripts"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from kaola_arm.follower import read_pose, session as robot_session
from kaola_arm.geometry import load_camera, pixel_to_base
from kaola_arm.perception import camera_session
from kaola_arm.wrist import camera_at
from kaola_vision.hsv_segmentation import segment_colors

SESSION_DIR = ROOT / "outputs/gemini305-eval/session-20261208-233300"
EXTRINSICS_DIR = SESSION_DIR / "05_extrinsics_check"
VERIFY_DIR = EXTRINSICS_DIR / "scheme_a_verify"
CONFIG_PATH = ROOT / "config/local.json"

OPTICAL_Z_BIAS_MM = 5.568918596672233
OPTICAL_Z_SCALE = 0.9874
CUBE_EDGE_MM = 40.0

CUBE_UNIT_CORNERS = 0.5 * np.array(
    [
        [-1, -1, 1],
        [1, -1, 1],
        [1, 1, 1],
        [-1, 1, 1],
        [-1, -1, -1],
        [1, -1, -1],
        [1, 1, -1],
        [-1, 1, -1],
    ],
    dtype=np.float64,
)
CUBE_EDGES = (
    (0, 1), (1, 2), (2, 3), (3, 0),
    (4, 5), (5, 6), (6, 7), (7, 4),
    (0, 4), (1, 5), (2, 6), (3, 7),
)


def _read_json(path: Path) -> Any:
    return json.loads(path.read_text(encoding="utf-8"))


def _write_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")


def _load_cfg() -> dict[str, Any]:
    cfg = _read_json(CONFIG_PATH)
    load_camera(cfg, CONFIG_PATH)
    return cfg


def _load_gemini_calibration() -> tuple[np.ndarray, np.ndarray, float, list[list[float]]]:
    ext = _read_json(EXTRINSICS_DIR / "extrinsics_result.json")
    plane = _read_json(SESSION_DIR / "04_depth_accuracy/tabletop_plane.json")
    cfg = _read_json(CONFIG_PATH)
    T_base_ext = np.array(ext["T_base_ext"], dtype=np.float64)
    n_tab = np.array(plane["plane_normal_rgb_camera"], dtype=np.float64)
    d_tab = float(plane["plane_offset_mm"])
    workspace_xy = cfg["geometry"]["workspace_xy_mm"]
    return T_base_ext, n_tab, d_tab, workspace_xy


def _camera_model_from_meta(meta: dict[str, Any]) -> tuple[np.ndarray, np.ndarray, tuple[int, int]]:
    intr = meta["camera_param"]["rgb_intrinsic"]
    dist = meta["camera_param"]["rgb_distortion"]
    K = np.array(
        [[intr["fx"], 0.0, intr["cx"]], [0.0, intr["fy"], intr["cy"]], [0.0, 0.0, 1.0]],
        dtype=np.float64,
    )
    D = np.array(
        [dist[k] for k in ("k1", "k2", "p1", "p2", "k3", "k4", "k5", "k6")],
        dtype=np.float64,
    )
    return K, D, (int(intr["width"]), int(intr["height"]))


def _cube_corners_3d(cx: float, cy: float, cz: float, yaw_deg: float, edge: float = CUBE_EDGE_MM) -> np.ndarray:
    a = np.deg2rad(yaw_deg)
    c, s = np.cos(a), np.sin(a)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
    return np.array([cx, cy, cz], dtype=np.float64) + edge * (CUBE_UNIT_CORNERS @ R.T)


def _draw_wireframe(
    img: np.ndarray,
    corners_3d: np.ndarray,
    rvec: np.ndarray,
    tvec: np.ndarray,
    K: np.ndarray,
    D: np.ndarray,
    color: tuple[int, int, int],
    thickness: int = 2,
) -> np.ndarray:
    uv, _ = cv2.projectPoints(corners_3d, rvec, tvec, K, D)
    pts = np.rint(uv.reshape(-1, 2)).astype(np.int32)
    for i, j in CUBE_EDGES:
        cv2.line(img, tuple(pts[i]), tuple(pts[j]), color, thickness, cv2.LINE_AA)
    return pts


def localize_cube_wrist(
    wrist_bgr: np.ndarray,
    joints_deg: list[float],
    cfg: dict[str, Any],
) -> dict[str, Any]:
    """Fit a flat 40mm cube on table_z_mm to the wrist blue silhouette via IoU optimization."""
    table_z = float(cfg["geometry"]["table_z_mm"])
    cz = table_z + 0.5 * CUBE_EDGE_MM
    wrist_cam = camera_at(cfg, joints_deg[:5])
    K_w = np.asarray(wrist_cam["K"], dtype=np.float64)
    D_w = np.asarray(wrist_cam["dist"], dtype=np.float64)
    rvec_w = np.asarray(wrist_cam["rvec"], dtype=np.float64).reshape(3)
    t_w = np.asarray(wrist_cam["t_mm"], dtype=np.float64).reshape(3)

    blue_mask = segment_colors(wrist_bgr, cfg.get("vision"), colors=("blue",))["blue"].copy()
    blue_mask[460:, :] = 0  # Exclude gripper fingers at bottom of wrist view
    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_OPEN, k5)
    blue_mask = cv2.morphologyEx(blue_mask, cv2.MORPH_CLOSE, k5)

    num_labels, labels, stats, centroids = cv2.connectedComponentsWithStats(blue_mask)
    if num_labels <= 1:
        raise RuntimeError("No blue component found in wrist camera image")
    best_idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[best_idx, cv2.CC_STAT_AREA])
    if area < 4000:
        raise RuntimeError(f"Wrist blue component too small: {area} px^2 (< 4000)")

    blob_mask = (labels == best_idx).astype(np.uint8)
    contours, _ = cv2.findContours(blob_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contour = max(contours, key=cv2.contourArea)

    cx_px, cy_px = centroids[best_idx]
    init_xy = pixel_to_base([cx_px, cy_px], cz, wrist_cam, cfg["image_size"])[:2]
    rect = cv2.minAreaRect(contour)
    init_yaw = float(rect[2]) % 90.0

    # Work on a padded bounding box around the detected blob for fast rasterization.
    bx, by, bw, bh = stats[best_idx, :4]
    pad = 80
    h_img, w_img = blob_mask.shape
    x0 = max(0, int(bx) - pad)
    y0 = max(0, int(by) - pad)
    x1 = min(w_img, int(bx + bw) + pad)
    y1 = min(h_img, int(by + bh) + pad)
    target_roi = blob_mask[y0:y1, x0:x1] > 0
    roi_shape = target_roi.shape

    def eval_iou(params: np.ndarray) -> float:
        x_mm, y_mm, yaw_deg = float(params[0]), float(params[1]), float(params[2])
        corners = _cube_corners_3d(x_mm, y_mm, cz, yaw_deg)
        uv, _ = cv2.projectPoints(corners, rvec_w, t_w, K_w, D_w)
        pts = uv.reshape(-1, 2) - np.array([x0, y0], dtype=np.float64)
        hull = cv2.convexHull(np.rint(pts).astype(np.int32))
        rendered = np.zeros(roi_shape, dtype=np.uint8)
        cv2.fillConvexPoly(rendered, hull, 1)
        pred = rendered > 0
        inter = int(np.count_nonzero(pred & target_roi))
        union = int(np.count_nonzero(pred | target_roi))
        return (inter / union) if union > 0 else 0.0

    # Coarse search over yaw and small XY offsets to avoid local minima.
    best_params = np.array([init_xy[0], init_xy[1], init_yaw], dtype=np.float64)
    best_iou = eval_iou(best_params)
    for yaw_cand in np.arange(0.0, 90.0, 10.0):
        for dx in (-4.0, 0.0, 4.0):
            for dy in (-4.0, 0.0, 4.0):
                cand = np.array([init_xy[0] + dx, init_xy[1] + dy, yaw_cand], dtype=np.float64)
                iou = eval_iou(cand)
                if iou > best_iou:
                    best_iou = iou
                    best_params = cand

    simplex = np.vstack([
        best_params,
        best_params + np.array([2.0, 0.0, 0.0]),
        best_params + np.array([0.0, 2.0, 0.0]),
        best_params + np.array([0.0, 0.0, 4.0]),
    ])
    res = minimize(
        lambda p: -eval_iou(p),
        best_params,
        method="Nelder-Mead",
        options={"initial_simplex": simplex, "xatol": 0.02, "fatol": 1e-5, "maxiter": 400},
    )
    opt_x, opt_y, opt_yaw = float(res.x[0]), float(res.x[1]), float(res.x[2]) % 90.0
    final_iou = float(-res.fun)
    if final_iou < best_iou:
        opt_x, opt_y, opt_yaw = float(best_params[0]), float(best_params[1]), float(best_params[2]) % 90.0
        final_iou = best_iou

    center_base = [opt_x, opt_y, cz]
    top_center_base = np.array([[opt_x, opt_y, table_z + CUBE_EDGE_MM]], dtype=np.float64)
    top_uv, _ = cv2.projectPoints(top_center_base, rvec_w, t_w, K_w, D_w)
    top_uv_pt = tuple(np.rint(top_uv.reshape(2)).astype(int))

    overlay = wrist_bgr.copy()
    cv2.drawContours(overlay, [contour], -1, (0, 220, 0), 2)
    corners_opt = _cube_corners_3d(opt_x, opt_y, cz, opt_yaw)
    _draw_wireframe(overlay, corners_opt, rvec_w, t_w, K_w, D_w, (0, 255, 255), 2)
    cv2.drawMarker(overlay, top_uv_pt, (0, 0, 255), cv2.MARKER_CROSS, 18, 2)
    cv2.putText(
        overlay,
        f"Wrist IoU={final_iou:.3f} center=({opt_x:.1f},{opt_y:.1f},{cz:.1f}) yaw={opt_yaw:.1f}deg",
        (16, 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )

    return {
        "wrist_center_base_mm": center_base,
        "wrist_yaw_deg": opt_yaw,
        "wrist_fit_iou": final_iou,
        "wrist_blob_area_px": area,
        "wrist_init_xy_mm": [float(init_xy[0]), float(init_xy[1])],
        "overlay": overlay,
    }


def _build_gemini_workspace_roi(
    width: int,
    height: int,
    K: np.ndarray,
    D: np.ndarray,
    T_base_ext: np.ndarray,
    workspace_xy: list[list[float]],
    table_z: float,
) -> np.ndarray:
    T_ext_base = np.linalg.inv(T_base_ext)
    rvec, _ = cv2.Rodrigues(T_ext_base[:3, :3])
    tvec = T_ext_base[:3, 3]
    pts3d = np.array([[x, y, table_z] for x, y in workspace_xy], dtype=np.float64)
    uv, _ = cv2.projectPoints(pts3d, rvec, tvec, K, D)
    poly = np.rint(uv.reshape(-1, 2)).astype(np.int32)
    roi = np.zeros((height, width), dtype=np.uint8)
    cv2.fillConvexPoly(roi, poly, 255)
    dilate_px = max(1, int(round(40.0 * width / 848.0)))
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * dilate_px + 1, 2 * dilate_px + 1))
    roi = cv2.dilate(roi, kernel)
    y_min = int(0.415 * height)
    roi[:y_min, :] = 0
    return roi


def localize_cube_gemini(
    rgb: np.ndarray,
    raw_depth: np.ndarray,
    depth_scale_mm: float,
    meta: dict[str, Any],
    T_base_ext: np.ndarray,
    n_tab: np.ndarray,
    d_tab: float,
    workspace_xy: list[list[float]],
    table_z: float,
    wrist_center_base_mm: list[float] | None = None,
    wrist_yaw_deg: float | None = None,
) -> dict[str, Any]:
    """Automatically segment the blue cube top face in Gemini RGB-D and reconstruct 3D base coordinates."""
    K, D, (width, height) = _camera_model_from_meta(meta)
    if rgb.shape[1] != width or rgb.shape[0] != height:
        raise ValueError(f"RGB shape {rgb.shape[:2]} mismatches metadata {(height, width)}")
    if raw_depth.shape[1:] != (height, width):
        raise ValueError(f"Depth shape {raw_depth.shape} mismatches metadata {(height, width)}")

    roi = _build_gemini_workspace_roi(width, height, K, D, T_base_ext, workspace_xy, table_z)
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    blue_raw = cv2.inRange(hsv, np.array([88, 80, 60], np.uint8), np.array([128, 255, 255], np.uint8))
    blue_raw[roi == 0] = 0

    scale_area = (width / 848.0) * (height / 530.0)
    k_morph = max(3, int(round(3 * width / 848.0)) | 1)
    blue_clean = cv2.morphologyEx(
        blue_raw,
        cv2.MORPH_OPEN,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_morph, k_morph)),
    )
    num_labels, labels, stats, _ = cv2.connectedComponentsWithStats(blue_clean)
    if num_labels <= 1:
        raise RuntimeError("No blue component found in Gemini workspace ROI")
    best_idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    blob_area = int(stats[best_idx, cv2.CC_STAT_AREA])
    min_blob_area = int(round(400 * scale_area))
    if blob_area < min_blob_area:
        raise RuntimeError(f"Gemini blue component too small: {blob_area} px^2 (< {min_blob_area})")
    blob_mask = labels == best_idx

    # Compute per-pixel temporal median depth and height above bare table inside the blue blob.
    ys_b, xs_b = np.nonzero(blob_mask)
    pts_b = np.column_stack((xs_b, ys_b)).astype(np.float64)
    undist_b = cv2.undistortPoints(pts_b.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    rays_b = np.column_stack((undist_b, np.ones(len(pts_b), dtype=np.float64)))
    depth_b = raw_depth[:, blob_mask].astype(np.float64) * depth_scale_mm
    depth_b[(depth_b < 150.0) | (depth_b > 1000.0)] = np.nan
    with np.errstate(all="ignore"):
        d_med_b = np.nanmedian(depth_b, axis=0)
    h_med_b = d_med_b * (rays_b @ n_tab) + d_tab

    v_vals = hsv[:, :, 2][blob_mask]
    v_otsu, _ = cv2.threshold(v_vals.reshape(-1, 1), 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    v_p35 = float(np.percentile(v_vals, 35))
    v_thresh = max(v_p35, float(v_otsu) - 8.0) if (np.percentile(v_vals, 85) - np.percentile(v_vals, 15)) > 25 else v_p35

    valid_h = h_med_b[np.isfinite(h_med_b)]
    if len(valid_h) < 20:
        raise RuntimeError("Insufficient valid depth pixels on Gemini blue blob")
    h_thresh = max(24.0, float(np.percentile(valid_h, 70)) - 8.0)

    top_sel = (v_vals >= v_thresh) & (np.isnan(h_med_b) | (h_med_b >= h_thresh))
    top_mask = np.zeros((height, width), dtype=np.uint8)
    top_mask[ys_b[top_sel], xs_b[top_sel]] = 255

    # Fill tiny internal pinholes and keep largest component before erosion.
    k_close = max(3, int(round(3 * width / 848.0)) | 1)
    top_mask = cv2.morphologyEx(
        top_mask,
        cv2.MORPH_CLOSE,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k_close, k_close)),
    )
    n_top, l_top, s_top, _ = cv2.connectedComponentsWithStats(top_mask)
    if n_top <= 1:
        raise RuntimeError("Top-face separation yielded empty mask")
    top_idx = 1 + int(np.argmax(s_top[1:, cv2.CC_STAT_AREA]))
    top_clean = ((l_top == top_idx) & blob_mask).astype(np.uint8) * 255

    inset = 3 if width >= 1200 else 2
    erode_w = 2 * inset + 1
    inside = cv2.erode(
        top_clean,
        cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (erode_w, erode_w)),
    ) != 0
    if int(inside.sum()) < max(40, int(round(120 * scale_area))):
        raise RuntimeError(f"Eroded top-face ROI too small: {int(inside.sum())} px")

    ys_t, xs_t = np.nonzero(inside)
    top_center_px = [float(np.mean(xs_t)), float(np.mean(ys_t))]
    pts_t = np.column_stack((xs_t, ys_t)).astype(np.float64)
    undist_t = cv2.undistortPoints(pts_t.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    view = np.column_stack((undist_t, np.ones(len(pts_t), dtype=np.float64)))

    depth = raw_depth[:, inside].astype(np.float64) * depth_scale_mm
    depth[(depth < 150.0) | (depth > 1000.0)] = np.nan
    frame_valid_cov = np.isfinite(depth).mean(axis=1)
    frames_with_depth = int(np.isfinite(depth).any(axis=1).sum())
    if frames_with_depth == 0:
        raise RuntimeError("No valid depth frames in Gemini top-face ROI")

    with np.errstate(all="ignore"):
        per_frame_h = np.nanmedian(depth * (view @ n_tab) + d_tab, axis=1)
        h_above_table_mm = float(np.nanmedian(per_frame_h))

    c_undist = cv2.undistortPoints(np.array([[top_center_px]], dtype=np.float64), K, D).reshape(2)
    c_ray = np.array([c_undist[0], c_undist[1], 1.0], dtype=np.float64)
    up = T_base_ext[2, :3]

    whole_nonzero = (raw_depth > 0).mean(axis=(1, 2))
    low_valid_frames = [int(i) for i, ratio in enumerate(whole_nonzero) if ratio < 0.75]

    modes: dict[str, Any] = {}
    for mode_name, d_eff in (
        ("raw", depth),
        ("bias_corrected", depth - OPTICAL_Z_BIAS_MM),
        ("scale_corrected", depth * OPTICAL_Z_SCALE),
    ):
        plane_dist = float(np.nanmedian(d_eff * (view @ up)))
        top_cam = c_ray * (plane_dist / float(c_ray @ up))
        center_base = (T_base_ext[:3, :3] @ top_cam + T_base_ext[:3, 3] - np.array([0.0, 0.0, 20.0])).tolist()
        entry: dict[str, Any] = {
            "gemini_center_base_mm": center_base,
            "median_effective_optical_z_mm": float(np.nanmedian(d_eff)),
        }
        if wrist_center_base_mm is not None:
            delta = np.array(center_base, dtype=np.float64) - np.array(wrist_center_base_mm, dtype=np.float64)
            entry["residual_xyz_mm"] = delta.tolist()
            entry["residual_xy_mm"] = float(np.linalg.norm(delta[:2]))
            entry["residual_3d_mm"] = float(np.linalg.norm(delta))
        modes[mode_name] = entry

    # Overlay image: cyan top-face boundary, green '+' center, yellow wrist-projected wireframe.
    overlay = rgb.copy()
    top_cnts, _ = cv2.findContours(inside.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cv2.drawContours(overlay, top_cnts, -1, (255, 255, 0), 2)
    cv2.drawMarker(
        overlay,
        (int(round(top_center_px[0])), int(round(top_center_px[1]))),
        (0, 255, 0),
        cv2.MARKER_CROSS,
        max(12, int(round(14 * width / 848.0))),
        2,
    )
    if wrist_center_base_mm is not None:
        T_ext_base = np.linalg.inv(T_base_ext)
        rvec_ext, _ = cv2.Rodrigues(T_ext_base[:3, :3])
        tvec_ext = T_ext_base[:3, 3]
        yaw = 0.0 if wrist_yaw_deg is None else wrist_yaw_deg
        corners_w = _cube_corners_3d(
            wrist_center_base_mm[0], wrist_center_base_mm[1], wrist_center_base_mm[2], yaw
        )
        _draw_wireframe(overlay, corners_w, rvec_ext, tvec_ext, K, D, (0, 255, 255), 2)
        b_err = modes["bias_corrected"]["residual_3d_mm"]
        s_err = modes["scale_corrected"]["residual_3d_mm"]
        cv2.putText(
            overlay,
            f"BiasErr={b_err:.2f}mm ScaleErr={s_err:.2f}mm H={h_above_table_mm:.2f}mm",
            (12, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65 * (width / 848.0),
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )

    return {
        "profile": meta.get("profile", f"{width}x{height}"),
        "top_center_px": top_center_px,
        "top_pixels": int(inside.sum()),
        "blob_pixels": blob_area,
        "h_above_table_mm": h_above_table_mm,
        "min_valid_coverage": float(frame_valid_cov.min()),
        "median_valid_coverage": float(np.median(frame_valid_cov)),
        "frames_with_depth": frames_with_depth,
        "total_frames": int(raw_depth.shape[0]),
        "low_valid_whole_frames": low_valid_frames,
        "modes": modes,
        "overlay": overlay,
    }


def run_test_archived() -> None:
    cfg = _load_cfg()
    T_base_ext, n_tab, d_tab, workspace_xy = _load_gemini_calibration()
    ext_res = _read_json(EXTRINSICS_DIR / "extrinsics_result.json")
    table_z = float(cfg["geometry"]["table_z_mm"])

    out_dir = VERIFY_DIR / "archived_check"
    out_dir.mkdir(parents=True, exist_ok=True)
    summary: dict[str, Any] = {}

    for case in ext_res["blue_cube_crosscheck_attempts"]:
        cname = case["case"]
        joints = _read_json(EXTRINSICS_DIR / f"{cname}_joints.json")["joints_deg"]
        wrist_bgr = cv2.imread(str(EXTRINSICS_DIR / f"{cname}_wrist.jpg"))
        gemini_rgb = cv2.imread(str(EXTRINSICS_DIR / f"{cname}_rgb.png"))
        meta = _read_json(EXTRINSICS_DIR / f"{cname}_meta.json")
        with np.load(EXTRINSICS_DIR / f"{cname}_depth_frames.npz", allow_pickle=False) as archive:
            raw_depth = archive["depth_uint16"]

        wrist_out = localize_cube_wrist(wrist_bgr, joints, cfg)
        gem_out = localize_cube_gemini(
            gemini_rgb,
            raw_depth,
            float(meta["depth_scale_mm"]),
            meta,
            T_base_ext,
            n_tab,
            d_tab,
            workspace_xy,
            table_z,
            wrist_center_base_mm=wrist_out["wrist_center_base_mm"],
            wrist_yaw_deg=wrist_out["wrist_yaw_deg"],
        )

        manual_center = np.mean(np.array(case["gemini_top_vertices_px"], dtype=np.float64), axis=0)
        auto_center = np.array(gem_out["top_center_px"], dtype=np.float64)
        center_diff_px = float(np.linalg.norm(auto_center - manual_center))

        cv2.imwrite(str(out_dir / f"{cname}_wrist_overlay.png"), wrist_out.pop("overlay"))
        cv2.imwrite(str(out_dir / f"{cname}_gemini_overlay.png"), gem_out.pop("overlay"))

        summary[cname] = {
            "wrist": wrist_out,
            "gemini": gem_out,
            "manual_top_center_px": manual_center.tolist(),
            "auto_vs_manual_top_center_diff_px": center_diff_px,
        }
        print(
            f"[{cname}] wrist_iou={wrist_out['wrist_fit_iou']:.4f} "
            f"wrist_xyz={np.round(wrist_out['wrist_center_base_mm'], 2).tolist()} | "
            f"top_center_diff={center_diff_px:.2f}px H={gem_out['h_above_table_mm']:.2f}mm | "
            f"raw_3d={gem_out['modes']['raw']['residual_3d_mm']:.2f}mm "
            f"bias_3d={gem_out['modes']['bias_corrected']['residual_3d_mm']:.2f}mm "
            f"scale_3d={gem_out['modes']['scale_corrected']['residual_3d_mm']:.2f}mm"
        )
        if gem_out["low_valid_whole_frames"]:
            print(f"  WARNING: {cname} had low-valid whole frames (<75%): {gem_out['low_valid_whole_frames']}")

    _write_json(out_dir / "archived_check.json", summary)


def _capture_wrist_frame(cfg: dict[str, Any]) -> np.ndarray:
    with camera_session(cfg) as cam:
        frame = None
        for _ in range(5):
            ok, img = cam.read()
            if not ok or img is None:
                raise RuntimeError("Failed to read wrist camera frame")
            frame = img
    assert frame is not None
    return frame


def run_capture(case_name: str, sdk_path: str | None) -> None:
    from gemini305_d2c_check import _import_pyorbbecsdk, capture_paired_frames

    cfg = _load_cfg()
    T_base_ext, n_tab, d_tab, workspace_xy = _load_gemini_calibration()
    table_z = float(cfg["geometry"]["table_z_mm"])
    case_dir = VERIFY_DIR / case_name
    if case_dir.exists():
        raise FileExistsError(f"Capture directory already exists: {case_dir}")

    # Step 1: Strictly read-only robot check BEFORE capture.
    with robot_session(cfg) as robot:
        joints_before = read_pose(robot).tolist()
        torque_before = {k: int(v) for k, v in robot.bus.sync_read("Torque_Enable", normalize=False).items()}

    # Step 2: Capture wrist camera frame.
    wrist_bgr = _capture_wrist_frame(cfg)

    # Step 3: Capture Gemini 305 in 848x530@30 and 1280x800@10.
    ob = _import_pyorbbecsdk(sdk_path)
    context = ob.Context()
    devices = context.query_devices()
    if devices.get_count() < 1:
        raise RuntimeError("No Orbbec Gemini 305 device detected")
    device = devices.get_device_by_index(0)
    serial = device.get_device_info().get_serial_number()
    if device.get_device_info().get_name() != "Orbbec Gemini 305":
        raise RuntimeError(f"Unexpected Orbbec device: {device.get_device_info().get_name()}")
    original_preset = device.get_current_preset_name()

    captures: dict[str, dict[str, Any]] = {}
    try:
        for tag, width, height, fps, n_frames, warmup_s in (
            ("848x530", 848, 530, 30, 30, 4.0),
            ("1280x800", 1280, 800, 10, 15, 3.0),
        ):
            run = capture_paired_frames(ob, device, "Default", width, height, fps, "SW_TD1", n_frames, warmup_s)
            stamps = run["timestamps"]
            if len(stamps) != n_frames or len({s["depth_device_us"] for s in stamps}) != n_frames:
                raise RuntimeError(f"{tag}: expected {n_frames} distinct depth timestamps, got {len(stamps)}")
            raw = np.stack(run["depths_aligned"])
            if raw.dtype != np.uint16 or raw.shape != (n_frames, height, width):
                raise RuntimeError(f"{tag}: unexpected depth shape {raw.shape} / dtype {raw.dtype}")
            meta = {
                "case": f"{case_name}_{tag}",
                "preset": "Default",
                "profile": f"{width}x{height}@{fps}",
                "align_mode": "D2C_SW",
                "align_filter_config": run["align_filter_config"],
                "camera_param": run["camera_param"],
                "depth_scale_mm": run["scale_mm"],
                "serial": serial,
                "timestamps": stamps,
                "captured_at": datetime.now().astimezone().isoformat(),
            }
            captures[tag] = {"rgb": run["rgbs"][n_frames // 2], "raw": raw, "meta": meta}
    finally:
        device.load_preset(original_preset)

    # Step 4: Strictly read-only robot check AFTER capture.
    with robot_session(cfg) as robot:
        joints_after = read_pose(robot).tolist()
        torque_after = {k: int(v) for k, v in robot.bus.sync_read("Torque_Enable", normalize=False).items()}

    max_delta_deg = float(np.max(np.abs(np.array(joints_before) - np.array(joints_after))))
    if max_delta_deg > 0.5:
        raise RuntimeError(f"Robot moved during capture: max_delta_deg={max_delta_deg:.3f} (> 0.5)")

    # Step 5: Compute wrist ground truth & Gemini reconstructions, then persist.
    wrist_out = localize_cube_wrist(wrist_bgr, joints_before, cfg)
    case_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(case_dir / f"{case_name}_wrist.jpg"), wrist_bgr)
    cv2.imwrite(str(case_dir / f"{case_name}_wrist_overlay.png"), wrist_out.pop("overlay"))
    _write_json(
        case_dir / f"{case_name}_joints.json",
        {
            "joints_before_deg": joints_before,
            "joints_after_deg": joints_after,
            "max_delta_deg": max_delta_deg,
            "torque_before": torque_before,
            "torque_after": torque_after,
        },
    )

    gemini_results: dict[str, Any] = {}
    for tag, cap in captures.items():
        rgb = cap["rgb"]
        raw = cap["raw"]
        meta = cap["meta"]
        cv2.imwrite(str(case_dir / f"{case_name}_{tag}_rgb.png"), rgb)
        np.savez_compressed(case_dir / f"{case_name}_{tag}_depth_frames.npz", depth_uint16=raw)
        _write_json(case_dir / f"{case_name}_{tag}_meta.json", meta)

        gem_out = localize_cube_gemini(
            rgb,
            raw,
            float(meta["depth_scale_mm"]),
            meta,
            T_base_ext,
            n_tab,
            d_tab,
            workspace_xy,
            table_z,
            wrist_center_base_mm=wrist_out["wrist_center_base_mm"],
            wrist_yaw_deg=wrist_out["wrist_yaw_deg"],
        )
        cv2.imwrite(str(case_dir / f"{case_name}_{tag}_gemini_overlay.png"), gem_out.pop("overlay"))
        gemini_results[tag] = gem_out
        if gem_out["low_valid_whole_frames"]:
            print(f"WARNING [{case_name}/{tag}]: low-valid whole frames (<75%): {gem_out['low_valid_whole_frames']}")

    result = {
        "case": case_name,
        "captured_at": datetime.now().astimezone().isoformat(),
        "max_joint_delta_deg": max_delta_deg,
        "wrist": wrist_out,
        "gemini": gemini_results,
    }
    _write_json(case_dir / "result.json", result)

    print(
        f"[{case_name}] wrist_iou={wrist_out['wrist_fit_iou']:.4f} "
        f"wrist_xyz={np.round(wrist_out['wrist_center_base_mm'], 2).tolist()} yaw={wrist_out['wrist_yaw_deg']:.1f}deg"
    )
    for tag, g in gemini_results.items():
        m = g["modes"]
        print(
            f"  {tag:8s}: H={g['h_above_table_mm']:.2f}mm cov={g['min_valid_coverage']*100:.1f}% | "
            f"raw(xy={m['raw']['residual_xy_mm']:.2f}, z={m['raw']['residual_xyz_mm'][2]:+.2f}, 3d={m['raw']['residual_3d_mm']:.2f}) | "
            f"bias(xy={m['bias_corrected']['residual_xy_mm']:.2f}, z={m['bias_corrected']['residual_xyz_mm'][2]:+.2f}, 3d={m['bias_corrected']['residual_3d_mm']:.2f}) | "
            f"scale(xy={m['scale_corrected']['residual_xy_mm']:.2f}, z={m['scale_corrected']['residual_xyz_mm'][2]:+.2f}, 3d={m['scale_corrected']['residual_3d_mm']:.2f})"
        )


def run_summarize() -> None:
    if not VERIFY_DIR.exists():
        raise FileNotFoundError(f"Missing directory: {VERIFY_DIR}")
    case_dirs = sorted([p for p in VERIFY_DIR.iterdir() if p.is_dir() and p.name.startswith("pt_") and (p / "result.json").exists()])
    if not case_dirs:
        raise RuntimeError(f"No pt_* cases found in {VERIFY_DIR}")

    rows: list[dict[str, Any]] = []
    md_lines = [
        "# Scheme A 双相机外参终验汇总",
        "",
        "| 点位 | 档位 | Wrist IoU | 顶面高度 mm | 最低覆盖率 | Raw 3D (XY / Z) mm | Bias(-5.57mm) 3D (XY / Z) mm | Scale(0.9874) 3D (XY / Z) mm |",
        "| --- | --- | ---: | ---: | ---: | --- | --- | --- |",
    ]
    for cdir in case_dirs:
        res = _read_json(cdir / "result.json")
        w_iou = res["wrist"]["wrist_fit_iou"]
        for tag in ("848x530", "1280x800"):
            if tag not in res["gemini"]:
                continue
            g = res["gemini"][tag]
            m = g["modes"]
            row = {
                "case": res["case"],
                "profile": tag,
                "wrist_fit_iou": w_iou,
                "wrist_center_base_mm": res["wrist"]["wrist_center_base_mm"],
                "h_above_table_mm": g["h_above_table_mm"],
                "min_valid_coverage": g["min_valid_coverage"],
                "raw": m["raw"],
                "bias_corrected": m["bias_corrected"],
                "scale_corrected": m["scale_corrected"],
            }
            rows.append(row)
            md_lines.append(
                f"| {res['case']} | {tag} | {w_iou:.3f} | {g['h_above_table_mm']:.2f} | "
                f"{g['min_valid_coverage']*100:.1f}% | "
                f"{m['raw']['residual_3d_mm']:.2f} ({m['raw']['residual_xy_mm']:.2f} / {m['raw']['residual_xyz_mm'][2]:+.2f}) | "
                f"{m['bias_corrected']['residual_3d_mm']:.2f} ({m['bias_corrected']['residual_xy_mm']:.2f} / {m['bias_corrected']['residual_xyz_mm'][2]:+.2f}) | "
                f"{m['scale_corrected']['residual_3d_mm']:.2f} ({m['scale_corrected']['residual_xy_mm']:.2f} / {m['scale_corrected']['residual_xyz_mm'][2]:+.2f}) |"
            )

    stats_by_profile: dict[str, Any] = {}
    for tag in ("848x530", "1280x800"):
        sub = [r for r in rows if r["profile"] == tag]
        if not sub:
            continue
        stats_by_profile[tag] = {
            mode: {
                "max_3d_mm": float(max(r[mode]["residual_3d_mm"] for r in sub)),
                "median_3d_mm": float(np.median([r[mode]["residual_3d_mm"] for r in sub])),
                "max_xy_mm": float(max(r[mode]["residual_xy_mm"] for r in sub)),
                "median_abs_z_mm": float(np.median([abs(r[mode]["residual_xyz_mm"][2]) for r in sub])),
            }
            for mode in ("raw", "bias_corrected", "scale_corrected")
        }

    summary = {"cases_count": len(case_dirs), "rows": rows, "stats_by_profile": stats_by_profile}
    _write_json(VERIFY_DIR / "scheme_a_summary.json", summary)
    md_lines.append("")
    for tag, st in stats_by_profile.items():
        b = st["bias_corrected"]
        s = st["scale_corrected"]
        md_lines.append(
            f"- **{tag}**: Bias-corrected max/med 3D = `{b['max_3d_mm']:.2f} / {b['median_3d_mm']:.2f} mm` (max XY `{b['max_xy_mm']:.2f} mm`); "
            f"Scale-corrected max/med 3D = `{s['max_3d_mm']:.2f} / {s['median_3d_mm']:.2f} mm` (max XY `{s['max_xy_mm']:.2f} mm`)."
        )
    (VERIFY_DIR / "scheme_a_summary.md").write_text("\n".join(md_lines) + "\n", encoding="utf-8")
    print("\n".join(md_lines))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--test-archived", action="store_true", help="Validate offline on archived crosscheck captures")
    group.add_argument("--capture", metavar="CASE_NAME", help="Capture one live Scheme A point (e.g. pt_01)")
    group.add_argument("--summarize", action="store_true", help="Summarize all pt_* captures in scheme_a_verify/")
    parser.add_argument("--sdk-path", help="Optional path containing pyorbbecsdk")
    args = parser.parse_args()

    if args.test_archived:
        run_test_archived()
    elif args.capture:
        run_capture(args.capture, args.sdk_path)
    elif args.summarize:
        run_summarize()


if __name__ == "__main__":
    main()
