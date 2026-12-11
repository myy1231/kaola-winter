"""Stage 2 real-TCP anchoring for Gemini 305 extrinsics.

Uses a fixed 8x5 (24.86 mm, 2.65 mm thick) chessboard on the tabletop for pure-RGB
sub-millimeter cube localization (1280x800), and commands Task 1's safe slow-motion
grasp-and-release sequence to measure real clamped encoder TCP positions.
The locked refresh replays saved RGB-D frames with the disparity-shift depth model.
"""

from __future__ import annotations

import argparse
import copy
import json
import signal
import sys
import time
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

from gemini305_extrinsics_verify import (
    CUBE_EDGES,
    CUBE_EDGE_MM,
    CUBE_UNIT_CORNERS,
    localize_cube_gemini,
)
from gemini305_highprec_calib import (
    BOARD_THICKNESS_MM,
    PATTERN_SIZE,
    SQUARE_MM,
    _apply_disparity_shift_raw,
    _camera_model_from_meta,
    _capture_wrist_frame,
    _detect_corners,
    _draw_numbered_corners,
    _mat_to_rt,
    _read_json,
    _rt_to_mat,
    _solve_pnp_rmse,
    _write_json,
)
from kaola_arm.follower import (
    _release_gripper_only,
    check_home,
    checked_pose,
    joint_bounds,
    motor_snapshot,
    move,
    read_joint_bounds,
    read_pose,
    session as robot_session,
    start_position_control,
)
from kaola_arm.geometry import forward, load_camera, model_mapping, validate_path
from kaola_arm.grasp import _cube_transform, _no_route, _pick_candidates
from kaola_arm.planning import JOINTS, Step, vector
from kaola_arm.wrist import camera_at

SESSION_DIR = ROOT / "outputs/gemini305-eval/session-20261208-233300"
HIGHPREC_RESULT_PATH = SESSION_DIR / "06_highprec_calib/highprec_calib_result.json"
ANCHOR_DIR = SESSION_DIR / "07_tcp_anchor"
BOARD_REF_PATH = ANCHOR_DIR / "board_ref.json"
FINAL_CALIB_PATH = ANCHOR_DIR / "final_gemini305_calibration.json"
CONFIG_PATH = ROOT / "config/local.json"


def _load_cfg() -> dict[str, Any]:
    cfg = _read_json(CONFIG_PATH)
    load_camera(cfg, CONFIG_PATH)
    return cfg


def _make_board_cfg(cfg: dict[str, Any]) -> dict[str, Any]:
    """Build an in-memory copy of config shifted upward by BOARD_THICKNESS_MM."""
    cfg_b = copy.deepcopy(cfg)
    cfg_b["geometry"]["table_z_mm"] = float(cfg["geometry"]["table_z_mm"]) + BOARD_THICKNESS_MM
    for key in ("work_z_mm", "pregrasp_z_mm", "hover_z_mm", "lift_z_mm", "plane_z_mm"):
        if key in cfg_b["geometry"]["pick"]:
            cfg_b["geometry"]["pick"][key] = float(cfg["geometry"]["pick"][key]) + BOARD_THICKNESS_MM
    # Slightly widen holding_range so gentle clamping settles cleanly without false timeout,
    # while still verifying physical 40 mm cube grasp width (< 27% vs empty close ~21.8%).
    cfg_b["holding_range"] = [21.9, 27.0]
    return cfg_b


def _board_up_sign(T_ext_board: np.ndarray) -> float:
    """Return +1.0 if board +Z points toward camera (Z_cam < 0), else -1.0."""
    return -1.0 if float(T_ext_board[2, 2]) > 0.0 else 1.0


def _capture_gemini_profile(
    ob: Any, device: Any, serial: str, width: int, height: int, fps: int, n_frames: int, warmup_s: float, tag: str
) -> dict[str, Any]:
    from gemini305_d2c_check import capture_paired_frames

    run = capture_paired_frames(ob, device, "Default", width, height, fps, "SW_TD1", n_frames, warmup_s)
    stamps = run["timestamps"]
    if len(stamps) != n_frames or len({s["depth_device_us"] for s in stamps}) != n_frames:
        raise RuntimeError(f"{tag}: expected {n_frames} distinct depth timestamps, got {len(stamps)}")
    raw = np.stack(run["depths_aligned"])
    if raw.dtype != np.uint16 or raw.shape != (n_frames, height, width):
        raise RuntimeError(f"{tag}: unexpected depth shape {raw.shape} / dtype {raw.dtype}")
    whole_nonzero = (raw > 0).mean(axis=(1, 2))
    low_frames = [int(i) for i, ratio in enumerate(whole_nonzero) if ratio < 0.75]
    if low_frames:
        print(f"WARNING [{tag}]: frames with <75% nonzero depth: {low_frames}")
    meta = {
        "case": tag,
        "preset": "Default",
        "profile": f"{width}x{height}@{fps}",
        "align_mode": "D2C_SW",
        "align_filter_config": run["align_filter_config"],
        "camera_param": run["camera_param"],
        "depth_scale_mm": run["scale_mm"],
        "serial": serial,
        "timestamps": stamps,
        "low_valid_whole_frames": low_frames,
        "captured_at": datetime.now().astimezone().isoformat(),
    }
    return {"rgb": run["rgbs"][n_frames // 2], "raw": raw, "meta": meta}


def _fit_cube_on_board_rgb(
    rgb: np.ndarray,
    meta: dict[str, Any],
    T_ext_board: np.ndarray,
    *,
    min_iou: float = 0.85,
) -> dict[str, Any]:
    """Fit a flat 40mm cube resting on T_ext_board via pure-RGB 3-DOF silhouette IoU."""
    K, D, (width, height) = _camera_model_from_meta(meta)
    rvec_b, tvec_b = _mat_to_rt(T_ext_board)
    bz_center = _board_up_sign(T_ext_board) * 20.0

    # Restrict search ROI to the chessboard area (dilated) and below the blue follower arm.
    max_x = (PATTERN_SIZE[0] - 1) * SQUARE_MM
    max_y = (PATTERN_SIZE[1] - 1) * SQUARE_MM
    board_pad = np.array(
        [
            [-SQUARE_MM, -SQUARE_MM, 0.0],
            [max_x + SQUARE_MM, -SQUARE_MM, 0.0],
            [max_x + SQUARE_MM, max_y + SQUARE_MM, 0.0],
            [-SQUARE_MM, max_y + SQUARE_MM, 0.0],
        ],
        dtype=np.float64,
    )
    uv_board, _ = cv2.projectPoints(board_pad, rvec_b, tvec_b, K, D)
    roi = np.zeros((height, width), dtype=np.uint8)
    cv2.fillConvexPoly(roi, np.rint(uv_board.reshape(-1, 2)).astype(np.int32), 255)
    dil_px = max(1, int(round(35.0 * width / 848.0)))
    roi = cv2.dilate(roi, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * dil_px + 1, 2 * dil_px + 1)))
    roi[: int(0.415 * height), :] = 0

    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    blue = cv2.inRange(hsv, np.array([92, 165, 110], np.uint8), np.array([115, 255, 255], np.uint8))
    blue[roi == 0] = 0
    k5 = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    blue = cv2.morphologyEx(blue, cv2.MORPH_OPEN, k5)
    blue = cv2.morphologyEx(blue, cv2.MORPH_CLOSE, k5)

    n_lbl, labels, stats, centroids = cv2.connectedComponentsWithStats(blue)
    if n_lbl <= 1:
        raise RuntimeError("No blue cube detected on chessboard ROI")
    best_idx = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    area = int(stats[best_idx, cv2.CC_STAT_AREA])
    if area < int(round(400 * (width / 848.0) * (height / 530.0))):
        raise RuntimeError(f"Detected blue blob too small on chessboard: {area} px^2")
    blob_mask = labels == best_idx

    # Initialize (bx, by) by intersecting blob centroid ray with board plane bz = bz_center.
    c_px = centroids[best_idx]
    undist_c = cv2.undistortPoints(np.array([[c_px]], dtype=np.float64), K, D).reshape(2)
    ray_cam = np.array([undist_c[0], undist_c[1], 1.0], dtype=np.float64)
    T_board_ext = np.linalg.inv(T_ext_board)
    orig_b = T_board_ext[:3, 3]
    ray_b = T_board_ext[:3, :3] @ ray_cam
    t_hit = (bz_center - orig_b[2]) / ray_b[2]
    init_b = orig_b + t_hit * ray_b

    bx, by, bw, bh = stats[best_idx, :4]
    pad = 50
    x0 = max(0, int(bx) - pad)
    y0 = max(0, int(by) - pad)
    x1 = min(width, int(bx + bw) + pad)
    y1 = min(height, int(by + bh) + pad)
    target_roi = blob_mask[y0:y1, x0:x1]
    roi_shape = target_roi.shape

    def cube_corners_board(x_mm: float, y_mm: float, yaw_deg: float) -> np.ndarray:
        a = np.deg2rad(yaw_deg)
        c, s = np.cos(a), np.sin(a)
        R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)
        return np.array([x_mm, y_mm, bz_center], dtype=np.float64) + CUBE_EDGE_MM * (CUBE_UNIT_CORNERS @ R.T)

    def eval_iou(params: np.ndarray) -> float:
        x_mm, y_mm, yaw_deg = float(params[0]), float(params[1]), float(params[2])
        corners_b = cube_corners_board(x_mm, y_mm, yaw_deg)
        uv, _ = cv2.projectPoints(corners_b, rvec_b, tvec_b, K, D)
        pts = uv.reshape(-1, 2) - np.array([x0, y0], dtype=np.float64)
        hull = cv2.convexHull(np.rint(pts).astype(np.int32))
        rendered = np.zeros(roi_shape, dtype=np.uint8)
        cv2.fillConvexPoly(rendered, hull, 1)
        pred = rendered > 0
        inter = int(np.count_nonzero(pred & target_roi))
        union = int(np.count_nonzero(pred | target_roi))
        return (inter / union) if union > 0 else 0.0

    best_params = np.array([init_b[0], init_b[1], 0.0], dtype=np.float64)
    best_iou = eval_iou(best_params)
    for yaw_cand in np.arange(0.0, 90.0, 10.0):
        for dx in (-4.0, 0.0, 4.0):
            for dy in (-4.0, 0.0, 4.0):
                cand = np.array([init_b[0] + dx, init_b[1] + dy, yaw_cand], dtype=np.float64)
                iou = eval_iou(cand)
                if iou > best_iou:
                    best_iou = iou
                    best_params = cand

    simplex = np.vstack(
        [
            best_params,
            best_params + np.array([2.0, 0.0, 0.0]),
            best_params + np.array([0.0, 2.0, 0.0]),
            best_params + np.array([0.0, 0.0, 4.0]),
        ]
    )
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

    if final_iou < min_iou:
        raise RuntimeError(f"Chessboard pure-RGB cube IoU too low: {final_iou:.3f} (< {min_iou:.2f})")

    corners_b = cube_corners_board(opt_x, opt_y, opt_yaw)
    p_ext_center = (T_ext_board @ np.array([opt_x, opt_y, bz_center, 1.0], dtype=np.float64))[:3]
    corners_ext = (T_ext_board @ np.column_stack((corners_b, np.ones(8))).T)[:3].T
    return {
        "board_xy_mm": [opt_x, opt_y],
        "board_yaw_deg": opt_yaw,
        "fit_iou": final_iou,
        "blob_area_px": area,
        "p_ext_center_mm": p_ext_center.tolist(),
        "corners_ext_mm": corners_ext.tolist(),
    }


def _compute_rgbd_center(
    rgb: np.ndarray,
    raw_corr: np.ndarray,
    meta: dict[str, Any],
    T_base_ext: np.ndarray,
    n_table_rgb: np.ndarray,
    d_table_rgb: float,
    workspace_xy: list[list[float]],
    table_z: float,
) -> dict[str, Any]:
    hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
    vivid_blue = cv2.inRange(hsv, np.array([92, 165, 110], np.uint8), np.array([115, 255, 255], np.uint8))
    rgb_clean = rgb.copy()
    rgb_clean[vivid_blue == 0] = 0

    out = localize_cube_gemini(
        rgb_clean,
        raw_corr,
        float(meta["depth_scale_mm"]),
        meta,
        T_base_ext,
        n_table_rgb,
        d_table_rgb,
        workspace_xy,
        table_z,
    )
    del out["overlay"]
    return {
        "center_base_mm": out["modes"]["raw"]["gemini_center_base_mm"],
        "h_above_table_mm": out["h_above_table_mm"],
        "min_valid_coverage": out["min_valid_coverage"],
        "top_center_px": out["top_center_px"],
    }


def _compute_linear_rgbd_center(
    rgb: np.ndarray,
    raw: np.ndarray,
    meta: dict[str, Any],
    T_base_ext: np.ndarray,
    n_table_rgb: np.ndarray,
    d_table_rgb: float,
    workspace_xy: list[list[float]],
    table_z: float,
    linear_a: float,
    linear_b_mm: float,
) -> dict[str, Any]:
    scale = float(meta["depth_scale_mm"])
    raw_corr = np.clip(
        np.rint((linear_a * (raw.astype(np.float64) * scale) + linear_b_mm) / scale),
        0,
        65535,
    ).astype(np.uint16)
    raw_corr[raw == 0] = 0
    return _compute_rgbd_center(rgb, raw_corr, meta, T_base_ext, n_table_rgb, d_table_rgb, workspace_xy, table_z)


def run_capture_board(overwrite: bool, sdk_path: str | None) -> None:
    from gemini305_d2c_check import _import_pyorbbecsdk

    if BOARD_REF_PATH.exists() and not overwrite:
        raise FileExistsError(f"Board reference already exists (use --overwrite): {BOARD_REF_PATH}")

    cfg = _load_cfg()
    hp = _read_json(HIGHPREC_RESULT_PATH)
    T_base_ext_stage1 = np.array(hp["T_base_ext_table_anchored"], dtype=np.float64)

    with robot_session(cfg) as robot:
        joints = read_pose(robot).tolist()
        torque = {k: int(v) for k, v in robot.bus.sync_read("Torque_Enable", normalize=False).items()}

    wrist_cam = camera_at(cfg, joints[:5])
    T_base_wrist = np.linalg.inv(_rt_to_mat(wrist_cam["rvec"], wrist_cam["t_mm"]))
    T_ext_wrist = np.linalg.inv(T_base_ext_stage1) @ T_base_wrist

    ob = _import_pyorbbecsdk(sdk_path)
    context = ob.Context()
    devices = context.query_devices()
    if devices.get_count() < 1:
        raise RuntimeError("No Orbbec Gemini 305 device detected")
    device = devices.get_device_by_index(0)
    serial = device.get_device_info().get_serial_number()
    original_preset = device.get_current_preset_name()
    try:
        cap = _capture_gemini_profile(ob, device, serial, 1280, 800, 10, 15, 3.0, "board_ref_1280x800")
    finally:
        device.load_preset(original_preset)

    rgb = cap["rgb"]
    meta = cap["meta"]
    K, D, _ = _camera_model_from_meta(meta)
    corners = _detect_corners(rgb, "board_ref_1280x800")

    # Canonical corner orientation using Stage 1 table plane normal check + wrist X-axis alignment.
    T_b1, rmse1 = _solve_pnp_rmse(corners, K, D)
    T_b2, rmse2 = _solve_pnp_rmse(corners[::-1].copy(), K, D)
    # Use Stage 1 wrist view direction to disambiguate 180-deg flip (board +X roughly along wrist +X).
    x_cam1 = T_b1[:3, 0]
    x_wrist1 = T_ext_wrist[:3, :3].T @ x_cam1
    if x_wrist1[0] < 0.0:
        corners = corners[::-1].copy()
        T_ext_board, rmse = T_b2, rmse2
    else:
        T_ext_board, rmse = T_b1, rmse1

    if rmse >= 0.5:
        raise RuntimeError(f"Board reference PnP RMSE too high: {rmse:.3f} px (>= 0.5)")

    up_sign = _board_up_sign(T_ext_board)
    T_base_board = T_base_ext_stage1 @ T_ext_board
    rvec_b, tvec_b = _mat_to_rt(T_ext_board)

    # Recommended 4 drop zones in board XY (well inside the 174 x 99.4 mm corner span).
    rec_points_b = np.array(
        [
            [3.5 * SQUARE_MM, 2.0 * SQUARE_MM, 0.0],
            [5.5 * SQUARE_MM, 2.0 * SQUARE_MM, 0.0],
            [1.5 * SQUARE_MM, 2.0 * SQUARE_MM, 0.0],
            [3.5 * SQUARE_MM, 0.8 * SQUARE_MM, 0.0],
        ],
        dtype=np.float64,
    )
    rec_uv, _ = cv2.projectPoints(rec_points_b, rvec_b, tvec_b, K, D)
    rec_uv = rec_uv.reshape(-1, 2)

    ANCHOR_DIR.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(ANCHOR_DIR / "board_ref_1280x800_rgb.png"), rgb)
    np.savez_compressed(ANCHOR_DIR / "board_ref_1280x800_depth_frames.npz", depth_uint16=cap["raw"])
    _write_json(ANCHOR_DIR / "board_ref_1280x800_meta.json", meta)

    overlay = _draw_numbered_corners(rgb, corners, f"Fixed Board Ref (rmse={rmse:.3f}px)")
    for idx, pt in enumerate(rec_uv, start=1):
        px = tuple(np.rint(pt).astype(int))
        cv2.circle(overlay, px, 14, (0, 255, 0), 2, cv2.LINE_AA)
        cv2.putText(overlay, f"P{idx}", (px[0] + 10, px[1] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.75, (0, 255, 0), 2)
    cv2.imwrite(str(ANCHOR_DIR / "board_ref_overlay.png"), overlay)

    _write_json(
        BOARD_REF_PATH,
        {
            "captured_at": datetime.now().astimezone().isoformat(),
            "joints_deg": joints,
            "torque_flags": torque,
            "reprojection_rmse_px": rmse,
            "corners_px": corners.tolist(),
            "T_ext_board": T_ext_board.tolist(),
            "board_up_sign": up_sign,
            "T_base_board_stage1": T_base_board.tolist(),
            "board_center_base_stage1_mm": (T_base_board @ np.array([3.5 * SQUARE_MM, 2.0 * SQUARE_MM, 0.0, 1.0]))[:3].tolist(),
            "camera_param": meta["camera_param"],
        },
    )
    print(f"[board_ref] rmse={rmse:.3f}px | center_base_stage1={np.round((T_base_board @ [3.5*SQUARE_MM, 2.0*SQUARE_MM, 0, 1])[:3], 2).tolist()} mm")


def _safe_clasp_and_measure(cfg_board: dict[str, Any], est_center_base: list[float], est_yaw_deg: float) -> dict[str, Any]:
    """Safely lower to est_center_base, gently clasp cube, read actual encoder FK TCP, open in place, and return home."""
    support_z = float(cfg_board["geometry"]["table_z_mm"])
    cube = {
        "center_xy_mm": [float(est_center_base[0]), float(est_center_base[1])],
        "center_xyz_mm": [float(est_center_base[0]), float(est_center_base[1]), support_z + 20.0],
        "support_z_mm": support_z,
        "yaw_deg": float(est_yaw_deg),
    }

    with robot_session(cfg_board) as robot:
        bounds = joint_bounds(cfg_board, read_joint_bounds(robot))
        home = checked_pose(np.r_[cfg_board["home_deg"], cfg_board["grip_open"]], bounds, "home_deg")[:5]
        start_position_control(robot, home, cfg_board, bounds=bounds)

        failures: list[str] = []
        center, rotation = _cube_transform(cfg_board, cube)
        candidates = list(_pick_candidates(cfg_board, cube, center, rotation, bounds, None, failures))
        if not candidates:
            raise _no_route(failures)
        route, _, _ = candidates[0]
        q_hover, q_pre, q_work, _ = route

        validate_path(cfg_board, home, q_hover, label="home->hover", bounds=bounds)
        validate_path(cfg_board, q_hover, q_pre, label="hover->pre", bounds=bounds)
        validate_path(cfg_board, q_pre, q_work, label="pre->work", bounds=bounds)
        validate_path(cfg_board, q_hover, home, label="hover->home", bounds=bounds)

        opened = float(cfg_board["grip_open"])
        closed = float(cfg_board["grip_close"])
        sign, offset = model_mapping(cfg_board["geometry"])
        tcp_offset = vector(cfg_board["geometry"]["tcp_offset_mm"], 3, "tcp_offset_mm")

        # Install SIGINT/SIGTERM handler so Ctrl+C safely opens gripper and retreats before teardown.
        abort_flag = {"triggered": False}

        def _on_signal(signum, _frame):
            abort_flag["triggered"] = True
            raise KeyboardInterrupt(f"Signal {signum} received; retreating safely to home_deg")

        old_sigint = signal.signal(signal.SIGINT, _on_signal)
        old_sigterm = signal.signal(signal.SIGTERM, _on_signal)

        stage_reached = "home"
        q_clasp_samples: list[list[float]] = []
        try:
            move(robot, Step("起始张爪", home, opened), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "hover"
            move(robot, Step("目标上方悬停", q_hover, opened, direction="up"), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "pre"
            move(robot, Step("预抓取对准", q_pre, opened, direction="down"), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "work"
            move(robot, Step("下探包络蓝块", q_work, opened, direction="down"), cfg_board, False, bounds=bounds, monitor_health=True)

            # Gentle clasp with direction="down" so F1-F5 targets remain frozen while gripper closes.
            stage_reached = "clasp"
            move(robot, Step("轻合居中夹爪", q_work, closed, holding=True, direction="down"), cfg_board, False, bounds=bounds, monitor_health=True)

            for _ in range(5):
                snap, _ = motor_snapshot(robot)
                q_clasp_samples.append(snap.tolist())
                time.sleep(0.05)

            mean_q = np.mean(q_clasp_samples, axis=0)
            if not (18.0 <= mean_q[-1] <= 32.0):
                raise RuntimeError(f"Clasp gripper opening {mean_q[-1]:.2f}% outside expected cube span [18, 32]%")

            # Open gripper completely in place before vertical lift so cube stays undisturbed.
            move(robot, Step("原地松爪", q_work, opened, holding=False, direction="down"), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "work"
            time.sleep(0.35)

            move(robot, Step("垂直抬离蓝块", q_pre, opened, direction="up"), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "pre"
            move(robot, Step("回到上方悬停", q_hover, opened, direction="up"), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "hover"
            move(robot, Step("返回观察位", home, opened, direction=""), cfg_board, False, bounds=bounds, monitor_health=True)
            stage_reached = "home"
        except BaseException:
            # Drop-proof retreat: release gripper in place, then climb smoothly back to home_deg.
            try:
                actual_now, _ = motor_snapshot(robot)
                if stage_reached in ("clasp", "work"):
                    move(robot, Step("异常原地松爪", actual_now[:5], opened, holding=False, direction="down"), cfg_board, False, bounds=bounds)
                    time.sleep(0.25)
                if stage_reached in ("clasp", "work"):
                    move(robot, Step("异常抬至预抓位", q_pre, opened, direction="up"), cfg_board, False, bounds=bounds)
                if stage_reached in ("clasp", "work", "pre"):
                    move(robot, Step("异常抬至悬停位", q_hover, opened, direction="up"), cfg_board, False, bounds=bounds)
                if stage_reached != "home":
                    move(robot, Step("异常返回观察位", home, opened, direction=""), cfg_board, False, bounds=bounds)
            finally:
                _release_gripper_only(robot)
            raise
        finally:
            signal.signal(signal.SIGINT, old_sigint)
            signal.signal(signal.SIGTERM, old_sigterm)

        _release_gripper_only(robot)
        final_pose = read_pose(robot).tolist()
        check_home(final_pose, home, bounds)

    mean_q = np.mean(q_clasp_samples, axis=0)
    std_q = np.std(q_clasp_samples, axis=0)
    p_base_tcp = forward(mean_q[:5] * sign + offset, tcp_offset)[:3, 3]
    return {
        "q_clasp_mean_deg": mean_q.tolist(),
        "q_clasp_std_deg": std_q.tolist(),
        "p_base_tcp_mm": p_base_tcp.tolist(),
        "final_home_deg": final_pose,
    }


def run_clasp(pt_name: str, overwrite: bool, sdk_path: str | None) -> None:
    from gemini305_d2c_check import _import_pyorbbecsdk

    if not BOARD_REF_PATH.exists():
        raise FileNotFoundError(f"Capture board reference first (--capture-board): {BOARD_REF_PATH}")
    pt_dir = ANCHOR_DIR / pt_name
    if pt_dir.exists() and not overwrite:
        raise FileExistsError(f"Point directory already exists (use --overwrite): {pt_dir}")

    cfg = _load_cfg()
    cfg_board = _make_board_cfg(cfg)
    hp = _read_json(HIGHPREC_RESULT_PATH)
    T_base_ext_stage1 = np.array(hp["T_base_ext_table_anchored"], dtype=np.float64)
    n_table_rgb = np.array(hp["table_anchor"]["rgb_bare_table_normal_cam"], dtype=np.float64)
    d_table_rgb = float(hp["table_anchor"]["rgb_bare_table_offset_mm"])
    depth_calib = hp["depth_calibration"]

    board_ref = _read_json(BOARD_REF_PATH)
    T_ext_board_up = np.array(board_ref["T_ext_board"], dtype=np.float64)
    T_base_board = T_base_ext_stage1 @ T_ext_board_up

    # Verify robot is safely at home before pre-clasp imaging.
    with robot_session(cfg) as robot:
        joints_pre = read_pose(robot).tolist()
        bounds = joint_bounds(cfg, read_joint_bounds(robot))
        check_home(joints_pre, cfg["home_deg"], bounds)

    ob = _import_pyorbbecsdk(sdk_path)
    context = ob.Context()
    devices = context.query_devices()
    if devices.get_count() < 1:
        raise RuntimeError("No Orbbec Gemini 305 device detected")
    device = devices.get_device_by_index(0)
    serial = device.get_device_info().get_serial_number()
    original_preset = device.get_current_preset_name()

    # 1. Pre-clasp 1280x800 pure-RGB localization on fixed chessboard.
    try:
        cap_pre = _capture_gemini_profile(ob, device, serial, 1280, 800, 10, 5, 2.0, f"{pt_name}_pre")
    finally:
        device.load_preset(original_preset)

    fit_pre = _fit_cube_on_board_rgb(cap_pre["rgb"], cap_pre["meta"], T_ext_board_up, min_iou=0.85)
    p_ext_pre = np.array(fit_pre["p_ext_center_mm"], dtype=np.float64)
    est_center_base = (T_base_ext_stage1[:3, :3] @ p_ext_pre + T_base_ext_stage1[:3, 3]).tolist()
    # Convert board yaw into base yaw for grasp planning.
    a_b = np.deg2rad(fit_pre["board_yaw_deg"])
    board_x_in_base = T_base_board[:3, :3] @ np.array([np.cos(a_b), np.sin(a_b), 0.0], dtype=np.float64)
    est_yaw_base = float(np.degrees(np.arctan2(board_x_in_base[1], board_x_in_base[0])) % 90.0)
    print(f"[{pt_name} pre] board_iou={fit_pre['fit_iou']:.3f} est_base={np.round(est_center_base, 2).tolist()} yaw={est_yaw_base:.1f}deg")

    # 2. Execute safe clasp-and-release to measure real clamped TCP.
    clasp_out = _safe_clasp_and_measure(cfg_board, est_center_base, est_yaw_base)
    p_base_tcp = np.array(clasp_out["p_base_tcp_mm"], dtype=np.float64)

    # 3. Post-clasp Gemini 1280x800 + 848x530 + Wrist captures back at home_deg.
    wrist_post = _capture_wrist_frame(cfg)
    try:
        cap_1280 = _capture_gemini_profile(ob, device, serial, 1280, 800, 10, 15, 3.0, f"{pt_name}_1280x800")
        cap_848 = _capture_gemini_profile(ob, device, serial, 848, 530, 30, 30, 4.0, f"{pt_name}_848x530")
    finally:
        device.load_preset(original_preset)

    fit_post = _fit_cube_on_board_rgb(cap_1280["rgb"], cap_1280["meta"], T_ext_board_up, min_iou=0.85)
    p_ext_post = np.array(fit_post["p_ext_center_mm"], dtype=np.float64)
    cube_slide_mm = float(np.linalg.norm(p_ext_post - p_ext_pre))
    p_base_stage1_rgb = T_base_ext_stage1[:3, :3] @ p_ext_post + T_base_ext_stage1[:3, 3]
    delta_tcp_minus_stage1 = (p_base_tcp - p_base_stage1_rgb).tolist()

    table_z = float(cfg["geometry"]["table_z_mm"])
    ws_xy = cfg["geometry"]["workspace_xy_mm"]
    rgbd_1280 = _compute_linear_rgbd_center(
        cap_1280["rgb"],
        cap_1280["raw"],
        cap_1280["meta"],
        T_base_ext_stage1,
        n_table_rgb,
        d_table_rgb,
        ws_xy,
        table_z,
        depth_calib["1280x800"]["linear_a"],
        depth_calib["1280x800"]["linear_b_mm"],
    )
    rgbd_848 = _compute_linear_rgbd_center(
        cap_848["rgb"],
        cap_848["raw"],
        cap_848["meta"],
        T_base_ext_stage1,
        n_table_rgb,
        d_table_rgb,
        ws_xy,
        table_z,
        depth_calib["848x530"]["linear_a"],
        depth_calib["848x530"]["linear_b_mm"],
    )

    # Save raw artifacts and visual overlay.
    pt_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(pt_dir / f"{pt_name}_pre_1280x800_rgb.png"), cap_pre["rgb"])
    cv2.imwrite(str(pt_dir / f"{pt_name}_wrist.jpg"), wrist_post)
    for tag, cap in (("1280x800", cap_1280), ("848x530", cap_848)):
        cv2.imwrite(str(pt_dir / f"{pt_name}_{tag}_rgb.png"), cap["rgb"])
        np.savez_compressed(pt_dir / f"{pt_name}_{tag}_depth_frames.npz", depth_uint16=cap["raw"])
        _write_json(pt_dir / f"{pt_name}_{tag}_meta.json", cap["meta"])

    # Overlay: cyan post-clasp pure-RGB fitted wireframe vs yellow Stage-1 projected TCP wireframe.
    K_1280, D_1280, _ = _camera_model_from_meta(cap_1280["meta"])
    overlay = cap_1280["rgb"].copy()
    corners_ext_post = np.array(fit_post["corners_ext_mm"], dtype=np.float64)
    uv_post, _ = cv2.projectPoints(corners_ext_post, np.zeros(3), np.zeros(3), K_1280, D_1280)
    pts_post = np.rint(uv_post.reshape(-1, 2)).astype(np.int32)
    for i, j in CUBE_EDGES:
        cv2.line(overlay, tuple(pts_post[i]), tuple(pts_post[j]), (255, 255, 0), 2, cv2.LINE_AA)

    T_ext_base_s1 = np.linalg.inv(T_base_ext_stage1)
    r_eb, t_eb = _mat_to_rt(T_ext_base_s1)
    a_b_post = np.deg2rad(fit_post["board_yaw_deg"])
    bx_base = T_base_board[:3, :3] @ np.array([np.cos(a_b_post), np.sin(a_b_post), 0.0])
    yaw_base_post = float(np.degrees(np.arctan2(bx_base[1], bx_base[0])) % 90.0)
    c_y, s_y = np.cos(np.deg2rad(yaw_base_post)), np.sin(np.deg2rad(yaw_base_post))
    R_cube = np.array([[c_y, -s_y, 0.0], [s_y, c_y, 0.0], [0.0, 0.0, 1.0]])
    corners_tcp_base = p_base_tcp + CUBE_EDGE_MM * (CUBE_UNIT_CORNERS @ R_cube.T)
    uv_tcp, _ = cv2.projectPoints(corners_tcp_base, r_eb, t_eb, K_1280, D_1280)
    pts_tcp = np.rint(uv_tcp.reshape(-1, 2)).astype(np.int32)
    for i, j in CUBE_EDGES:
        cv2.line(overlay, tuple(pts_tcp[i]), tuple(pts_tcp[j]), (0, 255, 255), 2, cv2.LINE_AA)
    cv2.putText(
        overlay,
        f"{pt_name} IoU={fit_post['fit_iou']:.3f} slide={cube_slide_mm:.2f}mm TCP-S1=({delta_tcp_minus_stage1[0]:+.1f},{delta_tcp_minus_stage1[1]:+.1f},{delta_tcp_minus_stage1[2]:+.1f})",
        (16, 32),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.75,
        (0, 255, 255),
        2,
        cv2.LINE_AA,
    )
    cv2.imwrite(str(pt_dir / f"{pt_name}_overlay.png"), overlay)

    result = {
        "point": pt_name,
        "captured_at": datetime.now().astimezone().isoformat(),
        "pre_rgb": fit_pre,
        "post_rgb": fit_post,
        "cube_slide_mm": cube_slide_mm,
        "clasp": clasp_out,
        "p_base_stage1_rgb_mm": p_base_stage1_rgb.tolist(),
        "delta_tcp_minus_stage1_rgb_mm": delta_tcp_minus_stage1,
        "rgbd_stage1_linear": {
            "1280x800": rgbd_1280,
            "848x530": rgbd_848,
        },
    }
    _write_json(pt_dir / "result.json", result)

    err_3d = float(np.linalg.norm(delta_tcp_minus_stage1))
    print(
        f"[{pt_name} post] post_iou={fit_post['fit_iou']:.3f} slide={cube_slide_mm:.2f}mm | "
        f"p_TCP={np.round(p_base_tcp, 2).tolist()} | "
        f"TCP-Stage1_RGB=({delta_tcp_minus_stage1[0]:+.2f}, {delta_tcp_minus_stage1[1]:+.2f}, {delta_tcp_minus_stage1[2]:+.2f}) mm (3D={err_3d:.2f}mm)"
    )


def _solve_kabsch(src: np.ndarray, dst: np.ndarray) -> tuple[np.ndarray, float]:
    """Diagnostic rigid transform T (dst ~ R @ src + t) and rotation angle diff."""
    src_m = src.mean(axis=0)
    dst_m = dst.mean(axis=0)
    H = (src - src_m).T @ (dst - dst_m)
    U, _, Vt = np.linalg.svd(H)
    R = Vt.T @ U.T
    if np.linalg.det(R) < 0:
        Vt[-1, :] *= -1.0
        R = Vt.T @ U.T
    t = dst_m - R @ src_m
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = t
    ang_deg = float(np.degrees(np.arccos(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))))
    return T, ang_deg


def run_solve() -> None:
    if not ANCHOR_DIR.exists():
        raise FileNotFoundError(f"Missing directory: {ANCHOR_DIR}")
    pt_dirs = sorted(
        [p for p in ANCHOR_DIR.iterdir() if p.is_dir() and p.name.startswith("tcp_") and (p / "result.json").exists()]
    )
    if len(pt_dirs) < 3:
        raise RuntimeError(f"Need at least 3 TCP points in {ANCHOR_DIR}, found {len(pt_dirs)}")

    hp = _read_json(HIGHPREC_RESULT_PATH)
    T_stage1 = np.array(hp["T_base_ext_table_anchored"], dtype=np.float64)
    depth_calib = hp["depth_calibration"]

    pts = [_read_json(p / "result.json") for p in pt_dirs]
    p_tcp = np.array([r["clasp"]["p_base_tcp_mm"] for r in pts], dtype=np.float64)
    p_s1_rgb = np.array([r["p_base_stage1_rgb_mm"] for r in pts], dtype=np.float64)
    p_ext_rgb = np.array([r["post_rgb"]["p_ext_center_mm"] for r in pts], dtype=np.float64)

    deltas = p_tcp - p_s1_rgb
    delta_t = deltas.mean(axis=0)
    std_t = deltas.std(axis=0)
    delta_t_norm = float(np.linalg.norm(delta_t))

    apply_anchor = bool(delta_t_norm >= 1.5 and float(np.max(std_t)) <= 3.0)
    T_final = T_stage1.copy()
    if apply_anchor:
        T_final[:3, 3] += delta_t

    # LOOCV on translation-only anchor.
    loocv_3d = []
    for i in range(len(pts)):
        dt_i = np.delete(deltas, i, axis=0).mean(axis=0)
        err_i = float(np.linalg.norm((p_s1_rgb[i] + dt_i) - p_tcp[i]))
        loocv_3d.append(err_i)

    # Diagnostic 6-DOF Kabsch check (not applied; checks whether rotation residual exists).
    T_kabsch_delta, kabsch_rot_deg = _solve_kabsch(p_s1_rgb, p_tcp)
    p_kabsch = (T_kabsch_delta[:3, :3] @ p_s1_rgb.T).T + T_kabsch_delta[:3, 3]
    kabsch_3d = [float(np.linalg.norm(p_kabsch[i] - p_tcp[i])) for i in range(len(pts))]

    # Evaluate final T_final on RGB-only and linear-depth RGB-D (1280x800 and 848x530).
    per_point = []
    for i, r in enumerate(pts):
        p_final_rgb = T_final[:3, :3] @ p_ext_rgb[i] + T_final[:3, 3]
        err_s1_rgb = float(np.linalg.norm(p_s1_rgb[i] - p_tcp[i]))
        err_fin_rgb = float(np.linalg.norm(p_final_rgb - p_tcp[i]))

        # Shift Stage 1 RGB-D centers by (T_final[:3, 3] - T_stage1[:3, 3]) since rotation is locked.
        dt_applied = T_final[:3, 3] - T_stage1[:3, 3]
        p_1280 = np.array(r["rgbd_stage1_linear"]["1280x800"]["center_base_mm"], dtype=np.float64) + dt_applied
        p_848 = np.array(r["rgbd_stage1_linear"]["848x530"]["center_base_mm"], dtype=np.float64) + dt_applied
        per_point.append(
            {
                "point": r["point"],
                "cube_slide_mm": r["cube_slide_mm"],
                "delta_tcp_minus_stage1_rgb_mm": deltas[i].tolist(),
                "stage1_rgb_3d_err_mm": err_s1_rgb,
                "final_rgb_3d_err_mm": err_fin_rgb,
                "final_rgb_dxyz_mm": (p_final_rgb - p_tcp[i]).tolist(),
                "final_1280_rgbd_3d_err_mm": float(np.linalg.norm(p_1280 - p_tcp[i])),
                "final_1280_rgbd_dxyz_mm": (p_1280 - p_tcp[i]).tolist(),
                "final_848_rgbd_3d_err_mm": float(np.linalg.norm(p_848 - p_tcp[i])),
            }
        )

    out_summary = {
        "points_count": len(pts),
        "delta_t_mean_mm": delta_t.tolist(),
        "delta_t_norm_mm": delta_t_norm,
        "delta_t_std_mm": std_t.tolist(),
        "anchor_applied": apply_anchor,
        "decision_rule": "Apply translation-only shift iff norm(delta_t) >= 1.5 mm and max(std_t) <= 3.0 mm; Stage 1 R locked.",
        "loocv_3d_errors_mm": loocv_3d,
        "loocv_mean_3d_mm": float(np.mean(loocv_3d)),
        "diagnostic_kabsch_rot_deg": kabsch_rot_deg,
        "diagnostic_kabsch_mean_3d_mm": float(np.mean(kabsch_3d)),
        "T_base_ext_stage1": T_stage1.tolist(),
        "T_base_ext_final": T_final.tolist(),
        "per_point": per_point,
    }
    _write_json(ANCHOR_DIR / "tcp_anchor_result.json", out_summary)

    cfg = _load_cfg()
    final_calib = {
        "generated_at": datetime.now().astimezone().isoformat(),
        "session_id": "session-20261208-233300",
        "T_base_ext": T_final.tolist(),
        "T_base_ext_stage1": T_stage1.tolist(),
        "T_ext_wrist": hp["T_ext_wrist"],
        "tcp_anchor": {
            "applied": apply_anchor,
            "delta_t_mm": delta_t.tolist(),
            "std_t_mm": std_t.tolist(),
            "loocv_mean_3d_mm": float(np.mean(loocv_3d)),
        },
        "depth_calibration": depth_calib,
        "bare_table_plane_rgb_cam": {
            "normal": hp["table_anchor"]["rgb_bare_table_normal_cam"],
            "offset_mm": hp["table_anchor"]["rgb_bare_table_offset_mm"],
        },
        "workspace_xy_mm": cfg["geometry"]["workspace_xy_mm"],
        "table_z_mm": float(cfg["geometry"]["table_z_mm"]),
    }
    _write_json(FINAL_CALIB_PATH, final_calib)

    lines = [
        "# Stage 2 实机 TCP 锚定报告",
        "",
        f"- 有效实机轻合点位数：`{len(pts)}`",
        f"- `TCP - Stage1_RGB` 平均偏移 `delta_t = ({delta_t[0]:+.2f}, {delta_t[1]:+.2f}, {delta_t[2]:+.2f}) mm`（模长 `{delta_t_norm:.2f} mm`），轴向离散 `std = ({std_t[0]:.2f}, {std_t[1]:.2f}, {std_t[2]:.2f}) mm`",
        f"- 判定结果：**{'已应用纯平移锚定（锁定 Stage 1 旋转 R 与线性深度）' if apply_anchor else '维持 Stage 1 外参不变（仅作真机诊断验证）'}**",
        f"- 留一交叉验证 (LOOCV) 平均 3D 误差：`{np.mean(loocv_3d):.2f} mm`（诊断 6-DOF Kabsch 旋转差异 `{kabsch_rot_deg:.2f}°`，均值 `{np.mean(kabsch_3d):.2f} mm`）",
        "",
        "| 点位 | 滑移 (mm) | Stage1 RGB 3D (mm) | 终版 RGB 3D (mm) | 终版 1280×800 RGB-D 3D (dXYZ mm) | 终版 848×530 RGB-D 3D (mm) |",
        "| --- | ---: | ---: | ---: | --- | ---: |",
    ]
    for row in per_point:
        d = row["final_1280_rgbd_dxyz_mm"]
        lines.append(
            f"| {row['point']} | {row['cube_slide_mm']:.2f} | {row['stage1_rgb_3d_err_mm']:.2f} | "
            f"{row['final_rgb_3d_err_mm']:.2f} | {row['final_1280_rgbd_3d_err_mm']:.2f} "
            f"({d[0]:+.2f}, {d[1]:+.2f}, {d[2]:+.2f}) | {row['final_848_rgbd_3d_err_mm']:.2f} |"
        )
    lines.extend(["", f"最终标定文件已导出：`{FINAL_CALIB_PATH}`"])
    (ANCHOR_DIR / "tcp_anchor_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def run_refresh_locked() -> None:
    """Replay the two locked diagnostic points using only saved RGB-D data."""
    hp = _read_json(HIGHPREC_RESULT_PATH)
    final_calib = _read_json(FINAL_CALIB_PATH)
    anchor = final_calib["tcp_anchor"]
    if anchor["applied"] is not False:
        raise ValueError("Expected the locked calibration with tcp_anchor.applied=false")
    points = anchor["diagnostic_points"]
    if sorted(point["point"] for point in points) != ["tcp_01", "tcp_02"]:
        raise ValueError("Expected locked diagnostic points tcp_01 and tcp_02")

    depth_calib = hp["depth_calibration"]
    T_base_ext = np.asarray(final_calib["T_base_ext"], dtype=np.float64)
    plane = final_calib["bare_table_plane_rgb_cam"]
    n_table = np.asarray(plane["normal"], dtype=np.float64)
    workspace_xy = final_calib["workspace_xy_mm"]
    table_z = final_calib["table_z_mm"]
    for point in points:
        name = point["point"]
        p_wrist = np.asarray(point["p_wrist_post_mm"], dtype=np.float64)
        for tag, short in (("1280x800", "1280"), ("848x530", "848")):
            prefix = ANCHOR_DIR / name / f"{name}_{tag}"
            rgb_path = f"{prefix}_rgb.png"
            rgb = cv2.imread(rgb_path)
            if rgb is None:
                raise ValueError(f"Could not read RGB image: {rgb_path}")
            meta = _read_json(Path(f"{prefix}_meta.json"))
            with np.load(f"{prefix}_depth_frames.npz", allow_pickle=False) as archive:
                raw_corr = _apply_disparity_shift_raw(
                    archive["depth_uint16"], float(meta["depth_scale_mm"]), depth_calib[tag]["disparity_shift_c_inv_mm"]
                )
            localized = _compute_rgbd_center(
                rgb, raw_corr, meta, T_base_ext, n_table, plane["offset_mm"], workspace_xy, table_z
            )
            center = localized["center_base_mm"]
            center_key = f"p_{short}_rgbd_mm"
            error_key = f"rgbd_{short}_vs_wrist_3d_mm"
            # Preserve the original linear references across repeated refreshes.
            point.setdefault(f"p_{short}_linear_rgbd_mm", point[center_key])
            point.setdefault(f"rgbd_{short}_linear_vs_wrist_3d_mm", point[error_key])
            point[center_key] = center
            point[error_key] = float(np.linalg.norm(np.asarray(center) - p_wrist))

    lines = [
        "# Stage 2 实机三方交叉诊断与最终标定封板报告",
        "",
        "## Stage 1 外参与桌面基准已锁定",
        "",
        "对 `tcp_01`、`tcp_02` 松爪后的静止蓝块，使用磁盘中保存的 RGB-D 帧离线重算双档位视差零点校正结果。"
        "表中线性 RGB-D 为原封板数据。",
        "",
        "| 点位 | 腕部拟合 IoU | Stage 1 纯 RGB − 腕部 (3D mm) | 1280×800 RGB-D − 腕部 (视差 / 线性, 3D mm) | 848×530 RGB-D − 腕部 (视差 / 线性, 3D mm) | 夹持 TCP − 腕部 (3D mm) |",
        "| --- | ---: | ---: | ---: | ---: | ---: |",
    ]
    for point in points:
        dx, dy, dz = point["stage1_rgb_minus_wrist_mm"]
        lines.append(
            f"| {point['point']} | {point['wrist_fit_iou']:.3f} | "
            f"**{point['stage1_rgb_vs_wrist_3d_mm']:.2f}** (`{dx:+.2f}, {dy:+.2f}, {dz:+.2f}`) | "
            f"{point['rgbd_1280_vs_wrist_3d_mm']:.2f} / {point['rgbd_1280_linear_vs_wrist_3d_mm']:.2f} | "
            f"{point['rgbd_848_vs_wrist_3d_mm']:.2f} / {point['rgbd_848_linear_vs_wrist_3d_mm']:.2f} | "
            f"{point['tcp_clasp_vs_wrist_3d_mm']:.2f} |"
        )
    rgb_errors = [point["stage1_rgb_vs_wrist_3d_mm"] for point in points]
    tcp_errors = [point["tcp_clasp_vs_wrist_3d_mm"] for point in points]
    tcp_dy = [f"`{point['p_tcp_clasp_mm'][1] - point['p_wrist_post_mm'][1]:+.2f} mm`" for point in points]
    lines.extend([
        "",
        "### 诊断结论",
        f"1. Stage 1 六姿 BA 和 `24.86 mm / 2.65 mm` 板厚锚定后，Gemini 纯 RGB 与腕部相机在两个实机点位的 3D 一致度为 "
        f"`{min(rgb_errors):.2f}–{max(rgb_errors):.2f} mm`。",
        f"2. 夹持 TCP 与腕部相机相差 `{min(tcp_errors):.2f}–{max(tcp_errors):.2f} mm`，"
        f"Y 向偏差分别为 {'、'.join(tcp_dy)}。该偏差与单侧活动指闭爪时的非对称侧推和柔度形变一致。"
        "封板保留 Stage 1 外参，`tcp_anchor.applied` 为 `false`。",
        "3. [终版标定](final_gemini305_calibration.json)提供双档位 `disparity_shift_c_inv_mm`，"
        "深度按 $z_{\\text{true}} = \\frac{1}{1/z_{\\text{meas}} + c}$ 校正。",
    ])

    final_calib["generated_at"] = datetime.now().astimezone().isoformat()
    final_calib["depth_calibration"] = depth_calib
    _write_json(FINAL_CALIB_PATH, final_calib)
    (ANCHOR_DIR / "tcp_anchor_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--capture-board", action="store_true", help="Capture fixed chessboard reference pose (read-only)")
    group.add_argument("--clasp", metavar="PT_NAME", help="Run safe clasp-and-release TCP anchoring for one point (e.g. tcp_01)")
    group.add_argument("--solve", action="store_true", help="Diagnose & solve translation-only TCP anchor and export final JSON")
    group.add_argument("--refresh-locked", action="store_true", help="Refresh locked RGB-D diagnostics from saved frames only")
    parser.add_argument("--overwrite", action="store_true", help="Overwrite existing output directory/files")
    parser.add_argument("--sdk-path", help="Optional path containing pyorbbecsdk")
    args = parser.parse_args()

    if args.capture_board:
        run_capture_board(args.overwrite, args.sdk_path)
    elif args.clasp:
        run_clasp(args.clasp, args.overwrite, args.sdk_path)
    elif args.solve:
        run_solve()
    elif args.refresh_locked:
        run_refresh_locked()


if __name__ == "__main__":
    main()
