"""Stage 1 high-precision dual-camera and disparity-shift depth calibration script.

Captures synchronized wrist (1280x720) and Gemini 305 (1280x800@10 + 848x530@30)
frames across multiple flat and tilted chessboard poses while keeping the robot serial
bus strictly read-only, then solves a joint nonlinear bundle adjustment for
T_ext_wrist / T_base_ext, board-thickness table-Z anchoring, and dual-profile
optical-Z depth calibration (z_true = 1 / (1 / z_meas + c)).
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
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = ROOT / "src"
SCRIPTS_DIR = ROOT / "scripts"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))
if str(SCRIPTS_DIR) not in sys.path:
    sys.path.insert(0, str(SCRIPTS_DIR))

from kaola_arm.follower import read_pose, session as robot_session
from kaola_arm.geometry import load_camera
from kaola_arm.perception import camera_session
from kaola_arm.wrist import camera_at

PATTERN_SIZE = (8, 5)
SQUARE_MM = 24.86
BOARD_THICKNESS_MM = 2.65
DEPTH_BASELINE_MM = 18.0

SESSION_DIR = ROOT / "outputs/gemini305-eval/session-20261208-233300"
APPROX_EXTRINSICS_PATH = SESSION_DIR / "05_extrinsics_check/extrinsics_result.json"
SCHEME_A_DIR = SESSION_DIR / "05_extrinsics_check/scheme_a_verify"
HIGHPREC_DIR = SESSION_DIR / "06_highprec_calib"
CONFIG_PATH = ROOT / "config/local.json"


def _board_object_points() -> np.ndarray:
    objp = np.zeros((PATTERN_SIZE[0] * PATTERN_SIZE[1], 3), dtype=np.float64)
    objp[:, :2] = np.mgrid[0 : PATTERN_SIZE[0], 0 : PATTERN_SIZE[1]].T.reshape(-1, 2) * SQUARE_MM
    return objp


OBJ_POINTS = _board_object_points()
BOARD_CENTER_OBJ = np.array(
    [0.5 * (PATTERN_SIZE[0] - 1) * SQUARE_MM, 0.5 * (PATTERN_SIZE[1] - 1) * SQUARE_MM, 0.0],
    dtype=np.float64,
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


def _rt_to_mat(rvec: np.ndarray, tvec: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=np.float64)
    T[:3, :3], _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64).reshape(3))
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).reshape(3)
    return T


def _mat_to_rt(T: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    rvec, _ = cv2.Rodrigues(np.asarray(T[:3, :3], dtype=np.float64))
    return rvec.reshape(3), np.asarray(T[:3, 3], dtype=np.float64).reshape(3)


def _mean_se3(transforms: list[np.ndarray]) -> np.ndarray:
    R_sum = sum(T[:3, :3] for T in transforms)
    U, _, Vt = np.linalg.svd(R_sum)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1.0
        R = U @ Vt
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.mean([M[:3, 3] for M in transforms], axis=0)
    return T


def _detect_corners(bgr: np.ndarray, label: str) -> np.ndarray:
    gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
    ok, corners = cv2.findChessboardCornersSB(
        gray,
        PATTERN_SIZE,
        flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
    )
    if not ok or corners is None or len(corners) != PATTERN_SIZE[0] * PATTERN_SIZE[1]:
        flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        ok, corners = cv2.findChessboardCorners(gray, PATTERN_SIZE, flags=flags)
        if not ok or corners is None or len(corners) != PATTERN_SIZE[0] * PATTERN_SIZE[1]:
            raise RuntimeError(f"Failed to detect {PATTERN_SIZE[0]}x{PATTERN_SIZE[1]} chessboard corners in {label}")
        corners = cv2.cornerSubPix(
            gray,
            corners.astype(np.float32),
            (7, 7),
            (-1, -1),
            (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4),
        )
    return corners.reshape(-1, 2).astype(np.float64)


def _solve_pnp_rmse(
    corners: np.ndarray, K: np.ndarray, D: np.ndarray
) -> tuple[np.ndarray, float]:
    ok, rvec, tvec = cv2.solvePnP(
        OBJ_POINTS, corners, K, D, flags=cv2.SOLVEPNP_ITERATIVE
    )
    if not ok:
        raise RuntimeError("solvePnP failed")
    proj, _ = cv2.projectPoints(OBJ_POINTS, rvec, tvec, K, D)
    rmse = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - corners) ** 2, axis=1))))
    return _rt_to_mat(rvec, tvec), rmse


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


def _draw_numbered_corners(img: np.ndarray, corners: np.ndarray, title: str) -> np.ndarray:
    vis = img.copy()
    cv2.drawChessboardCorners(vis, PATTERN_SIZE, corners.reshape(-1, 1, 2).astype(np.float32), True)
    for idx in (0, 7, 32, 39):
        pt = tuple(np.rint(corners[idx]).astype(int))
        cv2.circle(vis, pt, 6, (0, 255, 255), 2, cv2.LINE_AA)
        cv2.putText(
            vis,
            str(idx),
            (pt[0] + 6, pt[1] - 6),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.65,
            (0, 255, 255),
            2,
            cv2.LINE_AA,
        )
    cv2.putText(vis, title, (16, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2, cv2.LINE_AA)
    return vis


def _rotation_diff_deg(R_a: np.ndarray, R_b: np.ndarray) -> float:
    R_diff = R_a.T @ R_b
    return float(np.degrees(np.arccos(np.clip((np.trace(R_diff) - 1.0) / 2.0, -1.0, 1.0))))


def run_capture(
    pose_name: str,
    kind: str,
    overwrite: bool,
    sdk_path: str | None,
    out_dir: Path = HIGHPREC_DIR,
) -> None:
    from gemini305_d2c_check import _import_pyorbbecsdk, capture_paired_frames

    cfg = _load_cfg()
    pose_dir = out_dir / pose_name
    if pose_dir.exists() and not overwrite:
        raise FileExistsError(f"Pose directory already exists (use --overwrite to replace): {pose_dir}")

    # Strictly read-only robot joint & torque check BEFORE capture.
    with robot_session(cfg) as robot:
        joints_before = read_pose(robot).tolist()
        torque_before = {k: int(v) for k, v in robot.bus.sync_read("Torque_Enable", normalize=False).items()}

    wrist_bgr = _capture_wrist_frame(cfg)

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
            ("1280x800", 1280, 800, 10, 15, 3.0),
            ("848x530", 848, 530, 30, 30, 4.0),
        ):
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
                print(f"WARNING [{pose_name}/{tag}]: frames with <75% nonzero depth: {low_frames}")
            meta = {
                "case": f"{pose_name}_{tag}",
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
            captures[tag] = {"rgb": run["rgbs"][n_frames // 2], "raw": raw, "meta": meta}
    finally:
        device.load_preset(original_preset)

    # Strictly read-only robot joint & torque check AFTER capture.
    with robot_session(cfg) as robot:
        joints_after = read_pose(robot).tolist()
        torque_after = {k: int(v) for k, v in robot.bus.sync_read("Torque_Enable", normalize=False).items()}

    max_delta_deg = float(np.max(np.abs(np.array(joints_before) - np.array(joints_after))))
    if max_delta_deg > 0.5:
        raise RuntimeError(f"Robot moved during capture: max_delta_deg={max_delta_deg:.3f} (> 0.5)")

    # Detect chessboard corners in all 3 views and enforce canonical ordering.
    wrist_corners = _detect_corners(wrist_bgr, f"{pose_name}_wrist")
    dx_07 = float(wrist_corners[7, 0] - wrist_corners[0, 0])
    dy_07 = float(wrist_corners[7, 1] - wrist_corners[0, 1])
    if (abs(dx_07) >= abs(dy_07) and dx_07 < 0.0) or (abs(dy_07) > abs(dx_07) and dy_07 < 0.0):
        wrist_corners = wrist_corners[::-1].copy()

    wrist_cam = camera_at(cfg, joints_before[:5])
    K_w = np.asarray(wrist_cam["K"], dtype=np.float64)
    D_w = np.asarray(wrist_cam["dist"], dtype=np.float64)
    T_wrist_base = _rt_to_mat(wrist_cam["rvec"], wrist_cam["t_mm"])
    T_base_wrist = np.linalg.inv(T_wrist_base)
    T_wrist_board, wrist_rmse = _solve_pnp_rmse(wrist_corners, K_w, D_w)

    T_base_ext_approx = np.array(_read_json(APPROX_EXTRINSICS_PATH)["T_base_ext"], dtype=np.float64)
    T_ext_wrist_approx = np.linalg.inv(T_base_ext_approx) @ T_base_wrist
    T_ext_board_approx = T_ext_wrist_approx @ T_wrist_board
    r_approx, t_approx = _mat_to_rt(T_ext_board_approx)

    gem_views: dict[str, Any] = {}
    for tag in ("1280x800", "848x530"):
        cap = captures[tag]
        K_e, D_e, _ = _camera_model_from_meta(cap["meta"])
        corners_fwd = _detect_corners(cap["rgb"], f"{pose_name}_{tag}")
        corners_rev = corners_fwd[::-1].copy()

        # Select corner ordering via translation-invariant 3D relative rotation T_ext_wrist,
        # so base translation shifts do not cause false ordering rejections.
        T_eb_fwd, rmse_fwd = _solve_pnp_rmse(corners_fwd, K_e, D_e)
        T_eb_rev, rmse_rev = _solve_pnp_rmse(corners_rev, K_e, D_e)
        rot_fwd = _rotation_diff_deg(T_ext_wrist_approx[:3, :3], (T_eb_fwd @ np.linalg.inv(T_wrist_board))[:3, :3])
        rot_rev = _rotation_diff_deg(T_ext_wrist_approx[:3, :3], (T_eb_rev @ np.linalg.inv(T_wrist_board))[:3, :3])

        proj_approx, _ = cv2.projectPoints(OBJ_POINTS, r_approx, t_approx, K_e, D_e)
        proj_approx = proj_approx.reshape(-1, 2)
        if rot_rev < rot_fwd:
            corners_e, T_ext_board, ext_rmse, rot_diff_deg = corners_rev, T_eb_rev, rmse_rev, rot_rev
        else:
            corners_e, T_ext_board, ext_rmse, rot_diff_deg = corners_fwd, T_eb_fwd, rmse_fwd, rot_fwd
        chosen_dist = float(np.mean(np.linalg.norm(corners_e - proj_approx, axis=1)))
        if rot_diff_deg >= 35.0:
            raise RuntimeError(
                f"{pose_name}/{tag}: 3D relative rotation mismatch too large ({rot_diff_deg:.1f} deg >= 35.0); "
                "check board visibility or mount orientation"
            )
        if ext_rmse >= 1.0:
            raise RuntimeError(f"{pose_name}/{tag}: PnP reprojection RMSE too high ({ext_rmse:.3f} px >= 1.0)")
        gem_views[tag] = {
            "corners_px": corners_e.tolist(),
            "T_camera_board": T_ext_board.tolist(),
            "reprojection_rmse_px": ext_rmse,
            "approx_alignment_px": chosen_dist,
            "approx_rot_diff_deg": rot_diff_deg,
        }

    if wrist_rmse >= 1.0:
        raise RuntimeError(f"{pose_name}/wrist: PnP reprojection RMSE too high ({wrist_rmse:.3f} px >= 1.0)")

    # Persist all raw artifacts, JSONs, and visual overlay.
    pose_dir.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(pose_dir / f"{pose_name}_wrist.jpg"), wrist_bgr)
    _write_json(
        pose_dir / f"{pose_name}_joints.json",
        {
            "joints_before_deg": joints_before,
            "joints_after_deg": joints_after,
            "max_delta_deg": max_delta_deg,
            "torque_before": torque_before,
            "torque_after": torque_after,
        },
    )
    for tag, cap in captures.items():
        cv2.imwrite(str(pose_dir / f"{pose_name}_{tag}_rgb.png"), cap["rgb"])
        np.savez_compressed(pose_dir / f"{pose_name}_{tag}_depth_frames.npz", depth_uint16=cap["raw"])
        _write_json(pose_dir / f"{pose_name}_{tag}_meta.json", cap["meta"])

    vis_w = _draw_numbered_corners(wrist_bgr, wrist_corners, f"{pose_name} Wrist (rmse={wrist_rmse:.2f}px)")
    vis_g = _draw_numbered_corners(
        captures["1280x800"]["rgb"],
        np.array(gem_views["1280x800"]["corners_px"], dtype=np.float64),
        f"{pose_name} Gemini 1280x800 (rmse={gem_views['1280x800']['reprojection_rmse_px']:.2f}px)",
    )
    scale_h = vis_w.shape[0] / vis_g.shape[0]
    vis_g_resized = cv2.resize(vis_g, (int(round(vis_g.shape[1] * scale_h)), vis_w.shape[0]))
    cv2.imwrite(str(pose_dir / f"{pose_name}_corners_overlay.png"), np.hstack([vis_w, vis_g_resized]))

    pose_result = {
        "pose": pose_name,
        "kind": kind,
        "pattern_size": list(PATTERN_SIZE),
        "square_mm": SQUARE_MM,
        "board_thickness_mm": BOARD_THICKNESS_MM,
        "captured_at": datetime.now().astimezone().isoformat(),
        "max_joint_delta_deg": max_delta_deg,
        "T_base_wrist": T_base_wrist.tolist(),
        "wrist": {
            "corners_px": wrist_corners.tolist(),
            "T_camera_board": T_wrist_board.tolist(),
            "reprojection_rmse_px": wrist_rmse,
        },
        "gemini": gem_views,
    }
    _write_json(pose_dir / "pose_result.json", pose_result)

    board_ctr_base = (T_base_wrist @ T_wrist_board @ np.append(BOARD_CENTER_OBJ, 1.0))[:3]
    print(
        f"[{pose_name} ({kind})] wrist_rmse={wrist_rmse:.3f}px | "
        f"1280_rmse={gem_views['1280x800']['reprojection_rmse_px']:.3f}px | "
        f"848_rmse={gem_views['848x530']['reprojection_rmse_px']:.3f}px | "
        f"board_center_base={np.round(board_ctr_base, 2).tolist()} mm"
    )


def _fit_linear_depth(z_meas: np.ndarray, z_true: np.ndarray) -> tuple[float, float]:
    """Robustly fit z_true = a * z_meas + b using soft_l1 least squares."""
    def res(p: np.ndarray) -> np.ndarray:
        return (p[0] * z_meas + p[1]) - z_true

    fit = least_squares(res, np.array([1.0, -5.0], dtype=np.float64), loss="soft_l1", f_scale=2.0)
    return float(fit.x[0]), float(fit.x[1])


def _fit_disparity_shift(z_meas: np.ndarray, z_true: np.ndarray) -> float:
    """Fit a constant inverse-depth offset in mm^-1."""
    inverse_depth = 1.0 / z_meas

    def residual(params: np.ndarray) -> np.ndarray:
        return 1.0 / (inverse_depth + params[0]) - z_true

    fit = least_squares(residual, x0=[4e-5], loss="soft_l1", f_scale=2.0)
    return float(fit.x[0])


def _apply_disparity_shift_raw(raw_uint16: np.ndarray, depth_scale_mm: float, c_inv_mm: float) -> np.ndarray:
    """Correct positive depths and mark nonpositive denominators as invalid."""
    valid = raw_uint16 > 0
    z_mm = raw_uint16[valid].astype(np.float64) * depth_scale_mm
    denom = 1.0 / z_mm + c_inv_mm
    z_corr_mm = np.divide(1.0, denom, out=np.zeros_like(z_mm), where=denom > 0.0)
    corrected = np.zeros_like(raw_uint16, dtype=np.uint16)
    corrected[valid] = np.clip(np.rint(z_corr_mm / depth_scale_mm), 0, 65535).astype(np.uint16)
    return corrected


def _extract_board_depth_pairs(
    pose_dir: Path, pose_res: dict[str, Any], tag: str, T_ext_board: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    pose_name = pose_res["pose"]
    meta = _read_json(pose_dir / f"{pose_name}_{tag}_meta.json")
    K, D, (width, height) = _camera_model_from_meta(meta)
    with np.load(pose_dir / f"{pose_name}_{tag}_depth_frames.npz", allow_pickle=False) as archive:
        raw = archive["depth_uint16"]
    scale = float(meta["depth_scale_mm"])

    max_x = (PATTERN_SIZE[0] - 1) * SQUARE_MM
    max_y = (PATTERN_SIZE[1] - 1) * SQUARE_MM
    interior = np.array([[0.0, 0.0, 0.0], [max_x, 0.0, 0.0], [max_x, max_y, 0.0], [0.0, max_y, 0.0]], dtype=np.float64)
    rvec, tvec = _mat_to_rt(T_ext_board)
    uv, _ = cv2.projectPoints(interior, rvec, tvec, K, D)
    mask = np.zeros((height, width), dtype=np.uint8)
    cv2.fillConvexPoly(mask, np.rint(uv.reshape(4, 2)).astype(np.int32), 1)
    inside = mask != 0
    ys, xs = np.nonzero(inside)
    pts = np.column_stack((xs, ys)).astype(np.float64)
    undist = cv2.undistortPoints(pts.reshape(-1, 1, 2), K, D).reshape(-1, 2)
    rays = np.column_stack((undist, np.ones(len(pts), dtype=np.float64)))

    d_all = raw[:, inside].astype(np.float64) * scale
    d_all[(d_all < 150.0) | (d_all > 1000.0)] = np.nan
    with np.errstate(all="ignore"):
        d_med = np.nanmedian(d_all, axis=0)
    good = np.isfinite(d_med)
    n_b = T_ext_board[:3, 2]
    z_true = float(n_b @ T_ext_board[:3, 3]) / (rays[good] @ n_b)
    return d_med[good], z_true


def run_solve(out_dir: Path = HIGHPREC_DIR, export_final: Path | None = None) -> None:
    if not out_dir.exists():
        raise FileNotFoundError(f"Missing directory: {out_dir}")
    pose_dirs = sorted(
        [p for p in out_dir.iterdir() if p.is_dir() and p.name.startswith("pose_") and (p / "pose_result.json").exists()]
    )
    if len(pose_dirs) < 4:
        raise RuntimeError(f"Need at least 4 captured poses in {out_dir}, found {len(pose_dirs)}")

    cfg = _load_cfg()
    table_z = float(cfg["geometry"]["table_z_mm"])
    K_w = np.asarray(cfg["geometry"]["camera"]["K"], dtype=np.float64)
    D_w = np.asarray(cfg["geometry"]["camera"]["dist"], dtype=np.float64)

    poses = [_read_json(p / "pose_result.json") for p in pose_dirs]
    n_poses = len(poses)

    # Check wrist consistency across poses and compute individual T_base_ext_i.
    T_bw_list = [np.array(p["T_base_wrist"], dtype=np.float64) for p in poses]
    T_ew_indiv: list[np.ndarray] = []
    T_be_indiv: list[np.ndarray] = []
    for p, T_bw in zip(poses, T_bw_list):
        T_wb = np.array(p["wrist"]["T_camera_board"], dtype=np.float64)
        T_eb = np.array(p["gemini"]["1280x800"]["T_camera_board"], dtype=np.float64)
        T_ew_indiv.append(T_eb @ np.linalg.inv(T_wb))
        T_be_indiv.append(T_bw @ T_wb @ np.linalg.inv(T_eb))

    T_be_mean_indiv = _mean_se3(T_be_indiv)
    t_indiv = np.array([T[:3, 3] for T in T_be_indiv])
    t_std_axis = np.std(t_indiv, axis=0)
    t_std_norm = float(np.linalg.norm(t_std_axis))
    rot_errs = []
    for T in T_be_indiv:
        R_diff = T_be_mean_indiv[:3, :3].T @ T[:3, :3]
        rot_errs.append(float(np.degrees(np.arccos(np.clip((np.trace(R_diff) - 1.0) / 2.0, -1.0, 1.0)))))
    rot_rms_deg = float(np.sqrt(np.mean(np.square(rot_errs))))

    # Joint nonlinear bundle adjustment across Wrist (1280x720) and Gemini (1280x800).
    meta_1280 = _read_json(pose_dirs[0] / f"{poses[0]['pose']}_1280x800_meta.json")
    K_e1280, D_e1280, _ = _camera_model_from_meta(meta_1280)
    T_ew_init = _mean_se3(T_ew_indiv)
    r_ew0, t_ew0 = _mat_to_rt(T_ew_init)
    x0 = [r_ew0, t_ew0]
    obs_wrist = [np.array(p["wrist"]["corners_px"], dtype=np.float64) for p in poses]
    obs_gem1280 = [np.array(p["gemini"]["1280x800"]["corners_px"], dtype=np.float64) for p in poses]
    for p in poses:
        r_wb, t_wb = _mat_to_rt(np.array(p["wrist"]["T_camera_board"], dtype=np.float64))
        x0.extend([r_wb, t_wb])
    x0_vec = np.concatenate(x0)

    def ba_residuals(x: np.ndarray) -> np.ndarray:
        T_ew = _rt_to_mat(x[0:3], x[3:6])
        res_parts = []
        for i in range(n_poses):
            off = 6 + 6 * i
            r_wb = x[off : off + 3]
            t_wb = x[off + 3 : off + 6]
            proj_w, _ = cv2.projectPoints(OBJ_POINTS, r_wb, t_wb, K_w, D_w)
            res_parts.append((proj_w.reshape(-1, 2) - obs_wrist[i]).ravel())
            T_eb = T_ew @ _rt_to_mat(r_wb, t_wb)
            r_eb, t_eb = _mat_to_rt(T_eb)
            proj_e, _ = cv2.projectPoints(OBJ_POINTS, r_eb, t_eb, K_e1280, D_e1280)
            res_parts.append((proj_e.reshape(-1, 2) - obs_gem1280[i]).ravel())
        return np.concatenate(res_parts)

    ba = least_squares(ba_residuals, x0_vec, loss="soft_l1", f_scale=1.0, max_nfev=400)
    T_ew_opt = _rt_to_mat(ba.x[0:3], ba.x[3:6])
    T_wb_opt_list = [_rt_to_mat(ba.x[6 + 6 * i : 9 + 6 * i], ba.x[9 + 6 * i : 12 + 6 * i]) for i in range(n_poses)]
    T_eb_opt_list = [T_ew_opt @ T_wb for T_wb in T_wb_opt_list]

    ba_res_final = ba.fun.reshape(n_poses, 2, 40, 2)
    ba_wrist_rmse = float(np.sqrt(np.mean(np.sum(ba_res_final[:, 0] ** 2, axis=-1))))
    ba_gem1280_rmse = float(np.sqrt(np.mean(np.sum(ba_res_final[:, 1] ** 2, axis=-1))))

    T_bw_mean = _mean_se3(T_bw_list)
    T_base_ext_raw = T_bw_mean @ np.linalg.inv(T_ew_opt)

    # Compute exact RGB-geometric bare tabletop plane and board-thickness table-Z anchor from flat poses.
    flat_indices = [i for i, p in enumerate(poses) if p["kind"] == "flat"]
    if not flat_indices:
        raise RuntimeError("At least one 'flat' pose is required for table anchoring")

    board_z_base_flat = []
    flat_normals_cam = []
    flat_centers_cam = []
    for i in flat_indices:
        T_bb = T_bw_list[i] @ T_wb_opt_list[i]
        ctr_base = (T_bb @ np.append(BOARD_CENTER_OBJ, 1.0))[:3]
        board_z_base_flat.append(float(ctr_base[2]))

        T_eb = T_eb_opt_list[i]
        n_cam = T_eb[:3, 2].copy()
        if n_cam[2] > 0:
            n_cam = -n_cam
        flat_normals_cam.append(n_cam)
        flat_centers_cam.append((T_eb @ np.append(BOARD_CENTER_OBJ, 1.0))[:3])

    board_z_mean = float(np.mean(board_z_base_flat))
    expected_board_z = table_z + BOARD_THICKNESS_MM
    dz_anchor = expected_board_z - board_z_mean
    T_base_ext_anchored = T_base_ext_raw.copy()
    T_base_ext_anchored[2, 3] += dz_anchor

    n_table_rgb = np.mean(flat_normals_cam, axis=0)
    n_table_rgb /= np.linalg.norm(n_table_rgb)
    # Board surface has height +BOARD_THICKNESS_MM above the bare wood table along upward normal n_table_rgb.
    d_table_rgb = float(np.mean([-(c @ n_table_rgb) + BOARD_THICKNESS_MM for c in flat_centers_cam]))

    # Fit the disparity shift and comparison models for each profile, with pose-wise LOOCV.
    depth_calib: dict[str, Any] = {}
    for tag in ("1280x800", "848x530"):
        per_pose_meas = []
        per_pose_true = []
        # Subsample equal weights per pose for fitting while reporting all-pixel LOOCV medians.
        fit_meas_parts = []
        fit_true_parts = []
        rng = np.random.default_rng(42)
        for pdir, pres, T_eb in zip(pose_dirs, poses, T_eb_opt_list):
            zm, zt = _extract_board_depth_pairs(pdir, pres, tag, T_eb)
            per_pose_meas.append(zm)
            per_pose_true.append(zt)
            idx = rng.choice(len(zm), size=min(2000, len(zm)), replace=False)
            fit_meas_parts.append(zm[idx])
            fit_true_parts.append(zt[idx])

        fit_meas = np.concatenate(fit_meas_parts)
        fit_true = np.concatenate(fit_true_parts)
        c_full = _fit_disparity_shift(fit_meas, fit_true)
        a_full, b_full = _fit_linear_depth(fit_meas, fit_true)
        bias_const = float(np.median([np.median(zm - zt) for zm, zt in zip(per_pose_meas, per_pose_true)]))
        meta = _read_json(pose_dirs[0] / f"{poses[0]['pose']}_{tag}_meta.json")
        fx_depth = float(meta["camera_param"]["depth_intrinsic"]["fx"])

        extrapolation = []
        for z_meas in (250, 300, 375, 430, 490, 600):
            z_shift = 1.0 / (1.0 / z_meas + c_full)
            z_linear = a_full * z_meas + b_full
            extrapolation.append(
                {
                    "z_meas_mm": z_meas,
                    "disparity_shift_1param": z_shift,
                    "linear_2param": z_linear,
                    "disparity_shift_minus_linear_mm": z_shift - z_linear,
                }
            )

        loocv = []
        for i in range(n_poses):
            tr_m = np.concatenate([fit_meas_parts[j] for j in range(n_poses) if j != i])
            tr_t = np.concatenate([fit_true_parts[j] for j in range(n_poses) if j != i])
            c_i = _fit_disparity_shift(tr_m, tr_t)
            err_shift = float(np.median(1.0 / (1.0 / per_pose_meas[i] + c_i) - per_pose_true[i]))
            a_i, b_i = _fit_linear_depth(tr_m, tr_t)
            err_lin = float(np.median((a_i * per_pose_meas[i] + b_i) - per_pose_true[i]))
            bias_i = float(np.median([np.median(per_pose_meas[j] - per_pose_true[j]) for j in range(n_poses) if j != i]))
            err_const = float(np.median((per_pose_meas[i] - bias_i) - per_pose_true[i]))
            loocv.append(
                {
                    "pose": poses[i]["pose"],
                    "kind": poses[i]["kind"],
                    "z_range_mm": [float(np.min(per_pose_true[i])), float(np.max(per_pose_true[i]))],
                    "raw_median_err_mm": float(np.median(per_pose_meas[i] - per_pose_true[i])),
                    "loocv_disparity_shift_err_mm": err_shift,
                    "loocv_linear_err_mm": err_lin,
                    "loocv_const_err_mm": err_const,
                }
            )
        depth_calib[tag] = {
            "recommended_model": "disparity_shift_1param",
            "formula": "z_true_mm = 1.0 / (1.0 / z_meas_mm + disparity_shift_c_inv_mm)",
            "disparity_shift_c_inv_mm": c_full,
            "equivalent_disparity_offset_px": c_full * fx_depth * DEPTH_BASELINE_MM,
            "loocv_max_abs_disparity_shift_mm": max(abs(item["loocv_disparity_shift_err_mm"]) for item in loocv),
            "extrapolation_check_mm": extrapolation,
            "linear_a": a_full,
            "linear_b_mm": b_full,
            "constant_bias_mm": bias_const,
            "z_span_mm": [
                float(min(np.min(zt) for zt in per_pose_true)),
                float(max(np.max(zt) for zt in per_pose_true)),
            ],
            "loocv_max_abs_linear_mm": float(max(abs(item["loocv_linear_err_mm"]) for item in loocv)),
            "loocv_max_abs_const_mm": float(max(abs(item["loocv_const_err_mm"]) for item in loocv)),
            "per_pose": loocv,
        }

    # Independent Scheme A evaluation on pt_01, pt_02, pt_03 when solving the original session.
    scheme_a_eval: list[dict[str, Any]] = []
    if out_dir.resolve() == HIGHPREC_DIR.resolve() and SCHEME_A_DIR.exists():
        from gemini305_extrinsics_verify import localize_cube_gemini

        pt_dirs = sorted([p for p in SCHEME_A_DIR.iterdir() if p.is_dir() and p.name.startswith("pt_") and (p / "result.json").exists()])
        for pt_dir in pt_dirs:
            pt_name = pt_dir.name
            pt_res = _read_json(pt_dir / "result.json")
            w_ctr = np.array(pt_res["wrist"]["wrist_center_base_mm"], dtype=np.float64)
            for tag in ("1280x800", "848x530"):
                if tag not in pt_res["gemini"]:
                    continue
                rgb = cv2.imread(str(pt_dir / f"{pt_name}_{tag}_rgb.png"))
                meta = _read_json(pt_dir / f"{pt_name}_{tag}_meta.json")
                with np.load(pt_dir / f"{pt_name}_{tag}_depth_frames.npz", allow_pickle=False) as archive:
                    raw = archive["depth_uint16"]

                old_bias_3d = pt_res["gemini"][tag]["modes"]["bias_corrected"]["residual_3d_mm"]

                # Re-run both depth models with the raw and table-anchored BA transforms.
                scale = float(meta["depth_scale_mm"])
                dc = depth_calib[tag]
                raw_linear = np.clip(
                    np.rint((dc["linear_a"] * (raw.astype(np.float64) * scale) + dc["linear_b_mm"]) / scale),
                    0,
                    65535,
                ).astype(np.uint16)
                raw_linear[raw == 0] = 0
                raw_shift = _apply_disparity_shift_raw(raw, scale, dc["disparity_shift_c_inv_mm"])
                row: dict[str, Any] = {"case": pt_name, "profile": tag, "old_bias_3d_mm": float(old_bias_3d)}
                for model, raw_corr in (("disparity_shift", raw_shift), ("linear", raw_linear)):
                    model_outputs = []
                    for transform in (T_base_ext_raw, T_base_ext_anchored):
                        localized = localize_cube_gemini(
                            rgb,
                            raw_corr,
                            scale,
                            meta,
                            transform,
                            n_table_rgb,
                            d_table_rgb,
                            cfg["geometry"]["workspace_xy_mm"],
                            table_z,
                            wrist_center_base_mm=w_ctr.tolist(),
                        )
                        del localized["overlay"]
                        model_outputs.append(localized)
                    gem_raw_out, gem_anch_out = model_outputs
                    raw_metrics = gem_raw_out["modes"]["raw"]
                    anchored_metrics = gem_anch_out["modes"]["raw"]
                    row[f"new_raw_{model}_3d_mm"] = raw_metrics["residual_3d_mm"]
                    row[f"new_anchored_{model}_3d_mm"] = anchored_metrics["residual_3d_mm"]
                    row[f"new_anchored_{model}_xy_mm"] = anchored_metrics["residual_xy_mm"]
                    row[f"new_anchored_{model}_dxyz_mm"] = anchored_metrics["residual_xyz_mm"]
                    if model == "linear":
                        row["new_raw_linear_dxyz_mm"] = raw_metrics["residual_xyz_mm"]
                        row["h_above_rgb_table_mm"] = gem_anch_out["h_above_table_mm"]
                    else:
                        row["h_above_rgb_table_disparity_shift_mm"] = gem_anch_out["h_above_table_mm"]
                scheme_a_eval.append(row)

    result = {
        "poses_count": n_poses,
        "flat_poses_count": len(flat_indices),
        "tilted_poses_count": n_poses - len(flat_indices),
        "pattern_size": list(PATTERN_SIZE),
        "square_mm": SQUARE_MM,
        "board_thickness_mm": BOARD_THICKNESS_MM,
        "consistency": {
            "translation_std_axis_mm": t_std_axis.tolist(),
            "translation_std_norm_mm": t_std_norm,
            "rotation_rms_deg": rot_rms_deg,
            "bundle_wrist_rmse_px": ba_wrist_rmse,
            "bundle_gemini_1280_rmse_px": ba_gem1280_rmse,
        },
        "T_ext_wrist": T_ew_opt.tolist(),
        "T_base_ext_raw": T_base_ext_raw.tolist(),
        "T_base_ext_table_anchored": T_base_ext_anchored.tolist(),
        "table_anchor": {
            "configured_table_z_mm": table_z,
            "flat_board_z_in_base_mm": board_z_base_flat,
            "flat_board_z_mean_mm": board_z_mean,
            "expected_board_z_mm": expected_board_z,
            "dz_anchor_mm": dz_anchor,
            "rgb_bare_table_normal_cam": n_table_rgb.tolist(),
            "rgb_bare_table_offset_mm": d_table_rgb,
        },
        "depth_calibration": depth_calib,
        "scheme_a_cross_eval": scheme_a_eval,
    }
    _write_json(out_dir / "highprec_calib_result.json", result)

    if export_final is not None:
        final_calib = {
            "generated_at": datetime.now().astimezone().isoformat(),
            "session_id": out_dir.parent.name,
            "T_base_ext": T_base_ext_anchored.tolist(),
            "T_base_ext_stage1": T_base_ext_anchored.tolist(),
            "T_ext_wrist": T_ew_opt.tolist(),
            "tcp_anchor": {
                "applied": False,
                "reason": "6-pose joint BA + chessboard thickness table anchoring locked directly without gripper clasp bias.",
            },
            "depth_calibration": depth_calib,
            "bare_table_plane_rgb_cam": {
                "normal": n_table_rgb.tolist(),
                "offset_mm": d_table_rgb,
            },
            "workspace_xy_mm": cfg["geometry"]["workspace_xy_mm"],
            "table_z_mm": table_z,
        }
        _write_json(export_final, final_calib)

    lines = [
        "# Stage 1 高精度联合标定报告",
        "",
        f"- 有效姿态数：`{n_poses}`（平放 `{len(flat_indices)}` + 斜放 `{n_poses - len(flat_indices)}`），方格 `{SQUARE_MM:.2f} mm`，板厚 `{BOARD_THICKNESS_MM:.2f} mm`",
        f"- 逐摆位外参一致性：平移 std `{t_std_norm:.2f} mm`，旋转 RMS `{rot_rms_deg:.3f}°`",
        f"- 联合 BA 重投影 RMSE：腕部 `{ba_wrist_rmse:.3f} px`，Gemini `1280×800` `{ba_gem1280_rmse:.3f} px`",
        f"- 桌面板厚锚定：平放板面均值 `Z = {board_z_mean:+.2f} mm`（目标 `{expected_board_z:+.2f} mm`），Z 补偿 `{dz_anchor:+.2f} mm`",
        "",
        "## 推荐深度校正：1 参数视差零点模型",
        "",
        "按档位使用 $z_{\\text{true}} = \\frac{1}{1/z_{\\text{meas}} + c}$。等效视差偏移为 $c \\cdot f_{x,\\text{depth}} \\cdot 18.0$。",
        "LOOCV 取每个留出姿态的像素残差中位数，再取六姿态中最大的绝对值。",
        "",
        "| 档位 | c (mm⁻¹) | 等效视差偏移 (px) | 覆盖深度范围 (mm) | 视差 LOOCV (mm) | 线性 LOOCV (mm) | 常数偏置 LOOCV (mm) |",
        "| --- | ---: | ---: | --- | ---: | ---: | ---: |",
    ]
    for tag in ("1280x800", "848x530"):
        dc = depth_calib[tag]
        lines.append(
            f"| {tag} | {dc['disparity_shift_c_inv_mm']:.8e} | {dc['equivalent_disparity_offset_px']:.3f} | "
            f"{dc['z_span_mm'][0]:.1f}–{dc['z_span_mm'][1]:.1f} | {dc['loocv_max_abs_disparity_shift_mm']:.3f} | "
            f"{dc['loocv_max_abs_linear_mm']:.3f} | {dc['loocv_max_abs_const_mm']:.3f} |"
        )
    lines.extend([
        "",
        "### 250–300 mm 悬停距离的外推对比",
        "",
        "| 档位 | 输入深度 (mm) | 视差模型输出 (mm) | 线性模型输出 (mm) | 视差 − 线性 (mm) |",
        "| --- | ---: | ---: | ---: | ---: |",
    ])
    for tag, dc in depth_calib.items():
        for row in dc["extrapolation_check_mm"][:2]:
            lines.append(
                f"| {tag} | {row['z_meas_mm']} | {row['disparity_shift_1param']:.2f} | "
                f"{row['linear_2param']:.2f} | {row['disparity_shift_minus_linear_mm']:+.2f} |"
            )
    if scheme_a_eval:
        lines.extend(
            [
                "",
                "## 对独立三点（`pt_01/02/03`）的新旧精度对比",
                "",
                "| 点位 | 档位 | 视差未锚定 3D (mm) | 视差锚定 3D (XY / Z) mm | 视差相对桌高 (mm) | 线性未锚定 3D (mm) | 线性锚定 3D (XY / Z) mm | 线性相对桌高 (mm) | 旧常数偏置 3D (mm) |",
                "| --- | --- | ---: | --- | ---: | ---: | --- | ---: | ---: |",
            ]
        )
        for row in scheme_a_eval:
            dz_shift = row["new_anchored_disparity_shift_dxyz_mm"][2]
            dz_linear = row["new_anchored_linear_dxyz_mm"][2]
            lines.append(
                f"| {row['case']} | {row['profile']} | {row['new_raw_disparity_shift_3d_mm']:.2f} | "
                f"{row['new_anchored_disparity_shift_3d_mm']:.2f} "
                f"({row['new_anchored_disparity_shift_xy_mm']:.2f} / {dz_shift:+.2f}) | "
                f"{row['h_above_rgb_table_disparity_shift_mm']:.2f} | "
                f"{row['new_raw_linear_3d_mm']:.2f} | "
                f"{row['new_anchored_linear_3d_mm']:.2f} ({row['new_anchored_linear_xy_mm']:.2f} / {dz_linear:+.2f}) | "
                f"{row['h_above_rgb_table_mm']:.2f} | {row['old_bias_3d_mm']:.2f} |"
            )
    (out_dir / "highprec_calib_report.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--capture", metavar="POSE_NAME", help="Capture one chessboard pose (e.g. pose_01)")
    group.add_argument("--solve", action="store_true", help="Solve bundle adjustment & disparity-shift depth calibration")
    parser.add_argument("--kind", choices=("flat", "tilted"), default="flat", help="Pose type for --capture")
    parser.add_argument("--overwrite", action="store_true", help="Overwrite existing pose directory")
    parser.add_argument("--sdk-path", help="Optional path containing pyorbbecsdk")
    parser.add_argument("--out-dir", type=Path, default=HIGHPREC_DIR, help="Output directory for pose captures and solved files")
    parser.add_argument("--export-final", type=Path, help="Optional path to export final_gemini305_calibration.json during --solve")
    args = parser.parse_args()

    if args.capture:
        run_capture(args.capture, args.kind, args.overwrite, args.sdk_path, out_dir=args.out_dir)
    elif args.solve:
        run_solve(out_dir=args.out_dir, export_final=args.export_final)


if __name__ == "__main__":
    main()
