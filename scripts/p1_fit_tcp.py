"""P1-2 离线闭爪 TCP（roll-sweep）与张爪入爪偏置（open-gap）标定求解器。

严格只读生产配置文件，所有结果仅输出至 <session_dir>/fit_result/（或 --out-dir）：
  - tcp_calibration_result.json
  - tcp_calibration_report.md
  - tcp_reprojection_grid.png
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import json
import math
from pathlib import Path
import sys
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.perception.cube_model_rgbd import (
    CubePoseEstimate,
    detect_held_blue_cube_rgbd,
    draw_cube_wireframe,
    fit_cube_pose_rgbd,
    fuse_static_cube_poses,
)
from task2_visual_servoing.perception.gemini305_rgbd import build_workspace_roi_mask

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "task2_visual_servoing/config/task2.json"
ROI_TOP_MM = 290.0
DEFAULT_MIN_CONFIDENCE = 0.35
DEFAULT_MAX_FRAME_STD_MM = 3.0
DEFAULT_SLIP_THRESHOLD_MM = 3.0
DEFAULT_FIXED_FINGER_MARGIN_MM = 3.5


@dataclass
class PoseObservation:
    """单个 roll-sweep 姿态的多帧稳健聚合观测。"""

    pose_idx: int
    pose_name: str
    file_name: str
    q_actual_deg: np.ndarray
    T_base_tool: np.ndarray
    p_top_base_mm: np.ndarray
    p_center_base_mm: np.ndarray
    p_grasp_base_mm: np.ndarray
    p_center_tool_mm: np.ndarray
    p_grasp_tool_mm: np.ndarray
    R_base_cube: np.ndarray
    yaw_deg: float
    cube_tilt_in_tool_deg: float
    confidence_median: float
    iou_median: float
    edge_rmse_px_median: float
    valid_frames: int
    accepted_frames: int
    total_frames: int
    frame_std_mm: float
    rgb_path: Path | None = None
    accepted: bool = True
    reject_reason: str = ""


def _save_json(path: Path, data: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(
        json.dumps(data, default=lambda v: v.tolist(), allow_nan=False, indent=2) + "\n",
        encoding="utf-8",
    )
    tmp.replace(path)


def _spearman_rank_corr(x: np.ndarray, y: np.ndarray) -> float:
    """无额外依赖的 Spearman 秩相关系数，用于检测单调滑移漂移。"""
    if len(x) < 3 or np.allclose(y, y[0]):
        return 0.0

    def ranks(arr: np.ndarray) -> np.ndarray:
        order = np.argsort(arr, kind="mergesort")
        r = np.empty_like(order, dtype=float)
        r[order] = np.arange(len(arr), dtype=float)
        return r

    rx, ry = ranks(np.asarray(x, dtype=float)), ranks(np.asarray(y, dtype=float))
    rx -= rx.mean()
    ry -= ry.mean()
    denom = float(np.linalg.norm(rx) * np.linalg.norm(ry))
    if denom < 1e-12:
        return 0.0
    return float(np.dot(rx, ry) / denom)


def _estimate_from_dict(doc: dict | None) -> CubePoseEstimate | None:
    if doc is None:
        return None
    rot = doc.get("rotation_base_cube")
    return CubePoseEstimate(
        center_xyz_base_mm=np.asarray(doc["center_xyz_base_mm"], dtype=float),
        yaw_deg=float(doc["yaw_deg"]),
        iou=float(doc.get("iou", 0.8)),
        edge_rmse_px=float(doc.get("edge_rmse_px", 1.0)),
        confidence=float(doc["confidence"]),
        timestamp_s=doc.get("timestamp_s"),
        visible_edge_fraction=float(doc.get("visible_edge_fraction", 1.0)),
        rotation_base_cube=None if rot is None else np.asarray(rot, dtype=float),
        measured_top_z_mm=doc.get("measured_top_z_mm"),
        surface_residual_median_mm=doc.get("surface_residual_median_mm"),
        tilt_measured=bool(doc.get("tilt_measured", False)),
    )


def _camera_from_manifest(manifest: dict, cfg: dict) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    T_base_ext = np.asarray(
        manifest.get("T_base_ext", cfg["gemini305"]["calibration"]["T_base_ext"]),
        dtype=float,
    )
    rgb_model = cfg["gemini305"]["offline_camera_models"]["1280x800"]
    K = np.asarray(manifest.get("K", rgb_model["K"]), dtype=float)
    dist = np.asarray(manifest.get("dist", rgb_model["dist"]), dtype=float)
    table_z = float(cfg["geometry"]["table_z_mm"])
    roi = build_workspace_roi_mask(
        (800, 1280),
        K,
        dist,
        T_base_ext,
        cfg["geometry"]["workspace_xy_mm"],
        z_levels_mm=(table_z, ROI_TOP_MM),
    )
    return T_base_ext, K, dist, roi


def _load_pose_frames(session_dir: Path, pose_doc: dict) -> list[tuple[np.ndarray, np.ndarray, np.ndarray]]:
    """读取单姿态所有已保存的 RGB 与校正深度帧及对应电机角，若无图像文件则返回空列表。"""
    q_default = np.asarray(pose_doc["q_actual_deg"], dtype=float)
    q_list = pose_doc.get("q_frames_deg")
    depth_file = pose_doc.get("depth_file")
    frame_rgb_files = pose_doc.get("frame_rgb_files") or []
    rgb_file = pose_doc.get("rgb_file")

    if depth_file is None or not (session_dir / depth_file).exists():
        return []

    depth_path = session_dir / depth_file
    with np.load(depth_path, allow_pickle=False) as data:
        if "depth_frames_mm" in data and frame_rgb_files:
            depths = data["depth_frames_mm"].astype(np.float32)
            out = []
            for idx, rel in enumerate(frame_rgb_files):
                img_path = session_dir / rel
                if not img_path.exists() or idx >= len(depths):
                    continue
                rgb = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
                if rgb is None:
                    continue
                q_f = np.asarray(q_list[idx], dtype=float) if q_list and idx < len(q_list) else q_default
                out.append((rgb, depths[idx], q_f))
            if out:
                return out
        if "depth_mm" in data and rgb_file and (session_dir / rgb_file).exists():
            rgb = cv2.imread(str(session_dir / rgb_file), cv2.IMREAD_COLOR)
            if rgb is not None:
                return [(rgb, data["depth_mm"].astype(np.float32), q_default)]
    return []


def _aggregate_pose_estimates(
    pose_doc: dict,
    kin: SO101Kinematics,
    frame_pairs: list[tuple[np.ndarray, CubePoseEstimate | None]],
    *,
    cube_edge_mm: float,
    grasp_depth_mm: float,
    min_confidence: float,
    max_frame_std_mm: float,
    rgb_path: Path | None,
) -> PoseObservation:
    pose_idx = int(pose_doc.get("pose_idx", 0))
    pose_name = str(pose_doc.get("pose_name", f"pose_{pose_idx:02d}"))
    file_name = str(pose_doc.get("file", f"pose_{pose_idx:02d}.json"))
    q_actual = np.asarray(pose_doc["q_actual_deg"], dtype=float)
    T_tool_pose = kin.forward_tool(q_actual)
    total_frames = len(frame_pairs)
    min_valid_frames = min(3, total_frames) if total_frames >= 3 else 1

    valid_records = []
    for q_f, est in frame_pairs:
        if est is None:
            continue
        if not np.isfinite(est.center_xyz_base_mm).all() or est.confidence < min_confidence or est.iou < 0.55:
            continue
        T_f = kin.forward_tool(q_f)
        R_f, t_f = T_f[:3, :3], T_f[:3, 3]
        R_cube = est.rotation_base_cube
        if R_cube is None or not np.isfinite(R_cube).all():
            R_cube = R_f @ np.diag([1.0, -1.0, -1.0])
        u_up = R_cube[:, 2] / max(1e-12, float(np.linalg.norm(R_cube[:, 2])))
        p_top_base = np.asarray(est.center_xyz_base_mm, dtype=float)
        # Task 1 几何中心 vs Task 2 抓取深度参考点（顶面下方 grasp_depth_mm = 18.0 mm）。
        p_center_base = p_top_base - 0.5 * cube_edge_mm * u_up
        p_grasp_base = p_top_base - grasp_depth_mm * u_up
        p_center_tool = R_f.T @ (p_center_base - t_f)
        p_grasp_tool = R_f.T @ (p_grasp_base - t_f)
        u_up_tool = R_f.T @ u_up
        tilt_in_tool = float(np.rad2deg(np.arccos(np.clip(-u_up_tool[2], -1.0, 1.0))))
        valid_records.append({
            "q": q_f,
            "est": est,
            "R_cube": R_cube,
            "p_top_base": p_top_base,
            "p_center_base": p_center_base,
            "p_grasp_base": p_grasp_base,
            "p_center_tool": p_center_tool,
            "p_grasp_tool": p_grasp_tool,
            "tilt_in_tool": tilt_in_tool,
        })

    if len(valid_records) < min_valid_frames:
        return PoseObservation(
            pose_idx=pose_idx,
            pose_name=pose_name,
            file_name=file_name,
            q_actual_deg=q_actual,
            T_base_tool=T_tool_pose,
            p_top_base_mm=np.full(3, np.nan),
            p_center_base_mm=np.full(3, np.nan),
            p_grasp_base_mm=np.full(3, np.nan),
            p_center_tool_mm=np.full(3, np.nan),
            p_grasp_tool_mm=np.full(3, np.nan),
            R_base_cube=T_tool_pose[:3, :3] @ np.diag([1.0, -1.0, -1.0]),
            yaw_deg=0.0,
            cube_tilt_in_tool_deg=float("nan"),
            confidence_median=0.0,
            iou_median=0.0,
            edge_rmse_px_median=float("nan"),
            valid_frames=len(valid_records),
            accepted_frames=0,
            total_frames=total_frames,
            frame_std_mm=float("inf"),
            rgb_path=rgb_path,
            accepted=False,
            reject_reason=f"too few valid frames ({len(valid_records)}/{total_frames} < {min_valid_frames})",
        )

    grasp_tool_pts = np.array([r["p_grasp_tool"] for r in valid_records], dtype=float)
    med_tool = np.median(grasp_tool_pts, axis=0)
    dists = np.linalg.norm(grasp_tool_pts - med_tool, axis=1)
    if len(valid_records) >= 4:
        mad = float(np.median(dists))
        gate = max(2.5, 3.5 * 1.4826 * mad)
        keep_mask = dists <= gate
        if int(keep_mask.sum()) >= min_valid_frames:
            valid_records = [r for r, k in zip(valid_records, keep_mask, strict=True) if k]
            grasp_tool_pts = grasp_tool_pts[keep_mask]

    med_grasp_tool = np.median(grasp_tool_pts, axis=0)
    frame_std_mm = float(np.sqrt(np.mean(np.sum((grasp_tool_pts - med_grasp_tool) ** 2, axis=1))))
    q_med = np.median([r["q"] for r in valid_records], axis=0)
    T_med = kin.forward_tool(q_med)
    R_med, t_med = T_med[:3, :3], T_med[:3, 3]
    p_center_tool = np.median([r["p_center_tool"] for r in valid_records], axis=0)
    p_grasp_tool = med_grasp_tool
    # 在同一中值姿态下映射回世界系，确保 (T_med, p_world) 与工具系中值完全一致。
    p_center_base = t_med + R_med @ p_center_tool
    p_grasp_base = t_med + R_med @ p_grasp_tool
    p_top_base = np.median([r["p_top_base"] for r in valid_records], axis=0)
    R_cube_mean = Rotation.from_matrix(np.stack([r["R_cube"] for r in valid_records])).mean().as_matrix()
    angles = np.deg2rad([4.0 * r["est"].yaw_deg for r in valid_records])
    yaw_med = float((np.rad2deg(np.arctan2(np.sin(angles).mean(), np.cos(angles).mean())) / 4.0) % 90.0)
    conf_med = float(np.median([r["est"].confidence for r in valid_records]))
    iou_med = float(np.median([r["est"].iou for r in valid_records]))
    rmse_med = float(np.median([r["est"].edge_rmse_px for r in valid_records]))
    tilt_med = float(np.median([r["tilt_in_tool"] for r in valid_records]))

    accepted = frame_std_mm <= max_frame_std_mm
    reject_reason = "" if accepted else f"high frame dispersion ({frame_std_mm:.2f} mm > {max_frame_std_mm:.2f} mm)"
    return PoseObservation(
        pose_idx=pose_idx,
        pose_name=pose_name,
        file_name=file_name,
        q_actual_deg=q_med,
        T_base_tool=T_med,
        p_top_base_mm=p_top_base,
        p_center_base_mm=p_center_base,
        p_grasp_base_mm=p_grasp_base,
        p_center_tool_mm=p_center_tool,
        p_grasp_tool_mm=p_grasp_tool,
        R_base_cube=R_cube_mean,
        yaw_deg=yaw_med,
        cube_tilt_in_tool_deg=tilt_med,
        confidence_median=conf_med,
        iou_median=iou_med,
        edge_rmse_px_median=rmse_med,
        valid_frames=len(valid_records),
        accepted_frames=len(valid_records),
        total_frames=total_frames,
        frame_std_mm=frame_std_mm,
        rgb_path=rgb_path,
        accepted=accepted,
        reject_reason=reject_reason,
    )


def extract_roll_sweep_observations(
    session_dir: Path,
    cfg: dict,
    kin: SO101Kinematics,
    *,
    min_confidence: float = DEFAULT_MIN_CONFIDENCE,
    max_frame_std_mm: float = DEFAULT_MAX_FRAME_STD_MM,
    use_live_estimates: bool = False,
) -> tuple[dict, list[PoseObservation]]:
    """读取 roll-sweep 会话并对每姿态每帧运行 detect_held_blue_cube_rgbd（带 FK 遮挡剔除）。"""
    manifest = json.loads((session_dir / "capture_manifest.json").read_text(encoding="utf-8"))
    T_base_ext, K, dist, roi = _camera_from_manifest(manifest, cfg)
    edge = float(manifest.get("cube_edge_mm", cfg["m22_stack"]["cube_edge_mm"]))
    grasp_depth = float(manifest.get("grasp_depth_mm", cfg["state_machine"]["grasp_depth_mm"]))
    blue_hsv = cfg["gemini305"]["blue_hsv"]
    erode_px = int(cfg["gemini305"]["erode_px"])
    workspace = cfg["geometry"]["workspace_xy_mm"]

    observations: list[PoseObservation] = []
    for item in manifest["poses"]:
        pose_path = session_dir / item["file"]
        pose_doc = json.loads(pose_path.read_text(encoding="utf-8"))
        rgb_rel = pose_doc.get("rgb_file")
        rgb_path = (session_dir / rgb_rel) if rgb_rel and (session_dir / rgb_rel).exists() else None

        loaded_frames = [] if use_live_estimates else _load_pose_frames(session_dir, pose_doc)
        frame_pairs: list[tuple[np.ndarray, CubePoseEstimate | None]] = []
        if loaded_frames:
            for rgb, depth, q_f in loaded_frames:
                est = detect_held_blue_cube_rgbd(
                    rgb,
                    depth,
                    K,
                    dist,
                    T_base_ext,
                    roi,
                    kin,
                    q_f,
                    blue_hsv,
                    cube_edge_mm=edge,
                    grasp_depth_mm=grasp_depth,
                    max_visual_offset_mm=25.0,
                    estimate_tilt=True,
                    workspace_xy_mm=workspace,
                    erode_px=erode_px,
                )
                frame_pairs.append((q_f, est))
        else:
            q_default = np.asarray(pose_doc["q_actual_deg"], dtype=float)
            q_list = pose_doc.get("q_frames_deg") or []
            raw_ests = pose_doc.get("live_cube_estimates") or []
            if not raw_ests and pose_doc.get("live_cube_median") is not None:
                raw_ests = [pose_doc["live_cube_median"]]
            for idx, doc in enumerate(raw_ests):
                q_f = np.asarray(q_list[idx], dtype=float) if idx < len(q_list) else q_default
                frame_pairs.append((q_f, _estimate_from_dict(doc)))

        obs = _aggregate_pose_estimates(
            pose_doc,
            kin,
            frame_pairs,
            cube_edge_mm=edge,
            grasp_depth_mm=grasp_depth,
            min_confidence=min_confidence,
            max_frame_std_mm=max_frame_std_mm,
            rgb_path=rgb_path,
        )
        observations.append(obs)
    return manifest, observations


def _solve_point_huber(
    transforms: list[np.ndarray],
    targets_world_mm: np.ndarray,
    *,
    f_scale: float = 1.5,
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """用 Huber 稳健最小二乘拟合 tool 系 3D 固定点 p_tool，使 R_i @ p_tool + t_i ≈ p_world_i。"""
    Rs = np.stack([T[:3, :3] for T in transforms], axis=0)
    ts = np.stack([T[:3, 3] for T in transforms], axis=0)
    # 闭式解析初值：各姿态工具系反投影中位数。
    local_pts = np.einsum("nji,nj->ni", Rs, targets_world_mm - ts)
    x0 = np.median(local_pts, axis=0)

    def residual(p_tool: np.ndarray) -> np.ndarray:
        pred = ts + np.einsum("nij,j->ni", Rs, p_tool)
        return (pred - targets_world_mm).ravel()

    res = least_squares(residual, x0, method="trf", loss="huber", f_scale=f_scale)
    if not res.success:
        raise RuntimeError(f"Huber TCP least squares failed: {res.message}")
    p_fit = res.x.astype(float)
    pred = ts + np.einsum("nij,j->ni", Rs, p_fit)
    err_world = targets_world_mm - pred
    err_tool = np.einsum("nji,nj->ni", Rs, err_world)
    # 计算参数标准差（mm）。
    dof = max(1, len(res.fun) - 3)
    sigma2 = float(res.fun @ res.fun) / dof
    cov = sigma2 * np.linalg.pinv(res.jac.T @ res.jac)
    sigma_mm = np.sqrt(np.maximum(0.0, np.diag(cov)))
    return p_fit, err_tool, sigma_mm


def detect_grasp_slip(
    per_pose_tool_pts: np.ndarray,
    fitted_tool_mm: np.ndarray,
    *,
    slip_threshold_mm: float = DEFAULT_SLIP_THRESHOLD_MM,
) -> dict:
    """检查刚性持物假设：最大残差、相邻姿态阶跃、前后半程位移及单调滑移漂移。"""
    pts = np.asarray(per_pose_tool_pts, dtype=float)
    fit = np.asarray(fitted_tool_mm, dtype=float)
    residuals = pts - fit
    norms = np.linalg.norm(residuals, axis=1)
    max_res = float(norms.max()) if len(norms) else 0.0
    step_jumps = np.linalg.norm(np.diff(pts, axis=0), axis=1) if len(pts) >= 2 else np.zeros(0)
    max_step = float(step_jumps.max()) if len(step_jumps) else 0.0
    mid = max(1, len(pts) // 2)
    split_shift = (
        float(np.linalg.norm(np.median(pts[mid:], axis=0) - np.median(pts[:mid], axis=0)))
        if len(pts) >= 4 else 0.0
    )
    total_drift = float(np.linalg.norm(pts[-1] - pts[0])) if len(pts) >= 2 else 0.0

    idx = np.arange(len(pts), dtype=float)
    axis_rho: dict[str, float] = {}
    axis_trend_mm: dict[str, float] = {}
    monotonic_axes: list[str] = []
    for axis_i, axis_name in enumerate(("x", "y", "z")):
        vals = pts[:, axis_i]
        rho = _spearman_rank_corr(idx, vals)
        axis_rho[axis_name] = rho
        if len(pts) >= 2:
            slope = float(np.polyfit(idx, vals, 1)[0])
            trend = abs(slope * (len(pts) - 1))
        else:
            trend = 0.0
        axis_trend_mm[axis_name] = trend
        if len(pts) >= 4 and abs(rho) >= 0.85 and trend >= 2.0:
            monotonic_axes.append(f"{axis_name} (rho={rho:+.2f}, drift={trend:.2f} mm)")

    cum_disp = np.linalg.norm(pts - pts[0], axis=1) if len(pts) >= 1 else np.zeros(0)
    cum_rho = _spearman_rank_corr(idx, cum_disp)

    reasons: list[str] = []
    if max_res > slip_threshold_mm:
        worst_i = int(np.argmax(norms))
        reasons.append(f"max pose residual {max_res:.2f} mm > {slip_threshold_mm:.2f} mm (pose index {worst_i + 1})")
    if max_step > slip_threshold_mm:
        jump_i = int(np.argmax(step_jumps))
        reasons.append(
            f"pose-to-pose step jump {max_step:.2f} mm > {slip_threshold_mm:.2f} mm "
            f"(between pose {jump_i + 1} and {jump_i + 2})"
        )
    if split_shift > slip_threshold_mm:
        reasons.append(f"split-half median shift {split_shift:.2f} mm > {slip_threshold_mm:.2f} mm")
    if monotonic_axes:
        reasons.append("monotonic axis drift detected: " + "; ".join(monotonic_axes))
    elif len(pts) >= 4 and cum_rho >= 0.85 and total_drift >= 2.0:
        reasons.append(f"monotonic cumulative displacement drift (rho={cum_rho:+.2f}, total={total_drift:.2f} mm)")

    return {
        "slip_detected": bool(reasons),
        "threshold_mm": float(slip_threshold_mm),
        "reasons": reasons,
        "max_residual_mm": max_res,
        "max_step_jump_mm": max_step,
        "split_half_shift_mm": split_shift,
        "total_drift_mm": total_drift,
        "cumulative_displacement_spearman_rho": cum_rho,
        "axis_spearman_rho": axis_rho,
        "axis_linear_trend_mm": axis_trend_mm,
        "per_pose_residual_tool_mm": residuals.tolist(),
        "per_pose_residual_norm_mm": norms.tolist(),
    }


def fit_roll_sweep(
    observations: list[PoseObservation],
    cfg: dict,
    *,
    slip_threshold_mm: float = DEFAULT_SLIP_THRESHOLD_MM,
) -> dict:
    """拟合闭爪 tcp_offset_mm 与立方体几何中心，并执行留一交叉验证和滑移检查。"""
    accepted = [obs for obs in observations if obs.accepted]
    if len(accepted) < 3:
        raise ValueError(f"Need at least 3 accepted roll-sweep poses for TCP fitting + LOOCV, got {len(accepted)}")

    transforms = [obs.T_base_tool for obs in accepted]
    grasp_world = np.stack([obs.p_grasp_base_mm for obs in accepted], axis=0)
    center_world = np.stack([obs.p_center_base_mm for obs in accepted], axis=0)

    tcp_fit, err_tool_tcp, sigma_tcp = _solve_point_huber(transforms, grasp_world)
    center_fit, err_tool_center, sigma_center = _solve_point_huber(transforms, center_world)

    # 留一法交叉验证（LOOCV 3D mm 误差）。
    loocv_tcp_mm: list[float] = []
    loocv_center_mm: list[float] = []
    for k in range(len(accepted)):
        sub_T = [T for i, T in enumerate(transforms) if i != k]
        sub_g = np.delete(grasp_world, k, axis=0)
        sub_c = np.delete(center_world, k, axis=0)
        p_g_fold, _, _ = _solve_point_huber(sub_T, sub_g)
        p_c_fold, _, _ = _solve_point_huber(sub_T, sub_c)
        T_k = transforms[k]
        pred_g = T_k[:3, 3] + T_k[:3, :3] @ p_g_fold
        pred_c = T_k[:3, 3] + T_k[:3, :3] @ p_c_fold
        loocv_tcp_mm.append(float(np.linalg.norm(pred_g - grasp_world[k])))
        loocv_center_mm.append(float(np.linalg.norm(pred_c - center_world[k])))

    loocv_arr = np.asarray(loocv_tcp_mm, dtype=float)
    train_norms = np.linalg.norm(err_tool_tcp, axis=1)
    per_pose_tool = np.stack([obs.p_grasp_tool_mm for obs in accepted], axis=0)
    slip_check = detect_grasp_slip(per_pose_tool, tcp_fit, slip_threshold_mm=slip_threshold_mm)

    old_tcp = np.asarray(cfg["geometry"]["tcp_offset_mm"], dtype=float)
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    grasp_depth = float(cfg["state_machine"]["grasp_depth_mm"])
    tilt_med = float(np.median([obs.cube_tilt_in_tool_deg for obs in accepted]))

    per_pose_report = []
    loocv_map = {obs.pose_idx: err for obs, err in zip(accepted, loocv_tcp_mm, strict=True)}
    res_map = {obs.pose_idx: (err_vec, float(np.linalg.norm(err_vec)))
               for obs, err_vec in zip(accepted, err_tool_tcp, strict=True)}
    for obs in observations:
        err_vec, err_norm = res_map.get(obs.pose_idx, (None, None))
        per_pose_report.append({
            "pose_idx": obs.pose_idx,
            "pose_name": obs.pose_name,
            "file": obs.file_name,
            "accepted": obs.accepted,
            "reject_reason": obs.reject_reason,
            "wrist_roll_deg": float(obs.q_actual_deg[4]),
            "valid_frames": obs.valid_frames,
            "total_frames": obs.total_frames,
            "frame_std_mm": None if not math.isfinite(obs.frame_std_mm) else float(obs.frame_std_mm),
            "confidence_median": float(obs.confidence_median),
            "iou_median": float(obs.iou_median),
            "edge_rmse_px_median": (
                None if not math.isfinite(obs.edge_rmse_px_median) else float(obs.edge_rmse_px_median)
            ),
            "cube_tilt_in_tool_deg": (
                None if not math.isfinite(obs.cube_tilt_in_tool_deg) else float(obs.cube_tilt_in_tool_deg)
            ),
            "p_grasp_tool_mm": None if not obs.accepted else obs.p_grasp_tool_mm.tolist(),
            "p_cube_center_tool_mm": None if not obs.accepted else obs.p_center_tool_mm.tolist(),
            "residual_tool_mm": None if err_vec is None else err_vec.tolist(),
            "residual_3d_mm": err_norm,
            "loocv_3d_mm": loocv_map.get(obs.pose_idx),
        })

    return {
        "n_total_poses": len(observations),
        "n_accepted_poses": len(accepted),
        "cube_edge_mm": edge,
        "grasp_depth_mm": grasp_depth,
        "tcp_z_convention": {
            "task2_tcp_offset_mm_definition": (
                f"Grasp reference point in tool frame at grasp_depth_mm={grasp_depth:g} mm below cube top face "
                f"(i.e. {edge - grasp_depth:g} mm above cube bottom face, matching pbvs_controller.py "
                f"nominal_bottom_offset_tool_mm=[0, 0, {edge - grasp_depth:g}] and m21_state_machine.py "
                f"final_z=top_z-{grasp_depth:g})."
            ),
            "task1_cube_center_definition": (
                f"Geometric center of {edge:g} mm cube in tool frame (p_top - {edge / 2.0:g} * u_up), "
                f"nominally +{edge / 2.0 - grasp_depth:g} mm along tool +Z relative to Task 2 tcp_offset_mm "
                "when grasped vertically."
            ),
            "center_minus_tcp_tool_mm": (center_fit - tcp_fit).tolist(),
            "median_cube_tilt_in_tool_deg": tilt_med,
        },
        "config_tcp_offset_mm": old_tcp.tolist(),
        "fitted_tcp_offset_mm": tcp_fit.tolist(),
        "delta_tcp_offset_mm": (tcp_fit - old_tcp).tolist(),
        "fitted_tcp_sigma_mm": sigma_tcp.tolist(),
        "fitted_cube_center_tool_mm": center_fit.tolist(),
        "fitted_cube_center_sigma_mm": sigma_center.tolist(),
        "train_3d_rmse_mm": float(np.sqrt(np.mean(train_norms ** 2))),
        "train_3d_max_mm": float(train_norms.max()),
        "loocv_3d_rmse_mm": float(np.sqrt(np.mean(loocv_arr ** 2))),
        "loocv_3d_mean_mm": float(loocv_arr.mean()),
        "loocv_3d_max_mm": float(loocv_arr.max()),
        "loocv_cube_center_rmse_mm": float(np.sqrt(np.mean(np.asarray(loocv_center_mm) ** 2))),
        "per_pose_loocv_mm": loocv_tcp_mm,
        "slip_check": slip_check,
        "per_pose": per_pose_report,
    }


def compute_open_gap_recommendation(
    cycle_shifts_tool_mm: list[np.ndarray],
    pre_close_shifts_tool_mm: list[np.ndarray | None],
    config_open_delta_mm: np.ndarray,
    *,
    fixed_finger_margin_mm: float = DEFAULT_FIXED_FINGER_MARGIN_MM,
    max_open_gap_mm: float = 12.0,
) -> dict:
    """根据 open-gap 实测闭合推块位移计算推荐的 open_tcp_offset_delta_mm。

    几何推导（tool 系，+X 指向固定指，单侧活动指沿 +X 闭合）：
    1. 入爪时将 open_tcp = tcp + delta_exp 对准静止蓝块中心，故蓝块初始位于 x_before = open_tcp_x。
    2. 若下探前固定指触碰蓝块，pre_dx < 0，触碰欠量 touch_deficit = max(0, -pre_dx)。
    3. 闭爪时活动指沿 +X 将蓝块推靠至固定指内面，松爪撤臂后无遮挡测得净推距：
         Δp_tool = R_base_tool^T @ (p_after - p_before) = [push_x, push_y, push_z]。
       因此闭爪后的真实中心相对旧 tcp 的 X 修正暗示值为 implied_tcp_x_correction = delta_exp_x + push_x。
    4. 配合标定后的 tcp_offset_mm，令期望固定指入爪净空为：
         g_rec = clip(0.5 * max(0, push_x) + margin + touch_deficit, margin, max_open_gap_mm)
       其中 margin = 3.5 mm（覆盖 ~1.4 mm FK + ~1.5 mm 视觉 + ~0.6 mm 伺服静差），
       则推荐 open_tcp_offset_delta_mm = [-g_rec, 0.0, 0.0]；同时报告纯最小净空极限 [-margin, 0, 0]。
    """
    if not cycle_shifts_tool_mm:
        raise ValueError("No valid open-gap cycles provided")
    shifts = np.stack([np.asarray(v, dtype=float) for v in cycle_shifts_tool_mm], axis=0)
    close_push_med = np.median(shifts, axis=0)
    close_push_std = np.std(shifts, axis=0) if len(shifts) > 1 else np.zeros(3)

    valid_pre = [np.asarray(v, dtype=float) for v in pre_close_shifts_tool_mm if v is not None]
    if valid_pre:
        pre_arr = np.stack(valid_pre, axis=0)
        pre_med = np.median(pre_arr, axis=0)
        pre_touch_mm = float(np.median(np.linalg.norm(pre_arr[:, :2], axis=1)))
        pre_dx = float(pre_med[0])
    else:
        pre_med = None
        pre_touch_mm = None
        pre_dx = 0.0

    push_x = float(close_push_med[0])
    push_y = float(close_push_med[1])
    fixed_touched = bool(pre_dx < -1.0)
    # 仅在确实检测到固定指碰块（pre_dx < -1.0 mm）时叠加触碰欠量，忽略亚毫米量测噪声。
    touch_deficit = float(-pre_dx) if fixed_touched else 0.0
    desired_gap = float(
        np.clip(
            0.5 * max(0.0, push_x) + float(fixed_finger_margin_mm) + touch_deficit,
            float(fixed_finger_margin_mm),
            float(max_open_gap_mm),
        )
    )
    recommended_delta = np.array([-desired_gap, 0.0, 0.0], dtype=float)
    minimal_delta = np.array([-float(fixed_finger_margin_mm), 0.0, 0.0], dtype=float)
    cfg_delta = np.asarray(config_open_delta_mm, dtype=float)
    implied_tcp_x_corr = float(cfg_delta[0] + push_x)

    warnings_list: list[str] = []
    if fixed_touched:
        warnings_list.append(
            f"Fixed finger nudged cube during pre-close descent (pre_dx={pre_dx:.2f} mm < -1.0 mm); "
            f"added {touch_deficit:.2f} mm entry clearance deficit."
        )
    if abs(push_y) > 1.5:
        warnings_list.append(
            f"Notable parasitic lateral push along tool Y ({push_y:+.2f} mm); inspect jaw alignment/pad wear."
        )
    if push_x < 0.0:
        warnings_list.append(
            f"Negative close_push_x ({push_x:+.2f} mm) — cube shifted opposite to closing axis; inspect grasp."
        )

    return {
        "n_cycles": len(shifts),
        "fixed_finger_margin_mm": float(fixed_finger_margin_mm),
        "config_open_tcp_offset_delta_mm": cfg_delta.tolist(),
        "pre_close_touch_mm": pre_touch_mm,
        "pre_close_shift_tool_mm": None if pre_med is None else pre_med.tolist(),
        "fixed_finger_touched_on_entry": fixed_touched,
        "close_push_tool_mm": close_push_med.tolist(),
        "close_push_std_tool_mm": close_push_std.tolist(),
        "parasitic_push_y_mm": push_y,
        "implied_tcp_x_correction_mm": implied_tcp_x_corr,
        "recommended_open_tcp_offset_delta_mm": recommended_delta.tolist(),
        "minimal_margin_open_tcp_offset_delta_mm": minimal_delta.tolist(),
        "formula": "open_tcp_offset_delta_x = -clip(0.5 * max(0, push_x) + margin + (-pre_dx if pre_dx < -1.0 else 0), margin, 12.0)",
        "warnings": warnings_list,
    }


def _remeasure_stage_if_frames_exist(
    open_gap_dir: Path,
    stage_info: dict | None,
    cfg: dict,
    T_base_ext: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    roi: np.ndarray,
) -> np.ndarray | None:
    if not stage_info:
        return None
    depth_file = stage_info.get("depth_file")
    frame_rgbs = stage_info.get("frame_rgb_files") or []
    if not depth_file or not (open_gap_dir / depth_file).exists():
        return None
    gem = cfg["gemini305"]
    geom = cfg["geometry"]
    edge = float(cfg["m22_stack"]["cube_edge_mm"])
    min_z = float(geom["table_z_mm"]) + 8.0
    ests: list[CubePoseEstimate] = []
    with np.load(open_gap_dir / depth_file, allow_pickle=False) as data:
        if "depth_frames_mm" in data and frame_rgbs:
            depths = data["depth_frames_mm"].astype(np.float32)
            for idx, rel in enumerate(frame_rgbs):
                img_path = open_gap_dir / rel
                if not img_path.exists() or idx >= len(depths):
                    continue
                rgb = cv2.imread(str(img_path), cv2.IMREAD_COLOR)
                if rgb is None:
                    continue
                est = fit_cube_pose_rgbd(
                    rgb, depths[idx], K, dist, T_base_ext, roi, gem["blue_hsv"],
                    workspace_xy_mm=geom["workspace_xy_mm"], min_z_mm=min_z,
                    erode_px=int(gem["erode_px"]), min_saturation=165, cube_edge_mm=edge,
                )
                if est is not None and est.confidence >= DEFAULT_MIN_CONFIDENCE:
                    ests.append(est)
    fused = fuse_static_cube_poses(ests)
    return None if fused is None else fused.center_xyz_base_mm


def fit_open_gap_session(
    open_gap_dir: Path,
    cfg: dict,
    kin: SO101Kinematics,
    *,
    fixed_finger_margin_mm: float = DEFAULT_FIXED_FINGER_MARGIN_MM,
    reprocess_raw_frames: bool = False,
) -> dict:
    """读取 open-gap 会话目录，汇总各轮次推块量并推荐 open_tcp_offset_delta_mm。"""
    manifest = json.loads((open_gap_dir / "capture_manifest.json").read_text(encoding="utf-8"))
    T_base_ext, K, dist, roi = _camera_from_manifest(manifest, cfg)
    config_delta = np.asarray(
        manifest.get("open_tcp_offset_delta_mm_config", cfg["gripper_ticks"]["open_tcp_offset_delta_mm"]),
        dtype=float,
    )

    cycle_shifts: list[np.ndarray] = []
    pre_shifts: list[np.ndarray | None] = []
    per_cycle: list[dict] = []

    for item in manifest["cycles"]:
        doc = json.loads((open_gap_dir / item["file"]).read_text(encoding="utf-8"))
        q_pre = np.asarray(doc["q_pre_close_deg"], dtype=float)
        R_tool = kin.forward_tool(q_pre)[:3, :3]

        p_before = np.asarray(doc["p_before"]["center_xyz_base_mm"], dtype=float)
        p_after = np.asarray(doc["p_after"]["center_xyz_base_mm"], dtype=float)
        if reprocess_raw_frames and "stages" in doc:
            refit_before = _remeasure_stage_if_frames_exist(
                open_gap_dir, doc["stages"].get("before"), cfg, T_base_ext, K, dist, roi
            )
            refit_after = _remeasure_stage_if_frames_exist(
                open_gap_dir, doc["stages"].get("post_open"), cfg, T_base_ext, K, dist, roi
            )
            if refit_before is not None:
                p_before = refit_before
            if refit_after is not None:
                p_after = refit_after

        delta_world = p_after - p_before
        delta_tool = R_tool.T @ delta_world
        cycle_shifts.append(delta_tool)

        p_pre_doc = doc.get("p_pre_close")
        if p_pre_doc is not None and p_pre_doc.get("center_xyz_base_mm") is not None:
            p_pre = np.asarray(p_pre_doc["center_xyz_base_mm"], dtype=float)
            pre_tool = R_tool.T @ (p_pre - p_before)
        else:
            pre_tool = None
        pre_shifts.append(pre_tool)

        post_close_doc = doc.get("p_post_close")
        post_diff = None
        if post_close_doc is not None and post_close_doc.get("center_xyz_base_mm") is not None:
            post_diff = float(np.linalg.norm(np.asarray(post_close_doc["center_xyz_base_mm"], float) - p_after))

        per_cycle.append({
            "cycle_idx": int(doc["cycle_idx"]),
            "file": item["file"],
            "holding_ok": bool(doc.get("post_close_gripper", {}).get("held", True)),
            "shift_pre_tool_mm": None if pre_tool is None else pre_tool.tolist(),
            "delta_world_mm": delta_world.tolist(),
            "delta_tool_mm": delta_tool.tolist(),
            "post_close_vs_post_open_mm": post_diff,
        })

    summary = compute_open_gap_recommendation(
        cycle_shifts,
        pre_shifts,
        config_delta,
        fixed_finger_margin_mm=fixed_finger_margin_mm,
    )
    summary["session_dir"] = str(open_gap_dir)
    summary["per_cycle"] = per_cycle
    return summary


def render_reprojection_grid(
    out_path: Path,
    observations: list[PoseObservation],
    fit_result: dict,
    manifest: dict,
    cfg: dict,
) -> Path:
    """生成 2×4 诊断拼接图：黄色=旧 TCP 投影，绿色=新拟合 TCP 投影，青色=直接观测。"""
    T_base_ext, K, dist, _ = _camera_from_manifest(manifest, cfg)
    edge = float(fit_result["cube_edge_mm"])
    grasp_depth = float(fit_result["grasp_depth_mm"])
    old_tcp = np.asarray(fit_result["config_tcp_offset_mm"], dtype=float)
    new_tcp = np.asarray(fit_result["fitted_tcp_offset_mm"], dtype=float)
    per_pose_map = {p["pose_idx"]: p for p in fit_result["per_pose"]}
    slip_detected = bool(fit_result["slip_check"]["slip_detected"])

    tile_w, tile_h = 640, 400
    n_tiles = max(1, len(observations))
    cols = min(4, n_tiles)
    rows = int(math.ceil(n_tiles / cols))
    grid = np.full((rows * tile_h, cols * tile_w, 3), 24, dtype=np.uint8)

    for idx, obs in enumerate(observations):
        if obs.rgb_path is not None and obs.rgb_path.exists():
            canvas = cv2.imread(str(obs.rgb_path), cv2.IMREAD_COLOR)
            if canvas is None:
                canvas = np.full((800, 1280, 3), 30, dtype=np.uint8)
        else:
            canvas = np.full((800, 1280, 3), 30, dtype=np.uint8)

        T_tool = obs.T_base_tool
        R_tool, t_tool = T_tool[:3, :3], T_tool[:3, 3]
        R_cube = obs.R_base_cube
        u_up = R_cube[:, 2] / max(1e-12, float(np.linalg.norm(R_cube[:, 2])))

        old_top = t_tool + R_tool @ old_tcp + grasp_depth * u_up
        new_top = t_tool + R_tool @ new_tcp + grasp_depth * u_up
        old_est = CubePoseEstimate(old_top, obs.yaw_deg, 1.0, 0.0, 1.0, rotation_base_cube=R_cube)
        new_est = CubePoseEstimate(new_top, obs.yaw_deg, 1.0, 0.0, 1.0, rotation_base_cube=R_cube)
        draw_cube_wireframe(canvas, old_est, K, dist, T_base_ext, (0, 220, 255), edge_mm=edge)
        draw_cube_wireframe(canvas, new_est, K, dist, T_base_ext, (0, 255, 0), edge_mm=edge)
        if obs.accepted and np.isfinite(obs.p_top_base_mm).all():
            obs_est = CubePoseEstimate(obs.p_top_base_mm, obs.yaw_deg, obs.iou_median,
                                       obs.edge_rmse_px_median, obs.confidence_median,
                                       rotation_base_cube=R_cube)
            draw_cube_wireframe(canvas, obs_est, K, dist, T_base_ext, (255, 255, 0), edge_mm=edge)

        info = per_pose_map.get(obs.pose_idx, {})
        res_mm = info.get("residual_3d_mm")
        loocv_mm = info.get("loocv_3d_mm")
        line1 = f"pose_{obs.pose_idx:02d} {obs.pose_name}  F5={obs.q_actual_deg[4]:.1f}deg"
        if obs.accepted and res_mm is not None:
            line2 = f"err={res_mm:.2f}mm  loocv={loocv_mm:.2f}mm  conf={obs.confidence_median:.2f}"
            color = (0, 255, 180)
        else:
            line2 = f"EXCLUDED: {obs.reject_reason[:44]}"
            color = (60, 60, 255)
        cv2.putText(canvas, line1, (18, 38), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (240, 240, 240), 2)
        cv2.putText(canvas, line2, (18, 76), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        cv2.putText(canvas, "Yellow:old  Green:fit  Cyan:obs", (18, 775),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (200, 200, 200), 2)
        if not obs.accepted or (res_mm is not None and res_mm > fit_result["slip_check"]["threshold_mm"]):
            cv2.rectangle(canvas, (4, 4), (1275, 795), (0, 0, 255), 6)
        elif slip_detected:
            cv2.putText(canvas, "SLIP WARNING", (980, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 3)

        tile = cv2.resize(canvas, (tile_w, tile_h), interpolation=cv2.INTER_AREA)
        r_idx, c_idx = divmod(idx, cols)
        grid[r_idx * tile_h:(r_idx + 1) * tile_h, c_idx * tile_w:(c_idx + 1) * tile_w] = tile

    out_path.parent.mkdir(parents=True, exist_ok=True)
    if not cv2.imwrite(str(out_path), grid):
        raise OSError(f"Cannot write diagnostic grid {out_path}")
    return out_path


def format_report_md(result: dict) -> str:
    """生成易读的 Markdown 标定报告。"""
    rs = result["roll_sweep"]
    slip = rs["slip_check"]
    old_tcp = rs["config_tcp_offset_mm"]
    new_tcp = rs["fitted_tcp_offset_mm"]
    delta_tcp = rs["delta_tcp_offset_mm"]
    center_tool = rs["fitted_cube_center_tool_mm"]
    conv = rs["tcp_z_convention"]

    lines = [
        "# P1-2 闭爪 TCP 与张爪入爪偏置标定报告",
        "",
        f"- **roll-sweep 会话目录**: `{result['session_dir']}`",
        f"- **有效姿态数**: `{rs['n_accepted_poses']} / {rs['n_total_poses']}`",
        f"- **刚性夹持滑移检测**: {'**ALERT: 检测到滑移/超限残差**' if slip['slip_detected'] else 'PASS（无显著滑移）'}",
        "",
    ]
    if slip["slip_detected"]:
        lines.append("> [!WARNING]")
        for reason in slip["reasons"]:
            lines.append(f"> - {reason}")
        lines.append("")

    lines.extend([
        "## 1. TCP Z 坐标口径核对（Task 1 与 Task 2）",
        "",
        f"- **Task 2 `tcp_offset_mm` 口径**（`m21_state_machine.py` / `pbvs_controller.py` / `cube_model_rgbd.py`）：{conv['task2_tcp_offset_mm_definition']}",
        f"- **Task 1 立方体几何中心口径**（`config/local.json` 历史托举定义）：{conv['task1_cube_center_definition']}",
        f"- **实测差值 `p_cube_center_tool - tcp_offset_mm`**: `{[round(v, 3) for v in conv['center_minus_tcp_tool_mm']]}` mm（竖直抓取 40 mm 方块且 `grasp_depth_mm=18` 时标称 `[0, 0, +2.0]` mm；实测方块相对 tool Z 倾角中值 `{conv['median_cube_tilt_in_tool_deg']:.2f}°`）。",
        "",
        "## 2. 闭爪 `tcp_offset_mm` 拟合结果（Huber 稳健最小二乘）",
        "",
        "| 指标 | X (mm) | Y (mm) | Z (mm) |",
        "| --- | ---: | ---: | ---: |",
        f"| 原配置 `tcp_offset_mm` | {old_tcp[0]:.3f} | {old_tcp[1]:.3f} | {old_tcp[2]:.3f} |",
        f"| 新拟合 `tcp_offset_mm` (Task 2 口径) | **{new_tcp[0]:.3f}** | **{new_tcp[1]:.3f}** | **{new_tcp[2]:.3f}** |",
        f"| 变化量 Δ`tcp_offset_mm` | {delta_tcp[0]:+.3f} | {delta_tcp[1]:+.3f} | {delta_tcp[2]:+.3f} |",
        f"| 参数不确定度 σ | ±{rs['fitted_tcp_sigma_mm'][0]:.3f} | ±{rs['fitted_tcp_sigma_mm'][1]:.3f} | ±{rs['fitted_tcp_sigma_mm'][2]:.3f} |",
        f"| 拟合 40 mm 方块几何中心 `p_cube_center_tool` | {center_tool[0]:.3f} | {center_tool[1]:.3f} | {center_tool[2]:.3f} |",
        "",
        f"- **训练集 3D RMSE / Max**: `{rs['train_3d_rmse_mm']:.3f} mm` / `{rs['train_3d_max_mm']:.3f} mm`",
        f"- **留一交叉验证（LOOCV）3D RMSE / Mean / Max**: `{rs['loocv_3d_rmse_mm']:.3f} mm` / `{rs['loocv_3d_mean_mm']:.3f} mm` / `{rs['loocv_3d_max_mm']:.3f} mm`",
        f"- **滑移诊断指标**: max_res=`{slip['max_residual_mm']:.2f} mm`, max_step=`{slip['max_step_jump_mm']:.2f} mm`, split_half=`{slip['split_half_shift_mm']:.2f} mm`, total_drift=`{slip['total_drift_mm']:.2f} mm`",
        "",
        "### 逐姿态残差与 LOOCV",
        "",
        "| Pose | Name | F5 (°) | Frames | Frame Std (mm) | Conf | Residual 3D (mm) | LOOCV 3D (mm) | Status |",
        "| --- | --- | ---: | --- | ---: | ---: | ---: | ---: | --- |",
    ])
    for row in rs["per_pose"]:
        fstd = "-" if row["frame_std_mm"] is None else f"{row['frame_std_mm']:.2f}"
        res3 = "-" if row["residual_3d_mm"] is None else f"{row['residual_3d_mm']:.2f}"
        loo3 = "-" if row["loocv_3d_mm"] is None else f"{row['loocv_3d_mm']:.2f}"
        status = "OK" if row["accepted"] else f"EXCLUDED ({row['reject_reason']})"
        lines.append(
            f"| {row['pose_idx']:02d} | {row['pose_name']} | {row['wrist_roll_deg']:.1f} | "
            f"{row['valid_frames']}/{row['total_frames']} | {fstd} | {row['confidence_median']:.2f} | "
            f"{res3} | {loo3} | {status} |"
        )

    og = result.get("open_gap")
    if og is not None:
        push = og["close_push_tool_mm"]
        rec = og["recommended_open_tcp_offset_delta_mm"]
        pre_touch_str = "N/A" if og["pre_close_touch_mm"] is None else f"{og['pre_close_touch_mm']:.2f} mm"
        lines.extend([
            "",
            "## 3. 张爪入爪偏置 `open_tcp_offset_delta_mm` 标定（open-gap）",
            "",
            f"- **open-gap 会话目录**: `{og['session_dir']}`（共 `{og['n_cycles']}` 轮）",
            f"- **闭爪前固定指触碰位移 `pre_close_touch_mm`**: `{pre_touch_str}`"
            f"（触碰告警：`{og['fixed_finger_touched_on_entry']}`）",
            f"- **闭爪净推块位移 `close_push_tool_mm` [dx, dy, dz]**: "
            f"`[{push[0]:+.2f}, {push[1]:+.2f}, {push[2]:+.2f}] mm`",
            f"- **隐含闭爪 TCP X 修正量 (`delta_exp_x + push_x`)**: `{og['implied_tcp_x_correction_mm']:+.2f} mm`",
            f"- **固定指入爪安全余量**: `{og['fixed_finger_margin_mm']:.1f} mm`",
            f"- **推荐公式**: `{og['formula']}`",
            f"- **推荐 `open_tcp_offset_delta_mm`**: **`{[round(v, 3) for v in rec]}` mm**",
            f"- **最小推距下限（仅保留 3.5 mm 安全余量）**: `{[round(v, 3) for v in og['minimal_margin_open_tcp_offset_delta_mm']]}` mm",
        ])
        if result.get("cross_check_tcp_x_mm") is not None:
            lines.append(
                f"- **roll-sweep vs open-gap TCP X 交叉核对差**: `{result['cross_check_tcp_x_mm']:+.2f} mm`"
            )
        for warn in og.get("warnings", []):
            lines.append(f"- **注意**: {warn}")

    lines.extend([
        "",
        "## 4. 诊断图与落盘说明",
        "",
        f"- 诊断投影图：`{result['reprojection_grid_file']}`",
        "- 本脚本严格只读生产配置，未修改 `config/local.json` 或 `task2_visual_servoing/config/task2.json`。",
        "",
    ])
    return "\n".join(lines)


def run_fit_pipeline(
    session_dir: Path,
    cfg: dict,
    *,
    open_gap_dir: Path | None = None,
    out_dir: Path | None = None,
    min_confidence: float = DEFAULT_MIN_CONFIDENCE,
    max_frame_std_mm: float = DEFAULT_MAX_FRAME_STD_MM,
    slip_threshold_mm: float = DEFAULT_SLIP_THRESHOLD_MM,
    fixed_finger_margin_mm: float = DEFAULT_FIXED_FINGER_MARGIN_MM,
    use_live_estimates: bool = False,
    refine_prior_pass: bool = True,
) -> dict:
    """运行完整 P1-2 离线标定流水线并将 JSON、Markdown 报告与投影图写入 out_dir。"""
    kin = SO101Kinematics(cfg)
    manifest, observations = extract_roll_sweep_observations(
        session_dir,
        cfg,
        kin,
        min_confidence=min_confidence,
        max_frame_std_mm=max_frame_std_mm,
        use_live_estimates=use_live_estimates,
    )
    rs_fit = fit_roll_sweep(observations, cfg, slip_threshold_mm=slip_threshold_mm)

    # 若首轮拟合相对旧 TCP 偏离 > 2.0 mm 且存在原始图像帧，用新先验复跑一轮消除 _fit_patch 微弱先验拉偏。
    has_raw = any(obs.rgb_path is not None for obs in observations)
    if (refine_prior_pass and not use_live_estimates and has_raw
            and float(np.linalg.norm(rs_fit["delta_tcp_offset_mm"])) > 2.0):
        cfg_refined = json.loads(json.dumps(cfg))
        cfg_refined["geometry"]["tcp_offset_mm"] = rs_fit["fitted_tcp_offset_mm"]
        kin_refined = SO101Kinematics(cfg_refined)
        manifest, observations = extract_roll_sweep_observations(
            session_dir,
            cfg_refined,
            kin_refined,
            min_confidence=min_confidence,
            max_frame_std_mm=max_frame_std_mm,
            use_live_estimates=False,
        )
        rs_fit = fit_roll_sweep(observations, cfg, slip_threshold_mm=slip_threshold_mm)

    open_gap_res = None
    cross_check = None
    if open_gap_dir is not None:
        open_gap_res = fit_open_gap_session(
            open_gap_dir,
            cfg,
            kin,
            fixed_finger_margin_mm=fixed_finger_margin_mm,
        )
        cross_check = float(open_gap_res["implied_tcp_x_correction_mm"] - rs_fit["delta_tcp_offset_mm"][0])

    fit_out = (session_dir / "fit_result") if out_dir is None else out_dir
    fit_out.mkdir(parents=True, exist_ok=True)
    grid_path = render_reprojection_grid(
        fit_out / "tcp_reprojection_grid.png",
        observations,
        rs_fit,
        manifest,
        cfg,
    )

    result = {
        "session_dir": str(session_dir),
        "out_dir": str(fit_out),
        "reprojection_grid_file": grid_path.name,
        "roll_sweep": rs_fit,
        "open_gap": open_gap_res,
        "cross_check_tcp_x_mm": cross_check,
        "recommended_config_patch": {
            "geometry.tcp_offset_mm": [round(v, 3) for v in rs_fit["fitted_tcp_offset_mm"]],
            "gripper_ticks.open_tcp_offset_delta_mm": (
                None if open_gap_res is None
                else [round(v, 3) for v in open_gap_res["recommended_open_tcp_offset_delta_mm"]]
            ),
        },
    }
    _save_json(fit_out / "tcp_calibration_result.json", result)
    report_text = format_report_md(result)
    (fit_out / "tcp_calibration_report.md").write_text(report_text, encoding="utf-8")
    return result


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("session_dir", type=Path, help="roll-sweep 采集会话目录")
    p.add_argument("--open-gap-dir", type=Path, default=None, help="可选：open-gap 采集会话目录")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--out-dir", type=Path, default=None, help="结果输出目录（默认 <session_dir>/fit_result）")
    p.add_argument("--min-confidence", type=float, default=DEFAULT_MIN_CONFIDENCE)
    p.add_argument("--max-frame-std-mm", type=float, default=DEFAULT_MAX_FRAME_STD_MM)
    p.add_argument("--slip-threshold-mm", type=float, default=DEFAULT_SLIP_THRESHOLD_MM)
    p.add_argument("--fixed-finger-margin-mm", type=float, default=DEFAULT_FIXED_FINGER_MARGIN_MM)
    p.add_argument("--use-live-estimates", action="store_true",
                   help="直接读取采集期实时估计而非重跑每帧图像拟合（加速调试用）")
    return p


def main(argv: list[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    cfg = load_config(args.config)
    result = run_fit_pipeline(
        args.session_dir,
        cfg,
        open_gap_dir=args.open_gap_dir,
        out_dir=args.out_dir,
        min_confidence=args.min_confidence,
        max_frame_std_mm=args.max_frame_std_mm,
        slip_threshold_mm=args.slip_threshold_mm,
        fixed_finger_margin_mm=args.fixed_finger_margin_mm,
        use_live_estimates=args.use_live_estimates,
    )
    rs = result["roll_sweep"]
    print(f"Fitted tcp_offset_mm (Task 2): {np.round(rs['fitted_tcp_offset_mm'], 3).tolist()}")
    print(f"Fitted cube center (Task 1)  : {np.round(rs['fitted_cube_center_tool_mm'], 3).tolist()}")
    print(f"LOOCV 3D RMSE / Max          : {rs['loocv_3d_rmse_mm']:.3f} / {rs['loocv_3d_max_mm']:.3f} mm")
    print(f"Slip detected                : {rs['slip_check']['slip_detected']}")
    if result["open_gap"] is not None:
        og = result["open_gap"]
        print(f"Close push tool [dx,dy,dz]   : {np.round(og['close_push_tool_mm'], 2).tolist()} mm")
        print(f"Recommended open_tcp_delta   : {np.round(og['recommended_open_tcp_offset_delta_mm'], 3).tolist()} mm")
    print(f"Outputs written to           : {result['out_dir']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
