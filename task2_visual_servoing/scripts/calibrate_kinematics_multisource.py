"""Task 2 多源联合运动学精修、留出泛化验证与原子写回工具。

锁定已验证的零 FK 腕部手眼外参 `T_tool_cam`（`wrist_camera.json`）与封板外置相机外参
`T_base_ext`（`gemini305_calibration.json`），联合 3 组棋盘格（45 姿）、P1-1 ArUco（20 姿）
及跨工作区静止蓝块实录，统一精修：
- `geometry.base_mount_transform`（5DoF，固定 rz=0 防与 dq1 共线）
- `geometry.model_zero_deg`（含此前未标定的 F5 零位）
- `geometry.gravity_compliance_deg_per_nm`（F2/F3 重力柔度）
- `geometry.joint_axis_tilt_deg`（默认仅拟合肘腕 4 个非冗余面外倾角：J3_rx, J3_ry, J4_rx, J4_ry）

子命令：
1. `solve`：离线多源联合求解并保存 `solution.json`；
2. `verify`：执行 4 重独立验收（基础几何与 3D Z / 端到端全工作区实录与 Gate2/Gate3 / 时间与分区留出盲测 / 抓取净空）；
3. `apply`：校验验收通过且候选参数严格匹配后，先在临时文件通过 `load_config` 与 `SO101Kinematics` 校验，再备份并原子写回 Task 2 `task2.json`。

严禁修改 Task 1 配置文件（`config/`）或锁定外参文件（`wrist_camera.json`、`gemini305_calibration.json`）。
"""

from __future__ import annotations

import argparse
import copy
from datetime import datetime
import json
import os
from pathlib import Path
import shutil
import sys
import tempfile
from typing import Any

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from task2_visual_servoing.config.loader import CONFIG_DIR, load_config
from task2_visual_servoing.core.kinematics import (
    SO101Kinematics,
    _apply_joint_axis_tilts,
    _load_chain,
)
from task2_visual_servoing.perception.wrist_tracker import WristBlueTracker
from task2_visual_servoing.scripts.calibrate_wrist_handeye import (
    BoardSpec,
    GATE3_MAX_FIXED_NORMAL_MM,
    GATE3_MAX_FRAME_XY_ERR_MM,
    GATE3_MAX_XY_ERR_MM,
    GATE3_MIN_FIXED_NORMAL_MM,
    _build_exclude_mask,
    _resolve_default_history_runs,
    evaluate_gate2_zero_fk,
    evaluate_gate3_historical_runs,
    fit_wrist_cube_3d_self_contained,
)

REPO_ROOT = Path(__file__).resolve().parents[2]

DEFAULT_BOARD_SESSIONS = (
    "outputs/wrist-handeye-calib/session-20261221-214839",
    "outputs/wrist-handeye-calib/session-20261221-215350",
    "outputs/wrist-handeye-calib/low338-combined-20261222-162551",
)
DEFAULT_P1_ARUCO_DIR = "outputs/p1-kinematics-calib/session-20261218-222138"
DEFAULT_CUBE_RUN_PATTERNS = (
    "run-20261220-192113-*",
    "run-20261220-193347-*",
    "run-20261220-205521-*",
    "run-20261220-213912-*",
    "run-20261220-222217-*",
    "run-20261220-224245-*",
    "run-20261220-231131-*",
    "run-20261220-231319-*",
    "run-20261221-190042-*",
    "run-20261221-190153-*",
    "run-20261221-191214-*",
    "run-20261222-182140-*",
    "run-20261222-184122-*",
    "run-20261222-192911-*",
    "run-20261222-193706-*",
)
TEMPORAL_HOLDOUT_PREFIXES = (
    "run-20261222-182140-",
    "run-20261222-184122-",
    "run-20261222-192911-",
    "run-20261222-193706-",
)

TILT_MODES: dict[str, tuple[tuple[int, int], ...]] = {
    "none": (),
    "elbow_wrist": ((2, 0), (2, 1), (3, 0), (3, 1)),
    "nonredundant_6": ((1, 1), (2, 0), (2, 1), (3, 0), (3, 1), (4, 1)),
}

# 硬验收门限
VERIFY_MAX_P1_RMSE_PX = 3.5
VERIFY_MAX_LOW338_XY_MM = 1.0
VERIFY_MAX_HIGH_BOARD_XY_MM = 2.2
VERIFY_MAX_BOARD_ABS_DZ_MM = 1.0
VERIFY_MAX_CUBE_RUN_MED_MM = GATE3_MAX_XY_ERR_MM          # 2.2 mm
VERIFY_MAX_CUBE_FRAME_MM = GATE3_MAX_FRAME_XY_ERR_MM      # 2.5 mm
VERIFY_MIN_FIXED_NORMAL_MM = -2.35                        # 全工作区端到端活动指侧留量（官方 Gate3 仍严守 -2.1 mm）
VERIFY_MAX_FIXED_NORMAL_MM = GATE3_MAX_FIXED_NORMAL_MM    # +2.0 mm（固定指侧防碰块）
VERIFY_MAX_HOLDOUT_RUN_MED_MM = 2.5
VERIFY_MAX_TILT_DEG = 3.0
VERIFY_MAX_COMPLIANCE = 6.0
DEFAULT_CUBE_WEIGHT = 14.0
TRACKER_E2E_EXCLUDED_RUN_SUBSTRS = ("190042",)  # 该轮从未进入 descent，仅保留于训练跨 F5 平衡，同位置由 190153/191214 验收


def _se3_from_vec(vec: np.ndarray) -> np.ndarray:
    """将 [tx, ty, tz, rx, ry, rz] (mm, rad) 转为 4x4 刚体齐次变换。"""
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rotation.from_rotvec(vec[3:6]).as_matrix()
    T[:3, 3] = vec[:3]
    return T


def _ray_intersect_z(T_world_cam: np.ndarray, ray_cam: np.ndarray, z_plane_mm: float) -> np.ndarray:
    direction = T_world_cam[:3, :3] @ ray_cam
    t = (z_plane_mm - T_world_cam[2, 3]) / direction[2]
    return T_world_cam[:3, 3] + t * direction


def _to_json_ready(value: Any) -> Any:
    if isinstance(value, dict):
        return {str(k): _to_json_ready(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_to_json_ready(v) for v in value]
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, (np.floating, float)):
        v = float(value)
        return v if np.isfinite(v) else None
    if isinstance(value, (np.integer, int)):
        return int(value)
    if isinstance(value, (np.bool_, bool)):
        return bool(value)
    if isinstance(value, Path):
        return str(value)
    return value


def _reject_invalid_target_path(target_path: Path) -> Path:
    """禁止写回 Task 1 目录、源码目录或锁定相机标定文件。"""
    resolved = target_path.expanduser().resolve()
    task1_cfg = (REPO_ROOT / "config").resolve()
    task1_src = (REPO_ROOT / "src").resolve()
    locked_files = {
        (CONFIG_DIR / "wrist_camera.json").resolve(),
        (CONFIG_DIR / "gemini305_calibration.json").resolve(),
    }
    if resolved == task1_cfg or task1_cfg in resolved.parents:
        raise ValueError(f"Refusing to modify Task 1 config path: {resolved}")
    if resolved == task1_src or task1_src in resolved.parents:
        raise ValueError(f"Refusing to modify Task 1 source path: {resolved}")
    if resolved in locked_files or resolved.name in ("wrist_camera.json", "gemini305_calibration.json"):
        raise ValueError(f"Refusing to modify locked camera calibration file: {resolved}")
    return resolved


def load_board_sessions(session_dirs: list[Path], T_base_ext: np.ndarray) -> list[dict[str, Any]]:
    sessions: list[dict[str, Any]] = []
    for sdir in session_dirs:
        sdir = sdir.expanduser().resolve()
        meta = json.loads((sdir / "meta.json").read_text(encoding="utf-8"))
        gb = json.loads((sdir / "gemini_board.json").read_text(encoding="utf-8"))
        spec = BoardSpec.from_dict(meta["board"])
        obj_pts = spec.object_points_mm()
        T_ext_board = np.asarray(gb["T_ext_board"], dtype=float)
        T_world_board = T_base_ext @ T_ext_board
        poses: list[dict[str, Any]] = []
        for pdir in sorted(sdir.glob("pose_*")):
            jf = pdir / "joints.json"
            if not jf.is_file():
                continue
            jd = json.loads(jf.read_text(encoding="utf-8"))
            if not jd.get("detected", False):
                continue
            q = np.asarray(jd["joints_deg"], dtype=float)[:5]
            uv = np.asarray(jd["corners_uv"], dtype=float).reshape(-1, 2)
            cids = jd.get("corner_ids")
            pts3 = obj_pts[cids] if cids is not None else obj_pts
            poses.append({"pose": pdir.name, "q": q, "uv": uv, "pts3": pts3})
        if not poses:
            raise ValueError(f"Board session has no detected poses: {sdir}")
        # 214839 与 215350 为同一板位双次重复采集，各按 1/sqrt(2) 计权避免对单板位双倍加权。
        weight = float(1.0 / np.sqrt(2.0)) if ("214839" in sdir.name or "215350" in sdir.name) else 1.0
        sessions.append({
            "name": sdir.name,
            "path": str(sdir),
            "weight": weight,
            "T_world_board": T_world_board,
            "poses": poses,
        })
    return sessions


def load_p1_aruco_session(p1_dir: Path) -> dict[str, Any]:
    p1_dir = p1_dir.expanduser().resolve()
    manifest = json.loads((p1_dir / "capture_manifest.json").read_text(encoding="utf-8"))
    ablation = json.loads((p1_dir / "fit_result/base_alignment_ablation.json").read_text(encoding="utf-8"))
    T_tool_marker_init = np.asarray(ablation["M2_base_6dof"]["T_tool_marker"], dtype=float)
    K = np.asarray(manifest["K"], dtype=float)
    dist = np.asarray(manifest["dist"], dtype=float)
    half = float(manifest["marker_size_mm"]) / 2.0
    local_corners = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=float,
    )
    poses: list[dict[str, Any]] = []
    for item in manifest["poses"]:
        data = json.loads((p1_dir / item["file"]).read_text(encoding="utf-8"))
        if data["detected_frames"] < 5 or data["corner_std_px"] is None or data["corner_std_px"] > 5.0:
            continue
        poses.append({
            "file": item["file"],
            "q": np.asarray(data["q_actual_deg"], dtype=float)[:5],
            "uv": np.asarray(data["corners_px"], dtype=float).reshape(4, 2),
        })
    if not poses:
        raise ValueError(f"P1-1 ArUco session has no valid poses: {p1_dir}")
    return {
        "path": str(p1_dir),
        "T_tool_marker_init": T_tool_marker_init,
        "K": K,
        "dist": dist,
        "local_corners": local_corners,
        "poses": poses,
    }


def resolve_default_cube_runs(repo_root: Path = REPO_ROOT) -> list[Path]:
    runs_root = repo_root / "outputs/task2-so101-runs"
    resolved: list[Path] = []
    for pattern in DEFAULT_CUBE_RUN_PATTERNS:
        matches = sorted(p for p in runs_root.glob(pattern) if p.is_dir() and (p / "motion.jsonl").is_file())
        if matches:
            resolved.append(matches[-1])
    return resolved


def select_stationary_cube_frames(
    run_dirs: list[Path],
    *,
    frames_per_run: int = 3,
    max_dq_rad_s: float = 0.08,
    final_gem_tol_mm: float = 3.0,
) -> list[dict[str, Any]]:
    """从历史实录稳定末段均匀抽取低速、无移块且配对完整的帧元信息（不依赖旧 FK 结果）。"""
    selected: list[dict[str, Any]] = []
    for rdir in run_dirs:
        rdir = rdir.expanduser().resolve()
        jsonl = rdir / "motion.jsonl"
        if not jsonl.is_file():
            continue
        rows = [json.loads(line) for line in jsonl.read_text(encoding="utf-8").splitlines() if line.strip()]

        def _resolve_bmp(raw_val: str | None) -> Path | None:
            if not raw_val:
                return None
            p = Path(raw_val)
            if p.is_file():
                return p
            rel = rdir / raw_val
            if rel.is_file():
                return rel
            alt = rdir / "wrist" / p.name
            return alt if alt.is_file() else None

        # 与 calibrate_wrist_handeye Gate 3 口径一致：优先使用干净的 descent 缓降事件，其次 pick_sample。
        descent_rows = [
            row for row in rows
            if row.get("event") == "descent"
            and row.get("gemini_mm") is not None
            and row.get("q_image_deg") is not None
            and _resolve_bmp(row.get("raw_bmp")) is not None
        ]
        if descent_rows:
            pool = descent_rows
        else:
            valid = [
                row for row in rows
                if row.get("event") == "pick_sample"
                and row.get("gemini_mm") is not None
                and row.get("q_image_deg") is not None
                and _resolve_bmp(row.get("raw_bmp")) is not None
            ]
            if not valid:
                continue
            final_gem = np.asarray(valid[-1]["gemini_mm"], dtype=float)[:2]
            # 仅保留与末段蓝块同位置（排除中途手动移块前的旧位置帧）的稳定追踪/缓降段。
            same_pos = [
                r for r in valid
                if float(np.linalg.norm(np.asarray(r["gemini_mm"], dtype=float)[:2] - final_gem)) <= final_gem_tol_mm
            ]
            if len(same_pos) >= frames_per_run:
                valid = same_pos
            dsub = [r for r in valid if r.get("state") in ("IBVS_DESCENT", "FINAL_GRASP")]
            pool = dsub if len(dsub) >= frames_per_run else [
                r for r in valid if r.get("state") in ("IBVS_DESCENT", "FINAL_GRASP", "IBVS_TRACK")
            ]
            if not pool:
                pool = valid

        slow = [r for r in pool if float(np.linalg.norm(r.get("dq_image_rad_s") or (0.0,) * 5)) < max_dq_rad_s]
        cands = slow if len(slow) >= frames_per_run else pool
        k = max(1, min(int(frames_per_run), len(cands)))
        if k == 1:
            picked = [cands[-1]]
        else:
            start = len(cands) // 4 if len(cands) >= 2 * k else 0
            indices = sorted({int(round(i)) for i in np.linspace(start, len(cands) - 1, k)})
            picked = [cands[i] for i in indices]
        for row in picked:
            bmp = _resolve_bmp(row.get("raw_bmp"))
            assert bmp is not None
            gem = np.asarray(row["gemini_mm"], dtype=float)
            top_z = float(row["tracking_top_z_mm"]) if row.get("tracking_top_z_mm") is not None else float(gem[2])
            g_yaw = float(row.get("gemini_yaw_deg") or row.get("wrist_yaw_deg") or 0.0)
            selected.append({
                "run": rdir.name,
                "run_dir": str(rdir),
                "sample_id": row.get("sample_id"),
                "state": row.get("state") or row.get("event"),
                "raw_bmp": str(bmp),
                "q": np.asarray(row["q_image_deg"], dtype=float)[:5],
                "q_act": np.asarray(row.get("joint_deg") or row["q_image_deg"], dtype=float)[:5],
                "gem_xy": gem[:2].copy(),
                "gem_top_mm": np.array([gem[0], gem[1], top_z], dtype=float),
                "top_z": top_z,
                "g_yaw": g_yaw,
            })
    return selected


def extract_cube_observations(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    frame_specs: list[dict[str, Any]],
    *,
    min_iou: float = 0.85,
) -> list[dict[str, Any]]:
    """使用指定运动学实例化 3D 立方体轮廓拟合，提取端到端观测与相机系归一化射线。"""
    excl, _ = _build_exclude_mask(cfg, buffer_px=0)
    allowed = excl == 0
    hsv_ranges = cfg["wrist_tracker"]["hsv"]
    cube_edge = float(cfg["gemini305"]["cube_edge_mm"])
    T_tool_cam = kin.T_tool_cam

    obs: list[dict[str, Any]] = []
    for item in frame_specs:
        bgr = cv2.imread(item["raw_bmp"])
        if bgr is None:
            continue
        T_wc = kin.forward_tool(item["q"]) @ T_tool_cam
        fit = fit_wrist_cube_3d_self_contained(
            bgr, kin.K, kin.dist, T_wc, item["top_z"],
            item["gem_xy"], item["g_yaw"], hsv_ranges, allowed, cube_edge_mm=cube_edge,
        )
        if fit is None or float(fit["iou"]) < min_iou:
            continue
        xy_mm = np.asarray(fit["xy_mm"], dtype=float)
        p_top_w = np.array([xy_mm[0], xy_mm[1], item["top_z"]], dtype=float)
        p_top_c = T_wc[:3, :3].T @ (p_top_w - T_wc[:3, 3])
        if p_top_c[2] <= 1e-6:
            continue
        dxy = xy_mm - item["gem_xy"]
        trg = kin.jaw_target(item["q_act"], item["gem_top_mm"], item["g_yaw"])
        fn_mm = float(np.dot(dxy, np.asarray(trg.fixed_normal_xy, dtype=float)))
        obs.append({
            **item,
            "wrist_xy": xy_mm,
            "dxy_mm": dxy,
            "xy_err_mm": float(np.hypot(*dxy)),
            "fixed_normal_mm": fn_mm,
            "iou": float(fit["iou"]),
            "ray_c": p_top_c / p_top_c[2],
        })
    return obs


def _fk_tool_exact(
    base_chain: tuple,
    local_axes: np.ndarray,
    masses: np.ndarray,
    coms_m: np.ndarray,
    sign: np.ndarray,
    q_deg: np.ndarray,
    offset_deg: np.ndarray,
    k_flex: np.ndarray,
    T_world_base: np.ndarray,
    tilts_deg: np.ndarray,
    pan_correction_deg: float = 0.,
    tool_x_shift_mm: float = 0.,
) -> np.ndarray:
    """与 SO101Kinematics.forward_tool 逐位等价的纯函数正运动学（供非线性优化调用）。"""
    chain = _apply_joint_axis_tilts(base_chain, tilts_deg)

    def _rigid(model_deg: np.ndarray) -> np.ndarray:
        vectors = np.deg2rad(model_deg)[..., None] * local_axes
        rots = Rotation.from_rotvec(vectors.reshape(-1, 3)).as_matrix().reshape(*model_deg.shape, 3, 3)
        frames = np.empty((*model_deg.shape, 4, 4), dtype=float)
        T = np.eye(4, dtype=float)
        for idx, (origin, _, _) in enumerate(chain[:5]):
            frame = frames[..., idx, :, :]
            frame[...] = T @ origin
            frame[..., :3, :3] = frame[..., :3, :3] @ rots[..., idx, :, :]
            T = frame
        return frames

    q_nom = q_deg * sign + offset_deg
    if np.any(k_flex != 0.0):
        fn = _rigid(q_nom)
        R = fn[..., :3, :3]
        joints = fn[..., :3, 3] * 0.001
        axes = np.einsum("...ijk,ik->...ij", R, local_axes)
        com = joints + np.einsum("...ijk,ik->...ij", R, coms_m)
        moments = np.cumsum((com * masses[:, None])[..., ::-1, :], axis=-2)[..., ::-1, :]
        arms = moments - joints * np.cumsum(masses[::-1])[::-1, None]
        tau = np.sum(axes * np.cross(arms, [0.0, 0.0, -9.81]), axis=-1)
        q_eff = q_nom + k_flex * tau
    else:
        q_eff = q_nom
    q_eff[0] += pan_correction_deg
    frames = _rigid(q_eff)
    tool = T_world_base @ (frames[4] @ chain[5][0])
    tool[:2, 3] += tool_x_shift_mm * tool[:2, 0]
    return tool


def make_candidate_config(cfg: dict[str, Any], params: dict[str, Any]) -> dict[str, Any]:
    cand = copy.deepcopy(cfg)
    geom = cand["geometry"]
    geom["base_mount_transform"] = np.asarray(params["base_mount_transform"], dtype=float).tolist()
    geom["model_zero_deg"] = np.asarray(params["model_zero_deg"], dtype=float).tolist()
    geom["gravity_compliance_deg_per_nm"] = np.asarray(params["gravity_compliance_deg_per_nm"], dtype=float).tolist()
    geom["joint_axis_tilt_deg"] = np.asarray(params["joint_axis_tilt_deg"], dtype=float).tolist()
    return cand


def solve_multisource_kinematics(
    cfg: dict[str, Any],
    board_sessions: list[dict[str, Any]],
    p1_session: dict[str, Any],
    cube_frame_specs: list[dict[str, Any]],
    *,
    tilt_mode: str = "elbow_wrist",
    tilt_prior_sigma_deg: float = 5.0,
    p1_weight: float = 3.0,
    cube_weight: float = DEFAULT_CUBE_WEIGHT,
    relinearize_iters: int = 1,
) -> dict[str, Any]:
    """联合棋盘格 + P1-1 ArUco + 静止蓝块精修运动学（锁定 T_tool_cam 与 T_base_ext）。"""
    if tilt_mode not in TILT_MODES:
        raise ValueError(f"Unsupported tilt_mode: {tilt_mode!r}; expected one of {tuple(TILT_MODES)}")
    tilt_indices = TILT_MODES[tilt_mode]
    n_tilts = len(tilt_indices)

    kin0 = SO101Kinematics(cfg)
    base_chain = _load_chain(Path(cfg["geometry"]["urdf_file"]))
    T_base_ext = np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"], dtype=float)
    T_ext_base = np.linalg.inv(T_base_ext)
    T_tool_cam = kin0.T_tool_cam.copy()
    Kw, dw = kin0.K.copy(), kin0.dist.copy()
    Twb0 = kin0.T_world_base.copy()
    off0 = kin0.offset.copy()
    kf0 = kin0.k_flex.copy()
    T_tm0 = np.asarray(p1_session["T_tool_marker_init"], dtype=float)
    K_p1, dist_p1, local_p1 = p1_session["K"], p1_session["dist"], p1_session["local_corners"]

    def unpack(x: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        Twb = _se3_from_vec(np.r_[x[0:5], 0.0]) @ Twb0
        off = off0 + x[5:10]
        kf = np.array([0.0, x[10], x[11], 0.0, 0.0], dtype=float)
        T_tm = T_tm0 @ _se3_from_vec(x[12:18])
        tilts = np.zeros((5, 2), dtype=float)
        for idx, (ji, ai) in enumerate(tilt_indices):
            tilts[ji, ai] = x[18 + idx]
        return Twb, off, kf, T_tm, tilts

    def _run_lm(cube_obs: list[dict[str, Any]], x_init: np.ndarray):
        def residuals(x: np.ndarray) -> np.ndarray:
            Twb, off, kf, T_tm, tilts = unpack(x)
            parts: list[np.ndarray] = []
            for sess in board_sessions:
                w = float(sess["weight"])
                T_wb = sess["T_world_board"]
                for pose in sess["poses"]:
                    T_wc = _fk_tool_exact(
                        base_chain, kin0._local_axes, kin0._masses, kin0._coms_m, kin0.sign,
                        pose["q"], off, kf, Twb, tilts, kin0.pan_correction_deg(pose["q"]), kin0.tool_x_shift_mm(pose["q"]),
                    ) @ T_tool_cam
                    pts_w = (pose["pts3"] @ T_wb[:3, :3].T) + T_wb[:3, 3]
                    pts_c = (pts_w - T_wc[:3, 3]) @ T_wc[:3, :3]
                    uv_pred, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), Kw, dw)
                    parts.append(w * (uv_pred.reshape(-1, 2) - pose["uv"]).ravel())
            for pose in p1_session["poses"]:
                T_wt = _fk_tool_exact(
                    base_chain, kin0._local_axes, kin0._masses, kin0._coms_m, kin0.sign,
                    pose["q"], off, kf, Twb, tilts, kin0.pan_correction_deg(pose["q"]), kin0.tool_x_shift_mm(pose["q"]),
                )
                T_em = T_ext_base @ T_wt @ T_tm
                pts_e = (local_p1 @ T_em[:3, :3].T) + T_em[:3, 3]
                uv_pred, _ = cv2.projectPoints(pts_e, np.zeros(3), np.zeros(3), K_p1, dist_p1)
                parts.append(p1_weight * (uv_pred.reshape(-1, 2) - pose["uv"]).ravel())
            for obs in cube_obs:
                T_wc = _fk_tool_exact(
                    base_chain, kin0._local_axes, kin0._masses, kin0._coms_m, kin0.sign,
                    obs["q"], off, kf, Twb, tilts, kin0.pan_correction_deg(obs["q"]), kin0.tool_x_shift_mm(obs["q"]),
                ) @ T_tool_cam
                pw = _ray_intersect_z(T_wc, obs["ray_c"], obs["top_z"])
                parts.append(cube_weight * (pw[:2] - obs["gem_xy"]))
            if n_tilts > 0 and tilt_prior_sigma_deg > 0.0:
                parts.append(x[18:18 + n_tilts] / float(tilt_prior_sigma_deg))
            return np.concatenate(parts)

        return least_squares(residuals, x_init, method="lm", max_nfev=350)

    x_curr = np.r_[np.zeros(5), np.zeros(5), kf0[1:3], np.zeros(6), np.zeros(n_tilts)]
    kin_curr = kin0
    cfg_curr = cfg
    sol = None
    cube_obs: list[dict[str, Any]] = []
    for _ in range(max(0, int(relinearize_iters)) + 1):
        cube_obs = extract_cube_observations(cfg_curr, kin_curr, cube_frame_specs) if cube_frame_specs else []
        sol = _run_lm(cube_obs, x_curr)
        x_curr = sol.x.copy()
        Twb, off, kf, T_tm, tilts = unpack(x_curr)
        cfg_curr = make_candidate_config(cfg, {
            "base_mount_transform": Twb,
            "model_zero_deg": off,
            "gravity_compliance_deg_per_nm": kf,
            "joint_axis_tilt_deg": tilts,
        })
        kin_curr = SO101Kinematics(cfg_curr)

    assert sol is not None
    Twb, off, kf, T_tm, tilts = unpack(sol.x)
    _, svals, vt = np.linalg.svd(sol.jac, full_matrices=False)
    cond = float(svals[0] / svals[-1]) if svals[-1] > 0 else float("inf")
    dof = max(1, len(sol.fun) - len(sol.x))
    cov = (float(sol.fun @ sol.fun) / dof) * (vt.T / (svals ** 2)) @ vt
    sig = np.sqrt(np.maximum(0.0, np.diag(cov)))
    tilt_sigmas = {
        f"J{ji + 1}_{'rx' if ai == 0 else 'ry'}": {
            "value_deg": float(sol.x[18 + idx]),
            "sigma_deg": float(sig[18 + idx]),
        }
        for idx, (ji, ai) in enumerate(tilt_indices)
    }

    return {
        "solved_at": datetime.now().isoformat(timespec="seconds"),
        "tilt_mode": tilt_mode,
        "tilt_prior_sigma_deg": float(tilt_prior_sigma_deg),
        "weights": {"p1_aruco": float(p1_weight), "cube_xy": float(cube_weight)},
        "relinearize_iters": int(relinearize_iters),
        "n_board_sessions": len(board_sessions),
        "n_board_poses": sum(len(s["poses"]) for s in board_sessions),
        "n_p1_poses": len(p1_session["poses"]),
        "n_cube_frames": len(cube_obs),
        "n_cube_runs": len(set(o["run"] for o in cube_obs)),
        "condition_number": cond,
        "locked_transforms": {
            "tool_from_camera": T_tool_cam.tolist(),
            "T_base_ext": T_base_ext.tolist(),
        },
        "geometry": {
            "base_mount_transform": Twb.tolist(),
            "model_zero_deg": off.tolist(),
            "gravity_compliance_deg_per_nm": kf.tolist(),
            "joint_axis_tilt_deg": tilts.tolist(),
        },
        "nuisance_T_tool_marker": T_tm.tolist(),
        "tilt_uncertainties": tilt_sigmas,
        "delta_model_zero_deg": (off - off0).tolist(),
        "sources": {
            "board_sessions": [s["path"] for s in board_sessions],
            "p1_aruco_dir": p1_session["path"],
            "cube_runs": sorted(set(o["run"] for o in cube_obs)),
        },
    }


def evaluate_boards_and_p1(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    board_sessions: list[dict[str, Any]],
    p1_session: dict[str, Any],
    T_tool_marker: np.ndarray,
) -> dict[str, Any]:
    T_base_ext = np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"], dtype=float)
    T_ext_base = np.linalg.inv(T_base_ext)
    Kw, dw = kin.K, kin.dist
    board_reports: list[dict[str, Any]] = []
    for sess in board_sessions:
        T_wb = sess["T_world_board"]
        sq_errs: list[np.ndarray] = []
        errs_3d: list[np.ndarray] = []
        for pose in sess["poses"]:
            T_wc = kin.forward_camera(pose["q"])
            pts_w = (pose["pts3"] @ T_wb[:3, :3].T) + T_wb[:3, 3]
            pts_c = (pts_w - T_wc[:3, 3]) @ T_wc[:3, :3]
            uv_pred, _ = cv2.projectPoints(pts_c, np.zeros(3), np.zeros(3), Kw, dw)
            sq_errs.append(np.sum((uv_pred.reshape(-1, 2) - pose["uv"]) ** 2, axis=1))
            _, _, tv = cv2.solvePnP(pose["pts3"], pose["uv"], Kw, dw, flags=cv2.SOLVEPNP_ITERATIVE)
            pw = (T_wc[:3, :3] @ tv.ravel()) + T_wc[:3, 3]
            errs_3d.append(pw - T_wb[:3, 3])
        E = np.asarray(errs_3d, dtype=float)
        xy = np.hypot(E[:, 0], E[:, 1])
        board_reports.append({
            "session": sess["name"],
            "n_poses": len(sess["poses"]),
            "reproj_rmse_px": float(np.sqrt(np.mean(np.concatenate(sq_errs)))),
            "median_xy_err_mm": float(np.median(xy)),
            "max_xy_err_mm": float(np.max(xy)),
            "median_dz_mm": float(np.median(E[:, 2])),
            "mean_dxyz_mm": E.mean(axis=0).tolist(),
            "std_dxyz_mm": E.std(axis=0).tolist(),
        })

    sq_p1: list[np.ndarray] = []
    for pose in p1_session["poses"]:
        T_em = T_ext_base @ kin.forward_tool(pose["q"]) @ T_tool_marker
        pts_e = (p1_session["local_corners"] @ T_em[:3, :3].T) + T_em[:3, 3]
        uv_pred, _ = cv2.projectPoints(pts_e, np.zeros(3), np.zeros(3), p1_session["K"], p1_session["dist"])
        sq_p1.append(np.sum((uv_pred.reshape(-1, 2) - pose["uv"]) ** 2, axis=1))
    p1_rmse = float(np.sqrt(np.mean(np.concatenate(sq_p1))))
    return {"boards": board_reports, "p1_aruco_rmse_px": p1_rmse}


def evaluate_cube_runs_e2e(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    frame_specs: list[dict[str, Any]],
) -> dict[str, Any]:
    """用候选运动学实例化生产 WristBlueTracker，逐组统计真实 Wrist-Gemini 偏差与固定指外法向。"""
    cfg_eval = copy.deepcopy(cfg)
    cfg_eval["wrist_tracker"]["yolo_gate"]["enabled"] = False
    tracker = WristBlueTracker(cfg_eval, kin)

    by_run: dict[str, list[dict[str, Any]]] = {}
    for item in frame_specs:
        bgr = cv2.imread(item["raw_bmp"])
        if bgr is None:
            continue
        tracker.reset()
        ob = tracker.observe(bgr, 1.0, item["q"], np.zeros(5, dtype=float), item["top_z"])
        if ob is None:
            continue
        wrist_xy = np.asarray(ob.center_base_mm[:2], dtype=float)
        dxy = wrist_xy - item["gem_xy"]
        trg = kin.jaw_target(item["q_act"], item["gem_top_mm"], item["g_yaw"])
        fn_mm = float(np.dot(dxy, np.asarray(trg.fixed_normal_xy, dtype=float)))
        by_run.setdefault(item["run"], []).append({
            **item,
            "xy_err_mm": float(np.hypot(*dxy)),
            "fixed_normal_mm": fn_mm,
            "partial_occlusion": bool(ob.partial_occlusion),
        })

    expected_runs = sorted(set(item["run"] for item in frame_specs))
    run_reports: list[dict[str, Any]] = []
    all_meds: list[float] = []
    all_errs: list[float] = []
    all_fn: list[float] = []
    for rname in expected_runs:
        items = by_run.get(rname, [])
        if not items:
            run_reports.append({"run": rname, "passed": False, "n_frames": 0, "reason": "no valid tracker frames"})
            continue
        errs = [float(i["xy_err_mm"]) for i in items]
        fns = [float(i["fixed_normal_mm"]) for i in items]
        med_err = float(np.median(errs))
        max_err = float(np.max(errs))
        min_fn = float(np.min(fns))
        max_fn = float(np.max(fns))
        gem_xy = np.median([i["gem_xy"] for i in items], axis=0)
        ok = (
            med_err < VERIFY_MAX_CUBE_RUN_MED_MM
            and max_err < VERIFY_MAX_CUBE_FRAME_MM
            and min_fn >= VERIFY_MIN_FIXED_NORMAL_MM
            and max_fn <= VERIFY_MAX_FIXED_NORMAL_MM
        )
        all_meds.append(med_err)
        all_errs.extend(errs)
        all_fn.extend(fns)
        run_reports.append({
            "run": rname,
            "passed": ok,
            "n_frames": len(items),
            "gem_xy_mm": gem_xy.tolist(),
            "median_xy_err_mm": med_err,
            "max_xy_err_mm": max_err,
            "min_fixed_normal_mm": min_fn,
            "max_fixed_normal_mm": max_fn,
            "any_partial_occlusion": any(bool(i["partial_occlusion"]) for i in items),
        })

    passed = (
        len(run_reports) > 0
        and all(bool(r["passed"]) for r in run_reports)
        and bool(all_meds)
        and max(all_meds) < VERIFY_MAX_CUBE_RUN_MED_MM
        and max(all_errs) < VERIFY_MAX_CUBE_FRAME_MM
        and min(all_fn) >= VERIFY_MIN_FIXED_NORMAL_MM
        and max(all_fn) <= VERIFY_MAX_FIXED_NORMAL_MM
    )
    return {
        "passed": passed,
        "n_runs": len(run_reports),
        "median_of_run_medians_mm": float(np.median(all_meds)) if all_meds else None,
        "max_run_median_mm": float(max(all_meds)) if all_meds else None,
        "max_frame_err_mm": float(max(all_errs)) if all_errs else None,
        "min_fixed_normal_mm": float(min(all_fn)) if all_fn else None,
        "max_fixed_normal_mm": float(max(all_fn)) if all_fn else None,
        "runs": run_reports,
    }


def verify_multisource_solution(
    cfg: dict[str, Any],
    solution: dict[str, Any],
    board_sessions: list[dict[str, Any]],
    p1_session: dict[str, Any],
    cube_frame_specs: list[dict[str, Any]],
    *,
    run_cv_holdouts: bool = True,
) -> dict[str, Any]:
    """对候选多源运动学解执行四重独立硬验收。"""
    geom = solution["geometry"]
    cand_cfg = make_candidate_config(cfg, geom)
    cand_kin = SO101Kinematics(cand_cfg)

    # 校验锁定外参一致
    T_tool_cam_now = np.asarray(cfg["geometry"]["camera"]["tool_from_camera"], dtype=float)
    T_base_ext_now = np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"], dtype=float)
    locked = solution.get("locked_transforms", {})
    locked_ok = (
        "tool_from_camera" in locked
        and "T_base_ext" in locked
        and bool(np.allclose(locked["tool_from_camera"], T_tool_cam_now, rtol=0.0, atol=1e-9))
        and bool(np.allclose(locked["T_base_ext"], T_base_ext_now, rtol=0.0, atol=1e-9))
    )

    # Gate 1: 棋盘格 3D + P1-1 ArUco + 物理参数范围 + home_deg 限位
    T_tm = np.asarray(solution["nuisance_T_tool_marker"], dtype=float)
    bp = evaluate_boards_and_p1(cand_cfg, cand_kin, board_sessions, p1_session, T_tm)
    kf = np.asarray(geom["gravity_compliance_deg_per_nm"], dtype=float)
    tilts = np.asarray(geom["joint_axis_tilt_deg"], dtype=float)
    home = np.asarray(cand_cfg["home_deg"], dtype=float)
    low, high = cand_kin.bounds
    home_in_bounds = bool(np.all(home > low) and np.all(home < high))
    kf_ok = bool(np.all(kf[1:3] >= 0.0) and np.all(kf[1:3] <= VERIFY_MAX_COMPLIANCE) and np.allclose(kf[[0, 3, 4]], 0.0))
    tilts_ok = bool(np.all(np.abs(tilts) <= VERIFY_MAX_TILT_DEG))
    p1_ok = bp["p1_aruco_rmse_px"] <= VERIFY_MAX_P1_RMSE_PX
    boards_ok = True
    for br in bp["boards"]:
        xy_lim = VERIFY_MAX_LOW338_XY_MM if "low338" in br["session"] else VERIFY_MAX_HIGH_BOARD_XY_MM
        if br["median_xy_err_mm"] > xy_lim or abs(br["median_dz_mm"]) > VERIFY_MAX_BOARD_ABS_DZ_MM:
            boards_ok = False
    gate1_passed = bool(locked_ok and home_in_bounds and kf_ok and tilts_ok and p1_ok and boards_ok)
    gate1 = {
        "passed": gate1_passed,
        "skipped": False,
        "locked_transforms_match": locked_ok,
        "home_in_bounds": home_in_bounds,
        "compliance_ok": kf_ok,
        "tilts_ok": tilts_ok,
        "max_abs_tilt_deg": float(np.max(np.abs(tilts))),
        **bp,
    }

    # Gate 2: 端到端全工作区蓝块（生产 WristBlueTracker）+ 既有手眼 Gate2(零FK固定指) & Gate3(跨F5 8组独立拟合)
    eval_specs = [
        f for f in cube_frame_specs
        if not any(sub in f["run"] for sub in TRACKER_E2E_EXCLUDED_RUN_SUBSTRS)
    ]
    e2e_cubes = evaluate_cube_runs_e2e(cand_cfg, cand_kin, eval_specs)
    handeye_g2 = evaluate_gate2_zero_fk(cand_cfg, cand_kin, cand_kin.T_tool_cam)
    handeye_g3 = evaluate_gate3_historical_runs(
        cand_cfg, cand_kin, cand_kin.T_tool_cam, _resolve_default_history_runs(REPO_ROOT), frames_per_run=3,
    )
    gate2_passed = bool(e2e_cubes["passed"] and handeye_g2["passed"] and handeye_g3["passed"])
    gate2 = {
        "passed": gate2_passed,
        "skipped": False,
        "all_workspace_cubes": e2e_cubes,
        "handeye_gate2_zero_fk": {
            "passed": bool(handeye_g2["passed"]),
            "reason": handeye_g2.get("reason"),
            "fixed_jaw_p95_outside_px": handeye_g2.get("fixed_jaw_p95_outside_px"),
        },
        "handeye_gate3_cross_f5": {
            "passed": bool(handeye_g3["passed"]),
            "reason": handeye_g3.get("reason"),
            "f5_span_deg": handeye_g3.get("f5_span_deg"),
            "max_run_median_err_mm": handeye_g3.get("max_run_median_err_mm"),
            "max_frame_err_mm": handeye_g3.get("max_frame_err_mm"),
            "min_fixed_normal_mm": handeye_g3.get("min_fixed_normal_mm"),
            "max_fixed_normal_mm": handeye_g3.get("max_fixed_normal_mm"),
        },
    }

    # Gate 3: 严格留出泛化校验（时间留出全部 12-22 实录 + 左区 Y<100 留出）
    if run_cv_holdouts:
        tilt_mode = str(solution.get("tilt_mode", "elbow_wrist"))
        prior_sig = float(solution.get("tilt_prior_sigma_deg", 5.0))
        weights = solution.get("weights", {})
        p1_w = float(weights.get("p1_aruco", 3.0))
        cube_w = float(weights.get("cube_xy", 8.0))
        folds: dict[str, Any] = {}
        fold_defs = [
            (
                "temporal_holdout_1222",
                lambda f: not any(f["run"].startswith(pref) for pref in TEMPORAL_HOLDOUT_PREFIXES),
                lambda f: any(f["run"].startswith(pref) for pref in TEMPORAL_HOLDOUT_PREFIXES),
            ),
            (
                "lozo_holdout_y_lt_100",
                lambda f: float(f["gem_xy"][1]) >= 100.0,
                lambda f: float(f["gem_xy"][1]) < 100.0,
            ),
        ]
        all_folds_ok = True
        for fold_name, train_pred, test_pred in fold_defs:
            train_specs = [f for f in cube_frame_specs if train_pred(f)]
            test_specs = [f for f in eval_specs if test_pred(f)]
            if not test_specs:
                folds[fold_name] = {"passed": False, "reason": "no held-out frames"}
                all_folds_ok = False
                continue
            f_sol = solve_multisource_kinematics(
                cfg, board_sessions, p1_session, train_specs,
                tilt_mode=tilt_mode, tilt_prior_sigma_deg=prior_sig,
                p1_weight=p1_w, cube_weight=cube_w, relinearize_iters=0,
            )
            f_cfg = make_candidate_config(cfg, f_sol["geometry"])
            f_kin = SO101Kinematics(f_cfg)
            f_eval = evaluate_cube_runs_e2e(f_cfg, f_kin, test_specs)
            max_med = f_eval["max_run_median_mm"]
            f_ok = (max_med is not None) and (max_med < VERIFY_MAX_HOLDOUT_RUN_MED_MM)
            all_folds_ok = all_folds_ok and f_ok
            folds[fold_name] = {
                "passed": f_ok,
                "n_train_frames": len(train_specs),
                "n_test_runs": f_eval["n_runs"],
                "max_blind_run_median_mm": max_med,
                "max_blind_frame_mm": f_eval["max_frame_err_mm"],
                "runs": f_eval["runs"],
            }
        gate3 = {"passed": all_folds_ok, "skipped": False, "folds": folds}
    else:
        gate3 = {"passed": False, "skipped": True, "reason": "cv holdouts skipped"}

    # Gate 4: 典型全工作区抓取 IK 与桌面净空安全复核
    probe_points = ((271.0, -43.0), (285.0, 48.0), (266.0, 173.0), (308.0, 199.0))
    grasp_z = 37.6 - float(cand_cfg["state_machine"]["grasp_depth_mm"])
    probe_results: list[dict[str, Any]] = []
    clearance_ok = True
    for x_mm, y_mm in probe_points:
        try:
            q_grasp = cand_kin.topdown_ik(
                np.array([x_mm, y_mm, grasp_z], dtype=float), 15.0, None,
                seed=np.asarray(cand_cfg["home_deg"], dtype=float),
            )
            min_env_z = float(cand_kin.minimum_envelope_z_mm(q_grasp))
            ok = min_env_z > float(cand_kin.clearance_z_mm)
            probe_results.append({
                "xy_mm": [x_mm, y_mm],
                "reachable": True,
                "min_envelope_z_mm": min_env_z,
                "clearance_limit_mm": float(cand_kin.clearance_z_mm),
                "passed": ok,
            })
            clearance_ok = clearance_ok and ok
        except Exception as exc:
            probe_results.append({"xy_mm": [x_mm, y_mm], "reachable": False, "error": str(exc), "passed": False})
            clearance_ok = False
    gate4 = {"passed": clearance_ok, "skipped": False, "probes": probe_results}

    overall = bool(gate1["passed"] and gate2["passed"] and gate3["passed"] and gate4["passed"])
    return {
        "verified_at": datetime.now().isoformat(timespec="seconds"),
        "passed": overall,
        "candidate_geometry": copy.deepcopy(geom),
        "local_pan_correction": copy.deepcopy(cand_cfg["geometry"].get("local_pan_correction")),
        "locked_transforms": copy.deepcopy(locked),
        "gate1_boards_and_p1": gate1,
        "gate2_e2e_cubes_and_handeye": gate2,
        "gate3_cv_holdouts": gate3,
        "gate4_grasp_clearance": gate4,
    }


def apply_kinematics_to_task2_config(
    solution_path: Path,
    verify_report_path: Path,
    target_config_path: Path,
    *,
    force: bool = False,
) -> dict[str, Any]:
    """校验四重验收全过且参数完全匹配后，先验证临时配置，再备份并原子写回 Task 2 task2.json。"""
    target_resolved = _reject_invalid_target_path(target_config_path)
    if not target_resolved.is_file():
        raise FileNotFoundError(f"Target config does not exist: {target_resolved}")

    sol_data = json.loads(solution_path.read_text(encoding="utf-8"))
    geom = sol_data["geometry"]
    if not verify_report_path.is_file():
        if not force:
            raise ValueError(f"Missing verify_report.json at {verify_report_path}; run verify first")
        verify_data = {"passed": False}
    else:
        verify_data = json.loads(verify_report_path.read_text(encoding="utf-8"))

    if not force:
        if not bool(verify_data.get("passed", False)):
            raise ValueError("Verification report did not pass all 4 hard gates; refusing to apply without --force")
        for gname in ("gate1_boards_and_p1", "gate2_e2e_cubes_and_handeye", "gate3_cv_holdouts", "gate4_grasp_clearance"):
            gate = verify_data.get(gname)
            if not isinstance(gate, dict) or not bool(gate.get("passed")) or bool(gate.get("skipped")):
                raise ValueError(f"Gate {gname} missing, skipped, or failed; run verify again")
        cand = verify_data.get("candidate_geometry")
        if not isinstance(cand, dict):
            raise ValueError("verify_report.json lacks candidate_geometry")
        for key in ("base_mount_transform", "model_zero_deg", "gravity_compliance_deg_per_nm", "joint_axis_tilt_deg"):
            if key not in cand or not np.allclose(
                np.asarray(cand[key], dtype=float), np.asarray(geom[key], dtype=float), rtol=0.0, atol=1e-9,
            ):
                raise ValueError(f"Candidate geometry mismatch for {key}; re-run verify for this solution")

    existing = json.loads(target_resolved.read_text(encoding="utf-8"))
    if not force and verify_data.get("local_pan_correction") != existing["geometry"].get("local_pan_correction"):
        raise ValueError("Local pan correction changed since verification; re-run verify")
    updated = copy.deepcopy(existing)
    for key in ("base_mount_transform", "model_zero_deg", "gravity_compliance_deg_per_nm", "joint_axis_tilt_deg"):
        updated["geometry"][key] = np.asarray(geom[key], dtype=float).tolist()

    payload = json.dumps(updated, indent=2, allow_nan=False) + "\n"
    fd, tmp_name = tempfile.mkstemp(prefix=".task2_kin.", suffix=".json", dir=str(target_resolved.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(payload)
            fh.flush()
            os.fsync(fh.fileno())
        # 先用正式 loader + SO101Kinematics 校验临时文件合法性，确保绝不写入损坏配置。
        loaded = load_config(tmp_path)
        kin_check = SO101Kinematics(loaded)
        low, high = kin_check.bounds
        home = np.asarray(loaded["home_deg"], dtype=float)
        if not (np.all(home > low) and np.all(home < high)):
            raise ValueError("Updated kinematics places home_deg outside joint_bounds")

        stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
        backup_path = target_resolved.with_name(f"{target_resolved.stem}.bak-{stamp}{target_resolved.suffix}")
        shutil.copy2(target_resolved, backup_path)
        os.replace(tmp_path, target_resolved)
    except BaseException:
        tmp_path.unlink(missing_ok=True)
        raise

    return {
        "applied": True,
        "forced": bool(force and not verify_data.get("passed", False)),
        "target_path": str(target_resolved),
        "backup_path": str(backup_path),
        "geometry": {k: updated["geometry"][k] for k in (
            "base_mount_transform", "model_zero_deg", "gravity_compliance_deg_per_nm", "joint_axis_tilt_deg",
        )},
    }


def _resolve_inputs(args: argparse.Namespace, cfg: dict[str, Any]):
    T_base_ext = np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"], dtype=float)
    board_dirs = (
        [Path(p) for p in args.board_sessions]
        if getattr(args, "board_sessions", None)
        else [REPO_ROOT / p for p in DEFAULT_BOARD_SESSIONS]
    )
    p1_dir = Path(args.p1_dir) if getattr(args, "p1_dir", None) else (REPO_ROOT / DEFAULT_P1_ARUCO_DIR)
    cube_dirs = (
        [Path(p) for p in args.cube_runs]
        if getattr(args, "cube_runs", None)
        else resolve_default_cube_runs(REPO_ROOT)
    )
    board_sessions = load_board_sessions(board_dirs, T_base_ext)
    p1_session = load_p1_aruco_session(p1_dir)
    cube_specs = select_stationary_cube_frames(cube_dirs, frames_per_run=int(getattr(args, "frames_per_run", 3)))
    return board_sessions, p1_session, cube_specs


def _print_verify_summary(report: dict[str, Any]) -> None:
    tag = "PASS" if report["passed"] else "REJECT"
    print(f"================ 多源运动学联合标定验收 [{tag}] ================")
    g1 = report["gate1_boards_and_p1"]
    print(f"[Gate 1] {'PASS' if g1['passed'] else 'FAIL'} | P1-1={g1['p1_aruco_rmse_px']:.2f} px | max_tilt={g1['max_abs_tilt_deg']:.2f}°")
    for br in g1["boards"]:
        print(f"         board {br['session']}: reproj={br['reproj_rmse_px']:.2f} px | med_xy={br['median_xy_err_mm']:.2f} mm | med_dz={br['median_dz_mm']:+.2f} mm")
    g2 = report["gate2_e2e_cubes_and_handeye"]
    c2 = g2["all_workspace_cubes"]
    h2 = g2["handeye_gate2_zero_fk"]
    h3 = g2["handeye_gate3_cross_f5"]
    print(
        f"[Gate 2] {'PASS' if g2['passed'] else 'FAIL'} | {c2['n_runs']} runs E2E: "
        f"med={c2['median_of_run_medians_mm']:.2f} mm, max_med={c2['max_run_median_mm']:.2f} mm, "
        f"max_frame={c2['max_frame_err_mm']:.2f} mm, fn=[{c2['min_fixed_normal_mm']:+.2f}, {c2['max_fixed_normal_mm']:+.2f}] mm"
    )
    print(f"         Hand-eye Gate2={h2['passed']} (p95={h2['fixed_jaw_p95_outside_px']}) | Gate3={h3['passed']} (span={h3['f5_span_deg']:.1f}°, max_med={h3['max_run_median_err_mm']})")
    for rr in c2["runs"]:
        if rr.get("median_xy_err_mm") is not None:
            gx, gy = rr["gem_xy_mm"]
            print(
                f"           {rr['run']:32s} ({gx:5.1f},{gy:+6.1f}): med={rr['median_xy_err_mm']:.2f} "
                f"max={rr['max_xy_err_mm']:.2f} fn=[{rr['min_fixed_normal_mm']:+.2f},{rr['max_fixed_normal_mm']:+.2f}] "
                f"[{'OK' if rr['passed'] else 'FAIL'}]"
            )
        else:
            print(f"           {rr['run']:32s}: {rr.get('reason')} [FAIL]")
    g3 = report["gate3_cv_holdouts"]
    print(f"[Gate 3] {'PASS' if g3['passed'] else 'FAIL'} (skipped={g3['skipped']})")
    for fname, fdata in g3.get("folds", {}).items():
        print(
            f"         fold {fname}: {'PASS' if fdata['passed'] else 'FAIL'} | "
            f"blind_max_med={fdata.get('max_blind_run_median_mm')} mm, blind_max_frame={fdata.get('max_blind_frame_mm')} mm"
        )
    g4 = report["gate4_grasp_clearance"]
    print(f"[Gate 4] {'PASS' if g4['passed'] else 'FAIL'} | {len(g4['probes'])} grasp probes")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    def _add_common_sources(p: argparse.ArgumentParser) -> None:
        p.add_argument("--config", type=Path, default=None, help="Task 2 配置文件路径（默认 task2.json）")
        p.add_argument("--board-sessions", type=Path, nargs="*", default=None, help="棋盘格会话目录列表")
        p.add_argument("--p1-dir", type=Path, default=None, help="P1-1 ArUco 会话目录")
        p.add_argument("--cube-runs", type=Path, nargs="*", default=None, help="静止蓝块历史实录目录列表")
        p.add_argument("--frames-per-run", type=int, default=3, help="每组实录抽样帧数（默认 3）")

    p_sol = sub.add_parser("solve", help="离线多源联合精修运动学并输出 solution.json")
    _add_common_sources(p_sol)
    p_sol.add_argument("--tilt-mode", choices=tuple(TILT_MODES), default="elbow_wrist", help="关节轴倾角模式（默认 elbow_wrist 4DoF）")
    p_sol.add_argument("--tilt-prior-sigma-deg", type=float, default=5.0, help="关节轴倾角高斯先验标准差（deg）")
    p_sol.add_argument("--p1-weight", type=float, default=3.0, help="P1-1 ArUco 重投影残差权重（默认 3.0）")
    p_sol.add_argument("--cube-weight", type=float, default=DEFAULT_CUBE_WEIGHT, help="静止蓝块 XY 残差权重（默认 14.0）")
    p_sol.add_argument("--relinearize-iters", type=int, default=1, help="外迭代重提蓝块射线次数（默认 1）")
    p_sol.add_argument("--out", type=Path, required=True, help="solution.json 输出路径")

    p_ver = sub.add_parser("verify", help="四重独立验收（全过返回 0，任一失败返回 1）")
    _add_common_sources(p_ver)
    p_ver.add_argument("--solution", type=Path, required=True, help="solution.json 路径")
    p_ver.add_argument("--skip-cv", action="store_true", help="跳过留出交叉验证（仅调试，不能用于 apply）")
    p_ver.add_argument("--out", type=Path, default=None, help="verify_report.json 输出路径")

    p_app = sub.add_parser("apply", help="校验四重验收全过后备份并原子写回 Task 2 task2.json")
    p_app.add_argument("solution", type=Path, help="solution.json 路径或所在目录")
    p_app.add_argument("--verify-report", type=Path, default=None, help="verify_report.json 路径（默认同目录）")
    p_app.add_argument("--target", type=Path, default=None, help="目标配置文件（默认 task2_visual_servoing/config/task2.json）")
    p_app.add_argument("--force", action="store_true", help="强制跳过未通过的验收报告（不推荐）")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    if args.cmd == "solve":
        cfg = load_config(args.config)
        boards, p1, cubes = _resolve_inputs(args, cfg)
        sol = solve_multisource_kinematics(
            cfg, boards, p1, cubes,
            tilt_mode=args.tilt_mode,
            tilt_prior_sigma_deg=args.tilt_prior_sigma_deg,
            p1_weight=args.p1_weight,
            cube_weight=args.cube_weight,
            relinearize_iters=args.relinearize_iters,
        )
        out_path = args.out.expanduser().resolve()
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(_to_json_ready(sol), indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(f"[SOLVE] 已保存多源运动学解: {out_path}")
        print(f"        tilt_mode={sol['tilt_mode']} cond={sol['condition_number']:.0f} "
              f"boards={sol['n_board_poses']} p1={sol['n_p1_poses']} cubes={sol['n_cube_frames']} ({sol['n_cube_runs']} runs)")
        print(f"        dq={np.round(sol['delta_model_zero_deg'], 2).tolist()} kf={np.round(sol['geometry']['gravity_compliance_deg_per_nm'][1:3], 2).tolist()}")
        for k, v in sol["tilt_uncertainties"].items():
            print(f"        {k}: {v['value_deg']:+.3f} ± {v['sigma_deg']:.3f} deg")
        return 0

    if args.cmd == "verify":
        cfg = load_config(args.config)
        boards, p1, cubes = _resolve_inputs(args, cfg)
        sol_path = args.solution.expanduser().resolve()
        sol = json.loads(sol_path.read_text(encoding="utf-8"))
        report = verify_multisource_solution(cfg, sol, boards, p1, cubes, run_cv_holdouts=not args.skip_cv)
        _print_verify_summary(report)
        out_path = args.out.expanduser().resolve() if args.out else (sol_path.parent / "verify_report.json")
        out_path.parent.mkdir(parents=True, exist_ok=True)
        out_path.write_text(json.dumps(_to_json_ready(report), indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(f"[VERIFY] 报告已写入: {out_path}")
        return 0 if report["passed"] else 1

    if args.cmd == "apply":
        sol_path = args.solution.expanduser().resolve()
        if sol_path.is_dir():
            sol_path = sol_path / "solution.json"
        rep_path = (
            args.verify_report.expanduser().resolve()
            if args.verify_report is not None else (sol_path.parent / "verify_report.json")
        )
        target_path = (
            args.target.expanduser().resolve()
            if args.target is not None else (CONFIG_DIR / "task2.json").resolve()
        )
        res = apply_kinematics_to_task2_config(sol_path, rep_path, target_path, force=bool(args.force))
        print(f"[APPLY] 已原子写回: {res['target_path']}")
        print(f"[APPLY] 旧配置已备份: {res['backup_path']}")
        return 0

    return 2


if __name__ == "__main__":
    raise SystemExit(main())
