"""Task 2 多姿态腕部手眼（T_tool_cam）联合标定、多源融合与任务导向验收工具。

子命令：
1. `capture`：受监护实机采集（支持 `--dry-run` 纯离线姿态规划与视野/安全校核）；
2. `solve`：冻结 P1-1 运动学与腕部内参，单会话联合非线性优化 6DoF `T_tool_cam` 并运行 LOO-CV；
3. `solve-multisource`：联合零 FK 双指原始 STL 网格实拍与多轮高/低位棋盘格自由求解 6DoF `T_tool_cam`（不强制 PCB X 贴合 CAD）；
4. `verify`：任务导向独立验收（求解自洽性 / 零 FK 遮挡安全与辅助诊断 / 跨 F5 历史蓝块定位与固定指外法向余量）；
5. `apply`：校验验收通过（或显式 `--force`）后备份并原子更新 Task 2 `wrist_camera.json`。

严禁修改 Task 1 基线配置文件（`config/wrist-camera.json`）。
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime
from functools import partial
import json
import os
from pathlib import Path
import shutil
import signal
import sys
import tempfile
import time
from typing import Any
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from task2_visual_servoing.config.loader import CONFIG_DIR, load_config
from task2_visual_servoing.control.observation_start import (
    LOW_START_MM,
    check_observation_clearance,
    execute_observation_path,
    observation_path,
)
from task2_visual_servoing.core.kinematics import Bounds, SO101Kinematics
from task2_visual_servoing.core.servo_bus import SO101ServoBus
from task2_visual_servoing.core.wrist_stream import WristCameraStream
from task2_visual_servoing.perception.cube_model_rgbd import project_cube_silhouette
from task2_visual_servoing.perception.gemini305_rgbd import Gemini305Stream, color_mask

# 现场数显卡尺精测默认标定板规格
DEFAULT_BOARD_TYPE = "checkerboard"
DEFAULT_CHECKERBOARD_CORNERS = (8, 5)  # 9×6 方格 -> 8×5 内角点
DEFAULT_CHECKERBOARD_SQUARE_MM = 24.86
DEFAULT_BOARD_THICKNESS_MM = 2.65
DEFAULT_CHARUCO_CORNERS = (7, 5)  # 7×5 方格 -> 6×4 内角点
DEFAULT_CHARUCO_SQUARE_MM = 18.7
DEFAULT_CHARUCO_MARKER_RATIO = 0.7

# 默认规划与验收门限
DEFAULT_BOARD_XY_MM = (260.0, 0.0)
DEFAULT_BOARD_YAW_DEG = 90.0  # 长边沿基座 Y 轴（横向），最匹配腕部 16:9 画面
DEFAULT_F5_TARGETS_DEG = (-50.0, -90.0, -130.0)
DEFAULT_NUM_POSES = 15
DEFAULT_MIN_MARGIN_PX = 30.0
DEFAULT_EXCLUDE_BUFFER_PX = 10

GATE1_MAX_RMSE_PX = 2.0
GATE1_MAX_LOO_RMSE_PX = 2.5
GATE1_MULTISOURCE_MAX_JAW_HOLDOUT_MAE_PX = 3.0
GATE1_MULTISOURCE_MIN_CB_POSES = 12
GATE1_MULTISOURCE_MAX_MIN_SESSION_RMSE_PX = 3.5
GATE1_MULTISOURCE_MAX_CB_RMSE_PX = 8.5
GATE2_PCB_CAM_CENTER_MM = np.array([0.0, 0.0, -28.4], dtype=float)  # 相机外壳 PCB 中心（cam 系，辅助诊断）
GATE2_PCB_X_TOL_MM = 1.0
GATE2_MAX_FIXED_JAW_P95_OUTSIDE_PX = 3.0
GATE2_MAX_FIXED_JAW_TOP_DY_PX = 6.0
GATE2_MAX_FIXED_JAW_LEFT_DX_PX = 12.0
# 任务导向跨 F5 门限：对齐实机 2.5 mm 双机门卫与 pre_tilt_guarded 5.5 mm 固定指让位窗口
GATE3_MAX_XY_ERR_MM = 2.2
GATE3_MAX_FRAME_XY_ERR_MM = 2.5
GATE3_MIN_FIXED_NORMAL_MM = -2.1
GATE3_MAX_FIXED_NORMAL_MM = 2.0
GATE3_MIN_RUNS = 2
GATE3_MIN_F5_SPAN_DEG = 45.0
GATE3_DEFAULT_RUN_PATTERNS = (
    "run-20261220-192113-*",
    "run-20261220-193347-*",
    "run-20261220-213912-*",
    "run-20261220-224245-*",
    "run-20261220-231131-*",
    "run-20261220-231319-*",
    "run-20261221-190153-*",
    "run-20261221-191214-*",
)


@dataclass(frozen=True)
class BoardSpec:
    """标定板几何描述（mm）。"""

    board_type: str = DEFAULT_BOARD_TYPE
    corners: tuple[int, int] = DEFAULT_CHECKERBOARD_CORNERS
    square_mm: float = DEFAULT_CHECKERBOARD_SQUARE_MM
    thickness_mm: float = DEFAULT_BOARD_THICKNESS_MM
    marker_ratio: float = DEFAULT_CHARUCO_MARKER_RATIO

    def validate(self) -> None:
        if self.board_type not in ("checkerboard", "charuco"):
            raise ValueError(f"Unsupported board_type: {self.board_type!r}")
        cols, rows = self.corners
        if cols < 3 or rows < 3:
            raise ValueError(f"Board corners must be >= 3x3, got {self.corners}")
        if not np.isfinite(self.square_mm) or self.square_mm <= 0.0:
            raise ValueError(f"square_mm must be positive, got {self.square_mm}")
        if not np.isfinite(self.thickness_mm) or self.thickness_mm < 0.0:
            raise ValueError(f"thickness_mm must be non-negative, got {self.thickness_mm}")

    def charuco_board(self):
        self.validate()
        if self.board_type != "charuco":
            raise ValueError("charuco_board() requires board_type='charuco'")
        cols, rows = self.corners
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        return cv2.aruco.CharucoBoard(
            (cols, rows),
            float(self.square_mm),
            float(self.square_mm * self.marker_ratio),
            dictionary,
        )

    def object_points_mm(self) -> np.ndarray:
        """返回标定板局部坐标系下的 3D 角点 (N, 3)，Z=0，原点居中于角点网格中心。"""
        self.validate()
        if self.board_type == "checkerboard":
            cols, rows = self.corners
            x, y = np.meshgrid(np.arange(cols, dtype=float), np.arange(rows, dtype=float))
            pts = np.column_stack((x.ravel(), y.ravel(), np.zeros(cols * rows, dtype=float))) * float(self.square_mm)
            pts[:, :2] -= pts[:, :2].mean(axis=0)
            return pts
        board = self.charuco_board()
        pts = np.asarray(board.getChessboardCorners(), dtype=float).copy()
        pts[:, :2] -= pts[:, :2].mean(axis=0)
        return pts

    def to_dict(self) -> dict[str, Any]:
        return {
            "board_type": self.board_type,
            "corners": [int(self.corners[0]), int(self.corners[1])],
            "square_mm": float(self.square_mm),
            "thickness_mm": float(self.thickness_mm),
            "marker_ratio": float(self.marker_ratio),
        }

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> BoardSpec:
        return cls(
            board_type=str(data.get("board_type", DEFAULT_BOARD_TYPE)),
            corners=(int(data["corners"][0]), int(data["corners"][1])),
            square_mm=float(data["square_mm"]),
            thickness_mm=float(data.get("thickness_mm", DEFAULT_BOARD_THICKNESS_MM)),
            marker_ratio=float(data.get("marker_ratio", DEFAULT_CHARUCO_MARKER_RATIO)),
        )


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


def _pack_se3(T: np.ndarray) -> np.ndarray:
    return np.r_[Rotation.from_matrix(T[:3, :3]).as_rotvec(), T[:3, 3]]


def _unpack_se3(vec: np.ndarray) -> np.ndarray:
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rotation.from_rotvec(vec[:3]).as_matrix()
    T[:3, 3] = vec[3:6]
    return T


def _project_points(points_world_mm: np.ndarray, T_world_cam: np.ndarray,
                    K: np.ndarray, dist: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """将世界系 3D 点 (N, 3) 投影到畸变图像，返回 (uv (N, 2), z_cam_mm (N,))。"""
    cam_pts = (np.asarray(points_world_mm, dtype=float) - T_world_cam[:3, 3]) @ T_world_cam[:3, :3]
    uv = cv2.projectPoints(cam_pts, np.zeros(3), np.zeros(3), K, dist)[0].reshape(-1, 2)
    return uv, cam_pts[:, 2]


def corner_margin_px(corners_uv: np.ndarray, image_size: tuple[int, int]) -> float:
    """角点到四条图像边界的最小像素距离（负值表示出框）。"""
    pts = np.asarray(corners_uv, dtype=float).reshape(-1, 2)
    w, h = int(image_size[0]), int(image_size[1])
    return float(min(pts[:, 0].min(), pts[:, 1].min(), w - 1 - pts[:, 0].max(), h - 1 - pts[:, 1].max()))


def _build_exclude_mask(cfg: dict[str, Any], buffer_px: int = DEFAULT_EXCLUDE_BUFFER_PX) -> tuple[np.ndarray, np.ndarray]:
    """返回原始夹指屏蔽掩膜（0/255）及外扩 buffer_px 后的安全掩膜。"""
    w, h = (int(v) for v in cfg["image_size"])
    excl = np.zeros((h, w), dtype=np.uint8)
    for poly in cfg["wrist_tracker"].get("exclude_polygons", ()):
        cv2.fillPoly(excl, [np.rint(np.asarray(poly, dtype=float)).astype(np.int32)], 255)
    if buffer_px > 0:
        kernel = np.ones((2 * buffer_px + 1, 2 * buffer_px + 1), dtype=np.uint8)
        excl_buf = cv2.dilate(excl, kernel)
    else:
        excl_buf = excl.copy()
    return excl, excl_buf


def detect_board_corners(
    image: np.ndarray,
    spec: BoardSpec,
    *,
    require_all_checkerboard: bool = True,
) -> tuple[np.ndarray, np.ndarray, float] | None:
    """检测标定板角点并做物理方向唯一化。

    返回 `(corner_ids (M,), corners_uv (M, 2), min_margin_px)`；失败返回 `None`。
    普通 8×5 棋盘格利用 9×6（奇×偶）黑白方格奇偶性消除 180° 翻转歧义。
    """
    spec.validate()
    if image is None or image.size == 0:
        return None
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 and image.shape[2] == 3 else image
    if gray.ndim == 3 and gray.shape[2] == 1:
        gray = gray[..., 0]
    if gray.dtype != np.uint8:
        gray = np.clip(gray, 0, 255).astype(np.uint8)
    gray = np.ascontiguousarray(gray)
    h, w = gray.shape

    if spec.board_type == "checkerboard":
        cols, rows = spec.corners
        expected = cols * rows
        ok, corners = cv2.findChessboardCornersSB(
            gray, (cols, rows),
            flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY,
        )
        if not ok or corners is None or len(corners) != expected:
            ok, corners = cv2.findChessboardCorners(
                gray, (cols, rows),
                flags=cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE,
            )
            if not ok or corners is None or len(corners) != expected:
                return None
            corners = cv2.cornerSubPix(
                gray, corners, (7, 7), (-1, -1),
                (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4),
            )
        grid = corners.reshape(rows, cols, 2).astype(float)
        # 确保图像内右手坐标系（+X 叉乘 +Y 朝正图像下方向）
        across = grid[0, -1] - grid[0, 0]
        down = grid[-1, 0] - grid[0, 0]
        if across[0] * down[1] - across[1] * down[0] < 0.0:
            grid = grid[:, ::-1]
        # 若行列奇偶性允许（如 8×5 对应 9×6 方格，行/列数一奇一偶），用内部方格亮度消除 180° 歧义
        if (cols % 2) != (rows % 2):
            centers = (grid[:-1, :-1] + grid[:-1, 1:] + grid[1:, :-1] + grid[1:, 1:]) * 0.25
            xs = np.clip(np.rint(centers[..., 0]).astype(int), 0, w - 1)
            ys = np.clip(np.rint(centers[..., 1]).astype(int), 0, h - 1)
            intensities = gray[ys, xs].astype(float)
            even = (np.indices(intensities.shape).sum(axis=0) % 2) == 0
            contrast = float(np.median(intensities[~even]) - np.median(intensities[even]))
            if abs(contrast) >= 8.0 and contrast < 0.0:
                grid = grid[::-1, ::-1]
        pts = np.ascontiguousarray(grid.reshape(-1, 2), dtype=float)
        ids = np.arange(expected, dtype=int)
        if require_all_checkerboard and len(pts) != expected:
            return None
        return ids, pts, corner_margin_px(pts, (w, h))

    # ChArUco 检测
    board = spec.charuco_board()
    detector = cv2.aruco.CharucoDetector(board)
    charuco_corners, charuco_ids, _, _ = detector.detectBoard(gray)
    if charuco_ids is None or charuco_corners is None or len(charuco_ids) < 6:
        return None
    if board.checkCharucoCornersCollinear(charuco_ids):
        return None
    ids = charuco_ids.ravel().astype(int)
    pts = charuco_corners.reshape(-1, 2).astype(float)
    order = np.argsort(ids)
    ids, pts = ids[order], pts[order]
    return ids, pts, corner_margin_px(pts, (w, h))


def solve_board_pnp(
    spec: BoardSpec,
    corner_ids: np.ndarray,
    corners_uv: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> tuple[np.ndarray, float]:
    """用单帧角点求解 `T_cam_board` 及重投影 RMSE（px）。"""
    all_obj = spec.object_points_mm()
    obj = np.ascontiguousarray(all_obj[np.asarray(corner_ids, dtype=int)], dtype=float)
    img = np.ascontiguousarray(np.asarray(corners_uv, dtype=float).reshape(-1, 2), dtype=float)
    if len(obj) < 6:
        raise ValueError("At least 6 corners are required for PnP")
    ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("cv2.solvePnP failed")
    T = np.eye(4, dtype=float)
    T[:3, :3] = cv2.Rodrigues(rvec)[0]
    T[:3, 3] = tvec.ravel()
    cam_pts = obj @ T[:3, :3].T + T[:3, 3]
    if np.min(cam_pts[:, 2]) <= 10.0:
        raise ValueError("Solved board pose is behind the camera")
    # 对桌面水平棋盘，若法向指向相机远离侧（Z 翻转），规整法向方向
    proj = cv2.projectPoints(obj, rvec, tvec, K, dist)[0].reshape(-1, 2)
    rmse = float(np.sqrt(np.mean(np.sum((proj - img) ** 2, axis=1))))
    return T, rmse


def make_nominal_board_pose(
    board_xy_mm: tuple[float, float],
    table_z_mm: float,
    thickness_mm: float,
    board_yaw_deg: float = DEFAULT_BOARD_YAW_DEG,
) -> np.ndarray:
    """构造桌面水平标定板的标称 `T_world_board`（Z 轴朝下或朝上保持与腕部视图一致）。"""
    T = np.eye(4, dtype=float)
    T[:3, :3] = Rotation.from_euler("z", float(board_yaw_deg), degrees=True).as_matrix()
    T[:3, 3] = [float(board_xy_mm[0]), float(board_xy_mm[1]), float(table_z_mm + thickness_mm)]
    return T


def _transition_is_safe(
    kin: SO101Kinematics,
    q_a: np.ndarray,
    q_b: np.ndarray,
    bounds: Bounds,
) -> bool:
    """检查两点间直连关节路径全程满足安全护栏（与 move_smooth_to 的 check_path 同口径）。"""
    span = float(np.max(np.abs(q_b - q_a)))
    try:
        kin.check_step_safety(q_a, q_b, bounds=bounds, max_step_deg=max(1.0, span))
        return True
    except ValueError:
        return False


def _order_poses_safely(
    kin: SO101Kinematics,
    start_q: np.ndarray,
    poses: list[dict[str, Any]],
    bounds: Bounds,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """按最小关节跳变贪心排序姿态，并核验从 start_q 出发至每姿以及回到 start_q 的全部转移路径。"""
    remaining = list(poses)
    ordered: list[dict[str, Any]] = []
    transitions: list[dict[str, Any]] = []
    curr = np.asarray(start_q, dtype=float)
    while remaining:
        safe_indices = [
            idx for idx, item in enumerate(remaining)
            if _transition_is_safe(kin, curr, item["q_deg"], bounds)
        ]
        if safe_indices:
            best_idx = min(safe_indices, key=lambda i: float(np.linalg.norm(remaining[i]["q_deg"] - curr)))
            via_home = False
        else:
            # 若无法直接到达，回中转点 start_q 再尝试
            best_idx = min(range(len(remaining)), key=lambda i: float(np.linalg.norm(remaining[i]["q_deg"] - curr)))
            via_safe = (
                _transition_is_safe(kin, curr, start_q, bounds)
                and _transition_is_safe(kin, start_q, remaining[best_idx]["q_deg"], bounds)
            )
            if not via_safe:
                raise ValueError(
                    f"No safe transition found from {np.round(curr, 1).tolist()} "
                    f"to {np.round(remaining[best_idx]['q_deg'], 1).tolist()}"
                )
            via_home = True
        nxt = remaining.pop(best_idx)
        transitions.append({
            "from_label": "home" if not ordered else ordered[-1]["pose_id"],
            "to_label": nxt["pose_id"],
            "via_home": via_home,
            "max_joint_delta_deg": float(np.max(np.abs(nxt["q_deg"] - curr))),
            "safe": True,
        })
        nxt["via_home"] = via_home
        ordered.append(nxt)
        curr = nxt["q_deg"]

    # 校验末姿回 home 路径
    return_direct = _transition_is_safe(kin, curr, start_q, bounds)
    if not return_direct:
        raise ValueError("Final calibration pose cannot safely return to home_deg")
    transitions.append({
        "from_label": ordered[-1]["pose_id"] if ordered else "home",
        "to_label": "home",
        "via_home": False,
        "max_joint_delta_deg": float(np.max(np.abs(start_q - curr))),
        "safe": True,
    })
    return ordered, transitions


def plan_calibration_poses(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    spec: BoardSpec,
    T_world_board: np.ndarray,
    *,
    bounds: Bounds | None = None,
    num_poses: int = DEFAULT_NUM_POSES,
    f5_targets_deg: tuple[float, ...] = DEFAULT_F5_TARGETS_DEG,
    min_margin_px: float = DEFAULT_MIN_MARGIN_PX,
    exclude_buffer_px: int = DEFAULT_EXCLUDE_BUFFER_PX,
    start_q_deg: np.ndarray | None = None,
) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """借助冻结的 P1-1 `SO101Kinematics` 规划 12–15 组高观测性静止标定姿态。

    策略：
    - 在安全关节空间批量生成候选（覆盖 3 个 F5 滚转角 × 多高度 × 多 XY/俯角）；
    - 精确畸变投影校验全部内角点留边距 >= `min_margin_px` 且完全避开 `exclude_polygons`（外扩缓冲）；
    - 全部候选与相邻转移均通过 `kin.check_step_safety`；
    - 对每个 F5 尽量分层抽取低位（`z_cam ≈ 175–215 mm`，若受限于几何则取该 F5 最低可行层）与高位（`z_cam ≈ 245–280 mm`），
      并用贪心最远点采样最大化相机位置与俯角多样性。
    """
    spec.validate()
    if num_poses < 6:
        raise ValueError("num_poses must be at least 6")
    eff_bounds = kin.bounds if bounds is None else bounds
    low, high = eff_bounds
    w, h = (int(v) for v in cfg["image_size"])
    excl_raw, excl_buf = _build_exclude_mask(cfg, buffer_px=exclude_buffer_px)
    obj_local = spec.object_points_mm()
    pts_world = obj_local @ T_world_board[:3, :3].T + T_world_board[:3, 3]
    board_center = pts_world.mean(axis=0)

    # 根据标定板方位动态锚定 F1 搜索中心，支持桌面工作区内任意合法摆位
    base_origin = (kin.T_world_base @ kin.chain[0][0])[:2, 3]
    radial = board_center[:2] - base_origin
    pan_center = float(-np.rad2deg(np.arctan2(radial[1], radial[0])))
    f1_lo = max(float(low[0]), pan_center - 45.0)
    f1_hi = min(float(high[0]), pan_center + 45.0)

    f1s = np.linspace(f1_lo, f1_hi, 15)
    f2s = np.linspace(max(float(low[1]), -88.0), min(float(high[1]), 25.0), 19)
    f3s = np.linspace(max(float(low[2]), -35.0), min(float(high[2]), 85.0), 19)
    # F4 相对上限至少留 4° 余量（<= 86°），避免实机重力前馈或微调触顶
    f4_hi = min(float(high[3]) - 4.0, 86.0)
    f4s = np.linspace(max(float(low[3]), 25.0), f4_hi, 11)
    g1, g2, g3, g4 = np.meshgrid(f1s, f2s, f3s, f4s, indexing="ij")
    base_q4 = np.column_stack((g1.ravel(), g2.ravel(), g3.ravel(), g4.ravel()))

    pools: dict[float, list[dict[str, Any]]] = {}
    for f5_val in f5_targets_deg:
        f5_clamped = float(np.clip(f5_val, low[4], high[4]))
        qs = np.column_stack((base_q4, np.full(len(base_q4), f5_clamped, dtype=float)))
        eff = kin.effective_model_deg(qs)
        frames = kin._rigid_frames_base(eff)
        tools = kin.T_world_base @ (frames[:, 4] @ kin.chain[5][0])
        cams = tools @ kin.T_tool_cam
        tcps = tools[:, :3, 3] + np.einsum("nij,j->ni", tools[:, :3, :3], kin.open_tcp_mm)
        z_cams = cams[:, 2, 3]
        tilts = np.rad2deg(np.arccos(np.clip(-tools[:, 2, 2], -1.0, 1.0)))

        # 快速粗筛：工作区、合理相机高度、非极端倒仰角
        ok = (
            (tcps[:, 0] >= 163.0)
            & (tcps[:, 0] <= 387.0)
            & (np.abs(tcps[:, 1]) <= 217.0)
            & (tcps[:, 2] >= kin.clearance_z_mm + 12.0)
            & (z_cams >= 165.0)
            & (z_cams <= 290.0)
            & (tilts <= 55.0)
        )
        idxs = np.flatnonzero(ok)
        if len(idxs) == 0:
            pools[f5_val] = []
            continue

        # 向量化针孔粗筛全部角点入画
        sc = cams[idxs]
        diff = pts_world[None, :, :] - sc[:, None, :3, 3]
        cp = np.einsum("nmi,nij->nmj", diff, sc[:, :3, :3])
        in_front = np.all(cp[:, :, 2] > 55.0, axis=1)
        idxs = idxs[in_front]
        cp = cp[in_front]
        if len(idxs) == 0:
            pools[f5_val] = []
            continue
        u = kin.K[0, 0] * (cp[:, :, 0] / cp[:, :, 2]) + kin.K[0, 2]
        v = kin.K[1, 1] * (cp[:, :, 1] / cp[:, :, 2]) + kin.K[1, 2]
        coarse_margin = np.minimum.reduce([u.min(axis=1), v.min(axis=1), w - 1 - u.max(axis=1), h - 1 - v.max(axis=1)])
        good = np.flatnonzero(coarse_margin >= max(15.0, min_margin_px - 8.0))

        valid: list[dict[str, Any]] = []
        for gi in good:
            idx = int(idxs[gi])
            q = qs[idx]
            T_c = cams[idx]
            uv, z_pts = _project_points(pts_world, T_c, kin.K, kin.dist)
            if np.any(z_pts <= 55.0) or not np.isfinite(uv).all():
                continue
            margin = corner_margin_px(uv, (w, h))
            if margin < min_margin_px:
                continue
            ix = np.clip(np.rint(uv[:, 0]).astype(int), 0, w - 1)
            iy = np.clip(np.rint(uv[:, 1]).astype(int), 0, h - 1)
            if np.count_nonzero(excl_buf[iy, ix]) > 0:
                continue
            # 检查标定板角点凸包也不与原始夹指多边形相交
            hull = cv2.convexHull(np.rint(uv).astype(np.int32))
            board_mask = np.zeros((h, w), dtype=np.uint8)
            cv2.fillConvexPoly(board_mask, hull, 255)
            if np.count_nonzero(board_mask & excl_raw) > 0:
                continue
            try:
                kin.check_step_safety(q, q, bounds=eff_bounds, max_step_deg=1.0, require_workspace=True)
            except ValueError:
                continue
            valid.append({
                "q_deg": q.copy(),
                "f5_deg": float(q[4]),
                "z_cam_mm": float(T_c[2, 3]),
                "cam_xyz_mm": T_c[:3, 3].copy(),
                "tcp_xyz_mm": tcps[idx].copy(),
                "tilt_deg": float(tilts[idx]),
                "min_margin_px": float(margin),
                "u_range_px": [float(uv[:, 0].min()), float(uv[:, 0].max())],
                "v_range_px": [float(uv[:, 1].min()), float(uv[:, 1].max())],
            })
        pools[f5_val] = valid

    total_avail = sum(len(v) for v in pools.values())
    if total_avail < min(num_poses, 6):
        raise ValueError(
            f"Only {total_avail} valid calibration poses found for board at "
            f"({board_center[0]:.1f}, {board_center[1]:.1f}) mm; adjust board placement or yaw."
        )

    def _feat(item: dict[str, Any]) -> np.ndarray:
        return np.array([
            item["cam_xyz_mm"][0] / 30.0,
            item["cam_xyz_mm"][1] / 30.0,
            item["z_cam_mm"] / 25.0,
            item["tilt_deg"] / 10.0,
            item["f5_deg"] / 20.0,
        ], dtype=float)

    def _pick_diverse(cands: list[dict[str, Any]], count: int, existing: list[dict[str, Any]],
                      tier_name: str) -> list[dict[str, Any]]:
        picked: list[dict[str, Any]] = []
        used = list(existing)
        for _ in range(count):
            best_score = -1e9
            best_item = None
            for cand in cands:
                if any(float(np.max(np.abs(cand["q_deg"] - e["q_deg"]))) < 2.0 for e in used):
                    continue
                if used:
                    cf = _feat(cand)
                    min_dist = min(float(np.linalg.norm(cf - _feat(e))) for e in used)
                else:
                    min_dist = 1.5
                # 偏好大边距、避免极紧关节边界（如 F2 贴近 -95° 或 tilt > 48°）
                comfort = -0.05 * max(0.0, cand["tilt_deg"] - 45.0)
                score = min_dist + 0.005 * min(cand["min_margin_px"], 120.0) + comfort
                if score > best_score:
                    best_score = score
                    best_item = cand
            if best_item is None:
                break
            entry = dict(best_item)
            entry["height_tier"] = tier_name
            picked.append(entry)
            used.append(entry)
        return picked

    # 为每个 F5 均匀分配配额（优先 2 低 + 3 高，构成 15 姿）
    n_f5 = len(f5_targets_deg)
    per_f5_base = num_poses // n_f5
    per_f5_rem = num_poses % n_f5

    selected: list[dict[str, Any]] = []
    for idx_f5, f5_val in enumerate(f5_targets_deg):
        quota = per_f5_base + (1 if idx_f5 < per_f5_rem else 0)
        arr = pools[f5_val]
        if not arr:
            continue
        # 低层目标：优先 [175, 200] mm；若该 F5 在物理几何下最低大于 200 mm（如 F5=-130° 受腕部偏置制约），
        # 放宽到 [175, 225] 或取该 F5 最低 30% 层作为 low/mid 层
        strict_low = [d for d in arr if 175.0 <= d["z_cam_mm"] <= 200.0]
        ext_low = [d for d in arr if 175.0 <= d["z_cam_mm"] <= 228.0]
        low_pool = strict_low if len(strict_low) >= 2 else (ext_low if len(ext_low) >= 2 else sorted(arr, key=lambda d: d["z_cam_mm"])[:max(6, len(arr) // 3)])
        high_pool = [d for d in arr if 245.0 <= d["z_cam_mm"] <= 280.0]
        if len(high_pool) < max(2, quota - 2):
            high_pool = sorted(arr, key=lambda d: -d["z_cam_mm"])[:max(8, len(arr) // 2)]

        low_quota = min(max(1, quota // 2), len(low_pool))
        high_quota = quota - low_quota
        picked_low = _pick_diverse(low_pool, low_quota, selected, "low")
        selected.extend(picked_low)
        picked_high = _pick_diverse(high_pool, high_quota, selected, "high")
        selected.extend(picked_high)
        # 若该 F5 仍有余量未填满，从全池补齐
        if len(picked_low) + len(picked_high) < quota:
            selected.extend(_pick_diverse(arr, quota - len(picked_low) - len(picked_high), selected, "mid"))

    # 若某些 F5 候选较少导致总数不足，从其余 F5 补齐到 num_poses
    if len(selected) < num_poses:
        all_cands = [item for arr in pools.values() for item in arr]
        selected.extend(_pick_diverse(all_cands, num_poses - len(selected), selected, "fill"))

    for i, item in enumerate(selected, 1):
        item["pose_id"] = f"pose_{i:02d}"

    q_start = np.asarray(cfg["home_deg"] if start_q_deg is None else start_q_deg, dtype=float)
    ordered, transitions = _order_poses_safely(kin, q_start, selected, eff_bounds)
    # 排序后重新按执行顺序编号 pose_01..pose_NN
    for i, item in enumerate(ordered, 1):
        item["pose_id"] = f"pose_{i:02d}"
    for i, tr in enumerate(transitions):
        if i == 0:
            tr["from_label"] = "home"
            tr["to_label"] = ordered[0]["pose_id"]
        elif i < len(ordered):
            tr["from_label"] = ordered[i - 1]["pose_id"]
            tr["to_label"] = ordered[i]["pose_id"]
        else:
            tr["from_label"] = ordered[-1]["pose_id"]
            tr["to_label"] = "home"
    return ordered, transitions


def _draw_corners_overlay(
    bgr: np.ndarray,
    spec: BoardSpec,
    corner_ids: np.ndarray | None,
    corners_uv: np.ndarray | None,
    header_lines: list[str],
    *,
    reprojected_uv: np.ndarray | None = None,
) -> np.ndarray:
    vis = bgr.copy()
    if corners_uv is not None and len(corners_uv) > 0:
        pts = np.asarray(corners_uv, dtype=np.float32).reshape(-1, 1, 2)
        if spec.board_type == "checkerboard" and len(pts) == spec.corners[0] * spec.corners[1]:
            cv2.drawChessboardCorners(vis, spec.corners, pts, True)
        else:
            for idx, p in enumerate(corners_uv):
                center = (int(round(p[0])), int(round(p[1])))
                cv2.circle(vis, center, 4, (0, 255, 0), 1, cv2.LINE_AA)
                if corner_ids is not None and idx < len(corner_ids):
                    cv2.putText(vis, str(int(corner_ids[idx])), (center[0] + 4, center[1] - 4),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.35, (0, 255, 0), 1, cv2.LINE_AA)
        # 突出原点角点（0 号），便于肉眼确认跨姿方向一致性
        p0 = (int(round(corners_uv[0, 0])), int(round(corners_uv[0, 1])))
        cv2.circle(vis, p0, 9, (0, 255, 255), 2, cv2.LINE_AA)

    if reprojected_uv is not None and corners_uv is not None and len(reprojected_uv) == len(corners_uv):
        for p_obs, p_proj in zip(corners_uv, reprojected_uv, strict=True):
            po = (int(round(p_obs[0])), int(round(p_obs[1])))
            pp = (int(round(p_proj[0])), int(round(p_proj[1])))
            cv2.drawMarker(vis, pp, (0, 0, 255), cv2.MARKER_CROSS, 9, 1, cv2.LINE_AA)
            cv2.line(vis, po, pp, (255, 0, 255), 1, cv2.LINE_AA)

    for i, text in enumerate(header_lines):
        y = 28 + i * 26
        cv2.putText(vis, text, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(vis, text, (14, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1, cv2.LINE_AA)
    return vis


def _detect_board_with_gemini_live(
    cfg: dict[str, Any],
    spec: BoardSpec,
    out_dir: Path,
    *,
    skip_plane_check: bool = True,
) -> dict[str, Any]:
    """在静止场景下采集 1 帧 Gemini 305 1280×800 RGB，并检测棋盘格锁定 `T_world_board`。"""
    gem_cfg = json.loads(json.dumps(cfg))
    gem_cfg["gemini305"]["profile"] = [1280, 800, 30]
    stream = Gemini305Stream(gem_cfg)
    save_plane = None if skip_plane_check else (out_dir / "startup_plane.npz")
    try:
        stream.start(skip_plane_check=skip_plane_check, save_plane=save_plane, pick_rgb=False)
        frame = None
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            frame = stream.get_latest_frame(max_age_s=1.0)
            if frame is not None:
                break
            time.sleep(0.05)
        if frame is None:
            raise RuntimeError("Failed to read Gemini 305 1280x800 frame")
        bgr, _depth, stamp = frame
        K_gem = np.asarray(stream.K, dtype=float)
        dist_gem = np.asarray(stream.dist, dtype=float)
        T_base_ext = np.asarray(cfg["gemini305"]["calibration"]["T_base_ext"], dtype=float)
        plane_report = stream.plane_report
    finally:
        stream.close()

    cv2.imwrite(str(out_dir / "gemini_board.png"), bgr)
    det = detect_board_corners(bgr, spec)
    if det is None:
        raise RuntimeError("Gemini 305 1280x800 未检测到标定板，请确认标定板平整且无遮挡后重试")
    ids, uv, margin = det
    T_ext_board, rmse = solve_board_pnp(spec, ids, uv, K_gem, dist_gem)
    T_world_board = T_base_ext @ T_ext_board
    # 规整棋盘 Z 轴朝上（或与标称一致）仅记录实际解，不强改旋转
    overlay = _draw_corners_overlay(
        bgr, spec, ids, uv,
        [
            f"Gemini 1280x800 Board Anchor | corners={len(ids)} margin={margin:.1f}px PnP_RMSE={rmse:.2f}px",
            f"Board center (world mm) = ({T_world_board[0,3]:.1f}, {T_world_board[1,3]:.1f}, {T_world_board[2,3]:.1f})",
        ],
    )
    cv2.imwrite(str(out_dir / "gemini_board_overlay.png"), overlay)
    info = {
        "image_file": "gemini_board.png",
        "overlay_file": "gemini_board_overlay.png",
        "image_size": [int(bgr.shape[1]), int(bgr.shape[0])],
        "timestamp_s": float(stamp),
        "K": K_gem.tolist(),
        "dist": dist_gem.tolist(),
        "T_base_ext": T_base_ext.tolist(),
        "corner_ids": ids.tolist(),
        "corners_uv": uv.tolist(),
        "min_margin_px": float(margin),
        "pnp_rmse_px": float(rmse),
        "T_ext_board": T_ext_board.tolist(),
        "T_world_board": T_world_board.tolist(),
        "board_center_world_mm": T_world_board[:3, 3].tolist(),
        "startup_plane": None if plane_report is None else {
            "passed": bool(plane_report.passed),
            "normal_error_deg": float(plane_report.normal_error_deg),
            "offset_error_mm": float(plane_report.offset_error_mm),
            "inlier_ratio": float(plane_report.inlier_ratio),
        },
    }
    (out_dir / "gemini_board.json").write_text(json.dumps(_to_json_ready(info), indent=2), encoding="utf-8")
    return info


def _warmup_wrist(stream: WristCameraStream, frames: int = 5) -> np.ndarray:
    latest = None
    for idx in range(max(1, frames)):
        latest = stream.read_latest(5.0 if idx == 0 else 2.0)
    assert latest is not None
    return latest.bgr


# 只复现 191214 第 338 帧预抓及其邻域，无下探。按录制目标顺序，禁止贪心重排。
LOW338_Q = np.array([-35.824175824, 24.043956044, -17.494505495, 69.230769231, -49.538461538])
LOW338_XY = (341., 180.)
LOW338_YAW = -24.
LOW338_STEPS = (
    ("bridge", (0, -12, 0, 9, 0)),
    ("shoulder_minus8", (0, -8, 0, 0, 0)),
    ("shoulder_minus4", (0, -4, 0, 0, 0)),
    ("reference", (0, 0, 0, 0, 0)),
    ("pan_minus3", (-3, 0, 0, 0, 0)),
    ("from_negative", (0, 0, 0, 0, 0)),
    ("pan_plus3", (3, 0, 0, 0, 0)),
    ("from_positive", (0, 0, 0, 0, 0)),
    ("elbow_minus4", (0, 0, -4, 0, 0)),
    ("elbow_minus2", (0, 0, -2, 0, 0)),
    ("pitch_minus3", (0, 0, 0, -3, 0)),
    ("roll_minus15", (0, 0, 0, 0, -15)),
    ("roll_plus15", (0, 0, 0, 0, 15)),
    ("shoulder_elbow", (0, -10, 8, 2, 0)),
    ("exit", (0, -12, 0, 9, 0)),
)


def plan_low338(cfg, kin, spec, T_world_board, *, bounds=None, min_margin_px=30.,
                exclude_buffer_px=10, **_):
    """低位固定目标序列，现场板位只参与可见性核验，不改变关节目标。"""
    if (spec.board_type != "checkerboard" or spec.corners != (8, 5)
            or not 9.8 <= spec.square_mm <= 10.2 or not 0 <= spec.thickness_mm <= 3):
        raise ValueError("low338 requires a 9x6 checkerboard, 10 mm squares, thickness <=3 mm")
    bounds = kin.bounds if bounds is None else bounds
    home = np.asarray(cfg["home_deg"], dtype=float)
    previous = home
    poses, transitions = [], []
    _, mask = _build_exclude_mask(cfg, max(10, exclude_buffer_px))
    R, center = T_world_board[:3, :3], T_world_board[:3, 3]
    yaw = np.degrees(np.arctan2(R[1, 0], R[0, 0]))
    yaw_error = (yaw - LOW338_YAW + 90) % 180 - 90
    print(f"[low338] center={center.round(2)} mm, yaw error={yaw_error:+.2f} deg")
    table = cfg["geometry"]["table_z_mm"]
    if (not np.isfinite(T_world_board).all() or np.linalg.norm(center[:2] - LOW338_XY) > 12
            or abs(yaw_error) > 6 or abs(center[2] - table - spec.thickness_mm) > 5
            or abs(R[2, 2]) < np.cos(np.deg2rad(6))):
        raise ValueError("low338: check board center, yaw, scale and flatness")
    points = spec.object_points_mm() @ R.T + center
    # 采样整个棋盘外边（含径向畸变），保证最外排黑白格也不被夹指遮挡。
    corners = np.array([[-4.5, -3, 0], [4.5, -3, 0], [4.5, 3, 0], [-4.5, 3, 0]]) * spec.square_mm
    border = np.linspace(corners, np.roll(corners, 1, axis=0), 21).reshape(-1, 3) @ R.T + center
    for index, (role, delta) in enumerate((*LOW338_STEPS, ("home", None)), 1):
        goal = home if delta is None else LOW338_Q + delta
        span = float(np.max(abs(previous - goal)))
        kin.check_step_safety(previous, goal, bounds=bounds, max_step_deg=max(1., span))
        check_observation_clearance(cfg, kin, previous, goal)
        pid = "home" if delta is None else f"pose_{index:02d}"
        transitions.append({"from_label": poses[-1]["pose_id"] if poses else "home",
                            "to_label": pid, "safe": True, "via_home": False, "max_joint_delta_deg": span})
        if delta is None:
            break
        previous = goal
        tool = kin.forward_tool(goal)
        cam = tool @ kin.T_tool_cam
        uv, _ = _project_points(points, cam, kin.K, kin.dist)
        outline, depth = _project_points(border, cam, kin.K, kin.dist)
        margin = corner_margin_px(uv, cfg["image_size"])
        outer = corner_margin_px(outline, cfg["image_size"])
        if (np.min(depth) <= 55 or not np.isfinite(outline).all()
                or outer < 30 or margin < max(30, min_margin_px)):
            raise ValueError(f"{pid} {role}: low338 board out of view (outer margin {outer:.1f}px)")
        region = np.zeros_like(mask)
        cv2.fillConvexPoly(region, cv2.convexHull(np.rint(outline).astype(np.int32)), 255)
        if np.any(region & mask):
            raise ValueError(f"{pid} {role}: low338 board intersects buffered gripper mask")
        poses.append({"pose_id": pid, "role": role, "height_tier": "low", "q_deg": goal,
                      "via_home": False, "f5_deg": float(goal[4]), "z_cam_mm": cam[2, 3],
                      "cam_xyz_mm": cam[:3, 3], "tcp_xyz_mm": kin.forward_tcp(goal)[:3, 3],
                      "tilt_deg": np.degrees(np.arccos(np.clip(-tool[2, 2], -1, 1))),
                      "min_margin_px": margin, "outer_margin_px": outer,
                      "min_envelope_z_mm": kin.minimum_envelope_z_mm(goal)})
    return poses, transitions


def run_capture(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    kin = SO101Kinematics(cfg)
    spec = BoardSpec(
        board_type=args.board_type,
        corners=tuple(args.corners),
        square_mm=float(args.square_mm),
        thickness_mm=float(args.board_thickness_mm),
    )
    spec.validate()
    if args.board_only and (not args.low338 or args.dry_run):
        raise ValueError("--board-only requires --low338 without --dry-run")
    if args.low338 and (args.no_gemini or args.no_return_home or args.num_poses != 15
                        or args.check_bare_table or not .45 <= args.settle_s <= 5
                        or not 0 < args.max_stationary_deg <= .35):
        raise ValueError("low338 requires Gemini, auto-return and standard stability limits")
    planner = plan_low338 if args.low338 else plan_calibration_poses
    guard = partial(check_observation_clearance, cfg, kin) if args.low338 else None

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    out_dir = (
        Path("outputs/wrist-handeye-calib") / f"session-{stamp}"
        if args.out_dir is None else args.out_dir.expanduser().resolve()
    )
    f5_targets = tuple(float(v) for v in args.f5_targets)

    if args.low338:
        if out_dir.exists() and any(out_dir.iterdir()):
            raise ValueError("Use a fresh low338 session directory")
        # 先用标称机位预检，错误的格宽、配置或路径不应触发硬件连接。
        nominal = make_nominal_board_pose(LOW338_XY, cfg["geometry"]["table_z_mm"],
                                          spec.thickness_mm, LOW338_YAW)
        if not args.dry_run:
            planner(cfg, kin, spec, nominal)
    if args.board_only:
        out_dir.mkdir(parents=True, exist_ok=True)
        info = _detect_board_with_gemini_live(cfg, spec, out_dir, skip_plane_check=True)
        if not 0 <= info["pnp_rmse_px"] <= 0.6:
            raise ValueError("Gemini board RMSE exceeds 0.6 px")
        board = np.asarray(info["T_world_board"])
        poses, transitions = planner(cfg, kin, spec, board)
        _print_plan_table(poses, transitions, _summarize_plan(poses, transitions, spec, board), dry_run=True)
        print("[BOARD-ONLY] Gemini only, no arm connection. Plan accepted.")
        return 0

    # ---- 纯离线 dry-run 规划与安全校核 ----
    if args.dry_run:
        T_world_board = make_nominal_board_pose(
            tuple(args.board_xy),
            float(cfg["geometry"]["table_z_mm"]),
            spec.thickness_mm,
            board_yaw_deg=float(args.board_yaw_deg),
        )
        poses, transitions = planner(
            cfg, kin, spec, T_world_board,
            num_poses=int(args.num_poses),
            f5_targets_deg=f5_targets,
            min_margin_px=float(args.min_margin_px),
            exclude_buffer_px=int(args.exclude_buffer_px),
        )
        summary = _summarize_plan(poses, transitions, spec, T_world_board)
        _print_plan_table(poses, transitions, summary, dry_run=True)
        if args.out_dir is not None:
            out_dir.mkdir(parents=True, exist_ok=True)
            (out_dir / "dry_run_plan.json").write_text(
                json.dumps(_to_json_ready({"summary": summary, "poses": poses, "transitions": transitions}), indent=2),
                encoding="utf-8",
            )
            print(f"[DRY-RUN] 规划清单已保存: {out_dir / 'dry_run_plan.json'}")
        return 0

    # ---- 受监护实机采集 ----
    out_dir.mkdir(parents=True, exist_ok=True)
    prev_sigterm = signal.signal(signal.SIGTERM, lambda _s, _f: (_ for _ in ()).throw(KeyboardInterrupt("SIGTERM")))
    arm = SO101ServoBus(cfg, kin)
    wrist = WristCameraStream(cfg["camera"], tuple(cfg["image_size"]), cfg.get("camera_fourcc", "YUYV"))
    gemini_info: dict[str, Any] | None = None
    bounds = kin.bounds
    home_q = np.asarray(cfg["home_deg"], dtype=float)

    try:
        arm.connect()
        bounds = arm.read_joint_bounds()
        arm.check_servo_health()
        actual, ticks = arm.motor_snapshot()
        kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)

        if args.low338:
            if (np.max(abs(actual[:5] - home_q)) > cfg["motion"]["fine_settle_deg"]
                    or abs(ticks["gripper"] - cfg["gripper_ticks"]["open_tick"]) > 10):
                raise RuntimeError("low338 requires an already open, empty gripper at home")
        # 严格复用 observation_start 安全归位路径（低位先单肩抬升再多轴回 home_deg），绝不低位直飞或边移臂边开爪
        prior = before_write = None
        if kin.minimum_envelope_z_mm(actual[:5]) < LOW_START_MM:
            prior, verify_prior = arm.resume_open_pose(
                actual[:5], bounds, step_guard=partial(check_observation_clearance, cfg, kin),
            )
            before_write = verify_prior
        obs_path = observation_path(cfg, kin, bounds, actual[:5], ticks["gripper"], prior=prior)
        if prior is None:
            arm.configure_servo_mode(acceleration=int(cfg["motion"]["acceleration"]))
        if obs_path:
            print(f"[CAPTURE] 按 observation_start 安全路径回到第一观察位 home_deg={np.round(home_q, 2).tolist()} ...")
            execute_observation_path(cfg, kin, arm, bounds, obs_path, lambda: (arm.check_servo_health(), False)[1], before_write)
            if prior is not None:
                arm.configure_servo_mode(acceleration=int(cfg["motion"]["acceleration"]))
        actual, ticks = arm.motor_snapshot()
        home_err = float(np.max(np.abs(actual[:5] - home_q)))
        if home_err > float(cfg["motion"]["fine_settle_deg"]):
            raise RuntimeError(f"Observation 1 home_deg feedback error {home_err:.2f}° exceeds settle tolerance")

        # 仅在 home_deg 静止到位后原地张开夹爪至 open_tick（避免边移臂边开爪）
        open_grip = arm.open_gripper_percent()
        if args.low338 and abs(ticks["gripper"] - cfg["gripper_ticks"]["open_tick"]) > 10:
            raise RuntimeError("low338: gripper drift at home")
        if abs(int(ticks["gripper"]) - int(cfg["gripper_ticks"]["open_tick"])) > 10:
            arm.move_smooth_to(actual[:5], open_grip, bounds, fine=True, z_dir=None, label="handeye_open_at_home")
        time.sleep(0.3)

        # 优先使用首帧 Gemini 305 自动锚定标定板位姿；默认跳过裸桌自检（因桌面已铺设 2.65 mm 棋盘格）
        T_world_board: np.ndarray | None = None
        board_source = "manual_board_xy"
        if not args.no_gemini:
            print("[CAPTURE] 正在采集 1 帧静止 Gemini 305 (1280x800) 以自动锁定棋盘格位姿 ...")
            gemini_info = _detect_board_with_gemini_live(
                cfg, spec, out_dir, skip_plane_check=not bool(args.check_bare_table),
            )
            T_world_board = np.asarray(gemini_info["T_world_board"], dtype=float)
            if args.low338 and not 0 <= gemini_info["pnp_rmse_px"] <= 0.6:
                raise ValueError("Gemini board RMSE exceeds 0.6 px")
            board_source = "gemini_1280x800"
            bc = T_world_board[:3, 3]
            print(f"[CAPTURE] Gemini 锚定棋盘格中心 = ({bc[0]:.1f}, {bc[1]:.1f}, {bc[2]:.1f}) mm "
                  f"(PnP RMSE={gemini_info['pnp_rmse_px']:.2f} px)")

        wrist.start()
        bgr_home = _warmup_wrist(wrist, int(cfg.get("camera_warmup_frames", 5)))
        if T_world_board is None:
            det_home = detect_board_corners(bgr_home, spec)
            if det_home is not None:
                ids_h, uv_h, _ = det_home
                q_home_meas, _ = arm.motor_snapshot()
                T_cam_board, pnp_err = solve_board_pnp(spec, ids_h, uv_h, kin.K, kin.dist)
                T_world_board = kin.forward_camera(q_home_meas[:5]) @ T_cam_board
                board_source = "wrist_home_auto"
                bc = T_world_board[:3, 3]
                print(f"[CAPTURE] 高位腕部自动检测到棋盘格中心 = ({bc[0]:.1f}, {bc[1]:.1f}, {bc[2]:.1f}) mm "
                      f"(PnP RMSE={pnp_err:.2f} px)")
            else:
                T_world_board = make_nominal_board_pose(
                    tuple(args.board_xy),
                    float(cfg["geometry"]["table_z_mm"]),
                    spec.thickness_mm,
                    board_yaw_deg=float(args.board_yaw_deg),
                )
                print(f"[CAPTURE] 回退至手工标称棋盘位置 board_xy={args.board_xy}, yaw={args.board_yaw_deg}°")

        poses, transitions = planner(
            cfg, kin, spec, T_world_board,
            bounds=bounds,
            num_poses=int(args.num_poses),
            f5_targets_deg=f5_targets,
            min_margin_px=float(args.min_margin_px),
            exclude_buffer_px=int(args.exclude_buffer_px),
            start_q_deg=home_q,
        )
        summary = _summarize_plan(poses, transitions, spec, T_world_board)
        _print_plan_table(poses, transitions, summary, dry_run=False)

        captured_records: list[dict[str, Any]] = []
        for idx, pose in enumerate(poses, 1):
            pid = pose["pose_id"]
            arm.check_servo_health()
            via = (home_q,) if pose.get("via_home") else ()
            print(f"[CAPTURE] ({idx}/{len(poses)}) 移动至 {pid}: "
                  f"z_cam={pose['z_cam_mm']:.1f}mm F5={pose['f5_deg']:.1f}° tilt={pose['tilt_deg']:.1f}° ...")
            # 夹爪已在 home_deg 保持全开，标定移动期传 gripper_opening=None 不再同步驱动夹爪
            arm.move_smooth_to(
                pose["q_deg"], None, bounds,
                fine=True, z_dir="auto", via_deg=via, step_guard=guard, label=f"handeye_{pid}",
            )
            time.sleep(float(args.settle_s))

            # 采样前后静止校验，避免编码器微漂或残余振动污染数据
            q_before, ticks_before = arm.motor_snapshot()
            for _ in range(3):
                frame = wrist.read_latest(2.0)
            q_after, ticks_after = arm.motor_snapshot()
            drift_deg = float(np.max(np.abs(q_after[:5] - q_before[:5])))
            if drift_deg > float(args.max_stationary_deg):
                raise RuntimeError(f"{pid} 采样前后关节漂移 {drift_deg:.3f}° > {args.max_stationary_deg}°")
            q_mid = 0.5 * (q_before[:5] + q_after[:5])

            if args.low338:
                guard(q_before[:5], q_after[:5])
                if (np.max(abs(q_mid - pose["q_deg"])) > cfg["motion"]["fine_settle_deg"]
                        or abs(ticks_after["gripper"] - cfg["gripper_ticks"]["open_tick"]) > 10):
                    raise RuntimeError(f"{pid}: low338 feedback mismatch")
            pdir = out_dir / pid
            pdir.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(pdir / "wrist.png"), frame.bgr)
            det = detect_board_corners(frame.bgr, spec)
            if det is None:
                overlay = _draw_corners_overlay(
                    frame.bgr, spec, None, None,
                    [f"{pid} | DETECT FAILED | F5={q_mid[4]:.1f} deg"],
                )
                cv2.imwrite(str(pdir / "corners_overlay.png"), overlay)
                print(f"[CAPTURE] WARN: {pid} 未检测到完整角点，仍已保存原图供排查")
                rec = {
                    "pose_id": pid,
                    "detected": False,
                    "q_target_deg": pose["q_deg"].tolist(),
                    "joints_before_deg": q_before[:5].tolist(),
                    "joints_after_deg": q_after[:5].tolist(),
                    "joints_deg": q_mid.tolist(),
                    "stationary_drift_deg": drift_deg,
                    "timestamp_s": float(frame.timestamp_s),
                    "planned": pose,
                }
            else:
                ids, uv, margin = det
                overlay = _draw_corners_overlay(
                    frame.bgr, spec, ids, uv,
                    [
                        f"{pid} | corners={len(ids)} margin={margin:.1f}px | F5={q_mid[4]:.1f} deg z_cam={pose['z_cam_mm']:.1f}mm",
                        f"q={np.round(q_mid, 2).tolist()} drift={drift_deg:.3f} deg",
                    ],
                )
                cv2.imwrite(str(pdir / "corners_overlay.png"), overlay)
                print(f"[CAPTURE]   OK {pid}: corners={len(ids)}, margin={margin:.1f} px, drift={drift_deg:.3f}°")
                rec = {
                    "pose_id": pid,
                    "detected": True,
                    "q_target_deg": pose["q_deg"].tolist(),
                    "joints_before_deg": q_before[:5].tolist(),
                    "joints_after_deg": q_after[:5].tolist(),
                    "joints_deg": q_mid.tolist(),
                    "ticks_before": ticks_before,
                    "ticks_after": ticks_after,
                    "stationary_drift_deg": drift_deg,
                    "timestamp_s": float(frame.timestamp_s),
                    "corner_ids": ids.tolist(),
                    "corners_uv": uv.tolist(),
                    "min_margin_px": float(margin),
                    "planned": pose,
                }
            (pdir / "joints.json").write_text(json.dumps(_to_json_ready(rec), indent=2), encoding="utf-8")
            captured_records.append(rec)

        if not args.no_return_home:
            print("[CAPTURE] 全部姿态采集完成，平滑回第一观察位 home_deg ...")
            arm.move_smooth_to(home_q, None, bounds, fine=True, z_dir="auto", step_guard=guard, label="handeye_home_end")

        meta = {
            "session_id": out_dir.name,
            "profile": "low338" if args.low338 else "default",
            "captured_at": datetime.now().isoformat(timespec="seconds"),
            "board": spec.to_dict(),
            "board_pose_source": board_source,
            "nominal_T_world_board": T_world_board.tolist(),
            "image_size": list(cfg["image_size"]),
            "K": kin.K.tolist(),
            "dist": kin.dist.tolist(),
            "initial_tool_from_camera": kin.T_tool_cam.tolist(),
            "home_deg": home_q.tolist(),
            "gemini_anchor": gemini_info,
            "plan_summary": summary,
            "transitions": transitions,
            "poses": [
                {
                    "pose_id": r["pose_id"],
                    "detected": r["detected"],
                    "joints_deg": r["joints_deg"],
                    "min_margin_px": r.get("min_margin_px"),
                    "stationary_drift_deg": r["stationary_drift_deg"],
                }
                for r in captured_records
            ],
        }
        (out_dir / "meta.json").write_text(json.dumps(_to_json_ready(meta), indent=2), encoding="utf-8")
        n_ok = sum(1 for r in captured_records if r["detected"])
        print(f"[CAPTURE] 会话已保存: {out_dir}（有效角点姿态 {n_ok}/{len(captured_records)}）")
        return 0 if n_ok >= (len(poses) if args.low338 else 6) else 2
    except BaseException as exc:
        if arm.robot is not None:
            try:
                arm._freeze_after_error(bounds, exc)
            except Exception:
                pass
        raise
    finally:
        signal.signal(signal.SIGTERM, prev_sigterm)
        wrist.close()
        if arm.robot is not None:
            arm.disconnect(disable_torque=False)


def _summarize_plan(
    poses: list[dict[str, Any]],
    transitions: list[dict[str, Any]],
    spec: BoardSpec,
    T_world_board: np.ndarray,
) -> dict[str, Any]:
    zs = [p["z_cam_mm"] for p in poses]
    f5s = sorted({round(p["f5_deg"], 1) for p in poses})
    margins = [p["min_margin_px"] for p in poses]
    tilts = [p["tilt_deg"] for p in poses]
    tier_counts: dict[str, int] = {}
    f5_counts: dict[str, int] = {}
    for p in poses:
        t = str(p.get("height_tier", "unknown"))
        tier_counts[t] = tier_counts.get(t, 0) + 1
        fk = f"{p['f5_deg']:.0f}"
        f5_counts[fk] = f5_counts.get(fk, 0) + 1
    return {
        "num_poses": len(poses),
        "board": spec.to_dict(),
        "board_center_world_mm": T_world_board[:3, 3].tolist(),
        "z_cam_min_mm": float(min(zs)),
        "z_cam_max_mm": float(max(zs)),
        "z_cam_span_mm": float(max(zs) - min(zs)),
        "f5_values_deg": f5s,
        "f5_counts": f5_counts,
        "height_tier_counts": tier_counts,
        "tilt_range_deg": [float(min(tilts)), float(max(tilts))],
        "min_corner_margin_px": float(min(margins)),
        "all_transitions_safe": all(bool(t["safe"]) for t in transitions),
        "num_via_home_transitions": sum(1 for t in transitions if t["via_home"]),
    }


def _print_plan_table(
    poses: list[dict[str, Any]],
    transitions: list[dict[str, Any]],
    summary: dict[str, Any],
    *,
    dry_run: bool,
) -> None:
    tag = "DRY-RUN" if dry_run else "PLAN"
    bc = summary["board_center_world_mm"]
    print(f"[{tag}] 标定板 {summary['board']['board_type']} {summary['board']['corners']} "
          f"(sq={summary['board']['square_mm']:.2f} mm, thick={summary['board']['thickness_mm']:.2f} mm) "
          f"@ world=({bc[0]:.1f}, {bc[1]:.1f}, {bc[2]:.2f}) mm")
    print(f"[{tag}] 共规划 {summary['num_poses']} 姿 | z_cam=[{summary['z_cam_min_mm']:.1f}, {summary['z_cam_max_mm']:.1f}] mm "
          f"(跨度 {summary['z_cam_span_mm']:.1f} mm) | F5 分布={summary['f5_counts']} | "
          f"最小角点边距={summary['min_corner_margin_px']:.1f} px | 全部转移安全={summary['all_transitions_safe']}")
    header = f"  {'ID':7s} {'Tier':5s} {'F5(deg)':>8s} {'z_cam':>7s} {'tilt':>6s} {'margin':>8s} {'cam_xy(mm)':>14s} {'via':>4s}  joints_deg"
    print(header)
    for p in poses:
        via_s = "home" if p.get("via_home") else "-"
        cxy = f"[{p['cam_xyz_mm'][0]:5.1f},{p['cam_xyz_mm'][1]:5.1f}]"
        q_s = ", ".join(f"{v:6.1f}" for v in p["q_deg"])
        print(f"  {p['pose_id']:7s} {p.get('height_tier',''):5s} {p['f5_deg']:8.1f} "
              f"{p['z_cam_mm']:7.1f} {p['tilt_deg']:6.1f} {p['min_margin_px']:7.1f}p {cxy:>14s} {via_s:>4s}  [{q_s}]")


# ==============================================================================
# solve：纯离线 6DoF T_tool_cam 联合非线性优化 + LOO-CV
# ==============================================================================


def _reprojection_residuals(
    T_tool_cam: np.ndarray,
    T_world_board: np.ndarray,
    pose_tools: list[np.ndarray],
    pose_obj_pts: list[np.ndarray],
    pose_obs_uv: list[np.ndarray],
    K: np.ndarray,
    dist: np.ndarray,
) -> tuple[np.ndarray, list[np.ndarray]]:
    """计算全部姿态的重投影残差向量与逐姿态像素误差数组 (M_i, 2)。"""
    per_pose_err: list[np.ndarray] = []
    flat_parts: list[np.ndarray] = []
    R_wb, t_wb = T_world_board[:3, :3], T_world_board[:3, 3]
    for T_wt, obj_local, obs_uv in zip(pose_tools, pose_obj_pts, pose_obs_uv, strict=True):
        pts_w = obj_local @ R_wb.T + t_wb
        T_wc = T_wt @ T_tool_cam
        uv_pred, _ = _project_points(pts_w, T_wc, K, dist)
        err = uv_pred - obs_uv
        per_pose_err.append(err)
        flat_parts.append(err.ravel())
    return np.concatenate(flat_parts), per_pose_err


def _init_board_pose_from_samples(
    pose_tools: list[np.ndarray],
    pose_obj_pts: list[np.ndarray],
    pose_obs_uv: list[np.ndarray],
    T_tool_cam_init: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
) -> np.ndarray:
    """对每姿做单帧 PnP 后旋转平均 + 平移平均，得到稳健的初始 `T_world_board`。"""
    R_sum = np.zeros((3, 3), dtype=float)
    t_list: list[np.ndarray] = []
    for T_wt, obj_local, obs_uv in zip(pose_tools, pose_obj_pts, pose_obs_uv, strict=True):
        ok, rvec, tvec = cv2.solvePnP(
            np.ascontiguousarray(obj_local, dtype=float),
            np.ascontiguousarray(obs_uv, dtype=float),
            K, dist, flags=cv2.SOLVEPNP_ITERATIVE,
        )
        if not ok:
            continue
        T_cb = np.eye(4, dtype=float)
        T_cb[:3, :3] = cv2.Rodrigues(rvec)[0]
        T_cb[:3, 3] = tvec.ravel()
        T_wb = T_wt @ T_tool_cam_init @ T_cb
        R_sum += T_wb[:3, :3]
        t_list.append(T_wb[:3, 3])
    if not t_list:
        raise ValueError("Unable to initialize T_world_board from any calibration pose")
    u, _, vh = np.linalg.svd(R_sum / len(t_list))
    T_init = np.eye(4, dtype=float)
    T_init[:3, :3] = u @ np.diag([1.0, 1.0, np.linalg.det(u @ vh)]) @ vh
    T_init[:3, 3] = np.mean(t_list, axis=0)
    return T_init


def _optimize_handeye_core(
    pose_tools: list[np.ndarray],
    pose_obj_pts: list[np.ndarray],
    pose_obs_uv: list[np.ndarray],
    K: np.ndarray,
    dist: np.ndarray,
    T_tool_cam_init: np.ndarray,
    T_world_board_init: np.ndarray,
    *,
    fix_world_board: bool = False,
) -> tuple[np.ndarray, np.ndarray, dict[str, Any]]:
    """核心 LM/TRf 非线性最小二乘求解 6DoF `T_tool_cam`（可选同步联合优化 `T_world_board`）。"""
    if fix_world_board:
        x0 = _pack_se3(T_tool_cam_init)

        def fun(x: np.ndarray) -> np.ndarray:
            T_tc = _unpack_se3(x)
            res, _ = _reprojection_residuals(T_tc, T_world_board_init, pose_tools, pose_obj_pts, pose_obs_uv, K, dist)
            return res

        fit = least_squares(fun, x0, method="lm", max_nfev=400)
        T_tc = _unpack_se3(fit.x)
        T_wb = T_world_board_init.copy()
    else:
        x0 = np.r_[_pack_se3(T_tool_cam_init), _pack_se3(T_world_board_init)]

        def fun(x: np.ndarray) -> np.ndarray:
            T_tc = _unpack_se3(x[:6])
            T_wb = _unpack_se3(x[6:12])
            res, _ = _reprojection_residuals(T_tc, T_wb, pose_tools, pose_obj_pts, pose_obs_uv, K, dist)
            return res

        fit = least_squares(fun, x0, method="lm", max_nfev=500)
        T_tc = _unpack_se3(fit.x[:6])
        T_wb = _unpack_se3(fit.x[6:12])

    _, per_pose = _reprojection_residuals(T_tc, T_wb, pose_tools, pose_obj_pts, pose_obs_uv, K, dist)
    all_norms = np.concatenate([np.linalg.norm(e, axis=1) for e in per_pose])
    per_pose_rmse = [float(np.sqrt(np.mean(np.sum(e ** 2, axis=1)))) for e in per_pose]
    stats = {
        "success": bool(fit.success),
        "nfev": int(fit.nfev),
        "rmse_px": float(np.sqrt(np.mean(all_norms ** 2))),
        "max_err_px": float(np.max(all_norms)),
        "median_err_px": float(np.median(all_norms)),
        "per_pose_rmse_px": per_pose_rmse,
    }
    return T_tc, T_wb, stats


def transform_delta_mm_deg(T_new: np.ndarray, T_ref: np.ndarray) -> dict[str, Any]:
    """计算 `T_new` 相对 `T_ref` 的平移差（tool 系 mm）与旋转向量差（deg）。"""
    dt = np.asarray(T_new[:3, 3], dtype=float) - np.asarray(T_ref[:3, 3], dtype=float)
    dR = np.asarray(T_ref[:3, :3], dtype=float).T @ np.asarray(T_new[:3, :3], dtype=float)
    rotvec_deg = np.rad2deg(Rotation.from_matrix(dR).as_rotvec())
    return {
        "dt_tool_mm": dt.tolist(),
        "dt_norm_mm": float(np.linalg.norm(dt)),
        "drot_rotvec_deg": rotvec_deg.tolist(),
        "drot_norm_deg": float(np.linalg.norm(rotvec_deg)),
    }


def compute_pcb_center_tool_mm(T_tool_cam: np.ndarray) -> np.ndarray:
    """按 CAD 相机外壳模型推算 PCB 中心在 tool 系下的坐标（mm）。"""
    return np.asarray(T_tool_cam[:3, :3], dtype=float) @ GATE2_PCB_CAM_CENTER_MM + np.asarray(T_tool_cam[:3, 3], dtype=float)


def solve_handeye_from_samples(
    kin: SO101Kinematics,
    samples: list[dict[str, Any]],
    spec: BoardSpec,
    *,
    gemini_T_world_board: np.ndarray | None = None,
    run_loo: bool = True,
) -> dict[str, Any]:
    """从姿态样本列表纯离线联合求解 6DoF `T_tool_cam` 并自动运行留一法交叉验证（LOO-CV）。

    每个 sample 需包含：`pose_id`, `joints_deg`, `corner_ids`, `corners_uv`。
    """
    if len(samples) < 4:
        raise ValueError(f"At least 4 valid calibration poses are required, got {len(samples)}")
    all_obj = spec.object_points_mm()
    pose_ids: list[str] = []
    pose_tools: list[np.ndarray] = []
    pose_obj_pts: list[np.ndarray] = []
    pose_obs_uv: list[np.ndarray] = []
    for sample in samples:
        q = np.asarray(sample["joints_deg"], dtype=float)[:5]
        ids = np.asarray(sample["corner_ids"], dtype=int)
        uv = np.asarray(sample["corners_uv"], dtype=float).reshape(-1, 2)
        if len(ids) != len(uv) or len(ids) < 6:
            raise ValueError(f"Sample {sample.get('pose_id')} has insufficient corners ({len(ids)})")
        pose_ids.append(str(sample["pose_id"]))
        pose_tools.append(kin.forward_tool(q))
        pose_obj_pts.append(all_obj[ids])
        pose_obs_uv.append(uv)

    # 检验姿态旋转多样性（防单姿态退化求解）
    rot_axes = np.array([
        Rotation.from_matrix(pose_tools[0][:3, :3].T @ T[:3, :3]).as_rotvec()
        for T in pose_tools[1:]
    ])
    sv = np.linalg.svd(rot_axes, compute_uv=False)
    if len(sv) < 2 or sv[1] < np.deg2rad(5.0):
        raise ValueError(
            f"Insufficient wrist rotation excitation across poses (2nd singular value {np.rad2deg(sv[1]):.2f}° < 5.0°)"
        )

    T_wb_init = (
        np.asarray(gemini_T_world_board, dtype=float).copy()
        if gemini_T_world_board is not None
        else _init_board_pose_from_samples(pose_tools, pose_obj_pts, pose_obs_uv, kin.T_tool_cam, kin.K, kin.dist)
    )

    # 1. 多姿自由联合求解（T_tool_cam + T_world_board 同时优化，不依赖外置机位偏差）
    T_tc_free, T_wb_free, stats_free = _optimize_handeye_core(
        pose_tools, pose_obj_pts, pose_obs_uv, kin.K, kin.dist,
        kin.T_tool_cam, T_wb_init, fix_world_board=False,
    )

    # 2. 若有 Gemini 锚定棋盘格，则额外求一份固定 T_world_board 的锚定解用于交叉对照
    gemini_anchored: dict[str, Any] | None = None
    if gemini_T_world_board is not None:
        T_wb_gem = np.asarray(gemini_T_world_board, dtype=float)
        T_tc_gem, _, stats_gem = _optimize_handeye_core(
            pose_tools, pose_obj_pts, pose_obs_uv, kin.K, kin.dist,
            T_tc_free, T_wb_gem, fix_world_board=True,
        )
        pcb_gem = compute_pcb_center_tool_mm(T_tc_gem)
        gemini_anchored = {
            "tool_from_camera": T_tc_gem.tolist(),
            "T_world_board_fixed": T_wb_gem.tolist(),
            "rmse_px": stats_gem["rmse_px"],
            "max_err_px": stats_gem["max_err_px"],
            "median_err_px": stats_gem["median_err_px"],
            "per_pose_rmse_px": dict(zip(pose_ids, stats_gem["per_pose_rmse_px"], strict=True)),
            "delta_vs_free_mm_deg": transform_delta_mm_deg(T_tc_gem, T_tc_free),
            "delta_vs_current_mm_deg": transform_delta_mm_deg(T_tc_gem, kin.T_tool_cam),
            "board_delta_free_vs_gemini_mm_deg": transform_delta_mm_deg(T_wb_free, T_wb_gem),
            "pcb_center_tool_mm": pcb_gem.tolist(),
            "pcb_center_x_mm": float(pcb_gem[0]),
        }

    # 重复到达同一目标时整组留出，避免相同目标同时进入训练与验证。
    loo_per_pose: dict[str, float] = {}
    loo_all_sq: list[np.ndarray] = []
    if run_loo and len(samples) >= 5:
        groups = [sample.get("loo_group", i) for i, sample in enumerate(samples)]
        for hold_idx in range(len(samples)):
            train_tools = [pose_tools[j] for j in range(len(samples)) if groups[j] != groups[hold_idx]]
            train_objs = [pose_obj_pts[j] for j in range(len(samples)) if groups[j] != groups[hold_idx]]
            train_uvs = [pose_obs_uv[j] for j in range(len(samples)) if groups[j] != groups[hold_idx]]
            T_tc_k, T_wb_k, _ = _optimize_handeye_core(
                train_tools, train_objs, train_uvs, kin.K, kin.dist,
                T_tc_free, T_wb_free, fix_world_board=False,
            )
            _, hold_err_list = _reprojection_residuals(
                T_tc_k, T_wb_k,
                [pose_tools[hold_idx]], [pose_obj_pts[hold_idx]], [pose_obs_uv[hold_idx]],
                kin.K, kin.dist,
            )
            sq = np.sum(hold_err_list[0] ** 2, axis=1)
            loo_per_pose[pose_ids[hold_idx]] = float(np.sqrt(np.mean(sq)))
            loo_all_sq.append(sq)
        loo_rmse_px = float(np.sqrt(np.mean(np.concatenate(loo_all_sq))))
        loo_max_pose_rmse_px = float(max(loo_per_pose.values()))
    else:
        loo_rmse_px = None
        loo_max_pose_rmse_px = None

    pcb_free = compute_pcb_center_tool_mm(T_tc_free)
    return {
        "solved_at": datetime.now().isoformat(timespec="seconds"),
        "mode": "free_joint_ba",
        "num_poses": len(samples),
        "pose_ids": pose_ids,
        "board": spec.to_dict(),
        "tool_from_camera": T_tc_free.tolist(),
        "T_world_board": T_wb_free.tolist(),
        "rmse_px": stats_free["rmse_px"],
        "max_err_px": stats_free["max_err_px"],
        "median_err_px": stats_free["median_err_px"],
        "per_pose_rmse_px": dict(zip(pose_ids, stats_free["per_pose_rmse_px"], strict=True)),
        "loo_rmse_px": loo_rmse_px,
        "loo_max_pose_rmse_px": loo_max_pose_rmse_px,
        "loo_per_pose_rmse_px": loo_per_pose,
        "delta_vs_current_mm_deg": transform_delta_mm_deg(T_tc_free, kin.T_tool_cam),
        "pcb_center_tool_mm": pcb_free.tolist(),
        "pcb_center_x_mm": float(pcb_free[0]),
        "rotation_singular_values_deg": np.rad2deg(sv).tolist(),
        "gemini_anchored": gemini_anchored,
    }


def _load_session_samples(session_dir: Path, spec: BoardSpec, *, redetect: bool = False) -> tuple[list[dict[str, Any]], np.ndarray | None]:
    meta_path = session_dir / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    gemini_T_wb = None
    gem_anchor = meta.get("gemini_anchor")
    if isinstance(gem_anchor, dict) and gem_anchor.get("T_world_board") is not None:
        gemini_T_wb = np.asarray(gem_anchor["T_world_board"], dtype=float)
    elif (session_dir / "gemini_board.json").is_file():
        gb = json.loads((session_dir / "gemini_board.json").read_text(encoding="utf-8"))
        if gb.get("T_world_board") is not None:
            gemini_T_wb = np.asarray(gb["T_world_board"], dtype=float)

    samples: list[dict[str, Any]] = []
    for pdir in sorted(session_dir.glob("pose_*")):
        jpath = pdir / "joints.json"
        if not jpath.is_file():
            continue
        rec = json.loads(jpath.read_text(encoding="utf-8"))
        img_path = pdir / "wrist.png"
        if redetect or rec.get("corners_uv") is None or rec.get("corner_ids") is None:
            if not img_path.is_file():
                continue
            bgr = cv2.imread(str(img_path))
            det = detect_board_corners(bgr, spec)
            if det is None:
                continue
            ids, uv, margin = det
            rec["corner_ids"] = ids.tolist()
            rec["corners_uv"] = uv.tolist()
            rec["min_margin_px"] = float(margin)
            rec["detected"] = True
        if not rec.get("detected", True):
            continue
        rec.setdefault("pose_id", pdir.name)
        rec["image_path"] = str(img_path) if img_path.is_file() else None
        samples.append(rec)
    return samples, gemini_T_wb


def _low338_metrics(kin, spec, samples, solution):
    """同一终态的原始角点差及扣除编码器微小差异后的差值，仅用于离线比较。"""
    board = np.asarray(solution["T_world_board"])
    camera = np.asarray(solution["tool_from_camera"])
    obj = spec.object_points_mm() @ board[:3, :3].T + board[:3, 3]
    uv, residual, rows = [], [], []
    for sample in samples:
        q = np.asarray(sample["joints_deg"])
        pred, _ = _project_points(obj, kin.forward_tool(q) @ camera, kin.K, kin.dist)
        obs = np.asarray(sample["corners_uv"]).reshape(-1, 2)
        uv.append(obs)
        residual.append(pred - obs)
        rows.append({"pose_id": sample["pose_id"], "role": sample["planned"]["role"],
                     "joints_deg": q.tolist(), "mean_residual_px": residual[-1].mean(0).tolist(),
                     "min_margin_px": corner_margin_px(obs, (1280, 720)),
                     "drift_deg": sample["stationary_drift_deg"]})
    pairs = []
    for i, j in [(5, 7), (3, 5), (3, 7), (0, 14)]:
        pairs.append({"poses": [rows[i]["pose_id"], rows[j]["pose_id"]],
                      "raw_rms_px": float(np.sqrt(np.mean(np.sum((uv[i] - uv[j])**2, axis=1)))),
                      "residual_rms_px": float(np.sqrt(np.mean(np.sum((residual[i] - residual[j])**2, axis=1)))),
                      "delta_deg": (np.array(rows[j]["joints_deg"]) - rows[i]["joints_deg"]).tolist()})
    return {"rows": rows, "pairs": pairs, "loo_target_groups": len({r["loo_group"] for r in samples})}


def run_solve(args: argparse.Namespace) -> int:
    session_dir = args.session_dir.expanduser().resolve()
    cfg = load_config(args.config)
    kin = SO101Kinematics(cfg)
    meta_path = session_dir / "meta.json"
    meta = json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.is_file() else {}
    if args.board_type is None and "board" in meta:
        spec = BoardSpec.from_dict(meta["board"])
    else:
        spec = BoardSpec(
            board_type=args.board_type or DEFAULT_BOARD_TYPE,
            corners=tuple(args.corners),
            square_mm=float(args.square_mm),
            thickness_mm=float(args.board_thickness_mm),
        )
    spec.validate()

    samples, gemini_T_wb = _load_session_samples(session_dir, spec, redetect=bool(args.redetect))
    if args.ignore_gemini:
        gemini_T_wb = None
    diagnostic = meta.get("profile") == "low338"
    if diagnostic:
        if len(samples) != len(LOW338_STEPS) or gemini_T_wb is None:
            raise ValueError("low338 needs 15 complete poses and Gemini anchor; retain incomplete session")
        for idx, (row, (role, delta)) in enumerate(zip(samples, LOW338_STEPS), 1):
            if (row["pose_id"] != f"pose_{idx:02d}" or row["planned"]["role"] != role
                    or not np.allclose(row["q_target_deg"], LOW338_Q + delta)
                    or len(row["corner_ids"]) != 40):
                raise ValueError(f"Inconsistent low338 data at pose {idx}")
            row["loo_group"] = tuple(delta)
    solution = solve_handeye_from_samples(kin, samples, spec, gemini_T_world_board=gemini_T_wb, run_loo=True)
    if diagnostic:
        solution["diagnostic_only"] = True
        solution["low338"] = _low338_metrics(kin, spec, samples, solution)
    solution["session_dir"] = str(session_dir)

    out_path = session_dir / "solution.json" if args.out is None else args.out.expanduser().resolve()
    out_path.write_text(json.dumps(_to_json_ready(solution), indent=2), encoding="utf-8")

    # 若存在原始腕部图像，则输出各姿态重投影叠加图
    T_tc = np.asarray(solution["tool_from_camera"], dtype=float)
    T_wb = np.asarray(solution["T_world_board"], dtype=float)
    all_obj = spec.object_points_mm()
    reproj_dir = session_dir / "reproj_overlays"
    overlays_written = 0
    for sample in samples:
        img_p = sample.get("image_path")
        if not img_p or not Path(img_p).is_file():
            continue
        bgr = cv2.imread(img_p)
        if bgr is None:
            continue
        reproj_dir.mkdir(parents=True, exist_ok=True)
        q = np.asarray(sample["joints_deg"], dtype=float)[:5]
        ids = np.asarray(sample["corner_ids"], dtype=int)
        obs_uv = np.asarray(sample["corners_uv"], dtype=float).reshape(-1, 2)
        pts_w = all_obj[ids] @ T_wb[:3, :3].T + T_wb[:3, 3]
        pred_uv, _ = _project_points(pts_w, kin.forward_tool(q) @ T_tc, kin.K, kin.dist)
        pose_rmse = float(np.sqrt(np.mean(np.sum((pred_uv - obs_uv) ** 2, axis=1))))
        vis = _draw_corners_overlay(
            bgr, spec, ids, obs_uv,
            [
                f"{sample['pose_id']} | reproj RMSE={pose_rmse:.2f} px (overall={solution['rmse_px']:.2f} px)",
                f"F5={q[4]:.1f} deg | GREEN/CORNERS=obs, RED_CROSS=reproj",
            ],
            reprojected_uv=pred_uv,
        )
        cv2.imwrite(str(reproj_dir / f"{sample['pose_id']}_reproj.png"), vis)
        overlays_written += 1

    dt = solution["delta_vs_current_mm_deg"]["dt_tool_mm"]
    dr = solution["delta_vs_current_mm_deg"]["drot_rotvec_deg"]
    print(f"[SOLVE] 完成 {solution['num_poses']} 姿联合求解 -> {out_path}")
    print(f"[SOLVE]   重投影 RMSE = {solution['rmse_px']:.3f} px | max = {solution['max_err_px']:.3f} px | "
          f"LOO RMSE = {solution['loo_rmse_px']:.3f} px")
    print(f"[SOLVE]   ΔT vs 当前配置: dt=({dt[0]:+.2f}, {dt[1]:+.2f}, {dt[2]:+.2f}) mm "
          f"(norm={solution['delta_vs_current_mm_deg']['dt_norm_mm']:.2f} mm), "
          f"drot=({dr[0]:+.2f}, {dr[1]:+.2f}, {dr[2]:+.2f}) deg")
    print(f"[SOLVE]   推算 PCB X 中心 = {solution['pcb_center_x_mm']:.2f} mm (CAD 支架目标 -10.40 ± 1.00 mm)")
    if solution["gemini_anchored"] is not None:
        ga = solution["gemini_anchored"]
        diff_fg = ga["delta_vs_free_mm_deg"]
        print(f"[SOLVE]   Gemini 锚定解对照: RMSE={ga['rmse_px']:.3f} px | "
              f"与自由解差 dt={diff_fg['dt_norm_mm']:.2f} mm, drot={diff_fg['drot_norm_deg']:.2f} deg")
    if overlays_written:
        print(f"[SOLVE]   已生成 {overlays_written} 张重投影叠加图 -> {reproj_dir}")
    return 0


# ==============================================================================
# solve-multisource：零 FK 双指原始网格 + 多轮高/低位棋盘格联合求解（不强制 PCB X）
# ==============================================================================


def _urdf_origin_mm(node: ET.Element) -> tuple[np.ndarray, np.ndarray]:
    origin = node.find("origin")
    if origin is None:
        raise ValueError("Missing <origin> element in URDF node")
    rot = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy", "0 0 0"), sep=" ")).as_matrix()
    pos = np.fromstring(origin.get("xyz", "0 0 0"), sep=" ") * 1000.0
    return rot, pos


def _load_stl_triangles_mm(path: Path) -> np.ndarray:
    dtype = np.dtype([("n", "<3f"), ("p", "<9f"), ("a", "<u2")])
    return np.frombuffer(path.read_bytes(), dtype=dtype, offset=84)["p"].reshape(-1, 3, 3).astype(float)


def _mesh_silhouette_layout(faces: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    verts, tris = np.unique(faces.reshape(-1, 3), axis=0, return_inverse=True)
    tris = tris.reshape(-1, 3)
    normals = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    sides = np.sort(np.stack((tris, np.roll(tris, -1, axis=1)), axis=-1).reshape(-1, 2), axis=1)
    edges, inv, counts = np.unique(sides, axis=0, return_inverse=True, return_counts=True)
    return verts, normals, edges, inv.ravel(), counts


class _DualJawMeshModel:
    """基于 Task 2 URDF 与原始 STL 网格的零 FK 双指轮廓投影器。"""

    def __init__(self, kin: SO101Kinematics) -> None:
        self.kin = kin
        models = CONFIG_DIR.parents[1] / "models" / "so101"
        urdf = ET.parse(CONFIG_DIR.parent / "models" / "so101" / "so101_new_calib.urdf")
        tool_rot, tool_pos = _urdf_origin_mm(urdf.find("joint[@name='gripper_frame_joint']"))
        fixed_node = urdf.find(
            "link[@name='gripper_link']/collision/geometry/mesh[@filename='assets/wrist_roll_follower_so101_v1.stl']/../.."
        )
        fixed_rot, fixed_pos = _urdf_origin_mm(fixed_node)
        fixed_raw = _load_stl_triangles_mm(models / "mujoco" / "assets" / "wrist_roll_follower_so101_v1.stl")
        fixed_mesh = (fixed_raw @ fixed_rot.T + fixed_pos - tool_pos) @ tool_rot
        self.fixed_faces = fixed_mesh[fixed_mesh[:, :, 2].max(axis=1) >= -50.0]
        self.f_verts, self.f_norm, self.f_edges, self.f_inv, self.f_counts = _mesh_silhouette_layout(self.fixed_faces)
        self.fixed_ys = np.arange(500, 706, 2, dtype=float)

        mov_rot, mov_pos = _urdf_origin_mm(urdf.find("link[@name='moving_jaw_so101_v1_link']/collision"))
        self.hinge_rot, self.hinge_pos = _urdf_origin_mm(urdf.find("joint[@name='gripper']"))
        self.tool_rot = tool_rot
        self.tool_pos = tool_pos
        self.hinge_offset = (self.hinge_pos - tool_pos) @ tool_rot
        mov_raw = _load_stl_triangles_mm(models / "mujoco" / "assets" / "moving_jaw_so101_v1.stl")
        mov_local = mov_raw @ mov_rot.T + mov_pos
        mov_ref = (
            mov_local @ Rotation.from_euler("z", 48.0, degrees=True).as_matrix().T @ self.hinge_rot.T
            + self.hinge_pos - tool_pos
        ) @ tool_rot
        sel = mov_ref[:, :, 2].max(axis=1) > -45.0
        self.moving_faces = mov_local[sel]
        self.m_verts, self.m_norm, self.m_edges, self.m_inv, self.m_counts = _mesh_silhouette_layout(self.moving_faces)
        self.moving_ys = np.arange(590, 670, 2, dtype=float)

    def _project_pts(self, pts: np.ndarray, T_tc: np.ndarray) -> np.ndarray:
        cam = (pts - T_tc[:3, 3]) @ T_tc[:3, :3]
        if float(cam[..., 2].min()) <= 18.0:
            raise ValueError("Jaw mesh vertex behind camera plane")
        return cv2.projectPoints(cam.reshape(-1, 3), np.zeros(3), np.zeros(3), self.kin.K, self.kin.dist)[0].reshape(*pts.shape[:-1], 2)

    @staticmethod
    def _edges_to_profile(a: np.ndarray, b: np.ndarray, ys: np.ndarray) -> np.ndarray:
        y = ys[:, None]
        denom = np.where(np.abs(b[1] - a[1]) < 1e-12, 1e-12, b[1] - a[1])
        w = (y - a[1]) / denom
        ok = (w >= 0.0) & (w <= 1.0)
        x = a[0] + w * (b[0] - a[0])
        return np.r_[
            min(float(a[1].min()), float(b[1].min())),
            np.where(ok, x, 9999.0).min(axis=1),
            np.where(ok, x, -9999.0).max(axis=1),
        ]

    def fixed_profile(self, T_tc: np.ndarray) -> np.ndarray:
        signs = ((self.fixed_faces[:, 0] - T_tc[:3, 3]) * self.f_norm).sum(axis=1) > 0.0
        cnt = np.bincount(self.f_inv, np.repeat(signs, 3), minlength=len(self.f_edges))
        ed = self.f_edges[(self.f_counts == 1) | ((cnt > 0) & (cnt < self.f_counts))]
        a, b = self._project_pts(self.f_verts[ed], T_tc).transpose(1, 2, 0)
        return self._edges_to_profile(a, b, self.fixed_ys)

    def moving_profile(self, T_tc: np.ndarray, angle_deg: float) -> np.ndarray:
        rot = Rotation.from_euler("z", angle_deg, degrees=True).as_matrix().T @ self.hinge_rot.T @ self.tool_rot
        orig = (T_tc[:3, 3] - self.hinge_offset) @ rot.T
        signs = ((self.moving_faces[:, 0] - orig) * self.m_norm).sum(axis=1) > 0.0
        cnt = np.bincount(self.m_inv, np.repeat(signs, 3), minlength=len(self.m_edges))
        ed = self.m_edges[(self.m_counts == 1) | ((cnt > 0) & (cnt < self.m_counts))]
        a, b = self._project_pts(self.m_verts[ed] @ rot + self.hinge_offset, T_tc).transpose(1, 2, 0)
        return self._edges_to_profile(a, b, self.moving_ys)


def _extract_mask_profile(mask: np.ndarray, ys: np.ndarray) -> np.ndarray:
    y_idx, _ = np.where(mask)
    rows = ys.astype(int)
    if len(y_idx) == 0 or not np.all(mask[rows].any(axis=1)):
        raise ValueError("Jaw mask does not cover required scanlines")
    w = mask.shape[1]
    return np.r_[
        float(y_idx.min()),
        mask[rows].argmax(axis=1).astype(float),
        (w - 1 - mask[rows, ::-1].argmax(axis=1)).astype(float),
    ]


def _load_jaw_opening_dataset(jaw_dir: Path, holdout_idx: int = 3) -> dict[str, Any]:
    """加载零 FK 空爪分档往返实录（固定指 + 活动指双侧逐行轮廓与 F6 编码器反馈）。"""
    log_path = jaw_dir / "log.jsonl"
    if not log_path.is_file():
        raise FileNotFoundError(f"Missing jaw opening log.jsonl: {log_path}")
    logs = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
    groups: list[list[dict[str, Any]]] = []
    for row in logs:
        if not groups or groups[-1][0]["goal"] != row["goal"]:
            groups.append([])
        groups[-1].append(row)
    stops = [g for g in groups if len(g) >= 6]
    stop_dirs = sorted(p for p in jaw_dir.iterdir() if p.is_dir())
    if len(stops) != len(stop_dirs) or len(stops) < 2:
        raise ValueError(f"Jaw stops mismatch: {len(stops)} log groups vs {len(stop_dirs)} dirs in {jaw_dir}")
    ticks = np.asarray([float(g[-1]["actual"]["gripper"]) for g in stops], dtype=float)
    fixed_ys = np.arange(500, 706, 2, dtype=float)
    moving_ys = np.arange(590, 670, 2, dtype=float)

    fixed_list: list[np.ndarray] = []
    moving_list: list[np.ndarray] = []
    for sdir in stop_dirs:
        imgs = [cv2.imread(str(p)) for p in sorted(sdir.glob("wrist*.png"))]
        if not imgs or any(im is None for im in imgs):
            raise FileNotFoundError(f"Missing wrist*.png in jaw stop dir {sdir}")
        f_obs = []
        m_obs = []
        for im in imgs:
            blue = cv2.inRange(cv2.cvtColor(im, cv2.COLOR_BGR2HSV), (87, 95, 50), (125, 255, 255))
            _, labels, stats, _ = cv2.connectedComponentsWithStats(blue)
            fk = int(labels[545, 530])
            if fk <= 0:
                raise ValueError(f"Fixed jaw seed missing in {sdir}")
            f_obs.append(_extract_mask_profile(labels == fk, fixed_ys))
            mov_ids = [i for i, (x, y, w, h, n) in enumerate(stats) if i > 0 and x > 740 and y >= 400 and n > 5000]
            if len(mov_ids) != 1:
                raise ValueError(f"Expected 1 moving jaw component in {sdir}, found {len(mov_ids)}")
            m_obs.append(_extract_mask_profile(labels == mov_ids[0], moving_ys))
        fixed_list.append(np.median(np.stack(f_obs), axis=0))
        moving_list.append(np.median(np.stack(m_obs), axis=0))

    fs = np.stack(fixed_list)
    ms = np.stack(moving_list)
    if not (0 <= holdout_idx < len(ticks)):
        raise ValueError(f"holdout_idx {holdout_idx} out of range [0, {len(ticks) - 1}]")
    train_ids = [i for i in range(len(ticks)) if i != holdout_idx]
    return {
        "dir": str(jaw_dir),
        "ticks": ticks,
        "fixed_stops": fs,
        "moving_stops": ms,
        "train_ids": train_ids,
        "holdout_idx": int(holdout_idx),
        "fixed_train_median": np.median(fs[train_ids], axis=0),
    }


def _pose_from_local_delta(T_base: np.ndarray, delta6: np.ndarray) -> np.ndarray:
    m = T_base.copy()
    m[:3, 3] = T_base[:3, 3] + delta6[:3]
    m[:3, :3] = T_base[:3, :3] @ Rotation.from_rotvec(np.deg2rad(delta6[3:6])).as_matrix()
    return m


def _local_delta_from_pose(T_base: np.ndarray, T: np.ndarray) -> np.ndarray:
    dt = T[:3, 3] - T_base[:3, 3]
    dr = np.rad2deg(Rotation.from_matrix(T_base[:3, :3].T @ T[:3, :3]).as_rotvec())
    return np.r_[dt, dr]


def _reject_task1_output_path(path: Path) -> Path:
    """解析目标输出路径并在建目录/写文件前严格拒绝 Task 1 基线目录（config/、src/）。"""
    repo_root = Path(__file__).resolve().parents[2]
    resolved = path.expanduser().resolve()
    for forbidden_dir in ((repo_root / "config").resolve(), (repo_root / "src").resolve()):
        if resolved == forbidden_dir or forbidden_dir in resolved.parents:
            raise ValueError(f"Refusing to write inside Task 1 baseline directory: {resolved}")
    return resolved


def solve_multisource_handeye(
    kin: SO101Kinematics,
    *,
    jaw_dir: Path | None,
    cb_session_dirs: list[Path],
    jaw_weight: float = 2.0,
    cb_weights: list[float] | None = None,
    fix_boards: bool = False,
    jaw_holdout_idx: int = 3,
    redetect: bool = False,
) -> dict[str, Any]:
    """多源联合求解 6DoF `T_tool_cam`（零 FK 双指原始网格 + 多轮高/低位棋盘格，不强制 PCB X）。"""
    if jaw_dir is None and not cb_session_dirs:
        raise ValueError("Provide at least one data source (--jaw-dir or --cb-sessions)")
    if cb_weights is None:
        cb_weights = [1.0] * len(cb_session_dirs)
    if len(cb_weights) != len(cb_session_dirs):
        raise ValueError(f"cb_weights length ({len(cb_weights)}) must match cb_session_dirs ({len(cb_session_dirs)})")

    T0 = kin.T_tool_cam.copy()
    jaw_model = _DualJawMeshModel(kin) if jaw_dir is not None else None
    jaw_data = _load_jaw_opening_dataset(jaw_dir, holdout_idx=jaw_holdout_idx) if jaw_dir is not None else None

    cb_sessions: list[dict[str, Any]] = []
    for sdir in cb_session_dirs:
        meta = json.loads((sdir / "meta.json").read_text(encoding="utf-8")) if (sdir / "meta.json").is_file() else {}
        sol_prev = json.loads((sdir / "solution.json").read_text(encoding="utf-8")) if (sdir / "solution.json").is_file() else {}
        board_dict = meta.get("board") or sol_prev.get("board")
        spec = BoardSpec.from_dict(board_dict) if isinstance(board_dict, dict) else BoardSpec()
        samples, T_gem = _load_session_samples(sdir, spec, redetect=redetect)
        if len(samples) < 4:
            raise ValueError(f"Checkerboard session {sdir} has fewer than 4 valid poses ({len(samples)})")
        obj = spec.object_points_mm()[np.asarray([s["corner_ids"] for s in samples], dtype=int)]
        uv = np.asarray([s["corners_uv"] for s in samples], dtype=float)
        tools = np.asarray([kin.forward_tool(np.asarray(s["joints_deg"], dtype=float)[:5]) for s in samples])
        if fix_boards:
            if T_gem is None:
                raise ValueError(f"Session {sdir} missing Gemini anchor required for fix_boards=True")
            T_init_b = np.asarray(T_gem, dtype=float)
        elif "T_world_board" in sol_prev:
            T_init_b = np.asarray(sol_prev["T_world_board"], dtype=float)
        elif T_gem is not None:
            T_init_b = np.asarray(T_gem, dtype=float)
        else:
            T_init_b = _init_board_pose_from_samples(
                list(tools), list(obj), list(uv), T0, kin.K, kin.dist,
            )
        is_diag = bool(
            meta.get("diagnostic_only")
            or meta.get("low338")
            or sol_prev.get("diagnostic_only")
            or sol_prev.get("low338")
        )
        cb_sessions.append({
            "name": sdir.name,
            "dir": str(sdir),
            "spec": spec,
            "samples": samples,
            "obj": obj,
            "uv": uv,
            "tools": tools,
            "T_gem": None if T_gem is None else np.asarray(T_gem, dtype=float),
            "T_init_b": T_init_b,
            "prev_T_tc": np.asarray(sol_prev["tool_from_camera"], dtype=float) if "tool_from_camera" in sol_prev else None,
            "diagnostic_only": is_diag,
        })

    def _jaw_res(T_tc: np.ndarray, ref_ang: float) -> tuple[np.ndarray, np.ndarray]:
        assert jaw_model is not None and jaw_data is not None
        a = jaw_model.fixed_profile(T_tc) - jaw_data["fixed_train_median"]
        ticks = jaw_data["ticks"]
        angles = ref_ang + (ticks - ticks[0]) * 360.0 / 4095.0
        d = np.stack([
            jaw_model.moving_profile(T_tc, float(ang)) - obs
            for ang, obs in zip(angles, jaw_data["moving_stops"], strict=True)
        ])
        return a, d

    def _jaw_vec(T_tc: np.ndarray, ref_ang: float) -> np.ndarray:
        assert jaw_data is not None
        a, d = _jaw_res(T_tc, ref_ang)
        m = d[jaw_data["train_ids"]]
        return np.r_[np.tile(np.r_[a, np.repeat(a[0], 9)], 3), m.ravel(), np.repeat(m[:, 0], 9)]

    def _cb_err(T_tc: np.ndarray, T_wb: np.ndarray, sess: dict[str, Any]) -> np.ndarray:
        rel = np.linalg.inv(sess["tools"] @ T_tc) @ T_wb
        pts = sess["obj"] @ rel[:, :3, :3].transpose(0, 2, 1) + rel[:, None, :3, 3]
        proj = cv2.projectPoints(pts.reshape(-1, 3), np.zeros(3), np.zeros(3), kin.K, kin.dist)[0]
        return proj.reshape(sess["uv"].shape) - sess["uv"]

    # 统一归一化到像素尺度（乘 sqrt(1000 / N_i)），使 soft_l1(f_scale=3.0 px) 对各源尺度一致；
    # jaw_weight / cb_weights 为残差幅值权重（对应代价平方比 jaw_weight^2 : cb_weight^2）。
    jaw_scale = 0.0
    if jaw_data is not None:
        n_jaw = len(_jaw_vec(T0, 47.5))
        jaw_scale = float(jaw_weight) * np.sqrt(1000.0 / max(n_jaw, 1))
    cb_scales = [float(w) * np.sqrt(1000.0 / max(s["uv"].size, 1)) for w, s in zip(cb_weights, cb_sessions, strict=True)]

    def residuals(vec: np.ndarray) -> np.ndarray:
        T_tc = _pose_from_local_delta(T0, vec[:6])
        idx = 6
        blocks: list[np.ndarray] = []
        if jaw_data is not None:
            ref_ang = float(vec[idx])
            idx += 1
            blocks.append(jaw_scale * _jaw_vec(T_tc, ref_ang))
        for sess, sc in zip(cb_sessions, cb_scales, strict=True):
            if fix_boards:
                T_wb = sess["T_gem"]
            else:
                T_wb = _pose_from_local_delta(sess["T_init_b"], vec[idx:idx + 6])
                idx += 6
            blocks.append(sc * _cb_err(T_tc, T_wb, sess).ravel())
        return np.concatenate(blocks)

    # 多初值防局部最优：当前配置、沿支架 X 对齐初值、以及首个已有棋盘解
    inits: list[np.ndarray] = [T0]
    pcb_now = compute_pcb_center_tool_mm(T0)
    T_align = T0.copy()
    T_align[0, 3] += -10.40 - float(pcb_now[0])
    inits.append(T_align)
    for sess in cb_sessions:
        if sess["prev_T_tc"] is not None:
            inits.append(sess["prev_T_tc"])
            break

    best_fit = None
    for init_T in inits:
        d0 = _local_delta_from_pose(T0, init_T)
        x0_parts = [d0]
        if jaw_data is not None:
            x0_parts.append(np.array([47.5]))
        if not fix_boards:
            for _ in cb_sessions:
                x0_parts.append(np.zeros(6, dtype=float))
        x0 = np.concatenate(x0_parts)
        fit = least_squares(
            residuals, x0, loss="soft_l1", f_scale=3.0, x_scale="jac",
            max_nfev=1200,
        )
        if best_fit is None or fit.cost < best_fit.cost:
            best_fit = fit

    assert best_fit is not None and best_fit.success
    if float(np.linalg.norm(best_fit.x[:3])) > 25.0 or float(np.linalg.norm(best_fit.x[3:6])) > 15.0:
        raise RuntimeError(f"Multisource solution diverged outside physical delta bounds: {best_fit.x[:6].tolist()}")
    if jaw_data is not None and not (34.0 <= float(best_fit.x[6]) <= 58.0):
        raise RuntimeError(f"Multisource jaw opening angle diverged: {best_fit.x[6]:.2f} deg")
    T_sol = _pose_from_local_delta(T0, best_fit.x[:6])
    idx = 6
    jaw_summary: dict[str, Any] | None = None
    if jaw_data is not None:
        ref_ang = float(best_fit.x[idx])
        idx += 1
        a, d = _jaw_res(T_sol, ref_ang)
        ho_idx = jaw_data["holdout_idx"]
        jaw_summary = {
            "jaw_dir": jaw_data["dir"],
            "holdout_idx": ho_idx,
            "holdout_tick": float(jaw_data["ticks"][ho_idx]),
            "angle_at_ref_deg": ref_ang,
            "fixed_top_dy_px": float(a[0]),
            "fixed_left_med_dx_px": float(np.median(a[1:104])),
            "fixed_right_med_dx_px": float(np.median(a[104:])),
            "fixed_p95_px": float(np.percentile(np.abs(a[1:]), 95)),
            "moving_train_mae_px": float(np.mean(np.abs(d[jaw_data["train_ids"]]))),
            "moving_holdout_mae_px": float(np.mean(np.abs(d[ho_idx]))),
        }

    cb_reports: list[dict[str, Any]] = []
    all_cb_sq: list[np.ndarray] = []
    total_poses = 0
    for sess in cb_sessions:
        if fix_boards:
            T_wb = sess["T_gem"]
        else:
            T_wb = _pose_from_local_delta(sess["T_init_b"], best_fit.x[idx:idx + 6])
            idx += 6
        err = _cb_err(T_sol, T_wb, sess)
        sq = np.sum(err * err, axis=-1)
        all_cb_sq.append(sq.ravel())
        total_poses += len(sess["samples"])
        anchored_xy_med = None
        anchored_rmse = None
        if sess["T_gem"] is not None:
            err_gem = _cb_err(T_sol, sess["T_gem"], sess)
            anchored_rmse = float(np.sqrt(np.mean(np.sum(err_gem * err_gem, axis=-1))))
            rays = cv2.undistortPoints(sess["uv"].reshape(-1, 1, 2), kin.K, kin.dist).reshape(sess["uv"].shape)
            rays = np.concatenate([rays, np.ones_like(rays[:, :, :1])], axis=2)
            wc = sess["tools"] @ T_sol
            vec = rays @ wc[:, :3, :3].transpose(0, 2, 1)
            pivot = wc[:, None, :3, 3]
            dot = (sess["T_gem"][:3, 3] - pivot) @ sess["T_gem"][:3, 2]
            world = pivot + vec * (dot / (vec @ sess["T_gem"][:3, 2]))[:, :, None]
            gt = sess["obj"] @ sess["T_gem"][:3, :3].T + sess["T_gem"][:3, 3]
            anchored_xy_med = float(np.median(np.linalg.norm((world - gt).mean(axis=1)[:, :2], axis=1)))
        cb_reports.append({
            "name": sess["name"],
            "dir": sess["dir"],
            "num_poses": len(sess["samples"]),
            "rmse_px": float(np.sqrt(np.mean(sq))),
            "anchored_rmse_px": anchored_rmse,
            "anchored_xy_med_mm": anchored_xy_med,
            "T_world_board": T_wb.tolist(),
        })

    overall_cb_rmse = float(np.sqrt(np.mean(np.concatenate(all_cb_sq)))) if all_cb_sq else None
    pcb_tool = compute_pcb_center_tool_mm(T_sol)
    # 仅传入 low338 等诊断会话（无宽激励多姿棋盘会话）时，必须保留 diagnostic_only 禁止写回。
    all_cb_diagnostic = bool(cb_sessions) and all(bool(s["diagnostic_only"]) for s in cb_sessions)
    result: dict[str, Any] = {
        "solved_at": datetime.now().isoformat(timespec="seconds"),
        "mode": "multisource_joint",
        "fix_boards": bool(fix_boards),
        "weights": {"jaw": float(jaw_weight) if jaw_data is not None else 0.0, "cb": [float(w) for w in cb_weights]},
        "num_poses": int(total_poses),
        "tool_from_camera": T_sol.tolist(),
        "rmse_px": overall_cb_rmse,
        "jaw_holdout_mae_px": None if jaw_summary is None else jaw_summary["moving_holdout_mae_px"],
        "jaw_summary": jaw_summary,
        "cb_sessions": cb_reports,
        "delta_vs_current_mm_deg": transform_delta_mm_deg(T_sol, T0),
        "pcb_center_tool_mm": pcb_tool.tolist(),
        "pcb_center_x_mm": float(pcb_tool[0]),
    }
    if all_cb_diagnostic:
        result["diagnostic_only"] = True
    return result


def run_solve_multisource(args: argparse.Namespace) -> int:
    out_path = _reject_task1_output_path(args.out)
    cfg = load_config(args.config)
    kin = SO101Kinematics(cfg)
    cb_dirs = [p.expanduser().resolve() for p in (args.cb_sessions or [])]
    jaw_dir = args.jaw_dir.expanduser().resolve() if args.jaw_dir is not None else None
    solution = solve_multisource_handeye(
        kin,
        jaw_dir=jaw_dir,
        cb_session_dirs=cb_dirs,
        jaw_weight=float(args.jaw_weight),
        cb_weights=list(args.cb_weights) if args.cb_weights is not None else None,
        fix_boards=bool(args.fix_boards),
        jaw_holdout_idx=int(args.jaw_holdout_idx),
        redetect=bool(args.redetect),
    )
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(_to_json_ready(solution), indent=2), encoding="utf-8")
    dt = solution["delta_vs_current_mm_deg"]["dt_tool_mm"]
    dr = solution["delta_vs_current_mm_deg"]["drot_rotvec_deg"]
    print(f"[SOLVE-MS] 完成多源联合求解 -> {out_path}")
    print(f"[SOLVE-MS]   t_tool_cam = {np.round(np.asarray(solution['tool_from_camera'])[:3, 3], 3).tolist()} mm")
    print(f"[SOLVE-MS]   ΔT vs 当前配置: dt=({dt[0]:+.2f}, {dt[1]:+.2f}, {dt[2]:+.2f}) mm, drot=({dr[0]:+.2f}, {dr[1]:+.2f}, {dr[2]:+.2f}) deg")
    if solution["jaw_summary"] is not None:
        js = solution["jaw_summary"]
        print(f"[SOLVE-MS]   零 FK 双指留出 MAE = {js['moving_holdout_mae_px']:.2f} px (训练 {js['moving_train_mae_px']:.2f} px, 固定指 p95={js['fixed_p95_px']:.2f} px)")
    if solution["rmse_px"] is not None:
        print(f"[SOLVE-MS]   棋盘格联合 RMSE = {solution['rmse_px']:.3f} px (共 {solution['num_poses']} 姿)")
    print(f"[SOLVE-MS]   推算 PCB X（仅诊断）= {solution['pcb_center_x_mm']:.2f} mm")
    return 0


# ==============================================================================
# verify：任务导向独立验收（求解自洽 / 零 FK 遮挡安全 / 跨 F5 定位与固定指法向余量）
# ==============================================================================


def _evaluate_gate1(solution: dict[str, Any] | None) -> dict[str, Any]:
    if solution is None:
        return {
            "passed": False,
            "skipped": True,
            "reason": "未提供求解报告（solution.json）；仅直接验收腕部外参文件",
            "rmse_px": None,
            "loo_rmse_px": None,
            "thresholds": {"max_rmse_px": GATE1_MAX_RMSE_PX, "max_loo_rmse_px": GATE1_MAX_LOO_RMSE_PX},
        }
    if solution.get("mode") == "multisource_joint":
        jaw_ho = solution.get("jaw_holdout_mae_px")
        cb_rmse = solution.get("rmse_px")
        cb_list = solution.get("cb_sessions") or []
        num_poses = int(solution.get("num_poses") or 0)
        sess_rmses = [
            float(s["rmse_px"]) for s in cb_list
            if isinstance(s, dict) and s.get("rmse_px") is not None and np.isfinite(float(s["rmse_px"]))
        ]
        min_sess_rmse = min(sess_rmses) if sess_rmses else None
        jaw_ok = (
            jaw_ho is not None
            and np.isfinite(float(jaw_ho))
            and float(jaw_ho) <= GATE1_MULTISOURCE_MAX_JAW_HOLDOUT_MAE_PX
        )
        poses_ok = bool(cb_list) and len(sess_rmses) == len(cb_list) and num_poses >= GATE1_MULTISOURCE_MIN_CB_POSES
        cb_ok = (
            cb_rmse is not None
            and np.isfinite(float(cb_rmse))
            and float(cb_rmse) <= GATE1_MULTISOURCE_MAX_CB_RMSE_PX
        )
        min_sess_ok = (
            min_sess_rmse is not None
            and min_sess_rmse <= GATE1_MULTISOURCE_MAX_MIN_SESSION_RMSE_PX
        )
        passed = jaw_ok and poses_ok and cb_ok and min_sess_ok
        reasons = []
        if not jaw_ok:
            reasons.append(f"zero-FK moving jaw holdout MAE {jaw_ho} > {GATE1_MULTISOURCE_MAX_JAW_HOLDOUT_MAE_PX:.1f} px")
        if not poses_ok:
            reasons.append(f"missing/insufficient chessboard sessions ({len(cb_list)} sessions, {num_poses} < {GATE1_MULTISOURCE_MIN_CB_POSES} poses)")
        if not min_sess_ok:
            reasons.append(f"best chessboard session RMSE {min_sess_rmse} > {GATE1_MULTISOURCE_MAX_MIN_SESSION_RMSE_PX:.1f} px")
        if not cb_ok:
            reasons.append(f"multisource chessboard RMSE {cb_rmse} > {GATE1_MULTISOURCE_MAX_CB_RMSE_PX:.1f} px")
        return {
            "passed": passed,
            "skipped": False,
            "mode": "multisource_joint",
            "rmse_px": None if cb_rmse is None else float(cb_rmse),
            "min_session_rmse_px": min_sess_rmse,
            "loo_rmse_px": None,
            "jaw_holdout_mae_px": None if jaw_ho is None else float(jaw_ho),
            "num_poses": num_poses,
            "reason": "PASS" if passed else "; ".join(reasons),
            "thresholds": {
                "max_jaw_holdout_mae_px": GATE1_MULTISOURCE_MAX_JAW_HOLDOUT_MAE_PX,
                "min_cb_poses": GATE1_MULTISOURCE_MIN_CB_POSES,
                "max_min_session_rmse_px": GATE1_MULTISOURCE_MAX_MIN_SESSION_RMSE_PX,
                "max_cb_rmse_px": GATE1_MULTISOURCE_MAX_CB_RMSE_PX,
            },
        }
    if solution.get("rmse_px") is None:
        return {
            "passed": False,
            "skipped": True,
            "reason": "未提供多姿棋盘格求解报告（solution.json），缺少重投影与 LOO-CV 指标",
            "rmse_px": None,
            "loo_rmse_px": None,
            "thresholds": {"max_rmse_px": GATE1_MAX_RMSE_PX, "max_loo_rmse_px": GATE1_MAX_LOO_RMSE_PX},
        }
    rmse = float(solution["rmse_px"])
    loo = solution.get("loo_rmse_px")
    loo_val = None if loo is None else float(loo)
    rmse_ok = rmse < GATE1_MAX_RMSE_PX
    loo_ok = loo_val is not None and loo_val < GATE1_MAX_LOO_RMSE_PX
    passed = rmse_ok and loo_ok
    reasons = []
    if not rmse_ok:
        reasons.append(f"reproj RMSE {rmse:.3f} px >= {GATE1_MAX_RMSE_PX:.1f} px")
    if not loo_ok:
        reasons.append(f"LOO RMSE {loo_val} >= {GATE1_MAX_LOO_RMSE_PX:.1f} px")
    return {
        "passed": passed,
        "skipped": False,
        "mode": solution.get("mode", "free_joint_ba"),
        "rmse_px": rmse,
        "max_err_px": solution.get("max_err_px"),
        "loo_rmse_px": loo_val,
        "num_poses": solution.get("num_poses"),
        "reason": "PASS" if passed else "; ".join(reasons),
        "thresholds": {"max_rmse_px": GATE1_MAX_RMSE_PX, "max_loo_rmse_px": GATE1_MAX_LOO_RMSE_PX},
    }


def _measure_fixed_jaw(image: np.ndarray, projected: np.ndarray, top_y: float) -> dict:
    """在 1280×720 腕图中独立取固定指蓝色连通域。种子和取样行固定，不追随待验外参。"""
    if image.shape != (720, 1280, 3):
        raise ValueError("expected a 1280x720 BGR wrist frame")
    blue = cv2.inRange(cv2.cvtColor(image, cv2.COLOR_BGR2HSV), (87, 95, 50), (125, 255, 255))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(blue)
    label = labels[545, 530]
    if not label:
        raise ValueError("no blue fixed jaw at reference pixel")
    x, y, width, height, _ = stats[label]
    if not (250 <= x < 500 and 430 <= y <= 520 and 550 <= x + width <= 640 and y + height >= 710):
        raise ValueError("fixed jaw clipped or merged with another object")
    dx = []
    for row in range(490, 705, 2):
        observed = np.flatnonzero(labels[row] == label)
        model = np.flatnonzero(projected[row])
        if len(observed) and len(model):
            dx.append(int(model[0]) - int(observed[0]))
    if len(dx) < 90:
        raise ValueError("insufficient common fixed jaw scanlines")
    return {"top_y_px": int(y), "top_dy_px": float(top_y - y),
            "left_dx_px": float(np.median(dx)), "scanlines": len(dx)}


def evaluate_gate2_zero_fk(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    T_tool_cam: np.ndarray,
    *,
    sample_wrist_image: Path | None = None,
    jaw_images: list[Path] | None = None,
    overlay_out: Path | None = None,
) -> dict[str, Any]:
    """门限 2（零 FK 独立几何核验）：固定指实拍边缘、遮挡覆盖及 CAD 支架 PCB X 中心。"""
    w, h = (int(v) for v in cfg["image_size"])
    with np.load(cfg["geometry"]["clearance_envelope_file"], allow_pickle=False) as env:
        fixed_all = env["fixed_jaw_mm"].astype(float)
        moving_all = env["moving_jaw_open_mm"].astype(float) if "moving_jaw_open_mm" in env else None
        bracket = env["camera_bracket_mm"].astype(float)

    bracket_center = 0.5 * (bracket.min(axis=0) + bracket.max(axis=0))
    cad_bracket_x_mm = float(bracket_center[0])
    pcb_tool = compute_pcb_center_tool_mm(T_tool_cam)
    pcb_x_mm = float(pcb_tool[0])
    pcb_x_err_mm = float(pcb_x_mm - cad_bracket_x_mm)

    # 只取指尖前段（z >= -45 mm，稳定位于腕部相机前方视野内）
    fixed_tip = fixed_all[fixed_all[:, 2] >= -45.0]
    cam_pts = (fixed_tip - T_tool_cam[:3, 3]) @ T_tool_cam[:3, :3]
    in_front = cam_pts[:, 2] > 20.0
    if not np.any(in_front):
        return {
            "passed": False,
            "reason": "Fixed jaw tip projected behind camera",
            "pcb_center_x_mm": pcb_x_mm,
            "cad_bracket_x_mm": cad_bracket_x_mm,
            "pcb_x_err_mm": pcb_x_err_mm,
        }
    uv_all = cv2.projectPoints(cam_pts[in_front], np.zeros(3), np.zeros(3), kin.K, kin.dist)[0].reshape(-1, 2)
    in_img = (uv_all[:, 0] >= 0.0) & (uv_all[:, 0] < w) & (uv_all[:, 1] >= 0.0) & (uv_all[:, 1] < h)
    uv_in = uv_all[in_img]
    if len(uv_in) < 10:
        return {
            "passed": False,
            "reason": "Fixed jaw tip projected outside wrist image",
            "pcb_center_x_mm": pcb_x_mm,
            "cad_bracket_x_mm": cad_bracket_x_mm,
            "pcb_x_err_mm": pcb_x_err_mm,
        }

    poly0 = np.asarray(cfg["wrist_tracker"]["exclude_polygons"][0], dtype=np.float32)
    signed = np.array([cv2.pointPolygonTest(poly0, (float(p[0]), float(p[1])), True) for p in uv_in], dtype=float)
    outside = np.maximum(0.0, -signed)
    p95_outside_px = float(np.percentile(outside, 95))
    max_outside_px = float(np.max(outside))
    inside_3px_frac = float(np.mean(signed >= -GATE2_MAX_FIXED_JAW_P95_OUTSIDE_PX))

    # 遮挡多边形有留边，只用于上面的越界检查。几何残差按原图逐帧计算。
    m_jaw = np.zeros((h, w), dtype=np.uint8)
    hull_f = cv2.convexHull(uv_all.astype(np.float32))
    cv2.fillConvexPoly(m_jaw, np.rint(hull_f * 16).astype(np.int32), 1, shift=4)
    tip_top_uv = uv_in[int(np.argmin(uv_in[:, 1]))]
    images = jaw_images if jaw_images is not None else ([sample_wrist_image] if sample_wrist_image else [])
    measurements = []
    for path in images:
        frame = cv2.imread(str(path)) if path.is_file() else None
        try:
            if frame is None:
                raise ValueError("missing or unreadable image")
            item = _measure_fixed_jaw(frame, m_jaw, tip_top_uv[1])
            ok = (abs(item["top_dy_px"]) <= GATE2_MAX_FIXED_JAW_TOP_DY_PX
                  and abs(item["left_dx_px"]) <= GATE2_MAX_FIXED_JAW_LEFT_DX_PX)
            measurements.append({"image": str(path), **item, "passed": ok})
        except ValueError as exc:
            measurements.append({"image": str(path), "passed": False, "error": str(exc)})
    valid = [item for item in measurements if "error" not in item]
    count_ok = sum(item["passed"] for item in valid)
    top_dy_px = float(np.median([item["top_dy_px"] for item in valid])) if valid else None
    median_left_dx_px = float(np.median([item["left_dx_px"] for item in valid])) if valid else None
    # 所有输入均需可测，至少 80% 同时满足原有顶端和左缘门限，避免正负误差抵消。
    geometry_ok = bool(valid) and len(valid) == len(images) and count_ok * 5 >= len(images) * 4
    if valid and jaw_images is not None:
        sample_wrist_image = Path(max(valid, key=lambda v: max(
            abs(v["top_dy_px"]) / GATE2_MAX_FIXED_JAW_TOP_DY_PX,
            abs(v["left_dx_px"]) / GATE2_MAX_FIXED_JAW_LEFT_DX_PX))["image"])
    dy_text = f"{top_dy_px:+.1f}" if valid else "N/A"

    pcb_ok = abs(pcb_x_err_mm) <= GATE2_PCB_X_TOL_MM
    jaw_out_ok = p95_outside_px <= GATE2_MAX_FIXED_JAW_P95_OUTSIDE_PX
    # 按 2026-12-22 组长决策（#handeye-task-criteria）：
    # Gate 2 硬门限仅保留固定指在腕图遮挡掩膜内（保证腕部跟踪屏蔽安全）；
    # PCB 中心 X 与旧凸包实拍照片通过率保留为辅助诊断字段，不再单独否决候选。
    passed = jaw_out_ok

    reasons = []
    diag_notes = []
    if not jaw_out_ok:
        reasons.append(f"fixed_jaw p95 outside exclude_polygons[0]={p95_outside_px:.2f} px > {GATE2_MAX_FIXED_JAW_P95_OUTSIDE_PX:.1f} px")
    if not pcb_ok:
        diag_notes.append(f"[diag] PCB X={pcb_x_mm:.2f} mm (CAD {cad_bracket_x_mm:.2f} ± {GATE2_PCB_X_TOL_MM:.1f} mm, err={pcb_x_err_mm:+.2f} mm)")
    if images and not geometry_ok:
        diag_notes.append(f"[diag] fixed jaw photos: {len(valid)}/{len(images)} measurable, {count_ok} within limits")

    # 生成类似 jaw_tips_wrist_bottom_zoom 的直觉叠加图（白=exclude_polygons，红=旧配置，黄=候选新解）
    overlay_saved = None
    if overlay_out is not None:
        canvas = None
        if sample_wrist_image is not None and sample_wrist_image.is_file():
            canvas = cv2.imread(str(sample_wrist_image))
        if canvas is None or canvas.shape != (h, w, 3):
            canvas = np.full((h, w, 3), 28, dtype=np.uint8)
        if valid:
            observed = cv2.inRange(cv2.cvtColor(canvas, cv2.COLOR_BGR2HSV), (87, 95, 50), (125, 255, 255))
            _, labels = cv2.connectedComponents(observed)
            outline = (labels == labels[545, 530]).astype(np.uint8)
            contours, _ = cv2.findContours(outline, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(canvas, contours, -1, (0, 255, 0), 2)
        for poly in cfg["wrist_tracker"].get("exclude_polygons", ()):
            cv2.polylines(canvas, [np.rint(np.asarray(poly, dtype=float)).astype(np.int32)], True, (255, 255, 255), 2, cv2.LINE_AA)

        def _draw_jaws(T_tc: np.ndarray, col: tuple[int, int, int]) -> None:
            for pts_j in (fixed_tip, moving_all[moving_all[:, 2] >= -45.0] if moving_all is not None else None):
                if pts_j is None:
                    continue
                cp = (pts_j - T_tc[:3, 3]) @ T_tc[:3, :3]
                keep = cp[:, 2] > 20.0
                if not np.any(keep):
                    continue
                uv_j = cv2.projectPoints(cp[keep], np.zeros(3), np.zeros(3), kin.K, kin.dist)[0].reshape(-1, 2)
                hull_j = cv2.convexHull(np.rint(uv_j).astype(np.int32))
                cv2.polylines(canvas, [hull_j], True, col, 2, cv2.LINE_AA)

        _draw_jaws(kin.T_tool_cam, (0, 0, 255))       # 红色 = 当前配置文件中的旧 T_tool_cam
        _draw_jaws(T_tool_cam, (0, 255, 255))         # 黄色 = 待验收的新 T_tool_cam
        crop = canvas[max(0, h - 340):h, max(0, 240):min(w, 1270)].copy()
        verdict_s = "PASS" if passed else "FAIL"
        cv2.putText(
            crop,
            f"Gate2 [{verdict_s}] PCB_X={pcb_x_mm:.2f}mm (CAD {cad_bracket_x_mm:.2f}) | p95_out={p95_outside_px:.2f}px median dy={dy_text}px",
            (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2, cv2.LINE_AA,
        )
        cv2.putText(
            crop,
            "GREEN=photo | WHITE=exclusion | RED=current | YELLOW=candidate | worst photo",
            (10, 52), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (220, 220, 220), 1, cv2.LINE_AA,
        )
        overlay_out.parent.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(overlay_out), crop)
        overlay_saved = str(overlay_out)

    return {
        "passed": passed,
        "reason": "PASS" if passed else "; ".join(reasons),
        "diagnostics": diag_notes,
        "pcb_x_diagnostic_ok": pcb_ok,
        "photo_diagnostic_ok": geometry_ok if images else None,
        "pcb_center_tool_mm": pcb_tool.tolist(),
        "pcb_center_x_mm": pcb_x_mm,
        "cad_bracket_x_mm": cad_bracket_x_mm,
        "pcb_x_err_mm": pcb_x_err_mm,
        "fixed_jaw_p95_outside_px": p95_outside_px,
        "fixed_jaw_max_outside_px": max_outside_px,
        "fixed_jaw_inside_3px_frac": inside_3px_frac,
        "fixed_jaw_tip_top_uv": tip_top_uv.tolist(),
        "fixed_jaw_top_dy_px": top_dy_px,
        "fixed_jaw_left_edge_dx_px": median_left_dx_px,
        "reference": "task_oriented_v2",
        "photos": measurements,
        "photos_passed": count_ok,
        "overlay_image": str(sample_wrist_image) if sample_wrist_image else None,
        "overlay_path": overlay_saved,
        "thresholds": {
            "pcb_x_tol_mm": GATE2_PCB_X_TOL_MM,
            "max_p95_outside_px": GATE2_MAX_FIXED_JAW_P95_OUTSIDE_PX,
            "min_photo_pass_fraction": 0.8,
            "max_top_dy_px": GATE2_MAX_FIXED_JAW_TOP_DY_PX,
            "max_left_dx_px": GATE2_MAX_FIXED_JAW_LEFT_DX_PX,
        },
    }


def fit_wrist_cube_3d_self_contained(
    bgr: np.ndarray,
    K: np.ndarray,
    dist: np.ndarray,
    T_base_cam: np.ndarray,
    z_top_mm: float,
    init_xy_mm: np.ndarray,
    init_yaw_deg: float,
    hsv_ranges: list,
    allowed_mask: np.ndarray,
    *,
    cube_edge_mm: float = 40.0,
) -> dict[str, Any] | None:
    """独立自包含 8 顶点 3D 立方体投影轮廓拟合（不依赖 wrist_tracker 内部实现，仅复用 cube_model_rgbd）。"""
    h, w = bgr.shape[:2]
    mask = color_mask(bgr, hsv_ranges) & allowed_mask
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

    p_init = (np.array([init_xy_mm[0], init_xy_mm[1], z_top_mm], dtype=float) - T_base_cam[:3, 3]) @ T_base_cam[:3, :3]
    if p_init[2] <= 20.0:
        return None
    uv_init = cv2.projectPoints(p_init[None], np.zeros(3), np.zeros(3), K, dist)[0].ravel()
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    valid_cnts = [c for c in contours if cv2.contourArea(c) >= 400.0]
    if not valid_cnts:
        return None
    best_cnt = min(valid_cnts, key=lambda c: float(np.linalg.norm(np.mean(c[:, 0, :], axis=0) - uv_init)))
    cm = np.zeros_like(mask)
    cv2.drawContours(cm, [best_cnt], -1, 255, -1)

    excl_near = cv2.dilate((allowed_mask == 0).astype(np.uint8), np.ones((7, 7), dtype=np.uint8)) > 0
    m_bin = (cm > 0) & (allowed_mask > 0)
    ys, xs = np.nonzero(m_bin)
    if len(xs) < 100:
        return None
    pad = 64
    x0, x1 = max(0, int(xs.min()) - pad), min(w, int(xs.max()) + pad)
    y0, y1 = max(0, int(ys.min()) - pad), min(h, int(ys.max()) + pad)
    m_sub = m_bin[y0:y1, x0:x1].astype(np.uint8)
    a_sub = allowed_mask[y0:y1, x0:x1] > 0
    en_sub = excl_near[y0:y1, x0:x1]
    K_sub = K.copy()
    K_sub[0, 2] -= x0
    K_sub[1, 2] -= y0
    sh, sw = m_sub.shape

    horiz = (m_sub[:, 1:] != m_sub[:, :-1]) & ~(en_sub[:, 1:] | en_sub[:, :-1])
    vert = (m_sub[1:, :] != m_sub[:-1, :]) & ~(en_sub[1:, :] | en_sub[:-1, :])
    yh, xh = np.nonzero(horiz)
    yv, xv = np.nonzero(vert)
    pairs = np.vstack((np.column_stack((xh + 0.5, yh)), np.column_stack((xv, yv + 0.5))))
    if len(pairs) < 20:
        return None
    pick = np.linspace(0, len(pairs) - 1, min(72, len(pairs)), dtype=int)
    observed = [tuple(p) for p in pairs[pick].tolist()]

    def _eval_iou(x: float, y: float, yaw: float) -> float:
        hull, _ = project_cube_silhouette(
            np.array([x, y, z_top_mm], dtype=float), yaw, K_sub, dist, T_base_cam, cube_edge_mm=cube_edge_mm,
        )
        proj = np.zeros((sh, sw), dtype=np.uint8)
        cv2.fillConvexPoly(proj, np.rint(hull * 16.0).astype(np.int32), 1, shift=4)
        p_bin = (proj > 0) & a_sub
        inter = int(np.count_nonzero(p_bin & (m_sub > 0)))
        union = int(np.count_nonzero(p_bin | (m_sub > 0)))
        return inter / max(1, union)

    # 粗搜索 ±8 mm 覆盖未标定偏差
    best = (-1.0, float(init_xy_mm[0]), float(init_xy_mm[1]), float(init_yaw_deg))
    for dx in (-8.0, -4.0, 0.0, 4.0, 8.0):
        for dy in (-8.0, -4.0, 0.0, 4.0, 8.0):
            for dyaw in (-6.0, 0.0, 6.0):
                sc = _eval_iou(init_xy_mm[0] + dx, init_xy_mm[1] + dy, init_yaw_deg + dyaw)
                if sc > best[0]:
                    best = (sc, float(init_xy_mm[0] + dx), float(init_xy_mm[1] + dy), float(init_yaw_deg + dyaw))

    # Gauss-Newton 边缘带符号距离亚像素精修
    params = np.array([best[1], best[2], best[3]], dtype=float)
    steps = np.array([0.05, 0.05, 0.10], dtype=float)

    def _distances(p: np.ndarray) -> np.ndarray:
        hull, _ = project_cube_silhouette(
            np.array([p[0], p[1], z_top_mm], dtype=float), p[2], K_sub, dist, T_base_cam, cube_edge_mm=cube_edge_mm,
        )
        return np.fromiter((cv2.pointPolygonTest(hull, pt, True) for pt in observed), dtype=float, count=len(observed))

    for _ in range(8):
        errs = _distances(params)
        jac = np.column_stack([_distances(params + s) - errs for s in np.diag(steps)]) / steps
        weights = 1.0 / np.maximum(1.0, np.abs(errs) / 1.5)
        delta = np.linalg.solve((jac.T * weights) @ jac + 0.02 * np.eye(3), jac.T @ (weights * errs))
        params -= np.clip(delta, -4.0, 4.0)
        if float(np.max(np.abs(delta))) < 0.02:
            break
    iou_gn = _eval_iou(params[0], params[1], params[2])
    if iou_gn < best[0] - 0.01:
        params = np.array([best[1], best[2], best[3]], dtype=float)
        iou_gn = best[0]
    return {
        "xy_mm": params[:2],
        "yaw_deg": float(params[2] % 90.0),
        "iou": float(iou_gn),
    }


def _resolve_default_history_runs(repo_root: Path) -> list[Path]:
    runs_root = repo_root / "outputs" / "task2-so101-runs"
    found: list[Path] = []
    if not runs_root.is_dir():
        return found
    for pattern in GATE3_DEFAULT_RUN_PATTERNS:
        matches = sorted(runs_root.glob(pattern))
        if matches:
            found.append(matches[-1])
    return found


def evaluate_gate3_historical_runs(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    T_tool_cam: np.ndarray,
    run_dirs: list[Path],
    *,
    frames_per_run: int = 3,
) -> dict[str, Any]:
    """门限 3（任务导向跨 F5 历史蓝块核验）：独立 3D 轮廓定位精度 + 实机 2.5 mm 门卫 + 固定指外法向有符号余量。"""
    thresholds = {
        "max_xy_err_mm": GATE3_MAX_XY_ERR_MM,
        "max_frame_xy_err_mm": GATE3_MAX_FRAME_XY_ERR_MM,
        "min_fixed_normal_mm": GATE3_MIN_FIXED_NORMAL_MM,
        "max_fixed_normal_mm": GATE3_MAX_FIXED_NORMAL_MM,
        "min_runs": GATE3_MIN_RUNS,
        "min_f5_span_deg": GATE3_MIN_F5_SPAN_DEG,
    }
    if not run_dirs:
        return {
            "passed": False,
            "reason": "未找到用于跨 F5 验收的历史实录目录",
            "runs": [],
            "max_run_median_err_mm": None,
            "max_frame_err_mm": None,
            "min_fixed_normal_mm": None,
            "max_fixed_normal_mm": None,
            "thresholds": thresholds,
        }
    w, h = (int(v) for v in cfg["image_size"])
    allowed = np.full((h, w), 255, dtype=np.uint8)
    for poly in cfg["wrist_tracker"].get("exclude_polygons", ()):
        cv2.fillPoly(allowed, [np.rint(np.asarray(poly, dtype=float)).astype(np.int32)], 0)
    hsv_ranges = cfg["wrist_tracker"]["hsv"]
    cube_edge = float(cfg["wrist_tracker"].get("cube_edge_mm", 40.0))

    run_reports: list[dict[str, Any]] = []
    all_medians: list[float] = []
    all_frame_errs: list[float] = []
    all_fixed_normals: list[float] = []
    f5_seen: list[float] = []

    for rdir in run_dirs:
        log_path = rdir / "motion.jsonl"
        if not log_path.is_file():
            run_reports.append({"run": rdir.name, "passed": False, "reason": "missing motion.jsonl", "frames": []})
            continue
        rows = [json.loads(line) for line in log_path.read_text(encoding="utf-8").splitlines() if line.strip()]
        cands = [
            r for r in rows
            if r.get("event") == "descent"
            and r.get("raw_bmp")
            and r.get("gemini_mm") is not None
            and r.get("q_image_deg") is not None
        ]
        if not cands:
            cands = [
                r for r in rows
                if r.get("event") == "pick_sample"
                and r.get("raw_bmp")
                and r.get("gemini_mm") is not None
                and r.get("q_image_deg") is not None
            ]
        if not cands:
            run_reports.append({"run": rdir.name, "passed": False, "reason": "no paired frames", "frames": []})
            continue

        k = max(1, min(int(frames_per_run), len(cands)))
        if k == 1:
            pick_indices = [len(cands) - 1]
        else:
            pick_indices = sorted({int(round(i)) for i in np.linspace(len(cands) // 4, len(cands) - 1, k)})

        frame_results: list[dict[str, Any]] = []
        for idx in pick_indices:
            row = cands[idx]
            bmp_path = Path(row["raw_bmp"])
            if not bmp_path.is_file():
                # 允许从 rdir/wrist/<basename> 相对恢复
                alt = rdir / "wrist" / bmp_path.name
                if alt.is_file():
                    bmp_path = alt
                else:
                    continue
            bgr = cv2.imread(str(bmp_path))
            if bgr is None:
                continue
            q = np.asarray(row["q_image_deg"], dtype=float)[:5]
            q_act = np.asarray(row.get("joint_deg") or row["q_image_deg"], dtype=float)[:5]
            g_mm = np.asarray(row["gemini_mm"], dtype=float)
            z_top = float(row.get("tracking_top_z_mm") or g_mm[2])
            g_yaw = float(row.get("gemini_yaw_deg") or row.get("wrist_yaw_deg") or 0.0)
            T_cam = kin.forward_tool(q) @ T_tool_cam
            fit = fit_wrist_cube_3d_self_contained(
                bgr, kin.K, kin.dist, T_cam, z_top, g_mm[:2], g_yaw, hsv_ranges, allowed, cube_edge_mm=cube_edge,
            )
            if fit is None:
                continue
            dxy = fit["xy_mm"] - g_mm[:2]
            err_mm = float(np.linalg.norm(dxy))
            trg = kin.jaw_target(q_act, g_mm, g_yaw)
            fn_mm = float(np.dot(dxy, np.asarray(trg.fixed_normal_xy, dtype=float)))
            frame_results.append({
                "sample_id": row.get("sample_id"),
                "f5_deg": float(q[4]),
                "wrist_3d_xy_mm": fit["xy_mm"].tolist(),
                "gemini_xy_mm": g_mm[:2].tolist(),
                "delta_xy_mm": dxy.tolist(),
                "xy_err_mm": err_mm,
                "fixed_normal_signed_mm": fn_mm,
                "iou": fit["iou"],
            })
            f5_seen.append(float(q[4]))
            all_frame_errs.append(err_mm)
            all_fixed_normals.append(fn_mm)

        if len(frame_results) != len(pick_indices):
            run_reports.append({
                "run": rdir.name,
                "passed": False,
                "reason": f"incomplete frames: {len(frame_results)}/{len(pick_indices)} valid",
                "frames": frame_results,
            })
            continue
        med_err = float(np.median([f["xy_err_mm"] for f in frame_results]))
        max_err = float(np.max([f["xy_err_mm"] for f in frame_results]))
        min_fn = float(np.min([f["fixed_normal_signed_mm"] for f in frame_results]))
        max_fn = float(np.max([f["fixed_normal_signed_mm"] for f in frame_results]))
        med_f5 = float(np.median([f["f5_deg"] for f in frame_results]))
        all_medians.append(med_err)
        run_ok = (
            med_err < GATE3_MAX_XY_ERR_MM
            and max_err < GATE3_MAX_FRAME_XY_ERR_MM
            and min_fn >= GATE3_MIN_FIXED_NORMAL_MM
            and max_fn <= GATE3_MAX_FIXED_NORMAL_MM
        )
        run_reports.append({
            "run": rdir.name,
            "passed": run_ok,
            "median_f5_deg": med_f5,
            "median_xy_err_mm": med_err,
            "max_xy_err_mm": max_err,
            "min_fixed_normal_mm": min_fn,
            "max_fixed_normal_mm": max_fn,
            "frames": frame_results,
        })

    f5_span_deg = float(max(f5_seen) - min(f5_seen)) if len(f5_seen) >= 2 else 0.0
    max_run_med = float(max(all_medians)) if all_medians else None
    max_frame = float(max(all_frame_errs)) if all_frame_errs else None
    min_fn_all = float(min(all_fixed_normals)) if all_fixed_normals else None
    max_fn_all = float(max(all_fixed_normals)) if all_fixed_normals else None
    all_runs_ok = len(run_reports) >= GATE3_MIN_RUNS and all(bool(r["passed"]) for r in run_reports)
    f5_span_ok = f5_span_deg >= GATE3_MIN_F5_SPAN_DEG
    passed = (
        all_runs_ok
        and f5_span_ok
        and max_run_med is not None and max_run_med < GATE3_MAX_XY_ERR_MM
        and max_frame is not None and max_frame < GATE3_MAX_FRAME_XY_ERR_MM
        and min_fn_all is not None and min_fn_all >= GATE3_MIN_FIXED_NORMAL_MM
        and max_fn_all is not None and max_fn_all <= GATE3_MAX_FIXED_NORMAL_MM
    )
    if passed:
        reason = "PASS"
    else:
        issues: list[str] = []
        if len(run_reports) < GATE3_MIN_RUNS:
            issues.append(f"有效实录数不足 ({len(run_reports)} < {GATE3_MIN_RUNS})")
        if not f5_span_ok:
            issues.append(f"跨 F5 覆盖不足 ({f5_span_deg:.1f}° < {GATE3_MIN_F5_SPAN_DEG:.1f}°)")
        bad = [
            f"{r['run']}(med={r.get('median_xy_err_mm'):.2f}mm,max={r.get('max_xy_err_mm'):.2f}mm,fn=[{r.get('min_fixed_normal_mm'):+.2f},{r.get('max_fixed_normal_mm'):+.2f}])"
            if r.get("median_xy_err_mm") is not None else f"{r['run']}({r.get('reason')})"
            for r in run_reports if not r["passed"]
        ]
        if bad:
            issues.append(
                f"跨 F5 历史实录超限 (med<{GATE3_MAX_XY_ERR_MM:.1f}, max<{GATE3_MAX_FRAME_XY_ERR_MM:.1f}, "
                f"fn∈[{GATE3_MIN_FIXED_NORMAL_MM:+.1f},{GATE3_MAX_FIXED_NORMAL_MM:+.1f}] mm): " + ", ".join(bad)
            )
        reason = "; ".join(issues)

    return {
        "passed": passed,
        "reason": reason,
        "f5_span_deg": f5_span_deg,
        "max_run_median_err_mm": max_run_med,
        "max_frame_err_mm": max_frame,
        "min_fixed_normal_mm": min_fn_all,
        "max_fixed_normal_mm": max_fn_all,
        "runs": run_reports,
        "thresholds": thresholds,
    }


def verify_calibration(
    cfg: dict[str, Any],
    kin: SO101Kinematics,
    T_tool_cam: np.ndarray,
    *,
    solution: dict[str, Any] | None = None,
    run_dirs: list[Path] | None = None,
    sample_wrist_image: Path | None = None,
    overlay_out: Path | None = None,
    frames_per_run: int = 3,
) -> dict[str, Any]:
    """执行任务导向独立验收并返回结构化报告。"""
    repo_root = Path(__file__).resolve().parents[2]
    resolved_runs = _resolve_default_history_runs(repo_root) if run_dirs is None else list(run_dirs)
    photos = None
    if solution and solution.get("pose_ids"):
        folder = solution.get("session_dir")
        photos = [Path(folder) / pid / "wrist.png" for pid in solution["pose_ids"]] if folder else []
    g1 = _evaluate_gate1(solution)
    g2 = evaluate_gate2_zero_fk(cfg, kin, T_tool_cam, sample_wrist_image=sample_wrist_image,
                                jaw_images=photos, overlay_out=overlay_out)
    g3 = evaluate_gate3_historical_runs(cfg, kin, T_tool_cam, resolved_runs, frames_per_run=frames_per_run)
    if solution is None:
        # 直接验收腕部外参文件（--wrist-camera）时无求解器报告，按任务安全门（Gate 2 遮挡 + Gate 3 跨 F5 与法向）判总览；
        # 写回 apply 时仍强校验 Gate 1 存在且通过。
        overall = bool(g2["passed"] and g3["passed"])
    else:
        overall = bool(g1["passed"] and g2["passed"] and g3["passed"])
    return {
        "verified_at": datetime.now().isoformat(timespec="seconds"),
        "passed": overall,
        "candidate_tool_from_camera": np.asarray(T_tool_cam, dtype=float).tolist(),
        "delta_vs_current_mm_deg": transform_delta_mm_deg(T_tool_cam, kin.T_tool_cam),
        "gate1_chessboard": g1,
        "gate2_zero_fk_geometry": g2,
        "gate3_historical_cross_f5": g3,
    }


def _print_verify_summary(report: dict[str, Any]) -> None:
    overall = "PASS" if report["passed"] else "REJECT"
    print(f"================ 腕部手眼标定任务导向验收 [{overall}] ================")
    g1 = report["gate1_chessboard"]
    g2 = report["gate2_zero_fk_geometry"]
    g3 = report["gate3_historical_cross_f5"]
    g1_rmse = f"{g1['rmse_px']:.3f}" if g1.get("rmse_px") is not None else "N/A"
    g1_loo = f"{g1['loo_rmse_px']:.3f}" if g1.get("loo_rmse_px") is not None else "N/A"
    g1_jaw = f"{g1['jaw_holdout_mae_px']:.2f}" if g1.get("jaw_holdout_mae_px") is not None else "N/A"
    g3_max = f"{g3['max_run_median_err_mm']:.2f}" if g3.get("max_run_median_err_mm") is not None else "N/A"
    g3_fmax = f"{g3['max_frame_err_mm']:.2f}" if g3.get("max_frame_err_mm") is not None else "N/A"
    g3_fn_lo = f"{g3['min_fixed_normal_mm']:+.2f}" if g3.get("min_fixed_normal_mm") is not None else "N/A"
    g3_fn_hi = f"{g3['max_fixed_normal_mm']:+.2f}" if g3.get("max_fixed_normal_mm") is not None else "N/A"
    g2_pcb = f"{g2['pcb_center_x_mm']:.2f}" if g2.get("pcb_center_x_mm") is not None else "N/A"
    g2_cad = f"{g2['cad_bracket_x_mm']:.2f}" if g2.get("cad_bracket_x_mm") is not None else "N/A"
    g2_out = f"{g2['fixed_jaw_p95_outside_px']:.2f}" if g2.get("fixed_jaw_p95_outside_px") is not None else "N/A"
    g2_dy = f"{g2['fixed_jaw_top_dy_px']:+.1f}" if g2.get("fixed_jaw_top_dy_px") is not None else "N/A"
    if g1.get("mode") == "multisource_joint":
        print(f"  [Gate 1 · 多源自洽性]   {'PASS' if g1['passed'] else 'FAIL'} | "
              f"jaw_HO={g1_jaw} px (≤{GATE1_MULTISOURCE_MAX_JAW_HOLDOUT_MAE_PX}), "
              f"cb_RMSE={g1_rmse} px (≤{GATE1_MULTISOURCE_MAX_CB_RMSE_PX}) | {g1['reason']}")
    elif g1.get("skipped"):
        print(f"  [Gate 1 · 求解自洽性]   SKIP | {g1['reason']}")
    else:
        print(f"  [Gate 1 · 棋盘格精度]   {'PASS' if g1['passed'] else 'FAIL'} | "
              f"RMSE={g1_rmse} px (<{GATE1_MAX_RMSE_PX}), LOO={g1_loo} px (<{GATE1_MAX_LOO_RMSE_PX}) | {g1['reason']}")
    print(f"  [Gate 2 · 零 FK 遮挡]   {'PASS' if g2['passed'] else 'FAIL'} | "
          f"jaw_p95_out={g2_out} px (≤{GATE2_MAX_FIXED_JAW_P95_OUTSIDE_PX:.1f}) | "
          f"[diag] PCB_X={g2_pcb} mm (CAD {g2_cad}±{GATE2_PCB_X_TOL_MM:.1f}), top_dy={g2_dy} px | {g2['reason']}")
    print(f"  [Gate 3 · 跨 F5 任务]   {'PASS' if g3['passed'] else 'FAIL'} | "
          f"max_med={g3_max} (<{GATE3_MAX_XY_ERR_MM}), max_fr={g3_fmax} (<{GATE3_MAX_FRAME_XY_ERR_MM}), "
          f"fn=[{g3_fn_lo},{g3_fn_hi}] mm, F5_span={g3.get('f5_span_deg', 0.0):.1f}° | {g3['reason']}")
    for r in g3.get("runs", []):
        med = r.get("median_xy_err_mm")
        mx = r.get("max_xy_err_mm")
        f5 = r.get("median_f5_deg")
        fn_lo = r.get("min_fixed_normal_mm")
        fn_hi = r.get("max_fixed_normal_mm")
        status = "PASS" if r["passed"] else "FAIL"
        if med is not None:
            print(f"      - {r['run']:36s} [{status}] F5={f5:6.1f}° med={med:.2f} max={mx:.2f} fn=[{fn_lo:+.2f},{fn_hi:+.2f}] mm (n={len(r['frames'])})")
        else:
            print(f"      - {r['run']:36s} [{status}] {r.get('reason')}")
    if g2.get("overlay_path"):
        print(f"  [Gate 2 叠加图] {g2['overlay_path']}")


def run_verify(args: argparse.Namespace) -> int:
    cfg = load_config(args.config)
    kin = SO101Kinematics(cfg)
    solution: dict[str, Any] | None = None
    default_out_dir: Path | None = None

    if args.wrist_camera is not None:
        cam_path = args.wrist_camera.expanduser().resolve()
        cam_data = json.loads(cam_path.read_text(encoding="utf-8"))
        T_cand = np.asarray(cam_data["tool_from_camera"], dtype=float)
    elif args.solution is not None:
        sol_path = args.solution.expanduser().resolve()
        if sol_path.is_dir():
            sol_path = sol_path / "solution.json"
        solution = json.loads(sol_path.read_text(encoding="utf-8"))
        if args.use_gemini_anchored:
            ga = solution.get("gemini_anchored")
            if not isinstance(ga, dict) or "tool_from_camera" not in ga:
                raise ValueError("solution.json does not contain a gemini_anchored solution")
            T_cand = np.asarray(ga["tool_from_camera"], dtype=float)
        else:
            T_cand = np.asarray(solution["tool_from_camera"], dtype=float)
        if args.use_gemini_anchored:
            # 锚定解无独立 LOO 时不得借用自由解的指标。
            solution = {**solution, **ga, "loo_rmse_px": ga.get("loo_rmse_px")}
        default_out_dir = sol_path.parent
    else:
        raise ValueError("Specify either --solution <solution.json|session_dir> or --wrist-camera <json>")

    run_dirs = None if not args.run_dirs else [Path(p).expanduser().resolve() for p in args.run_dirs]
    out_report = _reject_task1_output_path(args.out) if args.out is not None else (
        _reject_task1_output_path(default_out_dir / "verify_report.json") if default_out_dir is not None else None
    )
    overlay_out = _reject_task1_output_path(args.overlay_out) if args.overlay_out is not None else (
        _reject_task1_output_path(default_out_dir / "gate2_jaw_tips_zoom.png") if default_out_dir is not None else None
    )
    sample_img = args.wrist_image.expanduser().resolve() if args.wrist_image is not None else None

    report = verify_calibration(
        cfg, kin, T_cand,
        solution=solution,
        run_dirs=run_dirs,
        sample_wrist_image=sample_img,
        overlay_out=overlay_out,
        frames_per_run=int(args.frames_per_run),
    )
    _print_verify_summary(report)
    if out_report is not None:
        out_report.parent.mkdir(parents=True, exist_ok=True)
        out_report.write_text(json.dumps(_to_json_ready(report), indent=2), encoding="utf-8")
        print(f"[VERIFY] 验收报告已保存: {out_report}")
    return 0 if report["passed"] else 1


# ==============================================================================
# apply：严格校验后备份并原子写回 Task 2 wrist_camera.json
# ==============================================================================


def apply_calibration_to_wrist_config(
    solution_path: Path,
    verify_report_path: Path,
    target_wrist_camera_path: Path,
    *,
    force: bool = False,
    use_gemini_anchored: bool = False,
) -> dict[str, Any]:
    """校验 verify_report 通过后备份并原子写回目标 Task 2 `wrist_camera.json`。"""
    target_resolved = _reject_task1_output_path(target_wrist_camera_path)

    if not verify_report_path.is_file():
        if not force:
            raise ValueError(f"Missing verify_report.json at {verify_report_path}; run `verify` first or pass --force")
        verify_data = {"passed": False}
    else:
        verify_data = json.loads(verify_report_path.read_text(encoding="utf-8"))

    if not verify_data.get("passed", False) and not force:
        raise ValueError(
            "Verification report did not pass all 3 hard gates; refusing to apply without --force."
        )

    sol_data = json.loads(solution_path.read_text(encoding="utf-8"))
    if sol_data.get("diagnostic_only"):
        raise ValueError("Diagnostic low338 results cannot be applied")
    if use_gemini_anchored:
        T_new = np.asarray(sol_data["gemini_anchored"]["tool_from_camera"], dtype=float)
    else:
        T_new = np.asarray(sol_data["tool_from_camera"], dtype=float)

    if not force:
        gate1 = verify_data.get("gate1_chessboard")
        gate2 = verify_data.get("gate2_zero_fk_geometry")
        gate3 = verify_data.get("gate3_historical_cross_f5")
        cand_raw = verify_data.get("candidate_tool_from_camera")
        cand_mat = np.asarray(cand_raw, dtype=float) if cand_raw is not None else None
        cand_match = (
            cand_mat is not None
            and cand_mat.shape == (4, 4)
            and bool(np.isfinite(cand_mat).all())
            and bool(np.allclose(cand_mat, T_new, rtol=0.0, atol=1e-9))
        )
        gates_ok = (
            isinstance(gate1, dict) and bool(gate1.get("passed")) and not bool(gate1.get("skipped"))
            and isinstance(gate2, dict) and bool(gate2.get("passed")) and not bool(gate2.get("skipped"))
            and gate2.get("reference") == "task_oriented_v2"
            and isinstance(gate3, dict) and bool(gate3.get("passed")) and not bool(gate3.get("skipped"))
            and gate3.get("max_frame_err_mm") is not None
            and gate3.get("min_fixed_normal_mm") is not None
            and gate3.get("max_fixed_normal_mm") is not None
            and float(gate3.get("f5_span_deg") or 0.0) >= GATE3_MIN_F5_SPAN_DEG
        )
        if not (gates_ok and cand_match):
            raise ValueError("Missing matching verified task_oriented_v2 gates (Gate 1/2/3) for this candidate; run verify again")

    # 校验刚体正交性
    if T_new.shape != (4, 4) or not np.isfinite(T_new).all():
        raise ValueError("Invalid tool_from_camera matrix shape or values")
    R = T_new[:3, :3]
    if not (np.allclose(R.T @ R, np.eye(3), atol=1e-6) and np.isclose(np.linalg.det(R), 1.0, atol=1e-6)):
        raise ValueError("tool_from_camera rotation block is not a valid SO(3) matrix")

    if not target_resolved.is_file():
        raise FileNotFoundError(f"Target wrist_camera.json does not exist: {target_resolved}")
    existing = json.loads(target_resolved.read_text(encoding="utf-8"))

    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    backup_path = target_resolved.with_name(f"{target_resolved.stem}.bak-{stamp}{target_resolved.suffix}")
    shutil.copy2(target_resolved, backup_path)

    updated = dict(existing)
    updated["tool_from_camera"] = T_new.tolist()
    payload = json.dumps(updated, indent=2, allow_nan=False) + "\n"

    # 同目录临时文件 + fsync + os.replace 保证原子写入
    fd, tmp_name = tempfile.mkstemp(prefix=".wrist_camera.", suffix=".tmp", dir=str(target_resolved.parent))
    tmp_path = Path(tmp_name)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(payload)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_path, target_resolved)
    except BaseException:
        if tmp_path.exists():
            tmp_path.unlink(missing_ok=True)
        raise

    return {
        "applied": True,
        "forced": bool(force and not verify_data.get("passed", False)),
        "target_path": str(target_resolved),
        "backup_path": str(backup_path),
        "tool_from_camera": T_new.tolist(),
    }


def run_apply(args: argparse.Namespace) -> int:
    sol_path = args.solution.expanduser().resolve()
    if sol_path.is_dir():
        session_dir = sol_path
        sol_path = session_dir / "solution.json"
    else:
        session_dir = sol_path.parent
    report_path = (
        args.verify_report.expanduser().resolve()
        if args.verify_report is not None else (session_dir / "verify_report.json")
    )
    target_path = (
        args.target.expanduser().resolve()
        if args.target is not None else (CONFIG_DIR / "wrist_camera.json").resolve()
    )
    result = apply_calibration_to_wrist_config(
        sol_path, report_path, target_path,
        force=bool(args.force),
        use_gemini_anchored=bool(args.use_gemini_anchored),
    )
    print(f"[APPLY] 已原子写回: {result['target_path']}")
    print(f"[APPLY] 旧配置已备份: {result['backup_path']}")
    if result["forced"]:
        print("[APPLY] WARNING: 已使用 --force 跳过未通过的验收门限！")
    return 0


# ==============================================================================
# CLI 入口
# ==============================================================================


def _add_board_args(parser: argparse.ArgumentParser, *, optional_type: bool = False) -> None:
    parser.add_argument(
        "--board-type", choices=("checkerboard", "charuco"),
        default=None if optional_type else DEFAULT_BOARD_TYPE,
        help="标定板类型：checkerboard（默认 8x5 内角点）或 charuco（7x5 方格）",
    )
    parser.add_argument(
        "--corners", type=int, nargs=2, metavar=("COLS", "ROWS"),
        default=None,
        help="checkerboard 为内角点数（默认 8 5），charuco 为方格数（默认 7 5）",
    )
    parser.add_argument(
        "--square-mm", type=float, default=None,
        help="单格实测边长 mm（checkerboard 默认 24.86，charuco 默认 18.7）",
    )
    parser.add_argument(
        "--board-thickness-mm", type=float, default=None,
        help="标定板厚度 mm（默认 2.65，low338 默认 0.1）",
    )


def _fill_board_defaults(args: argparse.Namespace) -> None:
    btype = args.board_type or DEFAULT_BOARD_TYPE
    if args.corners is None:
        args.corners = list(DEFAULT_CHECKERBOARD_CORNERS if btype == "checkerboard" else DEFAULT_CHARUCO_CORNERS)
    if args.square_mm is None:
        args.square_mm = DEFAULT_CHECKERBOARD_SQUARE_MM if btype == "checkerboard" else DEFAULT_CHARUCO_SQUARE_MM


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="cmd", required=True)

    # capture
    p_cap = sub.add_parser("capture", help="受监护多姿态采集（支持 --dry-run 纯离线姿态规划与安全校核）")
    p_cap.add_argument("--config", type=Path, default=None, help="Task 2 配置文件路径（默认 task2.json）")
    _add_board_args(p_cap)
    p_cap.add_argument("--low338", action="store_true", help="专项 338 低位固定路线，仅诊断，需 10 mm 小格板")
    p_cap.add_argument("--board-only", action="store_true", help="仅 Gemini 锚定检查低位视野，不连臂")
    p_cap.add_argument("--board-xy", type=float, nargs=2, metavar=("X", "Y"), default=list(DEFAULT_BOARD_XY_MM),
                       help="标定板大致中心 base XY（mm，默认 260 0；实机优先自动检测）")
    p_cap.add_argument("--board-yaw-deg", type=float, default=DEFAULT_BOARD_YAW_DEG,
                       help="标定板长边偏航角（deg，默认 90 即横向沿 Y 轴）")
    p_cap.add_argument("--num-poses", type=int, default=DEFAULT_NUM_POSES, help="规划姿态数量（默认 15，建议 12–15）")
    p_cap.add_argument("--f5-targets", type=float, nargs="+", default=list(DEFAULT_F5_TARGETS_DEG),
                       help="目标 F5 滚转角集合（deg，默认 -50 -90 -130）")
    p_cap.add_argument("--min-margin-px", type=float, default=DEFAULT_MIN_MARGIN_PX,
                       help="全部内角点距图像四边最小像素边距（默认 30 px）")
    p_cap.add_argument("--exclude-buffer-px", type=int, default=DEFAULT_EXCLUDE_BUFFER_PX,
                       help="相对 exclude_polygons 外扩的安全像素缓冲（默认 10 px）")
    p_cap.add_argument("--settle-s", type=float, default=0.45, help="每姿到位后额外静置时间（s，默认 0.45）")
    p_cap.add_argument("--max-stationary-deg", type=float, default=0.35, help="采样前后允许的最大关节漂移（deg）")
    p_cap.add_argument("--no-gemini", action="store_true", help="不采集首帧 Gemini 305 锚定帧")
    p_cap.add_argument("--check-bare-table", action="store_true",
                       help="开启 Gemini 启动裸桌自检（默认跳过，因桌面已放有棋盘格易误报）")
    p_cap.add_argument("--no-return-home", action="store_true", help="采集结束后不自动回 home_deg")
    p_cap.add_argument("--dry-run", action="store_true", help="纯离线规划并校核姿态与转移安全性（不连接硬件）")
    p_cap.add_argument("--out-dir", type=Path, default=None, help="会话输出目录")

    # solve
    p_sol = sub.add_parser("solve", help="纯离线联合求解 6DoF T_tool_cam 与 LOO-CV")
    p_sol.add_argument("session_dir", type=Path, help="capture 生成的会话目录")
    p_sol.add_argument("--config", type=Path, default=None, help="Task 2 配置文件路径（默认 task2.json）")
    _add_board_args(p_sol, optional_type=True)
    p_sol.add_argument("--redetect", action="store_true", help="忽略缓存角点，从 wrist.png 重新检测")
    p_sol.add_argument("--ignore-gemini", action="store_true", help="忽略 Gemini 锚定解对照")
    p_sol.add_argument("--out", type=Path, default=None, help="solution.json 输出路径（默认 <session_dir>/solution.json）")

    # solve-multisource
    p_ms = sub.add_parser("solve-multisource", help="纯离线多源联合求解（零 FK 双指原始网格 + 多轮高/低位棋盘格）")
    p_ms.add_argument("--config", type=Path, default=None, help="Task 2 配置文件路径（默认 task2.json）")
    p_ms.add_argument("--jaw-dir", type=Path, default=None, help="零 FK 空爪往返实录目录（含 log.jsonl 与各档子目录）")
    p_ms.add_argument("--jaw-holdout-idx", type=int, default=3, help="零 FK 双指留出验证档位索引（默认 3，最闭档）")
    p_ms.add_argument("--jaw-weight", type=float, default=2.0, help="零 FK 双指残差幅值权重（默认 2.0，平方权重 4.0）")
    p_ms.add_argument("--cb-sessions", type=Path, nargs="*", default=[], help="一个或多个棋盘格采集会话目录")
    p_ms.add_argument("--cb-weights", type=float, nargs="*", default=None, help="与 --cb-sessions 一一对应的权重")
    p_ms.add_argument("--fix-boards", action="store_true", help="锁定各棋盘格 Gemini 锚定位姿（默认自由联合优化每轮板位姿）")
    p_ms.add_argument("--redetect", action="store_true", help="忽略缓存角点，从 wrist.png 重新检测")
    p_ms.add_argument("--out", type=Path, required=True, help="多源 solution.json 输出路径")

    # verify
    p_ver = sub.add_parser("verify", help="自动化三重独立硬验收（全过返回 0，任一失败返回非 0）")
    src = p_ver.add_mutually_exclusive_group(required=True)
    src.add_argument("--solution", type=Path, help="solve 生成的 solution.json 或会话目录")
    src.add_argument("--wrist-camera", type=Path, help="直接验收指定 wrist_camera.json（如负例自检旧外参）")
    p_ver.add_argument("--config", type=Path, default=None, help="Task 2 配置文件路径（默认 task2.json）")
    p_ver.add_argument("--use-gemini-anchored", action="store_true", help="验收 solution.json 中的 Gemini 锚定解")
    p_ver.add_argument("--run-dirs", type=Path, nargs="*", default=None, help="门限 3 历史实录目录（默认自动匹配 3 份跨 F5 实录）")
    p_ver.add_argument("--frames-per-run", type=int, default=3, help="门限 3 每份实录抽检帧数（默认 3）")
    p_ver.add_argument("--wrist-image", type=Path, default=None, help="无会话时用于门限 2 的单张诊断图，不能覆盖会话原图")
    p_ver.add_argument("--overlay-out", type=Path, default=None, help="门限 2 夹指叠加图输出路径")
    p_ver.add_argument("--out", type=Path, default=None, help="verify_report.json 输出路径")

    # apply
    p_app = sub.add_parser("apply", help="校验三重验收全过后备份并原子写回 Task 2 wrist_camera.json")
    p_app.add_argument("solution", type=Path, help="solve 生成的 solution.json 或会话目录")
    p_app.add_argument("--verify-report", type=Path, default=None, help="verify_report.json 路径（默认同目录）")
    p_app.add_argument("--target", type=Path, default=None, help="目标配置文件（默认 task2_visual_servoing/config/wrist_camera.json）")
    p_app.add_argument("--use-gemini-anchored", action="store_true", help="写回 solution.json 中的 Gemini 锚定解")
    p_app.add_argument("--force", action="store_true", help="强制跳过未通过的验收报告（不推荐）")
    return parser


def main(argv: list[str] | None = None) -> int:
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.cmd == "capture" and args.low338:
        args.board_xy = LOW338_XY
        args.board_yaw_deg = LOW338_YAW
        if args.square_mm is None:
            args.square_mm = 10.
    if args.cmd in ("capture", "solve"):
        if args.board_thickness_mm is None:
            args.board_thickness_mm = 0.1 if getattr(args, "low338", False) else DEFAULT_BOARD_THICKNESS_MM
        _fill_board_defaults(args)
    if args.cmd == "capture":
        return run_capture(args)
    if args.cmd == "solve":
        return run_solve(args)
    if args.cmd == "solve-multisource":
        return run_solve_multisource(args)
    if args.cmd == "verify":
        return run_verify(args)
    if args.cmd == "apply":
        return run_apply(args)
    parser.error(f"Unknown command: {args.cmd}")
    return 2


if __name__ == "__main__":
    raise SystemExit(main())
