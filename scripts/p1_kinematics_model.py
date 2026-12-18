"""P1-1 离线几何。电机角和零位用 deg，位姿用 mm，质心和力矩计算用 SI。"""

from __future__ import annotations

from pathlib import Path
from typing import NamedTuple
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from task2_visual_servoing.core.kinematics import SO101Kinematics, _load_chain
from task2_visual_servoing.perception.gemini305_rgbd import build_workspace_roi_mask

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CONFIG = ROOT / "task2_visual_servoing/config/task2.json"
URDF = ROOT / "models/so101/so101_new_calib.urdf"
ROI_TOP_MM = 290.
MARKER_SIZE_HELP = ("打印黑方块外沿边长 (0, 35] mm。20×20 mm B1/B2 标靶为 16.0 mm，"
                    "不含四周各 2 mm 白边。")
# 五连杆重力力矩基底省略 12 g 活动指。采集时保持张爪，固定的附加质量由拟合柔度近似吸收。
LINKS = ("shoulder_link", "upper_arm_link", "lower_arm_link", "wrist_link", "gripper_link")
# marker 的 X、Y、Z 分别沿 tool 的 Y、Z、X。绕法向的未知安装角由 BA 求解。
NOMINAL_MARKER = np.array([[0., 0., 1., 20.], [1., 0., 0., 0.],
                           [0., 1., 0., -45.], [0., 0., 0., 1.]])


class Model(NamedTuple):
    sign: np.ndarray
    zero_deg: np.ndarray
    chain: tuple
    masses: np.ndarray
    coms_m: np.ndarray


def load_model(cfg: dict) -> Model:
    """复用 Task 2 的 URDF 链解析器，按同一关节顺序读取五个子连杆的惯性原点。"""
    geometry = cfg["geometry"]
    path = Path(geometry["urdf_file"])
    if path.read_bytes() != URDF.read_bytes():
        raise ValueError("Task 2 and P1 URDFs disagree")
    root = ET.parse(URDF).getroot()
    masses, coms = [], []
    for name in LINKS:
        inertial = root.find(f"link[@name='{name}']/inertial")
        masses.append(float(inertial.find("mass").get("value")))
        coms.append(np.fromstring(inertial.find("origin").get("xyz"), sep=" "))
    return Model(np.asarray(geometry["model_sign"]), np.asarray(geometry["model_zero_deg"]),
                 _load_chain(URDF), np.array(masses), np.array(coms))


def camera_geometry(cfg):
    gem = cfg["gemini305"]
    rgb = gem["offline_camera_models"]["1280x800"]
    mount = np.asarray(cfg["geometry"].get("base_mount_transform", np.eye(4)), float)
    return (np.linalg.inv(gem["calibration"]["T_base_ext"]) @ mount,
            np.array(rgb["K"], float), np.array(rgb["dist"], float))


def _frames(q_deg, chain):
    """支持一个姿态或 N×5 的批量输入，末两维始终为齐次矩阵。"""
    axes = np.array([j[1] for j in chain[:5]])
    vectors = np.deg2rad(q_deg)[..., None] * axes
    rotations = Rotation.from_rotvec(vectors.reshape(-1, 3)).as_matrix().reshape(*q_deg.shape, 3, 3)
    frames = np.empty((*q_deg.shape, 4, 4))
    T = np.eye(4)
    for i, (origin, _, _) in enumerate(chain[:5]):
        frame = frames[..., i, :, :]
        frame[...] = T @ origin
        frame[..., :3, :3] = frame[..., :3, :3] @ rotations[..., i, :, :]
        T = frame
    return frames


def compute_gravity_torques_nm(q_motor_deg, sign, zero_deg, chain, masses, coms_m):
    """重力沿 URDF 正轴的力矩。正柔度乘此力矩即顺重力方向的挠曲。"""
    frames = _frames(np.asarray(sign) * q_motor_deg + zero_deg, chain)
    R = frames[..., :3, :3]
    joints = frames[..., :3, 3] * .001
    axes = np.einsum("...ijk,ik->...ij", R, [j[1] for j in chain[:5]])
    com = joints + np.einsum("...ijk,ik->...ij", R, coms_m)
    masses = np.asarray(masses)
    # 反向累加远端质量一阶矩，等价于逐轴对所有下游连杆求和。
    moments = np.cumsum((com * masses[:, None])[..., ::-1, :], axis=-2)[..., ::-1, :]
    arms = moments - joints * np.cumsum(masses[::-1])[::-1, None]
    return np.sum(axes * np.cross(arms, [0., 0., -9.81]), axis=-1)


def forward_tool_compliant(q_motor_deg, sign, zero_deg, k_flex_deg_per_nm, chain, masses, coms_m):
    tau = compute_gravity_torques_nm(q_motor_deg, sign, zero_deg, chain, masses, coms_m)
    q_eff = np.asarray(sign) * q_motor_deg + zero_deg + k_flex_deg_per_nm * tau
    return _frames(q_eff, chain)[..., -1, :, :] @ chain[5][0]


def marker_corners_local_mm(marker_size_mm: float) -> np.ndarray:
    """ArUco / IPPE_SQUARE 的 TL、TR、BR、BL，边长按黑框外沿计。"""
    return marker_size_mm * .5 * np.array([[-1., 1., 0.], [1., 1., 0.],
                                           [1., -1., 0.], [-1., -1., 0.]])


def _project(T, size, K, dist):
    pts = marker_corners_local_mm(size) @ T[..., :3, :3].swapaxes(-1, -2) + T[..., None, :3, 3]
    uv = cv2.projectPoints(pts.reshape(-1, 3), np.zeros(3), np.zeros(3), K, dist)[0]
    return uv.reshape(*pts.shape[:-1], 2), pts


def project_marker_corners(q_motor_deg, zero_deg, k_flex, T_tool_marker, marker_size_mm,
                           T_ext_base, K, dist, model):
    tool = forward_tool_compliant(q_motor_deg, model.sign, zero_deg, k_flex,
                                  model.chain, model.masses, model.coms_m)
    return _project(T_ext_base @ tool @ T_tool_marker, marker_size_mm, K, dist)


def pose_metrics(q, cfg, model, size=16.):
    T_ext_base, K, dist = camera_geometry(cfg)
    mount = np.asarray(cfg["geometry"].get("base_mount_transform", np.eye(4)), float)
    k_flex = np.asarray(cfg["geometry"].get("gravity_compliance_deg_per_nm", (0.,) * 5), float)
    tau = compute_gravity_torques_nm(q, *model)
    tool = _frames(model.sign * q + model.zero_deg + k_flex * tau, model.chain)[..., -1, :, :] @ model.chain[5][0]
    tool_world = mount @ tool
    marker = T_ext_base @ tool @ NOMINAL_MARKER
    p = marker[..., :3, 3]
    distance = np.linalg.norm(p, axis=-1)
    cosine = -np.sum(p * marker[..., :3, 2], axis=-1) / distance
    uv, xyz = _project(marker, size, K, dist)
    margin = np.minimum(uv, [1280, 800] - uv).min(axis=(-2, -1))
    return dict(tool_xyz_mm=tool_world[..., :3, 3], tau_nm=tau, uv_px=uv.mean(axis=-2),
                margin_px=margin, depth_mm=p[..., 2], distance_mm=distance,
                incidence_deg=np.rad2deg(np.arccos(np.clip(cosine, -1, 1))),
                corners_z_mm=xyz[..., 2], corners_px=uv)


def _inside_capture_roi(cfg, corners):
    cal = cfg["gemini305"]["calibration"]
    _, K, dist = camera_geometry(cfg)
    roi = build_workspace_roi_mask(
        (800, 1280), K, dist, np.asarray(cal["T_base_ext"]), cal["workspace_xy_mm"],
        z_levels_mm=(cal["table_z_mm"], ROI_TOP_MM))
    u, v = np.moveaxis(np.rint(corners).astype(int), -1, 0)
    inside = (u >= 0) & (u < roi.shape[1]) & (v >= 0) & (v < roi.shape[0])
    inside[inside] = roi[v[inside], u[inside]] != 0
    return inside.all(axis=-1)


def check_segment(kin, start, end, bounds):
    kin.check_step_safety(start, end, bounds=bounds,
                          max_step_deg=max(1., float(np.max(abs(end - start)))))


def safe_via(kin, start, end, bounds):
    """使用与总线相同的 0.5° 路径采样、TCP 工作区和实体护栏，必要时绕经高位。"""
    start, end = np.asarray(start), np.asarray(end)
    try:
        check_segment(kin, start, end, bounds)
        return ()
    except ValueError:
        high = np.array([-6., -43., 23., 68., (start[4] + end[4]) / 2])
        check_segment(kin, start, high, bounds)
        check_segment(kin, high, end, bounds)
        return (high,)


def _visible(metrics, margin, incidence):
    z = metrics["corners_z_mm"]
    return ((metrics["margin_px"] >= margin) & (metrics["incidence_deg"] <= incidence)
            & (z.min(axis=-1) >= 220.) & (z.max(axis=-1) <= 560.)
            & (metrics["distance_mm"] <= 560.))


def calibration_kinematics(cfg, clearance=35.):
    kin = SO101Kinematics(cfg)
    kin.clearance_z_mm = max(kin.clearance_z_mm, cfg["geometry"]["table_z_mm"] + clearance)
    return kin


def probe_pose(cfg, kin, marker_size_mm=16.):
    q = np.array(cfg["home_deg"], float)
    q[4] = -140.
    metrics = pose_metrics(q, cfg, load_model(cfg), max(20., marker_size_mm))
    if not _visible(metrics, 80., 52.) or not _inside_capture_roi(cfg, metrics["corners_px"]):
        raise ValueError("Probe marker outside viewing limits")
    safe_via(calibration_kinematics(cfg), cfg["home_deg"], q, kin.joint_bounds())
    return q


def build_calibration_pose_grid(cfg, kin, *, target_count=20, marker_size_mm=16., min_clearance_mm=35.,
                                min_margin_px=80., max_incidence_deg=52.):
    """在静态候选集中分层选点，返回按访问顺序排列的 N×5 电机角，途经点不采样。"""
    if not 18 <= target_count <= 20:
        raise ValueError("Use 18–20 poses or --probe-one")
    model = load_model(cfg)
    guard = calibration_kinematics(cfg, min_clearance_mm)
    bounds = kin.joint_bounds()
    rng = np.random.default_rng(305)
    # 主扫描覆盖 F4 25..85°。额外屈肘、反向屈腕以降低 F3 力矩，保持标记朝向。
    q = np.vstack((
        rng.integers([-38, -71, -66, 25, -148], [36, 51, 83, 86, -104], (12000, 5)),
        rng.integers([0, -24, 52, -50, -139], [36, 16, 83, -40, -104], (3000, 5)),
    )).astype(float)
    # 用整张 20 mm 贴纸做保守筛选。留出反馈、量化和重力前馈的余量。
    metrics = pose_metrics(q, cfg, model, max(20., marker_size_mm))
    xyz = metrics["tool_xyz_mm"]
    valid = (_visible(metrics, min_margin_px + 5., max_incidence_deg - 1.)
             & _inside_capture_roi(cfg, metrics["corners_px"])
             & (xyz[:, 2] >= guard.clearance_z_mm + 20.)
             & np.all((q >= bounds[0]+2.) & (q <= bounds[1]-2.), axis=1))
    f1, _, _, f4, f5 = q.T
    t2, t3 = metrics["tau_nm"][:, 1:3].T
    radius = np.linalg.norm(xyz[:, :2], axis=1)
    positive = f4 >= 25.
    strata = [
        t3 < .261, t3 > .415, (radius >= 310.) & (t2 >= .58), (t2 <= .10) & (t2 >= .02),
        f1 <= -26, (f1 >= 28) & positive, (abs(f1) <= 10) & (t2 > .25) & (t2 < .48) & positive,
        f4 >= 84, f5 <= -146, (f5 >= -107) & positive, t3 < .27, t3 < .28,
        (f1 <= -18) & (t2 >= .4), (f4 <= 30) & positive, (t2 <= .12) & positive,
        (t2 >= .55) & (radius >= 310.), (f4 >= 78), (abs(f1) <= 10) & positive,
        (f4 >= 45) & (f4 <= 65), (f1 >= 18) & positive,
    ]
    # 各层优先取与已选点在关节和力矩空间距离最远的点。
    features = np.column_stack((q / [65, 115, 145, 125, 43], t2 / .7, t3 / .16))
    score = 1. - metrics["incidence_deg"] / 90.
    chosen = []
    for mask in strata[:target_count]:
        candidates = np.flatnonzero(valid & mask)
        for i in candidates[np.argsort(-score[candidates])]:
            valid[i] = False
            tool = guard.forward_tool(q[i])
            if guard.minimum_envelope_z_mm(q[i]) < guard.clearance_z_mm + 15.:
                continue
            if min(guard.workspace_signed_margin_mm((tool @ np.r_[tcp, 1])[:2])
                   for tcp in (guard.open_tcp_mm, guard.tcp_offset_mm)) < 12.:
                continue
            try:
                check_segment(guard, q[i], q[i], bounds)
            except ValueError:
                continue
            chosen.append(q[i])
            distance = np.linalg.norm(features - features[i], axis=1)
            score = distance if len(chosen) == 1 else np.minimum(score, distance)
            break
        else:
            raise ValueError(f"No feasible candidate for stratum {len(chosen)+1}")
    home = np.array(cfg["home_deg"])
    ordered = [home]
    while chosen:
        previous = ordered[-1]
        nearest = np.argmin(np.linalg.norm(chosen - previous, axis=1))
        goal = chosen.pop(nearest)
        safe_via(guard, previous, goal, bounds)
        safe_via(guard, goal, home, bounds)
        ordered.append(goal)
    return np.array(ordered[1:])


def compute_grid_observability(poses, cfg, model, marker_size_mm=16.):
    """以 mm、旋转向量 rad、零位 deg、柔度 deg/(N·m) 为列单位做中心差分。"""
    camera = camera_geometry(cfg)

    def predict(x):
        T = NOMINAL_MARKER.copy()
        T[:3, 3] += x[:3]
        T[:3, :3] = Rotation.from_rotvec(x[3:6]).as_matrix() @ T[:3, :3]
        zero = model.zero_deg + np.r_[x[6:10], 0.]
        flex = np.r_[0., x[10:12], 0., 0.]
        return project_marker_corners(poses, zero, flex, T, marker_size_mm, *camera, model)[0].ravel()

    h = 1e-5
    J = np.column_stack([(predict(v) - predict(-v)) / (2*h) for v in h * np.eye(12)])
    s = np.linalg.svd(J, compute_uv=False)
    return dict(singular_values=s.tolist(), condition_number=float(s[0]/s[-1]) if len(s) == 12 and s[-1] else None)
