"""原始像素 → 基座坐标（毫米）→ SO-101 五个关节角（度）。"""

import json
from functools import lru_cache
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from .planning import JOINTS, vector

MODEL = Path(__file__).resolve().parents[2] / "models/so101/so101_new_calib.urdf"


def numbers(value, shape, name):
    arr = np.asarray(value, dtype=float)
    if arr.shape != shape or not np.isfinite(arr).all():
        raise ValueError(f"{name} 需要形状为 {shape} 的有限数值")
    return arr


def pixel_to_base(pixel, plane_z, camera, image_size, *, allow_outside=False):
    """去畸变后得到相机射线，将它变换到基座系，与 z=plane_z 的平面相交。"""
    if list(image_size) != list(camera["image_size"]):
        raise ValueError("相机标定分辨率与检测图像不符")
    uv = vector(pixel, 2, "像素坐标")
    if not allow_outside and (np.any(uv < 0) or np.any(uv >= image_size)):
        raise ValueError("目标像素在图像外")
    K = numbers(camera["K"], (3, 3), "K")
    dist = np.asarray(camera["dist"], dtype=float)
    if dist.shape not in ((4,), (5,), (8,), (12,), (14,)) or not np.isfinite(dist).all():
        raise ValueError("畸变参数无效")
    if min(K[0, 0], K[1, 1]) <= 0 or not np.allclose(K[2], [0, 0, 1]):
        raise ValueError("相机内参无效")
    xy = cv2.undistortPoints(uv.reshape(1, 1, 2), K, dist).ravel()
    # solvePnP 输出的是 base → camera，转置旋转才能反投影回基座。
    inverse = cv2.Rodrigues(vector(camera["rvec"], 3, "rvec"))[0].T
    origin = -inverse @ vector(camera["t_mm"], 3, "t_mm")
    if origin[2] <= plane_z:
        raise ValueError("相机光心必须高于观测平面")
    ray = inverse @ np.r_[xy, 1.]
    if abs(ray[2]) < 1e-8:
        raise ValueError("射线与目标平面平行")
    distance = (plane_z - origin[2]) / ray[2]
    if not np.isfinite(distance) or distance <= 0:
        raise ValueError("目标平面无有效前向交点")
    return origin + distance * ray


@lru_cache(maxsize=1)
def model_chain():
    """读取官方 new_calib 模型的运动链，忽略显示网格及活动夹指支路。"""
    robot = ET.parse(MODEL).getroot()
    chain = []
    for name in (*JOINTS, "gripper_frame_joint"):
        node = robot.find(f"joint[@name='{name}']")
        origin = node.find("origin")
        T = np.eye(4)
        T[:3, :3] = Rotation.from_euler("xyz", np.fromstring(origin.get("rpy"), sep=" ")).as_matrix()
        T[:3, 3] = 1000 * np.fromstring(origin.get("xyz"), sep=" ")
        limit = node.find("limit")
        bounds = None if limit is None else np.rad2deg([float(limit.get(k)) for k in ("lower", "upper")])
        chain.append((T, np.fromstring(node.find("axis").get("xyz"), sep=" "), bounds))
    return chain


def _chain_frames(model_deg):
    """沿 URDF 链计算关节坐标系，支持单个关节向量及成批关节向量。"""
    q = np.asarray(model_deg)
    pose = np.broadcast_to(np.eye(4), (*q.shape[:-1], 4, 4))
    for i, (origin, axis, _) in enumerate(model_chain()):
        pose = pose @ origin
        if i < len(JOINTS):
            rotation = Rotation.from_rotvec(np.deg2rad(q[..., i, None]) * axis).as_matrix()
            pose[..., :3, :3] = pose[..., :3, :3] @ rotation
        yield pose


def forward(model_deg, tcp_mm):
    """按 URDF 次序先乘固定关节变换，再绕关节轴旋转，最后加实测夹持中心偏移。"""
    *_, pose = _chain_frames(model_deg)
    pose[:3, 3] += pose[:3, :3] @ tcp_mm
    return pose


def model_mapping(g):
    """返回用于 model_deg = motor_deg * sign + zero 的标定参数。"""
    sign = vector(g["model_sign"], len(JOINTS), "model_sign")
    if not np.all(np.isin(sign, [-1, 1])):
        raise ValueError("model_sign 只接受 ±1")
    return sign, vector(g["model_zero_deg"], len(JOINTS), "model_zero_deg")


def joint_bounds(cfg, hardware_bounds=None):
    """在同一电机角坐标系取配置、模型和可选 EEPROM 限位交集，再向内留余量。"""
    sign, offset = model_mapping(cfg["geometry"])
    model = (np.array([j[2] for j in model_chain()[:len(JOINTS)]]) - offset[:, None]) * sign[:, None]
    low = np.maximum(model.min(axis=1), vector(cfg["joint_min_deg"], len(JOINTS), "joint_min_deg"))
    high = np.minimum(model.max(axis=1), vector(cfg["joint_max_deg"], len(JOINTS), "joint_max_deg"))
    if hardware_bounds is not None:
        hardware_low, hardware_high = numbers(hardware_bounds, (2, len(JOINTS)), "舵机 EEPROM 限位")
        low = np.maximum(low, hardware_low)
        high = np.minimum(high, hardware_high)
    margin, = vector([cfg.get("joint_margin_deg", 5.0)], 1, "joint_margin_deg")
    if margin <= 0:
        raise ValueError("joint_margin_deg 必须大于 0")
    low, high = low + margin, high - margin
    if np.any(low >= high):
        joint = JOINTS[np.argmax(low >= high)]
        raise ValueError(f"{joint} 关节限位取交集并扣除余量后无可用角度")
    return low, high


def park_bounds(hardware_bounds):
    """折叠停靠区按实际 EEPROM 行程两端各留 2°。"""
    hardware_low, hardware_high = numbers(hardware_bounds, (2, len(JOINTS)), "舵机 EEPROM 限位")
    low, high = hardware_low + 2.0, hardware_high - 2.0
    if np.any(low >= high):
        raise ValueError("舵机 EEPROM 行程过窄，无法计算安全归位边界")
    return low, high


def check_joint_pose(joints, bounds, label):
    """拒绝超出有效软件限位的电机角；返回校验后的五轴角向量。"""
    q = vector(joints, len(JOINTS), label)
    low, high = bounds
    outside = (q < low - 1e-9) | (q > high + 1e-9)
    if np.any(outside):
        i = np.argmax(outside)
        raise ValueError(f"{label} 的 {JOINTS[i]} 角度 {q[i]:.2f}° 超出软件限位 [{low[i]:.2f}°, {high[i]:.2f}°]")
    return q


def _min_height(g):
    table_z, clearance = vector([g.get("table_z_mm", g.get("place", {}).get("plane_z_mm")),
                                 g.get("table_clearance_mm", 0.0)], 2, "桌面高度和净空")
    if clearance < 0:
        raise ValueError("geometry.table_clearance_mm 不能为负")
    return table_z + clearance


def validate_path(cfg, start, target, *, label="运动轨迹", bounds=None):
    """按各轴最多 1° 的间隔检查关节直线插值途中的关键点净空。"""
    g = cfg["geometry"]
    bounds = joint_bounds(cfg) if bounds is None else bounds
    start = check_joint_pose(start, bounds, f"{label}起点")
    target = check_joint_pose(target, bounds, f"{label}终点")
    sign, offset = model_mapping(g)
    tcp = vector(g["tcp_offset_mm"], 3, "tcp_offset_mm")
    floor = _min_height(g)
    intervals = max(1, int(np.ceil(np.max(np.abs(target - start)))))
    angles = np.linspace(start, target, intervals + 1) * sign + offset
    *joints, tool = _chain_frames(angles)
    heights = [frame[:, 2, 3] for frame in joints]
    heights.extend((tool[:, 2, 3], tool[:, 2, 3] + tool[:, 2, :3] @ tcp))
    names = [*JOINTS, "夹爪参考点", "夹持中心"]
    camera = g.get("camera") or {}
    if "tool_from_camera" in camera:
        from .wrist import rigid

        camera_offset = rigid(camera["tool_from_camera"])[:3, 3]
        heights.append(tool[:, 2, 3] + tool[:, 2, :3] @ camera_offset)
        names.append("相机光心")
    heights = np.asarray(heights)
    if np.any(heights <= floor):
        point, sample = np.unravel_index(heights.argmin(), heights.shape)
        raise ValueError(f"{label}在插值 {sample / intervals:.1%} 处的{names[point]}高度 "
                         f"{heights[point, sample]:.2f} mm 未高于桌面净空下限 {floor:.2f} mm")


def geometry_poses(cfg, phase, pixel, *, bounds=None):
    """保留实测腕滚转，求其余四轴，使 TCP 到达目标且接近参考进给方向。"""
    g = cfg["geometry"]
    plane, = vector([g[phase].get("plane_z_mm")], 1, "plane_z_mm")
    xyz = pixel_to_base(pixel, plane, g["camera"], cfg["image_size"])
    return poses_at_xy(cfg, phase, xyz[:2], bounds=bounds)


def poses_at_xy(cfg, phase, xy, *, bounds=None):
    """直接在基座 XY 平面应用毫米修正，始终检查实测工作区。"""
    g = cfg["geometry"]
    setting = g[phase]
    work_z, hover_z = vector([setting.get("work_z_mm"), setting.get("hover_z_mm")], 2, "工作与悬停高度")
    if hover_z <= work_z:
        raise ValueError("悬停高度应高于工作高度")
    if work_z <= _min_height(g):
        raise ValueError(f"{phase} 工作高度未高于桌面净空下限")
    cam = g["camera"]
    hull = np.asarray(cam["workspace_xy_mm"], dtype=np.float32)
    if hull.ndim != 2 or hull.shape[1] != 2 or len(hull) < 3 or not np.isfinite(hull).all():
        raise ValueError("需要有效的基座工作区多边形")
    if cv2.pointPolygonTest(hull, tuple(xy), False) < 0:
        raise ValueError("目标位于实测桌面区域外")
    tcp = vector(g["tcp_offset_mm"], 3, "tcp_offset_mm")
    sign, offset = model_mapping(g)
    bounds = joint_bounds(cfg) if bounds is None else bounds
    low, high = bounds
    ref = check_joint_pose(setting["reference_deg"], bounds, phase + " reference_deg")
    home = check_joint_pose(cfg["home_deg"], bounds, "home_deg")
    if not np.isclose(home[4], ref[4], atol=1e-6, rtol=0):
        raise ValueError(f"{phase} reference_deg 与 home_deg 的 wrist_roll 必须一致")
    pos_tol, tilt_tol = vector([g["position_tol_mm"], g["tilt_tol_deg"]], 2, "IK 容差")
    if pos_tol <= 0 or not 0 < tilt_tol < 90:
        raise ValueError("IK 容差无效")
    direction = forward(ref * sign + offset, tcp)[:3, 2]

    # 底座轴在 URDF 中经固定旋转后才进入基座系，角度还需乘电机方向符号。
    origin, local_axis, _ = model_chain()[0]
    pan_axis = origin[:3, :3] @ local_axis

    def approach(pan):
        delta = np.deg2rad((pan - ref[0]) * sign[0])
        return Rotation.from_rotvec(pan_axis * delta).apply(direction)

    def pose_at(q4):
        return forward(np.r_[q4, ref[4]] * sign + offset, tcp)

    solutions = []
    seed = ref[:4]
    for z in (hover_z, work_z):
        goal = np.r_[xy, z]

        def residual(q4):
            pose = pose_at(q4)
            return np.r_[(pose[:3, 3] - goal) / pos_tol,
                         (pose[:3, 2] - approach(q4[0])) / np.deg2rad(tilt_tol)]

        result = least_squares(residual, seed, bounds=(low[:4], high[:4]), max_nfev=200)
        pose = pose_at(result.x)
        err = np.linalg.norm(pose[:3, 3] - goal)
        tilt = np.rad2deg(np.arccos(np.clip(pose[:3, 2] @ approach(result.x[0]), -1, 1)))
        if not result.success or err > pos_tol or tilt > tilt_tol:
            raise ValueError(f"{phase} IK 未到位，位置误差 {err:.2f} mm，方向误差 {tilt:.2f} 度")
        solutions.append(np.r_[result.x, ref[4]])
        seed = result.x  # 下降沿用悬停解作为初值，保持相近的关节构型。
    return solutions


def touches_image_border(contour, image_size):
    x, y, w, h = cv2.boundingRect(contour)
    return min(x, y, image_size[0] - x - w, image_size[1] - y - h) <= 1


class ClippedFrameError(ValueError):
    """裁切轮廓的可见边段不足以恢复方框。"""


def _clipped_square_pose(contour, camera, plane_z_mm, side):
    """由一条完整边和两条相邻的可见边段，在水平面恢复方框中心。"""
    hull = cv2.convexHull(contour)
    polygon = cv2.approxPolyDP(hull, .012 * cv2.arcLength(hull, True), True).reshape(-1, 2)
    xy = np.array([pixel_to_base(p, plane_z_mm, camera, camera["image_size"])[:2] for p in polygon])
    # 忽略沿图像裁切线生成的假边。真实边段可以有一个端点落在画面边界。
    limit = np.asarray(camera["image_size"]) - 1
    borders = np.column_stack((polygon <= 2, polygon >= limit - 2))
    real = ~(borders & np.roll(borders, -1, axis=0)).any(axis=1)
    delta = np.roll(xy, -1, axis=0) - xy
    lengths = np.linalg.norm(delta, axis=1)
    mids = xy + .5 * delta
    best = None
    for i in np.flatnonzero(real & (abs(lengths - side) <= .12 * side)):
        along = delta[i] / lengths[i]
        normal = np.array([-along[1], along[0]])
        if (xy.mean(axis=0) - mids[i]) @ normal < 0:
            normal *= -1
        across = (mids - mids[i]) @ along
        adjacent = real & (lengths > .30 * side) & (abs(delta @ along) < .18 * lengths)
        errors = [abs(across[adjacent] - sign * side / 2) for sign in (-1, 1)]
        if any(not len(err) or err.min() > .09 * side for err in errors):
            continue
        center = mids[i] + normal * side / 2
        extent = np.max(np.abs((xy - center) @ np.column_stack((along, normal))))
        if extent > .60 * side:
            continue
        cost = abs(lengths[i] - side) + sum(err.min() for err in errors)
        if best is None or cost < best[0]:
            best = cost, center, np.degrees(np.arctan2(along[1], along[0])) % 90.
    if best is None:
        raise ClippedFrameError("裁切方框的可见边段不足以核对已知边长及中心")
    return {"center_xy_mm": best[1].round(2).tolist(), "size_mm": [side, side],
            "angle_deg": round(float(best[2]), 2)}


def frame_pose_3d(contour, camera, plane_z_mm, *, outer_mm=None):
    """将方框外轮廓反投影到桌面工作平面，动态求取方框在基座系下的中心、尺寸与偏航角。

    由于粉色框和橙色框在桌面上的位置不固定，每次抓取前都调用本函数从当前画面实时计算，
    绝不在配置文件中写死两框的桌面坐标。
    """
    if touches_image_border(contour, camera["image_size"]):
        if outer_mm is None or not np.isfinite(outer_mm) or outer_mm <= 0:
            raise ValueError("裁切方框需要有效的已知外边长")
        return _clipped_square_pose(contour, camera, plane_z_mm, float(outer_mm))
    pts_uv = np.asarray(contour, dtype=float).reshape(-1, 2)
    pts_3d = np.array([pixel_to_base(uv, plane_z_mm, camera, camera["image_size"]) for uv in pts_uv])
    rect = cv2.minAreaRect(pts_3d[:, :2].astype(np.float32))
    (fx, fy), (fw, fh), angle_deg = rect
    return {
        "center_xy_mm": [round(float(fx), 2), round(float(fy), 2)],
        "size_mm": [round(float(fw), 1), round(float(fh), 1)],
        "angle_deg": round(float(angle_deg), 2),
    }


def topdown_pose(
    cfg,
    target_xyz_mm,
    tilt_deg,
    target_yaw_deg,
    *,
    tcp_offset_mm=None,
    bounds=None,
    seed=None,
    closing_axis=None,
    anisotropy: float | None = None,
    anisotropy_threshold: float = 2.0,
    neutral_roll_deg: float = -90.0,
):
    """求解“近似俯视进给 + 第 5 轴自动对齐目标侧面”的五轴逆运动学解。

    与旧版固定 wrist_roll 斜向进给相比，本算法解决了桌面实抓的核心痛点：
    1. 夹爪进给轴（工具 Z 轴）只相对竖直向下偏转 tilt_deg（抓取 25°、放置 30°），
       避免手腕和夹爪主体在桌面低位发生擦桌，同时让夹指深入 40 mm 物块中部；
    2. 利用正方体/正方形方框的 90° 旋转对称性，遍历四个候选侧面方向，自动转动第 5 轴
       （wrist_roll）使夹爪闭合轴（工具 X 轴）垂直于蓝块侧面，彻底消除斜咬边角；
    3. 强制限制第 5 轴落在相机朝上的安全区间（默认 [-150°, -25°]），确保腕部相机支架
       与数据线始终位于夹爪上方，不会翻转到夹爪下方撞击桌面；
    4. 支持传入 open_tcp（例如沿工具 -X 偏置 -5 mm），补偿 SO-101 单侧活动指的不对称开口，
       下探时让固定指与蓝块留出安全间隙，闭爪时活动指仅轻推约 5 mm 即平贴锁紧。

    提供 anisotropy 且未指定 closing_axis 时，target_yaw_deg 表示物体主轴。
    主轴明显时沿短轴夹持，否则保持种子或默认的 wrist_roll。
    """
    g = cfg["geometry"]
    target = vector(target_xyz_mm, 3, "目标基座坐标 mm")
    if target[2] <= _min_height(g):
        raise ValueError(f"目标高度 {target[2]:.1f} mm 未高于桌面净空下限")

    # 检查目标 XY 是否在已标定的基座工作区多边形内。
    hull = np.asarray(g["workspace_xy_mm"], dtype=np.float32)
    if hull.ndim != 2 or hull.shape[1] != 2 or len(hull) < 3 or not np.isfinite(hull).all():
        raise ValueError("需要有效的基座工作区多边形")
    if cv2.pointPolygonTest(hull, (float(target[0]), float(target[1])), False) < 0:
        raise ValueError(f"目标 ({target[0]:.1f}, {target[1]:.1f}) mm 位于实测桌面工作区外")

    sign, offset = model_mapping(g)
    tcp = vector(g["tcp_offset_mm"] if tcp_offset_mm is None else tcp_offset_mm, 3, "tcp_offset_mm")
    low, high = joint_bounds(cfg) if bounds is None else bounds
    low, high = low.copy(), high.copy()

    # 关键安全保护：把 wrist_roll 限制在相机朝上的安全半球，防止相机支架翻转碰桌。
    safe_roll = (cfg.get("stage1_task") or {}).get("wrist_roll_safe_deg", [-150.0, -25.0])
    low[4] = max(low[4], float(safe_roll[0]))
    high[4] = min(high[4], float(safe_roll[1]))
    if np.any(low >= high):
        raise ValueError("俯视 IK 关节安全区间交集为空，请检查 wrist_roll_safe_deg 与关节限位")

    pos_tol, tilt_tol = vector([g["position_tol_mm"], g["tilt_tol_deg"]], 2, "IK 容差")
    radial = np.array([target[0], target[1], 0.0], dtype=float)
    radial /= max(np.linalg.norm(radial), 1e-6)
    # 期望夹爪进给方向：以竖直向下 [0, 0, -1] 为主，向外沿径向微倾 tilt_deg。
    z_des = np.sin(np.deg2rad(tilt_deg)) * radial + np.cos(np.deg2rad(tilt_deg)) * np.array([0.0, 0.0, -1.0])

    default_seed = np.array([np.rad2deg(np.arctan2(target[1], target[0])), 10.0, 20.0, 45.0, -90.0])
    seed_margin = np.minimum(1.0, (high - low) * 0.25)
    start_seed = np.clip(default_seed if seed is None else np.asarray(seed, float), low + seed_margin, high - seed_margin)
    unreachable = f"俯视 IK 无法到达 ({target[0]:.1f}, {target[1]:.1f}, {target[2]:.1f}) mm（倾角 {tilt_deg}°）"

    if anisotropy is not None and closing_axis is None:
        if not (np.isfinite(anisotropy) and anisotropy >= 0):
            raise ValueError("anisotropy 需要为有限非负数")
        if not (np.isfinite(anisotropy_threshold) and anisotropy_threshold > 0):
            raise ValueError("anisotropy_threshold 需要为有限正数")
        if anisotropy < anisotropy_threshold:
            fixed_roll = float(np.clip(start_seed[4] if seed is not None else neutral_roll_deg, low[4], high[4]))

            def residual4(q4):
                pose = forward(np.r_[q4, fixed_roll] * sign + offset, tcp)
                return np.r_[
                    (pose[:3, 3] - target) / pos_tol,
                    (pose[:3, 2] - z_des) / np.deg2rad(tilt_tol),
                ]

            fit4 = least_squares(residual4, start_seed[:4], bounds=(low[:4], high[:4]), max_nfev=300)
            q5 = np.r_[fit4.x, fixed_roll]
            pose = forward(q5 * sign + offset, tcp)
            pos_err = float(np.linalg.norm(pose[:3, 3] - target))
            z_err = float(np.rad2deg(np.arccos(np.clip(pose[:3, 2] @ z_des, -1.0, 1.0))))
            if fit4.success and pos_err <= pos_tol and z_err <= tilt_tol:
                return q5, float(target_yaw_deg)
            raise ValueError(unreachable)
        yaws = (target_yaw_deg + 90.0, target_yaw_deg - 90.0)
    elif closing_axis is not None:
        yaws = (target_yaw_deg,)
    else:
        # 在 4 个 90° 对称侧面朝向中寻找误差合格且第 5 轴最接近自然朝向（或上一路点）的解。
        yaws = (target_yaw_deg, target_yaw_deg + 90.0, target_yaw_deg - 90.0, target_yaw_deg + 180.0)

    best = None
    for cand_yaw in yaws:
        x_raw = (vector(closing_axis, 3, "夹持面法向") if closing_axis is not None else
                 np.array([np.cos(np.deg2rad(cand_yaw)), np.sin(np.deg2rad(cand_yaw)), 0.0]))
        # 将期望闭合方向投影到与 z_des 垂直的平面内，保证目标旋转矩阵正交。
        x_des = x_raw - (x_raw @ z_des) * z_des
        if np.linalg.norm(x_des) < 1e-3:
            continue
        x_des /= np.linalg.norm(x_des)

        def residual(q5):
            pose = forward(q5 * sign + offset, tcp)
            return np.r_[
                (pose[:3, 3] - target) / pos_tol,
                (pose[:3, 2] - z_des) / np.deg2rad(tilt_tol),
                (pose[:3, 0] - x_des) / np.deg2rad(tilt_tol),
            ]

        fit = least_squares(residual, start_seed, bounds=(low, high), max_nfev=300)
        pose = forward(fit.x * sign + offset, tcp)
        pos_err = float(np.linalg.norm(pose[:3, 3] - target))
        z_err = float(np.rad2deg(np.arccos(np.clip(pose[:3, 2] @ z_des, -1.0, 1.0))))
        x_err = float(np.rad2deg(np.arccos(np.clip(pose[:3, 0] @ x_des, -1.0, 1.0))))
        if fit.success and pos_err <= pos_tol and z_err <= tilt_tol and x_err <= tilt_tol:
            cost = float(np.linalg.norm(fit.x - start_seed)) if seed is not None else abs(float(fit.x[4]) - (-90.0))
            if best is None or cost < best[0]:
                best = (cost, fit.x.copy(), cand_yaw)

    if best is None:
        raise ValueError(unreachable)
    return best[1], best[2]


def load_camera(cfg, config_file):
    """外参文件按配置文件所在目录解析，避免依赖启动目录。"""
    path = cfg["geometry"].get("camera_file")
    if not isinstance(path, str) or not path.strip():
        raise ValueError("请填写 geometry.camera_file")
    cfg["geometry"]["camera"] = json.loads((config_file.parent / path).read_text(encoding="utf-8"))

    cam = cfg["geometry"]["camera"]
    if cfg.get("camera_mount") != "wrist" or cam.get("camera_mount") != "wrist":
        raise ValueError("需要腕部相机配置及手眼标定文件")
    cam["workspace_xy_mm"] = cfg["geometry"].get("workspace_xy_mm")
