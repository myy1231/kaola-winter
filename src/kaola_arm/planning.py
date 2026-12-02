"""根据腕部相机检测到的目标位置，求取关节姿态并生成单臂抓放动作序列。"""

from dataclasses import dataclass

import numpy as np

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
MOTORS = (*JOINTS, "gripper")


def vector(value, size, name):
    """读取定长的有限数值向量，空的现场配置不能用于运动。"""
    a = np.asarray(value, dtype=float)
    if a.shape != (size,) or not np.isfinite(a).all():
        raise ValueError(f"{name} 需要 {size} 个实测数值")
    return a


@dataclass
class Step:
    name: str
    joints: np.ndarray
    opening: float
    holding: bool = False
    waypoint: str = ""
    # 运动方向标记（"down" / "up" / ""）：用于执行层施加方向区分的重力静差前馈补偿。
    direction: str = ""


def pick_settings(cfg, cube_pose):
    """将桌面实测抓取参数平移到本轮蓝块支撑面，保留桌面净空和橙框放置高度。"""
    geometry = cfg["geometry"]
    pick = geometry["pick"]
    if cube_pose is None or "support_z_mm" not in cube_pose:
        return pick
    delta = float(cube_pose["support_z_mm"]) - geometry["table_z_mm"]
    if not np.isfinite(delta) or delta < -5.0:
        raise ValueError("双视角估计的蓝块支撑面低于桌面或无效")
    # 桌面附近的小幅负误差不应使夹爪比已验证的桌面抓取深度更低。
    shift = max(0., delta)
    adjusted = pick.copy()
    for key in ("work_z_mm", "pregrasp_z_mm", "hover_z_mm", "lift_z_mm", "plane_z_mm"):
        if key in pick:
            adjusted[key] = pick[key] + shift
    return adjusted


def _make_stage1_plan(cfg, cube_pose_3d, target_frame_3d, *, bounds):
    """第一阶段完整抓放规划（粉色框内蓝块 → 橙色框内桌面，全程无固定框坐标）。

    动作序列与现场 3/3 桌面稳抓 + 全流程实机验收保持一致：
    1. home_deg 张爪（2150 tick / 45.45%）→ 移至粉色框内蓝块上方 90 mm 悬停（用于闭环精修）；
    2. 保持开放夹爪 -5 mm 固定指避让偏置，经 pregrasp（55 mm）平稳下探至 grasp（19 mm）；
    3. 闭合夹爪（1792 tick / 21.83%）并检验持物区间；
    4. 垂直抬升至 95 mm（充分高出 10 mm 粉色/橙色框壁）；
    5. 平移至动态识别到的橙色框中心上方 95 mm，以 30° 俯视轻放至 21 mm 后松爪；
    6. 垂直撤离至 95 mm 并返回高位观察位 home_deg 供视觉复检。
    """
    from .geometry import check_joint_pose, topdown_pose, validate_path

    home = check_joint_pose(cfg["home_deg"], bounds, "home_deg")
    closed, opened = vector([cfg["grip_close"], cfg["grip_open"]], 2, "夹爪开度")
    hold_min, hold_max = vector(cfg["holding_range"], 2, "夹住物块时的开度范围")
    if not 0 <= closed < hold_min < hold_max < opened <= 100:
        raise ValueError("开度顺序应为空夹闭合 < 持物范围 < 张开")

    g = cfg["geometry"]
    task = cfg["stage1_task"]
    tcp = vector(g["tcp_offset_mm"], 3, "tcp_offset_mm")
    # 开爪下探时叠加 [-5, 0, 0] mm 偏置：给固定指留出约 5 mm 间隙，避免下探时蹭推蓝块。
    open_delta = np.asarray((cfg.get("gripper_ticks") or {}).get("open_tcp_offset_delta_mm", [-5.0, 0.0, 0.0]), float)
    open_tcp = tcp + open_delta

    cx, cy = vector(cube_pose_3d["center_xy_mm"], 2, "蓝块基座 XY")
    cyaw = float(cube_pose_3d["yaw_deg"])
    ox, oy = vector(target_frame_3d["center_xy_mm"], 2, "橙色框基座 XY")
    oyaw = float(target_frame_3d["angle_deg"])

    pick_cfg, place_cfg = pick_settings(cfg, cube_pose_3d), g["place"]
    pick_tilt = float(task.get("pick_approach_tilt_deg", 25.0))
    place_tilt = float(task.get("place_approach_tilt_deg", 30.0))

    # 先求最深抓取位，再沿同一构型反推预抓取位、悬停位与抬升位，确保下探/抬升不发生关节翻转。
    q_grasp, chosen_pick_yaw = topdown_pose(
        cfg, [cx, cy, pick_cfg["work_z_mm"]], pick_tilt, cyaw, tcp_offset_mm=open_tcp, bounds=bounds
    )
    q_pre, _ = topdown_pose(
        cfg, [cx, cy, pick_cfg.get("pregrasp_z_mm", pick_cfg["work_z_mm"] + 36.0)],
        pick_tilt, chosen_pick_yaw, tcp_offset_mm=open_tcp, bounds=bounds, seed=q_grasp,
    )
    q_pick_hover, _ = topdown_pose(
        cfg, [cx, cy, pick_cfg["hover_z_mm"]], pick_tilt, chosen_pick_yaw,
        tcp_offset_mm=open_tcp, bounds=bounds, seed=q_pre,
    )
    q_pick_lift, _ = topdown_pose(
        cfg, [cx, cy, pick_cfg.get("lift_z_mm", pick_cfg["hover_z_mm"])],
        pick_tilt, chosen_pick_yaw, tcp_offset_mm=tcp, bounds=bounds, seed=q_grasp,
    )

    # 放置位按橙色框中心与朝向求解，保证蓝块端正落入 100×100 mm 内框中。
    q_place_down, chosen_place_yaw = topdown_pose(
        cfg, [ox, oy, place_cfg["work_z_mm"]], place_tilt, oyaw, tcp_offset_mm=tcp, bounds=bounds
    )
    q_place_hover, _ = topdown_pose(
        cfg, [ox, oy, place_cfg["hover_z_mm"]], place_tilt, chosen_place_yaw,
        tcp_offset_mm=tcp, bounds=bounds, seed=q_place_down,
    )

    steps = [
        Step("起始张爪", home, opened),
        Step("粉色框上方悬停", q_pick_hover, opened, waypoint="pick_hover", direction="up"),
        Step("预抓取对准", q_pre, opened, waypoint="pick_pre", direction="down"),
        Step("下探抓取深度", q_grasp, opened, waypoint="pick_work", direction="down"),
        # 闭爪与松爪阶段保持与下降阶段相同的 direction="down"，确保 F1–F5 目标不变、夹爪动作期间机械臂零抖动。
        Step("闭爪夹紧蓝块", q_grasp, closed, True, waypoint="pick_work", direction="down"),
        Step("垂直抬离粉色框", q_pick_lift, closed, True, waypoint="pick_lift", direction="up"),
        Step("搬运至橙色框上方", q_place_hover, closed, True, waypoint="place_hover", direction="up"),
        Step("轻放入橙色框内", q_place_down, closed, True, waypoint="place_work", direction="down"),
        Step("松爪释放蓝块", q_place_down, opened, waypoint="place_work", direction="down"),
        Step("垂直撤离橙色框", q_place_hover, opened, waypoint="place_up", direction="up"),
        # 高位观察位本身偏后直立、重力静差很小（约 3–12 tick），不叠加前伸抬升前馈，避免返回过冲。
        Step("返回观察位", home, opened, direction=""),
    ]
    for start, end in zip(steps, steps[1:]):
        validate_path(cfg, start.joints, end.joints, label=f"{start.name} → {end.name}", bounds=bounds)
    return steps


def make_plan(cfg, centers, image_size, *, bounds=None, cube_pose_3d=None, target_frame_3d=None):
    """整条路径经桌面净空与关节限位预检后才交给执行层，夹爪使用 LeRobot 的 0–100 开度。"""
    from .geometry import check_joint_pose, geometry_poses, joint_bounds, validate_path

    size = vector(cfg["image_size"], 2, "image_size")
    if not np.array_equal(size, image_size):
        raise ValueError(f"实际分辨率 {image_size} 与标定分辨率 {size} 不一致")
    bounds = joint_bounds(cfg) if bounds is None else bounds

    # 第一阶段新模式：使用动态识别的 3D 蓝块位姿 + 动态橙色框中心进行俯视规划。
    if cfg.get("stage1_task") and cube_pose_3d is not None and target_frame_3d is not None:
        return _make_stage1_plan(cfg, cube_pose_3d, target_frame_3d, bounds=bounds)

    # 兼容旧版双色（blue / red）或单点像素几何规划（含既有单元测试）。
    home = check_joint_pose(cfg["home_deg"], bounds, "home_deg")
    closed, opened = vector([cfg["grip_close"], cfg["grip_open"]], 2, "夹爪开度")
    hold_min, hold_max = vector(cfg["holding_range"], 2, "夹住物块时的开度范围")
    if not 0 <= closed < hold_min < hold_max < opened <= 100:
        raise ValueError("开度顺序应为空夹闭合 < 持物范围 < 张开")
    target_color = (cfg.get("stage1_task") or {}).get("target_frame_color", "red")
    if target_color not in centers and "red" in centers:
        target_color = "red"
    ph, pw = geometry_poses(cfg, "pick", centers["blue"], bounds=bounds)
    dh, dw = geometry_poses(cfg, "place", centers[target_color], bounds=bounds)
    steps = [
        Step("起始张爪", home, opened), Step("抓取点上方", ph, opened, waypoint="pick_hover"),
        Step("下降抓取", pw, opened, waypoint="pick_work"), Step("闭爪", pw, closed, True, waypoint="pick_work"),
        Step("提起蓝块", ph, closed, True, waypoint="pick_hover"), Step("放置点上方", dh, closed, True, waypoint="place_hover"),
        Step("下降放置", dw, closed, True, waypoint="place_work"), Step("松爪", dw, opened, waypoint="place_work"),
        Step("撤离目标框", dh, opened, waypoint="place_hover"), Step("返回起点", home, opened),
    ]
    for start, end in zip(steps, steps[1:]):
        validate_path(cfg, start.joints, end.joints, label=f"{start.name} → {end.name}", bounds=bounds)
    return steps
