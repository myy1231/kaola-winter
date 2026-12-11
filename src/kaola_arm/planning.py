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
    edge = cfg["stage1_task"].get("cube_edge_mm", 40.)
    center_z = cube_pose.get("center_xyz_mm", [0., 0., float(cube_pose["support_z_mm"]) + edge / 2])[2]
    delta = center_z - edge / 2 - geometry["table_z_mm"]
    if not np.isfinite(delta) or delta < -5.0:
        raise ValueError("双视角估计的蓝块支撑面低于桌面或无效")
    # 桌面附近的小幅负误差不应使夹爪比已验证的桌面抓取深度更低。
    shift = max(0., delta)
    adjusted = pick.copy()
    for key in ("work_z_mm", "pregrasp_z_mm", "hover_z_mm", "lift_z_mm", "plane_z_mm"):
        if key in pick:
            adjusted[key] = pick[key] + shift
    return adjusted


def _stage1_steps(home, opened, closed, pick, place):
    q_pick_hover, q_pre, q_grasp, q_pick_lift = pick
    q_place_hover, q_place_down = place
    return [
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
def make_plan(cfg, centers, image_size, *, bounds=None, cube_pose_3d=None, target_frame_3d=None,
              source_frame_3d=None, current_hover=None, collision_frames=None):
    """整条路径经桌面净空与关节限位预检后才交给执行层，夹爪使用 LeRobot 的 0–100 开度。"""
    from .geometry import check_joint_pose, geometry_poses, joint_bounds, validate_path

    size = vector(cfg["image_size"], 2, "image_size")
    if not np.array_equal(size, image_size):
        raise ValueError(f"实际分辨率 {image_size} 与标定分辨率 {size} 不一致")
    bounds = joint_bounds(cfg) if bounds is None else bounds

    # 第一阶段新模式：使用动态识别的 3D 蓝块位姿 + 动态目标中心进行俯视规划。
    if cfg.get("stage1_task") and cube_pose_3d is not None and target_frame_3d is not None:
        from .grasp import plan_grasp
        return plan_grasp(
            cfg,
            cube_pose_3d,
            target_frame_3d,
            bounds,
            source=source_frame_3d,
            hover=current_hover,
            collision_frames=collision_frames,
        )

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
