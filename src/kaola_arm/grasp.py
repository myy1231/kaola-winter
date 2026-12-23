"""从物块的三维位姿选择一对可夹侧面，规划并校验从粉框到橙框的动作。"""
from itertools import product

import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import check_joint_pose, topdown_pose, validate_path
from .planning import _stage1_steps, pick_settings, vector
from .wrist import tool_pose


STRICT_MISALIGNMENT_DEG = 12.0
FALLBACK_MISALIGNMENT_DEG = 22.0
MAX_IN_PLANE_YAW_DEG = 12.0
BOUNDARY_EPS_DEG = 1e-6
FALLBACK_COST_OFFSET = 1000.0


def _approach_axis(radial, tilt):
    angle = np.deg2rad(tilt)
    return radial * np.sin(angle) - [0., 0., np.cos(angle)]


def _misalignment_deg(normal_dot_z):
    return np.degrees(np.arcsin(np.clip(abs(normal_dot_z), 0., 1.)))


def _in_plane_yaw_deg(axis, normal, other):
    return np.degrees(np.arctan2(abs(axis @ other), abs(axis @ normal)))


def _within_angle_limit(angle, limit):
    return angle <= limit + BOUNDARY_EPS_DEG


def _is_strict(misalignment):
    return _within_angle_limit(misalignment, STRICT_MISALIGNMENT_DEG)


def _grasp_directions(cfg, xy, rotation, seed, *, clutter_dirs=()):
    """按实际侧面法向与五轴进给方向的夹角排序；相反的固定指朝向也分别尝试。

    若检测到绿色等未知杂物紧邻蓝块某侧，优先选择闭合方向避开杂物的那对侧面。
    """
    nominal = cfg["stage1_task"].get("pick_approach_tilt_deg", 25.)
    radius = np.linalg.norm(xy)
    if radius < 1e-6:
        raise ValueError("抓取点重合于底座轴线")
    radial = np.r_[xy / radius, 0.]
    preferred = tool_pose(cfg["geometry"], seed)[:3, 0]
    clutter_vecs = [np.asarray(v, dtype=float)[:2] for v in (clutter_dirs or ())]
    strict, fallback = [], []
    side_x, side_y = rotation[:, 0], rotation[:, 1]
    for normal, other in ((side_x, side_y), (-side_x, side_y), (side_y, side_x), (-side_y, side_x)):
        exact = (np.degrees(np.arctan2(normal[2], normal @ radial)) + 90.) % 180. - 90.
        clutter_penalty = 0.0
        if clutter_vecs:
            n_xy = normal[:2]
            n_norm = float(np.linalg.norm(n_xy))
            if n_norm > 1e-6:
                n_unit = n_xy / n_norm
                # 两指沿 ±n_unit 两侧下探，若某侧杂物就在闭合轴线上则施加重罚，优先绕开杂物抓取另一对侧面。
                max_align = max(abs(float(n_unit @ cv)) for cv in clutter_vecs)
                if max_align > 0.55:
                    clutter_penalty = 25.0 * (max_align - 0.55)
        for tilt in dict.fromkeys([nominal, float(np.clip(exact, 0., 55.)), 12., 18., 32., 38.]):
            z = _approach_axis(radial, tilt)
            dot = normal @ z
            misalignment = _misalignment_deg(dot)
            if not _within_angle_limit(misalignment, FALLBACK_MISALIGNMENT_DEG):
                continue
            cost = misalignment + .45 * abs(tilt - nominal) + 3. * (1. - normal @ preferred) + clutter_penalty
            if _is_strict(misalignment):
                strict.append((cost, tilt, normal))
                continue
            x_des = normal - dot * z
            length = np.linalg.norm(x_des)
            if length >= 1e-3:
                yaw = _in_plane_yaw_deg(x_des / length, normal, other)
                if _within_angle_limit(yaw, MAX_IN_PLANE_YAW_DEG):
                    fallback.append((cost, tilt, normal))
    offset = max(FALLBACK_COST_OFFSET, max((cost for cost, _, _ in strict), default=0.) + 1.)
    return sorted(strict + [(offset + cost, tilt, normal) for cost, tilt, normal in fallback],
                  key=lambda c: c[0])


def _placement(cfg, target, relative_rotation, carried_tcp, bounds, seed):
    """优先使底面水平；若五轴到不了，按实际持物姿态的最低角求落点高度。"""
    g, task = cfg["geometry"], cfg["stage1_task"]
    xy = vector(target["center_xy_mm"], 2, "橙色框中心")
    half = task["cube_edge_mm"] / 2.
    place = g["place"]
    # 物体水平时工具的姿态由夹持关系确定，绕世界 Z 的偏航可自由选择以适配腕俯仰平面。
    level = relative_rotation.T
    azimuth = np.arctan2(xy[1], xy[0]) - np.arctan2(level[1, 2], level[0, 2])
    level = Rotation.from_euler("z", azimuth).as_matrix() @ level
    ideal = np.degrees(np.arccos(np.clip(-level[2, 2], -1., 1.)))
    error = None
    for tilt, axis in [(ideal, level[:, 0]), (task.get("place_approach_tilt_deg", 30.), None)]:
        z = float(place["work_z_mm"])
        try:
            for _ in range(3):
                down, yaw = topdown_pose(cfg, [*xy, z], tilt, target["angle_deg"], closing_axis=axis,
                                         tcp_offset_mm=carried_tcp, bounds=bounds, seed=seed)
                tool = tool_pose(g, down)[:3, :3]
                vertical_half = half * np.abs(tool[2] @ relative_rotation).sum()
                desired = place["work_z_mm"] + vertical_half - half
                if abs(desired - z) < .5:
                    break
                z = desired
            else:
                raise ValueError("持物最低角的放置高度未收敛")
            hover, _ = topdown_pose(cfg, [*xy, place["hover_z_mm"]], tilt, yaw, closing_axis=tool[:, 0],
                                    tcp_offset_mm=carried_tcp, bounds=bounds, seed=down)
            return hover, down
        except ValueError as exc:
            error = exc
    raise error


def _cube_transform(cfg, cube):
    g, task = cfg["geometry"], cfg["stage1_task"]
    edge = float(task["cube_edge_mm"])
    xy = vector(cube["center_xy_mm"], 2, "蓝块中心")
    support = cube.get("support_z_mm", g["table_z_mm"])
    center = vector(cube.get("center_xyz_mm", [*xy, support + edge / 2]), 3, "蓝块三维中心")
    # 旧单图预览只提供桌面 XY 与偏航，双视角实测会传入完整的旋转矩阵。
    rotation = np.array(cube.get("rotation_base_from_cube",
                                 Rotation.from_euler("z", cube["yaw_deg"], degrees=True).as_matrix()))
    if (rotation.shape != (3, 3) or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1.)):
        raise ValueError("蓝块旋转矩阵无效")
    return center, rotation


def _pick_candidates(cfg, cube, center, rotation, bounds, hover, failures):
    g = cfg["geometry"]
    task = cfg["stage1_task"]
    edge = float(task["cube_edge_mm"])
    nominal = task.get("pick_approach_tilt_deg", 25.)
    xy = center[:2]
    tcp = vector(g["tcp_offset_mm"], 3, "tcp_offset_mm")
    delta = (cfg.get("gripper_ticks") or {}).get("open_tcp_offset_delta_mm", [-5., 0., 0.])
    open_tcp = tcp + vector(delta, 3, "张爪夹持中心偏移")
    pick = pick_settings(cfg, cube)
    seed = cfg["home_deg"] if hover is None else hover
    directions = _grasp_directions(cfg, xy, rotation, seed, clutter_dirs=cube.get("clutter_directions_base", ()))
    radial = np.r_[xy / np.linalg.norm(xy), 0.]
    side_x, side_y = rotation[:, 0], rotation[:, 1]
    strict, fallback = [], []
    for _, tilt, normal in directions:
        misalignment = _misalignment_deg(normal @ _approach_axis(radial, tilt))
        tier = strict if _is_strict(misalignment) else fallback
        tier.append((tilt, normal))

    # 中部被框壁挡住时，在同一对侧面上尝试略高的接触点，仍位于两侧面的内部。
    offsets = ((0., 0.), (0., 4.), (edge * .15, 0.), (edge * .15, 4.))
    for tier, angle_limit in ((strict, STRICT_MISALIGNMENT_DEG), (fallback, FALLBACK_MISALIGNMENT_DEG)):
        for (offset, lateral_gap), (tilt, normal) in product(offsets, tier):
            contact = np.r_[xy, pick["work_z_mm"]] + offset * rotation[:, 2]
            entry_tcp = open_tcp - [lateral_gap, 0., 0.]

            def pick_at(z, effector, q, location, approach_tilt=tilt):
                return topdown_pose(cfg, [*location, z], approach_tilt, cube["yaw_deg"], closing_axis=normal,
                                    tcp_offset_mm=effector, bounds=bounds, seed=q)[0]

            def _transit_poses(z, effector, q, location):
                try:
                    primary = pick_at(z, effector, q, location)
                except ValueError as error:
                    first_error = error
                else:
                    first_error = None
                    yield primary

                alternatives = (t for t in dict.fromkeys((nominal, 25., 30., 38.)) if abs(t - tilt) > 1e-6)
                for alternative in sorted(alternatives, key=lambda t: abs(t - tilt)):
                    try:
                        alternate_pose = pick_at(z, effector, q, location, alternative)
                    except ValueError:
                        continue
                    first_error = None
                    yield alternate_pose
                if first_error is not None:
                    raise first_error

            try:
                grasp = pick_at(contact[2], entry_tcp, hover, contact[:2])
                pre_z = pick.get("pregrasp_z_mm", pick["work_z_mm"] + 36.)
                pre_xy = contact[:2] + rotation[:2, 2] / rotation[2, 2] * (pre_z - contact[2])
                pre = pick_at(pre_z, entry_tcp, grasp, pre_xy)
                tool = tool_pose(g, grasp)
                closing = tool[:3, 0]
                alignment = closing @ normal
                actual_angle = np.degrees(np.arccos(np.clip(alignment, -1., 1.)))
                if alignment <= 0. or not _within_angle_limit(actual_angle, angle_limit):
                    raise ValueError(f"两指闭合方向偏离实测侧面法向 {actual_angle:.2f}°，"
                                     f"上限 {angle_limit:.2f}°")
                if tier is fallback:
                    other = side_y if abs(normal @ side_x) > .5 else side_x
                    actual_yaw = _in_plane_yaw_deg(closing, normal, other)
                    if not _within_angle_limit(actual_yaw, MAX_IN_PLANE_YAW_DEG):
                        raise ValueError(f"两指闭合方向的面内偏角 {actual_yaw:.2f}°，"
                                         f"上限 {MAX_IN_PLANE_YAW_DEG:.2f}°")
                validate_path(cfg, pre, grasp, label="抓取轨迹", bounds=bounds)
                carried_tcp = tool[:3, :3].T @ (center - tool[:3, 3])
                # 单动夹指闭合时沿工具 +X 将物块推向固定夹指，夹持中心 X 归于标定值。
                carried_tcp[0] = tcp[0]
                relative_rotation = tool[:3, :3].T @ rotation
                lift_z = pick.get("lift_z_mm", pick["hover_z_mm"])
                lift_z += max(0., tool[2, :3] @ (carried_tcp - tcp))
                highs = (hover,) if hover is not None else _transit_poses(
                    pick["hover_z_mm"], entry_tcp, pre, contact[:2])
                lifts = _transit_poses(lift_z, carried_tcp, grasp, xy)
                valid_lifts = []
                for high in highs:
                    try:
                        validate_path(cfg, high, pre, label="抓取轨迹", bounds=bounds)
                    except ValueError as error:
                        failures.append(str(error))
                        continue
                    # 抬升的起点始终是同一个夹取姿态，可复用已经通过校验的抬升解。
                    for lift in valid_lifts:
                        yield (high, pre, grasp, lift), relative_rotation, carried_tcp
                    for lift in lifts:
                        try:
                            validate_path(cfg, grasp, lift, label="抓取轨迹", bounds=bounds)
                        except ValueError as error:
                            failures.append(str(error))
                            continue
                        valid_lifts.append(lift)
                        yield (high, pre, grasp, lift), relative_rotation, carried_tcp
                    if not valid_lifts:
                        break
            except ValueError as error:
                failures.append(str(error))


def _no_route(failures):
    detail = next((e for e in failures if "间距" in e), next(iter(failures), "没有可对准的侧面"))
    return ValueError(f"当前蓝块无可达且有净空的抓放轨迹：{detail}")


def pick_from_hover(cfg, cube, hover, bounds):
    from .geometry import joint_bounds

    bounds = joint_bounds(cfg) if bounds is None else bounds
    failures = []
    for route, _, _ in _pick_candidates(cfg, cube, *_cube_transform(cfg, cube), bounds, hover, failures):
        return dict(zip(("pick_pre", "pick_work", "pick_lift"), route[1:]))
    raise _no_route(failures)


def plan_grasp(cfg, cube, target, bounds, *, source=None, hover=None, collision_frames=None):
    home = check_joint_pose(cfg["home_deg"], bounds, "home_deg")
    closed, opened = vector([cfg["grip_close"], cfg["grip_open"]], 2, "夹爪开度")
    hold_min, hold_max = vector(cfg["holding_range"], 2, "夹住物块时的开度范围")
    if not 0 <= closed < hold_min < hold_max < opened <= 100:
        raise ValueError("开度顺序应为空夹闭合 < 持物范围 < 张开")
    center, rotation = _cube_transform(cfg, cube)
    scene = None
    if collision_frames is not None:
        from .grasp_collision import GraspCollisionScene
        scene = GraspCollisionScene(cfg, collision_frames[0], collision_frames[1], center, rotation)
    elif source is not None:
        from .grasp_collision import GraspCollisionScene
        scene = GraspCollisionScene(cfg, source, target, center, rotation)

    failures = []
    for pick, relative, carried_tcp in _pick_candidates(cfg, cube, center, rotation, bounds, hover, failures):
        try:
            place = _placement(cfg, target, relative, carried_tcp, bounds, pick[-1])
            steps = _stage1_steps(home, opened, closed, pick, place)
            remaining = steps if hover is None else steps[1:]
            for first, last in zip(remaining, remaining[1:]):
                if (first.waypoint, last.waypoint) in (
                    ("pick_hover", "pick_pre"), ("pick_pre", "pick_work"), ("pick_work", "pick_lift")
                ):
                    continue  # 已由 _pick_candidates 校验。
                validate_path(cfg, first.joints, last.joints, label=last.name, bounds=bounds)
            if scene is not None:
                scene.validate(remaining)
            return steps
        except ValueError as error:
            failures.append(str(error))
    raise _no_route(failures)
