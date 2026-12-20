"""生产规划器的几何回放。持物、释放路径均为规定运动，不模拟摩擦和侧推。"""

from dataclasses import dataclass

import numpy as np

from ..control.m22_state_machine import M22StateMachine
from ..core.kinematics import SO101Kinematics
from ..core.servo_bus import minimum_jerk_samples
from ..perception.cube_model_rgbd import CubePoseEstimate
from ..scripts.run_task2_pick_stack import _pick_machine, _stack_controller
from .retreat import continuous_retreat
from .scene import Layout, planar_pose


@dataclass(frozen=True)
class Sample:
    phase: str
    q: np.ndarray
    opening: float
    blue: np.ndarray


def planned_samples(cfg: dict, kin: SO101Kinematics, layout: Layout, *,
                    retreat_offset_mm=None, retreat_ticks=False):
    """用预设布局生成离线检查路点。无相机输入，不运行在线伺服。"""
    table = cfg["geometry"]["table_z_mm"]
    pick_cfg, stack = cfg["state_machine"], cfg["m22_stack"]
    edge = kin.cube_edge_mm
    green_top = table + edge
    top = green_top + layout.riser_mm
    x, y, yaw = layout.blue
    gx, gy, gyaw = layout.green
    green = CubePoseEstimate(np.array([gx, gy, green_top]), gyaw, 1., 0., 1.)
    initial = planar_pose(layout.blue, top - edge/2)
    opened = cfg["grip_open"]
    held = float(np.mean(cfg["holding_range"]))
    limits = np.r_[np.full(5, cfg["motion"]["fine_step_deg"]), .5]
    current = np.r_[cfg["home_deg"], opened]
    yield Sample("home", current[:5], opened, initial)

    def move(phase, goals, opening, pose_at):
        nonlocal current
        for goal in goals:
            for row in minimum_jerk_samples(current, np.r_[goal, opening], limits):
                kin.check_step_safety(current[:5], row[:5])
                current = row
                yield Sample(phase, row[:5], float(row[5]), pose_at(row))

    def on_table(row):
        return initial

    pick = _pick_machine(cfg, kin, kin.bounds, False)
    tilt = pick_cfg["tilt_deg"]
    for index, z in enumerate(np.linspace(top + pick_cfg["hover_offset_mm"],
                                          top + pick_cfg["pregrasp_clearance_mm"], 7)):
        q = kin.topdown_ik(np.array([x, y, z]), tilt, yaw, seed=current[:5])
        yield from move("pick_hover" if not index else "descent", (q,), opened, on_table)
    plunge = pick._plan_plunge(kin.forward_tcp(q)[:3, 3], top-pick_cfg["grasp_depth_mm"], q, yaw)
    yield from move("plunge", plunge, opened, on_table)
    controller = _stack_controller(cfg, kin, kin.bounds, pick)

    def carried(row):
        tcp = kin.forward_tcp(row[:5], kin.tcp_offset_mm)
        pose = controller.blue_pose(row[:5])
        cube = np.eye(4)
        cube[:3, :3] = tcp[:3, :3] @ pose.rotation_tool_cube
        cube[:3, 3] = pose.xyz_mm + cube[:3, 2]*edge/2
        return cube

    def closing(row):
        cube = carried(row)
        fraction = (opened-row[5])/(opened-held)
        cube[:3, 3] = initial[:3, 3] + fraction*(cube[:3, 3] - initial[:3, 3])
        return cube

    yield from move("close", (current[:5],), held, closing)
    yield from move("lift", pick._lift_path, held, carried)
    machine = M22StateMachine(cfg, kin, controller)
    blue = controller.blue_pose(current[:5])
    transit = machine._plan_transit(current[:5], green, blue)
    yield from move("transit", (*transit.via_deg, transit.q_deg), held, carried)
    # 沿用实机离线预检的底角净空和俯角插值。
    for i, z in enumerate(np.linspace(stack["hover_clearance_mm"], stack["pre_release_clearance_mm"], 12)):
        tilt = machine.hover_tilt_deg + (machine.place_tilt_deg - machine.hover_tilt_deg)*i/11
        goal = machine._ik_bottom(np.array([gx, gy, green_top+z]), tilt, gyaw, current[:5], blue, lowest_z=True)
        machine._plan_step(current[:5], goal, blue, green_top+.5)
        yield from move("stack_hover" if not i else "stack_descent", (goal,), held, carried)
    release = machine._plan_release(current[:5], green, controller.blue_pose(current[:5]))
    yield from move("touchdown", (*release.via_deg, release.q_deg), held, carried)
    placed = carried(current)
    # 在计划开爪位置保留 XY、姿态，将最低角降到绿块顶面。
    placed[2, 3] = green_top + np.sum(abs(placed[2, :3]))*edge/2

    def released(row):
        return placed

    yield from move("open", (current[:5],), opened, released)
    retreat = release.retreat_deg
    if retreat_offset_mm is not None:
        retreat = continuous_retreat(kin, release, stack, machine.place_tilt_deg, retreat_offset_mm)
    if not retreat_ticks:
        yield from move("retreat", retreat, opened, released)
    else:
        # Stress replay of one via path with a one-tick step reserve, as in the bus.
        # Only withdrawal setpoints are rounded. No live feedback, lag or feedforward.
        tick = 360. / 4095.
        # Select the nearest representable angle inside the existing bounds.
        # For example, rounding 90 degrees to the nearest tick would exceed F4.
        low, high = kin.bounds
        first, last = np.ceil(low/tick), np.floor(high/tick)
        step = limits.copy()
        step[:5] -= tick
        via = tuple(np.r_[q, opened] for q in retreat)
        for row in minimum_jerk_samples(current, via[-1], step, via=via[:-1]):
            row[:5] = np.clip(np.rint(row[:5]/tick), first, last)*tick
            kin.check_empty_retreat_step(current[:5], row[:5], release.stack_xy_mm,
                                         release.stack_yaw_deg, release.extraction_floor_z_mm,
                                         max_step_deg=limits[0])
            current = row
            yield Sample("retreat", current[:5], opened, placed)
        kin.check_empty_retreat_step(current[:5], release.home_deg, release.stack_xy_mm,
                                     release.stack_yaw_deg, release.stack_top_z_mm,
                                     max_step_deg=max(abs(release.home_deg-current[:5])))
    yield from move("return_home", (release.home_deg,), opened, released)
