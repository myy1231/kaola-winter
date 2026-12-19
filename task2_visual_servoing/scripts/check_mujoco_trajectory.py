"""回放 Task 2 规划路径，检查禁止接触和关键姿态可见性。"""

import argparse
from collections import Counter
from dataclasses import asdict
import json

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..sim.geometry import lenses, set_arm
from ..sim.scene import Layout, load_scene
from ..sim.trajectory import planned_samples
from ..sim.visibility import View


def finger_kind(model, geom):
    body = model.body(geom.bodyid[0]).name
    if body == "moving_jaw_so101_v1_link":
        return "moving_finger"
    if geom.name.startswith("fixed_jaw") or (geom.group[0] == 4 and body == "gripper_link"):
        return "fixed_finger"
    return None


def _cube_distance_mm(model, data, cube, finger):
    """3.3.7 偶发返回零但两见证点相隔数毫米。对矛盾结果做微扰复核。"""
    points = np.empty(6)

    def query():
        distance = mj.mj_geomDistance(model, data, cube, finger, .1, points) * 1000
        if distance == 0 and np.linalg.norm(points[:3] - points[3:]) > 1e-6:
            return None
        return distance

    result = query()
    if result is not None:
        return result
    # mj_geomDistance 直接读取 geom_xpos（米），各轴仅平移 1–3 nm，不推进物理时钟。
    center = data.geom_xpos[cube].copy()
    valid = []
    try:
        for step in (1, -1, 2, -2, 3, -3):
            data.geom_xpos[cube] = center + step * 1e-9
            value = query()
            if value is not None:
                valid.append(value)
    finally:
        data.geom_xpos[cube] = center
    if len(valid) < 2 or np.ptp(valid) > .01:
        raise ValueError(f"Inconsistent distance between cube and geom {finger}: {valid}")
    return float(np.median(valid))


def finger_distances_mm(model, data):
    """按当前姿态求两指到蓝块的最小有符号距离，负值表示穿透。"""
    cube = model.geom("blue_cube_geom").id
    finger_geoms = {"moving_finger": [], "fixed_finger": []}
    for i in range(model.ngeom):
        geom = model.geom(i)
        kind = finger_kind(model, geom)
        if kind and geom.group[0] in (3, 4):
            finger_geoms[kind].append(i)
    return {
        name: min(_cube_distance_mm(model, data, cube, i) for i in ids)
        for name, ids in finger_geoms.items()
    }


def grip_sweep(cfg, model, data):
    """冻结闭爪末端和规定蓝块位置，检查开度端点与中点的最小有符号间距。"""
    low, high = model.joint("gripper").range
    probe = mj.MjData(model)
    probe.qpos[:] = data.qpos
    gaps = []
    for opening in np.linspace(*cfg["holding_range"], 3):
        probe.joint("gripper").qpos[0] = low + (high-low)*opening/100
        mj.mj_forward(model, probe)
        distances = finger_distances_mm(model, probe)
        gaps.append(dict(opening_pct=opening, gap_mm=distances))
    return gaps


def contact_kind(model, pair, phase):
    """保留所有接触深度。预期接触对仍可能暴露夹指模型误差。"""
    geoms = [model.geom(i) for i in pair]
    names = {g.name for g in geoms}
    if names == {"green_cube_geom", "table"}:
        return "support"
    if "blue_cube_geom" not in names:
        return "forbidden"
    if names & {"table", "riser"} and phase in {"home", "pick_hover", "descent", "plunge", "close", "lift"}:
        return "support"
    if "green_cube_geom" in names and phase in {"open", "retreat", "return_home"}:
        return "stack"
    if phase in {"close", "lift", "transit", "stack_hover", "stack_descent", "touchdown", "open"}:
        for geom in geoms:
            kind = finger_kind(model, geom)
            if kind:
                return kind
    return "forbidden"


def replay(cfg, layout, profile, *, stride=4):
    kin = SO101Kinematics(cfg)
    model, data = load_scene(cfg, kin, profile, layout)
    views = [View(name, lens, cfg, stride) for name, lens in lenses(cfg, profile).items()]
    samples = list(planned_samples(cfg, kin, layout))
    sizes = Counter()
    peaks = {}
    first_forbidden = None
    checkpoints = {}
    gaps = []
    bilateral = 0
    first_unilateral = None
    for index, sample in enumerate(samples):
        phase = sample.phase
        sizes[phase] += 1
        set_arm(model, data, kin, sample.q, sample.opening)
        quat = np.roll(Rotation.from_matrix(sample.blue[:3, :3]).as_quat(), 1)
        data.joint("blue_cube_free").qpos[:] = np.r_[sample.blue[:3, 3]/1000, quat]
        mj.mj_forward(model, data)
        contacts = set()
        for c in data.contact:
            kind = contact_kind(model, c.geom, phase)
            contacts.add(kind)
            depth = float(-1000*c.dist)
            if kind in peaks and depth <= peaks[kind]["depth_mm"]:
                continue
            names = [model.geom(i).name or f"{model.body(model.geom_bodyid[i]).name}#{i}" for i in c.geom]
            peaks[kind] = dict(index=index, phase=phase, geoms=names, depth_mm=depth,
                               motor_deg=sample.q.tolist(), opening_pct=sample.opening)
            if kind == "forbidden" and first_forbidden is None:
                first_forbidden = peaks[kind]
        if phase in {"lift", "transit", "stack_hover", "stack_descent", "touchdown"}:
            fingers = contacts & {"moving_finger", "fixed_finger"}
            if len(fingers) == 2:
                bilateral += 1
            elif first_unilateral is None:
                first_unilateral = dict(index=index, phase=phase, motor_deg=sample.q.tolist(),
                                        opening_pct=sample.opening, finger_contacts=sorted(fingers))
        if index == len(samples)-1 or samples[index+1].phase != phase:
            if phase == "close":
                gaps = grip_sweep(cfg, model, data)
            # M2.2 的 _StackVision.observe 在释放后仍以闭爪包络生成分割遮罩。
            is_open = phase in {"home", "pick_hover", "descent", "plunge"}
            checkpoints[phase] = dict(index=index, motor_deg=sample.q.tolist(), opening_pct=sample.opening, **{
                view.name: view.measure(model, data, kin, sample.q, open_gripper=is_open) for view in views})
    return dict(layout=asdict(layout), profile=profile, samples=len(samples), phases=sizes,
                first_forbidden=first_forbidden, peak_contacts=peaks, pixel_stride=stride,
                phase_ends=checkpoints, grip_sweep=gaps, bilateral_samples=bilateral,
                first_missing_bilateral=first_unilateral)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", choices=("848x530", "1280x800"), default="848x530")
    parser.add_argument("--riser-mm", type=float, default=0.)
    parser.add_argument("--stride", type=int, default=4, help="pixel grid spacing")
    args = parser.parse_args()
    result = replay(load_config(), Layout(riser_mm=args.riser_mm), args.profile, stride=args.stride)
    print(json.dumps(result, indent=2, allow_nan=False))
    if result["first_forbidden"] is not None:
        return 1
    return 2 if result["first_missing_bilateral"] is not None else 0


if __name__ == "__main__":
    raise SystemExit(main())
