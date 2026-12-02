"""用 MuJoCo 运动学逐点检查 plan --trajectory-out 导出的关节轨迹。"""

import argparse
import json
from pathlib import Path

import mujoco
import numpy as np


JOINT_NAMES = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
SCENE = Path(__file__).resolve().with_name("scene.xml")


def read_trajectory(path):
    trajectory = json.loads(path.read_text(encoding="utf-8"))
    if tuple(trajectory["joint_names"]) != JOINT_NAMES:
        raise ValueError("轨迹关节顺序与模型不符")
    points = trajectory["waypoints"]
    if len(points) < 2:
        raise ValueError("轨迹需要起始姿态和至少一个指令路点")
    names, joints, openings = [], [], []
    initial_opening_missing = points[0]["opening"] is None
    for i, point in enumerate(points):
        names.append(point["name"])
        q = np.asarray(point["model_joints_deg"], dtype=float)
        if q.shape != (len(JOINT_NAMES),) or not np.isfinite(q).all():
            raise ValueError(f"{names[-1]} 需要五个有限的模型角度")
        joints.append(q)
        opening = points[1]["opening"] if i == 0 and initial_opening_missing else point["opening"]
        if not isinstance(opening, (float, int)) or not 0 <= opening <= 100:
            raise ValueError(f"{names[-1]} 的夹爪开度应在 0–100 内")
        openings.append(opening)
    return names, np.deg2rad(joints), np.asarray(openings), initial_opening_missing


def check_trajectory(model, names, joints, openings):
    """按关节空间直线插值，每轴（含活动夹指）最多相隔 1 度。返回检查的采样数。"""
    if model.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_CONTACT:
        raise ValueError("场景需要启用碰撞检测")
    ids = np.array([model.joint(name).id for name in (*JOINT_NAMES, "gripper")])
    if np.any(model.jnt_type[ids] != mujoco.mjtJoint.mjJNT_HINGE):
        raise ValueError("轨迹检查要求六个转动关节")
    qpos = model.jnt_qposadr[ids]
    lower, upper = model.jnt_range[ids].T
    # LeRobot 记录实测夹爪端点，离线场景用 MJCF 两端近似实机开度。
    jaw = lower[-1] + openings / 100 * (upper[-1] - lower[-1])
    route = np.column_stack((joints, jaw))
    for name, q in zip(names, route, strict=True):
        if np.any(q < lower - 1e-7) or np.any(q > upper + 1e-7):
            raise ValueError(f"{name} 超出 MuJoCo 关节限位")

    data = mujoco.MjData(model)
    # 本检查在静态场景中移动从臂，蓝块没有随夹爪运动。
    cube = model.geom("blue_cube_geom").id

    def geometry_name(geom_id):
        geom = model.geom(geom_id)
        return geom.name or f"{model.body(int(geom.bodyid[0])).name} 的碰撞体 {geom_id}"

    def check_pose(q, segment, fraction):
        data.qpos[qpos] = q
        mujoco.mj_forward(model, data)
        contacts = (contact for contact in data.contact
                    if contact.dist <= 0 and cube not in (contact.geom1, contact.geom2))
        contact = min(contacts, key=lambda contact: contact.dist, default=None)
        if contact is not None:
            first, second = geometry_name(contact.geom1), geometry_name(contact.geom2)
            raise ValueError(f"{segment} 的 {fraction:.1%} 处发生接触，"
                             f"{first} 与 {second} 的接触距离为 {contact.dist * 1000:.2f} mm")

    check_pose(route[0], names[0], 0)
    samples = 1
    for i, (start, end) in enumerate(zip(route[:-1], route[1:], strict=True), start=1):
        delta = end - start
        count = max(1, int(np.ceil(np.max(np.abs(delta)) / np.deg2rad(1))))
        for tick in range(1, count + 1):
            fraction = tick / count
            check_pose(start + fraction * delta, f"{names[i - 1]} → {names[i]}", fraction)
        samples += count
    return samples


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", type=Path, help="plan 导出的轨迹 JSON")
    parser.add_argument("--scene", type=Path, default=SCENE, help="使用同名关节和蓝块几何体的 MJCF 场景")
    args = parser.parse_args()
    try:
        names, joints, openings, initial_opening_missing = read_trajectory(args.trajectory)
        if initial_opening_missing:
            print(f"起始夹爪开度用第一条指令的 {openings[0]:g} 近似。", flush=True)
        model = mujoco.MjModel.from_xml_path(str(args.scene.resolve()))
        samples = check_trajectory(model, names, joints, openings)
    except (OSError, ValueError, KeyError, TypeError) as error:
        parser.exit(1, f"离线检查停止，{error}\n")
    print(f"离线检查通过，{len(names) - 1} 段、{samples} 个姿态未发现模型碰撞。")


if __name__ == "__main__":
    main()
