"""以历史抓放的关节反馈和夹爪指令驱动自由块，只在评分时读取带载实测与落点。"""

import argparse
from dataclasses import asdict
import json
from pathlib import Path

import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics, wrap_angle_90
from ..sim.dynamics import ContactModel, Reference, equivalent_tick, simulate
from ..sim.recorded_rgbd import PAIRS, read_recording
from ..sim.scene import Layout, load_scene
from ..sim.transport import CANDIDATE


PHASES = {"预抓取对准": "descent", "下探抓取深度": "plunge", "闭爪夹紧蓝块": "close",
          "垂直抬离粉色框": "lift", "搬运至橙色框上方": "transit", "轻放入橙色框内": "place",
          "松爪释放蓝块": "open", "垂直撤离橙色框": "retreat"}


def recorded_reference(kin, motion, acceleration, dt):
    rows = [r for r in motion if r["step"] in PHASES]
    phases = [PHASES[r["step"]] for r in rows]
    sequence = list(dict.fromkeys(phases))
    full = list(PHASES.values())
    if sequence not in (full, full[:4]):
        raise ValueError("Expected completed placement or interrupted lift")
    offset = rows[0]["elapsed_s"]
    t = np.asarray([r["elapsed_s"]-offset for r in rows])
    if np.max(np.diff(t)) > .1:
        raise ValueError("Missing motion samples")
    # 只取命令和五轴反馈。下发前日志的下一行保存本次写入，不跨动作预读。
    command = np.rint([1461+15.16*r["goal_gripper_percent"] for r in rows])
    for i in range(len(rows)-1):
        if phases[i] == phases[i+1]:
            command[i] = command[i+1]
    ticks = np.rint(t/dt).astype(int)
    feedback = [r["joints_deg"] for r in rows]
    ref = Reference.build(kin, ticks*dt, feedback, command, phases[:-1],
                          rows[0]["present_ticks"]["gripper"], acceleration, dt)
    return ref, offset, rows, ticks


def endpoint(state, observation):
    expected = observation["xy_yaw"]
    delta = np.subtract(state["center_mm"][:2], expected[:2])
    return dict(dx_dy_mm=delta.tolist(), error_mm=float(np.linalg.norm(delta)),
                yaw_error_deg=wrap_angle_90(state["yaw_deg"]-expected[2]))


def held_residual(centers, up, frame):
    """法向夹角不依赖方块绕自身轴的 90° 对称性。"""
    dot = np.clip(np.dot(up, frame["up"]), -1., 1.)
    return dict(index=frame["index"], center_mm=float(np.linalg.norm(np.subtract(centers, frame["center_mm"]))),
                normal_deg=float(np.rad2deg(np.arccos(dot))))


def compare_held(samples, observations, dt, offset):
    groups = []
    for g in observations:
        frames = []
        for o in g["observations"]:
            k = round((o["t_s"]-offset)/dt)
            center, up = samples[k]
            frames.append(held_residual(center, up, o))
        groups.append(dict(lag_ms=g["lag_ms"], accepted=len(frames), total=g["frames"],
                           median_center_mm=float(np.median([f["center_mm"] for f in frames])) if frames else None,
                           median_normal_deg=float(np.median([f["normal_deg"] for f in frames])) if frames else None,
                           errors=frames))
    return groups


def run_trial(cfg, kin, cap, observed, physics, dt=.001, *, alternate_start=False):
    ref, offset, rows, indices = recorded_reference(kin, cap.motion, cap.acceleration, dt)
    start = observed["repeat" if alternate_start else "before"]["xy_yaw"]
    # 录像是单块桌面放置。移开无关的绿块，未知框壁位置不参与拟合。
    layout = Layout(blue=tuple(start), green=(100., -180., 0.), source=None, target=None)
    model, data = load_scene(cfg, kin, "1280x800", layout)
    sample_indices = {round((f["t_s"]-offset)/dt) for g in observed["held"] for f in g["observations"]}
    actual = np.empty(len(ref.q))
    actual[0] = ref.initial_tick
    cube = model.body("blue_cube").id
    sampled = {}

    def record(phase, k, data):
        # qpos 是步末读数，xpos/xmat 是步首几何。
        actual[k+1] = equivalent_tick(data.qpos[5])
        if k in sample_indices:
            sampled[k] = data.xpos[cube]*1000, data.xmat[cube].reshape(3, 3)[:, 2].copy()

    states = simulate(model, data, physics, ref, monitor=record)
    if len(ref.target) in sample_indices:
        sampled[len(ref.target)] = data.xpos[cube]*1000, data.xmat[cube].reshape(3, 3)[:, 2].copy()
    measured = np.array([r["present_ticks"]["gripper"] for r in rows])
    residual = actual[indices]-measured
    phases = np.array([PHASES[r["step"]] for r in rows])
    groups = {}
    for label in ("close", "lift", "transit", "place", "open"):
        values = residual[phases == label]
        if len(values):
            groups[label] = dict(n=len(values), rmse_tick=float(np.sqrt(np.mean(values**2))),
                                 last_error_tick=float(values[-1]), last_observed_tick=int(measured[phases == label][-1]))
    holding = residual[np.isin(phases, ["lift", "transit", "place"])]
    final = None
    if observed["after"] is not None:
        if "retreat" not in states:
            raise ValueError("No release in this motion log")
        final = endpoint(states["retreat"]["blue"], observed["after"])
    return dict(model=asdict(physics), dt_s=dt, alternate_start=alternate_start, phases=groups,
                hold_rmse_tick=float(np.sqrt(np.mean(holding**2))), hold_frames=len(holding),
                held=compare_held(sampled, observed["held"], dt, offset), final=final, states=states)


def analyze(outputs, observations):
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    report = []
    for pair, observed in zip(PAIRS, observations, strict=True):
        cap = read_recording(cfg, outputs, pair)
        if (cap.run != observed["run"] or cap.root.name != observed["recording"]
                or len(cap.times) != observed["motion_rows"] or len(cap.frames) != observed["frames"]
                or (observed["after"] is None) != (pair == PAIRS[1])):
            raise ValueError("Mismatched recording and trajectory")
        trials = {}
        for name, model, dt, repeat in (("baseline", ContactModel(), .001, False),
                                        ("candidate", CANDIDATE, .001, False),
                                        ("repeat", CANDIDATE, .001, True),
                                        ("finer", CANDIDATE, .0005, False)):
            trials[name] = run_trial(cfg, kin, cap, observed, model, dt, alternate_start=repeat)
        report.append(dict(run=cap.run, recording=cap.root.name, trials=trials))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("outputs", type=Path)
    parser.add_argument("observations", type=Path, help="align_recorded_rgbd 导出的实录观察")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = analyze(args.outputs, json.loads(args.observations.read_text()))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2, allow_nan=False)+"\n")
    for row in report:
        trial = row["trials"]["candidate"]
        print(row["run"], "hold RMSE", round(trial["hold_rmse_tick"], 2), "tick", trial["final"])


if __name__ == "__main__":
    main()
