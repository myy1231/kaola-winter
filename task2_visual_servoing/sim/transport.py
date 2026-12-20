"""P2 规定臂姿下的自由夹持、转运及释放。物块真值限于后验评分。"""

from collections import Counter
from dataclasses import dataclass
import json

import mujoco as mj
import numpy as np

from ..core.kinematics import wrap_angle_90
from ..core.servo_bus import minimum_jerk_samples
from .contacts import contact_kind
from .dynamics import DATA, JAW, ContactModel, Reference, bearing_contacts, checkpoint, equivalent_tick, jaw_rad, simulate
from .response import Response, EncoderPlant

CANDIDATE = ContactModel(**json.loads((DATA / "contact_20261220.json").read_text())["model"])
CARRY = {"lift", "transit", "stack_hover", "stack_descent", "touchdown"}


@dataclass(frozen=True)
class Motion:
    dt_s: float = .001
    check_s: float = .8
    closed_tick: int | None = None
    acceleration: int | None = None
    encoder_stress: bool = False


def stack_reference(cfg, kin, samples, motion):
    """保留 P1 的前五轴计划。重建开合时序，忽略 P1 规定的物块轨迹及百分比开度。"""
    hz = cfg["motion"]["control_hz"]
    jaw = cfg["gripper_ticks"]
    start_tick = 2146
    end_tick = jaw["close_goal_tick"] if motion.closed_tick is None else motion.closed_tick
    count = round(motion.check_s*hz)
    if (hz != 40 or abs(count/hz-motion.check_s) > 1e-9 or not .6 <= motion.check_s <= 1.8
            or not jaw["close_goal_tick"] <= end_tick < start_tick):
        raise ValueError("Invalid closure reference")
    step = max(1, int(1516*cfg["motion"]["gripper_step"]/100))
    if count*min(16, step) < start_tick-end_tick:
        raise ValueError("Closure schedule ends before reaching the target")
    held = np.mean(jaw["holding_tick_range"])
    ticks, q, phases = [], [], []

    def append(phase, pose, target):
        phases.append(phase)
        ticks.append(round(target))
        q.append(pose)

    previous = None
    command = start_tick
    for phase, pose in samples:
        if phase == "close" and phase != previous:
            for _ in range(count):
                command = max(end_tick, command-min(16, step))
                append(phase, pose, command)
        elif phase == "open" and phase != previous:
            command = jaw["open_tick"]
            # 从持物窗口中点生成开爪轨迹，既不读取接触力也不从真值重算位姿。
            for row in minimum_jerk_samples(np.r_[pose, held], np.r_[pose, command],
                                            np.r_[np.ones(5), step]):
                append(phase, pose, row[5])
            for _ in range(round(cfg["m22_stack"]["state_machine"]["release_settle_s"]*hz)):
                append(phase, pose, command)
        elif phase not in {"close", "open"}:
            append(phase, pose, command)
        previous = phase
    if not CARRY.union({"close", "open", "retreat", "return_home"}).issubset(phases):
        raise ValueError("Missing grasp, carry or release phase")
    for _ in range(round(hz)):
        append("settle", q[-1], command)
    times = np.arange(len(q)+1)/hz
    if motion.encoder_stress:
        # 仅作压力测试，将计划角直接视作指令，不补偿重力、停稳或负载。
        model = Response.parse(json.loads((DATA/"encoder_response_20261220.json").read_text())["model"])
        plant = EncoderPlant(kin, q[0], model)
        for stamp, goal in zip(times[:-1], q, strict=True):
            plant.command(stamp, goal)
        angles = [plant.at(t) for t in times]
    else:
        angles = [q[0], *q]
    accel = cfg["motion"]["acceleration"] if motion.acceleration is None else motion.acceleration
    return Reference.build(kin, times, angles, [*ticks, ticks[-1]], phases, start_tick, accel, motion.dt_s)


def position_error(blue, green):
    delta = np.subtract(blue["center_mm"], green["center_mm"])
    return dict(xy_mm=float(np.linalg.norm(delta[:2])), delta_mm=delta.tolist(),
                yaw_deg=wrap_angle_90(blue["yaw_deg"]-green["yaw_deg"]), layer_mm=float(delta[2]))


def score_geometry(cfg, start, state):
    """只检查几何结果，不等价于实机多帧 RGB-D 配对和置信度验收。"""
    stack = cfg["m22_stack"]
    limits = stack["state_machine"]
    edge = stack["cube_edge_mm"]
    error = position_error(state["blue"], state["green"])
    shift = position_error(state["green"], start["green"])
    locked = position_error(state["blue"], start["green"])
    ok = (error["xy_mm"] <= limits["verify_max_xy_mm"]
          and abs(error["yaw_deg"]) <= limits["verify_max_yaw_deg"]
          and abs(error["layer_mm"]-edge) <= limits["verify_height_tol_mm"]
          and shift["xy_mm"] <= limits["verify_max_xy_mm"]
          and abs(shift["yaw_deg"]) <= limits["verify_max_yaw_deg"]
          and abs(shift["layer_mm"]) <= stack["green_height_tol_mm"]
          and abs(locked["layer_mm"]-edge) <= limits["verify_height_tol_mm"])
    return dict(**error, green_shift_mm=shift["xy_mm"], green_yaw_deg=shift["yaw_deg"], geometry_ok=bool(ok))


class ContactLog:
    """逐子步解算后的只读观测。保留 P1 分类，另列提前碰绿块、未提起和撤爪再碰。"""

    def __init__(self, model, dt):
        self.model, self.dt = model, dt
        self.cache, self.first, self.last = {}, {}, {}
        self.counts = Counter()
        self.longest = self.lost = 0
        self.min_angle, self.max_angle = np.inf, -np.inf
        self.support = []
        self.blue = model.body("blue_cube").id
        self.green = model.body("green_cube").id
        self.site = model.site("gripper_frame_link").id
        self.start_pose = None
        self.max_slip_mm = self.max_slip_deg = 0.
        self.release = []
        self.separation_s = None
        self.recontacts = 0

    def classify(self, phase, a, b):
        key = (phase, a, b)
        if key not in self.cache:
            names = {self.model.geom(i).name for i in (a, b)}
            rule = contact_kind(self.model, (a, b), "return_home" if phase == "settle" else phase)
            label = rule
            if rule == "forbidden" and "blue_cube_geom" in names:
                if "green_cube_geom" in names:
                    label = "early_stack"
                elif names & {"table", "riser"}:
                    label = "blue_on_floor"
                elif phase in {"retreat", "return_home", "settle"}:
                    if contact_kind(self.model, (a, b), "open") in ("moving_finger", "fixed_finger"):
                        label = "finger_retouch"
            self.cache[key] = rule, label
        return self.cache[key]

    def __call__(self, phase, k, data):
        labels = set()

        def mark(name, pair=None):
            if name not in self.first:
                event = dict(phase=phase, time_s=k*self.dt,
                             blue_mm=(data.xpos[self.blue]*1000).tolist(),
                             green_mm=(data.xpos[self.green]*1000).tolist())
                if pair is not None:
                    event["geoms"] = [self.model.geom(i).name or str(i) for i in pair]
                self.first[name] = event
            labels.add(name)

        for contact in bearing_contacts(data):
            a, b = contact.geom
            rule, label = self.classify(phase, a, b)
            if rule == "forbidden":
                mark("forbidden", (a, b))
            if label != "support":
                mark(label, (a, b))
        bearing = labels.intersection(("fixed_finger", "moving_finger"))
        if phase in CARRY:
            # qpos 为当前步末值。接触判定用步首求解，便于和握持全过程对齐。
            self.min_angle = min(self.min_angle, data.qpos[5])
            self.max_angle = max(self.max_angle, data.qpos[5])
            labels.add("carry")
            if len(bearing) < 2:
                mark("non_bilateral")
                self.lost += 1
                self.longest = max(self.longest, self.lost)
            else:
                self.lost = 0
            rotation = data.site_xmat[self.site].reshape(3, 3)
            center = (data.xpos[self.blue]-data.site_xpos[self.site]) @ rotation
            orientation = rotation.T @ data.xmat[self.blue].reshape(3, 3)
            if self.start_pose is None:
                self.start_pose = center, orientation
            origin, initial = self.start_pose
            self.max_slip_mm = max(self.max_slip_mm, float(np.linalg.norm(center-origin)*1000))
            cosine = (np.sum(initial*orientation)-1)/2
            self.max_slip_deg = max(self.max_slip_deg, float(np.rad2deg(np.arccos(np.clip(cosine, -1., 1.)))))
        if phase == "open":
            if not bearing:
                mark("no_finger")
                if self.separation_s is None:
                    self.separation_s = k*self.dt
            elif self.separation_s is not None:
                self.recontacts += 1
                mark("opening_recontact")
                self.separation_s = None
        if phase == "open" and (not self.release or k*self.dt-self.release[-1]["time_s"] >= .01-1e-9):
            delta = (data.xpos[self.blue]-data.xpos[self.green])*1000
            self.release.append(dict(time_s=k*self.dt, delta_mm=delta.tolist(), fingers=len(bearing),
                                     stack="stack" in labels,
                                     tilt_deg=float(np.rad2deg(np.arccos(np.clip(data.xmat[self.blue, 8], -1., 1.))))))
        if phase == "settle":
            self.support.append("stack" in labels)
        for label in labels:
            self.last[label] = k*self.dt
        self.counts.update(labels)

    def report(self):
        n = self.counts["carry"]
        return dict(first=self.first, last_s=self.last, steps=dict(self.counts),
                    bilateral_fraction=1-self.counts["non_bilateral"]/n,
                    longest_gap_s=self.longest*self.dt,
                    supported_through_settle=bool(self.support) and all(self.support),
                    opening_recontacts=self.recontacts, final_open_separation_s=self.separation_s,
                    max_slip_mm=self.max_slip_mm, max_slip_deg=self.max_slip_deg, opening=self.release,
                    carried_tick_range=[float(equivalent_tick(a)) for a in (self.min_angle, self.max_angle)])


def evaluate(cfg, states, contacts):
    start, final = states["initial"], states["settle"]
    close = states["close"]
    for state in states.values():
        state["relative"] = score_geometry(cfg, start, state)
    for phase in CARRY:
        states[phase]["slip_tool_mm"] = np.subtract(states[phase]["blue_tool_mm"], close["blue_tool_mm"]).tolist()
    dx = np.subtract(close["blue"]["center_mm"], start["blue"]["center_mm"])
    released = np.subtract(final["blue"]["center_mm"], states["touchdown"]["blue"]["center_mm"])
    low, high = cfg["gripper_ticks"]["holding_tick_range"]
    angles = [close["jaw_tick"], *contacts["carried_tick_range"]]
    lo, hi = JAW["train_tick_bounds"]
    tests = dict(bilateral=close["bilateral"] and contacts["bilateral_fraction"] == 1.,
                 tick_window=min(angles) >= low and max(angles) <= high,
                 calibrated=min(angles) >= lo and max(angles) <= hi,
                 lifted=states["lift"]["blue"]["center_mm"][2]-start["blue"]["center_mm"][2]
                 > cfg["m22_stack"]["cube_edge_mm"],
                 allowed_contacts="forbidden" not in contacts["first"],
                 released=contacts["final_open_separation_s"] is not None and contacts["supported_through_settle"],
                 settled=all(final[c]["speed_mm_s"] < 1. and final[c]["spin_deg_s"] < 1.
                             and final[c]["tilt_deg"] <= 2. for c in ("blue", "green")),
                 geometry=final["relative"]["geometry_ok"])
    return dict(checks=tests, simulation_pass=all(tests.values()), close_shift_mm=dx.tolist(),
                release_shift_mm=released.tolist(), contacts=contacts, states=states)


def free_release(cfg, model, reference, state, *, level, match_clearance=False):
    """独立对照世界。复制开爪前两块位姿、速度，手臂置于 Home，观察重力下的落稳。"""
    probe = mj.MjData(model)
    probe.qpos[:5] = reference.q[0]
    probe.qpos[5] = jaw_rad(reference.initial_tick)
    probe.ctrl[:] = probe.qpos[:6]
    for color in ("blue", "green"):
        body = state[color]
        joint = probe.joint(color+"_cube_free")
        joint.qpos[:3] = np.asarray(body["center_mm"])/1000
        joint.qpos[3:] = body["quat_wxyz"]
        joint.qvel[:] = [*body["velocity_m_s"], *body["spin_local_rad_s"]]
        if color == "blue" and level:
            if match_clearance:
                rotation = np.empty(9)
                mj.mju_quat2Mat(rotation, joint.qpos[3:])
                edge_m = cfg["m22_stack"]["cube_edge_mm"]/1000
                joint.qpos[2] -= (sum(abs(rotation[6:]))-1)*edge_m/2
            angle = np.deg2rad(body["yaw_deg"])/2
            joint.qpos[3:] = [np.cos(angle), 0., 0., np.sin(angle)]
    initial = probe.qpos[6:9].copy()*1000
    # 同一张桌、相同接触参数。放平时分别保留几何中心高度与最低角净空。
    for _ in range(round(1/reference.dt)):
        probe.qpos[:6] = probe.ctrl
        probe.qvel[:6] = 0.
        mj.mj_step(model, probe)
    mj.mj_forward(model, probe)
    if any(w.number for w in probe.warning) or not np.isfinite(probe.qpos).all():
        raise RuntimeError("Unstable free release")
    final = checkpoint(model, probe)
    return dict(relative=score_geometry(cfg, state, final),
                initial_mm=initial.tolist(), shift_mm=np.subtract(final["blue"]["center_mm"], initial).tolist(),
                blue=final["blue"])


def replay(cfg, model, data, physics, reference):
    monitor = ContactLog(model, reference.dt)
    states = simulate(model, data, physics, reference, monitor=monitor)
    result = evaluate(cfg, states, monitor.report())
    if result["checks"]["lifted"] and states["touchdown"]["bilateral"]:
        result["no_fingers"] = {
            name: free_release(cfg, model, reference, states["touchdown"], level=name != "same_pose",
                               match_clearance=name == "level_same_clearance")
            for name in ("same_pose", "level", "level_same_clearance")}
    return result
