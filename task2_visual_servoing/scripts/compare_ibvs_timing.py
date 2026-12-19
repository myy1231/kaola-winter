"""M2.1 缓降对照。仅离线，按控制端消费观测的顺序回放，独立生成曝光时的图像。"""

from __future__ import annotations

import argparse
from bisect import bisect_right
from collections import deque
from dataclasses import replace
import json
from pathlib import Path

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.descent_speed import SpeedReview
from ..control.m21_state_machine import ActionType, State
from ..core.kinematics import SO101Kinematics
from ..core.servo_bus import STREAM_FEEDBACK_LIMIT_DEG
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..perception.wrist_tracker import WristBlueTracker
from .run_task2_pick_stack import _pick_machine, _sample_q
from .test_ibvs_sim_offline import render_top

SCENARIOS = ("static", "spike", "miss", "gap", "long_gap", "freeze", "restamp", "slow", "push", "far")
POLICIES = ("instant", "trend", "review")


def read_log(path: Path, settings: dict) -> tuple[list, dict]:
    """间隔回放保留长短顺序。原始位置只参与独立的测速复算。"""
    cadence = []
    review = SpeedReview(settings)
    t = 0.
    peaks = []
    windows = []
    with path.open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            if row["event"] == "state":
                review.reset()
            if row["event"] != "descent":
                continue
            dt, age = row["wrist_dt_s"], row["wrist_age_s"]
            if dt == 0:
                continue
            if dt is None or age is None or row["wrist_mm"] is None:
                review.reset()
                if row["wrist_mm"] is not None:
                    review.update(t, t, np.asarray(row["wrist_mm"][:2]), None)
                continue
            if not np.isfinite([dt, age]).all() or dt < 0 or age < 0:
                raise ValueError("Invalid wrist interval or age")
            cadence.append((dt, age))
            t += dt
            speed = row["speed_mm_s"]
            result = review.update(t + age, t, np.asarray(row["wrist_mm"][:2]), speed)
            if review.trend is not None:
                windows.append(review.trend)
            if speed is not None and speed > review.limit:
                peaks.append(dict(instant=speed, trend=review.trend, review=result))
    if not cadence:
        raise ValueError("No usable descent intervals")
    return cadence, dict(intervals=len(cadence), windows=len(windows),
                         max_trend=max(windows, default=None), peaks=peaks)


class Plant:
    """分段常值目标下精确积分一阶响应，保留旧段用于回查曝光时刻。"""

    def __init__(self, q):
        self.times = [0.]
        self.states = [(q, q)]

    def at(self, t):
        i = max(0, bisect_right(self.times, t) - 1)
        q, goal = self.states[i]
        return q + (goal - q) * (1. - np.exp(-max(0., t-self.times[i]) / .038))

    def command(self, t, goal):
        if t < self.times[-1]:
            raise ValueError("Out-of-order command")
        self.states.append((self.at(t), goal))
        self.times.append(t)


def simulate(cfg, cadence, scenario, policy, *, seed=7, latency=.056, jitter=0., compute=.005,
             write=.003, quantize=False, bias_deg=0.):
    """从已对准的缓降起点运行至下探授权、首次中断或超时。全部时刻为虚拟秒。"""
    kin = SO101Kinematics(cfg)
    machine = _pick_machine(cfg, kin, kin.bounds, False)
    tracker = WristBlueTracker(cfg, kin, yolo_gate=False)
    settings = cfg["state_machine"]
    review = SpeedReview(settings)
    machine.speed_review = review if policy == "review" else None
    rng = np.random.default_rng(seed)
    top = 37.6
    start = [273., 191.] if scenario == "far" else [227., -17.]
    q0 = kin.topdown_ik(np.r_[start, top+settings["hover_offset_mm"]], 25., None,
                        seed=np.asarray(cfg["home_deg"]))
    plant = Plant(q0)
    tool = kin.forward_tool(q0)
    yaw = np.degrees(np.arctan2(-tool[0, 1], tool[1, 1])) % 90.
    cube = np.r_[kin.forward_tcp(q0)[:2, 3], top]
    machine.state = State.IBVS_DESCENT
    machine.z_top_mm = top
    machine._descent_z = top + settings["hover_offset_mm"]
    machine._last_descent_velocity_s = 0.
    compensation = cfg["wrist_tracker"]["capture_latency_s"]
    velocity = {"slow": 30., "push": 350.}.get(scenario, 0.)
    onset = .65

    def target(t):
        return cube + [0., min(35., velocity * max(0., t-onset)), 0.]

    def gemini(t):
        stamp = np.floor(t * 30.) / 30.
        return ExternalCubeEstimate(target(stamp), top, 1700, .98, .98, (320, 240, 45, 45), stamp)

    def encoder(q):
        q = q + np.array([0., bias_deg, 0., 0., 0.])
        return np.rint(q * 4096 / 360) * (360 / 4096) if quantize else q.copy()

    # 模拟悬停结束前已积累的编码器、腕部跟踪历史。
    history = deque(((i / 30., encoder(q0)) for i in range(-13, 1)), maxlen=14)
    image = render_top(kin, q0, cube, cfg["image_size"], yaw_deg=yaw)
    obs = tracker.observe(image, 0., encoder(q0), np.zeros(5), top)
    machine._descent_anchor = obs.center_base_mm[:2].copy()
    machine._descent_external = gemini(0.).center_xyz_base_mm.copy()
    if policy == "review":
        review.seed(0., obs.center_base_mm[:2])
    received = available = 0.
    pause = stop = retreat = None
    holds = recoveries = vetoes = 0
    max_error = extra = 0.
    longest = 0.
    reason = "timeout"
    dropped = restamped_writes = 0
    stale_writes = 0
    previous_goal = encoder(q0)
    fault_duration = {"gap": .060, "long_gap": .120, "freeze": .360, "restamp": .360}.get(scenario, 0.)
    for i in range(1000):
        dt, age = cadence[i % len(cadence)]
        received += dt
        if received > 12.:
            break
        # 输入为已消费的接收序列。推理超时会使多个已到帧被单槽缓存合并。
        if received + cadence[(i+1) % len(cadence)][0] <= available:
            dropped += 1
            continue
        now = max(received + age, available + .002)
        joint_time = now - .001
        q = encoder(plant.at(joint_time))
        history.append((joint_time, q))
        _, dq = _sample_q(history, now)
        ext = gemini(now)
        interrupted = onset <= received < onset + fault_duration
        offset = rng.normal(0., jitter, 2)
        if scenario == "spike" and received >= onset and received-dt < onset:
            offset[0] += 11.
        if interrupted and scenario in ("miss", "gap", "long_gap", "freeze"):
            # 无新帧 / 序号与时间戳均冻结，实机超时仅短暂保留上次观测。
            if obs is not None and now-obs.timestamp_s > settings["wrist_max_age_s"]:
                tracker.invalidate_velocity("unusable_frame")
                obs = None
        elif now - received > settings["wrist_max_age_s"]:
            tracker.invalidate_velocity("unusable_frame")
            obs = None
        else:
            if not (interrupted and scenario == "restamp"):
                exposure = received - latency
                image = render_top(kin, plant.at(exposure), target(exposure), cfg["image_size"],
                                   yaw_deg=yaw, jitter_px=offset)
            if scenario == "miss" and received >= onset and received-dt < onset:
                image.fill(38)
            qi, dqi = _sample_q(history, received-compensation)
            obs = tracker.observe(image, received, qi, dqi, top, external=ext)
            if policy == "trend":
                if obs is None or not obs.velocity_valid:
                    review.reset()
                else:
                    review.fit(received, obs.center_base_mm[:2])
                    if review.trend is not None:
                        obs = replace(obs, target_speed_mm_s=review.trend)

        action = machine.step(now, q, dq, obs, ext)
        available = now + compute + write
        apply = available
        tcp = kin.forward_tcp(plant.at(apply))[:3, 3]
        max_error = max(max_error, float(np.linalg.norm(tcp[:2]-target(apply)[:2])))
        if velocity and apply >= onset:
            extra = max(extra, float(kin.forward_tcp(plant.at(onset))[2, 3] - tcp[2]))
        if action.kind == ActionType.ABORT:
            reason = f"ABORT: {action.reason}"
            break
        if action.kind == ActionType.EXECUTE_GRASP:
            reason = "FINAL_GRASP"
            break
        if machine.state != State.IBVS_DESCENT:
            reason = machine.last_transition_reason
            if machine.state == State.IBVS_TRACK:
                retreat = apply
                if stop is None and apply >= onset:
                    stop = apply
            break

        hold = action.kind == ActionType.HOLD
        before_write = now + compute
        latest = gemini(before_write)
        if not hold and (obs is None or before_write-obs.timestamp_s > settings["wrist_max_age_s"]
                         or before_write-ext.timestamp_s > settings["external_max_age_s"]
                         or np.linalg.norm(latest.center_xyz_base_mm - machine._descent_external)
                         > settings["push_shift_mm"]):
            hold = True
            vetoes += 1
            tracker.invalidate_velocity("write_canceled")
            machine.controller.reset()
            history.clear()
            obs = None
        if hold:
            if pause is None:
                holds += 1
                pause = apply
                if stop is None and apply >= onset:
                    stop = apply
            goal = encoder(plant.at(apply))
        else:
            if pause is not None:
                recoveries += 1
                longest = max(longest, apply-pause)
                pause = None
            # 与流式执行器区分两类边界。逐指令步长相对上一目标，跟随偏差相对反馈。
            try:
                kin.check_step_safety(q, action.q_deg, max_step_deg=STREAM_FEEDBACK_LIMIT_DEG)
                limit = action.max_step_deg
                goal = np.clip(action.q_deg, previous_goal-limit, previous_goal+limit)
                kin.check_step_safety(previous_goal, goal, max_step_deg=limit)
                kin.check_step_safety(q, goal, max_step_deg=STREAM_FEEDBACK_LIMIT_DEG)
            except ValueError as error:
                reason = f"SAFETY: {error}"
                break
            if apply - obs.timestamp_s > settings["wrist_max_age_s"]:
                stale_writes += 1
            if interrupted and scenario == "restamp":
                restamped_writes += 1
        previous_goal = goal
        plant.command(apply, goal)

    def response(t):
        return None if not velocity or t is None or t < onset else round((t-onset)*1000, 2)

    return dict(scenario=scenario, policy=policy, outcome=reason, skipped=dropped, restamped_writes=restamped_writes,
                stale_at_apply=stale_writes, holds=holds, resumed=recoveries,
                longest_recovery_ms=round(longest*1000, 2), write_vetoes=vetoes,
                stop_ms=response(stop), retreat_ms=response(retreat), extra_down_mm=round(extra, 3),
                max_xy_mm=round(max_error, 3), elapsed_s=round(available, 4))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--log", type=Path, help="motion.jsonl containing descent records")
    parser.add_argument("--output", type=Path)
    parser.add_argument("--scenario", choices=SCENARIOS, action="append")
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--latency-ms", type=float, default=56.)
    parser.add_argument("--compensation-ms", type=float)
    parser.add_argument("--compute-ms", type=float, default=5.)
    parser.add_argument("--write-ms", type=float, default=3.)
    parser.add_argument("--jitter-px", type=float, default=0.)
    parser.add_argument("--quantize", action="store_true")
    parser.add_argument("--bias-deg", type=float, default=0., help="Fixed shoulder encoder bias")
    args = parser.parse_args()
    cfg = load_config()
    if args.compensation_ms is not None:
        cfg["wrist_tracker"]["capture_latency_s"] = args.compensation_ms / 1000.
    params = dict(latency=args.latency_ms/1000., compute=args.compute_ms/1000., write=args.write_ms/1000.,
                  jitter=args.jitter_px, quantize=args.quantize, seed=args.seed)
    if any(not np.isfinite(x) or x < 0 for x in (*params.values(), cfg["wrist_tracker"]["capture_latency_s"])):
        parser.error("timing, jitter and seed must be finite and nonnegative")
    if not np.isfinite(args.bias_deg):
        parser.error("bias must be finite")
    params["bias_deg"] = args.bias_deg
    cv2.setNumThreads(1)
    cadence, replay = read_log(args.log, cfg["state_machine"]) if args.log else ([(1/30., .002)], None)
    results = [simulate(cfg, cadence, name, policy, **params)
               for name in args.scenario or SCENARIOS for policy in POLICIES]
    report = dict(parameters=params, compensation_s=cfg["wrist_tracker"]["capture_latency_s"],
                  source=str(args.log) if args.log else "30Hz", replay=replay, results=results)
    data = json.dumps(report, indent=2, allow_nan=False)
    if args.output:
        with args.output.open("x", encoding="utf-8") as f:
            f.write(data + "\n")
    else:
        print(data)


if __name__ == "__main__":
    main()
