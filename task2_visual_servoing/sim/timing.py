"""在 compare_mujoco_timing 创建的 P0 归档中运行，复用生产观测、状态机和写前复核。"""

from collections import deque
from contextlib import redirect_stdout
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import State
from ..core.kinematics import SO101Kinematics
from ..core.servo_bus import MotionCanceled, SO101ServoBus, STREAM_FEEDBACK_LIMIT_DEG
from ..core.wrist_stream import WristFrame
from ..scripts import run_task2_pick_stack as pick
from ..scripts.compare_ibvs_timing import Plant, SCENARIOS, read_log
from .response import EncoderPlant, Response
from .sensors import Cameras

CASES = (*SCENARIOS, "duplicate", "write_stall")


class EndTrial(Exception):
    """记录到首个终态或缓降回退后停止，绝不执行抓取。"""


class Trial:
    """时间为虚拟单调秒，寄存器以电机角度（deg）表示。"""

    def __init__(self, cfg, cadence, scenario, backend, params):
        self.cfg, self.cadence, self.scenario, self.params = cfg, cadence, scenario, params
        self.kin = kin = SO101Kinematics(cfg)
        self.bounds = kin.bounds
        self.args = SimpleNamespace(show=False, save_overlay=False, track_only=False)
        self.rng = np.random.default_rng(params["seed"])
        top = cfg["geometry"]["table_z_mm"] + kin.cube_edge_mm
        start = [273., 191.] if scenario == "far" else [227., -17.]
        settings = cfg["state_machine"]
        q = kin.topdown_ik(np.r_[start, top+settings["hover_offset_mm"]], settings["tilt_deg"], None,
                           seed=np.asarray(cfg["home_deg"]))
        if params.get("response") is None:
            self.plant = Plant(q)
        else:
            self.plant = EncoderPlant(kin, q, Response.parse(params["response"]))
        self.previous = self.encoder(q)
        self.history = deque([(0., self.previous.copy())], maxlen=14)
        self.cube = np.r_[kin.forward_tcp(q)[:2, 3], top]
        tool = kin.forward_tool(q)
        yaw = np.degrees(np.arctan2(-tool[0, 1], tool[1, 1])) % 90.
        self.cam = Cameras(cfg, kin, backend, params["seed"], yaw)
        self.now = self.receive = 0.
        self.seq = self.skipped = 0
        self.wrist = SimpleNamespace(read_latest=self.read_latest, duplicate_frames=0)
        self.stalled = self.injected = False
        self.image = self.ext = self.entered = None
        self.last_ext = -1.
        self.events = []
        self.restamped = set()
        self.changed = set()
        self.onset = np.inf
        self.speed = {"slow": 30., "push": 350.}.get(scenario, 0.)

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += max(0., dt)

    def poll(self):
        if self.now >= 12.:
            raise EndTrial("timeout")

    def target(self, t):
        return self.cube + [0., min(35., self.speed*max(0., t-self.onset)), 0.]

    def encoder(self, q):
        return np.rint(q * 4096/360)*(360/4096) if self.params["quantize"] else q.copy()

    def read_latest(self, timeout):
        # 输入是已消费的间隔序列。将长等待折叠到本次采样，单槽合并处理积压。
        while True:
            dt, age = self.cadence[self.seq % len(self.cadence)]
            self.receive += dt
            self.seq += 1
            if self.receive + self.cadence[self.seq % len(self.cadence)][0] > self.now:
                break
            self.skipped += 1
        self.now = max(self.now, self.receive+age-.002)
        self.poll()
        lag = self.receive-self.onset
        first = lag >= 0 and not self.injected
        if first:
            self.injected = True
        offset = self.rng.normal(0., self.params["jitter_px"], 2)
        if self.scenario == "spike" and first:
            offset[0] += 11.
        window = {"gap": .060, "long_gap": .120, "freeze": .360, "restamp": .360, "duplicate": .360}
        if 0 <= lag < window.get(self.scenario, 0.):
            if self.scenario == "restamp":
                # 故意让上游漏过重复图，单测跟踪器的第二道防护。
                self.restamped.add(self.seq)
                return WristFrame(self.image, self.receive, self.seq, 1/dt)
            if self.scenario == "duplicate":
                self.wrist.duplicate_frames += 1
            raise TimeoutError
        exposure = self.receive-self.params["latency_ms"]/1000
        image = self.cam.wrist(self.plant.at(exposure), self.target(exposure), offset)
        if self.scenario == "miss" and first:
            image.fill(38)
        if self.scenario == "restamp" and not np.array_equal(image, self.image):
            self.changed.add(self.seq)
        self.image = image
        return WristFrame(image, self.receive, self.seq, 1/dt)

    def get_latest_cube(self):
        stamp = np.floor(self.now*30.)/30.
        if self.last_ext != stamp:
            q_est, _ = pick._sample_q(self.history, stamp)
            self.ext = self.cam.external(stamp, self.target(stamp), self.plant.at(stamp), q_est)
            self.last_ext = stamp
        return self.ext

    def open_gripper_percent(self):
        return self.cfg["grip_open"]

    def motor_snapshot(self):
        t = self.now + .001
        self.sleep(.002)
        q = self.encoder(self.plant.at(t))
        self.history.append((t, q))
        return np.r_[q, self.open_gripper_percent()], {}

    def hold_current_pose(self, bounds):
        self.sleep(.003)
        self.previous = self.encoder(self.plant.at(self.now))
        self.plant.command(self.now, self.previous)

    def send_stream_goal(self, target, gripper, bounds, *, actual_pose, z_dir, max_step_deg, before_write_cancel):
        q = actual_pose[:5]
        goal = np.clip(target, self.previous-max_step_deg, self.previous+max_step_deg)
        if self.params.get("feedforward"):
            # 只复用纯计算，不构建设备。保留旧回放的可选反馈量化，未模拟寄存器写入。
            limit = self.cfg["motion"]["gravity_feedforward_limit_deg"] if z_dir == "hold" else .2
            corrected = SO101ServoBus._gravity_goal(self, target, z_dir, limit)
            low = np.maximum.reduce((bounds[0], q-STREAM_FEEDBACK_LIMIT_DEG, self.previous-max_step_deg))
            high = np.minimum.reduce((bounds[1], q+STREAM_FEEDBACK_LIMIT_DEG, self.previous+max_step_deg))
            if np.any(low > high):
                raise ValueError("No safe virtual streaming interval")
            goal = np.clip(corrected, low, high)
        self.kin.check_step_safety(q, target, bounds=bounds, max_step_deg=STREAM_FEEDBACK_LIMIT_DEG)
        self.kin.check_step_safety(self.previous, goal, bounds=bounds, max_step_deg=max_step_deg)
        self.kin.check_step_safety(q, goal, bounds=bounds, max_step_deg=STREAM_FEEDBACK_LIMIT_DEG)
        self.sleep(self.params["compute_ms"]/1000)
        if self.scenario == "write_stall" and self.now >= self.onset and not self.stalled:
            self.sleep(.150)
            self.stalled = True
        if before_write_cancel():
            self.hold_current_pose(bounds)
            raise MotionCanceled("virtual write veto")
        self.sleep(.003)
        self.plant.command(self.now, goal)
        self.previous = goal

    def motion_log(self, row):
        if row["event"] == "pick_stream":
            row["sent_deg"] = self.previous.tolist() if row["sent"] else None
        self.events.append(row)
        if row["event"] != "pick_decision":
            return
        state = row["state"]
        if state == "IBVS_DESCENT" and self.entered is None:
            self.entered = self.now
            self.onset = self.now + .65
        if state == "FINAL_GRASP":
            raise EndTrial(state)
        if self.entered is not None and state != "IBVS_DESCENT":
            raise EndTrial(self.machine.last_transition_reason)
        if state not in ("IBVS_TRACK", "IBVS_DESCENT") or row["action"] == "SMOOTH_MOVE":
            raise EndTrial(state + " " + row["reason"])

    def run(self):
        factory = pick._pick_machine

        def at_hover(*args):
            self.machine = factory(*args)
            # 只设跟踪阶段。顶高、缓降锚点、速度窗口全部由生产链路从图像建立。
            self.machine.state = State.IBVS_TRACK
            return self.machine

        # 只暴露实机入口消费的设备接口，隐藏场景、真值和评分记录。
        clock = SimpleNamespace(monotonic=self.monotonic, sleep=self.sleep)
        arm = SimpleNamespace(motor_snapshot=self.motor_snapshot, open_gripper_percent=self.open_gripper_percent,
                              send_stream_goal=self.send_stream_goal, hold_current_pose=self.hold_current_pose)
        live = SimpleNamespace(arm=arm, bounds=self.bounds, args=self.args, poll=self.poll, motion_log=self.motion_log)
        gemini = SimpleNamespace(get_latest_cube=self.get_latest_cube)
        with patch.object(pick, "time", clock), patch.object(pick, "_pick_machine", at_hover), redirect_stdout(sys.stderr):
            try:
                pick._run_pick(self.cfg, self.kin, live, gemini, self.wrist, yolo_gate=False)
            except EndTrial as result:
                return self.score(str(result))
        raise RuntimeError("Unexpected end of trial")

    def restamp_motion(self, samples):
        """按实际交给跟踪器的历史插值角，量化重打时间戳期间的相机运动。"""
        reference = None
        rows = []
        for sample in samples:
            if sample["q_image_deg"] is None:
                continue
            camera = self.kin.forward_camera(np.asarray(sample["q_image_deg"]))
            seq = sample["frame_seq"]
            if seq in self.changed:
                reference = camera
            elif seq in self.restamped and reference is not None:
                delta = reference[:3, :3].T @ camera[:3, :3]
                rows.append(dict(seq=seq, translation_mm=float(np.linalg.norm(reference[:3, 3]-camera[:3, 3])),
                                 rotation_deg=float(np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2, -1, 1)))),
                                 frozen=sample["wrist_velocity_status"] == "frozen_frame"))
        return rows

    def score(self, outcome):
        decisions = [r for r in self.events if r["event"] == "pick_decision"]
        samples = [r for r in self.events if r["event"] in ("pick_sample", "descent")]
        writes = [r for r in self.events if r["event"] == "pick_stream"]
        fault = self.now >= self.onset and self.scenario not in ("static", "far")
        stops = [r["decision_s"] for r in decisions if r["decision_s"] >= self.onset
                 and r["action"] not in ("STREAM_JOINTS", "EXECUTE_GRASP")]
        stops += [r["completed_s"] for r in writes if not r["sent"] and r["completed_s"] >= self.onset]
        stats = self.cam.stats
        # 真值侧单独评分，不向控制端发送目标位姿、遮挡比例或未来状态。
        times = [r["decision_s"] for r in decisions]
        positions = np.array([self.kin.forward_tcp(self.plant.at(t))[:3, 3] for t in times])
        extra = None
        if self.speed and fault and times[-1] >= self.onset:
            z = self.kin.forward_tcp(self.plant.at(self.onset))[2, 3]
            extra = round(max(0., z-min(positions[np.array(times) >= self.onset, 2])), 3)
        return dict(backend=self.cam.backend, scenario=self.scenario, outcome=outcome, entered_s=self.entered,
                    restamp_motion=self.restamp_motion(samples) if self.scenario == "restamp" else [],
                    elapsed_s=round(self.now, 4), skipped=self.skipped, duplicates=self.wrist.duplicate_frames,
                    holds=sum(r["action"] == "HOLD" for r in decisions),
                    vetoes=sum(not r["sent"] for r in writes),
                    first_stop_ms=round((min(stops)-self.onset)*1000, 2) if fault and stops else None,
                    onset_s=self.onset if fault else None,
                    extra_down_mm=extra, max_xy_mm=round(max(float(np.linalg.norm(p[:2]-self.target(t)[:2]))
                                                          for t, p in zip(times, positions, strict=True)), 3),
                    first_miss=next((s for s in stats if not s["detected"]), None),
                    max_hidden=max(s["hidden"] for s in stats),
                    min_remaining=min(s["remaining"] for s in stats),
                    trace=[dict(**r, wrist_duplicates=s["wrist_duplicates"], wrist_velocity_status=s["wrist_velocity_status"],
                                receive_s=s["receive_s"], joint_s=s["joint_s"], gemini_mm=s["gemini_mm"],
                                wrist_mm=s["wrist_mm"], speed_mm_s=s["speed_mm_s"], tcp_mm=s["tcp_mm"])
                           for r, s in zip(decisions, samples, strict=True)], writes=writes)


def main(params):
    cv2.setNumThreads(1)
    cfg = load_config()
    names = params["scenario"] or CASES
    if set(names)-set(CASES) or any(not np.isfinite(params[k]) or params[k] < 0
                                       for k in ("jitter_px", "latency_ms", "compute_ms", "seed")):
        raise ValueError(f"Invalid parameters, scenarios: {CASES}")
    cadence = read_log(Path(params["log"]), cfg["state_machine"])[0] if params["log"] else [(1/30., .002)]
    backends = ["light", "mujoco"] + (["mesh"] if params["mesh"] else [])
    if params.get("solid"):
        backends.append("solid")
    results, comparisons = [], []
    for name in names:
        for backend in backends:
            row = Trial(cfg, cadence, name, backend, params).run()
            print(name, backend, row["outcome"], row["entered_s"], row["elapsed_s"],
                  row["min_remaining"], row["max_hidden"], file=sys.stderr)
            results.append(row)
        base = results[-len(backends)]
        for row in results[-len(backends)+1:]:
            comparisons.append(dict(scenario=name, backend=row["backend"], same_trace=row["trace"] == base["trace"],
                                    same_writes=row["writes"] == base["writes"], same_outcome=row["outcome"] == base["outcome"]))
    report = dict(parameters=params, intervals=len(cadence), results=results, comparisons=comparisons)
    value = json.dumps(report, indent=2, allow_nan=False)
    if params["output"]:
        with Path(params["output"]).open("x", encoding="utf-8") as f:
            f.write(value+"\n")
    else:
        print(value)


if __name__ == "__main__":
    main(json.loads(sys.argv[1]))
