"""用悬停实录或合成摆位、合成腕部图和 task2-sim 空爪响应离线跑 M2.1，可另做自由块接触评分。

默认从首次悬停到位开始，--from-plunge 由实录预抓反馈和前一条流式目标开始。Gemini 提供固定在线估计，F6 夹持位置和负载是桩值。
控制器不接收 MuJoCo 真值，闭爪时间扫描独立于控制回放。无串口、相机或模型推理。
"""

from __future__ import annotations

import argparse
from concurrent.futures import ProcessPoolExecutor
from contextlib import redirect_stdout
from dataclasses import dataclass
from functools import partial
import io
from itertools import product
import json
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import ActionType, State
from ..control.m22_state_machine import M22StateMachine
from ..core import servo_bus
from ..core.kinematics import JOINTS, SO101Kinematics
from ..perception.cube_model_rgbd import CubePoseEstimate
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from . import run_task2_pick_stack as runner
from .test_ibvs_sim_offline import render_top
from .test_task2_pbvs_sim_offline import EncoderBus, GeminiRenderer

# Hz、相机时延 ms、像素高斯抖动标准差。独立重复，避免作业调度顺序改变样本。
PROFILES = ((30, 56, 0.), (25, 56, .3), (20, 48, .3), (25, 65, .55), (15, 56, 0.), (30, 70, .2))
# 五轴空爪标定值及敏感性对照。比例仅用于离线扰动，不代表实测范围。
RESPONSE_KEYS = ("tau_s", "deadband_deg", "gravity_deg_per_nm", "delay_s")
RESPONSE_SCALES = ((1., 1., 1., 1.), (1.4, 1., 1., 1.3), (.7, 1., 1., .7),
                   (1., 1.15, 1., 1.), (1., .85, 1., 1.), (1., 1., 1.1, 1.), (1., 1., .9, 1.),
                   (1.25, 1.1, 1.08, 1.25), (.75, .9, .92, .75), (1., 1., 1., 1.8))


@dataclass(frozen=True)
class Start:
    source: str
    sample_id: int
    q: np.ndarray
    sent: np.ndarray
    blue: np.ndarray
    external: np.ndarray | None
    yaw_deg: float
    yaw_fallback: bool
    contact_green: tuple[float, float, float] | None = None
    from_plunge: bool = False


def near_grid():
    """近中区 48 个合成起点。将绿块移出抓取区，专门检查夹指和蓝块接触。"""
    cfg = load_config()
    kin = SO101Kinematics(cfg)
    sm = cfg["state_machine"]
    for x, y, yaw in product((190, 225, 265, 300), (-40, 20, 85, 135), (0, 38, 78)):
        top = np.array([x, y, 38.8])
        q = kin.topdown_ik(top + [0., 0., sm["hover_offset_mm"]], sm["tilt_deg"], yaw,
                           seed=np.asarray(cfg["home_deg"]))
        yield Start(f"synthetic/{x}_{y}_{yaw}", 0, q, q.copy(), top, top.copy(), float(yaw), False,
                    contact_green=(205., -170., 12.))


def read_start(path: Path, missing_yaw_deg: float | None) -> Start:
    """逐行取同次悬停发送角及首个有两路观测的跟踪样本，不拼接不同轮次。"""
    if path.is_dir():
        path = path / "motion.jsonl"
    hover = None
    with path.open(encoding="utf-8") as records:
        for line in records:
            row = json.loads(line)
            if row["event"] == "smooth_done":
                hover = row if row["label"] == "M2.1 Initial hover" else None
            if (hover is None or row["event"] != "pick_sample" or row["state"] != "IBVS_TRACK"
                    or row.get("wrist_mm") is None or row.get("gemini_mm") is None):
                continue
            return _start(path, row, hover["sent"], missing_yaw_deg)
    raise ValueError(f"{path}: no paired tracking sample after initial hover")


def _start(path: Path, row: dict, goal: list, missing_yaw_deg: float | None, *, from_plunge=False) -> Start:
    missing = row.get("wrist_yaw_deg") is None
    yaw = missing_yaw_deg if missing else row["wrist_yaw_deg"]
    if yaw is None:
        raise ValueError(f"{path}: missing wrist yaw, specify --missing-yaw-deg")
    q, sent, blue = [np.asarray(x, float) for x in (row["joint_deg"], goal, row["wrist_mm"])]
    ext = None if from_plunge and row.get("gemini_mm") is None else np.asarray(row["gemini_mm"], float)
    if (q.shape != (5,) or sent.shape != (5,) or blue.shape != (3,)
            or not np.isfinite(np.r_[q, sent, blue, yaw]).all()
            or (ext is not None and (ext.shape != (3,) or not np.isfinite(ext).all()))):
        raise ValueError(f"{path}: invalid hover or plunge sample")
    if ext is not None:
        ext[2] = blue[2]
    return Start(str(path), row["sample_id"], q, sent, blue, ext, float(yaw), missing, from_plunge=from_plunge)


def read_plunges(path: Path, missing_yaw_deg: float | None) -> list[Start]:
    """按本次预抓帧和紧邻的已发送缓降指令配对。拒绝跨轮、取消或缺失的预紧。"""
    if path.is_dir():
        path = path / "motion.jsonl"
    starts = []
    pending = goal = sent_id = sample = None
    with path.open(encoding="utf-8") as records:
        for line in records:
            row = json.loads(line)
            kind = row["event"]
            if kind in ("smooth_start", "freeze", "pick_sample"):
                pending = goal = sent_id = sample = None
            elif kind == "stream":
                pending, goal, sent_id, sample = row["sent"], None, None, None
            elif kind == "pick_stream":
                goal = pending if row["sent"] is True else None
                pending, sent_id = None, row["sample_id"]
            elif kind == "descent":
                sample = row
            elif kind == "pick_plunge":
                if (sample is None or goal is None or sample["sample_id"] != row["sample_id"]
                        or sent_id != row["sample_id"] - 1):
                    raise ValueError(f"{path}: unpaired pregrasp at sample {row['sample_id']}")
                starts.append(_start(path, sample, goal, missing_yaw_deg, from_plunge=True))
                pending = goal = sent_id = sample = None
    if not starts:
        raise ValueError(f"{path}: no recorded plunge")
    return starts


class PickEncoder(EncoderBus):
    """12 月 20 日实录零点，F1/F2/F4/F5 以半格为中心。"""

    def __init__(self, q):
        super().__init__(q, gripper_tick=2150)
        self.position.update(self.ticks(q))
        self.goal.update(self.ticks(q))

    @staticmethod
    def _zero(i):
        return 2050.5 if i in (0, 1, 3, 4) else 2050.

    def ticks(self, q):
        return {name: round(q[i]/self.degrees_per_tick + self._zero(i)) for i, name in enumerate(JOINTS)}

    def _normalize(self, values):
        return super()._normalize({i: tick - self._zero(i) + 2050 for i, tick in values.items()})

    def _unnormalize(self, values):
        return super()._unnormalize({i: q + (self._zero(i)-2050)*self.degrees_per_tick
                                     for i, q in values.items()})


class _Clock:
    now = 0.

    def monotonic(self):
        return self.now

    def sleep(self, dt):
        self.now += dt


class _ResponseBus(PickEncoder):
    def __init__(self, start, plant, clock):
        super().__init__(start.q)
        self.clock, self.plant = clock, plant
        self.goal.update(self.ticks(start.sent))
        self.goal["gripper"] = self.position["gripper"]
        self.plant.command(0., start.sent)

    def sync_read(self, register, *, normalize):
        self.position.update(self.ticks(self.plant.at(self.clock.now)))
        return super().sync_read(register, normalize=normalize)

    def sync_write(self, register, values, *, normalize):
        super().sync_write(register, values, normalize=normalize)
        if register == "Goal_Position":
            self.position["gripper"] = max(1818, self.position["gripper"])
            if any(m in values for m in JOINTS):
                q = [(self.goal[m]-self._zero(i))*self.degrees_per_tick for i, m in enumerate(JOINTS)]
                self.plant.command(self.clock.now, q)


def run_control(cfg, kin, start, plant, profile, linked, *, acquire_yaw_deg=None,
                hover_prealign=False, trace=None):
    """调用实际单抓入口。保留发送、时效、持物和路径检查，仅替代外设、时钟和初态。"""
    if not start.from_plunge and cfg.get("wrist_tracker", {}).get("fit_3d_cube", False):
        # render_top 仅绘制顶面 2D 薄片（不含 40 mm 立方体立面），合成回放须关闭 3D 立面轮廓拟合。
        cfg = {**cfg, "wrist_tracker": {**cfg["wrist_tracker"], "fit_3d_cube": False}}
    hz, delay_ms, jitter = profile
    rng = np.random.default_rng(42)
    clock = _Clock()
    bus = _ResponseBus(start, plant, clock)
    arm = bus.arm(cfg, kin)
    if start.from_plunge:
        # 末次流式目标已取整到 0.01°，恢复到可表示的 tick 再交给实际的连续限步。
        bus.goal["gripper"] = bus.position["gripper"] = 2146
        arm._last_sent_q = arm._decode(bus.goal)[:5]
        arm._last_sent_gripper = arm.motor_snapshot()[0][-1]
    elif acquire_yaw_deg is None:
        arm._last_settled_goal = (start.sent.copy(), start.q.copy())
    events = []
    seq, last = 0, 0.
    original = runner._pick_machine

    def from_record(*args, **kwargs):
        machine = original(*args, **kwargs)
        if acquire_yaw_deg is not None:
            return machine
        if not start.from_plunge:
            machine.state = State.IBVS_TRACK
            return machine
        if not machine.static_descent:
            raise ValueError("Pregrasp replay requires static descent")
        machine.state = State.IBVS_DESCENT
        machine._descent_anchor = start.blue[:2].copy()
        machine._descent_z = kin.forward_tcp(start.q)[2, 3]
        # 实录已满足稳定时间。只给入爪决策提供当次腕部估计，不合成后续追踪。
        machine._stable_since = -machine.cfg["final_settle_s"]
        step = machine.step

        def first_decision(now, q, qdot, obs, ext):
            if machine.state == State.DONE:
                return step(now, q, qdot, obs, ext)
            if machine.state != State.IBVS_DESCENT:
                raise RuntimeError(f"Pregrasp replay interrupted: {machine.last_transition_reason}")
            measured = SimpleNamespace(center_base_mm=start.blue, base_yaw_deg=start.yaw_deg,
                                       timestamp_s=now, orientation_valid=True, partial_occlusion=False)
            # 若当前配置不再接纳该起姿，绝不能把未记录的图像特征当作下一拍输入。
            with patch.object(machine, "_stream", side_effect=RuntimeError("Recorded pregrasp no longer settled")):
                action = step(now, q, qdot, measured, ext)
            if action.kind != ActionType.EXECUTE_GRASP:
                raise RuntimeError(f"Recorded pregrasp rejected: {action.reason or machine.settle_blocker}")
            return action

        machine.step = first_decision
        return machine

    def frame(timeout):
        nonlocal seq, last
        if start.from_plunge:
            raise TimeoutError
        seq += 1
        # 虚拟时钟持续前进，超时由实机状态机按配置判定。
        last = max(last + 1/hz, clock.now - .003)
        clock.now = last + .003
        image = render_top(kin, plant.at(last-delay_ms/1000), start.blue, cfg["image_size"],
                           yaw_deg=start.yaw_deg, jitter_px=rng.normal(0., jitter, 2))
        return SimpleNamespace(bgr=image, timestamp_s=last, seq=seq)

    def estimate():
        if start.external is None:
            return None
        if acquire_yaw_deg is not None:
            # 平滑移动期间外置仍在更新，合成固定目标，无腕部帧也须刷新时间戳。
            return ExternalCubeEstimate(start.external, start.blue[2], 1700., None, .98,
                                        (320, 240, 45, 45), clock.now, acquire_yaw_deg, 1.8)
        return ExternalCubeEstimate(start.external, start.blue[2], 1700., .98, .98, (320, 240, 45, 45), last)

    def log(event):
        if trace is not None:
            trace(clock.now, event)
        if start.from_plunge and event["event"] == "pick_stream":
            raise RuntimeError("Unexpected stream command in pregrasp replay")
        if event["event"] == "pick_decision" and event["action"] != "EXECUTE_GRASP":
            clock.sleep(.025)  # 合成从观测到发送的计算耗时
        if event["event"] in ("pick_plunge", "pick_pre_tilt_done", "pick_pre_tilt_recheck",
                              "pick_grip", "smooth_moving", "smooth_settling", "smooth_done"):
            events.append({"t_sim": clock.now, **event})

    arm._motion_logger = log
    gemini = GeminiRenderer(cfg) if acquire_yaw_deg is not None else SimpleNamespace()
    gemini.get_latest_cube = estimate
    gemini.get_capture_timestamp_s = lambda: clock.now-.03
    flags = [] if linked else ["--pick-only"]
    args = runner._arguments(flags + ["--hover-prealign" if hover_prealign else "--no-hover-prealign"])
    live = runner._LiveArm(arm, kin.bounds, args, log)
    live.pick_table_z_mm = start.blue[2]-kin.cube_edge_mm
    with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
          patch.object(runner, "_pick_machine", from_record), redirect_stdout(io.StringIO())):
        machine = runner._run_pick(cfg, kin, live, gemini, SimpleNamespace(read_latest=frame), yolo_gate=False)
    if machine.state != State.DONE:
        raise RuntimeError(f"Unexpected terminal state {machine.state}")
    return machine, events


def check_transit(cfg, kin, machine, events, green_pose):
    """只检查已有 M2.2 初始几何规划。绿块的 XY、顶高（mm）和偏航（°）由调用方给定。"""
    lift = next(e for e in reversed(events) if e["event"] == "smooth_done" and e["label"] == "M2.1 lift")
    q = np.asarray(lift["actual"][:5])
    controller = runner._stack_controller(cfg, kin, kin.bounds, machine)
    stack = M22StateMachine(cfg, kin, controller)
    green = CubePoseEstimate(np.asarray(green_pose[:3]), green_pose[3], 1., 0., 1.)
    try:
        stack._plan_transit(q, green, controller.blue_pose(q))
    except ValueError as exc:
        return dict(planned=False, reason=str(exc))
    return dict(planned=True, place_cube_tilt_deg=stack.actual_place_cube_tilt_deg)


def score_contact(cfg, kin, start, events, close_s):
    """按 P2 40 Hz 闭爪规程重放五轴反馈。只评估下探、夹持与起升。"""
    from ..sim.dynamics import JAW, Reference, simulate
    from ..sim.scene import Layout, load_scene
    from ..sim.transport import CANDIDATE, ContactLog

    hz = cfg["motion"]["control_hz"]
    dt, initial = .001, 2146
    final = cfg["gripper_ticks"]["close_goal_tick"]
    if hz != 40 or initial-16*round(hz*close_s) > final:
        raise ValueError("Expected a complete 40 Hz closure schedule")
    poses, ticks, phases = [], [], []
    # 若存在阶段 A（高空预调角/复核微调），一并交由 MuJoCo 以 "descent" 阶段检验是否提前碰块。
    stage_map = (
        ("M2.1 pre_tilt", "descent"),
        ("M2.1 pre_tilt_refine", "descent"),
        ("M2.1 plunge", "plunge"),
        ("M2.1 lift", "lift"),
    )
    for label, phase in stage_map:
        for e in events:
            if e.get("label") == label and e["event"] in ("smooth_moving", "smooth_settling"):
                poses.append(e["actual"][:5])
                phases.append(phase)
                ticks.append(initial if phase != "lift" else final)
        if phase == "plunge":
            for _ in range(round(hz*close_s)):
                poses.append(poses[-1])
                phases.append("close")
                ticks.append(max(final, ticks[-1]-16))
    ref = Reference.build(kin, np.arange(len(poses)+1)/hz, [poses[0], *poses], [*ticks, ticks[-1]],
                          phases, initial, cfg["motion"]["acceleration"], dt)
    geometry = dict(cfg["geometry"], table_z_mm=start.blue[2]-kin.cube_edge_mm)
    green = {} if start.contact_green is None else {"green": start.contact_green}
    layout = Layout((*start.blue[:2], start.yaw_deg), source=None, target=None, **green)
    model, data = load_scene(dict(cfg, geometry=geometry), kin, "848x530", layout)
    monitor = ContactLog(model, dt)
    states = simulate(model, data, CANDIDATE, ref, monitor=monitor)
    contact = monitor.report()
    rise = states["lift"]["blue"]["center_mm"][2] - states["initial"]["blue"]["center_mm"][2]
    ticks = [states["close"]["jaw_tick"], *contact["carried_tick_range"]]
    low, high = cfg["gripper_ticks"]["holding_tick_range"]
    lo, hi = JAW["train_tick_bounds"]
    checks = dict(lifted=rise > kin.cube_edge_mm, close_bilateral=states["close"]["bilateral"],
                  lift_bilateral=contact["bilateral_fraction"] == 1., tick_window=low <= min(ticks) <= max(ticks) <= high,
                  calibrated=lo <= min(ticks) <= max(ticks) <= hi, allowed_contacts="forbidden" not in contact["first"])
    close_shift_xy = float(np.linalg.norm(
        np.subtract(states["close"]["blue"]["center_mm"][:2], states["initial"]["blue"]["center_mm"][:2])))
    return dict(close_s=close_s, rise_mm=rise, checks=checks, longest_gap_s=contact["longest_gap_s"],
                close_blue_tool_mm=states["close"]["blue_tool_mm"], lift_blue_tool_mm=states["lift"]["blue_tool_mm"],
                close_blue_tilt_deg=states["close"]["blue"]["tilt_deg"],
                lift_blue_tilt_deg=states["lift"]["blue"]["tilt_deg"],
                close_shift_xy_mm=close_shift_xy,
                max_slip_mm=contact["max_slip_mm"], max_slip_deg=contact["max_slip_deg"],
                tick_range=[min(ticks), max(ticks)],
                first_forbidden=contact["first"].get("forbidden"))


def trial(job, *, linked, close_times, green_pose, sm_overrides=None):
    from ..sim.response import EncoderPlant, Response

    start, profile, model, scales = job
    cfg = load_config()
    if sm_overrides:
        cfg["state_machine"].update(sm_overrides)
    kin = SO101Kinematics(cfg)
    scaled = {key: np.asarray(model[key]) * scale for key, scale in zip(RESPONSE_KEYS, scales, strict=True)}
    plant = EncoderPlant(kin, start.q, Response.parse(model | scaled))
    result = dict(log=start.source, sample_id=start.sample_id, profile=None if start.from_plunge else profile,
                  yaw_deg=start.yaw_deg,
                  yaw_fallback=start.yaw_fallback, response_scale=scales, done=False, contact=[])
    try:
        machine, events = run_control(cfg, kin, start, plant, profile, linked)
    except (RuntimeError, ValueError) as exc:
        return dict(result, failure=str(exc))
    plunge = next(e for e in events if e["event"] == "pick_plunge")
    target_xy = np.asarray(plunge["target_xy_mm"], dtype=float)
    plunge_steps = [e for e in events if e.get("label") == "M2.1 plunge" and e["event"] == "smooth_moving"]
    pre_tilt_steps = [e for e in events if e.get("label") in ("M2.1 pre_tilt", "M2.1 pre_tilt_refine")
                      and e["event"] in ("smooth_moving", "smooth_settling")]
    plunge_all = [e for e in events if e.get("label") == "M2.1 plunge"
                  and e["event"] in ("smooth_moving", "smooth_settling")]
    # 对开环和带守卫直插采用同一口径计算 M2.1 plunge 运动期实测最大横偏。
    if plunge_steps and all(e.get("plunge_xy_error_mm") is not None for e in plunge_steps):
        peak = max(e["plunge_xy_error_mm"] for e in plunge_steps)
    else:
        peak = max((float(np.linalg.norm(kin.forward_tcp(np.asarray(e["actual"][:5]))[:2, 3] - target_xy))
                    for e in plunge_steps), default=0.)
    recheck = next((e for e in events if e["event"] == "pick_pre_tilt_recheck"), None)
    pre_done = next((e for e in events if e["event"] == "pick_pre_tilt_done"), None)
    lift_done = next((e for e in reversed(events) if e["event"] == "smooth_done" and e.get("label") == "M2.1 lift"), None)
    grasp_dur_s = (round(lift_done["t_sim"] - plunge["t_sim"], 3)
                   if lift_done is not None and "t_sim" in lift_done and "t_sim" in plunge else None)
    if green_pose is not None:
        result["transit"] = check_transit(cfg, kin, machine, events, green_pose)
    return dict(result, done=True, plunge_mode=plunge.get("plunge_mode", "legacy"),
                pre_tilt_z_mm=plunge.get("pre_tilt_z_mm"),
                tilt_deg=plunge["tilt_deg"], lift_inset_mm=plunge["lift_inset_mm"],
                jaw_offset_mm=plunge["jaw_offset_mm"], target_xy_mm=plunge["target_xy_mm"],
                peak_xy_mm=round(peak, 3), plunge_moving_writes=len(plunge_steps),
                pre_tilt_writes=len(pre_tilt_steps), plunge_total_writes=len(plunge_all),
                grasp_duration_s=grasp_dur_s,
                pre_tilt_xy_err_mm=None if pre_done is None else pre_done["xy_error_mm"],
                recheck_status=None if recheck is None else recheck["status"],
                recheck_delta_mm=None if recheck is None else recheck["delta_mm"],
                shoulder_down_lead_deg=round(max(0., max((e["sent"][1] - e["actual"][1] for e in plunge_steps), default=0.)), 2),
                contact=[score_contact(cfg, kin, start, events, t) for t in close_times])


def attach_sim(root: Path):
    # 只给离线进程增加 sim 子包。控制器、配置、IK 和守卫均来自当前 task2。
    import task2_visual_servoing as package
    sys.dont_write_bytecode = True
    cv2.setNumThreads(1)
    module = str(root.resolve() / "task2_visual_servoing")
    if module not in package.__path__:
        package.__path__.append(module)
    from ..sim import response
    if Path(response.__file__).resolve() != Path(module) / "sim/response.py":
        raise RuntimeError("Unexpected task2-sim module path")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs", type=Path, nargs="*", help="run 目录或 motion.jsonl")
    parser.add_argument("--from-plunge", action="store_true", help="逐次由实录预抓起步，保留上拍预紧，不再渲染腕部帧")
    parser.add_argument("--near-grid", action="store_true", help="改用 48 个近中区合成起点，接触评分时绿块远离抓取区")
    parser.add_argument("--sim-root", required=True, type=Path, help="可信的 codex/task2-sim 工作树根目录")
    parser.add_argument("--missing-yaw-deg", type=float, help="仅为缺偏航的旧日志显式指定角度")
    parser.add_argument("--linked", action="store_true", help="使用联动策略，仍停在 M2.1 抬升结束")
    parser.add_argument("--green-pose", nargs=4, type=float, metavar=("X", "Y", "TOP", "YAW"),
                        help="联动后另查 M2.2 转运几何可行性，单位 mm、度，不执行叠放")
    parser.add_argument("--sweep", action="store_true", help="运行全部六组时延和噪声条件")
    parser.add_argument("--response-sweep", action="store_true", help="标称五轴响应与九组参数扰动")
    parser.add_argument("--close-s", nargs="+", type=float, default=[], help="另做 P2 评分，例 0.8 0.85")
    parser.add_argument("--plunge-mode", choices=("legacy", "pre_tilt_open_loop", "pre_tilt_guarded"),
                        help="覆盖 state_machine.plunge_mode")
    parser.add_argument("--pre-tilt-clearance-mm", type=float, help="高空预调角净空高度（mm，相对蓝块顶面）")
    parser.add_argument("--pre-tilt-policy", choices=("min", "nearest"), help="选角顺序：优先小角度或优先近预抓角")
    parser.add_argument("--pre-tilt-z-dir", choices=("auto", "hold", "none"), help="阶段 A 重力前馈模式")
    parser.add_argument("--plunge-open-loop-z-dir", choices=("down", "hold", "auto", "keep", "none"),
                        help="变体 1 开环直插重力前馈模式")
    parser.add_argument("--pre-tilt-wrist-recheck", action="store_true", help="阶段 A 停稳后启用 1 帧静态腕部二次复核")
    parser.add_argument("--preferred-fixed-gap-mm", type=float, help="固定指侧期望让位间隙（mm）")
    parser.add_argument("--plunge-max-step-deg", type=float, help="阶段 B 垂直直插单步上限（deg，默认用 fine_step_deg）")
    parser.add_argument("--max-dual-camera-xy-diff-mm", type=float,
                        help="覆盖双相机 XY 门卫阈值（仅用于回放未重标历史实录的控制力学对照）")
    parser.add_argument("--jobs", type=int, default=1)
    args = parser.parse_args(argv)
    if args.near_grid == bool(args.logs):
        parser.error("specify either recorded runs or --near-grid")
    if args.from_plunge and (args.sweep or args.near_grid):
        parser.error("--from-plunge requires logs and no camera sweep")
    if args.green_pose is not None and (not args.linked or not np.isfinite(args.green_pose).all()):
        parser.error("--green-pose needs --linked and a finite pose")
    if args.jobs < 1 or any(not .6 <= s <= 1.8 or abs(40*s-round(40*s)) > 1e-8 for s in args.close_s):
        parser.error("jobs must be positive, close-s must be 0.6..1.8 in 0.025 s steps")
    response = args.sim_root / "task2_visual_servoing/sim/data/encoder_response_20261220.json"
    try:
        if args.from_plunge:
            starts = [s for log in args.logs for s in read_plunges(log, args.missing_yaw_deg)]
        else:
            starts = list(near_grid()) if args.near_grid else [read_start(log, args.missing_yaw_deg) for log in args.logs]
        model = json.loads(response.read_text(encoding="utf-8"))["model"]
    except (ValueError, KeyError, OSError) as exc:
        parser.error(str(exc))
    sm_overrides = {}
    if args.plunge_mode is not None:
        sm_overrides["plunge_mode"] = args.plunge_mode
    if args.pre_tilt_clearance_mm is not None:
        sm_overrides["pre_tilt_clearance_mm"] = args.pre_tilt_clearance_mm
    if args.pre_tilt_policy is not None:
        sm_overrides["pre_tilt_tilt_policy"] = args.pre_tilt_policy
    if args.pre_tilt_z_dir is not None:
        sm_overrides["pre_tilt_z_dir"] = args.pre_tilt_z_dir
    if args.plunge_open_loop_z_dir is not None:
        sm_overrides["plunge_open_loop_z_dir"] = args.plunge_open_loop_z_dir
    if args.pre_tilt_wrist_recheck:
        sm_overrides["pre_tilt_wrist_recheck"] = True
    if args.preferred_fixed_gap_mm is not None:
        sm_overrides["preferred_fixed_gap_mm"] = args.preferred_fixed_gap_mm
    if args.plunge_max_step_deg is not None:
        sm_overrides["plunge_max_step_deg"] = args.plunge_max_step_deg
    if args.max_dual_camera_xy_diff_mm is not None:
        sm_overrides["max_dual_camera_xy_diff_mm"] = args.max_dual_camera_xy_diff_mm
    scales = RESPONSE_SCALES if args.response_sweep else RESPONSE_SCALES[:1]
    profiles = PROFILES if args.sweep else PROFILES[:1]
    jobs = [(start, profile, model, scale) for start in starts for profile in profiles for scale in scales]
    execute = partial(trial, linked=args.linked, close_times=args.close_s, green_pose=args.green_pose,
                      sm_overrides=sm_overrides or None)
    with ProcessPoolExecutor(max_workers=args.jobs, initializer=attach_sim, initargs=(args.sim_root,)) as pool:
        rows = list(pool.map(execute, jobs))
    done = sum(row["done"] for row in rows)
    counts = {s: sum(all(r["contact"][i]["checks"].values()) for r in rows if r["done"])
              for i, s in enumerate(args.close_s)}
    transit = None if args.green_pose is None else sum(r["transit"]["planned"] for r in rows if r["done"])
    print(json.dumps(dict(linked=args.linked, from_plunge=args.from_plunge,
                          profiles=["Hz", "delay_ms", "jitter_px"], seed=42,
                          response_keys=RESPONSE_KEYS, near_grid=args.near_grid, contact_green=starts[0].contact_green,
                          done=done, total=len(rows), contact_pass=counts, green_pose=args.green_pose,
                          transit_planned=transit, results=rows),
                     ensure_ascii=False, allow_nan=False, indent=2))
    return 0 if done == len(rows) and all(n == done for n in counts.values()) and transit in (None, done) else 1


if __name__ == "__main__":
    raise SystemExit(main())
