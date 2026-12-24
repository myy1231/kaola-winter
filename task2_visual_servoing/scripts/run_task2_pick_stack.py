"""Task 2 从臂追抓蓝块并叠放至平放绿块。"""

from __future__ import annotations

import argparse
from collections import deque
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import asdict, dataclass, replace
from functools import partial
import json
from pathlib import Path
from queue import Full, Queue
import signal
import sys
from threading import Condition, Thread
import time
from time import perf_counter
from types import SimpleNamespace

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.descent_speed import SpeedReviewResult
from ..control.ibvs_controller import StackedIBVSController
from ..control.m21_state_machine import ActionType as PickAction, M21StateMachine
from ..control.m21_state_machine import State as PickState
from ..control.m22_state_machine import ActionType, M22StateMachine, State, StateAction, normalize_hand_status
from ..control.observation_start import (
    LOW_START_MM, check_observation_clearance as _check_observation_clearance, execute_observation_path,
    initialize_observation_start, observation_path as _observation_path,
)
from ..control.pbvs_controller import LookAtBothPBVSController
from ..core.kinematics import Bounds, SO101Kinematics
from ..core.servo_bus import PLUNGE_Z_TOL_MM, MotionCanceled, PlungeSafetyStop, SO101ServoBus, load_magnitude
from ..core.wrist_stream import WristCameraStream
from ..perception.cube_model_rgbd import (
    CubePoseEstimate, HandStatus, PostLiftVerifyReport, detect_hand_intrusion_rgbd, detect_held_blue_cube_rgbd,
    draw_cube_wireframe, fit_cube_pose_rgbd, pick_target_self_occluded, pick_target_visible,
    project_cube_silhouette, project_fk_exclusion_mask, verify_post_lift_grasp_rgbd, verify_stacked_cubes_rgbd,
)
from ..perception.gemini305_rgbd import (
    DetectionFrame, Gemini305Stream, PlaneCheck, build_workspace_roi_mask, color_mask, guarded_shift_mm, measured_table_z_mm,
)
from ..perception.wrist_tracker import FixedJawCheckResult, WristBlueTracker, YoloBlueGate
from .run_m21_ibvs_pick import _annotated_overlay, _preflight_highgui, _save_overlay


def _arguments(argv: list[str] | None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--init-only", action="store_true",
                      help="Unrestricted startup init: smoothly open gripper to open_tick and move to Observation 1 (home_deg), then exit")
    mode.add_argument("--pick-only", action="store_true", help="Pick and lift the blue cube, then exit")
    mode.add_argument("--m22-only", action="store_true", help="Start with an already-grasped blue cube")
    for key, help_text in (
        ("dry-run", "Offline IK and clearance preflight"),
        ("track-only", "Track at hover without initiating grasp or release"),
        ("relax-hover-xy", "Pick only: allow an extra 0.5 mm XY error to start descent for this run"),
        ("disable-hand-guard", "Disable RGB-D hand intrusion detection in M2.2"),
        ("no-yolo-gate", "Disable wrist YOLO-Seg semantic gate and fall back to HSV + polygon + workspace filtering"),
        ("show", "Show live overlay, Esc/Q to stop"),
    ):
        parser.add_argument("--" + key, action="store_true", help=help_text)
    parser.add_argument("--hover-prealign", action=argparse.BooleanOptionalAction, default=None,
                        help="Prealign wrist using Gemini yaw during initial hover (default for live M2.1)")
    parser.add_argument("--save-overlay", type=Path, metavar="PNG")
    parser.add_argument("--save-plane", type=Path, metavar="NPZ", help="Save sparse startup samples before fitting")
    parser.add_argument("--wrist-frames", type=Path, metavar="NEW_DIR",
                        help="Save raw M2.1 frames asynchronously as PNG alongside --motion-log timestamps")
    parser.add_argument("--sync-frames", "--save-frames", action="store_true",
                        help="Save M2.1 wrist BMP and M2.1/M2.2 Gemini BGR/FK mask (depth_mm for RGB-D) beside --motion-log")
    parser.add_argument("--compare-frames", action="store_true",
                        help="Read only. Record both cameras in the middle half of N samples (off/on/on/off)")
    parser.add_argument("--observe-samples", type=int, metavar="N",
                        help="Read N sensor cycles only, without configuring or commanding servos")
    parser.add_argument("--motion-log", type=Path, metavar="JSONL")
    parser.add_argument("--report-json", type=Path, metavar="JSON")
    parser.add_argument("--sdk-path")
    parser.add_argument("--config", type=Path)
    args = parser.parse_args(argv)
    if args.init_only and (
        args.dry_run or args.track_only or args.relax_hover_xy or args.disable_hand_guard
        or args.observe_samples is not None or args.sync_frames or args.wrist_frames is not None
        or args.compare_frames or args.show
    ):
        parser.error("--init-only cannot be combined with dry-run, camera/frame recording, observe or tracking flags")
    live_pick = not (args.init_only or args.m22_only or args.observe_samples is not None or args.dry_run)
    if args.hover_prealign is None:
        args.hover_prealign = live_pick
    if args.hover_prealign and not live_pick:
        parser.error("--hover-prealign requires a live M2.1 run")
    if args.relax_hover_xy and (not args.pick_only or args.track_only or args.observe_samples is not None
                                or args.dry_run):
        parser.error("--relax-hover-xy requires a live --pick-only grasp")
    if args.compare_frames:
        if not args.observe_samples or args.observe_samples < 8 or args.observe_samples % 4:
            parser.error("--compare-frames requires --observe-samples divisible by four, at least 8")
        args.sync_frames = True
    if args.observe_samples is not None:
        if args.observe_samples < 1 or not args.pick_only or args.dry_run or args.track_only or not args.motion_log:
            parser.error("--observe-samples needs N >= 1, --pick-only and --motion-log, without tracking/dry-run")
    if args.wrist_frames is not None and (not args.motion_log or args.m22_only or args.dry_run):
        parser.error("--wrist-frames requires --motion-log and a live M2.1 run")
    if args.sync_frames and (not args.motion_log or args.dry_run):
        parser.error("Frame recording requires --motion-log and a live run")
    if args.sync_frames and args.wrist_frames is not None:
        parser.error("Use --wrist-frames for wrist PNG alone, or --sync-frames for both cameras")
    if args.save_overlay is not None and args.save_overlay.suffix.lower() != ".png":
        parser.error("--save-overlay requires a .png file")
    return args


def _pick_table_z_mm(cfg: dict, report: PlaneCheck | None) -> float:
    return measured_table_z_mm(cfg["geometry"]["table_z_mm"], report)


def _pick_machine(cfg: dict, kin: SO101Kinematics, bounds: Bounds, track_only: bool,
                  poll_fn: Callable[[], None] | None = None, table_z_mm: float | None = None,
                  relax_hover_xy: bool = False, pick_only: bool = False) -> M21StateMachine:
    stack = cfg["m22_stack"]
    # 外置建立初始锁定。平放静止模式由腕部继续精对中，外置只需在线。
    top = None if table_z_mm is None else table_z_mm + stack["cube_edge_mm"]
    machine = M21StateMachine(
        cfg, kin, StackedIBVSController(cfg, kin, bounds), track_only,
        fixed_top_z_mm=top, require_external=True,
        check_plunge_shift=cfg["state_machine"].get("check_plunge_shift", True),
        grasp_tilt_deg=stack["pick_grasp_tilt_deg"],
        grasp_tilt_fallbacks_deg=tuple(stack["pick_grasp_tilt_fallbacks_deg"]), poll_fn=poll_fn)
    # 仅重排单抓的默认候选。静止入爪在规划时还会优先实测角度，再按角差排序。
    if (pick_only and not machine.check_plunge_shift
            and machine.grasp_tilt_fallbacks_deg == (5., 10., 15., 20., 25.)):
        machine.grasp_tilt_fallbacks_deg = (5., 15., 10., 20., 25.)
    if relax_hover_xy:
        machine.hover_settle_xy_mm += .5
    return machine


def _stack_controller(cfg: dict, kin: SO101Kinematics, bounds: Bounds,
                      pick: M21StateMachine | None) -> LookAtBothPBVSController:
    return LookAtBothPBVSController(cfg, kin, bounds,
                                    grasp_q_deg=None if pick is None else pick.last_grasp_q_deg,
                                    grasp_yaw_deg=None if pick is None else pick.last_grasp_yaw_deg)


def _dry_run(cfg: dict, kin: SO101Kinematics, *, pick_only: bool = False) -> None:
    home = np.asarray(cfg["home_deg"])
    kin.check_step_safety(home, home)
    pick = _pick_machine(cfg, kin, kin.bounds, False, pick_only=pick_only)
    settings = cfg["state_machine"]
    top = cfg["geometry"]["table_z_mm"] + cfg["m22_stack"]["cube_edge_mm"]
    target = np.asarray(settings["initial_search_xyz_mm"], dtype=float)
    search = kin.topdown_ik(target, settings["tilt_deg"], None, seed=home)
    kin.check_step_safety(home, search, max_step_deg=float(max(abs(search-home))))
    before = target.copy()
    before[2] = top + settings["pregrasp_clearance_mm"]
    pregrasp = kin.topdown_ik(before, settings["tilt_deg"], 5., seed=search)
    kin.check_step_safety(search, pregrasp, max_step_deg=float(max(abs(pregrasp-search))))
    if pick.plunge_mode != "legacy":
        pick.z_top_mm = top
        obs_dry = SimpleNamespace(center_base_mm=np.r_[target[:2], top], base_yaw_deg=5.)
        pick._plan_pre_tilt_plunge(kin.forward_tcp(pregrasp)[:3, 3], top-settings["grasp_depth_mm"], pregrasp, obs_dry)
    else:
        pick._plan_plunge(kin.forward_tcp(pregrasp)[:3, 3], top-settings["grasp_depth_mm"], pregrasp, 5.)
    if pick_only:
        print(f"离线预检通过 / Offline preflight passed. Grasp {pick.last_grasp_tilt_deg:g}° and lift ({pick.plunge_mode}).")
        return
    lift = pick._lift_path[-1]
    controller = _stack_controller(cfg, kin, kin.bounds, pick)
    machine = M22StateMachine(cfg, kin, controller)
    green = CubePoseEstimate(np.r_[target[0]+21., target[1]+25., top], 10., 1., 0., 1.)
    blue = controller.blue_pose(lift)
    transit = machine._plan_transit(lift, green, blue)
    q = transit.q_deg
    # 沿规划选定的 90° 分支验证，避免预检时重新选择其他等价腕角。
    place = machine._ik_bottom(
        np.r_[green.center_xyz_base_mm[:2], top+cfg["m22_stack"]["pre_release_clearance_mm"]],
        machine.place_tilt_deg, machine._target_yaw_deg, lift, blue, lowest_z=True, fixed_yaw=True)
    machine._preview_descent(q, place, green, blue, machine.hover_tilt_deg,
                             machine.place_tilt_deg, machine._target_yaw_deg)
    q = place
    release = machine._plan_release(q, green, controller.blue_pose(q))
    if machine.soft_place.get("enabled", False):
        offset = machine.soft_open_goal(release.q_deg, offset=True)
        raised = machine.soft_open_goal(offset, offset=False)
        machine._plan_step(raised, home)
        exit_mode = "horizontal offset, lift 12 mm"
    else:
        exit_mode = f"{len(release.retreat_deg)} retreat points"
    print(f"离线预检通过 / Offline preflight passed. "
          f"Grasp {pick.last_grasp_tilt_deg:g}°, hover {machine.hover_tilt_deg:g}°, "
          f"place {machine.place_tilt_deg:g}°, {exit_mode}, return home.")


def _format_exception_chain(error: BaseException) -> str:
    """展开异常、__notes__ 与 __cause__/__context__ 链，防止清理冻结二次异常掩盖原始根因。"""
    parts: list[str] = []
    seen: set[int] = set()
    current: BaseException | None = error
    while current is not None and id(current) not in seen:
        seen.add(id(current))
        message = str(current).strip() or type(current).__name__
        notes = [note for note in getattr(current, "__notes__", ())
                 if note and note not in message and not any(note in existing for existing in parts)]
        if not parts:
            parts.append(f"{message} | {'; '.join(notes)}" if notes else message)
        elif not any(message in existing for existing in parts):
            parts.append(f"{message} | {'; '.join(notes)}" if notes else message)
        elif notes:
            parts.append("; ".join(notes))
        current = current.__cause__ if current.__cause__ is not None else current.__context__
    return " | prior error: ".join(parts)


class _FrameWriter:
    """仅后台编码原图。队列满时放弃图像并保留对应的同步记录。"""

    def __init__(self, directory: Path, log: Callable[[dict], None]):
        directory.mkdir(parents=True, exist_ok=False)
        self.directory = directory.resolve()
        self.log = log
        self.queue = Queue(maxsize=8)
        self.failed = 0
        self.last = None
        self.worker = Thread(target=self._write, name=f"{self.source}-frames", daemon=True)
        self.worker.start()

    def submit(self, frame, *, block: bool = False) -> str | None:
        path = self.directory / self.filename(frame)
        if path == self.last:
            return str(path)
        try:
            if block:
                self.queue.put((path, frame))
            else:
                self.queue.put_nowait((path, frame))
        except Full:
            return None
        self.last = path
        return str(path)

    def _write(self) -> None:
        while (item := self.queue.get()) is not None:
            path, frame = item
            try:
                self.save(path, frame)
            except Exception as error:
                self.failed += 1
                if self.failed == 1:
                    print(f"{self.source} image write failed: {path} {error}", file=sys.stderr)

    def close(self) -> None:
        self.queue.put(None)
        self.worker.join()
        self.log({"event": f"{self.source}_frames_closed", "failed": self.failed})


class _WristFrames(_FrameWriter):
    source = "wrist"

    def __init__(self, directory, log, *, bmp=False):
        self.extension = "bmp" if bmp else "png"
        super().__init__(directory, log)

    def filename(self, frame):
        return f"{frame.seq:08d}.{self.extension}"

    @staticmethod
    def save(path, frame):
        if not cv2.imwrite(str(path), frame.bgr):
            raise OSError("imwrite failed")


class _GeminiFrames(_FrameWriter):
    source = "gemini"

    @staticmethod
    def filename(frame):
        return f"{round(frame.timestamp_s * 1e9)}.npz"

    @staticmethod
    def save(path, frame):
        # 只存检测实际用过的数组。纯彩色帧不写 depth_mm，避免伪深度及 object/pickle。
        depth = {} if frame.depth_mm is None else {"depth_mm": frame.depth_mm}
        np.savez(path, timestamp_s=frame.timestamp_s, bgr=frame.bgr, robot_mask=frame.robot_mask, **depth)


class _MotionLog:
    """记录相对启动时间。运动逐帧缓冲，状态切换及停止时刷盘。"""

    def __init__(self, path: Path, *, exclusive=False):
        path.parent.mkdir(parents=True, exist_ok=True)
        self.file = path.open("x" if exclusive else "w", encoding="utf-8")
        self.start = time.monotonic()

    def __enter__(self):
        return self

    def __call__(self, record: dict) -> None:
        if self.file.closed:
            return
        data = {"t": round(time.monotonic() - self.start, 6), **record}
        try:
            self.file.write(json.dumps(data, ensure_ascii=False, separators=(",", ":")) + "\n")
            if record["event"] in ("state", "hold", "smooth_done", "freeze", "error"):
                self.file.flush()
        except OSError as error:
            print(f"Motion log write failed. {error}", file=sys.stderr)
            self.close()

    def close(self) -> None:
        try:
            self.file.close()
        except OSError as error:
            print(f"Motion log close failed. {error}", file=sys.stderr)

    def __exit__(self, exc_type, error, traceback):
        try:
            if error is not None:
                self({"event": "error", "type": exc_type.__name__, "message": _format_exception_chain(error)})
        finally:
            self.close()


class _LiveArm:
    """共享舵机健康时钟、操作员退出和持物负载读数。"""

    def __init__(self, arm: SO101ServoBus, bounds: Bounds, args: argparse.Namespace,
                 motion_log: _MotionLog | None = None):
        self.arm, self.bounds, self.args = arm, bounds, args
        self.motion_log = motion_log
        self.last_health = float("-inf")
        self.pick_table_z_mm: float | None = None
        self.post_lift_report: PostLiftVerifyReport | None = None
        self.completed = False
        self._writer = None
        self._pending = None
        self._closing = False
        self._condition = Condition()
        if getattr(args, "save_overlay", None) is not None:
            self._writer = Thread(target=self._write_overlays, name="task2-overlay", daemon=True)
            self._writer.start()

    def poll(self) -> bool:
        if self.args.show and cv2.waitKey(1) & 0xFF in (27, ord("q")):
            raise KeyboardInterrupt
        now = time.monotonic()
        if now - self.last_health >= .75:
            self.arm.check_servo_health()
            self.last_health = now
        return False

    def refresh_health_before_window(self, window_s: float = .35) -> bool:
        """在锁定时效窗口前提前触发临期舵机健康巡检，避免闭爪/开爪写前被总线巡检挤爆超时。"""
        if self.args.show and cv2.waitKey(1) & 0xFF in (27, ord("q")):
            raise KeyboardInterrupt
        now = time.monotonic()
        if now - self.last_health >= max(0., .75 - window_s):
            self.arm.check_servo_health()
            self.last_health = now
        return False

    def holding_ok(self, tick: int | None = None, *, stage: str | None = None) -> bool:
        cfg = self.arm.cfg["gripper_ticks"]
        bus = self.arm.bus
        if tick is None:
            tick = int(bus.read("Present_Position", "gripper", normalize=False))
        raw = int(bus.read("Present_Load", "gripper", normalize=False))
        load = load_magnitude(raw)
        low, high = cfg["holding_tick_range"]
        position_ok = low <= tick <= high
        load_ok = load >= cfg["min_holding_load"]
        if self.motion_log is not None and (stage or not position_ok or not load_ok):
            self.motion_log({"event": "holding_sample", "stage": stage, "tick": int(tick),
                             "raw_load": raw, "load": load, "position_ok": bool(position_ok),
                             "load_ok": load_ok})
        return position_ok and load_ok

    def overlay(self, canvas: np.ndarray | Callable[[], np.ndarray], window: str) -> None:
        if self.args.show:
            if callable(canvas):
                canvas = canvas()
            cv2.imshow(window, canvas)
        if self._writer is not None:
            with self._condition:
                # 腕部仅存图时，后台只渲染最新的一帧。普通画布仍须拷贝，防止调用端复用。
                if callable(canvas):
                    self._pending = canvas
                    self._condition.notify()
                    return
                if (not isinstance(self._pending, np.ndarray) or self._pending.shape != canvas.shape
                        or self._pending.dtype != canvas.dtype):
                    self._pending = canvas.copy()
                    self._condition.notify()
                else:
                    np.copyto(self._pending, canvas)

    def _write_overlays(self) -> None:
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._closing or self._pending is not None)
                if self._pending is None:
                    return
                frame, self._pending = self._pending, None
            try:
                _save_overlay(self.args.save_overlay, frame() if callable(frame) else frame)
            except Exception as error:
                print(f"Overlay write failed. {error}", file=sys.stderr)
            # 正常运行最多每半秒保存一次，退出立即刷新最后一帧。
            with self._condition:
                self._condition.wait_for(lambda: self._closing, timeout=.5)

    def close(self, timeout: float = 2.0) -> bool:
        if self._writer is None:
            return True
        with self._condition:
            self._closing = True
            self._condition.notify()
        self._writer.join(timeout=timeout)
        if self._writer.is_alive():
            print(f"Overlay writer did not finish within {timeout:g} s", file=sys.stderr)
            return False
        self._writer = None
        return True

    def cleanup(self) -> None:
        try:
            # 内层出错时可能已冻结并回读。重采样下垂后的姿态写回会继续降低目标。
            if not self.completed and getattr(self.arm, "freeze_confirmed", False) is not True:
                soft_brake = getattr(self.arm, "soft_brake", None)
                if callable(soft_brake):
                    soft_brake()
                self.arm.hold_current_pose(self.bounds, preserve_gripper_goal=True)
        finally:
            self.close()


def _report_state(live: _LiveArm, phase: str, machine: M21StateMachine | M22StateMachine) -> None:
    state, reason = machine.state.name, machine.last_transition_reason
    print(f"{phase} {state}  {reason}", flush=True)
    if getattr(live, "motion_log", None) is not None:
        live.motion_log({"event": "state", "phase": phase, "state": state, "reason": reason})


def _report_hold(live: _LiveArm, phase: str, state: str, reason: str) -> None:
    print(f"{phase} HOLD  {reason}", flush=True)
    if getattr(live, "motion_log", None) is not None:
        live.motion_log({"event": "hold", "phase": phase, "state": state, "reason": reason})


def _wait_for_plunge_frame(gemini: Gemini305Stream, max_age_s: float, poll: Callable[[], None]) -> bool:
    """静止块下探前等相机采集，无需 FK 遮罩或蓝块检测。为起步和首次写入预留 80 ms。"""
    deadline = time.monotonic() + min(.18, max_age_s)
    while True:
        poll()
        stamp = gemini.get_capture_timestamp_s()
        now = time.monotonic()
        if now > deadline:
            return False
        if stamp is not None and 0. <= now - stamp <= max_age_s - .08:
            return True
        if now >= deadline:
            return False
        time.sleep(min(.01, deadline - now))


def _sample_q(history: deque, stamp: float) -> tuple[np.ndarray, np.ndarray]:
    a, qa = history[0]
    for b, qb in list(history)[1:]:
        dt = max(.001, b-a)
        qdot = np.deg2rad(qb-qa) / dt
        if stamp <= b:
            return qa + np.clip((stamp-a)/dt, 0., 1.)*(qb-qa), qdot
        a, qa = b, qb
    return qa, np.zeros(5) if len(history) == 1 else qdot


def _run_pick(cfg: dict, kin: SO101Kinematics, live: _LiveArm, gemini: Gemini305Stream,
              wrist: WristCameraStream, yolo_gate: YoloBlueGate | None = None, *,
              check_fixed_jaw: bool | None = None) -> M21StateMachine:
    last_plan_sample = -np.inf

    def poll_planning() -> None:
        nonlocal last_plan_sample
        # 多段下探和抬升 IK 可能耗时超过 FK 遮罩有效期。只读实测反馈更新监听器，
        # 仍由下探守卫复核最新目标和实测通道，禁止以规划角或旧缓存续期。
        live.poll()
        now = time.monotonic()
        if now - last_plan_sample >= cfg["gemini305"]["robot_pose_max_age_s"] / 3:
            try:
                live.arm.motor_snapshot()
            except ValueError as error:
                # 规划器把 ValueError 视作 IK 不可达并尝试下一个俯角，反馈异常必须停止。
                raise RuntimeError("Invalid arm feedback during grasp planning") from error
            last_plan_sample = now

    table_z = getattr(live, "pick_table_z_mm", None)
    relax_hover_xy = getattr(live.args, "relax_hover_xy", False)
    machine = _pick_machine(cfg, kin, live.bounds, live.args.track_only, poll_planning, table_z, relax_hover_xy,
                            getattr(live.args, "pick_only", False))
    prealign = getattr(live.args, "hover_prealign", False)
    if (prealign or machine.check_plunge_shift) and isinstance(getattr(gemini, "roi", None), np.ndarray):
        camera = cfg["gemini305"]
        dilation = camera["robot_mask_dilate_px"]
        vis_kwargs = dict(
            kin=kin, K=gemini.K, dist=gemini.dist, T=gemini.T_base_ext, roi=gemini.roi,
            edge_mm=camera["cube_edge_mm"],
            dilate_px=max(1, round(dilation * gemini.width / 848)) if dilation else 0)
        if prealign:
            machine.hover_visible = partial(pick_target_visible, **vis_kwargs)
        if machine.check_plunge_shift:
            machine.target_self_occluded = partial(pick_target_self_occluded, **vis_kwargs)
        if machine.check_plunge_shift and getattr(live.args, "pick_only", False):
            # 单独夹取优先从候选俯角中选择全程可见路径，联动叠放仍优先竖直并由末段自遮挡守卫衔接。
            machine.plunge_visible = partial(pick_target_visible, **vis_kwargs)
    tracker = WristBlueTracker(cfg, kin) if yolo_gate is None else WristBlueTracker(cfg, kin, yolo_gate=yolo_gate)
    settings = cfg["state_machine"]
    history = deque(maxlen=14)
    obs = None
    recovery_source = None
    gripper = live.arm.open_gripper_percent()
    period = 1. / cfg["ibvs"]["control_hz"]
    holding_stationary = False
    previous_state = None
    last_hold_reason: str | None = None

    sample_id = 0
    timing = {}
    last_wrist_frame: tuple[np.ndarray, float, int | None] | None = None
    fresh_wrist_frame_this_cycle: tuple[np.ndarray, float, int | None] | None = None
    jaw_cfg = cfg["wrist_tracker"].get("fixed_jaw_check") or {}
    fixed_jaw_active = (
        bool(jaw_cfg.get("enabled", False))
        and (isinstance(WristCameraStream, type) and isinstance(wrist, WristCameraStream)
             if check_fixed_jaw is None else bool(check_fixed_jaw))
    )
    frames = getattr(live, "wrist_frames", None)
    external_frames = getattr(live, "gemini_frames", None)
    # 即使不存原图也取同帧的遮挡诊断。兼容仅提供 get_latest_cube 的离线输入。
    paired_detection = external_frames is not None or hasattr(type(gemini), "get_latest_detection")
    observe_samples = getattr(live.args, "observe_samples", None)
    compare = getattr(live.args, "compare_frames", False)
    log = getattr(live, "motion_log", None)
    static_descent = machine.static_descent is True
    if static_descent and not live.args.track_only and observe_samples is None:
        print("M2.1 静止抓取：悬停对准后请保持蓝块静止，缓降由腕部对中，不再复核推块速度和移位", flush=True)
    if relax_hover_xy:
        print(f"M2.1 本轮悬停对中 ≤{machine.hover_settle_xy_mm:g} mm，预抓仍 ≤{settings['settle_xy_mm']:g} mm",
              flush=True)
        if log is not None:
            log({"event": "pick_hover_tolerance", "hover_settle_xy_mm": machine.hover_settle_xy_mm,
                 "settle_xy_mm": settings["settle_xy_mm"]})

    def _fresh_wrist_frame(frame, now: float) -> tuple[np.ndarray, float, int | None] | None:
        if frame is None:
            return None
        bgr = getattr(frame, "bgr", None)
        ts = getattr(frame, "timestamp_s", None)
        if (not isinstance(bgr, np.ndarray)
                or not isinstance(ts, (int, float, np.floating))
                or not np.isfinite(ts)):
            return None
        if not 0. <= now - float(ts) <= settings["wrist_max_age_s"]:
            return None
        seq = getattr(frame, "seq", None)
        return (bgr, float(ts), int(seq) if type(seq) is int else None)

    def _check_fixed_jaw(stage: str, bgr: np.ndarray | None, *,
                         result=None, deferred_to_verified: bool = False):
        if result is None:
            result = tracker.check_fixed_jaw_mount(bgr)
        if log is not None:
            log({
                "event": "pick_fixed_jaw_check",
                "phase": "M2.1",
                "stage": stage,
                "sample_id": sample_id,
                "passed": bool(result.passed),
                "status": result.status,
                "shift_px": result.shift_px,
                "dx_px": result.dx_px,
                "dy_px": result.dy_px,
                "top_v_px": result.top_v_px,
                "scanlines": int(result.scanlines),
                "max_shift_px": float(result.max_shift_px),
                **({"deferred_to_verified_startup": True} if deferred_to_verified else {}),
            })
        return result

    def observe(timeout: float = .01, *, show: bool = True) -> tuple:
        nonlocal obs, recovery_source, sample_id, timing, last_wrist_frame, fresh_wrist_frame_this_cycle
        fresh_wrist_frame_this_cycle = None
        wait_start = perf_counter()
        try:
            frame = wrist.read_latest(timeout)
        except TimeoutError:
            frame = None
        wait_end = perf_counter()
        before = time.monotonic()
        pose, _ = live.arm.motor_snapshot()
        now = time.monotonic()
        fresh_entry = _fresh_wrist_frame(frame, now)
        if fresh_entry is not None:
            last_wrist_frame = fresh_entry
            fresh_wrist_frame_this_cycle = fresh_entry
        history.append(((before+now)*.5, pose[:5].copy()))
        sample_id += 1
        stamp = q_image = dq_image = None
        _, qdot = _sample_q(history, now)
        recording = frames is not None and (not compare or observe_samples // 4 < sample_id <= 3 * observe_samples // 4)
        detection = None
        if paired_detection:
            ext, detection = gemini.get_latest_detection()
        else:
            ext = gemini.get_latest_cube()
        partial_cube = getattr(detection, "partial_cube", None)
        top = machine.z_top_mm if machine.z_top_mm is not None else (
            ext.top_z_base_mm if ext is not None else None)
        gate_ms = None
        track_start = perf_counter()
        # 当前帧时效决定能否用于控制。新帧到达时，由跟踪器按两帧时间戳
        # 检查 max_dt_s，不因串口读回时上一帧已过控制时效而提前丢掉测速基线。
        if frame is not None and top is not None and 0 <= now-frame.timestamp_s <= settings["wrist_max_age_s"]:
            stamp = frame.timestamp_s - cfg["wrist_tracker"]["capture_latency_s"]
            q_image, dq_image = _sample_q(history, stamp)
            obs = tracker.observe(frame.bgr, frame.timestamp_s, q_image, dq_image, top,
                                  external=machine._external(now, ext))
            elapsed = getattr(tracker, "last_gate_ms", None)
            if isinstance(elapsed, (float, int)):
                gate_ms = elapsed
            # 缓存腕部帧时保留实际引导这次补检的 Gemini 帧，不能被后到的外置帧替换。
            gate = getattr(obs, "gate_source", None)
            recovery_source = ext if gate in ("gemini_rgbd", "gemini_rgb") else None
            if recovery_source is not None and getattr(live, "motion_log", None) is not None:
                live.motion_log({
                    "event": "rgb_recovery" if gate == "gemini_rgb" else "rgbd_recovery",
                    "phase": "M2.1", "sample_id": sample_id, "state": machine.state.name,
                    "reason": obs.primary_failure, "visible_iou": round(obs.visible_iou, 4),
                    "wrist_touches_gripper": obs.touches_gripper,
                    "wrist_rectified_area_ratio": round(obs.rectified_area_ratio, 4),
                    "wrist_mm": obs.center_base_mm.round(3).tolist(),
                    "gemini_mm": ext.center_xyz_base_mm.round(3).tolist(),
                    "skew_s": round(obs.timestamp_s - ext.timestamp_s, 4),
                })
        elif frame is not None or (obs is not None and not 0 <= now-obs.timestamp_s <= settings["wrist_max_age_s"]):
            tracker.invalidate_velocity("unusable_frame")
            obs = None
        track_end = perf_counter()
        if log is not None:
            if stamp is None and frame is not None:
                # 没有可靠顶高时也可复查时序，禁止把仅作记录的插值送入跟踪器。
                stamp = frame.timestamp_s - cfg["wrist_tracker"]["capture_latency_s"]
                q_image, dq_image = _sample_q(history, stamp)
            raw = frames.submit(frame) if recording and frame is not None else None
            paired = (external_frames.submit(detection)
                      if recording and external_frames is not None and detection is not None else None)
            timing = {
                "tracking_top_z_mm": top,
                "gemini_frame_s": None if detection is None else detection.timestamp_s,
                "gemini_npz": paired, "gemini_queue_full": (recording and external_frames is not None
                                                            and detection is not None and paired is None),
                "gemini_partial_mm": (None if partial_cube is None else
                                      partial_cube.center_xyz_base_mm.round(3).tolist()),
                "gemini_partial_rmse_px": None if partial_cube is None else round(partial_cube.edge_rmse_px, 3),
                "sample_id": sample_id, "read_start_s": before, "read_end_s": now,
                "joint_s": history[-1][0], "joint_deg": pose[:5].tolist(),
                "history_start_s": history[0][0], "frame_seq": getattr(frame, "seq", None),
                "receive_s": getattr(frame, "timestamp_s", None), "exposure_est_s": stamp,
                "q_image_deg": None if q_image is None else q_image.tolist(),
                "dq_image_rad_s": None if dq_image is None else dq_image.tolist(),
                "obs_s": None if obs is None else obs.timestamp_s,
                "gemini_s": None if ext is None else ext.timestamp_s,
                "recording": recording, "raw_png": raw if external_frames is None else None,
                "raw_bmp": raw if external_frames is not None else None,
                "queue_full": recording and frame is not None and raw is None,
            }
            if not show:
                log({"event": "pick_guard", "phase": "M2.1", **timing})
        overlay_start = perf_counter()
        if show and frame is not None and (live.args.show or live.args.save_overlay):
            label = machine.state.name
            if partial_cube is not None:
                x, y = partial_cube.center_xyz_base_mm[:2]
                label += f"  Gemini partial XY=({x:.1f},{y:.1f}) mm"
            render = partial(_annotated_overlay, frame.bgr, frame.fps, kin, pose[:5].copy(), top, obs,
                             label)
            live.overlay(render() if live.args.show else render, "M2.1 Wrist")
        if log is not None and show:
            timing["stage_ms"] = {
                "poll": round(poll_ms, 3), "wait": round((wait_end-wait_start)*1000, 3),
                "joints": round((now-before)*1000, 3),
                "yolo": None if gate_ms is None else round(gate_ms, 3),
                "tracker_other": round((track_end-track_start)*1000 - (gate_ms or 0.), 3),
                "record": round((overlay_start-track_end)*1000, 3),
                "overlay": round((perf_counter()-overlay_start)*1000, 3),
            }
        return now, pose, qdot, obs, ext

    fixed_jaw_verified = False
    if fixed_jaw_active and observe_samples is None:
        startup_tries = int(jaw_cfg.get("startup_frames", 5))
        startup_res = None
        for _ in range(startup_tries):
            live.poll()
            try:
                startup_frame = wrist.read_latest(0.25)
            except TimeoutError:
                startup_frame = None
            if startup_frame is None:
                continue
            fresh_startup = _fresh_wrist_frame(startup_frame, time.monotonic())
            if fresh_startup is None:
                startup_res = _check_fixed_jaw(
                    "startup", None,
                    result=FixedJawCheckResult(False, "stale_frame", max_shift_px=float(jaw_cfg.get("max_shift_px", 4.0))),
                )
                raise RuntimeError("Zero-FK fixed-jaw mount check failed at startup (stale_frame); check wrist camera stream")
            last_wrist_frame = fresh_startup
            startup_res = _check_fixed_jaw("startup", fresh_startup[0])
            if startup_res.passed:
                fixed_jaw_verified = True
                shift_s = "n/a" if startup_res.shift_px is None else f"{startup_res.shift_px:.2f}"
                dx_s = "n/a" if startup_res.dx_px is None else f"{startup_res.dx_px:+.2f}"
                dy_s = "n/a" if startup_res.dy_px is None else f"{startup_res.dy_px:+.2f}"
                print(
                    f"M2.1 零 FK 固定指自检通过 / Fixed-jaw check OK "
                    f"(shift={shift_s} px <= {startup_res.max_shift_px:g} px, dx={dx_s}, dy={dy_s})",
                    flush=True,
                )
                break
            if startup_res.status == "merged_or_clipped":
                continue
            # 除近距蓝块/指爪粘连可重试外，其余任何异常（shift_exceeded / jaw_not_found / invalid_frame / misconfigured）立即中止。
            raise RuntimeError(
                f"Zero-FK fixed-jaw mount check failed at startup ({startup_res.status}: "
                f"shift={startup_res.shift_px} px, limit={startup_res.max_shift_px:g} px, "
                f"dx={startup_res.dx_px}, dy={startup_res.dy_px}); check wrist camera view or bracket"
            )
        if startup_res is None or not startup_res.passed:
            status = "timeout" if startup_res is None else startup_res.status
            if status == "merged_or_clipped":
                print("M2.1 零 FK 固定指启动帧粘连/遮挡，延至悬停/预抓前复核 / Fixed-jaw startup merged, deferring",
                      flush=True)
            else:
                raise RuntimeError(
                    f"Zero-FK fixed-jaw mount check failed at startup ({status}); "
                    f"check wrist camera view or bracket"
                )

    while True:
        cycle = time.monotonic()
        poll_start = perf_counter()
        live.poll()
        poll_ms = (perf_counter()-poll_start)*1000
        previous_stamp = None if obs is None else obs.timestamp_s
        now, pose, qdot, wrist_obs, ext = observe(period * .65)
        if (fixed_jaw_active and not fixed_jaw_verified and observe_samples is None
                and machine.state == PickState.IBVS_TRACK and fresh_wrist_frame_this_cycle is not None
                and 0. <= time.monotonic() - fresh_wrist_frame_this_cycle[1] <= settings["wrist_max_age_s"]):
            hover_jaw = _check_fixed_jaw("hover", fresh_wrist_frame_this_cycle[0])
            if hover_jaw.passed:
                fixed_jaw_verified = True
                shift_s = "n/a" if hover_jaw.shift_px is None else f"{hover_jaw.shift_px:.2f}"
                print(
                    f"M2.1 悬停期零 FK 固定指自检通过 (shift={shift_s} px <= {hover_jaw.max_shift_px:g} px)",
                    flush=True,
                )
            elif hover_jaw.status != "merged_or_clipped":
                raise RuntimeError(
                    f"Zero-FK fixed-jaw mount check failed during hover ({hover_jaw.status}: "
                    f"shift={hover_jaw.shift_px} px, limit={hover_jaw.max_shift_px:g} px, "
                    f"dx={hover_jaw.dx_px}, dy={hover_jaw.dy_px}); check wrist camera bracket"
                )
        if log is not None:
            event = "descent" if machine.state == PickState.IBVS_DESCENT else "pick_sample"
            # 记录决策所用的原始观测，包含被时效或置信度门限拒绝的帧。
            live.motion_log({
                "event": event, "phase": "M2.1", "state": machine.state.name, "cycle_s": cycle, **timing,
                "tcp_mm": kin.forward_tcp(pose[:5])[:3, 3].round(3).tolist(),
                "wrist_mm": None if wrist_obs is None else wrist_obs.center_base_mm.round(3).tolist(),
                "wrist_yaw_deg": None if wrist_obs is None else getattr(wrist_obs, "base_yaw_deg", None),
                "wrist_age_s": None if wrist_obs is None else round(now - wrist_obs.timestamp_s, 4),
                "wrist_prev_age_s": None if previous_stamp is None else round(now - previous_stamp, 4),
                "wrist_dt_s": None if wrist_obs is None or previous_stamp is None
                else round(wrist_obs.timestamp_s - previous_stamp, 4),
                "wrist_velocity_status": tracker.velocity_status,
                "wrist_gate": None if wrist_obs is None else wrist_obs.gate_source,
                "wrist_confidence": None if wrist_obs is None else wrist_obs.yolo_confidence,
                "wrist_touches_gripper": None if wrist_obs is None else wrist_obs.touches_gripper,
                "wrist_rectified_area_ratio": None if wrist_obs is None else wrist_obs.rectified_area_ratio,
                "wrist_duplicates": (int(wrist.duplicate_frames)
                                     if type(getattr(wrist, "duplicate_frames", None)) is int else 0),
                "speed_mm_s": None if wrist_obs is None or not wrist_obs.velocity_valid
                else round(wrist_obs.target_speed_mm_s, 2),
                "gemini_mm": None if ext is None else ext.center_xyz_base_mm.round(3).tolist(),
                "gemini_yaw_deg": None if ext is None else getattr(ext, "yaw_deg", None),
                "gemini_shift_margin_mm": None if ext is None else getattr(ext, "shift_margin_mm", 0.),
                "gemini_age_s": None if ext is None or ext.timestamp_s is None else round(now - ext.timestamp_s, 4),
                "confidence": None if ext is None else round(ext.confidence, 3),
            })
        if observe_samples is not None:
            # 只读采集到此为止，不进入状态机、HOLD 或任何写入路径。
            log({"event": "observe_end", "sample_id": sample_id, "completed_s": time.monotonic()})
            if sample_id >= observe_samples:
                return machine
            time.sleep(max(0., period-(time.monotonic()-cycle)))
            continue
        action = machine.step(now, pose[:5], qdot, wrist_obs, ext)
        raw_review = getattr(machine, "last_speed_review", None)
        review = raw_review if isinstance(raw_review, SpeedReviewResult) else None
        if log is not None:
            raw_dual_diff = getattr(machine, "last_dual_camera_xy_diff_mm", None)
            dual_diff = float(raw_dual_diff) if isinstance(raw_dual_diff, (int, float, np.floating)) and np.isfinite(raw_dual_diff) else None
            raw_dual_delta = getattr(machine, "last_dual_camera_delta_xy_mm", None)
            dual_delta = raw_dual_delta if isinstance(raw_dual_delta, np.ndarray) else None
            raw_dual_tool = getattr(machine, "last_dual_camera_tool_delta_xy_mm", None)
            dual_tool = raw_dual_tool if isinstance(raw_dual_tool, np.ndarray) else None
            if dual_diff is None and wrist_obs is not None and ext is not None:
                delta_xy = np.asarray(wrist_obs.center_base_mm[:2], dtype=float) - np.asarray(ext.center_xyz_base_mm[:2], dtype=float)
                if np.isfinite(delta_xy).all():
                    dual_diff = float(np.linalg.norm(delta_xy))
                    dual_delta = delta_xy
                    dual_tool = kin.forward_tool(pose[:5])[:2, :2].T @ delta_xy
            log({"event": "pick_decision", "phase": "M2.1", "sample_id": sample_id,
                 "decision_s": time.monotonic(), "state": machine.state.name,
                 "action": action.kind.name, "reason": action.reason,
                 **({"hover_prealign": action.hover_prealign} if action.reason == "Initial hover" else {}),
                 "static_descent": static_descent, "settle_blocker": machine.settle_blocker,
                 "hover_trend_mm_s": machine.hover_trend_mm_s,
                 "dual_camera_xy_diff_mm": None if dual_diff is None else round(dual_diff, 3),
                 "dual_camera_delta_xy_mm": None if dual_delta is None else np.asarray(dual_delta, float).round(3).tolist(),
                 "dual_camera_tool_delta_xy_mm": None if dual_tool is None else np.asarray(dual_tool, float).round(3).tolist(),
                 "speed_trend_mm_s": None if review is None or review.trend is None else round(review.trend, 2),
                 "speed_review": None if review is None else review.status,
                 "speed_review_verdict": None if review is None else review.verdict,
                 "speed_review_reason": None if review is None else review.reason})
        if machine.state != previous_state:
            _report_state(live, "M2.1", machine)
            previous_state = machine.state
        if action.kind != PickAction.HOLD:
            last_hold_reason = None
        if action.kind == PickAction.STREAM_JOINTS:
            stream_fault = ""
            static_step = static_descent and machine.state == PickState.IBVS_DESCENT

            def stream_observation_expired() -> bool:
                nonlocal stream_fault
                t = time.monotonic()
                if wrist_obs is None or not 0 <= t-wrist_obs.timestamp_s <= settings["wrist_max_age_s"]:
                    stream_fault = "wrist observation expired before stream write"
                    return True
                if static_step:
                    if gemini is None or gemini.get_capture_timestamp_s() is None:
                        stream_fault = "Gemini capture stale before descent write"
                        return True
                    # 直接腕部观测不依赖外置检出。使用外置补检的帧仍须确认其实际来源有效。
                    if recovery_source is None:
                        return False
                elif gemini is None or (machine.state != PickState.IBVS_DESCENT and recovery_source is None
                                        and table_z is None):
                    return False
                reference = recovery_source if recovery_source is not None else ext
                if (reference is None or reference.timestamp_s is None
                        or not 0 <= t-reference.timestamp_s <= settings["external_max_age_s"]):
                    stream_fault = "Gemini observation expired before stream write"
                    return True
                latest = gemini.get_latest_cube()
                if latest is None:
                    stream_fault = "Gemini target lost before stream write"
                    return True
                if latest is not reference:
                    source = machine._external(t, latest)
                    if source is None or source.timestamp_s is None:
                        stream_fault = "Gemini estimate invalid before stream write"
                        return True
                    anchor = (getattr(machine, "_descent_external", None) if machine.state == PickState.IBVS_DESCENT
                              else reference.center_xyz_base_mm)
                    if not static_step and isinstance(anchor, np.ndarray):
                        shift = guarded_shift_mm(source, anchor)
                        if not shift <= settings["push_shift_mm"]:
                            stream_fault = (f"Gemini XYZ shift {shift:.2f} mm "
                                            f"(limit {settings['push_shift_mm']:g}) before stream write")
                            return True
                return False

            if stream_observation_expired():
                live.arm.hold_current_pose(live.bounds)
                holding_stationary = True
            else:
                try:
                    live.arm.send_stream_goal(action.q_deg, gripper, live.bounds, actual_pose=pose,
                                              z_dir="hold",
                                              max_step_deg=action.max_step_deg,
                                              before_write_cancel=stream_observation_expired)
                except MotionCanceled as error:
                    stream_fault = stream_fault or str(error)
                    holding_stationary = True
                else:
                    holding_stationary = False
            if log is not None:
                log({"event": "pick_stream", "phase": "M2.1", "sample_id": sample_id,
                     "completed_s": time.monotonic(), "sent": not holding_stationary, "veto": stream_fault})
            if holding_stationary:
                _report_hold(live, "M2.1", machine.state.name, stream_fault)
                # 冻结后不能沿用写前观测、关节插值或差分起点，保留位置仅供新帧匹配。
                tracker.invalidate_velocity("write_canceled")
                history.clear()
                obs = None
                machine.controller.reset()
                machine.reset_settling()
            elif review is not None and review.reason == "resumed":
                print("M2.1 IBVS_DESCENT  Wrist speed resumed", flush=True)
        elif action.kind == PickAction.SMOOTH_MOVE:
            target_derived = action.target_source is not None
            hover_deadline: float | None = None
            hover_source = None
            raw_z = getattr(machine, "z_top_mm", None)
            hover_anchor_xyz = (
                np.r_[action.target_xy_mm, float(raw_z)]
                if (action.target_source == "external" and action.target_xy_mm is not None
                    and isinstance(raw_z, (int, float, np.floating)) and np.isfinite(raw_z))
                else None
            )

            def external_hover_shifted(source) -> bool:
                anchor = hover_anchor_xyz if hover_anchor_xyz is not None else action.target_xy_mm
                return anchor is None or not guarded_shift_mm(source, anchor) <= settings["push_shift_mm"]

            def hover_observation_expired() -> bool:
                t = time.monotonic()
                if hover_deadline is None or t > hover_deadline:
                    return True
                if action.target_source == "external":
                    latest = gemini.get_latest_cube()
                    if latest is None:
                        return True
                    if latest is not hover_source:
                        source = machine._external(t, latest)
                        if source is None or source.timestamp_s is None or external_hover_shifted(source):
                            return True
                return False

            def cancel_hover() -> bool:
                nonlocal hover_deadline, hover_source
                hover_deadline = hover_source = None
                if live.poll():
                    return True
                if action.target_source == "external":
                    external = gemini.get_latest_cube()
                    source = machine._external(time.monotonic(), external)
                    if source is None or source.timestamp_s is None or external_hover_shifted(source):
                        return True
                    max_age = settings["external_max_age_s"]
                elif action.target_source == "wrist":
                    _, _, _, wrist_check, _ = observe(.006, show=False)
                    source = machine._wrist(time.monotonic(), wrist_check)
                    if (source is None or action.target_xy_mm is None
                            or np.linalg.norm(source.center_base_mm[:2] - action.target_xy_mm)
                            > settings["push_shift_mm"]):
                        return True
                    max_age = settings["wrist_max_age_s"]
                else:
                    return True
                hover_deadline = source.timestamp_s + max_age
                if action.target_source == "external":
                    hover_source = external
                return time.monotonic() > hover_deadline

            print(f"M2.1 SMOOTH_MOVE {action.reason} source={action.target_source}", flush=True)
            try:
                live.arm.move_smooth_to(action.q_deg, gripper, live.bounds, fine=action.fine,
                                        label=f"M2.1 {action.reason}", z_dir="auto",
                                        check_cancel=cancel_hover if target_derived else live.poll,
                                        before_write_cancel=hover_observation_expired if target_derived else None)
            except MotionCanceled as error:
                print(f"M2.1 SMOOTH_MOVE canceled: {error}", flush=True)
                if not target_derived:
                    raise
                machine.complete_action(time.monotonic(), action, False, str(error), interrupted=True)
                holding_stationary = True
            else:
                machine.complete_action(time.monotonic(), action, True)
                holding_stationary = False
            tracker.reset()
            history.clear()
            obs = None
        elif action.kind == PickAction.EXECUTE_GRASP:
            if fixed_jaw_active:
                now_jaw = time.monotonic()
                jaw_entry = (
                    last_wrist_frame
                    if (last_wrist_frame is not None
                        and 0. <= now_jaw - last_wrist_frame[1] <= settings["wrist_max_age_s"])
                    else None
                )
                if jaw_entry is None:
                    try:
                        jaw_frame = wrist.read_latest(0.12)
                    except TimeoutError:
                        jaw_frame = None
                    jaw_entry = _fresh_wrist_frame(jaw_frame, time.monotonic())
                    if jaw_entry is not None:
                        last_wrist_frame = jaw_entry
                if jaw_entry is None:
                    pre_jaw = FixedJawCheckResult(
                        False, "stale_frame", max_shift_px=float(jaw_cfg.get("max_shift_px", 4.0))
                    )
                    _check_fixed_jaw("pre_grasp", None, result=pre_jaw)
                    raise RuntimeError(
                        "Zero-FK fixed-jaw mount check failed before plunge (stale_frame); "
                        "check wrist camera stream"
                    )
                pre_jaw = tracker.check_fixed_jaw_mount(jaw_entry[0])
                if pre_jaw.status == "merged_or_clipped":
                    try:
                        retry_frame = wrist.read_latest(0.08)
                    except TimeoutError:
                        retry_frame = None
                    retry_entry = _fresh_wrist_frame(retry_frame, time.monotonic())
                    distinct_retry = False
                    if retry_entry is not None:
                        if retry_entry[2] is not None and jaw_entry[2] is not None:
                            distinct_retry = retry_entry[2] > jaw_entry[2]
                        else:
                            distinct_retry = retry_entry[1] > jaw_entry[1]
                    if distinct_retry:
                        last_wrist_frame = jaw_entry = retry_entry
                        pre_jaw = tracker.check_fixed_jaw_mount(jaw_entry[0])
                # 消费前（含重试等待后）二次核验帧龄，杜绝过期粘连帧借启动通过标记放行下探。
                if not 0. <= time.monotonic() - jaw_entry[1] <= settings["wrist_max_age_s"]:
                    stale_jaw = FixedJawCheckResult(
                        False, "stale_frame", max_shift_px=float(jaw_cfg.get("max_shift_px", 4.0))
                    )
                    _check_fixed_jaw("pre_grasp", None, result=stale_jaw)
                    raise RuntimeError(
                        "Zero-FK fixed-jaw mount check failed before plunge (stale_frame after retry); "
                        "check wrist camera stream"
                    )
                # 近距 Z+25 mm 预抓位蓝块偶发与固定指外沿粘连：若本轮启动/悬停已通过 2D 自检，放行并记录，
                # 但只要检测到真实 shift_exceeded / jaw_not_found / invalid_frame / misconfigured 或本轮从未通过，仍硬中止。
                defer_merged = pre_jaw.status == "merged_or_clipped" and fixed_jaw_verified
                _check_fixed_jaw("pre_grasp", jaw_entry[0], result=pre_jaw, deferred_to_verified=defer_merged)
                if pre_jaw.passed:
                    fixed_jaw_verified = True
                    shift_s = "n/a" if pre_jaw.shift_px is None else f"{pre_jaw.shift_px:.2f}"
                    print(
                        f"M2.1 预抓前零 FK 固定指自检通过 (shift={shift_s} px <= {pre_jaw.max_shift_px:g} px)",
                        flush=True,
                    )
                elif defer_merged:
                    print(
                        "M2.1 预抓前固定指与近距蓝块外沿粘连，沿用本轮已通过的启动/悬停零 FK 自检结果",
                        flush=True,
                    )
                else:
                    raise RuntimeError(
                        f"Zero-FK fixed-jaw mount check failed before plunge ({pre_jaw.status}: "
                        f"shift={pre_jaw.shift_px} px, limit={pre_jaw.max_shift_px:g} px, "
                        f"dx={pre_jaw.dx_px}, dy={pre_jaw.dy_px}); check wrist camera bracket"
                    )
            # 预抓到位后锁定静止块。两段式先在高空预调角与让位，再恒定俯角垂直直插。
            if action.lift_inset_mm:
                print(f"M2.1 远伸抬升：先垂直抬离，再向底座收回 {action.lift_inset_mm:g} mm", flush=True)
            frame_only = machine.require_external and not machine.check_plunge_shift
            plunge_mode = getattr(machine, "plunge_mode", "legacy")
            two_stage = action.pre_tilt_deg is not None
            if frame_only:
                if two_stage:
                    print(f"M2.1 两段静止下探({plunge_mode})：高空 Z+{action.pre_tilt_z_mm - machine.z_top_mm:.1f} mm "
                          f"预调角 {action.grasp_tilt_deg:g}°，让位 {action.jaw_offset_mm:.2f} mm", flush=True)
                else:
                    print(f"M2.1 静止下探，固定指让位 {action.jaw_offset_mm:.2f} mm，保留相机在线检查", flush=True)
            plunge_goal = action.q_deg
            plunge_via = action.via_deg
            lift_goal = action.lift_deg
            lift_via = action.lift_via_deg
            active_jaw_target = action.jaw_target
            active_target_xy = None if action.target_xy_mm is None else action.target_xy_mm.copy()
            active_jaw_offset = action.jaw_offset_mm
            if log is not None:
                raw_p_diff = getattr(machine, "last_dual_camera_xy_diff_mm", None)
                plunge_dual_diff = float(raw_p_diff) if isinstance(raw_p_diff, (int, float, np.floating)) and np.isfinite(raw_p_diff) else None
                raw_p_delta = getattr(machine, "last_dual_camera_delta_xy_mm", None)
                plunge_dual_delta = raw_p_delta if isinstance(raw_p_delta, np.ndarray) else None
                raw_p_tool = getattr(machine, "last_dual_camera_tool_delta_xy_mm", None)
                plunge_dual_tool = raw_p_tool if isinstance(raw_p_tool, np.ndarray) else None
                log({"event": "pick_plunge", "sample_id": sample_id,
                     "check_plunge_shift": not frame_only,
                     "plunge_mode": plunge_mode if two_stage else "legacy",
                     "pre_tilt_z_mm": action.pre_tilt_z_mm,
                     "tilt_deg": getattr(machine, "last_grasp_tilt_deg", None),
                     "lift_inset_mm": action.lift_inset_mm, "jaw_offset_mm": active_jaw_offset,
                     "target_xy_mm": None if active_target_xy is None else active_target_xy.tolist(),
                     "fixed_normal_xy": None if active_jaw_target is None else active_jaw_target.fixed_normal_xy.tolist(),
                     "dual_camera_xy_diff_mm": None if plunge_dual_diff is None else round(plunge_dual_diff, 3),
                     "dual_camera_delta_xy_mm": None if plunge_dual_delta is None else np.asarray(plunge_dual_delta, float).round(3).tolist(),
                     "dual_camera_tool_delta_xy_mm": None if plunge_dual_tool is None else np.asarray(plunge_dual_tool, float).round(3).tolist()})
            observation_deadline: float | None = None
            observation_source = observation_q = None
            observation_self_occluded = False
            last_visible_stamp: float | None = None
            plunge_fault = ""
            # 15° 肩肘反向下探离线估计末段连续自遮挡含微调约 3.4 s。
            # 从末次可见且通过移位检查的帧计时，遮挡帧不续期，单帧时效独立检查。
            blind_max_s = 4.0

            def finger_gap(q: np.ndarray) -> float | None:
                if active_jaw_target is None:
                    return None
                return kin.open_jaw_gaps(q, active_jaw_target).minimum_mm

            def check_fingers(q: np.ndarray) -> float | None:
                gap = finger_gap(q)
                if gap is not None and not gap > 1.25:
                    raise PlungeSafetyStop(f"Open finger clearance {gap:.2f} mm during plunge")
                return gap

            def finger_step_guard(actual_q: np.ndarray, sent_q: np.ndarray) -> None:
                check_fingers(actual_q)
                # 量化指令不是实测姿态，排除预计已侵入方块的候选，再尝试相邻 tick。
                predicted = finger_gap(sent_q)
                if predicted is not None and not predicted > 0.:
                    raise ValueError("Quantized open finger path intersects cube")

            def blind_self_occlusion_ok(t: float, q5: np.ndarray, image=None) -> bool:
                """仅当进入盲区前已确认目标静止、相机帧实时在线且当前姿态确属 FK 自遮挡时放行末段盲区。"""
                if (not machine.require_external
                        or last_visible_stamp is None
                        or not 0. <= t - last_visible_stamp <= blind_max_s):
                    return False
                if not (callable(getattr(machine, "plunge_corridor_ok", None))
                        and machine.plunge_corridor_ok(q5) is True):
                    return False
                if not (callable(getattr(machine, "is_plunge_self_occluded", None))
                        and machine.is_plunge_self_occluded(q5) is True):
                    return False
                if image is not None:
                    return image.timestamp_s is not None and 0. <= t - image.timestamp_s <= settings["external_max_age_s"]
                has_fresh = getattr(gemini, "has_fresh_detection_frame", None)
                return callable(has_fresh) and has_fresh(t) is True

            def cancel_plunge() -> bool:
                nonlocal observation_deadline, observation_source, observation_q
                nonlocal observation_self_occluded, last_visible_stamp, plunge_fault
                observation_deadline = observation_source = observation_q = None
                observation_self_occluded = False
                live.poll()
                image = capture_s = None
                if machine.require_external:
                    actual, _ = live.arm.motor_snapshot()
                    if external_frames is not None:
                        external, image = gemini.get_latest_detection()
                        path = (external_frames.submit(image)
                                if external_frames is not None and image is not None else None)
                    else:
                        external = None if frame_only else gemini.get_latest_cube()
                        path = None
                    if frame_only:
                        capture_s = gemini.get_capture_timestamp_s()
                    t, wrist_check = time.monotonic(), None
                else:
                    t, actual, _, wrist_check, external = observe(.006, show=False)
                    path = None
                jaw_gap = check_fingers(actual[:5])
                ok = machine.final_grasp_observation_ok(t, actual[:5], wrist_check, external)
                if ok:
                    if machine.require_external:
                        source = external
                        max_age = settings["external_max_age_s"]
                    else:
                        source, max_age = wrist_check, settings["wrist_max_age_s"]
                    stamp = capture_s if frame_only else (None if source is None else source.timestamp_s)
                    if stamp is None or not 0. <= t - stamp <= max_age:
                        ok = False
                        plunge_fault = "plunge observation timestamp missing or expired"
                    else:
                        observation_deadline = stamp + max_age
                        observation_source = external
                        observation_q = actual[:5].copy()
                        if machine.require_external and not frame_only:
                            last_visible_stamp = stamp
                        plunge_fault = ""
                elif not frame_only and external is None and blind_self_occlusion_ok(t, actual[:5], image):
                    ok = True
                    observation_self_occluded = True
                    frame_stamp = t if image is None or image.timestamp_s is None else image.timestamp_s
                    observation_deadline = min(frame_stamp + settings["external_max_age_s"],
                                               last_visible_stamp + blind_max_s)
                    observation_source = None
                    observation_q = actual[:5].copy()
                    plunge_fault = ""
                else:
                    plunge_fault = ("TCP XY corridor violated during plunge" if frame_only else
                                    "Gemini target missing at plunge check" if external is None
                                    else "Gemini shift or TCP XY corridor violated during plunge")
                outside = (not ok and action.target_xy_mm is not None
                           and not machine.plunge_corridor_ok(actual[:5]))
                if outside:
                    plunge_fault = "TCP XY corridor violated during plunge"
                if machine.require_external and external_frames is not None and log is not None:
                    log({"event": "pick_plunge_guard", "sample_id": sample_id,
                         "check_plunge_shift": not frame_only,
                         "joint_deg": actual[:5].tolist(),
                         "jaw_gap_mm": jaw_gap,
                         "gemini_s": None if external is None else external.timestamp_s,
                         "gemini_frame_s": None if image is None else image.timestamp_s,
                         "gemini_capture_s": capture_s,
                         "gemini_npz": path, "gemini_queue_full": image is not None and path is None,
                         "ok": ok, "self_occluded": observation_self_occluded,
                         "reason": "" if ok else plunge_fault})
                if outside:
                    raise PlungeSafetyStop(plunge_fault)
                return not ok

            def observation_expired() -> bool:
                # 串口读回和目标量化期间可能换帧。写前只查缓存，复用已验证的关节反馈。
                nonlocal plunge_fault
                t = time.monotonic()
                if observation_deadline is None or t > observation_deadline:
                    plunge_fault = "plunge observation deadline expired"
                    return True
                if frame_only:
                    if gemini.get_capture_timestamp_s() is None:
                        plunge_fault = "Gemini capture stale before plunge write"
                        return True
                    return False
                if machine.require_external:
                    latest = gemini.get_latest_cube()
                    if latest is None:
                        if observation_self_occluded and blind_self_occlusion_ok(t, observation_q):
                            return False
                        plunge_fault = "Gemini target lost before plunge write"
                        return True
                    if latest is not observation_source:
                        expired = (latest.timestamp_s is None
                                   or not 0. <= t - latest.timestamp_s <= settings["external_max_age_s"]
                                   or not machine.final_grasp_observation_ok(t, observation_q, None, latest))
                        if expired:
                            plunge_fault = "updated Gemini estimate expired or shifted before plunge write"
                        return expired
                return False

            def closure_z_error(q: np.ndarray) -> float:
                return float(kin.forward_tcp(q)[2, 3] - kin.forward_tcp(plunge_goal)[2, 3])

            def closure_expired() -> bool:
                # 保持五轴和首次闭爪前都重新读反馈。即使图像未换帧，TCP 也可能继续漂移。
                nonlocal last_visible_stamp, plunge_fault
                if not machine.require_external:
                    return observation_expired()
                pose_now, _ = live.arm.motor_snapshot()
                check_fingers(pose_now[:5])
                if active_target_xy is not None:
                    dz = closure_z_error(pose_now[:5])
                    if not abs(dz) < PLUNGE_Z_TOL_MM:
                        raise PlungeSafetyStop(f"closure TCP Z error {dz:+.2f} mm exceeds tolerance")
                    if not machine.plunge_corridor_ok(pose_now[:5]):
                        raise PlungeSafetyStop("TCP XY corridor violated before closure")
                latest = None if frame_only else gemini.get_latest_cube()
                now = time.monotonic()
                if observation_deadline is None or now > observation_deadline:
                    plunge_fault = "closure observation deadline expired"
                    return True
                if frame_only:
                    if gemini.get_capture_timestamp_s() is None:
                        plunge_fault = "stale Gemini frame before closure"
                        return True
                    return False
                if latest is None:
                    if blind_self_occlusion_ok(now, pose_now[:5]):
                        return False
                    plunge_fault = "Gemini target missing before gripper closure"
                    return True
                if (latest.timestamp_s is None
                        or not 0 <= now - latest.timestamp_s <= settings["external_max_age_s"]
                        or not machine.final_grasp_observation_ok(now, pose_now[:5], None, latest)):
                    plunge_fault = "Gemini estimate expired or shifted before gripper closure"
                    return True
                last_visible_stamp = latest.timestamp_s
                return False

            pre_tilt_corridor_mm = settings["max_descent_error_mm"]
            if two_stage and active_target_xy is not None:
                start_xy = kin.forward_tcp(pose[:5])[:2, 3]
                # 阶段 A 始终在蓝块顶面以上安全高度（≥ 10 mm 指尖净空）调角，允许大跨度调角时的过渡余量（最低 8 mm），
                # 同时每步仍严守 check_fingers（双指间隙 > 1.25 mm）；进入阶段 B 前再恢复 5 mm 严通道。
                pre_tilt_corridor_mm = max(
                    settings["max_descent_error_mm"] + 3.0,
                    float(np.linalg.norm(start_xy - active_target_xy)) + 4.0,
                )

            def cancel_pre_tilt() -> bool:
                nonlocal observation_deadline, observation_source, observation_q
                nonlocal observation_self_occluded, last_visible_stamp, plunge_fault
                observation_deadline = observation_source = observation_q = None
                observation_self_occluded = False
                live.poll()
                image = capture_s = None
                if machine.require_external:
                    actual, _ = live.arm.motor_snapshot()
                    if external_frames is not None:
                        external, image = gemini.get_latest_detection()
                    else:
                        external = None if frame_only else gemini.get_latest_cube()
                    if frame_only:
                        capture_s = gemini.get_capture_timestamp_s()
                    t, wrist_check = time.monotonic(), None
                else:
                    t, actual, _, wrist_check, external = observe(.006, show=False)
                check_fingers(actual[:5])
                if active_target_xy is not None:
                    xy_err = float(np.linalg.norm(kin.forward_tcp(actual[:5])[:2, 3] - active_target_xy))
                    if not xy_err <= pre_tilt_corridor_mm:
                        plunge_fault = f"Pre-tilt TCP XY error {xy_err:.2f} mm exceeds {pre_tilt_corridor_mm:.1f} mm"
                        raise PlungeSafetyStop(plunge_fault)
                if frame_only:
                    stamp, max_age = capture_s, settings["external_max_age_s"]
                    ok = stamp is not None and 0. <= t - stamp <= max_age
                elif machine.require_external:
                    source = machine._external(t, external)
                    stamp = None if source is None else source.timestamp_s
                    max_age = settings["external_max_age_s"]
                    ok = (source is not None and stamp is not None and 0. <= t - stamp <= max_age
                          and machine._descent_external is not None
                          and guarded_shift_mm(source, machine._descent_external) <= settings["push_shift_mm"])
                else:
                    source = machine._wrist(t, wrist_check)
                    stamp = None if source is None else source.timestamp_s
                    max_age = settings["wrist_max_age_s"]
                    ok = source is not None and stamp is not None and 0. <= t - stamp <= max_age
                if ok:
                    observation_deadline = stamp + max_age
                    observation_source = external
                    observation_q = actual[:5].copy()
                    if machine.require_external and not frame_only:
                        last_visible_stamp = stamp
                    plunge_fault = ""
                else:
                    plunge_fault = "pre-tilt observation missing, expired or shifted"
                return not ok

            try:
                live.poll()
                if frame_only:
                    # 规划后刷新实测位姿。等帧成功也不能替代每步和写前检查。
                    live.arm.motor_snapshot()
                    started = time.monotonic()
                    ready = _wait_for_plunge_frame(gemini, settings["external_max_age_s"], live.poll)
                    if log is not None:
                        log({"event": "pick_plunge_frame_wait", "sample_id": sample_id,
                             "wait_s": time.monotonic() - started, "ok": ready})
                    if not ready:
                        raise MotionCanceled("Gemini capture frame timeout before plunge")
                elif machine.require_external and isinstance(gemini, Gemini305Stream):
                    live.arm.motor_snapshot()
                    gemini.wait_for_fresh_cube(min(0.18, settings["external_max_age_s"]),
                                               min_remaining_s=0.08, poll=live.poll)
                if two_stage:
                    # 阶段 A：在安全高度完成预调角、横向对中/让位和 F2 预紧卸载并停稳。
                    pre_z_dir = settings.get("pre_tilt_z_dir", "auto")
                    live.arm.move_smooth_to(
                        action.pre_tilt_deg, gripper, live.bounds, fine=True,
                        label="M2.1 pre_tilt", z_dir=None if pre_z_dir == "none" else pre_z_dir,
                        check_cancel=cancel_pre_tilt, before_write_cancel=observation_expired,
                        via_deg=action.pre_tilt_via_deg, plunge_xy_mm=None,
                        step_guard=finger_step_guard if active_jaw_target is not None else None,
                        upward_preload_headroom=True, blend_preload=True,
                    )
                    settled_pre = live.arm.motor_snapshot()[0][:5].copy()
                    settled_tcp = kin.forward_tcp(settled_pre)[:3, 3]
                    if log is not None:
                        log({"event": "pick_pre_tilt_done", "sample_id": sample_id,
                             "actual": settled_pre.round(3).tolist(),
                             "tcp_mm": settled_tcp.round(3).tolist(),
                             "xy_error_mm": round(float(np.linalg.norm(settled_tcp[:2] - active_target_xy)), 3)
                             if active_target_xy is not None else None,
                             "z_error_mm": round(float(settled_tcp[2] - action.pre_tilt_z_mm), 3)
                             if action.pre_tilt_z_mm is not None else None,
                             "tilt_deg": round(float(np.rad2deg(kin.tilt_and_jacobian(settled_pre)[0])), 2),
                             "jaw_gap_mm": None if active_jaw_target is None
                             else round(kin.open_jaw_gaps(settled_pre, active_jaw_target).minimum_mm, 3)})
                    # 可选增强：阶段 A 停稳后读取 1 帧静态腕部图，扣除调角停稳后的残差再直插（手眼未修妥前默认关闭）。
                    if (settings.get("pre_tilt_wrist_recheck", False)
                            and action.cube_xy_mm is not None and action.grasp_tilt_deg is not None
                            and action.grasp_yaw_deg is not None and action.plunge_final_z_mm is not None
                            and action.pre_tilt_z_mm is not None):
                        recheck_delta_mm: float | None = None
                        recheck_status = "skipped_no_frame"
                        try:
                            recheck_frame = wrist.read_latest(.12)
                        except TimeoutError:
                            recheck_frame = None
                        if recheck_frame is not None and machine.z_top_mm is not None:
                            q_static = live.arm.motor_snapshot()[0][:5].copy()
                            recheck_obs = tracker.observe(
                                recheck_frame.bgr, recheck_frame.timestamp_s,
                                q_static, np.zeros(5), machine.z_top_mm)
                            if (recheck_obs is not None and not recheck_obs.partial_occlusion
                                    and recheck_obs.orientation_valid):
                                new_cube_xy = recheck_obs.center_base_mm[:2].copy()
                                delta = float(np.linalg.norm(new_cube_xy - action.cube_xy_mm))
                                recheck_delta_mm = round(delta, 3)
                                if delta > settings["push_shift_mm"]:
                                    raise PlungeSafetyStop(
                                        f"Pre-tilt wrist recheck detected cube shift {delta:.2f} mm")
                                new_target_xy = new_cube_xy + (
                                    active_jaw_offset * active_jaw_target.fixed_normal_xy
                                    if active_jaw_target is not None else np.zeros(2)
                                )
                                residual_xy = float(np.linalg.norm(
                                    kin.forward_tcp(q_static)[:2, 3] - new_target_xy))
                                if delta <= 3.5 and (delta > 0.3 or residual_xy > 0.6):
                                    try:
                                        new_jaw = kin.jaw_target(
                                            q_static, np.r_[new_cube_xy, machine.z_top_mm],
                                            action.grasp_yaw_deg)
                                        q_pre_ref = kin.topdown_ik(
                                            np.r_[new_target_xy, action.pre_tilt_z_mm],
                                            action.grasp_tilt_deg, action.grasp_yaw_deg,
                                            bounds=live.bounds, seed=q_static, single_roll_branch=True)
                                        if abs(q_pre_ref[4] - q_static[4]) >= 45.:
                                            raise ValueError("Roll jump during wrist recheck refine")
                                        new_plunge, new_lift = machine.plan_constant_tilt_plunge(
                                            q_pre_ref, new_target_xy, action.pre_tilt_z_mm,
                                            action.plunge_final_z_mm, action.grasp_tilt_deg,
                                            action.grasp_yaw_deg, new_jaw)
                                    except ValueError:
                                        recheck_status = "replan_rejected"
                                    else:
                                        active_jaw_target = new_jaw
                                        active_target_xy = new_target_xy.copy()
                                        machine._plunge_xy = active_target_xy.copy()
                                        plunge_goal, plunge_via = new_plunge[-1], new_plunge[:-1]
                                        lift_goal, lift_via = new_lift[-1], new_lift[:-1]
                                        machine.last_grasp_q_deg = plunge_goal.copy()
                                        if residual_xy > 0.5:
                                            live.arm.move_smooth_to(
                                                q_pre_ref, gripper, live.bounds, fine=True,
                                                label="M2.1 pre_tilt_refine",
                                                z_dir=None if pre_z_dir == "none" else pre_z_dir,
                                                check_cancel=cancel_pre_tilt,
                                                before_write_cancel=observation_expired,
                                                plunge_xy_mm=None,
                                                step_guard=finger_step_guard,
                                                upward_preload_headroom=True, blend_preload=True,
                                            )
                                        recheck_status = "refined"
                                else:
                                    recheck_status = "within_deadband"
                            else:
                                recheck_status = "obs_invalid"
                        if log is not None:
                            log({"event": "pick_pre_tilt_recheck", "sample_id": sample_id,
                                 "status": recheck_status, "delta_mm": recheck_delta_mm})
                    # 阶段 A 完成后，进入阶段 B 前严格核对锁定走廊、指尖间隙和相机在线。
                    if cancel_plunge():
                        raise MotionCanceled("Alignment or camera guard failed after pre-tilt")
                    plunge_step = settings.get("plunge_max_step_deg")
                    if plunge_mode == "pre_tilt_open_loop":
                        ol_z_dir = settings.get("plunge_open_loop_z_dir", "down")
                        live.arm.move_smooth_to(
                            plunge_goal, gripper, live.bounds, fine=True,
                            label="M2.1 plunge", z_dir=None if ol_z_dir == "none" else ol_z_dir,
                            check_cancel=cancel_plunge, before_write_cancel=observation_expired,
                            via_deg=plunge_via, plunge_xy_mm=None,
                            max_step_deg=plunge_step,
                            step_guard=finger_step_guard if active_jaw_target is not None else None,
                            upward_preload_headroom=True, blend_preload=True,
                            check_settle_z_tol_mm=PLUNGE_Z_TOL_MM,
                        )
                    else:
                        live.arm.move_smooth_to(
                            plunge_goal, gripper, live.bounds, fine=True,
                            label="M2.1 plunge", z_dir=None,
                            check_cancel=cancel_plunge, before_write_cancel=observation_expired,
                            via_deg=plunge_via, plunge_xy_mm=active_target_xy,
                            plunge_follow_xy_path=False,
                            max_step_deg=plunge_step,
                            step_guard=finger_step_guard if active_jaw_target is not None else None,
                            upward_preload_headroom=True,
                        )
                else:
                    live.arm.move_smooth_to(plunge_goal, gripper, live.bounds, fine=True,
                                            label="M2.1 plunge", z_dir=None,
                                            check_cancel=cancel_plunge, before_write_cancel=observation_expired,
                                            via_deg=plunge_via, plunge_xy_mm=active_target_xy,
                                            plunge_follow_xy_path=active_jaw_offset > 0.,
                                            step_guard=finger_step_guard if active_jaw_target is not None else None)
                refresh = getattr(live, "refresh_health_before_window", None)
                if callable(refresh):
                    refresh(settings["external_max_age_s"] + .10)
                if cancel_plunge():
                    raise MotionCanceled("Fresh blue target or alignment lost before grasp")
                pre_close_q = observation_q
                verify_holding = cfg["gripper_ticks"].get("verify_m21_holding", True)
                grasped, tick, load = live.arm.close_gripper_and_verify(
                    pre_close_q, live.bounds, check_cancel=live.poll, before_write_cancel=closure_expired,
                    verify_holding=verify_holding)
            except PlungeSafetyStop as error:
                # 实测越界与观测超时分流。不得重入 TRACK 触发低位自动回抬。
                if log is not None:
                    log({"event": "pick_plunge_stop", "sample_id": sample_id, "reason": str(error)})
                raise
            except MotionCanceled as error:
                detail = str(error)
                if plunge_fault and plunge_fault not in detail and "Observation expired before" not in detail:
                    detail = f"{detail} ({plunge_fault})"
                machine.complete_action(time.monotonic(), action, False, detail, interrupted=True)
            else:
                mode = "verified" if verify_holding else "assumed"
                print(f"M2.1 grip tick={tick} load={load} holding={grasped} mode={mode}", flush=True)
                # 闭爪期间肩肘可能继续沉降。用闭爪后的实测姿态建立块底几何，
                # 避免把闭爪前的旧姿态当成抬升起点，误判第一步已经压低块底。
                grasp_q = live.arm.motor_snapshot()[0][:5].copy() if grasped else None
                if log is not None:
                    log({"event": "pick_grip", "sample_id": sample_id, "tick": tick,
                         "load": load, "holding": grasped, "holding_mode": mode,
                         "pre_close_deg": pre_close_q.tolist(),
                         "post_close_deg": None if grasp_q is None else grasp_q.tolist()})
                if grasp_q is not None:
                    if active_target_xy is not None:
                        # 使用与闭爪前相同的 open TCP 口径复核，越界时保力矩停机，
                        # 不把偏离后的姿态用作新的净空基准，也不带物重入搜索。
                        dz = closure_z_error(grasp_q)
                        if not machine.plunge_corridor_ok(grasp_q) or not abs(dz) < PLUNGE_Z_TOL_MM:
                            machine.last_grasp_q_deg = None
                            xy = np.linalg.norm(kin.forward_tcp(grasp_q)[:2, 3] - active_target_xy)
                            raise RuntimeError(f"M2.1 pose drift after closure: XY {xy:.2f} mm, Z {dz:+.2f} mm")
                    machine.last_grasp_q_deg = grasp_q
                    control = _stack_controller(cfg, kin, live.bounds, machine)
                    carried = control.blue_pose(grasp_q)
                    floor_z = cfg["geometry"]["table_z_mm"]
                    if table_z is not None:
                        floor_z = max(floor_z, table_z)
                    floor = min(floor_z - .4,
                                control.lowest_bottom_z(grasp_q, carried) - .25)

                    def lift_guard(a: np.ndarray, b: np.ndarray) -> None:
                        kin.check_carried_cube_clearance(
                            a, b, carried.offset_tool_mm, floor, bounds=live.bounds,
                            max_step_deg=float(max(abs(b-a))), cube_rotation_tool=carried.rotation_tool_cube)

                    try:
                        live.poll()
                        live.arm.move_smooth_to(lift_goal, None, live.bounds, fine=True,
                                                label="M2.1 lift",
                                                check_cancel=lambda: live.poll() or (
                                                    verify_holding and not live.holding_ok()),
                                                z_dir="up", via_deg=lift_via, step_guard=lift_guard,
                                                lift_preload=static_descent and bool(lift_via),
                                                upward_preload_headroom=True,
                                                preserve_gripper_goal=True)
                    except MotionCanceled as error:
                        machine.last_grasp_q_deg = None
                        reason = "Lift holding lost" if verify_holding else "Lift interrupted"
                        machine.complete_action(time.monotonic(), action, False, f"{reason}: {error}",
                                                interrupted=False)
                    else:
                        reason = "" if verify_holding else "Grasp assumed after closure and lifted"
                        machine.complete_action(time.monotonic(), action, True, reason)
                else:
                    machine.complete_action(time.monotonic(), action, False)
            tracker.reset()
            history.clear()
            obs = None
            holding_stationary = False
        elif action.kind == PickAction.HOLD:
            if not holding_stationary:
                live.arm.hold_current_pose(live.bounds)
                holding_stationary = True
            if action.reason and action.reason != last_hold_reason:
                _report_hold(live, "M2.1", machine.state.name, action.reason)
                last_hold_reason = action.reason
        elif action.kind == PickAction.DONE:
            return machine
        elif action.kind == PickAction.ABORT:
            raise RuntimeError(action.reason)
        time.sleep(max(0., period-(time.monotonic()-cycle)))


@dataclass(frozen=True)
class _StackFrame:
    rgb: np.ndarray
    stamp: float
    green: CubePoseEstimate | None
    blue: CubePoseEstimate | None
    hand: HandStatus | bool | None
    q_image: np.ndarray
    robot_mask: np.ndarray
    blue_q_image: np.ndarray | None = None
    depth: np.ndarray | None = None


class _StackVision:
    """每个同步帧只做一次 3D 拟合，按帧时间对齐关节反馈。"""

    def __init__(self, cfg: dict, kin: SO101Kinematics, gemini: Gemini305Stream, machine: M22StateMachine,
                 *, clock: Callable[[], float] | None = None):
        self.gem, self.kin, self.machine = gemini, kin, machine
        self._now = time.monotonic if clock is None else clock
        self.settings = cfg["gemini305"]
        self.workspace = np.asarray(cfg["geometry"]["workspace_xy_mm"])
        self.table = cfg["geometry"]["table_z_mm"]
        self.edge = cfg["m22_stack"]["cube_edge_mm"]
        self.grasp = cfg["state_machine"]["grasp_depth_mm"]
        self.static_top = self.table + cfg["m22_stack"]["green_expected_height_mm"]
        self.K, self.dist, self.T, self.roi = gemini.K, gemini.dist, gemini.T_base_ext, gemini.roi
        held_top = self.static_top + cfg["m22_stack"]["transit_clearance_mm"] + self.edge + 20.
        self.held_roi = build_workspace_roi_mask(
            self.roi.shape, self.K, self.dist, self.T, self.workspace, (self.table, held_top))
        self.hand_roi = None
        if machine.hand_guard:
            self.hand_roi = build_workspace_roi_mask(
                self.roi.shape, self.K, self.dist, self.T, self.workspace,
                (self.table, machine.cfg["hand_max_height_base_mm"]))
        self.history = deque(maxlen=16)
        self.latest: _StackFrame | None = None
        self.green_hint: CubePoseEstimate | None = None
        self.blue_hint: CubePoseEstimate | None = None
        self.blue_hint_q: np.ndarray | None = None
        self.released = False
        self._transit_end_s: float | None = None

    def finish_transit(self) -> None:
        """转运期间没有配对关节历史，悬停或回抬只接收停车后的新帧。"""
        self._transit_end_s = self._now()
        self.history.clear()
        self.latest = self.blue_hint = self.blue_hint_q = None

    def observe(self, stamp_q: float, q_deg: np.ndarray) -> _StackFrame | None:
        self.history.append((stamp_q, q_deg.copy()))
        data = self.gem.get_latest_frame(max_age_s=self.machine.cfg["external_max_age_s"])
        if data is None:
            return None
        rgb, depth, stamp = data
        if self._transit_end_s is not None and stamp <= self._transit_end_s:
            return None
        initial_lock = self.machine.state == State.LOCK_GREEN_TARGET and self.machine.locked_green is None
        if not initial_lock and not self.machine.frame_is_fresh(self._now(), stamp):
            return None
        previous = self.latest
        if previous is not None and previous.stamp == stamp:
            if not initial_lock and not self.machine.frame_is_fresh(self._now(), previous.stamp):
                return None
            if self.machine.locked_green is not None and previous.green is not None:
                self.latest = replace(previous, green=None)
                return self.latest
            return previous
        q_image, _ = _sample_q(self.history, stamp)
        robot = project_fk_exclusion_mask(rgb.shape, self.K, self.dist, self.T, self.kin, q_image, dilate_px=3)
        common = dict(workspace_xy_mm=self.workspace, erode_px=self.settings["erode_px"], timestamp_s=stamp)
        green_hint = self.green_hint
        blue_hint = self.blue_hint
        controller = self.machine.controller
        nom = controller.nominal_bottom_offset_tool_mm
        if blue_hint is not None:
            old_tool = self.kin.forward_tool(self.blue_hint_q)
            current_tool = self.kin.forward_tool(q_image)
            local = old_tool[:3, :3].T @ (blue_hint.center_xyz_base_mm - old_tool[:3, 3])
            rotation = (None if blue_hint.rotation_base_cube is None else
                        current_tool[:3, :3] @ old_tool[:3, :3].T @ blue_hint.rotation_base_cube)
            blue_hint = replace(
                blue_hint, center_xyz_base_mm=current_tool[:3, 3] + current_tool[:3, :3] @ local,
                yaw_deg=blue_hint.yaw_deg + self.kin.tool_yaw_deg(q_image) - self.kin.tool_yaw_deg(self.blue_hint_q),
                rotation_base_cube=rotation)
        locked = self.machine.locked_green
        soft_place_enabled = bool(self.machine.soft_place.get("enabled", False))
        # 仅在初始 8 帧静态锁定阶段启用 6-DoF 一次校准持物倾角/吃深/偏航（或非柔顺模式的触地阶段），
        # 其余全程用已校准的倾角先验跑快速 4-DoF 跟踪。
        release_check = self.machine.state == State.RELEASE_AND_RETREAT and not soft_place_enabled
        need_6dof = (self.machine.state == State.LOCK_GREEN_TARGET and locked is None) or release_check
        blue = None if self.released else detect_held_blue_cube_rgbd(
            rgb, depth, self.K, self.dist, self.T, self.held_roi, self.kin, q_image, self.settings["blue_hsv"],
            cube_edge_mm=self.edge, grasp_depth_mm=self.grasp, expected_tilt_R=controller.model_tilt_rotation(q_image),
            bottom_offset_tool_mm=nom, max_visual_offset_mm=controller.cfg["max_visual_offset_mm"],
            ignore_mask=robot, tracking_hint=blue_hint, min_z_mm=self.table+3.,
            estimate_tilt=need_6dof, release_check=release_check, **common)
        # 绿块在初始 8 帧锁定后写死，后续不再做任何绿块分割与 3D 拟合。
        if locked is not None:
            green = None
        else:
            green_ignore = robot | color_mask(rgb, self.settings["blue_hsv"], min_saturation=165)
            green = fit_cube_pose_rgbd(
                rgb, depth, self.K, self.dist, self.T, self.roi, self.settings["green_hsv"],
                min_saturation=self.settings["green_min_saturation"], min_z_mm=self.table+8.,
                cube_edge_mm=self.edge, ignore_mask=green_ignore,
                fixed_top_z_mm=None,
                top_z_tol_mm=self.machine.stack["green_height_tol_mm"], tracking_hint=green_hint,
                allow_occluded_top=False, **common)
            if green is not None:
                self.green_hint = green
        if blue is not None:
            self.blue_hint, self.blue_hint_q = blue, q_image.copy()
        hand = None
        if self.hand_roi is not None:
            # 蓝块分割继续使用瘦版 robot 保留可见蓝面；深度人手守卫改用宽连杆包络并外扩，
            # 避免把从臂自身肘/腕舵机外壳、相机板与线束误判为工作区入侵。
            guard_dilate = max(6, round(8 * rgb.shape[1] / 848))
            prediction = blue
            guard = robot | project_fk_exclusion_mask(
                rgb.shape, self.K, self.dist, self.T, self.kin, q_image,
                include_cube_region=prediction is None and not self.released,
                dilate_px=guard_dilate, cube_edge_mm=self.edge, open_gripper=True)
            if self.released and locked is not None:
                prediction = replace(locked, center_xyz_base_mm=locked.center_xyz_base_mm+[0., 0., self.edge])
            if prediction is not None:
                up = controller.model_tilt_rotation(q_image) if not self.released else None
                silhouette, _ = project_cube_silhouette(prediction.center_xyz_base_mm, prediction.yaw_deg,
                                                         self.K, self.dist, self.T,
                                                         cube_edge_mm=self.edge, tilt_R=up)
                dynamic_mask = np.zeros_like(robot)
                cv2.fillConvexPoly(dynamic_mask, np.rint(silhouette).astype(np.int32), 255)
                guard = guard | cv2.dilate(dynamic_mask, np.ones((7, 7), np.uint8))
            top = green.top_z_mm if green is not None else (
                locked.top_z_mm if locked is not None else self.static_top)
            guard_cfg = self.machine.cfg
            hand = detect_hand_intrusion_rgbd(
                depth, self.K, self.dist, self.T, self.hand_roi, self.workspace, top, guard,
                min_height_above_green_mm=guard_cfg["hand_min_height_above_green_mm"],
                max_height_base_mm=guard_cfg["hand_max_height_base_mm"],
                min_area_px=guard_cfg["hand_min_area_px"]).status
        blue_q_image = q_image
        if blue is None and not self.released and self.blue_hint is not None:
            if stamp-self.blue_hint.timestamp_s <= min(.10, self.machine.cfg["external_max_age_s"]):
                blue, blue_q_image = self.blue_hint, self.blue_hint_q
        self.latest = _StackFrame(rgb, stamp, green, blue, hand, q_image, robot, blue_q_image, depth)
        return self.latest if (initial_lock or self.machine.frame_is_fresh(self._now(), stamp)) else None

    def overlay(self, frame: _StackFrame) -> np.ndarray:
        canvas = frame.rgb.copy()
        green_draw = frame.green if frame.green is not None else self.machine.locked_green
        for cube, color in ((green_draw, (45, 240, 30)), (frame.blue, (255, 255, 0))):
            if cube is not None:
                draw_cube_wireframe(canvas, cube, self.K, self.dist, self.T, color, self.edge)
        contours, _ = cv2.findContours(frame.robot_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(canvas, contours, -1, (150, 150, 150), 1)
        command = self.machine.last_command
        text = self.machine.state.name
        status = normalize_hand_status(frame.hand)
        if self.machine.hand_guard and status != "clear":
            text += "  HAND" if status == "intrusion" else "  DEPTH UNKNOWN"
        if command is not None:
            text += (f"  dXY {command.xy_error_mm:.1f} mm  dYaw {command.yaw_error_deg:.1f} deg"
                     f"  dZ {command.z_error_mm:+.1f} mm")
        cv2.putText(canvas, text, (16, 26), cv2.FONT_HERSHEY_SIMPLEX, .55, (20, 250, 255), 2)
        return canvas


def _carried_guard(kin: SO101Kinematics, bounds: Bounds, action: StateAction,
                   floor: float | None = None, *, soft_recovery_margin_mm: float = 0.0,
                   hard_floor_z_mm: float | None = None, check_async: bool = True):
    carried = action.carried
    if floor is None:
        floor = action.floor_z_mm
    required_floor = float(floor) if hard_floor_z_mm is None else max(float(floor), float(hard_floor_z_mm))
    dense_sampling = hard_floor_z_mm is not None

    def check(a: np.ndarray, b: np.ndarray) -> None:
        if action.retreat_xy_mm is not None:
            offset = kin.tcp_offset_mm + carried.offset_tool_mm
            kin.check_retreat_channel(a, b, offset, action.retreat_xy_mm, action.retreat_green_xy_mm,
                                      check_async=check_async, min_bottom_z_mm=required_floor,
                                      cube_rotation_tool=carried.rotation_tool_cube)
        if soft_recovery_margin_mm > 0.0:
            corners = kin.carried_bottom_corners_mm(carried.offset_tool_mm, carried.rotation_tool_cube)
            tcp_a = kin.forward_tcp(a, kin.tcp_offset_mm)
            min_a = float(np.min(corners @ tcp_a[2, :3] + tcp_a[2, 3]))
            recovery_floor = float(floor) - soft_recovery_margin_mm
            if hard_floor_z_mm is not None:
                recovery_floor = max(float(hard_floor_z_mm), recovery_floor)
                if min_a < recovery_floor - 1e-7:
                    raise ValueError("Carried cube bottom corner violates clearance")
            if min_a < required_floor - 1e-7 and (dense_sampling or min_a >= recovery_floor):
                # 微压软底线时允许保持或上抬。转运还要沿途守住硬底线。
                kin.check_step_safety(a, b, bounds=bounds, max_step_deg=float(max(abs(b - a))))
                span = float(np.max(abs(np.asarray(b) - a)))
                min_path_z, min_end_z = min_a - 0.05, min_a - 1e-6
                steps = int(np.ceil(span / 0.5))
                if dense_sampling:
                    steps = 0
                    if span > 1e-12:
                        steps = max(2, int(np.ceil(span / 0.25)))
                        steps += steps % 2  # 偶数细分覆盖中点。
                    min_path_z = max(recovery_floor, min_path_z) - 1e-7
                    min_end_z = max(recovery_floor, min_end_z)
                for q in np.linspace(a, b, steps + 1):
                    tcp_q = kin.forward_tcp(q, kin.tcp_offset_mm)
                    if float(np.min(corners @ tcp_q[2, :3] + tcp_q[2, 3])) < min_path_z:
                        raise ValueError("Carried cube bottom corner violates clearance")
                tcp_b = kin.forward_tcp(b, kin.tcp_offset_mm)
                if float(np.min(corners @ tcp_b[2, :3] + tcp_b[2, 3])) < min_end_z:
                    raise ValueError("Carried cube bottom corner violates clearance")
                return
        kin.check_carried_cube_clearance(a, b, carried.offset_tool_mm, required_floor, bounds=bounds,
                                         max_step_deg=float(max(abs(b-a))),
                                         cube_rotation_tool=carried.rotation_tool_cube,
                                         dense_sampling=dense_sampling)
    return check


def _touchdown_guard(machine: M22StateMachine, frame: _StackFrame | None, now: float, *,
                     holding_ok: bool, final: bool = False) -> bool:
    blue = frame.blue if frame is not None else None
    fresh_blue = (blue is not None and blue.timestamp_s == frame.stamp
                  and machine.frame_is_fresh(now, blue.timestamp_s))
    blue_q = (frame.q_image if frame.blue_q_image is None else frame.blue_q_image) if fresh_blue else None
    control = machine.controller
    if fresh_blue:
        control.observe_blue(blue_q, blue, machine.nominal_dt)
    else:
        control.observe_blue(np.zeros(5), None, machine.nominal_dt)
    green_ref = machine.locked_green if machine.locked_green is not None else (
        None if frame is None else frame.green)
    green_ok = (machine.locked_green is not None
                or (frame is not None and frame.green is not None and frame.green.timestamp_s == frame.stamp))
    if (frame is None or not fresh_blue or not control.visual_available
            or green_ref is None or not green_ok
            or not machine.release_guard_ok(now, frame.green, holding_ok=holding_ok,
                                            hand_intrusion=frame.hand, frame_timestamp_s=frame.stamp)):
        return False
    return machine.release_pose_ok(green_ref, blue, final=final)


def _execute_stack_move(live: _LiveArm, machine: M22StateMachine, vision: _StackVision,
                        action: StateAction) -> None:
    arm, bounds, kin = live.arm, live.bounds, machine.kin
    release_started = False
    opening_written = False
    holding_lost = False
    soft_active = False
    torque_reduced = False
    last_valid_stamp: float | None = None
    touchdown = action.kind == ActionType.EXECUTE_RELEASE
    soft_cfg = machine.soft_place
    soft_enabled = touchdown and bool(soft_cfg.get("enabled", False))
    transit = action.kind == ActionType.SMOOTH_MOVE and action.retreat_xy_mm is None
    open_loop_transit = transit and not machine.hand_guard

    def sample(*, opening_guard: bool = False, check_holding: bool = True) -> tuple[_StackFrame | None, float, np.ndarray]:
        nonlocal holding_lost, release_started, last_valid_stamp
        live.poll()
        before = time.monotonic()
        actual, ticks = arm.motor_snapshot()
        if (opening_guard and opening_written
                and ticks["gripper"] > arm.cfg["gripper_ticks"]["holding_tick_range"][1]):
            # 反馈已越过持物窗口，开爪已经发生，此后只执行释放后的守卫。
            release_started = vision.released = True
        frame = vision.observe((before + time.monotonic())*.5, actual[:5])
        if check_holding and not release_started:
            holding_lost = not live.holding_ok(ticks["gripper"])
        now = time.monotonic()
        if frame is not None and not machine.frame_is_fresh(now, frame.stamp):
            frame = None
        last_valid_stamp = None if frame is None else frame.stamp
        machine.update_hand(now, None if frame is None else frame.hand, None if frame is None else frame.stamp)
        return frame, now, actual

    def observation_expired() -> bool:
        return last_valid_stamp is None or not machine.frame_is_fresh(time.monotonic(), last_valid_stamp)

    def stream_liveness_guard() -> bool:
        """零视觉拟合开销的同步流在线核验（不依赖绿/蓝检测，仅确认外置 RGB-D 仍在实时吐帧）。"""
        nonlocal last_valid_stamp
        live.poll()
        gem = getattr(vision, "gem", None)
        if gem is None:
            last_valid_stamp = time.monotonic()
            return False
        data = gem.get_latest_frame(max_age_s=machine.cfg["external_max_age_s"])
        last_valid_stamp = None if data is None else data[2]
        return observation_expired()

    def transit_guard() -> bool:
        """按锁定的三维目标走预规划轨迹，只核验同步流时效和持物状态。"""
        nonlocal holding_lost
        stream_bad = stream_liveness_guard()
        holding_lost = not live.holding_ok()
        return holding_lost or stream_bad

    def soft_plunge_guard() -> bool:
        """两步 SOFT_PLACE 期间豁免夹爪持物负载锁与低位蓝块视觉否决，保留臂轴健康、外置流在线与可选手部守卫。"""
        if not machine.hand_guard:
            return stream_liveness_guard()
        frame, now, _ = sample(check_holding=False)
        return frame is None or not machine._clear(now)

    def soft_before_write() -> bool:
        return observation_expired()

    def guard() -> bool:
        if release_started and not machine.hand_guard:
            return stream_liveness_guard()
        frame, now, _ = sample(check_holding=not soft_active)
        if not release_started and touchdown:
            if soft_enabled:
                return frame is None or not machine._clear(now)
            return not _touchdown_guard(machine, frame, now, holding_ok=not holding_lost)
        if action.retreat_xy_mm is not None:
            return (holding_lost or frame is None
                    or (machine.hand_guard and (normalize_hand_status(frame.hand) != "clear"
                                                or machine._hand_active)))
        if frame is None or not machine._clear(now):
            return True
        if (transit or release_started) and machine.hand_guard and normalize_hand_status(frame.hand) != "clear":
            return True
        if release_started:
            return False
        green_missing = machine.locked_green is None and machine.fresh_green(now, frame.green) is None
        return holding_lost or green_missing

    def guard_opening() -> bool:
        frame, now, _ = sample(opening_guard=True)
        if release_started:
            return frame is None or not machine._clear(now)
        return not _touchdown_guard(machine, frame, now, holding_ok=not holding_lost, final=True)

    def wait_for_post_release_clear() -> None:
        """暂停空爪，持续核验清场后从实测姿态重新规划余下分段。"""
        arm.hold_current_pose(bounds)
        blocked_since = time.monotonic()
        while True:
            frame, now, _ = sample(check_holding=False)
            status = normalize_hand_status(None if frame is None else frame.hand)
            if frame is not None and (not machine.hand_guard or status == "clear"):
                if machine._clear(now):
                    return
                blocked_since = now
            elif now-blocked_since > 2.5:
                raise MotionCanceled("Workspace intrusion or unavailable depth persisted after release")
            time.sleep(.02)

    def post_release_move(q: np.ndarray | None, gripper: float | None, step_guard, *,
                          label: str, fine: bool = False, z_dir: str | None = None,
                          extraction_via: tuple[np.ndarray, ...] = ()) -> None:
        while True:
            live.poll()
            target_q = arm.motor_snapshot()[0][:5] if q is None else q
            try:
                arm.move_smooth_to(target_q, gripper, bounds, fine=fine, z_dir=z_dir, label=label,
                                   via_deg=extraction_via,
                                   check_cancel=guard, before_write_cancel=observation_expired, step_guard=step_guard)
                return
            except MotionCanceled:
                if not machine.hand_guard:
                    raise
                wait_for_post_release_clear()
                if extraction_via:
                    # 空爪抽离的路点按高度递增，恢复时不能再向下回到已越过的路点。
                    height = kin.forward_tcp(arm.motor_snapshot()[0][:5])[2, 3]
                    extraction_via = tuple(p for p in extraction_via if kin.forward_tcp(p)[2, 3] > height)

    try:
        if not touchdown:
            points = (*action.via_deg, action.q_deg)
            floors = action.path_floors_mm
            if len(points) != len(floors):
                raise ValueError("Each carried waypoint requires a clearance floor")
            # 起升后先确认到位。横移中仅在净空约束改变时再停车，回抬仍按原通道逐段执行。
            green_top = None if machine.locked_green is None else float(machine.locked_green.top_z_mm)
            physical_floor = (float(kin.clearance_z_mm) if green_top is None
                              else max(float(kin.clearance_z_mm), green_top + 0.5))
            start = 0
            for i, (q, floor) in enumerate(zip(points, floors, strict=True)):
                if transit and 0 < i < len(points) - 1 and floors[i + 1] == floor:
                    continue
                live.poll()
                # 首段纯起升续接上一段抗重力预紧并前置建立上行前馈，同时允许微压软底线时单调向上恢复。
                seg_via = points[start:i]
                initial_lift = transit and start == 0 and not seg_via
                seg_hard_floor = (physical_floor if float(floor) >= physical_floor - 1e-6
                                  else float(kin.clearance_z_mm))
                seg_guard = _carried_guard(
                    kin, bounds, action, floor,
                    soft_recovery_margin_mm=3.0 if transit else 0.0,
                    hard_floor_z_mm=seg_hard_floor if transit else None,
                )
                # 回抬只允许上行。auto 会先核验过补后能否退回目标，避免越过目标后反向微调被拒。
                start_check = {}
                if action.retreat_xy_mm is not None:
                    # 整段会拆成多次写入。肩肘、腕部先行按每次实测到候选 tick 检查。
                    start_check["path_guard"] = _carried_guard(kin, bounds, action, floor, check_async=False)
                    start_check["feedback_guard"] = lambda actual: machine.check_retreat_feedback(action, actual)
                if i == 0 and action.retreat_start_deg is not None:
                    start_check["start_pose_valid"] = lambda actual: machine.retreat_start_valid(action, actual)
                arm.move_smooth_to(q, None, bounds, fine=True,
                                   check_cancel=transit_guard if open_loop_transit else guard,
                                   label=f"M2.2 {action.reason}", z_dir="auto",
                                   via_deg=seg_via, carried_transit=transit,
                                   blend_preload=initial_lift,
                                   upward_preload_headroom=initial_lift,
                                   before_write_cancel=observation_expired,
                                   step_guard=seg_guard,
                                   preserve_gripper_goal=True, **start_check)
                start = i + 1
        else:
            step_guard = _carried_guard(kin, bounds, action)

            def empty_guard(floor: float):
                def check(a: np.ndarray, b: np.ndarray) -> None:
                    kin.check_empty_retreat_step(
                        a, b, action.stack_xy_mm, action.stack_yaw_deg, floor,
                        bounds=bounds, max_step_deg=float(max(abs(b-a))))
                return check

            extraction_guard = empty_guard(action.extraction_floor_z_mm)
            live.poll()
            if soft_enabled:
                # 两步 SOFT_PLACE 步骤 1：卸除弹性预紧并降力矩后竖直柔顺下探至 +1.5 mm。
                if soft_plunge_guard():
                    raise MotionCanceled("Guard blocked before soft-place preload unload")
                torque_reduced = True
                unload = arm.prepare_soft_place_gripper(
                    bounds,
                    preload_offset_ticks=int(soft_cfg["preload_offset_ticks"]),
                    torque_limit=int(soft_cfg["torque_limit"]),
                    check_cancel=soft_plunge_guard,
                    before_write_cancel=soft_before_write,
                )
                soft_active = True
                log = getattr(live, "motion_log", None)
                if log is not None:
                    log({"event": "stack_soft_place_unload", "phase": "M2.2", **unload})
                soft_guard = _carried_guard(kin, bounds, action, soft_recovery_margin_mm=1.5)
                arm.move_smooth_to(action.q_deg, None, bounds, fine=True,
                                   check_cancel=soft_plunge_guard,
                                   label="M2.2 soft_plunge", z_dir="auto",
                                   blend_preload=True, sync_elbow_lag_deg=1.0,
                                   before_write_cancel=soft_before_write,
                                   via_deg=action.via_deg, step_guard=soft_guard,
                                   preserve_gripper_goal=True)
                # 步骤 2a：到位后增 tick (+15 tick) 形成窄槽导向落座并驻留。
                initial_tick = arm.motor_snapshot()[1]["gripper"]

                def remember_soft_opening(tick: int) -> None:
                    nonlocal opening_written, release_started
                    if tick > initial_tick:
                        opening_written = True
                        release_started = vision.released = True

                guide = arm.soft_guide_release_gripper(
                    bounds,
                    guide_delta_ticks=int(soft_cfg["guide_delta_ticks"]),
                    guide_dwell_s=float(soft_cfg["guide_dwell_s"]),
                    torque_limit=int(soft_cfg["torque_limit"]),
                    check_cancel=soft_plunge_guard,
                    before_write_cancel=soft_before_write,
                    on_gripper_write=remember_soft_opening,
                )
                if log is not None:
                    log({"event": "stack_soft_place_guide", "phase": "M2.2", **guide})
                if not opening_written:
                    raise MotionCanceled("Soft-place guide opening write was never issued")
                release_started = vision.released = True
                # 步骤 2b：恢复标准夹爪力矩并平滑张开至 open_tick (2150)。
                arm.restore_gripper_torque_limit()
                torque_reduced = False
                opening = arm.open_gripper_percent()
                actual = arm.motor_snapshot()[0]
                post_release_move(actual[:5], opening, extraction_guard,
                                  label="M2.2 open_gripper", fine=True, z_dir=None)
                actual, ticks = arm.motor_snapshot()
                if abs(ticks["gripper"] - arm.cfg["gripper_ticks"]["open_tick"]) > 15:
                    raise RuntimeError(f"Gripper full opening unconfirmed (actual={ticks['gripper']})")
                # 确认全开后，水平让位、抬升和回家均不检查叠块包络，仍保留桌面和设备保护。
                offset_goal = machine.soft_open_goal(actual[:5], offset=True)
                post_release_move(offset_goal, None, None, label="M2.2 jaw_offset",
                                  fine=True, z_dir=None)
                actual, _ = arm.motor_snapshot()
                lift_goal = machine.soft_open_goal(actual[:5], offset=False)
                post_release_move(lift_goal, None, None, label="M2.2 lift_12mm",
                                  fine=True, z_dir="auto")
            else:
                arm.move_smooth_to(action.q_deg, None, bounds, fine=True, check_cancel=guard,
                                   label="M2.2 touchdown", z_dir=None,
                                   before_write_cancel=observation_expired,
                                   via_deg=action.via_deg, step_guard=step_guard, preserve_gripper_goal=True)
                refresh = getattr(live, "refresh_health_before_window", None)
                if callable(refresh):
                    refresh(machine.cfg["external_max_age_s"] + .10)
                frame, now, actual = sample()
                if not _touchdown_guard(machine, frame, now, holding_ok=not holding_lost, final=True):
                    raise MotionCanceled("Live paired touchdown pose, holding load or clear-depth guard failed")
                opening = arm.open_gripper_percent()
                initial_tick = arm.motor_snapshot()[1]["gripper"]

                def remember_opening(tick: int) -> None:
                    nonlocal opening_written
                    opening_written |= tick > initial_tick

                try:
                    arm.move_smooth_to(actual[:5], opening, bounds, fine=True,
                                       label="M2.2 open_gripper", z_dir=None,
                                       check_cancel=guard_opening, before_write_cancel=observation_expired,
                                       step_guard=step_guard,
                                       preserve_gripper_goal=True, on_gripper_write=remember_opening)
                except MotionCanceled:
                    if opening_written and not release_started:
                        sample(opening_guard=True)
                    if not release_started:
                        raise
                    wait_for_post_release_clear()
                    # 释放已发生：改以释放后实测姿态原地续开夹爪，并切换空爪守卫，避免退回旧姿态或被带载净空误拦。
                    post_release_move(None, opening, extraction_guard, label="M2.2 open_gripper", fine=True, z_dir=None)
                _, ticks = arm.motor_snapshot()
                if not opening_written:
                    raise MotionCanceled("Gripper opening write was never issued")
                if ticks["gripper"] <= arm.cfg["gripper_ticks"]["holding_tick_range"][1]:
                    raise RuntimeError("Gripper release unconfirmed; feedback remained within holding_tick_range")
                release_started = vision.released = True
            until = time.monotonic() + machine.cfg["release_settle_s"]
            while time.monotonic() < until:
                if guard():
                    if not machine.hand_guard:
                        raise MotionCanceled("Guard canceled post-release settle")
                    wait_for_post_release_clear()
                    until = time.monotonic() + machine.cfg["release_settle_s"]
                time.sleep(.02)

            if not soft_enabled and action.retreat_deg:
                post_release_move(action.retreat_deg[-1], None, extraction_guard, label="M2.2 retreat",
                                  fine=True, z_dir=None, extraction_via=action.retreat_deg[:-1])
            post_release_move(action.home_deg, None, None if soft_enabled else empty_guard(action.stack_top_z_mm),
                              label="M2.2 return_home", z_dir="auto")
    except MotionCanceled as error:
        # 已降低夹爪力矩开始柔顺下探但在落座前中断时，原地冻结中止而非带松弛夹持上抬。
        can_retreat = (not holding_lost) and (not soft_active or release_started)
        machine.complete_action(time.monotonic(), action, False, str(error),
                                interrupted=can_retreat, released=release_started)
    else:
        machine.complete_action(time.monotonic(), action, True)
    finally:
        if torque_reduced and hasattr(arm, "restore_gripper_torque_limit"):
            try:
                arm.restore_gripper_torque_limit()
            except Exception:
                pass
        if open_loop_transit:
            vision.finish_transit()


def _validate_live_hand_guard(cfg: dict, args: argparse.Namespace) -> None:
    """保留兼容入口；按组长要求允许 M2.2 关闭深度人手守卫运行。"""
    del cfg, args


def _run_stack(cfg: dict, kin: SO101Kinematics, live: _LiveArm, gemini: Gemini305Stream,
               pick: M21StateMachine | None) -> int:
    _validate_live_hand_guard(cfg, live.args)
    controller = _stack_controller(cfg, kin, live.bounds, pick)
    machine = M22StateMachine(cfg, kin, controller, track_only=live.args.track_only,
                              disable_hand_guard=live.args.disable_hand_guard, poll_fn=live.poll)
    vision = _StackVision(cfg, kin, gemini, machine)
    log = getattr(live, "motion_log", None)
    external_frames = getattr(live, "gemini_frames", None)
    post_lift_report = getattr(live, "post_lift_report", None)
    grasp_tilt = None if pick is None else getattr(pick, "last_grasp_tilt_deg", None)
    grasp_yaw = None if pick is None else getattr(pick, "last_grasp_yaw_deg", None)
    if pick is not None:
        tilt_text = "n/a" if grasp_tilt is None else f"{grasp_tilt:g}°"
        yaw_text = "n/a" if grasp_yaw is None else f"{grasp_yaw:.1f}°"
        print(f"M2.1 → M2.2 交接 / Handoff -> 开始绿块对齐叠放 (grasp_tilt={tilt_text}, yaw={yaw_text})",
              flush=True)
    if log is not None:
        log({
            "event": "stack_start",
            "phase": "M2.2",
            "from_m21": pick is not None,
            "track_only": bool(live.args.track_only),
            "grasp_tilt_deg": None if grasp_tilt is None else round(float(grasp_tilt), 3),
            "grasp_yaw_deg": None if grasp_yaw is None else round(float(grasp_yaw), 3),
            "post_lift_passed": None if post_lift_report is None else bool(post_lift_report.passed),
        })
    prev_pose = None
    prev_time = None
    prev_state = None
    hold = False
    initial_hold_s: float | None = None
    last_hold_reason: str | None = None
    shown_warning = False
    logged_blue_cal = False
    sample_id = 0
    while True:
        cycle = time.monotonic()
        live.poll()
        before = time.monotonic()
        actual, ticks = live.arm.motor_snapshot()
        stamp = (before + time.monotonic())*.5
        q = actual[:5]
        qdot = np.zeros(5) if prev_pose is None else np.deg2rad(q-prev_pose)/max(.001, stamp-prev_time)
        prev_pose, prev_time = q.copy(), stamp
        initial_lock = machine.state == State.LOCK_GREEN_TARGET and machine.locked_green is None
        frame = None if initial_lock and initial_hold_s is None else vision.observe(stamp, q)
        if initial_lock and frame is not None and frame.stamp <= initial_hold_s:
            frame = None
        holding = live.holding_ok(ticks["gripper"]) if machine.state != State.DONE else True
        action = machine.step(
            time.monotonic(), q, qdot, None if frame is None else frame.green,
            None if frame is None else frame.blue, holding, None if frame is None else frame.hand,
            frame_timestamp_s=None if frame is None else frame.stamp,
            blue_q_deg=None if frame is None else (
                frame.q_image if frame.blue_q_image is None else frame.blue_q_image))
        sample_id += 1
        if log is not None:
            saved_npz = None
            queue_full = False
            if external_frames is not None and frame is not None and frame.rgb is not None:
                mask = (frame.robot_mask if frame.robot_mask is not None
                        else np.zeros(frame.rgb.shape[:2], np.uint8))
                saved_npz = external_frames.submit(
                    DetectionFrame(frame.rgb, frame.depth, mask, frame.stamp))
                queue_full = saved_npz is None
            cmd = machine.last_command
            green = None if frame is None else frame.green
            blue = None if frame is None else frame.blue
            log({
                "event": "stack_sample",
                "phase": "M2.2",
                "sample_id": sample_id,
                "state": machine.state.name,
                "action": action.kind.name,
                "reason": action.reason,
                "joint_deg": q.round(3).tolist(),
                "gripper_tick": int(ticks["gripper"]),
                "holding": None if machine.state == State.DONE else bool(holding),
                "frame_s": None if frame is None else frame.stamp,
                "hand": None if frame is None else normalize_hand_status(frame.hand),
                "green_mm": None if green is None else green.center_xyz_base_mm.round(3).tolist(),
                "green_yaw_deg": None if green is None else round(float(green.yaw_deg), 3),
                "green_conf": None if green is None else round(float(green.confidence), 3),
                "blue_mm": None if blue is None else blue.center_xyz_base_mm.round(3).tolist(),
                "blue_yaw_deg": None if blue is None else round(float(blue.yaw_deg), 3),
                "blue_conf": None if blue is None else round(float(blue.confidence), 3),
                "dxy_mm": None if cmd is None else round(float(cmd.xy_error_mm), 3),
                "dyaw_deg": None if cmd is None else round(float(cmd.yaw_error_deg), 3),
                "dz_mm": None if cmd is None else round(float(cmd.z_error_mm), 3),
                "gemini_npz": saved_npz,
                "gemini_queue_full": queue_full,
            })
        if machine.state != prev_state:
            _report_state(live, "M2.2", machine)
            prev_state = machine.state
        if not logged_blue_cal and machine.blue_calibration is not None:
            cal = machine.blue_calibration
            print(
                f"M2.2 持物 6-DoF 校准 / Held 6-DoF cal  depth={cal['grasp_depth_mm']} mm "
                f"tilt={cal['tilt_deg']}° yaw_off={cal['yaw_offset_deg']}° "
                f"delta={cal['offset_delta_mm']} mm "
                f"(n={cal['samples']}/{cal['window_frames']}, "
                f"spread={cal['position_spread_mm']} mm / {cal['rotation_spread_deg']}°)",
                flush=True,
            )
            if log is not None:
                log({"event": "stack_blue_calibration", "phase": "M2.2", **cal})
            logged_blue_cal = True
            if machine.planned_roll_room_deg is not None:
                room = machine.planned_roll_room_deg
                brake = controller.cfg["roll_brake_deg"]
                mode = "制动区外" if room >= brake else "制动区内，已选最大可用余量"
                print(f"M2.2 腕滚规划 / F5 cube_yaw={machine._target_yaw_deg:.2f}° "
                      f"min_room={room:.3f}° brake={brake:g}° ({mode})", flush=True)
        if machine.place_tilt_warning and not shown_warning:
            print(f"放置法向 / Cube normal tilt {machine.actual_place_cube_tilt_deg:g}° exceeds configured warning.")
            shown_warning = True
        if frame is not None and (live.args.show or live.args.save_overlay):
            live.overlay(vision.overlay(frame), "M2.2 Gemini 305")
        if action.kind != ActionType.HOLD:
            last_hold_reason = None
        if action.kind == ActionType.STREAM_JOINTS:
            oldest_stamp = None
            if frame is not None:
                oldest_stamp = frame.stamp
                for estimate in (frame.blue, frame.green):
                    if estimate is not None and estimate.timestamp_s is not None:
                        oldest_stamp = min(oldest_stamp, estimate.timestamp_s)
            dispatched = time.monotonic()
            if not machine.frame_is_fresh(dispatched, oldest_stamp):
                machine.update_hand(dispatched, None, None)
                controller.reset()
                live.arm.hold_current_pose(live.bounds, preserve_gripper_goal=True)
                hold = True
            else:
                try:
                    live.arm.send_stream_goal(
                        action.q_deg, None, live.bounds, actual_pose=actual,
                        z_dir="retreat" if action.retreat_xy_mm is not None else "hold",
                        step_guard=_carried_guard(kin, live.bounds, action),
                        max_step_deg=action.command.max_step_deg,
                        before_write_cancel=lambda: not machine.frame_is_fresh(time.monotonic(), oldest_stamp),
                        preserve_gripper_goal=True)
                except MotionCanceled:
                    machine.update_hand(time.monotonic(), None, None)
                    machine.controller.reset()
                    hold = True
                except ValueError as error:
                    if action.retreat_xy_mm is None:
                        raise
                    if not hold:
                        live.arm.hold_current_pose(live.bounds, preserve_gripper_goal=True)
                        hold = True
                    machine.controller.reset()
                    if str(error) != last_hold_reason:
                        _report_hold(live, "M2.2", machine.state.name, str(error))
                        last_hold_reason = str(error)
                else:
                    if action.retreat_xy_mm is not None:
                        machine.retreat_stream_written(time.monotonic())
                    hold = False
        elif action.kind in (ActionType.SMOOTH_MOVE, ActionType.EXECUTE_RELEASE):
            _execute_stack_move(live, machine, vision, action)
            hold = False
            prev_pose = None
        elif action.kind == ActionType.HOLD:
            if not hold:
                hold_preload = getattr(live.arm, "hold_settled_or_current_pose", None)
                if initial_lock and callable(hold_preload):
                    preserved = bool(hold_preload(live.bounds, preserve_gripper_goal=True))
                    if log is not None:
                        log({"event": "stack_initial_hold", "phase": "M2.2", "preload_preserved": preserved})
                else:
                    live.arm.hold_current_pose(live.bounds, preserve_gripper_goal=True)
                hold = True
                if initial_lock:
                    initial_hold_s = time.monotonic()
            if action.reason and action.reason != last_hold_reason:
                _report_hold(live, "M2.2", machine.state.name, action.reason)
                last_hold_reason = action.reason
        elif action.kind == ActionType.ABORT:
            raise RuntimeError(action.reason)
        elif action.kind == ActionType.DONE:
            live.completed = True
            break
        time.sleep(max(0., machine.nominal_dt-(time.monotonic()-cycle)))
    frames = []
    deadline = time.monotonic() + max(3., 2.*machine.cfg["verify_frames"]/gemini.fps)
    last = time.monotonic()
    while len(frames) < machine.cfg["verify_frames"] and time.monotonic() < deadline:
        live.poll()
        frame = gemini.get_latest_frame()
        if frame is not None and frame[2] > last:
            frames.append(frame)
            last = frame[2]
        time.sleep(.01)
    if log is not None:
        for rgb, depth, stamp in frames:
            saved_npz = None
            if external_frames is not None and rgb is not None:
                # 机械臂已回 Home 停稳，逐帧阻塞入队确保全部验收帧完整落盘不因 8 槽队列丢帧。
                saved_npz = external_frames.submit(
                    DetectionFrame(rgb, depth, np.zeros(rgb.shape[:2], np.uint8), stamp),
                    block=True,
                )
            log({
                "event": "stack_verify_frame",
                "phase": "M2.2",
                "gemini_frame_s": float(stamp),
                "gemini_npz": saved_npz,
                "gemini_queue_full": external_frames is not None and rgb is not None and saved_npz is None,
            })
    report = verify_stacked_cubes_rgbd(frames, gemini.K, gemini.dist, gemini.T_base_ext, gemini.roi,
                                      cfg, locked_green=machine.locked_green)
    result = asdict(report)
    result["captured_frames"] = len(frames)
    result["passed"] &= len(frames) == machine.cfg["verify_frames"]
    if post_lift_report is not None:
        result["m21_post_lift"] = asdict(post_lift_report)
    if frames and frames[-1][0] is not None and (live.args.show or live.args.save_overlay):
        final_canvas = frames[-1][0].copy()
        status = "PASS" if result["passed"] else "FAIL"
        xy_text = "n/a" if report.xy_error_mm is None else f"{report.xy_error_mm:.2f} mm"
        yaw_text = "n/a" if report.yaw_error_deg is None else f"{report.yaw_error_deg:+.2f} deg"
        cv2.putText(final_canvas, f"VERIFY {status}  dXY {xy_text}  dYaw {yaw_text}",
                    (16, 26), cv2.FONT_HERSHEY_SIMPLEX, .55,
                    (40, 235, 60) if result["passed"] else (30, 50, 245), 2)
        live.overlay(final_canvas, "M2.2 Gemini 305")
    if log is not None:
        log({"event": "stack_verify", "phase": "M2.2", **result})
    print("叠放验收 / Stack verification  " + json.dumps(result, allow_nan=False), flush=True)
    if live.args.report_json is not None:
        live.args.report_json.parent.mkdir(parents=True, exist_ok=True)
        live.args.report_json.write_text(json.dumps(result, indent=2, allow_nan=False)+"\n", encoding="utf-8")
    return 0 if result["passed"] else 1


def _verify_post_lift_grasp(
    cfg: dict,
    kin: SO101Kinematics,
    live: _LiveArm,
    gemini: Gemini305Stream,
    pick: M21StateMachine | None,
) -> PostLiftVerifyReport:
    """抬升稳住后采集同步 RGB-D 帧，视觉确认蓝块离桌且持物位姿正常。"""
    verify_cfg = cfg["state_machine"]["post_lift_verify"]
    target_frames = int(verify_cfg["frames"])
    timeout_s = float(verify_cfg["timeout_s"])
    max_age_s = float(cfg["m22_stack"]["state_machine"]["external_max_age_s"])
    frames: list[tuple[np.ndarray, np.ndarray, float]] = []
    last_stamp = float("-inf")
    deadline = time.monotonic() + timeout_s

    def check_holding() -> None:
        live.poll()
        if not live.holding_ok(stage="post_lift_verify"):
            raise MotionCanceled("Lost grasp during post-lift visual verification")

    while len(frames) < target_frames and time.monotonic() < deadline:
        check_holding()
        frame = gemini.get_latest_frame(max_age_s=max_age_s)
        if frame is not None and frame[1] is not None and frame[2] > last_stamp:
            frames.append(frame)
            last_stamp = float(frame[2])
            continue
        time.sleep(0.015)
    check_holding()
    q_now = live.arm.motor_snapshot()[0][:5].copy()
    control = _stack_controller(cfg, kin, live.bounds, pick)
    log = getattr(live, "motion_log", None)
    writer = getattr(live, "gemini_frames", None)
    if log is not None:
        mask = (project_fk_exclusion_mask(gemini.roi.shape, gemini.K, gemini.dist,
                                          gemini.T_base_ext, kin, q_now, dilate_px=3)
                if writer is not None else None)
        for rgb, depth, stamp in frames:
            path = writer.submit(DetectionFrame(rgb, depth, mask, stamp)) if writer is not None else None
            log({"event": "pick_post_lift_frame", "gemini_frame_s": float(stamp),
                 "joint_deg": q_now.tolist(), "gemini_npz": path,
                 "gemini_queue_full": writer is not None and path is None})
    report = verify_post_lift_grasp_rgbd(
        frames,
        q_now,
        gemini.K,
        gemini.dist,
        gemini.T_base_ext,
        gemini.roi,
        kin,
        cfg,
        table_z_mm=live.pick_table_z_mm,
        expected_tilt_R=control.model_tilt_rotation(q_now),
        bottom_offset_tool_mm=control.nominal_bottom_offset_tool_mm,
        poll=check_holding,
    )
    check_holding()
    return report


def _check_observation_pose(cfg: dict, actual: np.ndarray) -> None:
    error = np.max(abs(actual[:5] - np.asarray(cfg["home_deg"])))
    if not error <= cfg["motion"]["fine_settle_deg"]:
        raise RuntimeError(f"Observation 1 feedback error {error:.2f} deg")


def _run_init_only(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> int:
    """独立无限制初始化：原地平滑张开夹爪至 open_tick，再平滑回观察位 1（home_deg）并保力矩停稳。"""
    with ExitStack() as cleanup:
        motion_log = None
        if args.motion_log is not None:
            motion_log = cleanup.enter_context(_MotionLog(args.motion_log, exclusive=False))
        arm = SO101ServoBus(cfg, kin, motion_logger=motion_log, sync_health=True)
        arm.connect()
        cleanup.callback(arm.disconnect)
        bounds = arm.read_joint_bounds()
        live = _LiveArm(arm, bounds, args, motion_log)
        cleanup.callback(live.close)
        print("Task 2 初始化 / Init -> 先原地张开夹爪，再平滑回观察位 1 (home_deg)", flush=True)
        result = initialize_observation_start(
            cfg, kin, arm, bounds,
            poll=live.poll,
            motion_log=motion_log,
            label_prefix="Init",
            on_before_motion=lambda: cleanup.callback(live.cleanup),
        )
        print(
            f"Task 2 初始化完成 / Init done  home={np.round(result['actual_deg'], 2).tolist()} "
            f"gripper_tick={result['gripper_tick']} moved={result['moved']} gripper_moved={result['gripper_moved']}",
            flush=True,
        )
        live.completed = True
        return 0


def _run_live(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> int:
    _validate_live_hand_guard(cfg, args)
    if args.save_overlay is not None:
        args.save_overlay.parent.mkdir(parents=True, exist_ok=True)
    with ExitStack() as cleanup:
        motion_log = None
        if args.motion_log is not None:
            exclusive = args.sync_frames or args.observe_samples is not None or args.wrist_frames is not None
            motion_log = cleanup.enter_context(_MotionLog(args.motion_log, exclusive=exclusive))
        frames = None
        if not args.m22_only and (args.sync_frames or args.wrist_frames is not None):
            frames = _WristFrames(args.wrist_frames or args.motion_log.parent / "wrist", motion_log,
                                  bmp=args.sync_frames)
            cleanup.callback(frames.close)
        external_frames = None
        if args.sync_frames:
            external_frames = _GeminiFrames(args.motion_log.parent / "gemini", motion_log)
            cleanup.callback(external_frames.close)
        pick_rgb = not args.m22_only and cfg["state_machine"].get("blue_on_table", False)
        if motion_log is not None and not args.m22_only:
            gate_cfg = cfg["wrist_tracker"].get("yolo_gate") or {}
            motion_log({"event": "pick_recording", "observe_samples": args.observe_samples,
                        "wrist": frames is not None, "gemini": external_frames is not None,
                        "gemini_mode": "rgb" if pick_rgb else "rgbd",
                        "compare": args.compare_frames, "wrist_format": frames.extension if frames else None,
                        "period_s": 1. / cfg["ibvs"]["control_hz"],
                        "latency_s": cfg["wrist_tracker"]["capture_latency_s"],
                        "image_size": cfg["image_size"], "profile": cfg["gemini305"]["profile"],
                        "yolo": not args.no_yolo_gate and gate_cfg.get("enabled", False)})
        if args.show:
            cleanup.callback(cv2.destroyAllWindows)
        gemini = Gemini305Stream(cfg, args.sdk_path)
        cleanup.callback(gemini.close)

        def start_gemini() -> None:
            options = {"pick_rgb": True} if pick_rgb else {}
            if args.save_plane is not None:
                options["save_plane"] = args.save_plane
            gemini.start(**options)
            print(f"Gemini 裸桌自检 / Bare-table check  {gemini.plane_report}")

        # 只读采集不得配置舵机。已持物的 M2.2 也不得改变姿态或释放预载。
        enter_observation = args.observe_samples is None and not args.m22_only
        if not enter_observation:
            start_gemini()
        wrist = None
        yolo_gate = None
        if not args.m22_only:
            wrist = WristCameraStream(cfg["camera"], tuple(cfg["image_size"]), cfg["camera_fourcc"])
            cleanup.callback(wrist.close)
            wrist.start()
            warmup_frame = None
            for i in range(cfg["camera_warmup_frames"]):
                warmup_frame = wrist.read_latest(5.0 if i == 0 else 2.0)
            gate_cfg = cfg["wrist_tracker"].get("yolo_gate") or {}
            if not args.no_yolo_gate and gate_cfg.get("enabled", False):
                # 在连接/使能机械臂前加载并预热 YOLO-Seg，避免闭环首帧出现 CUDA 编译延迟。
                yolo_gate = YoloBlueGate(gate_cfg)
                cleanup.callback(yolo_gate.close)
                warmup_bgr = getattr(warmup_frame, "bgr", None)
                if isinstance(warmup_bgr, np.ndarray):
                    yolo_gate.warmup(warmup_bgr)
                graph_active = getattr(yolo_gate, "graph_active", False) is True
                if motion_log is not None:
                    motion_log({"event": "wrist_yolo", "cuda_graph": graph_active, "device": str(yolo_gate.device)})
                print(f"腕部 YOLO-Seg 门控就绪 / Wrist YOLO-Seg gate ready "
                      f"(device={yolo_gate.device}, imgsz={yolo_gate.imgsz}, conf={yolo_gate.conf:g}, graph={graph_active})")
        arm = SO101ServoBus(cfg, kin, motion_logger=motion_log, sync_health=not args.m22_only)
        arm.connect()
        cleanup.callback(arm.disconnect)
        bounds = arm.read_joint_bounds()
        live = _LiveArm(arm, bounds, args, motion_log)
        live.wrist_frames = frames
        live.gemini_frames = external_frames
        cleanup.callback(live.close)
        actual, ticks = arm.motor_snapshot()
        live.poll()
        if args.m22_only:
            kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)
            if not live.holding_ok(ticks["gripper"]):
                raise RuntimeError("M2.2 only requires a verified, already-held blue cube")
            arm.configure_servo_mode(cfg["motion"]["acceleration"], preserve_gripper_goal=True)
            cleanup.callback(live.cleanup)
        elif args.observe_samples is not None:
            kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)
        elif enter_observation:
            print("M2.1 初始化 / Init -> 原地张开夹爪并回第一观察位 Observation 1 (home_deg)", flush=True)
            initialize_observation_start(
                cfg, kin, arm, bounds,
                poll=live.poll,
                motion_log=motion_log,
                label_prefix="M2.1",
                on_before_motion=lambda: cleanup.callback(live.cleanup),
            )
            start_gemini()
            # 预热与桌面采样期间手臂必须保持到位。只用采样后的新反馈初始化 FK 遮罩。
            actual, _ = arm.motor_snapshot()
            kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)
            _check_observation_pose(cfg, actual)
            live.poll()
        if wrist is not None:
            if pick_rgb:
                table_z = _pick_table_z_mm(cfg, gemini.plane_report)
                edge = cfg["m22_stack"]["cube_edge_mm"]
                live.pick_table_z_mm = table_z
                # 实测桌面更高时同步增加净空。实测偏低也保留原几何安全下限。
                cleanup.callback(setattr, kin, "clearance_z_mm", kin.clearance_z_mm)
                kin.clearance_z_mm = max(kin.clearance_z_mm, table_z + cfg["geometry"]["table_clearance_mm"])
                kin.check_step_safety(actual[:5], actual[:5], bounds=bounds)
                print(f"M2.1 本轮桌面 Z={table_z:.2f} mm，蓝块中心 Z={table_z+edge/2:.2f} mm，"
                      f"顶面 Z={table_z+edge:.2f} mm，运动期双 RGB", flush=True)
                if motion_log is not None:
                    motion_log({"event": "pick_table", "table_z_mm": table_z, "center_z_mm": table_z + edge/2,
                                "top_z_mm": table_z + edge, "gemini_mode": "rgb",
                                "clearance_z_mm": kin.clearance_z_mm})
            # 独立清理订阅，正常转入 M2.2 和抓取异常退出时都先解除关联。
            pose_cleanup = cleanup.enter_context(ExitStack())
            pose_cleanup.callback(gemini.disable_robot_exclusion)
            pose_cleanup.callback(arm.set_pose_listener, None)
            arm.set_pose_listener(gemini.update_robot_pose)
            gemini.update_robot_pose(time.monotonic(), actual[:5])
            gemini.enable_robot_exclusion(kin, open_gripper=True)
        if args.observe_samples is not None:
            print(f"只读采样 {args.observe_samples} 周期，保持原舵机状态")
            _run_pick(cfg, kin, live, gemini, wrist, yolo_gate)
            return 0
        pick = None
        if wrist is not None:
            pick = _run_pick(cfg, kin, live, gemini, wrist, yolo_gate)
            pose_cleanup.close()
        post_lift_enabled = bool(cfg["state_machine"]["post_lift_verify"]["enabled"])
        pick_done = pick is not None and getattr(pick, "state", None) == PickState.DONE
        # 完整流程跳过 M2.1 抬升视觉复核，直接切回 RGB-D 由 M2.2 接管；仅 --pick-only 保留可选复核。
        run_post_lift = args.pick_only and pick_done and post_lift_enabled and not args.track_only
        if args.pick_only and not run_post_lift:
            live.completed = True
            return 0
        if yolo_gate is not None:
            yolo_gate.close()
        if wrist is not None:
            wrist.close()
        if pick_rgb and (not args.pick_only or run_post_lift):
            def check_handoff() -> None:
                live.poll()
                if not live.holding_ok(stage="restore_rgbd"):
                    raise MotionCanceled("Lost grasp while restoring Gemini RGB-D")

            check_handoff()
            stamp = gemini.resume_rgbd(check_handoff)
            if motion_log is not None:
                motion_log({"event": "stack_rgbd_ready", "frame_s": stamp})
        post_lift_report = None
        if run_post_lift:
            post_lift_report = _verify_post_lift_grasp(cfg, kin, live, gemini, pick)
            live.post_lift_report = post_lift_report
            if motion_log is not None:
                motion_log({"event": "pick_post_lift_verify", **asdict(post_lift_report)})
            print("M2.1 抬升视觉复核 / Post-lift grasp verify  "
                  + json.dumps(asdict(post_lift_report), allow_nan=False), flush=True)
            if not post_lift_report.passed:
                raise RuntimeError(f"M2.1 post-lift visual verification failed: {post_lift_report.reason}")
        if args.pick_only:
            live.completed = True
            return 0
        if args.show and wrist is not None:
            try:
                cv2.destroyWindow("M2.1 Wrist")
            except cv2.error:
                pass
        return _run_stack(cfg, kin, live, gemini, pick)


def main(argv: list[str] | None = None) -> int:
    args = _arguments(argv)
    try:
        cv2.setNumThreads(1)
        cfg = load_config(args.config)
        if not args.dry_run:
            _validate_live_hand_guard(cfg, args)
        kin = SO101Kinematics(cfg)
        if args.show:
            _preflight_highgui()
        if args.dry_run:
            if args.show:
                print("OpenCV HighGUI 窗口预检通过。")
            _dry_run(cfg, kin, pick_only=args.pick_only)
            return 0

        def terminate(_signal, _frame) -> None:
            raise KeyboardInterrupt

        previous = signal.signal(signal.SIGTERM, terminate)
        try:
            if args.init_only:
                return _run_init_only(cfg, kin, args)
            return _run_live(cfg, kin, args)
        finally:
            signal.signal(signal.SIGTERM, previous)
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(f"Task 2 停止 / stopped. {_format_exception_chain(error)}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
