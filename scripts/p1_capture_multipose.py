"""P1-1 固定指 ArUco 多姿态采集。先 --dry-run，再由操作员监督 --probe-one。"""

from __future__ import annotations

import argparse
from dataclasses import asdict
from datetime import datetime
import json
from pathlib import Path
import signal
import sys
from threading import Event
import time

import cv2
import numpy as np

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from scripts.p1_kinematics_model import (
    DEFAULT_CONFIG, MARKER_SIZE_HELP, ROI_TOP_MM, ROOT, build_calibration_pose_grid,
    calibration_kinematics, check_segment, compute_grid_observability, load_model,
    pose_metrics, probe_pose, safe_via,
)
from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import JOINTS, MOTORS
from task2_visual_servoing.core.servo_bus import MotionCanceled, SO101ServoBus, load_magnitude
from task2_visual_servoing.perception.gemini305_rgbd import Gemini305Stream

HEALTH_INTERVAL_S = .4


class OperatorCancel(RuntimeError):
    """操作员显式请求中止采集并安全回 Home。"""


class GeminiFrameError(RuntimeError):
    """仅标记取流接口报错，舵机通信也可能抛出 RuntimeError 或 TimeoutError。"""


class GeminiFrameTimeout(TimeoutError):
    """等待新同步帧超时。"""


def save_json(path, data):
    tmp = path.with_suffix(".json.tmp")
    tmp.write_text(json.dumps(data, default=lambda v: v.tolist(), allow_nan=False, indent=2) + "\n",
                   encoding="utf-8")
    tmp.replace(path)


def plan(cfg, kin, args):
    model = load_model(cfg)
    poses = (np.array([probe_pose(cfg, kin, args.marker_size_mm)]) if args.probe_one else
             build_calibration_pose_grid(cfg, kin, target_count=args.poses,
                                         marker_size_mm=args.marker_size_mm))
    records = []
    home = previous = np.array(cfg["home_deg"])
    print("idx | q_deg F1..F5 | tool XYZ mm | tau_g[F2,F3] Nm | (u,v) px | Z/range mm | "
          "incidence deg | clearance mm | margin px")
    for idx, q in enumerate(poses, 1):
        via = safe_via(kin, previous, q, kin.bounds)
        m = pose_metrics(q, cfg, model, args.marker_size_mm)
        clearance = kin.minimum_envelope_z_mm(q) - cfg["geometry"]["table_z_mm"]
        print(f"{idx:02d} | {q} | {m['tool_xyz_mm'].round(1)} | {m['tau_nm'][1:3].round(3)} | "
              f"{m['uv_px'].round(1)} | {m['depth_mm']:.1f}/{m['distance_mm']:.1f} | "
              f"{m['incidence_deg']:.1f} | {clearance:.1f} | {m['margin_px']:.1f}", "via" if via else "")
        records.append(dict(idx=idx, q_deg=q, via_deg=via, clearance_mm=clearance, **m))
        previous = q
    obs = compute_grid_observability(poses, cfg, model, args.marker_size_mm)
    print("M2 singular values:", np.round(obs["singular_values"], 4),
          "condition number:", obs["condition_number"] or "underdetermined")
    return dict(poses=records, home_via_deg=safe_via(kin, previous, home, kin.bounds),
                marker_size_mm=args.marker_size_mm, marker_id=args.marker_id, observability=obs)


def make_detector():
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    return cv2.aruco.ArucoDetector(dictionary, params)


def detect_marker(detector, rgb, depth, roi, marker_id):
    gray = cv2.cvtColor(rgb, cv2.COLOR_BGR2GRAY)
    corners, ids, _ = detector.detectMarkers(gray)
    if ids is None:
        return None
    h, w = roi.shape
    matches = []
    for idx in np.flatnonzero(ids.ravel() == marker_id):
        uv = corners[idx].reshape(4, 2)
        if not np.isfinite(uv).all():
            continue
        px = np.rint(uv).astype(np.int32)
        if np.any(px[:, 0] < 0) or np.any(px[:, 0] >= w) or np.any(px[:, 1] < 0) or np.any(px[:, 1] >= h):
            continue
        if np.all(roi[px[:, 1], px[:, 0]] > 0):
            matches.append((uv, px))
    if len(matches) != 1:
        return None
    uv, px = matches[0]
    mask = cv2.fillConvexPoly(np.zeros(depth.shape, np.uint8), px, 255)
    interior = (cv2.erode(mask, np.ones((7, 7), np.uint8)) > 0) & (roi > 0)
    values = depth[interior]
    valid = values[np.isfinite(values) & (values > 0)]
    return uv, valid, len(values)


def check_stop(stop):
    if stop.is_set():
        raise OperatorCancel("Operator requested return to home")


def check_health(bus):
    try:
        bus.check_servo_health()
    except Exception as error:
        # 健康故障不能被量化器当作可重试的 ValueError，也不能被当作操作员取消。
        raise RuntimeError(f"Servo health check failed: {error}") from error


def capture_pose(out, args, record, bus, stream, detector, stop):
    # 只接受稳定等待结束后到达的新同步帧。流已经按帧比例尺和封板 c 校正深度。
    remaining = args.settle_wait_s
    while remaining > HEALTH_INTERVAL_S:
        stop.wait(HEALTH_INTERVAL_S)
        check_stop(stop)
        check_health(bus)
        remaining -= HEALTH_INTERVAL_S
    stop.wait(remaining)
    check_stop(stop)
    check_health(bus)
    last = time.monotonic()
    next_health = last + HEALTH_INTERVAL_S
    detections, stamps, readings = [], [], []
    sample = None
    for _ in range(args.frames_per_pose):
        deadline = time.monotonic() + 3.
        while True:
            check_stop(stop)
            if time.monotonic() >= next_health:
                check_health(bus)
                next_health = time.monotonic() + HEALTH_INTERVAL_S
            try:
                frame = stream.get_latest_frame(max_age_s=.3)
            except TimeoutError as error:
                raise GeminiFrameTimeout(str(error)) from error
            except RuntimeError as error:
                raise GeminiFrameError(str(error)) from error
            if frame is not None and frame[2] > last:
                break
            if time.monotonic() > deadline:
                raise GeminiFrameTimeout("No fresh synchronized Gemini frame")
            stop.wait(.01)
        rgb, depth, last = frame
        if rgb.shape != (800, 1280, 3) or depth.shape != (800, 1280):
            raise GeminiFrameError("Unexpected RGB-D resolution")
        stamps.append(last)
        pose, ticks = bus.motor_snapshot()
        values = {"Present_Position": ticks}
        for name in ("Present_Load", "Present_Voltage", "Present_Temperature"):
            values[name] = bus.bus.sync_read(name, normalize=False)
        for motor in JOINTS:
            if load_magnitude(int(values["Present_Load"][motor])) > 550:
                raise RuntimeError(f"Servo overload on {motor}: load={values['Present_Load'][motor]}")
        for motor in MOTORS:
            if float(values["Present_Temperature"][motor]) >= 65.0:
                raise RuntimeError(f"Servo over-temperature on {motor}: temp={values['Present_Temperature'][motor]}")
        readings.append((pose, values))
        hit = detect_marker(detector, rgb, depth, stream.roi, args.marker_id)
        if sample is None or (hit is not None and not detections):
            sample = frame
        if hit is not None:
            detections.append(hit)

    feedback = np.mean([r[0] for r in readings], axis=0)
    telemetry = {name: {motor: float(np.mean([v[name][motor] for _, v in readings]))
                        for motor in MOTORS} for name in readings[0][1]}
    rgb, depth, stamp = sample
    overlay = rgb.copy()
    median = std = z = None
    ratio = 0.
    if detections:
        corners, pixels, counts = zip(*detections)
        median = np.median(corners, axis=0)
        std = np.std(corners, axis=0)
        valid = np.concatenate(pixels)
        ratio = len(valid) / max(1, sum(counts))
        z = float(np.median(valid)) if len(valid) else None
        cv2.polylines(overlay, [np.rint(median).astype(np.int32)], True, (0, 255, 0), 2)
        cv2.circle(overlay, tuple(np.rint(median[0]).astype(int)), 3, (0, 0, 255), -1)
    stem = f"pose_{record['idx']:02d}"
    cv2.putText(overlay, f"{stem} ID {args.marker_id}  {len(detections)}/{len(stamps)}", (16, 36),
                cv2.FONT_HERSHEY_SIMPLEX, .8, (0, 200, 255), 2)
    for label, img in (("rgb", rgb), ("overlay", overlay)):
        if not cv2.imwrite(str(out / f"{stem}_{label}.png"), img):
            raise OSError(f"Cannot save {stem}_{label}.png")
    np.savez_compressed(out / f"{stem}_depth.npz", depth_mm=depth.astype(np.float32))
    summary = dict(file=stem+".json", detected_frames=len(detections),
                   corner_std_px=None if std is None else float(std.max()),
                   depth_mm=z, valid_depth_ratio=ratio)
    save_json(out / summary["file"], dict(**summary, q_target_deg=record["q_deg"],
              q_actual_deg=feedback[:5], gripper_percent=feedback[5], telemetry_raw_mean=telemetry,
              corners_px=median, corner_std_xy_px=std, timestamps_s=stamps, saved_frame_s=stamp))
    return summary


def move(bus, kin, bounds, goal, opening, stop=None):
    current = bus.motor_snapshot()[0][:5]
    via = safe_via(kin, current, goal, bounds)
    direction = "up" if kin.forward_tool(goal)[2, 3] > kin.forward_tool(current)[2, 3] else "down"
    cancel = stop.is_set if stop is not None else None
    cycles = 0
    next_health = 0.

    def step_guard(start, end):
        # 总线在整段预检、量化步和停稳期均调用守卫。相邻指令限速由总线另行核对。
        nonlocal cycles, next_health
        check_segment(kin, start, end, bounds)
        if cycles >= 16 or time.monotonic() >= next_health:
            check_health(bus)
            next_health = time.monotonic() + HEALTH_INTERVAL_S
            cycles = 0
        cycles += 1

    bus.move_smooth_to(goal, opening, bounds, via_deg=via, z_dir=direction,
                       check_cancel=cancel, before_write_cancel=cancel, step_guard=step_guard)


def limit_capture_speed(cfg):
    motion = cfg["motion"]
    control_hz = float(motion["control_hz"])
    safe_step = min(.55, .38 * (180. / np.pi) / control_hz)
    motion["fast_step_deg"] = min(motion["fast_step_deg"], safe_step)
    motion["fine_step_deg"] = min(motion["fine_step_deg"], safe_step)
    motion["gripper_step"] = min(motion.get("gripper_step", 1.0), 1.0)


def run_live(cfg, kin, args, planned, out, stop, hard_stop=None):
    limit_capture_speed(cfg)
    detector = make_detector()
    stream = Gemini305Stream(cfg)
    bus = SO101ServoBus(cfg, kin)
    home = np.array(cfg["home_deg"])
    manifest = dict(profile=cfg["gemini305"]["profile"], marker_id=args.marker_id,
                    marker_size_mm=args.marker_size_mm, frames_per_pose=args.frames_per_pose,
                    T_base_ext=stream.T_base_ext, disparity_shift_c_inv_mm=stream.c_inv_mm,
                    requires_supervised_recovery=False, poses=[], status="starting",
                    returned_home=False, settle_wait_s=args.settle_wait_s)
    path = out / "capture_manifest.json"
    try:
        stream.start(skip_plane_check=False)
        if not (stream.plane_report and stream.plane_report.passed):
            raise RuntimeError("Missing or failed bare-table check")
        manifest.update(K=stream.K, dist=stream.dist, status="capturing",
                        bare_table_plane_check=asdict(stream.plane_report))
        save_json(path, manifest)
        check_stop(stop)
        # 从连接开始到回程完成前，任何未明确恢复的异常都按需人工处理记录。
        manifest["requires_supervised_recovery"] = True
        bus.connect()
        bounds = bus.read_joint_bounds()
        opening = bus.open_gripper_percent()
        previous = bus.motor_snapshot()[0][:5]
        safe_via(kin, previous, home, bounds)
        for record in planned["poses"]:
            check_stop(stop)
            safe_via(kin, previous, record["q_deg"], bounds)
            previous = record["q_deg"]
            safe_via(kin, previous, home, bounds)
        check_stop(stop)
        bus.configure_servo_mode(acceleration=cfg["motion"]["acceleration"])

        def return_home():
            # 仅正常结束、操作员取消或明确的取流故障可回程，且必须先通过新的健康检查。
            # 若回程途中收到二次中断信号（hard_stop），立即停住并进入人工接管。
            bus.check_servo_health()
            move(bus, kin, bounds, home, opening, hard_stop)
            manifest.update(returned_home=True, requires_supervised_recovery=False)

        try:
            # 先在原地张爪，所有后续运动保持 open_tick 对应的实机开度。
            move(bus, kin, bounds, bus.motor_snapshot()[0][:5], opening, stop)
            for record in planned["poses"]:
                check_stop(stop)
                move(bus, kin, bounds, record["q_deg"], opening, stop)
                summary = capture_pose(out, args, record, bus, stream, detector, stop)
                manifest["poses"].append(summary)
                save_json(path, manifest)
                print(summary, flush=True)
        except (OperatorCancel, MotionCanceled, GeminiFrameTimeout, GeminiFrameError):
            return_home()
            raise
        return_home()
        manifest["status"] = "complete"
    except BaseException as error:
        manifest.update(status="aborted", error=str(error))
        if manifest["requires_supervised_recovery"]:
            message = (f"{error}. Supervised recovery required. Automatic motion stopped. "
                       "Torque left enabled where active. Support the arm before power-off.")
            manifest["error"] = message
            raise RuntimeError(message) from error
        raise
    finally:
        try:
            bus.disconnect(disable_torque=False)
        finally:
            try:
                stream.close()
            finally:
                manifest["bare_table_plane_check"] = asdict(stream.plane_report) if stream.plane_report else None
                save_json(path, manifest)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    p.add_argument("--out-dir", type=Path)
    p.add_argument("--marker-id", type=int, choices=range(50), default=0)
    p.add_argument("--marker-size-mm", type=float, default=16., help=MARKER_SIZE_HELP)
    p.add_argument("--frames-per-pose", type=int, default=8)
    p.add_argument("--settle-wait-s", type=float, default=.4)
    p.add_argument("--poses", type=int, choices=(18, 19, 20), default=20)
    p.add_argument("--dry-run", action="store_true")
    p.add_argument("--probe-one", action="store_true")
    p.add_argument("--yes", action="store_true")
    args = p.parse_args()
    if (not 0 < args.marker_size_mm <= 35. or args.frames_per_pose < 1 or
            not np.isfinite(args.settle_wait_s) or args.settle_wait_s < 0):
        p.error("Invalid marker size, frame count or settle time")
    cfg = load_config(args.config)
    # 仅本进程切换至封板 10 Hz 档，并将工作区投影扩至高悬停标记。
    cfg["gemini305"].update(profile=[1280, 800, 10], ae_warmup_s=1.5, roi_top_mm=ROI_TOP_MM)
    kin = calibration_kinematics(cfg)
    planned = plan(cfg, kin, args)
    if args.dry_run and args.out_dir is None:
        return
    out = args.out_dir or ROOT / "outputs/p1-kinematics-calib" / datetime.now().strftime("session-%Y%m%d-%H%M%S")
    if (out / "capture_manifest.json").exists() or any(out.glob("pose_*")):
        p.error(f"Existing capture in {out}")
    if not args.dry_run:
        if not args.yes and input("确认机位标记、裸桌、空爪、线缆和整个运动空间安全。输入 YES 开始运动：") != "YES":
            return
    out.mkdir(parents=True, exist_ok=True)
    save_json(out / "planned_poses.json", planned)
    print(out)
    if args.dry_run:
        return
    stop = Event()
    hard_stop = Event()

    def on_signal(*_):
        if not stop.is_set():
            stop.set()
        else:
            hard_stop.set()

    handlers = {sig: signal.signal(sig, on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        run_live(cfg, kin, args, planned, out, stop, hard_stop)
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
