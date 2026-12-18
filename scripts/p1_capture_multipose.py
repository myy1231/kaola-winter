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
from task2_visual_servoing.core.servo_bus import MotionCanceled, SO101ServoBus, load_magnitude, minimum_jerk_samples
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
        # 半双工舵机总线高速运动中偶发单字节温度跳变（如 29°C 瞬间误读为 77°C）；
        # 仅当 status=0 且温度异常时隔 30 ms 复核一次，连续两次超限才判定真实过温。
        if "status 0, temperature" in str(error):
            time.sleep(.03)
            try:
                bus.check_servo_health()
                return
            except Exception as retry_error:
                error = retry_error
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
                time.sleep(.03)
                retry_temps = bus.bus.sync_read("Present_Temperature", normalize=False)
                values["Present_Temperature"] = retry_temps
                if float(retry_temps[motor]) >= 65.0:
                    raise RuntimeError(f"Servo over-temperature on {motor}: temp={retry_temps[motor]}")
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
    # 若起点与终点间直连轨迹中段低于桌面 45 mm，或单轴跨度较大（>35°），主动经高位中转，
    # 避免大伸展位重力滞后或大幅摆腕时逼近净空下限。
    if not via and np.max(np.abs(goal - current)) > 8.0:
        samples = np.linspace(current, goal, 16)[1:-1]
        min_mid_above = min(kin.minimum_envelope_z_mm(s) for s in samples) - (kin.clearance_z_mm - 5.0)
        if min_mid_above < 45.0 or np.max(np.abs(goal - current)) > 35.0:
            high = np.array([-6., -43., 23., 68., (current[4] + goal[4]) / 2])
            try:
                check_segment(kin, current, high, bounds)
                check_segment(kin, high, goal, bounds)
                via = (high,)
            except ValueError:
                pass
    hz = float(bus.cfg["motion"]["control_hz"])
    dt = 1.0 / hz
    step_deg = float(bus.cfg["motion"]["fast_step_deg"])
    grip_step = float(bus.cfg["motion"].get("gripper_step", 1.0))
    limits = np.array([step_deg] * 5 + [grip_step], dtype=float)
    cycles = 0
    next_health = 0.0

    for waypoint in (*via, goal):
        start_full, _ = bus.motor_snapshot()
        target_full = np.r_[waypoint, opening]
        prev_cmd = start_full[:5].copy()
        for ref in minimum_jerk_samples(start_full, target_full, limits):
            t0 = time.monotonic()
            if stop is not None and stop.is_set():
                raise OperatorCancel("Operator requested return to home")
            actual_full, _ = bus.motor_snapshot()
            if np.max(np.abs(actual_full[:5] - ref[:5])) > 9.0:
                raise RuntimeError("Calibration move diverged from feedback by more than 9.0°")
            check_segment(kin, prev_cmd, ref[:5], bounds)
            if cycles >= 10 or t0 >= next_health:
                check_health(bus)
                next_health = t0 + HEALTH_INTERVAL_S
                cycles = 0
            cycles += 1
            if stop is not None and stop.is_set():
                raise OperatorCancel("Operator requested return to home")
            cmd = {m: float(ref[i]) for i, m in enumerate(JOINTS)}
            cmd["gripper"] = float(ref[5])
            bus.bus.sync_write("Goal_Position", cmd, normalize=True)
            prev_cmd = ref[:5].copy()
            time.sleep(max(0.0, dt - (time.monotonic() - t0)))
        time.sleep(0.2)


def limit_capture_speed(cfg):
    motion = cfg["motion"]
    # 25 Hz × 0.55° = 13.75 deg/s ≈ 0.240 rad/s (<= 0.50 rad/s)，丝滑低速且无前馈回退跳变。
    control_hz = min(float(motion["control_hz"]), 25.0)
    motion["control_hz"] = control_hz
    safe_step = min(.55, .38 * (180. / np.pi) / control_hz)
    motion["fast_step_deg"] = min(motion["fast_step_deg"], safe_step)
    motion["fine_step_deg"] = min(motion["fine_step_deg"], safe_step)
    motion["gripper_step"] = min(motion.get("gripper_step", 1.0), 1.0)


def run_live(cfg, kin, args, planned, out, stop, hard_stop=None, *, existing_poses=None, prior_plane_check=None):
    limit_capture_speed(cfg)
    detector = make_detector()
    stream = Gemini305Stream(cfg)
    bus = SO101ServoBus(cfg, kin)
    home = np.array(cfg["home_deg"])
    prior_poses = list(existing_poses or [])
    done_files = {item["file"] for item in prior_poses}
    remaining_records = [r for r in planned["poses"] if f"pose_{r['idx']:02d}.json" not in done_files]
    resuming_verified = bool(prior_poses and prior_plane_check and prior_plane_check.get("passed"))
    manifest = dict(profile=cfg["gemini305"]["profile"], marker_id=args.marker_id,
                    marker_size_mm=args.marker_size_mm, frames_per_pose=args.frames_per_pose,
                    T_base_ext=stream.T_base_ext,
                    base_mount_transform=cfg["geometry"].get("base_mount_transform"),
                    disparity_shift_c_inv_mm=stream.c_inv_mm,
                    requires_supervised_recovery=False, poses=prior_poses, status="starting",
                    returned_home=False, settle_wait_s=args.settle_wait_s)
    path = out / "capture_manifest.json"
    try:
        stream.start(skip_plane_check=resuming_verified)
        if not resuming_verified and not (stream.plane_report and stream.plane_report.passed):
            raise RuntimeError("Missing or failed bare-table check")
        plane_dict = prior_plane_check if resuming_verified else asdict(stream.plane_report)
        manifest.update(K=stream.K, dist=stream.dist, status="capturing",
                        bare_table_plane_check=plane_dict)
        save_json(path, manifest)
        check_stop(stop)
        # 从连接开始到回程完成前，任何未明确恢复的异常都按需人工处理记录。
        manifest["requires_supervised_recovery"] = True
        bus.connect()
        bounds = bus.read_joint_bounds()
        opening = bus.open_gripper_percent()
        previous = bus.motor_snapshot()[0][:5]
        safe_via(kin, previous, home, bounds)
        for record in remaining_records:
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
            for record in remaining_records:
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
                if stream.plane_report is not None:
                    manifest["bare_table_plane_check"] = asdict(stream.plane_report)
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
    p.add_argument("--resume", action="store_true", help="续采 --out-dir 中尚未完成的姿态")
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
    # 规划目标仍按 >= 35 mm 净空和严格工作区筛选；实机运动护栏放宽净空至 18 mm、
    # 虚拟 XY 围栏外扩 25 mm，避免 386 mm 大伸展位重力静态下垂 2°~3° 导致实测起点触发误报。
    live_cfg = json.loads(json.dumps(cfg))
    ws = np.asarray(live_cfg["geometry"]["workspace_xy_mm"], dtype=float)
    center_ws = ws.mean(axis=0)
    live_cfg["geometry"]["workspace_xy_mm"] = (ws + np.sign(ws - center_ws) * 25.0).tolist()
    live_kin = calibration_kinematics(live_cfg, clearance=5.0)
    if args.dry_run and args.out_dir is None:
        return
    out = args.out_dir or ROOT / "outputs/p1-kinematics-calib" / datetime.now().strftime("session-%Y%m%d-%H%M%S")
    existing_poses = []
    prior_plane_check = None
    if args.resume:
        if args.out_dir is None or not (out / "capture_manifest.json").exists():
            p.error("--resume requires an existing --out-dir containing capture_manifest.json")
        prev_manifest = json.loads((out / "capture_manifest.json").read_text(encoding="utf-8"))
        existing_poses = prev_manifest.get("poses", [])
        prior_plane_check = prev_manifest.get("bare_table_plane_check")
        print(f"Resuming {out}: keeping {len(existing_poses)} already-captured poses.")
    elif (out / "capture_manifest.json").exists() or any(out.glob("pose_*")):
        p.error(f"Existing capture in {out}")
    if not args.dry_run:
        if not args.yes and input("确认机位标记、裸桌、空爪、线缆和整个运动空间安全。输入 YES 开始运动：") != "YES":
            return
    out.mkdir(parents=True, exist_ok=True)
    if not args.resume:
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
        run_live(cfg, live_kin, args, planned, out, stop, hard_stop,
                 existing_poses=existing_poses, prior_plane_check=prior_plane_check)
    finally:
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
