"""Run Scheme A on the calibrated SO-101 and wrist camera, or preflight offline.

M2.1 入口，串接腕部跟踪、Gemini 测高、状态机和舵机指令，亦可做离线体检。
"""

from __future__ import annotations

import argparse
from collections import deque
from contextlib import ExitStack
import os
from pathlib import Path
import signal
import subprocess
import sys
from tempfile import NamedTemporaryFile
import time

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.ibvs_controller import StackedIBVSController
from ..control.m21_state_machine import ActionType, M21StateMachine
from ..control.observation_start import initialize_observation_start
from ..core.kinematics import SO101Kinematics
from ..core.servo_bus import MotionCanceled, SO101ServoBus, load_magnitude
from ..core.wrist_stream import WristCameraStream
from ..perception.gemini305_rgbd import Gemini305Stream
from ..perception.wrist_tracker import WristBlueTracker


def _arguments(argv: list[str] | None) -> argparse.Namespace:
    """解析运行模式、可视化与配置参数，关闭 Gemini 时要求填写顶面高度。"""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--init-only", action="store_true",
                        help="Unrestricted init: smoothly open gripper and move to Observation 1 (home_deg), then exit")
    parser.add_argument("--track-only", action="store_true", help="Track at hover height")
    parser.add_argument("--dry-run", action="store_true", help="Validate configuration and FK/IK offline")
    parser.add_argument("--show", action="store_true", help="Show wrist overlay. Press Esc or Q to stop.")
    parser.add_argument("--save-overlay", type=Path, metavar="PNG",
                        help="Refresh an annotated PNG approximately twice per second")
    parser.add_argument("--no-gemini", action="store_true", help="Use a measured fixed cube-top height")
    parser.add_argument("--fixed-top-z-mm", type=float, help="Cube-top Z in base coordinates, in mm")
    parser.add_argument("--sdk-path", help="Directory containing pyorbbecsdk")
    parser.add_argument("--config", type=Path, help="Custom Task 2 configuration JSON")
    args = parser.parse_args(argv)
    if args.no_gemini and args.fixed_top_z_mm is None:
        parser.error("--no-gemini requires --fixed-top-z-mm")
    if args.save_overlay is not None and args.save_overlay.suffix.lower() != ".png":
        parser.error("--save-overlay requires a .png file path")
    return args


def _preflight_highgui() -> None:
    """在接触设备前验证 OpenCV 能打开显示窗口。"""
    suggestion = "Use --save-overlay <path.png>, or install GUI-enabled OpenCV and run with a display."
    framework = getattr(cv2, "currentUIFramework", None)
    if framework is not None and not framework():
        raise RuntimeError(f"OpenCV HighGUI is unavailable. {suggestion}")
    if sys.platform.startswith("linux") and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise RuntimeError(f"No graphical display is configured. {suggestion}")
    # 部分 Qt 版本打开显示失败会直接终止进程，用子进程隔离探测。
    probe = (
        "import os\n"
        "if os.name == 'posix':\n"
        "    import resource\n"
        "    resource.setrlimit(resource.RLIMIT_CORE, (0, 0))\n"
        "import cv2\n"
        "cv2.namedWindow('M2.1 display check')\n"
        "cv2.destroyWindow('M2.1 display check')\n"
    )
    try:
        result = subprocess.run([sys.executable, "-c", probe], capture_output=True, timeout=5, check=False)
    except (OSError, subprocess.TimeoutExpired) as error:
        raise RuntimeError(f"OpenCV HighGUI preflight failed. {suggestion}") from error
    if result.returncode:
        raise RuntimeError(f"OpenCV HighGUI could not open a window. {suggestion}")


def _dry_run(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> None:
    """离线核验 home 姿态、搜索悬停 IK 和两点间的几何净空。

    关节角为 deg，搜索点和可选固定顶面 Z 均为 base 系 mm。通过后打印悬停角，
    整个流程仅使用本地配置和几何模型。
    """
    home = np.asarray(cfg["home_deg"], dtype=float)
    kin.check_step_safety(home, home)
    target = np.asarray(cfg["state_machine"]["initial_search_xyz_mm"], dtype=float).copy()
    if args.fixed_top_z_mm is not None:
        target[2] = args.fixed_top_z_mm + cfg["state_machine"]["hover_offset_mm"]
    waypoint = kin.topdown_ik(target, cfg["state_machine"]["tilt_deg"], None, seed=home)
    # 用总角位移允许整段接受采样检查，真实运动的单周期步长由执行层限制。
    kin.check_step_safety(home, waypoint, max_step_deg=float(np.max(abs(home - waypoint))))
    print(f"Offline preflight passed. Search hover motor angles {np.round(waypoint, 3).tolist()}")


def _draw_marker_safe(canvas: np.ndarray, uv: np.ndarray, color: tuple[int, int, int]) -> None:
    """跳过非有限或远离画面的畸变投影，避免坐标溢出 OpenCV 的整数范围。"""
    arr = np.asarray(uv, dtype=float).ravel()
    if arr.shape != (2,) or not np.isfinite(arr).all():
        return
    h, w = canvas.shape[:2]
    margin = max(w, h)
    if -margin <= arr[0] <= w + margin and -margin <= arr[1] <= h + margin:
        cv2.drawMarker(canvas, (int(round(float(arr[0]))), int(round(float(arr[1])))), color)


def _annotated_overlay(frame: np.ndarray, fps: float, kin: SO101Kinematics, q: np.ndarray,
                       z_top: float | None, obs, state_name: str) -> np.ndarray:
    """在图像副本上标出观测点、遮挡状态和期望绿十字，供排查跟踪误差。"""
    canvas = frame.copy()
    if obs is not None:
        _draw_marker_safe(canvas, obs.uv, (0, 200, 255) if obs.partial_occlusion else (255, 255, 0))
    if z_top is not None:
        try:
            desired = kin.desired_wrist_feature(q, z_top)
        except ValueError:
            pass
        else:
            _draw_marker_safe(canvas, desired.uv_dist, (0, 255, 0))
    cv2.putText(canvas, f"{state_name}  {fps:.1f} FPS", (20, 30), cv2.FONT_HERSHEY_SIMPLEX,
                0.7, (0, 255, 0), 2)
    return canvas


def _save_overlay(path: Path, canvas: np.ndarray) -> None:
    """先编码并写临时文件，再原子替换 PNG，避免读到半张图。"""
    success, encoded = cv2.imencode(".png", canvas, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    if not success:
        raise RuntimeError("Could not encode wrist overlay PNG")
    temp = None
    try:
        with NamedTemporaryFile(dir=path.parent, prefix=path.name + ".", delete=False) as output:
            temp = Path(output.name)
            output.write(encoded.tobytes())
        temp.replace(path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def _run_live(cfg: dict, kin: SO101Kinematics, args: argparse.Namespace) -> int:
    """执行 M2.1 实机闭环，调度两路采集、状态机、关节流式与抓取动作。

    控制周期和观测时间戳均用 s，五轴角与角速度分别用 deg、rad/s，
    固定顶面、估计顶面与 TCP 高度都以 base 系 mm 表示。正常完成返回 0，
    状态机终止返回 1，退出栈处理停机保持和流资源清理。
    """
    cv2.setNumThreads(1)
    fixed_z = args.fixed_top_z_mm
    wrist = WristCameraStream(cfg["camera"], tuple(cfg["image_size"]), cfg["camera_fourcc"])
    gemini = None if args.no_gemini else Gemini305Stream(cfg, args.sdk_path)
    arm = SO101ServoBus(cfg, kin)
    tracker = WristBlueTracker(cfg, kin)
    pose_history = deque(maxlen=12)
    latest_obs = None
    last_frame = None
    seen_state = None
    dt = 1.0 / cfg["ibvs"]["control_hz"]
    latest_health = latest_overlay = float("-inf")
    completed = False
    if args.save_overlay is not None:
        args.save_overlay.parent.mkdir(parents=True, exist_ok=True)

    with ExitStack() as cleanup:
        if args.show:
            cleanup.callback(cv2.destroyAllWindows)
        arm.connect()
        cleanup.callback(arm.disconnect)
        bounds = arm.read_joint_bounds()
        def hold_if_interrupted() -> None:
            # 中断时写回反馈冻结，成功抬升后保留已到位的目标与夹持预载。
            if not completed:
                arm.hold_current_pose(bounds)

        print("M2.1 初始化 / Init -> 先原地平滑张开夹爪，再平滑回观察位 1 (home_deg)", flush=True)
        initialize_observation_start(
            cfg, kin, arm, bounds,
            poll=lambda: (arm.check_servo_health(), False)[1],
            label_prefix="M2.1",
            on_before_motion=lambda: cleanup.callback(hold_if_interrupted),
        )
        if args.init_only:
            completed = True
            return 0
        gripper_open = arm.open_gripper_percent()
        start_pose, _ = arm.motor_snapshot()
        kin.check_step_safety(start_pose[:5], start_pose[:5], bounds=bounds)
        # 完成归位后再启动 RGB-D 裸桌自检与腕部预热。
        if gemini is not None:
            gemini.start()
            cleanup.callback(gemini.close)
            print(f"Gemini bare-table check passed. {gemini.plane_report}")
        wrist.start()
        cleanup.callback(wrist.close)
        for _ in range(cfg["camera_warmup_frames"]):
            wrist.read_latest()

        controller = StackedIBVSController(cfg, kin, bounds)
        machine = M21StateMachine(cfg, kin, controller, args.track_only, fixed_z,
                                  require_external=gemini is not None)

        def poll_operator() -> bool:
            if args.show and cv2.waitKey(1) & 0xFF in (27, ord("q")):
                raise KeyboardInterrupt
            return False

        def observe(timeout: float) -> tuple:
            """合并两路视觉与关节反馈，返回当前时刻、六轴反馈、五轴速度和观测。

            timeout 与时间戳为 s，臂轴反馈为 deg、速度为 rad/s，夹爪反馈为开度
            百分比。腕部观测按估计曝光姿态生成，状态机仍使用当前反馈。
            """
            nonlocal latest_obs, last_frame, latest_overlay
            try:
                frame = wrist.read_latest(timeout)
            except TimeoutError:
                frame = None
            stamp_before = time.monotonic()
            pose, _ = arm.motor_snapshot()
            # 用同步读前后的中点给关节反馈定时，减小串口往返时间造成的对齐偏差。
            stamp = (stamp_before + time.monotonic()) * 0.5
            pose_history.append((stamp, pose[:5].copy()))
            if len(pose_history) >= 2:
                t0, q0 = pose_history[-2]
                qdot = np.deg2rad(pose[:5] - q0) / max(stamp - t0, 0.001)
            else:
                qdot = np.zeros(5)

            external = None if gemini is None else gemini.get_latest_cube()
            now = time.monotonic()
            z_top = machine.z_top_mm
            if z_top is None and external is not None:
                z_top = external.top_z_base_mm
            if frame is not None:
                last_frame = frame
                latest_obs = None
                if z_top is not None and now - frame.timestamp_s <= cfg["state_machine"]["wrist_max_age_s"]:
                    # 帧时间戳是接收时刻，减去 capture_latency_s 得到估计曝光时刻。
                    # 从历史反馈插值角度并取区间速度，使跟踪器扣除的 Ls @ Jc @ qdot
                    # 对应图像内的相机运动，避免错帧产生假目标速度。
                    capture_t = frame.timestamp_s - cfg["wrist_tracker"]["capture_latency_s"]
                    samples = list(pose_history)
                    camera_q, camera_dq = pose[:5], qdot
                    for (ta, qa), (tb, qb) in zip(samples, samples[1:]):
                        if capture_t <= tb:
                            cam_dt = max(tb - ta, 0.001)
                            mix = np.clip((capture_t - ta) / cam_dt, 0.0, 1.0)
                            camera_q = qa + mix * (qb - qa)
                            camera_dq = np.deg2rad(qb - qa) / cam_dt
                            break
                    latest_obs = tracker.observe(frame.bgr, frame.timestamp_s, camera_q, camera_dq, z_top)
            elif latest_obs is not None and now - latest_obs.timestamp_s > cfg["state_machine"]["wrist_max_age_s"]:
                tracker.reset()
                latest_obs = None
            save_due = args.save_overlay is not None and now - latest_overlay >= 0.5
            if last_frame is not None and (args.show or save_due):
                canvas = _annotated_overlay(last_frame.bgr, last_frame.fps, kin, pose[:5], z_top,
                                            latest_obs, machine.state.name)
                if save_due:
                    _save_overlay(args.save_overlay, canvas)
                    latest_overlay = now
                if args.show:
                    cv2.imshow("M2.1 Wrist", canvas)
                    poll_operator()
            return now, pose, qdot, latest_obs, external

        holding_stationary = False
        while True:
            # 采样 → 健康巡检 → 状态机判定 → 执行动作，余下时间用于维持名义周期。
            cycle = time.monotonic()
            now, actual, qdot, obs, ext = observe(dt * 0.75)
            if now - latest_health >= 0.75:
                arm.check_servo_health()
                latest_health = now
            action = machine.step(now, actual[:5], qdot, obs, ext)
            if machine.state != seen_state:
                print(f"{machine.state.name}  {machine.last_transition_reason}", flush=True)
                seen_state = machine.state
            if action.kind is ActionType.STREAM_JOINTS:
                arm.send_stream_goal(action.q_deg, gripper_open, bounds, actual_pose=actual)
                holding_stationary = False
            elif action.kind is ActionType.SMOOTH_MOVE:
                arm.move_smooth_to(action.q_deg, gripper_open, bounds, fine=action.fine,
                                   check_cancel=poll_operator)
                machine.complete_action(time.monotonic(), action, True)
                holding_stationary = False
                # 平滑运动跨过多个伺服周期，清空差分历史后再重新建立观测。
                tracker.reset()
                pose_history.clear()
            elif action.kind is ActionType.EXECUTE_GRASP:
                def cancel_plunge() -> bool:
                    """用新观测逐步复核盲区下探通道和蓝块位移。"""
                    t, actual_grasp, _, wrist_grasp, ext_grasp = observe(0.008)
                    return not machine.final_grasp_observation_ok(t, actual_grasp[:5], wrist_grasp, ext_grasp)

                def load_lost() -> bool:
                    """按夹爪 tick 与负载幅值判断抬升中是否脱手。"""
                    tick = arm.bus.read("Present_Position", "gripper", normalize=False)
                    load = load_magnitude(arm.bus.read("Present_Load", "gripper", normalize=False))
                    low, high = cfg["gripper_ticks"]["holding_tick_range"]
                    return not (low <= tick <= high and load >= cfg["gripper_ticks"]["min_holding_load"])

                try:
                    arm.move_smooth_to(action.q_deg, gripper_open, bounds, fine=True, check_cancel=cancel_plunge,
                                       via_deg=action.via_deg)
                    check_t, pose, _, final_obs, final_ext = observe(0.025)
                    if not machine.final_grasp_observation_ok(check_t, pose[:5], final_obs, final_ext):
                        raise MotionCanceled("Fresh target or plunge alignment lost before closure")
                    # 闭爪前最后核对目标，之后单侧活动指可能推移方块，改用负载确认持物。
                    grasped, tick, load = arm.close_gripper_and_verify(
                        pose[:5], bounds, check_cancel=poll_operator)
                except MotionCanceled as error:
                    machine.complete_action(time.monotonic(), action, False, str(error), interrupted=True)
                    tracker.reset()
                    pose_history.clear()
                    continue
                print(f"Gripper tick {tick}, load {load}, holding {grasped}", flush=True)
                if grasped:
                    arm.move_smooth_to(action.lift_deg, None, bounds,
                                       check_cancel=lambda: poll_operator() or load_lost(), z_dir="up")
                machine.complete_action(time.monotonic(), action, grasped)
                holding_stationary = False
                tracker.reset()
                pose_history.clear()
            elif action.kind is ActionType.HOLD:
                if not holding_stationary:
                    arm.hold_current_pose(bounds)
                    holding_stationary = True
            elif action.kind is ActionType.DONE:
                completed = True
                return 0
            elif action.kind is ActionType.ABORT:
                print(action.reason, file=sys.stderr)
                return 1
            time.sleep(max(0.0, dt - (time.monotonic() - cycle)))


def main(argv: list[str] | None = None) -> int:
    """加载标定并选择离线或实机路径，统一返回退出码。"""
    args = _arguments(argv)
    try:
        if args.show:
            _preflight_highgui()
        cfg = load_config(args.config)
        kin = SO101Kinematics(cfg)
        if args.fixed_top_z_mm is not None:
            if (not np.isfinite(args.fixed_top_z_mm)
                    or args.fixed_top_z_mm - cfg["state_machine"]["grasp_depth_mm"] <= kin.clearance_z_mm
                    or args.fixed_top_z_mm > cfg["gemini305"]["roi_top_mm"]):
                raise ValueError("Fixed cube-top Z is outside the configured operating heights")
        if args.dry_run:
            _dry_run(cfg, kin, args)
            return 0

        def terminate(_signum, _frame):
            raise KeyboardInterrupt

        previous = signal.signal(signal.SIGTERM, terminate)
        try:
            return _run_live(cfg, kin, args)
        finally:
            signal.signal(signal.SIGTERM, previous)
    except KeyboardInterrupt:
        return 130
    except Exception as error:
        print(f"M2.1 stopped. {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
