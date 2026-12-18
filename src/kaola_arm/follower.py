"""LeRobot 0.4.4 的 SO-101 从臂接口；离线规划无需安装本模块的硬件依赖。"""

from contextlib import contextmanager
from contextvars import ContextVar
from dataclasses import replace
import json
import sys
import time
from weakref import WeakKeyDictionary

import cv2
import numpy as np

from .feedback import align, checked_settings, refine_stage1_pick, verify_live, verify_stage1_transfer
from .geometry import (
    check_joint_pose,
    gravity_torques_nm,
    joint_bounds,
    model_mapping,
    pixel_to_base,
    validate_path,
)
from .motion import (
    plan_interpolation_fractions,
    resolve_acceleration,
    resolve_motion_settings,
)
from .observation import MAX_REOBSERVATIONS, choose_recovery_joints, frame_recovery_targets
from .perception import SceneNotFound, capture_scene, check_second_view_frame, check_observation_frame, stable_measurement
from .run_recording import current_recording
from .wrist import camera_at, stationary
from .planning import JOINTS, MOTORS, Step, vector

TRACKING_ERROR_DEG = 8.0
JOINT_STEP_DEG = 0.6
STARTUP_SAG_MARGIN_DEG = 1.5
RELATIVE_TARGET_DEG = 9.0
MOTOR_ACCELERATION = 20
EMERGENCY_BRAKE_ACCELERATION = 12
DEGREES_PER_TICK = 360.0 / 4095.0
_GRAVITY_FF_REF_NM = (0.445, 0.352)

_last_settled_arm = WeakKeyDictionary()


class MotionCanceledError(RuntimeError):
    """收到上位机急停或任务取消信号时抛出，由 hold_on_motion_error 接管原地锁停。"""


_cancel_checker: ContextVar = ContextVar("kaola_motion_cancel_checker", default=None)


@contextmanager
def cancellation_scope(checker):
    """在当前执行上下文中注册急停检测回调（返回 True 时 50 ms 内安全中止）。"""
    token = _cancel_checker.set(checker)
    try:
        yield
    finally:
        _cancel_checker.reset(token)


def _check_canceled(label: str = "动作") -> None:
    checker = _cancel_checker.get()
    if checker is not None and checker():
        raise MotionCanceledError(f"{label}收到急停请求，已中止并原地保持力矩")


@contextmanager
def session(cfg):
    """先打开总线并比对校准文件；读取姿态时不改变力矩状态。"""
    if not all(isinstance(cfg[k], str) and cfg[k].strip() for k in ("port", "robot_id")):
        raise ValueError("请填写实际串口 port 和校准时使用的 robot_id")
    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig

    robot = SO101Follower(SO101FollowerConfig(
        port=cfg["port"], id=cfg["robot_id"], use_degrees=True, disable_torque_on_disconnect=False,
        # 夹住蓝块时，实测开度与持续闭爪指令之间需要保留差值。
        max_relative_target={**dict.fromkeys(JOINTS, RELATIVE_TARGET_DEG), "gripper": 100.0},
    ))
    if not robot.calibration:
        raise ValueError(f"请先使用 lerobot-calibrate 完成校准：{robot.calibration_fpath}")
    try:
        robot.bus.connect()
        if not robot.is_calibrated:
            raise ValueError("电机与本机校准文件不匹配")
        yield robot
    finally:
        if robot.bus.is_connected:
            robot.bus.disconnect(disable_torque=False)


def read_joint_bounds(robot):
    """读取实际 EEPROM 行程，并换算成 LeRobot 的五轴反馈角度。"""
    bus = robot.bus
    saved, actual = bus.calibration, bus.read_calibration()
    if not saved or set(saved) != set(MOTORS) or set(actual) != set(MOTORS):
        raise ValueError("需要完整的从臂校准文件与实测电机限位")
    ranges = []
    for motor in MOTORS:
        config = bus.motors[motor]
        last_tick = bus.model_resolution_table[config.model] - 1
        live, local = actual[motor], saved[motor]
        if (live.id != config.id or live.id != local.id or live.homing_offset != local.homing_offset
                or (live.range_min, live.range_max) != (local.range_min, local.range_max)):
            raise ValueError(f"{motor} EEPROM 行程或零位与本机校准文件不匹配")
        if not 0 <= live.range_min < live.range_max <= last_tick:
            raise ValueError(f"{motor} EEPROM 行程无效")
        if motor in JOINTS:
            if config.norm_mode.value != "degrees":
                raise ValueError(f"{motor} 需要使用 LeRobot 角度模式")
            # LeRobot 0.4.4 的 DEGREES 以校准区间中点为零，Homing_Offset 已由舵机应用。
            midpoint = (local.range_min + local.range_max) / 2
            ranges.append([(tick - midpoint) * 360 / last_tick for tick in (live.range_min, live.range_max)])
    return np.asarray(ranges).T


def read_pose(robot):
    obs = robot.get_observation()
    return vector([obs[f"{motor}.pos"] for motor in MOTORS], 6, "关节反馈")


def _decode_ticks(bus, positions):
    decoded = bus._normalize({bus.motors[name].id: pos for name, pos in positions.items()})
    return vector([decoded[bus.motors[name].id] for name in MOTORS], len(MOTORS), "关节位置")


def motor_snapshot(robot, *, check_raw=True):
    """一次读取相同的原始刻度和解码姿态，不访问相机。"""
    bus = robot.bus
    ticks = bus.sync_read("Present_Position", normalize=False)
    if check_raw:
        _check_raw_limits(bus, ticks)
    return _decode_ticks(bus, ticks), ticks


def _check_raw_limits(bus, ticks):
    for motor, tick in ticks.items():
        limit = bus.calibration[motor]
        if not limit.range_min <= tick <= limit.range_max:
            raise ValueError(f"{motor} 的原始位置超出 EEPROM 行程")


def checked_pose(pose, bounds, label):
    pose = vector(pose, len(MOTORS), label)
    check_joint_pose(pose[:5], bounds, label)
    if not 0 <= pose[-1] <= 100:
        raise ValueError(f"{label}的夹爪开度需要在 0 到 100 之间")
    return pose


def quantized_goal(robot, pose, bounds, *, opening_bounds=(0., 100.)):
    """用 LeRobot 0.4.4 的编码器换算检查最终写入的整数指令。"""
    bus = robot.bus
    pose = checked_pose(pose, bounds, "下发目标")
    low, high = np.r_[bounds[0], opening_bounds[0]], np.r_[bounds[1], opening_bounds[1]]
    if not low[-1] - 1e-9 <= pose[-1] <= high[-1] + 1e-9:
        raise ValueError("下发目标的夹爪开度超出本次允许范围")
    encoded = bus._unnormalize({bus.motors[motor].id: pos for motor, pos in zip(MOTORS, pose.tolist(), strict=True)})
    ticks = {motor: encoded[bus.motors[motor].id] for motor in MOTORS}
    result = _decode_ticks(bus, ticks)
    outside = (result < low - 1e-9) | (result > high + 1e-9)
    if np.any(outside):
        # 驱动转整数时向下截断；试相邻的上一个原始刻度，再检查全部限制。
        for motor, adjust in zip(MOTORS, outside, strict=True):
            ticks[motor] += int(adjust)
        result = _decode_ticks(bus, ticks)
    _check_raw_limits(bus, ticks)
    checked_pose(result, bounds, "编码后的目标")
    if not low[-1] - 1e-9 <= result[-1] <= high[-1] + 1e-9:
        raise ValueError("编码后的夹爪开度超出本次允许范围")
    return result, ticks


def _prepare_pose(robot, pose, bounds, *, actual=None, cfg=None, arm_goal_bounds=None):
    pose = checked_pose(pose, bounds, "下发目标")
    actual = motor_snapshot(robot)[0] if actual is None else actual
    actual = checked_pose(actual, bounds, "当前关节反馈")
    if np.max(np.abs(pose[:5] - actual[:5])) > RELATIVE_TARGET_DEG:
        raise RuntimeError(f"下发目标与当前关节相差超过 {RELATIVE_TARGET_DEG:g} 度")
    relative_bounds = (np.maximum(bounds[0], actual[:5] - RELATIVE_TARGET_DEG),
                       np.minimum(bounds[1], actual[:5] + RELATIVE_TARGET_DEG))
    if arm_goal_bounds is not None:
        relative_bounds = (np.maximum(relative_bounds[0], arm_goal_bounds[0]),
                           np.minimum(relative_bounds[1], arm_goal_bounds[1]))
    sent, ticks = quantized_goal(robot, pose, relative_bounds)
    if cfg is not None:
        validate_path(cfg, actual[:5], sent[:5], label="下发目标", bounds=bounds)
    return sent, ticks


def send_pose(robot, pose, bounds, *, actual=None, cfg=None, arm_goal_bounds=None, cancel_step=None):
    sent, ticks = _prepare_pose(robot, pose, bounds, actual=actual, cfg=cfg, arm_goal_bounds=arm_goal_bounds)
    if cancel_step is not None:
        _check_canceled(cancel_step)
    # 直接写入已校验的刻度，避免 send_action 二次读取反馈后重新裁剪目标。
    robot.bus.sync_write("Goal_Position", ticks, normalize=False)
    return sent


def check_tracking(step, actual, command, carrying, holding_range):
    if np.max(np.abs(command[:5] - actual[:5])) > TRACKING_ERROR_DEG:
        raise RuntimeError(f"{step.name} 关节跟随误差超过 {TRACKING_ERROR_DEG:g} 度")
    grip_low, grip_high = holding_range
    if carrying and not grip_low <= actual[-1] <= grip_high:
        raise RuntimeError(f"{step.name} 持物开度异常")


def _goal_with_gravity_feedforward(target_joints, direction, cfg, bounds, *, start_joints=None):
    """按 F2/F3 各自的位移方向选取重力补偿；未指定动作方向时按目标位姿重力力矩比例自动补偿 F2/F3。"""
    ff_cfg = cfg.get("gravity_feedforward_ticks") or {}
    auto_mode = not direction
    if direction:
        if direction not in ff_cfg:
            return target_joints
        ticks = np.asarray(ff_cfg[direction], dtype=float).copy()
    elif start_joints is not None and "up" in ff_cfg and "down" in ff_cfg:
        ticks = np.zeros(len(target_joints), dtype=float)
    else:
        return target_joints
    if start_joints is not None and "up" in ff_cfg and "down" in ff_cfg:
        torque_scale = (1.0, 1.0)
        if auto_mode:
            geom = cfg.get("geometry")
            if isinstance(geom, dict):
                scale, offset = model_mapping(geom)
                q_model = scale * np.asarray(target_joints, dtype=float) + offset
            else:
                q_model = np.asarray(target_joints, dtype=float)
            tau = gravity_torques_nm(q_model)
            torque_scale = (
                float(np.clip(tau[1] / _GRAVITY_FF_REF_NM[0], 0.0, 1.0)),
                float(np.clip(tau[2] / _GRAVITY_FF_REF_NM[1], 0.0, 1.0)),
            )
        for idx, scale_i in zip((1, 2), torque_scale):
            delta = float(target_joints[idx] - start_joints[idx])
            if delta < -0.25:
                ticks[idx] = float(ff_cfg["up"][idx]) * scale_i
            elif delta > 0.25:
                ticks[idx] = float(ff_cfg["down"][idx]) * scale_i
    if not np.any(ticks):
        return target_joints
    return np.clip(target_joints - ticks * DEGREES_PER_TICK, bounds[0], bounds[1])


def move(robot, step, cfg, was_holding, *, bounds=None, monitor_health=False):
    """以可配置高频（默认 40 Hz）分段 Minimum-Jerk S 曲线插值并节拍对齐，严格维持直线路径与安全护栏。"""
    recording = current_recording.get()
    if bounds is None:
        bounds = joint_bounds(cfg, read_joint_bounds(robot))
    # 中止或失败的动作会使上一条已停稳目标失效。
    prev_record = _last_settled_arm.pop(robot, None)
    start = checked_pose(motor_snapshot(robot)[0], bounds, "当前关节反馈")
    physical_target = np.asarray(step.joints, dtype=float)
    direction = getattr(step, "direction", "")
    is_in_place_gripper = (
        prev_record is not None
        and np.all((prev_record[1] >= bounds[0]) & (prev_record[1] <= bounds[1]))
        and np.max(np.abs(physical_target - prev_record[0])) <= 1e-3
        and np.max(np.abs(start[:5] - prev_record[2])) <= 1.5
        and np.max(np.abs(start[:5] - prev_record[1])) <= TRACKING_ERROR_DEG
        and abs(step.opening - start[-1]) > 0.5
    )
    hold_bounds = None
    if is_in_place_gripper:
        command_joints = prev_record[1].copy()
        # 仅当上一条已停稳指令仍在当前限位内时复用原刻度，避免限位收窄后跳过插值步长约束。
        hold_bounds = (command_joints, command_joints)
    else:
        command_joints = _goal_with_gravity_feedforward(
            physical_target, direction, cfg, bounds, start_joints=start[:5])
    target = checked_pose(np.r_[command_joints, step.opening], bounds, step.name)
    validate_path(cfg, start[:5], target[:5], label=step.name, bounds=bounds)
    carrying = was_holding and step.holding
    if carrying:
        # 搬运期间持续保持闭爪命令，避免每次换路点重新放松夹持。
        start[-1] = target[-1]
    holding_range = cfg["holding_range"]
    grip_low, grip_high = holding_range

    waypoint = getattr(step, "waypoint", "") or ""
    motion = resolve_motion_settings(
        cfg,
        waypoint=waypoint,
        default_acceleration=MOTOR_ACCELERATION,
    )
    trim_cfg = cfg.get("motion") or {}
    trim_deadband_deg = float(trim_cfg.get("trim_deadband_deg", 0.25))
    trim_gain = float(trim_cfg.get("trim_gain", 0.45))
    trim_max_step_deg = min(float(trim_cfg.get("trim_max_step_deg", 0.40)), 0.6, motion.joint_step_deg)
    trim_total_limit_deg = min(float(trim_cfg.get("trim_total_limit_deg", 3.5)), 3.5)
    trim_max_steps = min(int(trim_cfg.get("trim_max_steps", 8)), 8)
    trim_cooldown_s = float(trim_cfg.get("trim_cooldown_s", 0.10))
    trim_stable_frames = int(trim_cfg.get("trim_stable_frames", 2))
    if (not np.isfinite(trim_deadband_deg) or trim_deadband_deg < 0
            or not 0 <= trim_gain <= 1 or not 0 <= trim_max_step_deg or not 0 <= trim_total_limit_deg
            or trim_max_steps < 0
            or not np.isfinite(trim_cooldown_s) or not 0 <= trim_cooldown_s <= 0.5
            or trim_stable_frames < 1):
        raise ValueError("motion 编码器微调参数超出有效范围")

    can_continue_arm = (
        prev_record is not None
        and not is_in_place_gripper
        and np.all((prev_record[1] >= bounds[0]) & (prev_record[1] <= bounds[1]))
        and np.max(np.abs(start[:5] - prev_record[2])) <= 1.5
        and np.max(np.abs(start[:5] - prev_record[1])) <= min(
            TRACKING_ERROR_DEG - 1.5,
            RELATIVE_TARGET_DEG - motion.joint_step_deg - 0.5,
        )
    )
    if can_continue_arm:
        try:
            validate_path(cfg, prev_record[1], target[:5], label=step.name, bounds=bounds)
        except ValueError:
            can_continue_arm = False

    # 原地开合时，插值只改变 F6；连续动作且上一条已停稳指令仍安全时，从该指令续接插值，避免丢掉重力预紧。
    if is_in_place_gripper:
        interpolation_start = np.r_[command_joints, start[-1]]
    elif can_continue_arm:
        interpolation_start = np.r_[prev_record[1], start[-1]]
    else:
        interpolation_start = start
    fractions = plan_interpolation_fractions(
        interpolation_start,
        target,
        joint_step_deg=motion.joint_step_deg,
        gripper_step=motion.gripper_step,
        profile=motion.profile,
    )
    dt = motion.dt
    health_stride = max(1, round(motion.control_hz * 0.5))
    previous = interpolation_start
    if recording is not None:
        recording.write(
            "move_start",
            step=step.name,
            target_joints_deg=np.asarray(step.joints).tolist(),
            target_gripper_percent=float(step.opening),
            holding=bool(step.holding),
            profile=motion.profile,
            control_hz=motion.control_hz,
            joint_step_deg=motion.joint_step_deg,
        )

    next_tick = time.monotonic()
    for tick, frac in enumerate(fractions, 1):
        _check_canceled(step.name)
        if monitor_health and tick % health_stride == 0:
            check_servo_health(robot)
        command = interpolation_start + (target - interpolation_start) * float(frac)
        actual, ticks = motor_snapshot(robot)
        if recording is not None:
            recording.motion(step.name, "moving", actual, ticks, previous)
        check_tracking(step, actual, previous, carrying, holding_range)
        previous = send_pose(robot, command, bounds, actual=actual, cfg=cfg,
                             arm_goal_bounds=hold_bounds, cancel_step=step.name)
        next_tick += dt
        now = time.monotonic()
        sleep_s = next_tick - now
        if sleep_s > 0.0:
            time.sleep(sleep_s)
        else:
            next_tick = now

    # STS3215 无积分项。稳定反馈仍有静差时微调指令，饱和后保留原有物理到位容差。
    deadline = time.monotonic() + 2.5
    settled = 0
    last_actual = None
    actual = start
    active_cmd = previous[:5].copy()
    trim_steps = 0
    trim_done = is_in_place_gripper
    unstable_in_tol_frames = 0
    stable_frames = 0
    trim_cooldown_until = 0.0
    has_ff = not np.array_equal(command_joints, physical_target)
    # 原地开合沿用已停稳的前馈指令及其物理到位容差。
    still_tol = 4.5 if has_ff or is_in_place_gripper else 3.0
    required_settled = motion.settle_frames
    settle_next_tick = time.monotonic()
    while time.monotonic() < deadline:
        _check_canceled(step.name)
        actual, ticks = motor_snapshot(robot)
        if recording is not None:
            recording.motion(step.name, "settling", actual, ticks, previous)
        actual = checked_pose(actual, bounds, "当前关节反馈")
        check_tracking(step, actual, previous, carrying, holding_range)
        validate_path(cfg, actual[:5], actual[:5], label=step.name, bounds=bounds)
        grip_ok = grip_low <= actual[-1] <= grip_high if step.holding else abs(actual[-1] - target[-1]) <= 3
        err = physical_target - actual[:5]
        error = np.max(np.abs(err))
        now_tick = time.monotonic()
        movement = np.inf if last_actual is None else np.max(np.abs(actual[:5] - last_actual[:5]))
        stable = movement <= 0.20
        in_cooldown = now_tick < trim_cooldown_until
        if in_cooldown:
            stable_frames = 0
        elif stable:
            stable_frames += 1
        else:
            stable_frames = 0
        trim_ready = (not in_cooldown) and stable_frames >= trim_stable_frames
        if trim_ready and grip_ok and not trim_done:
            if error > trim_deadband_deg and trim_steps < trim_max_steps:
                delta = np.where(np.abs(err) > trim_deadband_deg,
                                 np.clip(trim_gain * err, -trim_max_step_deg, trim_max_step_deg), 0.0)
                tracking_margin = TRACKING_ERROR_DEG - 0.5
                trim_low = np.maximum.reduce((bounds[0], physical_target - trim_total_limit_deg,
                                             active_cmd - trim_max_step_deg, actual[:5] - tracking_margin))
                trim_high = np.minimum.reduce((bounds[1], physical_target + trim_total_limit_deg,
                                              active_cmd + trim_max_step_deg, actual[:5] + tracking_margin))
                active_mask = delta != 0.0
                arm_low = np.where(active_mask, trim_low, np.minimum(trim_low, active_cmd))
                arm_high = np.where(active_mask, trim_high, np.maximum(trim_high, active_cmd))
                new_cmd = np.where(active_mask, np.clip(active_cmd + delta, trim_low, trim_high), active_cmd)
                if np.all(arm_low <= arm_high) and np.max(np.abs(new_cmd - active_cmd)) >= 0.044:
                    try:
                        validate_path(cfg, actual[:5], new_cmd, label=step.name, bounds=bounds)
                        sent_trim, trim_ticks = _prepare_pose(
                            robot, np.r_[new_cmd, target[-1]], bounds, actual=actual, cfg=cfg,
                            arm_goal_bounds=(arm_low, arm_high))
                    except ValueError:
                        # 微调无法通过净空或量化校验时，保留上一条指令；写入异常仍向上传播。
                        pass
                    else:
                        if np.max(np.abs(sent_trim[:5] - active_cmd)) >= 0.044:
                            _check_canceled(step.name)
                            robot.bus.sync_write("Goal_Position", trim_ticks, normalize=False)
                            previous = sent_trim
                            active_cmd = previous[:5].copy()
                            trim_steps += 1
                            unstable_in_tol_frames = 0
                            stable_frames = 0
                            settled = 0
                            last_actual = actual
                            trim_cooldown_until = time.monotonic() + trim_cooldown_s
                            time.sleep(dt)
                            settle_next_tick = time.monotonic()
                            continue
            trim_done = True

        near_target = error <= 2.0 or np.max(np.abs(actual[:5] - active_cmd)) <= 2.0
        still_near_physical = last_actual is not None and movement <= 0.25 and error <= still_tol
        arrived = near_target or still_near_physical
        if ((arrived or error <= still_tol) and grip_ok and not trim_done
                and error > trim_deadband_deg and not stable and not in_cooldown):
            unstable_in_tol_frames += 1
            if unstable_in_tol_frames >= 8:
                trim_done = True
        trim_pending = not trim_done and error > trim_deadband_deg
        settled = settled + 1 if arrived and grip_ok and not trim_pending else 0
        last_actual = actual
        if settled >= required_settled:
            _last_settled_arm[robot] = physical_target.copy(), previous[:5].copy(), actual[:5].copy()
            return
        settle_next_tick += dt
        now = time.monotonic()
        sleep_s = settle_next_tick - now
        if sleep_s > 0.0:
            time.sleep(sleep_s)
        else:
            settle_next_tick = now
    diffs = np.abs(actual[:5] - step.joints)
    worst_idx = int(np.argmax(diffs))
    raise RuntimeError(
        f"{step.name} 到位超时（最大关节误差 {JOINTS[worst_idx]} {diffs[worst_idx]:.2f}°，"
        f"夹爪偏差 {actual[-1] - target[-1]:+.2f}%），请检查关节或夹爪反馈"
    )


def check_home(current, home, bounds):
    check_joint_pose(home, bounds, "标定起始姿态")
    actual = vector(current[:5], len(JOINTS), "实际起始姿态")
    check_joint_pose(actual, bounds, "实际起始姿态")
    if max(abs(actual - home)) > 3:
        raise ValueError("请先将从臂置于已标定的起始姿态（各关节误差不超过 3 度）")


MAX_SERVO_TEMP_C = 55
MAX_ARM_LOAD = 550


def load_magnitude(raw_load):
    """将 Present_Load 换算为非负负载幅值（0–1000）。

    LeRobot 0.4.4 的 FeetechMotorsBus.read(..., normalize=False) 已对 bit 10 做了符号位解码，
    负方向负载直接返回负整数（如 -40）；若直接按无符号寄存器做 `& 0x3FF` 会因补码绕回成 984 引发误报。
    同时兼容未解码的原始 11 位符号-幅值寄存器读数（≥ 1024）。
    """
    value = int(raw_load)
    if value < 0:
        return -value
    return value & 0x3FF if value >= 1024 else value


def check_servo_health(robot, *, check_load=True):
    """读取六台舵机的温度、硬件故障标志和当前负载，任一超限立刻中止保护。

    STS3215 半双工串口偶发单帧遥测毛刺（如 wrist_roll 单次读出 62°C，随后恢复 28°C），
    因此任一指标首次越限时立即复读一次，仅当复读仍越限才判定为真实故障。
    """
    bus = robot.bus
    recording = current_recording.get()
    for motor in MOTORS:
        status = bus.read("Status", motor, normalize=False)
        if status != 0:
            status = bus.read("Status", motor, normalize=False)
        temp = bus.read("Present_Temperature", motor, normalize=False)
        if temp >= MAX_SERVO_TEMP_C:
            temp = bus.read("Present_Temperature", motor, normalize=False)
        raw_load = bus.read("Present_Load", motor, normalize=False)
        load = load_magnitude(raw_load)
        if check_load and motor in JOINTS and load >= MAX_ARM_LOAD:
            raw_load = bus.read("Present_Load", motor, normalize=False)
            load = load_magnitude(raw_load)
        if recording is not None:
            recording.write("servo_health", motor=motor, status=int(status), temperature_c=int(temp),
                            load_signed=int(raw_load), load_magnitude=load)
        if status != 0:
            raise RuntimeError(f"{motor} 报硬件故障状态 Status={status}")
        if temp >= MAX_SERVO_TEMP_C:
            raise RuntimeError(f"{motor} 温度过高（{temp}°C ≥ {MAX_SERVO_TEMP_C}°C），已中止动作")
        if check_load and motor in JOINTS and load >= MAX_ARM_LOAD:
            raise RuntimeError(f"{motor} 负载过高（{load} ≥ {MAX_ARM_LOAD}，原始值 {raw_load}），疑似碰撞或堵转")


_check_servo_health = check_servo_health


def _configure_stage1_keep_torque(robot, check_pose, cfg):
    """第一阶段高位悬空起点的安全初始化：保持 F1–F5 持续上电不掉臂，仅以低力矩上限启用夹爪 F6。

    原因：高位观察位 home_deg 位于桌面高空（无桌面支撑），若先 disable_torque() 再重新上电，
    机械臂会在断力瞬间因重力下坠。已处于位置模式并上电保持的 F1–F5 仅刷新 SRAM 参数即可。
    """
    bus = robot.bus
    current, ticks = motor_snapshot(robot)
    check_pose(current)
    _check_servo_health(robot)

    accel = resolve_acceleration(cfg, default=MOTOR_ACCELERATION)
    powered = [m for m in JOINTS if bus.read("Torque_Enable", m, normalize=False)]
    if powered and (len(powered) != len(JOINTS) or
                    any(bus.read("Operating_Mode", m, normalize=False) != 0 for m in powered)):
        raise RuntimeError("五轴力矩或位置模式不一致，请先支撑从臂并检查舵机状态")
    if not powered:
        # 若五轴尚未上电（例如刚通电由操作者托举在观察位），走完整初始化流程。
        configure_position_control(robot, check_pose, acceleration=accel)
    else:
        # F1–F5 保持持续上电，只更新 SRAM 加速度与目标位置，绝不卸力。
        for m in JOINTS:
            bus.write("Acceleration", m, accel)
            bus.write("Goal_Position", m, ticks[m], normalize=False, num_retry=3)

    # 夹爪 F6 统一采用实测验证的低力矩上限（默认 220），夹稳蓝块又不伤舵机和 3D 打印夹指。
    close_cap = int((cfg.get("gripper_ticks") or {}).get("close_torque_limit", 220))
    if not 120 <= close_cap <= 500:
        raise ValueError(f"gripper_ticks.close_torque_limit={close_cap} 超出安全范围 [120, 500]")
    bus.write("Torque_Limit", "gripper", close_cap)
    bus.write("Acceleration", "gripper", accel)
    bus.write("Goal_Position", "gripper", ticks["gripper"], normalize=False, num_retry=3)
    bus.write("Torque_Enable", "gripper", 1)


def _release_gripper_only(robot):
    """任务结束回到高位观察位后，保持 F1–F5 上电稳停，只给夹爪 F6 卸力并恢复默认力矩上限 500。"""
    robot.bus.write("Torque_Enable", "gripper", 0)
    robot.bus.write("Torque_Limit", "gripper", 500)


def configure_position_control(robot, check_pose, *, acceleration=MOTOR_ACCELERATION):
    """在有支撑的起点配置 0.4.4 从臂参数，最后才启用力矩。"""
    bus = robot.bus

    def checked_snapshot():
        current, ticks = motor_snapshot(robot)
        check_pose(current)
        return ticks

    checked_snapshot()
    bus.disable_torque(num_retry=5)
    bus.configure_motors(maximum_acceleration=acceleration, acceleration=acceleration)
    # 与 LeRobot 0.4.4 SOFollower.configure 的 STS3215 设置一致；
    # 上游方法返回前已经上力矩，这里需要在两步之间写入当前实测位置。
    for motor in MOTORS:
        bus.write("Operating_Mode", motor, 0)  # Feetech POSITION
        bus.write("P_Coefficient", motor, 16)
        bus.write("I_Coefficient", motor, 0)
        bus.write("D_Coefficient", motor, 32)
    for register, value in (("Max_Torque_Limit", 500), ("Protection_Current", 250), ("Overload_Torque", 25)):
        bus.write(register, "gripper", value)
    ticks = checked_snapshot()
    for motor in MOTORS:
        bus.write("Goal_Position", motor, ticks[motor], normalize=False, num_retry=3)
    bus.enable_torque(num_retry=5)


def start_position_control(robot, home, cfg, *, bounds=None):
    if bounds is None:
        bounds = joint_bounds(cfg, read_joint_bounds(robot))

    def check_start(pose):
        checked_pose(pose, bounds, "起始姿态")
        check_home(pose, home, bounds)
        validate_path(cfg, pose[:5], home, label="起始姿态", bounds=bounds)

    if cfg.get("stage1_task"):
        _configure_stage1_keep_torque(robot, check_start, cfg)
    else:
        configure_position_control(
            robot,
            check_start,
            acceleration=resolve_acceleration(cfg, default=MOTOR_ACCELERATION),
        )


@contextmanager
def hold_on_motion_error(robot, bounds):
    try:
        yield
    except (Exception, KeyboardInterrupt):
        # 停在当前反馈位置，保持原夹爪命令。先降低五轴加速度柔刹，通信中断时交给操作者接管。
        try:
            for name in JOINTS:
                try:
                    robot.bus.write("Acceleration", name, EMERGENCY_BRAKE_ACCELERATION)
                except Exception:
                    pass
            actual, ticks = motor_snapshot(robot, check_raw=False)
            check_joint_pose(actual[:5], bounds, "中断后的关节反馈")
            joint_ticks = {name: ticks[name] for name in JOINTS}
            _check_raw_limits(robot.bus, joint_ticks)
            robot.bus.sync_write("Goal_Position", joint_ticks, normalize=False, num_retry=3)
            print("动作中断，已请求关节保持，夹爪保持原命令。请支撑从臂后接管。", file=sys.stderr)
        except Exception as error:
            print(f"保持命令失败，请立即接管：{error}", file=sys.stderr)
        raise


def _lift_bounds(cfg, current, lift, bounds, hardware_bounds):
    """启动抬升时只在折叠方向放宽限位，并留出下垂余量。"""
    work_low, work_high = np.asarray(bounds, dtype=float)
    hardware_bounds = np.asarray(hardware_bounds, dtype=float)
    hw_low, hw_high = hardware_bounds
    current = check_joint_pose(current, hardware_bounds, "启动姿态（EEPROM硬限位）")
    sag_margin = float(cfg.get("startup_sag_margin_deg", STARTUP_SAG_MARGIN_DEG))
    if not np.isfinite(sag_margin) or sag_margin < 0:
        raise ValueError("startup_sag_margin_deg 必须为非负数")

    startup_low = np.maximum(hw_low, work_low)
    startup_high = np.minimum(hw_high, work_high)
    if np.all(current >= startup_low - 1e-9) and np.all(current <= startup_high + 1e-9):
        return startup_low, startup_high

    startup_low[1] = hw_low[1]  # shoulder_lift
    startup_high[2] = hw_high[2]  # elbow_flex
    startup_high[3] = hw_high[3]  # wrist_flex
    check_joint_pose(current, (startup_low, startup_high), "启动姿态（启动安全限位）")

    lift_low = np.maximum(startup_low, np.minimum(work_low, current - sag_margin))
    lift_high = np.minimum(startup_high, np.maximum(work_high, current + sag_margin))
    return lift_low, lift_high


def plan_startup_lift(cfg, current, bounds, hardware_bounds):
    """验证启动抬升和随后转入第一观察位的两段轨迹。"""
    home = check_joint_pose(cfg["home_deg"], bounds, "第一观察位")
    lift = home.copy()
    lift[0] = current[0]  # 保持底座朝向，先抬起腕部，再水平转动。
    lift_bounds = _lift_bounds(cfg, current, lift, bounds, hardware_bounds)
    validate_path(cfg, current, lift, label="启动抬升", bounds=lift_bounds)
    validate_path(cfg, lift, home, label="进入第一观察位", bounds=bounds)
    return lift, lift_bounds


def _retry_observation(robot, cfg, bounds, observed, visited, error, capture, *,
                       colors, targets=None, first_q=None, target_xyz=None, return_to=None, attempts_used=0, seg_model=None):
    """按新照片重新选路，直至原判定通过或用尽补拍机会。"""
    opening = float(observed[-1])
    for attempt in range(attempts_used + 1, MAX_REOBSERVATIONS + 1):
        if error.color not in colors:
            break
        prediction = None
        if error.frame is not None:
            recording = current_recording.get()
            if recording is not None and "blue" in colors and first_q is None:
                recording.frame("first-view-rejected", error.frame, observed[:5])
            prediction = frame_recovery_targets(error.frame, cfg, observed[:5], error.color, colors, seg_model=seg_model)
        prediction = prediction or targets
        if prediction is None:
            break
        point = target_xyz if target_xyz is not None else prediction[0].mean(axis=0)
        required_color = error.color if "blue" in colors and error.color in ("blue", "pink") else None
        q = choose_recovery_joints(cfg, observed[:5], bounds, prediction, visited,
                                   first_q=first_q, target_xyz=point, return_to=return_to,
                                   required_color=required_color)
        if q is None:
            raise SceneNotFound(f"{error}，没有符合视野与运动要求的补拍路径",
                                color=error.color, frame=error.frame) from error
        label = f"补拍观察位 {attempt}/{MAX_REOBSERVATIONS}"
        delta = (q - observed[:5]).round(1).tolist()
        print(f"{label}，{error}，五轴变化 {delta}°，目标角度 {q.round(1).tolist()}", flush=True)
        visited.append(q)
        move(robot, Step(label, q, opening), cfg, False, bounds=bounds, monitor_health=True)
        check_servo_health(robot)
        before = read_pose(robot)
        check_home(before, q, bounds)
        try:
            return capture(before)
        except SceneNotFound as miss:
            observed = read_pose(robot)
            stationary(before[:5], observed[:5], cfg)
            error = miss
    raise error


def _capture_first_view(robot, cam, cfg, before, check_rim, colors=("pink", "orange"), *,
                        check_cube=False, seg_model=None):
    if check_cube and "blue" not in colors:
        colors = (*colors, "blue")
    centers, frame = capture_scene(cfg, cam, colors,
                                   cube_camera=camera_at(cfg, before[:5]) if check_cube else None,
                                   seg_model=seg_model)
    observed = read_pose(robot)
    stationary(before[:5], observed[:5], cfg)
    check_observation_frame(frame, centers, cfg, camera_at(cfg, observed[:5]), check_rim,
                            check_cube=check_cube, seg_model=seg_model)
    return centers, frame, observed


def capture_first_view(robot, cam, cfg, bounds, colors, *, check_rim=False, check_cube=False, seg_model=None):
    """从已就位的高位拍首帧；未配置固定观察位搜索时也能按缺边补拍。"""
    before = read_pose(robot)
    check_home(before, cfg["home_deg"], bounds)

    def capture(pose):
        return _capture_first_view(robot, cam, cfg, pose, check_rim, colors,
                                   check_cube=check_cube, seg_model=seg_model)

    try:
        return capture(before)
    except SceneNotFound as error:
        observed = read_pose(robot)
        stationary(before[:5], observed[:5], cfg)
        recovery_colors = ("pink", "orange", "blue") if check_cube else ("pink", "orange")
        if error.color not in recovery_colors:
            raise
        check_home(observed, cfg["home_deg"], bounds)
        with hold_on_motion_error(robot, bounds):
            start_position_control(robot, observed[:5], cfg, bounds=bounds)
            result = _retry_observation(robot, cfg, bounds, observed, [observed[:5]], error, capture,
                                        colors=recovery_colors, seg_model=seg_model)
            _release_gripper_only(robot)
            return result


def search_observation(robot, cam, cfg, bounds, hardware_bounds, *, check_rim=False, check_cube=False, seg_model=None):
    """先原地抬升，再依次检查四个高位。成功时返回双框中心、同帧图像和实测姿态。"""
    home = check_joint_pose(cfg["home_deg"], bounds, "第一观察位")
    offsets = cfg["stage1_task"]["observation_offsets_deg"]
    if len(offsets) != 3:
        raise ValueError("observation_offsets_deg 需要三个相对第一观察位的五轴偏移")
    views = [home] + [home + vector(offset, 5, "观察位偏移") for offset in offsets]
    if len(np.unique(views, axis=0)) != 4:
        raise ValueError("四个观察位必须不同")
    for i, (start, end) in enumerate(zip(views, views[1:]), 2):
        validate_path(cfg, start, end, label=f"前往观察位 {i}", bounds=bounds)

    pose, _ = motor_snapshot(robot)
    opening = float(pose[-1])
    current = pose[:5]
    lift, lift_bounds = plan_startup_lift(cfg, current, bounds, hardware_bounds)
    with hold_on_motion_error(robot, lift_bounds):
        start_position_control(robot, current, cfg, bounds=lift_bounds)
        move(robot, Step("启动抬升", lift, opening), cfg, False, bounds=lift_bounds, monitor_health=True)
        check_servo_health(robot)

    def capture(pose):
        return _capture_first_view(robot, cam, cfg, pose, check_rim, check_cube=check_cube, seg_model=seg_model)

    recovery_colors = ("pink", "orange", "blue") if check_cube else ("pink", "orange")
    attempts_used = 0
    visited = []
    last_error = None
    with hold_on_motion_error(robot, bounds):
        for index, view in enumerate(views, 1):
            if any(np.max(np.abs(view - tried)) < 1. for tried in visited):
                continue
            label = f"观察位 {index}/4"
            print(label, flush=True)
            if index != 1 or lift[0] != home[0]:
                move(robot, Step(label, view, opening), cfg, False, bounds=bounds, monitor_health=True)
            check_servo_health(robot)
            before = read_pose(robot)
            check_home(before, view, bounds)
            visited.append(view)
            try:
                result = capture(before)
                check_home(result[2], view, bounds)
            except SceneNotFound as error:
                observed = read_pose(robot)
                stationary(before[:5], observed[:5], cfg)
                print(f"{label} 未确认观测：{error}", flush=True)
                last_error = error
                if not check_cube and index < len(views):
                    continue
                count_before = len(visited)
                try:
                    result = _retry_observation(robot, cfg, bounds, observed, visited, error, capture,
                                                colors=recovery_colors, attempts_used=attempts_used, seg_model=seg_model)
                except SceneNotFound as miss:
                    last_error = miss
                    attempts_used += len(visited) - count_before
                    continue
            _release_gripper_only(robot)
            return result
        _release_gripper_only(robot)
    raise SceneNotFound(f"not found：未能稳定定位双框，{last_error}") from last_error


DEFAULT_WIDE_SECOND_VIEW_OFFSETS_DEG = (
    [28.0, 18.0, -14.0, -8.0, 0.0],
    [-28.0, 18.0, -14.0, -8.0, 0.0],
    [34.0, 24.0, -20.0, -12.0, 0.0],
    [-34.0, 24.0, -20.0, -12.0, 0.0],
    [22.0, 14.0, -10.0, -6.0, 0.0],
    [-22.0, 14.0, -10.0, -6.0, 0.0],
)


def choose_second_view_joints(cfg, first_q, bounds, *, target_uv=None, rim=None, wide_baseline=False):
    """按配置偏转量选择第二观察位；开启 wide_baseline 时优先寻找 20°–34° 大视差且全框入镜的安全位姿。"""
    q0 = vector(first_q, 5, "首帧实测角度")
    offset = float(cfg["stage1_task"]["second_view_pan_offset_deg"])
    if not np.isfinite(offset) or offset == 0.:
        raise ValueError("第二视角需要有限且非零的底座偏转角")

    candidate_deltas = [[offset, 0., 0., 0., 0.], [-offset, 0., 0., 0., 0.]]
    if wide_baseline and target_uv is not None:
        wide_list = cfg["stage1_task"].get("second_view_wide_offsets_deg") or DEFAULT_WIDE_SECOND_VIEW_OFFSETS_DEG
        candidate_deltas = [list(d) for d in wide_list] + candidate_deltas

    valid = []
    last_error = None
    for delta in candidate_deltas:
        cand = q0 + np.asarray(delta, dtype=float)
        try:
            validate_path(cfg, q0, cand, label="高位双视角", bounds=bounds)
        except ValueError as err:
            last_error = err
            continue
        valid.append(cand)
    if not valid:
        raise last_error
    if target_uv is None or (len(valid) == 1 and rim is None) or not (cfg.get("geometry") or {}).get("camera"):
        return valid[0]

    cam1 = camera_at(cfg, q0)
    R1 = cv2.Rodrigues(np.asarray(cam1["rvec"], float))[0]
    o1 = -R1.T @ np.asarray(cam1["t_mm"], float).reshape(3)
    task = cfg.get("stage1_task") or {}
    ref_z = float(cfg["geometry"]["table_z_mm"]) + float(task.get("cube_edge_mm", 40.0))
    try:
        ref_pt = pixel_to_base(target_uv, ref_z, cam1, cfg["image_size"])
    except ValueError:
        if rim is not None:
            raise
        return valid[0]

    ray1 = ref_pt - o1
    ray1 = ray1 / max(float(np.linalg.norm(ray1)), 1e-9)
    width, height = cfg["image_size"]
    points = ref_pt.reshape(1, 3) if rim is None else np.vstack((ref_pt, rim[:4]))
    best_cand, best_cost = None, float("inf")
    for cand in valid:
        cam2 = camera_at(cfg, cand)
        R = cv2.Rodrigues(np.asarray(cam2["rvec"], float))[0]
        t = np.asarray(cam2["t_mm"], float).reshape(3)
        if np.min(points @ R[2] + t[2]) <= 0:
            continue
        projected = cv2.projectPoints(
            points, cam2["rvec"], cam2["t_mm"],
            np.asarray(cam2["K"], float), np.asarray(cam2["dist"], float),
        )[0].reshape(-1, 2)
        rim_cost = 0.
        if rim is not None:
            inside = ((projected >= 1) & (projected < [width - 1, height - 1])).all(axis=1)
            # 优先选择更多外角可见的一侧。两角可见时仍允许实拍后核对边段。
            if not inside[0] or inside[1:].sum() < 2:
                continue
            rim_cost = width * (~inside[1:]).sum()
        uv2 = projected[0]
        outside = max(0.0, -float(uv2[0]), float(uv2[0]) - width, -float(uv2[1]), float(uv2[1]) - height)
        parallax_bonus = 0.0
        if wide_baseline:
            o2 = -R.T @ t
            ray2 = ref_pt - o2
            ray2 = ray2 / max(float(np.linalg.norm(ray2)), 1e-9)
            ray_angle = float(np.degrees(np.arccos(np.clip(float(ray1 @ ray2), -1.0, 1.0))))
            # 鼓励 20°–32° 大交会角（超过 35° 不再额外加分，避免透视过斜），同时确保 40 mm 蓝块整体远离画面边缘不裁切。
            margin_uv = min(float(uv2[0]), width - float(uv2[0]), float(uv2[1]), height - float(uv2[1]))
            if margin_uv < 110.0:
                rim_cost += 3000.0 + (110.0 - margin_uv) * 20.0
            parallax_bonus = -35.0 * min(ray_angle, 32.0)
        cost = rim_cost + outside * 100.0 + abs(float(uv2[0]) - width / 2.0) + parallax_bonus
        if cost < best_cost:
            best_cost = cost
            best_cand = cand
    if best_cand is None:
        raise SceneNotFound("第二观察位无法同时看到目标与足够的粉框顶沿", color="pink")
    return best_cand


def capture_second_view(robot, cam, cfg, first_q, bounds, *,
                        target_uv=None, rim=None, validate_pair=None, seg_model=None, wide_baseline=False):
    """拍摄第二帧并核验参考边段，缺边时补拍，最后恢复第一观察位。"""
    recording = current_recording.get()
    home = vector(cfg["home_deg"], 5, "高位观察姿态")
    check_home(first_q, home, bounds)
    current = read_pose(robot)
    stationary(first_q, current[:5], cfg)
    opening = float(current[5])
    checked_rim = rim is not None and len(rim) == 8

    def capture(before):
        try:
            _, frame = capture_scene(cfg, cam, colors=("pink", "blue"),
                                     cube_camera=camera_at(cfg, before[:5]), seg_model=seg_model)
        except SceneNotFound as miss:
            if recording is not None and miss.frame is not None:
                recording.frame("second-view-rejected", miss.frame, before[:5])
            raise
        after = read_pose(robot)[:5]
        stationary(before[:5], after, cfg)
        if recording is not None:
            recording.frame("second-view", frame, after)
        camera = camera_at(cfg, after)
        check_second_view_frame(frame, cfg, camera, rim if checked_rim else None, seg_model=seg_model)
        pair = frame, dict(camera, observed_joints_deg=after.tolist())
        if validate_pair is not None:
            validate_pair(pair)
        return pair

    with hold_on_motion_error(robot, bounds):
        start_position_control(robot, home, cfg, bounds=bounds)
        visited = [first_q]
        try:
            second = choose_second_view_joints(cfg, first_q, bounds, target_uv=target_uv, rim=rim,
                                               wide_baseline=wide_baseline)
            move(robot, Step("第二观察位", second, opening), cfg, False, bounds=bounds)
            check_servo_health(robot)
            visited.append(second)
            current = read_pose(robot)
            check_home(current, second, bounds)
            result = capture(current)
        except SceneNotFound as error:
            if error.color not in ("pink", "blue"):
                raise
            after = read_pose(robot)
            stationary(current[:5], after[:5], cfg)
            z = cfg["geometry"]["table_z_mm"] + cfg["stage1_task"].get("cube_edge_mm", 40.)
            target_xyz = (pixel_to_base(target_uv, z, camera_at(cfg, first_q), cfg["image_size"])
                          if target_uv is not None else None)
            result = _retry_observation(
                robot, cfg, bounds, after, visited, error, capture, colors=("pink", "blue"),
                targets=(rim[:4], []) if checked_rim else None, first_q=first_q, target_xyz=target_xyz, seg_model=seg_model,
            )
        move(robot, Step("恢复高位观察位", first_q, opening), cfg, False, bounds=bounds)
        stationary(first_q, read_pose(robot)[:5], cfg)
        check_servo_health(robot)
        _release_gripper_only(robot)
    return result


def execute(robot, steps, cfg, centers, reference, *, cam=None, feedback=True,
            observation_joints=None, bounds=None, measured_cube=None, pair_dir=None, source_frame=None, target_frame=None,
            seg_model=None):
    recording = current_recording.get()
    if feedback:
        checked_settings(cfg)
    if bounds is None:
        bounds = joint_bounds(cfg, read_joint_bounds(robot))
    observation_joints = vector(observation_joints, 5, "抓前观察位")
    check_home(observation_joints, steps[0].joints, bounds)
    actual = read_pose(robot)
    check_home(actual, steps[0].joints, bounds)
    stationary(observation_joints, actual[:5], cfg)
    motion_steps = steps[:-1] if feedback else steps
    previous = actual[:5]
    for step in motion_steps:
        target = checked_pose(np.r_[step.joints, step.opening], bounds, step.name)
        validate_path(cfg, previous, target[:5], label=step.name, bounds=bounds)
        previous = target[:5]
    if feedback:
        final = checked_pose(np.r_[steps[-1].joints, steps[-1].opening], bounds, steps[-1].name)
        validate_path(cfg, previous, observation_joints, label="恢复抓前观察位", bounds=bounds)
        validate_path(cfg, observation_joints, final[:5], label="返回起点", bounds=bounds)
    start_position_control(robot, steps[0].joints, cfg, bounds=bounds)
    with hold_on_motion_error(robot, bounds):
        was_holding = False
        corrected = {}
        # 闭环腕部任务最后先回抓前观察位；验收之后再走原计划的停靠段。
        stage1 = bool(cfg.get("stage1_task"))
        for step in motion_steps:
            _check_canceled(step.name)
            if step.waypoint in corrected:
                step = replace(step, joints=corrected[step.waypoint])
            print(step.name, flush=True)
            move(robot, step, cfg, was_holding, bounds=bounds)
            if stage1:
                _check_servo_health(robot)
            was_holding = step.holding
            # 第一阶段模式：到达粉色框上方悬停位时，拍近景图对蓝块做 3D 精修并更新后续下探/抬升路点。
            if feedback and stage1 and step.waypoint == "pick_hover" and "pick_work" not in corrected:
                before_q = read_pose(robot)[:5]
                _, hover_frame = stable_measurement(cfg, lambda f: [0.0], jitter=1, cam=cam)
                after_q = read_pose(robot)[:5]
                stationary(before_q, after_q, cfg)
                if recording is not None:
                    recording.frame("pick-hover", hover_frame, after_q)
                if pair_dir is not None:
                    if not cv2.imwrite(str(pair_dir / "hover.png"), hover_frame):
                        raise OSError(f"悬停原图保存失败 {pair_dir / 'hover.png'}")
                    (pair_dir / "hover_joints.json").write_text(
                        json.dumps(after_q.tolist()) + "\n", encoding="utf-8"
                    )
                refined = refine_stage1_pick(cfg, after_q, hover_frame, bounds=bounds, measured_cube=measured_cube,
                                             source_frame=source_frame, target_frame=target_frame, seg_model=seg_model)
                # 关键安全校验：精修后的下探与抬升路点必须重新通过桌面净空与限位检查，且不可偏离初值过大。
                max_corr = float((cfg.get("visual_feedback") or {}).get("max_correction_mm", 25.0))
                init_xy = None
                if measured_cube is not None:
                    init_xy = measured_cube["center_xy_mm"]
                elif centers and "blue" in centers:
                    init_xy = pixel_to_base(
                        centers["blue"], cfg["geometry"]["pick"]["plane_z_mm"],
                        cfg["geometry"]["camera"], cfg["image_size"],
                    )[:2]
                if init_xy is not None:
                    shift_mm = float(np.linalg.norm(np.asarray(refined["cube_3d"]["center_xy_mm"]) - init_xy))
                    if shift_mm > max_corr:
                        raise ValueError(f"悬停精修偏差过大（{shift_mm:.1f} mm > {max_corr:.1f} mm），已停止下探")
                validate_path(cfg, after_q, refined["pick_pre"], label="悬停精修→预抓取", bounds=bounds)
                validate_path(cfg, refined["pick_pre"], refined["pick_work"], label="精修预抓取→下探", bounds=bounds)
                validate_path(cfg, refined["pick_work"], refined["pick_lift"], label="精修抓取→抬升", bounds=bounds)
                place_hover = refined.get("place_hover", next((s.joints for s in motion_steps if s.waypoint == "place_hover"), None))
                if place_hover is not None:
                    validate_path(cfg, refined["pick_lift"], place_hover, label="精修抬升→搬运", bounds=bounds)
                for key in ("pick_pre", "pick_work", "pick_lift", "place_hover", "place_work"):
                    if key in refined:
                        corrected[key] = refined[key]
                print("悬停精修蓝块 3D 位姿:", refined["cube_3d"], flush=True)
            # 兼容旧版红框闭环微调逻辑。
            elif feedback and not stage1 and step.waypoint in ("pick_hover", "place_hover") and step.waypoint not in corrected:
                phase = step.waypoint.split("_")[0]
                color = "blue" if phase == "pick" else "red"
                hover, work = align(cfg, phase, centers[color], step.opening, step.holding,
                                    lambda adjustment: move(robot, adjustment, cfg, was_holding, bounds=bounds),
                                    joints=lambda: read_pose(robot)[:5], reference=reference, cam=cam, bounds=bounds)
                corrected[step.waypoint] = hover
                corrected[phase + "_work"] = work
        if feedback:
            # 抓前实际读数可与名义 home 有偏差。精确复现视角后验收，随后回停靠点。
            observe = replace(steps[-1], name="恢复抓前观察位", joints=observation_joints)
            move(robot, observe, cfg, False, bounds=bounds)
            stationary(observation_joints, read_pose(robot)[:5], cfg)
            if stage1:
                def capture_verdict(before):
                    _, post_frame = stable_measurement(cfg, lambda f: [0.0], jitter=1, cam=cam)
                    actual = read_pose(robot)[:5]
                    stationary(before[:5], actual, cfg)
                    if recording is not None:
                        recording.frame("post-place", post_frame, actual)
                    result = verify_stage1_transfer(post_frame, cfg, camera_at(cfg, actual), seg_model=seg_model)
                    if color := result.get("frame_edges_missing"):
                        raise SceneNotFound(result["reason"], color=color, frame=post_frame)
                    return result

                after = read_pose(robot)
                try:
                    verdict = capture_verdict(after)
                except SceneNotFound as error:
                    observed = read_pose(robot)
                    stationary(after[:5], observed[:5], cfg)
                    verdict = _retry_observation(robot, cfg, bounds, observed, [observation_joints],
                                                 error, capture_verdict, colors=("pink", "orange"),
                                                 return_to=observation_joints, seg_model=seg_model)
                    move(robot, observe, cfg, False, bounds=bounds, monitor_health=True)
                if not verdict["passed"]:
                    raise ValueError(f"放置未通过：{verdict}")
                print(f"放置通过：粉色框已清空，蓝块完整落入橙色框内（偏心 {verdict['placement_offset_mm']} mm）",
                      flush=True)
            else:
                g = cfg["geometry"]
                footprint = (camera_at(cfg, read_pose(robot)[:5]), g["pick"]["plane_z_mm"], g["place"]["plane_z_mm"])
                verify_live(cfg, reference, cam=cam, footprint=footprint,
                            check_view=lambda: stationary(observation_joints, read_pose(robot)[:5], cfg))
            move(robot, steps[-1], cfg, False, bounds=bounds)
    if stage1:
        # 第一阶段的高位观察位悬空无支撑：任务结束后 F1–F5 保持上电稳停，只给夹爪 F6 卸力并恢复力矩上限 500。
        _release_gripper_only(robot)
    else:
        # 旧版有支撑起点模式：最后一段 move 已连续确认返回有支撑的起点，此时才整体卸力。
        robot.bus.disable_torque(num_retry=5)
    if not feedback:
        print("开环动作已结束，放置结果未经视觉核验")
