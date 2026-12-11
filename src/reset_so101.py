"""SO-101 从臂安全归位与断电卸力脚本（reset-so101 入口）。

默认流程：
1. 读取当前六轴姿态、力矩使能状态与舵机健康状态；
2. 若机械臂已全部卸力，提示可直接安全断电（可用 --force 强制归位）；
3. 若机械臂处于较低工作位，先抬升至安全过渡姿态，再低速平滑折叠至初始停靠位 park_deg；
4. 逐级降低 F1–F5 力矩上限让机械臂轻落至机械限位/桌面，随后彻底关闭六轴力矩（Torque_Enable=0）并回读确认。
"""

import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np

from kaola_arm.follower import (
    _check_raw_limits,
    check_servo_health,
    checked_pose,
    configure_position_control,
    motor_snapshot,
    plan_startup_lift,
    quantized_goal,
    read_joint_bounds,
    session,
)
from kaola_arm.geometry import check_joint_pose, forward, joint_bounds, load_camera, model_mapping, park_bounds, validate_path
from kaola_arm.motion import plan_interpolation_fractions
from kaola_arm.planning import JOINTS, MOTORS, vector

ROOT = Path(__file__).resolve().parents[1]

DEFAULT_PARK_DEG = (-6.5, -104.0, 92.0, 82.0, -90.46)
DEFAULT_PARK_GRIPPER = 5.0

PARK_STEP_DEG = 0.65         # 30 Hz Minimum-Jerk 下峰值 19.5°/s，起停加速度为 0 更柔和
PARK_GRIP_STEP = 1.8
PARK_CONTROL_HZ = 30.0
PARK_ACCEL = 25
PARK_TRACKING_ERR_DEG = 10.0
PARK_RELATIVE_DEG = 9.0
SOFT_TORQUE_STEPS = (400, 200, 100, 50)
GRIPPER_PARK_TORQUE = 220


def park_target(cfg):
    """读取配置中的初始停靠位（park_deg / park_gripper），缺省使用经 MuJoCo 核验的安全折叠位。"""
    joints = vector(cfg.get("park_deg", DEFAULT_PARK_DEG), len(JOINTS), "park_deg")
    gripper = float(cfg.get("park_gripper", DEFAULT_PARK_GRIPPER))
    if not 0.0 <= gripper <= 100.0:
        raise ValueError(f"park_gripper={gripper} 必须在 0 到 100 之间")
    return joints, gripper


def _tcp_z_mm(cfg, joints_deg):
    g = cfg["geometry"]
    sign, zero = model_mapping(g)
    tcp = vector(g["tcp_offset_mm"], 3, "tcp_offset_mm")
    pose = forward(np.asarray(joints_deg, dtype=float) * sign + zero, tcp)
    return float(pose[2, 3])


def build_park_waypoints(cfg, current_pose, target_joints, target_gripper, bounds):
    """生成从当前姿态到初始停靠位的多段安全路点。

    若当前姿态较低或前伸明显，先经安全高位过渡再折叠，避免横扫桌面或碰倒方框。
    """
    cur_q = check_joint_pose(current_pose[:5], bounds, "当前关节姿态")
    cur_g = float(np.clip(current_pose[5], 0.0, 100.0))
    tgt_q = check_joint_pose(target_joints, bounds, "初始停靠位")

    waypoints = []
    cur_z = _tcp_z_mm(cfg, cur_q)
    # 只要当前末端较低（< 100 mm）或肩关节前倾较多（> -45°），先抬起到安全过渡姿态再折臂。
    needs_lift = (cur_z < 100.0 or cur_q[1] > -45.0) and float(np.max(np.abs(cur_q - tgt_q))) > 8.0
    if needs_lift:
        home_q = vector(cfg.get("home_deg", [-6.5, -53.62, 31.47, 85.84, -90.46]), len(JOINTS), "home_deg")
        transit_q = np.clip(home_q, bounds[0], bounds[1])
        # 优先在当前底座朝向下抬升肩/肘，避免低位水平扫动；若底座偏转较大则先抬起再转正。
        lift_q = np.array([cur_q[0], transit_q[1], transit_q[2], transit_q[3], transit_q[4]], dtype=float)
        lift_q = np.clip(lift_q, bounds[0], bounds[1])
        if float(np.max(np.abs(lift_q - cur_q))) > 3.0:
            waypoints.append(("安全抬升脱离桌面", lift_q, cur_g))
        if float(np.max(np.abs(transit_q - lift_q))) > 3.0:
            waypoints.append(("回到高位过渡姿态", transit_q, cur_g))

    waypoints.append(("缓慢折叠至初始停靠位", tgt_q, target_gripper))

    # 全路径离线校验：硬件限位 + 桌面净空（含连杆、夹爪与腕部相机）。
    prev = cur_q
    for name, q, _ in waypoints:
        validate_path(cfg, prev, q, label=name, bounds=bounds)
        prev = q
    return waypoints


def _check_health(robot, *, check_load=True):
    check_servo_health(robot, check_load=check_load)


def _read_torque_flags(robot):
    return {m: int(robot.bus.read("Torque_Enable", m, normalize=False)) for m in MOTORS}


def _report_startup_check(cfg, current, hardware_bounds):
    if "observation_offsets_deg" not in (cfg.get("stage1_task") or {}):
        return
    try:
        plan_startup_lift(cfg, current[:5], joint_bounds(cfg, hardware_bounds), hardware_bounds)
    except ValueError as error:
        print(f"卸力后的姿态无法直接启动抓放：{error}", file=sys.stderr)


def _prepare_for_motion(robot, bounds, torque_flags):
    """保持已上电关节不掉臂；若关节尚未上电，则在当前位平滑配置并上电。"""
    bus = robot.bus
    current, ticks = motor_snapshot(robot)
    checked_pose(current, bounds, "当前关节姿态")
    _check_health(robot, check_load=False)

    modes = {m: int(bus.read("Operating_Mode", m, normalize=False)) for m in JOINTS}
    arm_ready = all(modes[m] == 0 and torque_flags[m] == 1 for m in JOINTS)
    if not arm_ready:
        if any(torque_flags[m] == 1 for m in JOINTS):
            raise RuntimeError("机械臂处于部分上电或非位置模式状态，禁止自动全轴卸力重配，请先托住机械臂再处理")
        configure_position_control(robot, lambda pose: checked_pose(pose, bounds, "当前关节姿态"))
    for m in JOINTS:
        bus.write("Acceleration", m, PARK_ACCEL)
        bus.write("Goal_Position", m, ticks[m], normalize=False, num_retry=3)

    bus.write("Torque_Limit", "gripper", GRIPPER_PARK_TORQUE)
    bus.write("Acceleration", "gripper", PARK_ACCEL)
    bus.write("Goal_Position", "gripper", ticks["gripper"], normalize=False, num_retry=3)
    bus.write("Torque_Enable", "gripper", 1)


def _move_smooth(robot, name, target_joints, target_gripper, cfg, bounds):
    """以 30 Hz Minimum-Jerk S 曲线平滑插值并实时监控跟随误差、限位与舵机健康。"""
    start = checked_pose(motor_snapshot(robot)[0], bounds, "当前关节反馈")
    target = checked_pose(np.r_[target_joints, target_gripper], bounds, name)
    validate_path(cfg, start[:5], target[:5], label=name, bounds=bounds)

    fractions = plan_interpolation_fractions(
        start,
        target,
        joint_step_deg=PARK_STEP_DEG,
        gripper_step=PARK_GRIP_STEP,
        profile="minimum_jerk",
    )
    dt = 1.0 / PARK_CONTROL_HZ
    health_stride = max(1, round(PARK_CONTROL_HZ * 0.5))
    previous = start
    next_tick = time.monotonic()

    for tick, frac in enumerate(fractions, 1):
        command = start + (target - start) * float(frac)
        actual, _ = motor_snapshot(robot)
        actual = checked_pose(actual, bounds, "当前关节反馈")
        if float(np.max(np.abs(previous[:5] - actual[:5]))) > PARK_TRACKING_ERR_DEG:
            raise RuntimeError(f"{name} 关节跟随误差超过 {PARK_TRACKING_ERR_DEG:g}°，已保护停机")
        if float(np.max(np.abs(command[:5] - actual[:5]))) > PARK_RELATIVE_DEG:
            raise RuntimeError(f"{name} 单步目标跨度超过 {PARK_RELATIVE_DEG:g}°")

        rel_bounds = (
            np.maximum(bounds[0], actual[:5] - PARK_RELATIVE_DEG),
            np.minimum(bounds[1], actual[:5] + PARK_RELATIVE_DEG),
        )
        sent, raw_ticks = quantized_goal(robot, command, rel_bounds)
        validate_path(cfg, actual[:5], sent[:5], label=name, bounds=bounds)
        robot.bus.sync_write("Goal_Position", raw_ticks, normalize=False)
        previous = sent
        if tick % health_stride == 0:
            _check_health(robot, check_load=True)
        next_tick += dt
        now = time.monotonic()
        sleep_s = next_tick - now
        if sleep_s > 0.0:
            time.sleep(sleep_s)
        else:
            next_tick = now

    # 等待稳态停稳（最多 2.5 秒）
    deadline = time.monotonic() + 2.5
    settled = 0
    last_actual = None
    while time.monotonic() < deadline:
        actual = checked_pose(motor_snapshot(robot)[0], bounds, "当前关节反馈")
        near_target = float(np.max(np.abs(actual[:5] - target[:5]))) <= 3.0
        still = last_actual is not None and float(np.max(np.abs(actual[:5] - last_actual[:5]))) <= 0.3
        if near_target and still:
            settled += 1
        else:
            settled = 0
        last_actual = actual
        if settled >= 4:
            return
        time.sleep(dt)

    final_actual = last_actual if last_actual is not None else checked_pose(motor_snapshot(robot)[0], bounds, "当前关节反馈")
    max_err = float(np.max(np.abs(final_actual[:5] - target[:5])))
    raise RuntimeError(f"{name} 超时未停稳（最大偏差 {max_err:.2f}°，容差 3.0°），已停止卸力")


def _soft_disable_torque(robot):
    """逐级降低力矩上限，让机械臂轻靠至机械限位后再彻底关闭全部力矩。"""
    bus = robot.bus
    # 先释放夹爪力矩
    bus.write("Torque_Enable", "gripper", 0, num_retry=3)
    bus.write("Torque_Limit", "gripper", 500, num_retry=3)

    # 逐级降低 F1–F5 力矩，避免瞬间断力造成磕碰
    for limit in SOFT_TORQUE_STEPS:
        for m in JOINTS:
            bus.write("Torque_Limit", m, limit, num_retry=3)
        time.sleep(0.15)

    # 彻底关闭全部六轴力矩
    bus.disable_torque(num_retry=5)

    # 恢复默认 SRAM Torque_Limit（在 Torque_Enable=0 时写入不会重新上力矩），避免影响后续任务
    for m in JOINTS:
        bus.write("Torque_Limit", m, 1000, num_retry=3)
    bus.write("Torque_Limit", "gripper", 500, num_retry=3)

    # 回读确认全部六轴均已卸力
    flags = _read_torque_flags(robot)
    still_on = [m for m, enabled in flags.items() if enabled != 0]
    if still_on:
        raise RuntimeError(f"以下电机未能确认卸力：{still_on}，请扶住机械臂后再断电")


def _hold_in_place_on_error(robot, bounds):
    """异常或 Ctrl+C 中断时保持当前位置，严禁悬空卸力。"""
    try:
        actual, ticks = motor_snapshot(robot, check_raw=False)
        check_joint_pose(actual[:5], bounds, "中断后的关节反馈")
        joint_ticks = {m: ticks[m] for m in JOINTS}
        _check_raw_limits(robot.bus, joint_ticks)
        robot.bus.sync_write("Goal_Position", joint_ticks, normalize=False, num_retry=3)
        print("动作中断，已保持五轴当前位置（未卸力）。请用手托住机械臂后再处理或断电。", file=sys.stderr)
    except Exception as exc:
        print(f"中断保持失败，请立即用手托住机械臂：{exc}", file=sys.stderr)


def save_current_as_park(cfg_path, cfg):
    """将当前实机姿态写入 config/local.json 的 park_deg / park_gripper。"""
    with session(cfg) as robot:
        hw_bounds = read_joint_bounds(robot)
        bounds = park_bounds(hw_bounds)
        pose, _ = motor_snapshot(robot)
        checked_pose(pose, bounds, "当前姿态")
        park_q = [round(float(x), 2) for x in pose[:5]]
        park_g = round(float(pose[5]), 2)
    cfg["park_deg"] = park_q
    cfg["park_gripper"] = park_g
    cfg_path.write_text(json.dumps(cfg, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    print(f"已保存当前姿态为初始停靠位（写入 {cfg_path}）：")
    print(f"  park_deg     = {park_q}")
    print(f"  park_gripper = {park_g}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "local.json", help="工位配置文件路径")
    parser.add_argument("--dry-run", action="store_true", help="只读取当前状态并校验归位路径，不驱动机械臂")
    parser.add_argument("--force", action="store_true", help="即使当前已卸力，也重新上电并执行归位流程")
    parser.add_argument("--save", action="store_true", help="将机械臂当前姿态保存为默认初始停靠位（park_deg）")
    args = parser.parse_args()

    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        load_camera(cfg, args.config)

        if args.save:
            save_current_as_park(args.config, cfg)
            return

        target_joints, target_gripper = park_target(cfg)

        with session(cfg) as robot:
            hw_bounds = read_joint_bounds(robot)
            bounds = park_bounds(hw_bounds)
            current, _ = motor_snapshot(robot)
            torque_flags = _read_torque_flags(robot)

            print("当前关节角 (°):", [round(float(x), 2) for x in current[:5]],
                  "夹爪:", round(float(current[5]), 2))
            print("当前力矩状态  :", torque_flags)
            print("目标停靠位 (°):", [round(float(x), 2) for x in target_joints],
                  "夹爪:", round(target_gripper, 2))

            arm_torqued = any(torque_flags[m] == 1 for m in JOINTS)
            if not args.dry_run and not args.force and not arm_torqued:
                if torque_flags["gripper"] == 1:
                    robot.bus.write("Torque_Enable", "gripper", 0, num_retry=3)
                    current, _ = motor_snapshot(robot)
                print("机械臂五轴已处于卸力状态（Torque_Enable=0），无需通电动作，可直接安全断电。")
                _report_startup_check(cfg, current, hw_bounds)
                return

            waypoints = build_park_waypoints(cfg, current, target_joints, target_gripper, bounds)
            for idx, (name, q, g) in enumerate(waypoints, 1):
                print(f"  阶段 {idx}: {name} -> {[round(float(x), 2) for x in q]}  夹爪={g:.1f}  (TCP_Z={_tcp_z_mm(cfg, q):.1f} mm)")

            if args.dry_run:
                print("dry-run 校验通过：路径无碰撞风险且满足 EEPROM 限位（未驱动机械臂）。")
                return

            try:
                _prepare_for_motion(robot, bounds, torque_flags)
                for name, q, g in waypoints:
                    print(f"执行：{name} ...", flush=True)
                    _move_smooth(robot, name, q, g, cfg, bounds)
                print("已到达初始停靠位，正在逐级降力矩并卸力 ...", flush=True)
                time.sleep(0.4)
                _soft_disable_torque(robot)
            except (Exception, KeyboardInterrupt):
                _hold_in_place_on_error(robot, bounds)
                raise

            final_pose, _ = motor_snapshot(robot, check_raw=False)
            print("最终姿态 (°):", [round(float(x), 2) for x in final_pose[:5]],
                  "夹爪:", round(float(final_pose[5]), 2))
            print("安全归位完成：六轴已全部卸力（Torque_Enable=0），现在可以安全断开机械臂电源。")
            _report_startup_check(cfg, final_pose, hw_bounds)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError) as error:
        parser.exit(1, f"归位停止：{error}\n")


if __name__ == "__main__":
    main()
