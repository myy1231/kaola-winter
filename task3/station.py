"""工位参数与受保护的主从臂连接，复用项目已有的硬件检查。"""

import json
import sys
from contextlib import ExitStack, contextmanager
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
# 旧工位模块在 src 下，保持只读复用。
sys.path.insert(0, str(HERE.parent / "src"))
from kaola_arm.planning import MOTORS, vector

KEYS = tuple(f"{name}.pos" for name in MOTORS)


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def settings(path=None):
    path = path or (HERE / "local.json" if (HERE / "local.json").exists() else HERE / "settings.json")
    cfg = read_json(path)
    for key in ("safety_file", "gemini_file"):
        cfg[key] = (path.parent / cfg[key]).resolve(strict=True)
    cfg["station"] = read_json(cfg["safety_file"])
    cfg["gemini"] = read_json(cfg["gemini_file"])
    if cfg["gemini"]["session_id"] != "session-20261211-190139":
        raise ValueError("请核对 12 月 11 日的 Gemini 305 封板文件")
    if cfg["front_profile"] not in ([848, 530, 30], [1280, 800, 10]):
        raise ValueError("请选择 848×530@30 或 1280×800@10 的标定档位")
    if type(cfg["fps"]) is not int or not 1 <= cfg["fps"] <= min(15, cfg["front_profile"][2]):
        raise ValueError("录制帧率必须为正整数，且不能超过较慢相机帧率")
    if type(cfg["save_depth"]) is not bool:
        raise ValueError("save_depth 应为布尔值")
    for key in ("max_seconds", "max_age_ms", "max_skew_ms"):
        if type(cfg[key]) not in (float, int) or not 0 < cfg[key] < float("inf"):
            raise ValueError(f"{key} 应为有限正数")
    if np.any(vector(cfg["start_tolerance"], 6, "起始容差") <= 0):
        raise ValueError("起始容差应为正数")
    return cfg


def check_start(current, goal, cfg):
    delta = abs(vector(current, 6, "反馈") - vector(goal, 6, "目标"))
    if np.any(delta > cfg["start_tolerance"]):
        raise ValueError(f"起点不匹配，先对齐姿态再开始，各轴差值 {delta.round(2)}")


def check_ports(cfg, teleop, require_cap=True):
    robot = cfg["station"]
    if not robot["robot_id"] or not robot["port"] or (require_cap and cfg["max_relative_target"] is None):
        raise ValueError("请在 task3/local.json 核对工位及填写实测单步限幅 max_relative_target")
    if teleop:
        if not cfg["leader_port"] or not cfg["leader_id"]:
            raise ValueError("请在 task3/local.json 填写 leader_port 与原校准 leader_id")
        if Path(robot["port"]).resolve() == Path(cfg["leader_port"]).resolve():
            raise ValueError("主从臂串口不能相同")


@contextmanager
def arms(cfg, teleop):
    """只接受已有的校准，端口或 EEPROM 不符时不在采集流程中重标。"""
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    from kaola_arm.follower import hold_on_motion_error, read_joint_bounds
    from stage2_imitation.guardedfollower import GuardedFollower, GuardedFollowerConfig

    check_ports(cfg, teleop)
    robot = cfg["station"]
    follower = GuardedFollower(
        GuardedFollowerConfig(
            port=robot["port"],
            id=robot["robot_id"],
            use_degrees=True,
            safety_file=cfg["safety_file"],
            max_relative_target=cfg["max_relative_target"],
            disable_torque_on_disconnect=False,
        )
    )
    leader = None
    if teleop:
        leader = SO101Leader(
            SO101LeaderConfig(
                port=cfg["leader_port"],
                id=cfg["leader_id"],
                use_degrees=True,
            )
        )
    for arm in (follower, leader):
        if arm is not None and not arm.calibration:
            raise ValueError(f"缺少校准 {arm.calibration_fpath}")
    try:
        if leader:
            leader.bus.connect()
            read_joint_bounds(leader)
            leader.configure()
        follower.connect(calibrate=False)
        with hold_on_motion_error(follower, follower.bounds):
            yield follower, leader
    finally:
        try:
            if follower.bus.is_connected:
                follower.disconnect()
                print("从臂保留力矩。请支撑从臂和物块后接管。")
        finally:
            if leader and leader.bus.is_connected:
                leader.bus.disconnect(disable_torque=False)


def read_state(follower):
    from kaola_arm.follower import checked_pose, motor_snapshot

    actual, _ = motor_snapshot(follower)
    return checked_pose(actual, follower.bounds, "从臂状态")


def read_leader(leader):
    cmd = leader.get_action()
    return vector([cmd[k] for k in KEYS], 6, "主臂动作")


def send(follower, target):
    command = dict(zip(KEYS, vector(target, 6, "动作").tolist(), strict=True))
    actual = follower.send_action(command)
    return [actual[k] for k in KEYS]


def hold(follower):
    """停止跟随时保持当前五轴位置，保持原夹爪指令。串口异常由外层保护处理。"""
    from kaola_arm.follower import motor_snapshot

    _, ticks = motor_snapshot(follower)
    follower.bus.sync_write("Goal_Position", {j: ticks[j] for j in MOTORS[:-1]}, normalize=False, num_retry=3)


def read_only_arms(cfg):
    return calibrated_buses(cfg)


@contextmanager
def calibrated_buses(cfg):
    """只连总线。包括连接中途失败在内，始终按原力矩状态断开。"""
    from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    from kaola_arm.follower import read_joint_bounds

    check_ports(cfg, teleop=True, require_cap=False)
    robot = cfg["station"]
    leader = SO101Leader(SO101LeaderConfig(port=cfg["leader_port"], id=cfg["leader_id"], use_degrees=True))
    follower = SO101Follower(
        SO101FollowerConfig(
            port=robot["port"], id=robot["robot_id"], use_degrees=True, disable_torque_on_disconnect=False
        )
    )

    def close(bus):
        if bus.is_connected:
            bus.disconnect(disable_torque=False)

    with ExitStack() as stack:
        result = {}
        for name, arm in (("leader", leader), ("follower", follower)):
            if not arm.calibration:
                raise ValueError(f"缺少校准 {arm.calibration_fpath}")
            stack.callback(close, arm.bus)
            arm.bus.connect()
            result[name] = (arm, read_joint_bounds(arm))
        yield result


def verify_arms(cfg):
    from kaola_arm.follower import motor_snapshot

    with read_only_arms(cfg) as pair:
        return {
            name: {
                "id": arm.id,
                "port": arm.config.port,
                "pose": motor_snapshot(arm)[0].tolist(),
                "hardware_bounds_deg": bounds.tolist(),
            }
            for name, (arm, bounds) in pair.items()
        }
