"""将项目工位限位接到 LeRobot 的示教、回放和 ACT 发送入口。"""

from dataclasses import dataclass
import json
import logging
import math
from pathlib import Path

import numpy as np
from lerobot.robots import RobotConfig
from lerobot.robots.so_follower import SO101Follower, SO101FollowerConfig
from lerobot.robots.utils import ensure_safe_goal_position

from kaola_arm.follower import checked_pose, configure_position_control, motor_snapshot, quantized_goal, read_joint_bounds
from kaola_arm.geometry import joint_bounds, load_camera, validate_path
from kaola_arm.planning import JOINTS, MOTORS

logger = logging.getLogger(__name__)
ACTION_KEYS = tuple(f"{motor}.pos" for motor in MOTORS)


@RobotConfig.register_subclass("kaola_so101_follower")
@dataclass(kw_only=True)
class GuardedFollowerConfig(SO101FollowerConfig):
    safety_file: Path
    disable_torque_on_disconnect: bool = False


class GuardedFollower(SO101Follower):
    # 沿用上游从臂名称，继续使用同一校准目录和已有数据集的 robot_type。
    config_class = GuardedFollowerConfig

    def __init__(self, config):
        if not config.use_degrees:
            raise ValueError("第二阶段需要角度模式和每步幅值限制")
        relative = config.max_relative_target
        if isinstance(relative, dict) and set(relative) != set(MOTORS):
            raise ValueError("max_relative_target 对象应包含五个关节和 gripper")
        values = relative.values() if isinstance(relative, dict) else [relative]
        if any(type(value) not in (int, float) or not math.isfinite(value) or value <= 0 for value in values):
            raise ValueError("max_relative_target 需要填写有限正数")
        if type(relative) is int:
            config.max_relative_target = float(relative)
        self.relative_cap = (np.array([relative[motor] for motor in MOTORS], dtype=float)
                             if isinstance(relative, dict) else np.full(len(MOTORS), relative))
        self.safety = json.loads(config.safety_file.read_text(encoding="utf-8"))
        if self.safety.get("simulation_only"):
            raise ValueError("第二阶段真机入口需要现场工位配置")
        joint_bounds(self.safety)
        if self.safety["geometry"].get("camera_file"):
            load_camera(self.safety, config.safety_file)
        self.bounds = None
        super().__init__(config)

    def _check_pose(self, pose):
        checked_pose(pose, self.bounds, "实测姿态")
        validate_path(self.safety, pose[:5], pose[:5], label="实测姿态", bounds=self.bounds)

    def connect(self, calibrate=True):
        if self.bus.is_connected:
            raise RuntimeError("从臂已连接")
        try:
            self.bus.connect()
            self.bounds = joint_bounds(self.safety, read_joint_bounds(self))
            for camera in self.cameras.values():
                camera.connect()
            configure_position_control(self, self._check_pose)
        except (Exception, KeyboardInterrupt):
            if self.bus.is_connected:
                self.bus.disconnect(disable_torque=False)
            for camera in self.cameras.values():
                if camera.is_connected:
                    camera.disconnect()
            raise

    def send_action(self, action):
        if self.bounds is None or not self.is_connected:
            raise RuntimeError("从臂尚未通过工位与电机限位检查")
        try:
            actual, _ = motor_snapshot(self)
            checked_pose(actual, self.bounds, "关节反馈")
            if set(action) != set(ACTION_KEYS):
                raise ValueError("动作必须包含五个关节和夹爪")
            requested = checked_pose([action[key] for key in ACTION_KEYS], self.bounds, "请求动作")
            pairs = dict(zip(MOTORS, zip(requested, actual, strict=True), strict=True))
            goals = ensure_safe_goal_position(pairs, self.config.max_relative_target)
            lower, upper = self.bounds
            bounds = (np.maximum(lower, (actual - self.relative_cap)[:5]),
                      np.minimum(upper, (actual + self.relative_cap)[:5]))
            opening_bounds = (max(0, actual[-1] - self.relative_cap[-1]),
                              min(100, actual[-1] + self.relative_cap[-1]))
            realized, raw = quantized_goal(self, [goals[motor] for motor in MOTORS], bounds,
                                           opening_bounds=opening_bounds)
            validate_path(self.safety, actual[:5], realized[:5],
                          label="第二阶段动作", bounds=self.bounds)
            self.bus.sync_write("Goal_Position", raw, normalize=False)
        except (Exception, KeyboardInterrupt):
            # LeRobot 会在异常后断开串口。保留力矩，防止悬空时随断开卸力。
            self.config.disable_torque_on_disconnect = False
            try:
                actual, actual_ticks = motor_snapshot(self, check_raw=False)
                checked_pose(actual, self.bounds, "中断后的关节反馈")
                hold = {joint: actual_ticks[joint] for joint in JOINTS}
                self.bus.sync_write("Goal_Position", hold, normalize=False, num_retry=3)
            except Exception:
                logger.exception("保持命令失败，请立即支撑从臂并接管")
            else:
                logger.warning("第二阶段动作中断，已请求关节保持，请支撑从臂后接管")
            raise
        return dict(zip(ACTION_KEYS, map(float, realized), strict=True))
