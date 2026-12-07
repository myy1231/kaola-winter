"""用 LeRobot 的配置工厂和模拟总线验证第二阶段动作入口。"""

import argparse
import json
from pathlib import Path
from shutil import copyfile
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

import draccus
from lerobot.motors import MotorCalibration
from lerobot.robots import make_robot_from_config
from lerobot.robots.so_follower import SO101Follower
from lerobot.scripts.lerobot_replay import ReplayConfig

from kaola_arm.geometry import joint_bounds
from kaola_arm.planning import JOINTS, MOTORS
from stage2_imitation.guardedfollower import ACTION_KEYS, GuardedFollower
from stage2_imitation.run import build_command

ROOT = Path(__file__).resolve().parents[2]


class GuardedFollowerTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        demo = json.loads((ROOT / "tests/data/geometry_demo.json").read_text(encoding="utf-8"))
        demo["simulation_only"] = False
        (folder / "safety.json").write_text(json.dumps(demo), encoding="utf-8")
        copyfile(ROOT / "tests/data/synthetic_wrist.json", folder / "synthetic_wrist.json")
        meta = folder / "demos" / "meta"
        meta.mkdir(parents=True)
        (meta / "info.json").write_text('{"total_episodes": 1}', encoding="utf-8")
        cfg = {"follower_port": "/dev/demo", "follower_id": "test", "safety_config": "safety.json",
               "max_relative_target": {**dict.fromkeys(JOINTS, 2.0), "gripper": 10.0}}
        command = build_command(argparse.Namespace(action="replay", episode=0), cfg, folder, config_dir=folder)
        args = [arg for arg in command[1:] if not arg.startswith("--robot.discover_packages_path=")]
        args.append(f"--robot.calibration_dir={folder}")
        self.robot = make_robot_from_config(draccus.parse(ReplayConfig, args=args).robot)
        bus = self.robot.bus
        bus.calibration = {
            name: MotorCalibration(motor.id, 0, 0, 0, 1000 if name == "gripper" else 4000)
            for name, motor in bus.motors.items()
        }
        self.robot.bus = Mock(is_connected=True, motors=bus.motors, calibration=bus.calibration)
        self.robot.bus._normalize.side_effect = bus._normalize
        self.robot.bus._unnormalize.side_effect = bus._unnormalize
        self.robot.bus.sync_read.return_value = dict(zip(MOTORS, [2000, 2000, 2000, 2000, 2000, 500], strict=True))
        self.robot.bounds = joint_bounds(demo)

    def test_real_factory_and_relative_cap(self):
        self.assertIsInstance(self.robot, GuardedFollower)
        self.assertEqual(self.robot.name, SO101Follower.name)
        action = dict(zip(ACTION_KEYS, [4, 0, 0, 0, 0, 70], strict=True))
        sent = self.robot.send_action(action)
        self.assertAlmostEqual(sent["shoulder_pan.pos"], 22 * 360 / 4095)
        self.assertEqual(sent["gripper.pos"], 60)
        self.robot.bus.sync_write.assert_called_once_with(
            "Goal_Position", dict(zip(MOTORS, [2022, 2000, 2000, 2000, 2000, 600], strict=True)), normalize=False)

    def test_absolute_limit_rejects_before_relative_cap(self):
        action = dict(zip(ACTION_KEYS, [0, 0, 0, 0, 160, 70], strict=True))
        self.robot.config.disable_torque_on_disconnect = True
        with self.assertRaisesRegex(ValueError, "wrist_roll.*限位"):
            self.robot.send_action(action)
        self.assertFalse(self.robot.config.disable_torque_on_disconnect)
        self.robot.bus.sync_write.assert_called_once_with(
            "Goal_Position", dict.fromkeys(JOINTS, 2000), normalize=False, num_retry=3)

    @patch("stage2_imitation.guardedfollower.configure_position_control")
    @patch("stage2_imitation.guardedfollower.read_joint_bounds", side_effect=ValueError("EEPROM 不匹配"))
    def test_calibration_mismatch_stops_before_motor_setup(self, read, configure):
        self.robot.bounds = None
        self.robot.bus.is_connected = False
        self.robot.bus.connect.side_effect = lambda: setattr(self.robot.bus, "is_connected", True)
        with self.assertRaisesRegex(ValueError, "EEPROM"):
            self.robot.connect()
        read.assert_called_once_with(self.robot)
        configure.assert_not_called()
        self.robot.bus.disconnect.assert_called_once_with(disable_torque=False)
