"""离线模拟同一串口的两个别名，测试不打开设备。"""
from pathlib import Path
from tempfile import TemporaryDirectory
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from ..core.servo_bus import SO101ServoBus


@unittest.skipUnless(sys.platform == "linux", "WSL/Linux flock")
class SerialExclusionTests(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        root = Path(temp.name)
        self.enterContext(patch.object(Path, "home", return_value=root))
        port = root / "ttyACM0"
        port.touch()
        alias = root / "by-id"
        alias.symlink_to(port)
        self.first, self.second = [
            SO101ServoBus({"port": str(device), "robot_id": "test"}, Mock()) for device in (port, alias)
        ]
        self.robots = []

        def fake_follower(_):
            robot = Mock(calibration=True)
            self.robots.append(robot)
            return robot

        stub = SimpleNamespace(SO101Follower=fake_follower, SO101FollowerConfig=Mock())
        self.enterContext(patch.dict("sys.modules", {"lerobot.robots.so_follower": stub}))
        self.enterContext(patch.object(SO101ServoBus, "read_joint_bounds"))
        self.addCleanup(self.first.disconnect)
        self.addCleanup(self.second.disconnect)

    def test_alias_busy_before_bus_open_then_release(self):
        self.first.connect()
        with self.assertRaisesRegex(RuntimeError, "busy"):
            self.second.connect()
        for robot in self.robots[1:]:
            robot.bus.connect.assert_not_called()
        self.first.disconnect()
        self.second.connect()
        self.robots[-1].bus.connect.assert_called_once()

    def test_failed_setup_releases_lock(self):
        with patch.object(self.first, "read_joint_bounds", side_effect=ValueError("invalid")):
            with self.assertRaisesRegex(ValueError, "invalid"):
                self.first.connect()
        self.second.connect()
        self.robots[-1].bus.connect.assert_called_once()
