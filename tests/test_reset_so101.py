"""SO-101 安全归位脚本（reset_so101）的离线模拟安全保护测试。"""

from contextlib import contextmanager, redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import MagicMock, patch

import numpy as np

from kaola_arm.planning import JOINTS, MOTORS
import reset_so101

ROOT = Path(__file__).resolve().parents[1]


def _make_mock_robot(cfg, pose, *, torque_flags, modes):
    robot = MagicMock()
    bus = robot.bus
    hw_low = np.array([-180.0, -180.0, -180.0, -180.0, -180.0])
    hw_high = np.array([180.0, 180.0, 180.0, 180.0, 180.0])

    def read_reg(register, motor, normalize=False):
        if register == "Torque_Enable":
            return torque_flags[motor]
        if register == "Operating_Mode":
            return modes[motor]
        return 0

    bus.read.side_effect = read_reg
    return robot, np.vstack((hw_low, hw_high))


class ResetSafetyTests(unittest.TestCase):
    def setUp(self):
        self.cfg_path = ROOT / "config/local.json"
        self.cfg = json.loads(self.cfg_path.read_text(encoding="utf-8"))
        self.park_q = np.array(self.cfg.get("park_deg", reset_so101.DEFAULT_PARK_DEG), dtype=float)
        self.park_g = float(self.cfg.get("park_gripper", reset_so101.DEFAULT_PARK_GRIPPER))

    def _run_main(self, robot, hw_bounds, pose_fn, extra_args=()):
        @contextmanager
        def fake_session(_cfg):
            yield robot

        def fake_snapshot(_robot, *, check_raw=True):
            pose = np.asarray(pose_fn(), dtype=float)
            ticks = {m: 2048 for m in MOTORS}
            return pose, ticks

        def fake_quantized(_robot, command, _bounds):
            pose = np.asarray(command, dtype=float)
            return pose, {m: 2048 for m in MOTORS}

        clock = {"t": 0.0}

        def fake_monotonic():
            clock["t"] += 0.3
            return clock["t"]

        with (
            patch.object(reset_so101, "session", fake_session),
            patch.object(reset_so101, "read_joint_bounds", return_value=hw_bounds),
            patch.object(reset_so101, "motor_snapshot", side_effect=fake_snapshot),
            patch.object(reset_so101, "quantized_goal", side_effect=fake_quantized),
            patch.object(reset_so101, "check_servo_health"),
            patch.object(reset_so101, "configure_position_control") as mock_config,
            patch.object(reset_so101, "_soft_disable_torque") as mock_soft_off,
            patch.object(reset_so101, "_hold_in_place_on_error", wraps=reset_so101._hold_in_place_on_error) as mock_hold,
            patch.object(reset_so101.time, "sleep"),
            patch.object(reset_so101.time, "monotonic", side_effect=fake_monotonic),
            patch.object(sys, "argv", ["reset_so101.py", "--config", str(self.cfg_path), *extra_args]),
            redirect_stdout(StringIO()),
            redirect_stderr(StringIO()),
        ):
            try:
                reset_so101.main()
                exit_code = 0
            except SystemExit as exc:
                exit_code = exc.code
        return exit_code, mock_config, mock_soft_off, mock_hold

    def test_stalled_park_timeout_holds_torque_and_never_disables(self):
        stalled_pose = np.r_[self.park_q + np.array([0.0, 5.0, 0.0, 0.0, 0.0]), self.park_g]
        torque_flags = {m: 1 for m in MOTORS}
        modes = {m: 0 for m in MOTORS}
        robot, hw_bounds = _make_mock_robot(self.cfg, stalled_pose, torque_flags=torque_flags, modes=modes)

        exit_code, _, mock_soft_off, mock_hold = self._run_main(
            robot, hw_bounds, lambda: stalled_pose,
        )

        self.assertEqual(exit_code, 1)
        mock_hold.assert_called_once()
        mock_soft_off.assert_not_called()
        robot.bus.disable_torque.assert_not_called()

    def test_mixed_torque_or_bad_mode_aborts_without_disabling_all_torque(self):
        safe_pose = np.r_[self.park_q, self.park_g]
        cases = (
            ("mixed_torque", {**{m: 1 for m in JOINTS[:-1]}, JOINTS[-1]: 0, "gripper": 0}, {m: 0 for m in MOTORS}),
            ("bad_mode_while_torqued", {m: 1 for m in MOTORS}, {**{m: 0 for m in MOTORS}, JOINTS[0]: 3}),
        )
        for name, torque_flags, modes in cases:
            with self.subTest(name=name):
                robot, hw_bounds = _make_mock_robot(self.cfg, safe_pose, torque_flags=torque_flags, modes=modes)
                exit_code, mock_config, mock_soft_off, mock_hold = self._run_main(
                    robot, hw_bounds, lambda: safe_pose,
                )
                self.assertEqual(exit_code, 1)
                mock_config.assert_not_called()
                mock_hold.assert_called_once()
                mock_soft_off.assert_not_called()
                robot.bus.disable_torque.assert_not_called()

    def test_force_with_all_arm_joints_unpowered_configures_and_parks(self):
        park_pose = np.r_[self.park_q, self.park_g]
        torque_flags = {m: 0 for m in MOTORS}
        modes = {m: 0 for m in MOTORS}
        robot, hw_bounds = _make_mock_robot(self.cfg, park_pose, torque_flags=torque_flags, modes=modes)

        exit_code, mock_config, mock_soft_off, mock_hold = self._run_main(
            robot, hw_bounds, lambda: park_pose, extra_args=("--force",),
        )

        self.assertEqual(exit_code, 0)
        mock_config.assert_called_once()
        mock_hold.assert_not_called()
        mock_soft_off.assert_called_once_with(robot)
