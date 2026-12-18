import unittest
from contextlib import ExitStack
from unittest.mock import Mock, patch

import numpy as np

from task3.rehearsal import (
    Rehearsal,
    RelativeStart,
    check_rehearsal_health,
    pick_place_start,
)
from task3.station import MOTORS, read_only_arms


class RehearsalTests(unittest.TestCase):
    def setUp(self):
        self.gate = Rehearsal()

    def tick(self, i, key=None, aligned=True):
        return self.gate.update(i / 10, key, aligned, 0.2)

    def countdown(self):
        self.tick(0, "start")
        for i in range(1, 40):
            self.tick(i)
            self.assertEqual(self.gate.countdown, 0 if i < 10 else 4 - i // 10)
            self.assertNotEqual(self.gate.phase, "running")

    def test_requires_space(self):
        for i in range(60):
            self.tick(i)
        self.assertEqual(self.gate.phase, "idle")
        self.tick(60, "start", False)
        self.assertEqual(self.gate.phase, "align")

    def test_simulate_success(self):
        self.countdown()
        self.tick(40)
        self.assertEqual(self.gate.phase, "running")
        self.assertIsNone(self.tick(41, aligned=False))
        self.assertEqual(self.tick(42, "save", False), "success")

    def test_last_sample_outside_restarts_full_hold(self):
        self.countdown()
        self.tick(40, aligned=False)
        self.assertEqual(self.gate.phase, "align")
        for i in range(41, 81):
            self.tick(i)
            self.assertNotEqual(self.gate.phase, "running")
        self.tick(82)
        self.assertEqual(self.tick(83, "r"), "failed")

    def test_cancel_and_quit_at_boundary(self):
        self.countdown()
        self.tick(40, "r")
        self.assertEqual(self.gate.phase, "idle")
        self.gate = Rehearsal()
        self.countdown()
        self.assertEqual(self.tick(40, "q"), "quit")
        self.assertNotEqual(self.gate.phase, "running")

    def test_gap_disarms(self):
        self.countdown()
        self.tick(44)
        self.assertEqual(self.gate.phase, "idle")

    def test_gap_during_simulation_overrides_enter(self):
        self.countdown()
        self.tick(40)
        self.assertEqual(self.tick(44, "save"), "interrupted")

    def test_relative_drift_resets_hold(self):
        ref = RelativeStart()
        tolerance = np.array([3] * 5 + [5])
        gray = np.zeros(6)
        self.assertTrue(ref.steady(gray, tolerance))
        gray[1] = 2
        self.assertTrue(ref.steady(gray, tolerance))
        gray[1] = 4
        self.assertFalse(ref.steady(gray, tolerance))
        self.assertTrue(ref.steady(gray, tolerance))

    def test_relative_start_is_continuous_and_reference_is_fixed(self):
        ref = RelativeStart()
        blue = np.array([-6.0, -54.0, 34.0, 86.0, -90.0, 5.0])
        gray = np.array([-9.0, -40.0, 49.0, 85.0, -90.0, 1.0])
        origin = blue.copy()
        np.testing.assert_array_equal(ref.project(blue, gray), origin)
        step = np.array([1.0, -1.0, 0.0, -2.0, 3.0, 4.0])
        gray += step
        blue += 1
        np.testing.assert_array_equal(ref.project(blue, gray), origin + step)

    def test_virtual_start_and_gripper_pickup(self):
        blue = np.array([-6.0, -54.0, 34.0, 85.67, -90.0, 5.21])
        virtual, gray, band = pick_place_start(blue, [3] * 5 + [5])
        self.assertEqual(blue[3], 85.67)
        self.assertEqual(virtual[3], 55)
        self.assertEqual(gray[3], 65)
        self.assertAlmostEqual(gray[5] + band[5], blue[5])
        ref = RelativeStart(pick_place=True)
        np.testing.assert_array_equal(ref.project(virtual, gray), virtual)
        gray[3] += 8
        for actual, expected in [(4.0, 5.21), (6.0, 6.0), (40.0, 40.0), (0.0, 0.0)]:
            gray[5] = actual
            target = ref.project(virtual, gray)
            self.assertEqual(target[3], 63)
            self.assertEqual(target[5], expected)
        self.assertTrue(ref.gripper_active)

    def test_read_only_partial_connection_failure(self):
        cfg = {"leader_port": "gray", "leader_id": "a", "station": {"port": "blue", "robot_id": "b"}}
        with ExitStack() as stack:
            leader = stack.enter_context(patch("lerobot.teleoperators.so_leader.SO101Leader")).return_value
            follower = stack.enter_context(patch("lerobot.robots.so_follower.SO101Follower")).return_value
            stack.enter_context(
                patch("kaola_arm.follower.read_joint_bounds", side_effect=[None, ValueError("bad")])
            )
            with self.assertRaisesRegex(ValueError, "bad"), read_only_arms(cfg):
                self.fail("should not yield")
            for arm in (leader, follower):
                arm.bus.disconnect.assert_called_once_with(disable_torque=False)
                arm.configure.assert_not_called()
                arm.bus.write.assert_not_called()
                arm.bus.sync_write.assert_not_called()

    def test_group_health_checks(self):
        leader, follower = Mock(), Mock()
        leader.bus.sync_read.return_value = dict.fromkeys(MOTORS, 0)
        values = {
            "Torque_Enable": dict.fromkeys(MOTORS, 1),
            "Present_Temperature": dict.fromkeys(MOTORS, 35),
            "Present_Load": dict.fromkeys(MOTORS, -112),
            "Status": dict.fromkeys(MOTORS, 0),
        }
        follower.bus.sync_read.side_effect = lambda name, normalize: values[name]
        check_rehearsal_health(leader, follower)
        self.assertEqual(follower.bus.sync_read.call_count, 4)
        for register, invalid in (
            ("Torque_Enable", 0),
            ("Status", 1),
            ("Present_Temperature", 55),
            ("Present_Load", -550),
            ("Present_Load", 1024 + 550),
        ):
            with (
                self.subTest(register=register),
                patch.dict(values[register], {MOTORS[2]: invalid}),
                self.assertRaises(RuntimeError),
            ):
                check_rehearsal_health(leader, follower)
