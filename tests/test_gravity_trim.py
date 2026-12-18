"""Offline tests of the follower's gravity compensation and encoder settling."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from kaola_arm import follower
from kaola_arm.motion import plan_interpolation_fractions
from kaola_arm.planning import Step
from test_pick_place import SimFollower


class GravityTrimTest(unittest.TestCase):
    def setUp(self):
        self.bounds = (np.full(5, -90.0), np.full(5, 90.0))
        self.cfg = {
            "gravity_feedforward_ticks": {"up": [1, 35, 28, -2, -3], "down": [6, 5, 3, 8, -2]},
            "holding_range": (29.0, 31.0),
        }
        self.now = 0.0
        self.samples = 0
        self.clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)
        self.enterContext(patch.object(follower, "time", self.clock))
        self.validate_path = self.enterContext(patch.object(follower, "validate_path"))
        self.enterContext(patch.object(follower, "plan_interpolation_fractions", side_effect=self.fractions))

    def advance(self, seconds):
        self.now += seconds

    def fractions(self, *args, **kwargs):
        fractions = plan_interpolation_fractions(*args, **kwargs)
        self.samples = len(fractions)
        return fractions

    def sent_goals(self, robot):
        return [write.args[1] for write in robot.bus.sync_write.call_args_list]

    def arm_commands(self, robot):
        return np.array([
            follower._decode_ticks(robot.bus, goal)[:5] for goal in self.sent_goals(robot)
        ])

    def test_feedforward_follows_each_loaded_axis_and_keeps_legacy_defaults(self):
        target = np.zeros(5)
        ff = follower._goal_with_gravity_feedforward
        cases = (
            ("down", [0, 1, 2, 0, 0], [6, 35, 28, 8, -2]),
            ("up", [0, -1, 2, 0, 0], [1, 5, 28, -2, -3]),
            ("down", [0, 0.25, -0.25, 0, 0], self.cfg["gravity_feedforward_ticks"]["down"]),
            ("up", None, self.cfg["gravity_feedforward_ticks"]["up"]),
            ("", [0, 1, 2, 0, 0], [0, 35, 28, 0, 0]),
            ("", [0, -24.0, 20.0, 0, 0], [0, 5, 28, 0, 0]),
            ("", [0, 0.25, -0.25, 0, 0], [0, 0, 0, 0, 0]),
        )
        for direction, start, ticks in cases:
            with self.subTest(direction=direction, start=start):
                expected = -np.asarray(ticks) * follower.DEGREES_PER_TICK
                if start is None:
                    goal = ff(target, direction, self.cfg, self.bounds)
                else:
                    goal = ff(target, direction, self.cfg, self.bounds, start_joints=start)
                if not np.any(ticks):
                    self.assertIs(goal, target)
                else:
                    np.testing.assert_allclose(goal, expected)
        for direction in ("", "missing"):
            self.assertIs(ff(target, direction, self.cfg, self.bounds, start_joints=target), target)
        self.assertIs(ff(target, "missing", self.cfg, self.bounds, start_joints=[0, 5, 5, 0, 0]), target)

    def test_bidirectional_trim_and_gripper_steps_keep_identical_arm_ticks(self):
        robot = SimFollower()
        sag = np.array([0, 19, 15, 0, 0]) * follower.DEGREES_PER_TICK
        target = np.array([0.0, -4.0, 4.0, 0.0, 0.0])

        def write(register, ticks, **kwargs):
            robot.write_goals(register, ticks, **kwargs)
            robot.state[:5] += sag
            if robot.state[-1] < 40:
                robot.state[1] += 0.6  # Clamping changes the load while the goal must stay fixed.

        robot.bus.sync_write.side_effect = write
        step = Step("descend", target, 70, waypoint="pick_work", direction="down")
        follower.move(robot, step, self.cfg, False, bounds=self.bounds)
        sent = self.arm_commands(robot)
        trim = sent[self.samples - 1:]
        error = trim + sag - target
        self.assertGreater(len(trim), 1)
        self.assertLessEqual(len(trim) - 1, 8)
        self.assertGreater(trim[-1, 1], trim[0, 1])
        self.assertLess(trim[-1, 2], trim[0, 2])
        self.assertLessEqual(np.max(np.abs(np.diff(trim, axis=0))), 0.55)
        self.assertLessEqual(np.max(np.abs(trim - target)), 3.5)
        self.assertTrue(np.all(np.abs(error[-1, 1:3]) <= 0.25))
        self.assertTrue(np.all(error[:, 1] <= 0) and np.all(error[:, 2] >= 0))
        self.assertTrue(any(
            np.allclose(call.args[2], trim[-1]) for call in self.validate_path.call_args_list
        ))

        last_arm = {name: self.sent_goals(robot)[-1][name] for name in follower.JOINTS}
        for opening, holding in ((25, True), (70, False)):
            with self.subTest(opening=opening):
                robot.bus.sync_write.reset_mock()
                follower.move(robot, Step("gripper", target, opening, holding), self.cfg, not holding,
                              bounds=self.bounds)
                writes = self.sent_goals(robot)
                self.assertEqual(len(writes), self.samples)
                self.assertTrue(all({name: goal[name] for name in follower.JOINTS} == last_arm
                                    for goal in writes))
                self.assertNotEqual(writes[0]["gripper"], writes[-1]["gripper"])

        robot.bus.sync_write.reset_mock()
        robot.state[0] += 4.0  # A moved arm must ignore its previous settled command.
        follower.move(robot, Step("after displacement", target, 25, True), self.cfg, False, bounds=self.bounds)
        self.assertNotEqual(self.sent_goals(robot)[0]["shoulder_pan"], last_arm["shoulder_pan"])

    def test_frozen_encoder_settles_within_original_tolerance_after_bounded_trim(self):
        robot = SimFollower()
        robot.state[1] = 2.5
        robot.bus.sync_write.side_effect = lambda *_args, **_kwargs: None
        target = np.zeros(5)
        follower.move(robot, Step("frozen", target, 70), self.cfg, False, bounds=self.bounds)
        trim = self.arm_commands(robot)[self.samples - 1:]
        self.assertGreater(len(trim), 1)
        self.assertLessEqual(len(trim) - 1, 8)
        self.assertLessEqual(np.max(np.abs(np.diff(trim, axis=0))), 0.6)
        self.assertLessEqual(np.max(np.abs(trim)), 3.5)
        self.assertLessEqual(np.max(np.abs(trim - robot.state[:5])), follower.TRACKING_ERROR_DEG - 0.5)
        self.assertLess(self.now, 2.5)

    def test_gripper_reuses_arm_ticks_with_3_4_degree_settled_error(self):
        robot = SimFollower()
        target = np.array([0., -4., 0., 0., 0.])
        # The up-direction shoulder compensation leaves 3.4 degrees of physical error.
        self.cfg["motion"] = {"trim_max_steps": 0}
        sag = 6.5

        def write(register, ticks, **kwargs):
            robot.write_goals(register, ticks, **kwargs)
            robot.state[1] += sag

        robot.bus.sync_write.side_effect = write
        follower.move(robot, Step("descend", target, 70, direction="down"), self.cfg, False,
                      bounds=self.bounds)
        actual, _ = follower.motor_snapshot(robot)
        self.assertAlmostEqual(actual[1] - target[1], 3.4, delta=0.08)
        last_arm = {name: self.sent_goals(robot)[-1][name] for name in follower.JOINTS}
        for opening, holding in ((25, True), (70, False)):
            with self.subTest(opening=opening):
                robot.bus.sync_write.reset_mock()
                follower.move(robot, Step("gripper", target, opening, holding), self.cfg, not holding,
                              bounds=self.bounds)
                self.assertTrue(self.sent_goals(robot))
                for goal in self.sent_goals(robot):
                    self.assertEqual({name: goal[name] for name in follower.JOINTS}, last_arm)

        robot.state[0] += 4.0
        sag = 0.0
        robot.bus.sync_write.reset_mock()
        follower.move(robot, Step("displaced", target, 25, True), self.cfg, False, bounds=self.bounds)
        self.assertNotEqual(self.sent_goals(robot)[0]["shoulder_pan"], last_arm["shoulder_pan"])

    def test_gripper_interpolates_when_new_bounds_exclude_cached_hold_goal(self):
        robot = SimFollower()
        self.cfg["motion"] = {"trim_max_steps": 0}
        target = np.array([0., -1., 0., 0., 0.])

        def write(register, ticks, **kwargs):
            robot.write_goals(register, ticks, **kwargs)
            robot.state[1] += 1.0

        robot.bus.sync_write.side_effect = write
        follower.move(robot, Step("approach", target, 70, direction="up"), self.cfg, False, bounds=self.bounds)
        low, high = (bound.copy() for bound in self.bounds)
        low[1] = self.arm_commands(robot)[-1, 1] + 0.5
        start_q = follower.motor_snapshot(robot)[0][:5]
        robot.bus.sync_write.reset_mock()
        follower.move(robot, Step("close", target, 25, True), self.cfg, False, bounds=(low, high))
        sent = self.arm_commands(robot)
        self.assertTrue(np.all(sent >= low - 1e-6))
        self.assertLessEqual(np.max(np.abs(sent[0] - start_q)), 1.0 + follower.DEGREES_PER_TICK)

    def test_narrow_trim_window_keeps_the_last_goal(self):
        robot = SimFollower()
        robot.state[1] = -1.0
        robot.bus.sync_write.side_effect = lambda *_args, **_kwargs: None
        self.cfg["gravity_feedforward_ticks"] = {}
        self.cfg["motion"] = {"trim_total_limit_deg": 0.020}
        with patch.object(follower, "_prepare_pose", wraps=follower._prepare_pose) as prep:
            follower.move(robot, Step("narrow trim", np.zeros(5), 70), self.cfg, False,
                          bounds=self.bounds)
        self.assertIsNotNone(prep.call_args.kwargs["arm_goal_bounds"])
        self.assertEqual(len(self.sent_goals(robot)), self.samples)
        self.assertLess(self.now, self.samples / 40 + 0.35)

    def test_trim_bus_write_value_error_propagates(self):
        robot = SimFollower()
        robot.state[1] = 1.0
        boom = ValueError("bus write failed")

        def write(register, ticks, **kwargs):
            if self.samples and robot.bus.sync_write.call_count > self.samples:
                raise boom
            return None

        robot.bus.sync_write.side_effect = write
        with self.assertRaises(ValueError) as raised:
            follower.move(robot, Step("write fail", np.zeros(5), 70), self.cfg, False, bounds=self.bounds)
        self.assertIs(raised.exception, boom)

    def test_cancel_during_validation_blocks_goal_write(self):
        robot = SimFollower()
        canceled = False

        def guard(*_args, label="", **_kwargs):
            nonlocal canceled
            if label == "下发目标":
                canceled = True

        self.validate_path.side_effect = guard
        token = follower._cancel_checker.set(lambda: canceled)
        try:
            with self.assertRaises(follower.MotionCanceledError):
                follower.move(robot, Step("cancel test", np.array([0., -2., 0., 0., 0.]), 70),
                              self.cfg, False, bounds=self.bounds)
        finally:
            follower._cancel_checker.reset(token)
        self.assertEqual(robot.bus.sync_write.call_count, 0)

    def test_trim_clearance_rejection_is_optional_but_motion_errors_propagate(self):
        for blocked_label, failure in (
            ("trim guard", ValueError("trim blocked")),
            ("下发目标", ValueError("quantized trim blocked")),
            ("trim guard", RuntimeError("trim failed")),
            ("trim guard", follower.MotionCanceledError("trim canceled")),
        ):
            with self.subTest(label=blocked_label, failure=failure):
                robot = SimFollower()
                robot.state[1] = 1.0
                robot.bus.sync_write.side_effect = lambda *_args, **_kwargs: None
                rejected = []

                def guard(_cfg, measured, goal, *, label, **_kwargs):
                    if (label == blocked_label and self.samples and robot.bus.sync_write.call_count == self.samples
                            and not np.array_equal(measured, goal)):
                        rejected.append(goal)
                        raise failure

                self.validate_path.side_effect = guard
                step = Step("trim guard", np.zeros(5), 70)
                if isinstance(failure, ValueError):
                    follower.move(robot, step, self.cfg, False, bounds=self.bounds)
                else:
                    with self.assertRaises(type(failure)) as raised:
                        follower.move(robot, step, self.cfg, False, bounds=self.bounds)
                    self.assertIs(raised.exception, failure)
                self.assertEqual(len(rejected), 1)
                self.assertEqual(len(self.sent_goals(robot)), self.samples)

    def test_in_tolerance_jitter_cannot_block_settling(self):
        robot = SimFollower()
        robot.state[1] = 1.0
        robot.bus.sync_write.side_effect = lambda *_args, **_kwargs: None
        settling_ticks = []

        def read(register, **kwargs):
            ticks = robot.read_ticks(register, **kwargs)
            if self.samples and robot.bus.sync_write.call_count >= self.samples:
                ticks["shoulder_lift"] += 3 if len(settling_ticks) % 2 else -2
                settling_ticks.append(ticks["shoulder_lift"])
            return ticks

        robot.bus.sync_read.side_effect = read
        follower.move(robot, Step("jitter", np.zeros(5), 70), self.cfg, False, bounds=self.bounds)
        self.assertEqual(len(self.sent_goals(robot)), self.samples)
        self.assertEqual(len(settling_ticks), 8 + 4 - 1)
        self.assertLess(self.now, self.samples / 40 + 0.35)

    def test_trim_cooldown_prevents_stiction_lag_overshoot(self):
        """模拟 STS3215 75 ms 静摩擦起动延迟：验证冷静期避免连发微补导致过冲。"""
        robot = SimFollower()
        self.cfg["gravity_feedforward_ticks"] = {}
        target = np.array([0.0, 0.0, 11.34, 0.0, 0.0])
        robot.state[:5] = np.array([0.0, 0.0, 12.6, 0.0, 0.0])
        sag = np.array([0.0, 0.0, 1.25, 0.0, 0.0])
        pending = []

        def write(register, ticks, **kwargs):
            decoded = follower._decode_ticks(robot.bus, ticks)
            if self.samples and robot.bus.sync_write.call_count > self.samples:
                # 75 ms 机械起动延迟后再真正生效（旧代码 25 ms 节拍会连续叠发 3 步导致过冲）。
                pending.append((self.now + 0.075, decoded.copy()))
            else:
                robot.state[:5] = decoded[:5] + sag
                robot.state[-1] = decoded[-1]

        orig_read = robot.bus.sync_read.side_effect

        def read(register, **kwargs):
            while pending and pending[0][0] <= self.now + 1e-9:
                _, dec = pending.pop(0)
                robot.state[:5] = dec[:5] + sag
                robot.state[-1] = dec[-1]
            return orig_read(register, **kwargs) if orig_read else robot.read_ticks(register, **kwargs)

        robot.bus.sync_write.side_effect = write
        robot.bus.sync_read.side_effect = read
        follower.move(robot, Step("stiction lag", target, 70), self.cfg, False, bounds=self.bounds)
        trim = self.arm_commands(robot)[self.samples - 1:]
        self.assertGreater(len(trim), 1)
        self.assertLessEqual(np.max(np.abs(np.diff(trim, axis=0))), 0.40 + follower.DEGREES_PER_TICK)
        # 最终物理到位在死区内，且全过程 elbow_flex 无负向过冲（未抬过头）。
        self.assertLessEqual(abs(robot.state[2] - target[2]), 0.25)
        self.assertGreaterEqual(np.min(trim[:, 2] + sag[2] - target[2]), -0.05)

    def test_auto_feedforward_scales_with_target_gravity_torque(self):
        """未指定方向时，后倾观察位不会误加满额 F2 抬升前馈，而第二观察位 F3 仍获足额前馈。"""
        ff = follower._goal_with_gravity_feedforward
        home = np.array([-6.5, -53.62, 31.47, 85.84, -90.46])
        obs_back = np.array([-6.5, -71.62, 33.47, 85.84, -90.46])
        second_view = np.array([-40.92, -29.49, 11.34, 73.54, -90.51])
        bounds = (np.full(5, -110.0), np.full(5, 110.0))

        goal_back = ff(obs_back, "", self.cfg, bounds, start_joints=home)
        # 后倾位 F2 重力力矩 <= 0，不施加正向抬升前馈。
        self.assertAlmostEqual(goal_back[1], obs_back[1], places=6)

        goal_second = ff(second_view, "", self.cfg, bounds, start_joints=home)
        # 第二观察位 F3 上抬且重力力矩满额，应获得接近全额 28 tick（2.46°）的前馈。
        self.assertAlmostEqual(second_view[2] - goal_second[2],
                               28 * follower.DEGREES_PER_TICK, delta=0.05)
        # F1/F4/F5 在自动模式下保持原目标角不变。
        np.testing.assert_allclose(goal_second[[0, 3, 4]], second_view[[0, 3, 4]])
