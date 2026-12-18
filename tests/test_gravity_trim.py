"""Offline tests of the follower's gravity compensation and encoder settling."""

from types import SimpleNamespace
import unittest
import unittest.mock
from unittest.mock import patch

import numpy as np

from kaola_arm import follower
from kaola_arm.motion import (
    FINE_WAYPOINTS,
    TRANSIT_WAYPOINTS,
    plan_interpolation_fractions,
    resolve_motion_settings,
)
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

    def test_vertical_lift_waypoints_use_fine_step_and_transit_settle(self):
        """pick_lift 与 place_up 必须走精细步幅（fine_step_deg），同时保留中转停稳帧数。"""
        cfg = {"motion": {"fast_step_deg": 0.75, "fine_step_deg": 0.55,
                          "transit_settle_frames": 2, "precise_settle_frames": 4}}
        for wp in ("pick_lift", "place_up"):
            self.assertIn(wp, FINE_WAYPOINTS)
            self.assertIn(wp, TRANSIT_WAYPOINTS)
            settings = resolve_motion_settings(cfg, waypoint=wp)
            self.assertAlmostEqual(settings.joint_step_deg, 0.55)
            self.assertEqual(settings.settle_frames, 2)
        hover = resolve_motion_settings(cfg, waypoint="place_hover")
        self.assertNotIn("place_hover", FINE_WAYPOINTS)
        self.assertAlmostEqual(hover.joint_step_deg, 0.75)
        self.assertEqual(hover.settle_frames, 2)

        robot = SimFollower()
        robot.state = np.array([0.0, 35.0, 15.0, 40.0, 0.0, 30.0])
        self.cfg["motion"] = cfg["motion"]
        follower.move(
            robot,
            Step("垂直抬离粉色框", np.array([0.0, 12.6, 15.0, 40.0, 0.0]), 25.0, True,
                 waypoint="pick_lift", direction="up"),
            self.cfg,
            True,
            bounds=self.bounds,
        )
        sent = self.arm_commands(robot)[:self.samples]
        self.assertGreater(len(sent), 1)
        self.assertLessEqual(np.max(np.abs(np.diff(sent, axis=0))), 0.55 + follower.DEGREES_PER_TICK)

    def test_continuous_preload_start_prevents_downward_drop_on_lift(self):
        """闭爪保持重力预紧后直接垂直抬升，首帧指令从 prev_record[1] 续接，不向重力下垂角回落。"""
        robot = SimFollower()
        self.cfg["motion"] = {"fast_step_deg": 0.75, "fine_step_deg": 0.55}
        sag = np.array([0.0, 2.99, 0.0, 0.0, 0.0])
        target_work = np.array([0.0, 33.54, 15.0, 40.0, 0.0])
        target_lift = np.array([0.0, 12.6, 15.0, 40.0, 0.0])
        robot.state[:5] = target_work.copy()

        def write(register, ticks, **kwargs):
            robot.write_goals(register, ticks, **kwargs)
            robot.state[:5] += sag

        robot.bus.sync_write.side_effect = write
        # 1) 下探并微调停稳：实际 F2 ≈ 33.54°，指令预紧在 ≈ 30.55°
        follower.move(robot, Step("下探到蓝块中心", target_work, 70.0, False,
                                  waypoint="pick_work", direction="down"),
                      self.cfg, False, bounds=self.bounds)
        # 2) 原地闭爪：保持同样的预紧指令
        follower.move(robot, Step("闭爪夹紧蓝块", target_work, 25.0, True),
                      self.cfg, False, bounds=self.bounds)
        prev_cmd_f2 = self.arm_commands(robot)[-1, 1]
        actual_before_lift = follower.motor_snapshot(robot)[0][1]
        self.assertGreater(actual_before_lift - prev_cmd_f2, 2.5)

        # 3) 带载垂直抬升：必须从 prev_cmd_f2（~30.55°）平滑向上，绝不掉回 actual（33.54°）
        robot.bus.sync_write.reset_mock()
        follower.move(robot, Step("垂直抬离粉色框", target_lift, 25.0, True,
                                  waypoint="pick_lift", direction="up"),
                      self.cfg, True, bounds=self.bounds)
        goals = self.sent_goals(robot)
        sent = self.arm_commands(robot)[:self.samples]
        self.assertLessEqual(sent[0, 1], prev_cmd_f2 + follower.DEGREES_PER_TICK)
        self.assertTrue(np.all(np.diff(sent[:, 1]) <= follower.DEGREES_PER_TICK))
        self.assertLessEqual(np.max(np.abs(np.diff(sent, axis=0))), 0.55 + follower.DEGREES_PER_TICK)
        # 搬运期间夹爪持续保持闭爪刻度，无放松跳变
        grip_ticks = [g["gripper"] for g in goals[:self.samples]]
        self.assertEqual(len(set(grip_ticks)), 1)

        # 4) 若从 prev_record[1] 出发的路径未通过安全校验，应平稳退回从 start 插值
        prev_cmd_after_lift = self.arm_commands(robot)[-1].copy()
        robot.bus.sync_write.reset_mock()

        def reject_prev_start(_cfg, start_q, _end_q, **_kwargs):
            if np.allclose(start_q, prev_cmd_after_lift, atol=1e-6):
                raise ValueError("prev_record path blocked")

        self.validate_path.side_effect = reject_prev_start
        start_f2 = follower.motor_snapshot(robot)[0][1]
        follower.move(robot, Step("回退测试", np.array([0.0, 20.0, 15.0, 40.0, 0.0]), 25.0, True,
                                  waypoint="place_hover", direction="down"),
                      self.cfg, True, bounds=self.bounds)
        fallback_first_f2 = self.arm_commands(robot)[0, 1]
        self.assertGreater(fallback_first_f2, start_f2 - 0.1)

    def test_hold_on_motion_error_lowers_acceleration_before_freezing_goal(self):
        """异常急停锁位前先对五轴降低 Acceleration=12 柔刹，且不触碰夹爪；写加速度失败不阻塞锁位。"""
        robot = SimFollower()
        robot.state[:5] = np.array([5.0, 25.0, 10.0, 35.0, -45.0])
        with self.assertRaisesRegex(RuntimeError, "tracking"):
            with follower.hold_on_motion_error(robot, self.bounds):
                raise RuntimeError("tracking error")

        calls = robot.bus.method_calls
        accel_indices = [
            i for i, call in enumerate(calls)
            if call[0] == "write" and call.args[0] == "Acceleration"
        ]
        accel_motors = [calls[i].args[1] for i in accel_indices]
        accel_values = [calls[i].args[2] for i in accel_indices]
        self.assertEqual(accel_motors, list(follower.JOINTS))
        self.assertEqual(accel_values, [follower.EMERGENCY_BRAKE_ACCELERATION] * len(follower.JOINTS))
        self.assertEqual(follower.EMERGENCY_BRAKE_ACCELERATION, 12)

        read_idx = next(i for i, c in enumerate(calls) if c[0] == "sync_read")
        goal_idx = next(i for i, c in enumerate(calls) if c[0] == "sync_write" and c.args[0] == "Goal_Position")
        self.assertLess(max(accel_indices), read_idx)
        self.assertLess(read_idx, goal_idx)
        self.assertEqual(list(calls[goal_idx].args[1]), list(follower.JOINTS))
        self.assertNotIn("gripper", calls[goal_idx].args[1])

        # 即使写 Acceleration 抛出总线异常，也绝不能阻塞后续读取与 Goal_Position 冻结。
        robot_err = SimFollower()
        robot_err.bus.write.side_effect = OSError("accel write failed")
        with self.assertRaisesRegex(RuntimeError, "tracking"):
            with follower.hold_on_motion_error(robot_err, self.bounds):
                raise RuntimeError("tracking error")
        robot_err.bus.sync_write.assert_called_once()
        reg, held = robot_err.bus.sync_write.call_args.args
        self.assertEqual(reg, "Goal_Position")
        self.assertEqual(list(held), list(follower.JOINTS))


class ServoHealthGlitchConfirmTest(unittest.TestCase):
    """check_servo_health 对单帧半双工遥测毛刺复读确认，连续两次越限才中止。"""

    def make_robot(self, scripted=None):
        """scripted: {(register, motor): [依次返回值...]}，耗尽后保持最后一个值；其余返回健康默认值。"""
        scripted = {k: list(v) for k, v in (scripted or {}).items()}
        calls = []

        def read(reg, motor, **kw):
            calls.append((reg, motor))
            queue = scripted.get((reg, motor))
            if queue:
                return queue.pop(0) if len(queue) > 1 else queue[0]
            return {"Present_Temperature": 28}.get(reg, 0)

        robot = SimpleNamespace(bus=SimpleNamespace(read=read))
        return robot, calls

    def count(self, calls, reg, motor):
        return calls.count((reg, motor))

    def test_healthy_reads_once_each(self):
        robot, calls = self.make_robot()
        follower.check_servo_health(robot)
        for motor in follower.MOTORS:
            for reg in ("Status", "Present_Temperature", "Present_Load"):
                self.assertEqual(self.count(calls, reg, motor), 1)

    def test_transient_temperature_glitch_does_not_abort(self):
        robot, calls = self.make_robot({("Present_Temperature", "wrist_roll"): [62, 28]})
        follower.check_servo_health(robot)
        self.assertEqual(self.count(calls, "Present_Temperature", "wrist_roll"), 2)

    def test_transient_status_glitch_does_not_abort(self):
        robot, calls = self.make_robot({("Status", "wrist_roll"): [4, 0]})
        follower.check_servo_health(robot)
        self.assertEqual(self.count(calls, "Status", "wrist_roll"), 2)

    def test_transient_arm_load_glitch_does_not_abort(self):
        robot, calls = self.make_robot({("Present_Load", "elbow_flex"): [620, 80]})
        follower.check_servo_health(robot)
        self.assertEqual(self.count(calls, "Present_Load", "elbow_flex"), 2)

    def test_confirmed_values_are_recorded(self):
        robot, _ = self.make_robot({
            ("Present_Temperature", "wrist_roll"): [62, 28],
            ("Status", "wrist_roll"): [4, 0],
            ("Present_Load", "wrist_roll"): [620, 80],
        })
        recording = SimpleNamespace(write=unittest.mock.MagicMock())
        token = follower.current_recording.set(recording)
        try:
            follower.check_servo_health(robot)
        finally:
            follower.current_recording.reset(token)
        rows = {c.kwargs["motor"]: c.kwargs for c in recording.write.call_args_list}
        self.assertEqual(rows["wrist_roll"], dict(
            motor="wrist_roll", status=0, temperature_c=28, load_signed=80, load_magnitude=80))

    def test_persistent_temperature_still_raises(self):
        robot, calls = self.make_robot({("Present_Temperature", "wrist_roll"): [62, 56]})
        with self.assertRaisesRegex(RuntimeError, "wrist_roll 温度过高（56°C"):
            follower.check_servo_health(robot)
        self.assertEqual(self.count(calls, "Present_Temperature", "wrist_roll"), 2)

    def test_persistent_status_still_raises(self):
        robot, _ = self.make_robot({("Status", "elbow_flex"): [4, 32]})
        with self.assertRaisesRegex(RuntimeError, "elbow_flex 报硬件故障状态 Status=32"):
            follower.check_servo_health(robot)

    def test_persistent_arm_load_still_raises(self):
        robot, _ = self.make_robot({("Present_Load", "shoulder_lift"): [620, 560]})
        with self.assertRaisesRegex(RuntimeError, "shoulder_lift 负载过高（560"):
            follower.check_servo_health(robot)

    def test_persistent_negative_arm_load_still_raises(self):
        robot, _ = self.make_robot({("Present_Load", "shoulder_pan"): [-620, -600]})
        with self.assertRaisesRegex(RuntimeError, "shoulder_pan 负载过高"):
            follower.check_servo_health(robot)

    def test_gripper_high_load_is_ignored_without_reread(self):
        robot, calls = self.make_robot({("Present_Load", "gripper"): [700]})
        follower.check_servo_health(robot)
        self.assertEqual(self.count(calls, "Present_Load", "gripper"), 1)

    def test_check_load_false_skips_load_and_reread(self):
        robot, calls = self.make_robot({("Present_Load", "elbow_flex"): [700]})
        follower.check_servo_health(robot, check_load=False)
        self.assertEqual(self.count(calls, "Present_Load", "elbow_flex"), 1)
