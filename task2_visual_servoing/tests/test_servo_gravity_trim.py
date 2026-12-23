"""Offline encoder tests for smooth-motion feedforward and settling trim."""

import ast
import inspect
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import DEFAULT, patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core import servo_bus
from task2_visual_servoing.core.kinematics import JOINTS, SO101Kinematics
from task2_visual_servoing.core.servo_bus import minimum_jerk_samples
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus


class EncoderTestCase(unittest.TestCase):
    """共享的 4096 tick 离线编码器、虚拟时钟与轨迹起点记录。"""

    def setUp(self):
        self.cfg = load_config()
        self.kin = SO101Kinematics(self.cfg)
        self.bounds = self.kin.bounds
        home = np.array(self.cfg["home_deg"])
        self.q = self.kin.topdown_ik(np.array([228., -35., 103.6]), 20., 8., seed=home)
        self.now = 0.0
        self.samples = 0
        self.origins = []
        clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)
        self.enterContext(patch.object(servo_bus, "time", clock))
        self.enterContext(patch.object(servo_bus, "minimum_jerk_samples", side_effect=self.trajectory))

    def advance(self, seconds):
        self.now += seconds

    def trajectory(self, *args, **kwargs):
        self.origins.append(np.asarray(args[0], dtype=float).copy())
        samples = list(minimum_jerk_samples(*args, **kwargs))
        self.samples = len(samples)
        return iter(samples)

    def encoder(self, *, sag=None, frozen=False):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        start = arm.motor_snapshot()[0][:5]
        initial = bus.position.copy()
        bus.write_times = []

        def write(register, values, **kwargs):
            EncoderBus.sync_write(bus, register, values, **kwargs)
            bus.write_times.append(self.now)
            if frozen:
                bus.position.update(initial)
            elif sag is not None:
                for name, ticks in zip(JOINTS, sag, strict=True):
                    if name in values:  # 仅五轴目标写入受重力下垂影响，夹爪单独写入不累加。
                        bus.position[name] += ticks

        bus.sync_write = write
        return bus, arm, start

    @staticmethod
    def goal_writes(bus):
        # 软急停会追加 Acceleration 写入，位置指令计数只看 Goal_Position。
        return [values for register, values in bus.writes if register == "Goal_Position"]

    def commands(self, bus, arm):
        return np.array([arm._decode(ticks)[:5] for ticks in self.goal_writes(bus)])



class ServoGravityTrimTest(EncoderTestCase):
    def test_carried_transit_013402_stable_elbow_under_slow_vision(self):
        # 01:34:02 第八段末帧。视觉守卫约 67 ms，肘轴已在 1.2° 内，原实现仍微调至超时。
        self.q = np.array([-.48, -24.75, 12.40, 89.45, -45.32])
        target = np.array([-.50, -24.55, 13.02, 89.46, -45.55])
        for mode in ("stable", "drift", "outside"):
            with self.subTest(mode=mode):
                bus, arm, start = self.encoder(frozen=True)
                events = []
                arm._motion_logger = events.append
                elbow = bus.position["elbow_flex"]

                def guard():
                    self.advance(.067)
                    if mode == "drift" and events[-1]["event"] == "smooth_settling":
                        bus.position["elbow_flex"] = elbow + (4 if bus.position["elbow_flex"] == elbow else 0)
                    return False

                def move():
                    goal = target if mode != "outside" else start + [0., 0., 1.5, 0., 0.]
                    arm.move_smooth_to(goal, None, self.bounds, fine=True, preserve_gripper_goal=True,
                                       step_guard=lambda a, b: None, check_cancel=guard, z_dir="auto",
                                       carried_transit=True)

                if mode == "stable":
                    move()
                    self.assertEqual(events[-1]["event"], "smooth_done")
                    self.assertEqual(events[-1]["trim_steps"], 0)
                    self.assertEqual(sum(e["event"] == "smooth_settling" for e in events),
                                     self.cfg["motion"]["precise_settle_frames"])
                else:
                    with self.assertRaisesRegex(RuntimeError, "failed to settle"):
                        move()
                    self.assertTrue(arm.freeze_confirmed)

    def test_auto_scales_each_axis_by_torque_and_motion_direction(self):
        bus, arm, start = self.encoder()
        table = self.cfg["gravity_feedforward_ticks"]
        for delta, torque, ticks in (
            ((-3., 2.), (.6, .352), (table["up"][1], table["down"][2])),
            ((2., -3.), (.2225, .088), (.5*table["down"][1], .25*table["up"][2])),
            ((-3., -3.), (-.2, 0.), (0., 0.)),
            ((-.25, .25), (.6, .6), (0., 0.)),
        ):
            target = start + np.r_[0., delta, 0., 0.]
            with self.subTest(delta=delta), patch.object(
                    self.kin, "gravity_torques_nm", return_value=np.r_[0., torque, 0., 0.]) as gravity:
                goal = arm._gravity_goal(target, "auto", 4., start=start)
                np.testing.assert_allclose(gravity.call_args.args[0], target*self.kin.sign + self.kin.offset)
                np.testing.assert_allclose(goal, target - np.r_[0., ticks, 0., 0.]*bus.degrees_per_tick)
        self.assertIs(arm._gravity_goal(target, "auto", 4.), target)
        with patch.dict(table, {"down": table["down"]}, clear=True):
            self.assertIs(arm._gravity_goal(target, "auto", 4., start=start), target)

    def test_preload_goal_bound_is_independent_of_tracking_limit(self):
        _, arm, start = self.encoder()
        self.assertEqual(servo_bus.PRELOAD_GOAL_TOL_DEG, 3.5)
        sent = start + [0., -3.5, 0., 0., 0.]
        np.testing.assert_array_equal(arm._preload_origin((sent, start), start, self.bounds), sent)
        stale = start + [0., -4., 0., 0., 0.]
        arm._last_settled_goal = (stale, start)
        self.assertIsNone(arm._preload_origin(arm._last_settled_goal, start, self.bounds))
        self.assertFalse(arm._hold_settled_preload(start, start, self.bounds, None))

    def test_motion_events_timing_and_labeled_settling_errors(self):
        bus, _, start = self.encoder(frozen=True)
        records = []
        arm = servo_bus.SO101ServoBus(self.cfg, self.kin, motion_logger=records.append)
        arm.robot = SimpleNamespace(bus=bus)
        times = []

        def guard():
            times.append(self.now)
            self.advance(.005)
            return False

        arm.move_smooth_to(start, None, self.bounds, label="hover", check_cancel=guard)
        np.testing.assert_allclose(np.diff(times), 1 / self.cfg["motion"]["control_hz"])
        self.assertEqual(list(dict.fromkeys(row["event"] for row in records)),
                         ["smooth_start", "smooth_moving", "smooth_settling", "smooth_done"])
        self.assertTrue(all(row["label"] == "hover" for row in records))
        self.assertEqual(records[-1]["sent"], start.round(2).tolist())
        arm.send_stream_goal(start, None, self.bounds)
        self.assertEqual(records[-1]["event"], "stream")
        with self.assertRaisesRegex(RuntimeError, "hover.*failed to settle.*shoulder_pan.*target=.*"
                                                  "sent=.*trim_steps=.*gripper_error="):
            arm.move_smooth_to(start + [3., 0., 0., 0., 0.], None, self.bounds, label="hover")
        self.assertEqual(records[-1]["event"], "freeze")

        def drift_on_settle():
            if records[-1]["event"] == "smooth_moving":
                bus.position["shoulder_pan"] += 100
            return False

        with self.assertRaisesRegex(RuntimeError, "lift.*feedback diverged during settling.*shoulder_pan.*"
                                                  "actual=.*sent=.*trim_steps=.*elapsed="):
            arm.move_smooth_to(start, None, self.bounds, label="lift", check_cancel=drift_on_settle)

    def test_feedforward_keeps_legacy_and_selects_per_axis_with_via(self):
        for z_dir, delta, loaded_directions in (
            ("down", [0, -3, -1, 0, 0], ("up", "up")),
            ("up", [0, 3, 0.25, 0, 0], ("down", "up")),
        ):
            with self.subTest(z_dir=z_dir):
                bus, arm, start = self.encoder()
                target = start + delta
                limit = self.cfg["motion"]["gravity_feedforward_limit_deg"]
                ff_table = self.cfg["gravity_feedforward_ticks"]
                legacy = np.asarray(ff_table[z_dir]) * bus.degrees_per_tick
                np.testing.assert_allclose(arm._gravity_goal(target, z_dir, limit),
                                           target - np.clip(legacy, -limit, limit))
                self.assertIs(arm._gravity_goal(target, None, limit, start=start), target)
                ticks = ff_table[z_dir].copy()
                for axis, direction in enumerate(loaded_directions, 1):
                    ticks[axis] = ff_table[direction][axis]
                feedforward = np.clip(np.array(ticks) * bus.degrees_per_tick, -limit, limit)
                np.testing.assert_allclose(arm._gravity_goal(target, z_dir, limit, start=start),
                                           target - feedforward)
                arm.move_smooth_to(target, None, self.bounds, fine=True, z_dir=z_dir,
                                   via_deg=(start - 0.3 * np.array(delta),))
                np.testing.assert_allclose(self.commands(bus, arm)[self.samples - 1, 1:3],
                                           (target - feedforward)[1:3], atol=bus.degrees_per_tick)
                np.testing.assert_allclose(arm.motor_snapshot()[0][:5], target, atol=0.25)

    def test_trim_corrects_both_signs_without_feedforward(self):
        sag = np.array([0, 17, -15, 0, 0])
        bus, arm, start = self.encoder(sag=sag)
        target = start + [0, -4, 2, 0, 0]
        guard = []
        arm.move_smooth_to(target, None, self.bounds, fine=True,
                           step_guard=lambda measured, goal: guard.append((measured.copy(), goal.copy())))
        trim = self.commands(bus, arm)[self.samples - 1:]
        errors = trim + sag * bus.degrees_per_tick - target
        self.assertGreater(len(trim), 1)
        self.assertLessEqual(len(trim) - 1, 12)
        self.assertTrue(np.all(errors[:, 1] >= 0) and np.all(errors[:, 2] <= 0))
        self.assertLessEqual(np.max(np.abs(errors[-1])), 0.25)
        motion = self.cfg["motion"]
        self.assertLessEqual(np.max(np.abs(trim - target)), motion["gravity_feedforward_limit_deg"])
        self.assertLessEqual(np.max(np.abs(np.diff(trim, axis=0))), motion["fine_step_deg"])
        for sent in trim[1:]:
            self.assertTrue(any(np.array_equal(goal, sent) for _, goal in guard))

    def test_transit_uses_half_degree_deadband(self):
        bus, arm, start = self.encoder(sag=[0, 4, 0, 0, 0])
        arm.move_smooth_to(start, None, self.bounds)
        self.assertEqual(len(self.goal_writes(bus)), self.samples)
        self.assertLessEqual(np.max(np.abs(arm.motor_snapshot()[0][:5] - start)), 0.5)

    def test_frozen_encoder_stops_at_total_limit_or_iteration_budget(self):
        # 单步微补上限为 min(margin, 0.40°)：0.5° 总限幅下 0.7° 静差需 0.40° + 0.10° 两步；
        # 2.0° 总限幅、0.1° 步长受 12 步预算约束。
        for correction_limit, max_step, expected_steps in ((0.5, 0.55, 2), (2.0, 0.1, 12)):
            with self.subTest(correction_limit=correction_limit):
                self.cfg["motion"].update(gravity_feedforward_limit_deg=correction_limit, fine_step_deg=max_step)
                bus, arm, start = self.encoder(frozen=True)
                target = start + [0, 8 * bus.degrees_per_tick, 0, 0, 0]
                arm.move_smooth_to(target, None, self.bounds, fine=True)
                trim = self.commands(bus, arm)[self.samples - 1:]
                self.assertEqual(len(trim) - 1, expected_steps)
                self.assertLessEqual(np.max(np.abs(trim - target)), correction_limit)
                self.assertLessEqual(np.max(np.abs(np.diff(trim, axis=0))), max_step)

    def test_observation_guard_can_cancel_a_trim_before_the_write(self):
        bus, arm, start = self.encoder(sag=[0, 10, 0, 0, 0])
        target = start + [0, -3, 0, 0, 0]
        with (patch.object(arm, "hold_current_pose") as freeze,
              self.assertRaisesRegex(servo_bus.MotionCanceled, "Observation expired")):
            arm.move_smooth_to(target, None, self.bounds, fine=True,
                               before_write_cancel=lambda: len(self.goal_writes(bus)) == self.samples)
        self.assertEqual(len(self.goal_writes(bus)), self.samples)
        freeze.assert_called_once_with(self.bounds, preserve_gripper_goal=False)

    def test_narrow_trim_window_keeps_the_last_goal(self):
        self.cfg["motion"]["gravity_feedforward_limit_deg"] = 0.020
        bus, arm, start = self.encoder(frozen=True)
        target = start + [0, 7.45 * bus.degrees_per_tick, 0, 0, 0]
        with (patch.object(arm, "_quantized_goal", wraps=arm._quantized_goal) as quantize,
              patch.object(arm, "hold_current_pose") as freeze):
            arm.move_smooth_to(target, None, self.bounds, fine=True)
        self.assertIn("goal_bounds", quantize.call_args.kwargs)
        self.assertEqual(len(self.goal_writes(bus)), self.samples)
        freeze.assert_not_called()

    def test_trim_guard_rejection_is_optional_but_runtime_error_propagates(self):
        for failure in (ValueError("trim blocked"), RuntimeError("trim failed"),
                        servo_bus.MotionCanceled("trim canceled")):
            with self.subTest(failure=failure):
                bus, arm, start = self.encoder(sag=[0, 10, 0, 0, 0])
                rejected = []

                def guard(measured, goal):
                    if self.samples and len(self.goal_writes(bus)) == self.samples and not np.array_equal(measured, goal):
                        rejected.append(goal)
                        raise failure

                target = start + [0, -3, 0, 0, 0]
                with patch.object(arm, "hold_current_pose") as freeze:
                    if isinstance(failure, ValueError):
                        arm.move_smooth_to(target, None, self.bounds, fine=True, step_guard=guard)
                        freeze.assert_not_called()
                    else:
                        with self.assertRaises(type(failure)) as raised:
                            arm.move_smooth_to(target, None, self.bounds, fine=True, step_guard=guard)
                        self.assertIs(raised.exception, failure)
                        freeze.assert_called_once_with(self.bounds, preserve_gripper_goal=False)
                self.assertTrue(rejected)
                self.assertEqual(len(self.goal_writes(bus)), self.samples)

    def test_in_tolerance_jitter_cannot_block_settling(self):
        bus, arm, start = self.encoder(sag=[0, 9, 0, 0, 0])
        settling_ticks = []
        read = bus.sync_read

        def jitter(register, **kwargs):
            ticks = read(register, **kwargs)
            if register == "Present_Position" and self.samples and len(self.goal_writes(bus)) >= self.samples:
                ticks["shoulder_lift"] += 2 if len(settling_ticks) % 2 else -2
                settling_ticks.append(ticks["shoulder_lift"])
            return ticks

        with (patch.object(bus, "sync_read", side_effect=jitter),
              patch.object(arm, "hold_current_pose") as freeze):
            arm.move_smooth_to(start + [0, -3, 0, 0, 0], 45., self.bounds, fine=True)
        self.assertEqual(len(self.goal_writes(bus)), self.samples)
        motion = self.cfg["motion"]
        self.assertEqual(len(settling_ticks), 8 + motion["precise_settle_frames"] - 1)
        self.assertLess(self.now, self.samples / motion["control_hz"] + 0.35)
        freeze.assert_not_called()


class ServoSafetyHardeningTest(EncoderTestCase):
    """Task 1 已验证的五项安全与平滑升级在 Task 2 伺服总线上的离线回归。"""

    def test_start_feedback_rechecked_after_first_guard_before_smooth_write(self):
        bus, arm, q = self.encoder()
        arm._last_sent_q = q.copy()
        checked = []

        def sample():
            bus.position[JOINTS[3]] += 6
            return False

        def valid(actual):
            checked.append(actual.copy())
            return max(abs(q - actual)) < .1

        with self.assertRaisesRegex(servo_bus.MotionCanceled, "before first smooth write"):
            arm.move_smooth_to(q + [0., -.4, 0., 0., 0.], None, self.bounds, fine=True,
                               check_cancel=sample, start_pose_valid=valid, preserve_gripper_goal=True)
        self.assertEqual(len(checked), 2)
        self.assertAlmostEqual(checked[1][3] - checked[0][3], 6 * bus.degrees_per_tick)
        self.assertEqual(self.goal_writes(bus), [{name: bus.position[name] for name in JOINTS}])
        self.assertTrue(arm._freeze_confirmed)

    def test_frozen_descent_to_touchdown_keeps_every_command_within_fine_step(self):
        bus, arm, measured = self.encoder(frozen=True)
        limit = self.cfg["motion"]["fine_step_deg"]
        for _ in range(8):
            previous = arm.send_stream_goal(measured + [0., 4., 0., 0., 0.], None, self.bounds,
                                            max_step_deg=.45)
        self.assertGreater(previous[1] - measured[1], 3.)
        arm.move_smooth_to(measured, None, self.bounds, fine=True, label="M2.2 touchdown")
        np.testing.assert_array_equal(self.origins[-1][:5], previous)
        commands = np.vstack([measured, self.commands(bus, arm)])
        self.assertLessEqual(np.max(abs(np.diff(commands, axis=0))), limit)
        np.testing.assert_allclose(commands[-1], measured, atol=bus.degrees_per_tick)
        self.assertIsNone(arm._last_sent_q)

    def test_stream_to_smooth_freezes_when_continuous_start_is_unsafe(self):
        for failure, message in (("stall", "shoulder_lift.*actual=.*stream_prev=.*limit=4.5"),
                                 ("guard", "no safe continuous bridge.*shoulder_lift.*max_step=0.55"),
                                 ("bounds", "shoulder_lift.*actual=.*stream_prev=")):
            with self.subTest(failure=failure):
                bus, arm, measured = self.encoder(frozen=True)
                for _ in range(3):
                    previous = arm.send_stream_goal(measured + [0., 2., 0., 0., 0.], None, self.bounds,
                                                    max_step_deg=.55)
                bounds = tuple(v.copy() for v in self.bounds)
                if failure == "stall":
                    bus.position["shoulder_lift"] -= 40
                if failure == "bounds":
                    bounds[1][1] = previous[1] - .1

                def guard(a, b):
                    if failure == "guard" and np.array_equal(a, previous):
                        raise ValueError("blocked")

                expected_hold = {key: bus.position[key] for key in JOINTS}
                bus.writes.clear()
                with (patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose) as hold,
                      self.assertRaisesRegex(RuntimeError, message)):
                    arm.move_smooth_to(measured, None, bounds, fine=True, step_guard=guard,
                                       preserve_gripper_goal=True)
                hold.assert_called_once_with(bounds, preserve_gripper_goal=True)
                self.assertEqual(bus.writes[:5], [("Acceleration", {name: 12}) for name in JOINTS])
                self.assertEqual(self.goal_writes(bus), [expected_hold])
                self.assertIsNone(arm._last_sent_q)
                self.assertIsNone(arm._last_settled_goal)

    def test_short_stream_fallback_still_caps_first_quantized_write(self):
        bus, arm, measured = self.encoder(frozen=True)
        previous = arm.send_stream_goal(measured + [.55, 0., 0., 0., 0.], None, self.bounds, max_step_deg=.55)

        def guard(a, b):
            if np.array_equal(a, previous):
                raise ValueError("only measured origin is safe")

        arm.move_smooth_to(measured - [.16, 0., 0., 0., 0.], None, self.bounds, fine=True, step_guard=guard)
        np.testing.assert_array_equal(self.origins[-1][:5], measured)
        self.assertLessEqual(np.max(abs(np.diff(self.commands(bus, arm), axis=0))), .55)

    def test_unbridgeable_short_stream_freezes_and_chains_original_error(self):
        for mode, message, attempts in (("fallback", "no safe measured fallback", 0),
                                        ("tick", "no quantized bridge", 1),
                                        ("feedforward", "no quantized bridge", 2)):
            with self.subTest(mode=mode):
                bus, arm, measured = self.encoder(frozen=True)
                previous = arm.send_stream_goal(measured + [0., .55, 0., 0., 0.], None,
                                                self.bounds, max_step_deg=.55)
                self.assertLessEqual(max(abs(previous - measured)), .55)
                fallback_error = ValueError("measured path blocked")

                def guard(a, b):
                    if np.array_equal(a, measured):
                        raise fallback_error
                    if mode == "fallback":
                        raise ValueError("previous path blocked")

                bus.writes.clear()
                expected_hold = {key: bus.position[key] for key in JOINTS}
                with (patch.object(arm, "_quantized_goal", wraps=arm._quantized_goal) as quantize,
                      patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose) as hold,
                      self.assertRaisesRegex(RuntimeError, f"touchdown.*{message}.*shoulder_lift") as raised):
                    arm.move_smooth_to(measured, None, self.bounds, fine=True, label="touchdown",
                                       z_dir="up" if mode == "feedforward" else None,
                                       step_guard=guard, preserve_gripper_goal=True)
                self.assertEqual(quantize.call_count, attempts)
                if mode == "fallback":
                    self.assertIs(raised.exception.__cause__, fallback_error)
                else:
                    self.assertIsInstance(raised.exception.__cause__, ValueError)
                    self.assertIn("No adjacent tick goal", str(raised.exception.__cause__))
                hold.assert_called_once_with(self.bounds, preserve_gripper_goal=True)
                self.assertEqual(bus.writes, [("Acceleration", {name: 12}) for name in JOINTS]
                                 + [("Goal_Position", expected_hold)])
                self.assertIsNone(arm._last_sent_q)
                self.assertIsNone(arm._last_settled_goal)

    def test_smooth_to_stream_preserves_gravity_preload_under_shoulder_sag(self):
        bus, arm, start = self.encoder(sag=[0, 22, 0, 0, 0])
        arm.move_smooth_to(start + [0., -5., 0., 0., 0.], None, self.bounds, fine=True, z_dir="auto")
        previous = self.commands(bus, arm)[-1]
        measured = arm.motor_snapshot()[0][:5]
        self.assertAlmostEqual(measured[1] - previous[1], 22 * bus.degrees_per_tick)
        arm.send_stream_goal(measured, None, self.bounds, max_step_deg=.60)
        self.assertLessEqual(max(abs(self.commands(bus, arm)[-1] - previous)), .60)
        self.assertIsNone(arm._last_settled_goal)

    def test_first_stream_write_failure_preserves_preload_for_direct_retry(self):
        bus, arm, start = self.encoder(sag=[0, 22, 0, 0, 0])
        arm.move_smooth_to(start + [0., -5., 0., 0., 0.], None, self.bounds, fine=True, z_dir="auto")
        settled = arm._last_settled_goal
        previous = self.commands(bus, arm)[-1]
        measured = arm.motor_snapshot()[0][:5]
        self.assertGreater(max(abs(measured - previous)), .60)
        bus.writes.clear()
        with (patch.object(bus, "sync_write", side_effect=OSError("transport unavailable")),
              self.assertRaisesRegex(OSError, "transport unavailable")):
            arm.send_stream_goal(measured, None, self.bounds, max_step_deg=.60)
        self.assertEqual(bus.writes, [])
        self.assertIs(arm._last_settled_goal, settled)
        self.assertIsNone(arm._last_sent_q)
        sent = arm.send_stream_goal(measured, None, self.bounds, max_step_deg=.60)
        np.testing.assert_array_equal(self.commands(bus, arm), [sent])
        self.assertLessEqual(max(abs(sent - previous)), .60)
        self.assertIsNone(arm._last_settled_goal)

    def test_initial_pose_failure_after_stream_brakes_before_verified_hold(self):
        for failure in (ValueError("invalid tick"), OSError("transient read failure")):
            with self.subTest(failure=failure):
                bus, arm, measured = self.encoder(frozen=True)
                arm.send_stream_goal(measured + [0., .55, 0., 0., 0.], None, self.bounds, max_step_deg=.55)
                expected_hold = {name: bus.position[name] for name in JOINTS}
                bus.writes.clear()
                with (patch.object(arm, "motor_snapshot", wraps=arm.motor_snapshot,
                                   side_effect=[failure, DEFAULT]) as snapshot,
                      patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose) as hold,
                      self.assertRaisesRegex(RuntimeError, "touchdown.*failed to read initial pose after streaming")
                      as raised):
                    arm.move_smooth_to(measured, None, self.bounds, fine=True, label="M2.2 touchdown",
                                       preserve_gripper_goal=True)
                self.assertIs(raised.exception.__cause__, failure)
                self.assertEqual(snapshot.call_count, 2)
                hold.assert_called_once_with(self.bounds, preserve_gripper_goal=True)
                self.assertEqual(bus.writes, [("Acceleration", {name: 12}) for name in JOINTS]
                                 + [("Goal_Position", expected_hold)])
                self.assertIsNone(arm._last_sent_q)
                self.assertIsNone(arm._last_settled_goal)

    def test_first_stream_distinguishes_idle_motion_from_excessive_preload(self):
        for joint in ("shoulder_lift", "shoulder_pan"):
            for drift_ticks in (17, 18, 37 if joint == "shoulder_lift" else 59):
                with self.subTest(joint=joint, drift_ticks=drift_ticks):
                    bus, arm, start = self.encoder(sag=[0, 22, 0, 0, 0])
                    arm.move_smooth_to(start + [0., -5., 0., 0., 0.], None, self.bounds,
                                       fine=True, z_dir="auto")
                    settled = arm._last_settled_goal
                    previous = self.commands(bus, arm)[-1]
                    bus.position[joint] += drift_ticks
                    moved = arm.motor_snapshot()[0][:5]
                    bus.writes.clear()
                    if drift_ticks in (17, 18):
                        self.assertEqual(max(abs(moved - settled[1])) > servo_bus.PRELOAD_ACTUAL_TOL_DEG,
                                         drift_ticks == 18)
                        sent = arm.send_stream_goal(moved, None, self.bounds, max_step_deg=.60)
                        self.assertLessEqual(max(abs(sent - previous)), .60)
                        self.assertLessEqual(max(abs(sent - moved)), servo_bus.STREAM_FEEDBACK_LIMIT_DEG)
                        np.testing.assert_array_equal(self.commands(bus, arm), [sent])
                        self.assertIsNone(arm._last_settled_goal)
                    else:
                        self.assertGreater(max(abs(moved - previous)), servo_bus.STREAM_FEEDBACK_LIMIT_DEG + .60)
                        for _ in range(2):
                            with self.assertRaisesRegex(ValueError, f"step limits do not overlap on {joint}"):
                                arm.send_stream_goal(moved, None, self.bounds, max_step_deg=.60)
                            self.assertIs(arm._last_settled_goal, settled)
                            self.assertIsNone(arm._last_sent_q)
                        self.assertEqual(bus.writes, [])

    def lagged_encoder(self, sag, lag):
        """位置反馈滞后 lag 秒生效，模拟静摩擦与舵机响应延迟。"""
        bus, arm, start = self.encoder(sag=sag)
        initial = bus.position.copy()
        history = []
        base_write = bus.sync_write

        def write(register, values, **kwargs):
            base_write(register, values, **kwargs)
            if register == "Goal_Position":
                history.append((self.now, bus.position.copy()))

        def read(register, **kwargs):
            if register != "Present_Position":
                return EncoderBus.sync_read(bus, register, **kwargs)
            visible = initial.copy()
            for stamp, snapshot in history:
                if stamp <= self.now - lag:
                    visible = snapshot.copy()
            return visible

        bus.sync_write, bus.sync_read = write, read
        return bus, arm, start

    def test_config_uses_slow_step_and_soft_acceleration(self):
        motion = self.cfg["motion"]
        self.assertEqual(motion["fast_step_deg"], 0.75)
        self.assertEqual(motion["acceleration"], 25)
        self.assertEqual(
            inspect.signature(servo_bus.SO101ServoBus.configure_servo_mode).parameters["acceleration"].default, 25)
        self.assertEqual(servo_bus.EMERGENCY_BRAKE_ACCELERATION, 12)

    def test_preload_continues_across_move_close_and_lift(self):
        bus, arm, start = self.encoder(sag=[0, 9, 0, 0, 0])
        target = start + [0, -3, 0, 0, 0]
        arm.move_smooth_to(target, None, self.bounds, fine=True, z_dir="up")
        np.testing.assert_allclose(self.origins[0][:5], start)
        sent, settled_actual = arm._last_settled_goal
        self.assertGreater(np.max(np.abs(sent - settled_actual)), 0.3)

        bus.position["gripper"] = 1830
        pose = arm.motor_snapshot()[0]
        arm_writes = len([w for w in self.goal_writes(bus) if "shoulder_lift" in w])
        arm.close_gripper_and_verify(pose[:5], self.bounds)
        # 闭爪期间不得把五轴目标覆写成下垂的实测位置，且预紧记录保持有效。
        self.assertEqual(len([w for w in self.goal_writes(bus) if "shoulder_lift" in w]), arm_writes)
        np.testing.assert_array_equal(arm._last_settled_goal[0], sent)

        arm.move_smooth_to(target + [0, -2, 0, 0, 0], None, self.bounds, fine=True, z_dir="up",
                           preserve_gripper_goal=True)
        np.testing.assert_array_equal(self.origins[1][:5], sent)
        self.assertNotAlmostEqual(self.origins[1][1], pose[1], delta=0.2)

    def test_preload_is_dropped_when_arm_moved_or_stream_overwrites_it(self):
        bus, arm, start = self.encoder(sag=[0, 9, 0, 0, 0])
        target = start + [0, -3, 0, 0, 0]
        arm.move_smooth_to(target, None, self.bounds, fine=True)
        self.assertIsNotNone(arm._last_settled_goal)
        bus.position["shoulder_lift"] += 20  # 实测偏离 1.76° > 1.5°
        actual = arm.motor_snapshot()[0]
        arm.move_smooth_to(target, None, self.bounds, fine=True)
        np.testing.assert_allclose(self.origins[1][:5], actual[:5])

        arm.send_stream_goal(arm.motor_snapshot()[0][:5], None, self.bounds)
        self.assertIsNone(arm._last_settled_goal)
        arm.move_smooth_to(target, None, self.bounds, fine=True)
        self.assertIsNotNone(arm._last_settled_goal)
        arm.hold_current_pose(self.bounds)
        self.assertIsNone(arm._last_settled_goal)
        # 没有有效预紧记录时，闭爪保持必须回退到常规流式写入。
        self.assertFalse(arm._hold_settled_preload(target, target, self.bounds, None))

    def test_freeze_lowers_acceleration_before_hold_and_next_move_restores_it(self):
        bus, arm, start = self.encoder()
        arm._configured_acceleration = 25
        arm._freeze_after_error(self.bounds, servo_bus.MotionCanceled("stop"))
        self.assertTrue(arm.freeze_confirmed)
        arm._freeze_after_error(self.bounds, RuntimeError("same stop"))
        registers = [register for register, _ in bus.writes]
        braking = [(m, v) for r, d in bus.writes if r == "Acceleration" for m, v in d.items()]
        self.assertEqual(braking, [(joint, 12) for joint in JOINTS])
        self.assertEqual(registers[:5], ["Acceleration"] * 5)
        self.assertEqual(registers[5:], ["Goal_Position"])
        self.assertIsNone(arm._last_settled_goal)

        bus.writes.clear()
        arm.move_smooth_to(start, None, self.bounds)
        self.assertFalse(arm.freeze_confirmed)
        restored = [(m, v) for r, d in bus.writes if r == "Acceleration" for m, v in d.items()]
        self.assertEqual(restored, [(joint, 25) for joint in JOINTS])
        self.assertEqual(bus.writes[0][0], "Acceleration")

    def test_freeze_still_holds_when_brake_write_fails_and_plain_hold_is_not_slowed(self):
        bus, arm, _ = self.encoder()
        with patch.object(bus, "write", side_effect=OSError("uart")):
            arm._freeze_after_error(self.bounds, RuntimeError("fatal"))
        self.assertEqual([r for r, _ in bus.writes], ["Goal_Position"])
        bus.writes.clear()
        arm.hold_current_pose(self.bounds)
        self.assertNotIn("Acceleration", [r for r, _ in bus.writes])

    def test_stiction_cooldown_prevents_back_to_back_trims_and_overshoot(self):
        sag = [0, 17, -15, 0, 0]
        bus, arm, start = self.lagged_encoder(sag, lag=0.10)
        target = start + [0, -4, 2, 0, 0]
        errors = []
        read = bus.sync_read

        def record(register, **kwargs):
            ticks = read(register, **kwargs)
            if register == "Present_Position" and self.samples and len(self.goal_writes(bus)) >= self.samples:
                errors.append(arm._decode({m: ticks[m] for m in JOINTS})[:5] - target)
            return ticks

        with patch.object(bus, "sync_read", side_effect=record):
            arm.move_smooth_to(target, None, self.bounds, fine=True)
        times = np.array(bus.write_times)[self.samples:]
        trim = self.commands(bus, arm)[self.samples - 1:]
        self.assertGreater(len(times), 1)
        self.assertLessEqual(len(times), 12)
        self.assertGreaterEqual(np.min(np.diff(times)), 0.10 - 1e-9)
        self.assertLessEqual(np.max(np.abs(np.diff(trim, axis=0))), 0.40 + bus.degrees_per_tick)
        # 沉降期实测既不得被连续微补推过目标超过死区，最终误差也必须落在死区内。
        # 下垂静差使 shoulder_lift 误差为正、elbow_flex 为负，越过零点即视为过冲。
        settling = np.array(errors)
        self.assertGreaterEqual(np.min(settling[:, 1]), -0.25)
        self.assertLessEqual(np.max(settling[:, 2]), 0.25)
        self.assertLessEqual(np.max(np.abs(settling[-1])), 0.25)
        self.assertLess(self.now - self.samples / self.cfg["motion"]["control_hz"], 2.5)

    def test_cooldown_does_not_count_as_unstable_settling(self):
        bus, arm, start = self.lagged_encoder([0, 17, 0, 0, 0], lag=0.10)
        with patch.object(arm, "hold_current_pose") as freeze:
            arm.move_smooth_to(start + [0, -4, 0, 0, 0], None, self.bounds, fine=True)
        freeze.assert_not_called()

    def test_health_ignores_single_transient_spike_but_raises_on_two_reads(self):
        bus, arm, _ = self.encoder()
        defaults = {"Status": 0, "Present_Temperature": 28, "Present_Load": 80}
        for register, bad, label in (("Present_Temperature", 62, "temperature 62"),
                                     ("Status", 4, "status 4"),
                                     ("Present_Load", 620, "load 620")):
            motor = "wrist_roll"
            with self.subTest(register=register, mode="single"):
                queue = [bad, defaults[register]]
                calls = []

                def read(reg, name, *, normalize):
                    if reg == register and name == motor:
                        calls.append(1)
                        return queue.pop(0) if queue else defaults[reg]
                    return defaults.get(reg, 0)

                with patch.object(bus, "read", side_effect=read):
                    arm.check_servo_health()
                self.assertEqual(len(calls), 2)
            with self.subTest(register=register, mode="confirmed"):
                with patch.object(bus, "read", side_effect=lambda reg, name, *, normalize: (
                        bad if reg == register and name == motor else defaults.get(reg, 0))):
                    with self.assertRaisesRegex(RuntimeError, f"{motor}.*{label.split()[1]}"):
                        arm.check_servo_health()
        with self.subTest(register="gripper load"):
            with patch.object(bus, "read", side_effect=lambda reg, name, *, normalize: (
                    620 if reg == "Present_Load" and name == "gripper" else defaults.get(reg, 0))):
                arm.check_servo_health()
        with self.subTest(register="temperature boundary"):
            with patch.object(bus, "read", side_effect=lambda reg, name, *, normalize: (
                    55 if reg == "Present_Temperature" and name == "gripper" else defaults.get(reg, 0))):
                with self.assertRaisesRegex(RuntimeError, "gripper.*55"):
                    arm.check_servo_health()

    def test_every_loaded_move_in_pick_stack_uses_fine_motion(self):
        path = Path(inspect.getsourcefile(servo_bus)).parents[1] / "scripts" / "run_task2_pick_stack.py"
        calls = [node for node in ast.walk(ast.parse(path.read_text(encoding="utf-8")))
                 if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                 and node.func.attr == "move_smooth_to"]
        loaded = []
        for node in calls:
            keywords = {kw.arg: kw.value for kw in node.keywords}
            preserve = keywords.get("preserve_gripper_goal")
            if isinstance(preserve, ast.Constant) and preserve.value is True:
                loaded.append(node)
                fine = keywords.get("fine")
                self.assertTrue(isinstance(fine, ast.Constant) and fine.value is True,
                                f"line {node.lineno}: loaded move_smooth_to must pass fine=True")
        # FINAL_GRASP 竖直抬升、M2.2 分段携块抬升/转运、触地对准和开爪四处带载运动。
        self.assertGreaterEqual(len(loaded), 4)

    def test_full_up_feedforward_and_three_deg_loaded_sag_are_not_truncated(self):
        # Task 1 实测远工位带载下垂可达 ~3.0°（up=[1,35,28,-2,-3] 对应 F2=3.08°、F3=2.46°），
        # Task 2 必须与 Task 1 的 3.5° 限幅对齐，避免静默截断前馈或微补封顶超时。
        self.assertEqual(self.cfg["motion"]["gravity_feedforward_limit_deg"], 3.5)
        bus, arm, start = self.encoder(sag=[0, 34, 24, 0, 0])  # ~2.99° F2, ~2.11° F3
        target = start + [0., -6., -4., 0., 0.]
        arm.move_smooth_to(target, None, self.bounds, fine=True, z_dir="up")
        cmds = self.commands(bus, arm)
        ff_expected = np.array(self.cfg["gravity_feedforward_ticks"]["up"], dtype=float) * bus.degrees_per_tick
        # 首段移动终点即应完整施加 F2=3.08° 与 F3=2.46° 前馈，且相邻步长不超 fine_step_deg。
        np.testing.assert_allclose(cmds[self.samples - 1, 1:3], (target - ff_expected)[1:3], atol=bus.degrees_per_tick)
        self.assertLessEqual(np.max(np.abs(np.diff(cmds, axis=0))), self.cfg["motion"]["fine_step_deg"])
        np.testing.assert_allclose(arm.motor_snapshot()[0][:5], target, atol=0.25)

    def test_short_move_with_large_feedforward_does_not_clip_ramp(self):
        bus, arm, start = self.encoder()
        target = start + [0., -2., 0., 0., 0.]
        arm.move_smooth_to(target, None, self.bounds, fine=True, z_dir="up")
        cmds = self.commands(bus, arm)
        ff = arm._gravity_goal(target, "up", self.cfg["motion"]["gravity_feedforward_limit_deg"], start=start) - target
        np.testing.assert_allclose(cmds[self.samples - 1], target + ff, atol=bus.degrees_per_tick)
        self.assertLessEqual(np.max(np.abs(np.diff(cmds, axis=0))), self.cfg["motion"]["fine_step_deg"])

    def test_in_place_gripper_opening_locks_arm_preload_and_skips_trim(self):
        # 模拟 M2.2 触地到位后带 ~2.0° 重力预紧，随后调用 move_smooth_to(actual[:5], opening) 原地开爪，
        # 期间即便存在 1 tick 读数抖动和卸载回弹，也不得放松五轴预紧压向叠放方块或触发微补抖动。
        sag = [0, 23, 14, 0, 0]  # ~2.02° F2, ~1.23° F3
        bus, arm, start = self.encoder(sag=sag)
        touchdown = start + [0., -3., -2., 0., 0.]
        arm.move_smooth_to(touchdown, None, self.bounds, fine=True, preserve_gripper_goal=True)
        settled_sent, settled_actual = arm._last_settled_goal
        self.assertGreater(settled_actual[1] - settled_sent[1], 1.5)

        # 模拟 sample() 与 move_smooth_to() 之间 1 tick 编码器抖动，以及开爪后卸载回弹 0.8°。
        actual_before_open = arm.motor_snapshot()[0][:5]
        bus.position["shoulder_lift"] += 1
        bus.writes.clear()
        orig_write = bus.sync_write
        unloaded = False

        def open_write(register, values, **kwargs):
            nonlocal unloaded
            orig_write(register, values, **kwargs)
            if register == "Goal_Position" and "gripper" in values and values["gripper"] > 1900 and not unloaded:
                unloaded = True
                bus.position["shoulder_lift"] -= 9  # 卸载后向上轻微回弹 ~0.79°

        bus.sync_write = open_write
        opening = arm.open_gripper_percent()
        arm.move_smooth_to(actual_before_open, opening, self.bounds, fine=True,
                           label="M2.2 open_gripper", z_dir=None, preserve_gripper_goal=True)
        arm_cmds = self.commands(bus, arm)
        # 全程每一帧五轴指令必须锁死在触地预紧刻度，绝不向实测下垂位回落，也不触发额外微补写入。
        self.assertEqual(len(arm_cmds), self.samples)
        for row in arm_cmds:
            np.testing.assert_allclose(row, settled_sent, atol=1e-6)
        self.assertIsNotNone(arm._last_settled_goal)
        np.testing.assert_allclose(arm._last_settled_goal[0], settled_sent, atol=1e-6)

    def test_settling_trim_keeps_inactive_out_of_band_axis_and_tolerates_two_tick_noise(self):
        # 复现：F2 经前馈已准确到位（sent[1] 超出窄 trim_bounds ±1.0° 但 err[1]≈0，属非活跃轴），
        # 同时 F3 有 9-tick（0.79°）静差需微补；旧逻辑把 F2 一并夹入 trim_bounds 会拉偏 F2 或阻断 F3 微补。
        bus, arm, start = self.encoder(sag=[0, 18, 9, 0, 0])  # F2 1.58°, F3 0.79°
        self.cfg["motion"]["gravity_feedforward_limit_deg"] = 1.0
        target = start + [0., -3., -2., 0., 0.]
        with patch.object(arm, "_gravity_goal", return_value=target - np.array([0., 18 * bus.degrees_per_tick, 0., 0., 0.])):
            arm.move_smooth_to(target, None, self.bounds, fine=True, z_dir="up")
        final_cmd = self.commands(bus, arm)[-1]
        # F3 正常微补到位，且非活跃轴 F2 保持原 -1.58° 预紧未被拉回 -1.0°。
        np.testing.assert_allclose(arm.motor_snapshot()[0][:5], target, atol=0.25)
        self.assertGreater(target[1] - final_cmd[1], 1.4)

        # 验证 2-tick 静态噪声（±1 tick，步间 2 tick = 0.176° <= 0.20°）仍能触发正常微补而非当作不稳定放弃。
        self.cfg["motion"]["gravity_feedforward_limit_deg"] = 3.5
        bus2, arm2, start2 = self.encoder(sag=[0, 12, 0, 0, 0])
        base_read = bus2.sync_read
        flip = 0

        def two_tick_noise(register, **kwargs):
            nonlocal flip
            ticks = base_read(register, **kwargs)
            if register == "Present_Position" and self.samples and len(self.goal_writes(bus2)) >= self.samples:
                flip ^= 1
                ticks["shoulder_pan"] += 1 if flip else -1
            return ticks

        with patch.object(bus2, "sync_read", side_effect=two_tick_noise):
            arm2.move_smooth_to(start2 + [0., -3., 0., 0., 0.], None, self.bounds, fine=True)
        self.assertGreater(len(self.goal_writes(bus2)), self.samples)
        np.testing.assert_allclose(arm2.motor_snapshot()[0][1], start2[1] - 3.0, atol=0.25)

    def test_configure_servo_mode_initializes_unpowered_pid_and_gripper_protection_only(self):
        # 未上力矩启动：补齐 Task 1 的 Return_Delay_Time/PID/Maximum_Acceleration 与夹爪保护寄存器。
        bus_cold = EncoderBus(self.q, gripper_tick=2150)
        bus_cold.powered = False
        bus_cold.protocol_version = 0
        arm_cold = bus_cold.arm(self.cfg, self.kin)
        arm_cold.configure_servo_mode(25)
        writes_cold = bus_cold.writes
        self.assertIn(("Return_Delay_Time", {"shoulder_pan": 0}), writes_cold)
        self.assertIn(("Maximum_Acceleration", {"shoulder_lift": 25}), writes_cold)
        self.assertIn(("P_Coefficient", {"elbow_flex": 16}), writes_cold)
        self.assertIn(("I_Coefficient", {"wrist_flex": 0}), writes_cold)
        self.assertIn(("D_Coefficient", {"wrist_roll": 32}), writes_cold)
        self.assertIn(("Max_Torque_Limit", {"gripper": 500}), writes_cold)
        self.assertIn(("Protection_Current", {"gripper": 250}), writes_cold)
        self.assertIn(("Overload_Torque", {"gripper": 25}), writes_cold)

        # 已上力矩启动：严禁改写 EPROM 寄存器，仅刷新 SRAM Acceleration / Torque_Limit / Goal_Position。
        bus_warm = EncoderBus(self.q, gripper_tick=2150)
        bus_warm.powered = True
        bus_warm.protocol_version = 0
        arm_warm = bus_warm.arm(self.cfg, self.kin)
        arm_warm.configure_servo_mode(25)
        warm_regs = {reg for reg, _ in bus_warm.writes}
        self.assertTrue(warm_regs.isdisjoint({
            "Return_Delay_Time", "Maximum_Acceleration", "P_Coefficient", "I_Coefficient",
            "D_Coefficient", "Max_Torque_Limit", "Protection_Current", "Overload_Torque",
        }))

    def test_live_cleanup_applies_soft_brake_before_hold(self):
        from task2_visual_servoing.scripts import run_task2_pick_stack as runner

        bus, arm, _ = self.encoder()
        args = SimpleNamespace(show=False, save_overlay=None)
        live = runner._LiveArm(arm, self.bounds, args)
        live.cleanup()
        braking = [(m, v) for r, d in bus.writes if r == "Acceleration" for m, v in d.items()]
        self.assertEqual(braking, [(joint, servo_bus.EMERGENCY_BRAKE_ACCELERATION) for joint in JOINTS])
        first_goal = next(i for i, (r, _) in enumerate(bus.writes) if r == "Goal_Position")
        self.assertEqual(first_goal, len(JOINTS))

    def test_unknown_write_or_unconfirmed_freeze_still_requires_cleanup_hold(self):
        from task2_visual_servoing.scripts import run_task2_pick_stack as runner

        bus, arm, _ = self.encoder()
        arm._freeze_after_error(self.bounds, RuntimeError("first"))
        with patch.object(bus, "sync_write", side_effect=OSError("write status unknown")):
            with self.assertRaisesRegex(RuntimeError, "write status unknown"):
                arm.hold_current_pose(self.bounds)
        self.assertFalse(arm.freeze_confirmed)
        with patch.object(arm, "_check_goal_readback", side_effect=RuntimeError("bad readback")):
            with self.assertRaisesRegex(RuntimeError, "Six-motor freeze failed"):
                arm._freeze_after_error(self.bounds, RuntimeError("second"))
        self.assertFalse(arm.freeze_confirmed)
        bus.writes.clear()
        runner._LiveArm(arm, self.bounds, SimpleNamespace(show=False)).cleanup()
        self.assertEqual(sum(r == "Goal_Position" for r, _ in bus.writes), 1)

    def test_stream_hold_gravity_feedforward_scales_by_torque_and_preserves_preload(self):
        bus, arm, start = self.encoder(frozen=True)
        table = self.cfg["gravity_feedforward_ticks"]
        limit = self.cfg["motion"]["gravity_feedforward_limit_deg"]
        with patch.object(self.kin, "gravity_torques_nm",
                          return_value=np.array([0., .445, .176, .05, 0.])):
            goal = arm._gravity_goal(start, "hold", limit)
        expected_ticks = np.array([
            0.,
            0.5 * (table["up"][1] + table["down"][1]) * 1.0,
            0.5 * (table["up"][2] + table["down"][2]) * 0.5,
            0.,
            0.,
        ])
        np.testing.assert_allclose(goal, start - expected_ticks * bus.degrees_per_tick)
        # 切入流式时 z_dir="hold" 应施加完整保持前馈（> 0.2° 旧上限），并平滑按单步上限逼近。
        q_ext = self.kin.topdown_ik(np.array([277., 130., 103.]), 25., None, seed=np.array(self.cfg["home_deg"]))
        bus2 = EncoderBus(q_ext)
        arm2 = bus2.arm(self.cfg, self.kin)
        actual = arm2.motor_snapshot()[0]
        sent = actual[:5].copy()
        for _ in range(4):
            sent = arm2.send_stream_goal(actual[:5], None, self.bounds, actual_pose=actual,
                                         z_dir="hold", max_step_deg=0.85)
        expected_hold = arm2._gravity_goal(actual[:5], "hold", limit)
        np.testing.assert_allclose(sent[1:3], expected_hold[1:3], atol=bus2.degrees_per_tick)
        self.assertGreater(actual[1] - sent[1], 1.2)
        self.assertGreater(actual[2] - sent[2], 1.0)
        self.assertLessEqual(np.max(np.abs(sent - actual[:5])), servo_bus.STREAM_FEEDBACK_LIMIT_DEG)
