"""Offline encoder tests for smooth-motion feedforward and settling trim."""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core import servo_bus
from task2_visual_servoing.core.kinematics import JOINTS, SO101Kinematics
from task2_visual_servoing.core.servo_bus import minimum_jerk_samples
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus


class ServoGravityTrimTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.kin = SO101Kinematics(self.cfg)
        self.bounds = self.kin.bounds
        home = np.array(self.cfg["home_deg"])
        self.q = self.kin.topdown_ik(np.array([228., -35., 103.6]), 20., 8., seed=home)
        self.now = 0.0
        self.samples = 0
        clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)
        self.enterContext(patch.object(servo_bus, "time", clock))
        self.enterContext(patch.object(servo_bus, "minimum_jerk_samples", side_effect=self.trajectory))

    def advance(self, seconds):
        self.now += seconds

    def trajectory(self, *args, **kwargs):
        samples = list(minimum_jerk_samples(*args, **kwargs))
        self.samples = len(samples)
        return iter(samples)

    def encoder(self, *, sag=None, frozen=False):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        start = arm.motor_snapshot()[0][:5]
        initial = bus.position.copy()

        def write(register, values, **kwargs):
            EncoderBus.sync_write(bus, register, values, **kwargs)
            if frozen:
                bus.position.update(initial)
            elif sag is not None:
                for name, ticks in zip(JOINTS, sag, strict=True):
                    bus.position[name] += ticks

        bus.sync_write = write
        return bus, arm, start

    def commands(self, bus, arm):
        return np.array([arm._decode(ticks)[:5] for _, ticks in bus.writes])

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
        self.assertEqual(len(bus.writes), self.samples)
        self.assertLessEqual(np.max(np.abs(arm.motor_snapshot()[0][:5] - start)), 0.5)

    def test_frozen_encoder_stops_at_total_limit_or_iteration_budget(self):
        for correction_limit, max_step, expected_steps in ((0.5, 0.55, 1), (2.0, 0.1, 12)):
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
                               before_write_cancel=lambda: len(bus.writes) == self.samples)
        self.assertEqual(len(bus.writes), self.samples)
        freeze.assert_called_once_with(self.bounds, preserve_gripper_goal=False)

    def test_narrow_trim_window_keeps_the_last_goal(self):
        self.cfg["motion"]["gravity_feedforward_limit_deg"] = 0.020
        bus, arm, start = self.encoder(frozen=True)
        target = start + [0, 7.45 * bus.degrees_per_tick, 0, 0, 0]
        with (patch.object(arm, "_quantized_goal", wraps=arm._quantized_goal) as quantize,
              patch.object(arm, "hold_current_pose") as freeze):
            arm.move_smooth_to(target, None, self.bounds, fine=True)
        self.assertIn("goal_bounds", quantize.call_args.kwargs)
        self.assertEqual(len(bus.writes), self.samples)
        freeze.assert_not_called()

    def test_trim_guard_rejection_is_optional_but_runtime_error_propagates(self):
        for failure in (ValueError("trim blocked"), RuntimeError("trim failed"),
                        servo_bus.MotionCanceled("trim canceled")):
            with self.subTest(failure=failure):
                bus, arm, start = self.encoder(sag=[0, 10, 0, 0, 0])
                rejected = []

                def guard(measured, goal):
                    if self.samples and len(bus.writes) == self.samples and not np.array_equal(measured, goal):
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
                self.assertEqual(len(bus.writes), self.samples)

    def test_in_tolerance_jitter_cannot_block_settling(self):
        bus, arm, start = self.encoder(sag=[0, 9, 0, 0, 0])
        settling_ticks = []
        read = bus.sync_read

        def jitter(register, **kwargs):
            ticks = read(register, **kwargs)
            if register == "Present_Position" and self.samples and len(bus.writes) >= self.samples:
                ticks["shoulder_lift"] += 2 if len(settling_ticks) % 2 else -2
                settling_ticks.append(ticks["shoulder_lift"])
            return ticks

        with (patch.object(bus, "sync_read", side_effect=jitter),
              patch.object(arm, "hold_current_pose") as freeze):
            arm.move_smooth_to(start + [0, -3, 0, 0, 0], 45., self.bounds, fine=True)
        self.assertEqual(len(bus.writes), self.samples)
        motion = self.cfg["motion"]
        self.assertEqual(len(settling_ticks), 8 + motion["precise_settle_frames"] - 1)
        self.assertLess(self.now, self.samples / motion["control_hz"] + 0.35)
        freeze.assert_not_called()
