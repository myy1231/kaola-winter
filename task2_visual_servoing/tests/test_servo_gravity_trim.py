"""Offline encoder tests for smooth-motion feedforward and settling trim."""

import ast
import inspect
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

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
        registers = [register for register, _ in bus.writes]
        braking = [(m, v) for r, d in bus.writes if r == "Acceleration" for m, v in d.items()]
        self.assertEqual(braking, [(joint, 12) for joint in JOINTS])
        self.assertEqual(registers[:5], ["Acceleration"] * 5)
        self.assertEqual(registers[5], "Goal_Position")
        self.assertIsNone(arm._last_settled_goal)

        bus.writes.clear()
        arm.move_smooth_to(start, None, self.bounds)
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
