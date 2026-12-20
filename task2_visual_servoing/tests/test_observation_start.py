"""离线回归低位空爪启动。实录只提供姿态，编码器响应由测试注入。"""

from contextlib import redirect_stdout
from functools import partial
import io
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from task2_visual_servoing.control import observation_start as startup
from task2_visual_servoing.core import servo_bus
from task2_visual_servoing.core.kinematics import JOINTS
from task2_visual_servoing.scripts import run_task2_pick_stack as run
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus


class ObservationStartTest(unittest.TestCase):
    def setUp(self):
        self.cfg = run.load_config()
        self.kin = run.SO101Kinematics(self.cfg)
        self.bounds = self.kin.bounds
        # 193035-once-9nv1rjy9 首帧，另模拟已通电下的 5 / 3 tick 肩肘预紧。
        self.q = np.array([-34.77, 25.19, -18.99, 68.44, -113.98])
        self.bus = EncoderBus(self.q, gripper_tick=2146)
        self.bus.goal = self.bus.position.copy()
        self.bus.goal["shoulder_lift"] -= 5
        self.bus.goal["elbow_flex"] -= 3
        self.arm = self.bus.arm(self.cfg, self.kin)
        self.guard = partial(startup.check_observation_clearance, self.cfg, self.kin)
        self.resume = partial(self.arm.resume_open_pose, self.q, self.bounds, step_guard=self.guard)
        read = self.bus.read

        def register(name, motor, *, normalize):
            if name == "Acceleration":
                return 12
            if name == "Torque_Limit":
                return 220
            return read(name, motor, normalize=normalize)

        self.bus.read = register
        clock = SimpleNamespace(now=0., monotonic=lambda: clock.now, sleep=lambda s: setattr(clock, "now", clock.now+s))
        self.enterContext(patch.object(servo_bus, "time", clock))

    def path(self, q, gripper=2146, **kwargs):
        return startup.observation_path(self.cfg, self.kin, self.bounds, q, gripper, **kwargs)

    def test_recorded_low_starts_and_horizontal_arc(self):
        path = self.path(self.q)
        self.assertEqual([label for label, _ in path], ["Shoulder lift", "Startup lift", "Observation 1"])
        np.testing.assert_allclose(path[0][1] - self.q, [0., -15., 0., 0., 0.])
        self.assertAlmostEqual(self.kin.minimum_envelope_z_mm(path[0][1]), 116.86, places=2)
        # 19:32 / 19:41 专项复位的起点和 19:30 第 16 步的掉高均无足够自动启动净空。
        for q in ([-34.77, 25.19, -16., 69.14, -113.36], [-34.59, 25.01, -11.34, 63.25, -113.89],
                  [-34.77, 26.07, -18.64, 68.44, -113.98]):
            with self.subTest(q=q), self.assertRaisesRegex(ValueError, "too low"):
                self.path(np.array(q))
        with self.assertRaisesRegex(RuntimeError, "fully open"):
            self.path(self.q, 1940)
        edge = self.q.copy()
        edge[0] = -54.
        self.kin.check_step_safety(edge, edge)
        with self.assertRaisesRegex(ValueError, "workspace"):
            self.path(edge)

    def run_entry(self, gemini):
        args = run._arguments(["--pick-only", "--no-yolo-gate"])
        with (patch.object(run, "Gemini305Stream", return_value=gemini), patch.object(run, "WristCameraStream"),
              patch.object(run, "SO101ServoBus", return_value=self.arm), patch.object(self.arm, "connect"),
              patch.object(self.arm, "disconnect"), patch.object(self.arm, "read_joint_bounds", return_value=self.bounds),
              patch.object(self.arm, "configure_servo_mode", side_effect=AssertionError("rewrote preload")),
              redirect_stdout(io.StringIO())):
            run._run_live(self.cfg, self.kin, args)

    def test_live_entry_preserves_active_goal_until_shoulder_rises(self):
        log = []
        self.arm._motion_logger = log.append
        prior = self.arm._decode(self.bus.goal)[:5]
        pose_at_start = []

        def check_home(**_kwargs):
            pose_at_start.append(self.arm.motor_snapshot()[0][:5])
            raise RuntimeError("stop at plane check")

        gemini = Mock()
        gemini.start.side_effect = check_home
        with self.assertRaisesRegex(RuntimeError, "stop at plane check"):
            self.run_entry(gemini)
        np.testing.assert_allclose(pose_at_start[0], self.cfg["home_deg"], atol=.1)
        events = [r for r in log if r.get("label") == "M2.1 Shoulder lift"]
        np.testing.assert_allclose(events[0]["origin"][:5], prior, atol=.01)
        np.testing.assert_allclose(events[0]["ff"], np.zeros(5))
        sent = np.array([r["sent"] for r in events if r["event"] == "smooth_moving"])
        np.testing.assert_allclose(sent[0], prior, atol=.01)
        np.testing.assert_allclose(np.diff(sent[:, [0, 2, 3, 4]], axis=0), 0.)
        self.assertLessEqual(abs(np.diff(sent[:, 1])).max(), .35)
        self.assertTrue(np.all(np.diff(sent[:, 1]) <= 0.))
        self.assertTrue(all("gripper" not in ticks for reg, ticks in self.bus.writes[:len(sent)]
                            if reg == "Goal_Position"))

    def test_last_instant_goal_change_exits_without_brake_or_hold(self):
        quantize = self.arm._quantized_goal
        gemini = Mock()

        def changed(*args, **kwargs):
            result = quantize(*args, **kwargs)
            self.bus.goal["elbow_flex"] += 1
            return result

        with (patch.object(self.arm, "_quantized_goal", side_effect=changed),
              self.assertRaisesRegex(RuntimeError, "Goal_Position readback mismatch")):
            self.run_entry(gemini)
        self.assertFalse(self.arm._brake_applied)
        self.assertEqual(self.bus.writes, [])
        gemini.start.assert_not_called()

    def test_first_write_timeout_still_brakes_and_freezes(self):
        write = self.bus.sync_write
        failed = False

        def fail_once(*args, **kwargs):
            nonlocal failed
            if not failed:
                failed = True
                raise TimeoutError("first write timeout")
            write(*args, **kwargs)

        start = self.bus.position.copy()
        with (patch.object(self.bus, "sync_write", side_effect=fail_once),
              self.assertRaisesRegex(TimeoutError, "first write timeout")):
            self.run_entry(Mock())
        self.assertTrue(self.arm._brake_applied)
        self.assertIn(("Goal_Position", start), self.bus.writes)

    def test_shoulder_trim_never_changes_non_shoulder_ticks(self):
        prior, check = self.resume()
        path = self.path(self.q, prior=prior)[:1]
        initial = self.bus.goal.copy()
        write = self.bus.sync_write

        def biased(*args, **kwargs):
            write(*args, **kwargs)
            # 两轴均有超过微调死区的静差，允许微调 F2，禁止补偿 F3。
            self.bus.position["shoulder_lift"] += 5
            self.bus.position["elbow_flex"] = initial["elbow_flex"] + 4

        log = []
        self.arm._motion_logger = log.append
        with patch.object(self.bus, "sync_write", side_effect=biased):
            startup.execute_observation_path(self.cfg, self.kin, self.arm, self.bounds, path, lambda: False, check)
        self.assertGreater(log[-1]["trim_steps"], 0)
        for reg, ticks in self.bus.writes:
            self.assertEqual(reg, "Goal_Position")
            self.assertNotIn("gripper", ticks)
            for joint in JOINTS:
                if joint != "shoulder_lift":
                    self.assertEqual(ticks[joint], initial[joint])

    def test_unpowered_distant_changed_or_drifting_goal_never_resumed(self):
        self.bus.powered = False
        with self.assertRaisesRegex(RuntimeError, "powered"):
            self.resume()
        self.bus.powered = True
        with patch.dict(self.bus.goal, shoulder_lift=self.bus.goal["shoulder_lift"] - 20), self.assertRaises(ValueError):
            self.resume()
        with patch.dict(self.bus.position, wrist_roll=self.bus.position["wrist_roll"] - 3), self.assertRaisesRegex(
                RuntimeError, "Unstable"):
            self.resume()
        _, check = self.resume()
        self.bus.goal["elbow_flex"] += 1
        with self.assertRaisesRegex(RuntimeError, "Goal_Position readback mismatch"):
            check()
        self.assertEqual(self.bus.writes, [])

    def test_frozen_shoulder_brakes_before_elbow_or_wrist_motion(self):
        prior, check = self.resume()
        path = self.path(self.q, prior=prior)
        write = self.bus.sync_write
        start = self.bus.position.copy()

        def jam(*args, **kwargs):
            write(*args, **kwargs)
            self.bus.position.update(start)

        with patch.object(self.bus, "sync_write", side_effect=jam), self.assertRaisesRegex(RuntimeError, "diverged"):
            startup.execute_observation_path(self.cfg, self.kin, self.arm, self.bounds, path, lambda: False, check)
        self.assertTrue(self.arm._brake_applied)
        self.assertEqual(self.bus.writes[-1], ("Goal_Position", start))
        for reg, ticks in self.bus.writes[:-1]:
            if reg == "Goal_Position":
                np.testing.assert_allclose(self.arm._decode(ticks)[[0, 2, 3, 4]], prior[[0, 2, 3, 4]])

    def test_insufficient_lift_feedback_blocks_multi_axis_motion(self):
        prior, check = self.resume()
        arm = Mock()
        arm.motor_snapshot.return_value = self.arm.motor_snapshot()
        with self.assertRaisesRegex(RuntimeError, "feedback insufficient"):
            startup.execute_observation_path(self.cfg, self.kin, arm, self.bounds, self.path(self.q, prior=prior),
                                             lambda: False, check)
        arm.move_smooth_to.assert_called_once()

    def test_step_override_cannot_bypass_existing_limits(self):
        for step in (np.nan, self.bus.degrees_per_tick, 0., -1.):
            with self.subTest(step=step), self.assertRaisesRegex(ValueError, "max_step_deg"):
                self.arm.move_smooth_to(self.q, None, self.bounds, fine=True, max_step_deg=step)
        self.assertEqual(self.bus.writes, [])
        self.arm.move_smooth_to(self.q + [0., -5., 0., 0., 0.], None, self.bounds, fine=True, max_step_deg=1.)
        sent = np.array([self.arm._decode(ticks)[:len(JOINTS)]
                         for reg, ticks in self.bus.writes if reg == "Goal_Position"])
        self.assertLessEqual(abs(np.diff(sent, axis=0)).max(), self.cfg["motion"]["fine_step_deg"])


if __name__ == "__main__":
    unittest.main()
