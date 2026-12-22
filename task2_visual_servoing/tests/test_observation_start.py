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
              redirect_stdout(io.StringIO())):
            run._run_live(self.cfg, self.kin, args)

    def test_unrestricted_init_opens_closed_gripper_first_then_returns_home_from_low_out_of_workspace(self):
        # 模拟低位 + 工作区边界外 + 夹爪闭合疑似持物 + 未上力矩：必须无拦截完成“先原地开爪 -> 再两段回观察位 1”。
        edge_low = self.q.copy()
        edge_low[0] = -54.0
        edge_low[2] = -16.0  # 低于自动启动净空
        bus = EncoderBus(edge_low, gripper_tick=1816)
        bus.powered = False
        self.arm = bus.arm(self.cfg, self.kin)
        log = []
        self.arm._motion_logger = log.append
        pose_at_start = []

        def check_home(**_kwargs):
            pose_at_start.append(self.arm.motor_snapshot())
            raise RuntimeError("stop at plane check")

        gemini = Mock()
        gemini.start.side_effect = check_home
        with self.assertRaisesRegex(RuntimeError, "stop at plane check"):
            self.run_entry(gemini)

        actual, ticks = pose_at_start[0]
        np.testing.assert_allclose(actual[:5], self.cfg["home_deg"], atol=self.cfg["motion"]["fine_settle_deg"])
        self.assertLessEqual(abs(ticks["gripper"] - self.cfg["gripper_ticks"]["open_tick"]), 15)

        # 验证动作顺序：先完成原地张爪（期间不改写五轴目标），随后两段平滑回 home_deg。
        events = [r["event"] for r in log]
        self.assertIn("init_gripper_start", events)
        self.assertIn("init_gripper_done", events)
        self.assertIn("smooth_start", events)
        self.assertLess(events.index("init_gripper_done"), events.index("smooth_start"))
        goal_writes = [vals for reg, vals in bus.writes if reg == "Goal_Position"]
        # 跳过 configure_servo_mode 的首条 6 轴当前位置保持指令，后续开爪阶段只能写 gripper。
        first_arm_move_idx = next(
            i for i, vals in enumerate(goal_writes[1:], 1) if any(j in vals for j in JOINTS)
        )
        open_writes = goal_writes[1:first_arm_move_idx]
        self.assertGreater(len(open_writes), 0)
        self.assertTrue(all(set(vals.keys()) == {"gripper"} for vals in open_writes))
        self.assertEqual(open_writes[-1]["gripper"], self.cfg["gripper_ticks"]["open_tick"])
        # 五轴运动单步严格限速。
        arm_moves = [r["sent"] for r in log if r.get("event") == "smooth_moving"]
        self.assertGreater(len(arm_moves), 5)
        self.assertLessEqual(abs(np.diff(np.asarray(arm_moves), axis=0)).max(),
                             self.cfg["motion"]["fine_step_deg"] + 1e-6)

    def test_unrestricted_init_converges_monotonically_from_outside_soft_bounds(self):
        outside = np.asarray(self.cfg["home_deg"], dtype=float).copy()
        outside[4] = -15.0  # 超出 joint_max_deg[4] = -20.0，但在校准 tick 范围内
        bus = EncoderBus(outside, gripper_tick=1820)
        arm = bus.arm(self.cfg, self.kin)
        res = startup.initialize_observation_start(self.cfg, self.kin, arm, self.bounds)
        np.testing.assert_allclose(res["actual_deg"], self.cfg["home_deg"], atol=self.cfg["motion"]["fine_settle_deg"])
        self.assertLessEqual(abs(res["gripper_tick"] - self.cfg["gripper_ticks"]["open_tick"]), 15)
        self.assertTrue(res["gripper_moved"])
        self.assertTrue(res["moved"])

    def test_unrestricted_init_freezes_on_tracking_divergence_or_cancel(self):
        bus = EncoderBus(self.q, gripper_tick=1818)
        arm = bus.arm(self.cfg, self.kin)
        write = bus.sync_write
        start_pos = bus.position.copy()

        def jam(reg, values, *, normalize):
            write(reg, values, normalize=normalize)
            if reg == "Goal_Position" and any(j in values for j in JOINTS):
                for j in JOINTS:
                    bus.position[j] = start_pos[j]

        with patch.object(bus, "sync_write", side_effect=jam), self.assertRaisesRegex(
                (RuntimeError, ValueError), "diverged|differs from feedback"):
            startup.initialize_observation_start(self.cfg, self.kin, arm, self.bounds)
        self.assertTrue(arm._brake_applied)
        self.assertTrue(arm.freeze_confirmed)

        # 取消信号必须在写运动前/中途立刻中断并冻结。
        bus2 = EncoderBus(self.q, gripper_tick=1818)
        arm2 = bus2.arm(self.cfg, self.kin)
        calls = {"n": 0}

        def cancel_after_open():
            calls["n"] += 1
            return calls["n"] > 3

        with self.assertRaises(servo_bus.MotionCanceled):
            startup.initialize_observation_start(self.cfg, self.kin, arm2, self.bounds, poll=cancel_after_open)
        self.assertTrue(arm2._brake_applied)
        self.assertTrue(arm2.freeze_confirmed)

    def test_init_only_mode_skips_cameras_and_rejects_conflicting_flags(self):
        import io as _io
        from contextlib import redirect_stderr
        for bad in (
            ["--init-only", "--pick-only"],
            ["--init-only", "--m22-only"],
            ["--init-only", "--dry-run"],
            ["--init-only", "--track-only"],
            ["--init-only", "--sync-frames", "--motion-log", "/tmp/x.jsonl"],
        ):
            with self.subTest(bad=bad), redirect_stderr(_io.StringIO()), self.assertRaises(SystemExit):
                run._arguments(bad)

        bus = EncoderBus(self.q, gripper_tick=1816)
        arm = bus.arm(self.cfg, self.kin)
        with (patch.object(run, "Gemini305Stream", side_effect=AssertionError("should not open Gemini")),
              patch.object(run, "WristCameraStream", side_effect=AssertionError("should not open wrist")),
              patch.object(run, "YoloBlueGate", side_effect=AssertionError("should not load YOLO")),
              patch.object(run, "SO101ServoBus", return_value=arm),
              patch.object(arm, "connect"),
              patch.object(arm, "disconnect") as disc,
              patch.object(arm, "read_joint_bounds", return_value=self.bounds),
              redirect_stdout(_io.StringIO())):
            rc = run.main(["--init-only"])
        self.assertEqual(rc, 0)
        disc.assert_called_once_with()
        actual, ticks = arm.motor_snapshot()
        np.testing.assert_allclose(actual[:5], self.cfg["home_deg"], atol=self.cfg["motion"]["fine_settle_deg"])
        self.assertLessEqual(abs(ticks["gripper"] - self.cfg["gripper_ticks"]["open_tick"]), 15)

    def test_m22_only_never_runs_unrestricted_init(self):
        bus = EncoderBus(self.q, gripper_tick=1818)
        arm = bus.arm(self.cfg, self.kin)
        with (patch.object(run, "initialize_observation_start", side_effect=AssertionError("must skip init")),
              patch.object(run, "Gemini305Stream"),
              patch.object(run, "SO101ServoBus", return_value=arm),
              patch.object(arm, "connect"),
              patch.object(arm, "disconnect"),
              patch.object(arm, "read_joint_bounds", return_value=self.bounds),
              patch.object(run, "_run_stack", side_effect=RuntimeError("reached stack")),
              patch.object(run._LiveArm, "holding_ok", return_value=True),
              patch.object(arm, "configure_servo_mode") as cfg_mode,
              redirect_stdout(io.StringIO()),
              self.assertRaisesRegex(RuntimeError, "reached stack")):
            run._run_live(self.cfg, self.kin, run._arguments(["--m22-only"]))
        cfg_mode.assert_called_once_with(self.cfg["motion"]["acceleration"], preserve_gripper_goal=True)

    def test_calibration_and_m21_scripts_support_unrestricted_init(self):
        from task2_visual_servoing.scripts import calibrate_wrist_handeye as handeye
        from task2_visual_servoing.scripts import calibrate_wrist_latency as latency
        from task2_visual_servoing.scripts import run_m21_ibvs_pick as m21

        # 1) calibrate_wrist_handeye init
        bus1 = EncoderBus(self.q, gripper_tick=1816)
        arm1 = bus1.arm(self.cfg, self.kin)
        with (patch.object(handeye, "SO101ServoBus", return_value=arm1),
              patch.object(arm1, "connect"), patch.object(arm1, "disconnect"),
              patch.object(arm1, "read_joint_bounds", return_value=self.bounds),
              redirect_stdout(io.StringIO())):
            self.assertEqual(handeye.main(["init"]), 0)
        actual1, ticks1 = arm1.motor_snapshot()
        np.testing.assert_allclose(actual1[:5], self.cfg["home_deg"], atol=self.cfg["motion"]["fine_settle_deg"])
        self.assertLessEqual(abs(ticks1["gripper"] - self.cfg["gripper_ticks"]["open_tick"]), 15)

        # 2) calibrate_wrist_latency --init-only
        bus2 = EncoderBus(self.q, gripper_tick=1816)
        arm2 = bus2.arm(self.cfg, self.kin)
        with (patch.object(latency, "SO101ServoBus", return_value=arm2),
              patch.object(arm2, "connect"), patch.object(arm2, "disconnect"),
              patch.object(arm2, "read_joint_bounds", return_value=self.bounds),
              redirect_stdout(io.StringIO())):
            self.assertEqual(latency.main(["--init-only"]), 0)
        actual2, ticks2 = arm2.motor_snapshot()
        np.testing.assert_allclose(actual2[:5], self.cfg["home_deg"], atol=self.cfg["motion"]["fine_settle_deg"])
        self.assertLessEqual(abs(ticks2["gripper"] - self.cfg["gripper_ticks"]["open_tick"]), 15)

        # 3) run_m21_ibvs_pick --init-only
        bus3 = EncoderBus(self.q, gripper_tick=1816)
        arm3 = bus3.arm(self.cfg, self.kin)
        with (patch.object(m21, "Gemini305Stream"), patch.object(m21, "WristCameraStream"),
              patch.object(m21, "SO101ServoBus", return_value=arm3),
              patch.object(arm3, "connect"), patch.object(arm3, "disconnect"),
              patch.object(arm3, "read_joint_bounds", return_value=self.bounds),
              redirect_stdout(io.StringIO())):
            self.assertEqual(m21.main(["--init-only"]), 0)
        actual3, ticks3 = arm3.motor_snapshot()
        np.testing.assert_allclose(actual3[:5], self.cfg["home_deg"], atol=self.cfg["motion"]["fine_settle_deg"])
        self.assertLessEqual(abs(ticks3["gripper"] - self.cfg["gripper_ticks"]["open_tick"]), 15)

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
