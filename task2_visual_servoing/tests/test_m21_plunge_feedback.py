"""2026-12-20 19:33 静止块下探。保留实录关节样本，响应扰动仅作离线回归。"""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core import servo_bus
from task2_visual_servoing.core.kinematics import JOINTS, SO101Kinematics
from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus


class _PickEncoder(EncoderBus):
    """沿用离线 4096 tick 总线，给本次 F1/F2/F4/F5 的零点补半格。"""

    def __init__(self, q):
        super().__init__(q, gripper_tick=2150)
        for i, name in enumerate(JOINTS):
            self.position[name] = self.goal[name] = round(q[i]/self.degrees_per_tick + self._zero(i))

    @staticmethod
    def _zero(i):
        return 2050.5 if i in (0, 1, 3, 4) else 2050.

    def _normalize(self, values):
        return super()._normalize({i: tick - self._zero(i) + 2050 for i, tick in values.items()})

    def _unnormalize(self, values):
        return super()._unnormalize({i: q + (self._zero(i)-2050)*self.degrees_per_tick
                                     for i, q in values.items()})


class PlungeFeedbackTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        tick = EncoderBus.degrees_per_tick
        # 193347-once-yf96zhff 的 sample_id=207、smooth_start 与 guards.jsonl 末帧。
        cls.start = np.array([-393.5, 280.5, -226., 784.5, -1295.5]) * tick
        cls.lock = cls.start - [0., 0., 0., 0., 5*tick]
        cls.previous = cls.start + np.array([-5., -45., -6., -6., 3.]) * tick
        cls.last = cls.start + np.array([0., 0., 80., -59., 0.]) * tick
        cls.tcp = cls.kin.forward_tcp(cls.lock)[:3, 3]
        machine = _pick_machine(cls.cfg, cls.kin, cls.kin.bounds, False)
        machine.grasp_tilt_deg = 25.  # 固定实录按视野选中的分支，排除本次未回放的相机。
        cls.path = machine._plan_plunge(cls.tcp, 20.438, cls.lock, 1.728)

    def setUp(self):
        self.now = 0.
        clock = SimpleNamespace(monotonic=lambda: self.now, sleep=self.advance)
        self.enterContext(patch.object(servo_bus, "time", clock))
        self.bus = _PickEncoder(self.start)
        self.arm = self.bus.arm(self.cfg, self.kin)
        self.events = []
        self.arm._motion_logger = self.events.append

    def advance(self, duration):
        self.now += duration

    def plunge(self, **kwargs):
        self.arm.move_smooth_to(self.path[-1], None, self.kin.bounds, fine=True,
                                via_deg=self.path[:-1], plunge_xy_mm=self.tcp[:2], **kwargs)

    def moves(self):
        return [e for e in self.events if e["event"] == "smooth_moving"]

    def test_measured_tilt_and_ideal_encoder(self):
        self.assertAlmostEqual(self.path[0][1], 23.98, delta=.02)
        np.testing.assert_allclose(self.path[-1], [-34.91, 24.52, -.41, 47.49, -113.37], atol=.01)
        self.plunge()
        self.assertLess(max(e["plunge_xy_error_mm"] for e in self.moves()), .6)
        self.assertEqual(self.events[-1]["event"], "smooth_done")

    def test_vertical_pick_and_far_reach_fallback(self):
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine._plan_plunge(self.tcp, 20.438, self.lock, 1.728)
        self.assertEqual(machine.last_grasp_tilt_deg, 10.)  # 此处只核对几何，不模拟相机。
        seed = self.kin.topdown_ik(np.array([228., -35., 103.6]), 20., 8., seed=np.array(self.cfg["home_deg"]))
        q = self.kin.topdown_ik(np.array([221., -40., 62.6]), 25., 8., seed=seed)
        tcp = self.kin.forward_tcp(q)[:3, 3]
        for tilt in (0., 5.):
            with self.subTest(tilt=tilt):
                machine.grasp_tilt_deg = tilt
                machine.grasp_tilt_fallbacks_deg = ()
                path = machine._plan_plunge(tcp, 19.6, q, 8.)
                arm = _PickEncoder(q).arm(self.cfg, self.kin)
                self.events.clear()
                arm._motion_logger = self.events.append
                arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                                   via_deg=path[:-1], plunge_xy_mm=tcp[:2])
                self.assertLess(max(e["plunge_xy_error_mm"] for e in self.moves()), .6)
                self.assertEqual(self.events[-1]["event"], "smooth_done")

    def test_stuck_shoulder_and_delayed_elbow(self):
        # 合成压力条件：F2 固定，其他轴保留起点静差，延迟两拍后跟随。
        self.arm._last_sent_q = self.previous.copy()
        initial = self.bus.position.copy()
        history = []

        def write(register, values, **kwargs):
            EncoderBus.sync_write(self.bus, register, values, **kwargs)
            history.append(values)
            for name, bias in zip(JOINTS, (5, 45, 6, 6, -3), strict=True):
                self.bus.position[name] = (initial[name] if len(history) <= 2 or name == JOINTS[1]
                                           else history[-3][name] + bias)

        self.bus.sync_write = write
        self.plunge()
        self.assertEqual(self.events[0]["origin"], self.events[0]["actual"])
        self.assertLess(max(e["plunge_xy_error_mm"] for e in self.moves()), 2.)
        self.assertLess(max(abs(e["plunge_z_error_mm"]) for e in self.moves()), 2.)
        commands = np.vstack([self.previous, *(self.arm._decode(t)[:5] for t in history)])
        self.assertLessEqual(np.max(abs(np.diff(commands, axis=0))), self.cfg["motion"]["fine_step_deg"])
        self.assertEqual(self.events[-1]["event"], "smooth_done")
        actual = self.arm.motor_snapshot()[0][:5]
        self.assertAlmostEqual(actual[1], self.start[1])
        self.assertTrue(self.arm._hold_settled_preload(actual, actual, self.kin.bounds, None))

    def test_pause_rechecks_visibility_before_writing_and_recovers(self):
        for stale in (True, False):
            with self.subTest(stale=stale):
                self.events.clear()
                self.bus = _PickEncoder(self.start)
                self.arm.robot.bus = self.bus

                def disturb():
                    if not self.moves():
                        self.bus.position[JOINTS[0]] += 8  # 约 3.6 mm，低于硬停止线。
                    return False

                if stale:
                    with self.assertRaisesRegex(servo_bus.MotionCanceled, "expired"):
                        self.plunge(check_cancel=disturb, before_write_cancel=lambda: True)
                    self.assertEqual(self.moves(), [])
                    self.assertEqual(self.events[-1]["event"], "freeze")
                else:
                    self.plunge(check_cancel=disturb)
                    first = self.moves()[0]
                    self.assertTrue(first["plunge_paused"])
                    self.assertEqual(first["step"], 0)
                    self.assertLess(first["sent"][0], self.start[0])
                    self.assertEqual(self.events[-1]["event"], "smooth_done")

    def test_shoulder_sag_pauses_before_xy_limit(self):
        ref = self.path[3]
        feedback = servo_bus._PlungeFeedback(self.kin, self.tcp[:2], 5., ref, ref, 3.)
        for sign in (-1., 1.):
            actual = ref + np.array([0., sign * 1.75, 0., 0., 0.])
            self.assertGreater(abs(self.kin.forward_tcp(actual)[2, 3] - self.kin.forward_tcp(ref)[2, 3]), 7.)
            paused, _, error, dz = feedback.update(ref, actual, self.now)
            self.assertLess(sign * dz, -7.)
            self.assertLess(error, 3.)
            self.assertTrue(paused)

    def test_static_z_error_blocks_settling_even_within_joint_tolerance(self):
        # 肩轴只偏约一度，仍可能让 TCP 低于目标四毫米。微调后实测不变，不能放行闭爪。
        low = _PickEncoder(self.path[-1])
        low.position["shoulder_lift"] += 11

        def sag_at_end():
            if self.moves() and self.moves()[-1]["step"] == self.events[0]["steps"]:
                self.bus.position.update(low.position)
            return False

        with self.assertRaisesRegex(RuntimeError, "failed to settle"):
            self.plunge(check_cancel=sag_at_end)
        self.assertEqual(self.events[-1]["event"], "freeze")

    def test_recorded_violation_freezes_even_after_guard_snapshot(self):
        error = np.linalg.norm(self.kin.forward_tcp(self.last)[:2, 3] - self.tcp[:2])
        self.assertAlmostEqual(error, 5.055018, places=5)

        def disturb():
            self.bus.position.update(_PickEncoder(self.last).position)
            return False  # 上层尚未看到最新反馈。

        with self.assertRaisesRegex(servo_bus.MotionCanceled, "5.055"):
            self.plunge(check_cancel=disturb)
        self.assertEqual(self.moves(), [])
        self.assertEqual(self.events[-1]["event"], "freeze")
        np.testing.assert_allclose(self.arm.motor_snapshot()[0][:5], self.last)

    def test_stalled_arm_cannot_accumulate_unbounded_preload(self):
        self.bus.sync_write = lambda *args, **kwargs: None
        with self.assertRaisesRegex(RuntimeError, "failed to recover"):
            self.plunge()
        self.assertTrue(self.moves()[-1]["plunge_paused"])
        self.assertEqual(self.events[-1]["event"], "freeze")
        for row in self.moves():
            self.assertLessEqual(max(abs(np.array(row["sent"]) - row["intended"])), 3.5)

    def test_streaming_four_degree_gravity_preload_neither_collapses_nor_drops_at_closure(self):
        # 复现 205521 实机流式末拍：肩轴带 -45 tick (-3.96°) 重力静差预紧，且真实 P 控制随 Goal 动态下垂。
        self.arm._last_sent_q = self.previous.copy()
        biases = (5, 45, 6, 6, -3)
        history = []

        def write(register, values, **kwargs):
            EncoderBus.sync_write(self.bus, register, values, **kwargs)
            if register == "Goal_Position" and JOINTS[1] in values:
                history.append(dict(self.bus.goal))
                ref = history[-2] if len(history) >= 2 else history[-1]
                for name, bias in zip(JOINTS, biases, strict=True):
                    self.bus.position[name] = ref[name] + bias

        for name, bias in zip(JOINTS, biases, strict=True):
            self.bus.goal[name] = self.bus.position[name] - bias
        self.bus.sync_write = write
        self.plunge()
        self.assertLess(max(e["plunge_xy_error_mm"] for e in self.moves()), 1.2)
        self.assertEqual(self.events[-1]["event"], "smooth_done")
        actual = self.arm.motor_snapshot()[0][:5]
        for settle_row in (e for e in self.events if e["event"] == "smooth_settling"):
            self.assertLessEqual(np.max(np.abs(np.array(settle_row["actual"][:5]) - settle_row["sent"])),
                                 servo_bus.PLUNGE_PRELOAD_TOL_DEG)
        self.assertTrue(self.arm._hold_settled_preload(self.path[-1], actual, self.kin.bounds, None))
        # 下一次常规平滑运动消费掉本次下探预紧后，恢复默认 3.5° 门限。
        lift_target = self.path[-1] + np.array([0., -4., -4., 0., 0.])
        self.arm.move_smooth_to(lift_target, None, self.kin.bounds, fine=True)
        self.assertEqual(self.arm._last_settled_tol_deg, servo_bus.PRELOAD_GOAL_TOL_DEG)


if __name__ == "__main__":
    unittest.main()
