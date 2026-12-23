"""2026-12-20 19:33 静止块下探。保留实录关节样本，响应扰动仅作离线回归。"""

from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core import servo_bus
from task2_visual_servoing.core.kinematics import JOINTS, SO101Kinematics
from task2_visual_servoing.scripts.replay_static_pick import PickEncoder as _PickEncoder
from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus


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
        cls.final_z = float(cls.tcp[2] - 42.4)
        machine = _pick_machine(cls.cfg, cls.kin, cls.kin.bounds, False)
        machine.grasp_tilt_deg = 25.  # 固定实录按视野选中的分支，排除本次未回放的相机。
        cls.path = machine._plan_plunge(cls.tcp, cls.final_z, cls.lock, 1.728)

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
        self.assertAlmostEqual(self.path[0][1], 24.25, delta=.02)
        np.testing.assert_allclose(self.path[-1], [-34.88, 25.67, -2.67, 49.50, -114.53], atol=.02)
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

    def test_static_single_pick_uses_shorter_far_reach_path_without_changing_stack(self):
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, pick_only=True)
        path = machine._plan_plunge(self.tcp, 20.438, self.lock, 1.728)
        self.assertEqual(machine.last_grasp_tilt_deg, 15.)
        self.assertEqual(machine.lift_inset_mm, 0.)
        self.assertLess(max(abs(np.diff(np.vstack([self.lock, *path, *machine._lift_path])[:, 4]))), 45.)
        self.assertEqual(self.cfg["m22_stack"]["pick_grasp_tilt_fallbacks_deg"], [5., 10., 15., 20., 25.])
        dynamic = dict(self.cfg, state_machine=dict(self.cfg["state_machine"], check_plunge_shift=True))
        guarded = _pick_machine(dynamic, self.kin, self.kin.bounds, False, pick_only=True)
        self.assertEqual(guarded.grasp_tilt_fallbacks_deg, (5., 10., 15., 20., 25.))

    def far_lift(self):
        # 222217 首次悬停实测起点（历史 18 mm 吃深夹取），以下预抓位由空爪响应模型闭环产生。
        q = np.array([-497.5, 513.5, -632., 947.5, -1437.5]) * EncoderBus.degrees_per_tick
        tcp = self.kin.forward_tcp(q)[:3, 3]
        cfg = dict(self.cfg, state_machine=dict(self.cfg["state_machine"], grasp_depth_mm=18.))
        machine = _pick_machine(cfg, self.kin, self.kin.bounds, False, table_z_mm=-1.215, pick_only=True)
        path = machine._plan_plunge(tcp, 20.785, q, 87.757896)
        self.assertEqual(machine.last_grasp_tilt_deg, 20.)
        self.assertEqual(machine.lift_inset_mm, 20.)
        return machine, path[-1]

    def test_far_lift_stays_over_grasp_until_clear_and_does_not_bypass_guard(self):
        machine, grasp = self.far_lift()
        tcp = np.array([self.kin.forward_tcp(q, self.kin.tcp_offset_mm)[:3, 3]
                        for q in (grasp, *machine._lift_path)])
        np.testing.assert_allclose(tcp[1:3, :2] - tcp[0, :2], 0., atol=.02)
        np.testing.assert_allclose(tcp[1:3, 2] - tcp[0, 2], [12., 55.], atol=.01)
        self.assertAlmostEqual(tcp[-1, 2], 38.785 + 65., delta=.01)
        shoulder = self.kin.forward_chain(grasp)[0][0, :2, 3]
        reach = np.linalg.norm(tcp[:, :2] - shoulder, axis=1)
        self.assertAlmostEqual(reach[0] - reach[-1], 20., delta=.01)

        checked = self.kin.check_carried_cube_clearance

        def veto_inset(a, b, bottom, floor, **kwargs):
            if floor >= 38.78:
                raise ValueError("obstructed")
            checked(a, b, bottom, floor, **kwargs)

        with patch.object(self.kin, "check_carried_cube_clearance", side_effect=veto_inset):
            with self.assertRaisesRegex(ValueError, "obstructed"):
                machine._plan_closed_lift(grasp, 20., 87.757896, 20.785)
        self.assertEqual(machine.lift_inset_mm, 0.)
        machine.check_plunge_shift = True
        with self.assertRaisesRegex(ValueError, "No safe"):
            machine._plan_closed_lift(grasp, 20., 87.757896, 20.785)

    def test_lift_preload_keeps_grip_checks_new_segments_and_limits_steps(self):
        machine, grasp = self.far_lift()
        bus = _PickEncoder(grasp)
        bus.position["gripper"] = 1818
        arm = bus.arm(self.cfg, self.kin)
        arm._motion_logger = self.events.append
        start = arm.motor_snapshot()[0][:5]
        lead = start.copy()
        lead[2] = arm._gravity_goal(start, "up", 3.5)[2]
        args = (machine._lift_path[-1], None, self.kin.bounds)
        kwargs = dict(fine=True, via_deg=machine._lift_path[:-1], z_dir="up",
                      preserve_gripper_goal=True, lift_preload=True)
        with self.assertRaisesRegex(ValueError, "guarded lift"):
            arm.move_smooth_to(*args, **kwargs)

        def veto_lead(a, b):
            if np.allclose(b, lead):
                raise ValueError("blocked preload")

        with self.assertRaisesRegex(ValueError, "blocked preload"):
            arm.move_smooth_to(*args, step_guard=veto_lead, **kwargs)
        self.assertEqual(bus.writes, [])
        arm.move_smooth_to(*args, step_guard=lambda a, b: None, **kwargs)
        self.assertEqual(self.events[0]["lift_preload"], "elbow")
        self.assertTrue(all("gripper" not in v for _, v in bus.writes))
        self.assertEqual(self.events[-1]["event"], "smooth_done")
        sent = np.vstack([start, *(e["sent"] for e in self.moves())])
        self.assertLessEqual(np.max(abs(np.diff(sent, axis=0))), self.cfg["motion"]["fine_step_deg"] + .01)
        # 过路点时 F2 仍沿用渐增补偿，只有 F3 直接按上行预紧轨迹执行。
        intended = np.array([e["intended"] for e in self.moves()])
        nearest = np.argmin(np.max(abs(intended - lead), axis=1))
        np.testing.assert_allclose(intended[nearest], lead, atol=.12)
        u = (nearest + 1) / len(intended)
        scale = u**3 * (10. + u * (-15. + 6.*u))
        ff = np.asarray(self.events[0]["ff"])
        ff[2] = 0.
        np.testing.assert_allclose(sent[nearest+1], intended[nearest]+scale*ff, atol=.06)

    def test_near_tilt_limit_prefers_inset_but_retains_a_clear_vertical_solution(self):
        # 22:22 五轴响应扰动（18 mm 深抓基线），原位抬升仍能求解，但终点贴近 28.5° 容差边缘。
        q = np.array([-43.66722, 60.97716, -67.23533, 86.46623, -127.2541])
        cfg = dict(self.cfg, state_machine=dict(self.cfg["state_machine"], grasp_depth_mm=18.))
        machine = _pick_machine(cfg, self.kin, self.kin.bounds, False, table_z_mm=-1.215)
        args = (q, 15., 87.76, 20.785)
        path = machine._plan_closed_lift(*args)
        self.assertEqual(machine.lift_inset_mm, 20.)
        self.assertAlmostEqual(np.rad2deg(self.kin.tilt_and_jacobian(path[-1])[0]), 25., delta=.1)
        original = self.kin.check_carried_cube_clearance

        def no_inset(a, b, bottom, floor, **kwargs):
            if floor >= 38.78:
                raise ValueError("inset blocked")
            original(a, b, bottom, floor, **kwargs)

        with patch.object(self.kin, "check_carried_cube_clearance", side_effect=no_inset):
            straight = machine._plan_closed_lift(*args)
        self.assertEqual(machine.lift_inset_mm, 0.)
        self.assertEqual(len(straight), 2)
        self.assertAlmostEqual(np.rad2deg(self.kin.tilt_and_jacobian(straight[-1])[0]), 28.17, delta=.1)

    def test_linked_lift_preloads_shoulder_before_elbow_and_does_not_double_compensate(self):
        # 19:33 第一组 10° 联动回放，F4 触顶。前两行是模型到位读数和已发目标。
        tick = EncoderBus.degrees_per_tick
        start = np.array([-394.5, 660.5, -710., 1019.5, -1302.5]) * tick
        previous = np.array([-403.5, 645.5, -737., 1023.5, -1302.5]) * tick
        first = np.array([-34.6324, 53.6324, -59.1423, 90., -114.2814])
        target = np.array([-34.1888, 32.5963, -49.4227, 90., -112.6726])
        bus = _PickEncoder(start)
        bus.goal.update(bus.ticks(previous))
        bus.position["gripper"] = 1818
        arm = bus.arm(self.cfg, self.kin)
        arm._last_settled_goal = (previous, start)
        arm._motion_logger = self.events.append
        checked = []
        arm.move_smooth_to(target, None, self.kin.bounds, fine=True, via_deg=(first,), z_dir="up",
                           preserve_gripper_goal=True, step_guard=lambda a, b: checked.append(b.copy()),
                           lift_preload=True)
        self.assertEqual(self.events[0]["lift_preload"], "shoulder")
        self.assertEqual(self.events[-1]["event"], "smooth_done")
        sent = np.asarray([e["sent"] for e in self.moves()])
        # 肘预紧开始卸除时，肩轴已经建立 35 tick 前馈，F6 从未改写。
        elbow = np.flatnonzero(sent[:, 2] > previous[2] + tick/2)[0]
        self.assertLessEqual(sent[elbow, 1], start[1] - 34*tick)
        self.assertFalse(any("gripper" in values for _, values in bus.writes))
        self.assertTrue(any(abs(q[1] - first[1] + 35*tick) < .001 for q in checked))
        self.assertAlmostEqual(sent[-1, 1], target[1] - 35*tick, delta=tick)
        self.assertAlmostEqual(self.events[-1]["actual"][1], target[1], delta=.55)

    def test_lift_wrist_waits_for_actual_shoulder_and_elbow_motion(self):
        # 样本 207 的持物回放。两轴卡住时，即使名义路点已开始抬升，腕部仍须等待。
        start = np.array([-34.95, 27.30, -5.54, 52., -113.71])
        previous = np.array([-35.74, 26.51, -5.63, 52.35, -114.15])
        bus = _PickEncoder(start)
        arm = bus.arm(self.cfg, self.kin)
        self._install_stiction_plant(bus, arm, start, previous, frozen_axes=(1, 2))
        bus.position["gripper"] = 1818
        arm._last_settled_goal = (previous, start)
        arm._motion_logger = self.events.append
        m = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=-1.562)
        path = m._plan_closed_lift(start, 22.81, 1.728, 20.438)
        with self.assertRaises(servo_bus.MotionCanceled):
            arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True, via_deg=path[:-1], z_dir="up",
                               preserve_gripper_goal=True, step_guard=lambda a, b: None, lift_preload=True,
                               check_cancel=lambda: len(self.moves()) >= 45)
        self.assertGreater(max(e["intended"][3] for e in self.moves()), previous[3]+.5)
        self.assertLessEqual(max(e["sent"][3] for e in self.moves()), previous[3]+bus.degrees_per_tick)
        self.assertTrue(arm.freeze_confirmed)

    def test_grip_samples_show_load_confirmation_without_changing_close_duration(self):
        self.bus.position["gripper"] = 1818
        self.bus.load = self.cfg["gripper_ticks"]["min_holding_load"]
        write = self.bus.sync_write

        def held(register, values, **kwargs):
            write(register, values, **kwargs)
            self.bus.position["gripper"] = 1818

        with patch.object(self.bus, "sync_write", side_effect=held):
            result = self.arm.close_gripper_and_verify(self.start, self.kin.bounds)
        self.assertEqual(result, (True, 1818, self.bus.load))
        samples = [e for e in self.events if e["event"] == "grip_sample"]
        self.assertEqual([e["command_tick"] for e in samples], [1802] + [1792] * 7)
        self.assertEqual([e["loaded_frames"] for e in samples], [0, 1, 2, 3, 4, 5, 6, 7])
        self.assertFalse(samples[0]["settled"])
        self.assertTrue(all(e["settled"] for e in samples[1:]))
        self.assertAlmostEqual(samples[-1]["post_goal_s"], 0.15, places=6)
        self.assertEqual([round(e["elapsed_s"], 6) for e in samples], [round(.025 * i, 6) for i in range(8)])

    def test_stuck_shoulder_and_delayed_elbow(self):
        # 合成压力条件：F2 固定，其他轴保留起点静差，延迟两拍后跟随（36 mm 下探使冻肩 Z 差留在 3.5 mm 暂停门限内）。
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
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine.grasp_tilt_deg = 25.
        short_path = machine._plan_plunge(self.tcp, float(self.tcp[2] - 36.0), self.lock, 1.728)
        self.arm.move_smooth_to(short_path[-1], None, self.kin.bounds, fine=True,
                                via_deg=short_path[:-1], plunge_xy_mm=self.tcp[:2])
        self.assertEqual(self.events[0]["origin"], self.events[0]["actual"])
        self.assertLess(max(e["plunge_xy_error_mm"] for e in self.moves()), 2.)
        self.assertLess(max(abs(e["plunge_z_error_mm"]) for e in self.moves()), 2.5)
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

    def test_plunge_pause_boundary_is_independent_of_closure(self):
        ref = self.path[3]
        tcp = self.kin.forward_tcp(ref)[:3, 3]
        self.assertEqual(servo_bus.PLUNGE_Z_TOL_MM, 3.)
        for sign in (-1., 1.):
            for gap, expected in ((3.34, False), (3.499, False), (3.5, True), (3.501, True)):
                with self.subTest(dz=sign * gap):
                    # 固定关节和 XY，只改变参考点高度。
                    fb = servo_bus._PlungeFeedback(self.kin, tcp[:2], 5., ref, ref, 3.)
                    transform = self.kin.forward_tcp(ref).copy()
                    transform[2, 3] -= sign * gap
                    with patch.object(self.kin, "forward_tcp", return_value=transform):
                        paused, _, _, dz = fb.update(ref, ref, self.now)
                    self.assertAlmostEqual(dz, sign * gap)
                    self.assertEqual(paused, expected)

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

    def _plunge_with_stiction(self, offsets, *, release_after=None, drift_at_confirmation=False):
        """只在轨迹末步之后模拟静摩擦，保留总线量化、写前保护和冷却时钟。"""
        target = self.bus.ticks(self.path[-1])
        held = target.copy()
        for joint, ticks in offsets.items():
            held[joint] += ticks
        writes_before_trim = None
        third_trim_s = None

        def feedback():
            nonlocal writes_before_trim, third_trim_s
            if writes_before_trim is None:
                if not self.events or self.events[-1].get("step") != self.events[0]["steps"]:
                    return False
                writes_before_trim = len(self.bus.writes)
            trim_count = len(self.bus.writes) - writes_before_trim
            if release_after is not None and trim_count >= release_after:
                self.bus.position.update(target)
                return False
            self.bus.position.update(held)
            if drift_at_confirmation and trim_count == 3:
                if third_trim_s is None:
                    third_trim_s = self.now
                if self.now - third_trim_s >= .15:
                    self.bus.position["wrist_roll"] += 1
            return False

        self.plunge(check_cancel=feedback)
        return self.events[-1]

    def test_plunge_waits_for_elbow_motion_inside_deadband_to_stop(self):
        # 22:01 的末四拍在关节容差内，但肘轴仍在单向运动。每拍一格也要检查整窗。
        feedback = iter((2, 1, 0, -1, -1, -1, -1))
        target = self.bus.ticks(self.path[-1])
        reads = []

        def creeping_elbow():
            if reads or (self.events and self.events[-1].get("step") == self.events[0]["steps"]):
                reads.append(next(feedback, -1))
                self.bus.position["elbow_flex"] = target["elbow_flex"] + reads[-1]
            return False

        self.plunge(check_cancel=creeping_elbow)
        self.assertGreater(len(reads), 4)
        self.assertLessEqual(np.ptp(reads[-4:]), 1)
        self.assertEqual(self.events[-1]["trim_steps"], 0)

    def test_plunge_stops_after_three_unanswered_trims_and_confirms_preload(self):
        done = self._plunge_with_stiction({"elbow_flex": 4})
        self.assertTrue(done["trim_plateau"])
        self.assertEqual(done["trim_steps"], 3)
        final_reads = [e for e in self.events if e["event"] == "smooth_settling" and e["trim_steps"] == 3]
        self.assertGreaterEqual(len(final_reads), 4 + self.cfg["motion"]["precise_settle_frames"])
        sent, measured = self.arm._last_settled_goal
        np.testing.assert_allclose(sent, self.arm._decode(self.bus.goal)[:5])
        np.testing.assert_allclose(measured, self.arm.motor_snapshot()[0][:5])

    def test_plunge_late_response_still_corrects_large_residual(self):
        # 关节误差约 0.59°，XY/Z 都很小。模拟第九次写入后才突破静摩擦。
        done = self._plunge_with_stiction({"wrist_roll": 7}, release_after=9)
        self.assertFalse(done["trim_plateau"])
        self.assertEqual(done["trim_steps"], 9)

    def test_plunge_plateau_requires_small_tcp_error(self):
        done = self._plunge_with_stiction({"shoulder_pan": 4})
        self.assertFalse(done["trim_plateau"])
        self.assertEqual(done["trim_steps"], 12)

    def test_plunge_plateau_requires_tighter_height_than_closure(self):
        # 两轴各自都在 0.5° 内，合成掉高约 2.4 mm。
        done = self._plunge_with_stiction({"shoulder_lift": 5, "elbow_flex": 1})
        self.assertFalse(done["trim_plateau"])
        self.assertEqual(done["trim_steps"], 12)

    def test_plunge_encoder_change_during_confirmation_resumes_trim(self):
        done = self._plunge_with_stiction({"wrist_roll": 4}, drift_at_confirmation=True)
        self.assertTrue(done["trim_plateau"])
        self.assertGreater(done["trim_steps"], 3)

    def test_recorded_violation_freezes_even_after_guard_snapshot(self):
        # 精修运动学后原 +80 tick 落于 4.983 mm（仅低 5 mm 硬限 0.017 mm）；+81 tick 准确复现 >5 mm 越界冻结。
        violating = self.start + np.array([0., 0., 81., -59., 0.]) * EncoderBus.degrees_per_tick
        error = np.linalg.norm(self.kin.forward_tcp(violating)[:2, 3] - self.tcp[:2])
        self.assertAlmostEqual(error, 5.225269, places=5)

        def disturb():
            self.bus.position.update(_PickEncoder(violating).position)
            return False  # 上层尚未看到最新反馈。

        with self.assertRaisesRegex(servo_bus.MotionCanceled, r"5\.225"):
            self.plunge(check_cancel=disturb)
        self.assertEqual(self.moves(), [])
        self.assertEqual(self.events[-1]["event"], "freeze")
        np.testing.assert_allclose(self.arm.motor_snapshot()[0][:5], violating)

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

    def _setup_213912_plunge(self):
        # 2026-12-20 21:39:12 实录（run-20261220-213912-VW8njt）：远伸起始俯角 21.95° → 25°，
        # 路径中段肩轴需上抬 -1.89°、终点 -1.15°，流式末拍肩/肘预紧 -3.95° / -2.38°。
        start = np.array([-34.76923077, 24.04395604, -19.69230769, 70.28571429, -111.86813187])
        prev_sent = np.array([-34.95, 20.09, -22.07, 70.46, -111.96])
        tcp = self.kin.forward_tcp(start)[:3, 3]
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine.grasp_tilt_deg = 25.
        path = machine._plan_plunge(tcp, 20.934, start, 4.054)
        bus = _PickEncoder(start)
        arm = bus.arm(self.cfg, self.kin)
        events = []
        arm._motion_logger = events.append
        arm._last_sent_q = prev_sent.copy()
        return start, prev_sent, tcp, path, bus, arm, events

    def _install_stiction_plant(self, bus, arm, start, prev_sent, *, frozen_axes=(), delay=2,
                                deadband=None):
        # 按 213912 Startup lift 与流式末拍实测拟合：重力静差 + 静摩擦死区 + 两拍通信/执行延迟。
        droop = np.array([0.18, 3.95, 2.38, -0.17, 0.09])
        stiction = np.array([0.20, 0.25, 0.25, 0.20, 0.20])
        if deadband is not None:
            low, high = deadband
            droop = -(low + high) / 2.
            stiction = (high - low) / 2.
        actual_q = start.copy()
        cmd_history = [prev_sent.copy()] * delay

        def write(register, values, **kwargs):
            EncoderBus.sync_write(bus, register, values, **kwargs)
            if register != "Goal_Position" or not any(m in values for m in JOINTS):
                return
            sent_q = arm._decode({m: bus.goal[m] for m in JOINTS})[:5]
            cmd_history.append(sent_q.copy())
            eff = cmd_history[-delay-1]
            eq = eff + droop
            for idx, name in enumerate(JOINTS):
                if idx not in frozen_axes:
                    delta = eq[idx] - actual_q[idx]
                    if abs(delta) > stiction[idx]:
                        target_deg = eq[idx] - np.sign(delta) * stiction[idx]
                        actual_q[idx] += 0.6 * (target_deg - actual_q[idx])
                tick_val = round(actual_q[idx] / bus.degrees_per_tick + bus._zero(idx))
                bus.position[name] = tick_val
                actual_q[idx] = float(arm._decode({name: tick_val})[0])

        for idx, name in enumerate(JOINTS):
            bus.goal[name] = round(prev_sent[idx] / bus.degrees_per_tick + bus._zero(idx))
        bus.sync_write = write

    def test_191214_release_limits_downward_lead_even_when_elbow_reverses_later(self):
        # 第 338 帧、末次流式目标、第一次下探守卫的实际反馈。保留原 15° 路径，
        # 单独检查总线。合成延迟和静摩擦用于施加负载，不代表现场标定。
        tick = EncoderBus.degrees_per_tick
        lock = np.array([-407.5, 273.5, -199., 787.5, -563.5]) * tick
        prev = np.array([-410.5, 228.5, -214., 778.5, -572.5]) * tick
        start = lock - np.array([0., 0., 0., 1., 5.]) * tick
        tcp = self.kin.forward_tcp(lock)[:3, 3]
        final_z = float(tcp[2] - 43.0)
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=final_z - 22.0, pick_only=True)
        path = machine._plan_plunge(tcp, final_z, lock, 70.505)
        self.assertLess(path[-1][2], start[2])
        for frozen in ((), (1, 2)):
            with self.subTest(frozen=frozen):
                bus = _PickEncoder(start)
                arm = bus.arm(self.cfg, self.kin)
                arm._last_sent_q = prev.copy()
                arm._motion_logger = self.events.append
                self.events.clear()
                low = np.array([-.45, -4.13, -2.38, -.8, -.2])
                high = np.array([.2, .4, -.25, .05, .25])
                self._install_stiction_plant(bus, arm, start, prev, delay=3,
                                              deadband=(low, high), frozen_axes=frozen)
                pairs = []
                write = bus.sync_write

                def record(register, values, **kwargs):
                    if register == "Goal_Position" and not arm._brake_applied:
                        pairs.append((arm._decode(values)[:5], arm._decode(bus.position)[:5]))
                    write(register, values, **kwargs)

                bus.sync_write = record

                def execute():
                    arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                                       via_deg=path[:-1], plunge_xy_mm=tcp[:2])

                if frozen:
                    with self.assertRaisesRegex(RuntimeError, "failed to recover"):
                        execute()
                    self.assertTrue(arm.freeze_confirmed)
                else:
                    execute()
                    self.assertEqual(self.events[-1]["event"], "smooth_done")
                    self.assertLess(abs(self.kin.forward_tcp(arm.motor_snapshot()[0][:5])[2, 3] - final_z), 1.)
                sent, measured = np.transpose(pairs, (1, 0, 2))
                step = self.cfg["motion"]["fine_step_deg"]
                self.assertLessEqual(np.max(sent[:, 1] - measured[:, 1]), step + tick)
                self.assertLessEqual(np.max(abs(np.diff(np.vstack([prev, sent]), axis=0))), step)
                self.assertLess(sent[0, 1] - measured[0, 1], -3.5)
                refs = np.array([start[1], *(e["intended"][1] for e in self.moves())])
                self.assertLessEqual(np.max(abs(np.diff(refs))), servo_bus.PLUNGE_RELEASE_STEP_DEG[0] + .01)

    def test_224245_release_shoulder_while_elbow_reverses(self):
        # 176 号预抓姿态与实际起步相差一个 F3 tick。按实录固定 15° 分支。
        tick = EncoderBus.degrees_per_tick
        start = np.array([-440.5, 398.5, -434., 886.5, -1406.5]) * tick
        lock = start.copy()
        lock[2] -= tick
        prev = start + np.array([-3, -45, -7, -9, 6]) * tick
        tcp = self.kin.forward_tcp(lock)[:3, 3]
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine.grasp_tilt_deg = 15.
        path = machine._plan_plunge(tcp, 21.0073604, lock, 85.9192123)
        np.testing.assert_allclose(path[-1], [-38.83, 56.59, -59.63, 85.47, -124.65], atol=.02)
        # 非对称静摩擦区间为合成扰动，不能当作舵机标定。覆盖重载迟滞和真实卡死。
        for down, up, delay, frozen in ((-.3, -2.38, 2, ()), (.4, -2.38, 3, ()),
                                         (0., -2.9, 4, ()), (-.3, -2.38, 2, (1, 2))):
            with self.subTest(down=down, up=up, delay=delay, frozen=frozen):
                bus = _PickEncoder(start)
                arm = bus.arm(self.cfg, self.kin)
                arm._last_sent_q = prev.copy()
                arm._motion_logger = self.events.append
                self.events.clear()
                low = np.array([-.45, -4.13, up, -.8, -.2])
                high = np.array([.2, down, -.25, .05, .25])
                self._install_stiction_plant(bus, arm, start, prev, delay=delay,
                                              deadband=(low, high), frozen_axes=frozen)
                def execute():
                    arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                                       via_deg=path[:-1], plunge_xy_mm=tcp[:2])
                if frozen:
                    with self.assertRaisesRegex(RuntimeError, "failed to recover"):
                        execute()
                    self.assertEqual(self.events[-1]["event"], "freeze")
                    continue
                execute()
                self.assertEqual(self.events[-1]["event"], "smooth_done")
                moves = self.moves()
                self.assertTrue(any(e["plunge_paused"] for e in moves))
                self.assertLess(max(e["plunge_xy_error_mm"] for e in moves), 2.)
                self.assertGreater(min(e["plunge_z_error_mm"] for e in moves), -3.)
                actual = arm.motor_snapshot()[0][:5]
                np.testing.assert_allclose(self.kin.forward_tcp(actual)[:3, 3],
                                           self.kin.forward_tcp(path[-1])[:3, 3], atol=1.)
                commands = np.vstack([prev, *(arm._decode(v)[:5] for r, v in bus.writes
                                               if r == "Goal_Position" and all(m in v for m in JOINTS))])
                self.assertLessEqual(np.max(abs(np.diff(commands, axis=0))), self.cfg["motion"]["fine_step_deg"])

    def test_213912_stiction_shoulder_lifts_cleanly_with_preload_headroom(self):
        start, prev_sent, tcp, path, bus, arm, events = self._setup_213912_plunge()
        raw_pairs = []
        self._install_stiction_plant(bus, arm, start, prev_sent)
        orig_write = bus.sync_write

        def recording_write(register, values, **kwargs):
            if register == "Goal_Position" and all(m in values for m in JOINTS):
                pre_act = arm._decode({m: bus.position[m] for m in JOINTS})[:5]
                raw_cmd = arm._decode({m: values[m] for m in JOINTS})[:5]
                raw_pairs.append((pre_act, raw_cmd))
            return orig_write(register, values, **kwargs)

        bus.sync_write = recording_write
        arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                           via_deg=path[:-1], plunge_xy_mm=tcp[:2])
        moves = [e for e in events if e["event"] == "smooth_moving"]
        self.assertEqual(events[-1]["event"], "smooth_done")
        self.assertEqual(sum(1 for e in moves if e["plunge_paused"]), 0)
        self.assertLess(max(e["plunge_xy_error_mm"] for e in moves), 1.5)
        self.assertLess(max(abs(e["plunge_z_error_mm"]) for e in moves), 2.0)
        actual = arm.motor_snapshot()[0][:5]
        # 肩轴在中段突破 -4.13° 静摩擦并跟随路径上抬，不再卡死在 24.04°，末段平滑回到终点。
        self.assertLess(min(e["actual"][1] for e in moves), start[1] - 0.5)
        self.assertAlmostEqual(actual[1], path[-1][1], delta=0.2)
        self.assertGreater(len(raw_pairs), len(moves))  # 覆盖运动与到位微调全部原始 tick 写入。
        for act, snt in raw_pairs:
            self.assertLessEqual(np.max(snt - act), servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)
            self.assertLessEqual(np.max(act - snt), servo_bus.PLUNGE_PRELOAD_TOL_DEG + 1e-8)
            self.assertLessEqual(np.max(abs(act[[0, 3, 4]] - snt[[0, 3, 4]])),
                                 servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)
        self.assertTrue(arm._hold_settled_preload(actual, actual, self.kin.bounds, None))

    def test_213912_completely_frozen_shoulder_compensates_and_settles_without_deadlock(self):
        start, prev_sent, tcp, path, bus, arm, events = self._setup_213912_plunge()
        self._install_stiction_plant(bus, arm, start, prev_sent, frozen_axes=(1,))
        arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                           via_deg=path[:-1], plunge_xy_mm=tcp[:2])
        moves = [e for e in events if e["event"] == "smooth_moving"]
        self.assertEqual(events[-1]["event"], "smooth_done")
        self.assertLess(max(e["plunge_xy_error_mm"] for e in moves), 2.0)
        self.assertLess(max(abs(e["plunge_z_error_mm"]) for e in moves), servo_bus.PLUNGE_Z_TOL_MM)
        actual = arm.motor_snapshot()[0][:5]
        self.assertAlmostEqual(actual[1], start[1], delta=0.1)
        tcp_end = self.kin.forward_tcp(actual)[:3, 3]
        tcp_tgt = self.kin.forward_tcp(path[-1])[:3, 3]
        self.assertLess(float(np.linalg.norm(tcp_end[:2] - tcp[:2])), 1.5)
        self.assertLess(abs(tcp_end[2] - tcp_tgt[2]), 1.5)
        tilt_end = float(np.rad2deg(self.kin.tilt_and_jacobian(actual)[0]))
        tilt_tgt = float(np.rad2deg(self.kin.tilt_and_jacobian(path[-1])[0]))
        self.assertLessEqual(abs(tilt_end - tilt_tgt), self.kin.tilt_tol_deg)
        self.assertTrue(arm._hold_settled_preload(actual, actual, self.kin.bounds, None))
        # 紧随闭爪后的抬升无缝续接本次 >3.5° 预紧起点，并在结束后恢复默认 3.5° 门限。
        settled_sent = arm._last_settled_goal[0].copy()
        bus.sync_write = lambda reg, vals, **kw: EncoderBus.sync_write(bus, reg, vals, **kw)
        lift_target = actual + np.array([0., -4., -4., 0., 0.])
        arm.move_smooth_to(lift_target, None, self.kin.bounds, fine=True, z_dir="up")
        lift_starts = [e for e in events if e["event"] == "smooth_start"]
        np.testing.assert_allclose(lift_starts[-1]["origin"][:5], settled_sent, atol=0.05)
        self.assertEqual(arm._last_settled_tol_deg, servo_bus.PRELOAD_GOAL_TOL_DEG)
        self.assertIsNone(arm._last_settled_preload_bounds)

    def test_213912_double_stall_and_all_stalled_freeze_with_bounded_preload(self):
        for frozen_axes in ((1, 2), (0, 1, 2, 3, 4)):
            with self.subTest(frozen_axes=frozen_axes):
                start, prev_sent, tcp, path, bus, arm, events = self._setup_213912_plunge()
                raw_pairs = []
                self._install_stiction_plant(bus, arm, start, prev_sent, frozen_axes=frozen_axes)
                orig_write = bus.sync_write

                def recording_write(register, values, **kwargs):
                    if register == "Goal_Position" and all(m in values for m in JOINTS):
                        pre_act = arm._decode({m: bus.position[m] for m in JOINTS})[:5]
                        raw_cmd = arm._decode({m: values[m] for m in JOINTS})[:5]
                        raw_pairs.append((pre_act, raw_cmd))
                    return orig_write(register, values, **kwargs)

                bus.sync_write = recording_write
                with self.assertRaisesRegex(RuntimeError, "failed to recover"):
                    arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                                       via_deg=path[:-1], plunge_xy_mm=tcp[:2])
                moves = [e for e in events if e["event"] == "smooth_moving"]
                self.assertTrue(moves[-1]["plunge_paused"])
                self.assertEqual(events[-1]["event"], "freeze")
                # 排除最后一条 freeze 保持指令，检查所有下探写入的原始解码 tick。
                for act, snt in raw_pairs[:-1]:
                    self.assertLessEqual(np.max(snt - act), servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)
                    self.assertLessEqual(np.max(act - snt), servo_bus.PLUNGE_PRELOAD_TOL_DEG + 1e-8)
                    self.assertLessEqual(np.max(abs(act[[0, 3, 4]] - snt[[0, 3, 4]])),
                                         servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)

    def test_saturated_shoulder_still_pauses_on_roll_or_excessive_tilt_divergence(self):
        ref = self.path[3]
        neg_lim = np.array([3.45, 4.8, 3.45, 3.45, 3.45])
        pos_lim = np.full(5, 3.45)
        sent = ref - np.array([0., 4.8, 0., 0., 0.])
        # F5 偏航滞后 >= 2° 时即便肩轴饱和且 XYZ 正确也必须暂停并超时。
        fb = servo_bus._PlungeFeedback(self.kin, self.tcp[:2], 5., ref, sent, neg_lim, pos_limit=pos_lim)
        actual_roll = ref + np.array([0., 0.5, -0.8, 0.6, -2.2])
        # 微调至 XYZ 接近 ref，仅保留 F5 偏航偏差。
        for _ in range(8):
            _, tcp_a, _, jac, _, _ = self.kin.task_geometry(actual_roll)
            jm = jac * (1000. * np.pi / 180.)
            jm[:, [1, 4]] = 0.
            actual_roll += np.linalg.lstsq(jm, self.kin.forward_tcp(ref)[:3, 3] - tcp_a, rcond=None)[0]
        paused, _, _, _ = fb.update(ref, actual_roll, 0.0)
        self.assertTrue(paused)
        self.assertTrue(fb.saturated)
        with self.assertRaisesRegex(RuntimeError, "failed to recover"):
            fb.update(ref, actual_roll, 1.05)

        # 肩轴大幅落后导致代偿俯角超出 tilt_tol_deg（3.5°）时必须暂停。
        fb2 = servo_bus._PlungeFeedback(self.kin, self.tcp[:2], 5., ref, sent, neg_lim, pos_limit=pos_lim)
        actual_tilt = ref.copy()
        actual_tilt[1] += 6.0
        for _ in range(15):
            _, tcp_a, _, jac, _, _ = self.kin.task_geometry(actual_tilt)
            jm = jac * (1000. * np.pi / 180.)
            jm[:, [1, 4]] = 0.
            actual_tilt += np.linalg.lstsq(jm, self.kin.forward_tcp(ref)[:3, 3] - tcp_a, rcond=None)[0]
        tilt_diff = abs(float(np.rad2deg(
            self.kin.tilt_and_jacobian(actual_tilt)[0] - self.kin.tilt_and_jacobian(ref)[0]
        )))
        self.assertGreater(tilt_diff, self.kin.tilt_tol_deg)
        paused2, _, err2, dz2 = fb2.update(ref, actual_tilt, 0.0)
        self.assertLess(err2, 1.0)
        self.assertLess(abs(dz2), 1.0)
        self.assertTrue(paused2)

    def test_raw_tick_directional_envelope_hysteresis_and_handoff_bounds(self):
        # 1) 反馈突跳测试：a) +15 tick 突跳后次拍必须在 0.55° 步长内拉回 <=4.85°（绝不写出 5.27°）；
        #                  b) +20 tick 突跳导致连续步长与预紧包络无交集时必须拒绝写入并立即冻结。
        start, prev_sent, tcp, path, bus, arm, events = self._setup_213912_plunge()
        raw_cmds = []
        orig_write = bus.sync_write
        base_j2 = round(start[1] / bus.degrees_per_tick + bus._zero(1))

        def jump_write(register, values, **kwargs):
            if register == "Goal_Position" and all(m in values for m in JOINTS):
                act_before = arm._decode({m: bus.position[m] for m in JOINTS})[:5]
                cmd_deg = arm._decode({m: values[m] for m in JOINTS})[:5]
                raw_cmds.append((act_before, cmd_deg))
                orig_write(register, values, **kwargs)
                if len(raw_cmds) == 1:
                    # 3.95° + 1.32° = 5.27°：可在一拍 0.55° 内拉回 4.85° 包络，严禁写出 >5°。
                    bus.position[JOINTS[1]] = base_j2 + 15
                elif len(raw_cmds) == 2:
                    # 再叠加 +15 tick（总计 +2.64°），连续步长与包络无交集 -> 必须冻结。
                    bus.position[JOINTS[1]] = base_j2 + 30
                return
            orig_write(register, values, **kwargs)

        bus.sync_write = jump_write
        with self.assertRaisesRegex(RuntimeError, "directional plunge preload envelope"):
            arm.move_smooth_to(path[-1], None, self.kin.bounds, fine=True,
                               via_deg=path[:-1], plunge_xy_mm=tcp[:2])
        self.assertEqual(events[-1]["event"], "freeze")
        self.assertGreaterEqual(len(raw_cmds), 3)  # 第 1、2 拍正常写入 + 最后一拍 freeze
        for act, cmd in raw_cmds[:-1]:
            self.assertLessEqual(np.max(act - cmd), servo_bus.PLUNGE_PRELOAD_TOL_DEG + 1e-8)

        # 2) 非重力轴正向（下压）初始预紧不得放宽 3.5° 下压硬上限。
        start2, _, tcp2, path2, bus2, arm2, _ = self._setup_213912_plunge()
        bad_pos_sent = start2.copy()
        bad_pos_sent[3] += 45 * bus2.degrees_per_tick  # +3.956° 正向 J4 预紧
        arm2._last_sent_q = bad_pos_sent
        first_written = []
        orig_write2 = bus2.sync_write

        def check_first_write(register, values, **kwargs):
            if register == "Goal_Position" and all(m in values for m in JOINTS) and not first_written:
                act_before = arm2._decode({m: bus2.position[m] for m in JOINTS})[:5]
                cmd_deg = arm2._decode({m: values[m] for m in JOINTS})[:5]
                first_written.append((act_before, cmd_deg))
            orig_write2(register, values, **kwargs)

        bus2.sync_write = check_first_write
        with self.assertRaises(servo_bus.MotionCanceled):
            arm2.move_smooth_to(path2[-1], None, self.kin.bounds, fine=True,
                                via_deg=path2[:-1], plunge_xy_mm=tcp2[:2],
                                check_cancel=lambda: bool(first_written))
        self.assertEqual(len(first_written), 1)
        self.assertLessEqual(first_written[0][1][3] - first_written[0][0][3],
                             servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)

        # 3) 饱和态迟滞：J2 在边界附近 ±1 tick 抖动不得反复翻转 pause 或剧烈跳变 J4 补偿。
        ref = path[3]
        neg_lim = np.array([3.456, 4.80, 3.456, 3.456, 3.456])
        pos_lim = np.full(5, 3.456)
        q_sat = ref.copy()
        q_sat[1] += 1.6
        for _ in range(12):
            _, tcp_s, _, jac_s, _, _ = self.kin.task_geometry(q_sat)
            jm = jac_s * (1000. * np.pi / 180.)
            jm[:, 1] = 0.
            q_sat += np.linalg.lstsq(jm, self.kin.forward_tcp(ref)[:3, 3] - tcp_s, rcond=None)[0]
        sent_edge = q_sat.copy()
        sent_edge[1] -= 4.80  # 刚好贴在饱和边界
        fb = servo_bus._PlungeFeedback(self.kin, tcp[:2], 5., ref, sent_edge, neg_lim, pos_limit=pos_lim)
        # 首次进入饱和
        p0, c0, _, _ = fb.update(ref, q_sat, 0.0)
        self.assertTrue(fb.saturated)
        self.assertFalse(p0)
        prev_c4 = c0[3]
        for k in range(1, 7):
            dithered = q_sat.copy()
            dithered[1] -= (k % 2) * bus.degrees_per_tick  # 1 tick 抖动
            pk, ck, _, _ = fb.update(ref, dithered, 0.025 * k)
            self.assertTrue(fb.saturated)
            self.assertFalse(pk)
            self.assertLess(abs(ck[3] - prev_c4), 0.25)
            prev_c4 = ck[3]

        # 4) 分轴分方向交接边界：J2 向上 -4.4° 保留放行，但 J4 漂移至 3.69°（>3.5°）必须拒绝！
        start3, prev3, tcp3, path3, bus3, arm3, _ = self._setup_213912_plunge()
        self._install_stiction_plant(bus3, arm3, start3, prev3)
        arm3.move_smooth_to(path3[-1], None, self.kin.bounds, fine=True,
                            via_deg=path3[:-1], plunge_xy_mm=tcp3[:2])
        settled_sent, settled_act = arm3._last_settled_goal
        # 构造一次合法的 J2 向上预紧与超限的 J4 偏移（3.69° > 3.5°）
        drifted_sent = settled_act.copy()
        drifted_sent[1] -= 4.40
        drifted_sent[3] += 3.69
        arm3._last_settled_goal = (drifted_sent, settled_act.copy())
        for idx, name in enumerate(JOINTS):
            bus3.goal[name] = round(drifted_sent[idx] / bus3.degrees_per_tick + bus3._zero(idx))
        self.assertIsNone(arm3._preload_origin(
            arm3._last_settled_goal, settled_act, self.kin.bounds,
            goal_tol_deg=arm3._last_settled_tol_deg,
            preload_bounds=arm3._last_settled_preload_bounds,
        ))
        self.assertFalse(arm3._hold_settled_preload(settled_act, settled_act, self.kin.bounds, None))
        # J4 回到 3.40° 以内、仅 J2 向上 -4.40° 时恢复放行。
        legal_sent = settled_act.copy()
        legal_sent[1] -= 4.40
        legal_sent[3] += 3.40
        arm3._last_settled_goal = (legal_sent, settled_act.copy())
        for idx, name in enumerate(JOINTS):
            bus3.goal[name] = round(legal_sent[idx] / bus3.degrees_per_tick + bus3._zero(idx))
        self.assertTrue(arm3._hold_settled_preload(settled_act, settled_act, self.kin.bounds, None))

        # 5) 到位微调量化器过滤：请求贴近 3.5° 边界时，备选 tick 若解码超出 3.5° 也必须被拒。
        start4, _, tcp4, path4, bus4, arm4, _ = self._setup_213912_plunge()
        arm4._last_sent_q = None
        raw_settle = []
        target_end = path4[-1]
        end_ticks = {m: round(target_end[i] / bus4.degrees_per_tick + bus4._zero(i))
                     for i, m in enumerate(JOINTS)}
        orig_write4 = bus4.sync_write
        in_settle = [False]

        def settle_probe_write(register, values, **kwargs):
            if register == "Goal_Position" and all(m in values for m in JOINTS):
                act_before = arm4._decode({m: bus4.position[m] for m in JOINTS})[:5]
                cmd_deg = arm4._decode({m: values[m] for m in JOINTS})[:5]
                if in_settle[0]:
                    raw_settle.append((act_before, cmd_deg))
                orig_write4(register, values, **kwargs)
                if in_settle[0]:
                    bus4.position[JOINTS[3]] = end_ticks[JOINTS[3]] - 16
                return
            orig_write4(register, values, **kwargs)

        def mark_settle():
            if any(e.get("event") == "smooth_moving" and e.get("step") == events4[0]["steps"] for e in events4):
                in_settle[0] = True
                # 冻结 J4 比目标偏低 1.41°（>1.2° 到位容差，但在 5 mm XY 走廊内），逼迫微调顶满 3.5° 上限。
                bus4.position[JOINTS[3]] = end_ticks[JOINTS[3]] - 16
            return False

        events4 = []
        arm4._motion_logger = events4.append
        bus4.sync_write = settle_probe_write
        with self.assertRaisesRegex(RuntimeError, "failed to settle"):
            arm4.move_smooth_to(target_end, None, self.kin.bounds, fine=True,
                                via_deg=path4[:-1], plunge_xy_mm=tcp4[:2], check_cancel=mark_settle)
        self.assertGreater(len(raw_settle), 0)
        for act, cmd in raw_settle[:-1]:
            self.assertLessEqual(np.max(cmd - act), servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)
            self.assertLessEqual(np.max(act - cmd), servo_bus.PRELOAD_GOAL_TOL_DEG + 1e-8)
        # 显式验证备选 tick 若解码为 3.516°（>3.5°）时被量化器 goal_bounds 拦截。
        act4 = arm4.motor_snapshot()[0][:5]
        pre_low = np.maximum(self.kin.bounds[0], act4 - servo_bus.PRELOAD_GOAL_TOL_DEG)
        pre_high = np.minimum(self.kin.bounds[1], act4 + servo_bus.PRELOAD_GOAL_TOL_DEG)
        req4 = act4.copy()
        req4[3] += 3.456044
        ref4 = req4.copy()
        ref4[3] -= 0.2
        with self.assertRaisesRegex(ValueError, "No adjacent tick"):
            arm4._quantized_goal(
                req4, None, act4, self.kin.bounds, ref4, 0.55, 9.0,
                step_guard=lambda a, d: (_ for _ in ()).throw(ValueError("force alt")) if d[3] < act4[3] + 3.47 else None,
                goal_bounds=(pre_low, pre_high),
            )


if __name__ == "__main__":
    unittest.main()
