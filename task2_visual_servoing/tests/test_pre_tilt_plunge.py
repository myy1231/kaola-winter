"""两段式“高空预调角 + 定角垂直直插”、F6 速度停稳防空抓与抬升后视觉复核的离线单元测试。"""

from __future__ import annotations

from contextlib import redirect_stdout
from dataclasses import replace
import io
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np
from scipy.spatial.transform import Rotation

from ..config.loader import load_config
from ..control.m21_state_machine import ActionType, State, StateAction
from ..control.pbvs_controller import StackedPBVSController
from ..core import servo_bus
from ..core.kinematics import SO101Kinematics
from ..perception.cube_model_rgbd import PostLiftVerifyReport, verify_post_lift_grasp_rgbd
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..scripts import replay_static_pick as replay
from ..scripts import run_task2_pick_stack as runner
from ..scripts.test_ibvs_sim_offline import render_top
from ..scripts.test_task2_pbvs_sim_offline import EncoderBus, GeminiRenderer, held_cube, observation


class PreTiltPlungeTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base_cfg = load_config()
        cls.kin = SO101Kinematics(cls.base_cfg)
        cls.cam = GeminiRenderer(cls.base_cfg)
        cls.green = observation([239., -27., 37.6], 12.3)

    def _cfg(self, *, mode="pre_tilt_guarded", clearance=25.0, policy="min",
             ol_z_dir="down", recheck=False, pref_gap=5.5):
        cfg = json.loads(json.dumps(self.base_cfg))
        cfg["state_machine"]["plunge_mode"] = mode
        cfg["state_machine"]["pre_tilt_clearance_mm"] = clearance
        cfg["state_machine"]["pre_tilt_tilt_policy"] = policy
        cfg["state_machine"]["plunge_open_loop_z_dir"] = ol_z_dir
        cfg["state_machine"]["pre_tilt_wrist_recheck"] = recheck
        cfg["state_machine"]["preferred_fixed_gap_mm"] = pref_gap
        return cfg

    @staticmethod
    def _clock():
        clock = SimpleNamespace(now=0.0)
        clock.monotonic = lambda: clock.now
        clock.sleep = lambda dt: setattr(clock, "now", clock.now + max(0.0, float(dt)))
        return clock

    def test_default_config_enables_variant2_and_assumes_holding(self):
        sm = self.base_cfg["state_machine"]
        self.assertEqual(sm["plunge_mode"], "pre_tilt_guarded")
        self.assertEqual(sm["pre_tilt_clearance_mm"], 25.0)
        self.assertEqual(sm["pre_tilt_tilt_policy"], "min")
        self.assertFalse(sm["pre_tilt_wrist_recheck"])
        self.assertEqual(sm["preferred_fixed_gap_mm"], 5.5)
        self.assertFalse(sm["post_lift_verify"]["enabled"])
        self.assertFalse(self.base_cfg["gripper_ticks"]["verify_m21_holding"])
        self.assertEqual(self.base_cfg["gripper_ticks"]["holding_max_tick_delta"], 1)
        self.assertAlmostEqual(self.base_cfg["gripper_ticks"]["holding_settle_s"], 0.15)

    def test_loader_validates_pre_tilt_gripper_settle_and_post_lift_config(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "task2.json"
            raw = json.loads((Path(runner.__file__).resolve().parents[1] / "config/task2.json").read_text())
            raw["state_machine"]["plunge_mode"] = "pre_tilt_open_loop"
            raw["state_machine"]["pre_tilt_clearance_mm"] = 30.0
            raw["state_machine"]["pre_tilt_tilt_policy"] = "min"
            raw["state_machine"]["plunge_open_loop_z_dir"] = "down"
            path.write_text(json.dumps(raw))
            loaded = load_config(path)
            self.assertEqual(loaded["state_machine"]["plunge_mode"], "pre_tilt_open_loop")
            self.assertEqual(loaded["state_machine"]["pre_tilt_clearance_mm"], 30.0)
            with patch.dict(os.environ, {
                "TASK2_PLUNGE_MODE": "pre_tilt_guarded",
                "TASK2_PRE_TILT_CLEARANCE_MM": "28",
                "TASK2_PRE_TILT_POLICY": "nearest",
                "TASK2_PRE_TILT_WRIST_RECHECK": "1",
                "TASK2_PREFERRED_FIXED_GAP_MM": "5.0",
            }):
                env_cfg = load_config(path)
            self.assertEqual(env_cfg["state_machine"]["plunge_mode"], "pre_tilt_guarded")
            self.assertEqual(env_cfg["state_machine"]["pre_tilt_clearance_mm"], 28.0)
            self.assertEqual(env_cfg["state_machine"]["pre_tilt_tilt_policy"], "nearest")
            self.assertTrue(env_cfg["state_machine"]["pre_tilt_wrist_recheck"])
            self.assertAlmostEqual(env_cfg["state_machine"]["preferred_fixed_gap_mm"], 5.0)

            for mutator, pattern in (
                (lambda r: r["state_machine"].__setitem__("plunge_mode", "invalid_mode"), "plunge_mode"),
                (lambda r: r["gripper_ticks"].__setitem__("holding_max_tick_delta", -1), "holding_max_tick_delta"),
                (lambda r: r["gripper_ticks"].__setitem__("holding_settle_s", 1.5), "holding_settle_s"),
                (lambda r: r["gripper_ticks"].__setitem__("verify_m21_holding", "false"), "verify_m21_holding"),
                (lambda r: r["state_machine"]["post_lift_verify"].__setitem__("min_valid_frames", 5),
                 "min_valid_frames"),
            ):
                bad = json.loads(json.dumps(raw))
                mutator(bad)
                path.write_text(json.dumps(bad))
                with self.assertRaisesRegex(ValueError, pattern):
                    load_config(path)

    def test_plan_pre_tilt_keeps_high_clearance_and_constant_tilt_low_bowing_plunge(self):
        # 2026-12-21 19:12 样本 338 远伸预抓起姿。
        q = np.array([-35.82418, 24.04396, -17.49451, 69.23077, -49.53846])
        top = np.array([322.354, 148.325, 38.892])
        yaw = 70.505
        cfg = self._cfg(mode="pre_tilt_guarded", clearance=25.0, policy="min", pref_gap=5.5)
        m = runner._pick_machine(cfg, self.kin, self.kin.bounds, False, table_z_mm=top[2] - 40.)
        obs = SimpleNamespace(center_base_mm=top, base_yaw_deg=yaw)
        tcp = self.kin.forward_tcp(q)[:3, 3]
        pre_path, plunge_path, jaw, offset, xy, z_pre = m._plan_pre_tilt_plunge(tcp, top[2] - 18., q, obs)
        self.assertAlmostEqual(m.last_grasp_tilt_deg, 15.0)
        self.assertGreaterEqual(len(plunge_path), 5)
        self.assertGreaterEqual(z_pre, top[2] + 25.0)
        # 阶段 A 全程双指尖高于蓝块顶面 ≥ 5 mm，且末端精确停在高空目标位。
        for wp in pre_path:
            g = self.kin.open_jaw_gaps(wp, jaw)
            self.assertGreaterEqual(g.fixed_above, 5.0)
            self.assertGreaterEqual(g.moving_above, 5.0)
            self.assertGreaterEqual(g.minimum_mm, 2.0)
        np.testing.assert_allclose(self.kin.forward_tcp(pre_path[-1])[:2, 3], xy, atol=0.3)
        self.assertAlmostEqual(self.kin.forward_tcp(pre_path[-1])[2, 3], z_pre, delta=0.3)
        # 阶段 B 恒定俯角垂直直插：锁定 XY，相邻路点间关节插值弓形横偏 < 0.25 mm。
        q_chain = (pre_path[-1], *plunge_path)
        for a, b in zip(q_chain, q_chain[1:]):
            self.assertLess(abs(b[4] - a[4]), 45.0)
            for alpha in np.linspace(0., 1., 6):
                mid = (1. - alpha) * a + alpha * b
                bow = float(np.linalg.norm(self.kin.forward_tcp(mid)[:2, 3] - xy))
                self.assertLess(bow, 0.25)
                self.assertGreaterEqual(self.kin.open_jaw_gaps(mid, jaw).minimum_mm, 1.9)
        self.assertAlmostEqual(self.kin.forward_tcp(plunge_path[-1])[2, 3], top[2] - 18., delta=0.1)
        # preferred_fixed_gap_mm=5.5 在 10° 处为固定指提供约 1.6 mm 让位（仍远小于 4 mm 上限），提升正向视觉误差容忍。
        self.assertGreater(offset, 1.0)
        self.assertLess(offset, 2.5)

    def test_both_variants_execute_pre_tilt_then_plunge_then_lift_on_ideal_bus(self):
        top = np.array([250.0, 20.0, 38.8])
        yaw = 38.0
        q_hover = self.kin.topdown_ik(top + [0., 0., 65.], 25., yaw, seed=np.array(self.base_cfg["home_deg"]))
        q_pre = self.kin.topdown_ik(top + [0., 0., 25.], 25., yaw, seed=q_hover)

        class Ideal:
            def __init__(self, q0):
                self.q = np.asarray(q0, float)

            def command(self, t, goal):
                self.q = np.asarray(goal, float)

            def at(self, t):
                return self.q

        for mode in ("pre_tilt_open_loop", "pre_tilt_guarded"):
            with self.subTest(mode=mode):
                cfg = self._cfg(mode=mode, clearance=25.0, policy="min")
                start = replay.Start("unit/pre_tilt", 1, q_pre, q_pre, top, top, yaw, False, from_plunge=True)
                with patch.object(replay.servo_bus.SO101ServoBus, "connect", side_effect=AssertionError("serial")):
                    machine, events = replay.run_control(cfg, self.kin, start, Ideal(q_pre), replay.PROFILES[0], False)
                self.assertEqual(machine.state, State.DONE)
                labels = [e["label"] for e in events if e["event"] == "smooth_done"]
                self.assertEqual(labels, ["M2.1 pre_tilt", "M2.1 plunge", "M2.1 lift"])
                plunge_ev = next(e for e in events if e["event"] == "pick_plunge")
                self.assertEqual(plunge_ev["plunge_mode"], mode)
                self.assertEqual(plunge_ev["tilt_deg"], 0.0)
                pre_done = next(e for e in events if e["event"] == "pick_pre_tilt_done")
                self.assertLess(pre_done["xy_error_mm"], 1.2)

    def test_open_loop_variant_keeps_finger_clearance_and_corridor_safety_stops(self):
        top = np.array([250.0, 20.0, 38.8])
        yaw = 38.0
        q_pre = self.kin.topdown_ik(top + [0., 0., 25.], 25., yaw, seed=np.array(self.base_cfg["home_deg"]))
        cfg = self._cfg(mode="pre_tilt_open_loop", clearance=25.0, policy="min")

        class CorruptedMidPlunge:
            def __init__(self, q0):
                self.q = np.asarray(q0, float)
                self.writes = 0

            def command(self, t, goal):
                self.writes += 1
                self.q = np.asarray(goal, float)
                if self.writes > 90:
                    self.q = self.q.copy()
                    self.q[0] += 4.5

            def at(self, t):
                return self.q

        start = replay.Start("unit/corrupt", 1, q_pre, q_pre, top, top, yaw, False, from_plunge=True)
        with self.assertRaises(servo_bus.PlungeSafetyStop):
            replay.run_control(cfg, self.kin, start, CorruptedMidPlunge(q_pre), replay.PROFILES[0], False)

    def test_pre_tilt_wrist_recheck_refines_small_residual_and_aborts_large_cube_shift(self):
        top = np.array([230.0, -20.0, 40.0])
        yaw = 0.0
        q_hover = self.kin.topdown_ik(top + [0., 0., 65.], 25., yaw, seed=np.array(self.base_cfg["home_deg"]))
        for shift_mm, expect_abort in (([2.0, 0.0, 0.0], False), ([12.0, 0.0, 0.0], True)):
            with self.subTest(shift_mm=shift_mm):
                cfg = self._cfg(mode="pre_tilt_guarded", clearance=25.0, policy="min", recheck=True)
                # render_top 仅绘制顶面薄片，不含 40 mm 立方体立面，本单测关闭 3D 立面轮廓拟合以专测复核流程。
                cfg["wrist_tracker"]["fit_3d_cube"] = False
                start = replay.Start("unit/recheck", 1, q_hover, q_hover, top, top, yaw, False)
                clock = self._clock()

                class Ideal:
                    def __init__(self, q0):
                        self.q = np.asarray(q0, float)

                    def command(self, t, goal):
                        self.q = np.asarray(goal, float)

                    def at(self, t):
                        return self.q

                plant = Ideal(q_hover)
                bus = replay._ResponseBus(start, plant, clock)
                arm = bus.arm(cfg, self.kin)
                events = []
                shifted_cube = top + np.asarray(shift_mm, float)
                in_pre_tilt = {"flag": False}
                seq = {"n": 0}

                def log_hook(ev):
                    events.append(ev)
                    if ev["event"] == "pick_pre_tilt_done":
                        in_pre_tilt["flag"] = True

                arm._motion_logger = log_hook

                def read_frame(timeout):
                    seq["n"] += 1
                    clock.now += 0.035
                    cube_now = shifted_cube if in_pre_tilt["flag"] else top
                    img = render_top(self.kin, plant.at(clock.now), cube_now, cfg["image_size"], yaw_deg=yaw)
                    return SimpleNamespace(bgr=img, timestamp_s=clock.now, seq=seq["n"])

                gemini = SimpleNamespace(
                    get_latest_cube=lambda: ExternalCubeEstimate(top, top[2], 1700., .98, .98, (320, 240, 45, 45), clock.now),
                    get_capture_timestamp_s=lambda: clock.now,
                )
                args = runner._arguments(["--pick-only"])
                live = runner._LiveArm(arm, self.kin.bounds, args, log_hook)
                live.pick_table_z_mm = top[2] - 40.0
                orig_pm = runner._pick_machine

                def start_track(*a, **kw):
                    m = orig_pm(*a, **kw)
                    m.state = State.IBVS_TRACK
                    return m

                with (patch.object(runner, "time", clock), patch.object(servo_bus, "time", clock),
                      patch.object(runner, "_pick_machine", start_track), redirect_stdout(io.StringIO())):
                    if expect_abort:
                        with self.assertRaisesRegex(servo_bus.PlungeSafetyStop, "cube shift"):
                            runner._run_pick(cfg, self.kin, live, gemini, SimpleNamespace(read_latest=read_frame), yolo_gate=False)
                    else:
                        m = runner._run_pick(cfg, self.kin, live, gemini, SimpleNamespace(read_latest=read_frame), yolo_gate=False)
                        self.assertEqual(m.state, State.DONE)
                        recheck_ev = next(e for e in events if e["event"] == "pick_pre_tilt_recheck")
                        self.assertEqual(recheck_ev["status"], "refined")
                        self.assertAlmostEqual(recheck_ev["delta_mm"], 2.0, delta=0.5)
                        labels = [e["label"] for e in events if e["event"] == "smooth_done"]
                        self.assertIn("M2.1 pre_tilt_refine", labels)
                        self.assertEqual(labels[-2:], ["M2.1 plunge", "M2.1 lift"])

    def test_close_gripper_rejects_empty_air_pwm_and_creeping_slip_requires_post_goal_settle(self):
        q = np.array(self.base_cfg["home_deg"])
        # 1) 空抓闭合途中：Present_Load（PWM）持续为 65，但 tick 滞后目标每拍下落 -7 tick 穿过 [1804, 1830] 至 1794。
        # 旧逻辑会在抵达 1792 瞬间误判 holding=True；新逻辑要求抵达目标且 |Δtick|<=1 停稳，必须判 False。
        bus = EncoderBus(q, gripper_tick=1860)
        arm = bus.arm(self.base_cfg, self.kin)
        events = []
        arm._motion_logger = events.append
        read_orig = bus.read
        sim_tick = [1860]

        def read_empty_air(register, motor, *, normalize):
            if motor == "gripper" and register == "Present_Position":
                sim_tick[0] = max(1792, sim_tick[0] - 7)
                return sim_tick[0]
            if motor == "gripper" and register == "Present_Load":
                return 65  # 模拟空抓阻尼 PWM
            return read_orig(register, motor, normalize=normalize)

        with (patch.object(servo_bus, "time", self._clock()),
              patch.object(bus, "read", side_effect=read_empty_air)):
            held, tick, _ = arm.close_gripper_and_verify(q, self.kin.bounds)
        self.assertFalse(held)
        self.assertLess(tick, self.base_cfg["gripper_ticks"]["holding_tick_range"][0])
        self.assertTrue(all(e["loaded_frames"] == 0 for e in events if e["event"] == "grip_sample"))

        # 2) 正常夹紧停稳在 1817：须在 command == 1792 后同时满足连续 4 帧停稳且驻留 >= 0.15 s。
        bus2 = EncoderBus(q, gripper_tick=1860)
        arm2 = bus2.arm(self.base_cfg, self.kin)
        events2 = []
        arm2._motion_logger = events2.append
        clock2 = self._clock()
        read_orig2 = bus2.read

        def read_stable(register, motor, *, normalize):
            if motor == "gripper" and register == "Present_Position":
                return max(1817, bus2.goal["gripper"])
            if motor == "gripper" and register == "Present_Load":
                return 65
            return read_orig2(register, motor, normalize=normalize)

        with (patch.object(servo_bus, "time", clock2),
              patch.object(bus2, "read", side_effect=read_stable)):
            held2, tick2, load2 = arm2.close_gripper_and_verify(q, self.kin.bounds)
        self.assertEqual((held2, tick2, load2), (True, 1817, 65))
        samples2 = [e for e in events2 if e["event"] == "grip_sample"]
        pre_goal = [e for e in samples2 if e["command_tick"] > 1792]
        self.assertTrue(pre_goal and all(e["loaded_frames"] == 0 and not e["settled"] for e in pre_goal))
        self.assertGreaterEqual(samples2[-1]["post_goal_s"], 0.15 - 1e-6)
        self.assertGreaterEqual(samples2[-1]["loaded_frames"], 4)

        # 3) 慢滑脱（每拍 -2 tick）：|Δtick| = 2 > 1，不可判为停稳持物。
        bus3 = EncoderBus(q, gripper_tick=1828)
        arm3 = bus3.arm(self.base_cfg, self.kin)
        read_orig3 = bus3.read
        slip_tick = [1828]

        def read_slip(register, motor, *, normalize):
            if motor == "gripper" and register == "Present_Position":
                slip_tick[0] = max(1792, slip_tick[0] - 2)
                return slip_tick[0]
            if motor == "gripper" and register == "Present_Load":
                return 55
            return read_orig3(register, motor, normalize=normalize)

        with (patch.object(servo_bus, "time", self._clock()),
              patch.object(bus3, "read", side_effect=read_slip)):
            held3, tick3, _ = arm3.close_gripper_and_verify(q, self.kin.bounds)
        self.assertFalse(held3)
        self.assertLess(tick3, 1804)

    def test_post_lift_visual_verify_passes_clean_lift_and_blocks_empty_table_shifted_or_tipped(self):
        # 抬升到位姿态（蓝块底部高出桌面约 65 mm）。
        q_lift = self.kin.topdown_ik(np.array([250.0, 10.0, 102.6]), 10.0, 15.0,
                                     seed=np.array(self.base_cfg["home_deg"]))
        ctrl = StackedPBVSController(self.base_cfg, self.kin)
        cam_args = (self.cam.K, self.cam.dist, self.cam.T_base_ext, self.cam.roi)
        kwargs = dict(
            table_z_mm=self.cam.table_z,
            expected_tilt_R=ctrl.model_tilt_rotation(q_lift),
            bottom_offset_tool_mm=ctrl.nominal_bottom_offset_tool_mm,
        )

        # 1) 正常抬起持物：3 帧同步 RGB-D 全部通过。
        clean_blue = held_cube(self.kin, q_lift, ctrl, np.array([1.2, -0.8, 0.5]), -1.5, 40., 0.)
        clean_frames = [
            self.cam.render(self.green, clean_blue, kin=self.kin, q=q_lift, stamp=1.0 + 0.04 * i, noise=False)
            for i in range(3)
        ]
        rep_clean = verify_post_lift_grasp_rgbd(clean_frames, q_lift, *cam_args, self.kin, self.base_cfg, **kwargs)
        self.assertTrue(rep_clean.passed, rep_clean)
        self.assertEqual(rep_clean.table_blue_frames, 0)
        self.assertGreaterEqual(rep_clean.held_valid_frames, 2)
        self.assertGreater(rep_clean.median_lift_height_mm, 50.0)
        self.assertLess(rep_clean.median_offset_mm, 5.0)
        self.assertLess(rep_clean.median_tilt_diff_deg, 5.0)

        # 2) 纯空抓（画面中无蓝块）：必须拒绝。
        empty_frames = [
            self.cam.render(self.green, None, kin=self.kin, q=q_lift, stamp=2.0 + 0.04 * i, noise=False)
            for i in range(3)
        ]
        rep_empty = verify_post_lift_grasp_rgbd(empty_frames, q_lift, *cam_args, self.kin, self.base_cfg, **kwargs)
        self.assertFalse(rep_empty.passed)
        self.assertEqual(rep_empty.held_valid_frames, 0)
        self.assertIn("held cube verified", rep_empty.reason)

        # 3) 抓空/掉落/撞平在桌面（蓝块仍在桌面高度）：必须检测到桌面蓝块并拒绝。
        table_blue = observation([250.0, 10.0, self.cam.table_z + 40.0], 15.0)
        table_frames = [
            self.cam.render(self.green, table_blue, kin=self.kin, q=q_lift, stamp=3.0 + 0.04 * i, noise=False)
            for i in range(3)
        ]
        rep_table = verify_post_lift_grasp_rgbd(table_frames, q_lift, *cam_args, self.kin, self.base_cfg, **kwargs)
        self.assertFalse(rep_table.passed)
        self.assertGreater(rep_table.table_blue_frames, 0)
        self.assertIn("table", rep_table.reason)

        # 4) 严重偏咬 / 浅捏（tool 系偏移 +24 mm）：必须拒绝。
        shifted_blue = held_cube(self.kin, q_lift, ctrl, np.array([0.0, 24.0, 10.0]), 0.0, 40., 0.)
        shift_frames = [
            self.cam.render(self.green, shifted_blue, kin=self.kin, q=q_lift, stamp=4.0 + 0.04 * i, noise=False)
            for i in range(3)
        ]
        rep_shift = verify_post_lift_grasp_rgbd(shift_frames, q_lift, *cam_args, self.kin, self.base_cfg, **kwargs)
        self.assertFalse(rep_shift.passed)

        # 5) 严重斜咬偏航（+26°）或大幅倾倒（+38°）：必须拒绝。
        tipped_R = clean_blue.rotation_base_cube @ Rotation.from_euler("x", 38.0, degrees=True).as_matrix()
        tipped_blue = replace(clean_blue, rotation_base_cube=tipped_R)
        tip_frames = [
            self.cam.render(self.green, tipped_blue, kin=self.kin, q=q_lift, stamp=5.0 + 0.04 * i, noise=False)
            for i in range(3)
        ]
        rep_tip = verify_post_lift_grasp_rgbd(tip_frames, q_lift, *cam_args, self.kin, self.base_cfg, **kwargs)
        self.assertFalse(rep_tip.passed)

    def test_220826_post_lift_rejects_tilt_beyond_the_old_fit_boundary(self):
        # 仅使用 22:08:26 实录关节角，图像按已知的正常和斜咬姿态独立合成。
        grasp = np.array([-37.406593, 35.472527, -21.890110, 78.989011, -57.890110])
        lift = np.array([-36.62, 18.42, -26.20, 89.63, -58.24])
        ctrl = StackedPBVSController(self.base_cfg, self.kin, grasp_q_deg=grasp, grasp_yaw_deg=152.3905)
        nominal = held_cube(self.kin, lift, ctrl, np.zeros(3), -5., 40., 0.)
        for angle in (0., 19., -19.):
            with self.subTest(angle=angle):
                cam = GeminiRenderer(self.base_cfg, seed=17)
                rotation = Rotation.from_euler("y", angle, degrees=True).as_matrix() @ nominal.rotation_base_cube
                top = nominal.center_xyz_base_mm + 20.*(rotation[:, 2]-nominal.rotation_base_cube[:, 2])
                cube = replace(nominal, center_xyz_base_mm=top, rotation_base_cube=rotation)
                frames = [cam.render(self.green, cube, kin=self.kin, q=lift, stamp=1.+.04*i) for i in range(3)]
                report = verify_post_lift_grasp_rgbd(
                    frames, lift, cam.K, cam.dist, cam.T_base_ext, cam.roi, self.kin, self.base_cfg,
                    table_z_mm=cam.table_z, expected_tilt_R=ctrl.model_tilt_rotation(lift),
                    bottom_offset_tool_mm=ctrl.nominal_bottom_offset_tool_mm)
                self.assertEqual(report.passed, angle == 0., report)
                if angle:
                    self.assertGreater(report.median_tilt_diff_deg, 15.)

    def test_handoff_logs_position_and_raw_load_without_masking_a_failed_reading(self):
        arm = Mock(cfg=self.base_cfg)
        events = []
        live = runner._LiveArm(arm, self.kin.bounds, runner._arguments(["--pick-only"]), events.append)
        for tick, raw, position_ok, load_ok in (
            (1817, 112, True, True), (1817, -12, True, False), (1797, 1024+80, False, True)
        ):
            arm.bus.read.side_effect = [tick, raw]
            self.assertEqual(live.holding_ok(stage="restore_rgbd"), position_ok and load_ok)
            self.assertEqual(events[-1], dict(event="holding_sample", stage="restore_rgbd",
                                              tick=tick, raw_load=raw, load=servo_bus.load_magnitude(raw),
                                              position_ok=position_ok, load_ok=load_ok))
        arm.bus.write.assert_not_called()

    def test_verify_post_lift_grasp_runner_wrapper_collects_frames_and_checks_holding(self):
        q_lift = self.kin.topdown_ik(np.array([250.0, 10.0, 102.6]), 10.0, 15.0,
                                     seed=np.array(self.base_cfg["home_deg"]))
        ctrl = StackedPBVSController(self.base_cfg, self.kin)
        clean_blue = held_cube(self.kin, q_lift, ctrl, np.zeros(3), 0.0, 40., 0.)
        frames = iter([
            self.cam.render(self.green, clean_blue, kin=self.kin, q=q_lift, stamp=10.0 + 0.04 * i, noise=False)
            for i in range(3)
        ])
        gemini = SimpleNamespace(
            K=self.cam.K, dist=self.cam.dist, T_base_ext=self.cam.T_base_ext, roi=self.cam.roi,
            get_latest_frame=lambda max_age_s=None: next(frames, None),
        )
        arm = Mock()
        arm.motor_snapshot.return_value = (np.r_[q_lift, 23.0], {"gripper": 1817})
        live = SimpleNamespace(
            arm=arm, bounds=self.kin.bounds, poll=lambda: False, holding_ok=Mock(return_value=True),
            pick_table_z_mm=self.cam.table_z,
        )
        records = []
        live.motion_log = records.append
        live.gemini_frames = Mock()
        live.gemini_frames.submit.side_effect = ["first.npz", "second.npz", None]
        pick = SimpleNamespace(last_grasp_q_deg=q_lift.copy(), last_grasp_yaw_deg=15.0)
        with patch.object(runner, "time", self._clock()):
            report = runner._verify_post_lift_grasp(self.base_cfg, self.kin, live, gemini, pick)
        self.assertIsInstance(report, PostLiftVerifyReport)
        self.assertTrue(report.passed, report)
        self.assertEqual(report.captured_frames, 3)
        self.assertEqual([r["gemini_npz"] for r in records], ["first.npz", "second.npz", None])
        self.assertTrue(records[-1]["gemini_queue_full"])
        self.assertEqual(records[0]["joint_deg"], q_lift.tolist())
        saved = live.gemini_frames.submit.call_args_list[0].args[0]
        self.assertEqual(saved.timestamp_s, records[0]["gemini_frame_s"])
        self.assertEqual(saved.depth_mm.shape, saved.robot_mask.shape)
        # 三次取帧、读关节前、三次拟合前和最终返回前均检查持物。
        self.assertEqual(live.holding_ok.call_count, 8)
        live.holding_ok.assert_called_with(stage="post_lift_verify")

        # 核验途中掉块（holding_ok=False）立即抛 MotionCanceled。
        live_lost = SimpleNamespace(
            arm=arm, bounds=self.kin.bounds, poll=lambda: False, holding_ok=Mock(return_value=False),
            pick_table_z_mm=self.cam.table_z,
        )
        with patch.object(runner, "time", self._clock()), self.assertRaises(servo_bus.MotionCanceled):
            runner._verify_post_lift_grasp(self.base_cfg, self.kin, live_lost, gemini, pick)

    def test_run_live_pick_only_runs_post_lift_verify_and_blocks_on_failure(self):
        for verify_ok in (True, False):
            with self.subTest(verify_ok=verify_ok):
                q_home = np.asarray(self.base_cfg["home_deg"], dtype=float)
                arm = Mock()
                arm.read_joint_bounds.return_value = self.kin.bounds
                arm.motor_snapshot.return_value = (np.r_[q_home, 45.0], {"gripper": 2150})
                arm.bus.read.side_effect = lambda reg, *a, **kw: 1817 if reg == "Present_Position" else 65
                arm.cfg = self.base_cfg
                arm.freeze_confirmed = False
                gemini = Mock()
                gemini.plane_report = SimpleNamespace(offset_error_mm=0.0, passed=True)
                gemini.resume_rgbd.return_value = 12.34
                wrist = Mock()
                wrist.read_latest.return_value = SimpleNamespace(bgr=np.zeros((10, 10, 3), np.uint8))
                pick_done = SimpleNamespace(state=State.DONE, last_grasp_q_deg=q_home.copy(), last_grasp_yaw_deg=0.0)
                report = PostLiftVerifyReport(
                    passed=verify_ok,
                    reason="ok" if verify_ok else "blue cube still detected on table in 3/3 frames",
                    captured_frames=3,
                    held_valid_frames=3 if verify_ok else 0,
                    table_blue_frames=0 if verify_ok else 3,
                    median_offset_mm=1.2 if verify_ok else None,
                    median_lift_height_mm=60.0 if verify_ok else None,
                    median_tilt_diff_deg=1.5 if verify_ok else None,
                    median_yaw_diff_deg=1.0 if verify_ok else None,
                    median_confidence=0.88 if verify_ok else None,
                )
                cfg_enabled = {
                    **self.base_cfg,
                    "state_machine": {
                        **self.base_cfg["state_machine"],
                        "post_lift_verify": {**self.base_cfg["state_machine"]["post_lift_verify"], "enabled": True},
                    },
                }
                arm.cfg = cfg_enabled
                args = runner._arguments(["--pick-only", "--no-yolo-gate"])
                with (patch.object(runner, "Gemini305Stream", return_value=gemini),
                      patch.object(runner, "WristCameraStream", return_value=wrist),
                      patch.object(runner, "SO101ServoBus", return_value=arm),
                      patch.object(runner, "_observation_path", return_value=()),
                      patch.object(runner, "execute_observation_path"),
                      patch.object(runner, "_run_pick", return_value=pick_done),
                      patch.object(runner, "_verify_post_lift_grasp", return_value=report) as verify_mock,
                      redirect_stdout(io.StringIO())):
                    if verify_ok:
                        rc = runner._run_live(cfg_enabled, self.kin, args)
                        self.assertEqual(rc, 0)
                        arm.hold_current_pose.assert_not_called()
                    else:
                        with self.assertRaisesRegex(RuntimeError, "post-lift visual verification failed"):
                            runner._run_live(cfg_enabled, self.kin, args)
                        # 视觉复核失败时，清理必须保夹爪目标冻结原地（不松爪防掉落）。
                        arm.hold_current_pose.assert_called_once_with(self.kin.bounds, preserve_gripper_goal=True)
                gemini.resume_rgbd.assert_called_once()
                verify_mock.assert_called_once()


if __name__ == "__main__":
    unittest.main()
