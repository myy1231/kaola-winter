"""平放静止块从悬停到预抓的状态切换与实机写前检查，完全离线。"""

from contextlib import redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import ActionType, State, StateAction
from ..core.kinematics import SO101Kinematics
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..perception.wrist_tracker import WristBlueTracker
from ..scripts import run_task2_pick_stack as runner
from ..scripts.test_ibvs_sim_offline import render_top


class StaticPickTest(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.kin = SO101Kinematics(self.cfg)
        self.machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0.)
        self.assertTrue(self.machine.static_descent)
        self.point = np.array([230., -20., 40.])
        seed = np.array([-10., -27., 31., 77., -90.])
        self.hover = self.kin.topdown_ik(self.point + [0., 0., 65.], 25., 0., seed=seed)
        self.pre = self.kin.topdown_ik(self.point + [0., 0., 25.], 25., 0., seed=self.hover)
        self.ext = ExternalCubeEstimate(self.point, 40., 1700, .98, .98, (320, 240, 45, 45), 0.)
        self.image = render_top(self.kin, self.hover, self.point, self.cfg["image_size"])
        tracker = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        obs = tracker.observe(self.image, 0., self.hover, np.zeros(5), 40.)
        self.obs = replace(obs, center_base_mm=self.point, base_yaw_deg=0., velocity_valid=True,
                           target_speed_mm_s=0., s_dot_ext=np.zeros(2))
        self.machine.state = State.IBVS_TRACK

    def hover_step(self, t, speed):
        return self.machine.step(t, self.hover, np.zeros(5),
                                 replace(self.obs, timestamp_s=t, target_speed_mm_s=speed),
                                 replace(self.ext, timestamp_s=t))

    def test_hover_trend_filters_spikes_but_never_accepts_fast_or_invalid_samples(self):
        for t in (0., .05, .10):
            self.hover_step(t, 0.)
        self.hover_step(.15, 25.01)
        self.assertEqual(self.machine.settle_blocker, "target_speed")
        self.hover_step(.2, float("nan"))
        self.assertIsNone(self.machine.hover_trend_mm_s)
        self.hover_step(.25, 14.)
        self.assertEqual(self.machine.settle_blocker, "target_speed")
        for i in range(15):
            self.hover_step(.3 + i * .05, 14. if i % 2 else 0.)
        self.assertEqual(self.machine.state, State.IBVS_DESCENT)
        self.machine._stable_since = 1.
        self.machine.reset_settling()
        self.assertIsNone(self.machine._stable_since)

    def test_static_wrist_alignment_without_velocity_or_gemini_detection(self):
        for i in range(14):
            self.hover_step(.05*i, 0.)
        self.assertEqual(self.machine.state, State.IBVS_DESCENT)
        for i in range(4):
            t = .7 + .05*i
            wrist = replace(self.obs, timestamp_s=t, target_speed_mm_s=55., velocity_valid=i != 1,
                            s_dot_ext=np.array([1., -1.]))
            ext = replace(self.ext, timestamp_s=t, center_xyz_base_mm=self.point+[12., 0., 0.]) if i else None
            with patch.object(self.machine.controller, "solve", wraps=self.machine.controller.solve) as solve:
                action = self.machine.step(t, self.pre, np.zeros(5), wrist, ext)
            if i < 3:
                self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                self.assertFalse(solve.call_args.args[1].velocity_valid)
            self.assertIsNone(self.machine.last_speed_review)
        self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
        self.assertEqual(self.machine.state, State.FINAL_GRASP)

    def test_only_static_descent_can_start_plunge_slightly_higher_at_the_same_grasp_depth(self):
        for dynamic, height, ready in ((False, 26.7, True), (False, 27.3, False),
                                       (False, 24., False), (True, 26.7, False)):
            with self.subTest(dynamic=dynamic, height=height):
                machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0.)
                machine.check_plunge_shift = dynamic
                machine.speed_review = None
                machine.state = State.IBVS_DESCENT
                machine._descent_anchor = self.point[:2]
                machine._descent_external = self.point.copy()
                machine._descent_z = 65.
                q = self.kin.topdown_ik(self.point + [0., 0., height], 25., 0., seed=self.hover)
                for t in (0., .05, .10, .15):
                    action = machine.step(t, q, np.zeros(5), replace(self.obs, timestamp_s=t),
                                          replace(self.ext, timestamp_s=t))
                    if t < .13:
                        self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                if ready:
                    self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
                    np.testing.assert_allclose(action.target_xy_mm, self.kin.forward_tcp(q)[:2, 3])
                    self.assertAlmostEqual(self.kin.forward_tcp(action.q_deg)[2, 3], 22., delta=.1)
                else:
                    self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                    self.assertEqual(machine.settle_blocker, "pregrasp_z")

    def test_reach_at_shoulder_limit_can_handoff_from_measured_tilt(self):
        # 2026-12-21 19:01:53 的两段预抓，分别取样本 306、1094。
        for joints, xy, yaw in (
            ([-35.7363, 24.044, -18.1978, 69.8462, -49.4505], [322.404, 148.054], 70.796),
            ([-35.8242, 23.4286, -16.9670, 68.7033, -50.2418], [322.448, 148.227], 70.852),
        ):
            q = np.array(joints)
            cube = np.r_[xy, 38.809]
            tilt = np.rad2deg(self.kin.tilt_and_jacobian(q)[0])
            self.assertTrue(20. <= tilt < 21.5)
            with self.subTest(tilt=tilt):
                m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False,
                                         table_z_mm=cube[2]-40., pick_only=True)
                m.state = State.IBVS_DESCENT
                m._descent_anchor = cube[:2]
                m._descent_external = cube
                m._descent_z = cube[2]+25.
                for t in (0., .05, .10, .15):
                    obs = replace(self.obs, timestamp_s=t, center_base_mm=cube, base_yaw_deg=yaw)
                    action = m.step(t, q, np.zeros(5), obs, None)
                    if t < .13:
                        self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
                self.assertAlmostEqual(m.last_grasp_tilt_deg, 15.)
                self.assertAlmostEqual(self.kin.forward_tcp(action.q_deg)[2, 3], cube[2]-18., delta=.1)
                self.assertIsNotNone(action.lift_deg)

    def test_static_tilt_minimum_is_validated_separately_from_kinematic_tolerance(self):
        self.assertEqual(self.cfg["state_machine"]["static_pregrasp_min_tilt_deg"], 18.)
        self.assertEqual(self.kin.tilt_tol_deg, 3.5)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "task2.json"
            for invalid in (-1., 25.1, True, None, float("nan")):
                self.cfg["state_machine"]["static_pregrasp_min_tilt_deg"] = invalid
                path.write_text(json.dumps(self.cfg))
                with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "static_pregrasp_min"):
                    load_config(path)

    def test_pregrasp_tilt_limits_only_extend_towards_upright_in_static_mode(self):
        for dynamic, tilt in ((False, 17.8), (False, 28.8), (True, 20.8), (False, 18.2)):
            with self.subTest(dynamic=dynamic, tilt=tilt):
                m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0.)
                m.state = State.IBVS_DESCENT
                m.check_plunge_shift = dynamic
                m.speed_review = None
                m._descent_anchor = self.point[:2]
                m._descent_external = self.point
                m._descent_z = 65.
                q = self.kin.topdown_ik(self.point+[0., 0., 25.], tilt, 0., seed=self.pre)
                m.step(0., q, np.zeros(5), self.obs, self.ext)
                self.assertEqual(m.settle_blocker, "dwell" if tilt == 18.2 else "tilt")

    def test_static_keeps_geometry_and_arm_stability_guards(self):
        machine = self.machine
        machine.state = State.IBVS_DESCENT
        machine._descent_anchor = self.point[:2]
        machine._descent_z = 65.
        for obs in (None, replace(self.obs, partial_occlusion=True), replace(self.obs, orientation_valid=False),
                    replace(self.obs, center_base_mm=self.point + [5.1, 0., 0.]),
                    replace(self.obs, base_yaw_deg=30.)):
            self.assertFalse(machine.grasp_observation_ok(.01, self.pre, obs, None))
        machine.step(0., self.pre, np.ones(5), self.obs, None)
        self.assertEqual(machine.settle_blocker, "arm_speed")
        self.assertEqual(machine.step(.04, self.pre, np.zeros(5), None, None).kind, ActionType.HOLD)
        self.assertEqual(machine.step(.3, self.pre, np.zeros(5), None, None).kind, ActionType.SMOOTH_MOVE)
        self.assertEqual(machine.state, State.IBVS_TRACK)

    def test_static_stream_requires_live_capture_even_when_wrist_is_fresh(self):
        for stamp in (1., None):
            with self.subTest(stamp=stamp):
                m = self.machine
                m.state = State.IBVS_DESCENT
                m._descent_anchor = self.point[:2]
                m._descent_z = 105.
                arm, gemini, wrist, rows = Mock(), Mock(), Mock(), []
                arm.motor_snapshot.return_value = (np.r_[self.hover, 45.], {})
                gemini.get_latest_cube.return_value = None
                gemini.get_capture_timestamp_s.return_value = stamp
                wrist.read_latest.return_value = SimpleNamespace(timestamp_s=1., seq=1, bgr=self.image)
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False, pick_table_z_mm=0.,
                                       args=runner._arguments(["--pick-only"]), motion_log=rows.append)
                step = m.step
                def bounded(*args):
                    return step(*args) if wrist.read_latest.call_count == 1 else StateAction(ActionType.DONE)

                with (patch.object(runner, "time", SimpleNamespace(monotonic=lambda: 1., sleep=lambda _: None)),
                      patch.object(runner, "_pick_machine", return_value=m), patch.object(m, "step", side_effect=bounded),
                      redirect_stdout(io.StringIO())):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist, yolo_gate=False)
                self.assertEqual(arm.send_stream_goal.call_count, int(stamp is not None))
                self.assertEqual(arm.hold_current_pose.call_count, int(stamp is None))
                self.assertTrue(next(x for x in rows if x["event"] == "pick_decision")["static_descent"])
                json.dumps(rows, allow_nan=False)

    def test_guarded_and_non_table_modes_retain_dynamic_checks(self):
        self.machine.check_plunge_shift = True
        self.assertFalse(self.machine.static_descent)
        self.assertFalse(runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False).static_descent)
        self.cfg["state_machine"].pop("static_after_hover")
        self.assertFalse(runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0.).static_descent)
