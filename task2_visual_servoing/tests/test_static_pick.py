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

    def test_static_alignment_weight_is_not_enabled_for_dynamic_tracking(self):
        m = self.machine
        with patch.object(m.controller, "solve", wraps=m.controller.solve) as solve:
            for obs, expected in ((self.obs, 18.), (replace(self.obs, target_speed_mm_s=25.), None),
                                  (replace(self.obs, velocity_valid=False), None),
                                  (replace(self.obs, partial_occlusion=True), None)):
                m._stream(self.hover, obs, 105., .03)
                self.assertEqual(solve.call_args.kwargs["alignment_min_tilt_deg"], expected)
            m.state = State.IBVS_DESCENT
            m._stream(self.hover, self.obs, 105., .03, descent=True)
            self.assertEqual(solve.call_args.kwargs["alignment_min_tilt_deg"], 18.)
            self.assertFalse(solve.call_args.args[1].velocity_valid)
            m.check_plunge_shift = True
            m._stream(self.hover, self.obs, 105., .03, descent=True)
            self.assertIsNone(solve.call_args.kwargs["alignment_min_tilt_deg"])

    def test_static_wide_entry_keeps_pregrasp_angle_and_first_lift(self):
        # 12 月 20 日 19:33 样本 207。腕部日志缺偏航，沿用离线复核角。
        q = np.array([-34.59341, 24.65934, -19.86813, 68.96703, -114.32967])
        top = np.array([316.593, 136.104, 38.438])
        m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=top[2]-40.)
        obs = replace(self.obs, center_base_mm=top, base_yaw_deg=1.728)
        tcp = self.kin.forward_tcp(q)[:3, 3]
        path, jaw, offset = m._plan_static_entry(tcp, top[2]-18., q, obs)
        self.assertGreater(self.kin.open_jaw_gaps(q, jaw).fixed_side, 4.)
        self.assertEqual(offset, 0.)
        measured = np.degrees(self.kin.tilt_and_jacobian(q)[0])
        self.assertAlmostEqual(m.last_grasp_tilt_deg, measured)
        for pose in (*path, m._lift_path[0]):
            self.assertAlmostEqual(np.degrees(self.kin.tilt_and_jacobian(pose)[0]), measured, delta=.1)
        closed_z = lambda a: self.kin.forward_tcp(a, self.kin.tcp_offset_mm)[2, 3]
        self.assertAlmostEqual(closed_z(m._lift_path[0])-closed_z(path[-1]), 12., delta=.1)

    def test_fixed_jaw_uses_measured_residual_and_finishes_offset_above_edge(self):
        # 12 月 21 日 19:12 样本 338。确认固定指碰块，接触棱的位置仍有不确定性。
        q = np.array([-35.82418, 24.04396, -17.49451, 69.23077, -49.53846])
        top = np.array([322.354, 148.325, 38.892])
        yaw = 70.505
        tcp = self.kin.forward_tcp(q)[:3, 3]
        m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=top[2]-40.)
        obs = replace(self.obs, center_base_mm=top, base_yaw_deg=yaw)
        path, jaw, offset = m._plan_static_entry(tcp, top[2]-18., q, obs)
        for angle in (yaw+90., yaw-90., yaw+180.):
            np.testing.assert_allclose(self.kin.jaw_target(q, top, angle).fixed_normal_xy, jaw.fixed_normal_xy)
        gaps = self.kin.open_jaw_gaps(q, jaw)
        self.assertAlmostEqual(gaps.fixed_side, 2.50, delta=.03)
        self.assertAlmostEqual(offset, 1.50, delta=.03)
        self.assertAlmostEqual(m.last_grasp_tilt_deg, 15.)
        self.assertGreater(self.kin.open_jaw_gaps(path[1], jaw).fixed_above, 0.)
        for pose in path[1:]:
            np.testing.assert_allclose(self.kin.forward_tcp(pose)[:2, 3],
                                       tcp[:2]+offset*jaw.fixed_normal_xy, atol=.15)
            self.assertGreaterEqual(self.kin.open_jaw_gaps(pose, jaw).minimum_mm, 2.)
        self.assertAlmostEqual(self.kin.forward_tcp(path[-1])[2, 3], top[2]-18., delta=.1)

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
            # 缓降流式阶段不因 Gemini 瞬时漂移或缺失中断；最终锁点帧需在双机一致性门限内或无外置。
            ext = (replace(self.ext, timestamp_s=t, center_xyz_base_mm=self.point+[12., 0., 0.])
                   if i in (1, 2) else None)
            with patch.object(self.machine.controller, "solve", wraps=self.machine.controller.solve) as solve:
                action = self.machine.step(t, self.pre, np.zeros(5), wrist, ext)
            if i < 3:
                self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                self.assertFalse(solve.call_args.args[1].velocity_valid)
            self.assertIsNone(self.machine.last_speed_review)
        self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
        self.assertEqual(self.machine.state, State.FINAL_GRASP)

    def test_dual_camera_xy_guard_aborts_mismatch_and_allows_consistent_grasp(self):
        # 双机门卫升级为 5.0 mm 粗异常护栏：> 5.0 mm（如 5.8 mm 严重失配）必须硬 ABORT，
        # <= 5.0 mm（如 1.2 mm 或 3.2 mm 跨腕角残差）正常放行并记录诊断字段。
        q = np.array([-35.82418, 24.04396, -17.49451, 69.23077, -49.53846])
        z_top = float(self.kin.forward_tcp(q)[2, 3] - self.cfg["state_machine"]["pregrasp_clearance_mm"])
        wrist_top = np.array([322.354, 148.325, z_top])
        yaw = 70.505
        for name, gem_xy, expect_abort in (
            ("gross_mismatch_5.80mm", wrist_top[:2] - np.array([5.50, 1.84]), True),
            ("within_5mm_guard_1.20mm", wrist_top[:2] - np.array([0.61, 1.02]), False),
        ):
            with self.subTest(case=name):
                m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False,
                                         table_z_mm=wrist_top[2] - 40., pick_only=True)
                m.state = State.IBVS_DESCENT
                m._descent_anchor = wrist_top[:2].copy()
                m._descent_external = np.r_[gem_xy, wrist_top[2]]
                m._descent_z = wrist_top[2] + 25.
                for t in (0., .05, .10, .15):
                    obs = replace(self.obs, timestamp_s=t, center_base_mm=wrist_top, base_yaw_deg=yaw)
                    ext = ExternalCubeEstimate(np.r_[gem_xy, wrist_top[2]], wrist_top[2],
                                               1700, .98, .98, (320, 240, 45, 45), t)
                    action = m.step(t, q, np.zeros(5), obs, ext)
                    if t < .13:
                        self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                if expect_abort:
                    self.assertEqual(action.kind, ActionType.ABORT)
                    self.assertEqual(m.state, State.ABORTED)
                    self.assertIn("Dual-camera XY mismatch", action.reason)
                    self.assertGreater(m.last_dual_camera_xy_diff_mm, 5.0)
                    self.assertIsNotNone(m.last_dual_camera_delta_xy_mm)
                    self.assertIsNotNone(m.last_dual_camera_tool_delta_xy_mm)
                else:
                    self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
                    self.assertEqual(m.state, State.FINAL_GRASP)
                    self.assertLessEqual(m.last_dual_camera_xy_diff_mm, 5.0)
                    self.assertAlmostEqual(m.last_dual_camera_xy_diff_mm, np.hypot(0.61, 1.02), places=2)

    def test_dual_camera_xy_metrics_logged_in_pick_decision_and_pick_plunge(self):
        m = self.machine
        m.state = State.IBVS_DESCENT
        m._descent_anchor = self.point[:2].copy()
        m._descent_external = self.point.copy()
        m._descent_z = self.point[2] + 25.
        m._stable_since = 0.0
        arm, gemini, wrist, rows = Mock(), Mock(), Mock(), []
        arm.motor_snapshot.return_value = (np.r_[self.pre, 45.], {})
        arm.open_gripper_percent.return_value = 45.
        ext_obs = replace(self.ext, center_xyz_base_mm=self.point - np.array([0.8, 0.6, 0.0]), timestamp_s=1.0)
        gemini.get_latest_cube.return_value = ext_obs
        gemini.get_capture_timestamp_s.return_value = 1.0
        img_pre = render_top(self.kin, self.pre, self.point, self.cfg["image_size"])
        wrist.read_latest.return_value = SimpleNamespace(timestamp_s=1.0, seq=1, bgr=img_pre)
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False, pick_table_z_mm=0.,
                               args=runner._arguments(["--pick-only"]), motion_log=rows.append)
        step = m.step
        def one_plunge(now, q, qdot, obs, ext):
            if wrist.read_latest.call_count == 1:
                return step(now, q, qdot, replace(self.obs, timestamp_s=now), ext)
            return StateAction(ActionType.DONE)

        with (patch.object(runner, "time", SimpleNamespace(monotonic=lambda: 1., sleep=lambda _: None)),
              patch.object(runner, "_pick_machine", return_value=m),
              patch.object(m, "step", side_effect=one_plunge),
              patch.object(arm, "move_smooth_to", side_effect=runner.MotionCanceled("stop test")),
              redirect_stdout(io.StringIO())):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist, yolo_gate=False)
        decision = next(x for x in rows if x["event"] == "pick_decision")
        plunge = next(x for x in rows if x["event"] == "pick_plunge")
        self.assertAlmostEqual(decision["dual_camera_xy_diff_mm"], 1.0, places=2)
        self.assertEqual(decision["dual_camera_delta_xy_mm"], [0.8, 0.6])
        self.assertAlmostEqual(plunge["dual_camera_xy_diff_mm"], 1.0, places=2)
        self.assertEqual(plunge["dual_camera_delta_xy_mm"], [0.8, 0.6])
        self.assertEqual(len(plunge["dual_camera_tool_delta_xy_mm"]), 2)
        json.dumps(rows, allow_nan=False)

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
                    expected_xy = self.kin.forward_tcp(q)[:2, 3]
                    if action.jaw_target is not None:
                        expected_xy = expected_xy + action.jaw_offset_mm * action.jaw_target.fixed_normal_xy
                    np.testing.assert_allclose(action.target_xy_mm, expected_xy)
                    self.assertAlmostEqual(
                        self.kin.forward_tcp(action.q_deg)[2, 3],
                        40. - self.cfg["state_machine"]["grasp_depth_mm"],
                        delta=.1,
                    )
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
            z_top = float(self.kin.forward_tcp(q)[2, 3] - self.cfg["state_machine"]["pregrasp_clearance_mm"])
            cube = np.r_[xy, z_top]
            tilt = np.rad2deg(self.kin.tilt_and_jacobian(q)[0])
            self.assertTrue(20. <= tilt < 22.5)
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
                self.assertIn(m.last_grasp_tilt_deg, (10., 15.))
                self.assertAlmostEqual(
                    self.kin.forward_tcp(action.q_deg)[2, 3],
                    cube[2] - self.cfg["state_machine"]["grasp_depth_mm"],
                    delta=.1,
                )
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

    def test_run_pick_zero_fk_fixed_jaw_startup_hover_and_pre_grasp_guards(self):
        from ..perception.wrist_tracker import FixedJawCheckResult

        dummy_bgr = np.zeros((*self.cfg["image_size"][::-1], 3), dtype=np.uint8)
        ok_res = FixedJawCheckResult(True, "ok", shift_px=1.2, dx_px=0.5, dy_px=-1.1, top_v_px=480.0, scanlines=10)
        shift_res = FixedJawCheckResult(False, "shift_exceeded", shift_px=6.4, dx_px=6.0, dy_px=2.2,
                                        top_v_px=483.0, scanlines=10)
        merged_res = FixedJawCheckResult(False, "merged_or_clipped", max_shift_px=4.0)

        def run_case(jaw_seq, states_actions):
            m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0., pick_only=True)
            arm, gemini, wrist, rows = Mock(), Mock(), Mock(), []
            arm.motor_snapshot.return_value = (np.r_[self.pre, 45.], {})
            arm.open_gripper_percent.return_value = 45.
            gemini.get_latest_cube.return_value = replace(self.ext, timestamp_s=1.0)
            gemini.get_capture_timestamp_s.return_value = 1.0
            wrist.read_latest.return_value = SimpleNamespace(timestamp_s=1.0, seq=1, bgr=dummy_bgr)
            live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False, pick_table_z_mm=0.,
                                   args=runner._arguments(["--pick-only"]), motion_log=rows.append)
            it = iter(states_actions)

            def fake_step(*_args):
                st, act = next(it)
                m.state = st
                return act

            jaw_it = iter(jaw_seq)
            with (patch.object(runner, "time", SimpleNamespace(monotonic=lambda: 1., sleep=lambda _: None)),
                  patch.object(runner, "_pick_machine", return_value=m),
                  patch.object(m, "step", side_effect=fake_step),
                  patch.object(m, "complete_action"),
                  patch.object(WristBlueTracker, "check_fixed_jaw_mount", side_effect=lambda _bgr: next(jaw_it)),
                  patch.object(arm, "move_smooth_to", side_effect=runner.MotionCanceled("plunge_reached")) as move,
                  redirect_stdout(io.StringIO())):
                try:
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist, yolo_gate=False, check_fixed_jaw=True)
                except RuntimeError as err:
                    return err, move, rows
            return None, move, rows

        grasp_action = StateAction(
            ActionType.EXECUTE_GRASP, self.pre, self.hover, fine=True,
            target_xy_mm=self.point[:2].copy(),
        )
        done_action = StateAction(ActionType.DONE)

        # 1) 启动即超限：未动机械臂直接硬中止。
        err, move, rows = run_case([shift_res], [(State.IBVS_DESCENT, grasp_action)])
        self.assertIsNotNone(err)
        self.assertIn("startup", str(err))
        move.assert_not_called()
        self.assertEqual([r["stage"] for r in rows if r["event"] == "pick_fixed_jaw_check"], ["startup"])
        json.dumps(rows, allow_nan=False)

        # 2) 启动通过 + 预抓前通过：正常进入下探并记录两次事件。
        err, move, rows = run_case([ok_res, ok_res], [(State.FINAL_GRASP, grasp_action), (State.DONE, done_action)])
        self.assertIsNone(err)
        self.assertEqual(move.call_count, 1)
        jaw_rows = [r for r in rows if r["event"] == "pick_fixed_jaw_check"]
        self.assertEqual([(r["stage"], r["passed"]) for r in jaw_rows], [("startup", True), ("pre_grasp", True)])

        # 3) 启动通过 + 近距预抓蓝块粘连固定指：沿用本轮已验证的启动自检不误中止，并记录放行标记。
        err, move, rows = run_case(
            [ok_res, merged_res, merged_res],
            [(State.FINAL_GRASP, grasp_action), (State.DONE, done_action)],
        )
        self.assertIsNone(err)
        self.assertEqual(move.call_count, 1)
        pre_row = [r for r in rows if r["event"] == "pick_fixed_jaw_check" and r["stage"] == "pre_grasp"][-1]
        self.assertTrue(pre_row.get("deferred_to_verified_startup"))

        # 4) 启动通过但中途支架撞偏（预抓前 shift_exceeded）：必须在 move_smooth_to 之前硬中止。
        err, move, rows = run_case([ok_res, shift_res], [(State.FINAL_GRASP, grasp_action)])
        self.assertIsNotNone(err)
        self.assertIn("before plunge", str(err))
        move.assert_not_called()

        # 5) 启动粘连延后 + 从未通过悬停复核 + 预抓前仍粘连：必须硬中止（禁止未经任何 2D 验证即下探）。
        startup_tries = int(self.cfg["wrist_tracker"]["fixed_jaw_check"]["startup_frames"])
        err, move, rows = run_case(
            [merged_res] * (startup_tries + 2),
            [(State.FINAL_GRASP, grasp_action)],
        )
        self.assertIsNotNone(err)
        self.assertIn("merged_or_clipped", str(err))
        move.assert_not_called()

        # 6) 启动粘连延后 -> 悬停期 IBVS_TRACK 复核通过 -> 预抓前即使近距粘连也允许安全下探。
        err, move, rows = run_case(
            [merged_res] * startup_tries + [ok_res, merged_res, merged_res],
            [(State.IBVS_TRACK, StateAction(ActionType.HOLD)),
             (State.FINAL_GRASP, grasp_action),
             (State.DONE, done_action)],
        )
        self.assertIsNone(err)
        self.assertEqual(move.call_count, 1)
        stages = [r["stage"] for r in rows if r["event"] == "pick_fixed_jaw_check"]
        self.assertIn("hover", stages)
        self.assertIn("pre_grasp", stages)

        # 7) 启动出现 invalid_frame 或 jaw_not_found 必须立即中止，严禁被后续 ok 帧覆盖。
        for bad_status in ("invalid_frame", "jaw_not_found"):
            with self.subTest(bad_status=bad_status):
                bad_res = FixedJawCheckResult(False, bad_status, max_shift_px=4.0)
                err, move, rows = run_case(
                    [bad_res, ok_res, ok_res],
                    [(State.FINAL_GRASP, grasp_action), (State.DONE, done_action)],
                )
                self.assertIsNotNone(err)
                self.assertIn(bad_status, str(err))
                move.assert_not_called()
                self.assertEqual(len([r for r in rows if r["event"] == "pick_fixed_jaw_check"]), 1)

        # 8) 过期帧（timestamp_s 超龄）及重试等待后超龄帧均不得用于启动或预抓前固定指自检。
        for stale_stage in ("startup", "pre_grasp", "pre_grasp_after_retry"):
            with self.subTest(stale_stage=stale_stage):
                m = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0., pick_only=True)
                arm, gemini, wrist, rows = Mock(), Mock(), Mock(), []
                arm.motor_snapshot.return_value = (np.r_[self.pre, 45.], {})
                arm.open_gripper_percent.return_value = 45.
                gemini.get_latest_cube.return_value = replace(self.ext, timestamp_s=10.0)
                gemini.get_capture_timestamp_s.return_value = 10.0
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False, pick_table_z_mm=0.,
                                       args=runner._arguments(["--pick-only"]), motion_log=rows.append)
                if stale_stage == "startup":
                    wrist.read_latest.return_value = SimpleNamespace(timestamp_s=1.0, seq=1, bgr=dummy_bgr)
                    clock_now = SimpleNamespace(monotonic=lambda: 10.0, sleep=lambda _: None)
                    jaw_mock = ok_res
                elif stale_stage == "pre_grasp":
                    # 启动帧新鲜通过，随后时间推进 2 s 且读帧超时，缓存帧已过时 -> 预抓前必须报 stale_frame。
                    times = iter([10.0, 10.0, 10.0, 12.0, 12.0, 12.0, 12.0, 12.0, 12.0, 12.0])
                    clock_now = SimpleNamespace(monotonic=lambda: next(times, 12.0), sleep=lambda _: None)
                    frames = iter([SimpleNamespace(timestamp_s=10.0, seq=1, bgr=dummy_bgr)])
                    def read_frame(_timeout=0.0):
                        try:
                            return next(frames)
                        except StopIteration:
                            raise TimeoutError()
                    wrist.read_latest.side_effect = read_frame
                    jaw_mock = ok_res
                else:
                    # 启动通过，预抓粘连触发重试期间时钟越过 wrist_max_age_s 且无新帧 -> 不得凭旧粘连帧放行下探。
                    state_t = {"now": 10.0, "reads": 0}
                    clock_now = SimpleNamespace(monotonic=lambda: state_t["now"], sleep=lambda _: None)
                    def read_retry(_timeout=0.0):
                        state_t["reads"] += 1
                        if state_t["reads"] == 1:
                            return SimpleNamespace(timestamp_s=10.0, seq=1, bgr=dummy_bgr)
                        if state_t["reads"] == 2:
                            return SimpleNamespace(timestamp_s=10.0, seq=2, bgr=dummy_bgr)
                        state_t["now"] = 11.0  # 重试等待超时并令原粘连帧过期
                        raise TimeoutError()
                    wrist.read_latest.side_effect = read_retry
                    seq_res = iter([ok_res, merged_res])
                    jaw_mock = lambda _bgr: next(seq_res)

                jaw_kw = {"side_effect": jaw_mock} if callable(jaw_mock) else {"return_value": jaw_mock}
                with (patch.object(runner, "time", clock_now),
                      patch.object(runner, "_pick_machine", return_value=m),
                      patch.object(m, "step", return_value=grasp_action),
                      patch.object(m, "complete_action"),
                      patch.object(WristBlueTracker, "check_fixed_jaw_mount", **jaw_kw),
                      patch.object(arm, "move_smooth_to") as move_stale,
                      redirect_stdout(io.StringIO()),
                      self.assertRaisesRegex(RuntimeError, "stale_frame")):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist, yolo_gate=False, check_fixed_jaw=True)
                move_stale.assert_not_called()
