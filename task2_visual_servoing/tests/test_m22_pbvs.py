"""M2.2 标定感知、控制与动作守卫的离线回归。"""

from __future__ import annotations

import argparse
from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.control.m21_state_machine import (
    ActionType as PickAction, M21StateMachine, State as PickState, StateAction as PickStateAction,
)
from task2_visual_servoing.control.m22_state_machine import ActionType, M22StateMachine, State, StateAction
from task2_visual_servoing.control.pbvs_controller import PBVSCommand, StackedPBVSController
from task2_visual_servoing.core.kinematics import JOINTS, SO101Kinematics, retreat_xy_allowed, wrap_angle_90
from task2_visual_servoing.core.servo_bus import MotionCanceled, minimum_jerk_samples
from task2_visual_servoing.core import servo_bus as servo_module
from task2_visual_servoing.perception.cube_model_rgbd import (
    detect_hand_intrusion_rgbd, detect_held_blue_cube_rgbd, fit_cube_pose_rgbd, fuse_static_cube_poses,
    project_cube_silhouette, project_fk_exclusion_mask, verify_stacked_cubes_rgbd,
)
from task2_visual_servoing.perception.gemini305_rgbd import ExternalCubeEstimate, Gemini305Stream, build_workspace_roi_mask, color_mask
from task2_visual_servoing.scripts import check_green_cube_rgbd as diagnostic
from task2_visual_servoing.scripts import run_task2_pick_stack as runner
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import (
    BLUE, GREEN, JAW, EncoderBus, GeminiRenderer, held_cube, observation, run_production_scenario,
)


class _LoggedBus205944(EncoderBus):
    # 此次实机 F3 为整 tick，其余四轴为半 tick 格点。
    def _normalize(self, values):
        angles = super()._normalize(values)
        return {i: a + self.degrees_per_tick / 2 if i in (0, 1, 3, 4) else a
                for i, a in angles.items()}

    def _unnormalize(self, values):
        return super()._unnormalize({i: a - self.degrees_per_tick / 2 if i in (0, 1, 3, 4) else a
                                     for i, a in values.items()})


class TestM22(unittest.TestCase):
    @staticmethod
    def _goal_writes(bus) -> list:
        # 致命冻结会先写入软急停 Acceleration，位置保持断言只看 Goal_Position。
        return [write for write in bus.writes if write[0] == "Goal_Position"]

    def _assert_soft_brake_first(self, bus) -> None:
        brake = [write for write in bus.writes if write[0] == "Acceleration"]
        self.assertEqual(brake, [("Acceleration", {joint: 12}) for joint in JOINTS])
        self.assertTrue(all(write[0] == "Acceleration" for write in bus.writes[:5]))

    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.cfg = load_config()
        # 入侵、深度空洞、释放暂停等传统守卫用例显式启用手部守卫并关闭两步柔顺放置；默认配置另行端到端验证。
        cls.cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"] = True
        cls.cfg["m22_stack"]["soft_place"]["enabled"] = False
        cls.kin = SO101Kinematics(cls.cfg)
        cls.cam = GeminiRenderer(cls.cfg)
        cls.gem = cls.cfg["gemini305"]
        cls.green = observation([239., -27., 37.6], 12.3)
        cls.home = np.array(cls.cfg["home_deg"])
        cls.q = cls.kin.topdown_ik(np.array([228., -35., 103.6]), 20., 8., seed=cls.home)

    def camera_args(self) -> tuple:
        return self.cam.K, self.cam.dist, self.cam.T_base_ext, self.cam.roi

    def estimate_green(self, rgb, depth, **kwargs):
        return fit_cube_pose_rgbd(rgb, depth, *self.camera_args(), self.gem["green_hsv"],
                                  workspace_xy_mm=self.kin.workspace, **kwargs)

    def test_hsv_separation(self):
        rgb = np.array([[BLUE, GREEN, JAW, (220, 63, 18), (80, 70, 55)]], dtype=np.uint8)
        self.assertEqual(color_mask(rgb, self.gem["blue_hsv"]).tolist(), [[255, 0, 255, 255, 0]])
        self.assertEqual(color_mask(rgb, self.gem["green_hsv"]).tolist(), [[0, 255, 0, 0, 0]])

    def test_hsv_real_capture(self):
        image = Path(__file__).resolve().parents[2] / (
            "outputs/gemini305-eval/session-20261208-195204/03_mount_and_fov/"
            "d2c_green_cube_848x530/fov_rgb_preview.png")
        if not image.is_file():
            self.skipTest("Gemini mount capture missing")
        rgb = cv2.imread(str(image))
        hsv = cv2.cvtColor(rgb, cv2.COLOR_BGR2HSV)
        green = color_mask(rgb, self.gem["green_hsv"]) != 0
        blue = color_mask(rgb, self.gem["blue_hsv"]) != 0
        self.assertGreater(np.count_nonzero(green & (hsv[..., 0] >= 82) & (hsv[..., 0] <= 88)), 200)
        self.assertGreater(np.count_nonzero(blue & (hsv[..., 0] >= 98) & (hsv[..., 0] <= 107)), 30)
        self.assertFalse((green & blue).any())

    def test_rgbd_silhouette_accuracy_and_circular_fusion(self):
        for xy, yaw in (([239., -27.], 12.3), ([263., 38.], 45.2), ([245., 13.], 89.7)):
            truth = observation([*xy, 37.6], yaw)
            rgb, depth, _ = self.cam.render(truth)
            estimate = self.estimate_green(rgb, depth)
            self.assertIsNotNone(estimate)
            self.assertLess(np.linalg.norm(estimate.center_xyz_base_mm[:2]-truth.center_xyz_base_mm[:2]), 1.)
            self.assertLess(abs(wrap_angle_90(estimate.yaw_deg-yaw)), 1.)
            self.assertLess(abs(estimate.top_z_mm-truth.top_z_mm), 1.)
            self.assertGreater(estimate.iou, .9)
            hull, top = project_cube_silhouette(truth.center_xyz_base_mm, yaw, *self.camera_args()[:3])
            self.assertGreater(len(hull), 4)
            self.assertEqual(top.shape, (12, 2))
        fused = fuse_static_cube_poses([observation([230., 0., 37.], 89.),
                                       observation([232., 0., 39.], 1.)])
        self.assertLess(abs(wrap_angle_90(fused.yaw_deg)), 1e-8)
        np.testing.assert_allclose(fused.center_xyz_base_mm, [231., 0., 38.])

    def test_fk_exclusion_and_held_blue_accuracy(self):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        blue = held_cube(self.kin, self.q, ctrl, np.array([1.05, -.65, .4]), -1.35, 40., 0.)
        rgb, depth, _ = self.cam.render(self.green, blue, kin=self.kin, q=self.q)
        mask = project_fk_exclusion_mask(rgb.shape, *self.camera_args()[:3], self.kin, self.q)
        robot_and_cube = project_fk_exclusion_mask(
            rgb.shape, *self.camera_args()[:3], self.kin, self.q, include_cube_region=True)
        jaw = np.all(rgb == JAW, axis=-1)
        blue_pixels = np.all(rgb == BLUE, axis=-1)
        self.assertGreater(jaw.sum(), 100)
        self.assertGreater(np.count_nonzero(jaw & (mask != 0)) / jaw.sum(), .70)
        self.assertGreater(np.count_nonzero(blue_pixels & (mask == 0)), 100)
        self.assertGreater(np.count_nonzero(robot_and_cube), np.count_nonzero(mask))
        estimate = detect_held_blue_cube_rgbd(
            rgb, depth, *self.camera_args(), self.kin, self.q, self.gem["blue_hsv"],
            grasp_depth_mm=self.cfg["state_machine"]["grasp_depth_mm"],
            expected_tilt_R=ctrl.model_tilt_rotation(self.q), workspace_xy_mm=self.kin.workspace)
        self.assertIsNotNone(estimate)
        self.assertLess(np.linalg.norm(estimate.center_xyz_base_mm[:2]-blue.center_xyz_base_mm[:2]), 1.5)
        self.assertLess(abs(wrap_angle_90(estimate.yaw_deg-blue.yaw_deg)), 1.5)
        self.assertLess(estimate.visible_edge_fraction, .9)

    def test_hand_inside_outside_and_robot(self):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        blue = held_cube(self.kin, self.q, ctrl, np.zeros(3), 0., 40., 0.)
        roi = build_workspace_roi_mask(self.cam.roi.shape, *self.camera_args()[:3],
                                       self.kin.workspace, (-2.4, 300.))
        exclusions = project_fk_exclusion_mask(
            self.cam.roi.shape, *self.camera_args()[:3], self.kin, self.q, include_cube_region=True,
            dilate_px=4)
        for hand, expected in ((None, False), ([205., 58., 115.], True), ([116., 50., 115.], False)):
            hand = None if hand is None else np.array(hand)
            _, depth, _ = self.cam.render(self.green, blue, kin=self.kin, q=self.q, hand_xyz=hand)
            report = detect_hand_intrusion_rgbd(depth, *self.camera_args()[:3], roi, self.kin.workspace,
                                                 self.green.top_z_mm, exclusions)
            self.assertEqual(report.detected, expected, report.largest_area_px)

    def test_full_resolution_hand_area_blocks_carried_transit_at_every_pixel_parity(self):
        cam = self.cam
        roi = build_workspace_roi_mask(cam.roi.shape, *self.camera_args()[:3],
                                       self.kin.workspace, (cam.table_z, 300.))
        point = (np.array([205., 58., 115.]) - cam.origin) @ cam.T_base_ext[:3, :3]
        uv = cv2.projectPoints(point.reshape(1, 3), np.zeros(3), np.zeros(3), cam.K, cam.dist)[0]
        x, y = (np.rint(uv[0, 0]).astype(int) - 7) // 2 * 2
        exclusions = np.zeros_like(roi)
        for dy, dx in ((0, 0), (0, 1), (1, 0), (1, 1)):
            with self.subTest(parity=(dy, dx)):
                patch_region = np.s_[y+dy:y+dy+15, x+dx:x+dx+15]
                depth = cam.table.copy()
                depth[patch_region] = (115. - cam.origin[2]) / cam.rays[patch_region][..., 2]
                report = detect_hand_intrusion_rgbd(
                    depth, *self.camera_args()[:3], roi, self.kin.workspace,
                    self.green.top_z_mm, exclusions, min_area_px=220)
                self.assertEqual(report.status, "intrusion")
                self.assertEqual(report.largest_area_px, 225)
                self.assertEqual(report.mask.shape, depth.shape)

                clock = self._clock()
                machine, ctrl, _ = self._release_machine()
                bus = EncoderBus(self.q)
                arm = bus.arm(self.cfg, self.kin)
                pose, initial_ticks = arm.motor_snapshot()
                action = machine._issue(machine._plan_transit(pose[:5], self.green, ctrl.blue_pose(pose[:5])))
                machine.update_hand(.1, "clear", .1)
                green = replace(self.green, timestamp_s=clock.now)
                frame = runner._StackFrame(None, clock.now, green, None, report.status, pose[:5], None)
                vision = Mock()
                vision.observe.return_value = frame
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False,
                                       holding_ok=lambda _: True)
                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(machine, "complete_action", wraps=machine.complete_action) as complete):
                    runner._execute_stack_move(live, machine, vision, action)
                self.assertEqual(complete.call_args.args[1:3], (action, False))
                self.assertTrue(complete.call_args.kwargs["interrupted"])
                self.assertEqual(bus.position, initial_ticks)
                for register, ticks in bus.writes:
                    if register == "Goal_Position":
                        self.assertEqual(ticks, {name: initial_ticks[name] for name in ticks})

    def test_stack_verification_checks_occluded_green_and_relative_metrics(self):
        for offset, yaw, expected in (([.7, -.6], 12.5, True), ([5.2, -.6], 12.5, False),
                                      ([.7, -.6], 17.5, False)):
            blue = observation([*(self.green.center_xyz_base_mm[:2]+offset), 77.6], yaw)
            frames = [self.cam.render(self.green, blue, stamp=i/30) for i in range(4)]
            report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), self.cfg, locked_green=self.green)
            self.assertEqual(report.passed, expected)
            self.assertEqual(report.green_frames, 4)
            self.assertAlmostEqual(report.height_delta_mm, 40., delta=.5)

    def test_occluded_green_height_rejects_common_mode_lift(self):
        for tolerance, lift, blue_bias, passed in ((8., 0., 0., True), (8., 9., 2., False),
                                                   (3., 0., 0., True), (3., 4., 0., False),
                                                   (3., 6., 0., False)):
            with self.subTest(tolerance=tolerance, lift=lift, blue_bias=blue_bias):
                cfg = {**self.cfg, "m22_stack": {**self.cfg["m22_stack"], "green_height_tol_mm": tolerance}}
                xyz = self.green.center_xyz_base_mm + [0., 0., lift]
                green = observation(xyz, self.green.yaw_deg)
                blue = observation(xyz + [0., 0., 40.], green.yaw_deg)
                rgb, depth, _ = self.cam.render(green, blue, noise=False)
                blue_mask = color_mask(rgb, self.gem["blue_hsv"]) != 0
                depth[blue_mask] += blue_bias / self.cam.rays[..., 2][blue_mask]
                frames = [(rgb, depth, i/30.) for i in range(4)]
                report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), cfg, locked_green=self.green)
                self.assertEqual(report.paired_frames, len(frames))
                self.assertAlmostEqual(report.height_delta_mm, 40.+blue_bias, delta=.6)
                self.assertEqual(report.passed, passed)

    def test_stack_verification_requires_green_side_depth(self):
        blue = observation(self.green.center_xyz_base_mm + [0., 0., 40.], self.green.yaw_deg)
        rgb, depth, _ = self.cam.render(self.green, blue, noise=False)
        depth[color_mask(rgb, self.gem["green_hsv"]) != 0] = 0.
        frames = [(rgb, depth, i/30.) for i in range(4)]
        report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), self.cfg, locked_green=self.green)
        self.assertEqual(report.blue_frames, len(frames))
        self.assertEqual(report.paired_frames, 0)
        self.assertFalse(report.passed)

    def test_stream_plate_and_atomic_freshness(self):
        stream = Gemini305Stream(self.cfg)
        pair = (np.zeros((2, 2, 3), np.uint8), np.ones((2, 2), np.float32), 4.)
        self.assertEqual(stream.c_inv_mm, self.gem["calibration"]["depth_calibration"]["848x530"]
                         ["disparity_shift_c_inv_mm"])
        stream._latest_frame = pair
        with patch("task2_visual_servoing.perception.gemini305_rgbd.time.monotonic", return_value=4.27):
            self.assertIsNone(stream.get_latest_frame())
            self.assertIs(stream.get_latest_frame(.3), pair)
        stream.close()
        self.assertIsNone(stream.get_latest_frame())

    def test_yaw_tilt_and_carried_bottom_jacobians(self):
        controller = StackedPBVSController(self.cfg, self.kin)
        h = 1e-5
        for q in (self.q, self.home, self.kin.topdown_ik(np.array([239., -27., 49.]), 0., 14.)):
            _, yaw_jac = self.kin.tool_yaw_error_and_jacobian(q, 19.)
            _, tilt_jac = controller.signed_tilt_and_jacobian(q)
            offset = self.kin.tcp_offset_mm + np.array([1.8, -1.9, 21.2])
            point_jac = self.kin.tcp_jacobian_base(q, offset)
            for i in range(5):
                e = np.eye(5)[i]*np.rad2deg(h)
                plus = self.kin.tool_yaw_error_and_jacobian(q+e, 19.)[0]
                minus = self.kin.tool_yaw_error_and_jacobian(q-e, 19.)[0]
                self.assertAlmostEqual(yaw_jac[i], np.deg2rad(wrap_angle_90(plus-minus))/(2*h), delta=1e-5)
                plus = controller.signed_tilt_and_jacobian(q+e)[0]
                minus = controller.signed_tilt_and_jacobian(q-e)[0]
                self.assertAlmostEqual(tilt_jac[i], (plus-minus)/(2*h), delta=1e-5)
                plus = self.kin.forward_tcp(q+e, offset)[:3, 3]
                minus = self.kin.forward_tcp(q-e, offset)[:3, 3]
                np.testing.assert_allclose(point_jac[:, i], .001*(plus-minus)/(2*h), atol=1e-5)

    def test_pbvs_grasp_clamp_floor_and_workspace_braking(self):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        blue = ctrl.blue_pose(self.q)
        visual = observation(blue.xyz_mm+[24., 0., 40.], blue.yaw_deg+20., 0.)
        ctrl.observe_blue(self.q, visual, .1)
        first = ctrl._grasp_offset_tool_mm.copy()
        ctrl.observe_blue(self.q, visual, .1)
        np.testing.assert_array_equal(ctrl._grasp_offset_tool_mm, first)
        for i in range(1, 16):
            ctrl.observe_blue(self.q, replace(visual, timestamp_s=i*.1), .1)
        self.assertAlmostEqual(np.linalg.norm(ctrl._grasp_offset_tool_mm), ctrl.cfg["max_visual_offset_mm"],
                               delta=.001)
        self.assertAlmostEqual(abs(ctrl.yaw_offset_deg), 20., delta=.05)
        # 偏航不再设 15° 拒帧或截断，位置合法时全范围 [-45°, +45°] 偏航仍被接受。
        large_yaw = observation(blue.xyz_mm+[2., 0., 40.], blue.yaw_deg+35., 1.6)
        ctrl.observe_blue(self.q, large_yaw, .1)
        self.assertTrue(ctrl.visual_available)
        self.assertAlmostEqual(ctrl._live_yaw_offset, 35., delta=.05)
        previous = ctrl._grasp_offset_tool_mm.copy()
        outlier = observation(blue.xyz_mm+[28., 0., 40.], blue.yaw_deg+25., 1.7)
        ctrl.observe_blue(self.q, outlier, .1)
        np.testing.assert_array_equal(ctrl._grasp_offset_tool_mm, previous)
        self.assertFalse(ctrl.visual_available)
        ctrl = StackedPBVSController(self.cfg, self.kin)
        pose = ctrl.blue_pose(self.q)
        floor = ctrl.lowest_bottom_z(self.q, pose)-.03
        cmd = ctrl.solve(self.q, self.green, 10., 20., 1/30, min_blue_bottom_z_mm=floor)
        self.assertTrue(cmd.boundary_braking)
        self.assertGreaterEqual(ctrl.lowest_bottom_z(cmd.q_next_deg, pose), floor-1e-7)
        # 构造一条靠近 Y 工作区边界的可达姿态，给出朝外的点速度。
        q = self.kin.topdown_ik(np.array([200., -211., 75.]), 25., None, seed=self.q)
        near = ctrl.blue_pose(q)
        J = self.kin.tcp_jacobian_base(q, self.kin.tcp_offset_mm+near.offset_tool_mm)
        n = self.kin.workspace_outward_normal(near.xyz_mm[:2])
        velocity = (n @ J[:2])*25.
        fixed, braked = ctrl._brake(q, velocity, near, J, 1/30)
        self.assertTrue(braked)
        self.assertLess((n @ J[:2]) @ fixed, (n @ J[:2]) @ velocity)

    def test_guarded_descent_speed_stays_bounded_with_frozen_feedback(self):
        machine, ctrl, q = self._release_machine()
        hover = machine.stack["hover_clearance_mm"]
        q = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2], self.green.top_z_mm+hover],
                               machine.hover_tilt_deg, self.green.yaw_deg, q, ctrl.blue_pose(q), lowest_z=True)
        machine.state = State.GUARDED_DESCENT
        machine._clearance = hover-12.
        machine._clear_since = .1
        dt = 1./30.
        speed = ctrl.cfg["descent_speed_deg_s"]
        origin = q
        for cycle in range(10):
            now = 1.+cycle*dt
            green = replace(self.green, timestamp_s=now)
            blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., now)
            action = machine.step(now, q, np.zeros(5), green, blue, True, "clear", frame_timestamp_s=now)
            self.assertEqual(machine.state, State.GUARDED_DESCENT)
            self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
            self.assertLessEqual(max(abs(action.q_deg-q)), servo_module.STREAM_FEEDBACK_LIMIT_DEG+1e-6)
            self.assertLessEqual(max(abs(action.q_deg-origin)), speed*dt+1e-6)
            self.assertLessEqual(max(abs(np.rad2deg(action.command.q_dot_rad_s))), speed+1e-6)
            origin = action.q_deg
        self.assertGreater(max(abs(origin-q)), .1)

    def test_pbvs_shrinking_timestep_keeps_both_references_through_fallbacks(self):
        machine, ctrl, _ = self._release_machine()
        q = self.q.copy()
        dt = 1./60.
        limit = ctrl.cfg["descent_speed_deg_s"] * dt
        error = "PBVS feedback and previous reference speed intervals do not intersect"
        for speed in (8., 12.):
            with self.subTest(speed=speed), patch.object(
                    ctrl, "_brake", return_value=(np.deg2rad([speed, 0., 0., 0., 0.]), False)):
                ctrl.reset()
                previous = ctrl.solve(q, self.green, 80., 20., 1./15., descent=True).q_next_deg
                self.assertGreater(previous[0]-q[0], limit)
                if speed == 12.:
                    self.assertGreater(previous[0]-q[0], 2.*limit)
                    stalled = previous - [5.6, 0., 0., 0., 0.]
                    with self.assertRaisesRegex(ValueError, error):
                        ctrl.solve(stalled, self.green, 80., 20., dt, descent=True)
                    np.testing.assert_array_equal(ctrl._cmd_ref_q, previous)
                    action = machine._stream(stalled, self.green, dt, 80., 20., 38.1, descent=True)
                    self.assertEqual(action.kind, ActionType.HOLD)
                    self.assertEqual(action.reason,
                                     f"{error} on shoulder_pan (actual={stalled[0]:.2f}°, "
                                     f"ref={previous[0]:.2f}°, diff=5.60°, step_limit={limit:.2f}°, "
                                     "feedback_limit=4.50°)")
                    self.assertIsNone(action.q_deg)
                    self.assertIsNone(ctrl._cmd_ref_q)
                    continue

                candidates = []
                check_step = self.kin.check_step_safety

                def check_candidate(start, goal, **kwargs):
                    candidates.append(goal.copy())
                    if len(candidates) < 5:
                        raise ValueError("Force a reduced-scale candidate")
                    return check_step(start, goal, **kwargs)

                with patch.object(self.kin, "check_step_safety", side_effect=check_candidate):
                    command = ctrl.solve(q, self.green, 80., 20., dt, descent=True)
                self.assertEqual(len(candidates), 5)
                self.assertAlmostEqual(command.max_step_deg, limit)
                for candidate in candidates:
                    self.assertLessEqual(max(abs(candidate-q)), servo_module.STREAM_FEEDBACK_LIMIT_DEG+1e-8)
                    self.assertLessEqual(max(abs(candidate-previous)), limit+1e-8)
                self.assertAlmostEqual(command.q_next_deg[0], previous[0]-limit)

    def test_m21_vertical_and_legacy(self):
        q = self.kin.topdown_ik(np.array([221., -40., 62.6]), 25., 8., seed=self.q)
        tcp = self.kin.forward_tcp(q)[:3, 3]
        # 该历史对照固定从 62.6 mm 降至 19.6 mm，顶面 37.6 mm。
        cfg = {**self.cfg, "state_machine": {**self.cfg["state_machine"], "grasp_depth_mm": 18.}}
        pick = runner._pick_machine(cfg, self.kin, self.kin.bounds, False)
        legacy = M21StateMachine(cfg, self.kin, pick.controller)
        old = legacy._plan_plunge(tcp, 19.6, q)
        path = pick._plan_plunge(tcp, 19.6, q, 8.)
        self.assertIsNone(legacy.last_grasp_tilt_deg)
        self.assertAlmostEqual(np.rad2deg(self.kin.tilt_and_jacobian(old[-1])[0]), 25., delta=.2)
        self.assertIn(pick.last_grasp_tilt_deg, (0., 5.))
        self.assertGreaterEqual(len(path), 7)
        for a, b in zip((q, *path), path, strict=False):
            self.kin.check_step_safety(a, b, max_step_deg=float(max(abs(b-a))))
        self.assertIsNotNone(pick.last_grasp_q_deg)
        self.assertAlmostEqual(pick.last_grasp_top_z_mm, 37.6)
        self.assertGreater(self.kin.forward_tcp(pick._lift_path[-1], self.kin.tcp_offset_mm)[2, 3], 100.)

    def test_lock_guards_and_recovery(self):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        for cause in ("blue_lost", "hand", "green_ignored", "drop"):
            machine = M22StateMachine(self.cfg, self.kin, ctrl)
            elapsed, q = 0., self.q
            dt = 1./30
            with patch.object(machine, "_plan_transit", return_value=None) as plan:
                for index in range(30):
                    t = index*dt
                    green = replace(self.green, timestamp_s=t)
                    blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
                    machine.step(t, q, np.zeros(5), green, blue, True, False, frame_timestamp_s=t)
                    if machine.state != State.LOCK_GREEN_TARGET:
                        elapsed = t
                        break
                plan.assert_called_once()
            machine.hover_tilt_deg = 20.
            machine.place_tilt_deg = 0.
            machine.state = State.GUARDED_DESCENT
            machine._anchor = self.green
            q = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2], 66.], 15.,
                                   self.green.yaw_deg, q, ctrl.blue_pose(q), lowest_z=True)
            machine._clearance = 29.
            steps = 12 if cause == "blue_lost" else 3
            for step in range(steps):
                t = elapsed + dt * (step+1)
                green = None if cause == "green_ignored" else replace(self.green, timestamp_s=t)
                blue = None if cause == "blue_lost" else held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
                action = machine.step(t, q, np.zeros(5), green, blue, cause != "drop", cause == "hand",
                                      frame_timestamp_s=t)
                if machine.state == State.RETREAT_HOVER or action.kind == ActionType.ABORT:
                    break
            if cause == "drop":
                self.assertEqual(action.kind, ActionType.ABORT)
                self.assertEqual(machine.state, State.ABORTED)
            elif cause == "green_ignored":
                # 绿块 8 帧锁定后写死，缺失实时绿块不中断下降。
                self.assertEqual(machine.state, State.GUARDED_DESCENT)
                self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
            else:
                self.assertEqual(machine.state, State.RETREAT_HOVER, cause)
                if cause == "hand":
                    self.assertEqual(step, 2)
                    self.assertEqual(action.kind, ActionType.HOLD)
                else:
                    self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                    self.assertGreaterEqual(ctrl.blue_pose(action.q_deg).xyz_mm[2], ctrl.blue_pose(q).xyz_mm[2])

    def test_release_plan_reaches_empty_clearance_then_home(self):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        machine = M22StateMachine(self.cfg, self.kin, ctrl)
        machine.place_tilt_deg = 0.
        q = machine._ik_bottom(np.array([239., -27., 45.6]), 0., self.green.yaw_deg,
                               self.q, ctrl.blue_pose(self.q), lowest_z=True)
        release = machine._plan_release(q, self.green, ctrl.blue_pose(q))
        self.assertEqual(release.kind, ActionType.EXECUTE_RELEASE)
        np.testing.assert_allclose(release.home_deg, self.home)
        self.assertAlmostEqual(self.kin.forward_tcp(release.retreat_deg[-1])[2, 3], 132.6, delta=1.)
        self.assertGreaterEqual(self.kin.gripper_height_over_stack(
            release.retreat_deg[-1], release.stack_xy_mm, release.stack_yaw_deg), release.stack_top_z_mm)
        machine._issue(release)
        machine.complete_action(8., release, False, interrupted=True)
        self.assertEqual(machine.state, State.RETREAT_HOVER)
        machine._issue(release)
        machine.complete_action(12., release, True)
        self.assertEqual(machine.state, State.DONE)

    def test_dry_run_does_not_construct_devices(self):
        output = io.StringIO()
        with patch.object(runner, "Gemini305Stream", side_effect=AssertionError("RGB-D hardware")), \
                patch.object(runner, "SO101ServoBus", side_effect=AssertionError("arm hardware")), \
                redirect_stdout(output):
            self.assertEqual(runner.main(["--dry-run"]), 0)
        self.assertIn("Grasp 0°", output.getvalue())
        self.assertIn("return home", output.getvalue())

    def test_display_preflight_can_run_without_hardware(self):
        with (patch.object(runner, "_preflight_highgui") as probe,
              patch.object(runner, "_run_live", side_effect=AssertionError("live hardware")),
              patch.object(runner, "_dry_run"), redirect_stdout(io.StringIO())):
            self.assertEqual(runner.main(["--dry-run"]), 0)
            probe.assert_not_called()
            self.assertEqual(runner.main(["--dry-run", "--show"]), 0)
            probe.assert_called_once_with()

    def test_slow_overlay_close_keeps_writer_until_latest_frame_is_saved(self):
        started, release = Event(), Event()
        save = runner._save_overlay

        def slow_save(path, frame):
            started.set()
            release.wait(5.)
            save(path, frame)

        with tempfile.TemporaryDirectory() as tmp, patch.object(runner, "_save_overlay", side_effect=slow_save):
            args = runner._arguments(["--save-overlay", str(Path(tmp)/"overlay.png")])
            live = runner._LiveArm(Mock(), self.kin.bounds, args)
            writer = live._writer
            latest = np.full((16, 16, 3), 47, np.uint8)
            try:
                live.overlay(np.zeros_like(latest), "test")
                self.assertTrue(started.wait(1.))
                live.overlay(latest, "test")
                with redirect_stderr(io.StringIO()) as warning:
                    self.assertFalse(live.close(timeout=.05))
                self.assertIn("Overlay writer did not finish", warning.getvalue())
                self.assertIs(live._writer, writer)
                self.assertTrue(writer.is_alive())
            finally:
                release.set()
                self.assertTrue(live.close(timeout=2.))
            self.assertIsNone(live._writer)
            self.assertTrue(live.close())
            np.testing.assert_array_equal(cv2.imread(str(args.save_overlay)), latest)

    def test_overlay_replaces_pending_frame_and_flushes_with_motion_log_on_error(self):
        started, release = Event(), Event()
        written = []

        def save(_path, frame):
            started.set()
            release.wait(2.)
            written.append(int(frame[0, 0, 0]))

        with tempfile.TemporaryDirectory() as tmp, patch.object(runner, "_save_overlay", side_effect=save):
            args = runner._arguments(["--save-overlay", str(Path(tmp)/"frame.png"),
                                      "--motion-log", str(Path(tmp)/"motion.jsonl")])
            with self.assertRaisesRegex(RuntimeError, "stop"), runner._MotionLog(args.motion_log) as log:
                live = runner._LiveArm(Mock(), self.kin.bounds, args, log)
                try:
                    log({"event": "state", "phase": "M2.1"})
                    self.assertEqual(json.loads(args.motion_log.read_text())["phase"], "M2.1")
                    canvas = np.zeros((8, 8, 3), np.uint8)
                    live.overlay(canvas, "test")
                    self.assertTrue(started.wait(1.))
                    for value in (1, 2, 3):
                        canvas.fill(value)
                        live.overlay(canvas, "test")
                    canvas.fill(4)
                    self.assertEqual(written, [])
                    raise RuntimeError("stop")
                finally:
                    release.set()
                    live.cleanup()
            self.assertEqual(written, [0, 3])
            records = [json.loads(line) for line in args.motion_log.read_text().splitlines()]
            self.assertEqual([r["event"] for r in records], ["state", "error"])
            self.assertEqual(records[-1]["message"], "stop")
            self.assertGreaterEqual(records[-1]["t"], records[0]["t"])

    def test_live_warms_up_wrist_and_closes_it_between_pick_and_stack(self):
        cfg = {**self.cfg, "camera_warmup_frames": 3}
        devices = Mock()
        devices.gemini.plane_report = SimpleNamespace(passed=True, offset_error_mm=-1.3)
        devices.arm.read_joint_bounds.return_value = self.kin.bounds
        devices.arm.motor_snapshot.side_effect = [
            (np.r_[q, 50.], {"gripper": 2150}) for q in (self.q, self.q, self.home, self.home)]
        devices.arm.open_gripper_smoothly.return_value = {"moved": False, "start_tick": 2150, "end_tick": 2150,
                                                          "target_tick": 2150}

        def pick(*_args):
            devices.arm.cfg = cfg
            devices.arm.bus.read.side_effect = [1817, 112]
            self.assertAlmostEqual(_args[2].pick_table_z_mm, -1.1)
            self.assertAlmostEqual(self.kin.clearance_z_mm, -1.1 + cfg["geometry"]["table_clearance_mm"])
            devices.arm.set_pose_listener.assert_called_once_with(devices.gemini.update_robot_pose)
            devices.gemini.update_robot_pose.assert_called_once()
            np.testing.assert_array_equal(devices.gemini.update_robot_pose.call_args.args[1], self.home)
            devices.gemini.enable_robot_exclusion.assert_called_once_with(self.kin, open_gripper=True)
            devices.gemini.disable_robot_exclusion.assert_not_called()
            timeouts = [call.args[0] for call in devices.wrist.read_latest.call_args_list]
            self.assertEqual(len(timeouts), cfg["camera_warmup_frames"])
            self.assertGreaterEqual(timeouts[0], 5.)
            self.assertTrue(all(timeout >= 2. for timeout in timeouts[1:]))
            devices.wrist.close.assert_not_called()
            return devices.pick

        def stack(_cfg, _kin, live, _gemini, completed_pick):
            self.assertIs(completed_pick, devices.pick)
            devices.gemini.start.assert_called_once_with(pick_rgb=True)
            devices.gemini.resume_rgbd.assert_called_once()
            devices.arm.set_pose_listener.assert_called_with(None)
            devices.gemini.disable_robot_exclusion.assert_called_once_with()
            devices.wrist.close.assert_called_once_with()
            devices.yolo.close.assert_called_once_with()
            live.completed = True
            return 0

        devices.yolo.device = "cuda:0"
        devices.yolo.imgsz = 640
        devices.yolo.conf = 0.45
        with (patch.object(runner, "Gemini305Stream", return_value=devices.gemini),
              patch.object(runner, "WristCameraStream", return_value=devices.wrist),
              patch.object(runner, "YoloBlueGate", return_value=devices.yolo),
              patch.object(runner, "SO101ServoBus", return_value=devices.arm),
              patch.object(runner, "_run_pick", side_effect=pick),
              patch.object(runner, "_run_stack", side_effect=stack) as run_stack,
              redirect_stdout(io.StringIO())):
            self.assertEqual(runner._run_live(cfg, self.kin, runner._arguments([])), 0)
        run_stack.assert_called_once()
        devices.arm.open_gripper_smoothly.assert_called_once()
        moves = devices.arm.move_joints_unrestricted.call_args_list
        self.assertEqual(len(moves), 2)
        self.assertAlmostEqual(moves[0].args[0][0], self.q[0])
        np.testing.assert_array_equal(moves[0].args[0][1:], self.home[1:])
        np.testing.assert_array_equal(moves[1].args[0], self.home)
        calls = [c[0] for c in devices.mock_calls]
        self.assertLess(calls.index("arm.open_gripper_smoothly"),
                        min(i for i, name in enumerate(calls) if name == "arm.move_joints_unrestricted"))
        self.assertLess(max(i for i, name in enumerate(calls) if name == "arm.move_joints_unrestricted"),
                        calls.index("gemini.start"))
        self.assertLess(calls.index("gemini.start"), calls.index("arm.set_pose_listener"))
        self.assertLess(calls.index("arm.bus.read"), calls.index("gemini.resume_rgbd"))

    def test_observation_rejects_held_cube_and_low_sweep(self):
        with self.assertRaisesRegex(RuntimeError, "empty open gripper"):
            runner._observation_path(self.cfg, self.kin, self.kin.bounds, self.home, 1818)
        low = self.kin.topdown_ik(np.array([230., -15., 28.]), 25., None, seed=self.q)
        with self.assertRaisesRegex(ValueError, "path too low"):
            runner._observation_path(self.cfg, self.kin, self.kin.bounds, low, 2150)

    def test_observation_drift_or_plane_failure_prevents_pick(self):
        args = runner._arguments(["--pick-only", "--track-only", "--no-yolo-gate"])
        for fail in ("arrival", "plane", "drift"):
            with self.subTest(fail=fail):
                arm, gemini = Mock(), Mock()
                arm.freeze_confirmed = False
                arm.read_joint_bounds.return_value = self.kin.bounds
                arm.open_gripper_smoothly.return_value = {"moved": False}
                poses = [self.q, self.q, self.q if fail == "arrival" else self.home,
                         self.q if fail == "drift" else self.home]
                arm.motor_snapshot.side_effect = [(np.r_[q, 45.], {"gripper": 2146}) for q in poses]
                if fail == "plane":
                    gemini.start.side_effect = RuntimeError("bad plane")
                with (patch.object(runner, "Gemini305Stream", return_value=gemini),
                      patch.object(runner, "WristCameraStream"),
                      patch.object(runner, "SO101ServoBus", return_value=arm),
                      patch.object(runner, "_run_pick") as pick, redirect_stdout(io.StringIO()),
                      self.assertRaisesRegex(RuntimeError, "bad plane|Observation 1 feedback")):
                    runner._run_live(self.cfg, self.kin, args)
                self.assertEqual(gemini.start.call_count, int(fail != "arrival"))
                pick.assert_not_called()
                arm.soft_brake.assert_called_once()
                arm.hold_current_pose.assert_called_once()
                arm.disconnect.assert_called_once()
                gemini.close.assert_called_once()

    def test_pick_only_validates_servo_mode_and_skips_stack(self):
        args = runner._arguments(["--pick-only"])
        self.assertTrue(args.pick_only)
        with redirect_stderr(io.StringIO()) as stderr, self.assertRaises(SystemExit) as error:
            runner._arguments(["--pick-only", "--m22-only"])
        self.assertEqual(error.exception.code, 2)
        self.assertIn("not allowed with argument --pick-only", stderr.getvalue())

        devices = Mock()
        devices.gemini.plane_report = SimpleNamespace(passed=True, offset_error_mm=-1.3)
        devices.arm.read_joint_bounds.return_value = self.kin.bounds
        devices.arm.motor_snapshot.return_value = (np.r_[self.home, 50.], {"gripper": 2150})
        devices.arm.open_gripper_smoothly.return_value = {"moved": False}
        devices.yolo.device = "cuda:0"
        devices.yolo.imgsz = 640
        devices.yolo.conf = 0.45
        with (patch.object(runner, "Gemini305Stream", return_value=devices.gemini),
              patch.object(runner, "WristCameraStream", return_value=devices.wrist),
              patch.object(runner, "YoloBlueGate", return_value=devices.yolo),
              patch.object(runner, "SO101ServoBus", return_value=devices.arm),
              patch.object(runner, "_run_pick", devices.pick),
              patch.object(runner, "_run_stack") as stack, redirect_stdout(io.StringIO()) as stdout):
            self.assertEqual(runner._run_live(self.cfg, self.kin, args), 0)
            self.assertEqual(runner.main(["--dry-run", "--pick-only"]), 0)
        self.assertIn("Grasp 0° and lift", stdout.getvalue())
        devices.arm.configure_servo_mode.assert_called_once_with(
            self.cfg["motion"]["acceleration"],
            preserve_gripper_goal=False,
            check_cartesian_safety=False,
        )
        devices.arm.open_gripper_smoothly.assert_called_once()
        devices.arm.move_joints_unrestricted.assert_not_called()
        devices.arm.move_smooth_to.assert_not_called()
        devices.pick.assert_called_once()
        devices.arm.set_pose_listener.assert_called_with(None)
        devices.gemini.disable_robot_exclusion.assert_called_once_with()
        self.assertLess(next(i for i, call in enumerate(devices.mock_calls) if call[0] == "arm.configure_servo_mode"),
                        next(i for i, call in enumerate(devices.mock_calls) if call[0] == "pick"))
        devices.arm.disconnect.assert_called_once_with()
        stack.assert_not_called()

    def test_bench_offline_reads_png_depth_and_writes_overlay(self):
        blue = observation([213., 18., 37.6], 21.)
        rgb, corrected, _ = self.cam.render(self.green, blue, noise=False)
        c = self.gem["calibration"]["depth_calibration"]["848x530"]["disparity_shift_c_inv_mm"]
        raw = np.rint(corrected / (1 - c*corrected) * 10).astype(np.uint16)
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()) as output:
            root = Path(tmp)
            image, depth, overlay = (root / name for name in ("rgb.png", "depth.png", "overlay.png"))
            cv2.imwrite(str(image), rgb)
            cv2.imwrite(str(depth), raw)
            with patch.object(diagnostic, "Gemini305Stream", side_effect=AssertionError("RGB-D hardware")):
                self.assertEqual(diagnostic.main([
                    "--offline-image", str(image), str(depth), "--depth-scale-mm", ".1",
                    "--save", str(overlay)]), 0)
            report = json.loads(output.getvalue())
            self.assertAlmostEqual(report["top_z_mm"], self.green.top_z_mm, delta=.5)
            self.assertGreater(report["hue_gap"], 4.)
            self.assertEqual(report["depth_scale_mm"], .1)
            self.assertEqual(report["depth_scale_source"], "cli")
            self.assertEqual(report["disparity_shift_c_inv_mm"], c)
            self.assertIsNotNone(cv2.imread(str(overlay)))
            with self.assertRaisesRegex(ValueError, "Supply --depth-scale-mm"):
                diagnostic._offline_frame([image, depth], self.cfg)
            sidecar = root / "depth_meta.json"
            sidecar.write_text('{"aligned_depth_scale_mm": 0.1}')
            *_, metadata = diagnostic._offline_frame([image, depth], self.cfg)
            self.assertEqual(metadata["depth_scale_source"], str(sidecar))

    def test_mocked_live_stack_opens_gripper_returns_home_and_reports(self):
        cfg, kin, green = self.cfg, self.kin, self.green
        renderer = GeminiRenderer(cfg)
        flags = {"open": False, "disconnected": False, "closed": False, "health": 0,
                 "glitch": False, "holds": 0, "cancel_checks": 0}
        clock = type("Clock", (), {"now": 1.})()

        def sleep(duration):
            clock.now += max(duration, .001)

        clock.monotonic = lambda: clock.now
        clock.sleep = sleep

        class FakeGemini:
            def __init__(self, *_args):
                self.K, self.dist, self.T_base_ext, self.roi = self_outer.camera_args()
                self.plane_report = "offline mock"
                self.fps = 30

            def start(self):
                pass

            def close(self):
                flags["closed"] = True

            def get_latest_frame(self):
                return renderer.render(green, flags["stack"], stamp=clock.now, noise=False)

        class FakeArm:
            def __init__(self, *_args, motion_logger=None, sync_health=False):
                self_outer.assertFalse(sync_health)
                self.cfg = cfg
                self.q = self_outer.q.copy()
                self.bus = self
                self.gripper_tick = 1818

            def connect(self):
                pass

            def disconnect(self):
                flags["disconnected"] = True

            def read_joint_bounds(self):
                return kin.bounds

            def configure_servo_mode(self, _acceleration, *, preserve_gripper_goal):
                self_outer.assertTrue(preserve_gripper_goal)

            def motor_snapshot(self):
                return np.r_[self.q, 0.], {"gripper": self.gripper_tick}

            def read(self, *_args, **_kwargs):
                return 100

            def check_servo_health(self):
                flags["health"] += 1

            def open_gripper_percent(self):
                return 65.

            def send_stream_goal(self, q_deg, _grip, bounds, *, actual_pose, step_guard,
                                 max_step_deg, before_write_cancel, preserve_gripper_goal, z_dir=None):
                self_outer.assertEqual(z_dir, "hold")
                self_outer.assertFalse(before_write_cancel())
                self_outer.assertTrue(preserve_gripper_goal)
                self_outer.assertLessEqual(max(abs(q_deg-actual_pose[:5])), max_step_deg+1e-8)
                step_guard(self.q, q_deg)
                self.q = q_deg.copy()

            def move_smooth_to(self, q_deg, gripper, bounds, *, check_cancel, via_deg=(),
                               step_guard, on_gripper_write=None, **_kwargs):
                for q in minimum_jerk_samples(self.q, q_deg, np.full(5, .85), via=via_deg):
                    flags["cancel_checks"] += 1
                    if check_cancel():
                        raise MotionCanceled("Mocked synchronous guard canceled motion")
                    step_guard(self.q, q)
                    self.q = q.copy()
                    sleep(.025)
                if gripper is not None:
                    self.gripper_tick = cfg["gripper_ticks"]["open_tick"]
                    if on_gripper_write is not None:
                        on_gripper_write(self.gripper_tick)
                    flags["open"] = True
                    ctl = flags["controller"]
                    blue = held_cube(kin, self.q, ctl, np.zeros(3), 0., 40., clock.now)
                    flags["stack"] = observation([*blue.bottom_center(40.)[:2], 77.6], blue.yaw_deg)
                    if check_cancel():
                        raise MotionCanceled("Mocked guard blocked after confirmed opening")
                flags["last_q"] = self.q.copy()

            def hold_current_pose(self, *_args, **_kwargs):
                flags["holds"] += 1

        class FakeVision:
            released = False

            def __init__(self, _c, _k, _g, machine):
                self.machine = machine
                flags["controller"] = machine.controller

            def observe(self, stamp, q):
                blue = held_cube(kin, q, self.machine.controller, np.zeros(3), 0., 40., stamp)
                hand = "clear"
                if flags["open"] and not flags["glitch"]:
                    hand = "intrusion"
                    flags["glitch"] = True
                return runner._StackFrame(None, stamp, replace(green, timestamp_s=stamp), blue, hand, q, None, q)

        self_outer = self
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            report = Path(tmp) / "report.json"
            args = runner._arguments(["--m22-only", "--report-json", str(report)])
            with patch.multiple(runner, time=clock, Gemini305Stream=FakeGemini,
                                SO101ServoBus=FakeArm, _StackVision=FakeVision):
                self.assertEqual(runner._run_live(cfg, kin, args), 0)
            self.assertTrue(json.loads(report.read_text())["passed"])
        self.assertTrue(flags["open"] and flags["closed"] and flags["disconnected"])
        self.assertTrue(flags["glitch"])
        self.assertGreaterEqual(flags["holds"], 2)
        self.assertGreater(flags["cancel_checks"], 100)
        self.assertGreater(flags["health"], 2)
        np.testing.assert_allclose(flags["last_q"], self.home)

    def _clock(self, start=1.):
        clock = SimpleNamespace(now=start)
        clock.monotonic = lambda: clock.now

        def sleep(duration):
            clock.now += duration

        clock.sleep = sleep
        return clock

    def _release_machine(self, *, poll_fn=None):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        machine = M22StateMachine(self.cfg, self.kin, ctrl, poll_fn=poll_fn)
        machine.locked_green = machine._anchor = self.green
        machine.place_tilt_deg = 0.
        machine.hover_tilt_deg = 20.
        q = machine._ik_bottom(np.array([239., -27., 45.6]), 0., self.green.yaw_deg,
                               self.q, ctrl.blue_pose(self.q), lowest_z=True)
        return machine, ctrl, q

    def test_opening_requires_both_a_write_and_feedback_outside_holding_range(self):
        for write_issued in (False, True):
            with self.subTest(write_issued=write_issued):
                machine, ctrl, q = self._release_machine()
                action = machine._plan_release(q, self.green, ctrl.blue_pose(q))
                machine.state = State.RELEASE_AND_RETREAT
                machine._issue(action)
                machine._clear_since = .1
                machine._last_hand_stamp = .99
                machine._hand_status = "clear"
                clock = self._clock()
                arm = Mock(cfg=self.cfg)
                arm.open_gripper_percent.return_value = 65.
                arm.motor_snapshot.return_value = np.r_[action.q_deg, 45.], {"gripper": 1818}

                def move(_goal, opening, _bounds, *, check_cancel, on_gripper_write=None, **_opts):
                    self.assertFalse(check_cancel())
                    if opening is not None and write_issued:
                        on_gripper_write(self.cfg["gripper_ticks"]["open_tick"])

                def observe(stamp, pose):
                    blue = held_cube(self.kin, pose, ctrl, np.zeros(3), 0., 40., stamp)
                    green = replace(self.green, timestamp_s=stamp)
                    return runner._StackFrame(None, stamp, green, blue, "clear", pose, None, pose)

                arm.move_smooth_to.side_effect = move
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False,
                                       holding_ok=lambda _tick: True)
                vision = SimpleNamespace(observe=observe, released=False)
                with patch.object(runner, "time", clock):
                    if write_issued:
                        with self.assertRaisesRegex(RuntimeError, "Gripper release unconfirmed"):
                            runner._execute_stack_move(live, machine, vision, action)
                    else:
                        runner._execute_stack_move(live, machine, vision, action)
                        self.assertEqual(machine.state, State.RETREAT_HOVER)
                        self.assertEqual(machine.last_transition_reason, "Gripper opening write was never issued")
                self.assertFalse(vision.released)
                self.assertEqual(arm.move_smooth_to.call_count, 2)
                self.assertEqual(arm.move_smooth_to.call_args.args[1], 65.)

    def test_touchdown_uses_fresh_paired_blue_and_refuses_bad_pose(self):
        for fault in ("slip", "twist", "missing", "old_blue", "old_frame", "hole", "drop", "normal"):
            with self.subTest(fault=fault):
                machine, ctrl, q = self._release_machine()
                action = machine._plan_release(q, self.green, ctrl.blue_pose(q))
                machine.state = State.RELEASE_AND_RETREAT
                machine._issue(action)
                clock = self._clock()
                moved, opened = [], []

                class Arm:
                    def motor_snapshot(inner):
                        return np.r_[moved[-1] if moved else q, 50.], {"gripper": 1818}

                    def move_smooth_to(inner, target, gripper, _bounds, *, check_cancel, **_opts):
                        if gripper is not None:
                            opened.append(gripper)
                        if check_cancel():
                            raise MotionCanceled("Touchdown blocked")
                        clock.sleep(.03)
                        moved.append(target)
                        if check_cancel():
                            raise MotionCanceled("Touchdown blocked at target")

                    def open_gripper_percent(inner):
                        return 55.

                def observe(stamp, q_frame):
                    slip = np.array([5., 0., 0.]) if moved and fault == "slip" else np.zeros(3)
                    twist = 8. if moved and fault == "twist" else 0.
                    blue = held_cube(self.kin, q_frame, ctrl, slip, twist, 40., stamp)
                    if moved and fault == "missing":
                        blue = None
                    elif moved and fault == "old_blue":
                        blue = replace(blue, timestamp_s=stamp-.03)
                    elif moved and fault == "normal":
                        tilt = np.deg2rad(18.1)
                        c, s = np.cos(tilt), np.sin(tilt)
                        R = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
                        center = blue.bottom_center(40.) + 40.*R[:, 2]
                        blue = replace(blue, rotation_base_cube=R, center_xyz_base_mm=center)
                    if moved and fault == "old_frame":
                        stamp -= .31
                    hand = "unknown" if moved and fault == "hole" else "clear"
                    return runner._StackFrame(None, stamp, replace(self.green, timestamp_s=stamp),
                                              blue, hand, q_frame, None, q_frame)

                machine._clear_since = .1
                machine._last_hand_stamp = .99
                machine._hand_status = "clear"
                live = SimpleNamespace(arm=Arm(), bounds=self.kin.bounds, poll=lambda: False,
                                       holding_ok=lambda _tick: not (moved and fault == "drop"))
                vision = SimpleNamespace(observe=observe, released=False)
                with patch.object(runner, "time", clock):
                    runner._execute_stack_move(live, machine, vision, action)
                self.assertEqual(opened, [])
                self.assertFalse(vision.released)
                self.assertEqual(machine.state, State.ABORTED if fault == "drop" else State.RETREAT_HOVER)

    def test_depth_hole_is_unknown_and_pauses_descent(self):
        cam = self.cam
        _, depth, _ = cam.render(self.green, noise=False)
        roi = np.zeros_like(depth, dtype=np.uint8)
        roi[200:280, 380:480] = 255
        depth[221:236, 407:422] = 0.
        report = detect_hand_intrusion_rgbd(depth, *self.camera_args()[:3], roi, self.kin.workspace,
                                             self.green.top_z_mm, np.zeros_like(roi))
        self.assertEqual(report.status, "unknown")
        self.assertTrue(report.unknown)
        self.assertFalse(report.detected)
        self.assertGreater(report.local_valid_ratio, .85)
        self.assertEqual(report.invalid_blob_area_px, 225)
        machine, ctrl, q = self._release_machine()
        machine.state = State.GUARDED_DESCENT
        machine._clearance = 9.
        for i in range(3):
            t = 2.+i/30
            green = replace(self.green, timestamp_s=t)
            blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
            action = machine.step(t, q, np.zeros(5), green, blue, True, report.status, frame_timestamp_s=t)
            self.assertEqual(action.kind, ActionType.HOLD)
            self.assertFalse(machine.release_guard_ok(t, green, holding_ok=True, hand_intrusion=report.status,
                                                      frame_timestamp_s=t))
        self.assertEqual(machine.state, State.GUARDED_DESCENT)
        self.assertEqual(machine._unknown_count, 3)
        self.assertIsNone(machine._clear_since)
        self.assertEqual(machine._clearance, 9.)

    def test_hand_disable_cli_and_cached_staleness(self):
        for flags in ([], ["--track-only"], ["--m22-only"], ["--m22-only", "--track-only"],
                      ["--dry-run"], ["--pick-only"]):
            with self.subTest(flags=flags):
                self.assertTrue(runner._arguments([*flags, "--disable-hand-guard"]).disable_hand_guard)
        machine, ctrl, q = self._release_machine()
        clock = self._clock()
        camera = GeminiRenderer(self.cfg)
        vision = runner._StackVision(self.cfg, self.kin, camera, machine, clock=clock.monotonic)
        camera.render(self.green, held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., 1.), stamp=1.)
        fresh = vision.observe(clock.now, q)
        self.assertIsNotNone(fresh)
        clock.sleep(.29)
        self.assertIs(vision.observe(clock.now, q), fresh)
        clock.sleep(.02)
        self.assertIsNone(vision.observe(clock.now, q))

    def test_quantized_sts3215_closed_loop_converges_for_both_offsets(self):
        for slip in (0., 4.):
            with self.subTest(slip=slip):
                ctl = StackedPBVSController(self.cfg, self.kin)
                q = self.kin.topdown_ik(np.array([242., -25., 95.]), 20., self.green.yaw_deg,
                                        tcp_mm=self.kin.tcp_offset_mm+ctl.nominal_bottom_offset_tool_mm,
                                        seed=self.q, exact_yaw=True)
                bus = EncoderBus(q)
                arm = bus.arm(self.cfg, self.kin)
                initial = held_cube(self.kin, q, ctl, np.array([slip, 0., 0.]), 0., 40., 0.)
                bottom = initial.bottom_center(40.)
                goal = observation(bottom + [1.75, -.35, -44.], initial.yaw_deg)
                settled = 0
                sent = []
                for index in range(25*30):
                    pose, _ = arm.motor_snapshot()
                    q = pose[:5]
                    cube = held_cube(self.kin, q, ctl, np.array([slip, 0., 0.]), 0., 40., index/30.)
                    action = ctl.solve(q, goal, bottom[2], 20., 1/30, blue_obs=cube)
                    error = np.linalg.norm(cube.bottom_center(40.)[:2]-goal.center_xyz_base_mm[:2])
                    settled = settled+1 if error < .95 else 0
                    sent.append(arm.send_stream_goal(action.q_next_deg, None, self.kin.bounds, actual_pose=pose,
                                                     max_step_deg=action.max_step_deg))
                    if settled > 21:
                        break
                self.assertLess(index, 25*30-1)
                self.assertLess(error, .95)
                self.assertGreater(np.ptp(np.stack(sent), axis=0).max(), bus.degrees_per_tick)

    def test_pre_motion_guard_rejects_late_segment_without_register_writes(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        start = arm.motor_snapshot()[0][:5]
        middle = start + .2
        target = start + .4
        visited = []

        def guard(a, b):
            visited.append(b)
            if np.allclose(b, target):
                raise ValueError("late path violation")

        with self.assertRaisesRegex(ValueError, "late path"):
            arm.move_smooth_to(target, None, self.kin.bounds, via_deg=(middle,), step_guard=guard)
        self.assertEqual(len(visited), 2)
        self.assertEqual(bus.writes, [])

    def test_preserve_gripper_preload_and_freeze_open_goal(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        bus.goal["gripper"] = 2150
        with self.assertRaisesRegex(RuntimeError, "closing preload"):
            arm.configure_servo_mode(preserve_gripper_goal=True)
        self.assertEqual(bus.writes, [])
        arm.hold_current_pose(self.kin.bounds, preserve_gripper_goal=True)
        self.assertEqual(bus.writes[-1][1]["gripper"], 1818)
        bus.goal["gripper"] = 1792
        arm.configure_servo_mode(preserve_gripper_goal=True)
        arm.hold_current_pose(self.kin.bounds, preserve_gripper_goal=True)
        self.assertNotIn("gripper", bus.writes[-1][1])
        sync_write = bus.sync_write

        def corrupt_preload(register, values, *, normalize):
            sync_write(register, values, normalize=normalize)
            bus.goal["gripper"] = bus.position["gripper"] + 1

        with (patch.object(bus, "sync_write", side_effect=corrupt_preload),
              self.assertRaisesRegex(RuntimeError, "Hold Goal_Position readback invalidated the gripper preload")):
            arm.hold_current_pose(self.kin.bounds, preserve_gripper_goal=True)
        bus.powered = False
        arm.hold_current_pose(self.kin.bounds, preserve_gripper_goal=True)
        self.assertEqual(bus.writes[-1][1]["gripper"], 1818)

    def test_stream_gripper_request_is_slewed_and_quantized(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        opening = arm.open_gripper_percent()
        self.assertGreater(opening-arm.motor_snapshot()[0][-1], 8.)
        for target in (opening, opening, 0., opening, 0.):
            pose, _ = arm.motor_snapshot()
            previous = arm._last_sent_gripper
            arm.send_stream_goal(pose[:5], target, self.kin.bounds, actual_pose=pose)
            actual = arm.motor_snapshot()[0][-1]
            self.assertLessEqual(abs(actual-pose[-1]), self.cfg["motion"]["gripper_step"]+1e-8)
            if previous is not None:
                self.assertLessEqual(abs(actual-previous), self.cfg["motion"]["gripper_step"]+1e-8)
        arm.hold_current_pose(self.kin.bounds)
        self.assertIsNone(arm._last_sent_gripper)

    def test_actual_cube_normal_selects_candidates_warns_and_rejects(self):
        def rotation_about_x(degrees):
            a = np.deg2rad(degrees)
            c, s = np.cos(a), np.sin(a)
            return np.array([[1., 0, 0], [0, c, -s], [0, s, c]])

        for roll, should_reject in ((7., False), (12.1, False), (17.9, False), (18., False),
                                    (18.0001, True), (18.1, True)):
            with self.subTest(roll=roll):
                ctl = StackedPBVSController(self.cfg, self.kin)
                machine = M22StateMachine(self.cfg, self.kin, ctl)
                # 候选姿态的 cube 局部法向偏斜，不能只看工具俯角。
                q_vertical = self.kin.topdown_ik(np.array([239., -27., 51.]), 0., self.green.yaw_deg)
                R = self.kin.forward_tool(q_vertical)[:3, :3]
                blue = replace(ctl.blue_pose(q_vertical), rotation_tool_cube=R.T @ rotation_about_x(roll))
                tilts = []

                def reachable(_point, tilt, _yaw, _seed, _blue, **_kwargs):
                    tilts.append(tilt)
                    return q_vertical

                # 隔离倾角判据。伪造的竖直姿态没有真实悬停高度，不能用于撤离预检。
                preview = StateAction(ActionType.EXECUTE_RELEASE, q_vertical)
                with patch.object(machine, "_ik_bottom", side_effect=reachable), \
                        patch.object(machine, "_preview_release", return_value=preview) as release, \
                        patch.object(machine, "_plan_step"), \
                        patch.object(ctl, "signed_tilt_and_jacobian", return_value=(np.deg2rad(15.), np.zeros(5))):
                    if should_reject:
                        with self.assertRaisesRegex(ValueError, "18° cube normal"):
                            machine._plan_transit(q_vertical, self.green, blue, skip_transit=True)
                        release.assert_not_called()
                        self.assertIsNone(machine.place_tilt_deg)
                        continue
                    machine._plan_transit(q_vertical, self.green, blue, skip_transit=True)
                self.assertTrue(set(machine.stack["place_tilt_candidates_deg"]).issubset(tilts))
                self.assertAlmostEqual(machine.actual_place_cube_tilt_deg, roll, places=5)
                self.assertEqual(machine.place_tilt_deg, 0.)
                self.assertTrue(machine.place_tilt_warning)

    def test_complete_path_falls_back_when_flattest_branch_hits_roll_limit(self):
        # 01:59 交接姿态。低倾角分支在悬停时 F5 达到 -25°，另一个对称分支可达。
        cfg = load_config()
        q = np.array([-39.78, -2.154, .703, 83.824, -57.802])
        grasp = np.array([-40.3956044, 19.5604396, -.967033, 78.1098901, -57.8021978])
        for x, y, yaw, expected in ((257., -21., 60., 6.87), (280., 35., 75., 7.34)):
            with self.subTest(x=x):
                ctrl = StackedPBVSController(cfg, self.kin, grasp_q_deg=grasp, grasp_yaw_deg=65.642)
                machine = M22StateMachine(cfg, self.kin, ctrl)
                green = observation([x, y, 37.94846], yaw)
                action = machine._plan_transit(q, green, ctrl.blue_pose(q))
                self.assertEqual(machine._target_yaw_deg, yaw - 90.)
                self.assertAlmostEqual(machine.actual_place_cube_tilt_deg, expected, delta=.02)
                self.assertTrue(-140. < action.q_deg[4] < -35.)
                self.assertEqual(action.kind, ActionType.SMOOTH_MOVE)
                # 在悬停回抬后只允许重用同一分支。
                hover = action.q_deg
                self.assertIsNone(machine._plan_transit(hover, green, ctrl.blue_pose(hover), skip_transit=True))
                self.assertEqual(machine._target_yaw_deg, yaw - 90.)

    def test_213222_prefers_equivalent_yaw_outside_roll_brake_before_normal_tilt(self):
        # 21:32 的 8 帧绿块融合和第 12 拍反馈。持物旋转由标定摘要与蓝块顶心近似重建。
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        ctrl.nominal_rotation_tool = Rotation.from_matrix([
            [-.05130956, .99512915, .08417427],
            [.99699861, .04614788, .06216222],
            [.05797498, .08711115, -.99451021],
        ]).as_matrix()
        ctrl.nominal_bottom_offset_tool_mm = np.array([-1.57402522, -1.06733611, 27.6436])
        machine = M22StateMachine(cfg, self.kin, ctrl)
        q = np.array([-32.044, 18.505, -27.692, 86.725, -91.121])
        green = observation([246.8875, -19.5395, 37.5675], 22.378525)
        blue = ctrl.blue_pose(q)
        action = machine._plan_transit(q, green, blue)
        self.assertEqual(machine._target_yaw_deg, green.yaw_deg)
        self.assertAlmostEqual(machine.planned_roll_room_deg, 33.46, delta=.1)
        self.assertAlmostEqual(machine.actual_place_cube_tilt_deg, 7.30, delta=.1)
        self.assertTrue(machine.place_tilt_warning)
        self.assertAlmostEqual(action.q_deg[4], -59.77, delta=.1)

    def test_roll_brake_fallback_maximizes_worst_waypoint_room_without_aborting(self):
        cfg = load_config()
        cfg["m22_stack"].update(place_tilt_candidates_deg=[5.], hover_tilt_candidates_deg=[15.])
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        lo, hi = (v[4] for v in ctrl.bounds)

        def pose(roll):
            return np.r_[self.q[:4], roll]

        def ik(_point, _tilt, yaw, *_args, **_kwargs):
            if yaw == self.green.yaw_deg:
                return pose(lo + 12.)
            if yaw == self.green.yaw_deg + 90.:
                return pose(hi - 7.)
            raise ValueError("unreachable")

        def transit(_q, _green, _blue, hover, _tilt, yaw):
            # 第一条路径预放位有 12°，转运途经点却只剩 3°。两条均在硬限位内。
            via = pose(lo + 3.) if yaw == self.green.yaw_deg else hover
            return StateAction(ActionType.SMOOTH_MOVE, hover, (via,))

        with (patch.object(machine, "_ik_bottom", side_effect=ik),
              patch.object(machine, "_cube_tilt", side_effect=lambda q, _: 1. if q[4] < -90. else 8.),
              patch.object(machine, "_preview_release",
                           side_effect=lambda q, *_: StateAction(ActionType.EXECUTE_RELEASE, q)),
              patch.object(machine, "_preview_descent", side_effect=lambda h, p, *_: [h, p]),
              patch.object(machine, "_transit_path", side_effect=transit),
              patch.object(ctrl, "signed_tilt_and_jacobian", return_value=(np.deg2rad(15.), np.zeros(5)))):
            action = machine._plan_transit(self.q, self.green, ctrl.blue_pose(self.q))
        self.assertEqual(action.kind, ActionType.SMOOTH_MOVE)
        self.assertEqual(machine._target_yaw_deg, self.green.yaw_deg + 90.)
        self.assertAlmostEqual(machine.planned_roll_room_deg, 7.)

    def test_roll_brake_checks_other_transit_tilts_for_same_hover(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        blue = ctrl.blue_pose(self.q)
        hover = np.r_[self.q[:4], -80.]
        tried = set()

        def ik(_point, tilt, *_args, **_kwargs):
            tried.add(tilt)
            return np.r_[self.q[:4], {15.: -147., 20.: -120., 25.: -125.}[tilt]]

        with patch.object(machine, "_ik_bottom", side_effect=ik), patch.object(machine, "_plan_step"):
            action = machine._transit_path(self.q, self.green, blue, hover, 15., self.green.yaw_deg)
        self.assertEqual(tried, {15., 20.})
        self.assertTrue(all(q[4] == -120. for q in action.via_deg))
        np.testing.assert_array_equal(action.q_deg, hover)

    def test_recorded_stack_prefers_shorter_transit_with_flex_room(self):
        # 01:59 初始 8 帧估计的持物变换。15° 与 20° 的 F4 余量都超过 0.1°。
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        ctrl.nominal_rotation_tool = Rotation.from_matrix([
            [-.05371795, .99639271, .06569592],
            [.99492490, .05901231, -.08149837],
            [-.08508125, .06098458, -.99450594],
        ]).as_matrix()
        ctrl.nominal_bottom_offset_tool_mm = np.array([-4.23819383, 2.13822813, 24.40385326])
        machine = M22StateMachine(cfg, self.kin, ctrl)
        q = np.array([-39.78, -2.066, .967, 83.824, -57.802])
        green = observation([257.036, -20.589, 37.94846], 33.743)
        machine._plan_transit(q, green, ctrl.blue_pose(q))
        self.assertEqual(machine.hover_tilt_deg, 15.)
        self.assertAlmostEqual(machine.actual_place_cube_tilt_deg, 6.09, delta=.02)

    def test_rejected_exit_cannot_commit_candidate_or_issue_transit(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        with patch.object(machine, "soft_open_goal", side_effect=ValueError("blocked exit")) as plan, \
                patch.object(machine, "_transit_path") as transit:
            with self.assertRaisesRegex(ValueError, "blocked exit"):
                machine._plan_transit(self.q, self.green, ctrl.blue_pose(self.q))
        self.assertGreater(plan.call_count, 1)
        transit.assert_not_called()
        self.assertIsNone(machine._target_yaw_deg)
        self.assertIsNone(machine.hover_tilt_deg)
        self.assertIsNone(machine.place_tilt_deg)

    def test_static_green_xy_yaw_noise_cannot_reset_lock_or_block_descent(self):
        machine, ctrl, q = self._release_machine()
        machine.hand_guard = False
        machine.locked_green = machine._anchor = None
        q = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2],
                                     self.green.top_z_mm + machine.stack["hover_clearance_mm"]],
                               machine.hover_tilt_deg, self.green.yaw_deg, q, ctrl.blue_pose(q), lowest_z=True)

        def sample(i):
            t = i / 30.
            sign = 1 if i % 2 else -1
            green = observation(self.green.center_xyz_base_mm + [6.*sign, 0., 0.],
                                self.green.yaw_deg + 7.*sign, t)
            blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
            return machine.step(t, q, np.zeros(5), green, blue, True, "clear", frame_timestamp_s=t)

        with patch.object(machine, "_plan_transit", return_value=None) as plan:
            for i in range(machine.stack["green_lock_frames"]):
                sample(i)
            self.assertEqual(machine.state, State.TRACK_HOVER)
            target = machine.locked_green
            np.testing.assert_allclose(target.center_xyz_base_mm, self.green.center_xyz_base_mm)
            self.assertAlmostEqual(target.yaw_deg, self.green.yaw_deg)
            for i in range(i+1, 40):
                sample(i)
                self.assertIs(machine.locked_green, target)
                self.assertIn(machine.state, (State.TRACK_HOVER, State.GUARDED_DESCENT))
            self.assertEqual(machine.state, State.GUARDED_DESCENT)
            self.assertIs(machine._anchor, target)
            plan.assert_called_once()
            machine.state = State.LOCK_GREEN_TARGET
            sample(40)
            self.assertIs(machine.locked_green, target)
            self.assertTrue(plan.call_args.kwargs["skip_transit"])

    def test_release_guard_checks_green_height_and_freshness_without_xy_yaw_drift(self):
        machine, _, _ = self._release_machine()
        machine._clear_since = .1
        machine._last_hand_stamp = .99
        # 绿块锁定后不再要求实时绿块观测，仍校验持物、帧时效与手部清场。
        self.assertTrue(machine.release_guard_ok(1., None, holding_ok=True, hand_intrusion="clear",
                                                 frame_timestamp_s=1.))
        self.assertFalse(machine.release_guard_ok(1., None, holding_ok=False, hand_intrusion="clear",
                                                  frame_timestamp_s=1.))
        self.assertFalse(machine.release_guard_ok(1., None, holding_ok=True, hand_intrusion="clear",
                                                  frame_timestamp_s=0.))
        self.assertFalse(machine.release_guard_ok(1., None, holding_ok=True, hand_intrusion="intrusion",
                                                  frame_timestamp_s=1.))

    def test_lost_depth_holds_in_retreat_and_returns_inside_vertical_channel(self):
        machine, ctrl, q = self._release_machine()
        machine.hand_guard = True
        machine.state = State.RETREAT_HOVER
        for t, status, stamp in ((1., None, None), (2., "unknown", 2.), (3., "clear", 2.69)):
            action = machine.step(t, q, np.zeros(5), None, None, True, status, frame_timestamp_s=stamp)
            self.assertEqual(action.kind, ActionType.HOLD)
            self.assertIsNone(machine._retreat_xy)
        for i in range(30):
            t = 4.+i/30.
            action = machine.step(t, q, np.zeros(5), None, None, True, "clear", frame_timestamp_s=t)
            if action.kind == ActionType.SMOOTH_MOVE:
                route = (*action.via_deg, action.q_deg)
                for a, b in zip((q, *route[:-1]), route, strict=True):
                    self.kin.check_retreat_channel(a, b, self.kin.tcp_offset_mm+action.carried.offset_tool_mm,
                                                   action.retreat_xy_mm)
                break
            self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
            a = machine._bottom_at(q, action.carried)
            b = machine._bottom_at(action.q_deg, action.carried)
            self.assertGreaterEqual(b[2], a[2]-1e-6)
            self.assertLessEqual(np.linalg.norm(b[:2]-action.retreat_xy_mm), 2.)
            q = action.q_deg

    def test_disjoint_or_unstable_observations_do_not_verify(self):
        blue = observation([*self.green.center_xyz_base_mm[:2], 77.6], self.green.yaw_deg)
        frames = [self.cam.render(self.green, stamp=0.), self.cam.render(None, blue, stamp=1.)]
        report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), self.cfg, locked_green=self.green)
        self.assertEqual((report.green_frames, report.blue_frames, report.paired_frames), (1, 1, 0))
        self.assertFalse(report.passed)
        frames = [self.cam.render(self.green, replace(blue, center_xyz_base_mm=blue.center_xyz_base_mm+[i, 0., 0.]),
                                  stamp=float(i)) for i in (-2., 2.)]
        report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), self.cfg, locked_green=self.green)
        self.assertEqual(report.paired_frames, 2)
        self.assertFalse(report.passed)

    def test_planners_invoke_health_poll(self):
        times = []
        machine, ctrl, q = self._release_machine(poll_fn=lambda: times.append("stack"))
        initial = len(times)
        machine._plan_transit(self.q, self.green, ctrl.blue_pose(self.q))
        self.assertGreater(len(times)-initial, 8)
        initial = len(times)
        machine._plan_release(q, self.green, ctrl.blue_pose(q))
        self.assertGreater(len(times)-initial, 12)
        pick = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False, lambda: times.append("pick"))
        pre = self.kin.topdown_ik(np.array([221., -40., 62.6]), 25., 8., seed=self.q)
        pick._plan_plunge(self.kin.forward_tcp(pre)[:3, 3], 19.6, pre, 8.)
        self.assertGreaterEqual(times.count("pick"), 10)

    def test_config_rejects_speed_ceilings_and_hue_overlap(self):
        baseline = Path(__file__).resolve().parents[1] / "config" / "task2.json"
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp) / "config.json"
            for key, too_high in (("control_hz", 61), ("track_speed_deg_s", 61),
                                  ("descent_speed_deg_s", 41), ("max_accel_deg_s2", 401),
                                  ("descent_speed_mm_s", 41)):
                cfg = json.loads(baseline.read_text())
                sub = "state_machine" if key == "descent_speed_mm_s" else "pbvs"
                cfg["m22_stack"][sub][key] = too_high
                path.write_text(json.dumps(cfg))
                with self.assertRaisesRegex(ValueError, key):
                    load_config(path)
            cfg = json.loads(baseline.read_text())
            cfg["gemini305"]["green_hsv"][0][1][0] = 94
            path.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "hue intervals overlap"):
                load_config(path)

    def test_config_rejects_ineffective_hand_guard_before_constructing_devices(self):
        baseline = Path(__file__).resolve().parents[1] / "config" / "task2.json"
        with (tempfile.TemporaryDirectory() as temp,
              patch.object(runner, "Gemini305Stream") as gemini,
              patch.object(runner, "WristCameraStream") as wrist,
              patch.object(runner, "SO101ServoBus") as arm):
            path = Path(temp) / "config.json"
            for key, value in (("hand_max_height_base_mm", 50), ("hand_min_height_above_green_mm", 120),
                               ("hand_min_area_px", 5000), ("hand_trigger_frames", 20)):
                with self.subTest(key=key), redirect_stderr(io.StringIO()) as error:
                    cfg = json.loads(baseline.read_text())
                    cfg["m22_stack"]["state_machine"][key] = value
                    path.write_text(json.dumps(cfg))
                    with self.assertRaisesRegex(ValueError, key):
                        load_config(path)
                    self.assertEqual(runner.main(["--config", str(path)]), 1)
                    self.assertIn(key, error.getvalue())
        for device in (gemini, wrist, arm):
            device.assert_not_called()

    def test_continuous_touchdown_rejects_slip_twist_and_penetration(self):
        machine, ctrl, pre = self._release_machine()
        action = machine._plan_release(pre, self.green, ctrl.blue_pose(pre))
        q = action.q_deg
        stamp = 1.
        green = replace(self.green, timestamp_s=stamp)
        machine._clear_since = .1
        machine._last_hand_stamp = .99
        machine._hand_status = "clear"
        blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., stamp)
        frame = runner._StackFrame(None, stamp, green, blue, "clear", q, None, q)
        self.assertTrue(runner._touchdown_guard(machine, frame, stamp, holding_ok=True))
        faults = (
            replace(blue, center_xyz_base_mm=blue.center_xyz_base_mm+[5., 0., 0.]),
            replace(blue, yaw_deg=blue.yaw_deg+8.),
            replace(blue, center_xyz_base_mm=blue.center_xyz_base_mm-[0., 0., 2.]),
        )
        for suspect in faults:
            self.assertFalse(runner._touchdown_guard(machine, replace(frame, blue=suspect),
                                                     stamp, holding_ok=True, final=False))

    def test_unknown_before_first_opening_write_never_resumes_on_shifted_green(self):
        machine, ctrl, q = self._release_machine()
        action = machine._plan_release(q, self.green, ctrl.blue_pose(q))
        machine.state = State.RELEASE_AND_RETREAT
        machine._issue(action)
        clock = self._clock()
        machine._clear_since = .1
        machine._last_hand_stamp = .99
        machine._hand_status = "clear"
        bus = EncoderBus(np.clip(q, self.kin.bounds[0]+.09, self.kin.bounds[1]-.09))
        arm = bus.arm(self.cfg, self.kin)
        original_move = arm.move_smooth_to
        is_opening = False
        open_attempts = 0
        opening_guard_frames = 0

        def move(goal, opening, bounds, **kwargs):
            nonlocal is_opening, open_attempts
            is_opening = opening is not None
            open_attempts += int(is_opening)
            return original_move(goal, opening, bounds, **kwargs)

        def observe(stamp, pose):
            nonlocal opening_guard_frames
            if is_opening:
                opening_guard_frames += 1
            hand = "unknown" if opening_guard_frames == 1 else "clear"
            xyz = self.green.center_xyz_base_mm + ([10., 0., 0.] if opening_guard_frames > 1 else [0., 0., 0.])
            blue = held_cube(self.kin, pose, ctrl, np.zeros(3), 0., 40., stamp)
            green = observation(xyz, self.green.yaw_deg, stamp)
            return runner._StackFrame(None, stamp, green, blue, hand, pose, None, pose)

        vision = SimpleNamespace(released=False, observe=observe)
        args = argparse.Namespace(show=False)
        live = runner._LiveArm(arm, self.kin.bounds, args)
        with (patch.object(arm, "move_smooth_to", side_effect=move),
              patch.object(runner, "time", clock), patch.object(servo_module, "time", clock)):
            runner._execute_stack_move(live, machine, vision, action)
        self.assertEqual(open_attempts, 1)
        self.assertEqual(opening_guard_frames, 1)
        self.assertFalse(vision.released)
        self.assertEqual(machine.state, State.RETREAT_HOVER)
        self.assertEqual(bus.position["gripper"], 1818)
        self.assertFalse(any(values.get("gripper", 0)>1818 for _, values in bus.writes))
        # 绿块锁定后不再重测绿块；若持物蓝块随后偏离，最终开爪守卫仍拒绝放行。
        frame = observe(clock.now, arm.motor_snapshot()[0][:5])
        shifted_blue = replace(frame.blue, center_xyz_base_mm=frame.blue.center_xyz_base_mm + [10., 0., 0.])
        self.assertFalse(runner._touchdown_guard(machine, replace(frame, blue=shifted_blue),
                                                 clock.now, holding_ok=True, final=True))

    def test_snapshot_stall_after_guard_blocks_transit_and_opening_writes(self):
        for phase in ("transit", "opening", "transit freeze failure"):
            with self.subTest(phase=phase):
                machine, ctrl, q = self._release_machine()
                if phase == "opening":
                    machine.state = State.RELEASE_AND_RETREAT
                    action = machine._plan_release(q, self.green, ctrl.blue_pose(q))
                else:
                    q = self.q
                    action = machine._plan_transit(q, self.green, ctrl.blue_pose(q))
                machine._issue(action)
                machine._clear_since = .1
                machine._last_hand_stamp = .99
                machine._hand_status = "clear"
                clock = self._clock()
                high = self.cfg["gripper_ticks"]["holding_tick_range"][1]
                bus = EncoderBus(np.clip(q, self.kin.bounds[0]+.09, self.kin.bounds[1]-.09), gripper_tick=high)
                arm = bus.arm(self.cfg, self.kin)
                original_move, snapshot, quantize, write = (
                    arm.move_smooth_to, arm.motor_snapshot, arm._quantized_goal, bus.sync_write)
                stall_pending = stalled = False
                guard_passes = 0
                stale_targets, stale_writes = [], []

                def move(goal, gripper, bounds, *, check_cancel, **kwargs):
                    def guard():
                        nonlocal guard_passes, stall_pending
                        denied = check_cancel()
                        if not denied and (phase == "opening") == (gripper is not None):
                            guard_passes += 1
                            stall_pending = guard_passes == (1 if phase == "opening" else 6)
                        return denied

                    return original_move(goal, gripper, bounds, check_cancel=guard, **kwargs)

                def read_feedback():
                    nonlocal stall_pending, stalled
                    if stall_pending:
                        stall_pending = False
                        stalled = True
                        clock.sleep(.350)
                    return snapshot()

                def quantized_target(*args, **kwargs):
                    target, ticks = quantize(*args, **kwargs)
                    if stalled:
                        stale_targets.extend(name for name, tick in ticks.items() if tick != bus.position[name])
                    return target, ticks

                def write_goal(register, ticks, *, normalize):
                    if stalled and register == "Goal_Position":
                        stale_writes.extend(name for name, tick in ticks.items() if tick != bus.position[name])
                    write(register, ticks, normalize=normalize)

                def observe(stamp, pose):
                    green = replace(self.green, timestamp_s=stamp)
                    blue = held_cube(self.kin, pose, ctrl, np.zeros(3), 0., 40., stamp)
                    return runner._StackFrame(None, stamp, green, blue, "clear", pose, None, pose)

                live = runner._LiveArm(arm, self.kin.bounds, argparse.Namespace(show=False))
                vision = SimpleNamespace(observe=observe, released=False)
                freeze_error = OSError("simulated smooth freeze failure") if phase == "transit freeze failure" else None
                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(arm, "move_smooth_to", side_effect=move),
                      patch.object(arm, "motor_snapshot", side_effect=read_feedback),
                      patch.object(arm, "_quantized_goal", side_effect=quantized_target),
                      patch.object(bus, "sync_write", side_effect=write_goal),
                      patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose,
                                   side_effect=freeze_error) as hold,
                      patch.object(machine, "complete_action", wraps=machine.complete_action) as complete):
                    if freeze_error is None:
                        runner._execute_stack_move(live, machine, vision, action)
                    else:
                        with self.assertRaisesRegex(RuntimeError, "Six-motor freeze failed.*smooth freeze") as raised:
                            runner._execute_stack_move(live, machine, vision, action)
                        self.assertIs(raised.exception.__cause__, freeze_error)
                        complete.assert_not_called()
                self.assertTrue(stalled)
                self.assertTrue(stale_targets)
                if phase == "opening":
                    self.assertIn("gripper", stale_targets)
                self.assertEqual(stale_writes, [])
                self.assertFalse(vision.released)
                self.assertLessEqual(bus.position["gripper"], high)
                self.assertFalse(any(ticks.get("gripper", 0) > high for _, ticks in bus.writes))
                hold.assert_called_once()
                if freeze_error is None:
                    self.assertEqual(machine.state, State.RETREAT_HOVER)
                    self.assertEqual(machine.last_transition_reason, "Observation expired before Goal_Position write")

    def test_touchdown_and_release_include_exactly_18_degrees(self):
        machine, ctrl, q = self._release_machine()
        for angle in (18., 18.0001):
            with self.subTest(angle=angle):
                rotation = Rotation.from_euler("x", angle, degrees=True).as_matrix()
                bottom = self.green.center_xyz_base_mm.copy()
                bottom[2] += 1.5 + 20.*np.sum(abs(rotation[2, :2]))
                estimate = observation(bottom + 40.*rotation[:, 2], self.green.yaw_deg, rotation=rotation)
                self.assertEqual(machine.release_pose_ok(self.green, estimate), angle == 18.)
                measured = machine.live_blue_geometry(estimate, 40.)[2]
                with patch.object(machine, "_cube_tilt", return_value=measured):
                    if angle == 18.:
                        action = machine._plan_release(q, self.green, ctrl.blue_pose(q))
                        self.assertEqual(action.kind, ActionType.EXECUTE_RELEASE)
                    else:
                        with self.assertRaisesRegex(ValueError, "Touchdown exceeds 18°"):
                            machine._plan_release(q, self.green, ctrl.blue_pose(q))

    def test_rgbd_measured_14_2_degree_held_cube_at_current_and_legacy_limits(self):
        self._check_release_fits(14.2, allowed=True)

    def test_rgbd_release_rejects_21_2_degree_held_cube(self):
        self._check_release_fits(21.2, allowed=False)

    def _check_release_fits(self, input_angle, *, allowed):
        machine, ctrl, _ = self._release_machine()
        q = self.kin.topdown_ik(np.array([239., -27., 43.]), 0., self.green.yaw_deg,
                                tcp_mm=self.kin.tcp_offset_mm+ctrl.nominal_bottom_offset_tool_mm, exact_yaw=True)
        nominal = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., 0.)
        camera = GeminiRenderer(self.cfg)

        def render(angle, azimuth):
            direction = np.deg2rad(azimuth)
            axis = np.array([np.cos(direction), np.sin(direction), 0.])
            R = Rotation.from_rotvec(np.deg2rad(angle)*axis).as_matrix() @ nominal.rotation_base_cube
            bottom = nominal.bottom_center(40.)
            bottom[2] = self.green.top_z_mm+1.5+20*np.sum(abs(R[2, :2]))
            truth = observation(bottom+40.*R[:, 2], nominal.yaw_deg, 0., R)
            rgb, depth, _ = camera.render(self.green, truth, kin=self.kin, q=q)
            return rgb, depth

        def estimate_pose(rgb, depth, hint=None):
            estimate = detect_held_blue_cube_rgbd(
                rgb, depth, *self.camera_args(), self.kin, q, self.gem["blue_hsv"],
                grasp_depth_mm=self.cfg["state_machine"]["grasp_depth_mm"],
                expected_tilt_R=ctrl.model_tilt_rotation(q), workspace_xy_mm=self.kin.workspace,
                tracking_hint=hint, release_check=True)
            self.assertIsNotNone(estimate)
            self.assertTrue(estimate.tilt_measured)
            return estimate

        level = estimate_pose(*render(0., 0.))
        self.assertTrue(machine.release_pose_ok(self.green, level))
        self.assertFalse(machine.release_pose_ok(self.green, replace(level, edge_rmse_px=2.21)))
        self.assertFalse(machine.release_pose_ok(self.green, replace(level, surface_residual_median_mm=1.81)))
        self.assertFalse(machine.release_pose_ok(self.green, replace(level, tilt_measured=False)))

        wrapped = replace(level, yaw_deg=level.yaw_deg+90.,
                          rotation_base_cube=level.rotation_base_cube @ Rotation.from_euler(
                              "z", 90., degrees=True).as_matrix())

        def check_limits(estimate):
            self.assertEqual(machine.release_pose_ok(self.green, estimate), allowed)
            if not allowed:
                self.assertGreater(machine.live_blue_geometry(estimate, 40.)[2], 18.)
                return
            # 同一组有噪声的 14.2° 图像在现行 18° 内，仍须能分辨出超过历史 12° 上限。
            with patch("task2_visual_servoing.control.m22_state_machine.PLACE_TILT_MAX_DEG", 12.):
                self.assertFalse(machine.release_pose_ok(self.green, estimate))

        for azimuth in range(0, 360, 30):
            rgb, depth = render(input_angle, azimuth)
            for hint_mode, hint in ((None, None), (0, level), (90, wrapped)):
                with self.subTest(azimuth=azimuth, hint=hint_mode):
                    check_limits(estimate_pose(rgb, depth, hint))

        for azimuth in (30, 60, 90):
            for seed in range(20):
                with self.subTest(azimuth=azimuth, seed=seed):
                    camera.rng = np.random.default_rng(seed)
                    check_limits(estimate_pose(*render(input_angle, azimuth)))

    def test_disabled_hand_guard_is_permitted_for_live_m22(self):
        cfg = load_config()
        self.assertFalse(cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"])
        for flags in ([], ["--track-only"], ["--m22-only"], ["--m22-only", "--track-only"],
                      ["--dry-run", "--disable-hand-guard"], ["--pick-only", "--disable-hand-guard"]):
            with self.subTest(flags=flags):
                runner._validate_live_hand_guard(cfg, runner._arguments(flags))
        machine = M22StateMachine(cfg, self.kin, StackedPBVSController(cfg, self.kin))
        self.assertFalse(machine.hand_guard)
        self.assertTrue(machine._clear(1.0))

    def test_powered_motor_in_wrong_mode_disconnects_without_goal_writes(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        motor = next(iter(bus.motors))
        read = bus.read

        def wrong_mode(register, name, *, normalize):
            if register == "Operating_Mode" and name == motor:
                return 1
            return read(register, name, normalize=normalize)

        gemini = Mock()
        args = runner._arguments(["--m22-only"])
        with (patch.object(bus, "read", side_effect=wrong_mode),
              patch.object(arm, "connect") as connect, patch.object(arm, "disconnect") as disconnect,
              patch.object(arm, "read_joint_bounds", return_value=self.kin.bounds),
              patch.object(runner, "Gemini305Stream", return_value=gemini),
              patch.object(runner, "SO101ServoBus", return_value=arm),
              redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, "powered in another mode")):
            runner._run_live(self.cfg, self.kin, args)
        connect.assert_called_once_with()
        disconnect.assert_called_once_with()
        gemini.close.assert_called_once_with()
        self.assertEqual([values for register, values in bus.writes if register == "Goal_Position"], [])

    def test_servo_startup_revalidates_feedback_before_goal_or_torque_writes(self):
        for powered in (True, False):
            for drift in (40, 1):
                with self.subTest(powered=powered, drift=drift):
                    bus = EncoderBus(self.q)
                    bus.powered = powered
                    arm = bus.arm(self.cfg, self.kin)
                    initial_ticks = bus.position.copy()
                    write = bus.write

                    def write_with_drift(register, motor, value):
                        write(register, motor, value)
                        if register == "Torque_Limit":
                            bus.position["shoulder_lift"] += drift

                    with patch.object(bus, "write", side_effect=write_with_drift):
                        if drift == 40:
                            with self.assertRaisesRegex(RuntimeError, "drifted excessively during servo initialization"):
                                arm.configure_servo_mode()
                        else:
                            arm.configure_servo_mode()
                    goal_writes = [values for register, values in bus.writes if register == "Goal_Position"]
                    torque_writes = [values for register, values in bus.writes if register == "Torque_Enable"]
                    if drift == 40:
                        self.assertEqual(goal_writes, [])
                        self.assertEqual(torque_writes, [])
                    else:
                        initial_ticks["shoulder_lift"] += drift
                        self.assertEqual(goal_writes, [initial_ticks])
                        self.assertEqual(len(torque_writes), 0 if powered else len(bus.motors))

    def test_servo_startup_rechecks_preserved_gripper_preload(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        write = bus.write

        def lose_preload(register, motor, value):
            write(register, motor, value)
            if register == "Torque_Limit":
                bus.position["gripper"] = self.cfg["gripper_ticks"]["holding_tick_range"][1] + 1

        with (patch.object(bus, "write", side_effect=lose_preload),
              self.assertRaisesRegex(RuntimeError, "drifted excessively during servo initialization")):
            arm.configure_servo_mode(preserve_gripper_goal=True)
        self.assertFalse(any(register in ("Goal_Position", "Torque_Enable") for register, _ in bus.writes))

    def test_servo_startup_aborts_on_dropped_goal_write(self):
        for missing in (False, True):
            with self.subTest(missing=missing):
                bus = EncoderBus(self.q)
                bus.powered = False
                arm = bus.arm(self.cfg, self.kin)
                target = bus.position["shoulder_pan"]
                stale = target + 100
                if missing:
                    del bus.goal["shoulder_pan"]
                else:
                    bus.goal["shoulder_pan"] = stale
                with (patch.object(bus, "sync_write") as drop,
                      self.assertRaisesRegex(
                          RuntimeError, f"Startup Goal_Position readback mismatch on shoulder_pan: "
                          f"expected {target}, got {None if missing else stale}")):
                    arm.configure_servo_mode()
                drop.assert_called_once_with("Goal_Position", bus.position, normalize=False)
                self.assertFalse(any(register == "Torque_Enable" for register, _ in bus.writes))

    def test_servo_startup_aborts_on_drift_after_goal_write(self):
        bus = EncoderBus(self.q)
        bus.powered = False
        arm = bus.arm(self.cfg, self.kin)
        before = bus.position.copy()
        sync_write = bus.sync_write

        def write_then_drift(register, values, *, normalize):
            sync_write(register, values, normalize=normalize)
            bus.position["shoulder_lift"] += 40

        with (patch.object(bus, "sync_write", side_effect=write_then_drift),
              self.assertRaisesRegex(RuntimeError, "Arm or gripper drifted after startup Goal_Position write before torque enable")):
            arm.configure_servo_mode()
        self.assertEqual(bus.goal, before)
        self.assertEqual(bus.position["shoulder_lift"], before["shoulder_lift"] + 40)
        self.assertFalse(any(register == "Torque_Enable" for register, _ in bus.writes))

    def test_dropped_hold_goal_write_escalates_out_of_stack(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        target = bus.position["shoulder_pan"]
        bus.goal["shoulder_pan"] = target + 100
        mismatch = f"Hold Goal_Position readback mismatch on shoulder_pan: expected {target}, got {target + 100}"

        with (patch.object(bus, "sync_write") as drop,
              self.assertRaisesRegex(RuntimeError, mismatch)):
            arm.hold_current_pose(self.kin.bounds)
        drop.assert_called_once_with("Goal_Position", bus.position, normalize=False)

        machine, ctrl, _ = self._release_machine()
        q = arm.motor_snapshot()[0][:5]
        action = StateAction(ActionType.SMOOTH_MOVE, q, carried=ctrl.blue_pose(q), path_floors_mm=(38.1,))
        machine.step = Mock(side_effect=(action, StateAction(ActionType.ABORT, reason="stop test")))
        vision = Mock()
        vision.observe.return_value = None
        live = runner._LiveArm(arm, self.kin.bounds, runner._arguments([]))
        with (patch.object(runner, "M22StateMachine", return_value=machine),
              patch.object(runner, "_StackVision", return_value=vision),
              patch.object(machine, "complete_action") as complete,
              patch.object(bus, "sync_write") as drop, redirect_stdout(io.StringIO()),
              self.assertRaisesRegex(RuntimeError, f"Six-motor freeze failed after Guard canceled smooth motion: {mismatch}")
              as raised):
            runner._run_stack(self.cfg, self.kin, live, None, None)
        self.assertEqual(str(raised.exception.__cause__), mismatch)
        drop.assert_called_once_with(
            "Goal_Position", {name: tick for name, tick in bus.position.items() if name != "gripper"}, normalize=False)
        complete.assert_not_called()

    def test_partial_torque_enable_retains_power_and_disconnects(self):
        for drop_hold in (False, True):
            with self.subTest(drop_hold=drop_hold):
                bus = EncoderBus(self.q, 2150)
                bus.powered = False
                arm = bus.arm(self.cfg, self.kin)
                initial_ticks = bus.position.copy()
                write, sync_write = bus.write, bus.sync_write
                failure = OSError("second torque enable failed")

                def fail_second_enable(register, motor, value):
                    write(register, motor, value)
                    if register == "Torque_Enable" and motor == "shoulder_lift":
                        raise failure
                    if register == "Torque_Enable" and motor == "shoulder_pan":
                        bus.position[motor] += 1

                def maybe_drop_hold(register, values, *, normalize):
                    if not drop_hold or len(values) > 1:
                        sync_write(register, values, normalize=normalize)

                args = runner._arguments(["--pick-only"])
                expected_pattern = (
                    r"Partial servo torque-enable failure on shoulder_lift; "
                    r"retained powered axes: \['shoulder_pan'\]\. "
                    + (r"Hold verification failed: .*Goal_Position readback mismatch on shoulder_pan.* "
                       if drop_hold else "")
                    + r"Support the arm manually before power-off\."
                )
                with (patch.object(bus, "write", side_effect=fail_second_enable),
                      patch.object(bus, "sync_write", side_effect=maybe_drop_hold) as goals,
                      patch.object(arm, "connect"), patch.object(arm, "disconnect") as disconnect,
                      patch.object(arm, "read_joint_bounds", return_value=self.kin.bounds),
                      patch.object(runner, "Gemini305Stream"), patch.object(runner, "WristCameraStream"),
                      patch.object(runner, "YoloBlueGate", return_value=Mock(device="cuda:0", imgsz=640, conf=0.45)),
                      patch.object(runner, "SO101ServoBus", return_value=arm),
                      redirect_stdout(io.StringIO()),
                      self.assertRaisesRegex(RuntimeError, expected_pattern) as raised):
                    runner._run_live(self.cfg, self.kin, args)
                self.assertIs(raised.exception.__cause__, failure)
                self.assertIsNone(arm._pose_listener)
                self.assertEqual([values for register, values in bus.writes if register == "Torque_Enable"],
                                 [{"shoulder_pan": 1}, {"shoulder_lift": 1}])
                self.assertEqual(goals.call_count, 2)
                self.assertEqual(goals.call_args_list[0].args, ("Goal_Position", initial_ticks))
                self.assertEqual(goals.call_args_list[1].args,
                                 ("Goal_Position", {"shoulder_pan": initial_ticks["shoulder_pan"] + 1}))
                notes = getattr(raised.exception, "__notes__", [])
                if drop_hold:
                    self.assertEqual(len(notes), 1)
                    self.assertIn("Goal_Position readback mismatch on shoulder_pan", notes[0])
                else:
                    self.assertEqual(notes, [])
                disconnect.assert_called_once_with()

    def test_pick_stream_dispatch_rechecks_wrist_and_gemini_after_overlay(self):
        for state, delay, external_age in ((PickState.IBVS_TRACK, .320, 0.),
                                           (PickState.IBVS_DESCENT, .050, .220)):
            with self.subTest(state=state):
                clock = self._clock()
                frame = SimpleNamespace(bgr=None, fps=30, timestamp_s=clock.now)
                wrist = Mock()
                wrist.read_latest.side_effect = (frame, TimeoutError())
                gemini = Mock()
                gemini.get_latest_cube.return_value = SimpleNamespace(
                    timestamp_s=clock.now-external_age, top_z_base_mm=self.green.top_z_mm)
                tracker = Mock()
                tracker.observe.return_value = SimpleNamespace(timestamp_s=frame.timestamp_s)
                machine = Mock(state=state, z_top_mm=None)
                machine.step.side_effect = (PickStateAction(PickAction.STREAM_JOINTS, self.q),
                                            PickStateAction(PickAction.DONE))
                arm = Mock()
                arm.motor_snapshot.return_value = np.r_[self.q, 45.], {"gripper": 1818}
                args = argparse.Namespace(track_only=False, show=True, save_overlay=None)
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=args, poll=lambda: False,
                                       overlay=lambda *_: clock.sleep(delay))
                with (patch.object(runner, "time", clock), patch.object(runner, "_annotated_overlay"),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(runner, "WristBlueTracker", return_value=tracker),
                      patch.object(runner, "_sample_q", wraps=runner._sample_q) as sample_q,
                      redirect_stdout(io.StringIO())):
                    self.assertIs(runner._run_pick(self.cfg, self.kin, live, gemini, wrist), machine)
                arm.send_stream_goal.assert_not_called()
                arm.hold_current_pose.assert_called_once_with(self.kin.bounds)
                tracker.invalidate_velocity.assert_called_once_with("write_canceled")
                tracker.reset.assert_not_called()
                machine.controller.reset.assert_called_once_with()
                self.assertIsNone(machine.step.call_args.args[3])
                self.assertEqual(len(sample_q.call_args.args[0]), 1)

    def test_final_grasp_rechecks_plunge_deadline_after_motor_read(self):
        clock = self._clock()
        bus = EncoderBus(self.q, gripper_tick=self.cfg["gripper_ticks"]["open_tick"])
        arm = bus.arm(self.cfg, self.kin)
        pose, initial_ticks = arm.motor_snapshot()
        action = PickStateAction(PickAction.EXECUTE_GRASP, pose[:5] + [.30, 0., 0., 0., 0.])
        machine = Mock(state=PickState.FINAL_GRASP, z_top_mm=self.green.top_z_mm, require_external=True)
        machine.step.side_effect = (action, PickStateAction(PickAction.DONE))
        wrist, gemini = Mock(), Mock()
        wrist.read_latest.side_effect = TimeoutError()
        gemini.get_latest_cube.return_value = SimpleNamespace(timestamp_s=clock.now)
        original_snapshot = arm.motor_snapshot
        stall_pending = False

        def approve(*_args):
            nonlocal stall_pending
            stall_pending = True
            return True

        def snapshot():
            nonlocal stall_pending
            if stall_pending:
                stall_pending = False
                clock.sleep(.350)
            return original_snapshot()

        machine.final_grasp_observation_ok.side_effect = approve
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments(["--pick-only"]),
                               poll=lambda: False)
        with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(arm, "motor_snapshot", side_effect=snapshot),
              patch.object(arm, "close_gripper_and_verify") as close, redirect_stdout(io.StringIO())):
            self.assertIs(runner._run_pick(self.cfg, self.kin, live, gemini, wrist), machine)
        close.assert_not_called()
        self.assertEqual(self._goal_writes(bus), [("Goal_Position", initial_ticks)])
        self._assert_soft_brake_first(bus)
        machine.complete_action.assert_called_once_with(
            1.350, action, False,
            "Observation expired before Goal_Position write", interrupted=True)

    def test_final_grasp_blocks_expired_joint_hold_and_first_closing_write(self):
        for first_write in ("joint", "gripper"):
            with self.subTest(first_write=first_write):
                clock = self._clock()
                bus = EncoderBus(self.q, gripper_tick=self.cfg["gripper_ticks"]["open_tick"])
                arm = bus.arm(self.cfg, self.kin)
                pose, initial = arm.motor_snapshot()
                action = PickStateAction(PickAction.EXECUTE_GRASP, pose[:5])
                machine = Mock(state=PickState.FINAL_GRASP, z_top_mm=self.green.top_z_mm, require_external=True)
                machine.step.side_effect = (action, PickStateAction(PickAction.DONE))
                machine.final_grasp_observation_ok.return_value = True
                wrist, gemini = Mock(), Mock()
                wrist.read_latest.side_effect = TimeoutError()
                gemini.get_latest_cube.return_value = SimpleNamespace(timestamp_s=clock.now)
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments(["--pick-only"]),
                                       poll=lambda: False)
                close, write_torque = arm.close_gripper_and_verify, bus.write
                drift = dict(initial)
                drift["shoulder_pan"] += 3

                def start_closure(*args, **kwargs):
                    if first_write == "joint":
                        clock.sleep(.350)
                        bus.position.update(drift)
                    return close(*args, **kwargs)

                def set_close_torque(*args):
                    write_torque(*args)
                    if first_write == "gripper":
                        clock.sleep(.350)

                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(arm, "move_smooth_to"),
                      patch.object(arm, "close_gripper_and_verify", side_effect=start_closure) as close_call,
                      patch.object(bus, "write", side_effect=set_close_torque), redirect_stdout(io.StringIO())):
                    self.assertIs(runner._run_pick(self.cfg, self.kin, live, gemini, wrist), machine)
                close_call.assert_called_once()
                goals = [ticks for register, ticks in bus.writes if register == "Goal_Position"]
                if first_write == "joint":
                    self.assertTrue(goals)
                    self.assertTrue(all(ticks == drift for ticks in goals), goals)
                else:
                    self.assertEqual(goals, [{name: tick for name, tick in initial.items() if name != "gripper"},
                                             initial])
                machine.complete_action.assert_called_once()
                self.assertFalse(machine.complete_action.call_args.args[2])
                self.assertTrue(machine.complete_action.call_args.kwargs["interrupted"])
                self.assertIn("Observation expired before", machine.complete_action.call_args.args[3])

    def test_stack_logs_pbvs_hold_once_until_non_hold_without_state_change(self):
        machine, ctrl, q = self._release_machine()
        machine.state = State.GUARDED_DESCENT
        ctrl._cmd_ref_q = q - [0., 5.6, 0., 0., 0.]
        hold = machine._stream(q, self.green, 1/30, 80., 20., 38.1, descent=True)
        self.assertEqual(hold.kind, ActionType.HOLD)
        self.assertIn("do not intersect on shoulder_lift", hold.reason)
        machine.step = Mock(side_effect=(hold, hold, StateAction(ActionType.SMOOTH_MOVE),
                                         hold, hold, StateAction(ActionType.ABORT, reason="stop test")))
        arm, records = Mock(), []
        arm.motor_snapshot.return_value = np.r_[q, 45.], {"gripper": 1818}
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments([]),
                               poll=lambda: False, holding_ok=lambda _: True, motion_log=records.append)
        with (patch.object(runner, "time", self._clock()), patch.object(runner, "_StackVision"),
              patch.object(runner, "_execute_stack_move"),
              patch.object(runner, "M22StateMachine", return_value=machine), redirect_stdout(io.StringIO()) as out,
              self.assertRaisesRegex(RuntimeError, "stop test")):
            runner._run_stack(self.cfg, self.kin, live, None, None)
        event = {"event": "hold", "phase": "M2.2", "state": "GUARDED_DESCENT", "reason": hold.reason}
        self.assertEqual([row for row in records if row["event"] == "hold"], [event, event])
        self.assertEqual(out.getvalue().count(f"M2.2 HOLD  {hold.reason}"), 2)
        self.assertEqual(arm.hold_current_pose.call_count, 2)

    def test_pick_logs_changed_hold_reason_without_repeating_hold_write(self):
        arm, wrist, gemini, records = Mock(), Mock(), Mock(), []
        arm.motor_snapshot.return_value = np.r_[self.q, 45.], {}
        wrist.read_latest.side_effect = TimeoutError()
        gemini.get_latest_cube.return_value = ExternalCubeEstimate(
            self.green.center_xyz_base_mm, self.green.top_z_mm, 1300, .9, .9, (0, 0, 35, 35), 0.)
        machine = Mock(state=PickState.IBVS_DESCENT, z_top_mm=self.green.top_z_mm)
        machine.step.side_effect = [PickStateAction(PickAction.HOLD, reason=reason)
                                    for reason in ("stale", "stale", "lost", "lost")] + [
                                        PickStateAction(PickAction.DONE)]
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments(["--pick-only"]),
                               poll=lambda: False, motion_log=records.append)
        with (patch.object(runner, "time", self._clock()), patch.object(runner, "_pick_machine", return_value=machine),
              redirect_stdout(io.StringIO()) as out):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
        self.assertEqual(records[0]["event"], "descent")
        self.assertEqual(records[0]["gemini_mm"], self.green.center_xyz_base_mm.round(3).tolist())
        self.assertIsNone(records[0]["wrist_mm"])
        json.dumps(records[0], allow_nan=False)
        self.assertEqual([row["reason"] for row in records if row["event"] == "hold"], ["stale", "lost"])
        self.assertEqual(out.getvalue().count("M2.1 HOLD  "), 2)
        arm.hold_current_pose.assert_called_once_with(self.kin.bounds)

    def test_stream_dispatch_rechecks_frame_age_after_overlay(self):
        for stale in ("frame", "blue", "green"):
            with self.subTest(stale=stale):
                clock = self._clock()
                machine, ctrl, q = self._release_machine()
                action = StateAction(ActionType.STREAM_JOINTS, q, floor_z_mm=30., carried=ctrl.blue_pose(q))
                machine.step = Mock(side_effect=(action, StateAction(ActionType.ABORT, reason="stop test")))
                arm = Mock()
                arm.motor_snapshot.return_value = np.r_[q, 45.], {"gripper": 1818}
                args = runner._arguments(["--show"])
                delay = .320 if stale == "frame" else .235
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=args, poll=lambda: False,
                                       holding_ok=lambda _tick: True, overlay=lambda *_: clock.sleep(delay))
                green = replace(self.green, timestamp_s=.91 if stale == "green" else 1.)
                blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., .91 if stale == "blue" else 1.)
                frame = runner._StackFrame(None, 1., green, blue, "clear", q, None, q)
                vision = SimpleNamespace(observe=lambda *_: frame, overlay=lambda *_: None)
                with (patch.object(runner, "time", clock), patch.object(runner, "_StackVision", return_value=vision),
                      patch.object(runner, "M22StateMachine", return_value=machine), redirect_stdout(io.StringIO()),
                      self.assertRaisesRegex(RuntimeError, "stop test")):
                    runner._run_stack(self.cfg, self.kin, live, None, None)
                arm.send_stream_goal.assert_not_called()
                arm.hold_current_pose.assert_called_once_with(self.kin.bounds, preserve_gripper_goal=True)

    def test_post_quantization_stream_stall_freezes_pick_and_guarded_descent(self):
        for phase in ("pick", "stack frame", "stack blue", "stack green", "stack freeze failure"):
            with self.subTest(phase=phase):
                clock = self._clock()
                bus = EncoderBus(self.q)
                arm = bus.arm(self.cfg, self.kin)
                pose, feedback_ticks = arm.motor_snapshot()
                q = pose[:5]
                goal = q + [.40, 0., 0., 0., 0.]
                quantize = arm._quantized_goal
                cached_blue, cached_green = phase == "stack blue", phase == "stack green"
                freeze_error = OSError("simulated stream freeze failure") if phase == "stack freeze failure" else None

                def stall_after_quantization(*args, **kwargs):
                    angles, ticks = quantize(*args, **kwargs)
                    self.assertGreater(max(abs(angles-q)), 0.)
                    clock.sleep(.235 if cached_blue or cached_green else .350)
                    return angles, ticks

                args = runner._arguments([])
                live = runner._LiveArm(arm, self.kin.bounds, args)
                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(arm, "_quantized_goal", side_effect=stall_after_quantization) as quantized,
                      redirect_stdout(io.StringIO())):
                    if phase == "pick":
                        machine = Mock(state=PickState.IBVS_DESCENT, z_top_mm=self.green.top_z_mm)
                        machine.step.side_effect = (PickStateAction(PickAction.STREAM_JOINTS, goal),
                                                    PickStateAction(PickAction.HOLD), PickStateAction(PickAction.DONE))
                        capture = Mock(timestamp_s=clock.now)
                        gemini, wrist, tracker = Mock(), Mock(), Mock()
                        gemini.get_latest_cube.return_value = capture
                        wrist_frame = SimpleNamespace(bgr=None, timestamp_s=clock.now)
                        wrist.read_latest.side_effect = (wrist_frame, TimeoutError(), TimeoutError())
                        tracker.observe.return_value = capture
                        with (patch.object(runner, "_pick_machine", return_value=machine),
                              patch.object(runner, "WristBlueTracker", return_value=tracker),
                              patch.object(runner, "_sample_q", wraps=runner._sample_q) as sample):
                            self.assertIs(runner._run_pick(self.cfg, self.kin, live, gemini, wrist), machine)
                        tracker.invalidate_velocity.assert_called_once_with("write_canceled")
                        tracker.reset.assert_not_called()
                        machine.controller.reset.assert_called_once_with()
                        self.assertIsNone(machine.step.call_args_list[1].args[3])
                        self.assertEqual(len(sample.call_args.args[0]), 2)
                        expected_hold = feedback_ticks
                    else:
                        machine, ctrl, _ = self._release_machine()
                        machine.state = State.GUARDED_DESCENT
                        blue = ctrl.blue_pose(q)
                        command = PBVSCommand(goal, np.zeros(5), blue, 0., 0., 0., False, .60)
                        action = StateAction(ActionType.STREAM_JOINTS, goal, floor_z_mm=38.1,
                                             carried=blue, command=command)
                        machine.step = Mock(side_effect=(action, StateAction(ActionType.HOLD),
                                                         StateAction(ActionType.ABORT, reason="stop test")))
                        green = replace(self.green, timestamp_s=.91 if cached_green else 1.)
                        blue_obs = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., .91 if cached_blue else 1.)
                        frame = runner._StackFrame(None, 1., green, blue_obs, "clear", q, None, q)
                        vision = SimpleNamespace(observe=lambda *_: frame)
                        error = "stop test" if freeze_error is None else "Six-motor freeze failed.*stream freeze"
                        with (patch.object(runner, "M22StateMachine", return_value=machine),
                              patch.object(runner, "_StackVision", return_value=vision),
                              patch.object(ctrl, "reset", wraps=ctrl.reset) as reset,
                              patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose,
                                           side_effect=freeze_error) as hold,
                              self.assertRaisesRegex(RuntimeError, error) as raised):
                            runner._run_stack(self.cfg, self.kin, live, None, None)
                        hold.assert_called_once_with(self.kin.bounds, preserve_gripper_goal=True)
                        if freeze_error is None:
                            reset.assert_called_once_with()
                            self.assertEqual(machine._hand_status, "unknown")
                            self.assertEqual(machine.step.call_count, 3)
                        else:
                            self.assertIs(raised.exception.__cause__, freeze_error)
                            machine.step.assert_called_once()
                            reset.assert_not_called()
                        self.assertEqual(bus.goal["gripper"], 1792)
                        expected_hold = {name: tick for name, tick in feedback_ticks.items() if name != "gripper"}
                quantized.assert_called_once()
                self.assertEqual(self._goal_writes(bus), [("Goal_Position", expected_hold)] if freeze_error is None else [])
                self._assert_soft_brake_first(bus)

    def test_external_hover_and_plunge_guards_skip_wrist_and_tracking(self):
        clock = self._clock()
        arm, gemini, wrist, tracker = Mock(), Mock(), Mock(), Mock()
        arm.motor_snapshot.return_value = np.r_[self.q, 45.], {"gripper": 2150}
        arm.close_gripper_and_verify.return_value = False, 1792, 0
        wrist.read_latest.side_effect = lambda _: SimpleNamespace(bgr=None, timestamp_s=clock.now)
        target = self.green.center_xyz_base_mm
        external = SimpleNamespace(center_xyz_base_mm=target, timestamp_s=clock.now)
        gemini.get_latest_cube.return_value = external
        machine = Mock(state=PickState.ACQUIRE_HOVER, z_top_mm=target[2], require_external=True)
        machine._external.return_value = external
        machine.final_grasp_observation_ok.return_value = True
        machine.step.side_effect = (
            PickStateAction(PickAction.SMOOTH_MOVE, self.q, reason="Initial hover",
                            target_source="external", target_xy_mm=target[:2]),
            PickStateAction(PickAction.EXECUTE_GRASP, self.q),
            PickStateAction(PickAction.DONE),
        )
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=Mock(return_value=False),
                               args=runner._arguments(["--pick-only"]))

        def move(*_args, check_cancel, before_write_cancel, label, z_dir, **_kwargs):
            plunge = label == "M2.1 plunge"
            self.assertEqual(z_dir, None if plunge else "auto")
            reads = wrist.read_latest.call_count
            observations = tracker.observe.call_count
            snapshots = arm.motor_snapshot.call_count
            external_reads = gemini.get_latest_cube.call_count
            for _ in range(2):
                self.assertFalse(check_cancel())
                self.assertFalse(before_write_cancel())
            self.assertEqual(wrist.read_latest.call_count, reads)
            self.assertEqual(tracker.observe.call_count, observations)
            self.assertEqual(arm.motor_snapshot.call_count - snapshots, 2 if plunge else 0)
            self.assertEqual(gemini.get_latest_cube.call_count - external_reads, 4)

        arm.move_smooth_to.side_effect = move
        with (patch.object(runner, "time", clock), patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(runner, "WristBlueTracker", return_value=tracker), redirect_stdout(io.StringIO())):
            self.assertIs(runner._run_pick(self.cfg, self.kin, live, gemini, wrist), machine)
        self.assertEqual([call.kwargs["label"] for call in arm.move_smooth_to.call_args_list],
                         ["M2.1 Initial hover", "M2.1 plunge"])
        self.assertEqual(wrist.read_latest.call_count, 3)
        self.assertEqual(tracker.observe.call_count, 3)
        self.assertEqual(machine.final_grasp_observation_ok.call_count, 3)
        for call in machine.final_grasp_observation_ok.call_args_list:
            self.assertIsNone(call.args[2])
            self.assertIs(call.args[3], external)

    def test_pick_rechecks_changed_gemini_cache_before_motion_and_first_closure_write(self):
        for phase in ("hover", "stream", "plunge", "close"):
            for change in ("lost", "shifted", "z_shifted", "expired", "unstamped", "rgb_margin"):
                with self.subTest(phase=phase, change=change):
                    self._check_pick_cache_change(phase, change)
        self._check_pick_cache_change("close", "joint_drift")

    def _check_pick_cache_change(self, phase, change):
        clock = self._clock()
        bus = EncoderBus(self.q, gripper_tick=self.cfg["gripper_ticks"]["open_tick"])
        arm = bus.arm(self.cfg, self.kin)
        pose, initial = arm.motor_snapshot()
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments(["--pick-only"]),
                               poll=lambda: False)
        machine = runner._pick_machine(self.cfg, self.kin, live.bounds, False)
        machine.check_plunge_shift = True  # 保留开启末段移位保护时的缓存复核回归。
        machine._plunge_xy = self.kin.forward_tcp(pose[:5])[:2, 3]
        target = np.r_[machine._plunge_xy, 40.]
        machine.z_top_mm = 40.
        machine._descent_external = target
        goal = pose[:5] + [.30, 0., 0., 0., 0.]
        if phase == "hover":
            machine.state = PickState.ACQUIRE_HOVER
            action = PickStateAction(PickAction.SMOOTH_MOVE, goal, reason="Initial hover",
                                     target_source="external", target_xy_mm=target[:2])
        elif phase == "stream":
            machine.state = PickState.IBVS_DESCENT
            action = PickStateAction(PickAction.STREAM_JOINTS, goal)
        else:
            machine.state = PickState.FINAL_GRASP
            action = PickStateAction(PickAction.EXECUTE_GRASP, goal,
                                     target_xy_mm=machine._plunge_xy if change == "joint_drift" else None)
        machine.step = Mock(side_effect=(action, PickStateAction(PickAction.DONE)))
        machine.complete_action = Mock()
        gemini, wrist, tracker = Mock(), Mock(), Mock()
        wrist.read_latest.return_value = SimpleNamespace(bgr=None, timestamp_s=clock.now)
        tracker.observe.return_value = SimpleNamespace(timestamp_s=clock.now)
        cube = ExternalCubeEstimate(target, 40., 400, 1., 1., (0, 0, 20, 20), clock.now)
        if change == "rgb_margin":
            machine.fixed_z = 40.
            cube = replace(cube, valid_depth_ratio=None, yaw_deg=10., shift_margin_mm=1.4)
        gemini.get_latest_cube.return_value = cube
        replacement = {
            "lost": None, "shifted": replace(cube, center_xyz_base_mm=target + [10., 0., 0.]),
            "z_shifted": replace(cube, center_xyz_base_mm=target + [0., 0., 10.], top_z_base_mm=50.),
            "expired": replace(cube, timestamp_s=clock.now - .3), "unstamped": replace(cube, timestamp_s=None),
            "rgb_margin": replace(cube, center_xyz_base_mm=target + [7.2, 0., 0.]),
            "joint_drift": cube,
        }[change]
        quantize, write = arm._quantized_goal, bus.write

        def change_after_quantization(*args, **kwargs):
            result = quantize(*args, **kwargs)
            if phase != "close":
                gemini.get_latest_cube.return_value = replacement
            return result

        def change_before_closure(register, motor, value):
            write(register, motor, value)
            if phase == "close" and register == "Torque_Limit":
                gemini.get_latest_cube.return_value = replacement
                if change == "joint_drift":
                    bus.position["shoulder_pan"] += 24  # 同一外置帧，TCP 已明显横移。

        if phase == "close":
            arm.move_smooth_to = Mock()  # 跳过下探，保留真实的保持写入和首步闭爪守卫。
        with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
              patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(runner, "WristBlueTracker", return_value=tracker),
              patch.object(arm, "_quantized_goal", side_effect=change_after_quantization),
              patch.object(bus, "write", side_effect=change_before_closure), redirect_stdout(io.StringIO())):
            if change == "joint_drift":
                with self.assertRaisesRegex(servo_module.PlungeSafetyStop, "XY"):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
            else:
                self.assertIs(runner._run_pick(self.cfg, self.kin, live, gemini, wrist), machine)
        self.assertIs(gemini.get_latest_cube.return_value, replacement)
        # 守卫取消后只允许按实测位置冻结。闭爪前另有一次五轴保持，禁止任何推进或闭合。
        goals = [ticks for _, ticks in self._goal_writes(bus)]
        expected = [initial]
        if phase == "close":
            expected.insert(0, {name: initial[name] for name in JOINTS})
            if change == "joint_drift":
                expected[-1] = {**initial, "shoulder_pan": initial["shoulder_pan"] + 24}
        self.assertEqual(goals, expected)
        if change == "joint_drift":
            self.assertTrue(arm.freeze_confirmed)
            machine.complete_action.assert_not_called()
        elif phase != "stream":
            machine.complete_action.assert_called_once()
            self.assertFalse(machine.complete_action.call_args.args[2])
            self.assertTrue(machine.complete_action.call_args.kwargs["interrupted"])
            self.assertIn("Observation expired before", machine.complete_action.call_args.args[3])

    def test_hover_cancels_and_replans_when_its_source_expires_or_shifts(self):
        for state, source, shifted in (
            (PickState.ACQUIRE_HOVER, "external", False),
            (PickState.LOST_RECOVERY, "external", False),
            (PickState.ACQUIRE_HOVER, "external", True),
            (PickState.ACQUIRE_HOVER, "wrist", True),
        ):
            with self.subTest(state=state, source=source, shifted=shifted):
                clock = self._clock()
                cfg, kin = self.cfg, self.kin
                top = self.green.top_z_mm
                hover_z = top + cfg["state_machine"]["hover_offset_mm"]
                q = kin.topdown_ik(np.array([228., -35., hover_z + 1.]), 25., None, seed=self.q)
                bus = EncoderBus(q, gripper_tick=cfg["gripper_ticks"]["open_tick"])
                arm = bus.arm(cfg, kin)
                live = runner._LiveArm(arm, kin.bounds, runner._arguments(["--pick-only"]))
                machine = runner._pick_machine(cfg, kin, kin.bounds, False, live.poll)
                machine.state, machine.z_top_mm = state, top
                target = np.array([224., 12., top])
                new_target = target + [0., -14., 0.]
                external = ExternalCubeEstimate(target, top, 100, 1., 1., (0, 0, 10, 10), clock.now)
                deadline = external.timestamp_s + machine.cfg["external_max_age_s"]
                changed_at = 1.10
                wrist_other_target = target + [0., -28., 0.]

                def latest_external():
                    if source == "external":
                        if shifted and clock.now >= changed_at:
                            return replace(external, center_xyz_base_mm=new_target, timestamp_s=clock.now)
                        return external
                    return None

                def wrist_observation(_bgr, stamp, *_args, **_kwargs):
                    xy = wrist_other_target if source == "external" else (new_target if stamp >= changed_at else target)
                    blocked = state == PickState.LOST_RECOVERY
                    return SimpleNamespace(timestamp_s=stamp, center_base_mm=xy, partial_occlusion=blocked,
                                           orientation_valid=not blocked)

                gemini = SimpleNamespace(get_latest_cube=latest_external)
                wrist = SimpleNamespace(read_latest=lambda _timeout: SimpleNamespace(bgr=None, timestamp_s=clock.now))
                tracker = Mock()
                tracker.observe.side_effect = wrist_observation
                step, quantize, write = machine.step, arm._quantized_goal, bus.sync_write
                actions, advancing_writes = [], []
                stalled = False

                def run_step(*args):
                    self.assertIsNone(machine._pending)
                    action = step(*args)
                    actions.append(action)
                    return action if len(actions) == 1 else PickStateAction(PickAction.DONE)

                def stall_at_deadline(*args, **kwargs):
                    nonlocal stalled
                    angles, ticks = quantize(*args, **kwargs)
                    if not shifted and not stalled and clock.now >= deadline-.05 and any(
                            tick != bus.position[name] for name, tick in ticks.items()):
                        clock.sleep(.075)
                        stalled = True
                    return angles, ticks

                def write_goal(register, ticks, *, normalize):
                    if register == "Goal_Position" and any(tick != bus.position[name] for name, tick in ticks.items()):
                        advancing_writes.append(clock.now)
                    write(register, ticks, normalize=normalize)

                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(runner, "WristBlueTracker", return_value=tracker),
                      patch.object(machine, "step", side_effect=run_step),
                      patch.object(machine, "complete_action", wraps=machine.complete_action) as complete,
                      patch.object(arm, "_quantized_goal", side_effect=stall_at_deadline),
                      patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose) as hold,
                      patch.object(bus, "sync_write", side_effect=write_goal), redirect_stdout(io.StringIO())):
                    self.assertIs(runner._run_pick(cfg, kin, live, gemini, wrist), machine)
                self.assertEqual(stalled, not shifted)
                self.assertTrue(advancing_writes)
                self.assertLessEqual(max(advancing_writes), changed_at if shifted else deadline)
                self.assertEqual(bus.writes[-1], ("Goal_Position", bus.position))
                hold.assert_called_once_with(kin.bounds, preserve_gripper_goal=False)
                issued, replanned = actions
                self.assertEqual(issued.reason, "Initial hover" if state == PickState.ACQUIRE_HOVER
                                 else "External re-acquisition")
                self.assertEqual(issued.target_source, source)
                np.testing.assert_array_equal(issued.target_xy_mm, target[:2])
                complete.assert_called_once()
                self.assertEqual(complete.call_args.args[1:3], (issued, False))
                self.assertTrue(complete.call_args.kwargs["interrupted"])
                self.assertEqual(machine.state, state)
                if state == PickState.LOST_RECOVERY:
                    self.assertEqual(replanned.kind, PickAction.HOLD)
                    self.assertIsNone(machine._last_recovery_xyz)
                else:
                    self.assertEqual(replanned.kind, PickAction.SMOOTH_MOVE)
                    self.assertEqual(replanned.target_source, source if shifted else "wrist")
                    np.testing.assert_array_equal(replanned.target_xy_mm,
                                                  (new_target if shifted else wrist_other_target)[:2])

    def test_stream_active_limit_rounds_inward_and_rejects_infeasible_ticks(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        pose, first_ticks = arm.motor_snapshot()
        result = arm.send_stream_goal(pose[:5] + [.60, 0., 0., 0., 0.], None, self.kin.bounds,
                                      actual_pose=pose, max_step_deg=.60)
        joint = next(iter(first_ticks))
        self.assertEqual(bus.position[joint] - first_ticks[joint], 6)
        self.assertLessEqual(max(abs(result-pose[:5])), .60)
        bus.position[joint] -= 17
        pose, _ = arm.motor_snapshot()
        held = arm.send_stream_goal(pose[:5], None, self.kin.bounds, actual_pose=pose, max_step_deg=.05)
        np.testing.assert_array_equal(held, result)
        advanced = arm.send_stream_goal(held + [.30, 0., 0., 0., 0.], None, self.kin.bounds,
                                        actual_pose=pose, max_step_deg=.30)
        self.assertGreater(advanced[0], held[0])
        self.assertLessEqual(max(abs(advanced - held)), .30)
        self.assertLessEqual(max(abs(advanced - pose[:5])), servo_module.STREAM_FEEDBACK_LIMIT_DEG)
        pose[0] = advanced[0] - 5.3
        for limit, message in ((.30, f"step limits do not overlap on {joint}.*feedback_limit=4.50"),
                               (float("nan"), "finite and positive"), (0., "finite and positive")):
            with self.subTest(limit=limit), self.assertRaisesRegex(ValueError, message):
                arm.send_stream_goal(pose[:5], None, self.kin.bounds, actual_pose=pose, max_step_deg=limit)
        self.assertEqual(len(bus.writes), 3)

    def test_pbvs_descent_tracks_lag_without_exceeding_reference_speed(self):
        _, ctrl, _ = self._release_machine()
        self.assertEqual(ctrl.cfg["descent_speed_deg_s"], 18.)
        for clearance in (None, 38.1):
            previous = self.q - [0., 1.5, 0., 0., 0.]
            ctrl._cmd_ref_q = previous.copy()
            cmd = ctrl.solve(self.q, self.green, 80., 20., 1/30, descent=True,
                             min_blue_bottom_z_mm=clearance)
            self.assertAlmostEqual(cmd.max_step_deg, .6)
            self.assertLessEqual(max(abs(cmd.q_next_deg - previous)), .6 + 1e-8)
            self.assertLessEqual(max(abs(np.rad2deg(cmd.q_dot_rad_s))), 18. + 1e-8)
        ctrl._cmd_ref_q = self.q - [0., 5.6, 0., 0., 0.]
        with self.assertRaisesRegex(ValueError, "do not intersect on shoulder_lift.*actual=.*ref=.*"
                                                "diff=5.60°.*step_limit=0.60°.*feedback_limit=4.50°"):
            ctrl.solve(self.q, self.green, 80., 20., 1/30, descent=True)

    def test_m21_descent_stream_enforces_encoder_speed_at_30_hz(self):
        top = np.array([221., -40., 37.6])
        q = self.kin.topdown_ik(np.r_[top[:2], 95.], 25., 8., seed=self.q)
        for speed, expected_max_ticks in ((5., 1), (1.5, 0)):
            with self.subTest(descent_speed_deg_s=speed):
                cfg = load_config()
                cfg["ibvs"].update(control_hz=30, descent_speed_deg_s=speed)
                clock = self._clock()
                bus = EncoderBus(q, gripper_tick=cfg["gripper_ticks"]["open_tick"])
                arm = bus.arm(cfg, self.kin)
                start_pose, initial_ticks = arm.motor_snapshot()
                machine = runner._pick_machine(cfg, self.kin, self.kin.bounds, False)
                machine.state = PickState.IBVS_DESCENT
                machine.z_top_mm = top[2]
                machine._descent_anchor = top[:2]
                machine._descent_external = top
                machine._descent_z = self.kin.forward_tcp(start_pose[:5])[2, 3]
                tracker, wrist, gemini = Mock(), Mock(), Mock()
                tracker.observe.side_effect = lambda _, stamp, *_args, **_kwargs: SimpleNamespace(
                    timestamp_s=stamp, velocity_valid=True, partial_occlusion=False, orientation_valid=True,
                    center_base_mm=top, target_speed_mm_s=0., base_yaw_deg=8., s_dot_ext=np.zeros(2))
                wrist.read_latest.side_effect = lambda _: SimpleNamespace(bgr=None, timestamp_s=clock.now)
                gemini.get_latest_cube.side_effect = lambda: ExternalCubeEstimate(
                    top, top[2], 1300, .9, .9, (0, 0, 35, 35), clock.now)
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False,
                                       args=SimpleNamespace(track_only=False, show=False, save_overlay=None))
                step = machine.step
                steps = 8
                stamps = []

                def bounded_descent(now, *inputs):
                    if len(stamps) == steps:
                        return PickStateAction(PickAction.DONE)
                    stamps.append(now)
                    action = step(now, *inputs)
                    self.assertEqual(machine.state, PickState.IBVS_DESCENT)
                    self.assertEqual(action.kind, PickAction.STREAM_JOINTS)
                    self.assertAlmostEqual(action.max_step_deg, speed/30.)
                    return action

                with (patch.object(runner, "time", clock), patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(runner, "WristBlueTracker", return_value=tracker),
                      patch.object(machine, "step", side_effect=bounded_descent),
                      patch.object(arm, "send_stream_goal", wraps=arm.send_stream_goal) as stream,
                      redirect_stdout(io.StringIO())):
                    self.assertIs(runner._run_pick(cfg, self.kin, live, gemini, wrist), machine)
                self.assertEqual(stream.call_count, steps)
                np.testing.assert_allclose(np.diff(stamps), 1./30.)
                for call in stream.call_args_list:
                    self.assertAlmostEqual(call.kwargs["max_step_deg"], speed/30.)
                goals = [ticks for register, ticks in bus.writes if register == "Goal_Position"]
                self.assertEqual(len(goals), steps)
                tick_steps = np.diff([[ticks[j] for j in initial_ticks if j != "gripper"]
                                      for ticks in (initial_ticks, *goals)], axis=0)
                max_ticks = int(np.max(abs(tick_steps)))
                self.assertEqual(max_ticks, expected_max_ticks)
                self.assertLessEqual(max_ticks * bus.degrees_per_tick * 30., speed)

    def test_preload_strict_at_init_and_hold(self):
        for present, goal, load, torque in ((1818, 1819, 65, True), (1818, 300, 65, True),
                                           (1818, 1792, 0, True), (1840, 1792, 65, True),
                                           (1818, 1792, 65, False)):
            with self.subTest(present=present, goal=goal, load=load, torque=torque):
                bus = EncoderBus(self.q, present)
                bus.goal["gripper"], bus.load, bus.powered = goal, load, torque
                arm = bus.arm(self.cfg, self.kin)
                before = len(bus.writes)
                with self.assertRaisesRegex(RuntimeError, "closing preload"):
                    arm.configure_servo_mode(preserve_gripper_goal=True)
                self.assertEqual(len(bus.writes), before)
                arm.hold_current_pose(self.kin.bounds, preserve_gripper_goal=True)
                self.assertEqual(bus.writes[-1][1]["gripper"], present)

    def test_155_tick_gripper_jump_rejects_nonoverlapping_slew(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        pose = arm.motor_snapshot()[0]
        arm.send_stream_goal(pose[:5], arm.open_gripper_percent(), self.kin.bounds, actual_pose=pose)
        before = len(bus.writes)
        bus.position["gripper"] += 155
        pose = arm.motor_snapshot()[0]
        with self.assertRaisesRegex(ValueError, "gripper streaming step limits do not overlap"):
            arm.send_stream_goal(pose[:5], arm.open_gripper_percent(), self.kin.bounds, actual_pose=pose)
        self.assertEqual(len(bus.writes), before)

    def test_up_feedforward_trims_on_zero_sag_encoder(self):
        bus = EncoderBus(self.q)
        arm = bus.arm(self.cfg, self.kin)
        q = arm.motor_snapshot()[0][:5]
        target = q + [0., -6., 0., 0., 0.]
        clock = self._clock()
        with patch.object(servo_module, "time", clock):
            arm.move_smooth_to(target, None, self.kin.bounds, fine=True, z_dir="up")
        self.assertLess(np.max(abs(arm.motor_snapshot()[0][:5]-target)), .5)
        sent = np.stack([arm._decode(values) for reg, values in bus.writes])
        self.assertLessEqual(np.max(abs(np.diff(sent, axis=0))), self.cfg["motion"]["fine_step_deg"]+1e-8)
        self.assertLess(sent[:, 1].min(), target[1]-1.2)

    def test_transit_013402_waypoints_and_encoder_residuals(self):
        # run-20261223-013402-XEkeIP。实录各段目标和首个停稳样本的 actual - sent（tick）。
        path = np.array([
            [-45.23, -11.47, 10.02, 83.65, -103.96],
            [-44.94, -16.89, 3.45, 90., -103.93],
            [-39.32, -21.32, 8.32, 90., -96.29],
            [-33.32, -24.79, 12.15, 90., -88.20],
            [-27.04, -27.45, 14.87, 90., -79.75],
            [-20.48, -28.99, 16.33, 90., -71.03],
            [-13.73, -28.88, 16.37, 90., -62.27],
            [-7., -27.10, 14.96, 90., -53.74],
            [-.50, -24.55, 13.02, 89.46, -45.55],
        ])
        residuals = np.array([
            [0, 0, 0, 0, 0], [-3, 28, 29, -4, 0], [-5, 34, 2, -4, -6],
            [-7, 25, 2, -2, -8], [-5, 28, 3, -2, -4], [-8, 26, 3, -2, -7],
            [-4, 0, 2, -2, -6], [-9, -1, 33, -2, -5], [-5, 0, 32, 4, -9],
        ])
        cfg = load_config()
        cfg["state_machine"]["grasp_depth_mm"] = 8.
        ctrl = StackedPBVSController(cfg, self.kin, grasp_yaw_deg=24.01,
                                     grasp_q_deg=np.array([-46.02, 10.51, 11.78, 73.89, -105.01]))
        green = observation([257.154, -20.497, 37.575], 33.04)
        blue = ctrl.blue_pose(path[0])
        floor = green.top_z_mm + cfg["m22_stack"]["transit_clearance_mm"] - 5.
        lift_floor = max(green.top_z_mm + .5, ctrl.lowest_bottom_z(path[0], blue) - 3.)
        action = StateAction(ActionType.SMOOTH_MOVE, path[-1], tuple(path[1:-1]), carried=blue,
                             floor_z_mm=floor, path_floors_mm=(lift_floor,) + (floor,) * 7)

        cfg["m22_stack"]["state_machine"]["hand_intrusion_enabled"] = True
        durations = {}
        for guarded, biased in ((True, False), (False, False), (False, True)):
            with self.subTest(guarded=guarded, biased=biased):
                machine = M22StateMachine(cfg, self.kin, ctrl, disable_hand_guard=not guarded)
                for stamp in (.1, .3, .5, .7, .9):
                    machine.update_hand(stamp, "clear", stamp)
                machine.locked_green = green
                machine._issue(action)
                bus = EncoderBus(path[0])
                arm = bus.arm(cfg, self.kin)
                events = []
                arm._motion_logger = events.append
                clock = self._clock()

                def observe(stamp, q):
                    clock.sleep(.067)
                    return runner._StackFrame(None, stamp, replace(green, timestamp_s=stamp),
                                              None, "clear", q, None, q)

                def write(register, values, **kwargs):
                    EncoderBus.sync_write(bus, register, values, **kwargs)
                    if biased and register == "Goal_Position":
                        # 肩回转在该路径单调，按它插值残差，仅用于命令回归。
                        pan = arm._decode(bus.position)[0]
                        for name, error in zip(JOINTS, residuals.T, strict=True):
                            bus.position[name] += round(np.interp(pan, path[:, 0], error))

                bus.sync_write = write
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: None, holding_ok=lambda t=None: True)
                vision = runner._StackVision(cfg, self.kin, self.cam, machine, clock=clock.monotonic)
                vision.gem = SimpleNamespace(get_latest_frame=lambda **kw: (None, None, clock.now))
                start = clock.now
                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(vision, "observe", side_effect=observe) as fit):
                    runner._execute_stack_move(live, machine, vision, action)
                durations[guarded, biased] = clock.now - start
                self.assertEqual(fit.called, guarded)
                if not guarded:
                    self.assertIsNone(vision.observe(clock.now, path[-1]))
                self.assertEqual(machine.state, State.TRACK_HOVER)
                starts = [e for e in events if e["event"] == "smooth_start"]
                self.assertEqual([e["transit_waypoints"] for e in starts], [1, 7])
                # 肘轴净变化为正，末段反向，必须对应上行补偿。
                self.assertLess(starts[-1]["ff"][2], -2.)
                writes = [values for _, values in self._goal_writes(bus)]
                self.assertTrue(all("gripper" not in values for values in writes))
                sent = np.vstack([path[0], *(arm._decode(v)[:5] for v in writes)])
                self.assertLessEqual(np.abs(np.diff(sent, axis=0)).max(), cfg["motion"]["fine_step_deg"])
                if biased:
                    self.assertEqual([e["trim_steps"] for e in events if e["event"] == "smooth_done"], [0, 0])

        # 假时钟下比较同一轨迹，慢视觉每次拟合耗时 67 ms，正常发令周期 25 ms。
        self.assertLess(durations[False, False], durations[True, False] * .5)

    def test_open_loop_transit_stops_on_stream_or_grip_loss(self):
        for fault in ("missing", "stale", "dropped"):
            with self.subTest(fault=fault):
                clock = self._clock()
                ctrl = StackedPBVSController(self.cfg, self.kin)
                machine = M22StateMachine(self.cfg, self.kin, ctrl, disable_hand_guard=True)
                machine.locked_green = self.green
                bus = EncoderBus(self.q)
                arm = bus.arm(self.cfg, self.kin)
                q = arm.motor_snapshot()[0][:5]
                action = machine._issue(machine._plan_transit(q, self.green, ctrl.blue_pose(q)))
                live = runner._LiveArm(arm, self.kin.bounds, argparse.Namespace(show=False))
                vision = Mock()
                vision.gem.get_latest_frame.return_value = (
                    None if fault == "missing" else (None, None, clock.now - (.35 if fault == "stale" else 0.)))
                if fault == "dropped":
                    bus.load = 0
                with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
                      patch.object(arm, "hold_current_pose", wraps=arm.hold_current_pose) as freeze):
                    runner._execute_stack_move(live, machine, vision, action)
                freeze.assert_called_once()
                vision.observe.assert_not_called()
                self.assertEqual(machine.state, State.ABORTED if fault == "dropped" else State.RETREAT_HOVER)
                np.testing.assert_allclose(arm.motor_snapshot()[0][:5], q)

    def test_retreat_first_write_restarts_stall_clock_once_and_requires_settled_feedback(self):
        machine, ctrl, q = self._release_machine()
        machine.state = State.RETREAT_HOVER

        def step(t, pose):
            return machine.step(t, pose, np.zeros(5), None, None, True, "clear", frame_timestamp_s=t)

        self.assertEqual(step(65.059, q).kind, ActionType.STREAM_JOINTS)
        self.assertEqual(step(65.556, q).kind, ActionType.STREAM_JOINTS)
        machine.retreat_stream_written(65.571)
        # 02:13:59 第 52 拍距首条成功写入仅 0.199 s。
        self.assertEqual(step(65.770, q).kind, ActionType.STREAM_JOINTS)
        for t in (65.86, 65.94, 66.02):
            self.assertEqual(step(t, q).kind, ActionType.STREAM_JOINTS)
            machine.retreat_stream_written(t)
        moved = q.copy()
        moved[4] += .18
        self.assertEqual(step(66.08, moved).kind, ActionType.HOLD)
        self.assertEqual(step(66.14, moved).kind, ActionType.HOLD)
        action = step(66.20, moved)
        self.assertEqual(action.kind, ActionType.SMOOTH_MOVE, action.reason)
        np.testing.assert_array_equal(action.retreat_start_deg, moved)

    def test_retreat_021359_rechecks_f4_drift_before_first_write(self):
        machine, ctrl, _ = self._release_machine()
        q = np.array([-2.505, -14.989, 18.901, 86.286, -49.978])
        blue = ctrl.blue_pose(q)
        action = StateAction(ActionType.SMOOTH_MOVE, carried=blue, retreat_start_deg=q,
                             retreat_xy_mm=blue.xyz_mm[:2].copy())
        self.assertTrue(machine.retreat_start_valid(action, q))
        self.assertFalse(machine.retreat_start_valid(action, q + [0., 0., 0., 0., .2]))
        drifted = q + [0., 0., 0., .527, 0.]
        # 02:13 的 1.70 mm 漂移现处于通道内，仍须冻结并重新规划。
        self.assertFalse(machine.retreat_start_valid(action, drifted))
        drifted = q + [0., 0., 0., -.9, 0.]
        with self.assertRaisesRegex(RuntimeError, "outside vertical channel"):
            machine.retreat_start_valid(action, drifted)
        machine.state = State.RETREAT_HOVER
        machine._retreat_xy = blue.xyz_mm[:2].copy()
        machine._retreat_carried = blue
        machine.retreat_stream_written(1.)
        result = machine.step(1.1, drifted, np.zeros(5), None, None, True, "clear", frame_timestamp_s=1.1)
        self.assertEqual(result.kind, ActionType.ABORT)
        np.testing.assert_array_equal(machine._retreat_xy, action.retreat_xy_mm)

    def test_retreat_channel_or_alignment_and_total_limit(self):
        axis = np.zeros(2)
        green = np.array([8., 0.])
        self.assertTrue(retreat_xy_allowed(np.array([-2., 0.]), axis, None))
        self.assertFalse(retreat_xy_allowed(np.array([-2.01, 0.]), axis, green, axis))
        self.assertFalse(retreat_xy_allowed(np.array([2.01, 0.]), axis, None))
        self.assertTrue(retreat_xy_allowed(np.array([6., 0.]), axis, green, axis))
        self.assertFalse(retreat_xy_allowed(np.array([6.01, 0.]), axis, green, axis))
        self.assertFalse(retreat_xy_allowed(np.array([3., 0.]), axis, green, np.array([4., 0.])))
        self.assertFalse(retreat_xy_allowed(np.array([3., 0.]), axis, np.array([2.8, 0.]), axis))

    def test_retreat_outside_two_mm_can_resume_stream_and_segment_without_reanchoring(self):
        ctrl = StackedPBVSController(self.cfg, self.kin,
                                     grasp_q_deg=np.array([-35.824, 18.505, 0., 78.989, -50.857]),
                                     grasp_yaw_deg=67.582)
        ctrl.nominal_bottom_offset_tool_mm += [-2.99, .3, .08]
        machine = M22StateMachine(self.cfg, self.kin, ctrl, disable_hand_guard=True)
        machine.state = State.RETREAT_HOVER
        machine.locked_green = observation([274.615, 2.7795, 36.5995], 35.)
        machine.hover_tilt_deg = 15.
        q = np.array([-6.725, -9.011, 11.253, 84.352, -52.088])

        def step(t, pose):
            return machine.step(t, pose, np.zeros(5), None, None, True, "clear", frame_timestamp_s=t)

        axis = step(1., q).retreat_xy_mm
        machine.retreat_stream_written(1.)
        # 合成停滞在第 74 拍拒绝候选的中途，已经纠偏且离轴超过 2 mm。
        bus = EncoderBus((q + [-6.73, -9.19, 9.58, 84.35, -52.]) / 2)
        arm = bus.arm(self.cfg, self.kin)
        measured = arm.motor_snapshot()[0][:5]
        action = step(1.06, measured)
        self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
        self.assertGreater(np.linalg.norm(action.carried.xyz_mm[:2] - axis), 2.)
        self.assertGreater(machine._bottom_at(action.q_deg, action.carried)[2], action.carried.xyz_mm[2])
        for t in (1.60, 1.66, 1.72):
            action = step(t, measured)
        self.assertEqual(action.kind, ActionType.SMOOTH_MOVE, action.reason)
        np.testing.assert_array_equal(action.retreat_xy_mm, axis)
        with self.assertRaisesRegex(ValueError, "outside vertical channel"):
            machine.check_retreat_feedback(action, measured + [0., 0., .088, 0., 0.])

        def observe(stamp, pose):
            return runner._StackFrame(None, stamp, None, None, "clear", pose, None, pose)

        clock = self._clock()
        live = runner._LiveArm(arm, self.kin.bounds, argparse.Namespace(show=False))
        with patch.object(runner, "time", clock), patch.object(servo_module, "time", clock):
            runner._execute_stack_move(live, machine, SimpleNamespace(observe=observe), action)
        step(2.5, arm.motor_snapshot()[0][:5])
        self.assertEqual(machine.state, State.LOCK_GREEN_TARGET)

    def test_retreat_202854_checks_path_and_asynchronous_segment_before_write(self):
        ctrl = StackedPBVSController(self.cfg, self.kin,
                                     grasp_q_deg=np.array([-35.824, 18.505, 0., 78.989, -50.857]),
                                     grasp_yaw_deg=67.582)
        ctrl.nominal_bottom_offset_tool_mm += [-2.99, .3, .08]
        green = np.array([274.615, 2.7795])
        q74 = np.array([-6.725, -9.011, 11.253, 84.352, -52.088])
        rejected = np.array([-6.73, -9.19, 9.58, 84.35, -52.])
        axis = ctrl.blue_pose(q74).xyz_mm[:2]
        tcp = self.kin.tcp_offset_mm + ctrl.nominal_bottom_offset_tool_mm
        # 向绿块靠近约 3 mm 时可通过，完整候选经过最近点又偏离。
        closer = q74 + .6 * (rejected - q74)
        self.assertGreater(np.linalg.norm(ctrl.blue_pose(closer).xyz_mm[:2] - axis), 2.)
        self.kin.check_retreat_channel(q74, closer, tcp, axis, green)
        with self.assertRaisesRegex(ValueError, "vertical clearance channel"):
            self.kin.check_retreat_channel(q74, rejected, tcp, axis, green)
        with self.assertRaisesRegex(ValueError, "vertical clearance channel"):
            self.kin.check_retreat_channel(closer, q74, tcp, axis, green)
        q78 = np.array([-6.725, -8.659, 11.516, 84.352, -51.56])
        actual = np.array([-6.73, -8.57, 11.78, 84.35, -51.56])
        sent = np.array([-6.73, -9.10, 10.99, 84.97, -51.56])
        action = StateAction(ActionType.SMOOTH_MOVE, carried=ctrl.blue_pose(actual), floor_z_mm=38.,
                             retreat_xy_mm=ctrl.blue_pose(q78).xyz_mm[:2], retreat_green_xy_mm=green)
        runner._carried_guard(self.kin, self.kin.bounds, action, check_async=False)(actual, sent)
        for kind in (ActionType.SMOOTH_MOVE, ActionType.STREAM_JOINTS):
            guard = runner._carried_guard(self.kin, self.kin.bounds, replace(action, kind=kind))
            with self.assertRaisesRegex(ValueError, "Asynchronous wrist"):
                guard(actual, sent)

    def _controller_205944(self):
        ctrl = StackedPBVSController(self.cfg, self.kin,
                                     grasp_q_deg=np.array([-37.231, 32.044, -20.220, 82.154, -75.297]),
                                     grasp_yaw_deg=44.509)
        # 静态校准增量，另加第 189–202 拍按横偏拟合的固定持物偏置。
        ctrl.nominal_bottom_offset_tool_mm += np.array([-5.52, 3.95, -7.49]) + [2.027, .013, .819]
        return ctrl

    def test_retreat_205944_partial_preload_inside_and_outside_channel(self):
        ctrl = self._controller_205944()
        origin = np.array([-5.670, -4.615, 4.396, 81.978, -87.341])
        blue = ctrl.blue_pose(origin)
        for actual, target in (
                (origin, [-5.67, -4.57, 4.05, 82.28, -87.34]),
                ([-5.670, -3.736, 5.890, 82.330, -87.341], [-5.67, -3.89, 5.96, 82.33, -87.34])):
            with self.subTest(target=target):
                grid = np.array([.5, .5, 0., .5, .5])
                tick = EncoderBus.degrees_per_tick
                q = (np.round(np.array(actual) / tick - grid) + grid) * tick
                arm = _LoggedBus205944(q).arm(self.cfg, self.kin)
                action = StateAction(ActionType.STREAM_JOINTS, np.array(target), carried=blue,
                                     floor_z_mm=ctrl.lowest_bottom_z(q, blue) - 1.,
                                     retreat_xy_mm=blue.xyz_mm[:2], retreat_green_xy_mm=np.array([279.403, -7.233]))
                guard = runner._carried_guard(self.kin, self.kin.bounds, action)
                full = np.clip(arm._gravity_goal(action.q_deg, "hold", 3.5), q - .85, q + .85)
                with self.assertRaises(ValueError):
                    guard(q, full)
                sent = arm.send_stream_goal(action.q_deg, None, self.kin.bounds, actual_pose=q,
                                            z_dir="retreat", step_guard=guard, max_step_deg=.85)
                guard(q, sent)
                self.assertLess(sent[1], target[1] - .05)
                self.assertLessEqual(max(abs(sent - q)), .85)
                self.assertGreater(ctrl.blue_pose(sent).xyz_mm[2], ctrl.blue_pose(q).xyz_mm[2])

    def test_retreat_021359_limits_wrist_lead_before_and_after_quantization(self):
        ctrl = StackedPBVSController(self.cfg, self.kin,
                                     grasp_q_deg=np.array([-34.066, 17.099, 1.758, 73.802, -72.132]),
                                     grasp_yaw_deg=44.545)
        ctrl.nominal_bottom_offset_tool_mm += [-1.32, .59, 1.01]
        machine = M22StateMachine(self.cfg, self.kin, ctrl, disable_hand_guard=True)
        machine.state = State.RETREAT_HOVER
        machine.hover_tilt_deg = 15.
        machine.locked_green = observation([239., -11., 37.6], 31.)
        q50 = np.array([-2.505, -16.220, 20.044, 85.582, -50.505])
        q51 = np.array([-2.505, -14.989, 18.901, 86.286, -49.978])
        sent = np.array([-2.51, -15.16, 18.11, 87.08, -49.89])
        machine.step(65.059, q50, np.zeros(5), None, None, True, "clear", frame_timestamp_s=65.059)
        ctrl.reset()  # 第 50 拍量化拒绝
        action = machine.step(65.556, q51, np.zeros(5), None, None, True, "clear", frame_timestamp_s=65.556)
        guard = runner._carried_guard(self.kin, self.kin.bounds, action)
        with self.assertRaisesRegex(ValueError, "Asynchronous wrist"):
            guard(q51, sent)
        guard(q51, action.q_deg)
        self.assertGreater(machine._bottom_at(action.q_deg, action.carried)[2], action.carried.xyz_mm[2])
        bus = EncoderBus(q51)
        arm = bus.arm(self.cfg, self.kin)
        measured = arm.motor_snapshot()[0][:5]
        decoded = arm.send_stream_goal(action.q_deg, None, self.kin.bounds, step_guard=guard,
                                       max_step_deg=action.command.max_step_deg, preserve_gripper_goal=True)
        guard(measured, decoded)
        self.assertGreater(machine._bottom_at(decoded, action.carried)[2],
                           machine._bottom_at(measured, action.carried)[2])

    def test_quantized_retreat_stall_uses_guarded_vertical_climb(self):
        machine, ctrl, q = self._release_machine()
        bus = EncoderBus(np.clip(q, self.kin.bounds[0]+.09, self.kin.bounds[1]-.09))
        arm = bus.arm(self.cfg, self.kin)
        q = arm.motor_snapshot()[0][:5]
        machine.state = State.RETREAT_HOVER
        clock = self._clock()
        blue = ctrl.blue_pose(q)
        stationary = PBVSCommand(q, np.zeros(5), blue, 0., 40., 0., False)
        start_height = blue.xyz_mm[2]
        with patch.object(ctrl, "solve", return_value=stationary):
            for _ in range(20):
                now = clock.now
                green = replace(self.green, timestamp_s=now)
                action = machine.step(now, q, np.zeros(5), green, None, True, "clear", frame_timestamp_s=now)
                if action.kind == ActionType.SMOOTH_MOVE:
                    break
                clock.sleep(1./30.)
        self.assertEqual(action.kind, ActionType.SMOOTH_MOVE, action.reason)
        self.assertLess(clock.now, 1.6)

        def observe(stamp, pose):
            return runner._StackFrame(None, stamp, replace(self.green, timestamp_s=stamp),
                                      None, "clear", pose, None, pose)

        args = argparse.Namespace(show=False)
        live = runner._LiveArm(arm, self.kin.bounds, args)
        with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock)):
            runner._execute_stack_move(live, machine, SimpleNamespace(observe=observe), action)
        self.assertEqual(machine.state, State.RETREAT_HOVER)
        arrived = arm.motor_snapshot()[0][:5]
        self.assertGreater(ctrl.blue_pose(arrived).xyz_mm[2]-start_height, 20.)
        t = clock.now+1./30.
        machine.step(t, arrived, np.zeros(5), replace(self.green, timestamp_s=t), None, True, "clear",
                     frame_timestamp_s=t)
        self.assertEqual(machine.state, State.LOCK_GREEN_TARGET)

    def test_production_executor_quantized_extraction_and_home(self):
        result = run_production_scenario("production_executor_quantized")
        self.assertTrue(result.passed, result.failure)
        self.assertTrue(result.returned_home)
        self.assertEqual(result.safety_violations, 0)
        self.assertEqual(result.descent_tick_rate_violations, 0)
        self.assertGreater(result.descent_max_step_ticks, 0)
        self.assertLessEqual(result.descent_max_step_ticks, 6)
        self.assertGreaterEqual(result.retreats, 2)
        self.assertLess(result.elapsed_s, 25.)
        self.assertEqual(set(result.guarded_phases),
                         {"transit", "descent", "touchdown", "opening", "retreat_hover", "extraction", "home",
                          "post_guard_stall"})

    def test_close_gripper_respects_configured_consecutive_load_frames(self):
        for confirm in (2, 5):
            with self.subTest(confirm=confirm):
                cfg = {**self.cfg, "gripper_ticks": {
                    **self.cfg["gripper_ticks"],
                    "holding_confirm_frames": confirm,
                    "holding_settle_s": 0.0,
                }}
                bus = EncoderBus(self.q)
                arm = bus.arm(cfg, self.kin)
                q = arm.motor_snapshot()[0][:5]
                read = bus.read
                # 首拍 command=1802 未达 goal_tick（不计入）；抵达 1792 后经历 [65, 0] 重置再连续 confirm 帧确认。
                expected_loads = [65, 65, 0] + [65] * confirm
                loads = iter(expected_loads)
                observed_loads = []

                def read_gripper(register, motor, *, normalize):
                    if motor == "gripper" and register == "Present_Position":
                        return 1818
                    if motor == "gripper" and register == "Present_Load":
                        observed_loads.append(next(loads))
                        return observed_loads[-1]
                    return read(register, motor, normalize=normalize)

                with (patch.object(servo_module, "time", self._clock()),
                      patch.object(bus, "read", side_effect=read_gripper)):
                    result = arm.close_gripper_and_verify(q, self.kin.bounds)
                self.assertEqual(result, (True, 1818, 65))
                self.assertEqual(observed_loads, expected_loads)

    def test_close_gripper_blocks_expired_write_and_freezes(self):
        bus = EncoderBus(self.q, gripper_tick=2150)
        arm = bus.arm(self.cfg, self.kin)
        q, initial = arm.motor_snapshot()
        clock = self._clock()
        checked = []
        with patch.object(servo_module, "time", clock):
            def guard():
                checked.append(clock.now)
                if len(checked) == 2:
                    clock.sleep(.350)
                return False

            with self.assertRaisesRegex(MotionCanceled, "Observation expired before Goal_Position write"):
                arm.close_gripper_and_verify(q[:5], self.kin.bounds, check_cancel=guard,
                                             before_write_cancel=lambda: clock.now-checked[-1] > .3)
        grip_goals = [ticks["gripper"] for register, ticks in bus.writes
                      if register == "Goal_Position" and "gripper" in ticks]
        self.assertEqual(grip_goals, [initial["gripper"]])

    def test_close_gripper_checks_expiry_until_closing_write_succeeds(self):
        bus = EncoderBus(self.q, gripper_tick=1850)
        arm = bus.arm(self.cfg, self.kin)
        q = arm.motor_snapshot()[0][:5]
        clock = self._clock()
        deadline = clock.now + .01
        before_write = Mock(side_effect=lambda: clock.now > deadline)
        check_cancel = Mock(return_value=False)
        with patch.object(servo_module, "time", clock):
            arm.close_gripper_and_verify(q, self.kin.bounds, check_cancel=check_cancel,
                                         before_write_cancel=before_write)
        grip_goals = [ticks["gripper"] for register, ticks in bus.writes
                      if register == "Goal_Position" and "gripper" in ticks]
        self.assertEqual(grip_goals[-1], self.cfg["gripper_ticks"]["close_goal_tick"])
        self.assertGreater(len(grip_goals), 1)
        self.assertGreater(clock.now, deadline)
        self.assertEqual(before_write.call_count, 2)
        self.assertGreater(check_cancel.call_count, 2)

    def test_motion_config_rejects_unsafe_limits(self):
        baseline = Path(__file__).resolve().parents[1] / "config" / "task2.json"
        values = (("fast_step_deg", 4.), ("fine_step_deg", 1.1), ("control_hz", 60.1),
                  ("fast_step_deg", 2.01), ("gravity_feedforward_limit_deg", 3.6),
                  ("gripper_step", 5.1), ("acceleration", 101), ("acceleration", 9))
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"task2.json"
            for key, value in values:
                cfg = json.loads(baseline.read_text())
                cfg["motion"][key] = value
                path.write_text(json.dumps(cfg))
                with self.assertRaisesRegex(ValueError, key):
                    load_config(path)
            cfg = json.loads(baseline.read_text())
            cfg["motion"].update(control_hz=60., fast_step_deg=1.5)
            path.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "motion fast speed"):
                load_config(path)

    def test_gripper_config_rejects_unsafe_values(self):
        baseline = Path(__file__).resolve().parents[1] / "config" / "task2.json"
        values = (("close_goal_tick", -1), ("close_goal_tick", 1804), ("close_goal_tick", 1792.0),
                  ("holding_tick_range", [1804]), ("holding_tick_range", [1804, 1804]),
                  ("holding_tick_range", [1830, 1804]), ("holding_tick_range", [True, 1830]),
                  ("holding_tick_range", [1804, 4090]), ("open_tick", 4096), ("open_tick", 1849),
                  ("close_torque_limit", 0), ("close_torque_limit", 1001),
                  ("min_holding_load", 0), ("min_holding_load", 35.5),
                  ("holding_confirm_frames", 0), ("holding_confirm_frames", True))
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/"task2.json"
            for key, value in values:
                with self.subTest(key=key, value=value):
                    cfg = json.loads(baseline.read_text())
                    cfg["gripper_ticks"][key] = value
                    path.write_text(json.dumps(cfg))
                    with self.assertRaisesRegex(ValueError, "gripper_ticks"):
                        load_config(path)
            cfg["gripper_ticks"].update(close_goal_tick=0, holding_tick_range=[1, 4075], open_tick=4095,
                                        close_torque_limit=1000, min_holding_load=1, holding_confirm_frames=1)
            path.write_text(json.dumps(cfg))
            load_config(path)

    def test_stationary_common_mode_shift_and_yaw_fail_locked_target_verification(self):
        for dx, dyaw, passed in ((0., 0., True), (4., 0., False), (8., 0., False), (0., 4., False)):
            with self.subTest(dx=dx, dyaw=dyaw):
                xyz = self.green.center_xyz_base_mm + [dx, 0., 0.]
                yaw = self.green.yaw_deg + dyaw
                green = observation(xyz, yaw)
                blue = observation(xyz + [0., 0., 40.], yaw)
                frames = [self.cam.render(green, blue, stamp=i/30., noise=False) for i in range(10)]
                report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), self.cfg, locked_green=self.green)
                self.assertEqual(report.paired_frames, 10)
                limits = self.cfg["m22_stack"]["state_machine"]
                self.assertLessEqual(report.xy_error_mm, limits["verify_max_xy_mm"])
                self.assertLessEqual(abs(report.yaw_error_deg), limits["verify_max_yaw_deg"])
                self.assertEqual(report.passed, passed)

    def test_duplicate_timestamps_and_common_mode_shift_fail_verification(self):
        top = self.green.top_z_mm
        frames = []
        for i, distance in enumerate((0., 4., 0., 4.)):
            xyz = self.green.center_xyz_base_mm + [distance, 0., 0.]
            green = observation(xyz, self.green.yaw_deg, float(i))
            blue = observation([*xyz[:2], top+40.], self.green.yaw_deg)
            frames.append(self.cam.render(green, blue, stamp=float(i), noise=False))
        report = verify_stacked_cubes_rgbd(frames, *self.camera_args(), self.cfg, locked_green=self.green)
        self.assertEqual(report.paired_frames, 4)
        self.assertLess(report.xy_error_mm, 1.)
        self.assertFalse(report.passed)
        report = verify_stacked_cubes_rgbd([frames[1], frames[1], frames[1], frames[0]],
                                           *self.camera_args(), self.cfg, locked_green=self.green)
        self.assertEqual(report.paired_frames, 1)
        self.assertFalse(report.passed)

    def test_estimate_tilt_with_90deg_wrapped_tracking_hint_does_not_drift(self):
        ctrl = StackedPBVSController(self.cfg, self.kin)
        green = observation([265., 50., self.cam.table_z + self.cam.edge], 12.)
        tcp = self.kin.tcp_offset_mm + ctrl.nominal_bottom_offset_tool_mm
        q = self.kin.topdown_ik(np.array([265., 50., green.top_z_mm + 2.5]), 5., green.yaw_deg,
                                tcp_mm=tcp, bounds=self.kin.bounds, seed=np.array(self.cfg["home_deg"]),
                                exact_yaw=True)
        truth = held_cube(self.kin, q, ctrl, np.array([.65, -.95, .45]), 1.15, 40., 0.)
        cam = GeminiRenderer(self.cfg)
        hint = None
        for idx in range(5):
            rgb, depth, _ = cam.render(green, truth, kin=self.kin, q=q, stamp=idx * (1./30.))
            est = detect_held_blue_cube_rgbd(
                rgb, depth, *self.camera_args(), self.kin, q, self.gem["blue_hsv"],
                expected_tilt_R=ctrl.model_tilt_rotation(q), tracking_hint=hint,
                workspace_xy_mm=self.kin.workspace, estimate_tilt=True)
            self.assertIsNotNone(est)
            self.assertTrue(est.tilt_measured)
            tilt_deg = float(np.rad2deg(np.arccos(np.clip(est.rotation_base_cube[2, 2], -1., 1.))))
            self.assertLess(abs(tilt_deg - 5.0), 2.0)
            # 模拟 90° 对称偏航跨象限后的跟踪先验。
            hint = replace(est, rotation_base_cube=est.rotation_base_cube
                           @ Rotation.from_euler("z", 90., degrees=True).as_matrix())

    def test_hold_preserve_gripper_comm_error_and_post_write_loss_escalate(self):
        # 场景 A：持物冻结前读负载发生串口异常，不得把 1792 覆写为 1818，先冻前五轴并升级报错。
        bus = EncoderBus(self.q, gripper_tick=1818)
        arm = bus.arm(self.cfg, self.kin)
        read, real_hold = bus.read, arm.hold_current_pose
        in_hold = False

        def fail_load_during_hold(register, motor, *, normalize):
            if in_hold and register == "Present_Load" and motor == "gripper":
                raise OSError("transient load read error")
            return read(register, motor, normalize=normalize)

        def tracked_hold(*args, **kwargs):
            nonlocal in_hold
            in_hold = True
            try:
                return real_hold(*args, **kwargs)
            finally:
                in_hold = False

        machine, ctrl, _ = self._release_machine()
        q = arm.motor_snapshot()[0][:5]
        action = StateAction(ActionType.SMOOTH_MOVE, q, carried=ctrl.blue_pose(q), path_floors_mm=(38.1,))
        machine.step = Mock(side_effect=(action, StateAction(ActionType.ABORT, reason="stop test")))
        vision = Mock()
        vision.observe.return_value = None
        live = runner._LiveArm(arm, self.kin.bounds, runner._arguments([]))
        with (patch.object(bus, "read", side_effect=fail_load_during_hold),
              patch.object(arm, "hold_current_pose", side_effect=tracked_hold),
              patch.object(runner, "M22StateMachine", return_value=machine),
              patch.object(runner, "_StackVision", return_value=vision),
              redirect_stdout(io.StringIO()),
              self.assertRaisesRegex(RuntimeError, "Six-motor freeze failed.*Gripper preload verification failed")):
            runner._run_stack(self.cfg, self.kin, live, None, None)
        self.assertEqual(bus.goal["gripper"], 1792)
        self.assertEqual(self._goal_writes(bus),
                         [("Goal_Position", {m: bus.position[m] for m in bus.position if m != "gripper"})])
        self._assert_soft_brake_first(bus)

        # 场景 B：写完前五轴保持目标后夹爪失载，仍须升级为 RuntimeError 且不覆写 1792。
        bus2 = EncoderBus(self.q, gripper_tick=1818)
        arm2 = bus2.arm(self.cfg, self.kin)
        read2 = bus2.read
        load_reads = 0

        def drop_load_after_write(register, motor, *, normalize):
            nonlocal load_reads
            if register == "Present_Load" and motor == "gripper":
                load_reads += 1
                return 65 if load_reads == 1 else 0
            return read2(register, motor, normalize=normalize)

        with (patch.object(bus2, "read", side_effect=drop_load_after_write),
              self.assertRaisesRegex(RuntimeError, "Hold preserved gripper preload lost")):
            arm2.hold_current_pose(self.kin.bounds, preserve_gripper_goal=True)
        self.assertEqual(bus2.goal["gripper"], 1792)

    def test_configure_servo_mode_rejects_gripper_and_mid_enable_drift(self):
        # 场景 A：非持物启动期间夹爪漂移超过 gripper_step，禁止上力矩。
        bus = EncoderBus(self.q, gripper_tick=2150)
        bus.powered = False
        arm = bus.arm(self.cfg, self.kin)
        sync_write = bus.sync_write

        def drift_gripper_after_goal(register, values, *, normalize):
            sync_write(register, values, normalize=normalize)
            bus.position["gripper"] += 370

        with (patch.object(bus, "sync_write", side_effect=drift_gripper_after_goal),
              self.assertRaisesRegex(RuntimeError, "Arm or gripper drifted after startup Goal_Position write")):
            arm.configure_servo_mode()
        self.assertFalse(any(register == "Torque_Enable" for register, _ in bus.writes))

        # 场景 B：shoulder_pan 上力矩后 elbow_flex 发生 40 tick 漂移，不得使能 elbow_flex 且冻结已使能轴。
        bus2 = EncoderBus(self.q, gripper_tick=2150)
        bus2.powered = False
        arm2 = bus2.arm(self.cfg, self.kin)
        write2 = bus2.write

        def drift_elbow_mid_enable(register, motor, value):
            write2(register, motor, value)
            if register == "Torque_Enable" and motor == "shoulder_pan":
                bus2.position["elbow_flex"] += 40

        with (patch.object(bus2, "write", side_effect=drift_elbow_mid_enable),
              self.assertRaisesRegex(
                  RuntimeError,
                  r"Partial servo torque-enable failure on elbow_flex; "
                  r"retained powered axes: \['shoulder_lift', 'shoulder_pan'\]")):
            arm2.configure_servo_mode()
        enabled_writes = [values for register, values in bus2.writes if register == "Torque_Enable"]
        self.assertEqual(enabled_writes, [{"shoulder_pan": 1}, {"shoulder_lift": 1}])

    def test_partial_torque_enable_reports_uncertain_failed_axis_without_disabling(self):
        bus = EncoderBus(self.q)
        bus.powered = False
        arm = bus.arm(self.cfg, self.kin)
        write, read = bus.write, bus.read

        def fail_second_enable(register, motor, value):
            write(register, motor, value)
            if register == "Torque_Enable" and motor == "shoulder_lift":
                raise OSError("write timed out after bus packet")

        def fail_readback_status(register, motor, *, normalize):
            if register == "Torque_Enable" and motor == "shoulder_lift" and any(
                    reg == "Torque_Enable" and "shoulder_lift" in vals for reg, vals in bus.writes):
                raise OSError("torque status readback timed out")
            return read(register, motor, normalize=normalize)

        with (patch.object(bus, "write", side_effect=fail_second_enable),
              patch.object(bus, "read", side_effect=fail_readback_status),
              self.assertRaisesRegex(
                  RuntimeError,
                  r"Partial servo torque-enable failure on shoulder_lift; "
                  r"retained powered axes: \['shoulder_pan'\]\. "
                  r"Potentially energized axis \(status unknown\): \['shoulder_lift'\]\. "
                  r"Support the arm manually before power-off\.")):
            arm.configure_servo_mode()
        torque_writes = [values for register, values in bus.writes if register == "Torque_Enable"]
        self.assertTrue(all(v == 1 for entry in torque_writes for v in entry.values()), torque_writes)

    def test_main_prints_exception_notes_to_stderr_without_duplication(self):
        err = RuntimeError("Primary failure. Already included note.")
        err.add_note("Already included note.")
        err.add_note("Extra operator action required.")
        stderr = io.StringIO()
        with (patch.object(runner, "_dry_run", side_effect=err),
              redirect_stderr(stderr)):
            code = runner.main(["--dry-run"])
        self.assertEqual(code, 1)
        output = stderr.getvalue()
        self.assertIn("Primary failure. Already included note.", output)
        self.assertIn("Extra operator action required.", output)
        self.assertEqual(output.count("Already included note."), 1)

    def test_stack_counts_only_frames_exposed_after_initial_hold(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        arm = Mock()
        q = self.q
        arm.motor_snapshot.return_value = np.r_[q, 45.], {"gripper": 1818}
        clock = self._clock(start=1.)
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments([]),
                               poll=lambda: False, holding_ok=lambda _: True)
        seen = []

        def observe(*_args):
            arm.hold_settled_or_current_pose.assert_called_once_with(self.kin.bounds, preserve_gripper_goal=True)
            stamp = .99 if not seen else clock.now
            seen.append(stamp)
            blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., stamp)
            return runner._StackFrame(None, stamp, replace(self.green, timestamp_s=stamp),
                                      blue, "clear", q, None, q)

        with (patch.object(runner, "time", clock),
              patch.object(runner, "M22StateMachine", return_value=machine),
              patch.object(runner, "_StackVision", return_value=SimpleNamespace(observe=observe)),
              patch.object(machine, "_plan_transit", side_effect=RuntimeError("stop at planning")),
              redirect_stdout(io.StringIO()), self.assertRaisesRegex(RuntimeError, "stop at planning")):
            runner._run_stack(cfg, self.kin, live, None, None)
        self.assertEqual(len(seen), 9)
        self.assertEqual(machine.blue_calibration["samples"], 8)

    def test_initial_lock_counts_only_synchronized_blue_fits(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        q = self.q
        previous_blue = None
        with patch.object(machine, "_plan_transit", return_value=None) as plan:
            for i in range(8):
                stamp = i / 30.
                green = replace(self.green, timestamp_s=stamp)
                blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., stamp)
                if i == 1:
                    blue = previous_blue
                elif i in (0, 2, 3, 4):
                    blue = replace(blue, tilt_measured=False)
                previous_blue = blue
                for _ in range(2):
                    action = machine.step(stamp, q, np.zeros(5), green, blue, True, frame_timestamp_s=stamp)
                    self.assertEqual(action.kind, ActionType.HOLD)
            self.assertFalse(ctrl.calibrated)
            self.assertIsNone(machine.locked_green)
            plan.assert_not_called()

            for i in (8, 9):
                stamp = i / 30.
                blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., stamp)
                machine.step(stamp, q, np.zeros(5), replace(self.green, timestamp_s=stamp),
                             blue, True, frame_timestamp_s=stamp)
            plan.assert_called_once()
            self.assertEqual(machine.state, State.TRACK_HOVER)
            self.assertEqual(machine.blue_calibration["samples"], 5)
            self.assertEqual(machine.blue_calibration["window_frames"], 8)

    def test_initial_lock_resamples_after_motion_and_rejects_inconsistent_latest_fit(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        stamp = 0.
        q = self.q.copy()

        def sample(*, slip=0., twist=0.):
            nonlocal stamp
            stamp += .04
            blue = held_cube(self.kin, q, ctrl, np.array([0., 0., slip]), twist, 40., stamp)
            return machine.step(stamp, q, np.zeros(5), replace(self.green, timestamp_s=stamp),
                                blue, True, frame_timestamp_s=stamp)

        with patch.object(machine, "_plan_transit", return_value=None) as plan:
            for _ in range(7):
                sample()
            q[0] += .7
            self.assertIn("Arm moved", sample().reason)
            for _ in range(7):
                sample()
            self.assertIn("five consistent", sample(slip=5., twist=12.).reason)
            self.assertFalse(ctrl.calibrated)
            self.assertIsNone(machine.locked_green)
            plan.assert_not_called()
            sample()
            self.assertEqual(machine.blue_calibration["samples"], 7)
            plan.assert_called_once()

    def test_initial_lock_times_out_when_no_consistent_window_becomes_available(self):
        cfg = load_config()
        q = self.q
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl, track_only=True)
        for i in range(8):
            stamp = i / 30.
            blue = held_cube(self.kin, q, ctrl, np.zeros(3), (-1)**i * 12., 40., stamp)
            action = machine.step(stamp, q, np.zeros(5), replace(self.green, timestamp_s=stamp),
                                  blue, True, frame_timestamp_s=stamp)
            self.assertEqual(action.kind, ActionType.HOLD)
        self.assertIn("five consistent", action.reason)
        action = machine.step(10., q, np.zeros(5), None, None, True)
        self.assertEqual(action.kind, ActionType.ABORT)
        self.assertIn("Initial green/blue calibration timed out", action.reason)
        self.assertFalse(ctrl.calibrated)

    def test_initial_lock_ignores_compute_age_and_preserves_window_on_dropped_green(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        clock = self._clock(start=1.0)
        cam = GeminiRenderer(cfg)
        vision = runner._StackVision(cfg, self.kin, cam, machine, clock=clock.monotonic)
        q = self.q
        blue_true = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., clock.now)

        def slow_detect_blue(*_args, timestamp_s=None, **_kwargs):
            # 模拟 6-DoF 拟合耗时 0.40 s（大于 external_max_age_s=0.30 s）。
            clock.sleep(0.40)
            return replace(blue_true, timestamp_s=timestamp_s, tilt_measured=True,
                           surface_residual_median_mm=0.6, edge_rmse_px=0.9)

        def fake_fit_green(*_args, timestamp_s=None, **_kwargs):
            return replace(self.green, timestamp_s=timestamp_s)

        with (patch.object(runner, "detect_held_blue_cube_rgbd", side_effect=slow_detect_blue),
              patch.object(runner, "fit_cube_pose_rgbd", side_effect=fake_fit_green),
              patch.object(machine, "_plan_transit", return_value=None)):
            for i in range(4):
                cam.render(self.green, blue_true, stamp=clock.now, noise=False)
                frame = vision.observe(clock.now, q)
                self.assertIsNotNone(frame)
                self.assertIsNotNone(frame.green)
                action = machine.step(clock.now, q, np.zeros(5), frame.green, frame.blue, True,
                                      frame.hand, frame_timestamp_s=frame.stamp, blue_q_deg=frame.blue_q_image)
                self.assertEqual(action.kind, ActionType.HOLD)
            self.assertEqual(len(machine._initial_frames), 4)
            # 中途缺绿或坏帧应只跳过当前帧，不得清空已累计样本。
            action = machine.step(clock.now, q, np.zeros(5), None, None, True, frame_timestamp_s=None)
            self.assertIn("fresh green", action.reason)
            self.assertEqual(len(machine._initial_frames), 4)
            for _ in range(4):
                cam.render(self.green, blue_true, stamp=clock.now, noise=False)
                frame = vision.observe(clock.now, q)
                self.assertIsNotNone(frame)
                machine.step(clock.now, q, np.zeros(5), frame.green, frame.blue, True,
                             frame.hand, frame_timestamp_s=frame.stamp, blue_q_deg=frame.blue_q_image)
            # 跨度约 3.2 s（> 旧 2 s 窗口），仍应在 5 s 窗口内一次性完成锁定。
            self.assertEqual(machine.state, State.TRACK_HOVER)
            self.assertIsNotNone(machine.locked_green)
            self.assertTrue(ctrl.calibrated)
            # 锁定完成后恢复运动阶段 0.3 s 帧龄门限：同一 0.40 s 慢帧必须被丢弃。
            cam.render(self.green, blue_true, stamp=clock.now, noise=False)
            self.assertIsNone(vision.observe(clock.now, q))

    def test_m22_locked_green_skips_green_detection_and_uses_6dof_only_for_initial_calibration(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        clock = self._clock(start=1.0)
        cam = GeminiRenderer(cfg)
        vision = runner._StackVision(cfg, self.kin, cam, machine, clock=clock.monotonic)
        q = self.q.copy()
        tilt_rot = Rotation.from_euler("xy", [4.5, -3.5], degrees=True).as_matrix()
        slip = np.array([2.2, -1.8, -3.5])
        yaw_off = -3.2
        tcp = self.kin.forward_tcp(q, self.kin.tcp_offset_mm)
        R_true = tcp[:3, :3] @ ctrl.nominal_rotation_tool @ tilt_rot @ Rotation.from_euler("z", yaw_off, degrees=True).as_matrix()
        bottom = tcp[:3, 3] + tcp[:3, :3] @ (ctrl.nominal_bottom_offset_tool_mm + slip)
        yaw_true = float(np.rad2deg(np.arctan2(R_true[1, 0], R_true[0, 0])))
        blue_true = observation(bottom + 40.0 * R_true[:, 2], yaw_true, 1.0, R_true)

        blue_estimate_tilts: list[bool] = []
        release_checks: list[bool] = []
        green_fit_calls = 0

        def fake_detect_blue(*_args, estimate_tilt=False, release_check=False, timestamp_s=None, **_kwargs):
            blue_estimate_tilts.append(bool(estimate_tilt))
            release_checks.append(release_check)
            return replace(blue_true, timestamp_s=timestamp_s, tilt_measured=bool(estimate_tilt),
                           surface_residual_median_mm=0.6, edge_rmse_px=0.9)

        def fake_fit_green(*_args, timestamp_s=None, **_kwargs):
            nonlocal green_fit_calls
            green_fit_calls += 1
            return replace(self.green, timestamp_s=timestamp_s)

        with (patch.object(runner, "detect_held_blue_cube_rgbd", side_effect=fake_detect_blue),
              patch.object(runner, "fit_cube_pose_rgbd", side_effect=fake_fit_green),
              patch.object(machine, "_plan_transit", return_value=None)):
            for i in range(cfg["m22_stack"]["green_lock_frames"]):
                clock.sleep(1. / 30.)
                cam.render(self.green, blue_true, stamp=clock.now, noise=False)
                frame = vision.observe(clock.now, q)
                self.assertIsNotNone(frame.green)
                machine.step(clock.now, q, np.zeros(5), frame.green, frame.blue, True, frame.hand,
                             frame_timestamp_s=frame.stamp, blue_q_deg=frame.blue_q_image)
            self.assertEqual(machine.state, State.TRACK_HOVER)
            self.assertIsNotNone(machine.locked_green)
            self.assertIsNotNone(machine.blue_calibration)
            self.assertTrue(ctrl.calibrated)
            self.assertEqual(green_fit_calls, cfg["m22_stack"]["green_lock_frames"])
            self.assertTrue(all(blue_estimate_tilts))
            # 校准后名义持物吃深与偏航应贴合真实值。
            self.assertAlmostEqual(machine.blue_calibration["grasp_depth_mm"],
                                   cfg["state_machine"]["grasp_depth_mm"] + 3.5, delta=0.5)
            expected_yaw_off = float(wrap_angle_90(yaw_true - self.kin.tool_yaw_deg(q)))
            self.assertAlmostEqual(machine.blue_calibration["yaw_offset_deg"], expected_yaw_off, delta=0.5)
            self.assertGreater(machine.blue_calibration["tilt_deg"], 4.0)

            # 锁定后后续帧严禁再调用任何绿块检测，且蓝块切回快速 4-DoF (estimate_tilt=False)。
            for _ in range(5):
                clock.sleep(1. / 30.)
                cam.render(self.green, blue_true, stamp=clock.now, noise=False)
                frame = vision.observe(clock.now, q)
                self.assertIsNone(frame.green)
            self.assertEqual(green_fit_calls, cfg["m22_stack"]["green_lock_frames"])
            self.assertEqual(blue_estimate_tilts[-5:], [False] * 5)
            self.assertFalse(any(release_checks))
            machine.state = State.RELEASE_AND_RETREAT
            for soft in (True, False):
                machine.soft_place["enabled"] = soft
                clock.sleep(1. / 30.)
                cam.render(self.green, blue_true, stamp=clock.now, noise=False)
                self.assertIsNotNone(vision.observe(clock.now, q))
                self.assertEqual(blue_estimate_tilts[-1], not soft)
                self.assertEqual(release_checks[-1], not soft)

    def test_pbvs_yaw_gating_and_low_height_yaw_lock(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        blue = ctrl.blue_pose(self.q)
        # 正常高可见度帧初始化偏航偏移。
        good = replace(observation(blue.xyz_mm + [1.0, 0.0, 40.0], blue.yaw_deg + 3.0, 0.1),
                       surface_residual_median_mm=0.9, visible_edge_fraction=0.75)
        for i in range(1, 20):
            ctrl.observe_blue(self.q, replace(good, timestamp_s=i * 0.1), 0.1)
        self.assertAlmostEqual(ctrl.yaw_offset_deg, 3.0, delta=0.1)
        before_yaw = ctrl._grasp_yaw_offset_deg
        # 表面深度残差超 2.2 mm 或遮挡下偏航跳变 >15° 时，不更新偏航偏移但仍保持位置可用。
        bad_surf = replace(observation(blue.xyz_mm + [1.5, 0.0, 40.0], blue.yaw_deg + 25.0, 2.5),
                           surface_residual_median_mm=3.1, visible_edge_fraction=0.65)
        ctrl.observe_blue(self.q, bad_surf, 0.1)
        self.assertTrue(ctrl.visual_available)
        self.assertAlmostEqual(ctrl._grasp_yaw_offset_deg, before_yaw, delta=1e-9)
        self.assertAlmostEqual(ctrl.yaw_offset_deg, before_yaw, delta=1e-9)
        occluded_jump = replace(observation(blue.xyz_mm + [1.5, 0.0, 40.0], blue.yaw_deg + 25.0, 2.6),
                                surface_residual_median_mm=1.0, visible_edge_fraction=0.40)
        ctrl.observe_blue(self.q, occluded_jump, 0.1)
        self.assertTrue(ctrl.visual_available)
        self.assertAlmostEqual(ctrl._grasp_yaw_offset_deg, before_yaw, delta=1e-9)
        # 低位锁偏航后，即使残差很小的帧也不再驱动偏航偏移变化。
        ctrl.set_yaw_locked(True)
        shifted = replace(observation(blue.xyz_mm + [2.0, 0.0, 40.0], blue.yaw_deg + 10.0, 2.7),
                          surface_residual_median_mm=0.5, visible_edge_fraction=0.80)
        ctrl.observe_blue(self.q, shifted, 0.1)
        self.assertTrue(ctrl.visual_available)
        self.assertAlmostEqual(ctrl._grasp_yaw_offset_deg, before_yaw, delta=1e-9)

    def test_funnel_021359_brakes_lagging_axes_without_chasing_low_reference(self):
        ctrl = StackedPBVSController(self.cfg, self.kin,
                                     grasp_q_deg=np.array([-34.066, 17.099, 1.758, 73.802, -72.132]),
                                     grasp_yaw_deg=44.545)
        ctrl.nominal_bottom_offset_tool_mm += [-1.32, .59, 1.01]
        machine = M22StateMachine(self.cfg, self.kin, ctrl, disable_hand_guard=True)
        machine.state = State.GUARDED_DESCENT
        machine._clearance = 16.34
        machine.hover_tilt_deg, machine.place_tilt_deg = 15., 0.
        q = np.array([-2.505, -19.209, 22.33, 84.176, -50.505])
        old = np.array([-2.47, -16.64, 20.58, 84.70, -50.87])
        ctrl._cmd_ref_q = old.copy()
        ctrl.previous = np.deg2rad([0., 13., -7., 3., 0.])
        blue = ctrl.blue_pose(q)
        machine.locked_green = machine._anchor = observation(
            [*(blue.xyz_mm[:2] + [3.059, 0.]), 37.6], blue.yaw_deg + 2.617)
        machine._last = 64.708
        for i in range(8):
            t = 64.775 + i / 15.
            frame = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
            action = machine.step(t, q, np.zeros(5), None, frame, True, "clear", frame_timestamp_s=t)
            self.assertEqual(action.kind, ActionType.STREAM_JOINTS, action.reason)
            self.assertIn("Descent paused", action.reason)
            self.assertAlmostEqual(action.command.z_error_mm, 0.)
            self.assertLessEqual(max(abs(action.q_deg - old)), .85 + 1e-8)
            self.assertGreaterEqual(machine._bottom_at(action.q_deg, blue)[2], blue.xyz_mm[2] - .05)
            if i >= 2:
                self.assertLessEqual(max(abs(action.q_deg - q)), .85 + 1e-8)
            old = action.q_deg
        self.assertEqual(machine._clearance, 16.34)
        self.assertIsNotNone(machine._pause_blue)

    def test_funnel_205944_stalled_pair_trim_is_bounded_and_times_out(self):
        ctrl = self._controller_205944()
        q = np.array([-5.846, -4.615, 4.396, 82.681, -87.341])
        ctrl._cmd_ref_q = q + [0., -1.70, .85, 0., 0.]
        blue = ctrl.blue_pose(q)
        machine = M22StateMachine(self.cfg, self.kin, ctrl, disable_hand_guard=True)
        machine.state = State.GUARDED_DESCENT
        machine._clearance = 25.
        machine.hover_tilt_deg, machine.place_tilt_deg = 15., 0.
        machine.locked_green = machine._anchor = observation(
            [*(blue.xyz_mm[:2] - [4.2, 0.]), ctrl.lowest_bottom_z(q, blue) - 25.], blue.yaw_deg)
        prev = ctrl._cmd_ref_q.copy()
        for i in range(21):
            t = i / 15.
            frame = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
            action = machine.step(t, q, np.zeros(5), None, frame, True, "clear", frame_timestamp_s=t)
            if machine.state == State.RETREAT_HOVER:
                self.assertGreaterEqual(t, 1.2)
                self.assertIn("stalled", machine.last_transition_reason)
                break
            self.assertEqual(action.kind, ActionType.STREAM_JOINTS, action.reason)
            self.assertLessEqual(max(abs(action.q_deg - prev)), action.command.max_step_deg + 1e-8)
            prev = action.q_deg
            trim = q[1] - 1.70 - prev[1]
            self.assertAlmostEqual(trim, prev[2] - q[2] - .85)
            self.assertLessEqual(trim, .45 + 1e-8)
            if t <= .35:
                self.assertAlmostEqual(trim, 0.)
            if t >= .73:
                self.assertAlmostEqual(trim, .45)
                self.assertIn("stall correction", action.reason)
                self.assertFalse(ctrl.reference_caught_up(q))
                nominal = prev.copy()
                nominal[1:3] += [trim, -trim]
                self.assertGreaterEqual(ctrl.blue_pose(prev).xyz_mm[2], ctrl.blue_pose(nominal).xyz_mm[2])
        else:
            self.fail("Unresponsive shoulder and elbow kept receiving alignment commands")

    def test_funnel_205944_paired_trim_overcomes_stiction_at_two_rates(self):
        tick = EncoderBus.degrees_per_tick
        for hz in (15, 30):
            with self.subTest(hz=hz):
                ctrl = self._controller_205944()
                q = tick * np.array([-66.5, -52.5, 50., 940.5, -993.5])
                arm = _LoggedBus205944(q).arm(self.cfg, self.kin)
                arm._last_sent_q = q + tick * np.array([2, -37, -6, 3, 10])
                ctrl._cmd_ref_q = q + [0., -1.70, .85, 0., 0.]
                machine = M22StateMachine(self.cfg, self.kin, ctrl, disable_hand_guard=True)
                machine.state = State.GUARDED_DESCENT
                machine._clearance = 20.
                machine.hover_tilt_deg, machine.place_tilt_deg = 15., 0.
                machine.locked_green = machine._anchor = observation(
                    [279.403, -7.233, 37.588], ctrl.blue_pose(q).yaw_deg)
                velocity = np.zeros(5)
                for i in range(6 * hz):
                    t = i / hz
                    frame = held_cube(self.kin, q, ctrl, np.zeros(3), 0., 40., t)
                    action = machine.step(t, q, velocity, None, frame, True, "clear", frame_timestamp_s=t)
                    self.assertEqual(machine.state, State.GUARDED_DESCENT, machine.last_transition_reason)
                    self.assertEqual(action.kind, ActionType.STREAM_JOINTS, action.reason)
                    if machine._pause_blue is None:
                        self.assertLessEqual(action.command.xy_error_mm, 3.)
                        break
                    sent = arm.send_stream_goal(
                        action.q_deg, None, self.kin.bounds, actual_pose=q, z_dir="hold",
                        step_guard=runner._carried_guard(self.kin, self.kin.bounds, action),
                        max_step_deg=action.command.max_step_deg)
                    # 合成负载让第 76 拍旧目标正落在静摩擦范围内，非实测力矩。
                    delta = np.rint((sent - q) / tick) + [0, 27, 15, 0, 0]
                    step = np.sign(delta) * np.maximum(abs(delta) - 10, 0.) * tick
                    velocity = np.deg2rad(step) * hz
                    q = q + step
                else:
                    self.fail("Paused descent never resumed under simulated stiction")

    def test_funnel_stall_window_requires_fresh_frames_and_unresponsive_axes(self):
        machine, ctrl, q = self._release_machine()
        ctrl._cmd_ref_q = q + [0., -1.70, .85, 0., 0.]
        for i in range(4):
            self.assertAlmostEqual(machine._pause_stall_time(q, i * .1, 4.), i * .1)
        self.assertAlmostEqual(machine._pause_stall_time(q, 3 * .1, 4.), .3)
        self.assertEqual(machine._pause_stall_time(q, .4, 3.4), 0.)
        self.assertEqual(machine._pause_stall_time(q, .6, 4.), 0.)
        moved = q + [0., .2, -.2, 0., 0.]
        self.assertEqual(machine._pause_stall_time(moved, .7, 4.), 0.)
        self.assertEqual(machine._pause_stall_time(moved, None, 4.), 0.)
        self.assertEqual(machine._pause_stall_time(moved, .8, 4.), 0.)
        ctrl.reset()
        self.assertEqual(machine._pause_stall_time(moved, .9, 4.), 0.)

    def test_funnel_preload_headroom_is_directional_and_limited_to_shoulder_elbow(self):
        _, ctrl, q = self._release_machine()
        for i in range(5):
            for sign in (-1., 1.):
                with self.subTest(axis=i, sign=sign):
                    ctrl._cmd_ref_q = q.copy()
                    ctrl._cmd_ref_q[i] += sign * 1.2
                    self.assertEqual(ctrl.reference_caught_up(q), i in (1, 2) and sign < 0.)
                    ctrl._cmd_ref_q[i] += sign * .6
                    self.assertFalse(ctrl.reference_caught_up(q))

    def test_funnel_resume_needs_fresh_aligned_feedback_and_rebases_clearance(self):
        machine, ctrl, q = self._release_machine()
        machine.hand_guard = False
        machine.state = State.GUARDED_DESCENT
        machine._clearance = 13.

        def pose(x, z):
            return machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2] + [x, 0.],
                                            self.green.top_z_mm + z], 5., self.green.yaw_deg,
                                      q, ctrl.blue_pose(q), lowest_z=True)

        def step(t, actual, stamp=None):
            frame = held_cube(self.kin, actual, ctrl, np.zeros(3), 0., 40., t if stamp is None else stamp)
            return machine.step(t, actual, np.zeros(5), None, frame, True, "clear", frame_timestamp_s=t)

        start = pose(3.5, 19.)
        self.assertEqual(step(1., start).kind, ActionType.STREAM_JOINTS)
        centered = pose(0., 18.)
        ctrl._cmd_ref_q = centered.copy()
        drop = ctrl.blue_pose(start).xyz_mm[2] - ctrl.blue_pose(centered).xyz_mm[2]
        self.assertGreater(drop, 1.)
        self.assertAlmostEqual(step(1.05, centered).command.z_error_mm, drop)
        step(1.12, centered, 1.05)
        step(1.19, centered, 1.05)
        self.assertEqual(machine._clearance, 13.)
        # 视觉已对中但实际底心仍在下降，或关节仍未追上参考，均不许续降。
        lower = pose(0., 17.)
        for t, actual in ((1.24, centered), (1.31, centered), (1.38, lower)):
            step(t, actual)
            self.assertEqual(machine._clearance, 13.)
        ctrl._cmd_ref_q = lower + [0., 1.1, 0., 0., 0.]
        step(1.45, lower)
        self.assertFalse(machine._resume_samples)
        for t in (1.52, 1.59, 1.66):
            step(t, lower)
        self.assertIsNone(machine._pause_blue)
        clearance = ctrl.lowest_bottom_z(lower, ctrl.blue_pose(lower)) - self.green.top_z_mm
        self.assertAlmostEqual(machine._clearance, clearance - 18.*2./30.)

    def test_funnel_descent_pauses_z_locks_yaw_and_tolerates_brief_blue_dropout(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        machine.locked_green = machine._anchor = self.green
        machine.hover_tilt_deg = 15.0
        machine.place_tilt_deg = 0.0
        machine.state = State.GUARDED_DESCENT
        machine._clearance = 11.5
        q = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2] + [3.5, 0.0], self.green.top_z_mm + 11.5],
                               5.0, self.green.yaw_deg, self.q, ctrl.blue_pose(self.q), lowest_z=True)
        # dXY = 3.5 mm 介于 funnel_pause_xy_mm (3.0) 与 descent_max_xy_mm (6.0) 之间：暂停降 Z 但不回抬。
        t = 1.0
        blue = held_cube(self.kin, q, ctrl, np.zeros(3), 0.0, 40.0, t)
        action = machine.step(t, q, np.zeros(5), None, blue, True, None, frame_timestamp_s=t)
        self.assertEqual(machine.state, State.GUARDED_DESCENT)
        self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
        self.assertEqual(machine._clearance, 11.5)
        self.assertTrue(ctrl.yaw_locked)
        # 短暂丢蓝 (< 0.25 s) 先原地 HOLD 等待而非立即回抬；超时后才回抬。
        action_hold = machine.step(t + 0.10, q, np.zeros(5), None, None, True, None, frame_timestamp_s=t + 0.10)
        self.assertEqual(machine.state, State.GUARDED_DESCENT)
        self.assertEqual(action_hold.kind, ActionType.HOLD)
        action_retreat = machine.step(t + 0.40, q, np.zeros(5), None, None, True, None, frame_timestamp_s=t + 0.40)
        self.assertEqual(machine.state, State.RETREAT_HOVER)
        self.assertIn("lost", machine.last_transition_reason.lower())
        self.assertEqual(action_retreat.kind, ActionType.STREAM_JOINTS)

    def test_two_step_soft_place_and_fixed_jaw_offset_retreat(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        machine.locked_green = machine._anchor = self.green
        machine.hover_tilt_deg = 15.0
        machine.place_tilt_deg = 0.0
        q_pre = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2], self.green.top_z_mm + 8.0],
                                   0.0, self.green.yaw_deg, self.q, ctrl.blue_pose(self.q), lowest_z=True)
        action = machine._plan_release(q_pre, self.green, ctrl.blue_pose(q_pre))
        self.assertEqual(action.kind, ActionType.EXECUTE_RELEASE)
        self.assertEqual(action.retreat_deg, ())
        td = action.q_deg
        tool_td = self.kin.forward_tool(td)
        tcp_td = self.kin.forward_tcp(td)[:3, 3]
        offset = machine.soft_open_goal(td, offset=True)
        tcp_off = self.kin.forward_tcp(offset)[:3, 3]
        lift = machine.soft_open_goal(offset, offset=False)
        np.testing.assert_allclose(self.kin.forward_tcp(lift)[:3, 3] - tcp_off, [0, 0, 12], atol=.6)
        delta_xy = tcp_off[:2] - tcp_td[:2]
        x_dir = tool_td[:2, 0] / np.linalg.norm(tool_td[:2, 0])
        self.assertAlmostEqual(float(delta_xy @ x_dir), 4.0, delta=0.6)
        self.assertAlmostEqual(float(tcp_off[2] - tcp_td[2]), 0.0, delta=0.1)
        self.assertLess(abs(float(offset[4] - td[4])), 2.5)

        # 执行两步 SOFT_PLACE，验证降力卸载 -> 柔顺下探 -> +15 tick 导向驻留 -> 恢复力矩并全开 -> 撤离回 home。
        machine.state = State.RELEASE_AND_RETREAT
        machine._issue(action)
        clock = self._clock()
        bus = EncoderBus(np.clip(q_pre, self.kin.bounds[0] + 0.09, self.kin.bounds[1] - 0.09), gripper_tick=1816)
        arm = bus.arm(cfg, self.kin)
        # 柔顺下探期间故意让夹爪负载降为 0，验证豁免 holding_ok 锁而不误中止。
        live = runner._LiveArm(arm, self.kin.bounds, argparse.Namespace(show=False))
        live.holding_ok = lambda _t=None: False
        vision = SimpleNamespace(released=False, observe=lambda *_a: None)
        with (patch.object(runner, "time", clock), patch.object(servo_module, "time", clock),
              patch.object(arm, "move_smooth_to", wraps=arm.move_smooth_to) as move):
            runner._execute_stack_move(live, machine, vision, action)
        moves = move.call_args_list[-4:]
        self.assertEqual([call.kwargs["label"] for call in moves],
                         ["M2.2 open_gripper", "M2.2 jaw_offset", "M2.2 lift_12mm", "M2.2 return_home"])
        self.assertEqual([call.kwargs["step_guard"] is not None for call in moves],
                         [True, False, False, False])
        self.assertTrue(all(not call.kwargs["via_deg"] for call in moves))
        self.assertEqual(machine.state, State.DONE)
        self.assertTrue(vision.released)
        torque_writes = [vals["gripper"] for reg, vals in bus.writes if reg == "Torque_Limit" and "gripper" in vals]
        self.assertIn(cfg["m22_stack"]["soft_place"]["torque_limit"], torque_writes)
        self.assertEqual(torque_writes[-1], cfg["gripper_ticks"]["close_torque_limit"])
        grip_goals = [vals["gripper"] for reg, vals in bus.writes if reg == "Goal_Position" and "gripper" in vals]
        self.assertEqual(grip_goals[0], 1816 - cfg["m22_stack"]["soft_place"]["preload_offset_ticks"])
        self.assertIn(1816 - cfg["m22_stack"]["soft_place"]["preload_offset_ticks"]
                      + cfg["m22_stack"]["soft_place"]["guide_delta_ticks"], grip_goals)
        self.assertEqual(bus.position["gripper"], cfg["gripper_ticks"]["open_tick"])
        np.testing.assert_allclose(arm.motor_snapshot()[0][:5], self.home, atol=0.5)

    def test_soft_plunge_auto_ff_sync_and_micro_dip_recovery(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        machine.locked_green = machine._anchor = self.green
        machine.hover_tilt_deg = 15.0
        machine.place_tilt_deg = 0.0
        # 复现 21:30 实录姿态特征：F2 下压、F3 抗重力上抬。
        start_q = np.array([4.26, 0.13, 3.87, 89.8, -101.32])
        target_q = np.array([4.26, 4.01, 2.27, 90.0, -101.96])
        blue = ctrl.blue_pose(start_q)
        corners = self.kin.carried_bottom_corners_mm(blue.offset_tool_mm, blue.rotation_tool_cube)
        tcp_tgt = self.kin.forward_tcp(target_q, self.kin.tcp_offset_mm)
        tgt_min_z = float(np.min(corners @ tcp_tgt[2, :3] + tcp_tgt[2, 3]))
        floor = tgt_min_z - 1.0
        action = StateAction(ActionType.EXECUTE_RELEASE, target_q, (),
                             floor_z_mm=floor, carried=blue, stack_xy_mm=self.green.center_xyz_base_mm[:2],
                             stack_yaw_deg=self.green.yaw_deg, extraction_floor_z_mm=floor)

        # 1) soft_guard：常规检查在微越界时拒绝；soft_recovery_margin_mm=1.5 允许原地保持/上抬，禁止继续下压。
        strict_guard = runner._carried_guard(self.kin, self.kin.bounds, action)
        soft_guard = runner._carried_guard(self.kin, self.kin.bounds, action, soft_recovery_margin_mm=1.5)
        dip_q = np.array([4.26, 3.30, 3.87, 89.8, -101.49])  # 约低于 floor 0.47 mm
        deeper_q = np.array([4.26, 3.50, 3.87, 89.8, -101.49])
        higher_q = np.array([4.26, 3.03, 3.87, 89.8, -101.49])
        with self.assertRaises(ValueError):
            strict_guard(dip_q, dip_q)
        soft_guard(dip_q, dip_q)
        soft_guard(dip_q, higher_q)
        with self.assertRaises(ValueError):
            soft_guard(dip_q, deeper_q)
        too_low_q = np.array([4.26, 4.10, 3.87, 89.8, -101.49])  # 超过 1.5 mm 保护带
        with self.assertRaises(ValueError):
            soft_guard(too_low_q, too_low_q)

        # 2) _quantized_goal 报错必须保留原前缀并打印具体拒绝原因。
        clock = self._clock()
        bus = EncoderBus(dip_q, gripper_tick=1810)
        arm = bus.arm(cfg, self.kin)
        with self.assertRaisesRegex(ValueError, "No adjacent tick goal satisfies pose and step limits.*clearance"):
            arm._quantized_goal(dip_q, None, dip_q, self.kin.bounds, dip_q, 0.55, 8.0, step_guard=strict_guard)

        # 3) soft_plunge 启用 z_dir="auto" + blend_preload + sync_elbow_lag_deg：F3 应获得明显抗重力负前馈。
        bus2 = EncoderBus(start_q, gripper_tick=1810)
        arm2 = bus2.arm(cfg, self.kin)
        captured = []
        orig_log = arm2._log_motion
        arm2._log_motion = lambda ev, **kw: (captured.append((ev, kw)), orig_log(ev, **kw))[1]
        with patch.object(servo_module, "time", clock):
            arm2.move_smooth_to(target_q, None, self.kin.bounds, fine=True, z_dir="auto",
                                blend_preload=True, sync_elbow_lag_deg=1.0,
                                label="M2.2 soft_plunge", step_guard=soft_guard, preserve_gripper_goal=True)
        smooth_starts = [kw for ev, kw in captured if ev == "smooth_start"]
        self.assertEqual(len(smooth_starts), 1)
        self.assertLess(float(smooth_starts[0]["ff"][2]), -1.5)
        self.assertAlmostEqual(float(smooth_starts[0]["ff"][1]), -0.44, delta=0.15)
        np.testing.assert_allclose(arm2.motor_snapshot()[0][:5], target_q, atol=0.5)

        # 4) 验证 F3 滞后超过 1.0° 时会暂停推进 F2 下压，并继续把 F3 前馈向终点拉升。
        bus3 = EncoderBus(start_q, gripper_tick=1810)
        arm3 = bus3.arm(cfg, self.kin)
        freeze_steps = {"n": 0}
        elbow_start_tick = bus3.position["elbow_flex"]
        orig_sync_write = bus3.sync_write

        def sticky_sync_write(register, values, *, normalize):
            orig_sync_write(register, values, normalize=normalize)
            if register == "Goal_Position" and "elbow_flex" in values and freeze_steps["n"] < 20:
                freeze_steps["n"] += 1
                bus3.position["elbow_flex"] = elbow_start_tick

        bus3.sync_write = sticky_sync_write
        captured3 = []
        orig_log3 = arm3._log_motion
        arm3._log_motion = lambda ev, **kw: (captured3.append((ev, kw)), orig_log3(ev, **kw))[1]
        with patch.object(servo_module, "time", clock):
            arm3.move_smooth_to(target_q, None, self.kin.bounds, fine=True, z_dir="auto",
                                blend_preload=True, sync_elbow_lag_deg=1.0,
                                label="M2.2 soft_plunge", step_guard=soft_guard, preserve_gripper_goal=True)
        moving3 = [kw for ev, kw in captured3 if ev == "smooth_moving"]
        self.assertGreater(len(moving3), 0)
        # 只要 F3 被粘住超过 1.0° 滞后，F2 的 intended 必须保持暂停不冲过头，且 F3 的 sent 持续向负方向拉升。
        lagging = [m for m in moving3 if m["actual"][2] - m["intended"][2] > 1.0]
        self.assertGreater(len(lagging), 0)
        self.assertLess(min(m["sent"][2] for m in lagging), 1.0)
        self.assertLessEqual(max(m["intended"][1] for m in lagging), target_q[1] + 0.05)

    def test_soft_place_partial_open_never_starts_offset(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        machine.place_tilt_deg = 0.
        q = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2], self.green.top_z_mm + 8.],
                               0., self.green.yaw_deg, self.q, ctrl.blue_pose(self.q), lowest_z=True)
        action = machine._issue(machine._plan_release(q, self.green, ctrl.blue_pose(q)))
        machine.state = State.RELEASE_AND_RETREAT
        arm = Mock(cfg=cfg)
        arm.motor_snapshot.return_value = (np.r_[q, 45.], {"gripper": 1900})
        arm.soft_guide_release_gripper.side_effect = lambda _bounds, **kw: kw["on_gripper_write"](1915)
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False)
        with self.assertRaisesRegex(RuntimeError, "full opening unconfirmed"):
            runner._execute_stack_move(live, machine, SimpleNamespace(released=False), action)
        self.assertEqual(arm.move_smooth_to.call_args.kwargs["label"], "M2.2 open_gripper")

    def test_plan_transit_prefers_away_from_camera_f5_branch(self):
        cfg = load_config()
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        # 在工作区中心 [239, -27] 测试存在两个合法 F5 90° 分支时，选择让 +Y_tool (PCB) 背离相机的分支。
        green = observation([239., -27., 37.6], 12.0)
        q_start = self.q.copy()
        blue = ctrl.blue_pose(q_start)
        action = machine._plan_transit(q_start, green, blue)
        self.assertIsNotNone(action)
        chosen_q = machine._ik_bottom(
            np.r_[green.center_xyz_base_mm[:2], green.top_z_mm + cfg["m22_stack"]["pre_release_clearance_mm"]],
            machine.place_tilt_deg, machine._target_yaw_deg, q_start, blue, lowest_z=True, fixed_yaw=True)
        chosen_score = machine._pcb_camera_score(
            chosen_q, np.r_[green.center_xyz_base_mm[:2], green.top_z_mm + cfg["m22_stack"]["pre_release_clearance_mm"]])
        scores = []
        for delta in (0., 90., -90., 180.):
            try:
                cand_q = machine._ik_bottom(
                    np.r_[green.center_xyz_base_mm[:2], green.top_z_mm + cfg["m22_stack"]["pre_release_clearance_mm"]],
                    machine.place_tilt_deg, green.yaw_deg + delta, q_start, blue, lowest_z=True, fixed_yaw=True)
                machine._ik_bottom(
                    np.r_[green.center_xyz_base_mm[:2], green.top_z_mm + cfg["m22_stack"]["contact_clearance_mm"]],
                    machine.place_tilt_deg, green.yaw_deg + delta, cand_q, blue, lowest_z=True, fixed_yaw=True)
                machine._ik_bottom(
                    np.r_[green.center_xyz_base_mm[:2], green.top_z_mm + cfg["m22_stack"]["hover_clearance_mm"]],
                    machine.hover_tilt_deg, green.yaw_deg + delta, cand_q, blue, lowest_z=True, fixed_yaw=True)
            except ValueError:
                continue
            scores.append(machine._pcb_camera_score(
                cand_q, np.r_[green.center_xyz_base_mm[:2], green.top_z_mm + cfg["m22_stack"]["pre_release_clearance_mm"]]))
        self.assertGreaterEqual(len(scores), 1)
        self.assertAlmostEqual(chosen_score, min(scores), delta=1e-4)

    def test_soft_place_fault_injection_restores_torque_and_enforces_freshness(self):
        cfg = load_config()
        close_limit = cfg["gripper_ticks"]["close_torque_limit"]

        # 1) loader 拒绝超过 close_torque_limit 的 torque_limit 以及未知 soft_place 键。
        baseline = Path(__file__).resolve().parents[1] / "config" / "task2.json"
        with tempfile.TemporaryDirectory() as tmp:
            p = Path(tmp) / "task2.json"
            bad = json.loads(baseline.read_text())
            bad["m22_stack"]["soft_place"]["torque_limit"] = close_limit + 1
            p.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError, "torque_limit"):
                load_config(p)
            bad = json.loads(baseline.read_text())
            bad["m22_stack"]["soft_place"]["unknown_flag"] = 1
            p.write_text(json.dumps(bad))
            with self.assertRaisesRegex(ValueError, "Unknown m22_stack.soft_place keys"):
                load_config(p)

        # 2) 卸载前流中断：直接中止且不得降力矩或下探。
        ctrl = StackedPBVSController(cfg, self.kin)
        machine = M22StateMachine(cfg, self.kin, ctrl)
        machine.locked_green = machine._anchor = self.green
        machine.hover_tilt_deg, machine.place_tilt_deg = 15.0, 0.0
        q_pre = machine._ik_bottom(np.r_[self.green.center_xyz_base_mm[:2], self.green.top_z_mm + 8.0],
                                   0.0, self.green.yaw_deg, self.q, ctrl.blue_pose(self.q), lowest_z=True)
        action = machine._plan_release(q_pre, self.green, ctrl.blue_pose(q_pre))
        machine.state = State.RELEASE_AND_RETREAT
        machine._issue(action)
        clock = self._clock()
        bus = EncoderBus(np.clip(q_pre, self.kin.bounds[0] + 0.09, self.kin.bounds[1] - 0.09), gripper_tick=1816)
        arm = bus.arm(cfg, self.kin)
        live = runner._LiveArm(arm, self.kin.bounds, argparse.Namespace(show=False))
        vision_dead = SimpleNamespace(released=False, gem=SimpleNamespace(get_latest_frame=lambda **_kw: None))
        with patch.object(runner, "time", clock), patch.object(servo_module, "time", clock):
            runner._execute_stack_move(live, machine, vision_dead, action)
        self.assertEqual(machine.state, State.RETREAT_HOVER)
        self.assertEqual([v for r, v in bus.writes if r == "Torque_Limit"], [])

        # 3) 降力矩写入后发生 350 ms 停滞：拒绝写入过期目标并立即恢复 close_torque_limit。
        bus2 = EncoderBus(np.clip(q_pre, self.kin.bounds[0] + 0.09, self.kin.bounds[1] - 0.09), gripper_tick=1816)
        arm2 = bus2.arm(cfg, self.kin)
        orig_write2 = bus2.write

        def slow_torque_write(reg, motor, val):
            orig_write2(reg, motor, val)
            if reg == "Torque_Limit" and val < close_limit:
                clock.sleep(0.35)

        bus2.write = slow_torque_write
        stamp0 = clock.now
        with (patch.object(servo_module, "time", clock),
              self.assertRaisesRegex(MotionCanceled, "after soft-place torque write")):
            arm2.prepare_soft_place_gripper(
                self.kin.bounds, preload_offset_ticks=8, torque_limit=95,
                before_write_cancel=lambda: clock.now - stamp0 > 0.30,
            )
        torques2 = [v["gripper"] for r, v in bus2.writes if r == "Torque_Limit" and "gripper" in v]
        self.assertEqual(torques2, [95, close_limit])

        # 4) 柔顺下探途中流中断：原地冻结中止（不带松弛夹爪上抬）并恢复 close_torque_limit。
        machine3 = M22StateMachine(cfg, self.kin, StackedPBVSController(cfg, self.kin))
        machine3.locked_green = machine3._anchor = self.green
        machine3.hover_tilt_deg, machine3.place_tilt_deg = 15.0, 0.0
        machine3.state = State.RELEASE_AND_RETREAT
        machine3._issue(action)
        bus3 = EncoderBus(np.clip(q_pre, self.kin.bounds[0] + 0.09, self.kin.bounds[1] - 0.09), gripper_tick=1816)
        arm3 = bus3.arm(cfg, self.kin)
        live3 = runner._LiveArm(arm3, self.kin.bounds, argparse.Namespace(show=False))
        calls3 = {"n": 0}

        def drop_stream_mid_plunge(**_kw):
            calls3["n"] += 1
            return None if calls3["n"] > 4 else (None, None, clock.now)

        vision3 = SimpleNamespace(released=False, gem=SimpleNamespace(get_latest_frame=drop_stream_mid_plunge))
        with patch.object(runner, "time", clock), patch.object(servo_module, "time", clock):
            runner._execute_stack_move(live3, machine3, vision3, action)
        self.assertEqual(machine3.state, State.ABORTED)
        torques3 = [v["gripper"] for r, v in bus3.writes if r == "Torque_Limit" and "gripper" in v]
        self.assertEqual(torques3[0], 95)
        self.assertEqual(torques3[-1], close_limit)

        # 5) 导向张开物理卡死未动：报错中止且恢复 close_torque_limit。
        bus4 = EncoderBus(np.clip(q_pre, self.kin.bounds[0] + 0.09, self.kin.bounds[1] - 0.09), gripper_tick=1816)
        arm4 = bus4.arm(cfg, self.kin)
        orig_sw4 = bus4.sync_write

        def stuck_gripper_write(reg, vals, *, normalize):
            orig_sw4(reg, vals, normalize=normalize)
            if "gripper" in vals:
                bus4.position["gripper"] = 1816

        bus4.sync_write = stuck_gripper_write
        with (patch.object(servo_module, "time", clock),
              self.assertRaisesRegex(RuntimeError, "Soft-place guide opening stalled")):
            arm4.soft_guide_release_gripper(self.kin.bounds, guide_delta_ticks=15, guide_dwell_s=0.05, torque_limit=95)
        torques4 = [v["gripper"] for r, v in bus4.writes if r == "Torque_Limit" and "gripper" in v]
        self.assertEqual(torques4[-1], close_limit)

        # 6) 越过 yaw_lock_clearance_mm 首帧必须在 observe_blue 之前锁偏航，防止首帧污染。
        ctrl5 = StackedPBVSController(cfg, self.kin)
        machine5 = M22StateMachine(cfg, self.kin, ctrl5)
        machine5.locked_green = machine5._anchor = self.green
        machine5.hover_tilt_deg, machine5.place_tilt_deg = 15.0, 0.0
        machine5.state = State.GUARDED_DESCENT
        machine5._clearance = 11.5
        ctrl5.set_yaw_locked(False)
        before_yaw5 = ctrl5._grasp_yaw_offset_deg
        blue_noisy = held_cube(self.kin, q_pre, ctrl5, np.zeros(3), 10.0, 40.0, 2.0)
        machine5.step(2.0, q_pre, np.zeros(5), None, blue_noisy, True, None, frame_timestamp_s=2.0)
        self.assertTrue(ctrl5.yaw_locked)
        self.assertAlmostEqual(ctrl5._grasp_yaw_offset_deg, before_yaw5, delta=1e-9)

        # 7) 锁定绿块后即使重复消费同一时间戳帧，也不得再返回锁定前缓存的 green 对象。
        cam6 = GeminiRenderer(cfg)
        vision6 = runner._StackVision(cfg, self.kin, cam6, machine5, clock=clock.monotonic)
        cam6.render(self.green, blue_noisy, stamp=clock.now, noise=False)
        vision6.latest = runner._StackFrame(None, clock.now, self.green, blue_noisy, None, q_pre, None, q_pre)
        cached = vision6.observe(clock.now, q_pre)
        self.assertIsNotNone(cached)
        self.assertIsNone(cached.green)

    def test_221348_m22_initial_hold_preserves_preload_and_transit_recovery_respects_hard_floor(self):
        """复现 2026-12-23 22:13:48 M2.2 转运起升死锁：验证初始 HOLD 保预紧、起升快速建前馈与硬底线恢复。"""
        cfg = load_config()
        kin = self.kin
        bounds = kin.bounds
        clock = self._clock(start=10.0)

        # 1) hold_settled_or_current_pose 在 M2.1 抬升（upward_preload_headroom=True）带 -3.87° F2 预紧时
        #    必须原样保留 Goal_Position 与 _last_settled_goal，不写入下垂实测位；回读不符时回退 hold_current_pose。
        actual_lift_end = np.array([-43.12, 17.01, -25.10, 89.20, -87.87])
        sent_lift_end = np.array([-43.12, 13.14, -26.50, 89.20, -87.87])  # F2 向上预紧 -3.87° (>3.5°, <=5.0°)
        bus = EncoderBus(actual_lift_end, gripper_tick=1818)
        bus.goal.update({
            name: int(round(val / bus.degrees_per_tick + 2050))
            for name, val in zip(JOINTS, sent_lift_end, strict=True)
        })
        bus.goal["gripper"] = cfg["gripper_ticks"]["close_goal_tick"]
        arm = bus.arm(cfg, kin)
        neg_tol = np.full(5, cfg["motion"]["gravity_feedforward_limit_deg"], dtype=float)
        neg_tol[1:3] = servo_module.PLUNGE_PRELOAD_TOL_DEG
        pos_tol = np.full(5, cfg["motion"]["gravity_feedforward_limit_deg"], dtype=float)
        arm._last_settled_goal = (sent_lift_end.copy(), actual_lift_end.copy())
        arm._last_settled_tol_deg = servo_module.PLUNGE_PRELOAD_TOL_DEG
        arm._last_settled_preload_bounds = (neg_tol, pos_tol)

        with patch.object(servo_module, "time", clock):
            preserved = arm.hold_settled_or_current_pose(bounds, preserve_gripper_goal=True)
        self.assertTrue(preserved)
        self.assertEqual(bus.writes, [])  # 零 Goal_Position 覆写
        self.assertIsNotNone(arm._last_settled_goal)

        # 回读 Goal_Position 失配时必须安全回退 hold_current_pose 并写实测五轴、不动夹爪。
        bus.goal["shoulder_lift"] += 20
        with patch.object(servo_module, "time", clock):
            preserved_bad = arm.hold_settled_or_current_pose(bounds, preserve_gripper_goal=True)
        self.assertFalse(preserved_bad)
        self.assertTrue(any(reg == "Goal_Position" for reg, _ in bus.writes))
        self.assertFalse(any("gripper" in vals for reg, vals in bus.writes if reg == "Goal_Position"))
        self.assertIsNone(arm._last_settled_goal)

        # 任一臂轴失力矩（Torque_Enable=0）时即使 Goal_Position 仍匹配，也必须立刻抛出 RuntimeError，禁止继续转运。
        bus_off = EncoderBus(actual_lift_end, gripper_tick=1818)
        bus_off.goal.update({
            name: int(round(val / bus_off.degrees_per_tick + 2050))
            for name, val in zip(JOINTS, sent_lift_end, strict=True)
        })
        bus_off.goal["gripper"] = cfg["gripper_ticks"]["close_goal_tick"]
        orig_read_off = bus_off.read
        bus_off.read = lambda reg, motor, *, normalize: (
            0 if reg == "Torque_Enable" and motor == "shoulder_lift"
            else orig_read_off(reg, motor, normalize=normalize)
        )
        arm_off = bus_off.arm(cfg, kin)
        arm_off._last_settled_goal = (sent_lift_end.copy(), actual_lift_end.copy())
        arm_off._last_settled_tol_deg = servo_module.PLUNGE_PRELOAD_TOL_DEG
        arm_off._last_settled_preload_bounds = (neg_tol.copy(), pos_tol.copy())
        with (patch.object(servo_module, "time", clock),
              self.assertRaisesRegex(RuntimeError, "disabled torque on shoulder_lift")):
            arm_off.hold_settled_or_current_pose(bounds, preserve_gripper_goal=True)

        # 2) M2.2 首段纯起升（carried_transit=True, blend_preload=True, upward_preload_headroom=True）：
        #    (a) 续接 -3.87° F2 预紧时首步保持预紧不掉力矩；
        #    (b) 无初始预紧（独立 M2.2 或取消后恢复）时前几步即线性前置建立向上前馈，不拖慢 S 曲线。
        q_start = np.array([-43.12, 17.01, -25.10, 88.50, -87.87])
        tcp_start = kin.forward_tcp(q_start)[:3, 3]
        q_lift = kin.topdown_ik(tcp_start + np.array([0., 0., 28.]), 20., None, bounds=bounds, seed=q_start)
        ctrl = StackedPBVSController(cfg, kin)
        carried = ctrl.blue_pose(q_start)
        start_low = ctrl.lowest_bottom_z(q_start, carried)
        lift_floor = start_low - 3.0
        physical_floor = max(float(kin.clearance_z_mm), 39.65 + 0.5)
        action_lift = StateAction(
            ActionType.SMOOTH_MOVE, q_lift, carried=carried, floor_z_mm=lift_floor,
            path_floors_mm=(lift_floor,), reason="Carried cube transit",
        )
        guard_lift = runner._carried_guard(
            kin, bounds, action_lift, lift_floor,
            soft_recovery_margin_mm=3.0, hard_floor_z_mm=physical_floor,
        )

        # (a) 继承预紧起升：首步指令保持 F2 上行预紧
        bus_a = EncoderBus(q_start, gripper_tick=1818)
        sent_a = np.array([-43.12, 13.14, -26.50, 88.50, -87.87])
        bus_a.goal.update({
            name: int(round(val / bus_a.degrees_per_tick + 2050))
            for name, val in zip(JOINTS, sent_a, strict=True)
        })
        bus_a.goal["gripper"] = cfg["gripper_ticks"]["close_goal_tick"]
        arm_a = bus_a.arm(cfg, kin)
        arm_a._last_settled_goal = (sent_a.copy(), q_start.copy())
        arm_a._last_settled_tol_deg = servo_module.PLUNGE_PRELOAD_TOL_DEG
        arm_a._last_settled_preload_bounds = (neg_tol.copy(), pos_tol.copy())
        events_a = []
        arm_a._motion_logger = events_a.append
        with patch.object(servo_module, "time", clock):
            arm_a.move_smooth_to(
                q_lift, None, bounds, fine=True, label="M2.2 Carried cube transit", z_dir="auto",
                carried_transit=True, blend_preload=True, upward_preload_headroom=True,
                step_guard=guard_lift, preserve_gripper_goal=True,
            )
        moves_a = [e for e in events_a if e["event"] == "smooth_moving"]
        self.assertGreater(len(moves_a), 5)
        self.assertLessEqual(moves_a[0]["sent"][1], q_start[1] - 3.3)
        self.assertEqual(events_a[-1]["event"], "smooth_done")

        # (b) 无预紧冷启动起升：前 5 步快速线性建立向上前馈（F2 领先目标至少 1.0°）
        bus_b = EncoderBus(q_start, gripper_tick=1818)
        bus_b.goal["gripper"] = cfg["gripper_ticks"]["close_goal_tick"]
        arm_b = bus_b.arm(cfg, kin)
        events_b = []
        arm_b._motion_logger = events_b.append
        with patch.object(servo_module, "time", clock):
            arm_b.move_smooth_to(
                q_lift, None, bounds, fine=True, label="M2.2 Carried cube transit", z_dir="auto",
                carried_transit=True, blend_preload=True, upward_preload_headroom=True,
                step_guard=guard_lift, preserve_gripper_goal=True,
            )
        moves_b = [e for e in events_b if e["event"] == "smooth_moving"]
        self.assertGreater(len(moves_b), 6)
        self.assertLess(moves_b[4]["sent"][1] - moves_b[4]["intended"][1], -1.0)
        self.assertEqual(events_b[-1]["event"], "smooth_done")

        # 3) _carried_guard 复现 221348 现场下沉微越界：高于硬物理底线时放行上行恢复、拒绝继续下压；
        #    一旦低于硬物理底线（physical_floor），即使向上移动也必须严格拒绝。
        q_sagged = np.array([-43.12, 18.07, -25.32, 89.63, -87.87])
        sagged_low = ctrl.lowest_bottom_z(q_sagged, carried)
        soft_floor = sagged_low + 0.09  # 精确复现 221348 压软底线 -0.09 mm
        guard_221348 = runner._carried_guard(
            kin, bounds, action_lift, soft_floor,
            soft_recovery_margin_mm=3.0, hard_floor_z_mm=physical_floor,
        )
        q_up = q_sagged.copy()
        q_up[1] -= 0.4  # 向上回抬
        q_down = q_sagged.copy()
        q_down[1] += 0.4  # 继续下压
        guard_221348(q_sagged, q_up)  # 允许向上恢复
        with self.assertRaisesRegex(ValueError, "bottom corner"):
            guard_221348(q_sagged, q_down)  # 严禁继续下压

        # 若实测已触破硬物理底线（设为高于 sagged_low），即使向上回抬也严禁放行。
        guard_hard_breach = runner._carried_guard(
            kin, bounds, action_lift, soft_floor,
            soft_recovery_margin_mm=3.0, hard_floor_z_mm=sagged_low + 0.05,
        )
        with self.assertRaisesRegex(ValueError, "bottom corner"):
            guard_hard_breach(q_sagged, q_up)

        # 对抗反例：即使 soft_floor < hard_floor 且 min_a >= soft_floor（处于软底线上方但硬底线下方），
        # 无论下降、静止还是上升均不得绕过 hard_floor_z_mm。
        guard_soft_below_hard = runner._carried_guard(
            kin, bounds, action_lift, sagged_low - 1.5,
            soft_recovery_margin_mm=3.0, hard_floor_z_mm=sagged_low + 1.6,
        )
        for cand_q in (q_down, q_sagged, q_up):
            with self.assertRaisesRegex(ValueError, "bottom corner"):
                guard_soft_below_hard(q_sagged, cand_q)

        # 对抗反例：5-tick 极短非零段（span≈0.44° < 0.5°）两端均高于硬底线，但中点弓形微破硬底线，
        # check_carried_cube_clearance 与 _carried_guard 必须覆盖精确中点并拒绝。
        q_mid_a = (np.array([1547, 2240, 1873, 3067, 1038], dtype=float) - 2050.0) * EncoderBus.degrees_per_tick
        q_mid_b = (np.array([1547, 2240, 1873, 3072, 1038], dtype=float) - 2050.0) * EncoderBus.degrees_per_tick
        carried_mid = ctrl.blue_pose(q_mid_a)
        corners_mid = kin.carried_bottom_corners_mm(carried_mid.offset_tool_mm, carried_mid.rotation_tool_cube)
        z_a = float(np.min(corners_mid @ kin.forward_tcp(q_mid_a, kin.tcp_offset_mm)[2, :3] + kin.forward_tcp(q_mid_a, kin.tcp_offset_mm)[2, 3]))
        z_b = float(np.min(corners_mid @ kin.forward_tcp(q_mid_b, kin.tcp_offset_mm)[2, :3] + kin.forward_tcp(q_mid_b, kin.tcp_offset_mm)[2, 3]))
        q_mid_c = 0.5 * (q_mid_a + q_mid_b)
        z_mid = float(np.min(corners_mid @ kin.forward_tcp(q_mid_c, kin.tcp_offset_mm)[2, :3] + kin.forward_tcp(q_mid_c, kin.tcp_offset_mm)[2, 3]))
        if z_mid < min(z_a, z_b) - 1e-6:
            hard_mid = 0.5 * (z_mid + min(z_a, z_b))
            act_mid = StateAction(ActionType.SMOOTH_MOVE, q_mid_b, carried=carried_mid,
                                  floor_z_mm=hard_mid, path_floors_mm=(hard_mid,), reason="Midpoint probe")
            # 回抬和柔顺放置沿用旧采样，转运的硬底线仍需核查精确中点。
            runner._carried_guard(kin, bounds, act_mid)(q_mid_a, q_mid_b)
            for sf in (hard_mid - 1.0, hard_mid, hard_mid + 0.1):
                g_mid = runner._carried_guard(kin, bounds, act_mid, sf,
                                              soft_recovery_margin_mm=3.0, hard_floor_z_mm=hard_mid)
                with self.assertRaisesRegex(ValueError, "bottom corner"):
                    g_mid(q_mid_a, q_mid_b)
            with self.assertRaisesRegex(ValueError, "bottom corner"):
                kin.check_carried_cube_clearance(
                    q_mid_a, q_mid_b, carried_mid.offset_tool_mm, hard_mid,
                    bounds=bounds, max_step_deg=float(np.max(abs(q_mid_b - q_mid_a))),
                    cube_rotation_tool=carried_mid.rotation_tool_cube,
                )


if __name__ == "__main__":
    unittest.main()
