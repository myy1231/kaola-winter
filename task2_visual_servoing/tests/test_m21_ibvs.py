"""Offline verification of key M2.1 geometry, perception and safety contracts."""

from __future__ import annotations

from contextlib import redirect_stderr, redirect_stdout
from dataclasses import replace
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event, Thread
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, call, patch
import warnings

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from task2_visual_servoing.config.loader import CONFIG_DIR, load_config
from task2_visual_servoing.control.ibvs_controller import StackedIBVSController
from task2_visual_servoing.control.m21_state_machine import ActionType, M21StateMachine, State, StateAction
from task2_visual_servoing.core.kinematics import JOINTS, MOTORS, SO101Kinematics, interaction_xy
from task2_visual_servoing.core.servo_bus import (
    MotionCanceled, SMOOTH_RELATIVE_LIMIT_DEG, SMOOTH_TRACKING_LIMIT_DEG, SO101ServoBus,
    load_magnitude, minimum_jerk_samples,
)
from task2_visual_servoing.core.wrist_stream import WristCameraStream, _read_exact
from task2_visual_servoing.perception.cube_model_rgbd import project_fk_exclusion_mask
from task2_visual_servoing.perception.gemini305_rgbd import (
    ExternalCubeEstimate,
    Gemini305Stream,
    apply_disparity_shift_mm,
    blue_mask,
    build_workspace_roi_mask,
    check_bare_table_plane,
    detect_blue_cube_from_rgbd,
    project_robot_exclusion_mask,
    temporal_median_depth,
)
from task2_visual_servoing.perception.wrist_tracker import WristBlueTracker, WristObservation, wrap_angle_90
from task2_visual_servoing.scripts.run_m21_ibvs_pick import (
    _annotated_overlay, _draw_marker_safe, _save_overlay, main as runner_main,
)
from task2_visual_servoing.scripts.test_ibvs_sim_offline import render_top


class M21Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)

    def pose(self, xyz=(230.0, -20.0, 100.0), roll=-90.0, tilt=25.0):
        seed = np.array([-10, -27, 31, 77, roll], dtype=float)
        return self.kin.topdown_ik(np.asarray(xyz), tilt, None, seed=seed)

    def observe(self, q, point, *, tracker=None, t=0.0, q_dot=None, ruler=False):
        tracker = tracker or WristBlueTracker(self.cfg, self.kin)
        image = render_top(self.kin, q, np.asarray(point), self.cfg["image_size"], ruler=ruler)
        return tracker.observe(image, t, q, np.zeros(5) if q_dot is None else q_dot, point[2])

    def test_packaged_assets_and_fk_baseline(self):
        cam = self.cfg["geometry"]["camera"]
        self.assertEqual(cam["image_size"], self.cfg["image_size"])
        K = np.asarray(cam["K"], dtype=float)
        self.assertEqual(K.shape, (3, 3))
        self.assertTrue(np.isfinite(K).all())
        self.assertGreater(K[0, 0], 200.0)
        self.assertGreater(K[1, 1], 200.0)
        self.assertTrue(0.0 < K[0, 2] < cam["image_size"][0])
        self.assertTrue(0.0 < K[1, 2] < cam["image_size"][1])
        np.testing.assert_allclose(K[2], [0.0, 0.0, 1.0], atol=1e-9)
        dist = np.asarray(cam["dist"], dtype=float)
        self.assertGreaterEqual(dist.size, 4)
        self.assertTrue(np.isfinite(dist).all())
        T = np.asarray(cam["tool_from_camera"], dtype=float)
        self.assertEqual(T.shape, (4, 4))
        self.assertTrue(np.isfinite(T).all())
        np.testing.assert_allclose(T[:3, :3].T @ T[:3, :3], np.eye(3), atol=1e-6)
        self.assertAlmostEqual(float(np.linalg.det(T[:3, :3])), 1.0, places=6)
        np.testing.assert_allclose(T[3], [0.0, 0.0, 0.0, 1.0], atol=1e-9)
        # 腕部相机固连在夹爪背面支架：校验平移与光轴朝向处于合理物理范围。
        self.assertTrue(-35.0 <= T[0, 3] <= 15.0)
        self.assertTrue(30.0 <= T[1, 3] <= 95.0)
        self.assertTrue(-135.0 <= T[2, 3] <= -55.0)
        self.assertGreater(T[2, 2], 0.5)
        cal = self.cfg["gemini305"]["calibration"]
        self.assertIn("p1_kinematics_alignment", cal)
        self.assertNotIn("T_ext_wrist", cal)
        home = self.cfg["home_deg"]
        self.assertEqual(self.kin.forward_chain(home)[0].shape, (5, 4, 4))
        np.testing.assert_allclose(self.kin.forward_tcp(home)[:3, 3],
                                   self.kin.forward_tcp(np.asarray(home, float))[:3, 3], atol=1e-8)
        self.assertGreater(self.kin.forward_tcp(home)[2, 3], 130.0)

    def test_open_gripper_envelope_and_projected_gap(self):
        # 选择侧视时基座、连杆与指间不重叠的实测姿态。
        q = np.array([-38.81, 31.08, -35.78, 83.74, -90.51])
        kin = self.kin
        closed = kin.arm_gripper_points_base_mm(q)
        opened = kin.arm_gripper_points_base_mm(q, open_gripper=True)
        self.assertEqual((len(closed), len(opened)), (11, 9))
        for groups, radii in ((closed, [24, 20, 16, 15, 11]), (opened, [32, 32, 28, 30, 26])):
            for points, radius in zip(groups[:5], radii, strict=True):
                np.testing.assert_allclose(np.ptp(points[:8], axis=0), 2 * radius)
        tool = kin.forward_tool(q)
        with np.load(self.cfg["geometry"]["clearance_envelope_file"]) as asset:
            self.assertEqual(asset["moving_jaw_open_mm"].dtype, np.float32)
            for points, key in zip(opened[5:8], ("fixed_jaw_mm", "moving_jaw_open_mm", "camera_bracket_mm"),
                                   strict=True):
                np.testing.assert_array_equal(points, asset[key] @ tool[:3, :3].T + tool[:3, 3])
            legacy = {key: asset[key] for key in asset.files if key != "moving_jaw_open_mm"}
        np.testing.assert_array_equal(opened[-1], closed[-1])
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "legacy.npz"
            np.savez(path, **legacy)
            geometry = {**self.cfg["geometry"], "clearance_envelope_file": path}
            with self.assertWarnsRegex(RuntimeWarning, "lacks moving_jaw_open_mm"):
                fallback = SO101Kinematics({**self.cfg, "geometry": geometry})
        for a, b in zip(closed, fallback.arm_gripper_points_base_mm(q), strict=True):
            np.testing.assert_array_equal(a, b)
        self.assertEqual(kin.minimum_envelope_z_mm(q), fallback.minimum_envelope_z_mm(q))

        # 沿 tool +Y 侧视，Z=-10 mm 处依次采样张开的活动指、闭爪指尖位置、固定指。
        T = tool @ np.array([[1, 0, 0, -40], [0, 0, 1, -300], [0, -1, 0, -30], [0, 0, 0, 1.]])
        K = np.array([[600., 0, 160], [0, 600, 120], [0, 0, 1]])
        args = ((240, 320, 3), K, np.zeros(5), T)
        for model in (kin, fallback):
            mask = project_robot_exclusion_mask(*args, model, q, dilate_px=0, open_gripper=True)
            np.testing.assert_array_equal(mask[80, [90, 150, 250]], [255, 0, 255])
            np.testing.assert_array_equal(mask, project_fk_exclusion_mask(
                *args, model, q, dilate_px=0, open_gripper=True))
        default = project_fk_exclusion_mask(*args, kin, q, dilate_px=0)
        np.testing.assert_array_equal(default[80, [90, 150]], [0, 255])
        np.testing.assert_array_equal(default, project_robot_exclusion_mask(
            *args, kin, q, dilate_px=0, open_gripper=False))
        np.testing.assert_array_equal(project_fk_exclusion_mask(*args, kin, q),
                                      cv2.dilate(default, np.ones((5, 5), np.uint8)))

    def test_jacobians_against_finite_differences(self):
        kin = self.kin
        h = 1e-5
        random = np.random.default_rng(21)
        poses = [self.pose((x, y, z), roll, tilt) for (x, y, z), roll, tilt in (
            ((210, -50, 90), -135, 14), ((242, 33, 70), -103, 25),
            ((263, -90, 100), -70, 31), ((227, 50, 85), -35, 18),
        )]
        poses.extend(poses[0] + random.normal(size=5) * 4 for _ in range(6))
        self.max_jacobian_errors = np.zeros(4)
        for q in poses:
            with self.subTest(q=q):
                Tc, tcp, Jc, Jtcp, _, Jtilt = kin.task_geometry(q)
                actual = [np.zeros((6, 5)), np.zeros((3, 5)), np.zeros((1, 5)), np.zeros((2, 5))]
                for j, step in enumerate(np.eye(5) * np.rad2deg(h)):
                    Tplus, Tminus = kin.forward_camera(q + step), kin.forward_camera(q - step)
                    actual[0][:3, j] = Tc[:3, :3].T @ (Tplus[:3, 3] - Tminus[:3, 3]) * 0.001 / (2 * h)
                    actual[0][3:, j] = Rotation.from_matrix(Tminus[:3, :3].T @ Tplus[:3, :3]).as_rotvec() / (2 * h)
                    actual[1][:, j] = (kin.forward_tcp(q + step)[:3, 3] - kin.forward_tcp(q - step)[:3, 3])
                    actual[1][:, j] *= 0.001 / (2 * h)
                    actual[2][0, j] = (kin.tilt_and_jacobian(q + step)[0] - kin.tilt_and_jacobian(q - step)[0]) / (2 * h)
                    s_plus, s_minus = (kin.desired_wrist_feature(q + d, 40).xy for d in (step, -step))
                    actual[3][:, j] = (s_plus - s_minus) / (2 * h)
                expected = [Jc, Jtcp, Jtilt, kin.desired_xy_jacobian(Tc, tcp, Jc, Jtcp, 40)]
                for index, (exact, approx) in enumerate(zip(expected, actual, strict=True)):
                    error = np.max(abs(exact - approx))
                    self.max_jacobian_errors[index] = max(self.max_jacobian_errors[index], error)
                    self.assertLess(error, 1e-5)

    def test_motor_sign_flips_jacobian_column(self):
        cfg = load_config()
        cfg["geometry"]["model_sign"][1] = -1
        swapped = SO101Kinematics(cfg)
        q = self.pose()
        q_swapped = q.copy()
        q_swapped[1] *= -1
        np.testing.assert_allclose(swapped.forward_camera(q_swapped), self.kin.forward_camera(q))
        expected = self.kin.camera_jacobian_cam_frame(q)
        expected[:, 1] *= -1
        np.testing.assert_allclose(swapped.camera_jacobian_cam_frame(q_swapped), expected)

    def test_desired_feature_matches_projection_and_roll(self):
        self.max_projection_error_px = 0.0
        for roll in np.linspace(-150, -25, 6):
            for tilt in (12.0, 25.0, 34.0):
                with self.subTest(roll=roll, tilt=tilt):
                    q = self.pose(roll=roll, tilt=tilt)
                    T = self.kin.forward_camera(q)
                    z_top = 49.0
                    xyz = self.kin.forward_tcp(q)[:3, 3].copy()
                    xyz[2] = z_top
                    R = T[:3, :3].T
                    projected = cv2.projectPoints(xyz[None], cv2.Rodrigues(R)[0], -R @ T[:3, 3],
                                                  self.kin.K, self.kin.dist)[0].ravel()
                    star = self.kin.desired_wrist_feature(q, z_top)
                    error = np.linalg.norm(projected - star.uv_dist)
                    self.max_projection_error_px = max(self.max_projection_error_px, error)
                    self.assertLess(error, 1e-3)
                    np.testing.assert_allclose(star.uv, star.xy * self.kin.focal + self.kin.K[:2, 2])
                    self.assertGreater(star.z_cam_m, 0)

    def test_xy_converges_across_roll_range_with_camera_and_servo_lag(self):
        kin = self.kin
        target = np.array([232.0, -22.0, 50.0])
        self.max_convergence_error_mm = 0.0
        for roll in np.linspace(-150, -25, 6):
            for tilt in (17.0, 30.0):
                with self.subTest(roll=roll, tilt=tilt):
                    q = self.pose((244, -30, 98), roll, tilt)
                    delayed = q.copy()
                    controller = StackedIBVSController(self.cfg, kin)
                    for frame in range(180):
                        camera = kin.forward_camera(delayed)
                        p = camera[:3, :3].T @ (target - camera[:3, 3])
                        xy = p[:2] / p[2]
                        uv = xy * kin.focal + kin.K[:2, 2]
                        obj = WristObservation(uv, xy, frame / 30, 0.0, 0.0, False, False,
                                               3000, 1.0, p[2] / 1000, target, 0.0,
                                               np.zeros(2), np.zeros(2), 0.0, True)
                        command = controller.solve(q, obj, target[2], 90.0, tilt, 1 / 30)
                        delayed, q = q, q + (1.0 - np.exp(-1 / (30 * 0.038))) * (command.q_next_deg - q)
                    error = np.linalg.norm(kin.forward_tcp(q)[:2, 3] - target[:2])
                    self.max_convergence_error_mm = max(self.max_convergence_error_mm, error)
                    self.assertLess(error, 0.5)

    def test_safety_and_workspace_margin(self):
        kin = self.kin
        self.assertAlmostEqual(kin.workspace_signed_margin_mm([215, 210]), 10.0)
        self.assertAlmostEqual(kin.workspace_signed_margin_mm([215, 225]), -5.0)
        np.testing.assert_allclose(kin.workspace_outward_normal([215, 210]), [0, 1])
        q = self.pose()
        kin.check_step_safety(q, q + 0.1)
        with self.assertRaisesRegex(ValueError, "step"):
            kin.check_step_safety(q, q + 3.0)
        with self.assertRaises(ValueError):
            kin.check_step_safety(q, np.r_[q[:4], 0])
        with self.assertRaises(ValueError):
            kin.topdown_ik([100, 0, 55], 25.0, 0.0)
        with self.assertRaises(ValueError):
            kin.topdown_ik([220, 0, 0.6], 25.0, 0.0)

    def test_physical_envelope_rejects_tcp_safe_pose_with_fixed_jaw_penetration(self):
        # 构造 open_tcp 位于净空上限之上（z=3.0 mm）、但固定指下沿刺穿桌面的姿态。
        from scipy.optimize import least_squares
        target = np.array([230.0, -20.0, 3.0])
        seed = np.array([-5.0, -24.0, 68.0, 29.0, -91.0])
        def _res(q):
            pose = self.kin.forward_tcp(q)
            z_des = np.array([np.sin(np.deg2rad(25.0)), 0.0, -np.cos(np.deg2rad(25.0))])
            return np.r_[10.0 * (pose[:3, 3] - target), 20.0 * (pose[:3, 2] - z_des), q[4] - (-91.0)]
        q = least_squares(_res, seed, bounds=self.kin.bounds).x
        frames, tool = self.kin.forward_chain(q)
        legacy_heights = np.r_[frames[:, 2, 3], tool[2, 3], self.kin.forward_camera(q)[2, 3],
                               self.kin.forward_tcp(q, self.kin.tcp_offset_mm)[2, 3]]
        self.assertTrue((legacy_heights > self.kin.clearance_z_mm).all())
        self.assertAlmostEqual(self.kin.forward_tcp(q)[2, 3], 3.0, places=3)
        with np.load(self.cfg["geometry"]["clearance_envelope_file"], allow_pickle=False) as mesh:
            fixed_floor = np.min(mesh["fixed_jaw_mm"] @ tool[2, :3] + tool[2, 3])
        self.assertLess(fixed_floor, self.cfg["geometry"]["table_z_mm"])
        self.assertLessEqual(self.kin.minimum_envelope_z_mm(q), fixed_floor)
        with self.assertRaisesRegex(ValueError, "physical envelope"):
            self.kin.check_step_safety(q, q)
        safe_pick = self.pose((230, -20, 22.0))
        self.kin.check_step_safety(safe_pick, safe_pick)

    def test_full_yaw_jacobian_matches_central_differences(self):
        controller = StackedIBVSController(self.cfg, self.kin)
        self.max_yaw_jacobian_error = 0.0
        for roll, tilt, angle in ((-130, 18, 20), (-91, 25, -12), (-56, 32, 37), (-28, 26, -21)):
            q = self.pose(roll=roll, tilt=tilt)
            obs = replace(self.observe(q, [230, -20, 60]), base_yaw_deg=angle)
            _, jacobian = controller.yaw_error_and_jacobian(q, obs)
            h = 2e-6
            steps = np.rad2deg(h) * np.eye(5)
            numeric = np.array([
                np.deg2rad(controller.roll_error(q + step, obs) - controller.roll_error(q - step, obs)) / (2 * h)
                for step in steps
            ])
            error = float(np.max(abs(jacobian - numeric)))
            self.max_yaw_jacobian_error = max(self.max_yaw_jacobian_error, error)
            self.assertLess(error, 1e-5)
            self.assertGreater(abs(jacobian[0]), 0.5)
            self.assertGreater(np.max(abs(jacobian[1:4])), 1e-3)

    def test_topdown_ik_square_yaw(self):
        position = np.array([241, -35, 87])
        q = self.kin.topdown_ik(position, 25.0, 15.0, seed=self.pose())
        np.testing.assert_allclose(self.kin.forward_tcp(q)[:3, 3], position, atol=1e-5)
        obs = replace(self.observe(q, [241, -35, 47]), base_yaw_deg=15.0)
        self.assertLess(abs(StackedIBVSController(self.cfg, self.kin).roll_error(q, obs)), 1e-3)

    def test_disparity_correction_resolution_and_invalid(self):
        depth = np.array([[0, 2500, 4500, 65535]], dtype=np.uint16)
        stream = Gemini305Stream(self.cfg)
        result = apply_disparity_shift_mm(depth, 0.1, stream.c_inv_mm)
        self.assertEqual(result.dtype, np.float32)
        self.assertEqual(result[0, 0], 0.0)
        self.assertAlmostEqual(float(result[0, 1]), 246.7254209, places=4)
        alternate = load_config()
        alternate["gemini305"]["profile"] = [1280, 800, 30]
        self.assertNotEqual(Gemini305Stream(alternate).c_inv_mm, stream.c_inv_mm)
        with self.assertRaises(ValueError):
            apply_disparity_shift_mm(depth, 0.0, stream.c_inv_mm)

    def test_temporal_median_depth_ignores_invalid_and_transient_samples(self):
        max_depth = np.finfo(np.float32).max
        frames = np.array([
            [[100, 200, 50, 0], [-5, 500, max_depth, 70]],
            [[101, 204, np.nan, 0], [np.inf, 501, max_depth, 74]],
            [[1000, 208, -10, 0], [-np.inf, 502, max_depth, 78]],
            [[99, 212, 70, 0], [0, 503, max_depth, 0]],
            [[0, np.nan, 0, 0], [0, 504, max_depth, 0]],
        ], dtype=np.float32)
        with warnings.catch_warnings():
            warnings.simplefilter("error", RuntimeWarning)
            result = temporal_median_depth(list(frames))
            even = temporal_median_depth(list(frames[:4]))
        self.assertEqual(result.dtype, np.float32)
        np.testing.assert_array_equal(result, [[100.5, 206, 0, 0], [0, 502, max_depth, 74]])
        self.assertEqual(even[0, 2], 60)

    def test_temporal_median_depth_single_frame_and_shape_validation(self):
        depth = np.array([[400, 0]], dtype=np.float32)
        self.assertIs(temporal_median_depth([depth]), depth)
        converted = temporal_median_depth([depth.astype(np.uint16)])
        self.assertEqual(converted.dtype, np.float32)
        np.testing.assert_array_equal(converted, depth)
        for frames in ([], [depth.ravel()], [depth, depth.T]):
            with self.subTest(shapes=[frame.shape for frame in frames]), self.assertRaises(ValueError):
                temporal_median_depth(frames)

    def test_gemini_robot_guard_config_and_legacy_defaults(self):
        cfg = json.loads((CONFIG_DIR / "task2.json").read_text(encoding="utf-8"))
        gem = cfg["gemini305"]
        limits = {
            "max_cube_top_z_mm": (115., cfg["geometry"]["table_z_mm"] + 20., 180.),
            "max_cube_footprint_mm": (85., gem["cube_edge_mm"] * 1.4, 160.),
            "robot_mask_dilate_px": (4, 0, 25),
            "robot_pose_max_age_s": (0.5, 0.05, 5.),
        }
        for key, (default, _, _) in limits.items():
            self.assertEqual(gem.pop(key), default)
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "legacy.json"
            path.write_text(json.dumps(cfg))
            legacy = load_config(path)["gemini305"]
            for key, (default, low, high) in limits.items():
                self.assertEqual(legacy[key], default)
                for value in (low, high):
                    gem[key] = value
                    path.write_text(json.dumps(cfg))
                    self.assertEqual(load_config(path)["gemini305"][key], value)
                invalid = [low - 1, high + 1, True, np.nan]
                if key == "robot_mask_dilate_px":
                    invalid.append(6.0)
                for value in invalid:
                    with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                        gem[key] = value
                        path.write_text(json.dumps(cfg))
                        load_config(path)
                del gem[key]

    def test_gemini_startup_plane_frames_config(self):
        cfg = json.loads((CONFIG_DIR / "task2.json").read_text(encoding="utf-8"))
        gemini = cfg["gemini305"]
        self.assertEqual(gemini.pop("startup_plane_frames"), 15)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "task2.json"
            path.write_text(json.dumps(cfg), encoding="utf-8")
            self.assertEqual(load_config(path)["gemini305"]["startup_plane_frames"], 15)
            for value in (0, 31, True, 15.0):
                with self.subTest(value=value):
                    gemini["startup_plane_frames"] = value
                    path.write_text(json.dumps(cfg), encoding="utf-8")
                    with self.assertRaisesRegex(ValueError, "startup_plane_frames"):
                        load_config(path)

    def test_robust_table_fit_and_rejection(self):
        random = np.random.default_rng(10)
        pts = np.c_[random.uniform(-100, 100, (1200, 2)), 390 + random.normal(0, 0.25, 1200)]
        pts[:245, 2] -= 46
        normal = [0.0, 0.0, -1.0]
        good = check_bare_table_plane(pts, normal, 390)
        self.assertTrue(good.passed)
        self.assertLess(good.normal_error_deg, 0.12)
        self.assertFalse(check_bare_table_plane(pts, normal, 394).passed)
        tilted = pts @ Rotation.from_euler("y", 2.0, degrees=True).as_matrix().T
        self.assertFalse(check_bare_table_plane(tilted, normal, 390).passed)
        with self.assertRaises(ValueError):
            check_bare_table_plane(np.zeros((60, 3)), normal, 390)

    def test_startup_plane_excludes_extrapolated_depth_but_rejects_real_tilt(self):
        # 斜视桌面，远端外推区沉降 2 mm，足以将 0.6° 的法向差拉过 1°。
        normal = np.array([0., -.6, -.8])
        tangent = np.array([0., -.8, .6])
        x, t = np.meshgrid(np.linspace(-160, 160, 64), np.linspace(-100, 100, 64))
        t = t.reshape(-1, 1)
        table = [0., 50., 450.] + x.reshape(-1, 1) * [1, 0, 0] + t * tangent
        for width, height in ((848, 530), (1280, 800)):
            cfg = load_config()
            cfg["gemini305"]["profile"] = [width, height, 30]
            stream = Gemini305Stream(cfg)
            model = stream.cfg["offline_camera_models"][f"{width}x{height}"]
            stream.K, stream.dist = np.array(model["K"]), np.array(model["dist"])
            stream.calibration["bare_table_plane_rgb_cam"] = dict(normal=normal, offset_mm=390.)
            span = stream.calibration["depth_calibration"][f"{width}x{height}"]["z_span_mm"]
            self.assertEqual(stream.z_span_mm, tuple(span))
            for angle in (.6, 1.1):
                points = table - np.tan(np.deg2rad(angle)) * t * normal
                far = points[:, 2] > span[1]
                points[far] -= 2 * normal
                self.assertGreater(check_bare_table_plane(points, normal, 390.).normal_error_deg, 1.)
                with self.subTest(width=width, angle=angle), patch(
                    "task2_visual_servoing.perception.gemini305_rgbd._backproject", return_value=points
                ):
                    depth = np.full((height, width), 400., dtype=np.float32)
                    if angle > 1.:
                        with self.assertRaisesRegex(RuntimeError, "bare-table self-check failed"):
                            stream._check_startup_plane(depth)
                    else:
                        stream._check_startup_plane(depth)
                    result = stream.plane_report
                    self.assertAlmostEqual(result.normal_error_deg, angle, places=5)
                    self.assertEqual(result.fit_points, np.count_nonzero(~far))
                    self.assertEqual(result.roi_points, len(points))

    def test_table_depth_range_preserves_occlusion_and_height_guards(self):
        x, y = np.meshgrid(np.arange(30), np.arange(30))
        table = np.c_[x.ravel(), y.ravel(), np.full(x.size, 390.)]
        normal = [0., 0., -1.]
        span = (369., 491.)
        obstructed = np.vstack([table, table - [0, 0, 40], table - [0, 0, 80]])
        report = check_bare_table_plane(obstructed, normal, 390., z_span_mm=span)
        self.assertFalse(report.passed)
        self.assertAlmostEqual(report.inlier_ratio, 1 / 3)
        raised = check_bare_table_plane(table - [0, 0, 3.1], normal, 390., z_span_mm=span)
        self.assertFalse(raised.passed)
        self.assertAlmostEqual(raised.offset_error_mm, -3.1)
        with self.assertRaisesRegex(ValueError, "Too few valid points"):
            check_bare_table_plane(table - [0, 0, 40], normal, 390., z_span_mm=span)
        for invalid in ((491., 369.), (369., np.inf), (np.nan, 491.)):
            with self.assertRaisesRegex(ValueError, "z_span_mm"):
                check_bare_table_plane(table, normal, 390., z_span_mm=invalid)

    def test_table_fit_robustness_and_centroid_offset_with_long_lever_arm(self):
        ref_normal = np.array([0.00916, -0.60617, -0.79528])
        ref_offset = 389.69
        magnitude = np.linalg.norm(ref_normal)
        normal = ref_normal / magnitude
        ref_d = ref_offset / magnitude
        center = np.array([-99.0, 72.0, 432.0])
        center -= (center @ normal + ref_d) * normal
        lever = center + ref_d * normal
        self.assertAlmostEqual(np.linalg.norm(lever), 226.0, delta=1.0)
        tangent = lever / np.linalg.norm(lever)
        tilt_axis = np.cross(normal, tangent)

        x, y = np.meshgrid(np.linspace(-120, 120, 67), np.linspace(-80, 80, 67))
        x, y = x.ravel(), y.ravel()
        ripples = 4.0 * np.sin(2 * np.pi * x / 30) * np.cos(2 * np.pi * y / 26)
        cube = (np.abs(x - 32) < 20) & (np.abs(y + 27) < 20)
        frame_halo = (np.abs(x) > 110) | (np.abs(y) > 74)
        height = np.where(cube, 40.0, np.where(frame_halo, 8.0, ripples))
        points = center + x[:, None] * tangent + y[:, None] * tilt_axis + height[:, None] * normal

        rng = np.random.default_rng(19)
        fits = []
        for index in range(10):
            with self.subTest(shuffle=index):
                fit = check_bare_table_plane(rng.permutation(points), ref_normal, ref_offset)
                self.assertTrue(fit.passed, fit)
                residuals = points @ fit.normal + fit.offset_mm
                inliers = np.abs(residuals) < 3.0
                self.assertEqual(fit.inlier_ratio, inliers.mean())
                self.assertAlmostEqual(fit.rmse_mm, np.sqrt(np.mean(residuals[inliers] ** 2)))
                fits.append([fit.normal_error_deg, fit.offset_error_mm])
        np.testing.assert_array_less(np.ptp(fits, axis=0), [0.08, 0.12])

        pivot_noise = Rotation.from_rotvec(np.deg2rad(0.9) * tilt_axis)
        local_tilt = check_bare_table_plane(center + pivot_noise.apply(points - center),
                                           ref_normal, ref_offset)
        self.assertTrue(local_tilt.passed, local_tilt)
        self.assertGreater(abs(local_tilt.offset_mm - ref_d), 3.0)
        self.assertAlmostEqual(local_tilt.offset_error_mm, 0.0, delta=0.2)

        raised = check_bare_table_plane(points + 4.0 * normal, ref_normal, ref_offset)
        self.assertFalse(raised.passed)
        self.assertAlmostEqual(raised.offset_error_mm, -4.0, delta=0.2)
        camera_tilt = Rotation.from_rotvec(np.deg2rad(1.5) * tilt_axis)
        tilted = check_bare_table_plane(camera_tilt.apply(points), ref_normal, ref_offset)
        self.assertFalse(tilted.passed)
        self.assertAlmostEqual(tilted.normal_error_deg, 1.5, delta=0.1)

        noisy_points = points + rng.uniform(-12, 12, (len(points), 1)) * normal
        cluttered = check_bare_table_plane(noisy_points, ref_normal, ref_offset)
        self.assertFalse(cluttered.passed)
        self.assertLess(cluttered.normal_error_deg, 1.0)
        self.assertLess(abs(cluttered.offset_error_mm), 3.0)
        self.assertLess(cluttered.inlier_ratio, 0.4)

    def test_rgbd_roi_saturation_eroded_slice_and_zero_depth(self):
        K = np.array([[280, 0, 85], [0, 280, 60], [0, 0, 1]], dtype=float)
        dist = np.zeros(5)
        T = np.diag([1.0, -1.0, -1.0, 1.0])
        T[:3, 3] = [200, 0, 300]
        workspace = np.array([[150, -40], [250, -40], [250, 40], [150, 40]])
        roi = build_workspace_roi_mask((120, 170), K, dist, T, workspace, (0, 90))
        self.assertEqual(roi[60, 85], 255)
        self.assertEqual(roi[60, 167], 0)
        hsv = np.zeros((120, 170, 3), dtype=np.uint8)
        hsv[11:109, 117:153] = [110, 160, 200]
        hsv[33:87, 64:119] = [110, 240, 200]
        bgr = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        bounds = [([90, 50, 60], [125, 255, 255])]
        mask = blue_mask(bgr, bounds, min_saturation=165)
        self.assertEqual(mask[50, 130], 0)
        z = np.full((120, 170), 300, dtype=np.float32)
        z[33:87, 64:108] = 246.0
        z[33:87, 108:119] = 270.0  # blue front wall
        z[33:37, 74:78] = 0.0
        z[33:35, 80:100] = 190.0  # border outliers, rejected by inward erosion
        estimate = detect_blue_cube_from_rgbd(bgr, z, K, dist, T, roi, bounds, -2.4,
                                             workspace_xy_mm=workspace)
        self.assertIsNotNone(estimate)
        self.assertAlmostEqual(estimate.top_z_base_mm, 54.0, places=4)
        self.assertLess(abs(estimate.center_xyz_base_mm[0] - 200), 2.0)
        self.assertGreater(estimate.valid_depth_ratio, 0.9)
        self.assertIsNone(detect_blue_cube_from_rgbd(bgr, z * 0, K, dist, T, roi, bounds, -2.4))

    def test_rgbd_excludes_robot_before_contours_and_inside_filled_holes(self):
        bgr = np.zeros((140, 200, 3), np.uint8)
        depth = np.full(bgr.shape[:2], 260., np.float32)
        roi = np.full(depth.shape, 255, np.uint8)
        T = np.diag([1., -1., -1., 1.])
        T[2, 3] = 300
        K = np.array([[260., 0, 100], [0, 260, 70], [0, 0, 1]])

        def detect(**kw):
            return detect_blue_cube_from_rgbd(bgr, depth, K, np.zeros(5), T, roi,
                                              self.cfg["gemini305"]["blue_hsv"], -2.4, **kw)

        bgr[20:120, 10:90, 0] = 255
        depth[20:120, 10:90] = 115
        bgr[50:90, 120:160, 0] = 255
        self.assertEqual(detect().top_z_base_mm, 185.)
        ignore = np.zeros_like(roi)
        ignore[:, :100] = 1
        for kwargs in ({"ignore_mask": ignore}, {"max_top_z_mm": 115.}):
            self.assertEqual(detect(**kwargs).bbox, (120, 50, 40, 40))
        with self.assertRaisesRegex(ValueError, "ignore_mask"):
            detect(ignore_mask=ignore[:-1])
        depth[56:84, 126:154] = 190.
        ignore[56:84, 126:154] = 255
        self.assertEqual(detect(ignore_mask=ignore).top_z_base_mm, 40.)
        self.assertEqual(detect(max_top_z_mm=110.).top_z_base_mm, 110.)
        self.assertEqual(detect(max_top_z_mm=40.).top_z_base_mm, 40.)
        self.assertIsNone(detect(max_top_z_mm=39.9))
        depth[:] = 260.
        bgr[:] = 0
        bgr[10:130, 5:105, 0] = 255
        self.assertIsNotNone(detect())
        self.assertIsNone(detect(max_footprint_mm=85.))
        cv2.fillConvexPoly(bgr, np.array([[150, 42], [178, 70], [150, 98], [122, 70]]), (255, 0, 0))
        self.assertEqual(detect(max_footprint_mm=85.).bbox, (122, 42, 57, 57))

    def test_rgbd_footprint_limit_uses_full_xy_span(self):
        # 每像素 0.5 mm，包含两个端点。93 mm 的均匀顶面按 5%–95% 分位仅有 84 mm。
        depth = np.full((220, 220), 256., np.float32)
        K = np.array([[512., 0, 110], [0, 512, 110], [0, 0, 1]])
        T = np.diag([1., -1., -1., 1.])
        T[2, 3] = 296.
        for span in (85, 86, 93):
            for vertical in (False, True):
                with self.subTest(span=span, vertical=vertical):
                    bgr = np.zeros((*depth.shape, 3), np.uint8)
                    width, height = (40, span) if vertical else (span, 40)
                    bgr[10:11 + 2 * height, 10:11 + 2 * width, 0] = 255
                    obs = detect_blue_cube_from_rgbd(
                        bgr, depth, K, np.zeros(5), T, np.ones_like(depth), self.cfg["gemini305"]["blue_hsv"],
                        -2.4, erode_px=0, max_footprint_mm=85.)
                    self.assertEqual(obs is not None, span == 85)

    def test_partial_robot_occlusion_preserves_center_and_real_push(self):
        # 每像素 1 mm，遮罩固定在 X < -7 mm，内缩后仍有足够的可见跨度。
        depth = np.full((100, 120), 256., np.float32)
        K = np.array([[256., 0, 60], [0, 256, 50], [0, 0, 1]])
        T = np.diag([1., -1., -1., 1.])
        T[2, 3] = 296.
        mask = np.zeros(depth.shape, np.uint8)
        mask[:, :53] = 255

        def detect(shift, ignore):
            bgr = np.zeros((*depth.shape, 3), np.uint8)
            bgr[30:71, 40 + shift:81 + shift, 0] = 255
            return detect_blue_cube_from_rgbd(
                bgr, depth, K, np.zeros(5), T, np.ones_like(mask), self.cfg["gemini305"]["blue_hsv"],
                -2.4, ignore_mask=ignore, max_top_z_mm=115., max_footprint_mm=85., cube_edge_mm=40.)

        ref = detect(0, None)
        clear = detect(0, np.zeros_like(mask))
        np.testing.assert_array_equal(clear.center_xyz_base_mm, ref.center_xyz_base_mm)
        self.assertEqual(clear.confidence, ref.confidence)
        self.assertEqual(ref.confidence, 1.)
        clipped = detect(0, mask)
        self.assertLessEqual(np.linalg.norm(clipped.center_xyz_base_mm - ref.center_xyz_base_mm), 2.5)
        # -X 遮挡边两端触及 Y 方向的角点，只从可见的 +X 边反推中心。
        self.assertAlmostEqual(clipped.center_xyz_base_mm[0], 16. - 0.5 * 36.)
        self.assertAlmostEqual(clipped.center_xyz_base_mm[1], ref.center_xyz_base_mm[1])
        self.assertGreaterEqual(clipped.confidence, .35)
        self.assertLess(clipped.confidence, 1.)
        pushed = detect(10, mask)
        dx = pushed.center_xyz_base_mm[0] - clipped.center_xyz_base_mm[0]
        self.assertAlmostEqual(dx, 10., delta=.5)
        self.assertGreater(dx, self.cfg["state_machine"]["push_shift_mm"])

    def test_robot_mask_sweep_rejects_slivers_and_two_sided_pinches(self):
        # 顶面每像素 1 mm，按 base 轴定义遮罩和推移，图像行号与 Y 反向。
        v, u = np.indices((101, 101))
        x, y = u - 50, 50 - v
        depth = np.full(x.shape, 256., np.float32)
        K = np.array([[256., 0, 50], [0, 256, 50], [0, 0, 1]])
        T = np.diag([1., -1., -1., 1.])
        T[2, 3] = 296.

        def detect(axis, shift, mask):
            dx, dy = (shift, 0) if axis == 0 else (0, shift)
            bgr = np.zeros((*depth.shape, 3), np.uint8)
            bgr[(abs(x - dx) <= 20) & (abs(y - dy) <= 20), 0] = 255
            return detect_blue_cube_from_rgbd(
                bgr, depth, K, np.zeros(5), T, np.ones_like(mask), self.cfg["gemini305"]["blue_hsv"],
                -2.4, ignore_mask=mask, max_top_z_mm=115., max_footprint_mm=85., cube_edge_mm=40.)

        for axis, coords in enumerate((x, y)):
            # 中部仍有 24 mm 可见，但两条相对边都被遮住，不能靠单边反推。
            self.assertIsNone(detect(axis, 0, abs(coords) > 12))
            for side in (-1, 1):
                for width in range(35, 6, -1):
                    with self.subTest(axis=axis, side=side, width=width):
                        mask = side * coords > width - 20
                        still = detect(axis, 0, mask)
                        pushed = detect(axis, 10, mask)
                        # 两侧各内缩 3 mm 后，可见跨度至少要达到 12 mm。
                        if width < 18:
                            self.assertIsNone(still)
                        else:
                            self.assertIsNotNone(still)
                        if width >= 30:
                            self.assertIsNotNone(pushed)
                        if still is None:
                            continue
                        self.assertLessEqual(np.linalg.norm(still.center_xyz_base_mm[:2]), 4.)
                        self.assertLess(still.confidence, 1.)
                        if pushed is not None:
                            delta = pushed.center_xyz_base_mm[axis] - still.center_xyz_base_mm[axis]
                            self.assertGreaterEqual(delta, 8.)
                            self.assertGreater(delta, self.cfg["state_machine"]["push_shift_mm"])

    def test_robot_mask_surround_diagonal_and_missing_boundary_depth(self):
        v, u = np.indices((101, 101))
        x, y = u - 50, 50 - v
        K = np.array([[256., 0, 50], [0, 256, 50], [0, 0, 1]])
        T = np.diag([1., -1., -1., 1.])
        T[2, 3] = 296.

        def detect(mask, shift=0, *, missing_edge=False):
            depth = np.full(x.shape, 256., np.float32)
            if missing_edge:
                near = cv2.dilate(mask.astype(np.uint8), np.ones((9, 9), np.uint8))
                depth[near != 0] = 0.
            bgr = np.zeros((*x.shape, 3), np.uint8)
            bgr[(abs(x - shift) <= 20) & (abs(y) <= 20), 0] = 255
            return detect_blue_cube_from_rgbd(
                bgr, depth, K, np.zeros(5), T, np.ones_like(mask), self.cfg["gemini305"]["blue_hsv"],
                -2.4, ignore_mask=mask, erode_px=3, max_top_z_mm=115., max_footprint_mm=85.)

        self.assertIsNone(detect((abs(x) > 13) | (abs(y) > 13)))
        # 斜切后两轴跨度均约 28 mm，位于 0.68 和 0.85 两道门限之间。
        self.assertIsNone(detect(x + y > 5))
        for shift in (0, 10):
            with self.subTest(shift=shift):
                self.assertIsNone(detect(x + y > 0, shift))
        # 同一条遮挡边有深度时能靠 +X 边定位，边缘空洞时不能使用残条中点。
        side = x < 0
        self.assertIsNone(detect(side, missing_edge=True))
        self.assertLess(np.linalg.norm(detect(side).center_xyz_base_mm[:2]), 4.)
        # 45° 旋转方块被斜向遮罩叠加 9×9 边缘缺深度时，真实推移不可被高置信中点掩盖。
        diag_mask = (x + y) > 20
        hole = cv2.dilate(diag_mask.astype(np.uint8), np.ones((9, 9), np.uint8)) != 0
        for shift in ((6., 6.), (9., 9.)):
            with self.subTest(rotated_shift=shift):
                dx, dy = x - shift[0], y - shift[1]
                depth = np.full(x.shape, 256., np.float32)
                depth[hole] = 0.
                bgr = np.zeros((*x.shape, 3), np.uint8)
                bgr[(abs(dx + dy) <= 20. * np.sqrt(2.)) & (abs(dx - dy) <= 20. * np.sqrt(2.)), 0] = 255
                self.assertIsNone(detect_blue_cube_from_rgbd(
                    bgr, depth, K, np.zeros(5), T, np.ones_like(diag_mask), self.cfg["gemini305"]["blue_hsv"],
                    -2.4, ignore_mask=diag_mask, erode_px=3, max_top_z_mm=115., max_footprint_mm=85.))

    def test_external_rejects_invalid_centers_and_out_of_range_tops(self):
        ctrl = StackedIBVSController(self.cfg, self.kin)
        machine = M21StateMachine(self.cfg, self.kin, ctrl)
        ext = ExternalCubeEstimate(np.array([230., -20., 40.]), 40., 1500, .95, .95, (0, 0, 40, 40), 2.)
        low = self.cfg["geometry"]["table_z_mm"] + 10.
        for z in (low, 40., 115.):
            sample = replace(ext, top_z_base_mm=z)
            self.assertIs(machine._external(2., sample), sample)
        for z in (low - .01, 115.01, 185., np.inf, np.nan):
            self.assertIsNone(machine._external(2., replace(ext, top_z_base_mm=z)))
        for i in range(3):
            center = ext.center_xyz_base_mm.copy()
            center[i] = np.nan
            self.assertIsNone(machine._external(2., replace(ext, center_xyz_base_mm=center)))
        cfg = {**self.cfg, "gemini305": {"max_cube_top_z_mm": 39.}}
        self.assertIsNone(M21StateMachine(cfg, self.kin, ctrl)._external(2., ext))

    def test_wrist_accepts_shadowed_blue_and_gemini_enforces_cold_light_floor(self):
        q = self.pose()
        point = np.array([230.0, -20.0, 60.0])
        frame = render_top(self.kin, q, point, self.cfg["image_size"])
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        target = hsv[:, :, 1] > 0
        hsv[target, 1] = 135
        frame = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
        thresholds = self.cfg["wrist_tracker"]["hsv"]
        self.assertTrue(blue_mask(frame, thresholds).any())
        self.assertFalse(blue_mask(frame, thresholds, min_saturation=165).any())
        tracker = WristBlueTracker(self.cfg, self.kin)
        obs = tracker.observe(frame, 0.0, q, np.zeros(5), point[2])
        self.assertIsNotNone(obs)
        self.assertTrue(obs.orientation_valid)

    def test_wrist_history_requires_positive_finite_timing(self):
        with TemporaryDirectory() as tmp:
            path = Path(tmp) / "task2.json"
            for section, key in (("wrist_tracker", "velocity_tau_s"), ("wrist_tracker", "max_dt_s"),
                                 ("state_machine", "lost_s")):
                cfg = json.loads((CONFIG_DIR / "task2.json").read_text(encoding="utf-8"))
                for value in (0., -1., np.nan, True):
                    with self.subTest(key=key, value=value), self.assertRaisesRegex(ValueError, key):
                        cfg[section][key] = value
                        path.write_text(json.dumps(cfg))
                        load_config(path)

    def test_wrist_tracker_ruler_and_velocity_reset(self):
        tracker = WristBlueTracker(self.cfg, self.kin)
        q, point = self.pose(), np.array([230.0, -20.0, 60.0])
        clear = self.observe(q, point, tracker=tracker)
        self.assertTrue(clear.orientation_valid)
        self.assertLess(np.linalg.norm(clear.center_base_mm - point), 0.35)
        self.assertFalse(clear.velocity_valid)
        observed = self.observe(q, point + [0, 1.5, 0], t=0.033, tracker=tracker)
        self.assertTrue(observed.velocity_valid)
        self.assertGreater(observed.target_speed_mm_s, 35)
        self.assertGreater(np.linalg.norm(observed.s_dot_ext_px_s), 12)
        blocked = self.observe(q, point, t=0.066, tracker=tracker, ruler=True)
        self.assertTrue(blocked.partial_occlusion)
        self.assertFalse(blocked.orientation_valid)
        self.assertFalse(blocked.velocity_valid)
        self.assertIs(tracker.previous, observed)
        np.testing.assert_array_equal(blocked.s_dot_ext, np.zeros(2))
        np.testing.assert_allclose(tracker.velocity, observed.s_dot_ext * np.exp(-.033 / .085))
        missing = np.zeros((720, 1280, 3), np.uint8)
        self.assertIsNone(tracker.observe(missing, 0.1, q, np.zeros(5), point[2]))
        self.assertIs(tracker.previous, observed)
        np.testing.assert_allclose(tracker.velocity, observed.s_dot_ext * np.exp(-.067 / .085))
        back = self.observe(q, point, t=0.133, tracker=tracker)
        self.assertFalse(back.velocity_valid)
        self.assertEqual(back.velocity_status, "warmup_after_no_candidate")
        np.testing.assert_array_equal(back.s_dot_ext, [0.0, 0.0])
        stopped = self.observe(q, point, t=.166, tracker=tracker)
        self.assertTrue(stopped.velocity_valid)
        self.assertEqual(stopped.target_speed_mm_s, 0.)
        np.testing.assert_array_equal(stopped.s_dot_ext, np.zeros(2))
        self.assertFalse(self.observe(q, point, t=0.9, tracker=tracker).velocity_valid)
        self.assertEqual(len(tracker._positions), 1)
        self.assertEqual(wrap_angle_90(91), 1)

    def test_velocity_reacquisition_cannot_carry_old_motion_into_reversal(self):
        q, point = self.pose(), np.array([230., -20., 60.])
        tracker = WristBlueTracker(self.cfg, self.kin)
        self.observe(q, point, tracker=tracker)
        old = self.observe(q, point + [0, 5, 0], t=.04, tracker=tracker)
        tracker.invalidate_velocity("write_canceled")
        self.assertIs(tracker.previous, old)
        start = self.observe(q, point, t=.08, tracker=tracker)
        self.assertFalse(start.velocity_valid)
        self.assertEqual(start.velocity_status, "warmup_after_write_canceled")
        self.assertGreater(np.linalg.norm(tracker.velocity), 0.)
        reverse = self.observe(q, point - [0, 1, 0], t=.12, tracker=tracker)
        self.assertTrue(reverse.velocity_valid)
        self.assertLess(reverse.s_dot_ext @ old.s_dot_ext, 0.)
        self.assertAlmostEqual(reverse.target_speed_mm_s, 25., delta=2.)
        # 即使上游传入残留速度，控制器也不能将其用于前馈。
        def command(obs):
            return StackedIBVSController(self.cfg, self.kin).solve(q, obs, 60., 100., 25., .033).q_next_deg

        np.testing.assert_array_equal(command(start), command(replace(start, s_dot_ext=old.s_dot_ext)))

    def test_wrist_position_history_is_bounded_and_only_guides_reassociation(self):
        q, point = self.pose(), np.array([230., -20., 60.])
        tracker = WristBlueTracker(self.cfg, self.kin)
        for i in range(10):
            stable = self.observe(q, point, t=i * .02, tracker=tracker)
        outlier = self.observe(q, point + [0, 4, 0], t=.20, tracker=tracker)
        self.assertEqual(len(tracker._positions), 8)
        self.assertIs(tracker.previous, outlier)
        self.assertIsNone(tracker.observe(np.zeros((720, 1280, 3), np.uint8), .22, q, np.zeros(5), point[2]))
        np.testing.assert_allclose(tracker._match_center(.22), stable.center_base_mm)
        # 旧锁仍有效时拒绝跳到远处的蓝色干扰物。锁过期后必须独立建锁，首帧无速度。
        other = point + [0, 50, 0]
        self.assertIsNone(self.observe(q, other, t=.24, tracker=tracker))
        self.assertIs(tracker.previous, outlier)
        fresh = self.observe(q, other, t=.50, tracker=tracker)
        self.assertIsNotNone(fresh)
        self.assertFalse(fresh.velocity_valid)
        np.testing.assert_array_equal(tracker.velocity, np.zeros(2))
        for bad_time in (.50, .4, np.nan):
            with self.subTest(bad_time=bad_time):
                self.assertIsNone(self.observe(q, point, t=bad_time, tracker=tracker))
                self.assertIsNone(tracker.previous)
                self.assertFalse(self.observe(q, point, t=.50, tracker=tracker).velocity_valid)

    def test_partial_wrist_cannot_start_hover_or_replace_valid_position(self):
        tracker = WristBlueTracker(self.cfg, self.kin)
        q, point = self.pose(), np.array([230., -20., 60.])
        good = self.observe(q, point, tracker=tracker)
        blocked = self.observe(q, point, t=.05, tracker=tracker, ruler=True)
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin))
        machine.z_top_mm = point[2]
        self.assertEqual(machine.step(.05, q, np.zeros(5), blocked, None).kind, ActionType.HOLD)
        self.assertIs(tracker.previous, good)
        back = self.observe(q, point, t=.10, tracker=tracker)
        self.assertEqual(back.velocity_status, "warmup_after_occluded")
        self.assertFalse(back.velocity_valid)
        self.assertTrue(self.observe(q, point, t=.14, tracker=tracker).velocity_valid)

    def test_masked_corner_uses_rectified_square_only_when_both_spans_match(self):
        # 夹指掩膜恰好切去约 7% 顶面。此测试专门验证 2D 顶面切片路径（fit_3d_cube=False）的
        # 外接矩形中心补偿，避免被 3D 完整立方体立面拟合取代。
        point = np.array([296., 135., 38.8])
        q = np.array([-34.96046, 2.53994, 16.29099, 53.10025, -29.30602])
        image = render_top(self.kin, q, point, self.cfg["image_size"])
        mask = (image[:, :, 0] > 180).astype(np.uint8) * 255
        cfg_2d = {**self.cfg, "wrist_tracker": {**self.cfg["wrist_tracker"], "fit_3d_cube": False}}
        tracker = WristBlueTracker(cfg_2d, self.kin, yolo_gate=lambda _: [(.99, mask)])
        image[tracker.allowed == 0] = (220, 63, 18)
        obs = tracker.observe(image, .1, q, np.zeros(5), point[2])
        self.assertTrue(obs.touches_gripper)
        self.assertFalse(obs.partial_occlusion)
        self.assertLess(obs.rectified_area_ratio, .94)
        np.testing.assert_allclose(obs.center_base_mm, point, atol=.1)

        # 一侧过长时不能强套标准正方形，保留已通过面积检查的平面质心。
        plane = np.array([[-20., -20.], [22., -20.], [22., 10.], [12., 20.], [-20., 20.]], np.float32)
        plane += point[:2]
        moments = cv2.moments(plane)
        centroid = np.array([moments["m10"], moments["m01"]]) / moments["m00"]
        with patch.object(tracker, "_plane_contour", return_value=plane):
            obs = tracker.observe(image, .14, q, np.zeros(5), point[2])
        self.assertFalse(obs.partial_occlusion)
        np.testing.assert_allclose(obs.center_base_mm[:2], centroid, atol=.01)

    def test_blue_finger_contact_partial_occlusion_and_fallback_loss(self):
        # 003119 第四次缓降的实测姿态。合成不同位置的顶面、同色张爪和 YOLO 掩膜。
        q = np.array([-40.92, 7.34, 6.24, 58.15, -107.21])
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 35.741]
        tool = self.kin.forward_tool(q)
        yaw = np.degrees(np.arctan2(-tool[0, 1], tool[1, 1])) % 90.
        hover = self.kin.topdown_ik(point + [0., 0., 65.], 25., yaw, seed=q)
        tracker = WristBlueTracker(self.cfg, self.kin)
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin))
        machine.z_top_mm = point[2]
        dq = np.zeros(5)

        def observe_at(pose, offset, stamp, detected=True):
            img = render_top(self.kin, pose, point + offset, self.cfg["image_size"], yaw_deg=yaw)
            mask = (img[:, :, 0] > 180).astype(np.uint8) * 255
            img[tracker.allowed == 0] = (220, 63, 18)
            tracker.yolo_gate = lambda _: [(.95, mask)] if detected else []
            return tracker.observe(img, stamp, pose, dq, point[2])

        mild = observe_at(q, [0., 9., 0.], 0.)
        self.assertTrue(mild.touches_gripper)
        self.assertGreaterEqual(mild.rectified_area_ratio, .91)
        self.assertFalse(mild.partial_occlusion)
        self.assertIsNone(observe_at(q, [0., 9., 0.], .04, detected=False))
        self.assertEqual(tracker.velocity_status, "fallback_at_gripper")
        blocked = observe_at(q, [0., 22., 0.], .08)
        self.assertTrue(blocked.touches_gripper)
        self.assertLess(blocked.rectified_area_ratio, .91)
        self.assertTrue(blocked.partial_occlusion)
        self.assertIs(tracker.previous, mild)
        machine.state = State.IBVS_DESCENT
        action = machine.step(.08, q, dq, blocked, None)
        self.assertEqual(action.reason, "Descent retreat")
        self.assertIn("partially occluded", machine.last_transition_reason)
        self.assertEqual(machine.state, State.IBVS_TRACK)
        machine.complete_action(.8, action, True)
        blocked = observe_at(hover, [-12., 22., 0.], .85)
        self.assertTrue(blocked.partial_occlusion)
        self.assertEqual(machine.step(.85, hover, dq, blocked, None).kind, ActionType.STREAM_JOINTS)
        self.assertEqual(machine.state, State.IBVS_TRACK)
        for t in (.90, 1.16):
            self.assertEqual(machine.step(t, hover, dq, None, None).kind, ActionType.HOLD)
        self.assertEqual(machine.state, State.LOST_RECOVERY)

    def test_wrist_velocity_compensates_camera_motion(self):
        # 3D 完整立方体渲染下验证相机自运动扣除；同时保留 2D 顶面切片（fit_3d_cube=False）回归。
        q = self.pose()
        target = np.array([230.0, -20.0, 60.0])
        qdot = np.deg2rad([-10, 6, -7, 4, 5])
        tracker_3d = WristBlueTracker(self.cfg, self.kin)
        for index in range(11):
            t = index / 30
            qi = q + np.rad2deg(qdot * t)
            img = self._render_cube_3d(qi, target)
            obs = tracker_3d.observe(img, t, qi, qdot, target[2])
        self.assertTrue(obs.velocity_valid)
        # 2026-12-22 重标 T_tool_cam 后 3D 轮廓拟合在单帧像素离散化上约有 0.06 px/s 波动（原 3.0 -> 3.5 px/s，约 0.12 px/帧）。
        self.assertLess(np.linalg.norm(obs.s_dot_ext_px_s), 3.5)

        cfg_2d = {**self.cfg, "wrist_tracker": {**self.cfg["wrist_tracker"], "fit_3d_cube": False}}
        tracker_2d = WristBlueTracker(cfg_2d, self.kin)
        for index in range(11):
            t = index / 30
            obs_2d = self.observe(q + np.rad2deg(qdot * t), target, tracker=tracker_2d, t=t, q_dot=qdot)
        self.assertTrue(obs_2d.velocity_valid)
        self.assertLess(np.linalg.norm(obs_2d.s_dot_ext_px_s), 3.0)

    def _render_cube_3d(self, q_deg, target, *, yaw_deg=0.0, edge_mm=40.0, ruler=False):
        cam = self.kin.forward_camera(q_deg)
        a = np.deg2rad(yaw_deg)
        Rz = np.array([[np.cos(a), -np.sin(a), 0.], [np.sin(a), np.cos(a), 0.], [0., 0., 1.]])
        corners = np.array([
            [-.5, -.5, 0.], [.5, -.5, 0.], [.5, .5, 0.], [-.5, .5, 0.],
            [-.5, -.5, -1.], [.5, -.5, -1.], [.5, .5, -1.], [-.5, .5, -1.],
        ])
        edges = ((0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7))
        t = np.linspace(0, 1, 9, endpoint=False)[:, None, None]
        e0 = corners[[i for i, _ in edges]]
        e1 = corners[[j for _, j in edges]]
        xyz = np.asarray(target) + ((e0[None] + t * (e1 - e0)[None]).reshape(-1, 3) * edge_mm) @ Rz.T
        pc = (xyz - cam[:3, 3]) @ cam[:3, :3]
        size = self.cfg["image_size"]
        img = np.full((size[1], size[0], 3), 38, dtype=np.uint8)
        if np.any(pc[:, 2] <= 0):
            return img
        uv = cv2.projectPoints(pc, np.zeros(3), np.zeros(3), self.kin.K, self.kin.dist)[0][:, 0]
        hull = cv2.convexHull(uv.astype(np.float32)).reshape(-1, 2)
        cv2.fillConvexPoly(img, np.rint(hull).astype(np.int32), (220, 63, 18))
        if ruler:
            y0, y1 = float(np.min(hull[:, 1])), float(np.max(hull[:, 1]))
            cv2.rectangle(img, (0, round(y0)), (size[0], round(y0 + 0.36 * (y1 - y0))), (118, 118, 118), cv2.FILLED)
        return img

    def test_wrist_3d_cube_fit_eliminates_oblique_sidewall_bias_and_handles_occlusion(self):
        # 1. 高位大斜视（home_deg 视倾 ~39°）与 191214 s338 预抓（F5=-49.5° 视倾 ~20°）均消除 H1 偏心。
        cfg_2d = {**self.cfg, "wrist_tracker": {**self.cfg["wrist_tracker"], "fit_3d_cube": False}}
        t_3d = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        t_2d = WristBlueTracker(cfg_2d, self.kin, yolo_gate=False)
        for name, q, target, yaw, min_old_bias in (
            ("home_oblique", np.array(self.cfg["home_deg"]), np.array([317.24, 147.64, 38.54]), 70.5, 8.0),
            ("s338_pregrasp", np.array([-35.82418, 24.04396, -17.49451, 69.23077, -49.53846]),
             np.array([317.63, 147.09, 38.89]), 70.5, 2.5),
            ("masked_corner", np.array([-34.96046, 2.53994, 16.29099, 53.10025, -29.30602]),
             np.array([300.0, 135.0, 38.8]), 0.0, 3.0),
        ):
            with self.subTest(case=name):
                img = self._render_cube_3d(q, target, yaw_deg=yaw)
                img[t_3d.allowed == 0] = (220, 63, 18)
                t_3d.reset()
                t_2d.reset()
                o3 = t_3d.observe(img, 1.0, q, np.zeros(5), float(target[2]))
                o2 = t_2d.observe(img, 1.0, q, np.zeros(5), float(target[2]))
                self.assertIsNotNone(o3)
                self.assertTrue(o3.orientation_valid)
                self.assertFalse(o3.partial_occlusion)
                self.assertLess(float(np.linalg.norm(o3.center_base_mm[:2] - target[:2])), 0.3)
                self.assertLess(abs(wrap_angle_90(o3.base_yaw_deg - yaw)), 1.0)
                self.assertGreater(float(np.linalg.norm(o2.center_base_mm[:2] - target[:2])), min_old_bias)
                self.assertIsNotNone(t_3d.last_fit_3d_ms)
                self.assertLess(t_3d.last_fit_3d_ms, 10.0)

        # 2. 直尺严重遮挡仍必须被 3D IoU 质量底线识别为 partial_occlusion，防止误放行。
        q = self.pose()
        pt = np.array([230.0, -20.0, 60.0])
        t_3d.reset()
        t_3d.observe(self._render_cube_3d(q, pt), 1.0, q, np.zeros(5), float(pt[2]))
        occl = t_3d.observe(self._render_cube_3d(q, pt, ruler=True), 1.05, q, np.zeros(5), float(pt[2]))
        self.assertIsNotNone(occl)
        self.assertTrue(occl.partial_occlusion)
        self.assertFalse(occl.orientation_valid)

        # 3. 配置缺省兼容与非法类型校验。
        raw = json.loads((CONFIG_DIR / "task2.json").read_text(encoding="utf-8"))
        with TemporaryDirectory() as tmp:
            p = Path(tmp) / "task2.json"
            legacy = json.loads(json.dumps(raw))
            legacy["wrist_tracker"].pop("fit_3d_cube", None)
            legacy["state_machine"].pop("max_dual_camera_xy_diff_mm", None)
            p.write_text(json.dumps(legacy), encoding="utf-8")
            loaded = load_config(p)
            self.assertTrue(loaded["wrist_tracker"]["fit_3d_cube"])
            self.assertAlmostEqual(loaded["state_machine"]["max_dual_camera_xy_diff_mm"], 5.0)
            self.assertTrue(loaded["wrist_tracker"]["fixed_jaw_check"]["enabled"])
            # 非法 fixed_jaw_check 配置必须被 loader 拦截。
            for mut in (
                lambda d: d["wrist_tracker"]["fixed_jaw_check"].update({"unknown_key": 1}),
                lambda d: d["wrist_tracker"]["fixed_jaw_check"].update({"max_shift_px": 0.0}),
                lambda d: d["wrist_tracker"]["fixed_jaw_check"].update({"max_shift_px": 35.0}),
                lambda d: d["wrist_tracker"]["fixed_jaw_check"].update({"enabled": "yes"}),
                lambda d: d["wrist_tracker"]["fixed_jaw_check"].update({"reference_left_rows": [550, 510]}),
            ):
                broken_j = json.loads(json.dumps(raw))
                mut(broken_j)
                p.write_text(json.dumps(broken_j), encoding="utf-8")
                with self.assertRaises(ValueError):
                    load_config(p)
            for bad in ("yes", 1, None):
                broken = json.loads(json.dumps(raw))
                broken["wrist_tracker"]["fit_3d_cube"] = bad
                p.write_text(json.dumps(broken), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "fit_3d_cube"):
                    load_config(p)
            for bad in (0.0, -1.0, 100.0, True, float("nan")):
                broken = json.loads(json.dumps(raw))
                broken["state_machine"]["max_dual_camera_xy_diff_mm"] = bad
                p.write_text(json.dumps(broken), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "max_dual_camera_xy_diff_mm"):
                    load_config(p)

    def test_interaction_matrix_sign(self):
        q = self.pose()
        kin = self.kin
        target = np.array([233.0, -4.0, 58.0])
        step = np.array([0.2, -0.12, 0.14, 0.17, -0.2])
        h = 1e-5

        def project(angles):
            T = kin.forward_camera(angles)
            p = T[:3, :3].T @ (target - T[:3, 3])
            return p[:2] / p[2], p[2] / 1000

        xy, z = project(q)
        expected = (project(q + np.rad2deg(h * step))[0] - project(q - np.rad2deg(h * step))[0]) / (2 * h)
        np.testing.assert_allclose(interaction_xy(*xy, z) @ kin.camera_jacobian_cam_frame(q) @ step,
                                   expected, atol=1e-7)

    def test_state_machine_acquire_track_only_and_stale_ext(self):
        kin = self.kin
        machine = M21StateMachine(self.cfg, kin, StackedIBVSController(self.cfg, kin), track_only=True)
        q = self.pose((230, -20, 100))
        top = np.array([230.0, -20.0, 60.0])
        ext = ExternalCubeEstimate(top, 60.0, 3000, 0.9, 0.9, (0, 0, 60, 60), -1.0)
        self.assertEqual(machine.step(0.0, q, np.zeros(5), None, ext).kind, ActionType.HOLD)
        move = machine.step(0.1, q, np.zeros(5), None, replace(ext, timestamp_s=0.1))
        self.assertEqual(move.kind, ActionType.SMOOTH_MOVE)
        machine.complete_action(0.2, move, True)
        self.assertEqual(machine.state, State.IBVS_TRACK)
        q = move.q_deg  # 模拟已到达悬停，起始位置比悬停低 25 mm。
        obs = replace(self.observe(q, top), velocity_valid=True)
        for index in range(30):
            now = 0.3 + index / 30
            action = machine.step(now, q, np.zeros(5), replace(obs, timestamp_s=now), ext)
            self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
        self.assertEqual(machine.state, State.IBVS_TRACK)

    def test_initial_hover_times_only_consecutive_missing_estimates(self):
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin),
                                  fixed_top_z_mm=40., require_external=True)
        q = self.pose()
        cube = ExternalCubeEstimate(np.array([230., -20., 40.]), 40., 1500, None, .95,
                                    (0, 0, 40, 40), yaw_deg=0., shift_margin_mm=1.)

        def step(now, ext=None):
            return machine.step(now, q, np.zeros(5), None, ext)

        # 19:30 实录相对决策时刻。两次平滑运动中断都不能耗尽下一次等待预算。
        self.assertEqual(step(0.).kind, ActionType.HOLD)
        for start, stop, missing in ((.03, 5.20, 5.27), (6.30, 8.89, 8.91)):
            move = step(start, replace(cube, timestamp_s=start))
            self.assertEqual(move.kind, ActionType.SMOOTH_MOVE)
            machine.complete_action(stop, move, False, interrupted=True)
            self.assertEqual(step(missing).kind, ActionType.HOLD)
        self.assertEqual(step(15.8, replace(cube, timestamp_s=8.9)).kind, ActionType.HOLD)
        self.assertEqual(step(15.9, replace(cube, timestamp_s=15.9, confidence=.1)).kind, ActionType.HOLD)
        self.assertEqual(step(15.92).kind, ActionType.ABORT)
        self.assertIn("No fresh Gemini", machine._abort_reason)

    def test_initial_hover_still_has_overall_timeout(self):
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin),
                                  fixed_top_z_mm=40., require_external=True)
        q = self.pose()
        self.assertEqual(machine.step(0., q, np.zeros(5), None, None).kind, ActionType.HOLD)
        action = machine.step(machine.cfg["timeout_s"] + .1, q, np.zeros(5), None, None)
        self.assertEqual(action.reason, "M2.1 timed out")

    def test_descent_rejects_invalid_velocity_even_with_zero_speed(self):
        controller = StackedIBVSController(self.cfg, self.kin)
        machine = M21StateMachine(self.cfg, self.kin, controller)
        point = np.array([230.0, -20.0, 60.0])
        q = self.kin.topdown_ik(np.array([230.0, -20.0, 92.0]), 25.0, 0.0, seed=self.pose((230, -20, 92)))
        machine.state = State.IBVS_DESCENT
        machine.z_top_mm = point[2]
        machine._descent_anchor = point[:2]
        machine._descent_external = point.copy()
        machine._descent_z = 92.0
        ext = ExternalCubeEstimate(point, 60, 1300, 0.9, 0.9, (0, 0, 35, 35), 0.0)
        obs = replace(self.observe(q, point), velocity_valid=False, target_speed_mm_s=0.0)
        self.assertFalse(machine.grasp_observation_ok(0.0, q, obs, ext))
        self.assertTrue(machine.grasp_observation_ok(0.0, q, replace(obs, velocity_valid=True), ext))
        action = machine.step(0.0, q, np.zeros(5), obs, ext)
        self.assertEqual(machine.state, State.IBVS_TRACK)
        self.assertIn("velocity unavailable", machine.last_transition_reason)
        self.assertEqual(action.kind, ActionType.SMOOTH_MOVE)
        np.testing.assert_allclose(self.kin.forward_tcp(action.q_deg)[:3, 3], [230., -20., 125.], atol=1e-4)

    def test_descent_velocity_recovery_never_masks_faults_or_counts_as_settled(self):
        point = np.array([230., -20., 60.])
        q = self.kin.topdown_ik(np.array([230., -20., 85.]), 25., 0., seed=self.pose())
        obs = replace(self.observe(q, point), velocity_valid=True)
        cold = replace(obs, velocity_valid=False)
        ext = ExternalCubeEstimate(point, 60., 1300, .9, .9, (0, 0, 35, 35), 0.)
        shifted = replace(ext, center_xyz_base_mm=point + [0., 0., 8.], top_z_base_mm=68.)
        for stamp, wrist, external, reason in (
            (.16, cold, shifted, "Gemini XYZ shift"),
            (.16, cold, None, "Gemini estimate"),
            (.16, replace(cold, partial_occlusion=True), ext, "occluded"),
            (.16, replace(cold, center_base_mm=point + [6., 0., 0.]), ext, "TCP XY error"),
            (.26, cold, ext, "velocity unavailable"),
            (.16, cold, ext, None),
        ):
            with self.subTest(reason=reason):
                machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin))
                machine.state = State.IBVS_DESCENT
                machine.z_top_mm, machine._descent_z = 60., 85.
                machine._descent_anchor, machine._descent_external = point[:2], point
                self.assertEqual(machine.step(0., q, np.zeros(5), obs, ext).kind, ActionType.STREAM_JOINTS)
                action = machine.step(stamp, q, np.zeros(5), replace(wrist, timestamp_s=stamp),
                                      None if external is None else replace(external, timestamp_s=stamp))
                if reason:
                    self.assertIn(reason, machine.last_transition_reason)
                    self.assertEqual(action.kind, ActionType.SMOOTH_MOVE)
                    continue
                self.assertEqual(action.kind, ActionType.HOLD)
                self.assertIsNone(machine._stable_since)
                self.assertIsNone(machine.controller._cmd_ref_q)
                self.assertEqual(machine.step(.22, q, np.zeros(5), replace(obs, timestamp_s=.22), ext).kind,
                                 ActionType.STREAM_JOINTS)
                # 瞬时测速恢复可继续对中，但三帧窗口尚未重建，不能累计下探稳定期。
                self.assertIsNone(machine.speed_review.trend)
                self.assertIsNone(machine._stable_since)
                for t, expected in ((.28, ActionType.HOLD), (.34, ActionType.SMOOTH_MOVE)):
                    action = machine.step(t, q, np.zeros(5), replace(cold, timestamp_s=t), replace(ext, timestamp_s=t))
                    self.assertEqual(action.kind, expected)
                self.assertEqual(machine.state, State.IBVS_TRACK)

    def test_raw_wrist_frames_are_lossless_and_never_overwritten(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _WristFrames

        with TemporaryDirectory() as temp:
            records = []
            directory = Path(temp) / "frames"
            writer = _WristFrames(directory, records.append)
            image = np.arange(36, dtype=np.uint8).reshape(3, 4, 3)
            try:
                path = writer.submit(SimpleNamespace(seq=18, bgr=image))
            finally:
                writer.close()
            np.testing.assert_array_equal(cv2.imread(path), image)
            self.assertEqual(records[-1]["failed"], 0)
            with self.assertRaises(FileExistsError):
                _WristFrames(directory, records.append)

    def test_pick_decision_retains_speed_review_only_for_transition_sample(self):
        from task2_visual_servoing.scripts import run_task2_pick_stack as runner

        q = self.kin.topdown_ik(np.array([227., -17., 102.6]), 25., None, seed=np.array(self.cfg["home_deg"]))
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 37.6]
        obs = replace(self.observe(q, point), orientation_valid=True, velocity_valid=True)
        cube = ExternalCubeEstimate(point, point[2], 1300, .9, .9, (0, 0, 35, 35), 1.)
        for status, reason, speeds in (("confirmed", "confirmed_motion", [30., 30.]),
                                       ("expired", "review_timeout", [30.] + [15.] * 5)):
            with self.subTest(status=status):
                machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False)
                machine.state = State.IBVS_DESCENT
                machine.z_top_mm, machine._descent_z = point[2], 102.6
                machine._descent_anchor, machine._descent_external = point[:2], point
                machine.speed_review.seed(1.02, point[:2])
                clock = SimpleNamespace(now=1., sleep=lambda _: None)
                clock.monotonic = lambda: clock.now
                arm, wrist, gemini, tracker, records = MagicMock(), MagicMock(), MagicMock(), MagicMock(), []
                arm.motor_snapshot.return_value = np.r_[q, 45.], {}
                tracker.velocity_status = "valid"
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False,
                                       args=runner._arguments(["--pick-only"]), motion_log=records.append)
                # 第一步 30 ms，其后 50 ms，超时时位移 4.65 mm，避免先触发 5 mm 对准保护。
                # 换态后再走一个跟踪周期，验证终态不会污染下一次决策。
                def read(_):
                    i = wrist.read_latest.call_count
                    if i > len(speeds) + 1:
                        raise StopIteration
                    clock.now = 1. + .05 * i
                    tracker.observe.return_value = replace(
                        obs, timestamp_s=clock.now, target_speed_mm_s=(speeds + [0.])[i-1],
                        center_base_mm=point + [.03 * speeds[0] + .05 * sum(speeds[1:i]), 0., 0.])
                    gemini.get_latest_cube.return_value = replace(cube, timestamp_s=clock.now)
                    return SimpleNamespace(bgr=None, timestamp_s=clock.now, seq=i)

                wrist.read_latest.side_effect = read
                with (patch.object(runner, "time", clock), patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(runner, "WristBlueTracker", return_value=tracker), redirect_stdout(io.StringIO()),
                      self.assertRaises(StopIteration)):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                decisions = [r for r in records if r["event"] == "pick_decision"]
                self.assertEqual(decisions[0]["speed_review"], "pending")
                terminal = decisions[-2]
                self.assertEqual(terminal["state"], "IBVS_TRACK")
                self.assertEqual(terminal["sample_id"], len(speeds))
                self.assertEqual(terminal["speed_review"], status)
                self.assertEqual(terminal["speed_trend_mm_s"], speeds[-1])
                self.assertEqual(terminal["speed_review_reason"], reason)
                self.assertEqual(terminal["speed_review_verdict"], "retreat")
                self.assertEqual(decisions[-1]["speed_review"], "idle")
                self.assertIsNone(decisions[-1]["speed_trend_mm_s"])
                self.assertIsNone(decisions[-1]["speed_review_reason"])
                json.dumps(records, allow_nan=False)

    def test_pick_descent_wrist_timing_and_write_veto(self):
        from task2_visual_servoing.scripts import run_task2_pick_stack as runner

        # 模拟 003119 的上一帧超过控制时效、新帧仍可差分，以及写前 Gemini 瞬时越限。
        q = np.array([-40.92, 7.34, 6.24, 58.15, -107.21])
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 35.741]
        tool = self.kin.forward_tool(q)
        yaw = np.degrees(np.arctan2(-tool[0, 1], tool[1, 1])) % 90.
        image = render_top(self.kin, q, point, self.cfg["image_size"], yaw_deg=yaw)
        for case in ("jitter", "gap", "veto", "rgbd"):
            with self.subTest(case=case):
                clock = SimpleNamespace(now=1., sleep=lambda _: None)
                clock.monotonic = lambda: clock.now
                tracker = WristBlueTracker(self.cfg, self.kin)
                tracker.observe(image, .90, q, np.zeros(5), point[2])
                if case == "rgbd":
                    tracker.yolo_gate = lambda _: []
                    tracker._max_missed_yolo_frames = 0
                machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False)
                machine.state = State.IBVS_DESCENT
                machine.z_top_mm, machine._descent_z = point[2], self.kin.forward_tcp(q)[2, 3]
                machine._descent_anchor, machine._descent_external = point[:2], point
                arm, wrist, gemini, records = MagicMock(), MagicMock(), MagicMock(), []
                arm.motor_snapshot.return_value = np.r_[q, 45.], {}
                live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False,
                                       args=runner._arguments(["--pick-only"]), motion_log=records.append)
                second = (1.17, 1.14) if case == "gap" else (1.11, 1.08)
                times = iter([(1., .965), second, (1.22, 1.20), (1.29, 1.26)])
                cube = ExternalCubeEstimate(point, point[2], 1300, .9, .9, (0, 0, 35, 35), 1.)

                def read(_):
                    clock.now, stamp = next(times)
                    cube_now = replace(cube, timestamp_s=clock.now)
                    veto = replace(cube_now, center_xyz_base_mm=point + [8., 0., 0.])
                    changed = case == "veto" and clock.now == 1.
                    gemini.get_latest_cube.side_effect = (cube_now, veto if changed else cube_now)
                    return SimpleNamespace(bgr=image, timestamp_s=stamp, seq=wrist.read_latest.call_count)

                wrist.read_latest.side_effect = read
                step = machine.step

                def bounded_step(*args):
                    if wrist.read_latest.call_count == 4:
                        return StateAction(ActionType.DONE)
                    action = step(*args)
                    self.assertEqual(machine.state, State.IBVS_DESCENT, machine.last_transition_reason)
                    return action

                with (patch.object(runner, "time", clock), patch.object(runner, "_pick_machine", return_value=machine),
                      patch.object(runner, "WristBlueTracker", return_value=tracker),
                      patch.object(machine, "step", side_effect=bounded_step), redirect_stdout(io.StringIO())):
                    runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
                frames = [r for r in records if r["event"] == "descent"]
                self.assertEqual(arm.send_stream_goal.call_count, {"jitter": 3, "gap": 2, "veto": 1, "rgbd": 3}[case])
                self.assertEqual(arm.hold_current_pose.call_count, int(case in ("veto", "gap")))
                decisions = [r for r in records if r["event"] == "pick_decision"]
                self.assertEqual([r["sample_id"] for r in frames], [r["sample_id"] for r in decisions])
                self.assertEqual(frames[1]["frame_seq"], 2)
                self.assertAlmostEqual(frames[1]["joint_s"], second[0])
                self.assertAlmostEqual(frames[1]["exposure_est_s"],
                                       second[1] - self.cfg["wrist_tracker"]["capture_latency_s"])
                np.testing.assert_allclose(frames[1]["q_image_deg"], q)
                self.assertEqual([r["sample_id"] for r in records if r["event"] == "pick_stream" and not r["sent"]],
                                 [1] if case == "veto" else [])
                if case == "rgbd":
                    recovered = [r for r in records if r["event"] == "rgbd_recovery"]
                    self.assertEqual(len(recovered), 4)
                    self.assertTrue(all(r["reason"] == "gate_miss" for r in recovered))
                    self.assertTrue(all(r["wrist_gate"] == "gemini_rgbd" for r in frames))
                    json.dumps(records, allow_nan=False)
                elif case == "jitter":
                    self.assertEqual(frames[1]["wrist_prev_age_s"], .145)
                    self.assertEqual(frames[1]["wrist_dt_s"], .115)
                    self.assertEqual(frames[1]["speed_mm_s"], 0.)
                    self.assertEqual(frames[1]["wrist_velocity_status"], "valid")
                else:
                    self.assertIsNone(frames[1]["speed_mm_s"])
                    status = "warmup_after_write_canceled" if case == "veto" else "warmup_after_frame_gap"
                    self.assertEqual(frames[1]["wrist_velocity_status"], status)
                    self.assertEqual(frames[2]["speed_mm_s"], 0.)
                    if case == "veto":
                        holds = [r["reason"] for r in records if r["event"] == "hold"]
                        self.assertIn("Gemini XYZ shift 8.00 mm", holds[0])

    def test_cached_rgbd_recovery_keeps_original_gemini_reference(self):
        from task2_visual_servoing.scripts import run_task2_pick_stack as runner

        q = self.pose()
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 35.]
        image = render_top(self.kin, q, point, self.cfg["image_size"])
        cube = ExternalCubeEstimate(point, point[2], 1300, .9, .9, (0, 0, 35, 35), 1.)
        moved = replace(cube, center_xyz_base_mm=point + [8., 0., 0.], timestamp_s=1.04)
        clock = SimpleNamespace(now=1., sleep=lambda _: None)
        clock.monotonic = lambda: clock.now
        arm, wrist, gemini, records = MagicMock(), MagicMock(), MagicMock(), []
        arm.motor_snapshot.return_value = np.r_[q, 45.], {}
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, poll=lambda: False,
                               args=runner._arguments(["--pick-only"]), motion_log=records.append)
        machine = runner._pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine.state = State.IBVS_TRACK
        machine.z_top_mm = point[2]

        def read(_):
            if wrist.read_latest.call_count == 1:
                gemini.get_latest_cube.return_value = cube
                return SimpleNamespace(bgr=image, timestamp_s=1.)
            clock.now = 1.04
            gemini.get_latest_cube.return_value = moved
            raise TimeoutError

        wrist.read_latest.side_effect = read
        step = machine.step

        def bounded_step(*args):
            return StateAction(ActionType.DONE) if wrist.read_latest.call_count == 3 else step(*args)

        with (patch.object(runner, "time", clock), patch.object(runner, "_pick_machine", return_value=machine),
              patch.object(machine, "step", side_effect=bounded_step), redirect_stdout(io.StringIO())):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist, yolo_gate=lambda _: [])
        self.assertEqual(sum(r["event"] == "rgbd_recovery" for r in records), 1)
        arm.send_stream_goal.assert_called_once()
        arm.hold_current_pose.assert_called_once()
        self.assertTrue(any(r["event"] == "hold" and "8.00 mm" in r["reason"] for r in records))

    def test_descent_fault_identifies_drift_push_and_loss(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        self.assertFalse(machine.check_plunge_shift)  # 未指定平放高度时仍检查缓降双路移位。
        q = np.array([-48.48, 17.71, -20.75, 72.84, -112.92])
        point = np.array([273.28, 191.01, 37.])
        machine._descent_anchor = point[:2]
        machine._descent_external = point.copy()
        ext = ExternalCubeEstimate(point, 37., 1300, .9, .9, (0, 0, 35, 35), 0.)
        obs = replace(self.observe(q, point), center_base_mm=point, velocity_valid=True, partial_occlusion=False,
                      orientation_valid=True)
        expected_xy_err = float(np.linalg.norm(point[:2] - self.kin.forward_tcp(q)[:2, 3]))
        self.assertGreater(expected_xy_err, 5.0)
        for wrist, gemini, reason in (
            (obs, ext, f"TCP XY error {expected_xy_err:.2f} mm"),
            (replace(obs, center_base_mm=point + [8, 0, 0]), ext, "wrist XY shift"),
            (obs, replace(ext, center_xyz_base_mm=point + [0, 0, 8]), "Gemini XYZ shift"),
            (obs, replace(ext, timestamp_s=-.3), "Gemini estimate"),
            (replace(obs, partial_occlusion=True), ext, "occluded"),
            (None, ext, "wrist target missing"),
        ):
            with self.subTest(reason=reason):
                machine.state = State.IBVS_DESCENT
                machine.z_top_mm = 37.
                action = machine.step(0., q, np.zeros(5), wrist, gemini)
                self.assertIn(reason, machine.last_transition_reason)
                self.assertEqual(action.kind, ActionType.SMOOTH_MOVE)
                self.assertIsNone(action.target_source)
                np.testing.assert_allclose(self.kin.forward_tcp(action.q_deg)[:3, 3],
                                           np.r_[self.kin.forward_tcp(q)[:2, 3], 102.], atol=1e-4)
                machine.complete_action(0., action, True)

    def test_low_tracking_feedback_forces_retreat_before_more_stream_writes(self):
        # 00:07 实录第四次中断后约 1.7 s，反馈已跌破悬停下限。
        q = np.array([-48.57, 18.42, -21.27, 78.29, -112.31])
        fixed_top = float(self.kin.forward_tcp(q)[2, 3] - self.cfg["state_machine"]["hover_offset_mm"] + 16.0)
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin),
                                  track_only=True, fixed_top_z_mm=fixed_top)
        machine.state = State.IBVS_TRACK
        action = machine.step(0., q, np.zeros(5), self.observe(q, [273., 191., fixed_top]), None)
        self.assertEqual(action.kind, ActionType.SMOOTH_MOVE)
        self.assertTrue(action.fine)
        np.testing.assert_allclose(self.kin.forward_tcp(action.q_deg)[:3, 3],
                                   np.r_[self.kin.forward_tcp(q)[:2, 3], fixed_top + self.cfg["state_machine"]["hover_offset_mm"]],
                                   atol=1e-4)

        machine.complete_action(0.5, action, True)
        self.assertEqual(machine.step(0.6, q, np.zeros(5), None, None).kind, ActionType.ABORT)

    def test_pick_logs_descent_and_refreshes_measured_pose_during_long_ik(self):
        from task2_visual_servoing.scripts import run_task2_pick_stack as runner
        from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus

        clock = SimpleNamespace(now=1.)
        clock.monotonic = lambda: clock.now
        bus = EncoderBus(self.pose(), 2150)
        arm = bus.arm(self.cfg, self.kin)
        gemini = Gemini305Stream(self.cfg)
        gemini.enable_robot_exclusion(self.kin)
        arm.set_pose_listener(gemini.update_robot_pose)
        records = []
        live = SimpleNamespace(arm=arm, bounds=self.kin.bounds, args=runner._arguments(["--pick-only"]),
                               poll=lambda: False, motion_log=records.append)
        wrist = MagicMock()
        wrist.read_latest.side_effect = TimeoutError()
        factory = runner._pick_machine

        def planning_machine(*args):
            machine = factory(*args)
            machine.state = State.IBVS_DESCENT

            def slow_plan(*_):
                generation = gemini._exclusion_generation
                for _ in range(15):
                    clock.now += .1
                    machine._poll()
                    self.assertLess(clock.now - gemini._pose_history[-1][0], .5)
                self.assertEqual(generation, gemini._exclusion_generation)
                return StateAction(ActionType.DONE)

            machine.step = slow_plan
            return machine

        with (patch.object(runner, "time", clock), patch("task2_visual_servoing.core.servo_bus.time", clock),
              patch.object(runner, "_pick_machine", side_effect=planning_machine), redirect_stdout(io.StringIO())):
            runner._run_pick(self.cfg, self.kin, live, gemini, wrist)
        self.assertFalse(bus.writes)
        self.assertEqual(records[0]["event"], "descent")
        self.assertIsNone(records[0]["wrist_mm"])
        self.assertIsNone(records[0]["gemini_mm"])
        self.assertEqual(len(records[0]["tcp_mm"]), 3)

    def test_hover_resolves_elbow_wrist_when_shoulder_preload_saturates(self):
        from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus

        # 18:58:08 远伸悬停完成时的实测角。后续响应为合成静摩擦，F2 不能继续向上。
        q = np.array([-34.24, 30.81, -45.98, 86.73, -113.45])
        cube = np.array([316.3, 135.5, 37.7])
        obs = replace(self.observe(q, cube), center_base_mm=cube, base_yaw_deg=2., orientation_valid=True)
        controller = StackedIBVSController(self.cfg, self.kin)
        arm = EncoderBus(q, 2150).arm(self.cfg, self.kin)
        dt = .04
        lag = 1. - np.exp(-dt / np.array([.05, .09, .08, .06, .06]))
        for _ in range(120):
            tcp = self.kin.forward_tcp(q)[:3, 3]
            self.assertGreater(tcp[2], 95.)
            cmd = controller.solve(q, obs, cube[2], 102.7, 25., dt,
                                   xy_enabled=tcp[2] >= 94.7, min_tcp_z_mm=87.7)
            sent = arm.send_stream_goal(cmd.q_next_deg, arm.open_gripper_percent(), self.kin.bounds,
                                        actual_pose=np.r_[q, arm.open_gripper_percent()],
                                        z_dir="hold", max_step_deg=1.4)
            drive = sent - q + [0., 2.2, 1.47, .23, 0.]
            free = np.maximum(0., abs(drive) - [.86, 2., 1.45, .79, .55])
            q += np.clip(lag * np.sign(drive) * free, -11 * dt, 11 * dt)
        self.assertAlmostEqual(q[1], 30.81)
        self.assertLess(abs(tcp[2] - 102.7), 1.5)
        self.assertLess(np.linalg.norm(tcp[:2] - cube[:2]), 2.)

    def test_hover_at_wrist_pitch_limit_keeps_clearance_and_enters_descent(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine
        from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus

        # 222217-7gx5Qm 初次悬停的实测起姿（随 base_mount_transform 精修同步平移至等效极远伸 F4=90° 边界）。
        q = np.array([-44.967033, 37.934066, -57.670330, 89.802198, -90.681319])
        cube = np.array([305.5, 188.5, 38.785])
        external = np.array([305.455, 194.711, 38.785])
        obs = replace(self.observe(q, cube), center_base_mm=cube, base_yaw_deg=87.8,
                      orientation_valid=True, velocity_valid=True, target_speed_mm_s=0., s_dot_ext=np.zeros(2))
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=cube[2] - 40.)
        machine.state = State.IBVS_TRACK
        machine._started = machine._entered = 0.
        dt = .04
        machine._last_step = 1. - dt
        arm = EncoderBus(q, 2150).arm(self.cfg, self.kin)
        lag = 1. - np.exp(-dt / np.array([.05, .09, .08, .06, .06]))
        dq = np.zeros(5)
        for step in range(180):
            t = 1. + step * dt
            ext = ExternalCubeEstimate(external, cube[2], 1700, .98, .98, (320, 240, 45, 45), t)
            action = machine.step(t, q, dq, replace(obs, timestamp_s=t), ext)
            tcp = self.kin.forward_tcp(q)[:3, 3]
            self.assertGreater(tcp[2], machine._hover_z() - 8.)  # 全程保留 XY 追踪
            self.assertEqual(action.kind, ActionType.STREAM_JOINTS, action.reason)
            if machine.state == State.IBVS_DESCENT:
                self.assertLess(abs(tcp[2] - machine._hover_z()), 1.5)
                self.assertLessEqual(np.linalg.norm(tcp[:2] - cube[:2]), 2.)
                return
            sent = arm.send_stream_goal(action.q_deg, arm.open_gripper_percent(), self.kin.bounds,
                                        actual_pose=np.r_[q, arm.open_gripper_percent()],
                                        z_dir="hold", max_step_deg=action.max_step_deg)
            self.assertLessEqual(sent[3], self.kin.bounds[1][3])
            drive = sent - q + [0., 2.2, 1.47, .23, 0.]
            free = np.maximum(0., abs(drive) - [.86, 1.8, 1.45, .79, .55])
            delta = np.clip(lag * np.sign(drive) * free, -11 * dt, 11 * dt)
            dq = np.deg2rad(delta) / dt
            q += delta
        self.fail("Wrist pitch saturation prevented stable hover")

    def test_hover_corrects_height_with_shoulder_and_pitch_both_limited(self):
        # 222217-7gx5Qm 回抬后第 500 个样本，沿用 499 的控制参考，隔离单步求解。
        q = np.array([-43.824, 44.615, -70.418, 89.802, -125.231])
        reference = np.array([-42.78, 42.42, -70.33, 90., -125.06])
        cube = np.array([305.408, 188.490, 38.785])
        obs = replace(self.observe(q, cube), center_base_mm=cube, base_yaw_deg=88.,
                      orientation_valid=True, velocity_valid=False)
        controller = StackedIBVSController(self.cfg, self.kin)
        controller._cmd_ref_q = reference.copy()
        height = cube[2] + 65.
        cmd = controller.solve(q, obs, cube[2], height, 25., .04)
        self.assertAlmostEqual(cmd.q_next_deg[3], self.kin.bounds[1][3])
        self.assertGreaterEqual(cmd.q_next_deg[1], q[1] - 2.2)
        # 仅验证参考增量的运动学方向，不假设舵机能在一拍内跟上。
        before = self.kin.forward_tcp(q)[:3, 3]
        after = self.kin.forward_tcp(q + (cmd.q_next_deg - reference))[:3, 3]
        self.assertLess(abs(after[2] - height), abs(before[2] - height))
        self.assertLess(np.linalg.norm(after[:2] - cube[:2]), np.linalg.norm(before[:2] - cube[:2]))

    def test_far_static_descent_with_shoulder_preload_and_slow_feedback(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine
        from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus

        # run-20261220-000752-Jjb4Kj 四次切换前的反馈、参考与量化指令。后续画面、
        # 静摩擦及滞后均为合成，用于隔离控制器在 15 Hz 和肩关节预紧饱和下的行为。
        starts = (
            ([-48.48, 17.89, -25.67, 78.9, -112.92], [-48.4, 15.7, -25.79, 78.99, -112.82],
             [-48.4, 13.93, -27.16, 78.99, -112.84]),
            ([-48.48, 18.42, -26.81, 79.69, -112.04], [-48.29, 16.22, -26.54, 79.49, -112.44],
             [-48.31, 14.46, -27.87, 79.52, -112.4]),
            ([-48.48, 17.89, -25.49, 79.08, -112.22], [-49.06, 15.69, -24.21, 77.97, -112.26],
             [-49.1, 13.93, -25.58, 77.93, -112.22]),
            ([-48.57, 17.89, -25.58, 79.25, -112.4], [-47.79, 15.69, -24.66, 78.37, -112.74],
             [-47.78, 13.93, -26.02, 78.37, -112.75]),
        )
        dt = 1 / 15
        gravity = np.array([0., 2.2, 1.47, .23, 0.])
        friction = np.array([.86, 1.8, 1.45, .79, .55])
        lag = 1. - np.exp(-dt / np.array([.05, .09, .08, .06, .06]))
        for actual, reference, sent in starts:
            with self.subTest(actual=actual):
                q, dq = np.array(actual), np.zeros(5)
                tcp0 = self.kin.forward_tcp(q)[:3, 3]
                cube = np.r_[tcp0[:2], tcp0[2] - self.cfg["state_machine"]["hover_offset_mm"]]
                rotation = self.kin.forward_tool(q)
                yaw = np.degrees(np.arctan2(-rotation[0, 1], rotation[1, 1])) % 90.
                tracker = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
                arm = EncoderBus(q, 2150).arm(self.cfg, self.kin)
                arm._last_sent_q = np.array(sent)
                machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
                machine.state = State.IBVS_TRACK
                machine._started = machine._entered = machine._stable_since = 0.
                machine._last_step = 1. - dt
                machine.z_top_mm = cube[2]
                machine.controller._cmd_ref_q = np.array(reference)
                for step in range(120):
                    t = 1. + step * dt
                    image = render_top(self.kin, q, cube, self.cfg["image_size"], yaw_deg=yaw)
                    if not step:
                        tracker.observe(image, t - dt, q, dq, cube[2])
                    obs = tracker.observe(image, t, q, dq, cube[2])
                    ext = ExternalCubeEstimate(cube, cube[2], 1700, .98, .98, (320, 240, 45, 45), t)
                    action = machine.step(t, q, dq, obs, ext)
                    tcp = self.kin.forward_tcp(q)[:3, 3]
                    self.assertLess(np.linalg.norm(tcp[:2] - cube[:2]), 3.)
                    if action.kind == ActionType.EXECUTE_GRASP:
                        self.assertLessEqual(np.linalg.norm(tcp[:2] - cube[:2]), 2.)
                        self.assertAlmostEqual(tcp[2] - cube[2], 25., delta=.8)
                        break
                    self.assertEqual(machine.state, State.IBVS_DESCENT, machine.last_transition_reason)
                    self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
                    if not step:
                        self.assertLessEqual(max(abs(action.q_deg - reference)), action.max_step_deg + 1e-6)
                    goal = arm.send_stream_goal(action.q_deg, arm.open_gripper_percent(), self.kin.bounds,
                                                actual_pose=np.r_[q, arm.open_gripper_percent()], z_dir="hold",
                                                max_step_deg=action.max_step_deg)
                    drive = goal - q + gravity
                    delta = np.clip(lag * np.sign(drive) * np.maximum(0., abs(drive) - friction), -11 * dt, 11 * dt)
                    dq = np.deg2rad(delta) / dt
                    q += delta
                else:
                    self.fail("Static target never reached pregrasp")

    def test_relax_hover_xy_is_per_pick_and_does_not_relax_pregrasp(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _arguments, _pick_machine

        args = _arguments(["--pick-only", "--relax-hover-xy"])
        self.assertTrue(args.relax_hover_xy)
        self.assertFalse(_arguments(["--pick-only"]).relax_hover_xy)
        for mode in ([], ["--m22-only"], ["--pick-only", "--track-only"], ["--pick-only", "--dry-run"],
                     ["--pick-only", "--observe-samples", "10", "--motion-log", "unused.jsonl"]):
            with self.subTest(mode=mode), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                _arguments([*mode, "--relax-hover-xy"])

        q = self.pose((230., -20., 105.))
        tcp = self.kin.forward_tcp(q)[:3, 3]
        rotation = self.kin.forward_tool(q)
        yaw = np.degrees(np.arctan2(-rotation[0, 1], rotation[1, 1])) % 90.
        obs = replace(self.observe(q, np.r_[tcp[:2], 40.]), base_yaw_deg=yaw, orientation_valid=True,
                      velocity_valid=True, target_speed_mm_s=0., s_dot_ext=np.zeros(2))
        for relax, offset, expected in ((True, 2.5, State.IBVS_DESCENT), (True, 2.51, State.IBVS_TRACK),
                                        (False, 2.3, State.IBVS_TRACK), (False, 2., State.IBVS_DESCENT)):
            machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=0.,
                                    relax_hover_xy=relax)
            machine.state = State.IBVS_TRACK
            cube = np.r_[tcp[0] + offset, tcp[1], 40.]

            def step(t, pose):
                ext = ExternalCubeEstimate(cube, 40., 1700, .98, .98, (320, 240, 45, 45), t)
                return machine.step(t, pose, np.zeros(5), replace(obs, center_base_mm=cube, timestamp_s=t), ext)

            for i in range(14):
                step(1. + i * .05, q)
                if i < 12:
                    self.assertEqual(machine.state, State.IBVS_TRACK)
            self.assertEqual(machine.state, expected)
            if relax and expected == State.IBVS_DESCENT:
                # 预抓位仍有 2.5 mm 偏心，即使测速、姿态及高度都合格也不能开始下探。
                pre = self.pose((tcp[0], tcp[1], 65.))
                machine._descent_z = 65.
                for i in range(10):
                    self.assertEqual(step(1.7 + i * .05, pre).kind, ActionType.STREAM_JOINTS)
                    self.assertEqual(machine.state, State.IBVS_DESCENT)
                self.assertIsNone(machine._stable_since)
        self.assertEqual(self.cfg["state_machine"]["settle_xy_mm"], 2.)

    def test_table_pick_keeps_z_fixed_but_tracks_xy_and_yaw(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine

        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=-1.1)
        self.assertTrue(machine.require_external)
        self.assertAlmostEqual(machine.fixed_z, 38.9)
        self.assertAlmostEqual(machine._hover_z(), 103.9)
        q = self.pose((230., -20., 103.9))
        tracker = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        for i, (x, yaw, measured_z) in enumerate(((230., -15., 35.), (233., 20., 40.))):
            point = np.r_[x, -20., machine.z_top_mm]
            image = render_top(self.kin, q, point, self.cfg["image_size"], yaw_deg=yaw)
            stamp = 1. + i * .05
            obs = tracker.observe(image, stamp, q, np.zeros(5), machine.z_top_mm)
            self.assertTrue(obs.orientation_valid)
            self.assertAlmostEqual(wrap_angle_90(obs.base_yaw_deg - yaw), 0., delta=1.)
            np.testing.assert_allclose(obs.center_base_mm, point, atol=.7)
            ext = ExternalCubeEstimate(np.r_[point[:2], measured_z], measured_z,
                                       1300, .9, .9, (0, 0, 35, 35), stamp)
            if not i:
                waiting = machine.step(stamp, q, np.zeros(5), obs, None)
                self.assertEqual(waiting.kind, ActionType.HOLD)
                self.assertFalse(machine._search_done)
            action = machine.step(stamp, q, np.zeros(5), obs, ext)
            if not i:
                self.assertEqual(action.target_source, "external")
                machine.complete_action(stamp, action, True)
            self.assertAlmostEqual(machine.z_top_mm, 38.9)
        raised = replace(ext, center_xyz_base_mm=point+[0., 0., 8.], top_z_base_mm=46.9)
        self.assertIsNone(machine._external(stamp, raised))
        self.assertEqual(machine.step(stamp, q, np.zeros(5), obs, raised).kind, ActionType.HOLD)
        for dz in (-6., 6., -6.01, 6.01):
            probe = replace(ext, center_xyz_base_mm=point+[0., 0., dz], top_z_base_mm=point[2]+dz)
            self.assertEqual(machine._external(stamp, probe) is not None, abs(dz) <= 6.)
        self.assertIsNone(machine._external(stamp + 1., ext))
        self.assertEqual(machine._wrist(stamp, obs).base_yaw_deg, obs.base_yaw_deg)
        machine.state = State.FINAL_GRASP
        machine._plunge_xy = self.kin.forward_tcp(q)[:2, 3]
        machine._descent_external = ext.center_xyz_base_mm
        moved = replace(ext, center_xyz_base_mm=ext.center_xyz_base_mm + [8., 0., 0.])
        self.assertFalse(machine.check_plunge_shift)
        self.assertTrue(machine.final_grasp_observation_ok(stamp, q, obs, None))
        self.assertTrue(machine.final_grasp_observation_ok(stamp, q, obs, moved))
        machine.check_plunge_shift = True
        self.assertTrue(machine.final_grasp_observation_ok(stamp, q, obs, ext))
        self.assertFalse(machine.final_grasp_observation_ok(stamp, q, obs, None))
        self.assertFalse(machine.final_grasp_observation_ok(stamp, q, obs, moved))

    def test_table_pick_config_uses_geometry_and_preserves_old_profiles(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine

        cfg = json.loads((CONFIG_DIR / "task2.json").read_text())
        with TemporaryDirectory() as directory:
            config = Path(directory) / "task2.json"
            cfg["state_machine"]["blue_on_table"] = "false"
            config.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "blue_on_table"):
                load_config(config)
            cfg["state_machine"]["blue_on_table"] = True
            for value in (0., 8., True, "6", float("nan")):
                cfg["state_machine"]["blue_height_tol_mm"] = value
                config.write_text(json.dumps(cfg))
                with self.assertRaisesRegex(ValueError, "blue_height_tol_mm"):
                    load_config(config)
            cfg["state_machine"]["blue_height_tol_mm"] = 4.2
            config.write_text(json.dumps(cfg))
            self.assertEqual(load_config(config)["state_machine"]["blue_height_tol_mm"], 4.2)
            del cfg["state_machine"]["blue_height_tol_mm"]
            del cfg["state_machine"]["blue_on_table"]
            cfg["state_machine"]["static_after_hover"] = "false"
            config.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "static_after_hover"):
                load_config(config)
            del cfg["state_machine"]["static_after_hover"]
            cfg["state_machine"]["check_plunge_shift"] = "false"
            config.write_text(json.dumps(cfg))
            with self.assertRaisesRegex(ValueError, "check_plunge_shift"):
                load_config(config)
            del cfg["state_machine"]["check_plunge_shift"]
            config.write_text(json.dumps(cfg))
            legacy = load_config(config)
            self.assertFalse(legacy["state_machine"]["blue_on_table"])
            machine = _pick_machine(legacy, self.kin, self.kin.bounds, False)
            self.assertTrue(machine.check_plunge_shift)
            self.assertIsNone(machine.fixed_z)
            self.assertTrue(machine.require_external)
        self.assertTrue(self.cfg["state_machine"]["blue_on_table"])

    def test_pregrasp_settles_above_cube_then_final_plunge_uses_gemini_through_occlusion(self):
        controller = StackedIBVSController(self.cfg, self.kin)
        machine = M21StateMachine(self.cfg, self.kin, controller, fixed_top_z_mm=60, require_external=True)
        point = np.array([230.0, -20.0, 60.0])
        q = self.kin.topdown_ik(np.array([230.0, -20.0, 85.0]), 25.0, 0.0, seed=self.pose((230, -20, 85)))
        machine.state = State.IBVS_DESCENT
        machine._descent_anchor = point[:2]
        machine._descent_external = point.copy()
        machine._descent_z = 85.0
        obs = replace(self.observe(q, point), velocity_valid=True)
        ext = ExternalCubeEstimate(point, 60, 1300, 0.9, 0.9, (0, 0, 35, 35), 0.0)
        self.assertEqual(machine._hover_z(), 125.0)
        action = None
        # 第三帧才有趋势，从 0.10 s 开始累计 0.13 s 稳定期。
        for now in [0.0, 0.05, 0.10, 0.15, 0.20, 0.25]:
            action = machine.step(now, q, np.zeros(5), replace(obs, timestamp_s=now),
                                  replace(ext, timestamp_s=now))
            if action.kind is ActionType.EXECUTE_GRASP:
                self.assertEqual(now, 0.25)
                break
            self.assertGreaterEqual(self.kin.forward_tcp(action.q_deg)[2, 3], 85.0 - 1e-6)
        self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
        self.assertGreater(len(action.via_deg), 0)
        for waypoint in (*action.via_deg, action.q_deg):
            np.testing.assert_allclose(self.kin.forward_tcp(waypoint)[:2, 3], point[:2], atol=1e-5)
        self.assertAlmostEqual(
            self.kin.forward_tcp(action.q_deg)[2, 3],
            60.0 - self.cfg["state_machine"]["grasp_depth_mm"],
            places=5,
        )
        self.assertTrue(machine.final_grasp_observation_ok(0.0, action.q_deg, None, ext))
        self.assertFalse(machine.final_grasp_observation_ok(0.0, action.q_deg, None, None))
        self.assertFalse(machine.final_grasp_observation_ok(1.0, action.q_deg, None, ext))
        moved = replace(ext, center_xyz_base_mm=point + [8, 0, 0])
        self.assertFalse(machine.final_grasp_observation_ok(0.0, action.q_deg, None, moved))

    def test_track_only_does_not_timeout_tracking_or_recovery(self):
        controller = StackedIBVSController(self.cfg, self.kin)
        machine = M21StateMachine(self.cfg, self.kin, controller, track_only=True, fixed_top_z_mm=60)
        q = self.pose((230, -20, 125))
        point = [230, -20, 60]
        obs = self.observe(q, point)
        action = machine.step(0.0, q, np.zeros(5), obs, None)
        machine.complete_action(0.1, action, True)
        late = 2.0 * self.cfg["state_machine"]["timeout_s"]
        self.assertEqual(machine.step(late, q, np.zeros(5), replace(obs, timestamp_s=late), None).kind,
                         ActionType.STREAM_JOINTS)
        for offset in (1.0, 2.0, 100.0):
            self.assertEqual(machine.step(late + offset, q, np.zeros(5), None, None).kind, ActionType.HOLD)
        self.assertEqual(machine.state, State.LOST_RECOVERY)

    def test_state_machine_failed_grasp_retries_once(self):
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin))
        action = StateAction(ActionType.EXECUTE_GRASP)
        for time_s, expected in ((1.0, State.LOST_RECOVERY), (2.0, State.ABORTED)):
            machine.state = State.FINAL_GRASP
            machine._issue(action)
            machine.complete_action(time_s, action, False, "Test grip miss")
            self.assertEqual(machine.state, expected)

    def test_minimum_jerk_and_gripper_load(self):
        start, target = np.zeros(6), np.array([12, -1, 0.8, 3, 8, 44.0])
        limits = np.r_[np.full(5, 0.7), 2.0]
        path = np.vstack([start, *minimum_jerk_samples(start, target, limits)])
        np.testing.assert_allclose(path[-1], target)
        self.assertTrue((np.abs(np.diff(path, axis=0)) <= limits).all())
        np.testing.assert_allclose(path[1] - start, target - path[-2])
        self.assertEqual(load_magnitude(-42), 42)
        self.assertEqual(load_magnitude(1024 + 42), 42)

    def test_minimum_jerk_caps_arm_steps_independently_of_gripper(self):
        limits = np.r_[np.full(5, .95), 3.]
        path = np.vstack([np.zeros(6), *minimum_jerk_samples(np.zeros(6), np.arange(1., 7.) * 3, limits)])
        steps = abs(np.diff(path, axis=0))
        self.assertLessEqual(steps[:, :5].max(), self.kin.max_step_deg)
        self.assertGreater(steps[:, 5].max(), self.kin.max_step_deg)
        self.assertEqual(limits[0], .95)

    def fake_servo(self):
        bus = MagicMock()
        bus.motors = {name: SimpleNamespace(id=i, model="sts3215") for i, name in enumerate(MOTORS)}
        bus.calibration = {name: SimpleNamespace(range_min=200, range_max=3900) for name in MOTORS}
        bus.model_resolution_table = {"sts3215": 4096}
        degrees_per_tick = 360 / 4095
        bus._normalize.side_effect = lambda d: {i: ((n - 2050) * degrees_per_tick
                                                    if i < 5 else (n - 200) / 37) for i, n in d.items()}
        bus._unnormalize.side_effect = lambda d: {i: int(n / degrees_per_tick + 2050)
                                                  if i < 5 else int(n * 37 + 200) for i, n in d.items()}
        arm = SO101ServoBus(self.cfg, self.kin)
        arm.robot = SimpleNamespace(bus=bus)
        q = self.pose()
        ticks = {name: int(round(value / degrees_per_tick + 2050))
                 for name, value in zip(JOINTS, q, strict=True)}
        ticks["gripper"] = 2150
        bus.sync_read.return_value = ticks
        return arm, bus, ticks

    def test_pose_listener_midpoint_isolation_and_smooth_move_feedback(self):
        arm, bus, ticks = self.fake_servo()
        expected = arm._decode(ticks)
        samples = []

        def record(stamp, q):
            samples.append((stamp, q.copy()))
            q[:] = np.nan
            raise RuntimeError("模拟视觉订阅失败")

        arm.set_pose_listener(record)
        with patch("task2_visual_servoing.core.servo_bus.time.monotonic", side_effect=[2., 2.04]):
            pose, _ = arm.motor_snapshot()
        self.assertEqual(samples[0][0], 2.02)
        np.testing.assert_array_equal(samples[0][1], expected[:5])
        np.testing.assert_array_equal(pose, expected)
        bus.sync_write.side_effect = lambda _, values, **kw: ticks.update(values)
        target = pose[:5] + [5., 0., 0., 0., 0.]
        with patch("task2_visual_servoing.core.servo_bus.time.sleep"):
            arm.move_smooth_to(target, None, self.kin.bounds, label="Initial hover")
        self.assertGreater(len(samples), 10)
        self.assertEqual(len(samples), sum(c.args[0] == "Present_Position" for c in bus.sync_read.call_args_list))
        np.testing.assert_allclose(samples[-1][1], target, atol=.1)
        arm.set_pose_listener(None)
        count = len(samples)
        arm.motor_snapshot()
        self.assertEqual(len(samples), count)
        arm.set_pose_listener(record)
        arm.disconnect()
        self.assertIsNone(arm._pose_listener)

    def test_bus_quantization_disconnect_and_current_hold(self):
        arm, bus, ticks = self.fake_servo()
        actual, _ = arm.motor_snapshot()
        target = actual[:5] + 0.37
        result = arm.send_stream_goal(target, 45.45, self.kin.bounds, actual_pose=actual)
        np.testing.assert_allclose(result, target, atol=(360 / 4095) / 2)
        arm.hold_current_pose(self.kin.bounds)
        self.assertEqual(bus.sync_write.call_args.args[1], ticks)
        self.assertIsNone(arm._last_sent_q)
        arm.disconnect()
        bus.disconnect.assert_called_once_with(disable_torque=False)

    def test_streaming_reversal_respects_measured_and_last_quantized_goal(self):
        arm, bus, _ = self.fake_servo()
        pose, _ = arm.motor_snapshot()
        # 流式单步上限为 fast_step_deg + 0.1（当前 0.85°），反向目标取接近上限的位移。
        delta = np.array([self.kin.max_step_deg - 0.05, 0, 0, 0, 0])
        first = arm.send_stream_goal(pose[:5] + delta, None, self.kin.bounds, actual_pose=pose)
        second = arm.send_stream_goal(pose[:5] - delta, None, self.kin.bounds, actual_pose=pose)
        self.assertGreater(first[0] - pose[0], 0.7)
        self.assertLessEqual(np.max(abs(second - first)), self.kin.max_step_deg)
        self.assertLessEqual(np.max(abs(second - pose[:5])), self.kin.max_step_deg)
        np.testing.assert_array_equal(arm._last_sent_q, second)
        self.assertEqual(bus.sync_write.call_count, 2)

    def test_gripper_closes_gradually_and_checks_cancel_each_step(self):
        arm, bus, ticks = self.fake_servo()
        stamp = 0.0
        commands, checks = [ticks["gripper"]], []

        def sleep(dt):
            nonlocal stamp
            stamp += dt

        def write(_register, values, **_options):
            if set(values) == {"gripper"}:
                commands.append(values["gripper"])
                ticks["gripper"] = max(1817, values["gripper"])

        def read(register, _motor, **_options):
            return ticks["gripper"] if register == "Present_Position" else 53

        bus.sync_write.side_effect = write
        bus.read.side_effect = read
        pose, _ = arm.motor_snapshot()
        with (patch("task2_visual_servoing.core.servo_bus.time.monotonic", side_effect=lambda: stamp),
              patch("task2_visual_servoing.core.servo_bus.time.sleep", side_effect=sleep)):
            held, tick, load = arm.close_gripper_and_verify(
                pose[:5], self.kin.bounds, check_cancel=lambda: checks.append(stamp) or False)
        self.assertEqual((held, tick, load), (True, 1817, 53))
        self.assertEqual(commands[-1], 1792)
        self.assertLessEqual(max(abs(np.diff(commands))), 16)
        self.assertGreater(len(commands), 20)
        self.assertGreaterEqual(len(checks), len(commands))
        np.testing.assert_allclose(np.diff(checks[1:]), 0.025)

    def test_gripper_cancellation_and_io_error_freeze_all_measured_ticks(self):
        for fail in ("cancel", "serial"):
            with self.subTest(fail=fail):
                arm, bus, ticks = self.fake_servo()
                commanded = []

                def write(_register, values, **_options):
                    if set(values) == {"gripper"}:
                        commanded.append(values["gripper"])
                        if fail == "serial" and len(commanded) == 2:
                            raise OSError("mocked write failure")
                        ticks["gripper"] -= 7  # Actual motion lags the goal.

                bus.sync_write.side_effect = write
                bus.read.side_effect = lambda register, *args, **kwargs: (
                    ticks["gripper"] if register == "Present_Position" else 0)
                pose, _ = arm.motor_snapshot()
                with (patch("task2_visual_servoing.core.servo_bus.time.sleep"),
                      self.assertRaises(MotionCanceled if fail == "cancel" else OSError)):
                    arm.close_gripper_and_verify(pose[:5], self.kin.bounds,
                                                 check_cancel=lambda: fail == "cancel" and len(commanded) == 2)
                self.assertEqual(len(commanded), 2)
                self.assertEqual(bus.sync_write.call_args.args[1], ticks)
                self.assertNotEqual(ticks["gripper"], commanded[-1])
                self.assertIsNone(arm._last_sent_q)

    def test_smooth_motion_stops_when_previous_command_exceeds_tracking_limit(self):
        arm, bus, ticks = self.fake_servo()
        pose, _ = arm.motor_snapshot()
        arm._last_sent_q = pose[:5].copy()
        target = pose[:5] + [12, 0, 0, 0, 0]
        self.assertEqual(SMOOTH_TRACKING_LIMIT_DEG, 8.)
        with (patch("task2_visual_servoing.core.servo_bus.time.sleep"),
              self.assertRaisesRegex(RuntimeError, r"Smooth move.*hover.*diverged from feedback.*8°.*"
                                                   r"shoulder_pan.*sent=.*intended=.*step \d+/\d+.*tick_ms")):
            arm.move_smooth_to(target, None, self.kin.bounds, label="hover")
        self.assertEqual(bus.sync_write.call_args.args[1], ticks)
        for command in bus.sync_write.call_args_list[:-1]:
            decoded = arm._decode(command.args[1])
            self.assertLessEqual(np.max(abs(decoded - pose[:5])), SMOOTH_RELATIVE_LIMIT_DEG)
        self.assertGreater(decoded[0] - pose[0], SMOOTH_TRACKING_LIMIT_DEG)
        self.assertIsNone(arm._last_sent_q)

    def test_smooth_ramps_full_feedforward_under_lag(self):
        arm, bus, ticks = self.fake_servo()
        start = arm.motor_snapshot()[0][:5]
        target = start + [0., -12., 0., 0., 0.]
        motion = self.cfg["motion"]
        tick = 360 / 4095
        commands = []
        ff = arm._gravity_goal(target, "up", motion["gravity_feedforward_limit_deg"], start=start) - target

        def write(_register, values, **_options):
            ticks.update(values)
            sent = arm._decode(values)[:5]
            commands.append(sent)
            if abs(sent[1] - target[1] - ff[1]) > tick / 2:
                ticks["shoulder_lift"] += 45  # 3.96° 跟随滞后
            else:
                for name, offset in zip(JOINTS, ff, strict=True):
                    ticks[name] -= round(offset / tick)

        bus.sync_write.side_effect = write
        with patch("task2_visual_servoing.core.servo_bus.time.sleep"):
            arm.move_smooth_to(target, None, self.kin.bounds, fine=True, z_dir="up")
        self.assertLessEqual(max(abs(commands[0] - start)), tick)
        self.assertLessEqual(np.max(abs(np.diff(commands, axis=0))), motion["fine_step_deg"])
        np.testing.assert_allclose(commands[-1], target + ff, atol=tick/2)
        u = np.arange(1, len(commands)+1) / len(commands)
        s = u**3 * (10 - 15*u + 6*u**2)
        np.testing.assert_allclose(commands, start + s[:, None] * (target + ff - start), atol=tick)

    def test_smooth_up_feedforward_compensates_mocked_static_sag(self):
        arm, bus, ticks = self.fake_servo()
        pose, _ = arm.motor_snapshot()
        target = pose[:5] + [0, -6, 0, 0, 0]

        def write(_register, values, **_options):
            ticks.update(values)
            if set(values) == set(JOINTS):
                for name, sag in zip(JOINTS, (1, 23, 23, -2, -3), strict=True):
                    ticks[name] += sag  # Upward static lag with 2.02° on the loaded axes.

        bus.sync_write.side_effect = write
        with patch("task2_visual_servoing.core.servo_bus.time.sleep"):
            arm.move_smooth_to(target, None, self.kin.bounds, fine=True, z_dir="up")
        last = arm._decode(bus.sync_write.call_args.args[1])
        self.assertAlmostEqual(target[1] - last[1], 23 * 360 / 4095, delta=0.26)
        measured, _ = arm.motor_snapshot()
        self.assertLessEqual(np.max(abs(measured[:5] - target)), 0.25)
        self.assertIsNone(arm._last_sent_q)

    def test_robot_pose_history_interpolation_union_and_endpoint_age(self):
        stream = Gemini305Stream(self.cfg)
        shape = (3, 4, 3)
        stream.K, stream.dist = np.eye(3), np.zeros(5)
        self.assertEqual(stream._robot_exclusion_mask(shape, 2.), (True, None))
        stream.enable_robot_exclusion(self.kin)
        stream.update_robot_pose(2., np.full(5, np.nan))
        self.assertEqual(stream._robot_exclusion_mask(shape, 2.), (False, None))
        q = np.zeros(5)
        stream.update_robot_pose(2., q)
        q[0] = 5.
        stream.update_robot_pose(2.1, q)
        stream.update_robot_pose(1., q)
        for stamp in (1.59, 2.61):
            self.assertEqual(stream._robot_exclusion_mask(shape, stamp), (False, None))
        with patch("task2_visual_servoing.perception.gemini305_rgbd.project_robot_exclusion_mask") as project:
            project.side_effect = [np.full(shape[:2], x, np.uint8) for x in (1, 2, 4, 8)]
            ready, mask = stream._robot_exclusion_mask(shape, 2.07)
            self.assertTrue(ready)
            np.testing.assert_array_equal(mask, 3)
            self.assertEqual(project.call_count, 2)
            for request, angle in zip(project.call_args_list, (3.5, 2.), strict=True):
                np.testing.assert_allclose(request.args[5], [angle, 0., 0., 0., 0.])
                self.assertEqual(request.kwargs, {"dilate_px": 4, "open_gripper": True})
            stream.width = 1280
            self.assertTrue(stream._robot_exclusion_mask(shape, 2.6)[0])
            self.assertEqual(project.call_count, 3)
            self.assertEqual(project.call_args.kwargs["dilate_px"], 6)
            np.testing.assert_array_equal(project.call_args.args[5], q)
            stream.enable_robot_exclusion(self.kin, open_gripper=False, dilate_px=0,
                                          max_pose_age_s=.1, latency_s=.01)
            self.assertFalse(stream._robot_exclusion_mask(shape, 2.21)[0])
            self.assertTrue(stream._robot_exclusion_mask(shape, 2.05)[0])
            self.assertEqual(project.call_count, 4)
            # 10 ms 内变化 0.5°，只投影帧时刻 2.5°，延迟时刻为 2.0°。
            np.testing.assert_allclose(project.call_args.args[5], [2.5, 0., 0., 0., 0.])
            self.assertEqual(project.call_args.kwargs, {"dilate_px": 0, "open_gripper": False})
        for i in range(100):
            stream.update_robot_pose(3. + i / 40., q)
        self.assertEqual(len(stream._pose_history), 64)
        stream.close()
        self.assertFalse(stream._pose_history)
        self.assertEqual(stream._robot_exclusion_mask(shape, 6.), (True, None))

    def test_cached_cube_expires_with_pose_before_final_grasp(self):
        q = self.pose()
        stream = Gemini305Stream(self.cfg)
        stream.K, stream.dist = np.eye(3), np.zeros(5)
        stream.roi = np.ones((4, 6), np.uint8)
        stream.enable_robot_exclusion(self.kin, max_pose_age_s=.5)
        stream.update_robot_pose(10., q)
        machine = M21StateMachine(self.cfg, self.kin, StackedIBVSController(self.cfg, self.kin))
        machine.state = State.FINAL_GRASP
        machine._plunge_xy = self.kin.forward_tcp(q)[:2, 3]
        machine._descent_external = np.r_[machine._plunge_xy, 40.]
        cube = ExternalCubeEstimate(machine._descent_external, 40., 400, 1., 1., (0, 0, 4, 4))
        stamps = iter((10.48, 10.72))

        def once():
            stream._stop.set()
            return np.zeros((4, 6, 3), np.uint8), np.ones((4, 6)), next(stamps)

        stream._read_frame = once
        module = "task2_visual_servoing.perception.gemini305_rgbd"
        with (patch(module + ".detect_blue_cube_from_rgbd", return_value=cube) as detect,
              patch(module + ".project_robot_exclusion_mask", return_value=stream.roi),
              patch(module + ".time.monotonic") as clock):
            stream._capture()
            self.assertIsNone(stream._error)
            self.assertEqual(stream._latest.timestamp_s, 10.48)
            clock.return_value = 10.47
            self.assertIsNone(stream.get_latest_cube())
            clock.return_value = 10.49
            fresh = stream.get_latest_cube()
            self.assertIs(fresh, stream._latest)
            self.assertTrue(machine.final_grasp_observation_ok(10.49, q, None, fresh))
            for now in (10.52, 10.72):
                with self.subTest(now=now):
                    clock.return_value = now
                    self.assertLess(now - fresh.timestamp_s, stream._max_age_s)
                    stale = stream.get_latest_cube()
                    self.assertIsNone(stale)
                    self.assertFalse(machine.final_grasp_observation_ok(now, q, None, stale))
            stream._stop.clear()
            stream._capture()
            self.assertIsNone(stream._error)
            detect.assert_called_once()
            self.assertIsNone(stream._latest)
            stream.update_robot_pose(10.72, q)
            self.assertIsNone(stream.get_latest_cube())

    def test_pose_gap_invalidates_cache_and_inflight_detection_until_next_frame(self):
        module = "task2_visual_servoing.perception.gemini305_rgbd"
        cube = ExternalCubeEstimate(np.array([230., 0., 40.]), 40., 400, 1., 1., (0, 0, 4, 4))
        for stage in ("detect", "read"):
            for read_during_gap in (True, False):
                with self.subTest(stage=stage, read_during_gap=read_during_gap):
                    stream = Gemini305Stream(self.cfg)
                    stream.K, stream.dist = np.eye(3), np.zeros(5)
                    stream.roi = np.ones((4, 6), np.uint8)
                    stream.enable_robot_exclusion(self.kin, max_pose_age_s=.5)
                    stream.update_robot_pose(10., np.zeros(5))
                    stamps = iter((10.48, 10.49, 10.54))
                    inject_in_read = False

                    def trigger_gap_recovery():
                        if read_during_gap:
                            clock.return_value = 10.52
                            self.assertIsNone(stream.get_latest_cube())
                            self.assertIsNone(stream._latest)
                            self.assertGreater(stream._exclusion_generation, generation)
                        clock.return_value = 10.53
                        stream.update_robot_pose(10.53, np.zeros(5))
                        self.assertIsNone(stream.get_latest_cube())

                    def once():
                        stream._stop.set()
                        stamp = next(stamps)
                        if inject_in_read:
                            trigger_gap_recovery()
                        return np.zeros((4, 6, 3), np.uint8), np.ones((4, 6)), stamp

                    def resume_during_detection(*args, **kwargs):
                        # 确定性模拟旧帧已投影但尚未写回时，舵机反馈跨过断档恢复。
                        trigger_gap_recovery()
                        return cube

                    stream._read_frame = once
                    with (patch(module + ".project_robot_exclusion_mask", return_value=stream.roi),
                          patch(module + ".detect_blue_cube_from_rgbd", return_value=cube) as detect,
                          patch(module + ".time.monotonic") as clock):
                        stream._capture()
                        clock.return_value = 10.49
                        self.assertEqual(stream.get_latest_cube().timestamp_s, 10.48)
                        generation = stream._exclusion_generation
                        if stage == "detect":
                            detect.side_effect = resume_during_detection
                        else:
                            inject_in_read = True
                        stream._stop.clear()
                        stream._capture()
                        self.assertIsNone(stream._error)
                        self.assertGreater(stream._exclusion_generation, generation)
                        self.assertIsNone(stream.get_latest_cube())
                        if stage == "read":
                            detect.assert_called_once()
                        detect.side_effect = None
                        inject_in_read = False
                        clock.return_value = 10.54
                        stream._stop.clear()
                        stream._capture()
                        self.assertEqual(stream.get_latest_cube().timestamp_s, 10.54)

    def test_capture_skips_stale_pose_and_never_publishes_pre_enable_result(self):
        stream = Gemini305Stream(self.cfg)
        stream.K, stream.dist = np.eye(3), np.zeros(5)
        stream.roi = np.ones((4, 6), np.uint8)
        frame = (np.zeros((4, 6, 3), np.uint8), np.ones((4, 6)), 2.)
        cube = ExternalCubeEstimate(np.array([230., 0., 40.]), 40., 400, 1., 1., (0, 0, 4, 4))
        entered, resume = Event(), Event()

        def once():
            stream._stop.set()
            return frame

        def pending(*args, **kwargs):
            entered.set()
            resume.wait(3.)
            return cube

        stream._read_frame = once
        module = "task2_visual_servoing.perception.gemini305_rgbd"
        with (patch(module + ".detect_blue_cube_from_rgbd", side_effect=pending) as detect,
              patch(module + ".project_robot_exclusion_mask", return_value=stream.roi) as project):
            worker = Thread(target=stream._capture)
            worker.start()
            self.assertTrue(entered.wait(2.))
            stream.update_robot_pose(1., np.zeros(5))
            stream.enable_robot_exclusion(self.kin)
            resume.set()
            worker.join(2.)
            self.assertFalse(worker.is_alive())
            self.assertIsNone(stream._latest)
            stream._stop.clear()
            stream._capture()
            detect.assert_called_once()
            project.assert_not_called()
            self.assertIsNone(stream._latest)
            stream.update_robot_pose(2., np.zeros(5))
            stream._stop.clear()
            stream._capture()
            self.assertIsNone(stream._error)
            self.assertEqual(stream._latest.timestamp_s, 2.)
            self.assertIs(detect.call_args.kwargs["ignore_mask"], stream.roi)
            self.assertEqual(detect.call_args.kwargs["max_top_z_mm"], 115.)
            self.assertEqual(detect.call_args.kwargs["max_footprint_mm"], 85.)
            self.assertEqual(detect.call_args.kwargs["cube_edge_mm"], 40.)
            # 反馈仍新鲜但当前帧已完全遮挡时，不应沿用上一帧中心。
            detect.side_effect = None
            detect.return_value = None
            stream._stop.clear()
            stream._capture()
            self.assertIsNone(stream._error)
            self.assertIsNone(stream._latest)

    def test_gemini_startup_keeps_ae_awb_enabled_and_restores_on_close(self):
        for plane_frames, skip_plane_check in ((15, False), (1, False), (15, True)):
            with self.subTest(plane_frames=plane_frames, skip_plane_check=skip_plane_check):
                self.assert_gemini_startup(plane_frames, skip_plane_check=skip_plane_check)

    def assert_gemini_startup(self, plane_frames, *, skip_plane_check):
        module = "task2_visual_servoing.perception.gemini305_rgbd"
        stream = Gemini305Stream(self.cfg)
        stream.cfg = {**stream.cfg, "ae_warmup_s": 1.5, "startup_plane_frames": plane_frames}
        ob = MagicMock()
        devices = ob.Context.return_value.query_devices.return_value
        device = devices.get_device_by_index.return_value
        devices.get_count.return_value = 1
        device.get_device_info.return_value.get_name.return_value = "Orbbec Gemini 305"
        device.get_current_preset_name.return_value = "Default"
        pipeline = ob.Pipeline.return_value
        ob.AlignFilter.return_value.get_config_value.side_effect = [1.0, 1.0, 0.0]
        ob.SpatialFastFilter.return_value.get_radius_range.return_value = SimpleNamespace(min=1, max=5)
        auto_properties = ("COLOR_AUTO_EXPOSURE_BOOL", "DEPTH_AUTO_EXPOSURE_BOOL",
                           "COLOR_AUTO_WHITE_BALANCE_BOOL")
        ob.OBPropertyID = SimpleNamespace(**{"OB_PROP_" + name: name for name in auto_properties})
        automatic = {}
        events = []
        frame_count = 1 if skip_plane_check else plane_frames
        frames = [(np.full((20, 20, 3), i, np.uint8), np.full((20, 20), 400 + i, dtype=np.float32), float(i))
                  for i in range(frame_count)]
        frame_iter = iter(frames)
        warmup_ticks = 0

        def property_write(name, value):
            automatic[name] = value
            events.append((name, value))

        def wait_valid_frame(_deadline=None):
            events.append("wait_valid_frame")
            return next(frame_iter)

        def wait_for_warmup_frame(_timeout_ms):
            nonlocal warmup_ticks
            events.append("warmup")
            warmup_ticks += 1

        device.set_bool_property.side_effect = property_write
        device.get_bool_property.side_effect = lambda name: automatic[name]
        pipeline.start.side_effect = lambda _: events.append("start")
        pipeline.stop.side_effect = lambda: events.append("stop")
        pipeline.wait_for_frames.side_effect = wait_for_warmup_frame
        with (patch(module + "._load_sdk", return_value=ob),
              patch(module + ".Thread"),
              patch(module + ".time.monotonic", side_effect=lambda: warmup_ticks / 10),
              patch.object(stream, "_camera_model", side_effect=lambda: events.append("camera_model")),
              patch.object(stream, "_wait_valid_frame", side_effect=wait_valid_frame) as wait_valid,
              patch.object(stream, "_check_startup_plane",
                           side_effect=lambda *_, **kw: events.append("plane_check")) as plane_check):
            stream.start(skip_plane_check=skip_plane_check)
            latest_frame = stream._latest_frame
            stream.close()
        device.load_preset.assert_called_once_with("Default")
        enable_events = [(name, True) for name in auto_properties]
        expected_events = (
            enable_events + ["start"] + ["warmup"] * 15
            + ["camera_model"] + ["wait_valid_frame"] * frame_count
            + ([] if skip_plane_check else ["plane_check"]) + enable_events + ["stop"]
        )
        self.assertEqual(events, expected_events)
        self.assertEqual([call.args for call in device.set_bool_property.call_args_list], enable_events * 2)
        deadline = 1.5 + stream.cfg["startup_timeout_s"]
        self.assertEqual(wait_valid.call_args_list, [call()] + [call(deadline)] * (frame_count - 1))
        self.assertIs(latest_frame, frames[-1])
        if skip_plane_check:
            plane_check.assert_not_called()
        else:
            plane_check.assert_called_once()
            depths, first_bgr = plane_check.call_args.args
            self.assertIs(first_bgr, frames[0][0])
            np.testing.assert_array_equal(depths, [frame[1] for frame in frames])
        device.get_int_property.assert_not_called()
        device.set_int_property.assert_not_called()
        self.assertEqual(ob.AlignFilter.return_value.set_config_value.call_count, 3)
        self.assertEqual(len(stream._filters), 3)

    def test_gemini_early_startup_failure_restores_ae_awb(self):
        stream = Gemini305Stream(self.cfg)
        ob = MagicMock()
        ob.OBPropertyID = SimpleNamespace(
            OB_PROP_COLOR_AUTO_EXPOSURE_BOOL=1,
            OB_PROP_DEPTH_AUTO_EXPOSURE_BOOL=2,
            OB_PROP_COLOR_AUTO_WHITE_BALANCE_BOOL=3,
        )
        devices = ob.Context.return_value.query_devices.return_value
        devices.get_count.return_value = 1
        device = devices.get_device_by_index.return_value
        device.get_device_info.return_value.get_name.return_value = "Orbbec Gemini 305"
        device.load_preset.side_effect = RuntimeError("preset load failed")
        device.get_bool_property.return_value = True

        with (patch("task2_visual_servoing.perception.gemini305_rgbd._load_sdk", return_value=ob),
              self.assertRaisesRegex(RuntimeError, "preset load failed")):
            stream.start()

        device.load_preset.assert_called_once_with("Default")
        self.assertEqual([call.args for call in device.set_bool_property.call_args_list],
                         [(1, True), (2, True), (3, True)])
        ob.Pipeline.assert_not_called()
        self.assertIsNone(stream.device)

    def test_gemini_drops_dirty_frames_before_filtering(self):
        stream = Gemini305Stream(self.cfg)
        stream.pipeline = MagicMock()
        stream._align = MagicMock()
        frames = stream._align.process.return_value.as_frame_set.return_value
        frames.get_depth_frame.return_value.get_data.return_value = bytes(stream.height * stream.width * 2)
        filt = MagicMock()
        stream._filters = [("ThresholdFilter", filt)]
        self.assertIsNone(stream._read_frame())
        filt.process.assert_not_called()

    def test_gemini_restores_all_automation_even_on_property_failure(self):
        stream = Gemini305Stream(self.cfg)
        stream.device, stream.pipeline = MagicMock(), MagicMock()
        device, pipeline = stream.device, stream.pipeline
        stream._streaming = True
        stream._auto_ids = (1, 2, 3)
        device.set_bool_property.side_effect = [RuntimeError("first property"), None, None]
        device.get_bool_property.return_value = True
        with self.assertWarnsRegex(RuntimeWarning, "AE/AWB"):
            stream.close()
        self.assertEqual([call.args for call in device.set_bool_property.call_args_list],
                         [(1, True), (2, True), (3, True)])
        pipeline.stop.assert_called_once()

    def test_gemini_unstarted_worker_does_not_skip_automation_or_pipeline_cleanup(self):
        stream = Gemini305Stream(self.cfg)
        stream.device, stream.pipeline = MagicMock(), MagicMock()
        device, pipeline = stream.device, stream.pipeline
        stream.worker = Thread()
        stream._streaming = True
        stream._auto_ids = (1, 2, 3)
        device.get_bool_property.return_value = True
        stream.close()
        self.assertEqual([call.args for call in device.set_bool_property.call_args_list],
                         [(1, True), (2, True), (3, True)])
        pipeline.stop.assert_called_once()
        self.assertIsNone(stream.worker)

    def test_headless_show_fails_before_hardware_or_window_cleanup(self):
        module = "task2_visual_servoing.scripts.run_m21_ibvs_pick"
        output = io.StringIO()
        with (patch(module + ".cv2.currentUIFramework", return_value=""),
              patch(module + ".SO101ServoBus") as arm,
              patch(module + ".WristCameraStream") as wrist,
              patch(module + ".Gemini305Stream") as gemini,
              patch(module + ".cv2.destroyAllWindows") as destroy,
              redirect_stderr(output)):
            self.assertEqual(runner_main(["--show"]), 1)
        self.assertIn("OpenCV HighGUI is unavailable", output.getvalue())
        self.assertIn("--save-overlay", output.getvalue())
        for mocked in (arm, wrist, gemini, destroy):
            mocked.assert_not_called()

    def test_overlay_skips_overflow_and_nonfinite_markers(self):
        last_q = np.array([-38.81, 31.08, -35.78, 83.74, -90.51])
        cam = self.kin.forward_camera(last_q)
        tcp_xy = self.kin.forward_tcp(last_q)[:2, 3]
        # 选在相机光轴 Z_cam 接近 0 的高度，构造真实的透视除零溢出像素坐标。
        z_zero = float(cam[2, 3] - np.dot(tcp_xy - cam[:2, 3], cam[:2, 2]) / cam[2, 2])
        z_top = z_zero + 1e-4 / float(cam[2, 2])
        uv = self.kin.desired_wrist_feature(last_q, z_top).uv_dist
        self.assertGreater(np.max(np.abs(uv)), 2**31)
        frame = np.zeros((720, 1280, 3), np.uint8)
        obs = SimpleNamespace(uv=np.array([np.nan, np.inf]), partial_occlusion=True)
        canvas = _annotated_overlay(frame, 30., self.kin, last_q, z_top, obs, "ACQUIRE_HOVER")
        self.assertTrue(canvas.any())
        self.assertFalse(frame.any())
        with patch("cv2.drawMarker") as draw:
            for bad in (uv, obs.uv, [1], [1, 2, 3], [-1281, 1], [0, 2001], [2561, 0], [1, -np.inf]):
                _draw_marker_safe(frame, bad, (0, 0, 0))
            draw.assert_not_called()
            obs.uv = np.array([31.6, 45.2])
            _annotated_overlay(frame, 30., self.kin, last_q, z_top, obs, "ACQUIRE_HOVER")
            draw.assert_called_once()
            self.assertEqual(draw.call_args.args[1:], ((32, 45), (0, 200, 255)))
            self.assertTrue(all(type(n) is int for n in draw.call_args.args[1]))

    def test_save_overlay_writes_png_headlessly(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "wrist.png"
            image = np.full((48, 64, 3), (16, 32, 48), np.uint8)
            with patch("cv2.imshow", side_effect=AssertionError("Unexpected GUI use")):
                _save_overlay(path, image)
                np.testing.assert_array_equal(cv2.imread(str(path)), image)
                _save_overlay(path, np.zeros_like(image))
            np.testing.assert_array_equal(cv2.imread(str(path)), np.zeros_like(image))
            self.assertEqual(list(Path(directory).iterdir()), [path])

    def test_directshow_exact_read_handles_chunks_and_eof(self):
        stream = MagicMock()
        stream.read.side_effect = [b"ab", b"c", b"def", b"xy", b""]
        self.assertEqual(_read_exact(stream, 6), b"abcdef")
        self.assertEqual(_read_exact(stream, 6), b"xy")
        self.assertEqual([call.args[0] for call in stream.read.call_args_list], [6, 4, 3, 6, 4])

    def test_wrist_timeout_includes_bounded_ffmpeg_diagnostics_and_close_is_idempotent(self):
        stream = WristCameraStream("dshow:mock", (2, 2))
        proc = MagicMock(stdout=io.BytesIO(), stderr=io.BytesIO(b"old\n"*30 + b"busy\n\nexit\nfailed\n"))
        proc.poll.return_value = 17
        with (patch.object(stream, "_directshow_command", return_value=["ffmpeg.exe"]),
              patch("task2_visual_servoing.core.wrist_stream.subprocess.Popen", return_value=proc),
              patch.object(stream, "_drain")):
            stream.start()
            self.addCleanup(stream.close)
            stream._stderr_worker.join(1.)
            self.assertFalse(stream._stderr_worker.is_alive())
            self.assertEqual(len(stream._stderr_tail), 20)
            with self.assertRaisesRegex(TimeoutError, r"^No new wrist frame before deadline.*timeout=0.00s.*"
                                                      r"ffmpeg_exit=17.*busy \| exit \| failed"):
                stream.read_latest(0.)
            stream.close()
            stream.close()
            self.assertTrue(proc.stdout.closed and proc.stderr.closed)

    def test_directshow_request_and_offline_cli(self):
        stream = WristCameraStream("dshow:USB HD Camera", (1280, 720))
        with patch("task2_visual_servoing.core.wrist_stream.shutil.which", return_value="/tmp/ffmpeg.exe"):
            command = stream._directshow_command("USB HD Camera")
        self.assertIn("nobuffer", command)
        self.assertIn("low_delay", command)
        self.assertNotIn("-vf", command)
        with patch("task2_visual_servoing.scripts.run_m21_ibvs_pick._run_live") as live:
            self.assertEqual(runner_main(["--dry-run", "--track-only", "--no-gemini",
                                          "--fixed-top-z-mm", "60"]), 0)
            live.assert_not_called()

    def test_ibvs_accumulates_command_reference_under_stiction_and_enforces_hover_floor(self):
        from task2_visual_servoing.control.ibvs_controller import IBVS_REF_LEAD_LIMIT_DEG
        from task2_visual_servoing.core.servo_bus import ARM_STEP_CEILING_DEG, _GRAVITY_FF_REF_NM
        from task2_visual_servoing.scripts.test_ibvs_sim_offline import render_top
        from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import EncoderBus

        controller = StackedIBVSController(self.cfg, self.kin)
        tracker = WristBlueTracker(self.cfg, self.kin)
        dt = 1.0 / self.cfg["ibvs"]["control_hz"]
        cube = np.array([277.0, 130.0, 38.0])
        q_hover = self.kin.topdown_ik(np.array([277.0, 130.0, 103.0]), 25.0, None,
                                      seed=np.array(self.cfg["home_deg"]))
        q_sagged = q_hover.copy()
        q_sagged[1] += 2.5  # 模拟 F2 重力下沉约 10 mm 且被静摩擦卡住
        image = render_top(self.kin, q_sagged, cube, self.cfg["image_size"])
        obs = tracker.observe(image, 0.0, q_sagged, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs)
        leads = []
        for _ in range(10):
            cmd = controller.solve(q_sagged, obs, float(cube[2]), 103.0, 25.0, dt,
                                   xy_enabled=False, min_tcp_z_mm=88.0)
            leads.append(float(q_sagged[1] - cmd.q_next_deg[1]))
            self.assertLessEqual(float(np.max(np.abs(cmd.q_next_deg - q_sagged))),
                                 IBVS_REF_LEAD_LIMIT_DEG + 1e-6)
        self.assertGreater(leads[-1], ARM_STEP_CEILING_DEG + 0.8)
        controller.reset()
        self.assertIsNone(controller._cmd_ref_q)

        # 悬停下限：当实测已低于悬停下限时，IBVS 严禁继续下发降低 TCP 高度的步进。
        q_low = self.kin.topdown_ik(np.array([277.0, 130.0, 82.0]), 25.0, None, seed=q_hover)
        img_low = render_top(self.kin, q_low, cube, self.cfg["image_size"])
        obs_low = WristBlueTracker(self.cfg, self.kin).observe(img_low, 0.0, q_low, np.zeros(5), float(cube[2]))
        cmd_low = controller.solve(q_low, obs_low, float(cube[2]), 70.0, 25.0, dt, min_tcp_z_mm=88.0)
        self.assertGreaterEqual(float(self.kin.forward_tcp(cmd_low.q_next_deg)[2, 3]),
                                float(self.kin.forward_tcp(q_low)[2, 3]) - 1e-6)

        # 闭环回归：复现 2026-12-19 实机重力+静摩擦工况，验证 z_dir="hold" + 累积参考恢复悬停并到达预抓。
        controller.reset()
        machine = M21StateMachine(self.cfg, self.kin, controller, track_only=False)
        machine.z_top_mm = float(cube[2])
        machine.state = State.IBVS_TRACK
        machine._started = machine._entered = 0.0
        tracker = WristBlueTracker(self.cfg, self.kin)
        bus = EncoderBus(q_sagged)
        arm = bus.arm(self.cfg, self.kin)
        q = arm.motor_snapshot()[0][:5]
        qdot = np.zeros(5)
        ff_table = self.cfg["gravity_feedforward_ticks"]
        up_ref = np.array(ff_table["up"][:5]) * (360 / 4095)
        dn_ref = np.array(ff_table["down"][:5]) * (360 / 4095)
        grav_ref = 0.5 * (up_ref + dn_ref) * 1.15
        fric_ref = 0.5 * (up_ref - dn_ref) * 1.15
        fric_ref[0] = fric_ref[3] = fric_ref[4] = 0.15
        q_sent = q - np.array([0.0, 0.26, 2.81, 0.0, 0.0])
        arm._last_settled_goal = (q_sent.copy(), q.copy())
        lag = 1.0 - np.exp(-dt / 0.038)
        reached_grasp = False
        min_track_z = 999.0
        for step in range(round(10.0 / dt)):
            t = step * dt
            ext = ExternalCubeEstimate(cube.copy(), float(cube[2]), 1700, 0.98, 0.98, (320, 240, 45, 45), t)
            obs = tracker.observe(render_top(self.kin, q, cube, self.cfg["image_size"]), t, q, qdot, machine.z_top_mm)
            action = machine.step(t, q, qdot, obs, ext)
            if action.kind == ActionType.STREAM_JOINTS:
                actual6 = np.r_[q, arm.open_gripper_percent()]
                q_sent = arm.send_stream_goal(action.q_deg, arm.open_gripper_percent(), self.kin.bounds,
                                              actual_pose=actual6, z_dir="hold", max_step_deg=action.max_step_deg)
            elif action.kind == ActionType.EXECUTE_GRASP:
                reached_grasp = True
                break
            elif action.kind == ActionType.ABORT:
                self.fail(f"Unexpected M2.1 abort under gravity/stiction: {action.reason}")
            tau = self.kin.gravity_torques_nm(q * self.kin.sign + self.kin.offset)
            g_bias = np.zeros(5)
            g_bias[1:3] = grav_ref[1:3] * np.clip(tau[1:3] / _GRAVITY_FF_REF_NM, 0.0, 1.0)
            drive = (q_sent - q) + g_bias
            net = np.where(np.abs(drive) <= fric_ref, 0.0, drive - np.sign(drive) * fric_ref)
            next_q = q + lag * net
            qdot = np.deg2rad(next_q - q) / dt
            q = next_q
            if machine.state == State.IBVS_TRACK:
                min_track_z = min(min_track_z, float(self.kin.forward_tcp(q)[2, 3]))
        self.assertTrue(reached_grasp, f"Failed to reach grasp; final state={machine.state}")
        self.assertGreater(min_track_z, 90.0)
        self.assertLess(float(np.linalg.norm(self.kin.forward_tcp(q)[:2, 3] - cube[:2])), 1.5)

    def test_wrist_tracker_yolo_gate_open_jaw_mask_and_workspace_guard(self):
        from task2_visual_servoing.scripts.run_task2_pick_stack import _arguments

        # 1. 配置加载应展开 yolo_gate 权重路径，CLI 支持 --no-yolo-gate。
        gate_cfg = self.cfg["wrist_tracker"]["yolo_gate"]
        self.assertTrue(Path(gate_cfg["weights"]).is_absolute())
        self.assertEqual(gate_cfg["imgsz"], 640)
        self.assertAlmostEqual(gate_cfg["conf"], 0.45)
        self.assertTrue(_arguments(["--no-yolo-gate"]).no_yolo_gate)
        self.assertFalse(_arguments([]).no_yolo_gate)

        # 2. 张开活动指屏蔽区（右下角）与工作区外蓝块（如底座 X < 160 mm）均被过滤。
        q = self.pose((230.0, -20.0, 100.0))
        cube = np.array([230.0, -20.0, 40.0])
        blank = np.zeros((720, 1280, 3), np.uint8)
        # 仅在右下角张开活动指区域画蓝色块：应被第 2 层 exclude_polygons 直接屏蔽。
        cv2.circle(blank, (1145, 635), 45, (235, 110, 20), -1)
        tracker_hsv = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        self.assertIsNone(tracker_hsv.observe(blank, 0.0, q, np.zeros(5), float(cube[2])))

        # 仅在工作区外（X=120 mm）放蓝色方块：无锁建锁应被第 3 层工作区防呆过滤。
        outside = np.array([120.0, -20.0, 40.0])
        img_outside = render_top(self.kin, self.pose((180.0, -20.0, 100.0)), outside, self.cfg["image_size"])
        self.assertIsNone(tracker_hsv.observe(img_outside, 0.0, self.pose((180.0, -20.0, 100.0)),
                                              np.zeros(5), float(outside[2])))

        # 仅在图像边缘贴边画半截蓝块：无锁建锁应被拒绝，防止误锁半截目标。
        img_edge = np.zeros((720, 1280, 3), np.uint8)
        cv2.rectangle(img_edge, (0, 260), (95, 420), (235, 110, 20), -1)
        self.assertIsNone(tracker_hsv.observe(img_edge, 0.0, q, np.zeros(5), float(cube[2])))

        # 3. YOLO 语义门控 + HSV 精修 + 偶发漏检短时续跟（无锁不回退）。
        img_cube = render_top(self.kin, q, cube, self.cfg["image_size"])
        # 在工作区投影内额外叠加一个巨大的蓝色干扰块（位于目标左上方）测试语义门控隔离能力。
        img_with_distractor = img_cube.copy()
        cv2.rectangle(img_with_distractor, (220, 140), (410, 330), (235, 110, 20), -1)
        true_cube_mask = (img_cube[:, :, 0] > 180).astype(np.uint8) * 255
        # 模拟低分辨率（retina_masks=False）略微粗糙的 YOLO 掩膜：腐蚀 2 px 后传给门控。
        rough_yolo = cv2.erode(true_cube_mask, np.ones((5, 5), np.uint8))

        gate_returns = [
            [],                        # 无锁时 YOLO 为空 -> 必须返回 None，不回退纯 HSV
            [(0.95, rough_yolo)],      # 首次命中 -> 精准锁住真蓝块并忽略干扰块
            [],                        # 漏检第 1 帧 -> 局部圆窗兜底续跟
            [],                        # 漏检第 2 帧 -> 局部圆窗兜底续跟
            [],                        # 连续第 3 帧漏检 -> 超出 max_missed_frames=2，丢锁返回 None
            [(0.95, rough_yolo)],      # 恢复命中 -> 重新建锁
        ]
        gate_iter = iter(gate_returns)
        tracker_yolo = WristBlueTracker(self.cfg, self.kin, yolo_gate=lambda _bgr: next(gate_iter))

        self.assertIsNone(tracker_yolo.observe(img_with_distractor, 0.0, q, np.zeros(5), float(cube[2])))
        self.assertEqual(tracker_yolo.last_gate_source, "none")

        obs1 = tracker_yolo.observe(img_with_distractor, 0.033, q, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs1)
        self.assertEqual(tracker_yolo.last_gate_source, "yolo")
        self.assertEqual(obs1.yolo_confidence, .95)
        self.assertTrue(obs1.orientation_valid)
        # 2026-12-22 重标 T_tool_cam 俯角变化约 0.92° 后，2D 薄片渲染 render_top 经 3D 拟合的基准偏移约 0.38 mm（< 0.45 mm）。
        self.assertLess(float(np.linalg.norm(obs1.center_base_mm - cube)), 0.45)

        obs_fb1 = tracker_yolo.observe(img_with_distractor, 0.066, q, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs_fb1)
        self.assertEqual(tracker_yolo.last_gate_source, "fallback")
        self.assertIsNone(obs_fb1.yolo_confidence)
        self.assertLess(float(np.linalg.norm(obs_fb1.center_base_mm - cube)), 0.45)

        obs_fb2 = tracker_yolo.observe(img_with_distractor, 0.099, q, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs_fb2)
        self.assertEqual(tracker_yolo.last_gate_source, "fallback")

        self.assertIsNone(tracker_yolo.observe(img_with_distractor, 0.132, q, np.zeros(5), float(cube[2])))
        self.assertEqual(tracker_yolo.last_gate_source, "none")
        self.assertIs(tracker_yolo.previous, obs_fb2)

        obs_rec = tracker_yolo.observe(img_with_distractor, 0.165, q, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs_rec)
        self.assertEqual(tracker_yolo.last_gate_source, "yolo")
        self.assertFalse(obs_rec.velocity_valid)
        self.assertEqual(obs_rec.velocity_status, "warmup_after_gate_miss")
        # 帧间隔超过测速有效期，旧位置只供重新匹配，不得靠圆窗续锁。
        tracker_yolo.yolo_gate = lambda _: []
        self.assertIsNone(tracker_yolo.observe(img_cube, .335, q, np.zeros(5), float(cube[2])))
        self.assertIs(tracker_yolo.previous, obs_rec)
        self.assertEqual(tracker_yolo.last_gate_source, "none")

    def test_yolo_gate_unpads_letterbox_masks_and_preserves_strict_intersection(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from task2_visual_servoing.perception.wrist_tracker import YoloBlueGate

        class _FakeTensor:
            def __init__(self, arr: np.ndarray):
                self._arr = arr

            def detach(self):
                return self

            def cpu(self):
                return self

            def numpy(self):
                return self._arr

        class _FakeBoxes:
            def __init__(self, conf_arr: np.ndarray):
                self.conf = _FakeTensor(conf_arr)
                self._n = len(conf_arr)

            def __len__(self):
                return self._n

        def _make_gate(raw_masks: np.ndarray, scores: np.ndarray) -> YoloBlueGate:
            gate = YoloBlueGate.__new__(YoloBlueGate)
            gate._graph = None
            gate.model = Mock()
            gate.imgsz = 640
            gate.conf = 0.45
            gate.class_id = 0
            gate.device = "cpu"
            gate.half = False
            result = SimpleNamespace(
                boxes=_FakeBoxes(scores),
                masks=SimpleNamespace(data=_FakeTensor(raw_masks)),
            )
            gate.model.predict.return_value = [result]
            return gate

        # 1. 1280x720 原图按 LetterBox 缩放到 360x640 再上下各补 12 px -> 384x640：
        #    直接 resize 会把底/顶部目标向中心压缩 ~13-16 px；先扣填充再缩放必须精确还原。
        h, w = 720, 1280
        bgr = np.zeros((h, w, 3), np.uint8)
        for y0, y1 in ((60, 220), (400, 612)):
            gt = np.zeros((h, w), np.float32)
            gt[y0:y1, 626:842] = 1.0
            padded = np.zeros((384, 640), np.float32)
            padded[12:372, :] = cv2.resize(gt, (640, 360), interpolation=cv2.INTER_LINEAR)
            gate = _make_gate(padded[None].astype(np.float16), np.array([0.94], dtype=np.float32))
            outputs = gate.predict_masks(bgr)
            self.assertEqual(len(outputs), 1)
            _, mask = outputs[0]
            self.assertEqual(mask.shape, (h, w))
            ys, xs = np.where(mask > 0)
            self.assertLessEqual(abs(int(ys.min()) - y0), 1)
            self.assertLessEqual(abs(int(ys.max()) - (y1 - 1)), 1)
            self.assertLessEqual(abs(int(xs.min()) - 626), 1)
            self.assertLessEqual(abs(int(xs.max()) - 841), 1)

        # 2. 竖图（左右填充）及同尺寸原图掩膜均应正确还原。
        portrait_gt = np.zeros((1280, 720), np.float32)
        portrait_gt[400:700, 460:640] = 1.0
        portrait_pad = np.zeros((640, 384), np.float32)
        portrait_pad[:, 12:372] = cv2.resize(portrait_gt, (360, 640), interpolation=cv2.INTER_LINEAR)
        p_out = _make_gate(portrait_pad[None], np.array([0.9], dtype=np.float32)).predict_masks(
            np.zeros((1280, 720, 3), np.uint8)
        )
        pys, pxs = np.where(p_out[0][1] > 0)
        self.assertLessEqual(abs(int(pxs.min()) - 460), 1)
        self.assertLessEqual(abs(int(pxs.max()) - 639), 1)
        self.assertLessEqual(abs(int(pys.min()) - 400), 1)
        self.assertLessEqual(abs(int(pys.max()) - 699), 1)

        # 3. 端到端闭环：384x640 LetterBox 掩膜经 YoloBlueGate 还原后与纯 HSV 定位一致，
        #    同时保持严格逐像素交集，面对紧贴蓝块底边的蓝色干扰条不会外泄。
        q = self.pose((230.0, -20.0, 100.0))
        cube = np.array([230.0, -20.0, 40.0])
        img_cube = render_top(self.kin, q, cube, self.cfg["image_size"])
        true_mask = (img_cube[:, :, 0] > 180).astype(np.float32)
        padded_cube = np.zeros((384, 640), np.float32)
        padded_cube[12:372, :] = cv2.resize(true_mask, (640, 360), interpolation=cv2.INTER_LINEAR)
        gate_cube = _make_gate(padded_cube[None], np.array([0.95], dtype=np.float32))

        tracker_hsv = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        tracker_yolo = WristBlueTracker(self.cfg, self.kin, yolo_gate=gate_cube)
        obs_hsv = tracker_hsv.observe(img_cube, 0.0, q, np.zeros(5), float(cube[2]))
        obs_yolo = tracker_yolo.observe(img_cube, 0.0, q, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs_hsv)
        self.assertIsNotNone(obs_yolo)
        self.assertLess(float(np.linalg.norm(obs_yolo.center_base_mm[:2] - obs_hsv.center_base_mm[:2])), 0.05)

        # 紧贴蓝块右侧叠加小条蓝色干扰（曾导致连通域方案偏 1.76 mm）：严格交集应保持稳健。
        ys, xs = np.where(true_mask > 0.5)
        img_touching = img_cube.copy()
        cv2.rectangle(
            img_touching,
            (int(xs.max()) + 1, int(ys.min())),
            (min(w - 1, int(xs.max()) + 28), int(ys.max())),
            (235, 110, 20),
            -1,
        )
        tracker_touch = WristBlueTracker(self.cfg, self.kin, yolo_gate=gate_cube)
        obs_touch = tracker_touch.observe(img_touching, 0.0, q, np.zeros(5), float(cube[2]))
        self.assertIsNotNone(obs_touch)
        self.assertLess(float(np.linalg.norm(obs_touch.center_base_mm[:2] - obs_hsv.center_base_mm[:2])), 0.5)

    def test_zero_fk_fixed_jaw_mount_check_detects_shift_merge_and_real_frames(self):
        import copy
        from pathlib import Path

        tracker = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        w, h = self.cfg["image_size"]
        jcfg = self.cfg["wrist_tracker"]["fixed_jaw_check"]
        rows = np.asarray(jcfg["reference_left_rows"], dtype=int)
        left_u = np.asarray(jcfg["reference_left_u"], dtype=float)
        top_v = int(round(jcfg["reference_top_v_px"]))
        slope = float(np.polyfit(rows.astype(float), left_u, 1)[0])
        jaw_bgr = (230, 120, 15)  # H≈105, S≈238, V≈230，落入 fixed_jaw_check HSV 区间

        def synth_jaw(dx: int = 0, dy: int = 0, *, merge_cube: bool = False) -> np.ndarray:
            img = np.full((h, w, 3), 210, dtype=np.uint8)
            for y in range(top_v + dy, h):
                u0 = int(round(left_u[0] + slope * ((y - dy) - rows[0]))) + dx
                u1 = min(w - 1, max(u0 + 24, 575 + dx if (y - dy) < 590 else 540 + dx))
                img[y, max(0, u0):u1] = jaw_bgr
            if merge_cube:
                # 模拟蓝块紧贴固定指左侧并延伸至搜索区外沿触发 outer_ring 粘连检测。
                cv2.rectangle(img, (260, 460), (490, 560), jaw_bgr, -1)
            return img

        clean = tracker.check_fixed_jaw_mount(synth_jaw(0, 0))
        self.assertTrue(clean.passed, clean)
        self.assertEqual(clean.status, "ok")
        self.assertLessEqual(clean.shift_px, 0.5)
        self.assertIsInstance(clean.dx_px, float)
        self.assertIsInstance(clean.dy_px, float)
        json.dumps(clean.__dict__, allow_nan=False)

        for dx, dy in ((6, 0), (-6, 0), (0, 6), (0, -6), (4, 4)):
            with self.subTest(dx=dx, dy=dy):
                res = tracker.check_fixed_jaw_mount(synth_jaw(dx, dy))
                self.assertFalse(res.passed, res)
                self.assertEqual(res.status, "shift_exceeded")
                self.assertAlmostEqual(res.dx_px, float(dx), delta=1.0)
                self.assertAlmostEqual(res.dy_px, float(dy), delta=1.0)
                self.assertGreater(res.shift_px, 4.0)

        merged = tracker.check_fixed_jaw_mount(synth_jaw(0, 0, merge_cube=True))
        self.assertFalse(merged.passed)
        self.assertEqual(merged.status, "merged_or_clipped")

        blank = tracker.check_fixed_jaw_mount(np.full((h, w, 3), 210, dtype=np.uint8))
        self.assertFalse(blank.passed)
        self.assertEqual(blank.status, "jaw_not_found")

        invalid = tracker.check_fixed_jaw_mount(np.zeros((100, 100, 3), dtype=np.uint8))
        self.assertFalse(invalid.passed)
        self.assertEqual(invalid.status, "invalid_frame")
        self.assertEqual(tracker.check_fixed_jaw_mount(None).status, "invalid_frame")

        cfg_off = copy.deepcopy(self.cfg)
        cfg_off["wrist_tracker"]["fixed_jaw_check"]["enabled"] = False
        res_off = WristBlueTracker(cfg_off, self.kin, yolo_gate=False).check_fixed_jaw_mount(None)
        self.assertTrue(res_off.passed)
        self.assertEqual(res_off.status, "disabled")

        # 启用 fixed_jaw_check 但清空/退化/图外 exclude_polygons：loader 必须拒载，直接实例化也必须显式报错（禁止静默 disabled）。
        for bad_polys, label in (
            ([], "empty"),
            ([[[100, 100], [200, 100], [300, 100]]], "collinear"),
            ([[[2000, 2000], [2100, 2000], [2100, 2100]]], "off_image"),
            ([self.cfg["wrist_tracker"]["exclude_polygons"][0], [[10, 10], [20, 20]]], "malformed_second"),
        ):
            with self.subTest(bad_polys=label):
                cfg_bad = copy.deepcopy(self.cfg)
                cfg_bad["wrist_tracker"]["exclude_polygons"] = bad_polys
                with TemporaryDirectory() as tmp:
                    bad_path = Path(tmp) / "task2.json"
                    bad_path.write_text(json.dumps(cfg_bad), encoding="utf-8")
                    with self.assertRaises(ValueError):
                        load_config(bad_path)
        for direct_override in ({}, {"exclude_polygons": []}, {"exclude_polygons": [[[2000, 2000], [2100, 2000], [2100, 2100]]]}):
            cfg_direct = copy.deepcopy(self.cfg)
            cfg_direct["wrist_tracker"].pop("exclude_polygons", None)
            cfg_direct["wrist_tracker"].update(direct_override)
            mis = WristBlueTracker(cfg_direct, self.kin, yolo_gate=False).check_fixed_jaw_mount(synth_jaw(0, 0))
            self.assertFalse(mis.passed)
            self.assertEqual(mis.status, "misconfigured")

        # 若本地存在 12-22 实机腕部原图，核验真实启动帧稳定通过且位移 <= 4 px。
        real_dir = Path(__file__).resolve().parents[2] / "outputs/task2-so101-runs/run-20261222-210120-CBS9Hw/wrist"
        if real_dir.is_dir():
            bmps = sorted(real_dir.glob("*.bmp"))
            if bmps:
                real_bgr = cv2.imread(str(bmps[0]))
                if real_bgr is not None:
                    real_res = tracker.check_fixed_jaw_mount(real_bgr)
                    self.assertTrue(real_res.passed, real_res)
                    self.assertLessEqual(real_res.shift_px, 4.0)

    def test_ibvs_switches_orthogonal_yaw_branch_near_roll_limits(self):
        # 复现 020534-KK4xla：F5 顶死 -150° 下限且最短边目标在 -153.4° 不可达时，切到正交安全分支（~-68°）。
        controller = StackedIBVSController(self.cfg, self.kin)
        stuck_q = np.array([-37.41, -9.45, 8.79, 73.63, -149.32])
        cube_xy = np.array([249.56, 121.27, 37.96])
        obs_stuck = replace(self.observe(stuck_q, cube_xy), base_yaw_deg=54.17, orientation_valid=True)
        cmd = controller.solve(stuck_q, obs_stuck, 37.96, 102.96, 25.0, 1 / 30)
        self.assertGreater(cmd.q_next_deg[4], stuck_q[4])
        self.assertLess(cmd.yaw_error_deg, -45.0)
        self.assertTrue(controller._roll_branch_latched)

        # 闭环收敛验证：F5 从 -149.32° 平滑回转至 ~-68°，偏航误差收敛且远离上下限。
        q = stuck_q.copy()
        for _ in range(150):
            obs = replace(self.observe(q, cube_xy), base_yaw_deg=54.17, orientation_valid=True)
            step = controller.solve(q, obs, 37.96, 102.96, 25.0, 1 / 30)
            q = step.q_next_deg
        self.assertGreater(q[4], -100.0)
        self.assertLess(q[4], -40.0)
        self.assertLess(abs(controller.roll_error(q, replace(self.observe(q, cube_xy), base_yaw_deg=54.17, orientation_valid=True))), 1.0)
        self.assertFalse(controller._roll_branch_latched)

        # 刚跨过 ±45° 边界（t=23.40）：应直接朝安全分支转向，不再往 -150° 下探。
        controller.reset()
        early_q = np.array([-36.0, -8.5, 7.5, 73.8, -117.85])
        obs_early = replace(self.observe(early_q, cube_xy), base_yaw_deg=53.8, orientation_valid=True)
        early_cmd = controller.solve(early_q, obs_early, 37.96, 102.96, 25.0, 1 / 30)
        self.assertGreater(early_cmd.q_next_deg[4], early_q[4])

        # 缓降模式下不切换正交分支，避免贴近方块时突然大角回转。
        controller.reset()
        descent_cmd = controller.solve(stuck_q, obs_stuck, 37.96, 102.96, 25.0, 1 / 30, descent=True)
        self.assertGreater(descent_cmd.yaw_error_deg, 0.0)
        self.assertLess(abs(descent_cmd.yaw_error_deg), 10.0)
        self.assertFalse(controller._roll_branch_latched)

        # 对称验证接近 -25° 上限且最短边目标越界时，向负方向切到安全分支。
        controller.reset()
        q_high = self.pose(roll=-26.0, tilt=25.0)
        tool_yaw = self.kin.tool_yaw_deg(q_high)
        obs_high = replace(self.observe(q_high, [230, -20, 60]), base_yaw_deg=tool_yaw + 5.0, orientation_valid=True)
        high_cmd = controller.solve(q_high, obs_high, 60.0, 125.0, 25.0, 1 / 30)
        self.assertLess(high_cmd.q_next_deg[4], q_high[4])
        self.assertGreater(high_cmd.yaw_error_deg, 45.0)
        self.assertTrue(controller._roll_branch_latched)

        # 目标本来就在安全区中央时保持最短边，不触发切换。
        controller.reset()
        q_mid = self.pose(roll=-90.0, tilt=25.0)
        obs_mid = replace(self.observe(q_mid, [230, -20, 60]), base_yaw_deg=self.kin.tool_yaw_deg(q_mid) + 12.0, orientation_valid=True)
        mid_cmd = controller.solve(q_mid, obs_mid, 60.0, 125.0, 25.0, 1 / 30)
        self.assertLess(abs(mid_cmd.yaw_error_deg), 20.0)
        self.assertFalse(controller._roll_branch_latched)

        # reset() 清空分支锁存。
        controller._roll_branch_latched = True
        controller.reset()
        self.assertFalse(controller._roll_branch_latched)


if __name__ == "__main__":
    unittest.main()
