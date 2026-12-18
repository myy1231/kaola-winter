"""P1-1 离线回归。禁止接入相机和串口。"""

from __future__ import annotations

import json
from pathlib import Path
import subprocess
import sys
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from scripts import p1_capture_multipose as capture
from scripts import p1_fit_kinematics as solver
from scripts import p1_kinematics_model as model
from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import MOTORS, SO101Kinematics
from task2_visual_servoing.perception.gemini305_rgbd import PlaneCheck, build_workspace_roi_mask


DQ = np.array([1.8, -1.4, 2.1, -1.2, 0.])
FLEX = np.array([0., 3.2, 2.4, 0., 0.])
MARKER = model.NOMINAL_MARKER.copy()
MARKER[:3, 3] = [18.75, -1.6, -42.7]
MARKER[:3, :3] = MARKER[:3, :3] @ Rotation.from_euler("xyz", [3., -4., 27.], degrees=True).as_matrix()


def reference_tau(q, kin, m):
    frames, _ = kin.forward_chain(q)
    tau = np.zeros(5)
    for i in range(5):
        axis = frames[i, :3, :3] @ kin.chain[i][1]
        for j in range(i, 5):
            com = frames[j, :3, :3] @ m.coms_m[j] + frames[j, :3, 3]/1000.
            force = m.masses[j]*np.array([0., 0., -9.81])
            tau[i] += axis @ np.cross(com - frames[i, :3, 3]/1000., force)
    return tau


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        rigid_cfg = json.loads(json.dumps(cls.cfg))
        rigid_cfg["geometry"]["gravity_compliance_deg_per_nm"] = [0.0] * 5
        rigid_cfg["geometry"]["base_mount_transform"] = np.eye(4).tolist()
        cls.rigid_kin = SO101Kinematics(rigid_cfg)
        cls.m = model.load_model(cls.cfg)
        cls.q = model.build_calibration_pose_grid(cls.cfg, cls.kin)
        cls.camera = model.camera_geometry(cls.cfg)

    def test_gravity_sign_values_and_units(self):
        rigid_kin = self.rigid_kin
        for q, expected in ((np.array(self.cfg["home_deg"]), .08671),
                            (np.array([19., 29., -12., 32., -107.]), .66377)):
            tau = model.compute_gravity_torques_nm(q, *self.m)
            self.assertAlmostEqual(tau[1], expected, places=4)
            np.testing.assert_allclose(tau, reference_tau(q, rigid_kin, self.m), atol=1e-12)
            self.assertTrue((tau[1:4] > 0).all())
            for i in (1, 2, 3):
                step = np.eye(5)[i] * .01
                self.assertLess(rigid_kin.forward_tool(q+step)[2, 3], rigid_kin.forward_tool(q-step)[2, 3])
            sag = solver.tools(q, self.m, self.m.zero_deg, FLEX)
            self.assertLess(sag[2, 3], rigid_kin.forward_tool(q)[2, 3])
            np.testing.assert_allclose(sag, rigid_kin.forward_tool(q+FLEX*tau), atol=1e-9)
            # 生产级 SO101Kinematics 须与 T_world_base @ forward_tool_compliant 精确一致。
            expected_world = self.kin.T_world_base @ model.forward_tool_compliant(
                q, self.m.sign, self.m.zero_deg, self.kin.k_flex,
                self.m.chain, self.m.masses, self.m.coms_m)
            np.testing.assert_allclose(self.kin.forward_tool(q), expected_world, atol=1e-10)

    def test_grid_and_return_paths(self):
        q = self.q
        self.assertEqual(q.shape, (20, 5))
        guard = model.calibration_kinematics(self.cfg)
        home = np.array(self.cfg["home_deg"])
        prev = home
        for goal in q:
            for start, end in ((prev, goal), (goal, home)):
                path = (start, *model.safe_via(guard, start, end, guard.bounds), end)
                for a, b in zip(path, path[1:]):
                    guard.check_step_safety(a, b, max_step_deg=180.)
            self.assertGreaterEqual(self.kin.minimum_envelope_z_mm(goal)-self.cfg["geometry"]["table_z_mm"], 35.)
            prev = goal
        for lo, hi in ((18, 35), (-12, 12), (-38, -18)):
            self.assertTrue(np.any((q[:, 0] >= lo) & (q[:, 0] <= hi)))
        self.assertTrue(np.any((q[:, 3] >= 25) & (q[:, 3] <= 30)))
        self.assertGreaterEqual(q[:, 3].max(), 80)
        self.assertTrue(np.all((q[:, 4] >= -150) & (q[:, 4] <= -105)))
        self.assertGreaterEqual(np.ptp(q[:, 4]), 40.)
        data = model.pose_metrics(q, self.cfg, self.m)
        tau = data["tau_nm"]
        radius = np.linalg.norm(data["tool_xyz_mm"][:, :2], axis=1)
        self.assertLessEqual(tau[:, 1].min(), .12)
        self.assertTrue(np.any((tau[:, 1] >= .55) & (radius >= 310)))
        self.assertGreaterEqual(np.ptp(tau[:, 2]), .15)
        self.assertGreaterEqual(data["margin_px"].min(), 80.)
        self.assertLessEqual(data["incidence_deg"].max(), 52.)
        self.assertGreaterEqual(data["corners_z_mm"].min(), 220.)
        self.assertLessEqual(data["corners_z_mm"].max(), 560.)
        cal = self.cfg["gemini305"]["calibration"]
        _, K, dist = self.camera
        roi = build_workspace_roi_mask((800, 1280), K, dist, np.array(cal["T_base_ext"]),
                                       cal["workspace_xy_mm"], z_levels_mm=(cal["table_z_mm"], 290.))
        corners, _ = model.project_marker_corners(q, self.m.zero_deg, np.zeros(5), model.NOMINAL_MARKER,
                                                  20., *self.camera, self.m)
        u, v = np.rint(corners).astype(int).transpose(2, 0, 1)
        self.assertTrue(((u >= 0) & (u < 1280) & (v >= 0) & (v < 800)).all())
        self.assertTrue(roi[v, u].all())
        obs = model.compute_grid_observability(q, self.cfg, self.m)
        self.assertEqual(len(obs["singular_values"]), 12)
        self.assertLess(obs["condition_number"], 150.)
        probe = model.probe_pose(self.cfg, self.kin)
        self.assertLess(model.pose_metrics(probe, self.cfg, self.m)["incidence_deg"], 25.)

    def test_quantized_pose_20_to_home_speed(self):
        # 生产插值、重力前馈、量化、停稳微调均参与。仅用内存 tick 回环替代硬件。
        cfg = load_config()
        capture.limit_capture_speed(cfg)
        kin = model.calibration_kinematics(cfg)
        arm = capture.SO101ServoBus(cfg, kin)
        step = 360. / 4095
        ticks = {name: round(angle / step + 2050) for name, angle in zip(MOTORS[:5], self.q[19])}
        ticks["gripper"] = 2150
        history = [list(ticks.values())[:5]]

        def write(register, goals, **kwargs):
            self.assertEqual(register, "Goal_Position")
            if kwargs.get("normalize", False):
                for name, val in goals.items():
                    ticks[name] = round(val / step + 2050) if name != "gripper" else round(val * 37 + 200)
            else:
                ticks.update(goals)
            history.append([ticks[name] for name in MOTORS[:5]])

        bus = SimpleNamespace(
            motors={name: SimpleNamespace(id=i, model="sts3215") for i, name in enumerate(MOTORS)},
            calibration={name: SimpleNamespace(range_min=200, range_max=3900) for name in MOTORS},
            model_resolution_table={"sts3215": 4096},
            _normalize=lambda d: {i: (t-2050)*step if i < 5 else (t-200)/37 for i, t in d.items()},
            _unnormalize=lambda d: {i: int(a/step+2050) if i < 5 else int(a*37+200) for i, a in d.items()},
            sync_read=lambda *a, **kw: ticks.copy(), sync_write=write, read=lambda *a, **kw: 0)
        arm.robot = SimpleNamespace(bus=bus)
        home = np.array(cfg["home_deg"])
        with patch.object(capture.time, "sleep"):
            capture.move(arm, kin, kin.bounds, home, arm.open_gripper_percent())
        np.testing.assert_allclose(arm.motor_snapshot()[0][:5], home, atol=.5)
        peak_ticks = np.max(abs(np.diff(history, axis=0)))
        peak_speed = np.deg2rad(peak_ticks * step) * cfg["motion"]["control_hz"]
        self.assertGreater(peak_speed, 0.)
        self.assertLessEqual(peak_speed, .50)
        print(f"pose_20 -> home peak {peak_ticks} ticks, {peak_speed:.4f} rad/s")
        cfg["motion"].update(control_hz=60., fast_step_deg=1., fine_step_deg=.55)
        capture.limit_capture_speed(cfg)
        self.assertLessEqual(cfg["motion"]["control_hz"], 25.)
        for key in ("fast_step_deg", "fine_step_deg"):
            self.assertLessEqual(np.deg2rad(cfg["motion"][key]) * cfg["motion"]["control_hz"], .50)

    def synthetic(self, noise, size=16.):
        # 独立用无柔度刚性 FK、逐连杆求和和畸变投影生成真值，避免用待测前向模型自证。
        rng = np.random.default_rng(42)
        ext, K, dist = self.camera
        uv, depth = [], []
        for q in self.q:
            nominal = q + DQ
            effective = nominal + FLEX*reference_tau(nominal, self.rigid_kin, self.m)
            T = ext @ self.rigid_kin.forward_tool(effective) @ MARKER
            corners = np.array([[-1., 1., 0.], [1., 1., 0.], [1., -1., 0.], [-1., -1., 0.]])*size/2
            projected = cv2.projectPoints(corners, T[:3, :3], T[:3, 3], K, dist)[0]
            uv.append(projected.reshape(4, 2))
            depth.append(T[2, 3])
        uv = np.array(uv) + rng.normal(0, noise*.2, (len(self.q), 4, 2))
        depth = np.array(depth) + rng.normal(0, noise, len(self.q))
        paths = [Path(f"pose_{i:02d}.json") for i in range(1, len(self.q)+1)]
        return solver.Session(self.m, *self.camera, size, paths, self.q, uv, depth)

    def test_noiseless_recovery_and_scale(self):
        session = self.synthetic(0, size=15.7)
        initial = solver.initialize(session)
        x = solver.fit(session, np.r_[initial, np.zeros(6)]).x
        T, zero, flex = solver.unpack(x, self.m)
        self.assertLess(max(abs(zero-self.m.zero_deg-DQ)), .02)
        self.assertLess(max(abs(flex-FLEX)), .05)
        self.assertLess(np.linalg.norm(T[:3, 3]-MARKER[:3, 3]), .05)
        rotation = Rotation.from_matrix(T[:3, :3].T @ MARKER[:3, :3])
        self.assertLess(np.rad2deg(rotation.magnitude()), .02)
        session.size = 16.
        self.assertAlmostEqual(solver.fit(session, x, free_size=True).x[-1], 15.7, places=4)

    def test_free_size_above_20_mm(self):
        session = self.synthetic(0, size=20.4)
        session.size = 20.
        x = solver.fit_chain(session)["M2"].x
        result = solver.fit(session, x, free_size=True)
        self.assertAlmostEqual(result.x[-1], 20.4, places=4)
        self.assertEqual(result.active_mask[-1], 0)

    def test_degenerate_fold_isolation_and_rank_exclusion(self):
        session = self.synthetic(0)
        session.files = session.files[:4]
        session.q = session.q[[0]*4]
        session.uv = session.uv[[0]*4]
        session.depth = session.depth[[0]*4]
        chain = solver.fit_chain
        held_params = []

        def observe(train):
            results = chain(train)
            if session.files[0] not in train.files:
                self.assertEqual(len(train.q), 3)
                held_params.append({name: fit.x.copy() for name, fit in results.items()})
            return results

        with patch.object(solver, "fit_chain", side_effect=observe):
            result = solver.calibrate(session, self.cfg)
            session.uv[0] += .2
            session.depth[0] += 2.
            changed = solver.calibrate(session, self.cfg)
        self.assertEqual(len(held_params), 2)
        for name in solver.DIMENSIONS:
            np.testing.assert_array_equal(held_params[0][name], held_params[1][name])
        self.assertEqual(result["recommended_model"], "M0")
        self.assertGreater(changed["models"]["M0"]["loocv"]["per_pose_px"][0], .1)
        for name in ("M1", "M2", "M3"):
            self.assertEqual(result["models"][name]["rank_deficient_folds"], 4)
            self.assertEqual(result["models"][name]["rank_deficient_pose_indices"], list(range(4)))
        self.assertIn("0 (pose_01.json)", solver.report(result))

        # 仅全量 M0 满秩，任一训练折秩亏也必须拒绝推荐。
        uncertainty = solver.uncertainty

        def deficient_fold(fit):
            info = uncertainty(fit)
            if fit.jac.shape == (24, 6):
                info["rank"] = 5
            return info

        with patch.object(solver, "uncertainty", side_effect=deficient_fold), patch("sys.stderr") as stderr:
            rejected = solver.calibrate(session, self.cfg)
        self.assertIsNone(rejected["recommended_model"])
        self.assertIn("无可推荐模型", solver.report(rejected))
        stderr.write.assert_called()

    def test_optional_depth_and_held_out_residuals(self):
        session = self.synthetic(0)
        session.depth[0] = np.nan
        session.depth[1] += 30.
        x = np.r_[solver.initialize(session), np.zeros(6)]
        pure = solver.fit(session, x)
        self.assertEqual(pure.fun.size, 20*8)
        self.assertLess(np.linalg.norm(pure.fun), 1e-5)
        session.depth_weight = .2
        held = solver.fit(session, pure.x, omit=1)
        self.assertEqual(held.fun.size, 19*8 + 18)
        self.assertLess(np.linalg.norm(held.fun), 1e-5)
        self.assertGreater(np.linalg.norm(solver.fit(session, pure.x).fun), 1.)

    def test_noisy_end_to_end(self):
        session = self.synthetic(1)
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            poses = []
            for i, path in enumerate(session.files):
                poses.append(dict(file=path.name))
                capture.save_json(root / path, dict(q_actual_deg=session.q[i], corners_px=session.uv[i],
                                  depth_mm=session.depth[i], detected_frames=8, corner_std_px=.2))
                img = np.full((800, 1280, 3), 200, np.uint8)
                cv2.fillConvexPoly(img, np.rint(session.uv[i]).astype(np.int32), (15, 15, 15))
                cv2.imwrite(str(root / (path.stem + "_rgb.png")), img)
            poses.append(dict(file="pose_21.json"))
            capture.save_json(root / "pose_21.json", dict(detected_frames=3, corner_std_px=1.2))
            capture.save_json(
                root / "capture_manifest.json",
                dict(
                    K=session.K,
                    dist=session.dist,
                    T_base_ext=self.cfg["gemini305"]["calibration"]["T_base_ext"],
                    base_mount_transform=self.cfg["geometry"]["base_mount_transform"],
                    marker_size_mm=16.,
                    poses=poses,
                ),
            )
            subprocess.run([sys.executable, "scripts/p1_fit_kinematics.py", "--session-dir", tmp],
                           check=True, cwd=model.ROOT)
            out = root / "fit_result"
            result = json.loads((out / "calibration_result.json").read_text())
            models = result["models"]
            self.assertEqual(set(models), {"M0", "M1", "M2", "M3"})
            m2 = models["M2"]
            for name, m in models.items():
                self.assertEqual(m["fold_ranks"], [solver.DIMENSIONS[name]]*20)
                self.assertEqual(m["rank_deficient_folds"], 0)
                self.assertEqual(m["rank_deficient_pose_indices"], [])
            self.assertIn("rank_deficient_folds", (out / "calibration_report.md").read_text())
            self.assertEqual(len(m2["loocv"]["per_pose_mm"]), 20)
            for name in ("M0", "M1"):
                self.assertLess(m2["loocv"]["rmse_px"], models[name]["loocv"]["rmse_px"])
            np.testing.assert_allclose(m2["dq0_deg"], DQ, atol=.15)
            np.testing.assert_allclose(m2["k_flex_deg_per_nm"], FLEX, atol=.2)
            T = np.array(m2["T_tool_marker"])
            np.testing.assert_allclose(T[:3, 3], MARKER[:3, 3], atol=.3)
            rotation = Rotation.from_matrix(T[:3, :3].T @ MARKER[:3, :3])
            self.assertLess(np.rad2deg(rotation.magnitude()), 1.)
            self.assertLess(abs(result["printer_scale"]["delta_from_16_mm"]), .1)
            self.assertLess(m2["depth"]["rmse_mm"], 2.)
            self.assertEqual(m2["uncertainty"]["rank"], 12)
            home = np.array(self.cfg["home_deg"])
            new = solver.tools(home, self.m, m2["model_zero_deg"], m2["k_flex_deg_per_nm"])
            np.testing.assert_allclose(new @ m2["home_shift"]["T_tool_cam_adjusted"],
                                       self.rigid_kin.forward_tool(home) @ self.rigid_kin.T_tool_cam, atol=1e-8)
            self.assertIn("D4", (out / "calibration_report.md").read_text())
            image = cv2.imread(str(out / "reprojection_before_after.png"))
            self.assertEqual(image.shape, (760, 960, 3))
            for color in ([0, 255, 0], [0, 0, 255], [255, 255, 0]):
                self.assertTrue(np.any(np.all(image[:40] == color, axis=2)))

    def test_offline_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            run = subprocess.run([sys.executable, "scripts/p1_capture_multipose.py", "--dry-run",
                                  "--out-dir", tmp], check=True, capture_output=True, text=True, cwd=model.ROOT)
            self.assertIn("condition number:", run.stdout)
            plan = json.loads((Path(tmp)/"planned_poses.json").read_text())
            self.assertEqual(len(plan["poses"]), 20)
            self.assertFalse((Path(tmp)/"capture_manifest.json").exists())


class MockCaptureTests(unittest.TestCase):
    def setUp(self):
        self.cfg = load_config()
        self.kin = model.calibration_kinematics(self.cfg)
        self.out = Path(self.enterContext(tempfile.TemporaryDirectory()))
        self.stop = Event()
        self.bus = self.enterContext(patch.object(capture, "SO101ServoBus")).return_value
        self.bus.cfg = self.cfg
        self.move_mock = self.enterContext(patch.object(capture, "move"))
        self.stream = self.enterContext(patch.object(capture, "Gemini305Stream")).return_value
        self.stream.plane_report = PlaneCheck(True, np.array([0., 0., 1.]), 0., 0., 0., .8, .5)
        self.stream.T_base_ext = np.eye(4)
        self.stream.K = np.eye(3)
        self.stream.dist = np.zeros(8)
        self.stream.c_inv_mm = .000049
        self.bus.read_joint_bounds.return_value = self.kin.bounds
        self.bus.open_gripper_percent.return_value = 45.45
        self.pose = np.r_[self.cfg["home_deg"], 45.45]
        self.bus.motor_snapshot.return_value = (self.pose, dict.fromkeys(MOTORS, 2000))
        self.args = SimpleNamespace(frames_per_pose=2, marker_id=0,
                                    marker_size_mm=16., settle_wait_s=0.)
        self.record = dict(idx=1, q_deg=model.probe_pose(self.cfg, self.kin))

    def run_mock(self):
        capture.run_live(self.cfg, self.kin, self.args, dict(poses=[self.record]), self.out, self.stop)

    def manifest(self):
        return json.loads((self.out / "capture_manifest.json").read_text())

    def assert_supervised_recovery(self):
        with self.assertRaisesRegex(RuntimeError, "Supervised recovery required"):
            self.run_mock()
        # 原地张爪和前往探测点，此后禁止追加回程。
        self.assertEqual(self.move_mock.call_count, 2)
        self.bus.disconnect.assert_called_once_with(disable_torque=False)
        manifest = self.manifest()
        self.assertFalse(manifest["returned_home"])
        self.assertTrue(manifest["requires_supervised_recovery"])
        self.assertIn("Supervised recovery required", manifest["error"])

    def test_failed_plane_prevents_connection(self):
        self.stream.plane_report = PlaneCheck(False, np.array([0., 0., 1.]), 0., 0., 5., .8, .5)
        with self.assertRaisesRegex(RuntimeError, "bare-table"):
            self.run_mock()
        self.stream.start.assert_called_once_with(skip_plane_check=False)
        self.bus.connect.assert_not_called()
        manifest = json.loads((self.out / "capture_manifest.json").read_text())
        self.assertFalse(manifest["bare_table_plane_check"]["passed"])

    def test_missing_plane_prevents_connection(self):
        self.stream.plane_report = None
        with self.assertRaisesRegex(RuntimeError, "bare-table"):
            self.run_mock()
        self.bus.connect.assert_not_called()

    def test_stream_start_failure_does_not_move(self):
        self.stream.start.side_effect = RuntimeError("bare table")
        with self.assertRaisesRegex(RuntimeError, "bare table"):
            self.run_mock()
        self.bus.connect.assert_not_called()
        self.move_mock.assert_not_called()

    def test_overload_during_long_move(self):
        def simulate_move(bus, kin, bounds, goal, opening, stop=None):
            if goal[4] == -140.:
                capture.check_health(bus)
                capture.check_health(bus)

        self.move_mock.side_effect = simulate_move
        self.bus.check_servo_health.side_effect = [None, RuntimeError("overload")]
        self.assert_supervised_recovery()
        self.assertIn("overload", self.manifest()["error"])
        self.stream.get_latest_frame.assert_not_called()

    def test_servo_fault_during_frame_wait(self):
        self.bus.check_servo_health.side_effect = [None, RuntimeError("overload")]
        self.stream.get_latest_frame.return_value = None
        now = 10.

        def wait(dt):
            nonlocal now
            now += dt

        with patch.object(capture.time, "monotonic", side_effect=lambda: now), \
             patch.object(self.stop, "wait", side_effect=wait):
            self.assert_supervised_recovery()
        self.assertLess(now, 10.5)
        self.assertIn("overload", self.manifest()["error"])

    def test_bus_timeout_during_capture_does_not_home(self):
        self.stream.get_latest_frame.return_value = (
            np.zeros((800, 1280, 3), np.uint8), np.zeros((800, 1280)), float("inf"))
        self.bus.bus.sync_read.side_effect = TimeoutError("bus timeout")
        self.assert_supervised_recovery()
        self.assertIn("bus timeout", self.manifest()["error"])

    def test_motion_safety_fault_does_not_home(self):
        self.move_mock.side_effect = [None, ValueError("unsafe path")]
        self.assert_supervised_recovery()

    def test_health_failure_before_home(self):
        self.stream.get_latest_frame.side_effect = RuntimeError("Gemini failure")
        self.bus.check_servo_health.side_effect = [None, RuntimeError("overload")]
        self.assert_supervised_recovery()
        self.assertIn("overload", self.manifest()["error"])

    def test_stream_failure_permits_checked_home(self):
        self.stream.get_latest_frame.side_effect = RuntimeError("Gemini failure")
        with self.assertRaisesRegex(RuntimeError, "Gemini failure"):
            self.run_mock()
        self.assertEqual(self.bus.check_servo_health.call_count, 2)
        np.testing.assert_allclose(self.move_mock.call_args.args[3], self.cfg["home_deg"])
        self.assertTrue(self.manifest()["returned_home"])

    def test_frame_timeout_permits_checked_home(self):
        self.stream.get_latest_frame.side_effect = TimeoutError("Gemini timeout")
        with self.assertRaisesRegex(TimeoutError, "Gemini timeout"):
            self.run_mock()
        self.assertEqual(self.bus.check_servo_health.call_count, 2)
        self.assertTrue(self.manifest()["returned_home"])

    def test_failed_return_is_never_retried(self):
        self.move_mock.side_effect = [None, capture.MotionCanceled("operator"),
                                      RuntimeError("bus fault on return")]
        with self.assertRaisesRegex(RuntimeError, "Supervised recovery required"):
            self.run_mock()
        self.assertEqual(self.move_mock.call_count, 3)
        self.bus.disconnect.assert_called_once_with(disable_torque=False)
        self.assertFalse(self.manifest()["returned_home"])
        self.assertTrue(self.manifest()["requires_supervised_recovery"])

    def test_motion_canceled_permits_checked_home(self):
        self.move_mock.side_effect = [None, capture.MotionCanceled("operator"), None]
        with self.assertRaises(capture.MotionCanceled):
            self.run_mock()
        self.bus.check_servo_health.assert_called_once()
        self.assertTrue(self.manifest()["returned_home"])
        self.assertFalse(self.manifest()["requires_supervised_recovery"])

    def test_stop_replans_home_before_disconnect(self):
        events = []

        def simulate_move(bus, kin, bounds, goal, opening, stop=None):
            self.assertEqual(opening, 45.45)
            self.pose[:5] = goal
            if goal[4] == -140.:
                self.stop.set()
                self.assertTrue(stop.is_set())
                raise capture.OperatorCancel()
            if self.stop.is_set():
                self.assertIsNone(stop)
                np.testing.assert_allclose(goal, self.cfg["home_deg"])
                events.append("home")

        self.move_mock.side_effect = simulate_move
        self.bus.check_servo_health.side_effect = lambda: events.append("health")
        self.bus.disconnect.side_effect = lambda **kwargs: events.append("disconnect")
        self.stream.close.side_effect = lambda: events.append("close")
        with self.assertRaises(capture.OperatorCancel):
            self.run_mock()
        self.assertEqual(events, ["health", "home", "disconnect", "close"])
        self.assertTrue(self.manifest()["returned_home"])
        self.assertFalse(self.manifest()["requires_supervised_recovery"])
        self.bus.disconnect.assert_called_once_with(disable_torque=False)

    def test_interrupted_bus_io_even_with_stop_set_does_not_home(self):
        def bus_interrupt(bus, kin, bounds, goal, opening, stop=None):
            if goal[4] == -140.:
                self.stop.set()
                raise InterruptedError("serial EINTR")

        self.move_mock.side_effect = bus_interrupt
        self.assert_supervised_recovery()

    def test_telemetry_overload_during_capture_does_not_home(self):
        self.stream.roi = np.full((800, 1280), 255, np.uint8)
        self.stream.get_latest_frame.return_value = (
            np.zeros((800, 1280, 3), np.uint8), np.zeros((800, 1280), np.float32), float("inf"))
        self.bus.bus.sync_read.side_effect = lambda name, normalize=False: (
            dict.fromkeys(MOTORS, 650) if name == "Present_Load" else dict.fromkeys(MOTORS, 25))
        self.assert_supervised_recovery()
        self.assertIn("overload", self.manifest()["error"].lower())

    def test_partial_roi_marker_rejected(self):
        rgb = np.full((800, 1280, 3), 255, np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, 0, 72)
        rgb[360:432, 600:672] = marker[:, :, None]
        depth = np.full((800, 1280), 345., np.float32)
        roi = np.full((800, 1280), 255, np.uint8)
        roi[355:365, 668:678] = 0
        self.assertIsNone(capture.detect_marker(capture.make_detector(), rgb, depth, roi, 0))

    def test_subpixel_capture_drops_stale_and_duplicate_frames(self):
        rgb = np.full((800, 1280, 3), 255, np.uint8)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        marker = cv2.aruco.generateImageMarker(dictionary, 0, 72)
        rgb[360:432, 600:672] = marker[:, :, None]
        depth = np.zeros((800, 1280), np.float32)
        depth[362:430, 602:670] = 345.
        depth[397:406, 630:640] = 0.
        self.stream.roi = np.full(depth.shape, 255, np.uint8)
        self.stream.get_latest_frame.side_effect = [(rgb, depth, t) for t in (9., 10.1, 10.1, 10.2)]
        self.bus.bus.sync_read.return_value = dict.fromkeys(MOTORS, 23)
        with patch.object(capture.time, "monotonic", return_value=10.):
            self.run_mock()
        data = json.loads((self.out / "pose_01.json").read_text())
        self.assertEqual(data["timestamps_s"], [10.1, 10.2])
        self.assertEqual(data["detected_frames"], 2)
        self.assertEqual(data["depth_mm"], 345.)
        self.assertLess(data["valid_depth_ratio"], 1.)
        self.assertGreater(data["valid_depth_ratio"], .9)
        self.assertEqual(data["telemetry_raw_mean"]["Present_Load"]["gripper"], 23.)
        for ext in ("rgb.png", "overlay.png", "depth.npz"):
            self.assertTrue((self.out / ("pose_01_" + ext)).is_file())
        manifest = json.loads((self.out / "capture_manifest.json").read_text())
        self.assertTrue(manifest["returned_home"])
        self.assertTrue(manifest["bare_table_plane_check"]["passed"])
        self.assertEqual(manifest["status"], "complete")
        self.bus.disconnect.assert_called_once_with(disable_torque=False)


if __name__ == "__main__":
    unittest.main()
