"""Gemini 裸桌自检的多帧可靠度、几何门限和遮挡回归。"""

from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.perception.gemini305_rgbd import (
    BareTableSamples, Gemini305Stream, _backproject, check_bare_table_plane, sample_bare_table,
)
from task2_visual_servoing.scripts import check_green_cube_rgbd, replay_bare_table, run_task2_pick_stack


def stream_model(width=848):
    cfg = load_config()
    height = {848: 530, 1280: 800}[width]
    cfg["gemini305"]["profile"] = [width, height, 30]
    stream = Gemini305Stream(cfg)
    model = stream.cfg["offline_camera_models"][f"{width}x{height}"]
    stream.K, stream.dist = np.array(model["K"]), np.array(model["dist"])
    return stream


def table_window(stream, tilt_deg=0., height_mm=0., *, ripple=False):
    """从封板相机光线与已知平面求交。只填入生产采样网格上的像素。"""
    shape = (stream.height, stream.width)
    select = np.zeros(shape, bool)
    select[::4, ::4] = True
    rays = _backproject(np.ones(shape), select, stream.K, stream.dist)
    transform = stream.T_base_ext
    ref = stream.calibration["bare_table_plane_rgb_cam"]
    slope = np.tan(np.deg2rad(tilt_deg))
    # 在 base X=300 mm 处转动整张桌面。另令部分低质量像素沿 X 有系统偏差。
    noisy = np.zeros(len(rays), bool)
    if ripple:
        noisy = (np.arange(len(rays)) % 3 != 0)
    slopes = slope + noisy * np.tan(np.deg2rad(1.8))
    offsets = ref["offset_mm"] - height_mm - slopes * (transform[0, 3] - 300.)
    z = -offsets / (rays @ transform[2, :3] - slopes * (rays @ transform[0, :3]))
    frames = []
    for delta in [-4.] * 7 + [0.] + [4.] * 7:
        depth = np.zeros(shape, np.float32)
        depth[select] = z + delta * noisy
        frames.append(depth)
    return frames, np.full((*shape, 3), 180, np.uint8)


class BareTableTest(unittest.TestCase):
    def test_table_height_uses_this_window_and_the_reference_normal(self):
        cfg = load_config()
        stream = stream_model()
        get_z = run_task2_pick_stack._pick_table_z_mm
        with self.assertRaisesRegex(RuntimeError, "passing bare-table"):
            get_z(cfg, None)
        for shift in (-2., 1.35, 0.):
            stream._check_startup_plane(*table_window(stream, height_mm=shift))
            table = get_z(cfg, stream.plane_report)
            self.assertAlmostEqual(table, cfg["geometry"]["table_z_mm"] + shift, places=3)
        stream._check_startup_plane(*table_window(stream, tilt_deg=.6))
        report = stream.plane_report
        self.assertAlmostEqual(get_z(cfg, report), cfg["geometry"]["table_z_mm"] - report.offset_error_mm)
        with self.assertRaisesRegex(RuntimeError, "self-check failed"):
            stream._check_startup_plane(*table_window(stream, height_mm=3.2))
        with self.assertRaisesRegex(RuntimeError, "passing bare-table"):
            get_z(cfg, stream.plane_report)

    def test_bias_on_unstable_pixels_and_real_tilts(self):
        for width in (848, 1280):
            stream = stream_model(width)
            with self.subTest(width=width):
                stream._check_startup_plane(*table_window(stream, ripple=True))
                report = stream.plane_report
                self.assertGreater(report.initial_normal_error_deg, 1.)
                self.assertLess(report.normal_error_deg, .3)
                self.assertGreater(report.effective_points, .1 * report.roi_points)
                for angle in (-1.1, -1.01, 1.01, 1.1):
                    with self.subTest(angle=angle):
                        with self.assertRaisesRegex(RuntimeError, "self-check failed"):
                            stream._check_startup_plane(*table_window(stream, angle))
                        self.assertAlmostEqual(stream.plane_report.normal_error_deg, abs(angle), places=4)
                        self.assertEqual(stream.plane_report.failed_checks, ("normal",))
                for height in (-3.1, 3.1):
                    with self.assertRaisesRegex(RuntimeError, "self-check failed"):
                        stream._check_startup_plane(*table_window(stream, height_mm=height))
                    self.assertIn("offset", stream.plane_report.failed_checks)
                    self.assertAlmostEqual(stream.plane_report.offset_error_mm, -height, places=4)

    def test_temporal_quality_ignores_holes_and_caps_texture(self):
        z = np.array([[400., 400., 400., 400.], [400., 401., 401., 0.], [400., 399., 399., np.nan],
                      [400., 400., 400., 400.], [400., 401., 401., 400.]])
        points = np.tile([0., 0., 400.], (4, 1))
        samples = BareTableSamples(points, z, np.array([0., 5., 9., 1.]))
        np.testing.assert_allclose(samples.quality(), [.2, .5, .5, .12])
        self.assertIsNone(BareTableSamples(points, z[:1], samples.texture_std).quality())

    def test_edge_distance_uses_camera_rays_across_depth_steps(self):
        z = np.array([360., 400., 400., 400., 400.])
        points = np.c_[z * [0., .035, .04, .055, .07], np.zeros(len(z)), z]
        samples = BareTableSamples(points, np.tile(z, (15, 1)), np.array([25., 5., 5., 5., 5.]))
        np.testing.assert_allclose(samples.quality(), [.01, .01, .01, .505, 1.])

    def test_thin_border_on_flat_and_over_limit_planes(self):
        x, y = np.meshgrid(np.arange(-100, 101, 4), np.arange(-100, 101, 4))
        x, y = x.ravel(), y.ravel()
        # 右侧薄框高 3 mm，只有一列高反差，邻列同样稳定且比桌面纹理强。
        texture = np.where(x == 88, 25., np.where(x >= 80, 5., 1.))
        for tilt in (0., -1.1, -1.05, 1.05, 1.1):
            with self.subTest(tilt=tilt):
                z = 400. + x * np.tan(np.deg2rad(tilt)) + 3. * (x >= 80)
                points = np.c_[x, y, z]
                samples = BareTableSamples(points, np.tile(z, (15, 1)), texture)
                report = check_bare_table_plane(points, [0, 0, -1], 400., point_quality=samples.quality())
                self.assertEqual(report.roi_points, len(points))
                self.assertAlmostEqual(report.normal_error_deg, abs(tilt), delta=.05)
                self.assertEqual(report.failed_checks, ("normal",) if tilt else ())
                self.assertEqual(report.passed, tilt == 0.)

    def test_sparse_median_matches_single_frame_and_excludes_missing_columns(self):
        stream = stream_model()
        frames, bgr = table_window(stream)
        args = (bgr, stream.K, stream.dist, stream.calibration)
        original = sample_bare_table(frames[:1], *args)
        for depth in frames[:7]:
            depth[:] = 0.
        frames[7][:, :320] = np.nan
        bgr[:, 400::2] = 164  # 灰度标准差约 8，达到纹理上限但不触发边缘降权。
        samples = sample_bare_table(frames, *args)
        self.assertLess(len(samples.points_cam_mm), len(original.points_cam_mm))
        self.assertEqual(samples.depth_mm.shape, (15, len(samples.points_cam_mm)))
        np.testing.assert_allclose(samples.depth_mm[-1], samples.points_cam_mm[:, 2])
        self.assertAlmostEqual(samples.quality().max(), 8/15)
        self.assertAlmostEqual(samples.quality().min(), .2*8/15)
        with self.assertRaisesRegex(ValueError, "aligned"):
            sample_bare_table(frames, bgr[1:], stream.K, stream.dist, stream.calibration)

    def test_quality_cannot_erase_occlusion_or_concentrate_on_one_patch(self):
        x, y = np.meshgrid(np.arange(50), np.arange(50))
        points = np.c_[x.ravel(), y.ravel(), np.full(x.size, 390.)]
        quality = np.ones(len(points))
        quality[100:] = 1e-4
        with self.assertRaisesRegex(ValueError, "span a plane"):
            check_bare_table_plane(points, [0, 0, -1], 390., point_quality=quality)
        np.random.default_rng(14).shuffle(quality)
        result = check_bare_table_plane(points, [0, 0, -1], 390., point_quality=quality)
        self.assertFalse(result.passed)
        self.assertIn("effective_points", result.failed_checks)
        occluded = np.vstack([points, points - [0, 0, 40], points - [0, 0, 80]])
        result = check_bare_table_plane(occluded, [0, 0, -1], 390., z_span_mm=(369., 491.),
                                        point_quality=np.repeat([1., .01, .01], len(points)))
        self.assertAlmostEqual(result.inlier_ratio, 1/3)
        self.assertIn("inlier_ratio", result.failed_checks)
        self.assertIn("initial_inlier_ratio", result.failed_checks)
        for invalid in (np.zeros(len(points)), np.ones(len(points)-1), np.full(len(points), np.nan)):
            with self.assertRaisesRegex(ValueError, "quality"):
                check_bare_table_plane(points, [0, 0, -1], 390., point_quality=invalid)

    def test_archive_reproduces_pass_failure_and_empty_window(self):
        stream = stream_model()
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "rejected.npz"
            with self.assertRaisesRegex(RuntimeError, "self-check failed"):
                stream._check_startup_plane(*table_window(stream, 1.2), save_plane=path)
            original = stream.plane_report
            with self.assertRaises(FileExistsError):
                stream._check_startup_plane(*table_window(stream), save_plane=path)
            accepted = Path(tmp) / "accepted.npz"
            stream._check_startup_plane(*table_window(stream, ripple=True), save_plane=accepted)
            empty = Path(tmp) / "empty.npz"
            with self.assertRaisesRegex(ValueError, "Too few valid points"):
                stream._check_startup_plane([np.zeros((530, 848), np.float32)] * 15, save_plane=empty)
            with (patch.object(Gemini305Stream, "start", side_effect=AssertionError("opened camera")),
                  patch.object(replay_bare_table, "load_config", side_effect=AssertionError("current calibration")),
                  redirect_stdout(StringIO()) as out):
                self.assertEqual(replay_bare_table.main([str(accepted)]), 0)
                self.assertEqual(replay_bare_table.main([str(path), str(empty)]), 1)
            good, bad, missing = [json.loads(line)["bare_table_check"] for line in out.getvalue().splitlines()]
            self.assertTrue(good["passed"])
            self.assertEqual(bad["normal_error_deg"], original.normal_error_deg)
            self.assertEqual(bad["failed_checks"], ["normal"])
            self.assertFalse(missing["passed"])
            self.assertIn("Too few valid points", missing["error"])

    def test_recorded_window_is_not_depth_corrected_twice(self):
        stream = stream_model()
        frames, bgr = table_window(stream, ripple=True)
        stream._check_startup_plane(frames, bgr)
        with tempfile.TemporaryDirectory() as tmp:
            for i, depth in enumerate(frames):
                # 文件名跨位数，必须按数值排序。
                tick = 10**9 * (i + 1)
                np.savez_compressed(Path(tmp) / f"{tick}.npz", timestamp_s=i+1., depth_mm=depth, bgr=bgr)
            with redirect_stdout(StringIO()) as out:
                self.assertEqual(replay_bare_table.main([tmp]), 0)
            row, = json.loads(out.getvalue())["window_checks"]
            self.assertEqual(row["normal_error_deg"], stream.plane_report.normal_error_deg)
            self.assertEqual(row["offset_error_mm"], stream.plane_report.offset_error_mm)
            np.savez(Path(tmp) / "2.npz", timestamp_s=1., depth_mm=frames[0], bgr=bgr)
            with redirect_stderr(StringIO()) as err:
                self.assertEqual(replay_bare_table.main([tmp]), 1)
            self.assertIn("timestamp", err.getvalue())

    def test_plane_only_requires_check_and_does_not_diagnose_cubes(self):
        stream = stream_model()
        stream._check_startup_plane(*table_window(stream))
        with (patch.object(check_green_cube_rgbd, "Gemini305Stream") as factory,
              patch.object(check_green_cube_rgbd, "_diagnose", side_effect=AssertionError("cube check")),
              redirect_stdout(StringIO()) as out, redirect_stderr(StringIO())):
            factory.return_value.plane_report = stream.plane_report
            for flags in (["--skip-plane-check"], ["--offline-image", "x", "y"], ["--save", "cube.png"]):
                with self.assertRaises(SystemExit):
                    check_green_cube_rgbd.main(["--plane-only", *flags])
            factory.assert_not_called()
            self.assertEqual(check_green_cube_rgbd.main(["--plane-only", "--save-plane", "test.npz"]), 0)
            factory.return_value.start.assert_called_once_with(skip_plane_check=False, save_plane=Path("test.npz"))
            factory.return_value.close.assert_called_once()
            self.assertTrue(json.loads(out.getvalue())["bare_table_check"]["passed"])

    def test_failed_startup_before_observe_or_stack_blocks_arm_and_preserves_evidence(self):
        runner = run_task2_pick_stack
        stream = stream_model()
        frames, bgr = table_window(stream, 1.2)

        def reject(**kwargs):
            stream._check_startup_plane(frames, bgr, save_plane=kwargs["save_plane"])

        with (tempfile.TemporaryDirectory() as tmp,
              patch.object(runner, "Gemini305Stream", return_value=stream),
              patch.object(stream, "start", side_effect=reject),
              patch.object(runner, "SO101ServoBus") as bus, patch.object(runner, "WristCameraStream") as wrist):
            path = Path(tmp) / "startup_plane.npz"
            for mode in (["--pick-only", "--observe-samples", "1", "--motion-log", str(Path(tmp) / "log")],
                         ["--m22-only"]):
                with self.subTest(mode=mode):
                    args = runner._arguments([*mode, "--save-plane", str(path)])
                    with self.assertRaisesRegex(RuntimeError, "self-check failed"):
                        runner._run_live(load_config(), None, args)
                    wrist.assert_not_called()
                    bus.assert_not_called()
                    self.assertFalse(replay_bare_table._archive(path)["bare_table_check"]["passed"])
                    path.unlink()

    def test_failed_plane_at_observation_pose_saves_evidence_and_blocks_pick(self):
        runner = run_task2_pick_stack
        cfg = load_config()
        kin = runner.SO101Kinematics(cfg)
        stream = stream_model()
        frames, bgr = table_window(stream, 1.2)

        def reject(**kwargs):
            stream._check_startup_plane(frames, bgr, save_plane=kwargs["save_plane"])

        with (tempfile.TemporaryDirectory() as tmp, redirect_stdout(StringIO()),
              patch.object(runner, "Gemini305Stream", return_value=stream),
              patch.object(stream, "start", side_effect=reject),
              patch.object(runner, "SO101ServoBus") as bus, patch.object(runner, "WristCameraStream"),
              patch.object(runner, "_run_pick") as pick):
            path = Path(tmp) / "startup_plane.npz"
            args = runner._arguments(["--pick-only", "--no-yolo-gate", "--save-plane", str(path)])
            arm = bus.return_value
            arm.read_joint_bounds.return_value = kin.bounds
            arm.motor_snapshot.return_value = np.r_[cfg["home_deg"], 45.], {"gripper": 2150}
            with self.assertRaisesRegex(RuntimeError, "self-check failed"):
                runner._run_live(cfg, kin, args)
            arm.move_smooth_to.assert_not_called()
            arm.hold_current_pose.assert_called_once()
            pick.assert_not_called()
            self.assertFalse(replay_bare_table._archive(path)["bare_table_check"]["passed"])


if __name__ == "__main__":
    unittest.main()
