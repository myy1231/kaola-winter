"""Gemini 裸桌自检的多帧可靠度、几何门限和遮挡回归。"""

import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.perception.gemini305_rgbd import (
    BareTableSamples, Gemini305Stream, _backproject, check_bare_table_plane, sample_bare_table,
)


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
    def test_bias_on_unstable_pixels_and_real_tilts(self):
        for width in (848, 1280):
            stream = stream_model(width)
            with self.subTest(width=width):
                stream._check_startup_plane(*table_window(stream, ripple=True))
                report = stream.plane_report
                self.assertGreater(report.initial_normal_error_deg, 1.)
                self.assertLess(report.normal_error_deg, .3)
                self.assertGreater(report.effective_points, .1 * report.roi_points)
                for angle in (-1.1, 1.1):
                    with self.assertRaisesRegex(RuntimeError, "self-check failed"):
                        stream._check_startup_plane(*table_window(stream, angle))
                    self.assertAlmostEqual(stream.plane_report.normal_error_deg, 1.1, places=4)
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
        samples = BareTableSamples(points, z, np.array([0., 5., 120., 1.]))
        np.testing.assert_allclose(samples.quality(), [.2, .5, .5, .12])
        self.assertIsNone(BareTableSamples(points, z[:1], samples.texture_std).quality())

    def test_sparse_median_matches_single_frame_and_excludes_missing_columns(self):
        stream = stream_model()
        frames, bgr = table_window(stream)
        args = (bgr, stream.K, stream.dist, stream.calibration)
        original = sample_bare_table(frames[:1], *args)
        for depth in frames[:7]:
            depth[:] = 0.
        frames[7][:, :320] = np.nan
        bgr[:, 400::2] = 0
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


if __name__ == "__main__":
    unittest.main()
