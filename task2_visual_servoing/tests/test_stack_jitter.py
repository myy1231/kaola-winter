"""Regression checks for offline stacked-cube jitter diagnosis."""

from dataclasses import asdict
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from ..config.loader import load_config
from ..perception import cube_model_rgbd as model
from ..scripts.test_task2_pbvs_sim_offline import GeminiRenderer, observation
from ..sim.stack_jitter import depth_control, jitter, median_depth, read_frames, trace_window


class TestStackJitter(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.cam = GeminiRenderer(cls.cfg)
        cls.camera = cls.cam.K, cls.cam.dist, cls.cam.T_base_ext, cls.cam.roi

    def test_square_wrap_and_missing_pairs(self):
        self.assertIsNone(jitter([]))
        pairs = [[[1, 0, 40, 89.5], [2, 0, 80, .5]], [[1, 0, 39, .5], [2, 1, 81, 89.5]]]
        report = jitter(pairs)
        self.assertAlmostEqual(report["green"]["yaw_span_deg"], 1.)
        self.assertAlmostEqual(report["relative"]["yaw_std_deg"], 1.)
        self.assertEqual(report["relative"]["z_span_mm"], 2.)
        self.assertEqual(report["relative"]["xy_span_mm"], 1.)

    def test_depth_majority_and_current_holes(self):
        z = np.array([[1, 0, np.nan, 0], [2, 4, 0, 8], [3, 6, 4, 9], [80, 8, 6, np.inf]], np.float32)
        frames = [(None, row, i) for i, row in enumerate(z)]
        np.testing.assert_array_equal(median_depth(frames), [2.5, 6., 0., 0.])
        self.assertEqual(depth_control(frames)[0][1][1], 0.)
        self.assertEqual(depth_control(frames)[1][1][1], 6.)
        self.assertTrue(np.isnan(z[0, 2]))

    def test_capture_checks(self):
        K, dist, T, roi = self.camera
        shape = (2, *roi.shape)
        inputs = dict(bgr=np.zeros((*shape, 3), np.uint8), corrected_depth_mm=np.ones(shape, np.float32),
                      K=K, dist=dist, T=T, roi=roi, monotonic_s=[1., 2.])
        with TemporaryDirectory() as temp:
            path = Path(temp)/"static.npz"
            np.savez(path, **inputs)
            frames, _ = read_frames(path, self.cfg)
            self.assertEqual(frames[0][1][0, 0], 1.)
            for bad in (dict(monotonic_s=[1., 1.]), dict(K=K*2), dict(corrected_depth_mm=np.ones((2, 1, 1)))):
                np.savez(path, **(inputs | bad))
                with self.assertRaises(ValueError):
                    read_frames(path, self.cfg)

    def test_trace_does_not_change_verification_or_fill_missing_blue(self):
        green = observation([308., -16., 37.6], 3.)
        blue = observation([308., -16., 77.6], 3.)
        frames = [self.cam.render(green, b, stamp=i/30., noise=False)
                  for i, b in enumerate([blue, None, blue])]
        fit = model.fit_cube_pose_rgbd
        ref = model.verify_stacked_cubes_rgbd(frames, *self.camera, self.cfg, locked_green=green)
        result = trace_window(frames, self.camera, self.cfg, green)
        self.assertIs(model.fit_cube_pose_rgbd, fit)
        self.assertEqual(result["verification"], asdict(ref))
        self.assertEqual(ref.paired_frames, 2)
        self.assertIsNone(result["pairs"][1])

    def test_window_median_can_hide_last_frame_motion(self):
        green = observation([308., -16., 37.6], 3.)
        top = np.array([308., -16., 77.6])
        ray = top - self.cam.origin
        moved = top + ray*(10./ray[2])
        n = self.cfg["m22_stack"]["state_machine"]["verify_frames"]
        frames = [self.cam.render(green, observation(moved if i == n-1 else top, 3.),
                                  stamp=i/30., noise=False) for i in range(n)]
        raw, filtered = [model.verify_stacked_cubes_rgbd(batch, *self.camera, self.cfg, locked_green=green)
                         for batch in (frames, depth_control(frames))]
        self.assertEqual(raw.paired_frames, n)
        self.assertFalse(raw.passed)
        self.assertTrue(filtered.passed, "Re-evaluate this counterexample if the verifier changes")
