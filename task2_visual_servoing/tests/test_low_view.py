"""低位成像、遮挡指标和独立测量回归，全程不打开设备。"""

import importlib.util
import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import observation
from task2_visual_servoing.sim.sensors import Cameras

HAS_MJ = importlib.util.find_spec("mujoco") is not None
LAST_Q = np.array([-35.231, 4.098, 25.013, 67.935, -108.942])


def cameras(profile, backend):
    cfg = load_config()
    cfg["gemini305"]["profile"] = [*profile, 30]
    return Cameras(cfg, SO101Kinematics(cfg), backend, 7, 8.)


class LowViewTest(unittest.TestCase):
    def test_depth_mask_keeps_invalid_pixels_and_near_parts(self):
        cam = cameras((848, 530), "light")
        view = cam.vision
        anchor = np.array([225., 85., 37.6])
        full = view.mask(LAST_Q)
        for value in (0., -1., np.nan):
            invalid = np.full_like(cam.gem.table, value)
            np.testing.assert_array_equal(view.depth_mask(LAST_Q, invalid, anchor), full)
            np.testing.assert_array_equal(view.depth_mask(LAST_Q, invalid, anchor, local=True), full)
        clear = view.depth_mask(LAST_Q, cam.gem.table, anchor)
        self.assertFalse(np.any((full == 0) & (clear != 0)))
        self.assertTrue(np.any((full != 0) & (clear == 0)))
        self.assertTrue(np.any(clear != 0))
        with self.assertRaises(ValueError):
            view.depth_mask(LAST_Q, cam.gem.table, anchor*np.nan)

    def test_observation_tracks_image_and_needs_depth(self):
        cam = cameras((848, 530), "light")
        view = cam.vision
        xyz = np.array([225., 85., 37.6])
        shifted = xyz + [10., 0., 5.]
        rgb, depth, _ = cam.gem.render(None, observation(shifted, 8.), noise=False)
        mask = np.zeros_like(view.roi)
        pose = view.fit(rgb, depth, mask, 4.2, xyz)
        est = view.external(pose, rgb, depth, mask)
        self.assertIsNotNone(est)
        self.assertEqual(est.timestamp_s, 4.2)
        np.testing.assert_allclose(est.center_xyz_base_mm, shifted, atol=1.)
        self.assertGreater(est.mask_area_px, 1000)
        self.assertGreater(est.valid_depth_ratio, .9)
        self.assertIsNone(view.external(pose, rgb, depth*0, mask))
        self.assertIsNone(view.fit(rgb, depth*0, mask, 4.2, xyz))
        self.assertIsNone(view.fit(rgb*0, depth, mask, 4.2, xyz))
        self.assertIsNone(view.fit(rgb, depth, mask+255, 4.2, xyz))


@unittest.skipUnless(HAS_MJ, "optional MuJoCo")
class ForegroundTest(unittest.TestCase):
    def test_static_endpoint_and_guard_faults(self):
        from task2_visual_servoing.scripts.compare_plunge_guards import compare

        report = compare(None, every=200, faults=True)
        base = report["summary"]["top"]
        gated = report["summary"]["adaptive"]
        self.assertEqual(base["accepted"], 1)
        self.assertEqual(gated["accepted"], 2)
        self.assertLess(gated["p95_error_mm"], 1.)
        self.assertEqual(gated["faults"], 46)
        self.assertEqual(gated["missed"], [])
        self.assertFalse(any(row["arm_recovered_px"] for row in report["rows"]))
        self.assertEqual(report["summary"]["bounded"]["accepted"], 2)
        self.assertEqual(report["summary"]["bounded"]["missed"], [])

    def test_full_contour_vetoes_marginal_eight_mm_push(self):
        from task2_visual_servoing.scripts.compare_plunge_guards import frame, measure
        from task2_visual_servoing.scripts.check_plunge_visibility import plunge_samples
        from task2_visual_servoing.sim.scene import Layout

        for profile, noise in (((848, 530), True), ((1280, 800), False)):
            cam = cameras(profile, "solid")
            view = cam.vision
            hover, _, path = plunge_samples(cam.cfg, cam.kin, Layout())
            xyz = np.array([225., 85., 37.6])
            angle = 50.802704
            rgb, depth, _, _ = frame(cam, cam.arm_layer(hover, angle), xyz, Layout(), "static",
                                     np.random.default_rng(7) if noise else None)
            prior = view.fit(rgb, depth, view.mask(hover), 0.).center_xyz_base_mm
            q = dict(path)[277]
            pushed = xyz + np.array([-1., -1., 0.]) * 8/np.sqrt(2.)
            rgb, depth, _, _ = frame(cam, cam.arm_layer(q, angle), pushed, Layout(), "push_8_225",
                                     np.random.default_rng([7, 277, 11]) if noise else None)
            est, _, _, _, source = measure(view, q, 7., rgb, depth, prior)
            self.assertEqual(source, "full")
            self.assertGreater(np.linalg.norm(est["bounded"].center_xyz_base_mm-prior), view.push_limit)
            self.assertLess(np.linalg.norm(est["adaptive"].center_xyz_base_mm-prior), view.push_limit)

    def test_ray_tiles_match_full_roi_and_camera_depth(self):
        for profile in ((848, 530), (1280, 800)):
            with self.subTest(profile=profile):
                cam = cameras(profile, "solid")
                layer = cam.arm_layer(LAST_Q, 50.8)
                full = cam.renderer.layer(cam.data, full=True)
                for name in ("u", "v", "depth_mm", "bgr"):
                    np.testing.assert_array_equal(getattr(layer, name), getattr(full, name))
                rgb, depth, _ = cam.gem.render(None, None, noise=False)
                hidden = layer.composite(rgb, depth)
                self.assertGreater(int(hidden.sum()), 7000)
                self.assertFalse(hidden[cam.gem.roi == 0].any())
                self.assertGreater(int((rgb[hidden, 0] > rgb[hidden, 2]).sum()), 3000)
                front = depth.copy()
                depth[hidden] = 50.
                self.assertFalse(layer.composite(rgb, depth).any())
                self.assertTrue(np.all(depth[hidden] < front[hidden]))
                with self.assertRaises(ValueError):
                    cam.arm_layer(LAST_Q, np.nan)

    def test_depth_foreground_respects_invalid_and_depth_margin(self):
        from task2_visual_servoing.scripts.replay_preclose import compare_depth

        result = compare_depth(np.array([True]*5 + [False]), np.full(6, 330.),
                               np.array([0., np.nan, 300., 280., 319., 250.]),
                               np.array([255., 320., 302., 325., 320., 204.]))
        self.assertEqual(result["valid_px"], 3)
        self.assertEqual(result["iou"], .5)
        self.assertEqual(result["depth_median_abs_mm"], 2.)

    def test_solid_and_holes_block_the_same_target_rays(self):
        target = np.array([225., 85., 37.6])
        stats = []
        for backend in ("solid", "mesh"):
            cam = cameras((848, 530), backend)
            cam.external(.1, target, LAST_Q, LAST_Q)
            stats.append(cam.stats[-1])
        for key in ("blue", "hidden", "masked_visible", "remaining"):
            self.assertEqual(stats[0][key], stats[1][key])
