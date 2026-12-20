"""时间、原始深度与目标读数隔离。合成小样本不需要相机或本机日志。"""

from dataclasses import replace
import importlib.util
from pathlib import Path
import unittest
from unittest.mock import patch

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.sim.recorded_rgbd import Recording

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None
if HAS_MUJOCO:
    from task2_visual_servoing.scripts.align_recorded_rgbd import alignment_scores
    from task2_visual_servoing.scripts.check_held_projection import pixel_score
    from task2_visual_servoing.scripts.replay_recorded_transport import (
        PHASES, compare_held, endpoint, recorded_reference)
    from task2_visual_servoing.sim.visibility import box_depth


class CaptureTest(unittest.TestCase):
    def setUp(self):
        frames = [dict(time=a, color_device_us=b) for a, b in
                  ((1., 5000000), (1.12, 5100000), (1.2, 5200000))]
        self.cap = Recording("test", Path("."), 45, [], frames, np.array([1., 1.2]),
                             np.array([[0]*5, [2]*5]), (), .1, .0001)

    def test_device_offsets_and_interpolation(self):
        np.testing.assert_allclose(self.cap.clock_offsets(), [0., .02, 0.], atol=1e-10)
        np.testing.assert_allclose(self.cap.joints(1.08), [.8]*5)
        with self.assertRaises(ValueError):
            self.cap.joints(.95)
        with self.assertRaises(ValueError):
            replace(self.cap, frames=self.cap.frames[::-1]).clock_offsets()

    @patch("task2_visual_servoing.sim.recorded_rgbd.cv2.imread")
    def test_raw_depth_shift_applied_once(self, read):
        raw = np.zeros((800, 1280), np.uint16)
        raw[5, 4] = 5000
        read.return_value = raw
        depth = self.cap.depth(dict(depth_file="depth.png"), (np.array([5, 6]), np.array([4, 4])))
        np.testing.assert_allclose(depth, [1/(1/500+.0001), 0.])
        read.return_value = raw.astype(float)
        with self.assertRaises(ValueError):
            self.cap.depth(dict(depth_file="not_raw.png"))


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class ReplayTest(unittest.TestCase):
    def test_box_depth_is_optical_z_and_handles_parallel_slabs(self):
        rays = np.array([[0., 0., 1.], [.2, 0., 1.], [0., 0., -1.], [0., 1., 0.]])
        center = np.array([0., 0., 100.])
        np.testing.assert_allclose(box_depth(np.zeros(3), rays, center, np.eye(3), 20.), [80., 80., 0., 0.])
        for x, expected in [(20., 80.), (20.1, 0.)]:
            z = box_depth(np.array([x, 0., 0.]), rays[:1], center, np.eye(3), 20.)
            self.assertEqual(z[0], expected)

    def test_image_score_does_not_reward_hidden_pixels_or_depth_holes(self):
        mask = np.ones((18, 20), bool)
        known = mask.copy()
        known[:, :5] = False
        depth = np.full(mask.shape, 505.)
        predicted = np.where(known, 500., 0.)
        depth[3, 7] = 0.
        score = pixel_score(mask, depth, predicted, known)
        self.assertEqual(score["iou"], 1.)
        self.assertEqual(score["depth_mm"], 5.)
        self.assertIsNone(pixel_score(mask, depth*0, predicted, known)["depth_mm"])
        self.assertIsNone(pixel_score(mask, depth, predicted, ~mask)["iou"])

    def test_only_valid_depth_enters_match(self):
        mask = np.array([True, True, True, True])
        obs = np.array([True, True, True, False])
        scores = alignment_scores(mask, obs, np.full(4, 500.), np.array([0., 490., 480., 700.]))
        np.testing.assert_allclose(scores, [2/3, 1/3])

    def test_no_feedback_leakage_and_no_extrapolated_lift(self):
        cfg = load_config()
        kin = SO101Kinematics(cfg)
        rows = []
        for i, phase in enumerate(list(PHASES)[:4]):
            for j in range(10):
                rows.append(dict(step=phase, elapsed_s=4.+len(rows)*.0251, joints_deg=cfg["home_deg"],
                                 present_ticks={"gripper": 2146 if i < 2 else 1814},
                                 goal_gripper_percent=45.45 if i < 2 else 21.83))
        ref, start, _, indices = recorded_reference(kin, rows, 45, .001)
        self.assertEqual(start, 4.)
        self.assertEqual(ref.phases[-1], ("lift", indices[-1]))
        for row in rows[20:]:
            row["present_ticks"]["gripper"] = 1500
        other = recorded_reference(kin, rows, 45, .001)[0]
        np.testing.assert_array_equal(ref.target, other.target)
        with self.assertRaises(ValueError):
            recorded_reference(kin, rows[:-10], 45, .001)
        with self.assertRaises(ValueError):
            recorded_reference(kin, rows[:11]+rows[16:], 45, .001)

    def test_normal_and_yaw_are_scored_separately(self):
        score = endpoint({"center_mm": [5, 7, 17.6], "yaw_deg": -12.}, {"xy_yaw": [2, 3, 77.]})
        self.assertAlmostEqual(score["error_mm"], 5.)
        self.assertAlmostEqual(score["yaw_error_deg"], 1.)
        samples = {3: ([2., 0., 10.], [0., 0., 1.])}
        obs = dict(t_s=2.003, index=10, center_mm=[3., 0., 10.], up=[1., 0., 0.])
        report, = compare_held(samples, [dict(observations=[obs], frames=2, lag_ms=60)], .001, 2.)
        self.assertAlmostEqual(report["median_center_mm"], 1.)
        self.assertAlmostEqual(report["median_normal_deg"], 90.)
