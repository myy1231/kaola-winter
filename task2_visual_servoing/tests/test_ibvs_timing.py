"""不依赖本机实录的时序、暂停和硬保护回归。"""

from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import cv2
import numpy as np

from ..config.loader import load_config
from ..control.descent_speed import SpeedReview
from ..control.m21_state_machine import ActionType, State
from ..core.kinematics import SO101Kinematics
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..perception.wrist_tracker import WristBlueTracker
from ..scripts.compare_ibvs_timing import Plant, read_log, simulate
from ..scripts.run_task2_pick_stack import _pick_machine
from ..scripts.test_ibvs_sim_offline import render_top


class TimingTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cv2.setNumThreads(1)
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)

    def test_exposure_precedes_command(self):
        plant = Plant(np.zeros(5))
        plant.command(.06, np.ones(5))
        plant.command(.10, np.full(5, 2.))
        np.testing.assert_array_equal(plant.at(.055), np.zeros(5))
        np.testing.assert_allclose(plant.at(.098), 1-np.exp(-1))
        self.assertGreater(plant.at(.15)[0], 1.)

    def test_interval_order_reset_and_cache(self):
        rows = [dict(event="descent", wrist_dt_s=dt, wrist_age_s=.01, wrist_mm=[x, 0., 40.],
                     speed_mm_s=v) for dt, x, v in
                [(None, 0., None), (.1, .1, 1.), (0., .1, 1.), (.02, .7, 30.),
                 (.17, 10., None), (.04, 10., 0.)]]
        with TemporaryDirectory() as temp:
            path = Path(temp) / "motion.jsonl"
            path.write_text("\n".join(map(json.dumps, rows)))
            cadence, report = read_log(path, self.cfg["state_machine"])
        self.assertEqual([x[0] for x in cadence], [.1, .02, .17, .04])
        self.assertEqual(report["windows"], 1)
        self.assertEqual(report["peaks"][0]["review"], "hold")

    def test_hold_requires_new_stable_frames_and_expires(self):
        review = SpeedReview(self.cfg["state_machine"])
        xy = np.zeros(2)
        self.assertEqual(review.update(1., 1., xy, 26.), "hold")
        self.assertEqual(review.update(1.02, 1., xy, 0.), "hold")
        self.assertEqual(review.update(1.04, 1.04, xy, 0.), "hold")
        self.assertEqual(review.update(1.08, 1.08, xy, 0.), "pass")
        review.update(2., 2., xy, 30.)
        self.assertEqual(review.update(2.26, 2.26, xy, 0.), "retreat")

    def test_review_never_overrides_gemini_or_vision_fault(self):
        q = self.kin.topdown_ik(np.array([227., -17., 90.]), 25., None, seed=np.array(self.cfg["home_deg"]))
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 37.6]
        frame = render_top(self.kin, q, point, self.cfg["image_size"])
        tracker = WristBlueTracker(self.cfg, self.kin)
        obs = tracker.observe(frame, 1., q, np.zeros(5), point[2])
        obs = replace(obs, orientation_valid=True, velocity_valid=True, target_speed_mm_s=31.)
        ext = ExternalCubeEstimate(point, point[2], 1700, .98, .98, (0, 0, 45, 45), 1.)
        for next_obs, next_ext in ((replace(obs, partial_occlusion=True), ext), (None, ext),
                                   (obs, replace(ext, center_xyz_base_mm=point+[8., 0., 0.])),
                                   (replace(obs, velocity_valid=False), ext)):
            machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
            machine.speed_review = SpeedReview(machine.cfg)
            machine.state = State.IBVS_DESCENT
            machine.z_top_mm = point[2]
            machine._descent_anchor = point[:2].copy()
            machine._descent_external = point.copy()
            machine._last_descent_velocity_s = .98
            self.assertEqual(machine.step(1., q, np.zeros(5), obs, ext).kind, ActionType.HOLD)
            self.assertIsNotNone(machine.speed_review.pending_since)
            self.assertEqual(machine.step(1.05, q, np.zeros(5), next_obs, next_ext).kind, ActionType.SMOOTH_MOVE)
            self.assertIsNone(machine.speed_review.pending_since)

    def test_closed_loop_slow_push_stops_before_confirmation(self):
        results = [simulate(self.cfg, [(1/30, .002)], "slow", policy) for policy in ("instant", "review")]
        self.assertIsNotNone(results[0]["stop_ms"])
        self.assertEqual(results[0]["stop_ms"], results[1]["stop_ms"])
        self.assertLessEqual(results[1]["stop_ms"], results[1]["retreat_ms"])
        self.assertLessEqual(results[1]["extra_down_mm"], results[0]["extra_down_mm"])

    def test_inference_timeout_vetoes_write(self):
        result = simulate(self.cfg, [(1/30, .002)], "static", "review", compute=.14)
        self.assertGreater(result["write_vetoes"], 0)
        self.assertGreater(result["skipped"], 0)
        self.assertNotEqual(result["outcome"], "FINAL_GRASP")

    def test_spike_in_both_estimates_needs_independent_confirmation(self):
        review = SpeedReview(self.cfg["state_machine"])
        for t in (0., .033):
            self.assertEqual(review.update(t, t, np.zeros(2), 0.), "pass")
        self.assertEqual(review.update(.066, .066, np.array([2., 0.]), 60.), "hold")
        self.assertGreater(review.trend, 25.)
        self.assertEqual(review.update(.099, .099, np.zeros(2), 60.), "hold")
        self.assertEqual(review.update(.132, .132, np.zeros(2), 0.), "hold")
        self.assertEqual(review.update(.165, .165, np.zeros(2), 0.), "pass")

    def test_different_clocks_and_pressure_are_reproducible(self):
        opts = dict(seed=7, latency=.081, jitter=.3, quantize=True, bias_deg=.04)
        def run():
            return simulate(self.cfg, [(.070, .004), (.023, .034)], "push", "review", **opts)
        first = run()
        self.assertEqual(first, run())
        self.assertIsNotNone(first["stop_ms"])
        self.assertIsNotNone(first["retreat_ms"])
        self.assertEqual(first["stale_at_apply"], 0)
