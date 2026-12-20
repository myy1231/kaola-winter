"""Paired observations must use recorded time, depth and mask, even after moving the run."""
import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.scripts.replay_sync_low_view import replay, paired_samples
from task2_visual_servoing.scripts.test_task2_pbvs_sim_offline import observation
from task2_visual_servoing.sim.sensors import Cameras


class SyncReplayTest(unittest.TestCase):
    def setUp(self):
        root = TemporaryDirectory()
        self.addCleanup(root.cleanup)
        self.root = Path(root.name)
        cfg = load_config()
        self.profile = cfg["gemini305"]["profile"]
        self.view = Cameras(cfg, SO101Kinematics(cfg), "light", 7, 0.)
        self.rgb, self.depth, _ = self.view.gem.render(
            None, observation(np.array([317.71, 140.30, 37.6]), 2.21), noise=False)

    def run_folder(self, name, mask=0, age=.05, timestamp=1., duplicate=False):
        folder = self.root / name
        (folder / "gemini").mkdir(parents=True)
        robot = np.full(self.depth.shape, mask, np.uint8)
        np.savez(folder / "gemini" / "1000000000.npz", bgr=self.rgb, depth_mm=self.depth.astype(np.float32),
                 robot_mask=robot, timestamp_s=timestamp)
        row = dict(event="pick_sample", sample_id=1, gemini_npz="/original/1000000000.npz",
                   gemini_frame_s=1., gemini_s=None, gemini_mm=None, read_end_s=1.+age,
                   joint_deg=[-34.59, -33.10, 17.85, 84.88, -95.96], tcp_mm=[225, 85, 90], wrist_mm=None, state="IBVS_TRACK")
        rows = [dict(event="pick_recording", profile=self.profile), row]
        if duplicate:
            rows += [dict(row, sample_id=2), dict(row, sample_id=3, gemini_npz=None)]
        (folder / "motion.jsonl").write_text("".join(json.dumps(r)+"\n" for r in rows))
        return folder

    def test_deduplicate_and_preserve_recorded_mask(self):
        ref = self.run_folder("reference")
        blocked = self.run_folder("blocked", mask=255, duplicate=True)
        result = replay(ref, [blocked])["runs"]["blocked"]
        self.assertEqual(result["repeated_ids"], [2])
        self.assertEqual(result["unpaired_ids"], [3])
        self.assertEqual(result["summary"]["log_matches"], 1)
        for key in ("top", "contour", "unseeded", "retry2"):
            self.assertEqual(result["summary"][key]["status"], {"missing": 1})

    def test_reject_stale_observation_and_mismatched_time(self):
        ref = self.run_folder("reference")
        result = replay(ref, [self.run_folder("stale", age=.4)])
        for key in ("top", "contour", "unseeded", "retry2"):
            self.assertEqual(result["summary"][key]["status"], {"invalid": 1})
        with self.assertRaisesRegex(ValueError, "Invalid paired"):
            replay(ref, [self.run_folder("bad", timestamp=.99)])
        with self.assertRaisesRegex(ValueError, "distinct"):
            replay(ref, [ref])

    def test_independent_holdout(self):
        report = replay(self.run_folder("reference"), [self.run_folder("visible")])
        self.assertEqual(report["matched"]["frames"], 1)
        self.assertEqual(report["by_tcp_z_mm"]["90-95"]["frames"], 1)
        for key in ("top", "contour", "unseeded", "retry2"):
            self.assertEqual(report["summary"][key]["status"], {"within": 1})

    @unittest.skipUnless(importlib.util.find_spec("mujoco"), "optional MuJoCo")
    def test_render_measures_synthetic_frame_independently(self):
        from task2_visual_servoing.scripts.render_logged_descent import render

        ref = self.run_folder("static")
        report = replay(ref, [self.run_folder("holdout")])
        fit = Path(__file__).resolve().parents[1] / "sim/data/empty_jaw_20261220.json"
        sample = dict(event="descent", joint_deg=[-34.59, 24.57, -24.79, 73.80, -113.45],
                      tcp_mm=[317., 136., 75.], sample_id=277, gemini_mm=[0., 0., 0.])
        (self.root / "motion.jsonl").write_text(json.dumps(sample))
        result = render(report, ref, self.root, json.loads(fit.read_text()))
        self.assertTrue(result["synthetic"])
        self.assertEqual(len(result["rows"]), 1)
        self.assertEqual(result["rows"][0]["top"]["status"], "within")

    def test_reject_profile_change(self):
        with self.assertRaisesRegex(ValueError, "No matching"):
            paired_samples(self.run_folder("wrong"), [1280, 800, 30])
