"""仅在含已提交 P0 的离线工作树中运行跨版本对照。"""

import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.scripts.compare_mujoco_timing import P0

ROOT = Path(__file__).resolve().parents[2]


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "optional MuJoCo")
class TimingTest(unittest.TestCase):
    def test_rgbd_must_detect_image_and_cannot_reuse_truth(self):
        from unittest.mock import patch
        from task2_visual_servoing.sim.sensors import Cameras

        cfg = load_config()
        kin = SO101Kinematics(cfg)
        q = kin.topdown_ik(np.array([225., 85., 102.6]), 25., 8., seed=np.array(cfg["home_deg"]))
        target = np.array([225., 85., 37.6])
        camera = Cameras(cfg, kin, "mesh", 7, 8.)
        ext = camera.external(.1, target, q, q)
        self.assertIsNotNone(ext)
        self.assertEqual(ext.timestamp_s, .1)
        self.assertFalse(np.shares_memory(target, ext.center_xyz_base_mm))
        self.assertGreater(np.linalg.norm(target-ext.center_xyz_base_mm), .01)
        # 保留真值与反馈、抹去图像，观测必须丢失。
        background = camera.gem.render(None, None, noise=False)
        with patch.object(camera.gem, "render", return_value=background):
            self.assertIsNone(camera.external(.2, target, q, q))
        self.assertEqual(camera.stats[-1]["remaining"], 0)

    def test_archived_pick_stream_and_faults(self):
        if not shutil.which("git") or subprocess.run(
                ["git", "cat-file", "-e", P0], cwd=ROOT, capture_output=True).returncode:
            self.skipTest("P0 commit unavailable")
        result = subprocess.run(
            [sys.executable, "-B", "-E", "-m", "task2_visual_servoing.scripts.compare_mujoco_timing",
             "--scenario", "write_stall", "--scenario", "push", "--scenario", "restamp", "--mesh"],
            cwd=ROOT, capture_output=True, text=True, timeout=180)
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report["parameters"]["revision"], P0)
        self.assertEqual(len(report["results"]), 9)
        for pair in report["comparisons"]:
            self.assertTrue(pair["same_outcome"] and pair["same_trace"] and pair["same_writes"], pair)
        for row in report["results"]:
            self.assertIsNotNone(row["entered_s"])
            if row["scenario"] == "write_stall":
                self.assertEqual(row["vetoes"], 1)
                veto, = [r for r in row["writes"] if not r["sent"]]
                self.assertIsNone(veto["sent_deg"])
                self.assertIn("expired", veto["veto"])
                self.assertEqual(row["outcome"], "FINAL_GRASP")
            elif row["scenario"] == "push":
                self.assertIn("interrupted", row["outcome"])
                self.assertIsNotNone(row["first_stop_ms"])
                self.assertGreaterEqual(row["extra_down_mm"], 0.)
            else:
                self.assertIn("frozen_frame", [r["wrist_velocity_status"] for r in row["trace"]])
                self.assertTrue(any(p["frozen"] for p in row["restamp_motion"]))
                self.assertNotEqual(row["outcome"], "FINAL_GRASP")

    def test_recorded_plant_reaches_hover_and_checks_stream_freshness(self):
        if not shutil.which("git") or subprocess.run(
                ["git", "cat-file", "-e", P0], cwd=ROOT, capture_output=True).returncode:
            self.skipTest("P0 commit unavailable")
        profile = ROOT/"task2_visual_servoing/sim/data/encoder_response_20261220.json"
        result = subprocess.run(
            [sys.executable, "-B", "-E", "-m", "task2_visual_servoing.scripts.compare_mujoco_timing",
             "--scenario", "static", "--scenario", "duplicate", "--response", str(profile), "--feedforward"],
            cwd=ROOT, capture_output=True, text=True, timeout=180)
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads(result.stdout)
        self.assertEqual(report["parameters"]["response"], json.loads(profile.read_text())["model"])
        self.assertTrue(all(pair["same_trace"] and pair["same_writes"] for pair in report["comparisons"]))
        for row in report["results"]:
            if row["scenario"] == "static":
                self.assertEqual(row["outcome"], "FINAL_GRASP")
            else:
                self.assertGreater(row["duplicates"], 0)
                self.assertIn("interrupted", row["outcome"])

    def test_low_plunge_separates_occlusion_and_mask_failures(self):
        from task2_visual_servoing.scripts.check_plunge_visibility import inspect_plunge

        cases = inspect_plunge()["cases"]
        self.assertEqual(cases["light_no_fk"]["rejected"], 0)
        self.assertEqual(cases["mesh_no_fk"]["first_rejected"]["reason"], "shift")
        for name in ("light_fk", "mesh_fk"):
            failure = cases[name]["first_rejected"]
            self.assertEqual(failure["reason"], "no_detection")
            self.assertAlmostEqual(failure["tcp_z_mm"], 32.78, places=2)
        last = cases["mesh_fk"]["rows"][-1]
        self.assertEqual(last["blue"], last["remaining"] + last["hidden"] + last["masked_visible"])
        # 板背位于支架外侧，独立于标定光心。保留对外形遮挡与 FK 的双重检查。
        self.assertAlmostEqual(last["blue"] - last["hidden"], 560, delta=3)
        self.assertAlmostEqual(last["remaining"], 117, delta=3)
        self.assertLess(last["remaining"], .1*last["blue"])
