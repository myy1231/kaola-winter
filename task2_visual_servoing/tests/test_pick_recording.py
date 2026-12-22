"""只读采集和诊断记录，测试时不打开设备。"""
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

from ..scripts import run_task2_pick_stack as runner
from ..scripts.check_pick_recording import audit
from ..core.wrist_stream import WristFrame
from ..perception.gemini305_rgbd import DetectionFrame, Gemini305Stream, PartialCubeObservation
from ..scripts.replay_pick_rgb import _observations


class RecordingTests(unittest.TestCase):
    def setUp(self):
        self.cfg = runner.load_config()
        self.kin = runner.SO101Kinematics(self.cfg)
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.log = self.root / "motion.jsonl"

    def observe(self, failure=False, compare=False, partial=None):
        args = runner._arguments(["--pick-only", "--observe-samples", "8" if compare else "2", "--no-yolo-gate",
                                  "--compare-frames" if compare else "--sync-frames", "--motion-log", str(self.log)])
        arm = Mock()
        arm.read_joint_bounds.return_value = self.kin.bounds
        arm.motor_snapshot.return_value = (np.r_[self.cfg["home_deg"], 45.], {"gripper": 2150})
        now = time.monotonic()
        bgr = np.ones((4, 6, 3), np.uint8)
        wrist = Mock()
        wrist.read_latest.side_effect = ([None] * self.cfg["camera_warmup_frames"] +
                                         [WristFrame(bgr, now, 1, 30.), RuntimeError("disconnect")
                                          if failure else TimeoutError()])
        if compare:
            wrist.read_latest.side_effect = ([None] * self.cfg["camera_warmup_frames"] +
                                             [WristFrame(bgr, now - 0.01 + i * 0.001, i, 30.) for i in range(8)])
        gemini = Mock()
        gemini.plane_report = Mock(passed=True, offset_error_mm=.9)
        frame = DetectionFrame(bgr, None, bgr[:, :, 0], now, partial)
        gemini.get_latest_detection.return_value = (None, frame)
        with (patch.object(runner, "Gemini305Stream", return_value=gemini),
              patch.object(runner, "WristCameraStream", return_value=wrist),
              patch.object(runner, "SO101ServoBus", return_value=arm),
              patch.object(runner.WristBlueTracker, "observe", return_value=None),
              patch.object(runner.M21StateMachine, "step") as step):
            if failure:
                with self.assertRaisesRegex(RuntimeError, "disconnect"):
                    runner._run_live(self.cfg, self.kin, args)
            else:
                self.assertEqual(runner._run_live(self.cfg, self.kin, args), 0)
            step.assert_not_called()
            gemini.start.assert_called_once_with(pick_rgb=True)
            gemini.resume_rgbd.assert_not_called()
        allowed = {"connect", "disconnect", "read_joint_bounds", "motor_snapshot",
                   "set_pose_listener", "check_servo_health", "open_gripper_percent"}
        self.assertFalse({call[0] for call in arm.method_calls} - allowed)
        arm.disconnect.assert_called_once()
        rows = [json.loads(line) for line in self.log.read_text().splitlines()]
        table, = [e for e in rows if e["event"] == "pick_table"]
        self.assertAlmostEqual(table["table_z_mm"], -3.3)
        self.assertAlmostEqual(table["center_z_mm"], 16.7)
        self.assertAlmostEqual(table["top_z_mm"], 36.7)
        self.assertAlmostEqual(table["clearance_z_mm"], .6)
        self.assertTrue(all(e["tracking_top_z_mm"] == table["top_z_mm"]
                            for e in rows if e["event"] == "pick_sample"))
        rows[0].update(image_size=[6, 4], profile=[6, 4, 30])
        self.save(rows)
        return rows

    def save(self, rows):
        self.log.write_text("".join(json.dumps(row) + "\n" for row in rows))

    def test_observe_and_reuse_missing_target_frame(self):
        rows = self.observe()
        samples = [row for row in rows if row["event"] == "pick_sample"]
        self.assertEqual(len(samples), 2)
        self.assertIsNone(samples[1]["raw_bmp"])
        self.assertTrue(audit(self.root)["paired"])
        self.assertEqual(samples[0]["gemini_npz"], samples[1]["gemini_npz"])
        with np.load(samples[0]["gemini_npz"]) as data:
            self.assertEqual(float(data["timestamp_s"]), samples[0]["gemini_frame_s"])
            np.testing.assert_array_equal(data["robot_mask"], 1)
            self.assertNotIn("depth_mm", data)
        # 旧记录没有模式字段，仍须具备真实深度，不能把丢字段误判成纯彩色。
        self.assertEqual(rows[0].pop("gemini_mode"), "rgb")
        self.save(rows)
        self.assertEqual(audit(self.root)["issues"], {"gemini_bad_file": 1})
        frame = DetectionFrame(np.ones((4, 6, 3), np.uint8), np.full((4, 6), 321.4, np.float32),
                               np.ones((4, 6), np.uint8), samples[0]["gemini_frame_s"])
        runner._GeminiFrames.save(samples[0]["gemini_npz"], frame)
        self.assertTrue(audit(self.root)["paired"])
        rows[0]["gemini_mode"] = "rgb"
        self.save(rows)
        self.assertFalse(audit(self.root)["paired"])

    def test_partial_observation_is_recorded_and_replayed_once(self):
        partial = PartialCubeObservation(np.array([230., 0., 36.7]), 5., .8, .75)
        rows = self.observe(partial=partial)
        for row in (r for r in rows if r["event"] == "pick_sample"):
            self.assertIsNone(row["gemini_mm"])
            self.assertIsNone(row["gemini_s"])
            self.assertEqual(row["gemini_partial_mm"], [230., 0., 36.7])
            self.assertEqual(row["gemini_partial_rmse_px"], .8)
        report = _observations(self.root, Mock(return_value=partial))
        self.assertEqual(report["frames"], 1)
        self.assertEqual(report["partial_on_logged_misses"], 1)
        self.assertEqual(report["replay_full"], 0)
        self.assertTrue(audit(self.root)["paired"])

    def test_observe_failure_never_brakes_or_commands(self):
        self.assertEqual(self.observe(True)[-1]["event"], "error")

    def test_control_audits_plunge_images_and_successful_write_intervals(self):
        rows = self.observe()
        rows[0]["observe_samples"] = None
        for r in rows.copy():
            if r["event"] == "observe_end":
                r.update(event="pick_decision", decision_s=r["completed_s"], action="STREAM_JOINTS")
                rows.append(dict(event="pick_stream", sample_id=r["sample_id"], completed_s=r["decision_s"], sent=True))
        sample = next(r for r in rows if r["event"] == "pick_sample")
        guard = {k: sample[k] for k in ("gemini_frame_s", "gemini_npz", "gemini_queue_full")}
        guard.update(event="pick_plunge_guard", gemini_s=guard["gemini_frame_s"])
        rows.append(guard)
        self.save(rows)
        report = audit(self.log)
        self.assertTrue(report["paired"])
        self.assertEqual(report["stats"]["plunge_guards"], 1)
        self.assertEqual(report["stream_intervals"], 1)
        self.assertGreater(report["stream_interval_ms"]["p50"], 0.)
        guard["gemini_s"] += .1
        self.save(rows)
        self.assertEqual(audit(self.log)["issues"], {"gemini_mismatch": 1})

    def test_post_lift_frames_need_depth_even_after_rgb_tracking(self):
        rows = self.observe()
        path = self.root / "gemini" / "lift.npz"
        rows.append(dict(event="pick_post_lift_frame", gemini_frame_s=13., gemini_npz=str(path),
                         gemini_queue_full=False))
        self.save(rows)
        for depth in (None, np.full((4, 6), 335., np.float32)):
            runner._GeminiFrames.save(path, DetectionFrame(np.ones((4, 6, 3), np.uint8), depth,
                                                          np.ones((4, 6), np.uint8), 13.))
            report = audit(self.log)
            self.assertEqual(report["stats"]["post_lift_frames"], 1)
            self.assertEqual(report["issues"], {"gemini_bad_file": 1} if depth is None else {})

    def test_compare_checks_only_enabled_cycles_and_excludes_boundaries(self):
        rows = self.observe(compare=True)
        samples = [row for row in rows if row["event"] == "pick_sample"]
        self.assertEqual([row["sample_id"] for row in samples if row["raw_bmp"]], [3, 4, 5, 6])
        report = audit(self.root)
        self.assertTrue(report["paired"], report)
        self.assertEqual(report["stage_ms"]["joints"]["n"], 8)
        self.assertNotIn("yolo", report["stage_ms"])
        self.assertAlmostEqual(report["cycle_hz"], 7/(samples[-1]["cycle_s"]-samples[0]["cycle_s"]), places=3)
        self.assertEqual(report["comparison"]["n_off"], 2)
        self.assertEqual(report["comparison"]["n_on"], 2)
        self.assertEqual(report["files"], {"wrist": 4, "gemini": 1})

    def test_audit_detects_missing_files_interpolation_and_duplicates(self):
        rows = self.observe()
        first = next(r for r in rows if r["event"] == "pick_sample")
        Path(first["raw_bmp"]).unlink()
        first["q_image_deg"][0] += 1
        first["gemini_s"] = first["gemini_frame_s"] + 0.1
        first["queue_full"] = True
        rows.append(next(r for r in rows if r["event"] == "observe_end"))
        self.save(rows)
        report = audit(self.root)
        self.assertFalse(report["paired"])
        self.assertEqual(set(report["issues"]), {"wrist_bad_file", "interpolation", "gemini_mismatch",
                                                 "queue_full", "duplicate_event"})

    def test_control_requires_one_write_result_per_stream_only(self):
        rows = self.observe()
        rows[0]["observe_samples"] = None
        for r in rows:
            if r["event"] == "observe_end":
                r.update(event="pick_decision", decision_s=r["completed_s"],
                         action="STREAM_JOINTS" if r["sample_id"] == 1 else "HOLD")
        self.save(rows)
        self.assertEqual(audit(self.log)["issues"], {"stream": 1})
        rows.append(dict(event="pick_stream", sample_id=1, completed_s=time.monotonic(), sent=False))
        self.save(rows)
        self.assertTrue(audit(self.log)["paired"])

    def test_detection_frame_tracks_processed_frame_and_invalidates_on_pose_gap(self):
        stream = Gemini305Stream(self.cfg)
        stamp = time.monotonic()
        stream.enable_robot_exclusion(self.kin)
        stream.update_robot_pose(stamp, self.cfg["home_deg"])
        bgr = np.zeros((4, 6, 3), np.uint8)
        depth = np.zeros((4, 6), np.float32)
        mask = np.ones((4, 6), np.uint8)
        stream.K = stream.dist = stream.roi = None

        def read():
            stream._stop.set()
            return bgr, depth, stamp

        with (patch.object(stream, "_read_frame", side_effect=read),
              patch.object(stream, "_robot_exclusion_mask", return_value=(True, mask)),
              patch("task2_visual_servoing.perception.gemini305_rgbd.detect_blue_cube_from_rgbd", return_value=None)):
            stream._capture()
        stream._latest_frame = (bgr.copy(), depth.copy(), stamp + .02)
        cube, frame = stream.get_latest_detection()
        self.assertIsNone(cube)
        self.assertIs(frame.bgr, bgr)
        self.assertIs(frame.robot_mask, mask)
        self.assertEqual(frame.timestamp_s, stamp)
        stream.update_robot_pose(stamp + 1., self.cfg["home_deg"])
        self.assertEqual(stream.get_latest_detection(), (None, None))

    def test_compare_cannot_launch_a_motion_run(self):
        import io
        from contextlib import redirect_stderr
        for flags in ([], ["--observe-samples", "0"], ["--observe-samples", "9"],
                      ["--observe-samples", "8", "--track-only"], ["--observe-samples", "8", "--dry-run"]):
            with self.subTest(flags=flags), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
                runner._arguments(["--pick-only", "--compare-frames", "--motion-log", str(self.log), *flags])

    def test_save_frames_alias_matches_sync_frames(self):
        import io
        from contextlib import redirect_stderr
        args = runner._arguments(["--pick-only", "--save-frames", "--motion-log", str(self.log)])
        self.assertTrue(args.sync_frames)
        with redirect_stderr(io.StringIO()), self.assertRaises(SystemExit):
            runner._arguments(["--pick-only", "--save-frames"])

    def test_save_failure_does_not_block_and_is_reported(self):
        import io
        from contextlib import redirect_stderr
        with patch.object(runner.cv2, "imwrite", return_value=False), redirect_stderr(io.StringIO()):
            self.observe()
        report = audit(self.log)
        self.assertFalse(report["paired"])
        self.assertEqual(report["issues"]["wrist_writer"], 1)
        self.assertEqual(report["issues"]["wrist_bad_file"], 1)
