"""不依赖本机实录的时序、暂停和硬保护回归。"""

from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from unittest.mock import patch

import cv2
import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.control.descent_speed import SpeedReview
from task2_visual_servoing.control.m21_state_machine import ActionType, State
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.core.wrist_stream import WristCameraStream
from task2_visual_servoing.perception.gemini305_rgbd import ExternalCubeEstimate
from task2_visual_servoing.perception.wrist_tracker import WristBlueTracker
from task2_visual_servoing.scripts.compare_ibvs_timing import Plant, read_log, simulate
from task2_visual_servoing.scripts.run_task2_pick_stack import _pick_machine
from task2_visual_servoing.scripts.test_ibvs_sim_offline import render_top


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

    def test_sustained_speed_requires_adjacent_fast_steps(self):
        review = SpeedReview(self.cfg["state_machine"])
        review.seed(0., np.zeros(2))
        # 中间反向低速，第三步与首步同向也不能回抬。
        for t, x, speed in ((.03, .9, 30.), (.06, .45, 15.), (.09, 1.35, 30.)):
            self.assertEqual(review.update(t, t, np.array([x, 0.]), speed), "hold")
        self.assertAlmostEqual(review.trend, 7.5)
        for t in (.12, .15):
            verdict = review.update(t, t, np.array([1.35, 0.]), 0.)
        self.assertEqual(verdict, "pass")
        self.assertEqual(review.last_reason, "resumed")

    def test_consecutive_speed_uses_latest_direction_and_ignores_cache(self):
        # 用四帧窗口隔离方向确认分支。反向后连续两步向左，期间缓存不算新帧。
        cfg = deepcopy(self.cfg["state_machine"])
        cfg["descent_speed_review"]["window_frames"] = 4
        review = SpeedReview(cfg)
        review.seed(0., np.zeros(2))
        for now, stamp, x in ((.03, .03, .9), (.06, .06, 0.), (.08, .06, 0.)):
            self.assertEqual(review.update(now, stamp, np.array([x, 0.]), 30.), "hold")
        self.assertEqual(review.update(.09, .09, np.array([-.9, 0.]), 30.), "retreat")
        self.assertLess(review.trend, review.limit)
        self.assertEqual(review.last_reason, "confirmed_sustained_speed")

    def test_different_clocks_and_pressure_are_reproducible(self):
        opts = dict(seed=7, latency=.081, jitter=.3, quantize=True, bias_deg=.04)
        def run():
            return simulate(self.cfg, [(.070, .004), (.023, .034)], "push", "review", **opts)
        first = run()
        self.assertEqual(first, run())
        self.assertIsNotNone(first["stop_ms"])
        self.assertIsNotNone(first["retreat_ms"])
        self.assertEqual(first["stale_at_apply"], 0)

    def test_wrist_stream_drops_duplicate_frames_and_prevents_restamp(self):
        frame_a = np.full((72, 128, 3), 40, dtype=np.uint8)
        frame_b = frame_a.copy()
        frame_b[20:40, 30:50] = (200, 80, 20)

        class FakeCap:
            def __init__(self, seq):
                self._seq = list(seq)
                self._idx = 0
                self._open = True

            def isOpened(self):
                return self._open

            def set(self, *_):
                return True

            def read(self):
                if self._idx < len(self._seq):
                    item = self._seq[self._idx]
                    self._idx += 1
                    time.sleep(0.01)
                    return True, item.copy()
                time.sleep(0.02)
                return True, self._seq[-1].copy()

            def release(self):
                self._open = False

        with patch("task2_visual_servoing.core.wrist_stream.cv2.VideoCapture",
                   return_value=FakeCap([frame_a, frame_a, frame_a, frame_b])):
            stream = WristCameraStream(0, (128, 72))
            stream.start()
            try:
                f1 = stream.read_latest(0.5)
                self.assertEqual(f1.seq, 1)
                self.assertTrue(np.array_equal(f1.bgr, frame_a))
                f2 = stream.read_latest(0.5)
                self.assertEqual(f2.seq, 2)
                self.assertTrue(np.array_equal(f2.bgr, frame_b))
                with self.assertRaises(TimeoutError):
                    stream.read_latest(0.08)
                self.assertGreaterEqual(stream.duplicate_frames, 2)
            finally:
                stream.close()

    def test_tracker_rejects_restamped_frozen_frame_under_camera_motion(self):
        q0 = self.kin.topdown_ik(np.array([227., -17., 102.6]), 25., None, seed=np.array(self.cfg["home_deg"]))
        q_moved = self.kin.topdown_ik(np.array([227., -17., 99.0]), 25., None, seed=q0)
        point = np.r_[self.kin.forward_tcp(q0)[:2, 3], 37.6]
        img0 = render_top(self.kin, q0, point, self.cfg["image_size"])
        img_moved = render_top(self.kin, q_moved, point, self.cfg["image_size"])
        tracker = WristBlueTracker(self.cfg, self.kin)

        # 静止姿态重复无噪声合成图不得误报。
        for i in range(6):
            obs = tracker.observe(img0, 1.0 + i * 0.033, q0, np.zeros(5), point[2])
            self.assertIsNotNone(obs)
        # 相机已下移 3.6 mm 但画面未变，立即拦截且持续超过 lost_s 也不放行。
        for i in range(10):
            obs = tracker.observe(img0, 1.30 + i * 0.04, q_moved, np.zeros(5), point[2])
            self.assertIsNone(obs)
            self.assertEqual(tracker.velocity_status, "frozen_frame")
        # 画面恢复更新后立刻恢复定位并从首帧重建测速。
        recovered = tracker.observe(img_moved, 1.75, q_moved, np.zeros(5), point[2])
        self.assertIsNotNone(recovered)
        self.assertFalse(recovered.velocity_valid)

    def test_restamp_scenario_stops_immediately_in_closed_loop(self):
        fixed = simulate(self.cfg, [(1 / 30., .002)], "restamp", "review")
        self.assertLessEqual(fixed["restamped_writes"], 1)
        self.assertIn("Descent interrupted", fixed["outcome"])

        measured_like = simulate(self.cfg, [(.063, .025)], "restamp", "review")
        self.assertLessEqual(measured_like["restamped_writes"], 1)
        self.assertIn("Descent interrupted", measured_like["outcome"])

    def test_speed_review_default_enabled_sustained_motion_span_and_config(self):
        self.assertTrue(self.cfg["state_machine"]["descent_speed_review"]["enabled"])
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        self.assertIsInstance(machine.speed_review, SpeedReview)

        # 连续两帧同向超速立即确认回退，即使首帧起动使三帧拟合斜率略低于门限。
        review = SpeedReview(self.cfg["state_machine"])
        review.seed(0.0, np.array([0.0, 0.0]))
        self.assertEqual(review.update(0.06, 0.06, np.array([0.0, 1.6]), 26.7), "hold")
        self.assertEqual(review.status_name(), "pending")
        self.assertEqual(review.update(0.12, 0.12, np.array([0.0, 3.2]), 26.7), "retreat")
        self.assertEqual(review.status_name(), "confirmed")

        # 超过最大跨度时自动丢弃过旧样本，避免长间隔污染趋势。
        review.reset()
        review.fit(0.0, np.array([0.0, 0.0]))
        review.fit(0.20, np.array([0.0, 0.1]))
        self.assertIsNone(review.fit(0.40, np.array([0.0, 0.2])))
        self.assertEqual(len(review.samples), 2)

        # 配置校验拒绝非法参数并兼容缺省旧配置。
        raw_cfg = json.loads((Path(__file__).resolve().parents[1] / "config" / "task2.json").read_text(encoding="utf-8"))
        with TemporaryDirectory() as temp:
            path = Path(temp) / "task2.json"
            legacy = deepcopy(raw_cfg)
            legacy["state_machine"].pop("descent_speed_review", None)
            path.write_text(json.dumps(legacy), encoding="utf-8")
            loaded = load_config(path)
            self.assertTrue(loaded["state_machine"]["descent_speed_review"]["enabled"])

            for bad_field, bad_val in (
                ("enabled", "yes"),
                ("window_frames", 2),
                ("confirm_timeout_s", 0.5),
                ("resume_speed_mm_s", 30.0),
                ("max_sample_span_s", 0.05),
            ):
                broken = deepcopy(raw_cfg)
                broken["state_machine"]["descent_speed_review"][bad_field] = bad_val
                path.write_text(json.dumps(broken), encoding="utf-8")
                with self.assertRaisesRegex(ValueError, "descent_speed_review"):
                    load_config(path)

    def test_pregrasp_waits_for_new_trend_and_full_dwell_after_velocity_loss(self):
        q = self.kin.topdown_ik(np.array([227., -17., 62.6]), 25., None, seed=np.array(self.cfg["home_deg"]))
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 37.6]
        frame = render_top(self.kin, q, point, self.cfg["image_size"])
        tracker = WristBlueTracker(self.cfg, self.kin, yolo_gate=False)
        ext = ExternalCubeEstimate(point, point[2], 1700, .98, .98, (0, 0, 45, 45), 1.)
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine.state = State.IBVS_DESCENT
        machine.z_top_mm, machine._descent_z = point[2], 62.6
        machine._descent_anchor, machine._descent_external = point[:2], point
        machine._last_descent_velocity_s = .97
        machine.speed_review.seed(.97, point[:2])
        # 首张仅重建差分基线。1.06 到 1.20 的间隔超过稳定期，但只有两个有效样本。
        for t in (1., 1.06, 1.10, 1.14, 1.18, 1.20, 1.24, 1.30, 1.36, 1.38):
            if t not in (1.10, 1.14, 1.18):
                obs = tracker.observe(frame, t, q, np.zeros(5), point[2])
            action = machine.step(t, q, np.zeros(5), obs, replace(ext, timestamp_s=t))
            if t == 1.:
                self.assertEqual(action.kind, ActionType.HOLD)
            elif t < 1.38:
                self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
            if t == 1.20:
                self.assertIsNone(machine.speed_review.trend)
                self.assertIsNone(machine._stable_since)
            if t == 1.24:
                self.assertAlmostEqual(machine._stable_since, t)
        self.assertEqual(action.kind, ActionType.EXECUTE_GRASP)
        self.assertAlmostEqual(machine.last_speed_review.trend, 0.)

    def test_final_ready_requires_trend_speed_settled(self):
        q = self.kin.topdown_ik(np.array([227., -17., 62.6]), 25., None, seed=np.array(self.cfg["home_deg"]))
        point = np.r_[self.kin.forward_tcp(q)[:2, 3], 37.6]
        frame = render_top(self.kin, q, point, self.cfg["image_size"])
        tracker = WristBlueTracker(self.cfg, self.kin)
        obs = tracker.observe(frame, 1.0, q, np.zeros(5), point[2])
        obs = replace(obs, orientation_valid=True, velocity_valid=True, target_speed_mm_s=5.0)
        ext = ExternalCubeEstimate(point, point[2], 1700, .98, .98, (0, 0, 45, 45), 1.0)
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False)
        machine.state = State.IBVS_DESCENT
        machine.z_top_mm = point[2]
        machine._descent_z = 62.6
        machine._descent_anchor = point[:2].copy()
        machine._descent_external = point.copy()
        machine._last_descent_velocity_s = 0.96
        machine.speed_review.fit(0.92, point[:2] - np.array([1.2, 0.0]))
        machine.speed_review.fit(0.96, point[:2] - np.array([0.4, 0.0]))
        action = machine.step(1.0, q, np.zeros(5), obs, ext)
        self.assertEqual(action.kind, ActionType.STREAM_JOINTS)
        self.assertGreater(machine.speed_review.trend, machine.cfg["settle_speed_mm_s"])
        self.assertIsNone(machine._stable_since)
