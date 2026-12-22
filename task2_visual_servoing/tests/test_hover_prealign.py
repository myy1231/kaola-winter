"""初始悬停并行转腕。仅离线检查选边、回退和实录配对。"""

import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import numpy as np

from ..config.loader import load_config
from ..control.m21_state_machine import ActionType, State
from ..core.kinematics import SO101Kinematics
from ..perception.gemini305_rgbd import ExternalCubeEstimate
from ..scripts.compare_hover_prealign import read_hover
from ..scripts.run_task2_pick_stack import _arguments, _pick_machine


class HoverPrealignTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.q = np.asarray(cls.cfg["home_deg"])

    def acquire(self, yaw, visible=lambda *_: True, *, xy=(250., 80.), stamp=1.):
        machine = _pick_machine(self.cfg, self.kin, self.kin.bounds, False, table_z_mm=-2.4)
        machine.hover_visible = visible
        ext = ExternalCubeEstimate(np.r_[xy, 37.6], 37.6, 1700, .99, .9, (0, 0, 45, 45), stamp, yaw)
        action = machine.step(1., self.q, np.zeros(5), None, ext)
        return machine, action

    def test_nearest_square_edge_preserves_position_and_still_requires_tracking(self):
        for yaw in (0., 45., 135., -45.):
            machine, move = self.acquire(yaw)
            self.assertEqual(move.hover_prealign, "applied")
            self.assertEqual(move.kind, ActionType.SMOOTH_MOVE)
            self.assertEqual(move.target_source, "external")
            np.testing.assert_allclose(move.target_xy_mm, [250., 80.])
            np.testing.assert_allclose(self.kin.forward_tcp(move.q_deg)[:3, 3], [250., 80., 102.6], atol=.1)
            self.assertLess(abs(machine.controller.roll_error_for_yaw(move.q_deg, yaw)), .1)
            self.assertLess(abs(move.q_deg[4] - self.q[4]), 25.)
            machine.complete_action(4., move, True)
            self.assertEqual(machine.state, State.IBVS_TRACK)

    def test_off_missing_small_ambiguous_or_stale(self):
        self.assertTrue(_arguments(["--pick-only"]).hover_prealign)
        self.assertTrue(_arguments([]).hover_prealign)
        self.assertFalse(_arguments(["--pick-only", "--no-hover-prealign"]).hover_prealign)
        for flags in (["--init-only"], ["--m22-only"], ["--dry-run"],
                      ["--pick-only", "--observe-samples", "1", "--motion-log", "log"]):
            self.assertFalse(_arguments(flags).hover_prealign)
        self.assertTrue(_arguments(["--pick-only", "--track-only", "--hover-prealign"]).hover_prealign)
        _, original = self.acquire(45., None)
        for yaw in (None, np.nan, 30., 65.):
            _, move = self.acquire(yaw)
            np.testing.assert_array_equal(move.q_deg, original.q_deg)
        _, stale = self.acquire(45., stamp=0.)
        self.assertEqual(stale.kind, ActionType.HOLD)

    def test_rejected_path_keeps_original_and_cancel_replans(self):
        visible = Mock(side_effect=[True, True, False])
        machine, move = self.acquire(45., visible)
        self.assertEqual(move.hover_prealign, "clearance_or_view")
        self.assertEqual(visible.call_count, 3)
        np.testing.assert_array_equal(move.q_deg, self.acquire(45., None)[1].q_deg)
        machine.complete_action(2., move, False, interrupted=True)
        self.assertEqual(machine.state, State.ACQUIRE_HOVER)
        self.assertAlmostEqual(machine._ik(np.array([250., 80., 102.6]), self.q)[4], self.q[4])

    def test_candidate_failure_or_far_pitch_returns_original(self):
        original = self.kin.topdown_ik

        def fail_yaw(target, tilt, yaw, **kwargs):
            if yaw is not None:
                raise ValueError("Unreachable roll")
            return original(target, tilt, yaw, **kwargs)

        with patch.object(self.kin, "topdown_ik", fail_yaw):
            _, rejected = self.acquire(45.)
        self.assertEqual(rejected.hover_prealign, "unsafe_ik")
        _, far = self.acquire(4., xy=(316., 139.))
        self.assertEqual(far.hover_prealign, "pitch_margin")
        np.testing.assert_array_equal(far.q_deg, self.acquire(4., None, xy=(316., 139.))[1].q_deg)

    def test_pair_successful_attempt_only(self):
        decision = dict(event="pick_decision", action="SMOOTH_MOVE", reason="Initial hover")
        sample = dict(event="pick_sample", state="ACQUIRE_HOVER")
        done = dict(event="smooth_done", label="M2.1 Initial hover")
        track = dict(event="pick_sample", state="IBVS_TRACK", wrist_mm=[250, 80, 38], wrist_yaw_deg=0.)
        rows = [dict(sample, sample_id=1), decision, dict(sample, sample_id=2), decision, done, track]
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "motion.jsonl"
            path.write_text("".join(json.dumps(row) + "\n" for row in rows))
            self.assertEqual(read_hover(path), (rows[2], done, track))
