"""M2.1 悬停起点提取与虚拟控制，单测无需仿真工作树和 MuJoCo。"""

from bisect import bisect_right
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

import numpy as np

from ..config.loader import load_config
from ..core.kinematics import SO101Kinematics
from ..scripts import replay_static_pick as replay


class ReplayPickTest(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = Path(temp.name) / "motion.jsonl"
        self.hover = dict(event="smooth_done", label="M2.1 Initial hover", sent=[1, 2, 3, 4, 5])
        self.sample = dict(event="pick_sample", state="IBVS_TRACK", sample_id=4,
                           joint_deg=[1, 2, 3, 4, 4.5], wrist_mm=[250, 15, 39],
                           gemini_mm=[251, 15, 37], wrist_yaw_deg=0.)

    def write(self, *rows):
        self.path.write_text("".join(json.dumps(row)+"\n" for row in rows), encoding="utf-8")

    def test_pair_first_valid_sample_and_do_not_scan_tail(self):
        self.write(self.sample, self.hover, dict(self.sample, wrist_mm=None), self.sample)
        with self.path.open("a") as f:
            f.write("interrupted later")
        start = replay.read_start(self.path.parent, 3.)
        np.testing.assert_allclose(start.external, [251, 15, 39])
        self.assertFalse(start.yaw_fallback)
        self.assertEqual(start.yaw_deg, 0.)
        self.assertEqual(start.sent[-1], 5)
        self.assertEqual(start.q[-1], 4.5)

    def test_reject_stale_hover_bad_data_and_implicit_missing_yaw(self):
        self.write(self.hover, dict(self.hover, label="M2.1 lift"), self.sample)
        with self.assertRaisesRegex(ValueError, "paired"):
            replay.read_start(self.path, None)
        self.write(self.hover, dict(self.sample, wrist_yaw_deg=None))
        with self.assertRaisesRegex(ValueError, "missing wrist yaw"):
            replay.read_start(self.path, None)
        start = replay.read_start(self.path, 1.728)
        self.assertTrue(start.yaw_fallback)
        self.assertEqual(start.yaw_deg, 1.728)
        self.write(self.hover, dict(self.sample, joint_deg=[0]*4))
        with self.assertRaisesRegex(ValueError, "invalid hover"):
            replay.read_start(self.path, None)

    def test_close_grid_and_handoff_arguments(self):
        for args in (["--close-s", ".801"], ["--close-s", ".2"], ["--jobs", "0"],
                     ["--green-pose", "239", "-85", "38", "12"]):
            with self.subTest(args=args), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as failure:
                replay.main(["log", "--sim-root", "unused", *args])
            self.assertEqual(failure.exception.code, 2)

    def test_ideal_bus_reaches_grasp_and_lift_without_opening_a_port(self):
        cfg = load_config()
        kin = SO101Kinematics(cfg)
        top = np.array([230., -20., 40.])
        q = kin.topdown_ik(top+[0., 0., 65.], 25., 0., seed=np.array([-10., -27., 31., 77., -90.]))
        start = replay.Start("fixture", 1, q, q, top, top, 0., False)

        class Ideal:
            times, angles = [0.], [q]

            def command(self, t, goal):
                self.times.append(t)
                self.angles.append(np.asarray(goal))

            def at(self, t):
                return self.angles[max(0, bisect_right(self.times, t)-1)]

        with patch.object(replay.servo_bus.SO101ServoBus, "connect", side_effect=AssertionError("serial port")):
            machine, events = replay.run_control(cfg, kin, start, Ideal(), replay.PROFILES[0], False)
        self.assertEqual(machine.state.name, "DONE")
        self.assertEqual([e["label"] for e in events if e["event"] == "smooth_done"],
                         ["M2.1 plunge", "M2.1 lift"])
        self.assertTrue(next(e["holding"] for e in events if e["event"] == "pick_grip"))
