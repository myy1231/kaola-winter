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
from ..scripts import replay_wrist_descent as wrist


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
                     ["--green-pose", "239", "-85", "38", "12"], ["--near-grid"], ["--from-plunge", "--sweep"]):
            with self.subTest(args=args), redirect_stderr(io.StringIO()), self.assertRaises(SystemExit) as failure:
                replay.main(["log", "--sim-root", "unused", *args])
            self.assertEqual(failure.exception.code, 2)

    def test_pregrasp_pairs_only_consecutive_confirmed_stream_and_descent(self):
        goal = dict(event="stream", sent=self.hover["sent"])
        stream = dict(event="pick_stream", sent=True, sample_id=3)
        sample = dict(self.sample, event="descent", gemini_mm=None)
        plunge = dict(event="pick_plunge", sample_id=4)
        self.write(goal, stream, sample, plunge, dict(event="freeze"),
                   goal, dict(stream, sample_id=11), dict(sample, sample_id=12), dict(plunge, sample_id=12))
        starts = replay.read_plunges(self.path.parent, None)
        self.assertEqual([s.sample_id for s in starts], [4, 12])
        self.assertTrue(all(s.from_plunge for s in starts))
        self.assertIsNone(starts[0].external)
        np.testing.assert_allclose(starts[0].sent, self.hover["sent"])
        for bad in (dict(event="freeze"), dict(stream, sample_id=2), dict(stream, sent=False), stream):
            self.write(goal, stream, bad, sample, plunge)
            with self.assertRaisesRegex(ValueError, "unpaired"):
                replay.read_plunges(self.path, None)
        self.write(self.hover, self.sample)
        with self.assertRaisesRegex(ValueError, "no recorded"):
            replay.read_plunges(self.path, None)

    def test_pregrasp_runs_real_motion_with_measured_wrist_without_rendering_or_streaming(self):
        cfg = load_config()
        kin = SO101Kinematics(cfg)
        q = np.array([-35.82418, 24.04396, -17.49451, 69.23077, -49.53846])
        tcp = kin.forward_tcp(q)[:3, 3]
        blue = np.array([322.354, 148.325, float(tcp[2] - cfg["state_machine"]["pregrasp_clearance_mm"])])
        start = replay.Start("191214", 338, q, q, blue, None, 70.505, False, from_plunge=True)

        class Ideal:
            def command(self, t, goal):
                self.q = np.asarray(goal)

            def at(self, t):
                return self.q

        with (patch.object(replay, "render_top", side_effect=AssertionError("unexpected render")),
              patch.object(replay.servo_bus.SO101ServoBus, "connect", side_effect=AssertionError("serial port"))):
            machine, events = replay.run_control(cfg, kin, start, Ideal(), replay.PROFILES[0], False)
        self.assertEqual(machine.state.name, "DONE")
        self.assertEqual([e["label"] for e in events if e["event"] == "smooth_done"],
                         ["M2.1 pre_tilt", "M2.1 plunge", "M2.1 lift"])

    def test_near_grid_starts_at_hover_with_green_away_from_blue(self):
        starts = list(replay.near_grid())
        self.assertEqual(len(starts), 48)
        self.assertEqual(len({s.source for s in starts}), len(starts))
        cfg = load_config()
        kin = SO101Kinematics(cfg)
        for start in starts:
            with self.subTest(source=start.source):
                self.assertTrue(start.source.startswith("synthetic/"))
                self.assertGreater(np.linalg.norm(start.blue[:2] - start.contact_green[:2]), 120.)
                np.testing.assert_allclose(start.q, start.sent)
                target = start.blue + [0., 0., cfg["state_machine"]["hover_offset_mm"]]
                np.testing.assert_allclose(kin.forward_tcp(start.q)[:3, 3], target, atol=1.)

    def test_recorded_attempts_keep_incomplete_tail_separate(self):
        descent = dict(self.sample, event="descent")
        self.write(self.sample, descent, dict(event="pick_plunge"), self.sample, descent, descent,
                   dict(event="error", type="KeyboardInterrupt"))
        attempts = list(wrist.segments(self.path))
        self.assertEqual([(len(h), len(d), recorded) for h, d, recorded in attempts],
                         [(1, 1, True), (1, 2, False)])
        with self.assertRaisesRegex(ValueError, "no paired exposure"):
            cfg = load_config()
            wrist.replay_segment(cfg, SO101Kinematics(cfg), False, self.path.parent, *attempts[0])

    def test_recorded_images_use_exposure_pose_and_only_first_plan(self):
        cfg = load_config()
        kin = SO101Kinematics(cfg)
        top = np.array([230., -20., 40.])
        q = kin.topdown_ik(top+[0., 0., 25.], 25., 0., seed=np.array([-10., -27., 31., 77., -90.]))
        image = replay.render_top(kin, q, top, cfg["image_size"])
        anchor = dict(self.sample, joint_deg=q.tolist(), wrist_mm=top.tolist(), joint_s=0.)
        rows = [dict(anchor, event="descent", sample_id=i+4, raw_bmp=f"/old/machine/{i}.bmp",
                     q_image_deg=q.tolist(), dq_image_rad_s=[0.]*5, receive_s=i*.04,
                     joint_s=i*.04+.001, read_end_s=i*.04+.002) for i in range(1, 10)]
        with patch.object(wrist.cv2, "imread", return_value=image) as read:
            data = wrist.replay_segment(cfg, kin, False, self.path.parent, [anchor], rows, True)
        self.assertEqual(read.call_args_list[0].args[0], str(self.path.parent / "wrist/1.bmp"))
        self.assertEqual(read.call_count, len(rows))
        self.assertEqual(data["actions"]["EXECUTE_GRASP"], 1)
        self.assertLess(data["first"]["sample_id"], rows[-1]["sample_id"])
        # 同一腕图，锚点有效而末段 Gemini 偏移 6 mm（超 5.0 mm 门限），必须由生产门卫中止。
        anchor.update(tracking_top_z_mm=40., read_end_s=.002, gemini_s=0., gemini_mm=top.tolist(),
                      gemini_yaw_deg=0., gemini_shift_margin_mm=1., confidence=.95)
        for row in rows:
            row.update(gemini_mm=(top + [6., 0., 0.]).tolist(), gemini_s=row["receive_s"],
                       gemini_yaw_deg=0., gemini_shift_margin_mm=1., confidence=.95)
        with patch.object(wrist.cv2, "imread", return_value=image):
            dual = wrist.replay_segment(cfg, kin, False, self.path.parent, [anchor], rows, True,
                                        dual_camera=True)
        self.assertEqual(dual["first"]["action"], "ABORT")
        self.assertGreater(dual["first"]["dual_camera_xy_diff_mm"], 5.0)
        self.assertIn("Dual-camera XY mismatch", dual["first"]["reason"])
        rows[0]["joint_s"] = anchor["joint_s"]
        with patch.object(wrist.cv2, "imread", return_value=image), self.assertRaisesRegex(ValueError, "clock"):
            wrist.replay_segment(cfg, kin, False, self.path.parent, [anchor], rows, True)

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
                         ["M2.1 pre_tilt", "M2.1 plunge", "M2.1 lift"])
        self.assertTrue(next(e["holding"] for e in events if e["event"] == "pick_grip"))
