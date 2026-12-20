"""夹爪命令与反馈的先后次序、单位、延迟及速度限制。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from task2_visual_servoing.sim.jaw_drive import JawDrive
from task2_visual_servoing.scripts.fit_jaw_response import read_sweep, read_motion, series


class JawDriveTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "sim/data/jaw_drive_20261220.json"
        self.drive = JawDrive(**json.loads(path.read_text())["drive"])

    def test_pre_write_samples_and_gaps(self):
        record = series("trial", [(1., 9, 8), (1.1, 7, 6), (1.2, 5, 4)], 25)
        np.testing.assert_array_equal(record.commands, [6, 4, 4])
        with TemporaryDirectory() as folder:
            path = Path(folder)/"samples.jsonl"
            path.write_text("".join(json.dumps(dict(tq=s+i*.07, ticks=dict(gripper=2100-i),
                                                    goal=2096-i))+"\n" for s in (1., 2.) for i in range(6)))
            self.assertEqual([len(r.times) for r in read_sweep(path)], [6, 6])

    def test_stop_before_contact_and_reject_other_calibration(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/"motion.jsonl"
            records = [dict(event="motion", step="闭爪夹紧蓝块", elapsed_s=.025*i,
                            present_ticks=dict(gripper=tick), gripper_percent=(tick-1461)/15.16,
                            goal_gripper_percent=(tick-1461-8)/15.16)
                       for i, tick in enumerate([*range(1960, 1820, -10), 1860])]
            path.write_text("".join(json.dumps(r)+"\n" for r in records))
            segment, = read_motion(path, 45)
            self.assertEqual(segment.actual[-1], 1850)
            records[0]["gripper_percent"] += .2
            path.write_text("".join(json.dumps(r)+"\n" for r in records))
            with self.assertRaises(ValueError):
                read_motion(path, 45)

    def test_delayed_and_limited_response(self):
        t = np.arange(201)*.01
        out = self.drive.predict([0., 2.], [1792., 1792.], 2146., acceleration=25, query=t)
        self.assertEqual(out[0], 2146.)
        self.assertEqual(out[2], 2146.)
        self.assertLess(out[4], 2146.)
        self.assertLessEqual(np.max(abs(np.diff(out)))/.01, self.drive.speed_tick_s+1e-6)
        self.assertLess(abs(out[-1]-1792.), 10.)
        with self.assertRaises(ValueError):
            self.drive.predict([0., .1, .1], [2, 3, 4], 2, acceleration=25)
        with self.assertRaises(ValueError):
            self.drive.predict([0., .1], [2., 3.], 2., acceleration=0.)
