import unittest

import numpy as np

from task3.station import HERE, MOTORS, read_json
from task3.table_trial import CLOSE, DEG, OPEN, TableTrial

# isort: split
from kaola_arm.geometry import joint_bounds


class TableTrialTests(unittest.TestCase):
    def setUp(self):
        station = read_json(HERE.parent / "config/local.json")
        self.origin = dict(
            zip(MOTORS, [2101, 1451, 2352, 3029, 1018, 1540], strict=True)
        )
        pose = np.array([-0.57, -53.67, 31.38, 85.76, -90.51, 5.21])
        self.trial = TableTrial(station, joint_bounds(station), self.origin, pose)
        self.gray = np.zeros(6)

    def test_no_jump_and_open_then_close(self):
        last = self.origin
        self.assertEqual(self.trial.step(last, last, self.gray), last)
        for delta, expected in [(34, OPEN), (-3, CLOSE)]:
            self.gray[-1] = delta
            for _ in range(25):
                goal = self.trial.step(last, last, self.gray)
                self.assertLessEqual(abs(goal["gripper"] - last["gripper"]), 30)
                self.assertEqual(
                    list(goal.values())[:5], list(self.origin.values())[:5]
                )
                last = goal
            self.assertEqual(last["gripper"], expected)

    def test_step_tracking_and_floor(self):
        self.gray[0] = 10
        goal = self.trial.step(self.origin, self.origin, self.gray)
        self.assertEqual(goal[MOTORS[0]] - self.origin[MOTORS[0]], 14)
        self.gray[0] = 19
        with self.assertRaises(RuntimeError):
            self.trial.step(self.origin, self.origin, self.gray)
        with self.assertRaises(RuntimeError):
            self.trial.step(self.origin, {**self.origin, MOTORS[1]: 1512}, np.zeros(6))
        q = np.array([-15.0, -25.0, 62.6, 33.55, -90.46])
        self.assertTrue(self.trial.allowed(q))
        q[1] += 4
        self.assertFalse(self.trial.allowed(q))

    def test_wrist_cannot_leave_station(self):
        self.gray[3] = 10
        last = self.origin
        for _ in range(10):
            last = self.trial.step(last, last, self.gray)
            self.assertLessEqual(
                self.trial.pose[3] + (last[MOTORS[3]] - self.origin[MOTORS[3]]) * DEG,
                90,
            )
