import unittest
from unittest.mock import Mock, patch

import numpy as np

from task3.high_trial import GRIP, PAN, next_ticks, preflight
from task3.station import MOTORS


class HighTrialTests(unittest.TestCase):
    def setUp(self):
        self.origin = dict.fromkeys(MOTORS, 2000)
        self.origin.update({PAN: 2033, GRIP: 1540})
        self.actual = {**self.origin, PAN: 2037}

    def test_no_initial_jump_and_no_other_axes(self):
        goal = next_ticks(self.origin, self.origin, self.actual, np.zeros(6), 1516)
        self.assertEqual(goal, {PAN: 2033, GRIP: 1540})

    def test_rate_position_limits_and_return(self):
        last = self.origin
        for pan, grip, end in [
            (18, 80, (2101, 1995)),
            (-18, -5, (1965, 1540)),
            (0, 0, (2033, 1540)),
        ]:
            for _ in range(45):
                goal = next_ticks(
                    self.origin, last, last, np.array([pan, 9, -4, 7, 9, grip]), 1516
                )
                self.assertLessEqual(abs(goal[PAN] - last[PAN]), 4)
                self.assertLessEqual(abs(goal[GRIP] - last[GRIP]), 18)
                self.assertEqual(set(goal), {PAN, GRIP})
                last = goal
            self.assertEqual((last[PAN], last[GRIP]), end)

    def test_tracking_and_bad_input(self):
        for motor, lag in [(PAN, 17), (GRIP, 61)]:
            with self.assertRaises(RuntimeError):
                next_ticks(
                    self.origin,
                    self.origin,
                    {**self.origin, motor: self.origin[motor] + lag},
                    np.zeros(6),
                    1516,
                )
        for val in (np.nan, np.inf, -21):
            with self.assertRaises(ValueError):
                next_ticks(self.origin, self.origin, self.actual, np.full(6, val), 1516)

    @patch("task3.high_trial.check_rehearsal_health")
    def test_wrong_mode_or_torque_limit(self, check):
        follower = Mock()
        for mode, cap in [(1, 220), (0, 1000)]:
            follower.bus.sync_read.side_effect = [
                dict.fromkeys(MOTORS, mode),
                {GRIP: cap},
            ]
            with self.assertRaises(RuntimeError):
                preflight(Mock(), follower, {}, None)
            follower.bus.sync_write.assert_not_called()
