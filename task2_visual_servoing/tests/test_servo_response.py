"""编码器模型拟合与虚拟设备的时钟语义。无需 MuJoCo 和实机 SDK。"""

import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics
from task2_visual_servoing.scripts.fit_mujoco_response import Segment, analyze, fit, predict_axis, rollout, segments
from task2_visual_servoing.sim.response import EncoderPlant, Response

PROFILE = Path(__file__).resolve().parents[1] / "sim/data/encoder_response_20261220.json"


class ResponseTest(unittest.TestCase):
    def setUp(self):
        self.kin = SO101Kinematics(load_config())
        self.model = Response.parse(json.loads(PROFILE.read_text())["model"])

    def test_independent_delays_and_history(self):
        model = Response(np.full(5, .02), np.ones(5), np.zeros(5), np.arange(5)*.01)
        plant = EncoderPlant(self.kin, np.zeros(5), model)
        plant.command(1., np.full(5, 3.))
        before = plant.at(1.015)
        np.testing.assert_allclose(before, [2*(1-np.exp(-.75)), 2*(1-np.exp(-.25)), 0., 0., 0.])
        plant.command(1.04, np.full(5, -4.))
        np.testing.assert_allclose(plant.at(1.015), before)
        np.testing.assert_allclose(plant.at(2.), -3.)
        for invalid in (1., np.nan):
            with self.assertRaises(ValueError):
                plant.command(invalid, np.zeros(5))

    def test_fit_integrator_equals_virtual_clock_without_feedback_injection(self):
        t = np.array([0., .001, .022, .03, .11, .14, .163, .44])
        actual = np.full((len(t), 5), 99.)
        actual[0] = [0., 1., 15., 75., -90.]
        goals = actual[0] + np.arange(len(t))[:, None]*[.6, .7, -.8, -.2, -1.]
        torque = self.kin.gravity_torques_nm(goals*self.kin.sign+self.kin.offset)
        seg = Segment("stream", t, actual, goals, torque)
        for model in (self.model, Response.reference()):
            params = np.array([model.tau_s, model.deadband_deg, model.gravity_deg_per_nm, model.delay_s]).T
            raw = np.column_stack([predict_axis(seg, i, p) for i, p in enumerate(params)])
            predicted = rollout(self.kin, seg, model)
            np.testing.assert_allclose(predicted, raw, atol=1e-10)
            actual[1:] *= -1
            np.testing.assert_allclose(rollout(self.kin, seg, model), predicted)
        with self.assertRaises(ValueError):
            Response.parse(dict(self.model.record(), joints=[]))
        with self.assertRaises(ValueError):
            Response.parse(dict(self.model.record(), tau_s=[0.]*5))

    def test_split_at_hold_gap_and_mode_and_no_duplicate_runs(self):
        with TemporaryDirectory() as folder:
            path = Path(folder)/"motion.jsonl"
            rows = []
            for start, event in ((0., "stream"), (.12, "stream"), (.6, "stream"), (.72, "smooth_moving")):
                for step in range(6):
                    rows.append(dict(t=start+step*.02, event=event,
                                     actual=[step*.1]*5, sent=[(step+1)*.1]*5))
                if not start:
                    rows.append(dict(t=.11, event="hold"))
            path.write_text("".join(json.dumps(r)+"\n" for r in rows))
            data = segments(path, self.kin)
            self.assertEqual([len(s.time) for s in data], [6]*4)
            self.assertEqual(data[-1].mode, "smooth")
            with self.assertRaisesRegex(ValueError, "excitation"):
                fit(data)
            duplicate = Path(folder)/"other.jsonl"
            duplicate.write_bytes(path.read_bytes())
            with self.assertRaisesRegex(ValueError, "Duplicated"):
                analyze([path], [duplicate])
            path.write_text(path.read_text()+json.dumps(rows[-1]))
            with self.assertRaises(ValueError):
                segments(path, self.kin)

    def test_synthetic_identification_reduces_independent_error(self):
        def create(phase):
            t = np.arange(80)*.025
            u = np.array([0., 2., 15., 72., -90.]) + 8*np.sin(t[:, None]*[4, 6, 3, 5, 7]+phase)
            y = u.copy()
            seg = Segment("stream", t, y, u, self.kin.gravity_torques_nm(u*self.kin.sign+self.kin.offset))
            y[:] = rollout(self.kin, seg, self.model)
            return seg
        model = fit([create(0.)])
        test = create(.5)
        before = np.linalg.norm(rollout(self.kin, test, Response.reference())-test.actual, axis=0)
        after = np.linalg.norm(rollout(self.kin, test, model)-test.actual, axis=0)
        self.assertTrue(np.all(after < .4*before), (before, after))
