"""接触回放只在安装 MuJoCo 的离线环境中运行。"""

from dataclasses import replace
import importlib.util
import json
import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None
if HAS_MUJOCO:
    from task2_visual_servoing.scripts.fit_mujoco_contact import compare, history_reference, prepare, score
    from task2_visual_servoing.sim.dynamics import DATA, ContactModel, Reference, equivalent_tick, jaw_rad, simulate
    from task2_visual_servoing.sim.scene import Layout, load_scene


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class ContactTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.kin = SO101Kinematics(cls.cfg)
        cls.trials = json.loads((DATA/"grip_trials_20261218.json").read_text())

    def test_history_uses_only_inputs(self):
        self.assertEqual([r["tilt_deg"] for r in self.trials], [10, 10, 10, 25, 25])
        first = self.trials[0]
        changed = dict(first, after=[-55., 34., 2.], observed_tick=1500, observed_load=0)
        a, b = (history_reference(self.kin, x, .001) for x in (first, changed))
        self.assertEqual(dict(a.phases), {"rest": 150, "close": 950, "hold": 3600, "open": 4800})
        np.testing.assert_array_equal(a.target, b.target)
        np.testing.assert_array_equal(a.q, b.q)
        np.testing.assert_allclose(equivalent_tick(jaw_rad(2146.)), 2146.)
        self.assertLess(equivalent_tick(a.target[960]), 1811.)
        self.assertGreater(equivalent_tick(a.target[-1]), 2144.)
        train = {"error_tick": 2., "training": True, "bilateral": True}
        self.assertEqual(score([train, dict(train, training=False, error_tick=300., bilateral=False)]),
                         {"misses": 0, "rmse_tick": 2.})

    def test_bad_time_and_contact_conventions(self):
        model, data = load_scene(self.cfg, self.kin, "848x530", Layout())
        for invalid in (ContactModel(friction=-1.), ContactModel(margin_mm=-.2), ContactModel(stiffness=np.nan),
                        ContactModel(solref_ms=1.5)):
            with self.assertRaises(ValueError):
                invalid.apply(model, data, .001)
        with self.assertRaises(ValueError):
            history_reference(self.kin, self.trials[0], .0007)
        with self.assertRaises(ValueError):
            history_reference(self.kin, self.trials[0], .001, check_s=4.)

    def test_free_fall_and_reset(self):
        model, data = load_scene(self.cfg, self.kin, "848x530", Layout())
        model.qpos0[8] += .05
        start = model.qpos0.copy()
        ref = Reference.build(self.kin, [0., .04, .4], [self.cfg["home_deg"]]*3, [2146]*3,
                              ["fall", "settle"], 2146, 45, .001)
        a = simulate(model, data, ContactModel(), ref)
        self.assertAlmostEqual(a["initial"]["blue"]["center_mm"][2]-a["fall"]["blue"]["center_mm"][2],
                               9.81*1000*.04*.041/2, delta=.1)
        self.assertLess(abs(a["settle"]["blue"]["center_mm"][2]-17.6), .2)
        self.assertFalse(a["settle"]["bilateral"])
        self.assertEqual(a, simulate(model, data, ContactModel(), ref))
        np.testing.assert_array_equal(model.qpos0, start)
        np.testing.assert_array_equal(data.qpos[:5], ref.q[-1])

    def test_bilateral_closure_changes_the_free_reference(self):
        row = self.trials[1]
        rows = prepare([row], .001)
        model = ContactModel(8., .3, 1., 8.)
        loaded = compare(rows, model)[0]
        self.assertTrue(loaded["bilateral"])
        self.assertLess(abs(loaded["error_tick"]), 2.)
        self.assertGreater(loaded["close_shift_mm"], .5)
        self.assertGreater(loaded["predicted_shift_mm"], .05)
        held = compare(prepare([row], .0005), model)[0]
        self.assertAlmostEqual(loaded["predicted_tick"], held["predicted_tick"], delta=.25)
        self.assertFalse(compare(rows, replace(model, margin_mm=0, friction=1.))[0]["bilateral"])
