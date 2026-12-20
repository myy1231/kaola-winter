"""动力学叠放回放不以几何终点替代全程接触检查。"""

from dataclasses import replace
import importlib.util
import unittest

import numpy as np

from task2_visual_servoing.config.loader import load_config
from task2_visual_servoing.core.kinematics import SO101Kinematics

HAS_MUJOCO = importlib.util.find_spec("mujoco") is not None
if HAS_MUJOCO:
    from task2_visual_servoing.scripts.replay_mujoco_stack import Case, cases, run
    from task2_visual_servoing.sim.scene import Layout, load_scene
    from task2_visual_servoing.sim.trajectory import planned_samples
    from task2_visual_servoing.sim.transport import ContactLog, Motion, score_geometry, stack_reference


@unittest.skipUnless(HAS_MUJOCO, "optional MuJoCo")
class StackTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = load_config()
        cls.layout = Layout()
        cls.kin = SO101Kinematics(cls.cfg)

    def test_early_stack_and_late_finger_count_as_forbidden(self):
        model, _ = load_scene(self.cfg, self.kin, "848x530", self.layout)
        log = ContactLog(model, .001)
        blue, green, finger, table = (model.geom(name).id for name in
                                      ("blue_cube_geom", "green_cube_geom", "moving_jaw_box2", "table"))
        self.assertEqual(log.classify("touchdown", blue, green), ("forbidden", "early_stack"))
        self.assertEqual(log.classify("open", blue, green), ("stack", "stack"))
        self.assertEqual(log.classify("settle", green, blue), ("stack", "stack"))
        self.assertEqual(log.classify("retreat", finger, blue), ("forbidden", "finger_retouch"))
        self.assertEqual(log.classify("transit", table, blue), ("forbidden", "blue_on_floor"))

    def test_symmetry_and_green_drift(self):
        start = dict(green=dict(center_mm=[0., 0., 17.6], yaw_deg=1.))
        pose = dict(blue=dict(center_mm=[3., 0., 57.6], yaw_deg=89.), **start)
        score = score_geometry(self.cfg, start, pose)
        self.assertEqual(score["yaw_deg"], -2.)
        self.assertTrue(score["geometry_ok"])
        for delta in ([3.1, 0., 0.], [0., 0., 9.]):
            moved = {k: dict(v, center_mm=np.add(v["center_mm"], delta)) for k, v in pose.items()}
            self.assertFalse(score_geometry(self.cfg, start, moved)["geometry_ok"])

    def test_common_cases_do_not_adjust_planning_target(self):
        suite = list(cases())
        self.assertEqual(len(suite), len({c.name for c in suite}))
        phases = ["home", "close", "lift", "transit", "stack_hover", "stack_descent", "touchdown",
                  "open", "retreat", "return_home"]
        rows = [(p, np.array(self.cfg["home_deg"])) for p in phases]
        with self.assertRaises(ValueError):
            stack_reference(self.cfg, self.kin, rows[:-1], Motion())
        with self.assertRaises(ValueError):
            stack_reference(self.cfg, self.kin, rows, Motion(check_s=.81))
        case = Case("offset", motion=Motion(dt_s=.0025), perturbation=(2., -2., 3.))
        first, second = run(self.cfg, self.layout, rows,
                            [case, replace(case, name="reset", perturbation=(0., 0., 0.))], 1)
        a, b = (r["states"]["initial"]["blue"] for r in (first, second))
        np.testing.assert_allclose(np.subtract(a["center_mm"], b["center_mm"]), [2., -2., 0.])
        self.assertAlmostEqual(a["yaw_deg"]-b["yaw_deg"], 3.)
        self.assertFalse(second["simulation_pass"])
        self.assertFalse(second["checks"]["lifted"])

    def test_free_release_diagnoses_recontact_and_drift(self):
        # 数值范围留有步长余量，只向回放器提供阶段与关节路径。
        samples = [(s.phase, s.q) for s in planned_samples(self.cfg, self.kin, self.layout)]
        result, = run(self.cfg, self.layout, samples, [Case("table")], 1)
        self.assertFalse(result["simulation_pass"])
        self.assertTrue(result["checks"]["lifted"])
        self.assertTrue(result["checks"]["bilateral"])
        self.assertTrue(result["checks"]["released"])
        self.assertFalse(result["checks"]["geometry"])
        states = result["states"]
        self.assertLess(states["touchdown"]["relative"]["xy_mm"], 3.)
        self.assertGreater(states["settle"]["relative"]["xy_mm"], 4.)
        self.assertLess(states["settle"]["relative"]["green_shift_mm"], .2)
        log = result["contacts"]
        self.assertGreater(log["opening_recontacts"], 0)
        self.assertLess(log["first"]["no_finger"]["time_s"], log["final_open_separation_s"])
        self.assertGreater(log["final_open_separation_s"], log["last_s"]["moving_finger"])
        self.assertGreater(log["max_slip_mm"], 1.)
        controls = result["no_fingers"]
        self.assertGreater(controls["same_pose"]["relative"]["xy_mm"], 4.)
        self.assertLess(controls["level"]["relative"]["xy_mm"], 3.)
        self.assertLess(controls["level_same_clearance"]["relative"]["xy_mm"], 3.)
        self.assertLess(controls["level_same_clearance"]["initial_mm"][2], controls["level"]["initial_mm"][2])

    def test_continuous_retreat_avoids_retouch_but_not_opening_drift(self):
        from task2_visual_servoing.scripts.scan_retreat import FIELD

        layout = replace(FIELD, green=(*FIELD.green[:2], -45.))

        def replay(offset):
            samples = [(s.phase, s.q) for s in planned_samples(
                self.cfg, self.kin, layout, retreat_offset_mm=offset)]
            result, = run(self.cfg, layout, samples, [Case("symmetry")], 1)
            return result

        original, candidate = replay(None), replay(4.5)
        self.assertEqual(original["contacts"]["first"]["finger_retouch"]["phase"], "retreat")
        self.assertNotIn("finger_retouch", candidate["contacts"]["first"])
        self.assertFalse(candidate["checks"]["geometry"])
        self.assertGreater(original["states"]["settle"]["relative"]["xy_mm"], 10.)
        opened = candidate["states"]["open"]["relative"]["xy_mm"]
        self.assertGreater(opened, 3.)
        self.assertAlmostEqual(opened, original["states"]["open"]["relative"]["xy_mm"], delta=.05)
        self.assertAlmostEqual(opened, candidate["states"]["settle"]["relative"]["xy_mm"], delta=.1)
