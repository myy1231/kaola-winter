"""P1 release and retreat regressions. Never load the real arm or cameras."""
from dataclasses import replace
import importlib.util
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

if importlib.util.find_spec("mujoco"):
    from task2_visual_servoing.scripts import scan_retreat as scan


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "optional MuJoCo")
class RetreatTest(unittest.TestCase):
    def test_prescribed_fixed_finger_interference(self):
        row = scan.inspect(("field", scan.FIELD))
        self.assertEqual(row["status"], "contact")
        self.assertEqual(row["first"]["index"], 911)
        self.assertEqual(row["peak"]["index"], 954)
        self.assertIn("fixed_finger", row["peak"]["fingers"])
        self.assertAlmostEqual(row["peak"]["depth_mm"], 1.076, delta=.01)
        self.assertLess(row["closest"]["fixed_finger"]["mm"], 0.)

    def test_symmetry_boundary_has_large_wrist_sweep(self):
        layout = replace(scan.FIELD, green=(*scan.FIELD.green[:2], -45.))
        row = scan.inspect(("field", layout))
        self.assertEqual(row["status"], "contact")
        self.assertGreater(row["max_tcp_xy_from_first_mm"], 5.)
        self.assertGreater(row["f5_span_deg"], 90.)
        self.assertGreater(row["peak"]["depth_mm"], 10.)

    def test_field_rotation_only(self):
        layout = replace(scan.FIELD, green=(*scan.FIELD.green[:2], -17.38))
        row = scan.inspect(("aligned", layout))
        self.assertEqual(row["status"], "clear")
        self.assertIsNone(row["peak"])
        self.assertEqual(row["hit_samples"], 0)
        self.assertFalse(row["other_forbidden_contacts"])

    def test_projection_distinguishes_separated_touching_and_overlapping(self):
        model = SimpleNamespace(geom_size=np.full((2, 3), .02),
                                geom_type=[scan.mj.mjtGeom.mjGEOM_BOX]*2)
        data = SimpleNamespace(geom_xmat=np.tile(np.eye(3).reshape(1, 9), (2, 1)),
                               geom_xpos=np.zeros((2, 3)))
        for offset in (0., .039, .04, .041):
            data.geom_xpos[1, 0] = offset
            self.assertAlmostEqual(scan.separation_mm(model, data, 0, 1), offset*1000-40.)

    def test_projection_rechecks_ambiguous_mesh_distance(self):
        layout = replace(scan.FIELD, green=(*scan.FIELD.green[:2], -15.))
        row = scan.inspect(("field", layout))
        self.assertEqual(row["status"], "clear")
        self.assertFalse(row["unresolved"])
        self.assertGreater(row["closest"]["fixed_finger"]["mm"], .5)

    def test_unplanned_does_not_count_as_clear(self):
        with patch.object(scan, "planned_samples", side_effect=ValueError("no solution")):
            row = scan.inspect(("rejected", scan.FIELD))
        self.assertEqual(row["status"], "unplanned")
        self.assertEqual(row["reason"], "no solution")
