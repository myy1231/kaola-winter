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

    def test_roll_hold_alone_does_not_resolve_interference(self):
        row = scan.inspect(("field", scan.FIELD), offset_mm=0.)
        self.assertEqual(row["max_f5_from_open_deg"], 0.)
        self.assertEqual(row["status"], "contact")
        self.assertLess(row["closest"]["fixed_finger"]["mm"], -1.)

    def test_withdrawal_at_symmetry_boundary_keeps_both_fingers_clear(self):
        layout = replace(scan.FIELD, green=(*scan.FIELD.green[:2], -45.))
        row = scan.inspect(("field", layout), offset_mm=4.5)
        self.assertEqual(row["status"], "clear")
        self.assertFalse(row["other_forbidden_contacts"])
        self.assertEqual(row["max_f5_from_open_deg"], 0.)
        self.assertGreater(row["min_z_step_mm"], 0.)
        self.assertLess(row["max_tcp_xy_from_open_mm"], 4.6)
        self.assertGreater(row["closest"]["fixed_finger"]["mm"], .5)
        self.assertGreater(row["closest"]["moving_finger"]["mm"], 10.)
        self.assertGreater(row["after_7mm"]["fixed_finger"], 1.5)

    def test_tick_replay_keeps_roll_at_in_range_tick(self):
        layout = replace(scan.FIELD, green=(*scan.FIELD.green[:2], -45.))
        row = scan.inspect(("field", layout), offset_mm=4.5, ticks=True)
        self.assertEqual(row["status"], "clear")
        self.assertEqual(row["f5_span_deg"], 0.)
        self.assertLess(row["max_f5_from_open_deg"], 360./4095.)
        self.assertLessEqual(row["max_joint_step_deg"], .55)
        self.assertFalse(row["other_forbidden_contacts"])
        self.assertGreater(row["closest"]["fixed_finger"]["mm"], 0.)

    def test_tick_margin_is_sensitive_to_release_position(self):
        # Same joints, shift only the prescribed cube. A nominally clear path
        # does not establish a 0.1 mm placement tolerance.
        cfg = scan.load_config()
        kin = scan.SO101Kinematics(cfg)
        layout = replace(scan.FIELD, blue=scan.FAR.blue, green=(*scan.FIELD.green[:2], 35.))
        model, data = scan.load_scene(cfg, kin, "848x530", layout)
        hits = set()
        for sample in scan.planned_samples(cfg, kin, layout, retreat_offset_mm=4.5, retreat_ticks=True):
            if sample.phase == "open":
                axis = kin.forward_tool(sample.q)[:2, 0]
                axis = axis / np.linalg.norm(axis)
            if sample.phase != "retreat":
                continue
            for shift in (0., .1):
                blue = sample.blue.copy()
                blue[:2, 3] += shift * axis
                scan.forward_sample(model, data, kin, replace(sample, blue=blue))
                if any(scan.contact_kind(model, c.geom, "retreat") == "forbidden" for c in data.contact):
                    hits.add(shift)
        self.assertEqual(hits, {.1})

    def test_candidate_preserves_release_and_rejection(self):
        cfg = scan.load_config()
        kin = scan.SO101Kinematics(cfg)
        def until_retreat(**kwargs):
            for sample in scan.planned_samples(cfg, kin, scan.FIELD, **kwargs):
                if sample.phase == "retreat":
                    break
                yield sample
        for old, new in zip(until_retreat(), until_retreat(retreat_offset_mm=4.5), strict=True):
            self.assertEqual((old.phase, old.opening), (new.phase, new.opening))
            np.testing.assert_array_equal(old.q, new.q)
            np.testing.assert_array_equal(old.blue, new.blue)
        layout = replace(scan.FAR, green=(*scan.FAR.green[:2], -40.))
        row = scan.inspect(("far", layout), offset_mm=4.5)
        self.assertEqual(row["status"], "unplanned")
        self.assertIn("tilt", row["reason"])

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
