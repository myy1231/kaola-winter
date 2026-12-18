"""Replay failed Task 1 grasps from recorded poses and test candidate guardrails."""
import json
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from scipy.spatial.transform import Rotation

from kaola_arm import grasp
from kaola_arm.geometry import joint_bounds, load_camera, validate_path
from kaola_arm.grasp_collision import GraspCollisionScene
from kaola_arm.wrist import tool_pose


CONFIG = Path(__file__).resolve().parents[1] / "config" / "local.json"

# outputs/task1-so101-runs/run-20261211-232011-ijx8rG/run.log
FALLBACK_CUBE = {
    "center_xyz_mm": [305.49053534827993, 92.33987997682186, 61.37162567323774],
    "center_xy_mm": [305.49053534827993, 92.33987997682186],
    "rotation_base_from_cube": [
        [0.7872202179773202, -0.6006092165650543, 0.13983167518431694],
        [0.616620407601086, 0.7637185362523579, -0.19108445858945886],
        [0.007975044677690753, 0.2366486136905682, 0.9715625725092136],
    ],
    "top_normal_base": [0.13983167518431694, -0.19108445858945886, 0.9715625725092136],
    "tilt_deg": 13.69674519511484,
    "yaw_deg": 38.07118376687904,
    "top_z_mm": 80.80287712342201,
    "top_z_range_mm": [75.91040395605683, 85.69535029078719],
    "support_z_mm": 41.94037422305347,
    "method": "render_compare",
    "silhouette_iou": 0.962649910691503,
    "max_outline_error_px": 2.493150472640991,
    "max_reprojection_error_px": 2.493150472640991,
    "min_ray_angle_deg": 27.975825419010242,
    "height_reference": "pink_frame",
    "segmentation_backend": "yolo_seg",
    "clutter_directions_base": [
        [0.011160862984865015, -0.9999377156290451],
        [-0.9923186413875306, 0.12370818063008505],
        [-0.9157754337817484, 0.4016906208537243],
    ],
}
FALLBACK_PINK = {"center_xy_mm": [295.67, 92.18], "size_mm": [122.2, 123.7], "angle_deg": 17.08}
FALLBACK_ORANGE = {"center_xy_mm": [276.7, -67.33], "size_mm": [121.3, 120.0], "angle_deg": 88.37}

# outputs/task1-so101-runs/run-20261211-185346-9fz9j4/run.log
STRICT_CUBE = {
    "center_xyz_mm": [325.7836998492237, 9.81616857667906, 26.821281455088517],
    "center_xy_mm": [325.7836998492237, 9.81616857667906],
    "rotation_base_from_cube": [
        [0.4189223361487113, -0.9048164493493308, -0.07623168148857713],
        [0.8860532885853913, 0.38898824208494986, 0.2521858784838546],
        [-0.19852870337238168, -0.17319162943551927, 0.9646714536207396],
    ],
    "top_normal_base": [-0.07623168148857713, 0.2521858784838546, 0.9646714536207396],
    "tilt_deg": 15.275219513241378,
    "yaw_deg": 64.69540897688033,
    "top_z_mm": 46.11471052750331,
    "top_z_range_mm": [38.68030387134529, 53.54911718366132],
    "support_z_mm": 7.527852382673725,
    "method": "render_compare",
    "silhouette_iou": 0.9834786782942635,
    "max_outline_error_px": 1.331329584121704,
    "max_reprojection_error_px": 1.331329584121704,
    "min_ray_angle_deg": 19.689376021468355,
    "height_reference": "pink_frame",
    "segmentation_backend": "yolo_seg",
    "clutter_directions_base": [
        [0.187432550344742, 0.98227747560008],
        [0.3854462939825291, 0.9227302717778005],
        [-0.9683872904312814, -0.2494515097792779],
    ],
}
STRICT_PINK = {"center_xy_mm": [308.65, 44.21], "size_mm": [124.2, 124.7], "angle_deg": 11.16}
STRICT_ORANGE = {"center_xy_mm": [295.46, -122.55], "size_mm": [124.7, 121.8], "angle_deg": 86.77}


def approach_axis(xy, tilt):
    angle = np.deg2rad(tilt)
    return np.r_[np.sin(angle) * xy / np.linalg.norm(xy), -np.cos(angle)]


def misalignment(xy, tilt, normal):
    return np.degrees(np.arcsin(abs(normal @ approach_axis(xy, tilt))))


def closing_errors(axis, normal, other):
    angle = np.degrees(np.arccos(np.clip(axis @ normal, -1., 1.)))
    yaw = np.degrees(np.arctan2(abs(axis @ other), abs(axis @ normal)))
    return angle, yaw


class LoggedGraspTests(unittest.TestCase):
    def setUp(self):
        config_bytes = CONFIG.read_bytes()
        config_mtime = CONFIG.stat().st_mtime_ns
        self.addCleanup(self.assert_config_unchanged, config_bytes, config_mtime)
        self.cfg = json.loads(config_bytes)
        load_camera(self.cfg, CONFIG)

    def assert_config_unchanged(self, original_bytes, original_mtime):
        self.assertEqual(CONFIG.read_bytes(), original_bytes)
        self.assertEqual(CONFIG.stat().st_mtime_ns, original_mtime)

    def replay(self, cube, pink, orange):
        bounds = joint_bounds(self.cfg)
        original_ik = grasp.topdown_pose
        solved = {}

        def record_ik(cfg, xyz, tilt, yaw, **kwargs):
            joints, solved_yaw = original_ik(cfg, xyz, tilt, yaw, **kwargs)
            solved[tuple(joints)] = (tilt, kwargs["closing_axis"])
            return joints, solved_yaw

        with patch.object(grasp, "topdown_pose", side_effect=record_ik):
            steps = grasp.plan_grasp(self.cfg, cube, orange, bounds, source=pink)

        self.assertEqual(len(steps), 11)
        for first, last in zip(steps, steps[1:]):
            validate_path(self.cfg, first.joints, last.joints, bounds=bounds)
        GraspCollisionScene(self.cfg, pink, orange, cube["center_xyz_mm"],
                            cube["rotation_base_from_cube"]).validate(steps)
        waypoints = {step.waypoint: step.joints for step in steps if step.waypoint.startswith("pick_")}
        tilts = {name: solved[tuple(joints)][0] for name, joints in waypoints.items()}
        closing = tool_pose(self.cfg["geometry"], waypoints["pick_work"])[:3, 0]
        normal = solved[tuple(waypoints["pick_work"])][1]
        return tilts, closing, normal

    def test_run_232011_uses_fallback_on_positive_second_cube_axis(self):
        tilts, closing, normal = self.replay(FALLBACK_CUBE, FALLBACK_PINK, FALLBACK_ORANGE)
        rotation = np.array(FALLBACK_CUBE["rotation_base_from_cube"])
        np.testing.assert_allclose(normal, rotation[:, 1])
        candidate_error = misalignment(np.array(FALLBACK_CUBE["center_xy_mm"]), tilts["pick_work"], normal)
        self.assertGreater(candidate_error, 12.)
        self.assertLessEqual(candidate_error, 22.)
        actual_angle, actual_yaw = closing_errors(closing, normal, rotation[:, 0])
        self.assertGreater(actual_angle, 12.)
        self.assertLessEqual(actual_angle, 22.)
        self.assertLessEqual(actual_yaw, 12.)
        for waypoint in ("pick_pre", "pick_hover", "pick_lift"):
            self.assertEqual(tilts[waypoint], tilts["pick_work"])

    def test_run_185346_uses_strict_grasp_with_decoupled_hover_and_lift(self):
        tilts, closing, normal = self.replay(STRICT_CUBE, STRICT_PINK, STRICT_ORANGE)
        rotation = np.array(STRICT_CUBE["rotation_base_from_cube"])
        np.testing.assert_allclose(np.max(np.abs(normal @ rotation[:, :2])), 1.)
        self.assertLessEqual(misalignment(np.array(STRICT_CUBE["center_xy_mm"]), tilts["pick_work"], normal), 12.)
        self.assertLessEqual(np.degrees(np.arccos(np.clip(closing @ normal, -1., 1.))), 12.)
        self.assertEqual(tilts["pick_pre"], tilts["pick_work"])
        # 标定后的新运动学下，hover/lift 可直接沿用严格倾角或解耦切换至安全过渡倾角，均须通过碰撞校验。
        self.assertGreaterEqual(tilts["pick_hover"], tilts["pick_work"] - 1e-6)
        self.assertGreaterEqual(tilts["pick_lift"], tilts["pick_work"] - 1e-6)


class GraspCandidateTests(unittest.TestCase):
    def setUp(self):
        self.cfg = json.loads(CONFIG.read_text(encoding="utf-8"))
        self.center = np.array([300., 0., 20.])
        self.rotation = np.eye(3)
        self.cube = {"yaw_deg": 0.}
        self.pick = self.cfg["geometry"]["pick"]

    def candidates(self, failures, hover=None):
        return grasp._pick_candidates(self.cfg, self.cube, self.center, self.rotation, None, hover, failures)

    def directions(self, rotation):
        return grasp._grasp_directions(self.cfg, self.center[:2], rotation, self.cfg["home_deg"])

    def test_direction_tuples_are_sorted_and_excessive_misalignment_is_excluded(self):
        self.cfg["stage1_task"]["pick_approach_tilt_deg"] = 22.
        directions = self.directions(self.rotation)
        self.assertIsInstance(directions, list)
        for entry in directions:
            self.assertIsInstance(entry, tuple)
            self.assertEqual(len(entry), 3)
            self.assertEqual(entry[2].shape, (3,))
        costs = [cost for cost, _, _ in directions]
        self.assertEqual(costs, sorted(costs))
        strict, fallback = [], []
        for cost, tilt, normal in directions:
            error = misalignment(self.center[:2], tilt, normal)
            self.assertLessEqual(error, 22. + 1e-6)
            (strict if error <= 12. + 1e-6 else fallback).append(cost)
        self.assertLess(max(strict), min(fallback))
        for sign in (-1., 1.):
            with self.subTest(sign=sign):
                side_tilts = [tilt for _, tilt, normal in directions
                              if np.allclose(normal, sign * self.rotation[:, 0])]
                self.assertIn(12., side_tilts)
                self.assertIn(22., side_tilts)
                self.assertNotIn(38., side_tilts)

    def test_fallback_rejects_excessive_projected_yaw_for_either_side_axis(self):
        rotation = Rotation.from_euler("xyz", [60., 0., 35.], degrees=True).as_matrix()
        swapped = rotation @ Rotation.from_euler("z", 90., degrees=True).as_matrix()
        for axes, side in ((rotation, 0), (swapped, 1)):
            with self.subTest(side=side):
                normal, other = axes[:, side], axes[:, 1 - side]
                z = approach_axis(self.center[:2], 25.)
                projected = normal - (normal @ z) * z
                _, yaw = closing_errors(projected / np.linalg.norm(projected), normal, other)
                self.assertGreater(misalignment(self.center[:2], 25., normal), 12.)
                self.assertLessEqual(misalignment(self.center[:2], 25., normal), 22.)
                self.assertGreater(yaw, 12.)
                self.assertFalse(any(tilt == 25. and abs(axis @ normal) > .99
                                     for _, tilt, axis in self.directions(axes)))

    def test_22_degree_direction_survives_rounding_in_fallback_filter(self):
        self.cfg["stage1_task"]["pick_approach_tilt_deg"] = 0.
        sine = np.nextafter(np.sin(np.deg2rad(22.)), 1.)
        cosine = np.sqrt(1. - sine ** 2)
        rotation = np.array([[cosine, 0., sine], [0., 1., 0.], [-sine, 0., cosine]])
        self.assertTrue(any(tilt == 0. and abs(normal @ rotation[:, 0]) > .99
                            for _, tilt, normal in self.directions(rotation)))

    def test_exact_12_degree_direction_stays_strict_across_contact_offsets(self):
        self.cfg["stage1_task"]["pick_approach_tilt_deg"] = 22.
        normal = self.rotation[:, 0]
        directions = [(cost, tilt, axis) for cost, tilt, axis in self.directions(self.rotation)
                      if tilt in (12., 22.) and np.allclose(axis, normal)]
        self.assertEqual([tilt for _, tilt, _ in directions], [12., 22.])
        self.assertLess(directions[0][0], grasp.FALLBACK_COST_OFFSET)
        self.assertGreater(directions[1][0], grasp.FALLBACK_COST_OFFSET)
        self.assertAlmostEqual(misalignment(self.center[:2], 12., normal), 12.)
        open_x = (self.cfg["geometry"]["tcp_offset_mm"][0]
                  + self.cfg["gripper_ticks"]["open_tcp_offset_delta_mm"][0])
        raised = self.cfg["stage1_task"]["cube_edge_mm"] * .15
        for feasible_offset, feasible_gap in ((0., 4.), (raised, 0.)):
            with self.subTest(offset=feasible_offset, gap=feasible_gap):
                attempted = []

                def solve(cfg, xyz, tilt, yaw, *, tcp_offset_mm, **kwargs):
                    if xyz[2] < self.pick["pregrasp_z_mm"]:
                        offset = round(xyz[2] - self.pick["work_z_mm"], 6)
                        gap = open_x - tcp_offset_mm[0]
                        attempted.append((tilt, offset, gap))
                        if tilt == 12. and (offset, gap) != (feasible_offset, feasible_gap):
                            raise ValueError("strict grasp blocked at this contact")
                    return np.full(5, tilt), yaw

                with (patch.object(grasp, "_grasp_directions", return_value=directions),
                      patch.object(grasp, "topdown_pose", side_effect=solve),
                      patch.object(grasp, "tool_pose", return_value=np.eye(4)),
                      patch.object(grasp, "validate_path")):
                    route, _, _ = next(self.candidates([]))

                expected = [(12., 0., 0.), (12., 0., 4.)]
                if feasible_offset:
                    expected.append((12., raised, 0.))
                self.assertEqual(attempted, expected)
                np.testing.assert_array_equal(route[2], np.full(5, 12.))

    def test_post_ik_checks_signed_angle_and_yaw_using_candidate_tier(self):
        normal = self.rotation[:, 0]
        cases = (
            (0., "y", 12., None),
            (0., "y", 12.001, "侧面法向"),
            (0., "y", 90., "侧面法向"),
            (20., "y", 22., None),
            (20., "y", 22.001, "侧面法向"),
            (20., "z", 12., None),
            (20., "z", 12.001, "面内偏角"),
            (20., "y", 90., "侧面法向"),
            (20., "y", 180., "侧面法向"),
        )
        for tilt, axis, actual, error in cases:
            with self.subTest(tilt=tilt, axis=axis, actual=actual):
                tool = np.eye(4)
                tool[:3, :3] = Rotation.from_euler(axis, actual, degrees=True).as_matrix()
                tool[0, 0] = 0. if actual == 90. else np.cos(np.deg2rad(actual))
                failures = []
                with (patch.object(grasp, "_grasp_directions", return_value=[(0., tilt, normal)]),
                      patch.object(grasp, "topdown_pose", return_value=(np.zeros(5), 0.)),
                      patch.object(grasp, "tool_pose", return_value=tool),
                      patch.object(grasp, "validate_path")):
                    route = next(self.candidates(failures), None)
                if error is None:
                    self.assertIsNotNone(route)
                    self.assertEqual(failures, [])
                else:
                    self.assertIsNone(route)
                    self.assertEqual(len(failures), 4)
                    self.assertTrue(all(error in failure for failure in failures), failures)

    def test_transit_retries_unique_tilts_by_distance_and_preserves_first_error(self):
        self.cfg["stage1_task"]["pick_approach_tilt_deg"] = 25.
        grasp_tilt = 38. + 0.5e-6
        directions = [(0., grasp_tilt, self.rotation[:, 1])]
        tool = np.eye(4)
        tool[:3, :3] = Rotation.from_euler("z", 90., degrees=True).as_matrix()
        supplied_hover = np.full(5, 99.)
        attempted = []

        def solve(cfg, xyz, tilt, yaw, **kwargs):
            if xyz[2] >= self.pick["hover_z_mm"]:
                waypoint = "hover" if xyz[2] == self.pick["hover_z_mm"] else "lift"
                attempted.append((waypoint, tilt))
                if waypoint == "hover" and tilt == 25.:
                    return np.full(5, tilt), yaw
                raise ValueError(f"{waypoint} failed at {tilt:.7f}")
            return np.full(5, tilt), yaw

        with (patch.object(grasp, "_grasp_directions", return_value=directions),
              patch.object(grasp, "topdown_pose", side_effect=solve),
              patch.object(grasp, "tool_pose", return_value=tool),
              patch.object(grasp, "validate_path")):
            for hover in (None, supplied_hover):
                with self.subTest(supplied_hover=hover is not None):
                    failures = []
                    attempted.clear()
                    self.assertEqual(list(self.candidates(failures, hover=hover)), [])
                    hover_attempts = [("hover", tilt) for tilt in (grasp_tilt, 30., 25.)]
                    lift_attempts = [("lift", tilt) for tilt in (grasp_tilt, 30., 25.)]
                    expected = hover_attempts + lift_attempts if hover is None else lift_attempts
                    self.assertEqual(attempted, expected * 4)
                    self.assertEqual(failures, [f"lift failed at {grasp_tilt:.7f}"] * 4)

    def test_plan_grasp_retries_transit_tilts_after_path_or_scene_rejection(self):
        self.cfg["stage1_task"]["pick_approach_tilt_deg"] = 25.
        cube = {**self.cube, "center_xy_mm": self.center[:2], "center_xyz_mm": self.center}
        heights = {self.pick[key]: name for key, name in (
            ("work_z_mm", "work"), ("pregrasp_z_mm", "pre"),
            ("hover_z_mm", "hover"), ("lift_z_mm", "lift"),
        )}
        marker = {"work": 1., "pre": 2., "hover": 3., "lift": 4.}
        pick_edges = {
            (marker["pre"], marker["work"]): ("work", 1),
            (marker["hover"], marker["pre"]): ("hover", 0),
            (marker["work"], marker["lift"]): ("lift", 1),
        }
        tool = np.eye(4)
        tool[:3, 3] = self.center - np.asarray(self.cfg["geometry"]["tcp_offset_mm"], dtype=float)
        bounds = joint_bounds(self.cfg)
        cases = (
            ("none", (0.,), (0.,), [(0., 0.)]),
            ("path", (0., 25.), (0., 25.), [(25., 25.)]),
            ("scene_lift", (0.,), (0., 25.), [(0., 0.), (0., 25.)]),
            ("scene_hover", (0., 25.), (0., 25., 30., 38.),
             [(0., 0.), (0., 25.), (0., 30.), (0., 38.), (25., 0.)]),
        )
        for rejected_by, hover_tilts, lift_tilts, scene_routes in cases:
            with self.subTest(rejected_by=rejected_by):
                ik_calls, path_checks, scene_checks = [], [], []

                def solve(cfg, xyz, tilt, yaw, **kwargs):
                    name = heights[xyz[2]]
                    ik_calls.append((name, tilt))
                    return np.array([marker[name], tilt, 0., 0., 0.]), yaw

                def check_path(cfg, first, last, **kwargs):
                    edge = pick_edges.get((first[0], last[0]))
                    if edge is not None:
                        name, waypoint_index = edge
                        tilt = (first, last)[waypoint_index][1]
                        path_checks.append((name, tilt))
                        if rejected_by == "path" and name in ("hover", "lift") and tilt == 0.:
                            raise ValueError(f"blocked {name} path")

                def check_scene(steps):
                    tilts = {step.waypoint: step.joints[1] for step in steps}
                    high_tilt, lift_tilt = tilts["pick_hover"], tilts["pick_lift"]
                    scene_checks.append((high_tilt, lift_tilt))
                    if ((rejected_by == "scene_hover" and high_tilt == 0.)
                            or (rejected_by == "scene_lift" and lift_tilt == 0.)):
                        raise ValueError("transit collides with the frame")

                with (patch.object(grasp, "_grasp_directions", return_value=[(0., 0., self.rotation[:, 0])]),
                      patch.object(grasp, "topdown_pose", side_effect=solve),
                      patch.object(grasp, "tool_pose", return_value=tool),
                      patch.object(grasp, "validate_path", side_effect=check_path),
                      patch.object(grasp, "_placement", return_value=(np.full(5, 5.), np.full(5, 6.))),
                      patch("kaola_arm.grasp_collision.GraspCollisionScene") as scene):
                    scene.return_value.validate.side_effect = check_scene
                    steps = grasp.plan_grasp(self.cfg, cube, {}, bounds, source={})

                accepted = {step.waypoint: step.joints[1] for step in steps}
                self.assertEqual((accepted["pick_hover"], accepted["pick_lift"]), scene_routes[-1])
                self.assertEqual(scene_checks, scene_routes)
                transit_calls = [("hover", tilt) for tilt in hover_tilts] + [("lift", tilt) for tilt in lift_tilts]
                self.assertCountEqual(ik_calls, [("work", 0.), ("pre", 0.), *transit_calls])
                self.assertCountEqual(path_checks, [("work", 0.), *transit_calls])

    def test_pick_from_hover_uses_supplied_joints_for_the_seed_and_route(self):
        cube = {**self.cube, "center_xy_mm": self.center[:2], "center_xyz_mm": self.center}
        hover = np.zeros(5)
        work, pre, lift = (np.full(5, i) for i in (1., 2., 3.))
        bounds = joint_bounds(self.cfg)
        directions = [(0., 0., self.rotation[:, 0])]

        with (patch.object(grasp, "_grasp_directions", return_value=directions) as get_directions,
              patch.object(grasp, "topdown_pose", side_effect=[(work, 0.), (pre, 0.), (lift, 0.)]) as solve,
              patch.object(grasp, "tool_pose", return_value=np.eye(4)),
              patch.object(grasp, "validate_path") as validate):
            result = grasp.pick_from_hover(self.cfg, cube, hover, bounds)

        self.assertIs(get_directions.call_args.args[3], hover)
        self.assertIs(solve.call_args_list[0].kwargs["seed"], hover)
        self.assertEqual(solve.call_count, 3)
        self.assertEqual(set(result), {"pick_pre", "pick_work", "pick_lift"})
        self.assertIs(result["pick_pre"], pre)
        self.assertIs(result["pick_work"], work)
        self.assertIs(result["pick_lift"], lift)
        self.assertEqual(validate.call_count, 3)
        for call, (first, last) in zip(validate.call_args_list, ((pre, work), (hover, pre), (work, lift))):
            self.assertIs(call.args[1], first)
            self.assertIs(call.args[2], last)
