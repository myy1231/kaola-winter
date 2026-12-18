"""Offline projection and SO-101 IK tests using the repository camera calibrations."""

import json
from dataclasses import replace
from pathlib import Path
import unittest
from unittest.mock import patch

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from kaola_arm.geometry import forward, forward_motor, load_camera, model_mapping, pixel_to_base, topdown_pose
from kaola_arm.wrist import camera_at
from kaola_vision.cube_pose import UNIT_CORNERS, cube_geometry
from kaola_vision.pipeline import fit_cube_pose_3d
from kaola_vision.planar_pose import ray_plane_contour_pose
from kaola_vision.render_compare import (
    RenderView,
    _triangulate_centroid_with_error,
    solve_render_compare_pose,
    triangulate_centroid_rays,
    triangulate_undistorted_points,
)

ROOT = Path(__file__).resolve().parents[1]
EDGE_MM = 40.0


def calibrated_config(relative_path):
    path = ROOT / relative_path
    cfg = json.loads(path.read_text(encoding="utf-8"))
    load_camera(cfg, path)
    return cfg


def project(points, camera):
    uv, _ = cv2.projectPoints(
        points, camera["rvec"], camera["t_mm"], np.asarray(camera["K"]), np.asarray(camera["dist"]),
    )
    return uv.reshape(-1, 2)


def projected_mask(points, camera, *, convex_hull=False):
    pixels = np.rint(project(points, camera)).astype(np.int32)
    if convex_hull:
        pixels = cv2.convexHull(pixels)
    w, h = camera["image_size"]
    mask = np.zeros((h, w), np.uint8)
    cv2.fillPoly(mask, [pixels], 255)
    return mask


class PlanarAndTriangulationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = calibrated_config("config/local.json")
        home = np.array(cls.cfg["home_deg"])
        cls.cam_a = camera_at(cls.cfg, home)
        cls.cam_b = camera_at(cls.cfg, home + [-20.0, 15.0, -12.0, -8.0, 0.0])
        cls.table_z = cls.cfg["geometry"]["table_z_mm"]
        demo = calibrated_config("tests/data/geometry_demo.json")
        cls.demo_cam = camera_at(demo, demo["home_deg"])

    def cube_views(self, center, yaw=12.0):
        rot = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
        points = center + EDGE_MM * (UNIT_CORNERS @ rot.T)
        views = []
        for cam in (self.cam_a, self.cam_b):
            mask = projected_mask(points, cam, convex_hull=True)
            views.append(RenderView.build(cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR), mask, cam))
        return tuple(views)

    def planar_rectangle(self, length, width, yaw):
        center = np.array([270.0, 10.0])
        plane_z = self.table_z + 40.0
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]]) * [length / 2, width / 2]
        steps = np.linspace(0.0, 1.0, 100, endpoint=False)[:, None]
        boundary = np.vstack([
            a + steps * (b - a) for a, b in zip(corners, np.roll(corners, -1, axis=0))
        ])
        rot = Rotation.from_euler("z", yaw, degrees=True).as_matrix()[:2, :2]
        points = np.column_stack((boundary @ rot.T + center, np.full(len(boundary), plane_z)))
        return projected_mask(points, self.cam_b), points, center, plane_z

    def test_triangulates_distorted_pixels_and_rejects_bad_correspondences(self):
        R = cv2.Rodrigues(self.cam_a["rvec"])[0]
        origin = -R.T @ self.cam_a["t_mm"]
        expected = np.array([[260.0, -15.0, 15.0], [280.0, 0.0, 70.0], [295.0, 12.0, 25.0]])
        world = np.vstack((expected, origin - 100.0 * R[2], [280.0, 10.0, 20.0]))
        uv_a, uv_b = (project(world, cam) for cam in (self.cam_a, self.cam_b))
        uv_b[-1, 1] += 95.0

        ungated = triangulate_undistorted_points(self.cam_a, uv_a, self.cam_b, uv_b)
        gated = triangulate_undistorted_points(self.cam_a, uv_a, self.cam_b, uv_b, max_reproj_err_px=2.0)
        np.testing.assert_array_equal(ungated["inlier_mask"], [True, True, True, False, True])
        np.testing.assert_array_equal(gated["inlier_mask"], [True, True, True, False, False])
        self.assertEqual(gated["num_inliers"], 3)
        self.assertLess(np.linalg.norm(gated["points_3d_mm"] - expected, axis=1).max(), 0.2)
        np.testing.assert_allclose(gated["center_3d_mm"], np.median(expected, axis=0), atol=0.2)
        self.assertGreater(gated["reproj_err_px"], 20.0)
        self.assertEqual(gated["reproj_err_px"], ungated["reproj_err_px"])
        self.assertLess(gated["inlier_reproj_err_px"], 0.2)

    def test_triangulation_rejects_invalid_points_or_returns_empty_for_infinite_depth(self):
        cam = self.demo_cam
        uv = np.array([[320.0, 240.0]])
        for invalid in (np.empty((0, 2)), uv[0], np.ones((1, 3)), np.ones((2, 2)), [[np.nan, 0]], [[0, np.inf]]):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                triangulate_undistorted_points(cam, invalid, cam, uv)

        offset_cam = dict(cam, t_mm=cam["t_mm"] + [-100.0, 0.0, 0.0])
        result = triangulate_undistorted_points(cam, uv, offset_cam, uv)
        np.testing.assert_array_equal(result["inlier_mask"], [False])
        self.assertEqual(result["points_3d_mm"].shape, (0, 3))
        self.assertEqual(result["num_inliers"], 0)
        for key in ("center_3d_mm", "reproj_err_px", "inlier_reproj_err_px"):
            self.assertIsNone(result[key])

    def test_triangulation_requires_positive_depth_in_both_views(self):
        cam_a = self.demo_cam
        cam_b = dict(cam_a, t_mm=cam_a["t_mm"] + [2.0, 0.0, 40.0])
        R = cv2.Rodrigues(cam_a["rvec"])[0]
        camera_points = np.array([[0.0, 0.0, -15.0], [0.0, 0.0, 15.0], [3.0, -3.0, 60.0]])
        world = (camera_points - cam_a["t_mm"]) @ R
        uv_a, uv_b = (project(world, cam) for cam in (cam_a, cam_b))
        for minimum in (-100.0, -np.inf, np.inf, np.nan):
            with self.subTest(min_depth_mm=minimum), self.assertRaisesRegex(ValueError, "min_depth_mm"):
                triangulate_undistorted_points(cam_a, uv_a, cam_b, uv_b, min_depth_mm=minimum)

        # The first correspondence is behind camera A but in front of camera B.
        for first, first_uv, second, second_uv in ((cam_a, uv_a, cam_b, uv_b), (cam_b, uv_b, cam_a, uv_a)):
            result = triangulate_undistorted_points(first, first_uv, second, second_uv, min_depth_mm=0.0)
            np.testing.assert_array_equal(result["inlier_mask"], [False, True, True])
            np.testing.assert_allclose(result["points_3d_mm"], world[1:], atol=0.01)
        result = triangulate_undistorted_points(cam_a, uv_a, cam_b, uv_b, min_depth_mm=20.0)
        np.testing.assert_array_equal(result["inlier_mask"], [False, False, True])

    def test_centroid_triangulation_keeps_two_argument_call(self):
        point = np.array([[280.0, 5.0, 40.0]])
        views = []
        for cam in (self.cam_a, self.cam_b):
            u, v = np.rint(project(point, cam)[0]).astype(int)
            w, h = cam["image_size"]
            mask = np.zeros((h, w), np.uint8)
            mask[v - 2:v + 3, u - 2:u + 3] = 255
            view = RenderView.build(cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR), mask, cam)
            np.testing.assert_array_equal(view.centroid_uv, [u, v])
            self.assertEqual(view.centroid_uv.dtype, np.float64)
            views.append(view)
        va, vb = views
        np.testing.assert_allclose(triangulate_centroid_rays(va, vb), point[0], atol=1.0)
        self.assertIsNone(triangulate_centroid_rays(va, va))
        shifted = replace(vb, centroid_uv=vb.centroid_uv + [0.0, 95.0])
        self.assertIsNone(triangulate_centroid_rays(va, shifted, max_reproj_err_px=2.0))

    def test_render_compare_recovers_elevated_cube(self):
        center = np.array([280.0, 0.0, self.table_z + 70.0])
        views = self.cube_views(center)
        result = solve_render_compare_pose(views, EDGE_MM, table_z=self.table_z)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result["center_xyz_mm"], center, atol=1.0)
        self.assertLess(result["tilt_deg"], 3.0)
        self.assertGreater(result["silhouette_iou"], 0.95)

    def test_render_compare_recovers_elevated_cube_with_opposite_occlusions(self):
        center = np.array([280.0, 0.0, self.table_z + 70.0])
        rot = Rotation.from_euler("z", 12.0, degrees=True).as_matrix()
        points = center + EDGE_MM * (UNIT_CORNERS @ rot.T)
        for epipolar_shift, visible_fraction in ((True, 0.52), (False, 0.545)):
            with self.subTest(epipolar_shift=epipolar_shift):
                views = []
                for cam, other, side in ((self.cam_a, self.cam_b, -1), (self.cam_b, self.cam_a, 1)):
                    full = projected_mask(points, cam, convex_hull=True)
                    v, u = np.ogrid[:full.shape[0], :full.shape[1]]
                    slope = 0.0
                    if epipolar_shift:
                        other_origin = -cv2.Rodrigues(other["rvec"])[0].T @ other["t_mm"]
                        epipole, center_uv = project(np.vstack((other_origin, center)), cam)
                        slope = (center_uv[1] - epipole[1]) / (center_uv[0] - epipole[0])
                    coordinate = side * (u + slope * v)
                    clutter = coordinate > np.quantile(coordinate[full > 0], visible_fraction)
                    mask = full.copy()
                    mask[clutter] = 0
                    covered = 1.0 - np.count_nonzero(mask) / np.count_nonzero(full)
                    self.assertGreaterEqual(covered, 0.45)
                    self.assertLessEqual(covered, 0.50)
                    frame = np.full((*full.shape, 3), 150, np.uint8)
                    frame[mask > 0] = (190, 100, 30)
                    frame[clutter] = (40, 175, 45)
                    views.append(RenderView.build(frame, mask, cam, clutter_mask=clutter))

                rough, error = _triangulate_centroid_with_error(*views)
                self.assertIsNotNone(rough)
                self.assertLess(error, 25.0)
                if epipolar_shift:
                    self.assertLess(rough[2], self.table_z)
                else:
                    self.assertGreater(rough[2], self.table_z + 0.25 * EDGE_MM)
                    self.assertLess(rough[2], self.table_z + 0.5 * EDGE_MM)
                result = solve_render_compare_pose(tuple(views), EDGE_MM, table_z=self.table_z)
                self.assertIsNotNone(result)
                self.assertLess(np.linalg.norm(result["center_xyz_mm"] - center), 5.0)
                self.assertGreater(result["silhouette_iou"], 0.95)

    def test_render_compare_falls_back_to_table_plane_for_bad_centroid(self):
        center = np.array([280.0, 0.0, self.table_z + EDGE_MM / 2])
        views = self.cube_views(center)
        with patch("kaola_vision.render_compare._triangulate_centroid_with_error",
                   return_value=(np.array([500.0, -180.0, 150.0]), 200.0)):
            self.assertIsNone(solve_render_compare_pose(views, EDGE_MM))
            result = solve_render_compare_pose(views, EDGE_MM, table_z=self.table_z)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result["center_xyz_mm"], center, atol=1.0)
        self.assertGreater(result["silhouette_iou"], 0.95)

    def test_render_compare_uses_extra_seed_when_centroid_fails_cheirality(self):
        center = np.array([280.0, 0.0, self.table_z + 70.0])
        views = self.cube_views(center, yaw=0.0)
        with patch("kaola_vision.render_compare._triangulate_centroid_with_error", return_value=(None, None)):
            result = solve_render_compare_pose(views, EDGE_MM, extra_seeds=[(center, np.eye(3))])
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result["center_xyz_mm"], center, atol=1.0)

    def test_planar_obb_improves_center_over_image_centroid(self):
        mask, points, center, plane_z = self.planar_rectangle(120.0, 30.0, 30.0)
        m = cv2.moments(mask)
        centroid_uv = [m["m10"] / m["m00"], m["m01"] / m["m00"]]
        naive_xy = pixel_to_base(centroid_uv, plane_z, self.cam_b, self.cam_b["image_size"])[:2]
        pose = ray_plane_contour_pose(mask, self.cam_b, plane_z)
        self.assertIsNotNone(pose)
        obb_error = np.linalg.norm(np.asarray(pose["center_xy_mm"]) - center)
        self.assertLess(obb_error, 0.2 * np.linalg.norm(naive_xy - center))
        np.testing.assert_allclose(pose["weighted_mean_xy_mm"], center, atol=1.2)
        self.assertAlmostEqual(pose["length_mm"], 120.0, delta=2.0)
        self.assertAlmostEqual(pose["width_mm"], 30.0, delta=2.0)
        self.assertTrue(pose["should_align_yaw"])
        self.assertGreater(pose["anisotropy"], 2.0)

        contour = project(points, self.cam_b).reshape(-1, 1, 2)
        explicit = ray_plane_contour_pose(np.zeros_like(mask), self.cam_b, plane_z, contour=contour)
        np.testing.assert_allclose(explicit["center_xy_mm"], center, atol=0.2)
        self.assertIsNone(ray_plane_contour_pose(mask, self.cam_b, plane_z, contour=contour[:2]))

    def test_planar_yaw_is_continuous_across_vertical_axis(self):
        before, _, _, plane_z = self.planar_rectangle(120.0, 30.0, 89.0)
        after, _, _, _ = self.planar_rectangle(120.0, 30.0, 91.0)
        prev = ray_plane_contour_pose(before, self.cam_b, plane_z)["yaw_deg"]
        canonical = ray_plane_contour_pose(after, self.cam_b, plane_z)["yaw_deg"]
        tracked = ray_plane_contour_pose(after, self.cam_b, plane_z, prev_yaw_deg=prev)["yaw_deg"]
        self.assertGreater(abs(canonical - prev), 170.0)
        self.assertLess(abs(tracked - prev), 4.0)
        self.assertAlmostEqual(tracked, 91.0, delta=1.0)

    def test_planar_anisotropy_and_valid_mask(self):
        square, _, center, plane_z = self.planar_rectangle(40.0, 40.0, 30.0)
        pose = ray_plane_contour_pose(square, self.cam_b, plane_z)
        self.assertLess(pose["anisotropy"], 1.2)
        self.assertFalse(pose["should_align_yaw"])

        dirty = square.copy()
        cv2.rectangle(dirty, (15, 20), (435, 205), 255, -1)
        valid = np.ones_like(square)
        valid[:, :440] = 0
        filtered = ray_plane_contour_pose(dirty, self.cam_b, plane_z, valid_mask=valid)
        np.testing.assert_allclose(filtered["center_xy_mm"], center, atol=1.0)
        self.assertIsNone(ray_plane_contour_pose(square, self.cam_b, plane_z, min_aspect=100.0))
        self.assertIsNone(ray_plane_contour_pose(square, self.cam_b, plane_z, valid_mask=np.zeros_like(square)))
        with self.assertRaisesRegex(ValueError, "valid_mask"):
            ray_plane_contour_pose(square, self.cam_b, plane_z, valid_mask=valid[:, :-1])

    def test_topdown_pose_keeps_legacy_yaws_and_explicit_closing_axis(self):
        args = (self.cfg, [275.0, 5.0, 30.0], 25.0, 60.0)
        baseline, baseline_yaw = topdown_pose(*args)
        with patch("kaola_arm.geometry.least_squares", wraps=least_squares) as solve:
            actual, actual_yaw = topdown_pose(*args, anisotropy=None)
        self.assertEqual(solve.call_count, 4)
        self.assertEqual(actual_yaw, baseline_yaw)
        np.testing.assert_array_equal(actual, baseline)

        axis = np.array([np.cos(np.deg2rad(baseline_yaw)), np.sin(np.deg2rad(baseline_yaw)), 0.0])
        expected, _ = topdown_pose(*args, closing_axis=axis)
        actual, _ = topdown_pose(*args, closing_axis=axis, anisotropy=-1.0, anisotropy_threshold=0.0)
        np.testing.assert_array_equal(actual, expected)

    def test_topdown_pose_keeps_neutral_or_seed_roll_at_low_anisotropy(self):
        target = np.array([275.0, 5.0, 30.0])
        g = self.cfg["geometry"]
        mount = np.asarray(g.get("base_mount_transform", np.eye(4)), float)
        radial_xy = target[:2] - mount[:2, 3]
        radial = np.r_[radial_xy / np.linalg.norm(radial_xy), 0.0]
        z_des = np.sin(np.deg2rad(25.0)) * radial + [0.0, 0.0, -np.cos(np.deg2rad(25.0))]
        for seed, kwargs, expected_roll in (
            (None, {}, -90.0), (None, {"neutral_roll_deg": -75.0}, -75.0),
            ([1.0, 10.0, 20.0, 45.0, -65.0], {}, -65.0),
        ):
            with self.subTest(expected_roll=expected_roll):
                q, yaw = topdown_pose(self.cfg, target, 25.0, 60.0, seed=seed, anisotropy=1.2, **kwargs)
                self.assertAlmostEqual(q[4], expected_roll)
                self.assertEqual(yaw, 60.0)
                pose = forward_motor(q, g)
                self.assertLessEqual(np.linalg.norm(pose[:3, 3] - target), g["position_tol_mm"])
                self.assertGreaterEqual(pose[:3, 2] @ z_des, np.cos(np.deg2rad(g["tilt_tol_deg"])))

    def test_topdown_pose_aligns_across_major_axis_and_validates_anisotropy(self):
        target = np.array([275.0, 5.0, 30.0])
        major_yaw = 60.0
        with patch("kaola_arm.geometry.least_squares", wraps=least_squares) as solve:
            q, yaw = topdown_pose(self.cfg, target, 25.0, major_yaw, anisotropy=3.5)
        self.assertEqual(solve.call_count, 2)
        self.assertIn(yaw, (major_yaw - 90.0, major_yaw + 90.0))
        radial = np.r_[target[:2] / np.linalg.norm(target[:2]), 0.0]
        z_des = np.sin(np.deg2rad(25.0)) * radial + [0.0, 0.0, -np.cos(np.deg2rad(25.0))]
        x_des = np.array([np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw)), 0.0])
        x_des -= (x_des @ z_des) * z_des
        x_des /= np.linalg.norm(x_des)
        g = self.cfg["geometry"]
        sign, offset = model_mapping(g)
        pose = forward(q * sign + offset, g["tcp_offset_mm"])
        self.assertGreaterEqual(pose[:3, 0] @ x_des, np.cos(np.deg2rad(g["tilt_tol_deg"])))
        for anisotropy, threshold in ((np.nan, 2.0), (-1.0, 2.0), (1.2, np.inf), (3.5, 0.0)):
            with self.subTest(anisotropy=anisotropy, threshold=threshold), self.assertRaises(ValueError):
                topdown_pose(self.cfg, target, 25.0, major_yaw,
                             anisotropy=anisotropy, anisotropy_threshold=threshold)

    def test_fit_cube_pose_3d_uses_planar_seed_and_keeps_return_keys(self):
        center = np.array([280.0, 0.0, self.table_z + EDGE_MM / 2])
        rot = Rotation.from_euler("z", 12.0, degrees=True).as_matrix()
        mask = projected_mask(center + EDGE_MM * (UNIT_CORNERS @ rot.T), self.cam_b, convex_hull=True)
        with patch("kaola_vision.pipeline.ray_plane_contour_pose", wraps=ray_plane_contour_pose) as planar:
            pose = fit_cube_pose_3d(mask, self.cam_b, self.table_z, valid_mask=np.ones_like(mask))
        planar.assert_called_once()
        self.assertIs(planar.call_args.args[0], mask)
        self.assertAlmostEqual(planar.call_args.args[2], self.table_z + EDGE_MM * 0.9)
        self.assertEqual(planar.call_args.kwargs, {"min_area_px": 10.0})
        self.assertEqual(set(pose), {"center_xy_mm", "yaw_deg", "iou"})
        np.testing.assert_allclose(pose["center_xy_mm"], center[:2], atol=1.0)
        self.assertAlmostEqual(pose["yaw_deg"], 12.0, delta=2.0)
        self.assertGreater(pose["iou"], 0.95)

        prior = cube_geometry(center, rot, EDGE_MM)
        with patch("kaola_vision.pipeline.ray_plane_contour_pose") as planar:
            refined = fit_cube_pose_3d(mask, self.cam_b, self.table_z, prior_pose=prior)
        planar.assert_not_called()
        self.assertEqual(set(refined), set(prior) | {"iou"})
        np.testing.assert_allclose(refined["center_xyz_mm"], center, atol=1.0)

    def test_fit_cube_pose_3d_keeps_parallel_ray_error(self):
        cam = dict(self.demo_cam, rvec=np.array([0.0, np.pi / 2, 0.0]))
        w, h = cam["image_size"]
        mask = np.zeros((h, w), np.uint8)
        cv2.rectangle(mask, (300, 220), (340, 260), 255, -1)
        with self.assertRaisesRegex(ValueError, "蓝块视线与桌面近似平行"):
            fit_cube_pose_3d(mask, cam, self.table_z)
